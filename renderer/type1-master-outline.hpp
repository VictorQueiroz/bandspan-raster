#pragma once

#include "type1-charstring.hpp"

#include <array>
#include <cstdint>

namespace contour_scan::detail {

class Type1MasterOutline {
public:
    void load(FT_Face face) {
        count = 0;
        multipleMaster = false;
        FT_Multi_Master master{};
        if (FT_Get_Multi_Master(face, &master) || !master.num_axis || master.num_axis > 4 ||
            master.num_designs != (1u << master.num_axis))
            return;
        multipleMaster = true;
        std::array<FT_Fixed, 4> blend{}, design{};
        if (FT_Get_MM_Blend_Coordinates(face, master.num_axis, blend.data()) ||
            FT_Get_Var_Design_Coordinates(face, master.num_axis, design.data()) ||
            std::none_of(blend.begin(), blend.end(), [](auto value) { return value < 0 || value > unit; }))
            return;
        for (unsigned i = 0; i < master.num_axis; ++i) {
            const auto &axis = master.axis[i];
            const std::int64_t range = std::int64_t(axis.maximum) - axis.minimum;
            if (range <= 0)
                return;
            const auto position = std::clamp<FT_Long>(std::lround(design[i] / double(unit)),
                                                       axis.minimum, axis.maximum);
            blend[i] = (std::int64_t(position) - axis.minimum) * unit / range;
        }
        count = master.num_designs;
        for (unsigned m = 0; m < count; ++m) {
            FT_Fixed weight = unit;
            for (unsigned i = 0; i < master.num_axis; ++i)
                weight = FT_MulFix(weight, m & (1u << i) ? blend[i] : unit - blend[i]);
            weights[m] = weight;
        }
    }

    bool available() const { return count != 0; }

    std::optional<HintMetrics> prepareHint(FT_Face face, HintMetrics hint) const {
        if (!multipleMaster || hint.missingReference)
            return std::nullopt;
        hint.top += bboxExpansion(face);
        if (!available())
            return hint;
        const auto top = [&](const char *name) -> std::optional<double> {
            const auto glyph = FT_Get_Name_Index(face, name);
            Type1GlyphOutline prepared;
            if (!glyph || !blend(face, glyph, prepared) || prepared.points.empty())
                return std::nullopt;
            auto source = prepared.view();
            FT_BBox bounds{};
            if (FT_Outline_Get_BBox(&source, &bounds))
                return std::nullopt;
            return std::ceil(bounds.yMax / double(unit));
        };
        const auto lower = top("o"), upper = top("X");
        if (lower && upper) {
            hint.lower = *lower;
            hint.upper = *upper;
        }
        return hint;
    }

    bool prepare(FT_Face face, unsigned glyph, OutlinePlacement placement, Outline &outline) const {
        Type1GlyphOutline prepared;
        if (!blend(face, glyph, prepared))
            return false;
        if (prepared.points.empty())
            return true;
        auto source = prepared.view();
        // Keep blended design coordinates in 16.16 until placement.
        placement.scale /= double(unit) / 64;
        return decompose(outline, source, placement);
    }

private:
    static double bboxExpansion(FT_Face face) {
        if (face->bbox.xMax <= face->bbox.xMin || face->bbox.yMax <= face->bbox.yMin)
            return 0;
        PS_PrivateRec dictionary{};
        FT_Fixed bottom{}, top{};
        if (FT_Get_PS_Font_Private(face, &dictionary) || dictionary.expansion_factor <= 0 ||
            FT_Get_PS_Font_Value(face, PS_DICT_FONT_BBOX, 1, &bottom, sizeof bottom) != sizeof bottom ||
            FT_Get_PS_Font_Value(face, PS_DICT_FONT_BBOX, 3, &top, sizeof top) != sizeof top || top <= bottom)
            return 0;
        const double height = (double(top) - bottom) / unit;
        return std::min(31., std::round(height * (dictionary.expansion_factor / double(unit))));
    }

    bool blend(FT_Face face, unsigned glyph, Type1GlyphOutline &prepared) const {
        std::array<FT_Fixed, 16> original{};
        FT_UInt length = original.size();
        if (FT_Get_MM_WeightVector(face, &length, original.data()) || length != count)
            return false;
        struct Restore {
            FT_Face face;
            FT_UInt length;
            FT_Fixed *weights;
            ~Restore() { FT_Set_MM_WeightVector(face, length, length ? weights : nullptr); }
        } restore{face, FT_IS_VARIATION(face) ? length : 0u, original.data()};

        auto &[points, tags, ends] = prepared;
        bool first = true;
        for (unsigned m = 0; m < count; ++m) {
            if (!weights[m])
                continue;
            std::array<FT_Fixed, 16> single{};
            single[m] = unit;
            constexpr auto flags = FT_LOAD_NO_SCALE | FT_LOAD_NO_BITMAP | FT_LOAD_NO_HINTING | FT_LOAD_NO_SVG;
            if (FT_Set_MM_WeightVector(face, count, single.data()) || FT_Load_Glyph(face, glyph, flags) ||
                face->glyph->format != FT_GLYPH_FORMAT_OUTLINE)
                return false;
            const auto &part = face->glyph->outline;
            std::vector<FT_Vector> expanded;
            if (first) {
                first = false;
                points.resize(part.n_points);
                if (part.n_points)
                    tags.assign(part.tags, part.tags + part.n_points);
                if (part.n_contours)
                    ends.assign(part.contours, part.contours + part.n_contours);
            } else if (part.n_points != points.size() || part.n_contours != ends.size() ||
                       !std::equal(tags.begin(), tags.end(), part.tags) ||
                       !std::equal(ends.begin(), ends.end(), part.contours)) {
                if (!restoreCollapsedLines(part, tags, ends, expanded))
                    return blendCharString(face, glyph, part, std::span(single).first(count), prepared);
            }
            const auto *masterPoints = expanded.empty() ? part.points : expanded.data();
            const auto accumulate = [weight = weights[m]](FT_Pos &sum, FT_Pos point) {
                constexpr auto limit = std::int64_t(1) << 29; // The decomposer doubles its input.
                if (point < -limit || point > limit)
                    return false;
                const auto value = std::int64_t(sum) + std::int64_t(point) * weight;
                if (value < -limit || value > limit)
                    return false;
                sum = FT_Pos(value);
                return true;
            };
            for (unsigned i = 0; i < points.size(); ++i)
                if (!accumulate(points[i].x, masterPoints[i].x) || !accumulate(points[i].y, masterPoints[i].y))
                    return false;
        }
        return !first;
    }

    bool blendCharString(FT_Face face, unsigned glyph, const FT_Outline &master,
                         std::span<const FT_Fixed> single, Type1GlyphOutline &prepared) const {
        // The raw operators bypass loader transforms. Verify the matrix and the source origin
        // against the unscaled master before using their point order.
        constexpr std::array<FT_Fixed, 4> identity{unit, 0, 0, unit};
        for (unsigned i = 0; i < identity.size(); ++i) {
            FT_Fixed value{};
            if (FT_Get_PS_Font_Value(face, PS_DICT_FONT_MATRIX, i, &value, sizeof value) != sizeof value ||
                value != identity[i])
                return false;
        }
        Type1GlyphOutline control;
        if (!master.n_points || !Type1CharString(face, single).read(glyph, control) || control.points.empty())
            return false;
        const auto origin = control.points.front();
        if ((origin.x >> 16) != master.points[0].x || (origin.y >> 16) != master.points[0].y)
            return false;
        return Type1CharString(face, std::span(weights).first(count)).read(glyph, prepared);
    }

    static bool restoreCollapsedLines(const FT_Outline &outline,
                                      std::span<const unsigned char> tags,
                                      std::span<const unsigned short> ends,
                                      std::vector<FT_Vector> &points) {
        if (std::size_t(outline.n_contours) != ends.size() ||
            std::size_t(outline.n_points) >= tags.size()) return false;
        points.reserve(tags.size());
        unsigned current = 0, start = 0;
        for (std::size_t contour = 0; contour < ends.size(); ++contour) {
            const auto last = outline.contours[contour];
            for (unsigned i = start; i <= ends[contour]; ++i) {
                if (current <= last && outline.tags[current] == tags[i]) {
                    points.push_back(outline.points[current++]);
                    continue;
                }
                // Only infer a missing single line in an otherwise identical cubic sequence.
                const bool singleLine = i > start && i < ends[contour] && tags[i] == FT_CURVE_TAG_ON &&
                    tags[i - 1] == FT_CURVE_TAG_ON && tags[i + 1] == FT_CURVE_TAG_CUBIC &&
                    (i == start + 1 || tags[i - 2] == FT_CURVE_TAG_CUBIC);
                if (!singleLine || current > last || outline.tags[current] != FT_CURVE_TAG_CUBIC)
                    return false;
                points.push_back(points.back());
            }
            if (current != unsigned(last) + 1) return false;
            start = ends[contour] + 1;
        }
        return points.size() == tags.size();
    }

    static constexpr FT_Fixed unit = Type1CharString::unit;
    std::array<FT_Fixed, 16> weights{};
    FT_UInt count{};
    bool multipleMaster{};
};

} // namespace contour_scan::detail
