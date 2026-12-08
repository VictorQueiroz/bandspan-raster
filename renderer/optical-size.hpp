#pragma once

#include "font.hpp"

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_MULTIPLE_MASTERS_H
#include FT_TRUETYPE_TABLES_H

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace contour_scan::detail {

class OpticalSize {
public:
    void load(FT_Library library, FT_Face face) {
        coordinates.clear();
        normalized.clear();
        namedCoordinates.clear();
        axisMaps.clear();
        currentNamedGrid = false;
        hasOpticalAxis = false;
        automaticFromSize = false;
        trueType = false;
        currentPrecision = OpticalAxisPrecision::Quantized2Dot14;
        if (!FT_HAS_MULTIPLE_MASTERS(face))
            return;
        FT_MM_Var *variation{};
        if (FT_Get_MM_Var(face, &variation))
            return;
        for (FT_UInt i = 0; i < variation->num_axis; ++i) {
            const auto &axis = variation->axis[i];
            if (axis.tag != FT_MAKE_TAG('o', 'p', 's', 'z') || axis.def < axis.minimum || axis.def > axis.maximum)
                continue;
            index = i;
            minimum = axis.minimum;
            maximum = axis.maximum;
            axisDefault = axis.def;
            hasOpticalAxis = true;
            FT_ULong length = 0;
            automaticFromSize = !FT_Load_Sfnt_Table(face, FT_MAKE_TAG('S', 'T', 'A', 'T'), 0, nullptr, &length) && length;
            break;
        }
        if (hasOpticalAxis || FT_IS_NAMED_INSTANCE(face)) {
            for (FT_UInt j = 0; j < variation->num_axis; ++j)
                coordinates.push_back(variation->axis[j].def);
            const bool validAxisMaps = loadAxisMaps(face, coordinates.size());
            if (FT_IS_NAMED_INSTANCE(face)) {
                auto instance = coordinates;
                if (!FT_Get_Var_Design_Coordinates(face, FT_UInt(instance.size()), instance.data())) {
                    if (validAxisMaps) {
                        namedCoordinates.reserve(instance.size());
                        for (std::size_t j = 0; j < instance.size(); ++j) {
                            const auto &axis = variation->axis[j];
                            namedCoordinates.push_back(normalizedAxis(namedDesignValue(instance[j]),
                                axis.minimum, axis.def, axis.maximum));
                        }
                    }
                    coordinates = std::move(instance);
                }
            }
            initial = current = hasOpticalAxis ? coordinates[index] : 0;
            normalized.resize(coordinates.size());
            FT_ULong length = 0;
            trueType = !FT_Load_Sfnt_Table(face, FT_MAKE_TAG('g', 'v', 'a', 'r'), 0, nullptr, &length) && length != 0;
        }
        FT_Done_MM_Var(library, variation);
    }

    bool select(FT_Face face, double size, OpticalAxisPrecision precision, bool namedGrid = false) {
        if (coordinates.empty())
            return true;
        namedGrid = namedGrid && trueType && !namedCoordinates.empty() &&
            precision == OpticalAxisPrecision::Truncated16Dot16;
        const FT_Fixed value = opticalValue(size);
        if (namedGrid == currentNamedGrid && value == current && (value == initial || currentPrecision == precision))
            return true;
        const bool quantize = precision != OpticalAxisPrecision::Design16Dot16;
        const auto axes = FT_UInt(coordinates.size());
        if (hasOpticalAxis) coordinates[index] = value;
        const bool truncate = precision == OpticalAxisPrecision::Truncated16Dot16;
        const bool remapOptical = trueType && value != initial && truncate && !axisMaps.empty() &&
            !FT_IS_NAMED_INSTANCE(face);
        if (trueType && value != initial && !remapOptical &&
            (truncate || precision == OpticalAxisPrecision::Quantized2Dot14)) {
            const auto span = value < axisDefault ? std::int64_t(axisDefault) - minimum : std::int64_t(maximum) - axisDefault;
            if (span > 0 && span <= std::numeric_limits<FT_Fixed>::max()) {
                const auto delta = std::int64_t(value) - axisDefault;
                const auto base = truncate ? FT_Fixed(delta * 65536 / span)
                    : onAxisGrid(FT_DivFix(FT_Fixed(delta), FT_Fixed(span)));
                // Project the chosen input grid back into design units for the axis remap.
                coordinates[index] = axisDefault + FT_MulFix(base, FT_Fixed(span));
            }
        }
        if (namedGrid) {
            normalized = namedCoordinates;
            if (hasOpticalAxis)
                normalized[index] = normalizedAxis(value, minimum, axisDefault, maximum);
            for (std::size_t j = 0; j < normalized.size(); ++j)
                normalized[j] = onAxisGrid(remapAxis(j, normalized[j]));
            if (FT_Set_Var_Blend_Coordinates(face, axes, normalized.data()))
                return false;
        } else if (remapOptical) {
            // Keep the truncated 16.16 input through avar interpolation and round only its result.
            std::ranges::fill(normalized, 0);
            normalized[index] = onAxisGrid(remapAxis(index, normalizedAxis(value, minimum, axisDefault, maximum)));
            if (FT_Set_Var_Blend_Coordinates(face, axes, normalized.data()))
                return false;
        } else {
            if (FT_Set_Var_Design_Coordinates(face, axes, coordinates.data()))
                return false;
            if (trueType && value != initial) {
                if (FT_Get_Var_Blend_Coordinates(face, axes, normalized.data()))
                    return false;
                if (quantize && onAxisGrid(normalized[index]) != normalized[index]) {
                    normalized[index] = onAxisGrid(normalized[index]);
                    if (FT_Set_Var_Blend_Coordinates(face, axes, normalized.data()))
                        return false;
                }
            }
        }
        if (value == initial && !namedGrid && namedCoordinates.empty())
            std::ranges::fill(normalized, 0);
        current = value;
        currentPrecision = precision;
        currentNamedGrid = namedGrid;
        return true;
    }

    double automaticCoordinate(double size) const { return automaticFromSize ? size : 0.; }
    bool isDefault() const { return coordinates.empty() || current == initial; }
    bool interpolatesTrueType() const { return trueType; }
    bool usesTrueTypeVariation() const { return trueType && (!isDefault() || currentNamedGrid); }
    bool changesOpticalAxis(double size) const { return hasOpticalAxis && opticalValue(size) != initial; }
    bool needsNamedGrid(bool fullNamedGrid) const {
        // Faces without an optical size axis keep the same outline grid through hinting.
        return trueType && !namedCoordinates.empty() && (fullNamedGrid || !hasOpticalAxis);
    }
    std::span<const FT_Fixed> blendCoordinates(bool explicitCoordinate) const {
        // An optical face opened at its default still uses its component grid
        // when it lacks style attributes. Its normalized coordinates are zero.
        return (usesTrueTypeVariation() || (trueType && hasOpticalAxis && (!automaticFromSize || explicitCoordinate) && namedCoordinates.empty())) ? std::span<const FT_Fixed>(normalized) : std::span<const FT_Fixed>{};
    }

private:
    FT_Fixed opticalValue(double size) const {
        return hasOpticalAxis && size ? std::clamp(FT_Fixed(std::round(size * 65536)), minimum, maximum) : initial;
    }

    static FT_Fixed onAxisGrid(FT_Fixed value) { return (value + 2) & ~FT_Fixed(3); }

    static FT_Fixed namedDesignValue(FT_Fixed value) {
        const auto decimals = std::int64_t(value) * 10000 / 65536;
        return FT_Fixed(decimals * 65536 / 10000);
    }

    static FT_Fixed normalizedAxis(FT_Fixed value, FT_Fixed low, FT_Fixed center, FT_Fixed high) {
        if (low > center || center > high) return 0;
        value = std::clamp(value, low, high);
        const auto delta = std::int64_t(value) - center;
        if (delta == 0) return 0;
        const auto span = delta < 0 ? std::int64_t(center) - low : std::int64_t(high) - center;
        return FT_Fixed(delta * 65536 / span);
    }

    using AxisMap = std::vector<std::pair<FT_Fixed, FT_Fixed>>;

    bool loadAxisMaps(FT_Face face, std::size_t axes) {
        constexpr auto tag = FT_MAKE_TAG('a', 'v', 'a', 'r');
        FT_ULong length = 0;
        if (FT_Load_Sfnt_Table(face, tag, 0, nullptr, &length))
            return true;
        std::array<FT_Byte, 8> header{};
        FT_ULong headerSize = header.size();
        if (length < header.size() || FT_Load_Sfnt_Table(face, tag, 0, header.data(), &headerSize) ||
            header[0] || header[1] != 1 || header[2] || header[3] ||
            std::size_t(header[6] * 256 + header[7]) != axes)
            return false;
        // Each axis has a 16-bit count followed by four bytes per map entry.
        if (length - header.size() > axes * (2 + 4 * std::size_t(UINT16_MAX))) return false;
        length -= header.size();
        std::vector<FT_Byte> bytes(length);
        if (bytes.empty() || FT_Load_Sfnt_Table(face, tag, header.size(), bytes.data(), &length))
            return false;
        std::size_t offset = 0;
        const auto read16 = [&] {
            const auto value = std::uint16_t(bytes[offset] * 256 + bytes[offset + 1]);
            offset += 2;
            return value;
        };
        std::vector<AxisMap> maps(axes);
        for (auto &map : maps) {
            if (bytes.size() - offset < 2) return false;
            const auto count = read16();
            if (count > (bytes.size() - offset) / 4) return false;
            map.reserve(count);
            for (unsigned j = 0; j < count; ++j) {
                const auto from = FT_Fixed(std::bit_cast<std::int16_t>(read16())) * 4;
                const auto to = FT_Fixed(std::bit_cast<std::int16_t>(read16())) * 4;
                if (from < -65536 || from > 65536 || to < -65536 || to > 65536 ||
                    (!map.empty() && (from <= map.back().first || to < map.back().second))) return false;
                map.emplace_back(from, to);
            }
        }
        axisMaps = std::move(maps);
        return true;
    }

    FT_Fixed remapAxis(std::size_t axis, FT_Fixed value) const {
        if (axisMaps.empty() || value == 0) return value;
        const auto &map = axisMaps[axis];
        const auto upper = std::ranges::lower_bound(map, value, {}, &AxisMap::value_type::first);
        if (upper == map.begin() || upper == map.end()) return value;
        const auto &[from, to] = *upper;
        const auto &[previousFrom, previousTo] = *(upper - 1);
        // The segment interpolation truncates in 16.16. Round to 2.14 after remapping.
        const auto scaled = std::int64_t(value - previousFrom) * (to - previousTo);
        return previousTo + FT_Fixed(scaled / (from - previousFrom));
    }

    std::vector<FT_Fixed> coordinates, normalized, namedCoordinates;
    std::vector<AxisMap> axisMaps;
    std::size_t index{};
    FT_Fixed minimum{}, maximum{}, axisDefault{}, initial{}, current{};
    OpticalAxisPrecision currentPrecision{};
    bool trueType{}, automaticFromSize{}, hasOpticalAxis{}, currentNamedGrid{};
};

} // namespace contour_scan::detail
