#include "font.hpp"
#include "color-coverage.hpp"
#include "cff2-outline.hpp"
#include "cff-winding.hpp"
#include "glyph-blend.hpp"
#include "optical-size.hpp"
#include "true-type-outline.hpp"
#include "type1-master-outline.hpp"
#ifdef CONTOUR_SCAN_COMPARISONS
#include "comparisons.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace contour_scan {
namespace {

struct MaskKey {
    std::uint32_t glyph{};
    double pixels{}, opticalSize{};
    int xPhase{}, yPhase{};
    bool variableOutline{};
    bool operator==(const MaskKey &) const = default;
};

struct MaskSlot {
    MaskKey key;
    detail::GlyphMask mask;
};

struct PhaseCounts { int x, y; };

PhaseCounts phasesForSize(int size) {
    if (size >= 6 && size <= 24) {
        if (size <= 8) return {5, 2};
        if (size <= 11) return {4, 1};
        if (size <= 16) return {3, 1};
        return {2, 1};
    }
    return {std::min(5, int(std::ceil(1.0 / (size * 0.03)))),
            std::min(5, int(std::ceil(1.0 / (size * 0.12))))};
}

} // namespace

struct Font::State {
    FT_Library library{};
    FT_Face face{};
    std::vector<std::uint8_t> bytes;
    detail::HintMetrics hint;
    detail::HintMetrics namedHint;
    std::optional<detail::HintMetrics> type1Hint;
    detail::HintMetrics opticalHint;
    detail::HintMetrics opticalNamedHint;
    std::optional<InstanceHintDescriptor> instanceHint;
    std::optional<detail::HintMetrics> instanceHintMetrics;
    double opticalHintSize{};
    double cffMatrixScale = 1;
    detail::OpticalSize opticalSize;
    detail::TrueTypeOutline trueTypeOutline;
    detail::Cff2Outline cff2Outline;
    detail::Type1MasterOutline type1MasterOutline;
    bool variableTrueType{};
    bool cffWinding{};
    RasterizationOptions options;
    bool combineGlyphMasks{};
    std::array<MaskSlot, 256> masks;

    void refreshNamedHint(bool descriptor) {
        const bool useInstanceHeights = opticalSize.needsNamedGrid(false) && !detail::defaultHintInstance(face);
        namedHint = detail::hintMetrics(face, true, useInstanceHeights, descriptor);
        type1Hint = type1MasterOutline.prepareHint(face, namedHint);
    }

#ifdef CONTOUR_SCAN_COMPARISONS
    detail::Comparisons comparisons;
#endif
};

Font::Font() : state(new State) {
    FT_Init_FreeType(&state->library);
}

Font::~Font() {
    if (state->face) FT_Done_Face(state->face);
    if (state->library) FT_Done_FreeType(state->library);
    delete state;
}

bool Font::load(std::vector<std::uint8_t> bytes) {
    if (bytes.size() > maxFontBytes)
        return false;
    return loadFace(std::move(bytes), 0, true);
}

bool Font::load(std::vector<std::uint8_t> bytes, long faceIndex) {
    return loadFace(std::move(bytes), faceIndex, false);
}

bool Font::loadFace(std::vector<std::uint8_t> bytes, long faceIndex, bool requireUnicode) {
    if (bytes.empty() || bytes.size() > static_cast<std::size_t>(std::numeric_limits<FT_Long>::max()) ||
        faceIndex < 0 || !state->library)
        return false;
    FT_Face next{};
    if (FT_New_Memory_Face(state->library, bytes.data(), FT_Long(bytes.size()), faceIndex, &next))
        return false;
    if (!FT_IS_SCALABLE(next) || !next->units_per_EM ||
        (FT_Select_Charmap(next, FT_ENCODING_UNICODE) && requireUnicode)) {
        FT_Done_Face(next);
        return false;
    }
    if (state->face) FT_Done_Face(state->face);
    state->masks = {};
    state->face = next;
    state->bytes = std::move(bytes);
    state->opticalSize.load(state->library, next);
    state->trueTypeOutline.load(next, state->opticalSize.interpolatesTrueType());
    state->cff2Outline.load(next);
    state->type1MasterOutline.load(next);
    FT_ULong glyfLength = 0;
    state->variableTrueType = FT_HAS_MULTIPLE_MASTERS(next) &&
        !FT_Load_Sfnt_Table(next, FT_MAKE_TAG('g', 'l', 'y', 'f'), 0, nullptr, &glyfLength) && glyfLength != 0;
    FT_ULong cffLength = 0;
    state->cffWinding = !FT_Load_Sfnt_Table(next, FT_MAKE_TAG('C', 'F', 'F', ' '), 0, nullptr, &cffLength) && cffLength != 0;
    state->hint = detail::hintMetrics(next);
    state->refreshNamedHint(state->options.hintMetadata == HintMetadata::Descriptor);
    state->instanceHint.reset();
    state->instanceHintMetrics.reset();
    state->opticalHintSize = 0;
    state->cffMatrixScale = state->options.hintMetadata == HintMetadata::Descriptor ? detail::cff::matrixScale(next) : 1;
    state->combineGlyphMasks = detail::supportsConnectedLanguage(next);
#ifdef CONTOUR_SCAN_COMPARISONS
    state->comparisons = {};
#endif
    return true;
}

bool Font::setInstanceHintDescriptor(std::optional<InstanceHintDescriptor> descriptor) {
    if (descriptor) {
        const auto face = state->face;
        const auto &hint = *descriptor;
        if (!face || !FT_IS_NAMED_INSTANCE(face) || !state->opticalSize.interpolatesTrueType() ||
            hint.pixels < 7 || hint.pixels > 18 || !std::isfinite(hint.horizontalStem) ||
            hint.horizontalStem < 0 || hint.horizontalStem > face->units_per_EM ||
            hint.lowerGlyph >= std::uint64_t(face->num_glyphs) || hint.capGlyph >= std::uint64_t(face->num_glyphs))
            return false;
    }
    state->masks = {};
    state->instanceHint = descriptor;
    state->instanceHintMetrics.reset();
    return true;
}

void Font::setRasterizationOptions(RasterizationOptions options) {
    if (state->options == options) return;
    if (state->options.hintMetadata != options.hintMetadata && state->face) {
        const bool descriptor = options.hintMetadata == HintMetadata::Descriptor;
        state->cffMatrixScale = descriptor ? detail::cff::matrixScale(state->face) : 1;
        if (state->opticalSize.select(state->face, 0, options.opticalAxisPrecision)) {
            state->refreshNamedHint(descriptor);
        }
    }
    if (state->options.opticalAxisPrecision != options.opticalAxisPrecision ||
        state->options.hintMetadata != options.hintMetadata) {
        state->opticalHintSize = 0;
        state->instanceHintMetrics.reset();
    }
    state->masks = {};
    state->options = options;
}

Glyph Font::glyph(std::uint32_t codePoint) {
    auto face = state->face;
    if (!face || !state->opticalSize.select(face, 0, state->options.opticalAxisPrecision))
        return {};
    const auto id = FT_Get_Char_Index(face, codePoint);
    if (!id) return {};
    if (FT_Load_Glyph(face, id, FT_LOAD_NO_SCALE | FT_LOAD_NO_BITMAP | FT_LOAD_IGNORE_TRANSFORM)) {
        if (!FT_IS_NAMED_INSTANCE(face)) {
            if (const auto advance = state->trueTypeOutline.advance(id))
                return {id, double(*advance) / face->units_per_EM};
        }
        return {};
    }
    return {id, double(face->glyph->metrics.horiAdvance) / face->units_per_EM};
}

std::uint32_t Font::sampleCharacter(std::uint32_t after) const {
    if (!state->face)
        return 0;
    FT_UInt id{};
    return FT_Get_Next_Char(state->face, after, &id);
}

bool Font::draw(Surface surface, std::uint32_t glyphId, double pixels,
                double x, double baseline, Rasterizer rasterizer) {
    return draw(surface, glyphId, pixels, x, baseline, rasterizer, std::nullopt, pixels, 1.);
}

bool Font::draw(Surface surface, std::uint32_t glyphId, double pixels,
                double x, double baseline, Rasterizer rasterizer, double opticalSize) {
    return draw(surface, glyphId, pixels, x, baseline, rasterizer, opticalSize, pixels, 1.);
}

bool Font::drawScaled(Surface surface, std::uint32_t glyphId, double logicalSize, double displayScale,
                      double x, double baseline, Rasterizer rasterizer, std::optional<double> opticalSize) {
    if (!std::isfinite(logicalSize) || logicalSize < 1 || logicalSize > maxGlyphPixels ||
        !std::isfinite(displayScale) || displayScale <= 0)
        return false;
    return draw(surface, glyphId, logicalSize * displayScale, x, baseline, rasterizer,
                opticalSize, logicalSize, displayScale);
}

bool Font::draw(Surface surface, std::uint32_t glyphId, double pixels, double x, double baseline,
                Rasterizer rasterizer, std::optional<double> requestedOpticalSize, double logicalSize, double displayScale) {
    auto face = state->face;
    const auto [alpha, width, height] = surface;
    const double opticalSize = requestedOpticalSize.value_or(state->opticalSize.automaticCoordinate(logicalSize));
    if (!face || glyphId >= std::uint32_t(face->num_glyphs) || width < 1 || width > 16384 ||
        height < 1 || height > 4096 || alpha.size() != std::size_t(width) * height ||
        !std::isfinite(pixels) || pixels < 1 || pixels > maxGlyphPixels ||
        (requestedOpticalSize && (!std::isfinite(opticalSize) || opticalSize < 1 || opticalSize > maxGlyphPixels)) || !std::isfinite(x) || !std::isfinite(baseline) ||
        std::abs(x) > 32768 || std::abs(baseline) > 32768)
        return false;

    constexpr auto flags = FT_LOAD_NO_BITMAP | FT_LOAD_NO_HINTING | FT_LOAD_NO_SVG;
    FT_Set_Transform(face, nullptr, nullptr);
    const int ppem = int(std::round(pixels));
    constexpr double bias = .001;
    const auto phases = phasesForSize(ppem);
    const double deviceX = x + bias;
    const int left = int(std::floor(deviceX));
    const int bottom = int(std::ceil(baseline - bias));
    const int yPhase = int((bottom - baseline + bias) * phases.y);
    const bool coverage = rasterizer == Rasterizer::Coverage;
    const bool autoOpticalSize = coverage &&
        state->options.opticalSizing == OpticalSizing::Automatic;
    const bool automaticHint = state->options.hinting == Hinting::Automatic;
    const bool hintSize = pixels >= 7 && pixels <= 18 && (!automaticHint || pixels == ppem);
    const bool usesInstanceHint = autoOpticalSize && automaticHint && hintSize && yPhase == 0 &&
        state->options.hintMetadata == HintMetadata::Descriptor && state->instanceHint &&
        state->instanceHint->pixels == pixels && !state->opticalSize.changesOpticalAxis(opticalSize);
    // A hinted optical face can retain its initial named coordinates.
    const bool usesNamedHint = !usesInstanceHint && automaticHint && hintSize && yPhase == 0 &&
        !state->namedHint.missingReference && !state->opticalSize.changesOpticalAxis(opticalSize);
    // An unhinted fractional vertical phase uses the full named coordinates even when optical size is clamped.
    const bool fullNamedGrid = yPhase != 0 || usesInstanceHint || (!usesNamedHint && phases.y == 1) ||
        (automaticHint && hintSize && yPhase == 0 && state->namedHint.missingReference);
    const bool useNamedGrid = autoOpticalSize &&
        state->options.opticalAxisPrecision == OpticalAxisPrecision::Truncated16Dot16 &&
        state->opticalSize.needsNamedGrid(fullNamedGrid);
    if (!state->opticalSize.select(face, autoOpticalSize ? opticalSize : 0, state->options.opticalAxisPrecision, useNamedGrid))
        return false;
#ifdef CONTOUR_SCAN_COMPARISONS
    if (rasterizer == Rasterizer::Msdf || rasterizer == Rasterizer::Stb)
        return state->comparisons.draw(face, surface, glyphId, pixels, x, baseline, rasterizer);
#endif
    if (coverage) {
        const int xPhase = int((deviceX - left) * phases.x);
        const auto upem = face->units_per_EM;
        detail::OutlinePlacement outlinePlacement;
        outlinePlacement.scale = pixels * (1. / (upem * 64));
        outlinePlacement.phaseX = double(xPhase) / phases.x;
        outlinePlacement.phaseY = double(yPhase) / phases.y;
        // The grayscale glyph path only applies automatic hinting at vertical phase zero.
        const bool useHint = automaticHint ? yPhase == 0 : state->options.hinting == Hinting::Vertical;
        if (usesInstanceHint) {
            if (!state->instanceHintMetrics)
                state->instanceHintMetrics = detail::hintMetrics(face, true, useNamedGrid, true, &*state->instanceHint);
            outlinePlacement.hint = detail::verticalHint(*state->instanceHintMetrics, upem, ppem, true);
        } else if (useHint && hintSize) {
            const bool useDefault = state->opticalSize.isDefault();
            if (!useDefault && state->opticalHintSize != opticalSize) {
                state->opticalHint = detail::hintMetrics(face);
                state->opticalNamedHint = detail::hintMetrics(face, true, state->opticalSize.usesTrueTypeVariation(),
                    state->options.hintMetadata == HintMetadata::Descriptor);
                state->opticalHintSize = opticalSize;
            }
            const bool useType1Hint = state->type1Hint &&
                state->options.type1MasterPrecision == Type1MasterPrecision::Fractional;
            const auto &defaultHint = useType1Hint ? *state->type1Hint : state->namedHint;
            const auto &metrics = automaticHint ? (useDefault ? defaultHint : state->opticalNamedHint)
                : (useDefault ? state->hint : state->opticalHint);
            outlinePlacement.hint = detail::verticalHint(metrics, upem, ppem, automaticHint);
        }
        if (state->options.glyphPaint != GlyphPaint::Outline && FT_HAS_COLOR(face)) {
            if (FT_Set_Char_Size(face, 0, upem * 64, 72, 72))
                return false;
            // Layer painting uses the fractional graphic origin independently of outline phase snapping.
            detail::OutlinePlacement placement;
            placement.scale = outlinePlacement.scale;
            placement.phaseX = x - left;
            placement.phaseY = bottom - baseline;
            const bool usePaletteAlpha = state->options.glyphPaint == GlyphPaint::PaletteLayers;
            if (detail::drawColorLayers(face, surface, glyphId, placement, pixels, logicalSize, displayScale, left, bottom, usePaletteAlpha,
                                        state->trueTypeOutline, state->options) ||
                detail::drawSvgGlyph(face, surface, glyphId, placement, left, bottom,
                                     state->options.svgEdgeQuantization, state->options.svgPathCoverage,
                                     state->options.svgShapeOpacity, state->options.gradientDither))
                return true;
        }
        // Color faces draw each positioned glyph separately, including outline fallbacks.
        const auto compositing = state->options.outlineCompositing;
        const bool combine = compositing == OutlineCompositing::Maximum ||
            (compositing == OutlineCompositing::Automatic && state->combineGlyphMasks &&
                (state->options.glyphPaint == GlyphPaint::Outline || !FT_HAS_COLOR(face)));
        const auto blend = state->opticalSize.blendCoordinates(autoOpticalSize && requestedOpticalSize.has_value());
        detail::GlyphMask *capture = nullptr;
        if (!FT_HAS_COLOR(face)) {
            // Integer placement affects only compositing. Geometry uses the device phases.
            const MaskKey key{glyphId, pixels, opticalSize, xPhase, yPhase, !blend.empty()};
            auto &slot = state->masks[(glyphId + 97u * xPhase + 53u * yPhase) % state->masks.size()];
            if (slot.key == key) {
                if (!slot.mask.alpha.empty()) {
                    slot.mask.composite(alpha.data(), width, height, left, bottom, combine);
                    return true;
                }
                capture = &slot.mask;
            } else {
                // Admit on the second draw so a stream of distinct glyphs needs no mask storage.
                slot.key = key;
                slot.mask.alpha.clear();
            }
        }
        const auto vertices = state->options.collinearVertices;
        const auto makeOutline = [&] {
            detail::Outline outline(/*storeEdges=*/false);
            outline.trackClosingVerticalRuns = vertices == CollinearVertices::TrackClosingVerticalRuns;
            outline.trackVerticalRuns = outline.trackClosingVerticalRuns || vertices == CollinearVertices::TrackVerticalRuns;
            outline.trackVerticalQuadratics = outline.trackVerticalRuns || vertices == CollinearVertices::JoinQuadraticBandEdges;
            return outline;
        };
        auto outline = makeOutline();
        const bool trueTypePrepared = (!FT_IS_NAMED_INSTANCE(face) || useNamedGrid) &&
            state->trueTypeOutline.prepare(outline, glyphId, outlinePlacement, std::nullopt,
                                          blend,
                                          state->options.compositePointRounding, std::nullopt, useNamedGrid,
                                          state->options.degenerateContour, state->options.glyphWinding);
        bool prepared = trueTypePrepared;
        if (!prepared && state->options.cff2OutlinePrecision == Cff2OutlinePrecision::Fractional) {
            outline = makeOutline();
            prepared = state->cff2Outline.prepare(face, glyphId, outlinePlacement, outline);
        }
        if (!prepared && state->type1MasterOutline.available() &&
            state->options.type1MasterPrecision == Type1MasterPrecision::Fractional) {
            outline = makeOutline();
            prepared = state->type1MasterOutline.prepare(face, glyphId, outlinePlacement, outline);
        }
        if (!prepared) {
            outline = makeOutline();
            const bool variableComposite = state->variableTrueType &&
                !FT_Load_Glyph(face, glyphId, flags | FT_LOAD_NO_RECURSE) &&
                face->glyph->format == FT_GLYPH_FORMAT_COMPOSITE;
            if (variableComposite)
                outlinePlacement.scale *= 64;
            outlinePlacement.scale *= state->cffMatrixScale;
            if ((!variableComposite && FT_Set_Char_Size(face, 0, upem * 64, 72, 72)) ||
                FT_Load_Glyph(face, glyphId, flags | (variableComposite ? FT_LOAD_NO_SCALE : 0)) ||
                face->glyph->format != FT_GLYPH_FORMAT_OUTLINE)
                return false;
            auto &source = face->glyph->outline;
            if (state->cffWinding && state->options.glyphWinding == GlyphWinding::Descriptor) {
                if (!detail::decomposeCffWinding(outline, source, outlinePlacement))
                    return false;
            } else if (!detail::decompose(outline, source, outlinePlacement)) {
                return false;
            }
        }
        return detail::draw(outline, alpha.data(), width, height, left, bottom, combine,
                            vertices != CollinearVertices::Remove,
                            vertices == CollinearVertices::JoinBandEdges || outline.trackVerticalQuadratics, capture);
    }

    x = std::round(x * 64) / 64;
    baseline = std::round(baseline * 64) / 64;
    const int freeTypeLeft = int(std::floor(x)), freeTypeBottom = int(std::ceil(baseline));
    const double phaseX = x - freeTypeLeft, phaseY = freeTypeBottom - baseline;
    FT_Vector offset{FT_Pos(phaseX * 64), FT_Pos(phaseY * 64)};
    if (FT_Set_Char_Size(face, 0, FT_F26Dot6(std::round(pixels * 64)), 72, 72))
        return false;
    FT_Set_Transform(face, nullptr, &offset);
    if (FT_Load_Glyph(face, glyphId, flags) || face->glyph->format != FT_GLYPH_FORMAT_OUTLINE ||
        FT_Render_Glyph(face->glyph, FT_RENDER_MODE_NORMAL))
        return false;
    const auto &bitmap = face->glyph->bitmap;
    if (!bitmap.width || !bitmap.rows)
        return true;
    if (bitmap.pixel_mode != FT_PIXEL_MODE_GRAY)
        return false;
    const int x0 = freeTypeLeft + face->glyph->bitmap_left, y0 = freeTypeBottom - face->glyph->bitmap_top;
    const int pitch = std::abs(bitmap.pitch);
    for (int y = std::max(0, -y0); y < std::min(int(bitmap.rows), height - y0); ++y) {
        const auto *source = bitmap.buffer + pitch * (bitmap.pitch < 0 ? int(bitmap.rows) - 1 - y : y);
        auto *row = alpha.data() + (y + y0) * width;
        for (int x = std::max(0, -x0); x < std::min(int(bitmap.width), width - x0); ++x) {
            const auto ink = source[x];
            auto &value = row[x + x0];
            value = ink + value * (255 - ink) / 255;
        }
    }
    return true;
}

} // namespace contour_scan
