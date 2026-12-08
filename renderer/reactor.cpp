#include "font.hpp"
#include "spectrum-dither.hpp"

#include <algorithm>
#include <utility>

#define EXPORT(name) extern "C" __attribute__((export_name(name)))

namespace {
contour_scan::Font font;
std::vector<std::uint8_t> pending;
std::vector<std::uint8_t> canvas;
contour_scan::Glyph metric;
contour_scan::RasterizationOptions rasterization;
int width, height;
}

// Fixed-size staging buffer for a synchronous upload from JavaScript.
namespace { contour_scan::GradientDitherTable pendingDither; }
EXPORT("dither_input") std::uint8_t* dither_input() { return pendingDither.data(); }
EXPORT("dither_apply") void dither_apply(int enabled) {
    if (enabled) rasterization.gradientDither = pendingDither;
    else rasterization.gradientDither.reset();
    font.setRasterizationOptions(rasterization);
}

EXPORT("dither_spectrum") void dither_spectrum() {
    rasterization.gradientDither = contour_scan::spectrumDither;
    font.setRasterizationOptions(rasterization);
}

EXPORT("font_input") std::uint8_t *font_input(int bytes) {
    if (bytes <= 0 || bytes > contour_scan::maxFontBytes) return nullptr;
    pending.resize(bytes);
    return pending.data();
}
EXPORT("font_open") int font_open() { return font.load(std::exchange(pending, {})); }
EXPORT("raster_hint_metadata") void raster_hint_metadata(int descriptorFields) {
    using contour_scan::HintMetadata;
    rasterization.hintMetadata = descriptorFields ? HintMetadata::Descriptor : HintMetadata::Recognized;
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_precision") void raster_precision(int fractionalCff2, int independentPackedEdges) {
    using namespace contour_scan;
    rasterization.cff2OutlinePrecision = fractionalCff2 ? Cff2OutlinePrecision::Fractional : Cff2OutlinePrecision::FontUnits;
    rasterization.paintPackedBounds = independentPackedEdges ? PaintPackedBounds::IndependentEdges : PaintPackedBounds::IncludedSpan;
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_svg_opacity") void raster_svg_opacity(int afterCoverage) {
    using contour_scan::SvgShapeOpacity;
    rasterization.svgShapeOpacity = afterCoverage ? SvgShapeOpacity::AfterCoverage : SvgShapeOpacity::BeforeCoverage;
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_degenerate_contour") void raster_degenerate_contour(int preserve) {
    using contour_scan::DegenerateContour;
    rasterization.degenerateContour = preserve ? DegenerateContour::Preserve : DegenerateContour::SuppressGlyph;
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_glyph_winding") void raster_glyph_winding(int preserve) {
    using contour_scan::GlyphWinding;
    rasterization.glyphWinding = preserve ? GlyphWinding::Preserve : GlyphWinding::Descriptor;
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_colr_solid_opacity") void raster_colr_solid_opacity(int afterCoverage) {
    using contour_scan::PaintSolidOpacity;
    rasterization.paintSolidOpacity = afterCoverage ? PaintSolidOpacity::AfterCoverage : PaintSolidOpacity::BeforeCoverage;
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_options") void raster_options(int opticalSizing, int colorLayers, int hinting) {
    using namespace contour_scan;
    if (hinting < 0 || hinting > int(Hinting::None))
        return;
    rasterization.opticalSizing = opticalSizing ? OpticalSizing::Automatic : OpticalSizing::Default;
    rasterization.glyphPaint = colorLayers ? GlyphPaint::Layers : GlyphPaint::Outline;
    rasterization.hinting = static_cast<Hinting>(hinting);
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_techniques") void raster_techniques(int opticalPrecision, int compositing,
                                                    int layerCoverage, int collinearVertices, int clipBounds,
                                                    int fixedLayerCoverage, int packedRectangles) {
    using namespace contour_scan;
    if (opticalPrecision < 0 || opticalPrecision > int(OpticalAxisPrecision::Design16Dot16) ||
        compositing < 0 || compositing > int(OutlineCompositing::Maximum) ||
        layerCoverage < 0 || layerCoverage > int(LegacyLayerCoverage::Scanline) ||
        collinearVertices < 0 || collinearVertices > int(CollinearVertices::Remove) ||
        clipBounds < 0 || clipBounds > int(ColorClipBounds::Inferred) ||
        fixedLayerCoverage < 0 || fixedLayerCoverage > 1 || packedRectangles < 0 || packedRectangles > 1)
        return;
    rasterization.opticalAxisPrecision = static_cast<OpticalAxisPrecision>(opticalPrecision);
    rasterization.outlineCompositing = static_cast<OutlineCompositing>(compositing);
    rasterization.legacyLayerCoverage = fixedLayerCoverage ? LegacyLayerCoverage::FixedTrapezoids
        : static_cast<LegacyLayerCoverage>(layerCoverage);
    if (packedRectangles)
        rasterization.legacyLayerCoverage = LegacyLayerCoverage::PackedRectangles;
    rasterization.collinearVertices = static_cast<CollinearVertices>(collinearVertices);
    rasterization.colorClipBounds = static_cast<ColorClipBounds>(clipBounds);
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_coverage_options") void raster_coverage_options(
    int opticalPrecision, int clipRounding, int collinearVertices, int compositeRounding,
    int trackVerticalRuns, int trackClosingVerticalRuns, int signedCompositeTies) {
    using namespace contour_scan;
    if (opticalPrecision < 0 || opticalPrecision > int(OpticalAxisPrecision::Truncated16Dot16) ||
        clipRounding < 0 || clipRounding > int(PaintClipRounding::TruncateAll) ||
        collinearVertices < 0 || collinearVertices > int(CollinearVertices::JoinQuadraticBandEdges) ||
        compositeRounding < 0 || compositeRounding > int(CompositePointRounding::DirectHalfUp) ||
        trackVerticalRuns < 0 || trackVerticalRuns > 1 ||
        trackClosingVerticalRuns < 0 || trackClosingVerticalRuns > 1 ||
        signedCompositeTies < 0 || signedCompositeTies > 1)
        return;
    rasterization.opticalAxisPrecision = static_cast<OpticalAxisPrecision>(opticalPrecision);
    rasterization.paintClipRounding = static_cast<PaintClipRounding>(clipRounding);
    rasterization.collinearVertices = trackVerticalRuns ? CollinearVertices::TrackVerticalRuns
        : static_cast<CollinearVertices>(collinearVertices);
    if (trackClosingVerticalRuns)
        rasterization.collinearVertices = CollinearVertices::TrackClosingVerticalRuns;
    rasterization.compositePointRounding = signedCompositeTies ? CompositePointRounding::DirectHalfAway
        : static_cast<CompositePointRounding>(compositeRounding);
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_paint_options") void raster_paint_options(int support, int composition, int viewport,
                                                         int svgEdges, int groupClipping, int linearExtent,
                                                         int declaredViewport, int pathCoverage, int svgPathCoverage,
                                                         int clipOrder, int pathGrid, int combineTouchingMasks,
                                                         int rectangularClip, int combineNestedMasks) {
    using namespace contour_scan;
    if (support < 0 || support > int(PaintClipSupport::Bounds) ||
        composition < 0 || composition > int(PaintLayerCompositing::Isolated) ||
        viewport < 0 || viewport > int(PaintViewportCoverage::Analytic) ||
        svgEdges < 0 || svgEdges > int(SvgEdgeQuantization::Legacy) ||
        groupClipping < 0 || groupClipping > int(PaintCompositeClipping::Operands) ||
        linearExtent < 0 || linearExtent > int(PaintLinearExtent::Extended) ||
        declaredViewport < 0 || declaredViewport > int(PaintDeclaredViewport::LayerGroup) ||
        pathCoverage < 0 || pathCoverage > int(PaintPathCoverage::FixedTrapezoids) ||
        svgPathCoverage < 0 || svgPathCoverage > int(SvgPathCoverage::Geometric) ||
        clipOrder < 0 || clipOrder > int(PaintClipOrder::PathMasksFirst) ||
        pathGrid < 0 || pathGrid > int(PaintPathGrid::Local) ||
        combineTouchingMasks < 0 || combineTouchingMasks > 1 ||
        rectangularClip < 0 || rectangularClip > int(PaintRectangularClip::AreaMask) ||
        combineNestedMasks < 0 || combineNestedMasks > 1)
        return;
    rasterization.paintClipSupport = static_cast<PaintClipSupport>(support);
    rasterization.paintLayerCompositing = static_cast<PaintLayerCompositing>(composition);
    rasterization.paintViewportCoverage = static_cast<PaintViewportCoverage>(viewport);
    rasterization.svgEdgeQuantization = static_cast<SvgEdgeQuantization>(svgEdges);
    rasterization.paintCompositeClipping = static_cast<PaintCompositeClipping>(groupClipping);
    rasterization.paintLinearExtent = static_cast<PaintLinearExtent>(linearExtent);
    rasterization.paintDeclaredViewport = static_cast<PaintDeclaredViewport>(declaredViewport);
    rasterization.paintPathCoverage = static_cast<PaintPathCoverage>(pathCoverage);
    rasterization.svgPathCoverage = static_cast<SvgPathCoverage>(svgPathCoverage);
    rasterization.paintClipOrder = combineNestedMasks ? PaintClipOrder::NestedMasksNearest
        : combineTouchingMasks ? PaintClipOrder::TouchingMasksNearest
        : static_cast<PaintClipOrder>(clipOrder);
    rasterization.paintPathGrid = static_cast<PaintPathGrid>(pathGrid);
    rasterization.paintRectangularClip = static_cast<PaintRectangularClip>(rectangularClip);
    font.setRasterizationOptions(rasterization);
}
EXPORT("raster_paint_stages") void raster_paint_stages(int solidCoverage, int groupViewport, int referenceRounding,
                                                      int deviceEdges, int pathEdges, int oppositeRuns, int gradientSampling,
                                                      int solidPathEvents, int inferredViewport) {
    using namespace contour_scan;
    if (solidCoverage < 0 || solidCoverage > int(PaintSolidCoverage::Analytic) ||
        groupViewport < 0 || groupViewport > int(PaintGroupViewport::IncludedSpan) ||
        referenceRounding < 0 || referenceRounding > int(PaintReferenceViewportRounding::Nearest) ||
        deviceEdges < 0 || deviceEdges > 1 || pathEdges < 0 || pathEdges > int(PaintPathEdges::BoundaryCorrections) ||
        oppositeRuns < 0 || oppositeRuns > 1 ||
        gradientSampling < 0 || gradientSampling > int(PaintGradientSampling::SampledPad) ||
        solidPathEvents < 0 || solidPathEvents > int(PaintSolidPathEvents::SourceOrdered) ||
        inferredViewport < 0 || inferredViewport > int(PaintInferredViewport::NonemptyBounds))
        return;
    rasterization.paintSolidCoverage = static_cast<PaintSolidCoverage>(solidCoverage);
    rasterization.paintGroupViewport = deviceEdges ? PaintGroupViewport::DeviceEdges
        : static_cast<PaintGroupViewport>(groupViewport);
    rasterization.paintReferenceViewportRounding = static_cast<PaintReferenceViewportRounding>(referenceRounding);
    rasterization.paintPathEdges = static_cast<PaintPathEdges>(pathEdges);
    rasterization.paintGradientSampling = static_cast<PaintGradientSampling>(gradientSampling);
    rasterization.paintSolidPathEvents = static_cast<PaintSolidPathEvents>(solidPathEvents);
    rasterization.paintInferredViewport = static_cast<PaintInferredViewport>(inferredViewport);
    if (rasterization.paintRectangularClip != PaintRectangularClip::AreaMask)
        rasterization.paintRectangularClip = oppositeRuns ? PaintRectangularClip::PackedOppositeRuns
            : PaintRectangularClip::PackedLeadingRow;
    font.setRasterizationOptions(rasterization);
}
EXPORT("glyph_for") std::uint32_t glyph_for(std::uint32_t codePoint) {
    metric = font.glyph(codePoint);
    return metric.id;
}
EXPORT("advance_em") double advance_em() { return metric.advanceEm; }
EXPORT("sample_character") std::uint32_t sample_character(std::uint32_t after) {
    return font.sampleCharacter(after);
}
#ifdef CONTOUR_SCAN_COMPARISONS
EXPORT("has_comparisons") int has_comparisons() { return true; }
#endif
EXPORT("begin_canvas") std::uint8_t *begin_canvas(int w, int h) {
    if (w < 1 || w > 16384 || h < 1 || h > 4096 || w * h > 16 * 1024 * 1024) return nullptr;
    width = w;
    height = h;
    canvas.resize(w * h);
    std::fill(canvas.begin(), canvas.end(), 0);
    return canvas.data();
}
EXPORT("draw_glyph_with_optical_size")
int draw_glyph_with_optical_size(std::uint32_t id, double pixels, double x, double baseline,
                                 int reference, double opticalSize) {
#ifdef CONTOUR_SCAN_COMPARISONS
    if (reference < 0 || reference > int(contour_scan::Rasterizer::Stb))
        return false;
    return font.draw({canvas, width, height}, id, pixels, x, baseline,
        static_cast<contour_scan::Rasterizer>(reference), opticalSize);
#else
    return font.draw({canvas, width, height}, id, pixels, x, baseline,
        reference ? contour_scan::Rasterizer::Reference : contour_scan::Rasterizer::Coverage, opticalSize);
#endif
}
EXPORT("draw_scaled_glyph")
int draw_scaled_glyph(std::uint32_t id, double logicalSize, double displayScale,
                      double x, double baseline, int reference, double opticalSize) {
#ifdef CONTOUR_SCAN_COMPARISONS
    if (reference < 0 || reference > int(contour_scan::Rasterizer::Stb))
        return false;
    const auto method = static_cast<contour_scan::Rasterizer>(reference);
#else
    const auto method = reference ? contour_scan::Rasterizer::Reference : contour_scan::Rasterizer::Coverage;
#endif
    return font.drawScaled({canvas, width, height}, id, logicalSize, displayScale, x, baseline, method, opticalSize);
}
EXPORT("draw_scaled_glyph_auto")
int draw_scaled_glyph_auto(std::uint32_t id, double logicalSize, double displayScale,
                      double x, double baseline, int reference) {
#ifdef CONTOUR_SCAN_COMPARISONS
    if (reference < 0 || reference > int(contour_scan::Rasterizer::Stb))
        return false;
    const auto method = static_cast<contour_scan::Rasterizer>(reference);
#else
    const auto method = reference ? contour_scan::Rasterizer::Reference : contour_scan::Rasterizer::Coverage;
#endif
    return font.drawScaled({canvas, width, height}, id, logicalSize, displayScale, x, baseline, method);
}
EXPORT("draw_glyph") int draw_glyph(std::uint32_t id, double pixels, double x, double baseline, int reference) {
    return draw_scaled_glyph_auto(id, pixels, 1., x, baseline, reference);
}
