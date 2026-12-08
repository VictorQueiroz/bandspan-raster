#pragma once

#include "contour_scan.hpp"
#include <array>
#include <optional>
#include <vector>

namespace contour_scan {

inline constexpr double maxGlyphPixels = 512;
inline constexpr int maxFontBytes = 16 * 1024 * 1024;
enum class Rasterizer {
    Coverage, Reference,
#ifdef CONTOUR_SCAN_COMPARISONS
    Msdf, Stb,
#endif
};

enum class OpticalSizing { Default, Automatic };
enum class GlyphPaint { Outline, Layers, PaletteLayers };
enum class Hinting { Automatic, Vertical, None };
enum class Cff2OutlinePrecision { Fractional, FontUnits };
enum class HintMetadata { Recognized, Descriptor };
enum class DegenerateContour { SuppressGlyph, Preserve };
enum class GlyphWinding { Descriptor, Preserve };
enum class Type1MasterPrecision { Fractional, FontUnits };
enum class OpticalAxisPrecision { Quantized2Dot14, Design16Dot16, Remapped2Dot14, Truncated16Dot16 };
enum class CompositePointRounding { HalfUp, StagedEven, DirectHalfUp, DirectHalfAway };
enum class OutlineCompositing { Automatic, SourceOver, Maximum };
enum class LegacyLayerCoverage { Vector, Scanline, FixedTrapezoids, PackedRectangles };
enum class ColorClipBounds { Declared, Inferred };
enum class PaintClipRounding { Truncate, Nearest, TruncateAll };
enum class PaintClipSupport { Coverage, Bounds };
enum class PaintClipOrder { TouchingViewportFirst, PathMasksFirst, TouchingMasksNearest, NestedMasksNearest };
enum class PaintRectangularClip { PackedLeadingRow, AreaMask, PackedOppositeRuns };
enum class PaintPackedBounds { IndependentEdges, IncludedSpan };
enum class PaintSolidCoverage { Packed, Analytic };
enum class PaintSolidOpacity { BeforeCoverage, AfterCoverage };
enum class PaintGroupViewport { ExcludedEdges, IncludedSpan, DeviceEdges };
enum class PaintReferenceViewportRounding { ClipProduct, Nearest };
enum class PaintLayerCompositing { Shared, Isolated };
enum class PaintCompositeClipping { Group, Operands };
enum class PaintViewportCoverage { Quantized, Analytic };
enum class PaintInferredViewport { CompleteBounds, NonemptyBounds };
enum class PaintDeclaredViewport { PerPaint, LayerGroup };
enum class PaintPathCoverage { FixedSlope, Scanline, FixedTrapezoids };
enum class PaintPathEdges { PolygonUnion, OriginalWinding, BoundaryCorrections };
enum class PaintSolidPathEvents { OpeningSpans, SourceOrdered };
enum class PaintPathGrid { Device, Local };
enum class PaintLinearExtent { CoveredTiles, Extended };
enum class PaintGradientSampling { Continuous, SampledPad };
enum class SvgEdgeQuantization { Nearest, Legacy };
enum class SvgPathCoverage { FixedTrapezoids, Geometric };
enum class SvgShapeOpacity { BeforeCoverage, AfterCoverage };

using GradientDitherTable = std::array<std::uint8_t, 256>;

struct RasterizationOptions {
    OpticalSizing opticalSizing = OpticalSizing::Automatic;
    GlyphPaint glyphPaint = GlyphPaint::Layers;
    Cff2OutlinePrecision cff2OutlinePrecision = Cff2OutlinePrecision::Fractional;
    Hinting hinting = Hinting::Automatic;
    HintMetadata hintMetadata = HintMetadata::Descriptor;
    DegenerateContour degenerateContour = DegenerateContour::SuppressGlyph;
    Type1MasterPrecision type1MasterPrecision = Type1MasterPrecision::Fractional;
    OpticalAxisPrecision opticalAxisPrecision = OpticalAxisPrecision::Truncated16Dot16;
    OutlineCompositing outlineCompositing = OutlineCompositing::Automatic;
    LegacyLayerCoverage legacyLayerCoverage = LegacyLayerCoverage::PackedRectangles;
    CollinearVertices collinearVertices = CollinearVertices::TrackClosingVerticalRuns;
    ColorClipBounds colorClipBounds = ColorClipBounds::Declared;
    PaintClipRounding paintClipRounding = PaintClipRounding::Truncate;
    CompositePointRounding compositePointRounding = CompositePointRounding::DirectHalfAway;
    PaintClipSupport paintClipSupport = PaintClipSupport::Coverage;
    PaintClipOrder paintClipOrder = PaintClipOrder::NestedMasksNearest;
    PaintRectangularClip paintRectangularClip = PaintRectangularClip::PackedOppositeRuns;
    PaintPackedBounds paintPackedBounds = PaintPackedBounds::IndependentEdges;
    PaintSolidCoverage paintSolidCoverage = PaintSolidCoverage::Packed;
    PaintGroupViewport paintGroupViewport = PaintGroupViewport::DeviceEdges;
    PaintReferenceViewportRounding paintReferenceViewportRounding = PaintReferenceViewportRounding::ClipProduct;
    PaintLayerCompositing paintLayerCompositing = PaintLayerCompositing::Shared;
    PaintCompositeClipping paintCompositeClipping = PaintCompositeClipping::Group;
    PaintViewportCoverage paintViewportCoverage = PaintViewportCoverage::Quantized;
    PaintInferredViewport paintInferredViewport = PaintInferredViewport::CompleteBounds;
    SvgEdgeQuantization svgEdgeQuantization = SvgEdgeQuantization::Nearest;
    PaintLinearExtent paintLinearExtent = PaintLinearExtent::CoveredTiles;
    PaintGradientSampling paintGradientSampling = PaintGradientSampling::SampledPad;
    PaintDeclaredViewport paintDeclaredViewport = PaintDeclaredViewport::PerPaint;
    PaintPathCoverage paintPathCoverage = PaintPathCoverage::FixedTrapezoids;
    PaintPathEdges paintPathEdges = PaintPathEdges::BoundaryCorrections;
    PaintSolidPathEvents paintSolidPathEvents = PaintSolidPathEvents::SourceOrdered;
    PaintPathGrid paintPathGrid = PaintPathGrid::Device;
    SvgPathCoverage svgPathCoverage = SvgPathCoverage::FixedTrapezoids;
    SvgShapeOpacity svgShapeOpacity = SvgShapeOpacity::AfterCoverage;
    GlyphWinding glyphWinding = GlyphWinding::Descriptor;
    PaintSolidOpacity paintSolidOpacity = PaintSolidOpacity::AfterCoverage;
    // Row-major 16 x 16 thresholds. Empty selects the measured reference table.
    std::optional<GradientDitherTable> gradientDither;
    bool operator==(const RasterizationOptions &) const = default;
};

struct Glyph {
    std::uint32_t id = 0;
    double advanceEm = 0;
};

struct InstanceHintDescriptor {
    int pixels;
    double horizontalStem; // Font design units.
    std::uint32_t lowerGlyph, capGlyph;
};

class Font {
public:
    Font();
    ~Font();
    Font(const Font &) = delete;
    Font &operator=(const Font &) = delete;

    bool load(std::vector<std::uint8_t> bytes);
    // The indexed loader also accepts faces without a Unicode charmap for positioned glyphs.
    bool load(std::vector<std::uint8_t> bytes, long faceIndex);
    // Supply automatic hint inputs for the loaded instance at one device size.
    // A new font load clears the descriptor.
    bool setInstanceHintDescriptor(std::optional<InstanceHintDescriptor> descriptor);
    void setRasterizationOptions(RasterizationOptions options);
    Glyph glyph(std::uint32_t codePoint);
    std::uint32_t sampleCharacter(std::uint32_t after) const;
    // pixels specifies device-space geometry. By default it also selects the optical size.
    bool draw(Surface surface, std::uint32_t glyphId, double pixels,
              double x, double baseline, Rasterizer rasterizer = Rasterizer::Coverage);
    // Override the optical axis when geometry is already in device pixels.
    bool draw(Surface surface, std::uint32_t glyphId, double pixels,
              double x, double baseline, Rasterizer rasterizer, double opticalSize);
    // Keep the logical geometry and backing scale distinct through paint transforms.
    bool drawScaled(Surface surface, std::uint32_t glyphId, double logicalSize, double displayScale,
                    double x, double baseline, Rasterizer rasterizer = Rasterizer::Coverage,
                    std::optional<double> opticalSize = std::nullopt);
private:
    bool draw(Surface surface, std::uint32_t glyphId, double pixels, double x, double baseline,
              Rasterizer rasterizer, std::optional<double> opticalSize, double logicalSize, double displayScale);
    bool loadFace(std::vector<std::uint8_t> bytes, long faceIndex, bool requireUnicode);
    struct State;
    State *state;
};

} // namespace contour_scan
