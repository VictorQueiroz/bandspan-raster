#pragma once

#include "font.hpp"
#include "font-outline.hpp"

namespace contour_scan::detail {

class TrueTypeOutline;

// Renders color paint layers into the alpha surface.
bool drawColorLayers(FT_Face face, Surface surface, FT_UInt glyph, const OutlinePlacement &placement,
                     double deviceSize, double logicalSize, double displayScale, int anchor, int baseline,
                     bool usePaletteAlpha, const TrueTypeOutline &trueType, const RasterizationOptions &options);
bool drawSvgGlyph(FT_Face face, Surface surface, FT_UInt glyph, const OutlinePlacement &placement,
                  int anchor, int baseline, SvgEdgeQuantization edgeQuantization, SvgPathCoverage pathCoverage,
                  SvgShapeOpacity shapeOpacity, const std::optional<GradientDitherTable>& gradientDither);

} // namespace contour_scan::detail
