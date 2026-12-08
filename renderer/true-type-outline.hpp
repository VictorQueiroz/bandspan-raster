#pragma once

#include "font-outline.hpp"
#include "font.hpp"

namespace contour_scan::detail {

class TrueTypeOutline {
public:
    void load(FT_Face face, bool interpolateVariations);
    bool available() const { return face != nullptr; }
    bool isComposite(unsigned glyph) const;
    bool prepare(Outline &outline, unsigned glyph, const OutlinePlacement &placement,
                 std::optional<Affine> transform = std::nullopt, std::span<const FT_Fixed> blend = {},
                 CompositePointRounding rounding = CompositePointRounding::HalfUp,
                 std::optional<Point> deviceOrigin = std::nullopt, bool floatVariationPositions = false,
                 DegenerateContour degenerateContour = DegenerateContour::Preserve,
                 GlyphWinding winding = GlyphWinding::Preserve) const;
    std::optional<unsigned> advance(unsigned glyph) const;

private:
    FT_Face face{};
    bool variable{}, hasHorizontalVariations{}, hasWindingDescriptor{};
    std::vector<std::uint8_t> variationBytes;
    std::vector<std::uint32_t> offsets;
    std::vector<std::int16_t> bearings;
    std::vector<std::uint16_t> advances;
};

} // namespace contour_scan::detail
