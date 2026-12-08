#pragma once

#include "font-outline.hpp"

#include <vector>

namespace contour_scan::detail {

// Decode variable CFF2 contours before scaling them to the rasterizer's device space.
class Cff2Outline {
public:
    void load(FT_Face face);
    bool prepare(FT_Face face, unsigned glyph, const OutlinePlacement &placement, Outline &outline);

private:
    struct Index {
        std::vector<std::uint32_t> offsets;
        std::size_t size() const { return offsets.empty() ? 0 : offsets.size() - 1; }
        cff::Bytes entry(cff::Bytes table, std::size_t index) const;
        bool read(cff::Bytes table, std::size_t &offset);
    };
    struct FontDict {
        Index subroutines;
        unsigned variationData{};
    };
    struct RegionAxis {
        std::int16_t start, peak, end;
    };
    struct CharString;

    bool readFontDicts(cff::Bytes table, std::size_t arrayOffset, std::size_t selectOffset);
    bool readVariationStore(cff::Bytes table, std::size_t offset);
    bool select(FT_Face face);

    std::vector<std::uint8_t> bytes;
    Index glyphs, globalSubroutines;
    std::vector<FontDict> dictionaries;
    std::vector<std::uint16_t> glyphDictionaries;
    std::vector<RegionAxis> regions;
    std::vector<std::vector<std::uint16_t>> variationData;
    std::vector<FT_Fixed> coordinates, selectedCoordinates;
    std::vector<double> weights;
    bool ready{}, fractional{};
};

} // namespace contour_scan::detail
