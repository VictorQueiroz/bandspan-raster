#pragma once

#include "font.hpp"

#include <ft2build.h>
#include FT_FREETYPE_H
#include <msdfgen.h>

#include <unordered_map>

namespace contour_scan::detail {

class Comparisons {
public:
    bool draw(FT_Face face, Surface surface, std::uint32_t id, double pixels,
              double x, double baseline, Rasterizer method);

private:
    struct Field {
        int left, bottom;
        msdfgen::Bitmap<float, 3> samples;
    };
    std::unordered_map<std::uint32_t, Field> fields;
};

} // namespace contour_scan::detail
