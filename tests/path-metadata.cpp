#include "font.hpp"

#include <array>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>

int main(int argc, const char **argv) {
    if (argc != 2) return 2;
    std::ifstream file(argv[1], std::ios::binary);
    if (!file) return 2;
    const std::vector<std::uint8_t> bytes{std::istreambuf_iterator<char>{file}, {}};

    constexpr int width = 64, height = 64;
    constexpr auto checkedPixel = 17 * width + 17;
    const auto check = [&](long face, contour_scan::GlyphWinding winding,
                          std::array<std::uint8_t, 6> expected) {
        contour_scan::Font font;
        contour_scan::RasterizationOptions options;
        options.glyphWinding = winding;
        font.setRasterizationOptions(options);
        if (!font.load(bytes, face)) return false;

        for (std::size_t i = 0; i < expected.size(); ++i) {
            std::vector<std::uint8_t> pixels(width * height);
            if (!font.draw({pixels, width, height}, i + 1, 64, 5.45, 55.37) ||
                pixels[checkedPixel] != expected[i] || pixels[63 * width + 25] != 0)
                return false;
        }
        return true;
    };

    using contour_scan::GlyphWinding;
    if (!check(0, GlyphWinding::Descriptor, {97, 97, 97, 97, 97, 98}) ||
        !check(1, GlyphWinding::Descriptor, {97, 98, 97, 98, 98, 98}) ||
        !check(0, GlyphWinding::Preserve, {97, 98, 97, 98, 98, 98})) {
        std::cerr << "The clipping grid must reflect the terminal contours retained by path preparation\n";
        return 1;
    }
}
