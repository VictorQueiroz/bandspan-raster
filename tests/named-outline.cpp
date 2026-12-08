#include "font.hpp"

#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <utility>
#include <vector>

int main(int argc, const char **argv) {
    if (argc != 2) return 2;
    std::ifstream file(argv[1], std::ios::binary);
    if (!file) return 2;
    const std::vector<std::uint8_t> bytes{std::istreambuf_iterator<char>{file}, {}};
    contour_scan::Font font;
    if (!font.load(bytes, 1L << 16)) {
        std::cerr << "Could not load the named outline fixture\n";
        return 1;
    }

    constexpr int width = 32, height = 32;
    constexpr auto edgePixel = 25 * width + 17;
    const auto matchesEdge = [&](std::uint8_t alpha) {
        std::vector<std::uint8_t> pixels(width * height);
        return font.draw({pixels, width, height}, 1, 13, 12.45, 25.37) && pixels[edgePixel] == alpha;
    };
    if (!matchesEdge(72) || !matchesEdge(72) || !matchesEdge(72)) {
        std::cerr << "The named outline should retain the truncated axis grid at the hinted size\n";
        return 1;
    }
    // A cache hit may move the glyph, crop it, and composite onto existing ink.
    for (auto compositing : {contour_scan::OutlineCompositing::Maximum, contour_scan::OutlineCompositing::SourceOver}) {
        contour_scan::RasterizationOptions options;
        options.outlineCompositing = compositing;
        font.setRasterizationOptions(options);
        if (!matchesEdge(72) || !matchesEdge(72)) return 1;
        for (const auto [x, y] : {std::pair{12.45, 25.37}, {-4.55, 4.37}, {28.45, 34.37}, {12.8, 25.37}}) {
            contour_scan::Font cold;
            if (!cold.load(bytes, 1L << 16)) return 1;
            cold.setRasterizationOptions(options);
            std::vector<std::uint8_t> expected(width * height, 103), actual = expected;
            if (!cold.draw({expected, width, height}, 1, 13, x, y) ||
                !font.draw({actual, width, height}, 1, 13, x, y) || actual != expected) {
                std::cerr << "Retained glyph coverage differs from a fresh draw\n";
                return 1;
            }
        }
    }
    contour_scan::RasterizationOptions options;
    options.opticalAxisPrecision = contour_scan::OpticalAxisPrecision::Quantized2Dot14;
    font.setRasterizationOptions(options);
    if (!matchesEdge(71)) {
        std::cerr << "The alternative precision should produce the earlier edge coverage\n";
        return 1;
    }
}
