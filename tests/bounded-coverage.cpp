#include "filled-path-coverage.hpp"
#include "packed-coverage.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <span>
#include <utility>

namespace {
using namespace contour_scan::detail;

constexpr int subpixels = 4096;
constexpr int byteMax = 255;
static_assert(grid == subpixels);

bool checkOutlineBounds() {
    Outline full, compact(false);
    for (auto* outline : {&full, &compact}) {
        outline->move({-75, -21});
        outline->line({80, -21});
        outline->move({-3.0002, 2.125});
        outline->quad({1.5, 22.375}, {8.75, 12});
        outline->cubic({11, -1}, {18, 3}, {5.25, 13});
        outline->close();
    }
    return compact.edges.empty() && compact.edgeCount() == full.edges.size() &&
           compact.bounds() == full.bounds() && compact.contours == full.contours;
}

// Both rectangles have the same winding. Their overlap partly covers a
// destination pixel, so summing the two coverages would overfill it.
bool checkUnionOverlap() {
    Outline overlap, boundary;
    const auto rect = [](Outline& p, double x0, double x1) {
        p.move({x0, 1});
        p.line({x1, 1});
        p.line({x1, 5});
        p.line({x0, 5});
        p.close();
    };
    rect(overlap, 1.125, 1.625);
    rect(overlap, 1.375, 1.875);
    rect(boundary, 1.125, 1.875);
    std::array<std::uint8_t, 64> a{}, b{};
    return draw(overlap, a.data(), 8, 8, 0, 8, false) &&
           draw(boundary, b.data(), 8, 8, 0, 8, false) &&
           b[4 * 8 + 1] > 0 && b[4 * 8 + 1] < 255 && a == b;
}

bool checkCrowdedBand() {
    constexpr int width = 256, height = 36;
    const auto add = [](Outline& shape, int i) {
        const double x = 4 * i + .25, y = i / 128.;
        shape.move({x, y});
        shape.line({x + 2.75, y + .75});
        shape.line({x + 2.5, y + 26.25});
        shape.line({x, y + 24.5});
        shape.close();
    };
    Outline grouped;
    for (int i = 0; i < 64; ++i) add(grouped, i);
    for (const bool maximum : {false, true}) {
        std::vector<std::uint8_t> actual(width * height);
        for (std::size_t i = 0; i < actual.size(); ++i)
            actual[i] = i % 13 < 6 ? 0 : static_cast<std::uint8_t>(i);
        if (!draw(grouped, actual.data(), width, height, -1, 31, maximum)) return false;
        // Hash every byte, including partially clipped output on mixed backgrounds.
        // Both values were captured from the previous scalar renderer.
        std::uint64_t hash = 14695981039346656037ULL;
        for (auto pixel : actual) hash = (hash ^ pixel) * 1099511628211ULL;
        if (hash != (maximum ? 0x7901f4aa59cefef7ULL : 0xf36300c0593409b6ULL)) return false;
    }
    return true;
}

bool checkCrossingOffsets() {
    constexpr int maxSlope = 64, maxStep = 128;
    // At each tick, assign distances newly reached or passed by that tick.
    for (int slope = 1; slope <= maxSlope; ++slope) {
        for (int step = 0; step <= maxStep; ++step) {
            for (int distance = std::max(0, (step - 1) * slope + 1); distance <= step * slope; ++distance) {
                const auto inclusive = crossingGridOffset(distance, slope, false);
                const auto strict = crossingGridOffset(distance, slope, true);
                if (inclusive == step && strict == step + (distance == step * slope)) continue;
                std::cerr << "Crossing distance " << distance << ", slope " << slope
                          << ", inclusive " << inclusive << ", strict " << strict << '\n';
                return false;
            }
        }
    }
    return true;
}

using ByteProducts = std::array<std::array<unsigned, 256>, 256>;

constexpr ByteProducts byteProducts(unsigned bias = 0) {
    ByteProducts products{};
    for (unsigned a = 0; a <= byteMax; ++a) {
        // Count carry events when adding a in base 255, without multiplication or division.
        unsigned remainder = bias, quotient = 0;
        for (unsigned b = 1; b <= byteMax; ++b) {
            remainder += a;
            if (remainder >= byteMax) {
                remainder -= byteMax;
                ++quotient;
            }
            products[a][b] = quotient;
        }
    }
    return products;
}

bool checkPacking() {
    const auto product = byteProducts();
    std::array<int, subpixels + 1> nearest{}, truncated{};
    for (int edge = 0; edge <= 256; ++edge) {
        const auto next = std::min(subpixels + 1, 16 * (edge + 1));
        std::fill(truncated.begin() + 16 * edge, truncated.begin() + next, edge);
        std::fill(nearest.begin() + std::max(0, 16 * edge - 8),
                  nearest.begin() + std::min(subpixels + 1, 16 * (edge + 1) - 8), edge);
    }
    const auto location = [](int tick) { return tick / double(subpixels); };
    for (int first = 0; first <= subpixels; ++first) {
        for (int last = 0; last <= subpixels; ++last) {
            const auto device = first < last ? std::max(0, nearest[last] - nearest[first] - 1) : 0;
            const auto local = first < last ? std::max(0, byteMax - nearest[first] - nearest[subpixels - last]) : 0;
            const auto low = location(first), high = location(last);
            if (clipAxisPixel(0, low, high, true) == unsigned(device) &&
                clipAxisPixel(0, low, high) == unsigned(local)) continue;
            std::cerr << "Clip interval on grid [" << first << ", " << last << ")\n";
            return false;
        }
    }

    const auto ink = [](int exclusions) { return std::max(0, byteMax - exclusions); };
    const auto samePixel = [&](int low, int high, int clipLow, int clipHigh) {
        return std::max(0, int(product[ink(truncated[low])][ink(nearest[clipLow])]) +
            int(product[ink(truncated[subpixels - high])][ink(256 - nearest[clipHigh])]) - byteMax);
    };
    for (int path = 0; path <= subpixels; ++path) {
        for (int clip = 0; clip <= subpixels; ++clip) {
            const auto leading = std::max(path, clip) < subpixels ? samePixel(path, subpixels, clip, subpixels) : 0;
            const auto trailing = std::min(path, clip) > 0 ? samePixel(0, path, 0, clip) : 0;
            if (packedClippedPathAxis(0, location(path), 1., location(clip), 1.) == unsigned(leading) &&
                packedClippedPathAxis(0, 0., location(path), 0., location(clip)) == unsigned(trailing)) continue;
            std::cerr << "Paired cut on grid at path " << path << ", clip " << clip << '\n';
            return false;
        }
    }

    constexpr std::array endpoints{0, 1, 7, 8, 9, 15, 16, 17, 2047, 2048, 2049, 4087, 4088, 4089, 4095, 4096};
    for (int low : endpoints) {
        for (int high : endpoints) {
            for (int clipLow : endpoints) {
                for (int clipHigh : endpoints) {
                    if (low >= high || clipLow >= clipHigh) continue;
                    const auto expected = unsigned(samePixel(low, high, clipLow, clipHigh));
                    for (int origin : {-19, 23}) {
                        const auto actual = packedClippedPathAxis(origin, origin + location(low), origin + location(high),
                            origin + location(clipLow), origin + location(clipHigh));
                        if (actual == expected) continue;
                        std::cerr << "Four-edge clip at origin " << origin << ", path [" << low << ", " << high
                                  << "), clip [" << clipLow << ", " << clipHigh << ")\n";
                        return false;
                    }
                }
            }
        }
    }

    for (unsigned bias : {0u, 127u}) {
        const auto finalProduct = byteProducts(bias);
        for (unsigned y = 0; y <= byteMax; ++y) {
            for (unsigned x = 0; x <= byteMax; ++x) {
                for (unsigned alpha = 0; alpha <= byteMax; ++alpha) {
                    if (applyPackedClip(alpha, x, y, bias) == finalProduct[alpha][product[x][y]]) continue;
                    std::cerr << "Packed product for alpha " << alpha << ", x " << x
                              << ", y " << y << ", bias " << bias << '\n';
                    return false;
                }
            }
        }
    }
    return true;
}

struct Edge {
    int x, slope, winding;
};

constexpr int stripTop = 8;

int windingAreaTwice(std::span<const Edge> edges) {
    int area = 0;
    // Bottom x positions have equal parity and slopes belong to {-1, 0, 1}.
    // Every crossing therefore lands on a grid tick. Midpoint integration is exact between ticks.
    for (int y = 0; y < stripTop; ++y) {
        std::array<std::pair<int, int>, 4> samples{};
        const auto row = std::span(samples).first(edges.size());
        for (std::size_t i = 0; i < edges.size(); ++i)
            row[i] = {2 * edges[i].x + edges[i].slope * (2 * y + 1), edges[i].winding};
        std::ranges::sort(row);
        int winding = 0, previous = row.front().first;
        for (const auto [x, delta] : row) {
            if (winding != 0) area += x - previous;
            winding += delta;
            previous = x;
        }
    }
    return area;
}

bool checkWindingStrip(std::span<const Edge> edges) {
    const auto expected = windingAreaTwice(edges);
    // Corrected crossing strips intentionally retain some equality samples. Exact Euclidean
    // area is also a valid oracle for the corrected sweep when all these edges are vertical.
    const bool boundaryCorrections = std::ranges::all_of(edges, [](Edge edge) { return edge.slope == 0; });
    // Use the same directed edges with each input order and event mode. Report the first differing strip.
    for (int order = 0; order < int(edges.size()); ++order) {
        Outline outline;
        for (int i = 0; i < int(edges.size()); ++i) {
            const auto [x, slope, winding] = edges[(i + order) % edges.size()];
            const Point a{x / double(subpixels), 0}, b{(x + slope * stripTop) / double(subpixels), stripTop / double(subpixels)};
            if (winding > 0) outline.edges.push_back({a, b});
            else outline.edges.push_back({b, a});
        }
        for (const auto mode : {PathEvents::Openings, PathEvents::HoleOpenings, PathEvents::OrderedPaint}) {
            std::array<double, 1> area{};
            std::size_t work = 10000;
            const auto success = filledPathCoverage(outline, 1, 1, 0, 1, area, work, true, boundaryCorrections, mode, true);
            const auto twice = area[0] * (2 * subpixels * subpixels);
            if (success && twice == expected) continue;
            std::cerr << "Winding strip: expected twice-area " << expected << ", got " << twice
                      << ", mode " << int(mode) << ", rotation " << order << ", success " << success << '\n';
            for (const auto [x, slope, winding] : edges)
                std::cerr << "  x " << x << ", slope " << slope << ", winding " << winding << '\n';
            return false;
        }
    }
    return true;
}

bool checkWinding() {
    std::array<Edge, 9> shapes{};
    std::size_t count = 0;
    for (int x : {2044, 2048, 2052}) {
        for (int slope : {-1, 0, 1}) shapes[count++] = {x, slope, 1};
    }
    const auto reversed = [](Edge shape) { return Edge{shape.x, shape.slope, -1}; };
    for (auto a : shapes) {
        for (auto b : shapes) {
            if (!checkWindingStrip(std::array{a, reversed(b)})) return false;
            for (auto c : shapes) {
                for (auto d : shapes) {
                    // Rotation covers the four grouped sign orders and the two alternating ones.
                    if (!checkWindingStrip(std::array{a, b, reversed(c), reversed(d)}) ||
                        !checkWindingStrip(std::array{a, reversed(c), b, reversed(d)})) return false;
                }
            }
        }
    }
    return true;
}
} // namespace

int main() {
    return checkCrowdedBand() && checkUnionOverlap() && checkOutlineBounds() && checkCrossingOffsets() && checkWinding() && checkPacking() ? 0 : 1;
}
