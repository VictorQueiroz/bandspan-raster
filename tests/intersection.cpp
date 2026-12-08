#include <clipper2/clipper.engine.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

// Independent replay of the fused strict predicate with variable segment
// direction, grid alignment, and coordinates at the integer-path boundary.
static bool checkStrictGrid() {
    using Clipper2Lib::Point64;
    constexpr std::int64_t unit = std::int64_t{1} << 32;
    constexpr std::int64_t bound = std::int64_t{1} << 57;
    std::uint32_t state = 1709;
    auto offset = [&]() -> std::int64_t {
        state = state * 1664525u + 1013904223u;
        return (std::int64_t(state % 65) - 32) * unit;
    };
    const auto agrees = [](const std::array<Point64, 4>& pts) {
        const auto& [a,b,c,d] = pts;
        const double dx1 = b.x-a.x, dy1 = b.y-a.y;
        const double dx2 = d.x-c.x, dy2 = d.y-c.y;
        const double ox = a.x-c.x, oy = a.y-c.y;
        const double det = std::fma(dy1, dx2, -(dy2*dx1));
        const double t = std::fma(ox, dy2, -(oy*dx2));
        const double u = std::fma(ox, dy1, -(oy*dx1));
        const auto interior = [det](double v) {
            return std::min(0.,det) < v && v < std::max(0.,det);
        };
        return Clipper2Lib::SegmentsIntersect(a,b,c,d) == (interior(t) && interior(u));
    };
    for (auto origin : std::array<std::int64_t, 5>{0, bound, -bound, bound + 1, -bound - 1}) {
        for (int trial = 0; trial < 4096; ++trial) {
            std::array<Point64, 4> pts;
            for (auto& p : pts) p = Point64{origin + offset(), origin + offset()};
            if (!agrees(pts)) return false;
            // Exercise both the fixed grid and the floating-point filter, including
            // intersections within a single coordinate unit of an endpoint.
            pts[0].x += 1;
            pts[2].y -= 3;
            if (trial & 2) {
                pts[3] = pts[0];
                pts[3].y += (trial & 4) ? 1 : -1;
            }
            if (!agrees(pts)) return false;
        }
    }
    return true;
}

// The long monotone diagonal doubles back before crossing an off-grid
// segment. The split and its two winding boundaries must survive cleanup.
static bool checkCrossingRing() {
    using namespace Clipper2Lib;
    constexpr std::int64_t unit = std::int64_t{1} << 32;
    const auto grid = [=](int x, int y) { return Point64{x * unit, y * unit}; };
    const Point64 tip{6 * unit + 1, std::int64_t{0}};
    const Path64 subject{grid(0,0), grid(2,2), grid(3,3), grid(2,2),
                         grid(6,6), grid(0,6), tip};
    for (bool preserve : {false, true}) {
        Clipper64 clipper;
        clipper.PreserveCollinear(preserve);
        clipper.AddSubject({subject});
        Paths64 output;
        if (!clipper.Execute(ClipType::Union, FillRule::NonZero, output)) return false;
        Paths64 expected{{grid(6,6), grid(0,6), grid(3,3)}, {tip, grid(3,3)}};
        if (preserve) expected.back().push_back(grid(2,2));
        expected.back().push_back(grid(0,0));
        if (output != expected) return false;
    }
    return true;
}

// Two contours share a diagonal across multiple bound updates. Reflection
// exercises the opposite neighbor, and moving the lower tip opens a notch.
static bool checkNeighborJoins() {
    using namespace Clipper2Lib;
    for (int reflection : {1, -1}) {
        const auto p = [reflection](int x, int y) { return Point64{x * reflection, y}; };
        for (int offset : {-1, 0, 1}) {
            const Paths64 input{
                {p(-12,0), p(0,0), p(4,4), p(8,8), p(-12,8)},
                {p(2+offset,2), p(12,2), p(12,10), p(10,10), p(6,6)}
            };
            Clipper64 clip;
            clip.AddSubject(input);
            Paths64 result;
            if (!clip.Execute(ClipType::Union, FillRule::NonZero, result)) return false;
            Path64 expected;
            if (reflection == 1) {
                if (offset > 0) expected = {p(4,4), p(6,6), p(3,2)};
                else expected = {p(2,2)};
                expected.insert(expected.end(), {p(12,2), p(12,10), p(10,10), p(8,8),
                                                 p(-12,8), p(-12,0), p(0,0)});
            } else {
                expected = {p(-12,0), p(-12,8), p(8,8), p(10,10), p(12,10), p(12,2)};
                if (offset > 0) expected.insert(expected.end(), {p(3,2), p(6,6), p(4,4)});
                else expected.push_back(p(2,2));
                expected.push_back(p(0,0));
            }
            if (result.size() != 1 || result.front() != expected) return false;
        }
    }
    return true;
}

// A single intermediate vertex advances between shared heights. The
// diagonal then crosses the vertical bound twice and splits the output.
static bool checkProjectedScanbeam() {
    using namespace Clipper2Lib;
    const Paths64 input{
        {{0,0}, {7,3}, {4,5}, {12,8}, {7,11}, {0,14}, {9,14}, {9,0}},
        {{15,4}, {25,4}, {23,11}, {17,11}}
    };
    Clipper64 clip;
    clip.AddSubject(input);
    Paths64 output;
    const Paths64 expected{
        {{9,14}, {0,14}, {7,11}, {9,9}}, {{23,11}, {17,11}, {15,4}, {25,4}},
        {{12,8}, {9,9}, {9,6}}, {{9,0}, {9,6}, {4,5}, {7,3}, {0,0}}
    };
    return clip.Execute(ClipType::Union, FillRule::NonZero, output) && output == expected;
}

int main() {
    using Clipper2Lib::Point64;
    using Clipper2Lib::SegmentsIntersect;

    // These large fixed-point products cancel before subtraction unless the first is fused.
    const volatile std::int64_t nearOffset = (std::int64_t{1} << 39) + 100001;
    const volatile std::int64_t farOffset = (std::int64_t{1} << 42) + 5459;
    constexpr std::int64_t height = std::int64_t{1} << 40;
    if (!SegmentsIntersect(Point64{0, 0}, Point64{std::int64_t{0}, height},
                           Point64{nearOffset, nearOffset}, Point64{-farOffset, -farOffset})) {
        std::fputs("The fused intersection predicate lost its nonzero residual.\n", stderr);
        return EXIT_FAILURE;
    }

    const Point64 bottom{0, 0}, top{0, 8}, start{4, 4};
    if (SegmentsIntersect(bottom, top, start, Point64{-4, -4}) ||
        !SegmentsIntersect(bottom, top, start, Point64{-4, -4}, true) ||
        !SegmentsIntersect(bottom, top, start, Point64{-4, 4})) {
        std::fputs("The predicate changed an exact endpoint or crossing.\n", stderr);
        return EXIT_FAILURE;
    }
    if (!checkProjectedScanbeam()) {
        std::fputs("Projected scanbeam changed a crossing or a simultaneous edge event.\n", stderr);
        return EXIT_FAILURE;
    }
    if (!checkNeighborJoins()) {
        std::fputs("Neighbor joins changed the shared boundary or the open notch.\n", stderr);
        return EXIT_FAILURE;
    }
    if (!checkCrossingRing()) {
        std::fputs("Cleanup changed the boundaries of a crossing ring.\n", stderr);
        return EXIT_FAILURE;
    }
    if (!checkStrictGrid()) {
        std::fputs("Strict grid intersection disagrees with the fused predicate.\n", stderr);
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
