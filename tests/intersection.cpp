#include <clipper2/clipper.core.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>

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
    return EXIT_SUCCESS;
}
