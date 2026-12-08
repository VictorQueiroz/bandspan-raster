// Emit exact clipping and union output for deterministic adversarial inputs.
// Compile against each Clipper2 build and byte-compare stdout.
#include <clipper2/clipper.h>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

using namespace Clipper2Lib;

static void emit(std::int64_t value) {
    if (std::fwrite(&value, sizeof(value), 1, stdout) != 1) std::abort();
}

static void emit(const Paths64& paths) {
    emit(static_cast<std::int64_t>(paths.size()));
    for (const auto& path : paths) {
        emit(static_cast<std::int64_t>(path.size()));
        for (const auto& p : path) {
            emit(p.x);
            emit(p.y);
        }
    }
}

int main() {
    constexpr std::int64_t gridUnit = std::int64_t{1} << 32;
    constexpr std::int64_t slabHalfWidth = std::int64_t{1} << 62;
    std::uint32_t state = 45339;
    const auto next = [&]() {
        state = state * 1664525u + 1013904223u;
        return state;
    };
    for (int trial = 0; trial < 2048; ++trial) {
        const std::int64_t bound = std::int64_t{1} << 57;
        const std::int64_t origin = trial % 3 == 0 ? -bound : trial % 3 == 1 ? 0 : bound;
        // Alternate parallel, tied, and crossing edges. Quarter of the
        // inputs have low bits beyond the exact grid.
        Paths64 paths(1 + next() % 4);
        for (auto& path : paths) {
            const int pairs = 3 + next() % 8;
            for (int i = 0; i < pairs; ++i) {
                const auto x = origin + gridUnit * (std::int64_t(next() % 33) - 16);
                const auto y = origin + gridUnit * (std::int64_t(next() % 13) - 6);
                path.emplace_back(x, y);
                const auto dx = trial % 4 == 0 ? 0 : gridUnit * (std::int64_t(next() % 9) - 4);
                const auto hair = trial % 4 == 3 ? 1 : 0;
                path.emplace_back(x + dx + hair, y + (trial % 2 == 0 ? 0 : gridUnit));
            }
        }
        // Exercise strict interior projections and endpoints on the corners.
        const auto width = trial % 2 == 0 ? slabHalfWidth : 7 * gridUnit;
        const Rect64 slab{origin-width, origin-3*gridUnit, origin+width-1, origin+3*gridUnit};
        const auto clipped = RectClip(slab, paths);
        emit(clipped);
        for (bool preserve : {false, true}) {
            Clipper64 clipper;
            clipper.PreserveCollinear(preserve);
            clipper.AddSubject(clipped);
            Paths64 result;
            if (!clipper.Execute(ClipType::Union, FillRule::NonZero, result)) return EXIT_FAILURE;
            emit(result);
        }
    }
}
