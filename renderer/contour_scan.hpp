#pragma once

#include <cstdint>
#include <span>

namespace contour_scan {

struct Surface {
    std::span<std::uint8_t> alpha;
    int width;
    int height;
};

struct OutlinePoint {
    double x{}, y{};
};

enum class OutlineOp { Move, Line, Quadratic, Cubic, Close };
enum class CollinearVertices {
    Preserve, Remove, JoinBandEdges, JoinQuadraticBandEdges, TrackVerticalRuns, TrackClosingVerticalRuns,
};

struct OutlineCommand {
    OutlineOp op;
    OutlinePoint first, second, third;
};

// Coordinates are device pixels relative to (left, baseline), with positive y
// upwards. Quadratic commands carry control and end; cubic commands carry two
// controls and end. Subpaths close implicitly and use the nonzero fill rule.
// Coverage is composited source-over into the row-major alpha buffer.
bool rasterizeOutline(Surface surface, std::span<const OutlineCommand> outline, int left, int baseline);
bool rasterizeOutline(Surface surface, std::span<const OutlineCommand> outline, int left, int baseline,
                      CollinearVertices collinearVertices);

} // namespace contour_scan
