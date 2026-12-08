#include "contour_scan.hpp"
#include "scan.hpp"

namespace contour_scan {

bool rasterizeOutline(Surface surface, std::span<const OutlineCommand> commands, int left, int baseline) {
    return rasterizeOutline(surface, commands, left, baseline, CollinearVertices::Preserve);
}

bool rasterizeOutline(Surface surface, std::span<const OutlineCommand> commands, int left, int baseline,
                      CollinearVertices collinearVertices) {
    const auto [pixels, width, height] = surface;
    constexpr std::size_t maxEdges = 65536;
    if (width < 1 || width > 16384 || height < 1 || height > 4096 ||
        pixels.size() != std::size_t(width) * height || commands.size() > maxEdges ||
        left < -32768 || left > 32768 || baseline < -32768 || baseline > 32768)
        return false;

    detail::Outline path;
    path.trackClosingVerticalRuns = collinearVertices == CollinearVertices::TrackClosingVerticalRuns;
    path.trackVerticalRuns = path.trackClosingVerticalRuns || collinearVertices == CollinearVertices::TrackVerticalRuns;
    path.trackVerticalQuadratics = path.trackVerticalRuns || collinearVertices == CollinearVertices::JoinQuadraticBandEdges;
    bool contour = false;
    const auto valid = [](OutlinePoint p) {
        return std::isfinite(p.x) && std::isfinite(p.y) &&
            std::abs(p.x) <= detail::maxOutlineX && std::abs(p.y) <= detail::maxOutlineY;
    };
    const auto point = [](OutlinePoint p) { return detail::Point{p.x, p.y}; };
    for (const auto &[op, first, second, third] : commands) {
        switch (op) {
        case OutlineOp::Move:
            if (!valid(first)) return false;
            path.move(point(first));
            contour = true;
            break;
        case OutlineOp::Line:
            if (!contour || !valid(first)) return false;
            path.line(point(first));
            break;
        case OutlineOp::Quadratic:
            if (!contour || !valid(first) || !valid(second)) return false;
            path.quad(point(first), point(second));
            break;
        case OutlineOp::Cubic:
            if (!contour || !valid(first) || !valid(second) || !valid(third)) return false;
            path.cubic(point(first), point(second), point(third));
            break;
        case OutlineOp::Close:
            if (!contour) return false;
            path.close();
            contour = false;
            break;
        default:
            return false;
        }
        if (path.edges.size() > maxEdges) return false;
    }
    if (contour) path.close();
    return path.edges.size() <= maxEdges &&
        detail::draw(path, pixels.data(), width, height, left, baseline, false,
                     collinearVertices != CollinearVertices::Remove,
                     collinearVertices == CollinearVertices::JoinBandEdges || path.trackVerticalQuadratics);
}

} // namespace contour_scan
