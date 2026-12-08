#pragma once

#include "outline-hint.hpp"
#include "scan.hpp"
#include FT_OUTLINE_H

namespace contour_scan::detail {

struct OutlinePlacement {
    double scale{}, phaseX{}, phaseY{};
    VerticalHint hint;
};

inline Point paintedOutlinePoint(Point point, const OutlinePlacement &placement,
                                 std::optional<Point> deviceOrigin) {
    const double scale = 64 * placement.scale;
    const Point local{point.x * scale + placement.phaseX, point.y * scale + placement.phaseY};
    if (deviceOrigin) {
        const auto device = local + *deviceOrigin;
        return Point{float(device.x), float(device.y)} - *deviceOrigin;
    }
    return {float(local.x), float(local.y)};
}

inline bool decompose(Outline &outline, FT_Outline &source, const OutlinePlacement &placement,
                      std::optional<Affine> transform = std::nullopt, std::optional<Point> deviceOrigin = std::nullopt) {
    // Doubling the coordinates retains half steps at implied quadratic midpoints.
    constexpr int shift = 1;
    struct Context {
        Outline &outline;
        const OutlinePlacement &placement;
        std::optional<Affine> transform;
        std::optional<Point> deviceOrigin;

        Point point(const FT_Vector &p) const {
            const auto [scale, phaseX, phaseY, hint] = placement;
            if (transform)
                return paintedOutlinePoint(transform->map({p.x / 128., p.y / 128.}), placement, deviceOrigin);
            return {float(p.x * (scale / 2) + phaseX), float(hint.apply(p.y * (scale / 2) + phaseY))};
        }
    } context{outline, placement, transform, deviceOrigin};
    const FT_Outline_Funcs callbacks{
        [](const FT_Vector *to, void *arg) {
            auto &c = *static_cast<Context *>(arg);
            c.outline.move(c.point(*to));
            return 0;
        },
        [](const FT_Vector *to, void *arg) {
            auto &c = *static_cast<Context *>(arg);
            c.outline.line(c.point(*to));
            return 0;
        },
        [](const FT_Vector *control, const FT_Vector *to, void *arg) {
            auto &c = *static_cast<Context *>(arg);
            c.outline.quad(c.point(*control), c.point(*to));
            return int(c.outline.edges.size() > 65536);
        },
        [](const FT_Vector *first, const FT_Vector *second, const FT_Vector *to, void *arg) {
            auto &c = *static_cast<Context *>(arg);
            c.outline.cubic(c.point(*first), c.point(*second), c.point(*to));
            return int(c.outline.edges.size() > 65536);
        },
        shift, 0,
    };
    if (FT_Outline_Decompose(&source, &callbacks, &context))
        return false;
    outline.close();
    return true;
}

} // namespace contour_scan::detail
