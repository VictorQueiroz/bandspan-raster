#pragma once

#include "font-outline.hpp"
#include "outline-winding.hpp"

namespace contour_scan::detail {

inline bool decomposeCffWinding(Outline &outline, FT_Outline &source, const OutlinePlacement &placement) {
    // The CFF decomposer emits an explicit line for the implicit straight close.
    outline.implicitStraightReturns = true;
    if (source.n_contours < 2 || source.n_points > maxWindingPoints)
        return decompose(outline, source, placement);

    struct PathBuilder {
        std::vector<WindingPath> paths;
        Point from{};

        static Point point(const FT_Vector &value) {
            return {double(value.x), double(value.y)};
        }

        void append(Point end, WindingCurve curve, Point control = {}, Point second = {}) {
            if (curve == WindingCurve::Line && from.x == end.x && from.y == end.y) return;
            paths.back().append({from, control, end, curve, second});
            from = end;
        }
    } builder;
    const FT_Outline_Funcs callbacks{
        [](const FT_Vector *to, void *arg) {
            auto &b = *static_cast<PathBuilder *>(arg);
            b.from = b.point(*to);
            b.paths.emplace_back().low = b.from;
            b.paths.back().high = b.from;
            return 0;
        },
        [](const FT_Vector *to, void *arg) {
            auto &b = *static_cast<PathBuilder *>(arg);
            b.append(b.point(*to), WindingCurve::Line);
            return 0;
        },
        [](const FT_Vector *control, const FT_Vector *to, void *arg) {
            auto &b = *static_cast<PathBuilder *>(arg);
            b.append(b.point(*to), WindingCurve::Quadratic, b.point(*control));
            return 0;
        },
        [](const FT_Vector *first, const FT_Vector *second, const FT_Vector *to, void *arg) {
            auto &b = *static_cast<PathBuilder *>(arg);
            b.append(b.point(*to), WindingCurve::Cubic, b.point(*first), b.point(*second));
            return 0;
        },
        0, 0,
    };
    if (FT_Outline_Decompose(&source, &callbacks, &builder))
        return false;
    for (auto &path : builder.paths) {
        // The decomposer closes each contour. A closing curve retains its endpoint for the vote.
        path.retainedClosingEndpoint = !path.segments.empty() && path.segments.back().curve != WindingCurve::Line;
    }
    const auto reversed = reversedContourWinding(builder.paths);
    if (std::ranges::none_of(reversed, [](bool value) { return value; }))
        return decompose(outline, source, placement);

    const auto position = [&](Point point) {
        return Point{float(point.x * placement.scale + placement.phaseX),
                     float(placement.hint.apply(point.y * placement.scale + placement.phaseY))};
    };
    const auto emit = [&](const WindingSegment &segment) {
        const auto end = position(segment.end);
        switch (segment.curve) {
        case WindingCurve::Line:
            outline.line(end);
            break;
        case WindingCurve::Quadratic:
            outline.quad(position(segment.control), end);
            break;
        case WindingCurve::Cubic:
            outline.cubic(position(segment.control), position(segment.secondControl), end);
            break;
        }
    };
    for (std::size_t i = 0; i < builder.paths.size(); ++i) {
        auto &path = builder.paths[i];
        if (path.segments.empty()) continue;
        if (reversed[i]) {
            auto first = path.segments.rbegin();
            // Leave a straight return to the reversed contour's implicit close.
            // A closing curve stays explicit so that its controls are retained.
            if (first->curve == WindingCurve::Line)
                ++first;
            if (first == path.segments.rend())
                continue;
            outline.move(position(first->end));
            for (auto edge = first; edge != path.segments.rend(); ++edge) {
                auto segment = *edge;
                std::swap(segment.start, segment.end);
                if (segment.curve == WindingCurve::Cubic)
                    std::swap(segment.control, segment.secondControl);
                emit(segment);
                if (outline.edges.size() > 65536) return false;
            }
        } else {
            outline.move(position(path.segments.front().start));
            for (const auto &segment : path.segments) {
                emit(segment);
                if (outline.edges.size() > 65536) return false;
            }
        }
    }
    outline.close();
    return true;
}

} // namespace contour_scan::detail
