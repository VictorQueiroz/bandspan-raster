#pragma once

#include "scan.hpp"

#include <span>

namespace contour_scan::detail {

inline constexpr unsigned maxWindingPoints = 1024;

enum class WindingCurve { Line, Quadratic, Cubic };

struct WindingSegment {
    Point start, control, end;
    WindingCurve curve;
    Point secondControl{};
};

inline Point evaluateWindingSegment(const WindingSegment &segment, double t) {
    const auto mix = [t](Point a, Point b) {
        return Point{std::lerp(a.x, b.x, t), std::lerp(a.y, b.y, t)};
    };
    if (segment.curve == WindingCurve::Line) return mix(segment.start, segment.end);
    const auto first = mix(segment.start, segment.control);
    if (segment.curve == WindingCurve::Quadratic)
        return mix(first, mix(segment.control, segment.end));
    const auto middle = mix(segment.control, segment.secondControl);
    return mix(mix(first, middle), mix(middle, mix(segment.secondControl, segment.end)));
}

inline double windingCross(Point a, Point b) { return a.x * b.y - a.y * b.x; }

inline double cubicWindingArea(const WindingSegment &segment) {
    // Three-point Gauss integration is exact for the cross product of a cubic and its derivative.
    const auto first = segment.control - segment.start;
    const auto second = segment.secondControl - segment.control;
    const auto third = segment.end - segment.secondControl;
    const auto integrand = [&](double t) {
        const double u = 1 - t;
        const auto derivative = (first * (u * u) + second * (2 * t * u) + third * (t * t)) * 3;
        return windingCross(evaluateWindingSegment(segment, t), derivative);
    };
    const double offset = std::sqrt(3. / 5.) / 2.;
    return (5 * (integrand(.5 - offset) + integrand(.5 + offset)) + 8 * integrand(.5)) / 18;
}

struct WindingPath {
    std::vector<WindingSegment> segments;
    Point low{}, high{};
    double area = 0;
    bool retainedClosingEndpoint = false;

    void include(Point p) {
        low = {std::min(low.x, p.x), std::min(low.y, p.y)};
        high = {std::max(high.x, p.x), std::max(high.y, p.y)};
    }

    void append(WindingSegment segment) {
        include(segment.end);
        if (segment.curve != WindingCurve::Line) include(segment.control);
        if (segment.curve == WindingCurve::Cubic) {
            include(segment.secondControl);
            area += cubicWindingArea(segment);
        } else if (segment.curve == WindingCurve::Quadratic) {
            const auto middle = evaluateWindingSegment(segment, .5);
            area += windingCross(segment.start, middle) + windingCross(middle, segment.end);
        } else {
            area += windingCross(segment.start, segment.end);
        }
        segments.push_back(segment);
    }

    bool boundsContain(Point p) const {
        return p.x >= low.x && p.x <= high.x && p.y >= low.y && p.y <= high.y;
    }

    bool overlaps(const WindingPath &other) const {
        return low.x <= other.high.x && high.x >= other.low.x &&
            low.y <= other.high.y && high.y >= other.low.y;
    }
};

inline std::array<double, 4> windingYIntervals(const WindingSegment &segment) {
    const double y0 = segment.start.y, y1 = segment.control.y;
    const double end = segment.end.y;
    if (segment.curve == WindingCurve::Line) return {0, 1, 1, 1};
    if (segment.curve == WindingCurve::Quadratic) {
        const auto denominator = y0 - 2 * y1 + end;
        const auto root = denominator != 0 ? (y0 - y1) / denominator : -1;
        return {0, root > 0 && root < 1 ? root : 1, 1, 1};
    }
    const double y2 = segment.secondControl.y;
    const double a = -y0 + 3 * y1 - 3 * y2 + end;
    const double b = 2 * (y0 - 2 * y1 + y2);
    const double c = y1 - y0;
    std::array<double, 4> result{0, 1, 1, 1};
    const auto inUnit = [](double t) { return t > 0 && t < 1 ? t : 1.; };
    if (a == 0) {
        if (b != 0) result[1] = inUnit(-c / b);
    } else {
        const double discriminant = b * b - 4 * a * c;
        if (discriminant >= 0) {
            const double q = -(b + std::copysign(std::sqrt(discriminant), b)) / 2;
            result[1] = inUnit(q / a);
            if (q != 0) result[2] = inUnit(c / q);
            if (result[1] > result[2]) std::swap(result[1], result[2]);
        }
    }
    return result;
}

enum class PointMembership { Outside, Inside, Boundary };

inline PointMembership classifyContourPoint(const WindingPath &path, Point test) {
    if (!path.boundsContain(test)) return PointMembership::Outside;
    int winding = 0;
    for (const auto &segment : path.segments) {
        if ((test.x == segment.start.x && test.y == segment.start.y) ||
            (test.x == segment.end.x && test.y == segment.end.y))
            return PointMembership::Boundary;
        const auto intervals = windingYIntervals(segment);
        for (unsigned interval = 1; interval < intervals.size(); ++interval) {
            auto low = intervals[interval - 1], high = intervals[interval];
            if (low == high) continue;
            const auto first = evaluateWindingSegment(segment, low);
            const auto last = evaluateWindingSegment(segment, high);
            if (first.y == test.y && last.y == test.y) {
                if (std::min(first.x, last.x) <= test.x && test.x <= std::max(first.x, last.x))
                    return PointMembership::Boundary;
                continue;
            }
            if (test.y < std::min(first.y, last.y) || test.y > std::max(first.y, last.y)) continue;
            const bool increasing = first.y < last.y;
            for (int bit = 0; bit < 38; ++bit) {
                const auto middle = (low + high) * .5;
                if ((evaluateWindingSegment(segment, middle).y < test.y) == increasing) low = middle;
                else high = middle;
            }
            const auto crossing = evaluateWindingSegment(segment, (low + high) * .5);
            if (std::abs(crossing.x - test.x) < 1e-7) return PointMembership::Boundary;
            if (test.y < std::max(first.y, last.y) && crossing.x > test.x) winding += increasing ? 1 : -1;
        }
    }
    return winding ? PointMembership::Inside : PointMembership::Outside;
}

inline std::vector<bool> reversedContourWinding(std::span<const WindingPath> paths) {
    std::vector<unsigned> depths(paths.size());
    int outsideOrientation = 0;
    for (std::size_t i = 0; i < paths.size(); ++i) {
        for (std::size_t j = 0; j < paths.size(); ++j) {
            if (i == j || !paths[i].overlaps(paths[j])) continue;
            unsigned inside = 0, outside = 0;
            const auto vote = [&](Point endpoint) {
                switch (classifyContourPoint(paths[j], endpoint)) {
                    case PointMembership::Inside: ++inside; break;
                    case PointMembership::Outside: ++outside; break;
                    case PointMembership::Boundary: break;
                }
            };
            for (const auto &edge : paths[i].segments)
                vote(edge.start);
            // A closing curve retains its endpoint. A straight closure contributes no second vote.
            if (paths[i].retainedClosingEndpoint)
                vote(paths[i].segments.back().end);
            // Boundary hits do not vote. Count each enclosing traversal independently.
            depths[i] += inside > 0 && (outside == 0 || inside > outside + 1);
        }
        if (!depths[i]) outsideOrientation += (paths[i].area > 0) - (paths[i].area < 0);
    }
    std::vector<bool> reversed(paths.size());
    for (std::size_t i = 0; i < paths.size(); ++i) {
        const bool expectedPositive = (outsideOrientation > 0) != bool(depths[i] & 1);
        reversed[i] = paths[i].area != 0 && (paths[i].area > 0) != expectedPositive;
    }
    return reversed;
}

} // namespace contour_scan::detail
