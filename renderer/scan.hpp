#pragma once

#include <clipper2/clipper.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace contour_scan::detail {
struct Point {
    double x, y;
    Point operator+(Point other) const { return {x + other.x, y + other.y}; }
    Point operator-(Point other) const { return {x - other.x, y - other.y}; }
    Point operator*(double factor) const { return {x * factor, y * factor}; }
};

struct Edge { Point from, to; };

struct Affine {
    double xx = 1, xy = 0, yx = 0, yy = 1, dx = 0, dy = 0;

    Point map(Point p) const {
        return {xx * p.x + xy * p.y + dx, yx * p.x + yy * p.y + dy};
    }

    Affine operator*(const Affine &other) const {
        const auto offset = map({other.dx, other.dy});
        return {xx * other.xx + xy * other.yx, xx * other.xy + xy * other.yy,
                yx * other.xx + yy * other.yx, yx * other.xy + yy * other.yy, offset.x, offset.y};
    }

    std::optional<Affine> inverse() const {
        const double det = xx * yy - xy * yx;
        if (!std::isfinite(det) || std::abs(det) < 1e-12)
            return std::nullopt;
        return Affine{yy / det, -xy / det, -yx / det, xx / det,
                      (xy * dy - yy * dx) / det, (yx * dx - xx * dy) / det};
    }
};

inline constexpr int grid = 1 << 12;
inline constexpr int polygonFraction = 44;
inline constexpr std::int64_t polygonUnit = std::int64_t{1} << polygonFraction;
inline constexpr int polygonBandHeight = 16;
inline constexpr double maxOutlineX = 16384;
inline constexpr double maxOutlineY = 4096;

class Outline {
public:
    double curveTolerance = 0.8;
    bool nearestVertices = false;
    bool unroundedVertices = false;
    std::optional<double> componentMidpointOriginX;
    bool trackVerticalQuadratics = false;
    bool trackVerticalRuns = false;
    bool trackClosingVerticalRuns = false;
    bool implicitStraightReturns = false;
    std::vector<Edge> edges;
    Clipper2Lib::Paths64 contours;

    Outline() = default;
    explicit Outline(bool storeEdges) : storeEdges(storeEdges) {}
    std::size_t edgeCount() const { return storeEdges ? edges.size() : countedEdges; }
    std::array<double, 4> bounds() const {
        if (!storeEdges) return accumulatedBounds;
        auto result = emptyBounds();
        for (const auto &edge : edges) extend(result, edge.from, edge.to);
        return result;
    }

    void move(Point next) {
        close();
        first = current = next;
        snapped = vertex(next);
        contours.push_back({polygonPoint(snapped)});
        contourOpen = true;
    }

    void line(Point next) {
        implicitReturn = next.x == first.x && next.y == first.y &&
            (current.x != next.x || current.y != next.y) && (current.y == next.y || implicitStraightReturns);
        appendLine(next);
    }

    void quad(Point control, Point end) {
        implicitReturn = false;
        if (current.x == end.x && control.x == end.x && current.y != end.y) {
            if (trackVerticalQuadratics && control.y == std::max(current.y, end.y)) {
                const auto a = polygonPoint(vertex(current)), b = polygonPoint(vertex(end));
                verticalQuadratics.push_back({a.x, std::min(a.y, b.y), std::max(a.y, b.y)});
            }
            if (trackVerticalRuns && current.y > control.y && control.y > end.y) {
                const auto a = polygonPoint(vertex(current)), b = polygonPoint(vertex(end));
                descendingQuadratics.push_back({a.x, b.y, a.y});
            }
        }
        quad(current, control, end, 0);
    }

    auto sortedVerticalQuadratics() const { return sorted(verticalQuadratics); }
    auto sortedDescendingQuadratics() const { return sorted(descendingQuadratics); }

    auto closingVerticalSplits() const {
        std::vector<std::array<std::int64_t, 4>> splits;
        if (trackClosingVerticalRuns) {
            for (const auto &contour : contours) {
                const auto size = contour.size();
                if (size < 4) continue;
                const auto start = contour.front(), top = contour.back();
                const auto split = contour[size - 2], lower = contour[size - 3];
                // The upward run terminates at a horizontal closing edge.
                if (start.y == top.y && start.x > top.x &&
                    lower.x == top.x && split.x == top.x && lower.y < split.y && split.y < top.y)
                    splits.push_back({top.x, top.y, split.y, lower.y});
            }
            std::ranges::sort(splits);
        }
        return splits;
    }

    void cubic(Point c1, Point c2, Point end) {
        implicitReturn = false;
        cubic(current, c1, c2, end, 0);
    }

    void close() {
        if (!contourOpen)
            return;
        contourOpen = false;
        auto &contour = contours.back();
        const auto start = contour.front(), stop = contour.back();
        // An implicit return to the baseline is represented by the circular edge list.
        explicitReturns.push_back(stop == start);
        clipClosures.push_back((stop == start && !implicitReturn) || start.y != 0);
        appendLine(first);
        implicitReturn = false;
        if (contour.size() > 1 && contour.back() == contour.front())
            contour.pop_back();
    }

    bool hasExplicitReturn(std::size_t index) const {
        return index < explicitReturns.size() && explicitReturns[index];
    }

    bool hasClipClosure(std::size_t index) const {
        return index < clipClosures.size() && clipClosures[index];
    }

private:
    static std::array<double, 4> emptyBounds() {
        constexpr double inf = std::numeric_limits<double>::infinity();
        return {inf, -inf, inf, -inf};
    }
    static void extend(std::array<double, 4> &bounds, Point from, Point to) {
        bounds[0] = std::min({bounds[0], from.x, to.x});
        bounds[1] = std::max({bounds[1], from.x, to.x});
        bounds[2] = std::min({bounds[2], from.y, to.y});
        bounds[3] = std::max({bounds[3], from.y, to.y});
    }
    bool storeEdges = true;
    std::size_t countedEdges{};
    std::array<double, 4> accumulatedBounds = emptyBounds();
    Point first{}, current{}, snapped{};
    bool contourOpen{};
    bool implicitReturn{};
    std::vector<bool> clipClosures, explicitReturns;
    std::vector<std::array<std::int64_t, 3>> verticalQuadratics, descendingQuadratics;

    template <typename EdgeList>
    static EdgeList sorted(EdgeList edges) {
        std::ranges::sort(edges);
        return edges;
    }

    void appendLine(Point next) {
        const auto from = storeEdges ? vertex(current) : snapped;
        const auto to = vertex(next);
        snapped = to;
        if (from.y != to.y) {
            if (storeEdges) edges.push_back({from, to});
            else {
                ++countedEdges;
                extend(accumulatedBounds, from, to);
            }
        }
        const auto point = polygonPoint(to);
        if (contours.back().back() != point)
            contours.back().push_back(point);
        current = next;
    }

    static Clipper2Lib::Point64 polygonPoint(Point p) {
        return {std::int64_t(std::clamp(p.x, -maxOutlineX, maxOutlineX) * polygonUnit),
                std::int64_t(std::clamp(p.y, -maxOutlineY, maxOutlineY) * polygonUnit)};
    }

    Point vertex(Point p) const {
        if (unroundedVertices) return p;
        const auto snap = [this](double value) {
            const auto shifted = value * grid + .5;
            return (nearestVertices ? std::floor(shifted) : std::trunc(shifted)) / grid;
        };
        return {snap(p.x), snap(p.y)};
    }

    static bool flat(Point secondDifference, double threshold) {
        return std::abs(secondDifference.x) <= threshold && std::abs(secondDifference.y) <= threshold;
    }

    void quad(Point start, Point control, Point end, int depth) {
        // Bound the second difference before splitting the curve.
        if (depth >= 12 || flat((start + end) - control * 2, curveTolerance)) {
            appendLine(end);
            return;
        }
        const auto left = (start + control) * 0.5, right = (control + end) * 0.5;
        const auto mid = (left + right) * 0.5;
        quad(start, left, mid, depth + 1);
        quad(mid, right, end, depth + 1);
    }

    void cubic(Point start, Point c1, Point c2, Point end, int depth) {
        const double tolerance = curveTolerance / 3;
        if (depth >= 12 || (flat((start + c2) - c1 * 2, tolerance) && flat((c1 + end) - c2 * 2, tolerance))) {
            appendLine(end);
            return;
        }
        const auto left = (start + c1) * 0.5, middle = (c1 + c2) * 0.5, right = (c2 + end) * 0.5;
        const auto l = (left + middle) * 0.5, r = (middle + right) * 0.5, mid = (l + r) * 0.5;
        cubic(start, left, l, mid, depth + 1);
        cubic(mid, r, right, end, depth + 1);
    }
};

inline Outline clipOutlineToRect(const Outline &path, Clipper2Lib::Rect64 bounds) {
    using namespace Clipper2Lib;
    Outline clipped;
    clipped.nearestVertices = path.nearestVertices;
    if (bounds.IsEmpty()) return clipped;
    const auto position = [](Point64 point) {
        return Point{double(point.x) / polygonUnit, double(point.y) / polygonUnit};
    };
    for (const auto &contour : RectClip(bounds, path.contours)) {
        if (contour.empty()) continue;
        clipped.move(position(contour.front()));
        for (std::size_t i = 1; i < contour.size(); ++i)
            clipped.line(position(contour[i]));
        clipped.close();
    }
    return clipped;
}

// Split a clipped edge's signed area into scanline deltas. Preserve the fixed-point
// division and shift order in the one-, two-, and multi-pixel cases.
inline void mergeEdge(int *deltas, int left, int x0, int x1, int rise, int slopeY) {
    const int low = std::min(x0, x1), high = std::max(x0, x1);
    const int first = (low >> 12) - left, last = (high >> 12) - left;
    const int firstWidth = grid - (low & (grid - 1)), lastFraction = high & (grid - 1);
    if (last == first) {
        const int area = ((firstWidth + grid - lastFraction) * rise) >> 13;
        deltas[first] += area;
        deltas[first + 1] += rise - area;
    } else if (last == first + 1) {
        const int span = high - low;
        const auto firstRise = std::int64_t(firstWidth) * rise;
        const int start = int((firstRise * firstWidth / span) >> 13);
        const int end = int((std::int64_t(lastFraction) * rise - firstRise * lastFraction / span) >> 13);
        deltas[first] += start;
        deltas[first + 1] += rise - start - end;
        deltas[last + 1] += end;
    } else {
        const int firstRise = int((std::int64_t(firstWidth) * slopeY) >> 12);
        const int start = int((std::int64_t(firstRise) * firstWidth) >> 13);
        int total = firstRise + (slopeY >> 1);
        deltas[first] += start;
        deltas[first + 1] += total - start;
        for (int col = first + 2; col < last; ++col) {
            deltas[col] += slopeY;
            total += slopeY;
        }
        const int lastWidth = grid - lastFraction;
        const auto lastRise = (std::int64_t(lastWidth) * slopeY) >> 12;
        const int end = slopeY - int((lastRise * lastWidth) >> 13);
        deltas[last] += end;
        deltas[last + 1] += rise - total - end;
    }
}

// Compute a signed 12-bit fixed-point quotient with an exact remainder.
// The callers treat out-of-range slopes as sentinels before narrowing to int.
inline std::int64_t fixedSlope(std::int64_t numerator, std::int64_t denominator) {
    constexpr std::uint64_t limit = std::uint64_t{1} << 31;
    const auto value = std::uint64_t(std::abs(numerator));
    const auto divisor = std::uint64_t(std::abs(denominator));
    // Most edges fit a single scaled division. Preserve the out-of-range sentinel.
    if (value <= std::numeric_limits<std::uint64_t>::max() / grid) {
        const auto scaled = std::min(limit, value * grid / divisor);
        return ((numerator < 0) != (denominator < 0)) ? -std::int64_t(scaled) : std::int64_t(scaled);
    }
    const auto whole = value / divisor;
    const bool negative = (numerator < 0) != (denominator < 0);
    if (whole >= limit / grid)
        return negative ? -std::int64_t(limit) : std::int64_t(limit);
    auto remainder = value % divisor;
    std::uint64_t fraction = 0;
    if (remainder <= std::numeric_limits<std::uint64_t>::max() / grid) {
        fraction = remainder * grid / divisor;
    } else {
        // The clipped endpoints stay within 2^59, so doubling cannot overflow.
        for (int bit = grid; bit > 1; bit >>= 1) {
            remainder *= 2;
            fraction *= 2;
            if (remainder >= divisor) {
                ++fraction;
                remainder -= divisor;
            }
        }
    }
    const auto quotient = std::int64_t(whole * grid + fraction);
    return negative ? -quotient : quotient;
}

inline void accumulateEdge(Clipper2Lib::Point64 start, Clipper2Lib::Point64 end, int *deltas,
                           int left, int right, int bottom, int topRow, int stride) {
    const auto dx = end.x - start.x, dy = end.y - start.y;
    if (!dy)
        return;
    const int x0 = int(start.x >> 32), x1 = int(end.x >> 32);
    const int y0 = int(start.y >> 32), y1 = int(end.y >> 32);
    const auto slopeX = fixedSlope(dx, dy);
    if (slopeX <= std::numeric_limits<int>::min() || slopeX >= std::numeric_limits<int>::max())
        return;
    // Inside one column or across a single boundary, mergeEdge needs no
    // reciprocal slope. Only near-vertical edges can reach its sentinel.
    auto slopeY = std::int64_t{0};
    bool haveReciprocal = false;
    if (x0 != x1 && std::abs(dx) <= (std::abs(dy) >> 18)) {
        slopeY = fixedSlope(dy, std::abs(dx));
        haveReciprocal = true;
    }
    const int firstRow = std::max(bottom, std::min(y0, y1) >> 12);
    const int lastRow = std::min(topRow, (std::max(y0, y1) + grid - 1) >> 12);
    const bool vertical = x0 == x1 || slopeY <= -std::numeric_limits<int>::max() ||
                          slopeY >= std::numeric_limits<int>::max();
    const int top = vertical ? grid - 1 : grid;
    const auto minY = std::min(start.y, end.y);
    for (int row = firstRow; row < lastRow; ++row) {
        // Reject edges wholly above the row's last grid coordinate
        // before discarding the 32 fractional bits from the clipped vertices.
        constexpr auto lastGridPoint = std::int64_t(grid - 1) << 32;
        if (minY > row * polygonUnit + lastGridPoint)
            continue;
        const int a = y0 - row * grid, b = y1 - row * grid;
        const int clippedA = std::clamp(a, 0, top), clippedB = std::clamp(b, 0, top);
        if (clippedA == clippedB)
            continue;
        if (vertical) {
            const int x = std::clamp(x0, left * grid, right * grid);
            mergeEdge(deltas + (row - bottom) * stride, left, x, x, clippedB - clippedA, 0);
            continue;
        }
        const int from = std::clamp(x0 + int((std::int64_t(slopeX) * (clippedA - a)) >> 12), left * grid, right * grid);
        const int to = std::clamp(x1 + int((std::int64_t(slopeX) * (clippedB - b)) >> 12), left * grid, right * grid);
        if (!haveReciprocal && (std::max(from, to) >> 12) - (std::min(from, to) >> 12) > 1) {
            slopeY = fixedSlope(dy, std::abs(dx));
            haveReciprocal = true;
        }
        mergeEdge(deltas + (row - bottom) * stride, left, from, to, clippedB - clippedA, int(slopeY));
    }
}

// RectClip drops collinear vertices, including vertices that split the native
// coverage calculation into separate segments at band boundaries.
inline void restoreBandVertices(Clipper2Lib::Paths64 &clipped, const Outline &outline,
                                const Clipper2Lib::Rect64 &band) {
    using namespace Clipper2Lib;
    std::vector<std::array<std::int64_t, 6>> vertices;
    for (std::size_t i = 0; i < outline.contours.size(); ++i) {
        const auto &path = outline.contours[i];
        // At a duplicated boundary start the ring can rotate back to the
        // penultimate vertex of the closing run before collinear cleanup.
        if (path.size() >= 5 && path.front().y == band.top) {
            const auto cap = path[path.size() - 3], joint = path[path.size() - 2], end = path.back();
            const bool horizontalReturn = end.y == band.top && outline.hasExplicitReturn(i) &&
                2 * joint.x == cap.x + end.x && 2 * joint.y == cap.y + end.y;
            const bool verticalRun = path[1].y < band.top && end.y > band.top &&
                cap.x == joint.x && joint.x == end.x && end.x != path.front().x;
            if ((horizontalReturn || verticalRun) && cap.y < band.bottom &&
                cap.y > joint.y && joint.y > end.y)
                vertices.push_back({cap.x, cap.y, end.x, end.y, joint.x, joint.y});
        }
        // An explicit oblique return can move the ring start to the midpoint.
        // A vertical return leaves its predecessor eligible for collinear cleanup.
        if (band.top == 0 && path.size() >= 5 && path.front().y == band.top) {
            if (!outline.hasClipClosure(i)) continue;
            const auto from = path[path.size() - 3], middle = path[path.size() - 2], to = path.back();
            // Boundary cleanup can divide the contour into separate rings. Union
            // then simplifies the midpoint from the original ring start.
            if (band.top < to.y && to.y < middle.y && middle.y < from.y && from.y < band.bottom &&
                to.x != path.front().x && from.x != to.x &&
                2 * middle.x == from.x + to.x && 2 * middle.y == from.y + to.y &&
                RectClip(band, path).size() == 1)
                vertices.push_back({from.x, from.y, to.x, to.y, middle.x, middle.y});
            continue;
        }
        if (band.top == 0) continue;
        if (path.size() >= 5 && path.front().y == band.bottom) {
            const bool horizontalClose = path.back().y == band.bottom;
            const auto cap = horizontalClose ? path.back() : path.front();
            const auto terminal = horizontalClose ? std::prev(path.end()) : path.end();
            auto run = terminal;
            auto previous = cap;
            while (run > path.begin() + 1 && std::prev(run)->x == cap.x && std::prev(run)->y < previous.y) {
                --run;
                previous = *run;
            }
            const auto firstInside = std::ranges::upper_bound(run, terminal, band.top, {}, &Point64::y);
            if (firstInside > run && firstInside < std::prev(terminal) &&
                std::prev(firstInside)->y < band.top && firstInside->y < band.bottom) {
                // Entering the cap on a vertical edge before a horizontal
                // close keeps its last interior vertex. The direct vertical
                // return keeps the first vertex after the lower boundary.
                const auto split = horizontalClose ? *std::prev(terminal) : *firstInside;
                vertices.push_back({cap.x, band.top, cap.x, band.bottom, split.x, split.y});
            }
        }
        // Keep an oblique midpoint when the source contour starts on the same
        // lower boundary as the directed run's endpoint.
        if (path.size() < 3 || path.front().y != band.top) continue;
        // A clipped closing run rotates the ring start back across the final
        // vertex. A longer vertical run retains its preceding interior joint.
        if (path.size() >= 5 && path[1].y > band.top) {
            const auto start = path.front(), end = path.back();
            const auto joint = path[path.size() - 2], cap = path[path.size() - 3];
            if (start.x == end.x && end.x == joint.x && joint.x == cap.x &&
                start.y < end.y && end.y < joint.y && joint.y < cap.y && cap.y < band.bottom)
                vertices.push_back({cap.x, cap.y, start.x, start.y, joint.x, joint.y});
        }
        auto from = path[path.size() - 2], middle = path.back();
        for (const auto &to : path) {
            if (band.top < from.y && from.y < band.bottom &&
                to.y == band.top && from.x != to.x &&
                (&to != &path.front() || !outline.hasExplicitReturn(i) || path[1].y >= band.top) &&
                2 * middle.x == from.x + to.x && 2 * middle.y == from.y + to.y)
                vertices.push_back({from.x, from.y, to.x, to.y, middle.x, middle.y});
            from = middle;
            middle = to;
        }
    }
    if (vertices.empty()) return;
    std::ranges::sort(vertices);
    for (auto &ring : clipped) {
        if (ring.empty()) continue;
        Path64 restored;
        restored.reserve(ring.size());
        auto from = ring.back();
        constexpr auto lowest = std::numeric_limits<std::int64_t>::min();
        for (const auto &to : ring) {
            const std::array key{from.x, from.y, to.x, to.y, lowest, lowest};
            const auto point = std::ranges::lower_bound(vertices, key);
            if (point != vertices.end() && (*point)[0] == from.x && (*point)[1] == from.y &&
                (*point)[2] == to.x && (*point)[3] == to.y)
                restored.emplace_back((*point)[4], (*point)[5]);
            restored.push_back(to);
            from = to;
        }
        ring = std::move(restored);
    }
}

inline void simplifyClippedObliqueHead(Clipper2Lib::Path64 &ring, const Clipper2Lib::Rect64 &slab,
                                       const Clipper2Lib::Paths64 &source, bool shortTerminalBand) {
    if (ring.size() < 4) return;
    const auto before = ring.back(), joint = ring.front(), next = ring[1];
    const bool upperExit = before.y < joint.y && joint.y < next.y && next.y == slab.bottom;
    const bool lowerExit = before.y > joint.y && joint.y > next.y && next.y >= slab.top;
    if ((!upperExit && !lowerExit) || before.x == next.x || !Clipper2Lib::IsCollinear(before, joint, next))
        return;

    // The lower run can reach the boundary through a vertical turn or an oblique continuation.
    const std::size_t exit = lowerExit && next.y != slab.top ? 2 : 1;
    const auto intersection = ring[exit];
    const auto boundary = upperExit ? slab.bottom : slab.top;
    const bool terminalContinuation = lowerExit && exit == 2 && shortTerminalBand &&
        joint.x - before.x == next.x - joint.x && joint.y - before.y == next.y - joint.y &&
        (before.x > next.x ? intersection.x < next.x : intersection.x > next.x);
    if ((intersection.x != next.x && !terminalContinuation) ||
        intersection.y != boundary || ring[exit + 1].y != boundary)
        return;
    if (terminalContinuation || std::ranges::none_of(source, [&](const auto &contour) {
        return std::ranges::find(contour, intersection) != contour.end();
    }))
        ring.erase(ring.begin());
}

// Rectangular clipping may leave a redundant collinear vertex at the ring
// start. Look up its source neighbors to distinguish it from a retained joint.
inline void simplifyClippedReturn(Clipper2Lib::Path64 &ring, const Clipper2Lib::Rect64 &band,
                                  const Clipper2Lib::Paths64 &contours) {
    if (ring.size() < 4) return;
    const auto before = ring.back(), head = ring.front(), next = ring[1];
    if (!Clipper2Lib::IsCollinear(before, head, next)) return;
    const bool bevel = before.y == band.top && before.x == next.x &&
        before.y < head.y && head.y < next.y && ring[2].x != next.x && ring[2].y == band.top;
    const bool oblique = next.y == band.top && before.x != next.x && before.y > head.y && head.y > next.y;
    if (!bevel && !oblique) return;
    for (const auto &source : contours) {
        if (source.size() < 5) continue;
        if (bevel && source.front().y < band.top &&
            source.back().y == head.y && Clipper2Lib::IsCollinear(next, source.back(), source.front()) &&
            source[source.size() - 2] == next && source[source.size() - 3] == head) {
            ring.erase(ring.begin());
            return;
        }
        if (oblique && source.front() == next && source[1].y < band.top) {
            auto i = source.size();
            while (i && Clipper2Lib::IsCollinear(before, next, source[i - 1])) --i;
            if (source.size() - i >= 4 && source[i] == before &&
                std::ranges::find(source.begin() + i, source.end() - 2, head) != source.end() - 2) {
                ring.erase(ring.begin());
                return;
            }
        }
    }
}

inline void simplifyClippedVerticalHead(Clipper2Lib::Path64 &ring, const Clipper2Lib::Rect64 &slab,
                                        const std::vector<std::array<std::int64_t, 2>> &closures) {
    if (ring.size() < 4) return;
    const auto previous = ring.back(), joint = ring.front(), next = ring[1];
    // RectClip can return a cap intersection one unit below its boundary.
    const auto cap = next.y + 1 == slab.top || next.y + 1 == slab.bottom ? next.y + 1 : next.y;
    if (previous.x == joint.x && joint.x == next.x &&
        std::min(previous.y, next.y) < joint.y && joint.y < std::max(previous.y, next.y) &&
        std::ranges::binary_search(closures, std::array{joint.x, cap}))
        ring.erase(ring.begin());
}

inline bool descendsThroughContourStart(const Clipper2Lib::Path64 &source, Clipper2Lib::Point64 joint,
                                        std::int64_t bandStart,
                                        const std::vector<std::array<std::int64_t, 3>> &quadratics) {
    if (source.size() < 4) return false;
    const auto start = source.front(), last = source.back();
    if (start.x != joint.x || last.x != start.x ||
        !(bandStart < start.y && start.y < last.y && last.y <= joint.y) ||
        !(std::ranges::binary_search(quadratics, std::array{start.x, start.y, joint.y}) ||
          std::ranges::binary_search(quadratics, std::array{start.x, last.y, joint.y})))
        return false;
    auto previous = start;
    for (auto point = source.begin() + 1; point != source.end(); ++point) {
        if (point->x != start.x || point->y >= previous.y) break;
        if (point->y < bandStart) return true;
        previous = *point;
    }
    return false;
}

template <typename WriteBand>
inline void accumulatePolygons(const Outline &outline, int left, int right, int bottom,
                               int top, int stride, bool preserveCollinear, bool joinBandEdges,
                               WriteBand writeBand) {
    // Clip in 16-row bands and keep 32 fractional bits below the
    // 12-bit coverage grid. Compute slopes from the clipped endpoints at that precision.
    using namespace Clipper2Lib;
    const auto quadratics = outline.sortedVerticalQuadratics();
    const auto descending = outline.sortedDescendingQuadratics();
    const auto closingSplits = outline.closingVerticalSplits();
    const bool keepClosure = preserveCollinear && (!joinBandEdges || outline.trackClosingVerticalRuns);
    // A contour with no area can still set the origin of the clipping bands.
    // Advance to the first band containing ink so blank rows need no storage.
    int origin = bottom;
    for (const auto &contour : outline.contours)
        origin = std::min(origin, int(contour.front().y >> polygonFraction));
    const int firstBand = bottom - (bottom - origin) % polygonBandHeight;
    std::vector<Rect64> bounds;
    if (top - firstBand > polygonBandHeight) {
        bounds.reserve(outline.contours.size());
        for (const auto &contour : outline.contours) bounds.push_back(GetBounds(contour));
    }
    Path64 repeated;
    // Reuse the signed area buffer across bands, even for outlines larger than the target surface.
    std::vector<int> deltas(std::size_t(stride) * std::min(polygonBandHeight, top - bottom));
    Clipper64 clipper;
    clipper.PreserveCollinear(preserveCollinear);
    for (int band = firstBand; band < top; band += polygonBandHeight) {
        const int firstRow = std::max(bottom, band);
        const int bandEnd = std::min(top, band + polygonBandHeight);
        std::fill_n(deltas.begin(), std::size_t(stride) * (bandEnd - firstRow), 0);
        const Rect64 slab{-(std::int64_t(1) << 62), band * polygonUnit,
                         (std::int64_t(1) << 62) - 1, bandEnd * polygonUnit};
        const auto reachesUpperCap = [&] {
            return std::ranges::any_of(outline.contours, [&](const auto &source) {
                const auto [low, high] = std::ranges::minmax_element(source, {}, &Point64::y);
                return low->y <= slab.bottom && slab.bottom <= high->y;
            });
        };
        std::vector<std::array<std::int64_t, 2>> clippedVerticalClosures;
        Paths64 clipped;
        std::optional<RectClip64> rectangleClipper;
        for (std::size_t i = 0; i < outline.contours.size(); ++i) {
            const auto &contour = outline.contours[i];
            const auto box = bounds.empty() ? GetBounds(contour) : bounds[i];
            if (!slab.Intersects(box)) continue;
            const Path64* path = &contour;
            if (keepClosure && outline.hasClipClosure(i) && contour.size() >= 2) {
                const auto start = contour.front(), end = contour.back();
                const bool wrapsBaseline = slab.top == 0 && start.y == slab.top && contour.size() >= 5 &&
                    end.y == slab.top && contour[contour.size() - 2].y == slab.top &&
                    contour[1].y > slab.top && contour[1].x != start.x && box.bottom > slab.bottom;
                if ((slab.top < start.y && start.y < slab.bottom) ||
                    (outline.trackClosingVerticalRuns && (start.y == slab.bottom || wrapsBaseline))) {
                    repeated.assign(contour.begin(), contour.end());
                    repeated.push_back(start);
                    path = &repeated;
                } else if (outline.trackClosingVerticalRuns && contour.size() >= 3 && start.x == end.x) {
                    if (start.y < slab.top && slab.top < end.y)
                        clippedVerticalClosures.push_back({start.x, slab.top});
                    else if (end.y < slab.bottom && slab.bottom < start.y)
                        clippedVerticalClosures.push_back({start.x, slab.bottom});
                }
            }
            if (path->size() < 3) continue;
            if (slab.Contains(box)) clipped.push_back(*path);
            else {
                if (!rectangleClipper) rectangleClipper.emplace(slab);
                rectangleClipper->AppendCrossingPath(*path, box, clipped);
            }
        }
        if (band != firstBand) clipper.Clear();
        if (outline.trackClosingVerticalRuns) {
            for (auto &ring : clipped) {
                simplifyClippedReturn(ring, slab, outline.contours);
                simplifyClippedObliqueHead(ring, slab, outline.contours,
                                           bandEnd == top && bandEnd - band < polygonBandHeight);
            }
        }
        if (preserveCollinear) restoreBandVertices(clipped, outline, slab);
        if (!clippedVerticalClosures.empty()) {
            std::ranges::sort(clippedVerticalClosures);
            for (auto &ring : clipped)
                simplifyClippedVerticalHead(ring, slab, clippedVerticalClosures);
        }
        if (outline.trackClosingVerticalRuns && bandEnd == top && bandEnd - band < polygonBandHeight &&
            clipped.size() == 1 && clipped.front().size() >= 4) {
            auto &ring = clipped.front();
            const auto previous = ring.back(), joint = ring.front(), next = ring[1];
            if (previous.x == joint.x && joint.x == next.x &&
                previous.y < joint.y && joint.y < next.y && next.y == slab.bottom) {
                auto from = ring.back();
                const bool orthogonal = std::ranges::all_of(ring, [&](const auto &point) {
                    const bool aligned = from.x == point.x || from.y == point.y;
                    from = point;
                    return aligned;
                });
                // Union drops the redundant head of an orthogonal contour that reaches the terminal cap.
                if (orthogonal) ring.erase(ring.begin());
            }
        }
        clipper.AddSubject(clipped);
        Paths64 polygons;
        clipper.Execute(ClipType::Union, FillRule::NonZero, polygons);
        for (const auto &contour : polygons) {
            // At the lowest vertex, an upward run cannot straddle the iteration boundary.
            const auto first = joinBandEdges ? std::ranges::min_element(contour, {}, &Point64::y) : contour.end() - 1;
            auto previous = *first;
            auto position = first;
            for (std::size_t i = 0; i < contour.size(); ++i) {
                if (++position == contour.end()) position = contour.begin();
                const auto next = *position;
                if (joinBandEdges && previous.x == next.x && previous.y < next.y) {
                    const auto step = [&](auto i) { return ++i == contour.end() ? contour.begin() : i; };
                    const auto followingPosition = step(position);
                    const auto following = *followingPosition;
                    // A clipped upward edge can end in two pieces on the same row.
                    // Combine those pieces before dividing the signed area.
                    const bool splitTail = previous.y == band * polygonUnit &&
                        (next.y >> polygonFraction) == ((following.y - 1) >> polygonFraction);
                    const bool fillsBand = previous.y == band * polygonUnit && following.y == bandEnd * polygonUnit;
                    if (next.x == following.x && next.y < following.y) {
                        // Two upward edges in a self-overlapping clipped ring can
                        // have the same endpoint. Union emits the outer edge once.
                        if (outline.trackClosingVerticalRuns && following.y == slab.bottom &&
                            std::ranges::any_of(clipped, [&](const auto &ring) {
                                bool outer = false, inner = false;
                                auto from = ring.back();
                                for (const auto &to : ring) {
                                    if (to == following) {
                                        outer |= from == previous;
                                        inner |= from == next;
                                    }
                                    from = to;
                                }
                                if (!outer || !inner) return false;
                                // An outer edge encountered second subsumes the earlier
                                // inner edge. The opposite insertion order keeps the joint.
                                return std::ranges::any_of(outline.contours, [&](const auto &source) {
                                    const auto joint = std::ranges::find(source, next);
                                    return joint != source.end() &&
                                        std::find(std::next(joint), source.end(), previous) != source.end();
                                });
                            })) continue;
                        const bool join = outline.trackVerticalQuadratics
                            ? splitTail && std::ranges::binary_search(quadratics,
                                  std::array{next.x, next.y, following.y})
                            : splitTail || fillsBand;
                        if (join) continue;
                        // A rounded-up terminal band still keeps the two source segments.
                        const bool entersFullBand = bandEnd < top && bandEnd - band == polygonBandHeight && previous.y == slab.top;
                        const bool equalSegments = std::abs((next.y - previous.y) - (following.y - next.y)) <=
                            polygonUnit / grid;
                        const auto after = *step(followingPosition);
                        const bool endsRun = after.x != following.x || after.y <= following.y;
                        const bool extendsPastFirstRow = following.y > (band + 1) * polygonUnit;
                        if (entersFullBand && extendsPastFirstRow && endsRun &&
                            std::ranges::binary_search(descending, std::array{next.x, previous.y, next.y}) &&
                            std::ranges::binary_search(descending, std::array{next.x, next.y, following.y}) &&
                            reachesUpperCap()) {
                            // A distant contour can extend the glyph without reaching this cap.
                            // For unequal pieces, join only a clipped ring's redundant starting vertex.
                            const bool clippedHead = !equalSegments && outline.trackClosingVerticalRuns &&
                                std::ranges::any_of(clipped, [&](const auto &ring) {
                                    return ring.size() > 3 && ring.front() == next && ring.back() == following &&
                                           ring[1] == previous && std::ranges::any_of(ring, [&](const auto vertex) {
                                               return vertex.y == slab.bottom;
                                           });
                                });
                            // A separate clipped ring can reach the cap while this entire ring
                            // passes through clipping with its original subdivisions.
                            const bool ringReachesCap = std::ranges::any_of(contour, [&](const auto vertex) {
                                return vertex.y == slab.bottom;
                            });
                            if (clippedHead || (equalSegments && (clipped.size() == 1 || ringReachesCap))) continue;
                        }
                        if (!descending.empty() && fillsBand) {
                            const auto edge = std::ranges::lower_bound(descending,
                                std::array{next.x, next.y, following.y});
                            if (edge != descending.end() && (*edge)[0] == next.x && (*edge)[1] == next.y) {
                                // A clipped rectangle supplies a separate edge through the lower part of the run.
                                const bool joinsRectangle = std::ranges::any_of(clipped, [&](const auto &ring) {
                                    if (ring.size() != 4) return false;
                                    const auto [low, high] = std::ranges::minmax_element(ring, {}, &Point64::y);
                                    if (low->y != slab.top || high->y != next.y) return false;
                                    const auto [leftCorner, rightCorner] = std::ranges::minmax_element(ring, {}, &Point64::x);
                                    if (leftCorner->x == rightCorner->x) return false;
                                    return std::ranges::find(ring, next) != ring.end() &&
                                           std::ranges::find(ring, previous) != ring.end() &&
                                           std::ranges::count(ring, next.y, &Point64::y) == 2 &&
                                           std::ranges::count(ring, previous.y, &Point64::y) == 2 &&
                                           std::ranges::count(ring, leftCorner->x, &Point64::x) == 2 &&
                                           std::ranges::count(ring, rightCorner->x, &Point64::x) == 2;
                                });
                                // A descending return can also continue through the
                                // source contour's start into the band below it.
                                const bool continuesThroughStart = outline.trackClosingVerticalRuns &&
                                    std::ranges::any_of(outline.contours, [&](const auto &source) {
                                        return descendsThroughContourStart(source, next, slab.top, descending);
                                    });
                                if (!joinsRectangle && !continuesThroughStart) continue;
                            }
                        }
                    }
                }
                if (!closingSplits.empty() && previous.x == next.x && next.y == slab.top && previous.y > next.y) {
                    // Keep the split when the band enters through the preceding source segment.
                    const auto split = std::ranges::upper_bound(closingSplits,
                        std::array{previous.x, previous.y, next.y, std::numeric_limits<std::int64_t>::max()});
                    if (split != closingSplits.end() && (*split)[0] == previous.x &&
                        (*split)[1] == previous.y && (*split)[2] < previous.y && (*split)[3] < next.y) {
                        const Point64 joint{previous.x, (*split)[2]};
                        // A source that crosses the lower cap repeatedly can
                        // be split into separate rings during boundary cleanup.
                        // The cleaned terminal ring no longer carries that joint.
                        const bool disconnected =
                            std::ranges::any_of(outline.contours, [&](const auto &source) {
                                const auto size = source.size();
                                if (size < 4 || source.front().y != previous.y ||
                                    source.back() != previous || source[size - 2] != joint)
                                    return false;
                                int crossings = 0;
                                auto before = source.back();
                                for (const auto point : source) {
                                    if ((before.y < slab.top) != (point.y < slab.top) && ++crossings > 2)
                                        return (bandEnd == top && bandEnd - band < polygonBandHeight) ||
                                            RectClip(slab, source).size() > 1;
                                    before = point;
                                }
                                return false;
                            });
                        if (!disconnected) {
                            accumulateEdge(previous, joint, deltas.data(), left, right, firstRow, bandEnd, stride);
                            previous = joint;
                        }
                    }
                }
                accumulateEdge(previous, next, deltas.data(), left, right, firstRow, bandEnd, stride);
                previous = next;
            }
        }
        writeBand(deltas.data(), firstRow, bandEnd);
    }
}

inline std::uint8_t blendCoverage(int alpha, int background, bool maximum) {
    return maximum ? std::max(alpha, background) : alpha + background * (255 - alpha) / 255;
}

struct GlyphMask {
    int left{}, top{}, width{}, height{};
    std::vector<std::uint8_t> alpha;

    void composite(std::uint8_t *target, int targetWidth, int targetHeight, int anchor,
                   int baseline, bool maximum) const {
        const int x = anchor + left, y = baseline - top;
        const int begin = std::max(0, -x), end = std::min(width, targetWidth - x);
        if (begin >= end) return;
        for (int row = std::max(0, -y); row < std::min(height, targetHeight - y); ++row) {
            auto *out = target + (y + row) * targetWidth + (x + begin);
            const auto *in = alpha.data() + row * width + begin;
            for (int i = 0; i < end - begin; ++i)
                out[i] = blendCoverage(in[i], out[i], maximum);
        }
    }
};

inline bool draw(const Outline &outline, std::uint8_t *target, int width, int height, int anchor,
                 int baseline, bool combineGlyphMasks, bool preserveCollinear = true, bool joinBandEdges = false,
                 GlyphMask *capture = nullptr) {
    if (!outline.edgeCount()) return true;
    const auto [x0, x1, y0, y1] = outline.bounds();
    if (x0 < -maxOutlineX || x1 > maxOutlineX || y0 < -maxOutlineY || y1 > maxOutlineY)
        return false;
    const int left = int(std::floor(x0)), right = int(std::ceil(x1));
    const int bottom = int(std::floor(y0)), top = int(std::ceil(y1));
    // Capture the uncomposited mask only when the entire glyph is visible.
    // One slot retains at most 16 KiB, independent of the target surface.
    if (capture && right > left && top > bottom && (right - left) * (top - bottom) <= 16384 &&
        anchor + left >= 0 && anchor + right <= width && baseline - top >= 0 && baseline - bottom <= height) {
        capture->left = left;
        capture->top = top;
        capture->width = right - left;
        capture->height = top - bottom;
        capture->alpha.resize(capture->width * capture->height);
    } else {
        capture = nullptr;
    }
    const int stride = right - left + 2;
    const int firstColumn = std::max(0, -anchor - left);
    const int lastColumn = std::min(right - left, width - anchor - left);
    const auto writeBand = [&](const int *deltas, int firstRow, int bandEnd) {
        if (firstColumn >= lastColumn) return;
        for (int row = std::max(firstRow, baseline - height); row < std::min(bandEnd, baseline); ++row) {
            const auto *delta = deltas + (row - firstRow) * stride;
            auto *line = target + (baseline - 1 - row) * width;
            int windingArea = 0;
            int col = 0;
            for (; col < firstColumn; ++col)
                windingArea += delta[col];
            auto* out = line + (anchor + left + col);
            auto* saved = capture ? capture->alpha.data() + (top - 1 - row) * capture->width + col : nullptr;
            const auto coverage = [&](int change) {
                windingArea += change;
                return std::uint8_t(std::min(255, std::abs(windingArea) >> 4));
            };
            for (; col + 4 <= lastColumn; col += 4, out += 4) {
                std::array<std::uint8_t, 4> ink;
                for (int i = 0; i < 4; ++i) ink[i] = coverage(delta[col + i]);
                if (saved) {
                    std::memcpy(saved, ink.data(), 4);
                    saved += 4;
                }
                std::uint32_t background;
                std::memcpy(&background, out, sizeof(background));
                if (!background) std::memcpy(out, ink.data(), 4);
                else for (int i = 0; i < 4; ++i)
                    out[i] = blendCoverage(ink[i], out[i], combineGlyphMasks);
            }
            for (; col < lastColumn; ++col, ++out) {
                const auto alpha = coverage(delta[col]);
                if (saved) *saved++ = alpha;
                *out = blendCoverage(alpha, *out, combineGlyphMasks);
            }
        }
    };
    accumulatePolygons(outline, left, right, bottom, top, stride, preserveCollinear, joinBandEdges, writeBand);
    return true;
}
} // namespace contour_scan::detail
