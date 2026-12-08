#pragma once

#include "scan.hpp"

#include <array>
#include <bit>
#include <span>

namespace contour_scan::detail {

enum class PathEvents { Openings, HoleOpenings, OrderedPaint };

// distance is nonnegative and relativeSlope is positive for converging edges.
constexpr std::int64_t crossingGridOffset(std::int64_t distance, std::int64_t relativeSlope, bool strict) {
    return strict ? distance / relativeSlope + 1 : (distance + relativeSlope - 1) / relativeSlope;
}

inline bool filledPathCoverage(const Outline &outline, int width, int height, int anchor, int baseline,
                               std::span<double> areas, std::size_t &work, bool originalWinding = false,
                               bool boundaryCorrections = false, PathEvents pathEvents = PathEvents::Openings,
                               bool orderedVerticalRetraces = false) {
    using namespace Clipper2Lib;
    Paths64 paths;
    if (!originalWinding) {
        Clipper64 clipper;
        clipper.AddSubject(outline.contours);
        if (!clipper.Execute(ClipType::Union, FillRule::NonZero, paths)) return false;
    }

    struct SweepEdge {
        std::int64_t x, bottom, top, slope, inverseSlope, endX;
        int winding;
        std::size_t sourceOrder, insertionOrder;
        bool samplesMidpoint;
        bool enteredFromRight = false;

        std::int64_t scaledXAt(std::int64_t y) const {
            return x * grid + (samplesMidpoint ? 0 : slope * (y - bottom));
        }

        std::int64_t xAt(std::int64_t y) const {
            return x + (samplesMidpoint ? 0 : ((slope * (y - bottom)) >> 12));
        }

        // Integrate the signed area swept by this boundary from its top position.
        std::int64_t correction(std::int64_t a, std::int64_t b, std::int64_t l, std::int64_t r,
                                std::int64_t lo, std::int64_t hi) const {
            const auto first = std::max(l, std::min(a, b));
            const auto last = std::min(r, std::max(a, b));
            if (first >= last) return 0;
            const auto crossing = [&](std::int64_t boundary) {
                // An incoming edge can land on the right boundary at the first row sample.
                // Its intersection there still uses the reciprocal from the original edge.
                if (boundary == a && boundary != r) return lo;
                if (boundary == b) return hi;
                // The reciprocal calculation keeps its original edge origin and remainder.
                return bottom + ((inverseSlope * (boundary - x)) >> 12);
            };
            return (last - first) * (crossing(first) + crossing(last) - 2 * lo) * (a < b ? 1 : -1);
        }

        // Twice the area inside one column on the chosen side of the edge.
        std::int64_t area(std::int64_t a, std::int64_t b, std::int64_t bound,
                          std::int64_t lo, std::int64_t hi, int side) const {
            const auto first = (bound - a) * side, last = (bound - b) * side;
            if (std::min(first, last) >= grid) return 2 * grid * (hi - lo);
            if (std::max(first, last) <= 0) return 0;
            const auto crossing = [&](std::int64_t boundary) {
                return std::clamp(bottom + ((inverseSlope * (boundary - x)) >> 12), lo, hi);
            };
            const auto farBound = bound - side * grid;
            const auto widths = std::clamp<std::int64_t>(first, 0, grid) + std::clamp<std::int64_t>(last, 0, grid);
            if (first < last) {
                const auto start = first < 0 ? crossing(bound) : lo;
                const auto end = last > grid ? crossing(farBound) : hi;
                return widths * std::max(std::int64_t(0), end - start) + 2 * grid * (hi - end);
            }
            const auto start = first > grid ? crossing(farBound) : lo;
            const auto end = last < 0 ? crossing(bound) : hi;
            return widths * std::max(std::int64_t(0), end - start) + 2 * grid * (start - lo);
        }
    };

    std::vector<SweepEdge> edges;
    const auto appendEdge = [&](Point64 from, Point64 to) {
        if (from.y == to.y) return;
        const bool rising = from.y < to.y;
        const auto &a = rising ? from : to, &b = rising ? to : from;
        const auto bottom = a.y, top = b.y;
        const auto dx = b.x - a.x, dy = top - bottom;
        const auto slope = dx * grid / dy;
        // An edge whose fixed-point slope vanishes spans the midpoint of its endpoints.
        const bool verticalized = boundaryCorrections && slope == 0 && std::abs(dx) == 1;
        const auto inverse = dx && !verticalized ? dy * grid / dx : 0;
        // A zero reciprocal also samples the midpoint. Keep its signed slope for event order.
        const bool samplesMidpoint = boundaryCorrections && slope != 0 && inverse == 0;
        const auto x = verticalized || samplesMidpoint ? (a.x + b.x) >> 1 : a.x;
        const auto endX = verticalized || samplesMidpoint ? x : b.x;
        edges.push_back({x, bottom, top, slope, inverse, endX,
                         rising ? 1 : -1, edges.size(), edges.size(), samplesMidpoint});
    };
    if (orderedVerticalRetraces) {
        // Keep implicit closing edges in drawing order for the retrace events.
        const auto fixedVertex = [](Point p) -> Point64 {
            return {std::int64_t(std::clamp(p.x, -16384., 16384.) * grid),
                    std::int64_t(std::clamp(p.y, -1024., 1024.) * grid)};
        };
        for (const auto &edge : outline.edges)
            appendEdge(fixedVertex(edge.from), fixedVertex(edge.to));
    } else {
        for (const auto &path : originalWinding ? outline.contours : paths) {
            if (path.empty()) continue;
            const auto first = edges.size();
            const bool hasClosingEdge = (path.back().y >> 32) != (path.front().y >> 32);
            auto previous = path.back();
            for (const auto point : path) {
                appendEdge({previous.x >> 32, previous.y >> 32}, {point.x >> 32, point.y >> 32});
                previous = point;
            }
            if (originalWinding && boundaryCorrections && hasClosingEdge) {
                // Polygon traversal visits the closing edge first. The sweep allocates it last.
                edges[first].insertionOrder = edges.size() - 1;
                for (auto i = first + 1; i < edges.size(); ++i)
                    --edges[i].insertionOrder;
            }
        }
    }
    std::ranges::fill(areas, 0.);
    if (edges.empty()) return true;
    // The edge pool grows in blocks of 39, 78, 156, and so on.
    const auto poolBlock = [](const SweepEdge &edge) {
        constexpr std::size_t firstEdgeBlock = 39;
        return std::bit_width(edge.insertionOrder / firstEdgeBlock + 1);
    };
    const auto eventBefore = [&](const SweepEdge &a, const SweepEdge &b) {
        // Starts at the same height visit older blocks first and reverse order within a block.
        const auto aBlock = poolBlock(a), bBlock = poolBlock(b);
        return aBlock != bBlock ? aBlock < bBlock : a.insertionOrder > b.insertionOrder;
    };
    const auto retraces = [](const SweepEdge *a, const SweepEdge *b) {
        return a && b && a->x == b->x && a->bottom == b->bottom && a->top == b->top &&
            a->slope == b->slope && a->winding != b->winding;
    };
    const bool trackSolidEvents = pathEvents == PathEvents::OrderedPaint;
    const bool trackHoleEvents = pathEvents != PathEvents::Openings;
    if (orderedVerticalRetraces) {
        std::ranges::sort(edges, [&](const auto &a, const auto &b) {
            return a.bottom != b.bottom ? a.bottom < b.bottom : eventBefore(a, b);
        });
        for (std::size_t i = 1; i < edges.size(); ++i) {
            auto &edge = edges[i];
            const auto &previous = edges[i - 1];
            edge.enteredFromRight = previous.bottom == edge.bottom &&
                (previous.x > edge.x || (previous.x == edge.x && previous.slope > edge.slope));
        }
    } else {
        std::ranges::sort(edges, {}, &SweepEdge::bottom);
    }

    const auto spend = [&](std::size_t cost) {
        if (cost > work) return false;
        work -= cost;
        return true;
    };
    const auto previousArrival = [&](const SweepEdge &edge) {
        const SweepEdge *previous = nullptr;
        for (const auto &arrival : edges) {
            if (arrival.bottom > edge.bottom) break;
            if (arrival.bottom == edge.bottom && eventBefore(arrival, edge) &&
                (!previous || eventBefore(*previous, arrival)))
                previous = &arrival;
        }
        return previous;
    };
    // Cache the crossing height by source edge, so the event remains available after
    // the falling boundary leaves the active list and across clipped starting rows.
    constexpr auto uncheckedCrossing = std::numeric_limits<std::int64_t>::min();
    constexpr auto noCrossing = std::numeric_limits<std::int64_t>::max();
    std::vector<std::int64_t> verticalReturnCrossings;
    enum class ArrivalSide : std::uint8_t { Unknown, Left, Right };
    std::vector<ArrivalSide> arrivalSides;
    const auto findVerticalReturnCrossing = [&](const SweepEdge &rising, int winding, std::int64_t &crossing) {
        const auto departures = std::ranges::equal_range(edges, rising.bottom, {}, &SweepEdge::bottom);
        if (!spend(departures.size())) return false;
        crossing = noCrossing;
        for (const auto &falling : departures) {
            if (falling.x != rising.endX || falling.slope >= 0 || falling.winding != -winding ||
                falling.top >= rising.top || falling.x <= rising.x)
                continue;
            const auto first = rising.bottom + (falling.x - rising.x) * grid / (rising.slope - falling.slope) + 1;
            if (first >= falling.top || first >= crossing) continue;
            if (!spend(edges.size())) return false;
            const auto vertical = std::ranges::find_if(edges, [&](const auto &edge) {
                return !edge.slope && edge.bottom < rising.bottom && edge.top == falling.top &&
                    edge.x == falling.endX && edge.winding == winding;
            });
            if (vertical == edges.end()) continue;
            const auto starts = std::ranges::equal_range(edges, vertical->bottom, {}, &SweepEdge::bottom);
            if (!spend(starts.size())) return false;
            if (std::ranges::any_of(starts, [&](const auto &edge) {
                return !edge.slope && edge.top == vertical->top && edge.x > rising.endX && edge.winding == -winding;
            }))
                crossing = first;
        }
        return true;
    };
    std::vector<const SweepEdge *> active;
    std::vector<std::pair<std::size_t, std::array<const SweepEdge *, 3>>> coverageReorders;
    std::vector<std::size_t> retainedCrossings;
    auto next = edges.begin();
    const auto visibleTop = std::int64_t(baseline) * grid;
    auto y = std::max(std::int64_t(baseline - height) * grid, next->bottom);
    auto intersectionCut = std::numeric_limits<std::int64_t>::min();
    while (y < visibleTop) {
        const bool atIntersection = intersectionCut == y;
        if (!spend(active.size() + 1)) return false;
        std::erase_if(active, [&](const auto *edge) { return edge->top <= y; });
        while (next != edges.end() && next->bottom <= y) {
            if (next->top > y) active.push_back(&*next);
            ++next;
        }
        if (active.empty()) {
            if (next == edges.end()) break;
            y = next->bottom;
            continue;
        }

        // End the strip at the next vertex or pixel boundary. The edge order is constant inside it.
        auto top = std::min(visibleTop, ((y >> 12) + 1) * grid);
        if (next != edges.end()) top = std::min(top, next->bottom);
        for (const auto *edge : active) top = std::min(top, edge->top);
        if ((!originalWinding && active.size() % 2 != 0) || !spend(active.size() * std::bit_width(active.size())))
            return false;
        if (originalWinding) {
            // Keep the fractional x position when finding which edges meet first.
            std::ranges::stable_sort(active, [&](const auto *a, const auto *b) {
                const auto xa = a->scaledXAt(y), xb = b->scaledXAt(y);
                if (xa != xb) return xa < xb;
                if (!orderedVerticalRetraces || a->slope || b->slope) return a->slope < b->slope;
                if (a->bottom != b->bottom) return a->bottom < b->bottom;
                return eventBefore(*a, *b);
            });
            int windingAtLeft = active.front()->winding;
            for (std::size_t i = 1; i < active.size(); ++i) {
                const auto *left = active[i - 1], *right = active[i];
                const bool entering = windingAtLeft == left->winding;
                windingAtLeft += right->winding;
                const auto relativeSlope = left->slope - right->slope;
                const auto distance = right->scaledXAt(y) - left->scaledXAt(y);
                if (boundaryCorrections && pathEvents == PathEvents::HoleOpenings && !distance &&
                    relativeSlope < 0 && left->bottom == y && right->bottom == y &&
                    left->winding == right->winding && (left->slope > 0 || right->slope < 0)) {
                    const bool descending = right->slope < 0;
                    const auto &steeper = *(descending ? left : right);
                    if (eventBefore(*right, *left)) {
                        if (!spend(edges.size())) return false;
                        const auto incoming = std::ranges::count_if(edges, [&](const auto &edge) {
                            return edge.top == y && edge.endX == steeper.x && edge.winding == steeper.winding &&
                                (descending ? edge.slope > 0 : edge.slope < 0);
                        });
                        // A two-edge turn queues a sample when the rightward departure enters first.
                        if (incoming == 2) top = std::min(top, y + 1);
                    }
                }
                if (boundaryCorrections && trackSolidEvents && !distance && i >= 4 && i + 2 < active.size() &&
                    left->bottom == y && right->bottom == y && left->slope < 0 && right->slope > 0 &&
                    left->winding != right->winding && left->top == right->top &&
                    retraces(active[i - 2], left) && retraces(right, active[i + 1])) {
                    const auto &before = *active[i - 3], &after = *active[i + 2];
                    const auto &crossing = *active[i - 4];
                    const bool meetsBefore = crossing.slope == -right->slope && crossing.bottom < y &&
                        crossing.winding != before.winding && crossing.scaledXAt(y) == before.scaledXAt(y);
                    if (meetsBefore && !before.slope && !after.slope && before.top == left->top && after.top == right->top &&
                        before.x == left->endX && after.x == right->endX) {
                        if (!spend(edges.size())) return false;
                        // A crossing at this branch keeps one sample of the preceding vertical.
                        unsigned incoming = 0;
                        for (const auto &edge : edges)
                            if (!edge.slope && edge.top == y && edge.x == left->x)
                                incoming |= edge.winding > 0 ? 1 : 2;
                        if (incoming == 3) {
                            top = std::min(top, y + 1);
                            retainedCrossings.push_back(i - 4);
                        }
                    }
                }
                if (boundaryCorrections && trackSolidEvents && !distance && left->bottom == y &&
                    right->bottom == y && left->slope < 0 && right->slope >= 0 &&
                    left->winding != right->winding && i > 1 && i + 1 < active.size()) {
                    const auto &before = *active[i - 2], &after = *active[i + 1];
                    // Opposite winding pairs can queue a one-unit strip where four branches start together.
                    // Both falling edges and both rising edges (including a vertical boundary) share the same opening.
                    if (before.bottom == y && after.bottom == y && before.x == left->x && after.x == left->x &&
                        before.slope < left->slope && after.slope > right->slope &&
                        before.winding == left->winding && after.winding == right->winding)
                        top = std::min(top, y + 1);
                }
                if (boundaryCorrections && relativeSlope && !distance &&
                    left->bottom == y && right->bottom == y && left->slope && right->slope &&
                    (left->slope < 0) == (right->slope < 0)) {
                    const auto *previous = i > 1 ? active[i - 2] : nullptr;
                    const auto *following = i + 1 < active.size() ? active[i + 1] : nullptr;
                    // An intersection scheduled before a retrace cancels still splits the strip.
                    const bool interleavedRetraces = retraces(previous, left) && retraces(right, following) &&
                        eventBefore(*following, *previous);
                    const bool canceledCrossing = interleavedRetraces || (retraces(previous, left) && (eventBefore(*right, *previous) ||
                        eventBefore(*right, *left))) || (retraces(right, following) &&
                        (eventBefore(*right, *left) || eventBefore(*following, *left)));
                    const bool opposite = left->winding != right->winding;
                    const bool shortPair = left->top == right->top && left->top - y < grid / 4 &&
                        std::abs(left->xAt(left->top) - right->xAt(right->top)) < grid / 256;
                    const bool sameRow = (y >> 12) == (left->top >> 12);
                    const bool rightArrivesFirst = eventBefore(*right, *left);
                    const bool reverseArrival = left->slope > 0 && rightArrivesFirst;
                    const bool earlierBoundary = left->slope > 0 && following && following->slope < 0 &&
                        following->bottom < y && following->top < right->top;
                    const bool precedingArm = previous && previous->x == left->x && previous->bottom == y &&
                        previous->slope > 0 && previous->slope < left->slope && previous->winding == left->winding;
                    // Inside the falling boundary, a closing edge shares the existing strip.
                    // A shallower arm at the same opening starts a separate first strip.
                    const bool rowArrival = earlierBoundary && left->winding < 0 ? false :
                        (earlierBoundary && precedingArm) || left->sourceOrder > right->sourceOrder;
                    // Replaying a shallow edge inside an opposing pair can leave the outer span uninterrupted.
                    const auto *outerLeft = i > 2 ? active[i - 3] : nullptr;
                    const bool hasEnclosingEdges = left->slope > 0 && outerLeft && outerLeft->slope < 0 &&
                        outerLeft->bottom == y && outerLeft->x == left->x && outerLeft->top == right->top &&
                        outerLeft->winding != right->winding && retraces(previous, left);
                    const bool enclosedRetrace = hasEnclosingEdges &&
                        eventBefore(*left, *right) && eventBefore(*right, *previous);
                    bool joinsForward = false;
                    if (trackSolidEvents && canceledCrossing && left->slope > 0 && retraces(previous, left)) {
                        const auto *early = eventBefore(*previous, *left) ? previous : left;
                        const auto *late = early == previous ? left : previous;
                        if (eventBefore(*early, *right) && eventBefore(*right, *late)) {
                            if (!spend(edges.size())) return false;
                            const auto *priorArrival = previousArrival(*late);
                            // A later twin reached from the left merges before it can enqueue a crossing.
                            joinsForward = priorArrival && priorArrival->x == late->x && priorArrival->slope < 0 && priorArrival->winding == early->winding;
                        }
                    }
                    const bool defersOpposite = retraces(previous, left) &&
                        poolBlock(*left) == poolBlock(*right) && poolBlock(*right) != poolBlock(*previous) &&
                        eventBefore(*left, *right) && eventBefore(*right, *previous);
                    const auto *earlierRise = i > 3 ? active[i - 4] : nullptr;
                    const auto *risingTwin = i > 4 ? active[i - 5] : nullptr;
                    const auto *followingTwin = i + 2 < active.size() ? active[i + 2] : nullptr;
                    bool joinsFallingPair = trackSolidEvents && defersOpposite && left->slope < 0 && outerLeft && !outerLeft->slope &&
                        outerLeft->bottom < y && outerLeft->top == left->top && outerLeft->x == left->endX &&
                        outerLeft->winding == left->winding && retraces(following, followingTwin) && !following->slope &&
                        following->bottom == y && following->x == left->x && retraces(earlierRise, risingTwin) &&
                        earlierRise->slope > 0 && earlierRise->bottom == y && earlierRise->top == left->top &&
                        earlierRise->endX == left->endX;
                    if (joinsFallingPair) {
                        if (!spend(edges.size())) return false;
                        const auto *arrival = previousArrival(*previous);
                        // The preceding rising arrival resets the insertion point before the deferred twin.
                        joinsFallingPair = arrival == earlierRise || arrival == risingTwin;
                    }
                    // An older rising boundary can keep the intersection queued through the retrace merge.
                    const bool crossesInsideRisingSpan = enclosedRetrace && following &&
                        following->bottom < y && following->x == left->x && following->top > right->top &&
                        following->slope > left->slope && following->slope < right->slope &&
                        following->winding == left->winding;
                    const bool sourceCrossing = trackSolidEvents &&
                        ((canceledCrossing && !enclosedRetrace && !joinsForward && !joinsFallingPair) ||
                         crossesInsideRisingSpan ||
                         (opposite && shortPair && (sameRow ? rowArrival : reverseArrival)));
                    const bool opensHole = trackHoleEvents && opposite && !entering && rightArrivesFirst;
                    // A closing edge allocated after traversal must arrive before splitting an opening.
                    const bool delayedClosure = left->slope < 0 && right->insertionOrder > right->sourceOrder &&
                        eventBefore(*left, *right);
                    // In geometric arrival order the opening already has the correct left and right boundaries.
                    const bool splitOpening = entering && opposite && !delayedClosure &&
                        (!trackHoleEvents || rightArrivesFirst);
                    // The older fast edge enqueues its crossing before the shared vertex is sorted by slope.
                    const bool sharedRisingPair = pathEvents == PathEvents::HoleOpenings &&
                        !opposite && left->slope > 0 && rightArrivesFirst && poolBlock(*right) < poolBlock(*left) &&
                        i > 2 && active[i - 2]->bottom == y && active[i - 3]->bottom == y &&
                        active[i - 2]->x == left->x && active[i - 3]->x == left->x &&
                        active[i - 2]->winding != left->winding && active[i - 3]->winding != left->winding;
                    const auto *later = i + 2 < active.size() ? active[i + 2] : nullptr;
                    const bool interleavedVertical = trackSolidEvents && left->slope < right->slope && right->slope < 0 &&
                        left->winding == right->winding &&
                        retraces(following, later) && !following->slope && following->bottom == y && following->x == left->x;
                    bool retainsFallingStrip = interleavedVertical && poolBlock(*left) != poolBlock(*right);
                    if (interleavedVertical && !retainsFallingStrip) {
                        if (!spend(edges.size())) return false;
                        // Within one block, an additional falling boundary must reach the same vertex.
                        retainsFallingStrip = std::ranges::any_of(edges, [&](const SweepEdge &edge) {
                            return edge.top == y && edge.endX == left->x && edge.slope < 0 && edge.winding == left->winding;
                        });
                    }
                    // The shallow retrace queues a strip before the steeper boundary continues through the vertex.
                    bool continuesFalling = false;
                    if (trackSolidEvents && entering && left->slope < right->slope && right->slope < 0 &&
                        following && later && following->slope == right->slope && later->slope == right->slope) {
                        std::array twins{right, following, later};
                        std::ranges::sort(twins, [&](const auto *a, const auto *b) { return eventBefore(*a, *b); });
                        continuesFalling = twins[0]->winding == left->winding && retraces(twins[0], twins[1]) &&
                            retraces(twins[1], twins[2]) && eventBefore(*twins[0], *left) && eventBefore(*left, *twins[1]);
                    }
                    if (continuesFalling) {
                        if (!spend(edges.size())) return false;
                        continuesFalling = std::ranges::any_of(edges, [&](const auto &incoming) {
                            return incoming.top == y && incoming.endX == left->x && incoming.slope < 0 &&
                                std::abs(incoming.slope - left->slope) <= 1 && incoming.winding == left->winding;
                        });
                    }
                    // A shallower arrival after the first arm leaves the nearly coincident opening queued.
                    bool staggeredRising = trackSolidEvents && opposite && left->slope > 0 &&
                        previous && previous->bottom == y && previous->x == left->x &&
                        previous->slope > 0 && previous->slope < left->slope &&
                        previous->winding == left->winding && left->top == right->top &&
                        right->endX > left->endX && right->endX - left->endX < grid / 256 &&
                        eventBefore(*left, *right) && eventBefore(*left, *previous);
                    if (staggeredRising) {
                        if (!spend(edges.size())) return false;
                        staggeredRising = std::ranges::any_of(edges, [&](const auto &incoming) {
                            return incoming.top == y && incoming.endX == left->x &&
                                incoming.slope < 0 && incoming.winding == left->winding;
                        });
                    }
                    // A returning arm inserted between two closures preserves their first equality sample.
                    const bool returningBetweenClosures = trackSolidEvents && !opposite && left->slope > 0 &&
                        left->slope < right->slope && following && following->bottom == y &&
                        following->x == left->x && following->slope > right->slope &&
                        following->winding != left->winding && eventBefore(*right, *following) &&
                        eventBefore(*following, *left) && previous && !previous->slope && previous->bottom < y &&
                        previous->x == left->x && retraces(i > 2 ? active[i - 3] : nullptr, previous);
                    if (splitOpening || sourceCrossing || opensHole || sharedRisingPair ||
                        retainsFallingStrip || continuesFalling || staggeredRising || returningBetweenClosures)
                        top = std::min(top, y + 1);
                }
                if (relativeSlope <= 0) continue;
                // Retain the equality sample for opposing slopes with a shared start,
                // or for rising gradient boundaries that converge at a shared endpoint.
                const bool sharedStart = left->slope > 0 && right->slope < 0 && left->bottom == right->bottom;
                const bool sharedEnd = trackHoleEvents && left->slope > 0 && right->slope > 0 &&
                    left->top == right->top && left->endX == right->endX;
                const bool falling = trackSolidEvents && left->slope < 0 && right->slope < 0;
                // The equality sample still belongs to both falling edges when their endpoints agree.
                const bool fallingEnd = falling && left->top == right->top && left->endX == right->endX;
                const auto *preceding = i > 1 ? active[i - 2] : nullptr;
                const auto *following = i + 1 < active.size() ? active[i + 1] : nullptr;
                // The opposing arms can cross inside a wider span whose boundaries stay active.
                const auto firstY = std::min(left->bottom, right->bottom);
                const auto lastY = std::max(left->top, right->top);
                const bool enclosedFalling = falling && (left->bottom == right->bottom || left->top == right->top) &&
                    preceding && following && preceding->slope < right->slope && following->slope == -preceding->slope &&
                    preceding->winding != following->winding &&
                    preceding->bottom < firstY && following->bottom < firstY &&
                    preceding->top >= lastY && following->top >= lastY;
                // A falling arm crossing a vertical that starts on its row retains the equality sample
                // when an opposing vertical departs the same vertex as the falling arm.
                const bool verticalFork = trackSolidEvents && !left->slope && right->slope < 0 &&
                    left->winding == right->winding && left->bottom == right->bottom && following &&
                    !following->slope && following->x == right->x && following->bottom == right->bottom &&
                    following->winding != right->winding;
                // An older falling boundary retains equality as it passes a shorter vertical closure.
                const bool containedVertical = pathEvents == PathEvents::HoleOpenings &&
                    !left->slope && right->slope < 0 && right->bottom < left->bottom && right->top > left->top;
                const bool continuedVertical = pathEvents == PathEvents::HoleOpenings &&
                    left->slope > 0 && !right->slope && right->bottom < left->bottom && right->top > left->top &&
                    left->winding == right->winding;
                const bool strictCrossing = boundaryCorrections && (verticalFork || continuedVertical ||
                    (left->winding != right->winding &&
                     (sharedStart || sharedEnd || fallingEnd || enclosedFalling || containedVertical)));
                auto crossing = crossingGridOffset(distance, relativeSlope, strictCrossing);
                const bool verticalClosure = boundaryCorrections && trackSolidEvents &&
                    !left->slope && right->slope < 0 && left->winding == right->winding &&
                    left->bottom < right->bottom && following && !following->slope &&
                    following->x == right->x && following->bottom == right->bottom &&
                    following->winding == right->winding;
                if (verticalClosure) {
                    const auto overlap = std::min(left->top, right->top) - y;
                    const auto sweep = relativeSlope * overlap;
                    if (distance < sweep) {
                        // Keep the division and multiplication separate before converting the crossing to a grid step.
                        const double fraction = double(distance) / double(sweep);
                        crossing = std::int64_t(fraction * double(overlap)) + 1;
                    }
                }
                const auto sample = y + std::max(std::int64_t(1), crossing);
                if (sample <= top) {
                    top = sample;
                    intersectionCut = sample;
                }
            }
        } else {
            std::ranges::stable_sort(active, [&](const auto *a, const auto *b) {
                const auto xa = a->xAt(y) + a->xAt(top), xb = b->xAt(y) + b->xAt(top);
                return xa != xb ? xa < xb : a->slope < b->slope;
            });
        }

        if (boundaryCorrections && trackSolidEvents && top == y + 1) {
            for (std::size_t i = 0; i + 2 < active.size(); ++i) {
                const auto *a = active[i], *b = active[i + 1], *c = active[i + 2];
                if (a->xAt(y) != b->xAt(y) || b->xAt(y) != c->xAt(y) || a->slope >= 0 ||
                    a->bottom != c->bottom || a->top != c->top || a->endX != c->endX ||
                    a->winding == c->winding || b->bottom >= a->bottom || b->top <= a->top || c->slope >= 0 ||
                    b->slope >= std::min(a->slope, c->slope) || b->winding != a->winding ||
                    b->scaledXAt(y - 1) <= c->scaledXAt(y - 1) ||
                    (i > 0 && active[i - 1]->xAt(y) == a->xAt(y)) ||
                    (i + 3 < active.size() && active[i + 3]->xAt(y) == c->xAt(y)))
                    continue;
                // The earlier falling edge enters the same grid position at the intersection event.
                coverageReorders.push_back({i, {a, b, c}});
                std::ranges::sort(std::span(active).subspan(i, 3), {}, [](const auto *edge) { return edge->slope; });
                i += 2;
            }
        }
        for (const auto i : retainedCrossings) {
            // At equality the vertical still precedes the falling edge for this sample.
            coverageReorders.push_back({i, {active[i], active[i + 1], active[i + 2]}});
            std::swap(active[i], active[i + 1]);
        }
        retainedCrossings.clear();

        auto *row = areas.data() + std::size_t(baseline - 1 - (y >> 12)) * width;
        int winding = 0;
        const SweepEdge *leftEdge = nullptr;
        const SweepEdge *precedingConvergence = nullptr;
        const SweepEdge *precedingFan = nullptr;
        for (std::size_t i = 0; i < active.size();) {
            const auto *edge = active[i++];
            int change = edge->winding;
            const auto afterFirst = i;
            // Coincident boundaries contribute as one edge before testing whether the fill changes.
            while (boundaryCorrections && i < active.size() && active[i]->xAt(y) == edge->xAt(y)) {
                const auto *other = active[i];
                const auto converges = [](const SweepEdge &a, const SweepEdge &b) {
                    return a.slope && b.slope && (a.slope < 0) == (b.slope < 0) &&
                        a.winding != b.winding && a.top == b.top && a.endX == b.endX;
                };
                if (pathEvents == PathEvents::HoleOpenings && atIntersection && top == y + 1 &&
                    i == afterFirst && std::abs(winding) == 1 && edge->slope > 0 && other->slope < 0 &&
                    edge->winding != other->winding &&
                    (i + 1 == active.size() || active[i + 1]->xAt(y) != edge->xAt(y))) {
                    // An intersection sorts tied grid positions by slope, including ties on
                    // neighboring spans. Visit the falling edge before the rising one.
                    std::swap(active[i - 1], active[i]);
                    edge = other;
                    change = edge->winding;
                    break;
                }
                if (edge->slope != other->slope && pathEvents == PathEvents::HoleOpenings &&
                    converges(*edge, *other)) {
                    const auto sharedStart = std::max(edge->bottom, other->bottom);
                    // A rising pair that has exchanged order owns its own closing edge.
                    if (edge->slope > 0 && winding + change == 0 &&
                        edge->scaledXAt(sharedStart) > other->scaledXAt(sharedStart))
                        break;
                    if (!spend(active.size())) return false;
                    // A crossing can close both holes when the pairs coincide at this column
                    // and end at the same height, even if another event cuts the strip short.
                    const bool crossed = edge->scaledXAt(y - 1) > other->scaledXAt(y - 1);
                    const auto opposite = std::ranges::adjacent_find(active, [&](const auto *a, const auto *b) {
                        return (a->slope < 0) != (edge->slope < 0) && converges(*a, *b) &&
                            a->top == edge->top && a->xAt(y) == b->xAt(y) &&
                            (crossed || a->scaledXAt(y - 1) > b->scaledXAt(y - 1));
                    });
                    if (opposite == active.end()) break;
                } else if (edge->slope != other->slope) {
                    if (!trackSolidEvents || edge->slope >= 0 || other->slope >= edge->slope ||
                        edge->winding == other->winding || winding + other->winding == 0 ||
                        poolBlock(*other) >= poolBlock(*edge) || edge->top != top || other->top != top ||
                        edge->endX != other->endX || edge->xAt(top) != other->xAt(top))
                        break;
                    if (!spend(active.size())) return false;
                    // Keep the span open when both opposing pairs reach their endpoints
                    // together with the closing vertical edge.
                    bool simultaneousEndPair = false;
                    for (auto j = i + 1; j + 2 < active.size(); ++j) {
                        const auto *firstRising = active[j], *secondRising = active[j + 1];
                        const auto *vertical = active[j + 2];
                        if (firstRising->slope > 0 && secondRising->slope > 0 &&
                            firstRising->winding != secondRising->winding && !vertical->slope &&
                            vertical->winding == -winding && vertical->top == top &&
                            firstRising->top == top && secondRising->top == top &&
                            firstRising->endX == vertical->x && secondRising->endX == vertical->x) {
                            simultaneousEndPair = true;
                            break;
                        }
                    }
                    // A falling edge can pass an almost coincident pair while its vertical return stays active.
                    const auto *crossing = i > 1 ? active[i - 2] : nullptr;
                    const auto *vertical = i > 2 ? active[i - 3] : nullptr;
                    const bool mergedAfterCrossing = crossing && vertical && !vertical->slope &&
                        vertical->top == crossing->top && vertical->x == crossing->endX &&
                        vertical->winding == -crossing->winding && crossing->winding == edge->winding &&
                        crossing->slope < other->slope && crossing->bottom < edge->bottom &&
                        crossing->scaledXAt(y - 1) > edge->scaledXAt(y - 1) &&
                        crossing->scaledXAt(y) <= edge->scaledXAt(y);
                    if (!simultaneousEndPair && !mergedAfterCrossing) break;
                }
                // A later vertical edge can close and reopen the span when it approaches from the right.
                const bool equalStarts = edge->bottom == active[i]->bottom;
                const bool containedRetrace = edge->bottom < active[i]->bottom && edge->top > active[i]->top;
                if (orderedVerticalRetraces && active[i]->enteredFromRight && !edge->slope &&
                    edge->winding != active[i]->winding && (equalStarts || containedRetrace))
                    break;
                // The older boundary closes the filled span before the contained edge reopens it.
                if (trackSolidEvents && winding + change == 0 && !edge->slope &&
                    edge->winding != active[i]->winding && containedRetrace) {
                    if (!spend(2 * active.size())) return false;
                    const auto *inside = active[i];
                    const auto closing = std::ranges::adjacent_find(active, [&](const auto *first, const auto *second) {
                        return first->slope < 0 && first->bottom > inside->bottom &&
                            first->top == inside->top && first->endX == inside->x &&
                            poolBlock(*first) != poolBlock(*second) && retraces(first, second);
                    });
                    // Opposing departures keep the contained continuation within the filled span.
                    if (closing == active.end() || std::ranges::adjacent_find(active, [&](const auto *first, const auto *second) {
                        return first->slope > 0 && first->x == (*closing)->x && first->bottom == (*closing)->bottom &&
                            first->top > inside->top && retraces(first, second);
                    }) == active.end()) break;
                }
                const auto *twin = active[i];
                const auto *first = eventBefore(*edge, *twin) ? edge : twin;
                const auto *adjacent = i + 1 < active.size() ? active[i + 1] : nullptr;
                const auto *leading = i > 1 ? active[i - 2] : nullptr;
                const auto *adjacentTwin = i + 2 < active.size() ? active[i + 2] : nullptr;
                const auto sharesGridLine = [&](const SweepEdge *neighbor) {
                    return neighbor && neighbor->slope == edge->slope && neighbor->xAt(y) == edge->xAt(y);
                };
                const bool sharesEndWithOpening = leftEdge && leftEdge->slope > 0 && edge->slope < 0 &&
                    leftEdge->bottom == edge->bottom && leftEdge->top == edge->top && leftEdge->endX == edge->endX;
                if (trackSolidEvents && i == afterFirst && !sharesEndWithOpening && !sharesGridLine(leading) &&
                    (retraces(edge, twin) || (sharesGridLine(adjacent) && retraces(edge, adjacent)))) {
                    auto *closing = first;
                    auto *returning = first == edge ? twin : edge;
                    const bool groupContinues = sharesGridLine(adjacent);
                    if (groupContinues && !sharesGridLine(adjacentTwin) &&
                        adjacent->x == edge->x && adjacent->bottom == edge->bottom && adjacent->top == edge->top) {
                        if (eventBefore(*adjacent, *closing)) {
                            returning = closing;
                            closing = adjacent;
                        } else if (eventBefore(*adjacent, *returning)) {
                            returning = adjacent;
                        }
                    } else if (groupContinues) {
                        returning = nullptr;
                    }
                    if (returning && winding + closing->winding == 0 && closing->winding != returning->winding) {
                        if (arrivalSides.empty())
                            arrivalSides.resize(edges.size(), ArrivalSide::Unknown);
                        auto &arrival = arrivalSides[returning->sourceOrder];
                        if (arrival == ArrivalSide::Unknown) {
                            if (!spend(edges.size())) return false;
                            const auto *previous = previousArrival(*returning);
                            const bool fromRight = previous && (previous->x > returning->x ||
                                (previous->x == returning->x && previous->slope > returning->slope));
                            arrival = fromRight ? ArrivalSide::Right : ArrivalSide::Left;
                        }
                        // A backward arrival leaves the first edge separate. A subsequent member
                        // at the same position can join the returning edge's winding.
                        if (arrival == ArrivalSide::Right) {
                            if (closing != edge) {
                                auto &slot = closing == twin ? active[i] : active[i + 1];
                                std::swap(active[i - 1], slot);
                                edge = closing;
                                change = edge->winding;
                            }
                            break;
                        }
                    }
                }
                // A vertical retrace can separate the closing ascending edge from its later opposite.
                if (orderedVerticalRetraces && edge->slope > 0 && winding > 0 &&
                    retraces(edge, twin) && winding + first->winding == 0 &&
                    poolBlock(*edge) != poolBlock(*twin) && adjacent && adjacentTwin &&
                    !adjacent->slope && !adjacentTwin->slope && adjacent->x == adjacentTwin->x &&
                    adjacent->winding != adjacentTwin->winding && adjacent->bottom < edge->bottom &&
                    adjacentTwin->bottom == edge->bottom && adjacent->top == edge->top &&
                    adjacentTwin->top == edge->top &&
                    eventBefore(*adjacentTwin, *(first == edge ? twin : edge))) {
                    if (first != edge) {
                        std::swap(active[i - 1], active[i]);
                        edge = first;
                        change = edge->winding;
                    }
                    break;
                }
                // Vertical neighbors can retain a cancelling pair's closure inside positive winding.
                if (trackSolidEvents && winding > 0 && retraces(edge, twin) && winding + first->winding == 0) {
                    // A vertical pair can close again immediately after a converging pair closes.
                    bool split = !edge->slope && precedingConvergence && i > 2 &&
                        precedingConvergence == active[i - 3] &&
                        precedingConvergence->x == edge->x && precedingConvergence->bottom == edge->bottom;
                    bool splitConvergence = false;
                    // A steeper arrival sends the returning edge back past its coincident twin.
                    if (!split && edge->slope >= 0) {
                        if (!spend(edges.size())) return false;
                        const auto *reopens = first == edge ? twin : edge;
                        const auto *priorArrival = previousArrival(*reopens);
                        if (priorArrival && priorArrival->x == edge->x && priorArrival->slope > edge->slope &&
                            eventBefore(*first, *priorArrival)) {
                            if (!spend(edges.size())) return false;
                            if (priorArrival->winding == first->winding) {
                                split = std::ranges::any_of(edges, [&](const auto &arrived) {
                                    return arrived.x == edge->x && arrived.bottom == edge->bottom &&
                                        arrived.slope < 0 && arrived.winding == reopens->winding &&
                                        eventBefore(arrived, *first);
                                });
                            }
                            if (!split && !edge->slope) {
                                if (!spend(edges.size())) return false;
                                bool hasEarlierRisingTwin = false, fallingArrivedBetween = false;
                                for (const auto &arrived : edges) {
                                    if (arrived.bottom > edge->bottom) break;
                                    if (arrived.bottom != edge->bottom || arrived.x != edge->x) continue;
                                    hasEarlierRisingTwin |= retraces(&arrived, priorArrival) && eventBefore(arrived, *first);
                                    fallingArrivedBetween |= arrived.slope < 0 && arrived.winding == reopens->winding &&
                                        eventBefore(*first, arrived) && eventBefore(arrived, *priorArrival);
                                }
                                if (hasEarlierRisingTwin && fallingArrivedBetween) {
                                    if (!spend(edges.size())) return false;
                                    const SweepEdge *incoming = nullptr;
                                    bool pairedIncoming = false;
                                    for (const auto &arrived : edges) {
                                        if (arrived.top != edge->bottom || arrived.endX != edge->x) continue;
                                        if (!incoming) {
                                            incoming = &arrived;
                                        } else if (pairedIncoming || !retraces(incoming, &arrived)) {
                                            pairedIncoming = false;
                                            break;
                                        } else {
                                            pairedIncoming = true;
                                        }
                                    }
                                    split = pairedIncoming && incoming->slope > 0;
                                }
                            }
                        }
                    }
                    // After the first strip, block-local returning arms can reopen the next span.
                    if (!split && precedingFan && edge->slope < 0 && y > edge->bottom &&
                        edge->x == precedingFan->x && edge->bottom == precedingFan->bottom &&
                        retraces(adjacent, adjacentTwin) && adjacent->slope > 0 &&
                        adjacent->x == edge->x && adjacent->bottom == edge->bottom) {
                        split = poolBlock(*adjacent) == poolBlock(*adjacentTwin) &&
                            poolBlock(*adjacent) == poolBlock(*first);
                    }
                    if (!split && adjacent && adjacent->slope == 0 && adjacent->bottom == edge->bottom) {
                        if (edge->slope > 0 && adjacent->top == edge->top && adjacent->x == edge->endX &&
                            eventBefore(*first, *adjacent) && eventBefore(*adjacent, *(first == edge ? twin : edge))) {
                            if (!spend(edges.size())) return false;
                            split = std::ranges::any_of(edges, [&](const auto &previous) {
                                return previous.slope > 0 && previous.top == adjacent->bottom &&
                                    previous.endX == adjacent->x;
                            });
                        } else if (edge->slope < 0 && adjacent->x == edge->x &&
                                   poolBlock(*adjacent) < std::max(poolBlock(*edge), poolBlock(*twin))) {
                            // A free opposing pair can close against a rising arm already in the sweep.
                            // A cancelling suffix in a larger group shares the existing fill span.
                            const auto *verticalTwin = i + 2 < active.size() ? active[i + 2] : nullptr;
                            const bool verticalCloses = retraces(adjacent, verticalTwin) &&
                                winding + (eventBefore(*adjacent, *verticalTwin) ? adjacent : verticalTwin)->winding == 0;
                            const bool separateBlocks = poolBlock(*edge) != poolBlock(*twin);
                            bool vertexReopens = false;
                            if (!separateBlocks && verticalCloses) {
                                if (!spend(edges.size())) return false;
                                unsigned departures = 0;
                                for (const auto &outgoing : edges) {
                                    if (outgoing.bottom > edge->top) break;
                                    if (outgoing.bottom == edge->top && outgoing.x == edge->endX && outgoing.slope > 0)
                                        departures |= outgoing.winding > 0 ? 1 : 2;
                                }
                                vertexReopens = departures == 3;
                            }
                            // Edges arriving together keep the span open unless both the vertical pair
                            // and the continuing arms produce another close and reopen event.
                            const bool independentArrivals = i == afterFirst && (separateBlocks || vertexReopens);
                            const bool verticalPrecedesPair =
                                poolBlock(*adjacent) < std::min(poolBlock(*edge), poolBlock(*twin));
                            if (!spend(2 * active.size())) return false;
                            const bool converges = std::ranges::any_of(active, [&](const auto *other) {
                                const bool startedTogether = verticalPrecedesPair && other->bottom == edge->bottom;
                                const bool startedEarlier = independentArrivals && other->bottom <= edge->bottom;
                                return other->slope > 0 && (startedTogether || startedEarlier) &&
                                    other->top == edge->top && other->endX == edge->endX;
                            });
                            const bool hasOtherPair = std::ranges::adjacent_find(active, [&](const auto *a, const auto *b) {
                                return a->slope && a->slope != edge->slope && a->x == edge->x &&
                                    a->bottom == edge->bottom && retraces(a, b);
                            }) != active.end();
                            splitConvergence = converges && !hasOtherPair;
                            split = splitConvergence;
                        }
                    }
                    if (!split && !edge->slope && leading && adjacent &&
                        leading->slope < 0 && adjacent->slope > 0 &&
                        leading->bottom == edge->bottom && adjacent->bottom == edge->bottom &&
                        leading->x == edge->x && adjacent->x == edge->x) {
                        // The two departing edges can separate the vertical boundaries in arrival order.
                        const auto *last = first == edge ? twin : edge;
                        split = eventBefore(*leading, *first) && eventBefore(*first, *adjacent) &&
                            eventBefore(*adjacent, *last);
                    }
                    // A rising retrace can carry its closure forward while an opposing edge approaches
                    // an older vertical boundary. Both starts must continue an opposing pair.
                    if (!split && edge->slope > 0 && adjacent && !adjacent->slope &&
                        adjacent->bottom < edge->bottom && adjacent->top < edge->top && i + 3 < active.size()) {
                        const auto *approaching = active[i + 2];
                        const auto *boundary = active[i + 3];
                        split = approaching->slope < 0 && approaching->bottom == edge->bottom &&
                            approaching->x == edge->endX && approaching->top == adjacent->top &&
                            approaching->endX == adjacent->x && !boundary->slope &&
                            boundary->winding == -winding && boundary->top == adjacent->top &&
                            eventBefore(*first, *approaching) && eventBefore(*approaching, *(first == edge ? twin : edge));
                        if (split) {
                            if (!spend(4 * edges.size())) return false;
                            const auto continuesPair = [&](auto x, auto y, bool vertical) {
                                const auto reaches = [&](const auto &incoming) {
                                    return (vertical ? incoming.slope == 0 : incoming.slope > 0) &&
                                        incoming.endX == x && incoming.top == y;
                                };
                                const auto first = std::ranges::find_if(edges, reaches);
                                return first != edges.end() && std::ranges::any_of(edges, [&](const auto &other) {
                                    return reaches(other) && retraces(&*first, &other);
                                });
                            };
                            split = continuesPair(approaching->x, approaching->bottom, true) &&
                                continuesPair(edge->x, edge->bottom, false);
                        }
                    }
                    if (!split && edge->slope > 0 && (edge->bottom >> 12) < (y >> 12) && leading && adjacent &&
                        adjacent->slope == 0 && adjacent->bottom < edge->bottom &&
                        leading->slope == 0 && leading->x == edge->x && leading->bottom == edge->bottom &&
                        (eventBefore(*edge, *leading) || eventBefore(*twin, *leading))) {
                        if (!spend(active.size())) return false;
                        split = std::ranges::any_of(active, [&](const auto *other) {
                            return other->slope < 0 && other->x == edge->x && other->bottom == edge->bottom &&
                                other->top < edge->top;
                        });
                    }
                    // A falling pair may close against a rising retrace at their common endpoint.
                    if (!split && edge->slope < 0 && i > 2 && adjacent) {
                        const auto *approach = active[i - 3];
                        const bool continuesFalling = adjacent->slope < 0 && adjacent->winding == -winding &&
                            adjacent->bottom > edge->bottom && adjacent->top > edge->top;
                        const bool anotherDeparture = adjacent->slope > 0 && adjacent->bottom < edge->bottom &&
                            adjacentTwin && adjacentTwin->slope < 0 && adjacentTwin->winding == -winding &&
                            adjacentTwin->x == edge->x && adjacentTwin->bottom == edge->bottom &&
                            adjacentTwin->top > edge->top;
                        split = (continuesFalling || anotherDeparture) && retraces(approach, leading) &&
                            approach->slope > 0 && approach->endX == edge->endX && approach->top == edge->top;
                    }
                    // Keep the closing arm of a continued span when the returning arms straddle its event.
                    if (!split && edge->slope < 0 && leftEdge && leftEdge->slope < 0 &&
                        leftEdge->endX == edge->endX && leftEdge->top == edge->top &&
                        retraces(adjacent, adjacentTwin) && adjacent->slope > 0 && adjacent->x == edge->x &&
                        adjacent->bottom == edge->bottom && adjacent->top == edge->top) {
                        const auto *opens = eventBefore(*adjacent, *adjacentTwin) ? adjacent : adjacentTwin;
                        const auto *after = opens == adjacent ? adjacentTwin : adjacent;
                        const auto *reopens = first == edge ? twin : edge;
                        if (opens->winding == winding && eventBefore(*opens, *first) &&
                            eventBefore(*first, *reopens) && eventBefore(*reopens, *after)) {
                            if (!spend(edges.size())) return false;
                            const auto *priorArrival = previousArrival(*reopens);
                            // A backward search passes the closing edge without merging its winding.
                            split = priorArrival && priorArrival->x > reopens->x;
                        }
                    }
                    const auto *earlierLeft = i > 2 ? active[i - 3] : nullptr;
                    // An independent earlier fill closes where the rising boundary of this span starts.
                    const bool opensBesideOlderClosure = edge->slope < 0 && leftEdge && earlierLeft && !earlierLeft->slope &&
                        earlierLeft->x == leftEdge->x && earlierLeft->bottom < leftEdge->bottom &&
                        earlierLeft->top > leftEdge->top && earlierLeft->winding == -leftEdge->winding;
                    // The closing arm visits its rising neighbor next, before the return in the same block.
                    if (!split && edge->slope < 0 && leftEdge && leftEdge->slope > 0 &&
                        leftEdge->slope != -edge->slope &&
                        leftEdge->bottom == edge->bottom && leftEdge->top == edge->top &&
                        leftEdge->endX == edge->endX && poolBlock(*edge) == poolBlock(*twin) &&
                        poolBlock(*first) == poolBlock(*leftEdge) &&
                        first->insertionOrder == leftEdge->insertionOrder + 1) {
                        split = true;
                        if (adjacent && adjacentTwin && !adjacent->slope && !adjacentTwin->slope &&
                            adjacent->x == edge->x && adjacentTwin->x == edge->x &&
                            adjacent->bottom == edge->bottom && adjacentTwin->bottom == edge->bottom) {
                            const auto *returning = first == edge ? twin : edge;
                            const auto between = [&](const SweepEdge &vertical) {
                                return eventBefore(*first, vertical) && eventBefore(vertical, *returning);
                            };
                            const auto *exterior = i + 3 < active.size() ? active[i + 3] : nullptr;
                            // An existing exterior span can preserve a split through cancelling verticals.
                            split = between(*adjacent) || between(*adjacentTwin);
                            if (!split && !opensBesideOlderClosure && exterior && adjacent->winding != adjacentTwin->winding) {
                                split = exterior->bottom < edge->bottom;
                                if (!split && exterior->bottom > edge->bottom) {
                                    if (!spend(edges.size())) return false;
                                    split = std::ranges::any_of(edges, [&](const auto &incoming) {
                                        return incoming.bottom < edge->bottom && incoming.top == exterior->bottom &&
                                            incoming.endX == exterior->x && incoming.winding == exterior->winding;
                                    });
                                }
                            }
                        }
                    }
                    // Cancelling arms can still close and reopen a span on its way to a shared endpoint.
                    if (!split && !opensBesideOlderClosure && edge->slope < 0 && leftEdge && leftEdge->top == edge->top &&
                        leftEdge->endX == edge->endX && retraces(adjacent, adjacentTwin) &&
                        adjacent->x == edge->x && adjacent->bottom == edge->bottom && adjacent->top > edge->top) {
                        const auto *departing = eventBefore(*adjacent, *adjacentTwin) ? adjacent : adjacentTwin;
                        const auto *returning = departing == adjacent ? adjacentTwin : adjacent;
                        const auto *reopens = first == edge ? twin : edge;
                        const auto between = [&](const auto &arrival) {
                            return eventBefore(*first, arrival) && eventBefore(arrival, *reopens);
                        };
                        split = (leftEdge->slope > 0 && leftEdge->bottom == edge->bottom && !adjacent->slope &&
                                 eventBefore(*departing, *first) &&
                                 (between(*leftEdge) || (eventBefore(*leftEdge, *first) && between(*returning)))) ||
                            (!leftEdge->slope && leftEdge->bottom < edge->bottom && adjacent->slope > 0 &&
                             between(*departing));
                    }
                    if (!split && edge->slope > 0 && leftEdge && leftEdge->slope > 0 &&
                        leftEdge->slope < edge->slope && leftEdge->x == edge->x && leftEdge->bottom == edge->bottom &&
                        eventBefore(*first, *leftEdge) && eventBefore(*leftEdge, *(first == edge ? twin : edge))) {
                        if (!spend(2 * edges.size())) return false;
                        const SweepEdge *incoming = nullptr;
                        bool vertical = false, fallingRetrace = false;
                        for (const auto &prior : edges) {
                            if (prior.bottom >= edge->bottom) break;
                            if (prior.top != edge->bottom || prior.endX != edge->x) continue;
                            vertical |= !prior.slope && prior.winding == winding;
                            if (prior.slope >= 0) continue;
                            if (!incoming) incoming = &prior;
                            else fallingRetrace |= retraces(incoming, &prior);
                        }
                        // The continued vertical opens between the two arms of the returning retrace.
                        split = vertical && fallingRetrace;
                    }
                    // A higher-slope insertion at the same vertex also makes a falling pair arrive from the right.
                    if (!split && edge->slope < 0 && leftEdge && leftEdge->slope < 0 &&
                        leftEdge->top == edge->top && leftEdge->endX == edge->endX) {
                        const auto *reopens = first == edge ? twin : edge;
                        if (!spend(edges.size())) return false;
                        const auto *prior = previousArrival(*reopens);
                        if (prior && prior->x == edge->x && prior->slope > 0 && prior->top == edge->top &&
                            prior->winding == winding && eventBefore(*first, *prior)) {
                            if (!spend(active.size())) return false;
                            split = std::ranges::any_of(active, [&](const auto *returning) {
                                return retraces(prior, returning) && eventBefore(*reopens, *returning);
                            });
                        }
                    }
                    if (!split && adjacent && edge->slope < 0 && adjacent->slope > 0 &&
                        edge->bottom < y && adjacent->bottom < y) {
                        // A rising crossing retains the transition unless it is one side of
                        // a pair that started together and closes at a shared endpoint.
                        const auto distance = adjacent->scaledXAt(y) - edge->scaledXAt(y);
                        const bool closesAtSharedEnd = adjacentTwin && adjacentTwin->slope < 0 &&
                            adjacentTwin->bottom == adjacent->bottom && adjacentTwin->top == adjacent->top &&
                            adjacentTwin->endX == adjacent->endX && adjacentTwin->winding != adjacent->winding;
                        split = !closesAtSharedEnd && distance >= 0 && distance <= grid &&
                            adjacent->scaledXAt(y - 1) < edge->scaledXAt(y - 1);
                    }
                    if (!split && leading && edge->slope > 0 && leading->slope < 0 &&
                        leading->bottom < edge->bottom && leading->winding == -winding &&
                        adjacent && !adjacent->slope && adjacent->winding == -winding &&
                        adjacent->bottom == edge->bottom) {
                        // A vertical closing edge introduced with the retrace preserves its split.
                        split = leading->scaledXAt(edge->bottom) > edge->scaledXAt(edge->bottom) &&
                            leading->scaledXAt(y) < edge->scaledXAt(y);
                    }
                    // A later falling closure can keep the earlier rising retrace inside a parallel span.
                    if (!split && leftEdge && edge->slope > 0 && adjacent && adjacent->slope < 0 &&
                        adjacent->winding == -winding && adjacent->bottom > edge->bottom &&
                        edge->top < adjacent->top && leftEdge->slope == edge->slope &&
                        leftEdge->bottom > edge->bottom)
                        split = true;
                    if (!split && edge->slope > 0) {
                        if (verticalReturnCrossings.empty())
                            verticalReturnCrossings.assign(edges.size(), uncheckedCrossing);
                        auto &crossing = verticalReturnCrossings[edge->sourceOrder];
                        if (crossing == uncheckedCrossing &&
                            !findVerticalReturnCrossing(*edge, winding, crossing))
                            return false;
                        split = y >= crossing;
                    }
                    if (split) {
                        if (winding + change != 0 && winding + twin->winding == 0) {
                            std::swap(active[i - 1], active[i]);
                            edge = active[i - 1];
                            change = edge->winding;
                        }
                        if (winding + change == 0) {
                            if (splitConvergence) precedingConvergence = edge;
                            break;
                        }
                    }
                }
                if (trackSolidEvents && winding && edge->slope < 0 && retraces(edge, twin) &&
                    winding + first->winding == 0 && adjacent && edge->slope < adjacent->slope && adjacent->slope < 0 &&
                    edge->x == adjacent->x && edge->bottom == adjacent->bottom &&
                    (eventBefore(*edge, *adjacent) || eventBefore(*twin, *adjacent))) {
                    const auto *companion = i + 2 < active.size() ? active[i + 2] : nullptr;
                    const bool adjacentCloses = retraces(adjacent, companion) &&
                        winding + (eventBefore(*adjacent, *companion) ? adjacent : companion)->winding == 0;
                    // An adjacent closing pair absorbs the transition unless a rising edge converges at its endpoint.
                    if (adjacentCloses && !spend(active.size())) return false;
                    const auto *departing = i + 3 < active.size() ? active[i + 3] : nullptr;
                    const auto *returning = i + 4 < active.size() ? active[i + 4] : nullptr;
                    const bool fannedRetraces = retraces(departing, returning) && departing->slope > 0 &&
                        departing->x == edge->x && departing->bottom == edge->bottom &&
                        poolBlock(*edge) != poolBlock(*twin);
                    const bool retainSplit = fannedRetraces || !adjacentCloses || std::ranges::any_of(active, [&](const auto *other) {
                        return other->slope > 0 && other->top == edge->top &&
                            std::abs(other->xAt(edge->top) - edge->xAt(edge->top)) <= 1;
                    });
                    if (retainSplit) {
                        if (winding + change != 0 && winding + twin->winding == 0) {
                            std::swap(active[i - 1], active[i]);
                            edge = active[i - 1];
                            change = edge->winding;
                        }
                        if (winding + change == 0) {
                            if (fannedRetraces) precedingFan = edge;
                            break;
                        }
                    }
                }
                change += active[i++]->winding;
            }
            const bool wasInside = winding != 0;
            winding = originalWinding ? winding + change : winding ^ 1;
            if (wasInside == (winding != 0)) continue;
            if (!wasInside) {
                leftEdge = edge;
                continue;
            }
            const auto &left = *leftEdge, &right = *edge;
            const auto leftBottom = left.xAt(y), leftTop = left.xAt(top);
            const auto rightBottom = right.xAt(y), rightTop = right.xAt(top);
            const auto first = std::clamp(anchor + (std::min(leftBottom, leftTop) >> 12),
                                          std::int64_t(0), std::int64_t(width));
            const auto last = std::clamp(anchor + ((std::max(rightBottom, rightTop) + grid - 1) >> 12),
                                         first, std::int64_t(width));
            if (!spend(last - first)) return false;

            const auto leading = leftTop >> 12;
            const auto leadingArea = (top - y) * (grid - (leftTop & (grid - 1)));
            // A span that reaches another column rounds up its leading rectangle on the area grid.
            // A span that ends in the same column integrates both boundaries together.
            const auto leadingBias = leading < (rightTop >> 12) ? 2 * ((-leadingArea) & (grid - 1)) : 0;
            const auto stripArea = 2 * grid * (top - y);
            for (auto column = first; column < last; ++column) {
                const auto x = (column - anchor) * grid;
                if (boundaryCorrections) {
                    auto coverage = std::max(std::int64_t(0),
                        std::min(x + grid, rightTop) - std::max(x, leftTop)) * (top - y);
                    if (leading == column - anchor && rightTop >= x + grid)
                        coverage = (coverage + grid - 1) & -grid;
                    const auto area2 = 2 * coverage + left.correction(leftBottom, leftTop, x, x + grid, y, top)
                        - right.correction(rightBottom, rightTop, x, x + grid, y, top);
                    row[column] += double(area2) / (2. * grid * grid);
                    continue;
                }
                // Integrate within this cell. A long edge's reciprocal rounding error must
                // stay local to its intersection with the cell's two vertical boundaries.
                const auto afterLeft = left.area(leftBottom, leftTop, x + grid, y, top, 1);
                const auto beforeRight = right.area(rightBottom, rightTop, x, y, top, -1);
                const auto bias = column - anchor == leading ? leadingBias : 0;
                row[column] += double(afterLeft + beforeRight - stripArea + bias) / (2. * grid * grid);
            }
        }
        // Do not carry the coverage-only tie order into the next strip.
        for (const auto &[offset, order] : coverageReorders)
            std::ranges::copy(order, active.begin() + offset);
        coverageReorders.clear();
        y = top;
    }
    // Fixed-point corrections can leave a negative residue where two edges converge.
    // Saturate after summing the strips so that residue cannot turn into visible ink.
    for (auto &area : areas) area = std::max(area, 0.);
    return true;
}

} // namespace contour_scan::detail
