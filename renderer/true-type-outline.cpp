#include "true-type-outline.hpp"
#include "outline-winding.hpp"
#include "font.hpp"

#include <array>
#include <bit>

namespace contour_scan::detail {
namespace {

constexpr auto glyf = FT_MAKE_TAG('g', 'l', 'y', 'f');
constexpr auto loca = FT_MAKE_TAG('l', 'o', 'c', 'a');
constexpr auto hmtx = FT_MAKE_TAG('h', 'm', 't', 'x');
constexpr int designGrid = 16384;
constexpr unsigned maxPoints = 65535;

struct Reader {
    std::span<const std::uint8_t> remaining;
    bool valid = true;

    unsigned number(unsigned size) {
        if (remaining.size() < size) {
            valid = false;
            return 0;
        }
        unsigned value = 0;
        for (const auto byte : remaining.first(size))
            value = (value << 8) | byte;
        remaining = remaining.subspan(size);
        return value;
    }
    int signedNumber(unsigned size) {
        const auto bits = number(size);
        return size == 1 ? std::bit_cast<std::int8_t>(std::uint8_t(bits))
                         : std::bit_cast<std::int16_t>(std::uint16_t(bits));
    }
    void skip(std::size_t size) {
        if (remaining.size() < size)
            valid = false;
        else
            remaining = remaining.subspan(size);
    }
};

bool tableBytes(FT_Face face, FT_ULong tag, FT_Long offset, std::span<std::uint8_t> bytes) {
    FT_ULong length = bytes.size();
    return !FT_Load_Sfnt_Table(face, tag, offset, bytes.data(), &length) && length == bytes.size();
}

struct GridPoint {
    std::int64_t x{}, y{};
    bool onCurve{};
};

struct Contour {
    unsigned end;
    GridPoint start{};
};

struct GlyphOutline {
    std::vector<GridPoint> points;
    std::vector<Contour> contours;
    bool overlappingComponents = false;
};

Point windingPoint(GridPoint point) {
    return {double(point.x) / designGrid, double(point.y) / designGrid};
}

WindingPath windingPath(std::span<const GridPoint> points, const Contour &contour, std::size_t &commands) {
    WindingPath path;
    const auto start = points.front().onCurve ? points.front() : points.back().onCurve ? points.back() : contour.start;
    if (points.front().onCurve) points = points.subspan(1);
    else if (points.back().onCurve) points = points.first(points.size() - 1);
    auto from = windingPoint(start);
    path.low = path.high = from;
    const auto emit = [&](GridPoint endpoint, std::optional<GridPoint> control = std::nullopt) {
        const auto end = windingPoint(endpoint);
        path.append({from, control ? windingPoint(*control) : from, end,
                     control ? WindingCurve::Quadratic : WindingCurve::Line});
        from = end;
    };
    for (std::size_t j = 0; j < points.size(); ++j) {
        const auto point = points[j];
        if (point.onCurve) emit(point);
        else {
            const auto next = j + 1 < points.size() ? points[j + 1] : start;
            if (next.onCurve) {
                emit(next, point);
                ++j;
            } else {
                emit({(point.x + next.x) / 2, (point.y + next.y) / 2, true}, point);
            }
        }
    }
    // Count the move and close alongside the emitted lines and quadratics.
    commands += path.segments.size() + 2;
    const auto last = windingPoint(start);
    if (from.x != last.x || from.y != last.y)
        emit(start);
    else
        path.retainedClosingEndpoint = !path.segments.empty() &&
            path.segments.back().curve == WindingCurve::Quadratic;
    return path;
}

void normalizeContourWinding(GlyphOutline &glyph) {
    constexpr std::size_t maxCommands = 1024;
    if (glyph.contours.size() < 2 || glyph.contours.size() > maxCommands / 2) return;
    std::vector<std::span<GridPoint>> contours;
    std::vector<WindingPath> paths;
    std::size_t first = 0;
    std::size_t commands = 0;
    for (const auto &contour : glyph.contours) {
        auto points = std::span(glyph.points).subspan(first, contour.end + 1 - first);
        paths.push_back(windingPath(points, contour, commands));
        if (commands > maxCommands) return;
        contours.push_back(points);
        first = contour.end + 1;
    }
    const auto reversed = reversedContourWinding(paths);
    for (std::size_t i = 0; i < paths.size(); ++i) {
        if (reversed[i]) std::ranges::reverse(contours[i]);
    }
}

enum class VariationPoints { Outline, Components, NonspacingComponents };

constexpr auto gvar = FT_MAKE_TAG('g', 'v', 'a', 'r');
constexpr auto hvar = FT_MAKE_TAG('H', 'V', 'A', 'R');

std::vector<unsigned> packedPointIndices(Reader &reader, unsigned total) {
    unsigned count = reader.number(1);
    if (count & 128) count = ((count & 127) << 8) | reader.number(1);
    if (count > total) {
        reader.valid = false;
        return {};
    }
    std::vector<unsigned> indices;
    indices.reserve(count);
    unsigned point = 0;
    while (reader.valid && indices.size() < count) {
        const auto run = reader.number(1);
        const auto size = (run & 127) + 1;
        if (size > count - indices.size()) {
            reader.valid = false;
            break;
        }
        for (unsigned i = 0; i < size; ++i) {
            const auto step = reader.number(run & 128 ? 2 : 1);
            point += step;
            if (point >= total || (!step && !indices.empty())) {
                reader.valid = false;
                break;
            }
            indices.push_back(point);
        }
    }
    return indices;
}

std::vector<double> packedDeltas(Reader &reader, unsigned count, double scalar) {
    std::vector<double> deltas;
    deltas.reserve(count);
    while (reader.valid && deltas.size() < count) {
        const auto run = reader.number(1);
        const auto size = (run & 63) + 1;
        if (size > count - deltas.size()) {
            reader.valid = false;
            break;
        }
        if ((run & 192) == 128) {
            deltas.insert(deltas.end(), size, 0.);
            continue;
        }
        for (unsigned i = 0; i < size; ++i) {
            const auto delta = (run & 192) == 192
                ? std::bit_cast<std::int32_t>(std::uint32_t(reader.number(4)))
                : reader.signedNumber(run & 64 ? 2 : 1);
            deltas.push_back(std::round(delta * scalar * 65536.) / 65536.);
        }
    }
    return deltas;
}

void interpolateContour(std::span<const GridPoint> points, std::span<const std::uint8_t> explicitPoints,
                        std::span<Point> deltas, bool positioned) {
    const auto first = std::ranges::find(explicitPoints, 1);
    if (first == explicitPoints.end()) return;
    const auto start = std::size_t(first - explicitPoints.begin());
    const auto interpolate = [positioned](auto value, auto lo, auto hi, double low, double high) {
        if (positioned && lo != hi && std::min(lo, hi) <= value && value <= std::max(lo, hi)) {
            // Interpolate the moved endpoints in contour order before staging the result to 26.6.
            const float point = double(value) / designGrid;
            const float start = double(lo) / designGrid, end = double(hi) / designGrid;
            const float movedStart = start + low, movedEnd = end + high;
            const auto relative = (point - start) * (movedEnd - movedStart) / (end - start);
            return double(movedStart + relative) - point;
        }
        if (lo > hi) {
            std::swap(lo, hi);
            std::swap(low, high);
        }
        if (lo == hi) return low == high ? low : 0.;
        if (value <= lo) return low;
        if (value >= hi) return high;
        return low + std::round((high - low) * 65536. * double(value - lo) / double(hi - lo)) / 65536.;
    };
    const auto next = [&](std::size_t i) { return (i + 1) % points.size(); };
    auto left = start;
    do {
        auto right = next(left);
        while (!explicitPoints[right]) right = next(right);
        // The wrapped interval starts its arithmetic at the first touched point.
        const auto anchor = right < left ? right : left;
        const auto opposite = right < left ? left : right;
        for (auto i = next(left); i != right; i = next(i)) {
            deltas[i] = {
                interpolate(points[i].x, points[anchor].x, points[opposite].x, deltas[anchor].x, deltas[opposite].x),
                interpolate(points[i].y, points[anchor].y, points[opposite].y, deltas[anchor].y, deltas[opposite].y),
            };
        }
        left = right;
    } while (left != start);
}

struct Variations {
    std::span<const std::uint8_t> bytes;
    std::span<const FT_Fixed> normalized;
    bool horizontalMetrics;
    CompositePointRounding rounding;
    bool floatPositions;

    double tupleScalar(Reader &headers, Reader peakReader, bool intermediate) const {
        const auto axes = normalized.size();
        std::vector<int> peak(axes), start(axes), end(axes);
        for (auto &point : peak) point = peakReader.signedNumber(2) * 4;
        if (intermediate) {
            for (auto &point : start) point = headers.signedNumber(2) * 4;
            for (auto &point : end) point = headers.signedNumber(2) * 4;
        }
        constexpr double fixedScalarGrid = 16777216.;
        double scalar = floatPositions ? 1. : fixedScalarGrid;
        for (std::size_t i = 0; i < axes; ++i) {
            const auto value = normalized[i], active = FT_Fixed(peak[i]);
            if (!active || value == active) continue;
            const auto low = intermediate ? start[i] : std::min(0, peak[i]);
            const auto high = intermediate ? end[i] : std::max(0, peak[i]);
            if (value <= low || value >= high || !value) return 0.;
            const auto numerator = value < active ? value - low : high - value;
            const auto denominator = value < active ? active - low : high - active;
            if (floatPositions)
                scalar = float(scalar) * (float(numerator) / float(denominator));
            else
                scalar = std::round(scalar * numerator / denominator);
        }
        return floatPositions ? scalar : scalar / fixedScalarGrid;
    }

    bool apply(unsigned id, std::span<GridPoint> points, std::span<const Contour> contours,
               bool wholeGrid, int origin, std::int64_t &phantomLeft,
               VariationPoints kind = VariationPoints::Outline) const {
        phantomLeft = std::int64_t(origin) * designGrid;
        if (normalized.empty()) return true;

        Reader header{bytes};
        if (header.number(4) != 65536 || header.number(2) != normalized.size()) return false;
        const unsigned sharedCount = header.number(2), sharedOffset = header.number(4);
        const unsigned count = header.number(2), flags = header.number(2), dataStart = header.number(4);
        if (id >= count || dataStart > bytes.size() || sharedOffset > bytes.size()) return false;
        const unsigned stride = flags & 1 ? 4 : 2;
        header.skip(id * stride);
        const auto offset = std::uint64_t(header.number(stride)) * (4 / stride);
        const auto end = std::uint64_t(header.number(stride)) * (4 / stride);
        if (!header.valid || end < offset || end > bytes.size() - dataStart) return false;
        if (offset == end) {
            // An unvaried nonspacing composite keeps the origin of its component outlines.
            if (kind == VariationPoints::NonspacingComponents)
                phantomLeft = 0;
            return true;
        }

        const auto glyph = bytes.subspan(dataStart + offset, end - offset);
        Reader tuples{glyph};
        const unsigned tupleCount = tuples.number(2), payload = tuples.number(2);
        if (!tuples.valid || payload < 4 || payload > glyph.size()) return false;
        tuples.remaining = glyph.subspan(4, payload - 4);
        Reader serialized{glyph.subspan(payload)};
        const unsigned total = points.size() + 4;
        if (std::size_t(total) * (tupleCount & 0x0fff) > 8 * 1024 * 1024) return false;
        const auto sharedPoints = tupleCount & 0x8000 ? packedPointIndices(serialized, total) : std::vector<unsigned>{};
        if (!serialized.valid) return false;

        const unsigned tupleBytes = normalized.size() * 2;
        std::vector<Point> accumulated(total);
        const bool keepPositioned = !floatPositions && !wholeGrid && kind == VariationPoints::Outline;
        const bool separateOffsets = floatPositions && kind != VariationPoints::Outline;
        const bool floatUpdates = floatPositions || keepPositioned;
        if (floatUpdates && !separateOffsets) {
            for (unsigned i = 0; i < points.size(); ++i)
                accumulated[i] = windingPoint(points[i]);
            accumulated[points.size()].x = origin;
        }
        const auto addDelta = [&](Point base, Point delta, double weight) {
            if (!floatUpdates) return base + delta;
            // Each tuple updates the accumulated design position in single precision.
            const auto scalar = float(weight);
            return Point{std::fma(float(delta.x), scalar, float(base.x)),
                         std::fma(float(delta.y), scalar, float(base.y))};
        };
        const auto displacement = [](Point moved, Point original) {
            return Point{float(moved.x) - float(original.x), float(moved.y) - float(original.y)};
        };
        for (unsigned t = 0; t < (tupleCount & 0x0fff); ++t) {
            const unsigned size = tuples.number(2), index = tuples.number(2);
            const unsigned shared = index & 0x0fff;
            auto peak = tuples.remaining;
            if (index & 0x8000) {
                tuples.skip(tupleBytes);
            } else {
                const auto tupleOffset = std::size_t(sharedOffset) + std::size_t(shared) * tupleBytes;
                if (shared >= sharedCount || tupleOffset > bytes.size() ||
                    tupleBytes > bytes.size() - tupleOffset) return false;
                peak = bytes.subspan(tupleOffset, tupleBytes);
            }
            const auto scalar = tupleScalar(tuples, {peak}, index & 0x4000);
            if (!tuples.valid || size > serialized.remaining.size()) return false;
            Reader packet{serialized.remaining.first(size)};
            serialized.skip(size);
            if (!scalar) continue;
            const auto indices = index & 0x2000 ? packedPointIndices(packet, total) : sharedPoints;
            const auto deltaCount = indices.empty() ? total : unsigned(indices.size());
            const auto deltaScale = floatUpdates ? 1. : scalar;
            const auto dx = packedDeltas(packet, deltaCount, deltaScale);
            const auto dy = packedDeltas(packet, deltaCount, deltaScale);
            if (!packet.valid) return false;
            if (indices.empty()) {
                for (unsigned i = 0; i < total; ++i)
                    accumulated[i] = addDelta(accumulated[i], {dx[i], dy[i]}, scalar);
            } else {
                std::vector<std::uint8_t> explicitPoints(total);
                std::vector<Point> deltas(total);
                for (unsigned i = 0; i < indices.size(); ++i) {
                    explicitPoints[indices[i]] = 1;
                    const auto index = indices[i];
                    if (keepPositioned && index < points.size()) {
                        const auto original = windingPoint(points[index]);
                        deltas[index] = displacement(addDelta(original, {dx[i], dy[i]}, scalar), original);
                    } else {
                        deltas[index] = {dx[i], dy[i]};
                    }
                }
                unsigned start = 0;
                for (const auto &contour : contours) {
                    const auto n = contour.end + 1 - start;
                    interpolateContour(points.subspan(start, n), std::span(explicitPoints).subspan(start, n),
                                       std::span(deltas).subspan(start, n), !floatPositions && !wholeGrid);
                    start += n;
                }
                for (unsigned i = 0; i < total; ++i) {
                    if (keepPositioned && i < points.size()) {
                        // Sparse tuple interpolation starts from the same original point every time.
                        // Subtract that point before adding the displacement to the accumulated position.
                        const auto original = windingPoint(points[i]);
                        const auto delta = displacement(addDelta(original, deltas[i], 1.), original);
                        accumulated[i] = {float(accumulated[i].x) + float(delta.x),
                                          float(accumulated[i].y) + float(delta.y)};
                    } else {
                        accumulated[i] = addDelta(accumulated[i], deltas[i], scalar);
                    }
                }
            }
        }

        const auto coordinate = [&](std::int64_t point, double delta) {
            const auto exact = double(point) / designGrid + delta;
            const auto value = float(exact);
            constexpr auto limit = std::int64_t{1} << 42;
            constexpr double gridLimit = double(limit) / (designGrid / 64);
            const auto gridPoint = std::int64_t(std::clamp(std::round(value * 64.), -gridLimit, gridLimit));
            if (!wholeGrid) return gridPoint * (designGrid / 64);
            if (rounding == CompositePointRounding::DirectHalfAway || rounding == CompositePointRounding::DirectHalfUp) {
                const auto rounded = rounding == CompositePointRounding::DirectHalfAway ? double(std::round(value))
                    : std::floor(exact + .5);
                return std::int64_t(std::clamp(rounded, -gridLimit / 64, gridLimit / 64)) * designGrid;
            }
            // Keep an exact design-space tie distinct from one introduced by 26.6 staging.
            if (rounding == CompositePointRounding::HalfUp && exact - std::floor(exact) == .5)
                return std::int64_t(std::floor(exact) + 1) * designGrid;
            const auto whole = gridPoint >> 6;
            const auto fraction = gridPoint & 63;
            return (whole + (fraction > 32 || (fraction == 32 && (whole & 1)))) * designGrid;
        };
        const auto resolve = [&](std::int64_t point, double value) {
            // Component tuples accumulate offsets before adding the base translation in single precision.
            if (separateOffsets)
                return coordinate(0, float(double(point) / designGrid) + float(value));
            return coordinate(floatUpdates ? 0 : point, value);
        };
        for (unsigned i = 0; i < points.size(); ++i) {
            points[i].x = resolve(points[i].x, accumulated[i].x);
            points[i].y = resolve(points[i].y, accumulated[i].y);
        }
        if (!horizontalMetrics)
            phantomLeft = resolve(phantomLeft, accumulated[points.size()].x);
        return true;
    }
};

bool simpleGlyph(Reader &reader, int contourCount, int origin, GlyphOutline &out) {
    if (unsigned(contourCount) > reader.remaining.size() / 2) return false;
    out.contours.reserve(contourCount);
    for (int i = 0; i < contourCount; ++i) {
        const auto end = reader.number(2);
        if (end >= maxPoints || (!out.contours.empty() && end <= out.contours.back().end))
            return false;
        out.contours.push_back({end});
    }
    reader.skip(reader.number(2)); // Hint instructions are independent of the vector outline.
    if (out.contours.empty())
        return reader.valid;

    const auto count = out.contours.back().end + 1;
    std::array<std::uint8_t, 128> localFlags;
    std::vector<std::uint8_t> overflow;
    if (count > localFlags.size()) overflow.resize(count);
    auto* flags = overflow.empty() ? localFlags.data() : overflow.data();
    for (unsigned i = 0; reader.valid && i < count;) {
        const auto value = reader.number(1);
        flags[i++] = value;
        if (value & 8) {
            const auto additional = reader.number(1);
            if (additional > count - i) return false;
            std::fill_n(flags + i, additional, value);
            i += additional;
        }
    }
    if (!reader.valid) return false;

    const auto delta = [&](unsigned flag, unsigned byte, unsigned positive) {
        if (flag & byte) {
            const int value = reader.number(1);
            return flag & positive ? value : -value;
        }
        return flag & positive ? 0 : reader.signedNumber(2);
    };
    out.points.resize(count);
    std::int64_t x = -origin;
    std::int64_t y = 0;
    for (unsigned i = 0; i < count; ++i) {
        x += delta(flags[i], 2, 16);
        out.points[i].x = x * designGrid;
        out.points[i].onCurve = flags[i] & 1;
    }
    for (unsigned i = 0; i < count; ++i) {
        y += delta(flags[i], 4, 32);
        out.points[i].y = y * designGrid;
    }

    unsigned first = 0;
    for (auto &contour : out.contours) {
        const auto a = out.points[first], b = out.points[contour.end];
        if (!a.onCurve && !b.onCurve) {
            contour.start = {(a.x + b.x) / (2 * designGrid) * designGrid,
                             (a.y + b.y) / (2 * designGrid) * designGrid, true};
        }
        first = contour.end + 1;
    }
    return reader.valid;
}

struct ComponentTransform {
    int xx = designGrid, xy = 0, yx = 0, yy = designGrid;

    GridPoint apply(GridPoint p, bool varied = false) const {
        const auto scale = [varied](std::int64_t n, int factor) {
            const auto product = n * factor;
            // The varied component grid resolves a negative half-unit toward the upper integer.
            if (varied && product < 0 && product % designGrid == -designGrid / 2)
                return product / designGrid;
            return (product + (product < 0 ? -designGrid / 2 : designGrid / 2)) / designGrid;
        };
        return {scale(p.x, xx) + scale(p.y, xy), scale(p.x, yx) + scale(p.y, yy), p.onCurve};
    }
};

struct Decoder {
    FT_Face face;
    std::span<const std::uint32_t> offsets;
    std::span<const std::int16_t> bearings;
    std::span<const std::uint16_t> advances;
    Variations variations;
    std::int64_t rootOrigin{};
    bool wholeGrid = false;
    bool scaledRootComponent = false;
    unsigned remaining = 1024;

    bool load(unsigned glyph, unsigned depth, GlyphOutline &out) {
        if (depth > 24 || remaining == 0 || glyph >= bearings.size()) return false;
        --remaining;
        const auto offset = offsets[glyph], length = offsets[glyph + 1] - offset;
        if (!length) return true;
        if (length < 10 || length > 1024 * 1024) return false;
        std::vector<std::uint8_t> bytes(length);
        if (!tableBytes(face, glyf, offset, bytes)) return false;
        Reader reader{bytes};
        const int contours = reader.signedNumber(2);
        const int origin = reader.signedNumber(2) - bearings[glyph];
        reader.skip(6);
        if (!reader.valid) return false;
        if (contours >= 0) {
            if (variations.normalized.empty())
                return simpleGlyph(reader, contours, origin, out);
            if (!simpleGlyph(reader, contours, 0, out)) return false;
            for (auto &contour : out.contours) contour.start = {};
            std::int64_t phantomLeft = 0;
            if (!variations.apply(glyph, out.points, out.contours, wholeGrid, origin, phantomLeft))
                return false;
            if (!depth) rootOrigin = phantomLeft;
            return true;
        }

        struct Component {
            unsigned flags, id;
            int u, v;
            ComponentTransform transform;
        };
        constexpr unsigned overlapCompound = 0x400;
        std::vector<Component> components;
        unsigned flags;
        do {
            flags = reader.number(2);
            if (components.empty()) out.overlappingComponents = flags & overlapCompound;
            const auto id = reader.number(2);
            const bool translated = flags & 2;
            const unsigned size = flags & 1 ? 2 : 1;
            const int u = translated ? reader.signedNumber(size) : int(reader.number(size));
            const int v = translated ? reader.signedNumber(size) : int(reader.number(size));
            ComponentTransform transform;
            if (flags & 8) {
                transform.xx = transform.yy = reader.signedNumber(2);
            } else if (flags & 64) {
                transform.xx = reader.signedNumber(2);
                transform.yy = reader.signedNumber(2);
            } else if (flags & 128) {
                transform.xx = reader.signedNumber(2);
                transform.yx = reader.signedNumber(2);
                transform.xy = reader.signedNumber(2);
                transform.yy = reader.signedNumber(2);
            }

            if (!reader.valid || components.size() >= remaining) return false;
            components.push_back({flags, id, u, v, transform});
        } while (flags & 32);
        if (flags & 256) reader.skip(reader.number(2));
        if (!reader.valid) return false;

        const bool varied = !variations.normalized.empty();
        std::vector<GridPoint> shifts;
        if (varied) {
            wholeGrid = true;
            for (const auto &c : components)
                shifts.push_back({std::int64_t(c.u) * designGrid, std::int64_t(c.v) * designGrid});
            std::int64_t phantomLeft = 0;
            const auto variationPoints = advances[glyph] ? VariationPoints::Components
                                                         : VariationPoints::NonspacingComponents;
            if (!variations.apply(glyph, shifts, {}, true, origin, phantomLeft, variationPoints))
                return false;
            if (!depth) rootOrigin = phantomLeft;
        }
        unsigned index = 0;
        for (const auto &[flags, id, u, v, transform] : components) {
            // A single uniformly scaled component can reuse its local path.
            if (!depth && !varied && components.size() == 1 && (flags & 2))
                scaledRootComponent = transform.xx > 0 && transform.xx != designGrid &&
                    transform.xx == transform.yy && !transform.xy && !transform.yx;
            GlyphOutline child;
            if (!load(id, depth + 1, child) || child.points.size() > maxPoints - out.points.size())
                return false;
            for (auto &point : child.points) {
                if (varied) {
                    point.x /= designGrid;
                    point.y /= designGrid;
                }
                point = transform.apply(point, varied);
                if (varied) {
                    point.x *= designGrid;
                    point.y *= designGrid;
                }
            }
            const auto shift = varied ? shifts[index++] :
                GridPoint{std::int64_t(u) * designGrid, std::int64_t(v) * designGrid};
            auto tx = shift.x, ty = shift.y;
            if (!(flags & 2)) {
                if (unsigned(u) >= out.points.size() || unsigned(v) >= child.points.size()) return false;
                tx = out.points[u].x - child.points[v].x;
                ty = out.points[u].y - child.points[v].y;
            } else if (flags & 0x800) {
                tx = std::llround(std::hypot(transform.xx, transform.xy) * tx / (double(designGrid) * designGrid)) * designGrid;
                ty = std::llround(std::hypot(transform.yx, transform.yy) * ty / (double(designGrid) * designGrid)) * designGrid;
            }
            const auto offsetPoint = [&](GridPoint &p) {
                p.x += tx;
                p.y += ty;
                constexpr auto limit = std::int64_t(1) << 42;
                return std::abs(p.x) <= limit && std::abs(p.y) <= limit;
            };

            for (auto &point : child.points)
                if (!offsetPoint(point)) return false;
            for (auto &contour : child.contours) {
                contour.end += out.points.size();
                if (contour.start.onCurve) {
                    contour.start = transform.apply(contour.start);
                    if (!offsetPoint(contour.start)) return false;
                }
                out.contours.push_back(contour);
            }
            out.points.insert(out.points.end(), child.points.begin(), child.points.end());
        }
        return true;
    }
};

} // namespace

void TrueTypeOutline::load(FT_Face next, bool interpolateVariations) {
    face = nullptr;
    offsets.clear();
    bearings.clear();
    advances.clear();
    variationBytes.clear();
    variable = FT_HAS_MULTIPLE_MASTERS(next);
    hasWindingDescriptor = false;
    if ((variable && !interpolateVariations) || next->num_glyphs < 1 || next->num_glyphs > 65535)
        return;
    const auto *head = static_cast<const TT_Header *>(FT_Get_Sfnt_Table(next, FT_SFNT_HEAD));
    const auto *horizontal = static_cast<const TT_HoriHeader *>(FT_Get_Sfnt_Table(next, FT_SFNT_HHEA));
    if (!head || !horizontal || (head->Index_To_Loc_Format != 0 && head->Index_To_Loc_Format != 1))
        return;
    const unsigned metrics = horizontal->number_Of_HMetrics, count = next->num_glyphs;
    if (!metrics || metrics > count) return;

    const unsigned stride = head->Index_To_Loc_Format == 0 ? 2 : 4;
    std::vector<std::uint8_t> locations((count + 1) * stride), widths((count + metrics) * 2);
    FT_ULong glyfLength = 0;
    if (FT_Load_Sfnt_Table(next, glyf, 0, nullptr, &glyfLength) || !glyfLength ||
        !tableBytes(next, loca, 0, locations) || !tableBytes(next, hmtx, 0, widths))
        return;
    Reader locationReader{locations}, widthReader{widths};
    for (unsigned i = 0; i <= count; ++i) {
        const auto location = std::uint64_t(locationReader.number(stride)) * (4 / stride);
        if (location > glyfLength || (!offsets.empty() && location < offsets.back()))
            return;
        offsets.push_back(location);
    }

    unsigned advance = 0;
    for (unsigned i = 0; i < count; ++i) {
        if (i < metrics) advance = widthReader.number(2);
        advances.push_back(advance);
        bearings.push_back(widthReader.signedNumber(2));
    }
    if (variable) {
        FT_ULong length = 0;
        if (FT_Load_Sfnt_Table(next, gvar, 0, nullptr, &length) || length < 20 || length > maxFontBytes)
            return;
        variationBytes.resize(length);
        if (!tableBytes(next, gvar, 0, variationBytes)) return;
        length = 0;
        hasHorizontalVariations = !FT_Load_Sfnt_Table(next, hvar, 0, nullptr, &length) && length >= 20;
    }
    hasWindingDescriptor = !variable && metadataHint(next, false).normalizeWinding;
    face = next;
}

std::optional<unsigned> TrueTypeOutline::advance(unsigned glyph) const {
    if (!available() || glyph >= advances.size()) return std::nullopt;
    return advances[glyph];
}

bool TrueTypeOutline::isComposite(unsigned glyph) const {
    if (!available() || glyph >= advances.size() || offsets[glyph + 1] - offsets[glyph] < 10)
        return false;
    std::array<std::uint8_t, 2> count{};
    return tableBytes(face, glyf, offsets[glyph], count) && (count.front() & 0x80);
}

bool TrueTypeOutline::prepare(Outline &outline, unsigned glyph, const OutlinePlacement &placement,
                              std::optional<Affine> transform, std::span<const FT_Fixed> blend,
                              CompositePointRounding rounding, std::optional<Point> deviceOrigin,
                              bool floatVariationPositions, DegenerateContour degenerateContour, GlyphWinding winding) const {
    GlyphOutline source;
    Decoder decoder{face, offsets, bearings, advances,
                    {variationBytes, blend, hasHorizontalVariations, rounding, floatVariationPositions}};
    if (!available() || variable != !blend.empty() || !decoder.load(glyph, 0, source))
        return false;
    if (degenerateContour == DegenerateContour::SuppressGlyph) {
        unsigned first = 0;
        for (const auto &contour : source.contours) {
            if (contour.end == first + 1 && !source.points[first].onCurve)
                return true;
            first = contour.end + 1;
        }
    }
    const bool normalize = winding == GlyphWinding::Descriptor && hasWindingDescriptor &&
        !source.overlappingComponents && !transform;
    if (normalize)
        normalizeContourWinding(source);
    const double scale = placement.scale * (64. / designGrid);
    const auto mapCoordinates = [&](double x, double y) {
        if (transform)
            return paintedOutlinePoint(transform->map({x / designGrid, y / designGrid}),
                                       placement, deviceOrigin);
        return Point{float((x - decoder.rootOrigin) * scale + placement.phaseX),
                     float(placement.hint.apply(y * scale + placement.phaseY))};
    };
    outline.contours.reserve(outline.contours.size() + source.contours.size());
    const auto map = [&](GridPoint point) { return mapCoordinates(point.x, point.y); };
    unsigned first = 0;
    for (const auto &contour : source.contours) {
        unsigned next = first, end = contour.end + 1;
        const auto &front = source.points[first], &back = source.points[contour.end];
        // A lone line has no traversal for winding normalization. A quadratic
        // can still submit a closing curve with the same start and end point.
        if ((first == contour.end && (normalize || end < source.points.size())) ||
            (normalize && end == first + 2 && front.onCurve && back.onCurve)) {
            first = end;
            continue;
        }
        const auto start = front.onCurve ? source.points[next++] :
            back.onCurve ? source.points[--end] : !variable ? contour.start :
            GridPoint{(front.x + back.x) / 2, (front.y + back.y) / 2, true};

        outline.move(map(start));
        outline.contours.back().reserve(contour.end - first + 2);
        for (; next < end; ++next) {
            const auto p = source.points[next];
            if (p.onCurve) {
                outline.line(map(p));
            } else {
                const auto q = next + 1 == end ? start : source.points[next + 1];
                if (q.onCurve) {
                    outline.quad(map(p), map(q));
                    if (next + 1 < end) ++next;
                } else {
                    // Implied points can land halfway between two component grid coordinates.
                    const auto x = p.x + q.x, y = p.y + q.y;
                    auto midpoint = transform ? mapCoordinates(x / 2, y / 2)
                                              : mapCoordinates(x * .5, y * .5);
                    if (transform && deviceOrigin && decoder.scaledRootComponent && outline.componentMidpointOriginX) {
                        // The reused path places its midpoint relative to the scaled logical origin.
                        const auto point = transform->map({(x / 2) / double(designGrid), (y / 2) / double(designGrid)});
                        const double units = face->units_per_EM;
                        const double pixels = 64 * placement.scale * units;
                        const double localX = (point.x / units) * pixels;
                        midpoint.x = float(localX + *outline.componentMidpointOriginX) - deviceOrigin->x;
                    }
                    outline.quad(map(p), midpoint);
                }
            }
            if (outline.edgeCount() > maxPoints) return false;
        }
        first = contour.end + 1;
    }
    outline.close();
    return true;
}

} // namespace contour_scan::detail
