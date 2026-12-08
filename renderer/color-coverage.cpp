#include "spectrum-dither.hpp"
#include "true-type-outline.hpp"
#include "color-coverage.hpp"
#include "axial-sampling.hpp"
#include "filled-path-coverage.hpp"
#include "packed-coverage.hpp"
#include "vector-coverage.hpp"

#include FT_COLOR_H

#include <array>
#include <numbers>
#include <span>
#include <utility>

namespace contour_scan::detail {
namespace {



using Mask = std::vector<std::uint8_t>;
enum class GradientShape { Plane, BoundedLinear, Radial };
enum class PaintBoundsSpace { Relative, Root, DeviceGroup };
enum class ViewportPacking { Exclusions, DeviceEndpoints, DirectedDeviceEndpoints };

struct ConcentricFrame {
    Point center, radii;
};
constexpr double pi = std::numbers::pi_v<double>;
double fixed(FT_Fixed value) { return value / 65536.; }
Point fixedPoint(FT_Vector p) { return {fixed(p.x), fixed(p.y)}; }
double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
double cross(Point a, Point b) { return a.x * b.y - a.y * b.x; }

unsigned multiply(unsigned a, unsigned b) { return (a * b + 127) / 255; }
unsigned paintOver(unsigned source, unsigned destination) {
    return source + destination * (255 - source) / 255;
}

unsigned combine(unsigned src, unsigned dst, FT_Composite_Mode mode) {
    switch (mode) {
    case FT_COLR_COMPOSITE_CLEAR: return 0;
    case FT_COLR_COMPOSITE_SRC: return src;
    case FT_COLR_COMPOSITE_DEST: return dst;
    case FT_COLR_COMPOSITE_DEST_OVER: return paintOver(dst, src);
    case FT_COLR_COMPOSITE_SRC_IN:
    case FT_COLR_COMPOSITE_DEST_IN: return multiply(src, dst);
    case FT_COLR_COMPOSITE_SRC_OUT: return multiply(src, 255 - dst);
    case FT_COLR_COMPOSITE_DEST_OUT: return multiply(dst, 255 - src);
    case FT_COLR_COMPOSITE_SRC_ATOP: return dst;
    case FT_COLR_COMPOSITE_DEST_ATOP: return src;
    case FT_COLR_COMPOSITE_XOR: return multiply(src, 255 - dst) + multiply(dst, 255 - src);
    case FT_COLR_COMPOSITE_PLUS: return std::min(255u, src + dst);
    default:
        // The color blend modes all use source-over for alpha.
        return mode == FT_COLR_COMPOSITE_SRC_OVER ||
            (mode >= FT_COLR_COMPOSITE_SCREEN && mode < FT_COLR_COMPOSITE_MAX) ? paintOver(src, dst) : 0;
    }
}

Affine around(Affine transform, FT_Fixed x, FT_Fixed y) {
    const Point pivot{fixed(x), fixed(y)};
    const auto offset = pivot - transform.map(pivot);
    transform.dx = offset.x;
    transform.dy = offset.y;
    return transform;
}

std::optional<std::pair<FT_OpaquePaint, Affine>> transformedPaint(const FT_COLR_Paint &node, Affine parent) {
    FT_OpaquePaint paint{};
    Affine next;
    switch (node.format) {
    case FT_COLR_PAINTFORMAT_TRANSFORM: {
        const auto &a = node.u.transform.affine;
        paint = node.u.transform.paint;
        next = {fixed(a.xx), fixed(a.xy), fixed(a.yx), fixed(a.yy), fixed(a.dx), fixed(a.dy)};
        break;
    }
    case FT_COLR_PAINTFORMAT_TRANSLATE: {
        const auto &t = node.u.translate;
        paint = t.paint;
        next = {1, 0, 0, 1, fixed(t.dx), fixed(t.dy)};
        break;
    }
    case FT_COLR_PAINTFORMAT_SCALE: {
        const auto &s = node.u.scale;
        paint = s.paint;
        next = around({fixed(s.scale_x), 0, 0, fixed(s.scale_y)}, s.center_x, s.center_y);
        break;
    }
    case FT_COLR_PAINTFORMAT_ROTATE: {
        const auto &r = node.u.rotate;
        paint = r.paint;
        const double angle = pi * fixed(r.angle);
        next = around({std::cos(angle), -std::sin(angle), std::sin(angle), std::cos(angle)}, r.center_x, r.center_y);
        break;
    }
    case FT_COLR_PAINTFORMAT_SKEW: {
        const auto &s = node.u.skew;
        paint = s.paint;
        next = around({1, -std::tan(pi * fixed(s.x_skew_angle)), std::tan(pi * fixed(s.y_skew_angle)), 1},
            s.center_x, s.center_y);
        break;
    }
    default:
        return std::nullopt;
    }
    const auto matrix = parent * next;
    const auto bounded = [](double value) { return std::isfinite(value) && std::abs(value) <= 1e8; };
    if (!bounded(matrix.xx) || !bounded(matrix.xy) || !bounded(matrix.yx) || !bounded(matrix.yy) ||
        !bounded(matrix.dx) || !bounded(matrix.dy))
        return std::nullopt;
    return std::pair(paint, matrix);
}

struct Tile {
    int left, top, width, height;
};

struct Bounds {
    double left, top, right, bottom;

    bool operator==(const Bounds &) const = default;

    Bounds intersect(Bounds other) const {
        return {std::max(left, other.left), std::max(top, other.top),
                std::min(right, other.right), std::min(bottom, other.bottom)};
    }

    Bounds unite(Bounds other) const {
        return {std::min(left, other.left), std::min(top, other.top),
                std::max(right, other.right), std::max(bottom, other.bottom)};
    }

    bool empty() const { return left >= right || top >= bottom; }
};

double pixelSpan(int pixel, double low, double high) {
    return std::clamp(std::min(pixel + 1., high) - std::max(double(pixel), low), 0., 1.);
}

unsigned rectangleAxisAlpha(double span) {
    return unsigned(std::max(0l, std::lround(span * 256) - 1));
}

Clipper2Lib::Paths64 clipPathColumns(Clipper2Lib::Paths64 paths, const Clipper2Lib::Rect64 &bounds) {
    using namespace Clipper2Lib;
    const auto trim = [&](std::int64_t boundary, bool leading) {
        for (auto &path : paths) {
            if (path.empty()) continue;
            Path64 clipped;
            auto previous = path.back();
            const auto inside = [&](Point64 point) { return leading ? point.x >= boundary : point.x <= boundary; };
            for (const auto point : path) {
                if (inside(point) != inside(previous)) {
                    const auto fraction = double(boundary - previous.x) / (point.x - previous.x);
                    const auto y = previous.y + std::llround((point.y - previous.y) * fraction);
                    clipped.emplace_back(boundary, y);
                }
                if (inside(point)) clipped.push_back(point);
                previous = point;
            }
            path = std::move(clipped);
        }
    };
    trim(bounds.left, true);
    trim(bounds.right, false);
    return paths;
}

std::optional<Bounds> rectangularPath(const Outline &shape) {
    if (shape.contours.size() != 1 || shape.contours.front().size() != 4) return std::nullopt;
    const auto &points = shape.contours.front();
    const auto &a = points[0], &b = points[1], &c = points[2], &d = points[3];
    if (a.x == c.x || a.y == c.y) return std::nullopt;
    const bool orthogonal = (a.x == b.x && b.y == c.y && c.x == d.x && d.y == a.y) ||
        (a.y == b.y && b.x == c.x && c.y == d.y && d.x == a.x);
    if (!orthogonal) return std::nullopt;
    return Bounds{std::min(a.x, c.x) / double(polygonUnit), -std::max(a.y, c.y) / double(polygonUnit),
                  std::max(a.x, c.x) / double(polygonUnit), -std::min(a.y, c.y) / double(polygonUnit)};
}

bool isRectangle(const Outline &shape, const FT_Outline &source) {
    return source.n_contours == 1 && source.n_points == 4 &&
        std::all_of(source.tags, source.tags + 4, [](auto tag) { return FT_CURVE_TAG(tag) == FT_CURVE_TAG_ON; }) &&
        rectangularPath(shape).has_value();
}

enum class RectangularBoundary { None, Collinear, VerticalSubdivision, ClosingRun, OppositeRuns, OppositeHorizontalRuns };

RectangularBoundary rectangularBoundary(const Outline &shape, const FT_Outline &source, Affine transform) {
    if (source.n_contours != 1 || source.n_points <= 4 || shape.contours.size() != 1 ||
        !std::all_of(source.tags, source.tags + source.n_points,
                     [](auto tag) { return FT_CURVE_TAG(tag) == FT_CURVE_TAG_ON; }))
        return RectangularBoundary::None;
    const auto &points = shape.contours.front();
    if (points.size() < 4) return RectangularBoundary::None;
    const auto direction = [](auto from, auto to) {
        if (from.x == to.x) return (to.y > from.y) - (to.y < from.y);
        if (from.y == to.y) return 2 * ((to.x > from.x) - (to.x < from.x));
        return 0;
    };
    auto previous = points.back();
    int previousDirection = direction(points[points.size() - 2], previous);
    int corners = 0;
    std::array<int, 5> segments{};
    for (const auto point : points) {
        const int currentDirection = direction(previous, point);
        if (!currentDirection || !previousDirection || currentDirection == -previousDirection)
            return RectangularBoundary::None;
        corners += currentDirection != previousDirection;
        ++segments[currentDirection + 2];
        previous = point;
        previousDirection = currentDirection;
    }
    if (corners != 4) return RectangularBoundary::None;
    if (segments[0] > 1 && segments[4] > 1 && segments[1] == 1 && segments[3] == 1)
        return RectangularBoundary::OppositeHorizontalRuns;
    const bool oppositeRuns = (segments[0] > 1 && segments[4] > 1) || (segments[1] > 1 && segments[3] > 1);
    if (oppositeRuns) return RectangularBoundary::OppositeRuns;
    // Packed closure requires an axis-aligned source path before device-grid quantization.
    if (((transform.xy == 0 && transform.yx == 0) || (transform.xx == 0 && transform.yy == 0)) &&
        direction(points[points.size() - 2], points.back()) == direction(points.back(), points.front())) {
        const std::span raw(source.points, source.n_points);
        if (std::ranges::adjacent_find(raw, [&](auto from, auto to) { return !direction(from, to); }) == raw.end() &&
            direction(raw[raw.size() - 2], raw.back()) == direction(raw.back(), raw.front()))
            return RectangularBoundary::ClosingRun;
    }
    return segments[1] > 1 || segments[3] > 1
        ? RectangularBoundary::VerticalSubdivision : RectangularBoundary::Collinear;
}

bool hasRetracedVerticalEdge(const Outline &shape, bool includeContained) {
    std::vector<std::array<std::int64_t, 4>> verticalEdges;
    for (const auto &contour : shape.contours) {
        if (contour.empty()) continue;
        auto previous = contour.back();
        for (auto point : contour) {
            const auto x = point.x >> 32, y = point.y >> 32, previousY = previous.y >> 32;
            if (x == (previous.x >> 32) && y != previousY)
                verticalEdges.push_back({x, std::min(y, previousY), y > previousY, std::max(y, previousY)});
            previous = point;
        }
    }
    std::ranges::sort(verticalEdges);
    const bool equalStarts = std::ranges::adjacent_find(verticalEdges, [](const auto &a, const auto &b) {
        return a[0] == b[0] && a[1] == b[1] && a[2] != b[2];
    }) != verticalEdges.end();
    if (equalStarts || !includeContained) return equalStarts;

    // Within each column, an earlier opposite edge can enclose a later edge's whole vertical span.
    constexpr auto unset = std::numeric_limits<std::int64_t>::min();
    std::array<std::int64_t, 2> topByDirection{};
    auto column = unset;
    for (const auto &edge : verticalEdges) {
        if (edge[0] != column) {
            column = edge[0];
            topByDirection.fill(unset);
        }
        const auto direction = edge[2], top = edge[3];
        if (topByDirection[1 - direction] > top) return true;
        topByDirection[direction] = std::max(topByDirection[direction], top);
    }
    return false;
}

unsigned packedPathAxis(int pixel, double low, double high) {
    if (high <= pixel || low >= pixel + 1) return 0;
    // Truncate each excluded edge before converting it to an included coverage byte.
    const auto leading = int(std::clamp(low - pixel, 0., 1.) * 256);
    const auto trailing = int(std::clamp(pixel + 1. - high, 0., 1.) * 256);
    return unsigned(std::max(0, 255 - leading - trailing));
}

std::pair<double, double> packedRectangleAxis(double low, double high) {
    constexpr double units = 256.;
    const auto snap = [](double edge) {
        const auto nextPixel = std::ceil(edge / units);
        // The final subpixel step is represented by the next integer edge.
        return edge == nextPixel * units - 1 ? nextPixel : edge / units;
    };
    return {snap(std::floor(low * units)), snap(std::ceil(high * units))};
}

bool snapsPackedRectangle(const Bounds &bounds, const Outline &shape) {
    const auto nearPixel = [](double coordinate) {
        const auto fraction = std::int64_t(coordinate * grid) & (grid - 1);
        return fraction < 31 || fraction > grid - 32;
    };
    if (!nearPixel(bounds.left) || !nearPixel(bounds.right)) return false;
    const auto &points = shape.contours.front();
    // A horizontal closure does not enter the edge pool.
    return std::ranges::adjacent_find(points, [&](auto a, auto b) {
        return a.y == b.y && !nearPixel(a.y / double(polygonUnit));
    }) == points.end();
}

class LayerPainter {
public:
    LayerPainter(FT_Face face, const TrueTypeOutline &trueType, FT_UInt baseGlyph, int anchor, int baseline, int canvasWidth, int canvasHeight,
                 const OutlinePlacement &placement, double deviceSize, double logicalSize, double backingScale,
                 std::span<const FT_Color> palette, bool usePaletteAlpha, const RasterizationOptions &options)
        : face(face), trueType(trueType), baseGlyph(baseGlyph), anchor(anchor), baseline(baseline),
          deviceOrigin{double(anchor), double(canvasHeight - baseline)},
          canvasClip{0., 0., double(canvasWidth), double(canvasHeight)}, placement(placement),
          displayScale(backingScale), logicalUnit(logicalSize / face->units_per_EM),
          deviceUnit(deviceSize / face->units_per_EM), palette(palette), usePaletteAlpha(usePaletteAlpha),
          options(options), useDeclaredClipBounds(options.colorClipBounds == ColorClipBounds::Declared),
          clipProductBias(options.paintClipRounding == PaintClipRounding::Nearest ? 127 : 0) {}

    void setTile(Tile destination) {
        tile = destination;
        anchor -= tile.left;
        baseline -= tile.top;
    }

    std::optional<Bounds> inferredViewport(FT_OpaquePaint root) {
        const bool groupDeviceEdges = options.paintCompositeClipping == PaintCompositeClipping::Group &&
            options.paintGroupViewport == PaintGroupViewport::DeviceEdges &&
            options.paintViewportCoverage == PaintViewportCoverage::Quantized;
        return paintBounds(root, {}, 0, groupDeviceEdges ? PaintBoundsSpace::Root : PaintBoundsSpace::Relative);
    }

    std::optional<Mask> paintV1(FT_OpaquePaint root, std::optional<Bounds> viewport, const FT_ClipBox *declared,
                                Mask pixels) {
        if (declared) {
            const std::array corners{declared->bottom_left, declared->top_left, declared->top_right, declared->bottom_right};
            gradientClip = gradientClip.intersect(gradientDeviceBounds(corners, {}, true));
        }
        rootClip = viewport;
        declaredRoot = declared && viewport.has_value();
        if (!paint(root, {}, 0, {tile, pixels})) return std::nullopt;
        return pixels;
    }

    std::optional<Mask> paintV0(FT_UInt glyph, LegacyLayerCoverage coverageMethod, Mask result) {
        FT_LayerIterator layers{};
        FT_UInt id{}, color{};
        const bool vector = coverageMethod != LegacyLayerCoverage::Scanline;
        const bool packed = coverageMethod == LegacyLayerCoverage::PackedRectangles;
        const bool trapezoids = packed || coverageMethod == LegacyLayerCoverage::FixedTrapezoids;
        const bool sourceEdges = packed && options.paintPathEdges != PaintPathEdges::PolygonUnion;
        const bool boundaryCorrections = packed && options.paintPathEdges == PaintPathEdges::BoundaryCorrections;
        const auto pathEvents = options.paintSolidPathEvents == PaintSolidPathEvents::SourceOrdered ?
            PathEvents::HoleOpenings : PathEvents::Openings;
        const auto origin = trapezoids && options.paintPathGrid == PaintPathGrid::Device ?
            std::optional{deviceOrigin} : std::nullopt;
        std::vector<double> areas(vector ? result.size() : 0);
        Mask scanline(vector ? 0 : result.size());
        std::size_t work = 8 * 1024 * 1024, trapezoidWork = work;
        while (FT_Get_Color_Glyph_Layer(face, glyph, &id, &color, &layers)) {
            if (!budget()) return std::nullopt;
            Outline shape;
            shape.curveTolerance = 0.2;
            shape.nearestVertices = trapezoids;
            if (!trueType.prepare(shape, id, placement, Affine{}, {}, CompositePointRounding::HalfUp, origin)) {
                shape = {};
                shape.curveTolerance = 0.2;
                shape.nearestVertices = trapezoids;
                if (!loadOutline(id) || !decompose(shape, face->glyph->outline, placement, Affine{}, origin))
                    return std::nullopt;
            }
            const auto rectangle = packed ? rectangularPath(shape) : std::nullopt;
            if (rectangle) {
                const bool snap = snapsPackedRectangle(*rectangle, shape);
                const auto [left, right] = snap ? packedRectangleAxis(rectangle->left, rectangle->right)
                    : std::pair{rectangle->left, rectangle->right};
                const auto [bottom, top] = snap ? packedRectangleAxis(-rectangle->bottom, -rectangle->top)
                    : std::pair{-rectangle->bottom, -rectangle->top};
                for (int y = 0; y < tile.height; ++y) {
                    const auto vertical = packedPathAxis(baseline - y - 1, bottom, top);
                    auto *row = areas.data() + std::size_t(y) * tile.width;
                    for (int x = 0; x < tile.width; ++x) {
                        const auto horizontal = packedPathAxis(x - anchor, left, right);
                        row[x] = (horizontal * vertical / 255) / 256.;
                    }
                }
            } else if (vector) {
                const bool retraced = sourceEdges && hasRetracedVerticalEdge(shape, boundaryCorrections);
                const bool originalWinding = sourceEdges && (!retraced || boundaryCorrections);
                const bool covered = trapezoids && filledPathCoverage(shape, tile.width, tile.height, anchor, baseline,
                                                                       areas, trapezoidWork, originalWinding,
                                                                       boundaryCorrections, pathEvents,
                                                                       retraced && boundaryCorrections);
                if (!covered && !vectorCoverage(shape, tile.width, tile.height, anchor, baseline, areas, work))
                    return std::nullopt;
            } else {
                std::ranges::fill(scanline, 0);
                if (!draw(shape, scanline.data(), tile.width, tile.height, anchor, baseline, false))
                    return std::nullopt;
            }
            const auto opacity = paletteAlpha(color);
            for (std::size_t i = 0; i < result.size(); ++i) {
                const unsigned coverage = vector ? unsigned(std::clamp(std::abs(areas[i]) * 256., 0., 255.))
                                                 : scanline[i];
                // The vector fill applies opacity to the completed coverage mask, rounding up.
                const unsigned ink = (coverage * opacity + 254) / 255;
                result[i] = paintOver(ink, result[i]);
            }
        }
        return result;
    }

private:
    FT_Face face;
    const TrueTypeOutline &trueType;
    const FT_UInt baseGlyph;
    Tile tile{};
    int anchor, baseline;
    Point deviceOrigin;
    const Bounds canvasClip;
    const OutlinePlacement &placement;
    const double displayScale, logicalUnit, deviceUnit;
    std::span<const FT_Color> palette;
    bool usePaletteAlpha;
    const RasterizationOptions &options;
    bool useDeclaredClipBounds;
    unsigned clipProductBias;
    std::size_t pixelsRemaining = 32 * 1024 * 1024;
    std::size_t coverageWorkRemaining = 32 * 1024 * 1024;
    unsigned boundsRemaining = 8192;
    static constexpr double infinity = std::numeric_limits<double>::infinity();
    static constexpr Bounds emptyBounds{infinity, infinity, -infinity, -infinity};
    std::optional<Bounds> rootClip;
    bool declaredRoot = false;
    std::optional<Bounds> compositeRasterBounds;
    enum class ReferenceClip { None, Inferred, InferredUnderRectangle, Declared };
    ReferenceClip referencedClip = ReferenceClip::None;
    std::optional<Bounds> rectangleClip;
    std::optional<Bounds> shadeClip;
    Bounds pathClip{-infinity, -infinity, infinity, infinity};
    Bounds gradientClip = canvasClip;

    struct ActiveClip {
        const Mask *mask;
        const Outline *shape;
        Tile tile;
        Bounds bounds;
        bool rasterizedBySolid = false;
        RectangularBoundary boundary = RectangularBoundary::None;
        FT_UInt glyphId;
        Affine transform;
    };
    std::vector<ActiveClip> activeClips;

    struct ViewportMask {
        Tile tile;
        std::span<const std::uint8_t> pixels;
        Clipper2Lib::Rect64 rasterBounds;
    };
    std::vector<ViewportMask> viewportMasks;

    void clipTransformedViewports(Mask &pixels) const {
        for (int y = 0; y < tile.height; ++y) {
            for (int x = 0; x < tile.width; ++x) {
                auto &pixel = pixels[std::size_t(y) * tile.width + x];
                unsigned coverage = 255;
                for (const auto &viewport : viewportMasks) {
                    const int column = x + tile.left - viewport.tile.left;
                    const int row = y + tile.top - viewport.tile.top;
                    coverage = multiply(coverage, viewport.pixels[std::size_t(row) * viewport.tile.width + column]);
                }
                pixel = multiply(pixel, coverage);
            }
        }
    }

    struct Target {
        Tile tile;
        std::span<std::uint8_t> pixels;
    };

    Mask blank() const { return Mask(std::size_t(tile.width) * tile.height); }

    void blend(const Mask &source, Target destination) const {
        const int left = tile.left - destination.tile.left, top = tile.top - destination.tile.top;
        for (int y = 0; y < tile.height; ++y) {
            const auto *row = source.data() + std::size_t(y) * tile.width;
            auto *under = destination.pixels.data() + std::size_t(top + y) * destination.tile.width + left;
            for (int x = 0; x < tile.width; ++x) under[x] = paintOver(row[x], under[x]);
        }
    }

    unsigned multiplyClip(unsigned ink, unsigned coverage) const {
        return (ink * coverage + clipProductBias) / 255;
    }

    void clipViewport(Mask &pixels, Bounds bounds, ViewportPacking packing = ViewportPacking::Exclusions,
                      unsigned bias = 0) const {
        // Packed edges are quantized in device space before applying the tile crop.
        const bool deviceEdges = packing != ViewportPacking::Exclusions;
        const bool yUp = packing == ViewportPacking::DirectedDeviceEndpoints;
        const int originX = deviceEdges ? tile.left : -anchor;
        const int originY = yUp ? int(deviceOrigin.y) + baseline - 1 : deviceEdges ? tile.top : -baseline;
        if (deviceEdges) {
            const int offsetX = tile.left + anchor;
            bounds.left += offsetX;
            bounds.right += offsetX;
            if (yUp) {
                // Quantize the device endpoints before reversing the row order.
                const auto lowY = deviceOrigin.y - bounds.bottom;
                bounds.bottom = deviceOrigin.y - bounds.top;
                bounds.top = lowY;
            } else {
                const int offsetY = tile.top + baseline;
                bounds.top += offsetY;
                bounds.bottom += offsetY;
            }
        }
        for (int y = 0; y < tile.height; ++y) {
            const auto height = clipAxisPixel(originY + (yUp ? -y : y), bounds.top, bounds.bottom, deviceEdges);
            auto *row = pixels.data() + std::size_t(y) * tile.width;
            for (int x = 0; x < tile.width; ++x) {
                const auto width = clipAxisPixel(x + originX, bounds.left, bounds.right, deviceEdges);
                row[x] = applyPackedClip(row[x], width, height, bias);
            }
        }
    }

    void clipPackedBounds(Mask &pixels, Bounds bounds, unsigned bias, bool separateEdges = false) const {
        const bool packEdges = separateEdges ||
            (options.paintPackedBounds == PaintPackedBounds::IndependentEdges &&
             options.paintRectangularClip != PaintRectangularClip::AreaMask &&
             options.paintViewportCoverage == PaintViewportCoverage::Quantized);
        const auto coverage = [&](int pixel, double low, double high) {
            if (packEdges && low > pixel && high < pixel + 1)
                return clipAxisPixel(pixel, low, high);
            return rectangleAxisAlpha(pixelSpan(pixel, low, high));
        };
        for (int y = 0; y < tile.height; ++y) {
            const auto height = coverage(y - baseline, bounds.top, bounds.bottom);
            auto *row = pixels.data() + std::size_t(y) * tile.width;
            for (int x = 0; x < tile.width; ++x) {
                const auto width = coverage(x - anchor, bounds.left, bounds.right);
                row[x] = (row[x] * (width * height / 255) + bias) / 255;
            }
        }
    }

    Mask clipPrimitive(Mask pixels, std::optional<GradientShape> gradient = std::nullopt,
                       const Mask *preparedSolidPath = nullptr, bool quantizeViewportEnd = false) const {
        if (gradient && *gradient != GradientShape::Radial && !rootClip && !rectangleClip &&
            activeClips.size() == 1 && activeClips.front().boundary != RectangularBoundary::None &&
            referencedClip == ReferenceClip::None &&
            options.paintViewportCoverage == PaintViewportCoverage::Quantized &&
            options.paintRectangularClip == PaintRectangularClip::PackedOppositeRuns) {
            const auto bounds = shadeClip.value_or(activeClips.front().bounds);
            const bool narrow = std::floor(bounds.left) == std::floor(bounds.right) ||
                std::floor(bounds.top) == std::floor(bounds.bottom);
            // A rootless gradient can take packed exclusions from horizontal subdivisions.
            const auto &ring = activeClips.front().shape->contours.front();
            auto preceding = ring.back();
            const auto verticalEdges = std::ranges::count_if(ring, [&](const auto vertex) {
                const bool vertical = vertex.x == preceding.x && vertex.y != preceding.y;
                preceding = vertex;
                return vertical;
            });
            const bool narrowClosingRun = narrow && activeClips.front().boundary == RectangularBoundary::ClosingRun;
            if (verticalEdges == 2 || narrowClosingRun) {
                for (int y = 0; y < tile.height; ++y) {
                    const auto vertical = packedPathAxis(y - baseline, bounds.top, bounds.bottom);
                    auto *row = pixels.data() + std::size_t(y) * tile.width;
                    for (int x = 0; x < tile.width; ++x) {
                        const auto horizontal = packedPathAxis(x - anchor, bounds.left, bounds.right);
                        row[x] = row[x] * (horizontal * vertical / 255) / 255;
                    }
                }
                return pixels;
            }
        }
        std::vector<std::uint8_t> leadingRow;
        int leadingY = 0;
        if (options.paintRectangularClip != PaintRectangularClip::AreaMask && rootClip && !declaredRoot &&
            !rectangleClip && referencedClip == ReferenceClip::None && activeClips.size() == 1 &&
            activeClips.front().boundary != RectangularBoundary::None) {
            const auto bounds = activeClips.front().bounds;
            const bool closingRun = activeClips.front().boundary == RectangularBoundary::ClosingRun;
            const bool narrowX = closingRun && std::floor(bounds.left) == std::floor(bounds.right);
            const bool narrowY = closingRun && std::floor(bounds.top) == std::floor(bounds.bottom);
            const bool horizontalRuns = activeClips.front().boundary == RectangularBoundary::OppositeHorizontalRuns;
            if (gradient && *gradient != GradientShape::Radial &&
                options.paintViewportCoverage == PaintViewportCoverage::Quantized &&
                options.paintRectangularClip == PaintRectangularClip::PackedOppositeRuns &&
                (horizontalRuns || activeClips.front().boundary == RectangularBoundary::OppositeRuns || closingRun)) {
                // Use the snapped path bounds when the source preserves a packed closing edge.
                const auto gridBounds = (horizontalRuns || closingRun) ? shadeClip.value_or(bounds) : bounds;
                const int deviceX = tile.left + anchor, deviceY = tile.top + baseline;
                for (int y = 0; y < tile.height; ++y) {
                    // A subpixel interval packs the path and viewport edges in the same device frame.
                    const auto vertical = narrowY
                        ? packedClippedPathAxis(y + tile.top, bounds.top + deviceY, bounds.bottom + deviceY,
                                                rootClip->top + deviceY, rootClip->bottom + deviceY)
                        : packedPathAxis(y - baseline, gridBounds.top, gridBounds.bottom) *
                            clipAxisPixel(y - baseline, rootClip->top, rootClip->bottom, true) / 255;
                    auto *row = pixels.data() + std::size_t(y) * tile.width;
                    for (int x = 0; x < tile.width; ++x) {
                        const auto horizontal = narrowX
                            ? packedClippedPathAxis(x + tile.left, bounds.left + deviceX, bounds.right + deviceX,
                                                    rootClip->left + deviceX, rootClip->right + deviceX)
                            : packedPathAxis(x - anchor, gridBounds.left, gridBounds.right) *
                                clipAxisPixel(x - anchor, rootClip->left, rootClip->right, true) / 255;
                        row[x] = row[x] * (horizontal * vertical / 255) / 255;
                    }
                }
                return pixels;
            }
            // A subdivided vertical edge keeps its area mask through the gradient clip.
            const bool retainPathMask = gradient && *gradient != GradientShape::Radial &&
                options.paintRectangularClip == PaintRectangularClip::PackedOppositeRuns &&
                options.paintViewportCoverage == PaintViewportCoverage::Quantized &&
                activeClips.front().boundary == RectangularBoundary::VerticalSubdivision;
            const double y = baseline + std::floor(activeClips.front().bounds.top);
            if (!retainPathMask && 0 <= y && y < tile.height) {
                leadingY = int(y);
                const auto start = pixels.begin() + std::size_t(leadingY) * tile.width;
                leadingRow.assign(start, start + tile.width);
            }
        }
        const bool touching = rootClip && !rectangleClip && referencedClip != ReferenceClip::None &&
            activeClips.size() > 1 && pathClip.empty();
        const bool roundNested = options.paintClipOrder == PaintClipOrder::NestedMasksNearest;
        const bool inferredClip = roundNested && rootClip && !declaredRoot && activeClips.size() == 2;
        const bool directPathMasks = inferredClip && !rectangleClip && referencedClip == ReferenceClip::None;
        const bool combineMasks = directPathMasks || (gradient == GradientShape::Radial && (inferredClip ||
            (touching && (roundNested || options.paintClipOrder == PaintClipOrder::TouchingMasksNearest))));
        const bool viewportFirst = touching && !combineMasks && options.paintClipOrder != PaintClipOrder::PathMasksFirst;
        Mask combined;
        if (combineMasks) combined.assign(pixels.size(), 255);
        // A referenced viewport can restrict the shared AA pixel before touching path masks combine.
        if (viewportFirst) clipPackedBounds(pixels, *rootClip, clipProductBias);
        auto &unclipped = combineMasks ? combined : pixels;
        const unsigned pathBias = combineMasks ? 127 : clipProductBias;
        // Retain enclosing clips while children paint into their layer group.
        for (auto i = activeClips.rbegin(); i != activeClips.rend(); ++i) {
            const auto &mask = preparedSolidPath ? *preparedSolidPath : *i->mask;
            const auto activeTile = preparedSolidPath ? tile : i->tile;
            const int left = tile.left - activeTile.left;
            const int top = tile.top - activeTile.top;
            for (int y = 0; y < tile.height; ++y) {
                const auto *clip = mask.data() + std::size_t(y + top) * activeTile.width + left;
                auto *row = unclipped.data() + std::size_t(y) * tile.width;
                for (int x = 0; x < tile.width; ++x) row[x] = (row[x] * clip[x] + pathBias) / 255;
            }
        }
        // Keep the rounded path mask separate from the subsequent radial paint and viewport.
        if (combineMasks) {
            for (std::size_t i = 0; i < pixels.size(); ++i)
                pixels[i] = multiplyClip(pixels[i], combined[i]);
        }
        // The rasterized viewports combine with the path mask before packed rectangular clips.
        if (!viewportMasks.empty()) clipTransformedViewports(pixels);
        if (rectangleClip) {
            // A shallow reference can inherit an already prepared rectangular clip.
            const bool roundedViewport = options.paintClipRounding != PaintClipRounding::TruncateAll &&
                referencedClip == ReferenceClip::InferredUnderRectangle && activeClips.size() <= 1;
            const bool separateEdges = gradient.has_value() &&
                options.paintRectangularClip != PaintRectangularClip::AreaMask;
            // Quantize the intersection once so repeated rectangles keep the same edge.
            if (separateEdges && gradient != GradientShape::Radial && compositeRasterBounds && !rootClip &&
                activeClips.empty() && viewportMasks.empty() && referencedClip == ReferenceClip::None &&
                options.paintGroupViewport == PaintGroupViewport::DeviceEdges &&
                options.paintViewportCoverage == PaintViewportCoverage::Quantized) {
                // A rectangle inside an isolated group also packs in device coordinates.
                const Bounds relative{gradientClip.left - deviceOrigin.x, deviceOrigin.y - gradientClip.bottom,
                                      gradientClip.right - deviceOrigin.x, deviceOrigin.y - gradientClip.top};
                clipViewport(pixels, relative, ViewportPacking::DirectedDeviceEndpoints, clipProductBias);
            } else {
                clipPackedBounds(pixels, *rectangleClip, roundedViewport ? 127u : clipProductBias, separateEdges);
            }
        } else if (rootClip && referencedClip == ReferenceClip::None &&
                   options.paintViewportCoverage == PaintViewportCoverage::Quantized) {
            clipViewport(pixels, *rootClip, quantizeViewportEnd ? ViewportPacking::DeviceEndpoints : ViewportPacking::Exclusions);
        } else if (rootClip && !viewportFirst && referencedClip != ReferenceClip::None) {
            const bool referenceProduct = (referencedClip == ReferenceClip::Declared || gradient.has_value()) &&
                options.paintReferenceViewportRounding == PaintReferenceViewportRounding::ClipProduct;
            const auto viewportBias = referenceProduct || activeClips.size() > 1 ||
                options.paintClipRounding == PaintClipRounding::TruncateAll ? clipProductBias : 127u;
            clipPackedBounds(pixels, *rootClip, viewportBias);
        } else if (rootClip && !viewportFirst) {
            for (int y = 0; y < tile.height; ++y) {
                const auto height = pixelSpan(y - baseline, rootClip->top, rootClip->bottom);
                auto *row = pixels.data() + std::size_t(y) * tile.width;
                for (int x = 0; x < tile.width; ++x) {
                    const auto width = pixelSpan(x - anchor, rootClip->left, rootClip->right);
                    row[x] = std::uint8_t(std::lround(row[x] * width * height));
                }
            }
        }
        if (!leadingRow.empty()) {
            const auto bounds = activeClips.front().bounds;
            const int y = leadingY - baseline;
            const auto vertical = packedPathAxis(y, bounds.top, bounds.bottom) *
                clipAxisPixel(y, rootClip->top, rootClip->bottom) / 255;
            auto *row = pixels.data() + std::size_t(leadingY) * tile.width;
            for (int x = 0; x < tile.width; ++x) {
                const auto horizontal = packedPathAxis(x - anchor, bounds.left, bounds.right) *
                    clipAxisPixel(x - anchor, rootClip->left, rootClip->right) / 255;
                // Keep the two clips in separate axes at the leading corner.
                if (horizontal < 255 && (vertical || horizontal))
                    row[x] = multiplyClip(leadingRow[x], horizontal * vertical / 255);
            }
        }
        return pixels;
    }

    bool budget(bool usesTile = true) {
        const auto pixels = usesTile ? std::size_t(tile.width) * tile.height : 1;
        if (pixels > pixelsRemaining) return false;
        pixelsRemaining -= pixels;
        return true;
    }

    unsigned paletteAlpha(FT_UInt index) const {
        return index == 0xffff ? 255 : index < palette.size() ? palette[index].alpha : 0;
    }

    double alpha(FT_ColorIndex color) const {
        const auto opacity = usePaletteAlpha ? paletteAlpha(color.palette_index)
            : (color.palette_index == 0xffff || color.palette_index < palette.size() ? 255u : 0u);
        return std::clamp(color.alpha / 16384., 0., 1.) * opacity;
    }

    bool loadOutline(FT_UInt id) const {
        return !FT_Load_Glyph(face, id, FT_LOAD_NO_HINTING | FT_LOAD_NO_BITMAP | FT_LOAD_NO_SVG) &&
            face->glyph->format == FT_GLYPH_FORMAT_OUTLINE;
    }

    Point relativeDevicePoint(Point p) const {
        return {p.x * (64 * placement.scale) + placement.phaseX,
                -(p.y * (64 * placement.scale) + placement.phaseY)};
    }

    std::optional<Bounds> declaredPaintBounds(FT_UInt id, Affine transform,
                                              std::array<FT_Vector, 4> *corners = nullptr) const {
        FT_ClipBox clip{};
        if (!useDeclaredClipBounds || !FT_Get_Color_Glyph_ClipBox(face, id, &clip)) return std::nullopt;
        auto bounds = emptyBounds;
        const std::array points{clip.bottom_left, clip.top_left, clip.top_right, clip.bottom_right};
        if (corners) *corners = points;
        for (const auto corner : points) {
            const auto [x, y] = relativeDevicePoint(transform.map({corner.x / 64., corner.y / 64.}));
            bounds = bounds.unite({x, y, x, y});
        }
        return bounds;
    }

    struct RasterizedViewport {
        Mask pixels;
        Clipper2Lib::Rect64 bounds;
    };

    std::optional<RasterizedViewport> rasterizedViewport(const std::array<FT_Vector, 4> &corners, Affine transform) {
        const auto rasterRect = [](const Bounds &clip) {
            const auto edge = [](double coordinate) { return std::int64_t(coordinate) * polygonUnit; };
            return Clipper2Lib::Rect64{edge(std::floor(clip.left)), edge(-std::ceil(clip.bottom)),
                                      edge(std::ceil(clip.right)), edge(-std::floor(clip.top))};
        };
        const auto *parent = viewportMasks.empty() ? nullptr : &viewportMasks.back().rasterBounds;
        // When the enclosing rectangle cuts the parent mask, it establishes a separate clip.
        const bool clipToParent = parent && (!rootClip || rasterRect(*rootClip).Contains(*parent));
        Outline viewport;
        viewport.nearestVertices = true;
        viewport.unroundedVertices = clipToParent;
        const auto map = [&](FT_Vector corner) {
            return paintedOutlinePoint(transform.map({corner.x / 64., corner.y / 64.}), placement, deviceOrigin);
        };
        viewport.move(map(corners.front()));
        for (std::size_t i = 1; i < corners.size(); ++i)
            viewport.line(map(corners[i]));
        viewport.close();
        auto mask = blank();
        // A nested ClipBox reaches the area sweep clipped to the parent mask's integer raster bounds.
        if (clipToParent)
            viewport = clipOutlineToRect(viewport, *parent);
        if (viewport.contours.empty())
            return RasterizedViewport{std::move(mask), {}};
        const auto bounds = Clipper2Lib::GetBounds(viewport.contours);
        const auto lower = [](std::int64_t value) { return (value >> polygonFraction) * polygonUnit; };
        const auto upper = [&](std::int64_t value) { return lower(value + polygonUnit - 1); };
        const Clipper2Lib::Rect64 rasterBounds{lower(bounds.left), lower(bounds.top), upper(bounds.right), upper(bounds.bottom)};
        std::vector<double> areas(mask.size());
        if (filledPathCoverage(viewport, tile.width, tile.height, anchor, baseline,
                               areas, coverageWorkRemaining, true, true)) {
            for (std::size_t i = 0; i < mask.size(); ++i)
                mask[i] = std::uint8_t(std::clamp(areas[i] * 256., 0., 255.));
        } else if (!draw(viewport, mask.data(), tile.width, tile.height, anchor, baseline, false)) {
            return std::nullopt;
        }
        return RasterizedViewport{std::move(mask), rasterBounds};
    }

    Bounds outlineBounds(Affine transform, bool groupDeviceEdges = false) const {
        auto bounds = emptyBounds;
        const auto &outline = face->glyph->outline;
        const auto origin = groupDeviceEdges ? clipOrigin() : Point{};
        for (int i = 0; i < outline.n_points; ++i) {
            const auto position = outline.points[i];
            const auto p = transform.map({position.x / 64., position.y / 64.});
            // Map the logical viewport against the device CTM before packing. The
            // origin's logical-to-device round trip can move a half-step.
            const auto absolute = origin + p * logicalUnit * displayScale;
            const auto point = groupDeviceEdges ? Point{absolute.x - deviceOrigin.x, deviceOrigin.y - absolute.y}
                                                : relativeDevicePoint(p);
            bounds = bounds.unite({point.x, point.y, point.x, point.y});
        }
        return bounds;
    }

    Point clipOrigin() const {
        const auto absolute = deviceOrigin + Point{placement.phaseX, placement.phaseY};
        return Point{absolute.x / displayScale, absolute.y / displayScale} * displayScale;
    }

    Bounds gradientDeviceBounds(std::span<const FT_Vector> points, Affine transform, bool declared = false) const {
        const auto absolute = clipOrigin();
        auto bounds = emptyBounds;
        for (const auto &p : points) {
            const auto position = transform.map({p.x / 64., p.y / 64.});
            // The ClipBox and the outline follow separate transforms into device space.
            const auto device = absolute + (declared ? position * deviceUnit : position * logicalUnit * displayScale);
            bounds = bounds.unite({device.x, device.y, device.x, device.y});
        }
        return bounds;
    }

    std::optional<Bounds> paintBounds(FT_OpaquePaint root, Affine transform, unsigned depth,
                                      PaintBoundsSpace space = PaintBoundsSpace::Relative) {
        if (depth > 32 || !boundsRemaining)
            return std::nullopt;
        --boundsRemaining;
        FT_COLR_Paint node{};
        if (!FT_Get_Paint(face, root, &node))
            return std::nullopt;
        const auto childSpace = space == PaintBoundsSpace::Root ? PaintBoundsSpace::Relative : space;
        const auto child = [&](FT_OpaquePaint paint) { return paintBounds(paint, transform, depth + 1, childSpace); };
        switch (node.format) {
        case FT_COLR_PAINTFORMAT_GLYPH:
            if (!loadOutline(node.u.glyph.glyphID)) return std::nullopt;
            // An empty path leaves the containing graph without complete inferred bounds.
            if (!face->glyph->outline.n_points && options.paintInferredViewport == PaintInferredViewport::CompleteBounds)
                return std::nullopt;
            return outlineBounds(transform, space == PaintBoundsSpace::DeviceGroup);
        case FT_COLR_PAINTFORMAT_COLR_LAYERS: {
            auto bounds = emptyBounds;
            auto layers = node.u.colr_layers.layer_iterator;
            FT_OpaquePaint layer{};
            while (FT_Get_Paint_Layers(face, &layers, &layer)) {
                const auto next = child(layer);
                if (!next) return std::nullopt;
                bounds = bounds.unite(*next);
            }
            return bounds;
        }
        case FT_COLR_PAINTFORMAT_COLR_GLYPH: {
            FT_OpaquePaint glyph{};
            if (const auto declared = declaredPaintBounds(node.u.colr_glyph.glyphID, transform))
                return declared;
            return FT_Get_Color_Glyph_Paint(face, node.u.colr_glyph.glyphID, FT_COLOR_NO_ROOT_TRANSFORM, &glyph)
                ? child(glyph) : std::nullopt;
        }
        case FT_COLR_PAINTFORMAT_COMPOSITE: {
            const auto operandSpace = space == PaintBoundsSpace::Root ? PaintBoundsSpace::DeviceGroup : space;
            const auto source = paintBounds(node.u.composite.source_paint, transform, depth + 1, operandSpace);
            const auto backdrop = paintBounds(node.u.composite.backdrop_paint, transform, depth + 1, operandSpace);
            return source && backdrop ? std::optional(source->unite(*backdrop)) : std::nullopt;
        }
        default: {
            const auto next = transformedPaint(node, transform);
            return next ? paintBounds(next->first, next->second, depth + 1, space) : std::nullopt;
        }
        }
    }

    bool prepareOutline(Outline &output, FT_UInt id, Affine transform, bool unsnapped) {
        const bool nearest = options.paintPathGrid == PaintPathGrid::Device;
        const auto gridOrigin = nearest ? std::optional(deviceOrigin) : std::nullopt;
        const auto configure = [&] {
            output.curveTolerance = 0.2;
            output.nearestVertices = nearest;
            output.unroundedVertices = unsnapped;
            if (id == baseGlyph && nearest)
                output.componentMidpointOriginX = clipOrigin().x;
        };
        configure();
        if (trueType.isComposite(id) &&
            trueType.prepare(output, id, placement, transform, {}, CompositePointRounding::HalfUp, gridOrigin))
            return true;
        output = {};
        configure();
        return decompose(output, face->glyph->outline, placement, transform, gridOrigin);
    }

    static void snapCoverageVertices(Clipper2Lib::Path64 &contour) {
        constexpr auto step = polygonUnit / grid;
        for (auto &vertex : contour) {
            vertex.x = (vertex.x + step / 2) & ~(step - 1);
            vertex.y = (vertex.y + step / 2) & ~(step - 1);
        }
    }

    std::optional<Mask> outline(FT_UInt id, Affine transform, Outline &shape, Bounds &bounds, Bounds &rasterBounds, Bounds &gradientBounds,
                                bool &rectangle, RectangularBoundary &boundary, PathEvents pathEvents) {
        if (!loadOutline(id))
            return std::nullopt;
        bounds = outlineBounds(transform);
        const auto &loadedOutline = face->glyph->outline;
        gradientBounds = gradientDeviceBounds({loadedOutline.points, std::size_t(loadedOutline.n_points)}, transform);
        auto pixels = blank();
        if (!prepareOutline(shape, id, transform, false)) return std::nullopt;
        if (options.paintGradientSampling == PaintGradientSampling::SampledPad) {
            for (const auto &contour : shape.contours) {
                for (const auto point : contour) {
                    const double x = point.x / double(polygonUnit), y = -point.y / double(polygonUnit);
                    rasterBounds = rasterBounds.unite({x, y, x, y});
                }
            }
        }
        bool covered = false;
        if (options.paintPathCoverage != PaintPathCoverage::Scanline && coverageWorkRemaining) {
            std::vector<double> areas(pixels.size());
            Outline clipped;
            const Outline *areaShape = &shape;
            // Quantize new vertices after clipping to an integer raster surface.
            if (pathEvents == PathEvents::HoleOpenings &&
                options.paintViewportCoverage == PaintViewportCoverage::Quantized && options.paintPathGrid == PaintPathGrid::Device &&
                options.paintPathCoverage == PaintPathCoverage::FixedTrapezoids) {
                constexpr auto limit = std::int64_t{1} << 61;
                Clipper2Lib::Rect64 band{-limit, -limit, limit, limit};
                const auto fixed = [](double edge) { return std::int64_t(std::clamp(edge, -16384., 16384.)) * polygonUnit; };
                const auto pixelLine = [](double edge) { return std::round(edge * 256.) / 256.; };
                bool clips = false;
                bool preserveColumnVertices = false;
                const bool inferredRoot = !declaredRoot && referencedClip == ReferenceClip::None;
                const bool packedReference = viewportMasks.empty() &&
                    (referencedClip == ReferenceClip::Declared || referencedClip == ReferenceClip::Inferred);
                const bool inferredChild = inferredRoot && activeClips.size() == 1;
                if (rootClip && !rectangleClip && (inferredChild || (activeClips.empty() && (inferredRoot || packedReference)))) {
                    const auto high = std::ceil(pixelLine(rootClip->right));
                    const auto low = std::floor(pixelLine(rootClip->left));
                    const auto top = std::floor(pixelLine(rootClip->top));
                    const auto bottom = std::ceil(pixelLine(rootClip->bottom));
                    const bool clipRight = inferredRoot || high < std::ceil(rootClip->right);
                    const bool clipLeft = inferredRoot || low > std::floor(rootClip->left);
                    const bool outsideColumns = (clipRight && rasterBounds.right > high) || (clipLeft && rasterBounds.left < low);
                    const bool outsideRows = rasterBounds.top < top || rasterBounds.bottom > bottom;
                    // Dropping a fractional column keeps the interior edge events of an inferred mask.
                    preserveColumnVertices = inferredRoot && activeClips.empty() && outsideColumns &&
                        (high < std::ceil(rootClip->right) || low > std::floor(rootClip->left));
                    if (outsideColumns || (inferredChild && outsideRows)) {
                        band.left = clipLeft ? fixed(low) : -limit;
                        band.right = clipRight ? fixed(high) : limit;
                        // The inner mask uses the whole inferred integer viewport while the parent keeps its coverage.
                        if (inferredChild) {
                            band.top = fixed(-bottom);
                            band.bottom = fixed(-top);
                        }
                        clips = true;
                    }
                    if (packedReference) {
                        const bool clipTop = top > std::floor(rootClip->top);
                        const bool clipBottom = bottom < std::ceil(rootClip->bottom);
                        if ((clipTop && rasterBounds.top < top) || (clipBottom && rasterBounds.bottom > bottom)) {
                            band.top = clipBottom ? fixed(-bottom) : -limit;
                            band.bottom = clipTop ? fixed(-top) : limit;
                            clips = true;
                        }
                    }
                }
                if (compositeRasterBounds) {
                    const auto top = std::floor(pixelLine(compositeRasterBounds->top));
                    const auto bottom = std::ceil(pixelLine(compositeRasterBounds->bottom));
                    if (rasterBounds.top < top || rasterBounds.bottom > bottom) {
                        band.top = std::max(band.top, fixed(-bottom));
                        band.bottom = std::min(band.bottom, fixed(-top));
                        clips = true;
                    }
                }
                if (clips) {
                    Outline unrounded;
                    if (!prepareOutline(unrounded, id, transform, true)) return std::nullopt;
                    clipped.contours = preserveColumnVertices && band.top == -limit && band.bottom == limit
                        ? clipPathColumns(std::move(unrounded.contours), band)
                        : Clipper2Lib::RectClip(band, unrounded.contours);
                    for (auto &contour : clipped.contours) snapCoverageVertices(contour);
                    areaShape = &clipped;
                }
            }
            if (options.paintPathCoverage == PaintPathCoverage::FixedTrapezoids)
                covered = filledPathCoverage(*areaShape, tile.width, tile.height, anchor, baseline, areas, coverageWorkRemaining,
                                             options.paintPathEdges != PaintPathEdges::PolygonUnion,
                                             options.paintPathEdges == PaintPathEdges::BoundaryCorrections, pathEvents);
            else
                covered = vectorCoverage(shape, tile.width, tile.height, anchor, baseline, areas,
                                         coverageWorkRemaining, VectorEdgeCoverage::FixedSlope);
            if (covered) {
                for (std::size_t i = 0; i < pixels.size(); ++i)
                    pixels[i] = unsigned(std::clamp(std::abs(areas[i]) * 256., 0., 255.));
            }
        }
        if (!covered && !draw(shape, pixels.data(), tile.width, tile.height, anchor, baseline, false)) {
            return std::nullopt;
        }
        rectangle = isRectangle(shape, face->glyph->outline);
        if (options.paintRectangularClip != PaintRectangularClip::AreaMask)
            boundary = rectangularBoundary(shape, face->glyph->outline, transform);
        return pixels;
    }

    bool paintInsideGlyph(const FT_PaintGlyph &glyph, Affine transform, unsigned depth, Target destination) {
        Bounds bounds;
        auto rasterBounds = emptyBounds;
        auto gradientBounds = emptyBounds;
        bool rectangle = false;
        RectangularBoundary boundary{};
        FT_COLR_Paint content{};
        auto pathEvents = PathEvents::Openings;
        if (FT_Get_Paint(face, glyph.paint, &content)) {
            if (content.format == FT_COLR_PAINTFORMAT_SOLID &&
                options.paintSolidPathEvents == PaintSolidPathEvents::SourceOrdered)
                pathEvents = PathEvents::OrderedPaint;
            if (content.format == FT_COLR_PAINTFORMAT_LINEAR_GRADIENT ||
                content.format == FT_COLR_PAINTFORMAT_RADIAL_GRADIENT ||
                content.format == FT_COLR_PAINTFORMAT_SWEEP_GRADIENT)
                pathEvents = PathEvents::HoleOpenings;
        }
        Outline shape;
        auto mask = outline(glyph.glyphID, transform, shape, bounds, rasterBounds, gradientBounds, rectangle, boundary, pathEvents);
        if (!mask) return false;
        const auto clippedBounds = pathClip.intersect(bounds);
        // Two independent masks can cover the same device pixel even when their paths only touch.
        if (clippedBounds.empty() && options.paintClipSupport == PaintClipSupport::Bounds)
            return true;

        // A child can only contribute inside this mask. Keep nested paints local
        // to the nonzero coverage so repeating a small glyph does not fill a whole tile.
        int left = tile.width, top = tile.height, right = 0, bottom = 0;
        for (int y = 0; y < tile.height; ++y) {
            for (int x = 0; x < tile.width; ++x) {
                if ((*mask)[std::size_t(y) * tile.width + x]) {
                    left = std::min(left, x);
                    right = std::max(right, x + 1);
                    top = std::min(top, y);
                    bottom = std::max(bottom, y + 1);
                }
            }
        }
        if (right <= left || bottom <= top)
            return true;

        const auto parent = tile;
        const Tile clip{tile.left + left, tile.top + top, right - left, bottom - top};
        tile = clip;
        anchor -= left;
        baseline -= top;
        const auto parentClip = pathClip;
        pathClip = clippedBounds;
        const auto parentGradient = gradientClip;
        gradientClip = parentGradient.intersect(gradientBounds);
        const auto parentShade = shadeClip;
        if (!rasterBounds.empty())
            shadeClip = parentShade ? parentShade->intersect(rasterBounds) : rasterBounds;
        const auto parentRectangle = rectangleClip;
        if (rectangle)
            rectangleClip = bounds.intersect(rectangleClip.value_or(rootClip.value_or(bounds)));
        else
            activeClips.push_back({&*mask, &shape, parent, clippedBounds, false, boundary, glyph.glyphID, transform});
        const bool painted = paint(glyph.paint, transform, depth + 1, destination);
        if (!rectangle) activeClips.pop_back();
        rectangleClip = parentRectangle;
        shadeClip = parentShade;
        pathClip = parentClip;
        gradientClip = parentGradient;
        baseline += top;
        anchor += left;
        tile = parent;
        return painted;
    }

    Mask clipOpaqueSolid(Mask pixels, double opacity) {
        if (opacity != 255 || !rectangleClip || pathClip != *rectangleClip || !rootClip || declaredRoot ||
            referencedClip != ReferenceClip::None || activeClips.size() != 1 ||
            options.paintPackedBounds != PaintPackedBounds::IndependentEdges ||
            options.paintPathCoverage != PaintPathCoverage::FixedTrapezoids ||
            options.paintPathEdges != PaintPathEdges::BoundaryCorrections || !coverageWorkRemaining)
            return clipPrimitive(std::move(pixels));

        // The rectangle restricts the geometry on whole device pixels before its fractional coverage is applied.
        using namespace Clipper2Lib;
        const auto edge = [](double value, double limit) {
            return std::int64_t(std::clamp(value, -limit, limit)) * polygonUnit;
        };
        const auto &bounds = *rectangleClip;
        const Rect64 view{edge(std::floor(bounds.left), 16384), edge(-std::ceil(bounds.bottom), 1024),
                          edge(std::ceil(bounds.right), 16384), edge(-std::floor(bounds.top), 1024)};
        if (view.IsEmpty()) return clipPrimitive(std::move(pixels));
        const auto &clip = activeClips.front();
        const auto &path = *clip.shape;
        const auto contained = [&](const auto &contour) {
            return std::ranges::all_of(contour, [&](const auto &point) {
                return view.left <= point.x && point.x <= view.right && view.top <= point.y && point.y <= view.bottom;
            });
        };
        if (std::ranges::all_of(path.contours, contained)) return clipPrimitive(std::move(pixels));

        Outline clipped;
        Outline unrounded;
        // Intersect the source coordinates before placing the new clipped vertices on the coverage grid.
        const bool prepared = options.paintPathGrid == PaintPathGrid::Device && loadOutline(clip.glyphId) &&
            prepareOutline(unrounded, clip.glyphId, clip.transform, true);
        clipped.contours = RectClip(view, prepared ? unrounded.contours : path.contours);
        if (prepared)
            for (auto &contour : clipped.contours) snapCoverageVertices(contour);
        if (clipped.contours.size() == 1) {
            Outline simplified;
            auto contour = clipped.contours.front();
            // Polygon clipping can leave vertices between points on the paint coverage grid.
            if (!prepared) snapCoverageVertices(contour);
            simplified.contours.push_back(TrimCollinear(contour));
            const auto rectangle = rectangularPath(simplified);
            // Keep the area mask for a multi-contour path when clipping supplied both horizontal boundaries.
            if (rectangle && rectangle->bottom == std::floor(rectangle->bottom) &&
                (rectangle->top != std::floor(rectangle->top) || path.contours.size() == 1)) {
                // Pack the path, clip and fill on each axis before combining horizontal and vertical coverage.
                const auto axis = [&](int pixel, double pathLow, double pathHigh, double low, double high) {
                    const auto pathInk = packedPathAxis(pixel, pathLow, pathHigh);
                    const auto regionInk = clipAxisPixel(pixel, low, high);
                    return multiplyClip(multiplyClip(pathInk, regionInk), regionInk);
                };
                for (int y = 0; y < tile.height; ++y) {
                    const auto height = axis(y - baseline, rectangle->top, rectangle->bottom, bounds.top, bounds.bottom);
                    for (int x = 0; x < tile.width; ++x) {
                        const auto width = axis(x - anchor, rectangle->left, rectangle->right, bounds.left, bounds.right);
                        pixels[std::size_t(y) * tile.width + x] = multiplyClip(width, height);
                    }
                }
                return pixels;
            }
        }
        std::vector<double> areas(pixels.size());
        const auto pathEvents = options.paintSolidPathEvents == PaintSolidPathEvents::SourceOrdered ?
            PathEvents::OrderedPaint : PathEvents::Openings;
        if (!filledPathCoverage(clipped, tile.width, tile.height, anchor, baseline, areas, coverageWorkRemaining,
                                true, true, pathEvents))
            return clipPrimitive(std::move(pixels));
        Mask coverage(pixels.size());
        for (std::size_t i = 0; i < pixels.size(); ++i)
            coverage[i] = std::uint8_t(std::clamp(std::abs(areas[i]) * 256., 0., 255.));
        return clipPrimitive(std::move(pixels), std::nullopt, &coverage);
    }

    Mask clipGradient(Mask pixels, GradientShape shape) const {
        auto result = clipPrimitive(std::move(pixels), shape);
        if (!rootClip || activeClips.size() < 2) return result;
        const auto parent = std::find_if(activeClips.rbegin() + 1, activeClips.rend(),
            [](const ActiveClip &clip) { return clip.rasterizedBySolid; });
        if (parent == activeClips.rend()) return result;

        // A solid can materialize the enclosing path clip while painting its bounds.
        // A subsequent gradient under another path then also receives those bounds.
        const auto bounds = parent->bounds;
        const bool quantized = options.paintViewportCoverage == PaintViewportCoverage::Quantized;
        for (int y = 0; y < tile.height; ++y) {
            const auto height = pixelSpan(y - baseline, bounds.top, bounds.bottom);
            const auto vertical = quantized ? clipAxisPixel(y - baseline, bounds.top, bounds.bottom) : 0u;
            auto *row = result.data() + std::size_t(y) * tile.width;
            for (int x = 0; x < tile.width; ++x) {
                if (quantized) {
                    const auto horizontal = clipAxisPixel(x - anchor, bounds.left, bounds.right);
                    row[x] = row[x] * (horizontal * vertical / 255) / 255;
                } else {
                    const auto width = pixelSpan(x - anchor, bounds.left, bounds.right);
                    row[x] = std::uint8_t(row[x] * width * height);
                }
            }
        }
        return result;
    }

    template <typename Projection>
    std::optional<Mask> gradient(FT_ColorLine line, Affine transform, Projection project,
                                 GradientShape shape = GradientShape::Plane, double length = 0., bool radialPairs = false,
                                 std::optional<Affine> axial = std::nullopt,
                                 std::optional<ConcentricFrame> concentric = std::nullopt) {
        std::vector<Point> stops;
        FT_ColorStop stop{};
        while (FT_Get_Colorline_Stops(face, &stop, &line.color_stop_iterator)) {
            if (stops.size() >= 4096) return std::nullopt;
            stops.push_back({fixed(stop.stop_offset), alpha(stop.color)});
        }
        if (stops.empty())
            return std::nullopt;
        auto pixels = blank();
        const auto inverse = transform.inverse();
        if (!inverse) return pixels;
        const bool constant = std::ranges::all_of(stops, [&](Point stop) { return stop.y == stops.front().y; });
        const bool sampleAlpha = !constant || std::floor(stops.front().y) != stops.front().y;
        if (shape == GradientShape::Plane && !sampleAlpha) {
            std::ranges::fill(pixels, std::uint8_t(std::lround(stops.front().y)));
            return clipGradient(std::move(pixels), shape);
        }
        std::ranges::stable_sort(stops, {}, &Point::x);
        const double first = stops.front().x, last = stops.back().x;
        const double span = last - first;
        const bool sampled = options.paintGradientSampling == PaintGradientSampling::SampledPad &&
            sampleAlpha && line.extend == FT_COLR_PAINT_EXTEND_PAD && std::isfinite(length) && length > 0.;
        const auto opacityAt = [&](double t) {
            const auto high = std::ranges::upper_bound(stops, t, {}, &Point::x);
            if (high == stops.begin()) return high->y;
            if (high == stops.end()) return stops.back().y;
            const auto low = high - 1;
            return std::lerp(low->y, high->y, (t - low->x) / (high->x - low->x));
        };
        // Reserve two endpoint entries before aligning the table to 16 samples.
        constexpr int rampBlock = 16;
        const auto rampSize = sampled ? int(std::clamp(std::ceil((length + 2.) / rampBlock), 1., 256.)) * rampBlock : 0;
        const auto intervals = rampSize - 2;
        std::vector<unsigned> ramp(rampSize);
        if (sampled) {
            const auto rampOpacity = [&](float t) {
                const auto high = std::ranges::upper_bound(stops, t, {}, &Point::x);
                if (high == stops.begin()) return float(high->y / 255.);
                if (high == stops.end()) return float(stops.back().y / 255.);
                const auto low = high - 1;
                const float weight = (t - float(low->x)) / float(high->x - low->x);
                return std::fma(float((high->y - low->y) / 255.), weight, float(low->y / 255.));
            };
            // Compute each sample from the rounded reciprocal and its half-sample offset.
            const float step = 1.f / intervals;
            for (int i = 0; i < rampSize; ++i) {
                const auto t = std::clamp(std::fma(float(i), step, -.5f * step), 0.f, 1.f);
                ramp[i] = unsigned(std::fma(rampOpacity(t), 65280.f, .5f));
            }
        }
        const float indexStart = sampled ? -1.f / intervals : 0.f;
        const float indexEnd = 1.f - indexStart;
        const float indexScale = sampled ? float((rampSize - 1. / 256.) / (indexEnd - indexStart)) : 0.f;
        const double inverseScale = 1 / (64 * placement.scale);
        // The ordered alpha thresholds are relative to the clipped gradient bounds.
        const auto bounds = rootClip ? pathClip.intersect(*rootClip) : pathClip;
        auto ditherBounds = sampled && shadeClip ? shadeClip->intersect(bounds) : bounds;
        if (sampled && rootClip && options.paintViewportCoverage == PaintViewportCoverage::Quantized) {
            // The viewport's packed leading edges can move the first sample into the next pixel.
            const auto snapViewportEdge = [](double edge) { return std::round(edge * 256.) / 256.; };
            ditherBounds.top = std::max(ditherBounds.top, snapViewportEdge(rootClip->top));
            ditherBounds.left = std::max(ditherBounds.left, snapViewportEdge(rootClip->left));
        }
        const auto phaseOrigin = [&](double start, int limit) {
            const double low = sampled && std::isfinite(start) ? -16384. : 0.;
            return int(std::clamp(std::floor(start), low, double(limit)));
        };
        const auto& thresholds = options.gradientDither ? *options.gradientDither : spectrumDither;
        const int ditherLeft = phaseOrigin(anchor + ditherBounds.left, tile.width);
        const int ditherTop = phaseOrigin(baseline + ditherBounds.top, tile.height);
        Mask coverage;
        if (sampleAlpha) coverage = clipGradient(Mask(pixels.size(), 255), shape);
        const auto pointAt = [&](double x, double y) {
            return inverse->map({(x - anchor - placement.phaseX) * inverseScale,
                                 (baseline - y - placement.phaseY) * inverseScale});
        };
        const bool stepped = sampled && axial;
        float xStep = 0.f, yStep = 0.f, parameterOrigin = 0.f;
        if (stepped) {
            // The forward gradient basis is rounded with its clip-relative origin
            // before inversion. Each scanline then steps the rounded inverse.
            const double a = float(axial->xx), b = float(axial->yx);
            const double c = float(axial->xy), d = float(axial->yy);
            const double tx = float(axial->dx - (tile.left + ditherLeft));
            const double ty = float(axial->dy - (tile.top + ditherTop));
            const auto determinant = std::fma(a, d, -b * c);
            if (determinant == 0.) return pixels;
            const auto inverse = 1. / determinant;
            const auto stepX = d * inverse, stepY = -c * inverse;
            xStep = float(stepX);
            yStep = float(stepY);
            parameterOrigin = float(std::fma(ty, -stepY, -tx * stepX));
        }
        const bool circular = sampled && concentric;
        float radialStepX = 0.f, radialStepY = 0.f, radialOriginX = 0.f, radialOriginY = 0.f;
        if (circular) {
            const double radiusX = float(concentric->radii.x), radiusY = float(concentric->radii.y);
            radialStepX = float(1. / radiusX);
            radialStepY = float(1. / radiusY);
            radialOriginX = float(-double(float(concentric->center.x - (tile.left + ditherLeft))) / radiusX);
            radialOriginY = float(-double(float(concentric->center.y - (tile.top + ditherTop))) / radiusY);
        }
        for (int y = 0; y < tile.height; ++y) {
            const auto first = std::max(0, ditherLeft);
            auto axialParameter = stepped
                ? startAxialScanline(xStep, yStep, parameterOrigin, y - ditherTop, first - ditherLeft) : 0.f;
            const float radialOffsetX = radialStepX * (float(first - ditherLeft) + .5f);
            const float radialOffsetY = radialStepY * (float(y - ditherTop) + .5f);
            auto radialX = radialOffsetX + radialOriginX;
            const auto radialY = radialOffsetY + radialOriginY;
            for (int x = 0; x < tile.width; ++x) {
                double t = project(pointAt(x + .5, y + .5));
                if (stepped && x >= first) {
                    t = axialParameter;
                    axialParameter += xStep;
                } else if (circular && x >= first) {
                    // Use the rounded inverse basis and keep the row's rounded squared distance.
                    t = std::sqrt(std::fma(radialX, radialX, radialY * radialY));
                    radialX += radialStepX;
                }
                if (!std::isfinite(t)) continue;
                if (span > 0 && line.extend != FT_COLR_PAINT_EXTEND_PAD) {
                    const double period = line.extend == FT_COLR_PAINT_EXTEND_REFLECT ? 2 * span : span;
                    double phase = std::fmod(t - first, period);
                    if (phase < 0) phase += period;
                    t = first + (line.extend == FT_COLR_PAINT_EXTEND_REPEAT ? phase : std::min(phase, period - phase));
                }
                const auto i = std::size_t(y) * tile.width + x;
                if (sampleAlpha) {
                    const int column = x - ditherLeft;
                    // The concentric radial loop advances its dither index once per pair of pixels.
                    int ditherColumn = column;
                    if (sampled && radialPairs) {
                        ditherColumn = (column + 1) / 2;
                    } else if (stepped && xStep == 0.f && column >= 0) {
                        // The vertical ramp reuses adjacent dither entries in each four-pixel write.
                        ditherColumn = column / 4 + (column % 4 + 1) / 2;
                    }
                    const auto rank = thresholds[((y - ditherTop) & 15) * 16 + (ditherColumn & 15)];
                    unsigned rampAlpha;
                    if (sampled) {
                        const float position = float(t);
                        // A padded gradient selects its last sample immediately beyond the endpoint.
                        const int index = position > 1.f ? rampSize - 1 :
                            int(std::clamp((position - indexStart) * indexScale, 0.f, float(rampSize - 1)));
                        rampAlpha = ramp[index];
                    } else {
                        rampAlpha = unsigned(std::lround(opacityAt(t) * 256));
                    }
                    const auto sample = (rampAlpha + rank) >> 8;
                    pixels[i] = (sample * coverage[i] + 254) / 255;
                } else {
                    pixels[i] = std::uint8_t(std::lround(opacityAt(t)));
                }
            }
        }
        if (sampleAlpha) return pixels;
        return clipGradient(std::move(pixels), shape);
    }

    bool paint(FT_OpaquePaint root, Affine transform, unsigned depth, Target target) {
        if (depth > 32) return false;
        FT_COLR_Paint node{};
        if (!FT_Get_Paint(face, root, &node)) return false;
        // Charge tile-sized work to nodes that rasterize or combine masks.
        // Transforms and references only forward the paint to their children.
        const bool usesTile = node.format == FT_COLR_PAINTFORMAT_SOLID ||
            node.format == FT_COLR_PAINTFORMAT_LINEAR_GRADIENT || node.format == FT_COLR_PAINTFORMAT_RADIAL_GRADIENT ||
            node.format == FT_COLR_PAINTFORMAT_SWEEP_GRADIENT || node.format == FT_COLR_PAINTFORMAT_GLYPH ||
            node.format == FT_COLR_PAINTFORMAT_COMPOSITE ||
            (node.format == FT_COLR_PAINTFORMAT_COLR_LAYERS &&
             options.paintLayerCompositing != PaintLayerCompositing::Shared);
        if (!budget(usesTile)) return false;

        const auto output = [&](const Mask &mask) {
            blend(mask, target);
            return true;
        };
        const auto child = [&](FT_OpaquePaint paint, Target destination) {
            return this->paint(paint, transform, depth + 1, destination);
        };
        switch (node.format) {
        case FT_COLR_PAINTFORMAT_COLR_LAYERS: {
            auto layers = node.u.colr_layers.layer_iterator;
            FT_OpaquePaint next{};
            if (options.paintLayerCompositing == PaintLayerCompositing::Shared) {
                while (FT_Get_Paint_Layers(face, &layers, &next)) {
                    if (!child(next, target)) return false;
                }
            } else {
                auto group = blank();
                while (FT_Get_Paint_Layers(face, &layers, &next)) {
                    auto layer = blank();
                    if (!child(next, {tile, layer})) return false;
                    blend(layer, {tile, group});
                }
                blend(group, target);
            }
            return true;
        }
        case FT_COLR_PAINTFORMAT_SOLID: {
            auto result = blank();
            const auto shadeAlpha = alpha(node.u.solid.color);
            const bool applyAfterCoverage = options.paintSolidOpacity == PaintSolidOpacity::AfterCoverage &&
                shadeAlpha > 0 && shadeAlpha < 255;
            const auto opacity = applyAfterCoverage ? 255. : shadeAlpha;
            const auto outputSolid = [&](Mask coverage) {
                if (applyAfterCoverage) {
                    const auto shade = unsigned(std::lround(shadeAlpha));
                    for (auto &pixel : coverage)
                        pixel = (unsigned(pixel) * shade + 254) / 255;
                }
                return output(coverage);
            };
            if (rootClip && !activeClips.empty()) {
                auto &clip = activeClips.back();
                if (!rectangleClip || rectangleClip->intersect(clip.bounds) == clip.bounds)
                    clip.rasterizedBySolid = true;
            }
            if (rectangleClip && activeClips.empty() && viewportMasks.empty() && opacity == 255) {
                if (rootClip && declaredRoot && referencedClip == ReferenceClip::None &&
                    pathClip == *rectangleClip && pathClip == *rootClip &&
                    options.paintSolidCoverage == PaintSolidCoverage::Packed &&
                    options.paintPackedBounds == PaintPackedBounds::IndependentEdges &&
                    options.paintRectangularClip != PaintRectangularClip::AreaMask) {
                    // Intersect two identical packed rectangles on each axis before forming the mask.
                    const auto axis = [](int pixel, double low, double high) {
                        const auto ink = clipAxisPixel(pixel, low, high);
                        return ink * ink / 255;
                    };
                    for (int y = 0; y < tile.height; ++y) {
                        const auto vertical = axis(y - baseline, pathClip.top, pathClip.bottom);
                        for (int x = 0; x < tile.width; ++x) {
                            const auto horizontal = axis(x - anchor, pathClip.left, pathClip.right);
                            result[std::size_t(y) * tile.width + x] = horizontal * vertical / 255;
                        }
                    }
                    return outputSolid(std::move(result));
                }
                std::ranges::fill(result, std::uint8_t(255));
                result = clipPrimitive(std::move(result));
                // An opaque solid fills the same antialiased rectangle that clips it.
                for (auto &coverage : result) coverage = unsigned(coverage) * coverage / 255;
                return outputSolid(std::move(result));
            }
            if (rootClip && pathClip == *rootClip && activeClips.size() == 1 && !rectangleClip &&
                viewportMasks.empty()) {
                std::ranges::fill(result, std::uint8_t(std::lround(opacity)));
                // The bounded solid draw and the enclosing fractional viewport each apply coverage.
                // Both inferred packed clips round the device endpoint before computing its exclusion.
                const bool snapEndpoint = !declaredRoot && opacity == 255 &&
                    options.paintSolidCoverage == PaintSolidCoverage::Packed;
                if (options.paintViewportCoverage == PaintViewportCoverage::Quantized &&
                    (!declaredRoot || options.paintSolidCoverage == PaintSolidCoverage::Packed))
                    clipViewport(result, pathClip, snapEndpoint ? ViewportPacking::DeviceEndpoints : ViewportPacking::Exclusions);
                return outputSolid(clipPrimitive(std::move(result), std::nullopt, nullptr, snapEndpoint));
            }
            if (rootClip && !rectangleClip && referencedClip == ReferenceClip::None &&
                activeClips.size() == 1 && opacity == 255 &&
                options.paintViewportCoverage == PaintViewportCoverage::Quantized &&
                options.paintSolidCoverage == PaintSolidCoverage::Packed) {
                // Apply the viewport to the path mask before packing the solid fill bounds.
                std::ranges::fill(result, std::uint8_t(255));
                result = clipPrimitive(std::move(result));
                clipViewport(result, pathClip, ViewportPacking::DeviceEndpoints);
                return outputSolid(std::move(result));
            }
            if (options.paintSolidCoverage == PaintSolidCoverage::Packed && opacity == 255 && activeClips.size() == 1 &&
                ((rectangleClip && pathClip == *rectangleClip && (referencedClip == ReferenceClip::Inferred ||
                    (rootClip && !declaredRoot && referencedClip == ReferenceClip::None &&
                     options.paintPackedBounds == PaintPackedBounds::IndependentEdges))) ||
                 (!rectangleClip && rootClip && !declaredRoot))) {
                // Make the solid rectangle's coverage byte before applying the path and viewport.
                std::ranges::fill(result, std::uint8_t(255));
                clipPackedBounds(result, pathClip, 0);
                return outputSolid(clipOpaqueSolid(std::move(result), opacity));
            }
            // A solid paint fills the current clip bounds before the path masks apply.
            for (int y = 0; y < tile.height; ++y) {
                const auto height = pixelSpan(y - baseline, pathClip.top, pathClip.bottom);
                for (int x = 0; x < tile.width; ++x) {
                    const auto width = pixelSpan(x - anchor, pathClip.left, pathClip.right);
                    result[std::size_t(y) * tile.width + x] = std::uint8_t(std::lround(opacity * width * height));
                }
            }
            return outputSolid(clipOpaqueSolid(std::move(result), opacity));
        }
        case FT_COLR_PAINTFORMAT_LINEAR_GRADIENT: {
            const auto &g = node.u.linear_gradient;
            const auto origin = fixedPoint(g.p0);
            const auto direction = fixedPoint(g.p1) - origin;
            const auto edge = fixedPoint(g.p2) - origin;
            const auto scale = cross(direction, edge);
            if (scale == 0) return true;
            const auto project = [&](Point point) { return cross(point - origin, edge) / scale; };
            const bool bounded = options.paintLinearExtent == PaintLinearExtent::CoveredTiles &&
                g.colorline.extend == FT_COLR_PAINT_EXTEND_REFLECT && !gradientClip.empty() &&
                std::isfinite(gradientClip.left) && std::isfinite(gradientClip.right) &&
                std::isfinite(gradientClip.top) && std::isfinite(gradientClip.bottom);
            double firstTile = 0., lastTile = 1.;
            if (bounded) {
                // Tile selection uses the clip rectangle in gradient user space.
                // Keep the separate products and translations from the viewport mapping.
                const double display = displayScale;
                const double logical = logicalUnit;
                const auto absolute = clipOrigin();
                const Affine matrix{transform.xx * display, transform.xy * display,
                                    transform.yx * display, transform.yy * display,
                                    absolute.x + (transform.dx * logical) * display,
                                    absolute.y + (transform.dy * logical) * display};
                const auto determinant = std::fma(matrix.xx, matrix.yy, -matrix.xy * matrix.yx);
                if (determinant == 0.) return true;
                const auto inverse = 1. / determinant;
                const Affine user{matrix.yy * inverse, -matrix.xy * inverse,
                                  -matrix.yx * inverse, matrix.xx * inverse,
                                  std::fma(matrix.xy, matrix.dy, -matrix.yy * matrix.dx) * inverse,
                                  std::fma(matrix.yx, matrix.dx, -matrix.xx * matrix.dy) * inverse};
                const Point minimum{gradientClip.left, gradientClip.top};
                const Point maximum{gradientClip.right, gradientClip.bottom};
                const Point extent = maximum - minimum;
                auto clip = emptyBounds;
                for (const auto x : {minimum.x, minimum.x + extent.x}) {
                    for (const auto y : {minimum.y, minimum.y + extent.y}) {
                        const Point corner{std::fma(user.xx, x, y * user.xy) + user.dx,
                                           std::fma(user.yx, x, y * user.yy) + user.dy};
                        clip = clip.unite({corner.x, corner.y, corner.x, corner.y});
                    }
                }
                const auto start = origin * logical;
                const auto end = fixedPoint(g.p1) * logical;
                const auto parallel = fixedPoint(g.p2) * logical - start;
                const auto projection = std::fma((end - start).x, parallel.x, (end - start).y * parallel.y) /
                    std::fma(parallel.x, parallel.x, parallel.y * parallel.y);
                const auto direction = (end - parallel * projection) - start;
                const auto axisLength = std::fma(direction.x, direction.x, direction.y * direction.y);
                if (axisLength == 0.) return true;
                const auto userExtent = Point{clip.right - clip.left, clip.bottom - clip.top};
                for (const auto x : {clip.left, clip.left + userExtent.x}) {
                    for (const auto y : {clip.top, clip.top + userExtent.y}) {
                        const auto value = std::fma(x - start.x, direction.x, (y - start.y) * direction.y) / axisLength;
                        firstTile = std::min(firstTile, std::floor(value));
                        lastTile = std::max(lastTile, std::ceil(value));
                    }
                }
            }
            const auto logicalStart = origin * logicalUnit;
            const auto logicalEnd = fixedPoint(g.p1) * logicalUnit;
            const auto parallel = fixedPoint(g.p2) * logicalUnit - logicalStart;
            const auto projection = std::fma((logicalEnd - logicalStart).x, parallel.x,
                                              (logicalEnd - logicalStart).y * parallel.y) /
                std::fma(parallel.x, parallel.x, parallel.y * parallel.y);
            const auto projected = (logicalEnd - parallel * projection) - logicalStart;
            const auto vector = [&](Point point) {
                return Point{std::fma(transform.xx, point.x, transform.xy * point.y),
                             std::fma(transform.yx, point.x, transform.yy * point.y)} * displayScale;
            };
            const auto along = vector(projected), across = vector({projected.y, -projected.x});
            const Point translation{transform.dx * logicalUnit, transform.dy * logicalUnit};
            const auto start = clipOrigin() + translation * displayScale + vector(logicalStart);
            const auto length = std::hypot(along.x, along.y);
            const Affine axial{along.x, across.x, -along.y, -across.y, start.x, canvasClip.bottom - start.y};
            const auto mask = gradient(g.colorline, transform, [&](Point point) {
                const auto t = project(point);
                if (bounded && (t < firstTile || t > lastTile))
                    return std::numeric_limits<double>::quiet_NaN();
                return t;
            }, bounded ? GradientShape::BoundedLinear : GradientShape::Plane, length, false, axial);
            if (!mask) return false;
            output(*mask);
            // Adjacent reflected draws both include their common terminal endpoint on a pixel center.
            const bool vertical = axial.xx == 0. && axial.yx != 0.;
            if (bounded && (vertical || (axial.yx == 0. && axial.xx != 0.))) {
                const double step = vertical ? axial.yx : axial.xx;
                const double origin = vertical ? axial.dy : axial.dx;
                const auto start = vertical ? tile.top : tile.left;
                const auto count = vertical ? tile.height : tile.width;
                Mask endpoints;
                for (int pixel = 0; pixel < count; ++pixel) {
                    const double center = start + pixel + .5;
                    const double period = std::round((center - origin) / step);
                    if (period <= firstTile || period >= lastTile || std::fmod(period, 2.) == 0. ||
                        origin + period * step != center)
                        continue;
                    if (endpoints.empty()) endpoints = blank();
                    if (vertical) {
                        const auto offset = std::size_t(pixel) * tile.width;
                        std::copy_n(mask->begin() + offset, tile.width, endpoints.begin() + offset);
                    } else {
                        for (int y = 0; y < tile.height; ++y) {
                            const auto offset = std::size_t(y) * tile.width + pixel;
                            endpoints[offset] = (*mask)[offset];
                        }
                    }
                }
                if (!endpoints.empty()) output(endpoints);
            }
            return true;
        }
        case FT_COLR_PAINTFORMAT_RADIAL_GRADIENT: {
            const auto &g = node.u.radial_gradient;
            const auto origin = fixedPoint(g.c0);
            const auto direction = fixedPoint(g.c1) - origin;
            const double radius = fixed(g.r0), growth = fixed(g.r1) - radius;
            const double a = dot(direction, direction) - growth * growth;
            const auto displacement = transform.map(direction) - transform.map({});
            const auto axis = transform.map({1, 0}) - transform.map({});
            const auto length = (std::hypot(displacement.x, displacement.y) + std::abs(growth) * std::hypot(axis.x, axis.y))
                * 64 * placement.scale;
            const bool radialPairs = direction.x == 0. && direction.y == 0. && transform.xy == 0. && transform.yx == 0.;
            std::optional<ConcentricFrame> concentric;
            if (radialPairs && radius == 0. && growth > 0.) {
                const auto center = clipOrigin() + transform.map(origin) * logicalUnit * displayScale;
                const Point radii{std::abs(transform.xx * growth * deviceUnit),
                                  std::abs(transform.yy * growth * deviceUnit)};
                if (float(radii.x) > 0.f && float(radii.y) > 0.f)
                    concentric = ConcentricFrame{{center.x, canvasClip.bottom - center.y}, radii};
            }
            const auto mask = gradient(g.colorline, transform, [&](Point point) {
                const auto d = point - origin;
                const double b = -2 * (dot(d, direction) + radius * growth);
                const double c = dot(d, d) - radius * radius;
                const auto none = std::numeric_limits<double>::quiet_NaN();
                if (std::abs(a) < 1e-12) {
                    const auto t = b != 0 ? -c / b : none;
                    return radius + growth * t >= 0 ? t : none;
                }
                const double determinant = b * b - 4 * a * c;
                if (determinant < 0) return none;
                const double k = std::sqrt(determinant);
                const double t0 = (-b - k) / (2 * a), t1 = (-b + k) / (2 * a);
                const double last = std::max(t0, t1), first = std::min(t0, t1);
                return radius + growth * last >= 0 ? last : radius + growth * first >= 0 ? first : none;
            }, GradientShape::Radial, length, radialPairs, std::nullopt, concentric);
            return mask && output(*mask);
        }
        case FT_COLR_PAINTFORMAT_SWEEP_GRADIENT: {
            const auto &g = node.u.sweep_gradient;
            const auto center = fixedPoint(g.center);
            // FreeType exposes the sweep angles as stored in COLR. Undo the encoding bias.
            const double start = fixed(g.start_angle) + 1, span = fixed(g.end_angle) - fixed(g.start_angle);
            if (span == 0 && g.colorline.extend != FT_COLR_PAINT_EXTEND_PAD) return true;
            const auto mask = gradient(g.colorline, transform, [&](Point point) {
                const auto direction = point - center;
                double angle = std::atan2(direction.y, direction.x) / pi;
                if (angle < 0) angle += 2;
                return span != 0 ? (angle - start) / span : angle < start ? -3. : 3.;
            });
            return mask && output(*mask);
        }
        case FT_COLR_PAINTFORMAT_GLYPH:
            return paintInsideGlyph(node.u.glyph, transform, depth, target);
        case FT_COLR_PAINTFORMAT_COLR_GLYPH: {
            FT_OpaquePaint glyph{};
            const auto id = node.u.colr_glyph.glyphID;
            if (!FT_Get_Color_Glyph_Paint(face, id, FT_COLOR_NO_ROOT_TRANSFORM, &glyph))
                return false;
            std::array<FT_Vector, 4> corners;
            auto bounds = declaredPaintBounds(id, transform, &corners);
            const auto declaredBounds = bounds ? std::optional(gradientDeviceBounds(corners, transform, true)) : std::nullopt;
            std::optional<RasterizedViewport> viewportMask;
            if (bounds && (transform.xy || transform.yx) && (transform.xx || transform.yy)) {
                if (!budget()) return false;
                viewportMask = rasterizedViewport(corners, transform);
                if (!viewportMask) return false;
            }
            auto clip = rectangleClip ? ReferenceClip::InferredUnderRectangle : ReferenceClip::Inferred;
            if (bounds) clip = ReferenceClip::Declared;
            if (!bounds) bounds = paintBounds(glyph, transform, depth + 1);
            if (!bounds) return child(glyph, target);

            // A referenced color glyph clips its own paint graph in the current transform.
            const auto previousRoot = rootClip, previousRectangle = rectangleClip;
            const auto previousGradient = gradientClip;
            if (declaredBounds) gradientClip = gradientClip.intersect(*declaredBounds);
            const auto previouslyReferenced = referencedClip;
            // Non-axis-aligned ClipBoxes have their own coverage, including along their enclosing bounds.
            if (!viewportMask) {
                rootClip = previousRoot ? previousRoot->intersect(*bounds) : bounds;
                if (rectangleClip) rectangleClip = rectangleClip->intersect(*rootClip);
            }
            referencedClip = clip;
            if (viewportMask) viewportMasks.push_back({tile, viewportMask->pixels, viewportMask->bounds});
            const bool painted = child(glyph, target);
            if (viewportMask) viewportMasks.pop_back();
            rootClip = previousRoot;
            rectangleClip = previousRectangle;
            gradientClip = previousGradient;
            referencedClip = previouslyReferenced;
            return painted;
        }
        case FT_COLR_PAINTFORMAT_COMPOSITE: {
            const auto &c = node.u.composite;
            auto source = blank(), backdrop = blank();
            const bool clipGroup = options.paintCompositeClipping == PaintCompositeClipping::Group;
            if (clipGroup) {
                // The enclosing clips belong to the completed group. Its operands paint independently.
                const auto enclosingRasterBounds = compositeRasterBounds;
                if (rootClip && !declaredRoot && !rectangleClip && activeClips.empty() && viewportMasks.empty() &&
                    referencedClip == ReferenceClip::None)
                    compositeRasterBounds = rootClip;
                auto enclosingPaths = std::exchange(activeClips, {});
                auto enclosingViewports = std::exchange(viewportMasks, {});
                const auto enclosingRoot = std::exchange(rootClip, std::nullopt);
                const auto enclosingRectangle = std::exchange(rectangleClip, std::nullopt);
                const auto enclosingBounds = std::exchange(pathClip, Bounds{-infinity, -infinity, infinity, infinity});
                const auto enclosingGradient = std::exchange(gradientClip, canvasClip);
                const auto enclosingReference = std::exchange(referencedClip, ReferenceClip::None);
                const bool success = child(c.backdrop_paint, {tile, backdrop}) && child(c.source_paint, {tile, source});
                activeClips = std::move(enclosingPaths);
                viewportMasks = std::move(enclosingViewports);
                rootClip = enclosingRoot;
                compositeRasterBounds = enclosingRasterBounds;
                rectangleClip = enclosingRectangle;
                pathClip = enclosingBounds;
                gradientClip = enclosingGradient;
                referencedClip = enclosingReference;
                if (!success) return false;
            } else if (!child(c.source_paint, {tile, source}) || !child(c.backdrop_paint, {tile, backdrop})) {
                return false;
            }
            for (std::size_t i = 0; i < backdrop.size(); ++i)
                backdrop[i] = combine(source[i], backdrop[i], c.composite_mode);
            if (!clipGroup) return output(backdrop);
            if (options.paintGroupViewport != PaintGroupViewport::IncludedSpan && rootClip && !rectangleClip &&
                activeClips.empty() && viewportMasks.empty() && options.paintViewportCoverage == PaintViewportCoverage::Quantized) {
                clipViewport(backdrop, *rootClip, options.paintGroupViewport == PaintGroupViewport::DeviceEdges
                    ? ViewportPacking::DirectedDeviceEndpoints : ViewportPacking::Exclusions);
                return output(backdrop);
            }
            const auto enclosingRectangle = rectangleClip;
            if (rootClip && !rectangleClip && options.paintViewportCoverage == PaintViewportCoverage::Quantized)
                rectangleClip = rootClip;
            const bool result = output(clipPrimitive(std::move(backdrop)));
            rectangleClip = enclosingRectangle;
            return result;
        }
        default: {
            const auto next = transformedPaint(node, transform);
            return next && paint(next->first, next->second, depth + 1, target);
        }
        }
    }
};

} // namespace

bool drawColorLayers(FT_Face face, Surface surface, FT_UInt id, const OutlinePlacement &placement,
                     double deviceSize, double logicalSize, double displayScale, int anchor, int baseline,
                     bool usePaletteAlpha, const TrueTypeOutline &trueType, const RasterizationOptions &options) {
    FT_OpaquePaint root{};
    const bool graph = FT_Get_Color_Glyph_Paint(face, id, FT_COLOR_NO_ROOT_TRANSFORM, &root);
    if (!graph) {
        FT_LayerIterator probe{};
        FT_UInt glyph{}, color{};
        if (!FT_Get_Color_Glyph_Layer(face, id, &glyph, &color, &probe))
            return false;
    }

    FT_Palette_Data paletteData{};
    FT_Color *palette = nullptr;
    if (FT_Palette_Data_Get(face, &paletteData) || FT_Palette_Select(face, 0, &palette) || !palette)
        return false;

    FT_ClipBox clip{};
    const auto scale = placement.scale;
    const auto &box = face->bbox;
    double lowX = box.xMin * (64 * scale), highX = box.xMax * (64 * scale);
    double lowY = box.yMin * (64 * scale), highY = box.yMax * (64 * scale);
    const bool useDeclaredClipBounds = options.colorClipBounds == ColorClipBounds::Declared;
    const bool clipPaint = graph && useDeclaredClipBounds && FT_Get_Color_Glyph_ClipBox(face, id, &clip);
    if (clipPaint) {
        lowX = std::min({clip.bottom_left.x, clip.top_left.x, clip.top_right.x, clip.bottom_right.x}) * scale;
        highX = std::max({clip.bottom_left.x, clip.top_left.x, clip.top_right.x, clip.bottom_right.x}) * scale;
        lowY = std::min({clip.bottom_left.y, clip.top_left.y, clip.top_right.y, clip.bottom_right.y}) * scale;
        highY = std::max({clip.bottom_left.y, clip.top_left.y, clip.top_right.y, clip.bottom_right.y}) * scale;
    }
    LayerPainter painter(face, trueType, id, anchor, baseline, surface.width, surface.height, placement, deviceSize,
                         logicalSize, displayScale, {palette, paletteData.num_palette_entries}, usePaletteAlpha, options);
    const Bounds faceBounds{lowX + placement.phaseX, -highY - placement.phaseY,
                            highX + placement.phaseX, -lowY - placement.phaseY};
    const bool clipLayerGroup = clipPaint && options.paintDeclaredViewport == PaintDeclaredViewport::LayerGroup;
    const auto inferred = graph && !clipPaint ? painter.inferredViewport(root) : std::nullopt;
    const auto viewport = clipPaint && !clipLayerGroup ? std::optional(faceBounds) : inferred;
    // Transformed COLR paints can extend outside the unpainted font's bounding box.
    const auto tileBounds = inferred && !inferred->empty() ? faceBounds.unite(*inferred) : faceBounds;
    const auto bound = [](double value, int limit) { return int(std::clamp(value, 0., double(limit))); };
    const int left = bound(std::floor(anchor + tileBounds.left) - 2, surface.width);
    const int right = bound(std::ceil(anchor + tileBounds.right) + 2, surface.width);
    const int top = bound(std::floor(baseline + tileBounds.top) - 2, surface.height);
    const int bottom = bound(std::ceil(baseline + tileBounds.bottom) + 2, surface.height);
    if (right <= left || bottom <= top) return true;
    const Tile tile{left, top, right - left, bottom - top};
    if (std::size_t(tile.width) * tile.height > 1024 * 1024) return false;

    painter.setTile(tile);
    Mask destination(std::size_t(tile.width) * tile.height);
    // Seed the tile from the caller when each paint can reach the enclosing destination.
    const bool shared = !clipLayerGroup && options.paintLayerCompositing == PaintLayerCompositing::Shared;
    if (shared) {
        for (int y = 0; y < tile.height; ++y) {
            const auto source = std::size_t(top + y) * surface.width + left;
            std::copy_n(surface.alpha.data() + source, tile.width, destination.data() + std::size_t(y) * tile.width);
        }
    }
    const auto pixels = graph ? painter.paintV1(root, viewport, clipPaint ? &clip : nullptr, std::move(destination))
        : painter.paintV0(id, options.legacyLayerCoverage, std::move(destination));
    if (!pixels) return false;
    const double clipLeft = anchor + lowX + placement.phaseX;
    const double clipRight = anchor + highX + placement.phaseX;
    const double clipTop = baseline - highY - placement.phaseY;
    const double clipBottom = baseline - lowY - placement.phaseY;
    for (int y = 0; y < tile.height; ++y) {
        const double clipHeight = clipLayerGroup ? pixelSpan(top + y, clipTop, clipBottom) : 1.;
        for (int x = 0; x < tile.width; ++x) {
            const double clipWidth = clipLayerGroup ? pixelSpan(left + x, clipLeft, clipRight) : 1.;
            const auto alpha = (*pixels)[std::size_t(y) * tile.width + x];
            auto &target = surface.alpha[std::size_t(top + y) * surface.width + left + x];
            const auto source = clipLayerGroup && options.paintViewportCoverage == PaintViewportCoverage::Quantized
                ? alpha * (clipAxisPixel(left + x, clipLeft, clipRight) *
                           clipAxisPixel(top + y, clipTop, clipBottom) / 255) / 255
                : unsigned(std::lround(alpha * clipWidth * clipHeight));
            target = shared ? source : paintOver(source, target);
        }
    }
    return true;
}

} // namespace contour_scan::detail
