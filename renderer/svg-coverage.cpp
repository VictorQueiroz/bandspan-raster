#include "spectrum-dither.hpp"
#include "color-coverage.hpp"
#include "filled-path-coverage.hpp"
#include "vector-coverage.hpp"

#include FT_OTSVG_H
#include <array>
#include <bit>
#include <cstdlib>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>

#define NANOSVG_IMPLEMENTATION
#include <nanosvg.h>

namespace contour_scan::detail {
namespace {

using Image = std::unique_ptr<NSVGimage, decltype(&nsvgDelete)>;
using LinearGradients = std::unordered_map<std::string, Affine>;
using SvgPaths = std::unordered_map<const NSVGshape *, std::vector<OutlineCommand>>;

Affine svgTransform(const float *m) {
    return {m[0], m[2], m[1], m[3], m[4], m[5]};
}

std::optional<Affine> authoredLinearGradient(const NSVGgradientData &gradient, const char **attributes) {
    if (gradient.units != NSVG_USER_SPACE) return std::nullopt;
    constexpr std::array<std::string_view, 4> names{"x1", "y1", "x2", "y2"};
    std::array<std::optional<double>, 4> coordinates;
    for (auto a = attributes; *a; a += 2) {
        const auto key = std::ranges::find(names, std::string_view(*a));
        if (key == names.end()) continue;
        char *end = nullptr;
        const double value = std::strtod(a[1], &end);
        if (end == a[1] || *end || !std::isfinite(value)) return std::nullopt;
        coordinates[key - names.begin()] = value;
    }
    if (!std::ranges::all_of(coordinates, [](const auto &value) { return value.has_value(); }))
        return std::nullopt;
    const auto x = *coordinates[0], y = *coordinates[1];
    const auto dx = *coordinates[2] - x, dy = *coordinates[3] - y;
    return svgTransform(gradient.xform) * Affine{dy, dx, -dx, dy, x, y};
}

std::vector<OutlineCommand> authoredPath(const char *d) {
    std::vector<OutlineCommand> commands;
    Point current{}, start{};
    char command = 0;
    std::array<double, 6> operands{};
    int used = 0, needed = 0;
    bool relative = false, requiresPrecision = false;
    for (char item[64]; *d;) {
        if (commands.size() >= 16384) return {};
        d = nsvg__getNextPathItem(d, item);
        if (!*item) break;
        if ((item[0] >= 'A' && item[0] <= 'Z') || (item[0] >= 'a' && item[0] <= 'z')) {
            if (used || item[1]) return {};
            relative = item[0] >= 'a' && item[0] <= 'z';
            command = relative ? char(item[0] - 'a' + 'A') : item[0];
            switch (command) {
                case 'M': case 'L': needed = 2; break;
                case 'H': case 'V': needed = 1; break;
                case 'C': needed = 6; break;
                case 'Q': needed = 4; break;
                case 'Z':
                    if (commands.empty()) return {};
                    commands.push_back({OutlineOp::Close, {}, {}, {}});
                    current = start;
                    needed = 0;
                    break;
                default: return {};
            }
            continue;
        }
        if (!needed) return {};
        char *end = nullptr;
        const auto number = std::strtod(item, &end);
        if (end == item || *end || !std::isfinite(number)) return {};
        operands[used++] = number;
        if (used != needed) continue;
        const auto point = [&](int offset) {
            const Point p{operands[offset], operands[offset + 1]};
            return relative ? current + p : p;
        };
        auto op = OutlineOp::Line;
        Point a{}, b{}, c{};
        switch (command) {
            case 'M': op = OutlineOp::Move; start = current = a = point(0); command = 'L'; break;
            case 'L': current = a = point(0); break;
            case 'H': current.x = relative ? current.x + operands[0] : operands[0]; a = current; break;
            case 'V': current.y = relative ? current.y + operands[0] : operands[0]; a = current; break;
            case 'C': op = OutlineOp::Cubic; a = point(0); b = point(2); current = c = point(4); break;
            case 'Q': op = OutlineOp::Quadratic; a = point(0); current = b = point(2); break;
        }
        if (commands.empty() && op != OutlineOp::Move) return {};
        const auto losesPrecision = [](Point p) { return float(p.x) != p.x || float(p.y) != p.y; };
        requiresPrecision |= losesPrecision(a) || losesPrecision(b) || losesPrecision(c);
        commands.push_back({op, {a.x, a.y}, {b.x, b.y}, {c.x, c.y}});
        used = 0;
    }
    if (used || !requiresPrecision) return {};
    return commands;
}

struct Parser {
    NSVGparser *state;
    LinearGradients &linearGradients;
    SvgPaths &paths;
    bool supported = true;
};

Image parseSvg(std::string &source, unsigned unitsPerEm, LinearGradients &linearGradients, SvgPaths &paths) {
    Image image(nullptr, nsvgDelete);
    if (source.contains("<!DOCTYPE") || source.contains("<!ENTITY"))
        return image;

    Parser parser{nsvg__createParser(), linearGradients, paths};
    if (!parser.state)
        return image;
    parser.state->dpi = 96;
    // OpenType uses the design grid when the document does not specify a viewport.
    parser.state->image->width = parser.state->image->height = unitsPerEm;
    nsvg__parseXML(source.data(),
        [](void *data, const char *element, const char **attributes) {
            auto &parser = *static_cast<Parser *>(data);
            constexpr std::string_view elements[] = {
                "svg", "g", "defs", "path", "circle", "ellipse", "line", "polygon", "polyline",
                "rect", "linearGradient", "radialGradient", "stop", "title", "desc", "metadata",
            };
            auto tag = std::string_view(element);
            // With no attributes, the XML tokenizer leaves the closing slash in the tag name.
            const bool selfClosing = tag.ends_with('/');
            if (selfClosing) tag.remove_suffix(1);
            const auto supported = std::ranges::find(elements, tag);
            if (supported == std::end(elements)) {
                parser.supported = false;
                return;
            }
            for (auto a = attributes; *a; a += 2) {
                const std::string_view name(*a);
                if (name == "mask" || name == "filter" || name == "clip-path" ||
                    (name == "opacity" && tag == "g") || name == "fx" || name == "fy" || name == "fr")
                    parser.supported = false;
            }
            if (parser.supported) {
                const auto *previousShape = parser.state->shapesTail;
                const auto *previousGradient = parser.state->gradients;
                auto *gradient = tag == "stop" ? parser.state->gradients : nullptr;
                const int previousStops = gradient ? gradient->nstops : 0;
                nsvg__startElement(parser.state, supported->data(), attributes);
                if (tag == "linearGradient" && parser.state->gradients != previousGradient) {
                    const auto &linear = *parser.state->gradients;
                    if (const auto geometry = authoredLinearGradient(linear, attributes))
                        parser.linearGradients.insert_or_assign(linear.id, *geometry);
                }
                if (tag == "path" && parser.state->shapesTail != previousShape) {
                    for (auto a = attributes; *a; a += 2) {
                        if (std::string_view(*a) != "d") continue;
                        auto commands = authoredPath(a[1]);
                        if (!commands.empty())
                            parser.paths.emplace(parser.state->shapesTail, std::move(commands));
                        break;
                    }
                }
                if (gradient && gradient->stops && gradient->nstops == previousStops + 1) {
                    const auto *style = nsvg__getAttr(parser.state);
                    const auto begin = gradient->stops;
                    const auto end = begin + gradient->nstops;
                    const auto after = std::upper_bound(begin, end, style->stopOffset,
                        [](float offset, const auto &stop) { return offset < stop.offset; });
                    if (after == begin || !std::isfinite(style->stopOpacity)) {
                        parser.supported = false;
                    } else {
                        // Gradients render alpha only. Carry the authored opacity in the unused color field.
                        (after - 1)->color = std::bit_cast<unsigned int>(style->stopOpacity);
                    }
                }
                if (selfClosing) nsvg__endElement(parser.state, supported->data());
            }
        },
        [](void *data, const char *element) {
            auto &parser = *static_cast<Parser *>(data);
            if (parser.supported) nsvg__endElement(parser.state, element);
        },
        [](void *data, const char *content) {
            auto &parser = *static_cast<Parser *>(data);
            if (parser.supported) nsvg__content(parser.state, content);
        }, &parser);
    if (parser.supported) {
        nsvg__createGradients(parser.state);
        nsvg__scaleToViewbox(parser.state, "px");
        if (parser.state->viewMinx != 0 || parser.state->viewMiny != 0 ||
            parser.state->viewWidth != parser.state->image->width || parser.state->viewHeight != parser.state->image->height) {
            linearGradients.clear();
            paths.clear();
        }
        image.reset(parser.state->image);
        parser.state->image = nullptr;
        for (auto *shape = image->shapes; shape; shape = shape->next) {
            // The parser prepends subpaths. Edge allocation follows document order.
            auto *part = shape->paths;
            shape->paths = nullptr;
            while (part) {
                auto *next = part->next;
                part->next = shape->paths;
                shape->paths = part;
                part = next;
            }
        }
    }
    nsvg__deleteParser(parser.state);
    return image;
}

struct Rect {
    int left, top, right, bottom;
    int width() const { return right - left; }
    int height() const { return bottom - top; }
    std::size_t area() const { return std::size_t(width()) * height(); }
};

bool visible(const NSVGshape &shape) {
    return (shape.flags & NSVG_FLAGS_VISIBLE) && shape.fill.type != NSVG_PAINT_NONE;
}

bool axisAlignedRectangle(const NSVGpath &path) {
    if (path.next || !path.closed || (path.npts != 13 && path.npts != 16)) return false;
    // An explicit return followed by close can add a zero-length cubic.
    if (path.npts == 16)
        for (int i = 24; i < 32; ++i)
            if (path.pts[i] != path.pts[i % 2])
                return false;
    bool horizontal = path.pts[1] == path.pts[7];
    for (int edge = 0; edge < 4; ++edge, horizontal = !horizontal) {
        const auto *p = path.pts + edge * 6;
        const int axis = horizontal ? 0 : 1;
        const int cross = 1 - axis;
        const auto [start, end] = std::minmax(p[axis], p[axis + 6]);
        if (start == end || p[cross] != p[cross + 2] || p[cross] != p[cross + 4] ||
            p[cross] != p[cross + 6] || p[axis + 2] < start || p[axis + 2] > end ||
            p[axis + 4] < start || p[axis + 4] > end)
            return false;
    }
    return true;
}

std::optional<Rect> shapeBounds(const NSVGshape &shape, double scale, Point origin) {
    std::array<double, 4> bounds;
    for (std::size_t i = 0; i < bounds.size(); ++i) {
        bounds[i] = std::fma(shape.bounds[i], scale, i % 2 ? origin.y : origin.x);
        if (!std::isfinite(bounds[i]) || std::abs(bounds[i]) > 65536.)
            return std::nullopt;
    }
    return Rect{int(std::floor(bounds[0])), int(std::floor(bounds[1])),
        int(std::ceil(bounds[2])), int(std::ceil(bounds[3]))};
}



double gradientSteps(const NSVGpaint &paint, double scale) {
    if (paint.type == NSVG_PAINT_COLOR) return 1;
    const auto *m = paint.gradient->xform;
    const Affine inverse{m[0], m[2], m[1], m[3], m[4], m[5]};
    const auto axis = inverse.inverse();
    if (!axis) return 1;
    // The radial lookup follows the transformed radius along the first axis.
    const double extent = scale * (paint.type == NSVG_PAINT_LINEAR_GRADIENT
        ? std::hypot(axis->xy, axis->yy) : std::hypot(axis->xx, axis->yx));
    return std::clamp(16 * std::ceil((extent + 2) / 16) - 2, 14., 4094.);
}

double paintOpacity(const NSVGpaint &paint, Point point, double steps, std::optional<float> linearPosition) {
    if (paint.type == NSVG_PAINT_COLOR)
        return paint.color >> 24;
    const auto &gradient = *paint.gradient;
    const auto *m = gradient.xform;
    const Point local{m[0] * point.x + m[2] * point.y + m[4], m[1] * point.x + m[3] * point.y + m[5]};
    const bool linear = paint.type == NSVG_PAINT_LINEAR_GRADIENT;
    double t = linear ? local.y : std::hypot(local.x, local.y);
    if (linearPosition) t = *linearPosition;
    if (!std::isfinite(t))
        return 0;
    if (gradient.spread == NSVG_SPREAD_REPEAT)
        t -= std::floor(t);
    else if (gradient.spread == NSVG_SPREAD_REFLECT) {
        t = std::fmod(t, 2.);
        if (t < 0) t += 2;
        t = std::min(t, 2 - t);
    }

    // The row shader still looks up a sample at either exact endpoint.
    if (steps > 1 && (linearPosition ? t >= 0 && t <= 1 : t > 0 && t < 1)) {
        // The lookup reserves an endpoint sample and scales the index just below the full range.
        const auto intervals = float(steps);
        const auto first = -1.f / intervals;
        const auto last = 1.f - first;
        const auto indexScale = linearPosition ? (intervals + 2.f - 1.f / 256.f) / (last - first) :
            intervals - intervals / (256.f * (intervals + 2.f));
        const auto index = std::floor((float(t) - first) * indexScale);
        t = std::max(0., (index - .5) / steps);
    }
    const auto *begin = gradient.stops, *end = begin + gradient.nstops;
    const auto *high = std::upper_bound(begin, end, t,
        [](double value, const auto &stop) { return value < stop.offset; });
    const auto opacity = [](const auto &stop) { return double(std::bit_cast<float>(stop.color)) * 255; };
    if (high == begin) return opacity(*begin);
    const auto *low = high - 1;
    if (high == end) return opacity(*low);
    return std::lerp(opacity(*low), opacity(*high), (t - low->offset) / (high->offset - low->offset));
}

unsigned over(unsigned source, unsigned destination) {
    return source + destination * (255 - source) / 255;
}

unsigned packedAxisCoverage(int pixel, int low, int high) {
    const int start = pixel * grid;
    if (high <= start || low >= start + grid)
        return 0;
    // The trailing byte excludes the endpoint, including at an exact byte boundary.
    constexpr int step = grid / 256;
    const auto excluded = std::clamp((low - start) / step, 0, 255);
    const auto included = std::clamp((high - start - 1) / step, 0, 255);
    return unsigned(std::max(0, included - excluded));
}

} // namespace

bool drawSvgGlyph(FT_Face face, Surface surface, FT_UInt glyph, const OutlinePlacement &placement,
                  int anchor, int baseline, SvgEdgeQuantization edgeQuantization, SvgPathCoverage pathCoverage,
                  SvgShapeOpacity shapeOpacity, const std::optional<GradientDitherTable>& gradientDither) {
    if (!FT_HAS_SVG(face) ||
        FT_Load_Glyph(face, glyph, FT_LOAD_COLOR | FT_LOAD_SVG_ONLY | FT_LOAD_NO_HINTING | FT_LOAD_NO_BITMAP) ||
        face->glyph->format != FT_GLYPH_FORMAT_SVG)
        return false;
    const auto *document = static_cast<const FT_SVG_DocumentRec *>(face->glyph->other);
    if (!document || document->start_glyph_id != glyph || document->end_glyph_id != glyph ||
        !document->svg_document_length || document->svg_document_length > 262144)
        return false;

    std::string source(reinterpret_cast<const char *>(document->svg_document), document->svg_document_length);
    LinearGradients linearGradients;
    SvgPaths paths;
    const auto image = parseSvg(source, face->units_per_EM, linearGradients, paths);
    if (!image || !image->shapes)
        return false;
    const auto& thresholds = gradientDither ? *gradientDither : spectrumDither;
    const double scale = 64 * placement.scale;
    const Point origin{anchor + placement.phaseX, baseline - placement.phaseY};
    Rect tile{surface.width, surface.height, 0, 0};
    std::vector<std::pair<const NSVGshape *, Rect>> shapes;
    for (auto shape = image->shapes; shape; shape = shape->next) {
        if (!visible(*shape)) continue;
        const bool gradient = shape->fill.type == NSVG_PAINT_LINEAR_GRADIENT ||
            shape->fill.type == NSVG_PAINT_RADIAL_GRADIENT;
        if (shapes.size() >= 256 || shape->stroke.type != NSVG_PAINT_NONE ||
            shape->fillRule != NSVG_FILLRULE_NONZERO || !std::isfinite(shape->opacity) ||
            (shape->fill.type != NSVG_PAINT_COLOR && !gradient) ||
            (gradient && (!shape->fill.gradient || shape->fill.gradient->nstops < 1 ||
                shape->fill.gradient->nstops > 4096)))
            return false;
        const auto bounds = shapeBounds(*shape, scale, origin);
        if (!bounds) return false;
        shapes.emplace_back(shape, *bounds);
        tile = {std::min(tile.left, bounds->left), std::min(tile.top, bounds->top),
            std::max(tile.right, bounds->right), std::max(tile.bottom, bounds->bottom)};
    }
    tile.left = std::max(tile.left, 0);
    tile.top = std::max(tile.top, 0);
    tile.right = std::min(tile.right, surface.width);
    tile.bottom = std::min(tile.bottom, surface.height);
    if (tile.width() <= 0 || tile.height() <= 0) return true;
    if (tile.area() > 1024 * 1024 || tile.area() * shapes.size() > 8 * 1024 * 1024) return false;

    std::vector<std::uint8_t> ink(tile.area());
    std::vector<double> areas(tile.area());
    std::size_t work = 8 * 1024 * 1024, pointsRemaining = 16384;
    std::size_t trapezoidWork = 8 * 1024 * 1024;
    for (const auto &[shape, bounds] : shapes) {
        const bool rectangle = shape->paths && axisAlignedRectangle(*shape->paths);
        // Aligned rectangles bypass the general path's device-space vertex rounding.
        const bool deviceVertices = edgeQuantization == SvgEdgeQuantization::Nearest &&
            shape->paths && !rectangle;
        const bool crossesSurface = bounds.left < 0 || bounds.top < 0 ||
            bounds.right > surface.width || bounds.bottom > surface.height;
        const bool clipGeometry = deviceVertices && crossesSurface && pathCoverage == SvgPathCoverage::FixedTrapezoids;
        const auto map = [&](double x, double y) {
            if (!deviceVertices)
                return Point{float(std::fma(x, scale, placement.phaseX)), float(std::fma(-y, scale, placement.phaseY))};
            const auto deviceX = float(std::fma(x, scale, origin.x));
            const auto deviceY = float(std::fma(-y, scale, surface.height - origin.y));
            return Point{double(deviceX) - anchor, double(deviceY) - (surface.height - baseline)};
        };
        Outline path;
        path.curveTolerance = .2;
        path.nearestVertices = edgeQuantization == SvgEdgeQuantization::Nearest;
        // Intersect the placed path before snapping vertices introduced by the clip.
        path.unroundedVertices = clipGeometry;
        const auto steps = gradientSteps(shape->fill, scale);
        const auto precise = deviceVertices ? paths.find(shape) : paths.end();
        for (auto part = shape->paths; part; part = part->next) {
            if (part->npts <= 0 || std::size_t(part->npts) > pointsRemaining)
                return false;
            pointsRemaining -= part->npts;
            const auto *p = part->pts;
            for (int i = 0; i < part->npts * 2; ++i)
                if (!std::isfinite(p[i]) || std::abs(p[i] * scale) > 1024) return false;
            if (precise != paths.end()) continue;
            path.move(map(p[0], p[1]));
            for (int i = 1; i + 2 < part->npts; i += 3) {
                const auto *v = p + i * 2;
                path.cubic(map(v[0], v[1]), map(v[2], v[3]), map(v[4], v[5]));
                if (path.edges.size() > 65536) return false;
            }
        }
        if (precise != paths.end()) {
            const auto transform = svgTransform(shape->xform);
            const auto place = [&](OutlinePoint p) {
                const auto q = transform.map({p.x, p.y});
                return map(q.x, q.y);
            };
            for (const auto &command : precise->second) {
                switch (command.op) {
                    case OutlineOp::Move: path.move(place(command.first)); break;
                    case OutlineOp::Line: path.line(place(command.first)); break;
                    case OutlineOp::Quadratic: path.quad(place(command.first), place(command.second)); break;
                    case OutlineOp::Cubic: path.cubic(place(command.first), place(command.second), place(command.third)); break;
                    case OutlineOp::Close: path.close(); break;
                }
                if (path.edges.size() > 65536) return false;
            }
        }
        path.close();
        if (clipGeometry) {
            const Clipper2Lib::Rect64 visible{-anchor * polygonUnit, (baseline - surface.height) * polygonUnit,
                (surface.width - anchor) * polygonUnit, baseline * polygonUnit};
            path = clipOutlineToRect(path, visible);
        }
        const int localAnchor = anchor - tile.left, localBaseline = baseline - tile.top;
        const bool solid = shape->fill.type == NSVG_PAINT_COLOR;
        const bool opacityAfterCoverage = shapeOpacity == SvgShapeOpacity::AfterCoverage && shape->opacity != 1;
        const auto shapeAlpha = unsigned(std::lround(std::clamp(shape->opacity, 0.f, 1.f) * 255));
        std::optional<Rect> packed;
        if (rectangle && edgeQuantization == SvgEdgeQuantization::Nearest &&
            pathCoverage == SvgPathCoverage::FixedTrapezoids) {
            const auto snap = [solid, scale](double coordinate, double phase, int deviceOrigin) {
                if (solid) {
                    const auto position = float(std::fma(coordinate, scale, deviceOrigin + phase));
                    return int(std::lround(position * grid));
                }
                // A gradient's clip rounds directly to its 8-bit edge grid.
                return deviceOrigin * grid +
                    int(std::lround(std::fma(coordinate, scale, phase) * 256)) * (grid / 256);
            };
            const int bottom = surface.height - baseline;
            packed = Rect{snap(shape->bounds[0], placement.phaseX, anchor),
                          snap(-shape->bounds[3], placement.phaseY, bottom),
                          snap(shape->bounds[2], placement.phaseX, anchor),
                          snap(-shape->bounds[1], placement.phaseY, bottom)};
        }
        const bool covered = packed || (pathCoverage == SvgPathCoverage::FixedTrapezoids &&
            filledPathCoverage(path, tile.width(), tile.height(), localAnchor, localBaseline, areas, trapezoidWork,
                               true, true, PathEvents::OrderedPaint));
        if (!covered && !vectorCoverage(path, tile.width(), tile.height(), localAnchor, localBaseline, areas, work))
            return false;
        int ditherLeft = bounds.left, ditherTop = bounds.top;
        if (!solid && !packed && covered && !path.edges.empty()) {
            // The dither grid starts at the flattened path's raster bounds.
            double left = path.edges.front().from.x, top = path.edges.front().from.y;
            for (const auto &edge : path.edges) {
                left = std::min({left, edge.from.x, edge.to.x});
                top = std::max({top, edge.from.y, edge.to.y});
            }
            ditherLeft = std::max(0, int(std::floor(anchor + left)));
            ditherTop = std::max(0, int(std::floor(baseline - top)));
            if (crossesSurface) {
                // Clipping can remove the vertex that established the original raster origin.
                int visibleLeft = tile.width(), visibleTop = tile.height();
                for (int row = 0; row < tile.height() && visibleLeft > 0; ++row) {
                    const auto first = areas.begin() + std::size_t(row) * tile.width();
                    const auto end = first + visibleLeft;
                    const auto visible = std::find_if(first, end, [](double area) { return area > 0; });
                    if (visible == end) continue;
                    visibleLeft = int(visible - first);
                    visibleTop = std::min(visibleTop, row);
                }
                if (visibleTop != tile.height()) {
                    ditherLeft = tile.left + visibleLeft;
                    ditherTop = tile.top + visibleTop;
                }
            }
        }
        std::optional<Affine> axial;
        if (!packed && covered && shape->fill.type == NSVG_PAINT_LINEAR_GRADIENT &&
            shape->fill.gradient->spread == NSVG_SPREAD_PAD) {
            if (const auto gradient = linearGradients.find(shape->fillGradient); gradient != linearGradients.end()) {
                const Affine device{scale, 0, 0, scale, origin.x - ditherLeft, origin.y - ditherTop};
                auto basis = device * svgTransform(shape->xform) * gradient->second;
                // Stage the device-space basis before computing the inverse used by the shader.
                basis.xx = float(basis.xx);
                basis.xy = float(basis.xy);
                basis.yx = float(basis.yx);
                basis.yy = float(basis.yy);
                basis.dx = float(basis.dx);
                basis.dy = float(basis.dy);
                axial = basis.inverse();
                if (axial && float(axial->yx) == 0)
                    axial.reset();
            }
        }
        const float axialX = axial ? float(axial->yx) : 0, axialY = axial ? float(axial->yy) : 0;
        const float axialStart = axial ? float(axial->dy) : 0;
        const int firstColumn = axial ? std::max(0, ditherLeft - tile.left) : 0;
        for (int y = 0; y < tile.height(); ++y) {
            const int screenY = tile.top + y;
            const auto vertical = packed ? packedAxisCoverage(surface.height - screenY - 1, packed->top, packed->bottom) : 0;
            // The axial shader starts at the raster bounds and advances a float over the row.
            // Re-evaluating from the pixel position can change the final lookup index.
            float position = std::fma(axialX, float(tile.left + firstColumn - ditherLeft) + .5f,
                                      axialY * (float(screenY - ditherTop) + .5f)) + axialStart;
            for (int x = firstColumn; x < tile.width(); ++x, position += axialX) {
                const auto i = std::size_t(y) * tile.width() + x;
                const int screenX = tile.left + x;
                const unsigned coverage = packed ? vertical * packedAxisCoverage(screenX, packed->left, packed->right) / 255 :
                    unsigned(std::clamp(std::abs(areas[i]) * 256, 0., 255.));
                if (!coverage) continue;
                const Point query{(screenX + .5 - origin.x) / scale, (screenY + .5 - origin.y) / scale};
                const auto opacity = std::clamp(paintOpacity(shape->fill, query, steps,
                                                           axial ? std::optional(position) : std::nullopt) *
                    (opacityAfterCoverage ? 1 : shape->opacity), 0., 255.);
                unsigned alpha;
                if (solid) {
                    alpha = unsigned(std::lround(opacity * coverage / 255.));
                } else {
                    const auto rank = thresholds[((screenY - ditherTop) & 15) * 16 + ((screenX - ditherLeft) & 15)];
                    const auto sample = (unsigned(std::lround(opacity * 256)) + rank) >> 8;
                    // Multiply the sampled opacity by the 8-bit coverage, rounding up once.
                    alpha = (sample * coverage + 254) / 255;
                }
                if (opacityAfterCoverage)
                    alpha = (alpha * shapeAlpha + 254) / 255;
                ink[i] = over(alpha, ink[i]);
            }
        }
    }
    for (int y = 0; y < tile.height(); ++y) {
        for (int x = 0; x < tile.width(); ++x) {
            const auto source = ink[std::size_t(y) * tile.width() + x];
            auto &destination = surface.alpha[std::size_t(tile.top + y) * surface.width + tile.left + x];
            destination = over(source, destination);
        }
    }
    return true;
}

} // namespace contour_scan::detail
