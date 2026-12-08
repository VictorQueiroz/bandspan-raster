#include "comparisons.hpp"

#include FT_OUTLINE_H
#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION
#include <stb_truetype.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace contour_scan::detail {
namespace {

constexpr int fieldPixelsPerEm = 48;
constexpr int fieldRange = 4;

bool readVertices(FT_Outline &outline, std::vector<stbtt_vertex> &vertices) {
    struct Builder {
        std::vector<stbtt_vertex> &vertices;
        static int push(void *state, unsigned char type, FT_Vector end, FT_Vector a = {}, FT_Vector b = {}) {
            const auto fits = [](FT_Pos value) {
                return value >= std::numeric_limits<short>::min() && value <= std::numeric_limits<short>::max();
            };
            auto &items = static_cast<Builder *>(state)->vertices;
            if (items.size() >= 2048 || !fits(end.x) || !fits(end.y) || !fits(a.x) ||
                !fits(a.y) || !fits(b.x) || !fits(b.y))
                return 1;
            items.push_back({short(end.x), short(end.y), short(a.x), short(a.y), short(b.x), short(b.y), type, 0});
            return 0;
        }
    } builder{vertices};
    const FT_Outline_Funcs functions{
        [](const FT_Vector *to, void *state) { return Builder::push(state, STBTT_vmove, *to); },
        [](const FT_Vector *to, void *state) { return Builder::push(state, STBTT_vline, *to); },
        [](const FT_Vector *a, const FT_Vector *to, void *state) { return Builder::push(state, STBTT_vcurve, *to, *a); },
        [](const FT_Vector *a, const FT_Vector *b, const FT_Vector *to, void *state) {
            return Builder::push(state, STBTT_vcubic, *to, *a, *b);
        },
        0, 0,
    };
    return !FT_Outline_Decompose(&outline, &functions, &builder);
}

msdfgen::Shape toShape(const std::vector<stbtt_vertex> &vertices) {
    msdfgen::Shape shape;
    msdfgen::Point2 from;
    for (const auto &vertex : vertices) {
        const msdfgen::Point2 to(vertex.x, vertex.y);
        switch (vertex.type) {
        case STBTT_vmove:
            if (shape.contours.empty() || !shape.contours.back().edges.empty())
                shape.addContour();
            break;
        case STBTT_vline:
            if (from != to) shape.contours.back().addEdge(msdfgen::EdgeHolder(from, to));
            break;
        case STBTT_vcurve:
            shape.contours.back().addEdge(msdfgen::EdgeHolder(from, {double(vertex.cx), double(vertex.cy)}, to));
            break;
        case STBTT_vcubic:
            shape.contours.back().addEdge(msdfgen::EdgeHolder(from, {double(vertex.cx), double(vertex.cy)},
                {double(vertex.cx1), double(vertex.cy1)}, to));
            break;
        }
        from = to;
    }
    if (!shape.contours.empty() && shape.contours.back().edges.empty())
        shape.contours.pop_back();
    return shape;
}

void blend(std::uint8_t &target, int opacity) {
    target = opacity + target * (255 - opacity) / 255;
}

bool drawStb(Surface surface, const FT_BBox &bounds, std::vector<stbtt_vertex> &vertices,
             double scale, double origin, double baseline) {
    const int left = std::clamp(int(std::floor(origin + bounds.xMin * scale)), 0, surface.width);
    const int right = std::clamp(int(std::ceil(origin + bounds.xMax * scale)), 0, surface.width);
    const int top = std::clamp(int(std::floor(baseline - bounds.yMax * scale)), 0, surface.height);
    const int bottom = std::clamp(int(std::ceil(baseline - bounds.yMin * scale)), 0, surface.height);
    const int width = right - left, height = bottom - top;
    if (!width || !height)
        return true;
    std::vector<std::uint8_t> ink(std::size_t(width) * height);
    stbtt__bitmap image{width, height, width, ink.data()};
    stbtt_Rasterize(&image, 0.35f, vertices.data(), int(vertices.size()), float(scale), float(scale),
        float(origin - left), float(baseline - top), 0, 0, 1, nullptr);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x)
            blend(surface.alpha[(top + y) * surface.width + left + x], ink[y * width + x]);
    }
    return true;
}

double medianSample(const msdfgen::Bitmap<float, 3> &field, double x, double y) {
    x = std::clamp(x, 0., double(field.width() - 1));
    y = std::clamp(y, 0., double(field.height() - 1));
    const int x0 = int(x), y0 = int(y);
    const int x1 = std::min(x0 + 1, field.width() - 1), y1 = std::min(y0 + 1, field.height() - 1);
    double values[3];
    for (int channel = 0; channel < 3; ++channel) {
        values[channel] = std::lerp(
            std::lerp(double(field(x0, y0)[channel]), double(field(x1, y0)[channel]), x - x0),
            std::lerp(double(field(x0, y1)[channel]), double(field(x1, y1)[channel]), x - x0), y - y0);
    }
    const auto [low, high] = std::minmax_element(values, values + 3);
    return values[0] + values[1] + values[2] - *low - *high;
}

} // namespace

bool Comparisons::draw(FT_Face face, Surface surface, std::uint32_t id, double pixels,
                       double x, double baseline, Rasterizer method) {
    auto cached = fields.find(id);
    if (method == Rasterizer::Stb || cached == fields.end()) {
        if (FT_Load_Glyph(face, id, FT_LOAD_NO_SCALE | FT_LOAD_NO_HINTING | FT_LOAD_NO_BITMAP | FT_LOAD_NO_SVG) ||
            face->glyph->format != FT_GLYPH_FORMAT_OUTLINE)
            return false;
        auto &outline = face->glyph->outline;
        if (!outline.n_points)
            return true;
        std::vector<stbtt_vertex> vertices;
        if (!readVertices(outline, vertices))
            return false;
        FT_BBox bounds{};
        FT_Outline_Get_CBox(&outline, &bounds);
        if (method == Rasterizer::Stb)
            return drawStb(surface, bounds, vertices, pixels / face->units_per_EM, x, baseline);

        auto shape = toShape(vertices);
        if (shape.contours.empty())
            return true;
        if (FT_Outline_Get_Orientation(&outline) == FT_ORIENTATION_POSTSCRIPT) {
            for (auto &contour : shape.contours)
                contour.reverse();
        }
        // A field is generated once per glyph and reused across display sizes.
        const double scale = double(fieldPixelsPerEm) / face->units_per_EM;
        constexpr int padding = fieldRange / 2 + 1;
        const int left = int(std::floor(bounds.xMin * scale)) - padding;
        const int bottom = int(std::floor(bounds.yMin * scale)) - padding;
        const int width = int(std::ceil(bounds.xMax * scale)) + padding - left;
        const int height = int(std::ceil(bounds.yMax * scale)) + padding - bottom;
        if (width > 192 || height > 192)
            return false;
        if (fields.size() >= 96)
            fields.clear();
        Field field{left, bottom, msdfgen::Bitmap<float, 3>(width, height, msdfgen::Y_UPWARD)};
        shape.normalize();
        msdfgen::edgeColoringSimple(shape, 3.);
        const msdfgen::Projection projection(msdfgen::Vector2(scale), {-left / scale, -bottom / scale});
        msdfgen::generateMSDF(field.samples, shape, msdfgen::SDFTransformation(projection, msdfgen::Range(fieldRange / scale)));
        // Match linear RGB8 atlas storage before bilinear reconstruction.
        for (int row = 0; row < height; ++row) {
            for (int col = 0; col < width; ++col) {
                auto *components = field.samples(col, row);
                for (int channel = 0; channel < 3; ++channel)
                    components[channel] = std::round(std::clamp(components[channel], 0.f, 1.f) * 255) / 255;
            }
        }
        cached = fields.emplace(id, std::move(field)).first;
    }
    const auto &[left, bottom, samples] = cached->second;
    const double zoom = pixels / fieldPixelsPerEm;
    const double screenRange = std::max(1., fieldRange * zoom);
    const int firstX = std::max(0, int(std::floor(x + left * zoom)));
    const int lastX = std::min(surface.width, int(std::ceil(x + (left + samples.width()) * zoom)));
    const int firstY = std::max(0, int(std::floor(baseline - (bottom + samples.height()) * zoom)));
    const int lastY = std::min(surface.height, int(std::ceil(baseline - bottom * zoom)));
    for (int row = firstY; row < lastY; ++row) {
        for (int col = firstX; col < lastX; ++col) {
            const double sample = medianSample(samples, (col + .5 - x) / zoom - left - .5,
                (baseline - row - .5) / zoom - bottom - .5);
            const double coverage = std::clamp((sample - .5) * screenRange + .5, 0., 1.);
            blend(surface.alpha[row * surface.width + col], int(std::round(coverage * 255)));
        }
    }
    return true;
}

} // namespace contour_scan::detail
