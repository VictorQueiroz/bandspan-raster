#pragma once

#include "scan.hpp"

#include <span>

namespace contour_scan::detail {

enum class VectorEdgeCoverage { Geometric, FixedSlope };

inline bool vectorCoverage(const Outline &outline, int width, int height, int anchor, int baseline,
                           std::span<double> areas, std::size_t &work,
                           VectorEdgeCoverage coverage = VectorEdgeCoverage::Geometric) {
    using namespace Clipper2Lib;
    Clipper64 clipper;
    clipper.AddSubject(outline.contours);
    Paths64 paths;
    if (!clipper.Execute(ClipType::Union, FillRule::NonZero, paths)) return false;
    const auto integral = [](double x) {
        return x <= 0 ? 0. : x >= 1 ? x - .5 : .5 * x * x;
    };
    const auto clamp = [](double v, int hi) { return int(std::clamp(v, 0., double(hi))); };
    std::ranges::fill(areas, 0.);
    for (const auto &contour : paths) {
        if (contour.empty()) continue;
        auto previous = contour.back();
        for (const auto next : contour) {
            if (previous.y != next.y) {
                const double x0 = anchor + double(previous.x) / polygonUnit;
                const double x1 = anchor + double(next.x) / polygonUnit;
                const double y0 = baseline - double(previous.y) / polygonUnit;
                const double y1 = baseline - double(next.y) / polygonUnit;
                double lo = std::min(y0, y1), hi = std::max(y0, y1);
                const double slope = (x1 - x0) / (y1 - y0);
                std::int64_t fixedX = 0, fixedY = 0, fixedStep = 0;
                if (coverage == VectorEdgeCoverage::FixedSlope) {
                    const auto low = previous.y < next.y ? previous : next;
                    const auto high = previous.y < next.y ? next : previous;
                    fixedX = low.x >> 32;
                    fixedY = low.y >> 32;
                    const auto top = high.y >> 32;
                    if (top == fixedY) {
                        previous = next;
                        continue;
                    }
                    // Keep the lower endpoint as the origin of the truncated 12-bit slope for every row.
                    fixedStep = ((high.x >> 32) - fixedX) * grid / (top - fixedY);
                    lo = baseline - double(top) / grid;
                    hi = baseline - double(fixedY) / grid;
                }
                const auto position = [&](double y) {
                    if (coverage == VectorEdgeCoverage::Geometric)
                        return x0 + slope * (y - y0);
                    const auto dy = std::int64_t((baseline - y) * grid) - fixedY;
                    return anchor + double(fixedX + ((fixedStep * dy) >> 12)) / grid;
                };
                const int start = clamp(std::floor(lo), height), end = clamp(std::ceil(hi), height);
                for (int y = start; y < end; ++y) {
                    const auto a = std::max(lo, double(y)), b = std::min(hi, y + 1.);
                    const auto xa = position(a), xb = position(b);
                    const auto rise = y1 > y0 ? b - a : a - b;
                    const int first = clamp(std::floor(std::min(xa, xb)), width);
                    const int last = clamp(std::ceil(std::max(xa, xb)), width);
                    const unsigned cells = last - first + 1;
                    if (cells > work) return false;
                    work -= cells;
                    auto *row = areas.data() + std::size_t(y) * width;
                    double previousArea = 0;
                    for (int x = first; x < last; ++x) {
                        const auto right = x + 1.;
                        const auto mean = xa == xb ? std::clamp(right - xa, 0., 1.) :
                            (integral(right - xa) - integral(right - xb)) / (xb - xa);
                        const auto area = rise * mean;
                        row[x] += area - previousArea;
                        previousArea = area;
                    }
                    if (last < width) row[last] += rise - previousArea;
                }
            }
            previous = next;
        }
    }
    for (int y = 0; y < height; ++y) {
        auto *row = areas.data() + std::size_t(y) * width;
        for (int x = 1; x < width; ++x) row[x] += row[x - 1];
    }
    return true;
}

} // namespace contour_scan::detail
