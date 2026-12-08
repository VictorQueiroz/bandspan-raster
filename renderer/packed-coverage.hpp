#pragma once

#include <algorithm>
#include <cmath>

namespace contour_scan::detail {

// Measure each fractional edge separately because both can land in one pixel.
inline unsigned clipAxisPixel(int pixel, double low, double high, bool deviceEdges = false) {
    if (low >= high || high <= pixel || low >= pixel + 1) return 0;
    const auto leading = std::lround(std::clamp(low - pixel, 0., 1.) * 256);
    const auto trailing = deviceEdges
        ? 256 - std::lround(std::clamp(high - pixel, 0., 1.) * 256)
        : std::lround(std::clamp(pixel + 1. - high, 0., 1.) * 256);
    return unsigned(std::max(0l, 255 - leading - trailing));
}

inline unsigned packedClippedPathAxis(int pixel, double low, double high, double clipLow, double clipHigh) {
    if (std::min(high, clipHigh) <= pixel || std::max(low, clipLow) >= pixel + 1) return 0;
    const auto included = [](long excluded) { return std::max(0l, 255 - excluded); };
    const auto fraction = [](double value) { return std::clamp(value, 0., 1.) * 256.; };
    // Combine clips at corresponding edges before applying both exclusions to the same pixel.
    const auto first = included(long(fraction(low - pixel))) *
        included(std::lround(fraction(clipLow - pixel))) / 255;
    const auto last = included(long(fraction(pixel + 1. - high))) *
        included(256 - std::lround(fraction(clipHigh - pixel))) / 255;
    return unsigned(std::max(0l, first + last - 255));
}

constexpr unsigned applyPackedClip(unsigned alpha, unsigned width, unsigned height, unsigned bias = 0) {
    return (alpha * (width * height / 255) + bias) / 255;
}

} // namespace contour_scan::detail
