#pragma once

#include <cmath>

namespace contour_scan::detail {

inline float startAxialScanline(float xStep, float yStep, float origin, int row, int skippedColumns) {
    auto parameter = std::fma(xStep, .5f, yStep * (float(row) + .5f)) + origin;
    // Skipped columns still affect the float recurrence at the first visible sample.
    for (int column = 0; column < skippedColumns; ++column)
        parameter += xStep;
    return parameter;
}

} // namespace contour_scan::detail
