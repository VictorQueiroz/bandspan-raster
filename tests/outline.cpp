#include "contour_scan.hpp"
#include "axial-sampling.hpp"
#include "filled-path-coverage.hpp"

#include <algorithm>
#include <array>
#include <iostream>
#include <limits>
#include <vector>

using contour_scan::OutlineCommand;
using contour_scan::OutlineOp;
using contour_scan::rasterizeOutline;

int main() {
    constexpr int width = 72, height = 72;
    std::vector<std::uint8_t> pixels(width * height);
    const contour_scan::Surface surface{pixels, width, height};
    const auto require = [](bool success, const char *description) {
        if (!success) std::cerr << description << '\n';
        return success;
    };

    constexpr float xStep = -0x1.d9733ap-7f, yStep = 0x1.a91c34p-8f, origin = 0x1.70208ep-2f;
    if (!require(contour_scan::detail::startAxialScanline(xStep, yStep, origin, 25, 0) == 0x1.090e00p-1f &&
                 contour_scan::detail::startAxialScanline(xStep, yStep, origin, 25, 1) == 0x1.01a834p-1f,
                 "a cropped gradient must advance its hidden column with the same rounded step"))
        return 1;

    constexpr std::array rectangle{
        OutlineCommand{OutlineOp::Move, {0.5, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1.5, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1.5, 1}, {}, {}},
        OutlineCommand{OutlineOp::Line, {0.5, 1}, {}, {}},
    };
    if (!require(rasterizeOutline(surface, rectangle, 4, 5), "fractional rectangle was rejected") ||
        !require(pixels[4 * width + 4] == 128 && pixels[4 * width + 5] == 128 &&
            std::count_if(pixels.begin(), pixels.end(), [](auto alpha) { return alpha != 0; }) == 2,
            "coverage or anchor of the implicitly closed rectangle changed"))
        return 1;

    if (!require(rasterizeOutline(surface, rectangle, 4, 5) && pixels[4 * width + 4] == 191,
            "source-over coverage changed"))
        return 1;

    std::vector<std::uint8_t> simplified(width * height);
    if (!require(rasterizeOutline({simplified, width, height}, rectangle, 4, 5,
                                  contour_scan::CollinearVertices::Remove) &&
            simplified[4 * width + 4] == 128 && simplified[4 * width + 5] == 128,
            "collinear removal changed a rectangle with four corners"))
        return 1;

    constexpr std::array splitEdge{
        OutlineCommand{OutlineOp::Move, {8.61, 16}, {}, {}},
        OutlineCommand{OutlineOp::Line, {12.39, 16}, {}, {}},
        OutlineCommand{OutlineOp::Line, {12.39, 16.548}, {}, {}},
        OutlineCommand{OutlineOp::Line, {12.39, 16.59}, {}, {}},
        OutlineCommand{OutlineOp::Line, {8.61, 16.59}, {}, {}},
    };
    constexpr std::array rotatedSplitEdge{
        OutlineCommand{OutlineOp::Move, splitEdge[2].first, {}, {}},
        splitEdge[3], splitEdge[4],
        OutlineCommand{OutlineOp::Line, splitEdge[0].first, {}, {}},
        splitEdge[1],
    };
    std::vector<std::uint8_t> joined(width * height), rotated(width * height), preserved(width * height);
    const auto join = contour_scan::CollinearVertices::JoinBandEdges;
    const auto preserve = contour_scan::CollinearVertices::Preserve;
    constexpr auto edgePixel = 18 * width + 16;
    if (!require(rasterizeOutline({joined, width, height}, splitEdge, 4, 35, join) &&
                 rasterizeOutline({rotated, width, height}, rotatedSplitEdge, 4, 35, join) &&
                 rasterizeOutline({preserved, width, height}, splitEdge, 4, 35, preserve) &&
                 joined == rotated && joined[edgePixel] == 58 && preserved[edgePixel] == 59,
                 "band edge joining must preserve a closed contour and remove the split coverage step"))
        return 1;

    auto quadraticEdge = splitEdge;
    quadraticEdge[3] = {OutlineOp::Quadratic, splitEdge[3].first, splitEdge[3].first, {}};
    std::fill(joined.begin(), joined.end(), 0);
    const auto joinQuadratic = contour_scan::CollinearVertices::JoinQuadraticBandEdges;
    if (!require(rasterizeOutline({joined, width, height}, quadraticEdge, 4, 35, joinQuadratic) &&
                 joined[edgePixel] == 58 && preserved[edgePixel] == 59,
                 "the coincident quadratic endpoint should join the clipped vertical edge"))
        return 1;

    std::fill(rotated.begin(), rotated.end(), 0);
    const auto trackVertical = contour_scan::CollinearVertices::TrackVerticalRuns;
    if (!require(rasterizeOutline({rotated, width, height}, quadraticEdge, 4, 35, trackVertical) &&
                 rotated == joined, "tracking vertical runs should retain the quadratic tail join"))
        return 1;

    constexpr std::array closingRun{
        OutlineCommand{OutlineOp::Move, {11, 26.25}, {}, {}},
        OutlineCommand{OutlineOp::Line, {.84, 0}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {.84, 10.625}, {.84, 21.25}, {}},
        OutlineCommand{OutlineOp::Quadratic, {.84, 23.75}, {.84, 26.25}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    const auto trackClosing = contour_scan::CollinearVertices::TrackClosingVerticalRuns;
    constexpr int closingPixel = (40 - 1 - 21) * width + 4;
    if (!require(rasterizeOutline({joined, width, height}, closingRun, 4, 40, trackVertical) &&
                 rasterizeOutline({preserved, width, height}, closingRun, 4, 40, trackClosing) &&
                 joined[closingPixel] == 40 && preserved[closingPixel] == 41,
                 "the split at a horizontal contour closure must survive band clipping"))
        return 1;

    constexpr double sharedRight = 10.124755859375, sharedLeft = sharedRight - 4.125;
    constexpr double overlapTop = 35.173828125;
    constexpr std::array overlappingRectangle{
        OutlineCommand{OutlineOp::Move, {sharedLeft, overlapTop}, {}, {}},
        OutlineCommand{OutlineOp::Line, {sharedRight, overlapTop}, {}, {}},
        OutlineCommand{OutlineOp::Line, {sharedRight, 17.375}, {}, {}},
        OutlineCommand{OutlineOp::Line, {sharedLeft, 17.375}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
        OutlineCommand{OutlineOp::Move, {sharedLeft, 32.548828125}, {}, {}},
        OutlineCommand{OutlineOp::Line, {sharedLeft, 68.125}, {}, {}},
        OutlineCommand{OutlineOp::Line, {15.624755859375, 68.125}, {}, {}},
        OutlineCommand{OutlineOp::Line, {15.624755859375, 60.25}, {}, {}},
        OutlineCommand{OutlineOp::Line, {sharedRight, 60.25}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {sharedRight, 39.292724609375}, {sharedRight, overlapTop}, {}},
        OutlineCommand{OutlineOp::Quadratic, {sharedRight, 32.298828125}, {sharedRight, 32.298828125}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
        OutlineCommand{OutlineOp::Move, {20, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {21, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {21, 2}, {}, {}},
        OutlineCommand{OutlineOp::Line, {20, 2}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    constexpr int rectangleBaseline = 70;
    constexpr int overlapPixel = (rectangleBaseline - 1 - 35) * width + 10;
    if (!require(rasterizeOutline({joined, width, height}, overlappingRectangle, 0, rectangleBaseline, trackClosing) &&
                 rasterizeOutline({preserved, width, height}, overlappingRectangle, 0, rectangleBaseline, preserve) &&
                 joined == preserved && joined[overlapPixel] == 32,
                 "joining a descending band edge must retain the independently clipped rectangle's upper vertex"))
        return 1;

    constexpr double closingX = 15.2145;
    constexpr std::array verticalContinuation{
        OutlineCommand{OutlineOp::Move, {closingX, 22.197}, {}, {}},
        OutlineCommand{OutlineOp::Line, {closingX, 2.205}, {}, {}},
        OutlineCommand{OutlineOp::Line, {27, 2.205}, {}, {}},
        OutlineCommand{OutlineOp::Line, {27, 35}, {}, {}},
        OutlineCommand{OutlineOp::Line, {closingX, 35}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {closingX, 29.4}, {closingX, 27.783}, {}},
        OutlineCommand{OutlineOp::Quadratic, {closingX, 25.0635}, {closingX, 23.814}, {}},
        OutlineCommand{OutlineOp::Quadratic, {closingX, 22.5645}, {closingX, 22.197}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
        OutlineCommand{OutlineOp::Move, {7.35, 2.205}, {}, {}},
        OutlineCommand{OutlineOp::Line, {7.35, 35}, {}, {}},
        OutlineCommand{OutlineOp::Line, {27, 35}, {}, {}},
        OutlineCommand{OutlineOp::Line, {27, 2.205}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
        OutlineCommand{OutlineOp::Move, {40, -8}, {}, {}},
        OutlineCommand{OutlineOp::Line, {41, -8}, {}, {}},
        OutlineCommand{OutlineOp::Line, {41, -7}, {}, {}},
        OutlineCommand{OutlineOp::Line, {40, -7}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    constexpr int continuationBaseline = 48;
    constexpr int continuationPixel = (continuationBaseline - 1 - 23) * width + 15;
    if (!require(rasterizeOutline({joined, width, height}, verticalContinuation, 0, continuationBaseline, trackClosing) &&
                 rasterizeOutline({preserved, width, height}, verticalContinuation, 0, continuationBaseline, preserve) &&
                 joined == preserved && joined[continuationPixel] == 55,
                 "retaining the terminal curve joint must preserve coverage where the closing line crosses a band"))
        return 1;

    constexpr std::array clippedLineAndCurve{
        OutlineCommand{OutlineOp::Move, {22, -4}, {}, {}},
        OutlineCommand{OutlineOp::Line, {22, 34}, {}, {}},
        OutlineCommand{OutlineOp::Line, {11.508, 2.52}, {}, {}},
        OutlineCommand{OutlineOp::Line, {11.508, 1.344}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {11.508, .672}, {11.508, .042}, {}},
        OutlineCommand{OutlineOp::Line, {10, -4}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, clippedLineAndCurve, 4, 36, trackClosing) &&
                 joined[34 * width + 15] == 125,
                 "a removed collinear vertex should stay joined through area accumulation"))
        return 1;

    constexpr std::array partialBandRun{
        OutlineCommand{OutlineOp::Move, {35, 4.4}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {3, -17.5}, {3, -14.85}, {}},
        OutlineCommand{OutlineOp::Quadratic, {9.148, 17.6}, {9.148, 16.656}, {}},
        OutlineCommand{OutlineOp::Quadratic, {9.148, 15.73}, {9.148, 14.304}, {}},
        OutlineCommand{OutlineOp::Line, {9.148, 4.4}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, partialBandRun, 8, 32, trackClosing) &&
                 joined[17 * width + 17] == 38,
                 "a vertical curve entering only the top of a band must retain its interior joint"))
        return 1;

    constexpr double shortX = 14.124755859375, shortTop = 9.019287109375;
    constexpr std::array shortDescendingRun{
        OutlineCommand{OutlineOp::Move, {shortX, shortTop}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {shortX, shortTop * .75}, {shortX, shortTop / 2}, {}},
        OutlineCommand{OutlineOp::Quadratic, {shortX, shortTop / 4}, {shortX, 0}, {}},
        OutlineCommand{OutlineOp::Line, {1, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1, shortTop}, {}, {}},
        OutlineCommand{OutlineOp::Move, {30, 16}, {}, {}},
        OutlineCommand{OutlineOp::Line, {34, 16}, {}, {}},
        OutlineCommand{OutlineOp::Line, {34, 19}, {}, {}},
        OutlineCommand{OutlineOp::Line, {30, 19}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, shortDescendingRun, 4, 40, trackClosing) &&
                 joined[35 * width + 18] == 31,
                 "a reversed quadratic run starting on the lower cap must join below its interior endpoint"))
        return 1;

    auto nearlyFullTerminalRun = shortDescendingRun;
    nearlyFullTerminalRun[5].first.y = 14;
    nearlyFullTerminalRun[6].first.y = 14;
    nearlyFullTerminalRun[7].first.y = 15.375;
    nearlyFullTerminalRun[8].first.y = 15.375;
    std::fill(preserved.begin(), preserved.end(), 0);
    if (!require(rasterizeOutline({preserved, width, height}, nearlyFullTerminalRun, 4, 40, trackClosing) &&
                 preserved[35 * width + 18] == 32,
                 "a terminal band rounded up to sixteen rows keeps both descending segments"))
        return 1;

    auto detachedUpperContour = shortDescendingRun;
    for (auto &command : std::span(detachedUpperContour).last<4>())
        command.first.y += .25;
    std::fill(preserved.begin(), preserved.end(), 0);
    if (!require(rasterizeOutline({preserved, width, height}, detachedUpperContour, 4, 40, trackClosing) &&
                 preserved[35 * width + 18] == 32,
                 "a separate contour entirely above a band cannot cause a descending run to join"))
        return 1;

    constexpr double headX = 7.320068359375, headTop = 4.800048828125, headJoint = 2.416015625;
    constexpr std::array unequalClippedRun{
        OutlineCommand{OutlineOp::Move, {2, 0}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {2, 4}, {2, 8}, {}},
        OutlineCommand{OutlineOp::Line, {2, 18}, {}, {}},
        OutlineCommand{OutlineOp::Line, {4, 20}, {}, {}},
        OutlineCommand{OutlineOp::Line, {11, 20}, {}, {}},
        OutlineCommand{OutlineOp::Line, {17, 9}, {}, {}},
        OutlineCommand{OutlineOp::Line, {17, headTop}, {}, {}},
        OutlineCommand{OutlineOp::Line, {headX, headTop}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {headX, 3.71}, {headX, headJoint}, {}},
        OutlineCommand{OutlineOp::Quadratic, {headX, 1.08}, {headX, 0}, {}},
        OutlineCommand{OutlineOp::Line, {4, 0}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, unequalClippedRun, 5, 42, trackClosing) &&
                 rasterizeOutline({preserved, width, height}, unequalClippedRun, 5, 42, preserve) &&
                 joined[39 * width + 12] == 81 && preserved[39 * width + 12] == 82,
                 "clipping can join unequal quadratic segments when their joint starts the ring"))
        return 1;

    constexpr auto rectangleOutline = [](double left, double bottom, double right, double top) {
        return std::array{
            OutlineCommand{OutlineOp::Move, {left, bottom}, {}, {}},
            OutlineCommand{OutlineOp::Line, {left, top}, {}, {}},
            OutlineCommand{OutlineOp::Line, {right, top}, {}, {}},
            OutlineCommand{OutlineOp::Line, {right, bottom}, {}, {}},
        };
    };
    constexpr int tallWidth = 32, tallHeight = 2048;
    std::vector<std::uint8_t> tallMask(tallWidth * tallHeight);
    constexpr auto tallOutline = rectangleOutline(2, -10, 8, 1700);
    if (!require(rasterizeOutline({tallMask, tallWidth, tallHeight}, tallOutline, 8, 2000, trackClosing) &&
                 tallMask[299 * tallWidth + 12] == 0 && tallMask[300 * tallWidth + 12] == 255 &&
                 tallMask[2009 * tallWidth + 12] == 255 && tallMask[2010 * tallWidth + 12] == 0,
                 "a tall outline must preserve coverage beyond a thousand device pixels"))
        return 1;

    constexpr auto wideOutline = rectangleOutline(-500, -200, 1500, 450);
    std::fill(joined.begin(), joined.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, wideOutline, 0, 32, trackClosing) &&
                 std::ranges::all_of(joined, [](auto alpha) { return alpha == 255; }),
                 "a wide outline should fill the visible surface across every scan band"))
        return 1;

    constexpr double longRunX = 4.179443359375, longRunTop = 10.76708984375;
    constexpr std::array longDescendingRun{
        OutlineCommand{OutlineOp::Move, {longRunX, longRunTop}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {longRunX, longRunTop * .875}, {longRunX, longRunTop * .75}, {}},
        OutlineCommand{OutlineOp::Quadratic, {longRunX, longRunTop * .625}, {longRunX, longRunTop * .5}, {}},
        OutlineCommand{OutlineOp::Quadratic, {longRunX, longRunTop * .375}, {longRunX, longRunTop * .25}, {}},
        OutlineCommand{OutlineOp::Quadratic, {longRunX, longRunTop * .125}, {longRunX, 0}, {}},
        OutlineCommand{OutlineOp::Line, {2, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {2, longRunTop}, {}, {}},
        shortDescendingRun[5], shortDescendingRun[6], shortDescendingRun[7], shortDescendingRun[8],
    };
    std::fill(rotated.begin(), rotated.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    if (!require(rasterizeOutline({rotated, width, height}, longDescendingRun, 4, 40, trackClosing) &&
                 rotated[31 * width + 8] == 46 && rotated[37 * width + 8] == 46 &&
                 rasterizeOutline({preserved, width, height}, std::span(shortDescendingRun).first<5>(), 4, 40, trackClosing) &&
                 preserved[35 * width + 18] == 32,
                 "a longer quadratic run or a short terminal band must keep the separate segments"))
        return 1;

    constexpr OutlineCommand outside{OutlineOp::Line, {10.8291015625, 29.98291015625}, {}, {}};
    constexpr OutlineCommand midpoint{OutlineOp::Line, {9.80126953125, 25.491455078125}, {}, {}};
    constexpr OutlineCommand capStart{OutlineOp::Move, {8.7734375, 21}, {}, {}};
    constexpr OutlineCommand lowerRight{OutlineOp::Line, {7, 5}, {}, {}};
    constexpr OutlineCommand lowerLeft{OutlineOp::Line, {3, 5}, {}, {}};
    constexpr OutlineCommand upperLeft{OutlineOp::Line, {3, 30}, {}, {}};
    constexpr std::array obliqueMidpoint{capStart, lowerRight, lowerLeft, upperLeft, outside, midpoint};
    constexpr std::array withoutMidpoint{capStart, lowerRight, lowerLeft, upperLeft, outside};
    constexpr std::array rotateInside{
        OutlineCommand{OutlineOp::Move, outside.first, {}, {}}, midpoint,
        OutlineCommand{OutlineOp::Line, capStart.first, {}, {}}, lowerRight, lowerLeft, upperLeft,
    };
    constexpr auto midpointPixel = 15 * width + 13;
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(rotated.begin(), rotated.end(), 0);
    std::fill(simplified.begin(), simplified.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, obliqueMidpoint, 4, 40, trackClosing) &&
                 rasterizeOutline({rotated, width, height}, withoutMidpoint, 4, 40, trackClosing) &&
                 rasterizeOutline({simplified, width, height}, obliqueMidpoint, 4, 40,
                                  contour_scan::CollinearVertices::Remove) &&
                 joined[midpointPixel] == 146 && rotated[midpointPixel] == 147 && simplified == rotated &&
                 rasterizeOutline({preserved, width, height}, rotateInside, 4, 40, trackClosing) &&
                 preserved == rotated,
                 "preserving collinear vertices must restore the existing oblique midpoint at the band cap"))
        return 1;

    // The same oblique segment can end at the move point explicitly. When
    // the next edge leaves the band, clipping removes the duplicate endpoint.
    constexpr std::array explicitCap{capStart, lowerRight, lowerLeft, upperLeft, outside, midpoint,
        OutlineCommand{OutlineOp::Line, capStart.first, {}, {}}};
    std::fill(joined.begin(), joined.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, explicitCap, 4, 40, trackClosing) &&
                 joined == rotated, "an explicit return leaving the band must simplify the oblique midpoint"))
        return 1;

    // Inspect the clipped ring before coverage integration. The final vertical
    // run returns to its starting boundary through two distinct interior joints.
    {
        using namespace contour_scan::detail;
        Outline path;
        path.move({9.5, 13});
        path.line({5, 14});
        path.line({5, 10});
        path.line({12, 10});
        path.line({12, 16});
        path.line({9.5, 16});
        path.line({9.5, 14.25});
        path.line({9.5, 13.75});
        path.close();
        const Clipper2Lib::Rect64 band{-20 * polygonUnit, 13 * polygonUnit,
                                        20 * polygonUnit, 23 * polygonUnit};
        auto clipped = Clipper2Lib::RectClip(band, path.contours);
        restoreBandVertices(clipped, path, band);
        const Clipper2Lib::Point64 joint{19 * polygonUnit / 2, 57 * polygonUnit / 4};
        if (!require(std::ranges::any_of(clipped, [&](const auto &ring) {
                return std::ranges::find(ring, joint) != ring.end();
            }), "the clipped vertical return must keep its penultimate source joint"))
            return 1;
    }

    constexpr std::array closingBelowBand{
        OutlineCommand{OutlineOp::Move, {-15.384, 4.372}, {}, {}},
        OutlineCommand{OutlineOp::Cubic, {46.776, -7.724}, {48.036, -6.548}, {50.808, -3.608}},
        OutlineCommand{OutlineOp::Line, {-11.604, 37.216}, {}, {}},
        OutlineCommand{OutlineOp::Move, {3.18, 4.372}, {}, {}},
        OutlineCommand{OutlineOp::Cubic, {-.6, 14.872}, {.576, 15.544}, {3.18, 16.972}},
        OutlineCommand{OutlineOp::Cubic, {3.18, 15.208}, {3.18, 15.208}, {3.18, 14.872}},
    };
    constexpr std::array closingAboveBand{
        OutlineCommand{OutlineOp::Move, {15.024, 28.816}, {}, {}},
        OutlineCommand{OutlineOp::Cubic, {15.024, 19.156}, {15.024, 17.308}, {15.024, 16.384}},
        OutlineCommand{OutlineOp::Line, {41.148, -38.216}, {}, {}},
        OutlineCommand{OutlineOp::Cubic, {45.18, 28.816}, {47.784, 28.648}, {50.472, 28.312}},
        OutlineCommand{OutlineOp::Move, {20.652, 28.816}, {}, {}},
        OutlineCommand{OutlineOp::Line, {27.204, 16.384}, {}, {}},
        OutlineCommand{OutlineOp::Line, {20.652, 16.384}, {}, {}},
        OutlineCommand{OutlineOp::Cubic, {20.652, 17.392}, {20.652, 17.728}, {20.652, 19.156}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(rotated.begin(), rotated.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, closingBelowBand, 8, 40, trackClosing) &&
                 rasterizeOutline({rotated, width, height}, closingAboveBand, 8, 40, trackClosing) &&
                 joined[24 * width + 11] == 209 && rotated[22 * width + 28] == 166,
                 "a band boundary cutting a vertical contour closure must drop the redundant ring head"))
        return 1;

    constexpr double clippedX = 4.14404296875;
    constexpr std::array subunitCapClosure{
        OutlineCommand{OutlineOp::Move, {clippedX - 6, -10}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX + 2, -8}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX + 2, 3}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX - 4, 4}, {}, {}},
        OutlineCommand{OutlineOp::Move, {clippedX, 71.06396484375}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX + 10, 70.06396484375}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX + 8.2, 10.8}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX + 5.7, 5.4}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX + 2.6, 2.7}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX, 1.470703125}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX, 2.315185546875}, {}, {}},
        OutlineCommand{OutlineOp::Line, {clippedX, 3.402099609375}, {}, {}},
    };
    constexpr int capWidth = 112, capHeight = 120;
    constexpr int capPixel = 86 * capWidth + 12;
    std::vector<std::uint8_t> capJoined(capWidth * capHeight), capPreserved(capJoined.size()),
        capSimplified(capJoined.size());
    if (!require(rasterizeOutline({capJoined, capWidth, capHeight}, subunitCapClosure, 8, 88, trackClosing) &&
                 rasterizeOutline({capPreserved, capWidth, capHeight}, subunitCapClosure, 8, 88, preserve) &&
                 rasterizeOutline({capSimplified, capWidth, capHeight}, subunitCapClosure, 8, 88,
                                  contour_scan::CollinearVertices::Remove) &&
                 capJoined == capSimplified && capJoined[capPixel] == 36 && capPreserved[capPixel] == 37,
                 "an intersection one fixed-point unit inside the upper cap must still select closure cleanup"))
        return 1;

    constexpr std::array terminalStep{
        OutlineCommand{OutlineOp::Move, {30.5, 63}, {}, {}},
        OutlineCommand{OutlineOp::Line, {30.5, -2.5}, {}, {}},
        OutlineCommand{OutlineOp::Line, {10.5, -2.5}, {}, {}},
        OutlineCommand{OutlineOp::Line, {10.5, 61.656}, {}, {}},
        OutlineCommand{OutlineOp::Line, {17.5, 61.656}, {}, {}},
        OutlineCommand{OutlineOp::Line, {23.672, 61.656}, {}, {}},
        OutlineCommand{OutlineOp::Line, {23.672, 62.328}, {}, {}},
        OutlineCommand{OutlineOp::Line, {23.672, 63}, {}, {}},
        OutlineCommand{OutlineOp::Line, {27.5, 63}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    if (!require(rasterizeOutline({joined, width, height}, terminalStep, 8, 70, trackClosing) &&
                 rasterizeOutline({preserved, width, height}, terminalStep, 8, 70, preserve) &&
                 joined[7 * width + 31] == 83 && preserved[7 * width + 31] == 84,
                 "orthogonal terminal bands must join the top edge only in closing-run mode"))
        return 1;

    constexpr std::array clippedClosure{
        OutlineCommand{OutlineOp::Move, {25.116, -.168}, {}, {}},
        OutlineCommand{OutlineOp::Line, {25.62, 7.98}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1.932, 7.98}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1.932, -10.668}, {}, {}},
        OutlineCommand{OutlineOp::Line, {23.1, -10.668}, {}, {}},
        OutlineCommand{OutlineOp::Line, {25.074, -2.646}, {}, {}},
        OutlineCommand{OutlineOp::Line, {25.074, -1.05}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {25.074, -.798}, {25.074, -.588}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    constexpr std::array rotatedClosure{
        OutlineCommand{OutlineOp::Move, clippedClosure[3].first, {}, {}},
        clippedClosure[4], clippedClosure[5], clippedClosure[6], clippedClosure[7],
        OutlineCommand{OutlineOp::Line, clippedClosure[0].first, {}, {}},
        clippedClosure[1], clippedClosure[2], clippedClosure[8],
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(rotated.begin(), rotated.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    constexpr int clippedClosurePixel = 41 * width + 29;
    if (!require(rasterizeOutline({preserved, width, height}, clippedClosure, 4, 40, preserve) &&
                 rasterizeOutline({joined, width, height}, clippedClosure, 4, 40, trackClosing) &&
                 rasterizeOutline({rotated, width, height}, rotatedClosure, 4, 40, trackClosing) &&
                 preserved == joined && preserved[clippedClosurePixel] == 19 &&
                 rotated[clippedClosurePixel] == 18,
                 "band clipping should preserve the source closure and distinguish a rotated contour"))
        return 1;

    constexpr double leftJoin = 6 + 139.0 / 257.0;
    constexpr std::array retainedStart{
        OutlineCommand{OutlineOp::Move, {leftJoin, 2.125}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {leftJoin, -1.75}, {2, -8.625}, {}},
        OutlineCommand{OutlineOp::Line, {2.5, -16}, {}, {}},
        OutlineCommand{OutlineOp::Line, {20, -16}, {}, {}},
        OutlineCommand{OutlineOp::Line, {20, 12}, {}, {}},
        OutlineCommand{OutlineOp::Line, {6.875, 6}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {leftJoin, 4}, {leftJoin, 2.96875}, {}},
        OutlineCommand{OutlineOp::Quadratic, {leftJoin, 2.875}, {leftJoin, 2.796875}, {}},
        OutlineCommand{OutlineOp::Line, {leftJoin, 2.296875}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {leftJoin, 2.203125}, {leftJoin, 2.125}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    constexpr int retainedStartPixel = 37 * width + 10;
    if (!require(rasterizeOutline({preserved, width, height}, retainedStart, 4, 40, preserve) &&
                 rasterizeOutline({joined, width, height}, retainedStart, 4, 40, trackClosing) &&
                 preserved == joined && joined[retainedStartPixel] == 117,
                 "the retained collinear start should prevent a second split within the same edge"))
        return 1;

    constexpr double rightJoin = 12 + 9.0 / 257.0;
    constexpr std::array horizontalClosure{
        OutlineCommand{OutlineOp::Move, {5, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1, 20}, {}, {}},
        OutlineCommand{OutlineOp::Line, {15, 20}, {}, {}},
        OutlineCommand{OutlineOp::Line, {rightJoin, 4.25}, {}, {}},
        OutlineCommand{OutlineOp::Line, {rightJoin, 1.05}, {}, {}},
        OutlineCommand{OutlineOp::Line, {rightJoin, 0}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
        OutlineCommand{OutlineOp::Move, {1, -5}, {}, {}},
        OutlineCommand{OutlineOp::Line, {3, -5}, {}, {}},
        OutlineCommand{OutlineOp::Line, {3, -4}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1, -4}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    auto explicitHorizontal = std::vector(horizontalClosure.begin(), horizontalClosure.end());
    explicitHorizontal.insert(explicitHorizontal.begin() + 7,
                              {OutlineOp::Line, horizontalClosure[0].first, {}, {}});
    std::fill(pixels.begin(), pixels.end(), 0);
    std::fill(joined.begin(), joined.end(), 0);
    if (!require(rasterizeOutline(surface, horizontalClosure, 4, 40) &&
                 rasterizeOutline({joined, width, height}, explicitHorizontal, 4, 40, trackClosing) &&
                 joined == pixels && pixels[38 * width + 16] == 8,
                 "an implicit horizontal closure should leave the vertical join simplified"))
        return 1;

    auto diagonalClosure = horizontalClosure;
    diagonalClosure[6].first.y = -.25;
    const auto closureCoverage = [&](auto commands, int shift, std::uint8_t expected) {
        for (auto &command : commands) {
            if (command.op != OutlineOp::Close) command.first.y += shift;
        }
        std::fill(pixels.begin(), pixels.end(), 0);
        return rasterizeOutline(surface, commands, 4, 40 + shift, trackClosing) &&
            pixels[38 * width + 16] == expected;
    };
    // Moving both the path and the placement keeps the sampled geometry fixed.
    const bool baselineReturn = require(closureCoverage(horizontalClosure, 0, 8) &&
                                         closureCoverage(diagonalClosure, 0, 8),
        "an implicit return to the baseline should leave the vertical join simplified");
    const bool offBaselineReturn = require(closureCoverage(horizontalClosure, -1, 9) &&
                                           closureCoverage(horizontalClosure, 1, 9) &&
                                           closureCoverage(diagonalClosure, -1, 9) &&
                                           closureCoverage(diagonalClosure, 1, 9),
        "a return above or below the baseline should retain the vertical join");
    if (!baselineReturn || !offBaselineReturn) return 1;

    const auto bandCapOutline = [](int capOffset) {
        constexpr auto point = [](int x, int y) {
            return contour_scan::OutlinePoint{x / 512.0, y / 512.0};
        };
        return std::array{
            OutlineCommand{OutlineOp::Move, point(5427, 10752 + capOffset), {}, {}},
            OutlineCommand{OutlineOp::Quadratic, point(5651, 10842 + capOffset), point(6123, 10834 + capOffset), {}},
            OutlineCommand{OutlineOp::Quadratic, point(6859, 10858 + capOffset), point(7579, 10752 + capOffset), {}},
            OutlineCommand{OutlineOp::Quadratic, point(8827, 10402 + capOffset), point(8315, 2560), {}},
            OutlineCommand{OutlineOp::Line, point(5699, 2560), {}, {}},
            OutlineCommand{OutlineOp::Line, point(4131, 3002), {}, {}},
            OutlineCommand{OutlineOp::Line, point(3195, 9818 + capOffset), {}, {}},
            OutlineCommand{OutlineOp::Line, point(4699, 10282 + capOffset), {}, {}},
            OutlineCommand{OutlineOp::Line, point(4923, 10386 + capOffset), {}, {}},
            OutlineCommand{OutlineOp::Quadratic, point(5147, 10490 + capOffset), point(5147, 10490 + capOffset), {}},
            OutlineCommand{OutlineOp::Quadratic, point(5147, 10490 + capOffset), point(5427, 10752 + capOffset), {}},
        };
    };
    constexpr auto terminalPoint = [](int x, int y) {
        constexpr double scale = 31.0 / 16384.0;
        return contour_scan::OutlinePoint{x * scale, y * scale};
    };
    constexpr std::array dividedTerminalBand{
        OutlineCommand{OutlineOp::Move, terminalPoint(7387, 10796), {}, {}},
        OutlineCommand{OutlineOp::Quadratic, terminalPoint(10641, 10970), terminalPoint(11301, 10631), {}},
        OutlineCommand{OutlineOp::Quadratic, terminalPoint(10351, 6874), terminalPoint(9526, 3703), {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(17676, 3703), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(17825, 4388), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(19890, 4396), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(20137, 2643), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(19311, -4228), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(1623, -4228), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(1078, 4339), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(3274, 4339), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(3365, 3703), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(4860, 3703), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(4860, 6676), {}, {}},
        OutlineCommand{OutlineOp::Line, terminalPoint(4860, 10796), {}, {}},
    };
    const auto bandCoverage = [&](const auto &outline, int x, int y, std::uint8_t coverage) {
        std::fill(pixels.begin(), pixels.end(), 0);
        return rasterizeOutline(surface, outline, 7, 40, trackClosing) && pixels[y * width + x] == coverage;
    };
    // A turn immediately under the cap becomes the clipped ring head.
    const bool capClosure = require(bandCoverage(bandCapOutline(0), 16, 19, 60) &&
                                    bandCoverage(bandCapOutline(8), 16, 19, 63),
        "a contour wrapping the upper band cap must keep its oblique collinear joint");
    // The lower boundary splits this single contour into three terminal rings.
    const bool terminalClosure = require(bandCoverage(dividedTerminalBand, 16, 27, 205),
        "a split terminal ring must keep the collinear cleanup result at the closing edge");
    if (!capClosure || !terminalClosure) return 1;

    constexpr auto bandStartPoint = [](int x, int y) {
        return contour_scan::OutlinePoint{x / 64.0, y / 64.0};
    };
    constexpr std::array baselineCapReturn{
        OutlineCommand{OutlineOp::Move, bandStartPoint(64, 0), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(288, 1137), {}, {}},
        OutlineCommand{OutlineOp::Quadratic, bandStartPoint(493, 1581), bandStartPoint(1505, 1581), {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(1530, 587), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(1433, 587), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(1436, 255), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(1101, 262), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(1132, 480), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(809, 480), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(632, 240), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(455, 0), {}, {}},
        OutlineCommand{OutlineOp::Line, bandStartPoint(348, 0), {}, {}},
        OutlineCommand{OutlineOp::Quadratic, bandStartPoint(206, 0), bandStartPoint(64, 0), {}},
    };
    std::fill(joined.begin(), joined.end(), 0);
    std::fill(preserved.begin(), preserved.end(), 0);
    constexpr int baselineCapPixel = 37 * width + 16;
    if (!require(rasterizeOutline({joined, width, height}, baselineCapReturn, 7, 40, trackClosing) &&
                 rasterizeOutline({preserved, width, height},
                                  std::span(baselineCapReturn).first<baselineCapReturn.size() - 1>(),
                                  7, 40, trackClosing) &&
                 joined[baselineCapPixel] == 18 && preserved[baselineCapPixel] == 17,
                 "explicit and implicit baseline returns must retain their distinct clipped ring heads"))
        return 1;

    constexpr std::array slantedBody{
        OutlineCommand{OutlineOp::Move, {4.3125, .25}, {}, {}},
        OutlineCommand{OutlineOp::Line, {13.5, 42.5625}, {}, {}},
        OutlineCommand{OutlineOp::Line, {18.125, 44.1875}, {}, {}},
        OutlineCommand{OutlineOp::Line, {10.4375, .25}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    constexpr OutlineCommand lowerMove{OutlineOp::Move, {20, -8}, {}, {}};
    constexpr std::array anchored{
        slantedBody[0], slantedBody[1], slantedBody[2], slantedBody[3], slantedBody[4], lowerMove,
    };
    constexpr std::array detachedContour{
        lowerMove,
        OutlineCommand{OutlineOp::Line, {26, -8}, {}, {}},
        OutlineCommand{OutlineOp::Line, {26, -3}, {}, {}},
        OutlineCommand{OutlineOp::Line, {20, -3}, {}, {}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
        slantedBody[0], slantedBody[1], slantedBody[2], slantedBody[3], slantedBody[4],
    };
    constexpr auto bandPixel = 17 * width + 17;
    const auto checkBand = [&](const auto &commands, std::uint8_t expected, bool hasLowerInk) {
        std::fill(pixels.begin(), pixels.end(), 0);
        return rasterizeOutline(surface, commands, 5, 56) &&
            pixels[bandPixel] == expected && (pixels[60 * width + 25] != 0) == hasLowerInk;
    };
    if (!require(checkBand(slantedBody, 97, false) && checkBand(anchored, 98, false) &&
                 checkBand(detachedContour, 98, true),
                 "a move below the ink sets the band origin without contributing coverage"))
        return 1;

    constexpr std::array invalid{
        rectangle[0], rectangle[1], rectangle[2], rectangle[3],
        OutlineCommand{OutlineOp::Line, {std::numeric_limits<double>::infinity(), 0}, {}, {}},
    };
    const auto original = pixels;
    if (!require(!rasterizeOutline(surface, invalid, 4, 5) && pixels == original,
            "invalid input changed the destination"))
        return 1;

    std::fill(pixels.begin(), pixels.end(), 0);
    constexpr std::array curves{
        OutlineCommand{OutlineOp::Move, {1, 0}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {1, 8}, {5, 8}, {}},
        OutlineCommand{OutlineOp::Cubic, {9, 8}, {9, 4}, {9, 0}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };
    if (!require(rasterizeOutline(surface, curves, 3, 12) && pixels[5 * width + 8] == 255,
            "closed quadratic and cubic contour changed"))
        return 1;

    std::fill(pixels.begin(), pixels.end(), 0);
    std::vector<OutlineCommand> dense;
    for (int row = 0; row < 70; ++row) {
        for (int column = 0; column < 60; ++column) {
            const auto x = double(column), y = double(row);
            dense.push_back({OutlineOp::Move, {x, y}, {}, {}});
            dense.push_back({OutlineOp::Line, {x + 0.75, y}, {}, {}});
            dense.push_back({OutlineOp::Line, {x + 0.75, y + 0.75}, {}, {}});
            dense.push_back({OutlineOp::Line, {x, y + 0.75}, {}, {}});
            dense.push_back({OutlineOp::Close, {}, {}, {}});
        }
    }
    if (!require(rasterizeOutline(surface, dense, 1, 71), "dense path was rejected") ||
        !require(std::count(pixels.begin(), pixels.end(), 144) == 4200 &&
            std::count(pixels.begin(), pixels.end(), 0) == width * height - 4200,
            "dense path lost or shifted coverage"))
        return 1;

    // The reciprocal of this shallow edge rounds down in fixed point. Its correction
    // leaves a negative remainder just above the filled row near the sloped corner.
    constexpr int paintWidth = 180, paintHeight = 32;
    contour_scan::detail::Outline shallow;
    shallow.move({2.2, 13.75});
    shallow.line({149.6, 14.07});
    shallow.line({157.2, 6.8});
    shallow.line({2.2, 5.3});
    shallow.close();
    std::vector<double> areas(paintWidth * paintHeight);
    std::size_t work = 1000000;
    if (!require(contour_scan::detail::filledPathCoverage(shallow, paintWidth, paintHeight, 0, 24, areas,
                 work, true, true, contour_scan::detail::PathEvents::HoleOpenings) &&
                 areas[9 * paintWidth + 118] == 0. && areas[10 * paintWidth + 118] == 1.,
                 "a negative fixed-point remainder must leave the pixel clear"))
        return 1;

    constexpr std::array<contour_scan::detail::Point, 12> converging{
        {{1.17, 1.15}, {1.32, 18.12}, {37.83, 18.3}, {38.41, 1.02},
         {5.22, 7.37185546875}, {5.661669921875, 7.454619140625}, {8.03396484375, 11.528076171875},
         {4.369208984375, 6.859345703125}, {32.36353515625, 7.542080078125}, {29.316201171875, 11.528076171875},
         {31.660859375, 7.16728515625}, {33.2469921875, 6.710234375}}
    };
    contour_scan::detail::Outline closingHoles;
    for (std::size_t i = 0; i < converging.size(); i += 4) {
        closingHoles.move(converging[i]);
        for (auto point : std::span(converging).subspan(i + 1, 3)) closingHoles.line(point);
        closingHoles.close();
    }
    constexpr int holeWidth = 40, holeHeight = 28;
    std::vector<double> holeAreas(holeWidth * holeHeight);
    work = 1000000;
    if (!require(contour_scan::detail::filledPathCoverage(closingHoles, holeWidth, holeHeight, 0, 20, holeAreas,
                 work, true, true, contour_scan::detail::PathEvents::HoleOpenings) &&
                 int(holeAreas[8 * holeWidth + 29] * 256.) == 247 && holeAreas[7 * holeWidth + 29] == 1.,
                 "paired hole boundaries must close at the shared column sample"))
        return 1;

    constexpr std::array<contour_scan::detail::Point, 8> earlyClosures{{
        {5.192900390625, 7.280302734375}, {5.5671875, 7.66189453125},
        {8.167509765625, 11.642822265625}, {4.2610546875, 6.852265625},
        {32.238779296875, 7.39876953125}, {29.245888671875, 11.642822265625},
        {31.707978515625, 7.189990234375}, {33.45353515625, 6.660673828125}
    }};
    contour_scan::detail::Outline earlyClosingHoles;
    earlyClosingHoles.move(converging.front());
    for (const auto point : std::span(converging).subspan(1, 3)) earlyClosingHoles.line(point);
    earlyClosingHoles.close();
    for (std::size_t i = 0; i < earlyClosures.size(); i += 4) {
        earlyClosingHoles.move(earlyClosures[i]);
        for (const auto point : std::span(earlyClosures).subspan(i + 1, 3)) earlyClosingHoles.line(point);
        earlyClosingHoles.close();
    }
    work = 1000000;
    if (!require(contour_scan::detail::filledPathCoverage(earlyClosingHoles, holeWidth, holeHeight, 0, 20, holeAreas,
                 work, true, true, contour_scan::detail::PathEvents::HoleOpenings) &&
                 int(holeAreas[8 * holeWidth + 8] * 256.) == 254 && holeAreas[7 * holeWidth + 8] == 1.,
                 "a shorter strip must still close both converging holes"))
        return 1;

    constexpr std::array<contour_scan::detail::Point, 7> shortRise{{
        {3.136962890625, 2.069580078125}, {5.852294921875, 5.841552734375},
        {7.852294921875, 7.8203125}, {4.873291015625, 7.820556640625},
        {7.113037109375, 11.7890625}, {20.749755859375, 17.398193359375},
        {21.85546875, 3.65087890625}
    }};
    contour_scan::detail::Outline flatNotch;
    flatNotch.move(shortRise.front());
    for (const auto point : std::span(shortRise).subspan(1)) flatNotch.line(point);
    flatNotch.close();
    constexpr int notchWidth = 32, notchHeight = 24;
    std::vector<double> notchAreas(notchWidth * notchHeight);
    work = 1000000;
    if (!require(contour_scan::detail::filledPathCoverage(flatNotch, notchWidth, notchHeight, 0, 20, notchAreas,
                 work, true, true, contour_scan::detail::PathEvents::HoleOpenings) &&
                 int(notchAreas[12 * notchWidth + 5] * 256.) == 45,
                 "a near-horizontal edge with zero reciprocal must cover its midpoint"))
        return 1;

    // Feed the sweep in arrival order. Two rising closures and a returning arm
    // start at the same vertex on a vertical pair that is already active.
    constexpr std::array<std::array<int, 4>, 8> crossingEdges{{
        {25588, 26172, 25588, 35501}, {34111, 26172, 34111, 35501},
        {34111, 35501, 34111, 26172}, {38211, 31661, 34111, 28790},
        {34111, 28790, 42020, 32117}, {38567, 31049, 34111, 28790},
        {66644, 35501, 66644, 26172}, {34111, 28790, 21492, 32117}
    }};
    constexpr int crossingWidth = 25, crossingHeight = 16, areaUnits = 1 << 28;
    std::array<double, crossingWidth * crossingHeight> crossingAreas{};
    using contour_scan::detail::PathEvents;
    const auto sweepGridEdges = [&](std::span<const std::array<int, 4>> edges, int visibleHeight = crossingHeight,
                                    PathEvents events = PathEvents::OrderedPaint) {
        contour_scan::detail::Outline path;
        for (const auto [x0, y0, x1, y1] : edges) {
            constexpr double unitsPerPixel = contour_scan::detail::grid;
            path.edges.push_back({{x0 / unitsPerPixel, y0 / unitsPerPixel}, {x1 / unitsPerPixel, y1 / unitsPerPixel}});
        }
        work = 100000;
        return contour_scan::detail::filledPathCoverage(path, crossingWidth, visibleHeight, 0, 14,
            std::span(crossingAreas).first(crossingWidth * visibleHeight), work, true, true,
            events, true);
    };
    if (!require(sweepGridEdges(crossingEdges) &&
                 crossingAreas[6 * crossingWidth + 8] * areaUnits == 193237472 &&
                 crossingAreas[6 * crossingWidth + 9] * areaUnits == 187218328,
                 "interleaved rising closures must preserve their first equality strip"))
        return 1;

    constexpr std::array<std::array<int, 4>, 4> opposingReturns{{
        {17581, 24001, 18509, 32814}, {28738, 25123, 32573, 31287},
        {41407, 32814, 42751, 25123}, {32573, 31287, 28738, 25123}
    }};
    auto forwardReturns = opposingReturns;
    std::swap(forwardReturns[2], forwardReturns[3]);
    const std::array<std::array<int, 4>, 6> groupedReturns{{
        opposingReturns[0], opposingReturns[1], opposingReturns[2], opposingReturns[3],
        {28738, 25123, 32573, 31287}, {41407, 32814, 43361, 23831}
    }};
    if (!require(sweepGridEdges(opposingReturns) &&
                 crossingAreas[6 * crossingWidth + 7] * areaUnits == 268492352 &&
                 crossingAreas[7 * crossingWidth + 7] * areaUnits == 232616912 &&
                 sweepGridEdges(opposingReturns, 7) &&
                 crossingAreas[6 * crossingWidth + 7] * areaUnits == 268492352,
                 "a return arriving from the right preserves both coincident winding transitions") ||
        !require(sweepGridEdges(forwardReturns) &&
                 crossingAreas[6 * crossingWidth + 7] * areaUnits == 268435456 &&
                 crossingAreas[7 * crossingWidth + 7] * areaUnits == 232587264,
                 "a consecutive return merges with its opposite") ||
        !require(sweepGridEdges(groupedReturns) &&
                 crossingAreas[7 * crossingWidth + 7] * areaUnits == 268435456,
                 "a third winding keeps the same-line group filled"))
        return 1;

    constexpr std::array<std::array<int, 4>, 8> independentClosures{{
        {30938, 26414, 38142, 30478}, {34530, 27124, 28594, 22952},
        {30132, 24145, 34530, 27124}, {39287, 28156, 34616, 25747},
        {73925, 26866, 69849, 28785}, {80311, 23791, 75817, 27124},
        {75817, 27124, 81924, 21490}, {75387, 28930, 79311, 26210}
    }};
    constexpr std::array<std::array<int, 4>, 8> simultaneousCrossings{{
        {-306602, -183181, -96034, 66609}, {-72617, 29499, -86745, 42611},
        {-69198, 43901, -279764, -203825}, {-38683, 41901, -24410, 31660},
        {-4344, 31660, 9929, 41901}, {57991, 42611, 43863, 29499},
        {251012, -203825, 40444, 43901}, {67280, 66609, 277848, -183181}
    }};
    constexpr std::array<std::array<int, 4>, 12> closingTie{{
        {4290, 2581, 5544, 27292}, {21914, 28358, 26053, 2581},
        {20754, 25034, 23200, 26508}, {38284, 53070, 27935, 24219},
        {44618, 16003, 44556, 53007}, {44618, 13243, 44618, 33188},
        {49511, 33188, 49511, 13243}, {49573, 53007, 49511, 16003},
        {66194, 24219, 55845, 53070}, {68076, 2581, 72215, 28358},
        {70930, 26508, 73376, 25034}, {88585, 27292, 89840, 2581}
    }};
    constexpr std::array<std::array<int, 4>, 8> enclosedVertical{{
        {7373, 5182, 23040, 47145}, {23347, 45425, 10076, 9974}, {13824, 22078, 33239, 22385},
        {38953, 5120, 23900, 45425}, {24085, 45793, 39690, 4076}, {33239, 22385, 33239, 21463},
        {39998, 4076, 23962, 46838}, {24146, 47145, 39875, 5182}
    }};
    constexpr std::array<std::array<int, 4>, 6> continuedVertical{{
        {1352, 7225, 1352, 12530}, {100000, 12530, 100000, 7225},
        {65004, 8430, 62079, 10437}, {65118, 7225, 65118, 11756},
        {68846, 10494, 67298, 8430}, {68330, 11756, 68330, 7225}
    }};
    constexpr std::array<std::array<int, 4>, 8> arrivingTurn{{
        {3072, 22000, 3072, 33000}, {11700, 33000, 11800, 22000},
        {44500, 23970, 42631, 25321}, {50000, 24419, 42631, 25321},
        {42631, 25321, 45500, 32500}, {42631, 25321, 51001, 25981},
        {55533, 32950, 55533, 22500}, {59537, 32855, 59537, 22300}
    }};
    auto reverseTurn = arrivingTurn;
    std::swap(reverseTurn[4], reverseTurn[5]);
    if (!require(sweepGridEdges(independentClosures, crossingHeight, PathEvents::HoleOpenings) &&
                 crossingAreas[7 * crossingWidth + 8] * areaUnits == 103817424,
                 "the ascending pair keeps its closure when a separate pair shares its end height") ||
        !require(sweepGridEdges(simultaneousCrossings, crossingHeight, PathEvents::HoleOpenings) &&
                 crossingAreas[5 * crossingWidth + 11] * areaUnits == 247405920,
                 "an intersection uses slope order for a second pair on the same grid coordinate") ||
        !require(sweepGridEdges(closingTie, crossingHeight, PathEvents::HoleOpenings) &&
                 crossingAreas[7 * crossingWidth + 17] * areaUnits == 172308104,
                 "reordering a neighboring tie can also close and reopen the fill") ||
        !require(sweepGridEdges(enclosedVertical, crossingHeight, PathEvents::HoleOpenings) &&
                 crossingAreas[8 * crossingWidth + 7] * areaUnits == 33531424,
                 "a falling edge crosses the enclosed vertical after the equal sample") ||
        !require(sweepGridEdges(continuedVertical, crossingHeight, PathEvents::HoleOpenings) &&
                 crossingAreas[11 * crossingWidth] * areaUnits == 180092928,
                 "a rising edge of the same winding retains equality at an older vertical boundary") ||
        !require(sweepGridEdges(arrivingTurn, crossingHeight, PathEvents::HoleOpenings) &&
                 crossingAreas[7 * crossingWidth] * areaUnits == 67239936 &&
                 sweepGridEdges(reverseTurn, crossingHeight, PathEvents::HoleOpenings) &&
                 crossingAreas[7 * crossingWidth] * areaUnits == 67174400,
                 "only the steep-first order queues the equality sample after a shared turn"))
        return 1;

    constexpr std::array<std::array<int, 4>, 8> earlierVertical{{
        {25588, 26172, 25588, 35501}, {43140, 33620, 43140, 25723},
        {34111, 28790, 38211, 33461}, {38211, 33461, 34111, 28790},
        {32666, 33640, 40409, 25723}, {21492, 26172, 21492, 35501},
        {70740, 35501, 70740, 26172}, {66644, 25723, 66644, 34461}
    }};
    if (!require(sweepGridEdges(earlierVertical) &&
                 crossingAreas[5 * crossingWidth + 9] * areaUnits == 55836672 &&
                 crossingAreas[6 * crossingWidth + 9] * areaUnits == 268435456,
                 "a vertical boundary already active before the crossing keeps the retrace merged"))
        return 1;

    constexpr std::array<std::array<int, 4>, 8> verticalReturn{{
        {23097, 24141, 20759, 33037}, {30076, 24141, 30076, 27304},
        {37583, 27304, 37583, 24141}, {30076, 27304, 34740, 24695},
        {28770, 24695, 34740, 32329}, {34740, 32329, 28770, 24695},
        {37040, 33037, 37583, 27304}, {25277, 33037, 34740, 32329}
    }};
    if (!require(sweepGridEdges(verticalReturn) &&
                 crossingAreas[7 * crossingWidth + 7] * areaUnits == 260692384 &&
                 crossingAreas[6 * crossingWidth + 8] * areaUnits == 242033552 &&
                 sweepGridEdges(verticalReturn, 7) &&
                 crossingAreas[6 * crossingWidth + 8] * areaUnits == 242033552,
                 "a falling return keeps the retrace split through the endpoint and across a cropped entry"))
        return 1;
    auto independentVertical = verticalReturn;
    --independentVertical[2][3];
    if (!require(sweepGridEdges(independentVertical) &&
                 crossingAreas[7 * crossingWidth + 7] * areaUnits == 260636672 &&
                 crossingAreas[6 * crossingWidth + 8] * areaUnits == 241984224,
                 "an unrelated vertical boundary does not retain the crossing"))
        return 1;

    constexpr std::array<std::array<int, 4>, 4> parallelBoundaries{{
        {33963, 30428, 40563, 33728}, {40563, 33728, 33963, 30428},
        {24150, 31086, 31550, 34786}, {39468, 34886, 42850, 31473}
    }};
    if (!require(sweepGridEdges(parallelBoundaries) &&
                 crossingAreas[6 * crossingWidth + 9] * areaUnits == 84898768,
                 "the later falling closure splits the area across the intervening rising retrace"))
        return 1;

    std::vector<std::array<int, 4>> passedPair{
        {38583, 21536, 38583, 26123}, {38583, 26123, 43572, 23268},
        {47278, 23149, 47529, 25550}, {39897, 23887, 39615, 25550}
    };
    // Earlier edges put the two converging boundaries in different allocation blocks.
    for (int i = 4; i < 39; ++i)
        passedPair.push_back({120 * i, -7500, 120 * i, -7000});
    passedPair.insert(passedPair.end(), {
        {39615, 25550, 39888, 23887}, {40705, 22912, 35716, 25779},
        {47529, 25550, 47529, 30137}
    });
    if (!require(sweepGridEdges(passedPair) &&
                 crossingAreas[7 * crossingWidth + 8] == 0. &&
                 crossingAreas[7 * crossingWidth + 9] * areaUnits == 1653952,
                 "a falling boundary crossing an almost coincident pair retains one filled span"))
        return 1;

    constexpr std::array<std::array<int, 4>, 6> sharedEnd{{
        {41928, 28467, 36890, 30636}, {41928, 28467, 39228, 31436},
        {39228, 31436, 41928, 28467}, {36600, 27617, 41681, 30646},
        {41681, 30646, 46762, 27617}, {52643, 42467, 41928, 28467}
    }};
    if (!require(sweepGridEdges(sharedEnd) && crossingAreas[6 * crossingWidth + 9] * areaUnits == 75335656,
                 "opposing edges that close together keep one span after crossing a retrace"))
        return 1;

    std::vector<std::array<int, 4>> fallingEquality{
        {32066, 24827, 31529, 31612}, {68688, 27483, 74515, 30171},
        {78138, 29504, 73117, 23526}, {32066, 24816, 33679, 19225}
    };
    // Offscreen retraces place the two falling edges in different allocation blocks.
    for (int i = 0; i < 40; ++i) {
        fallingEquality.push_back({5000 + i, -18300, 5000 + i, -18200});
        fallingEquality.push_back({5000 + i, -18200, 5000 + i, -18300});
    }
    fallingEquality.insert(fallingEquality.end(), {
        {33679, 19268, 32066, 24827}, {31529, 31612, 32066, 24816},
        {40130, 11656, 10197, 28916}, {89675, 29203, 119609, 12000}
    });
    if (!require(sweepGridEdges(fallingEquality) &&
                 crossingAreas[7 * crossingWidth + 2] * areaUnits == 12934928 &&
                 crossingAreas[7 * crossingWidth + 7] * areaUnits == 268494336,
                 "different-start falling edges with a common end retain the equality sample"))
        return 1;

    constexpr std::array<contour_scan::OutlinePoint, 14> bandExit{{
        {31.37890625, 14.166015625}, {38.1640625, 12.921875}, {41.513671875, 15.513671875},
        {43.78125, 21.775390625}, {42.796875, 38.154296875}, {12.4375, 43.99609375},
        {7.513671875, 23.23828125}, {11.123046875, 17.962890625}, {16.2890625, 20.5078125},
        {18.244140625, 23.701171875}, {21.173828125, 24.37109375}, {25.048828125, 20.49609375},
        {27.115234375, 18.4296875}, {29.318359375, 16.2265625}
    }};
    constexpr std::array<contour_scan::OutlinePoint, 15> bandTurn{{
        {28.001953125, 14.740234375}, {38.017578125, 12.44140625}, {41.6796875, 15.654296875},
        {43.51953125, 21.16796875}, {42.26171875, 38.19140625}, {12.283203125, 43.169921875},
        {7.17578125, 23.333984375}, {11.201171875, 17.458984375}, {16.27734375, 20.494140625},
        {18.44140625, 23.32421875}, {21, 24.484375}, {24.814453125, 20.669921875},
        {27.482421875, 18.001953125}, {28.001953125, 17.482421875}, {28.001953125, 16.400390625}
    }};
    std::vector<std::uint8_t> unsplitPixels(pixels.size());
    const auto tracked = contour_scan::CollinearVertices::TrackClosingVerticalRuns;
    const auto clippedExitMatches = [&](std::span<const contour_scan::OutlinePoint> points,
                                        int intermediateCount, std::size_t pixel, std::uint8_t expected) {
        std::vector<OutlineCommand> commands{
            {OutlineOp::Move, {1, 0}, {}, {}}, {OutlineOp::Line, {3, 0}, {}, {}},
            {OutlineOp::Line, {3, 2}, {}, {}}, {OutlineOp::Line, {1, 2}, {}, {}},
            {OutlineOp::Close, {}, {}, {}}
        };
        const auto contourStart = commands.size();
        commands.push_back({OutlineOp::Move, points.front(), {}, {}});
        for (const auto point : points.subspan(1)) commands.push_back({OutlineOp::Line, point, {}, {}});
        commands.push_back({OutlineOp::Close, {}, {}, {}});
        std::ranges::fill(pixels, 0);
        std::ranges::fill(unsplitPixels, 0);
        if (!rasterizeOutline(surface, commands, 4, 44, tracked)) return false;
        const auto intermediates = commands.begin() + contourStart + 11;
        commands.erase(intermediates, intermediates + intermediateCount);
        return rasterizeOutline({unsplitPixels, width, height}, commands, 4, 44, tracked) &&
            pixels == unsplitPixels && pixels[pixel] == expected;
    };
    if (!require(clippedExitMatches(bandExit, 3, 23 * width + 29, 217),
                 "a clipped oblique run must simplify a redundant ring start before the boundary") ||
        !require(clippedExitMatches(bandTurn, 2, 25 * width + 31, 225),
                 "the same oblique cleanup must apply before a vertical turn onto the boundary"))
        return 1;

    using Clipper2Lib::Path64;
    using Clipper2Lib::Paths64;
    using Clipper2Lib::Rect64;
    const Rect64 band{0, 100, 200, 260};
    const Path64 terminalRing{{70, 150}, {60, 125}, {48, 100}, {140, 100}, {130, 220}, {80, 175}};
    auto shortBand = terminalRing, fullBand = terminalRing;
    contour_scan::detail::simplifyClippedObliqueHead(shortBand, band, Paths64{terminalRing}, true);
    contour_scan::detail::simplifyClippedObliqueHead(fullBand, band, Paths64{terminalRing}, false);
    if (!require(shortBand == Path64(terminalRing.begin() + 1, terminalRing.end()) && fullBand == terminalRing,
                 "only the terminal band drops the midpoint before an authored oblique exit"))
        return 1;

    const Path64 roundedClosure{{82, 151}, {82, 99}, {180, 100}, {160, 239}, {82, 226}};
    const std::vector<std::array<std::int64_t, 2>> sourceClosures{{82, 100}};
    auto lowerCap = roundedClosure, outsideCap = roundedClosure;
    --outsideCap[1].y;
    const auto preservedClosure = outsideCap;
    contour_scan::detail::simplifyClippedVerticalHead(lowerCap, band, sourceClosures);
    contour_scan::detail::simplifyClippedVerticalHead(outsideCap, band, sourceClosures);
    if (!require(lowerCap == Path64(roundedClosure.begin() + 1, roundedClosure.end()) &&
                 outsideCap == preservedClosure,
                 "a closure one fixed-point unit below the cap still removes the vertical ring head"))
        return 1;

    const Path64 splitClosure{{50, 130}, {50, 70}, {18, 60}, {12, 240}, {50, 230}, {50, 185}, {50, 160}};
    const std::vector<std::array<std::int64_t, 3>> descendingQuadratics{{50, 160, 185}, {50, 185, 230}};
    auto tiltedClosingEdge = splitClosure;
    ++tiltedClosingEdge.back().x;
    auto subdividedClosingEdge = splitClosure;
    subdividedClosingEdge.insert(subdividedClosingEdge.begin() + 1, {50, 115});
    if (!require(contour_scan::detail::descendsThroughContourStart(splitClosure, {50, 185}, 100, descendingQuadratics) &&
                 contour_scan::detail::descendsThroughContourStart(subdividedClosingEdge, {50, 185}, 100,
                                                                   descendingQuadratics) &&
                 !contour_scan::detail::descendsThroughContourStart(tiltedClosingEdge, {50, 185}, 100, descendingQuadratics),
                 "an implicit vertical return preserves the preceding authored quadratic joint"))
        return 1;

    // Place a collinear subdivision on the 12-bit outline grid, then clip its
    // final segment across an upper band boundary.
    constexpr double slopeIntercept = 27 + 860. / 4096;
    constexpr auto pointOnRun = [](double y) {
        return contour_scan::OutlinePoint{slopeIntercept - y, y};
    };
    constexpr std::array upperExit{
        OutlineCommand{OutlineOp::Move, {1, 3}, {}, {}},
        OutlineCommand{OutlineOp::Line, {2, 3}, {}, {}},
        OutlineCommand{OutlineOp::Line, {2, 5}, {}, {}},
        OutlineCommand{OutlineOp::Line, {1, 5}, {}, {}},
        OutlineCommand{OutlineOp::Move, pointOnRun(19.25), {}, {}},
        OutlineCommand{OutlineOp::Line, {23, 19.25}, {}, {}},
        OutlineCommand{OutlineOp::Line, {24, 14}, {}, {}},
        OutlineCommand{OutlineOp::Line, {16, 14}, {}, {}},
        OutlineCommand{OutlineOp::Line, pointOnRun(15 + 2127. / 4096), {}, {}},
        OutlineCommand{OutlineOp::Line, pointOnRun(17 + 3157. / 4096), {}, {}},
        OutlineCommand{OutlineOp::Line, pointOnRun(18 + 106. / 4096), {}, {}},
        OutlineCommand{OutlineOp::Line, pointOnRun(18 + 3471. / 4096), {}, {}},
    };
    std::ranges::fill(pixels, 0);
    std::ranges::fill(unsplitPixels, 0);
    if (!require(rasterizeOutline(surface, upperExit, 5, 40, tracked) &&
                 rasterizeOutline({unsplitPixels, width, height}, std::span(upperExit).first<9>(), 5, 40, tracked) &&
                 pixels == unsplitPixels && pixels[22 * width + 14] == 79,
                 "a generated upper-band intersection must simplify the collinear ring start"))
        return 1;

    constexpr std::array<contour_scan::OutlinePoint, 10> bridge{{
        {23.96875, 0}, {17, 0}, {17, 18}, {11, 18}, {11, 0}, {5, 0}, {5, 24},
        {23.8994140625, 24}, {23.9169921875, 12}, {23.92578125, 10.29296875}
    }};
    constexpr OutlineCommand closingMidpoint{OutlineOp::Line, {23.943359375, 6.408203125}, {}, {}};
    constexpr OutlineCommand closingPoint{OutlineOp::Line, {23.9609375, 2.5234375}, {}, {}};
    constexpr OutlineCommand closingCurve{OutlineOp::Quadratic, {23.96484375, 1.26171875}, bridge.front(), {}};
    std::vector<OutlineCommand> simpleBridge{{OutlineOp::Move, bridge.front(), {}, {}}};
    for (const auto point : std::span(bridge).subspan(1))
        simpleBridge.push_back({OutlineOp::Line, point, {}, {}});
    auto dividedBridge = simpleBridge;
    dividedBridge.push_back(closingMidpoint);
    dividedBridge.push_back(closingPoint);
    dividedBridge.push_back(closingCurve);
    simpleBridge.push_back(closingPoint);
    simpleBridge.push_back(closingCurve);
    std::ranges::fill(pixels, 0);
    std::ranges::fill(unsplitPixels, 0);
    if (!require(rasterizeOutline({unsplitPixels, width, height}, simpleBridge, 4, 31, tracked) &&
                 rasterizeOutline(surface, dividedBridge, 4, 31, tracked) &&
                 pixels == unsplitPixels && pixels[28 * width + 27] == 245,
                 "a contour split by the upper band must leave the baseline midpoint simplified"))
        return 1;

    // Lowering the bridge keeps one ring. The explicit curve selects its midpoint
    // as the ring start even though the closing geometry lies on a straight line.
    dividedBridge[2].first.y = 15;
    dividedBridge[3].first.y = 15;
    std::ranges::fill(unsplitPixels, 0);
    std::ranges::fill(pixels, 0);
    if (!require(rasterizeOutline(surface, dividedBridge, 4, 31, tracked) &&
                 rasterizeOutline({unsplitPixels, width, height},
                                  std::span(dividedBridge).first(dividedBridge.size() - 1), 4, 31, tracked) &&
                 pixels[28 * width + 27] == 246 && unsplitPixels[28 * width + 27] == 245,
                 "a single clipped ring must retain the midpoint only with the explicit closing curve"))
        return 1;
}
