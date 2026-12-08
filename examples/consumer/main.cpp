#include "contour_scan.hpp"

#include <array>
#include <fstream>

int main(int argc, char **argv) {
    if (argc != 2)
        return 1; // draw_outline output.pgm

    using contour_scan::OutlineCommand;
    using contour_scan::OutlineOp;
    constexpr std::array path{
        OutlineCommand{OutlineOp::Move, {4, 0}, {}, {}},
        OutlineCommand{OutlineOp::Line, {4, 32}, {}, {}},
        OutlineCommand{OutlineOp::Quadratic, {28, 52}, {52, 32}, {}},
        OutlineCommand{OutlineOp::Line, {52, 0}, {}, {}},
        OutlineCommand{OutlineOp::Cubic, {38, 14}, {18, 14}, {4, 0}},
        OutlineCommand{OutlineOp::Close, {}, {}, {}},
    };

    constexpr int width = 64;
    constexpr int height = 64;
    std::array<std::uint8_t, width * height> alpha{};
    if (!contour_scan::rasterizeOutline({alpha, width, height}, path, 4, 56))
        return 1;

    std::ofstream output(argv[1], std::ios::binary);
    output << "P5\n" << width << ' ' << height << "\n255\n";
    output.write(reinterpret_cast<const char *>(alpha.data()), alpha.size());
    return output ? 0 : 1;
}
