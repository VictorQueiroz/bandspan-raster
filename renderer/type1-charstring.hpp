#pragma once

#include "font-outline.hpp"

#include <limits>

namespace contour_scan::detail {

struct Type1GlyphOutline {
    std::vector<FT_Vector> points;
    std::vector<unsigned char> tags;
    std::vector<unsigned short> ends;

    FT_Outline view() {
        return {static_cast<unsigned short>(ends.size()), static_cast<unsigned short>(points.size()),
                points.data(), tags.data(), ends.data(), 0};
    }
};

// Read the original drawing operators when a master outline has lost point correspondence.
// Unsupported charstrings stay on the adapter's existing fallback.
class Type1CharString {
public:
    static constexpr FT_Fixed unit = 65536;

    Type1CharString(FT_Face face, std::span<const FT_Fixed> weights) : face(face), weights(weights) {}

    bool read(unsigned glyph, Type1GlyphOutline &destination) {
        if (weights.empty() || !execute(dictionaryBytes(PS_DICT_CHAR_STRING, glyph), 0))
            return false;
        destination = std::move(path);
        return true;
    }

private:
    std::vector<std::uint8_t> dictionaryBytes(PS_Dict_Keys key, FT_UInt index) {
        const auto length = FT_Get_PS_Font_Value(face, key, index, nullptr, 0);
        if (length <= 1 || length > 65536 || std::size_t(length) > byteBudget)
            return {};
        byteBudget -= length;
        std::vector<std::uint8_t> bytes(length);
        if (FT_Get_PS_Font_Value(face, key, index, bytes.data(), length) != length)
            return {};
        bytes.pop_back();
        return bytes;
    }

    bool push(double value) {
        if (stack.size() == 128 || !std::isfinite(value))
            return false;
        stack.push_back(value);
        return true;
    }

    bool number(unsigned prefix, cff::Bytes &bytes) {
        if (prefix < 247)
            return push(int(prefix) - 139);
        const unsigned length = prefix == 255 ? 4 : 1;
        if (bytes.size() < length)
            return false;
        const auto value = cff::read(bytes, length);
        bytes = bytes.subspan(length);
        if (prefix == 255)
            return push(static_cast<std::int32_t>(value));
        const int magnitude = int(value) + 108;
        return push(prefix <= 250 ? (int(prefix) - 247) * 256 + magnitude
                                  : -((int(prefix) - 251) * 256 + magnitude));
    }

    std::optional<unsigned> popIndex() {
        if (stack.empty())
            return std::nullopt;
        const double value = stack.back();
        stack.pop_back();
        if (value < 0 || value > std::numeric_limits<unsigned>::max() || value != std::trunc(value))
            return std::nullopt;
        return unsigned(value);
    }

    bool otherSubroutine() {
        if (nextResult != resultCount)
            return false;
        const auto operation = popIndex();
        const auto length = popIndex();
        if (!operation || !length || *length > stack.size())
            return false;
        const auto input = std::span(stack).last(*length);
        nextResult = resultCount = 0;
        if (*operation == 3 && input.size() == 1) {
            // Hint replacement returns the index of the next hint subroutine.
            results[resultCount++] = input.front();
        } else if (*operation >= 14 && *operation <= 18) {
            const unsigned count = *operation == 18 ? 6 : *operation - 13;
            if (input.size() != count * weights.size())
                return false;
            for (unsigned i = 0; i < count; ++i) {
                const auto deltas = input.subspan(count + i * (weights.size() - 1), weights.size() - 1);
                double value = input[i];
                for (unsigned m = 1; m < weights.size(); ++m)
                    value += deltas[m - 1] * (weights[m] / double(unit));
                results[resultCount++] = value;
            }
        } else {
            return false;
        }
        stack.resize(stack.size() - input.size());
        return true;
    }

    bool add(Point p, unsigned char tag) {
        constexpr double coordinateLimit = 8192;
        if (path.points.size() == std::numeric_limits<unsigned short>::max() ||
            !(std::abs(p.x) <= coordinateLimit && std::abs(p.y) <= coordinateLimit))
            return false;
        path.points.push_back({std::lround(p.x * unit), std::lround(p.y * unit)});
        path.tags.push_back(tag);
        return true;
    }

    void close() {
        if (path.points.size() == contourStart)
            return;
        const auto first = path.points[contourStart], last = path.points.back();
        if (path.tags.back() == FT_CURVE_TAG_ON && first.x == last.x && first.y == last.y) {
            path.points.pop_back();
            path.tags.pop_back();
        }
        if (path.points.size() == contourStart + 1) {
            path.points.pop_back();
            path.tags.pop_back();
        } else if (path.points.size() > contourStart) {
            path.ends.push_back(static_cast<unsigned short>(path.points.size() - 1));
        }
        contourStart = path.points.size();
    }

    bool line(Point delta) {
        if (path.points.size() == contourStart && !add(position, FT_CURVE_TAG_ON))
            return false;
        position = position + delta;
        return add(position, FT_CURVE_TAG_ON);
    }

    bool move(Point delta) {
        close();
        position = position + delta;
        return true;
    }

    bool curve(Point a, Point b, Point c) {
        if (path.points.size() == contourStart && !add(position, FT_CURVE_TAG_ON))
            return false;
        const auto first = position + a, second = first + b;
        position = second + c;
        return add(first, FT_CURVE_TAG_CUBIC) && add(second, FT_CURVE_TAG_CUBIC) &&
            add(position, FT_CURVE_TAG_ON);
    }

    bool drawing(unsigned operation) {
        switch (operation) {
        case 1: // hstem
        case 3: // vstem
            return stack.size() == 2;
        case 9: // closepath
            close();
            return stack.empty();
        case 13: // hsbw
            if (haveWidth || stack.size() != 2) return false;
            position = {stack[0], 0};
            haveWidth = true;
            return true;
        case 4: // vmoveto
            return stack.size() == 1 && move({0, stack[0]});
        case 21: // rmoveto
            return stack.size() == 2 && move({stack[0], stack[1]});
        case 22: // hmoveto
            return stack.size() == 1 && move({stack[0], 0});
        case 5: // rlineto
            return stack.size() == 2 && line({stack[0], stack[1]});
        case 6: // hlineto
            return stack.size() == 1 && line({stack[0], 0});
        case 7: // vlineto
            return stack.size() == 1 && line({0, stack[0]});
        case 8: // rrcurveto
            return stack.size() == 6 && curve({stack[0], stack[1]}, {stack[2], stack[3]}, {stack[4], stack[5]});
        case 30: // vhcurveto
            return stack.size() == 4 && curve({0, stack[0]}, {stack[1], stack[2]}, {stack[3], 0});
        case 31: // hvcurveto
            return stack.size() == 4 && curve({stack[0], 0}, {stack[1], stack[2]}, {0, stack[3]});
        default:
            return false;
        }
    }

    bool escaped(unsigned operation) {
        switch (operation) {
        case 0: // dotsection
            return stack.empty();
        case 1: // vstem3
        case 2: // hstem3
            if (stack.size() != 6) return false;
            stack.clear();
            return true;
        case 7: // sbw
            if (haveWidth || stack.size() != 4) return false;
            position = {stack[0], stack[1]};
            haveWidth = true;
            stack.clear();
            return true;
        case 12: // div
            if (stack.size() < 2 || !stack.back()) return false;
            stack[stack.size() - 2] /= stack.back();
            stack.pop_back();
            return std::isfinite(stack.back());
        case 16: // callothersubr
            return otherSubroutine();
        case 17: // pop
            return nextResult < resultCount && push(results[nextResult++]);
        default:
            return false;
        }
    }

    bool execute(cff::Bytes bytes, unsigned depth) {
        if (depth > 16)
            return false;
        while (!bytes.empty() && budget) {
            --budget;
            const unsigned operation = bytes.front();
            bytes = bytes.subspan(1);
            if (operation >= 32) {
                if (!number(operation, bytes)) return false;
            } else if (operation == 10) { // callsubr
                const auto index = popIndex();
                if (!index || !execute(dictionaryBytes(PS_DICT_SUBR, *index), depth + 1)) return false;
            } else if (operation == 11) { // return
                return depth != 0;
            } else if (operation == 12) {
                if (bytes.empty() || !escaped(bytes.front())) return false;
                bytes = bytes.subspan(1);
            } else if (operation == 14) { // endchar
                close();
                return depth == 0 && haveWidth && stack.empty() && nextResult == resultCount;
            } else {
                if (!drawing(operation)) return false;
                stack.clear();
            }
        }
        return false;
    }

    FT_Face face;
    std::span<const FT_Fixed> weights;
    Type1GlyphOutline path;
    std::vector<double> stack;
    std::array<double, 6> results{};
    unsigned resultCount{}, nextResult{}, budget = 32768;
    std::size_t byteBudget = 1024 * 1024;
    std::size_t contourStart{};
    Point position{};
    bool haveWidth{};
};

} // namespace contour_scan::detail
