#include "cff2-outline.hpp"

#include <bit>

namespace contour_scan::detail {
namespace {

using cff::Bytes;

struct Reader {
    Bytes bytes;
    std::size_t offset = 0;

    std::size_t remaining() const { return bytes.size() - offset; }
    bool read(unsigned length, std::uint32_t &result) {
        if (length > remaining()) return false;
        result = cff::read(bytes.subspan(offset), length);
        offset += length;
        return true;
    }
};

bool operand(Reader &reader, unsigned code, bool dictionary, double &value) {
    if (code >= 32 && code <= 246) {
        value = int(code) - 139;
        return true;
    }
    if (code >= 247 && code <= 254 && reader.remaining()) {
        const auto next = reader.bytes[reader.offset++];
        value = code <= 250 ? int((code - 247) * 256 + next + 108) : -int((code - 251) * 256 + next + 108);
        return true;
    }
    if (code == 30 && dictionary) {
        const auto real = cff::realOperand(reader.bytes, reader.offset);
        if (!real) return false;
        value = *real;
        return true;
    }
    std::uint32_t raw;
    if (code == 28 && reader.read(2, raw)) {
        value = std::bit_cast<std::int16_t>(std::uint16_t(raw));
        return true;
    }
    if (((code == 29 && dictionary) || (code == 255 && !dictionary)) && reader.read(4, raw)) {
        value = std::bit_cast<std::int32_t>(raw) / (dictionary ? 1. : 65536.);
        return true;
    }
    return false;
}

bool integer(double value, std::uint32_t &result) {
    if (!(value >= 0 && value <= UINT32_MAX && std::trunc(value) == value)) return false;
    result = std::uint32_t(value);
    return true;
}

template<class Visit>
bool readDictionary(Bytes bytes, Visit visit) {
    Reader reader{bytes};
    std::vector<double> stack;
    while (reader.remaining()) {
        const auto code = bytes[reader.offset++];
        double value;
        if (code >= 28) {
            if (stack.size() == 513 || !operand(reader, code, true, value)) return false;
            stack.push_back(value);
            continue;
        }
        std::uint32_t operation = code;
        if (operation == 12) {
            if (!reader.read(1, operation)) return false;
            operation += 0x100;
        }
        if (!visit(operation, std::span<const double>(stack))) return false;
        stack.clear();
    }
    return stack.empty();
}

bool offsetOperand(std::span<const double> stack, std::uint32_t &result) {
    return stack.size() == 1 && integer(stack.front(), result);
}

} // namespace

Bytes Cff2Outline::Index::entry(Bytes table, std::size_t index) const {
    return table.subspan(offsets[index], offsets[index + 1] - offsets[index]);
}

bool Cff2Outline::Index::read(Bytes table, std::size_t &offset) {
    if (offset > table.size()) return false;
    Reader reader{table, offset};
    std::uint32_t count, width, first;
    if (!reader.read(4, count)) return false;
    if (!count) {
        offset = reader.offset;
        return true;
    }
    if (!reader.read(1, width) || width < 1 || width > 4 ||
        count >= reader.remaining() / width || count > 65536)
        return false;
    const auto start = reader.offset + (count + 1) * width;
    if (!reader.read(width, first) || first != 1) return false;
    offsets.reserve(count + 1);
    offsets.push_back(std::uint32_t(start));
    for (std::uint32_t i = 0; i < count; ++i) {
        std::uint32_t next;
        if (!reader.read(width, next) || next < first || next - 1 > table.size() - start) return false;
        offsets.push_back(std::uint32_t(start + next - 1));
        first = next;
    }
    offset = offsets.back();
    return true;
}

void Cff2Outline::load(FT_Face face) {
    *this = {};
    constexpr auto tag = FT_MAKE_TAG('C', 'F', 'F', '2');
    constexpr auto components = FT_MAKE_TAG('V', 'A', 'R', 'C');
    FT_ULong length = 0;
    if (!FT_Load_Sfnt_Table(face, components, 0, nullptr, &length) && length) return;
    length = 0;
    if (FT_Load_Sfnt_Table(face, tag, 0, nullptr, &length) || length < 5 || length > 16 * 1024 * 1024) return;
    bytes.resize(length);
    const Bytes table(bytes);
    if (FT_Load_Sfnt_Table(face, tag, 0, bytes.data(), &length) || table[0] != 2 || table[2] < 5) return;
    const auto dictionaryLength = cff::read(table.subspan(3), 2);
    const auto headerLength = table[2];
    if (headerLength + dictionaryLength > table.size()) return;
    std::uint32_t charStrings = 0, fontArray = 0, fontSelect = 0, variationStore = 0;
    if (!readDictionary(table.subspan(headerLength, dictionaryLength), [&](auto op, auto stack) {
        switch (op) {
        case 17: return offsetOperand(stack, charStrings);
        case 24: return offsetOperand(stack, variationStore);
        case 0x124: return offsetOperand(stack, fontArray);
        case 0x125: return offsetOperand(stack, fontSelect);
        case 0x107: return false; // A custom FontMatrix requires a transform before scaling.
        default: return true;
        }
    }) || !charStrings || !fontArray || !variationStore) return;
    std::size_t globalOffset = headerLength + dictionaryLength;
    std::size_t glyphOffset = charStrings;
    ready = globalSubroutines.read(table, globalOffset) && glyphs.read(table, glyphOffset) &&
        glyphs.size() && readVariationStore(table, variationStore) && readFontDicts(table, fontArray, fontSelect);
}

bool Cff2Outline::readFontDicts(Bytes table, std::size_t arrayOffset, std::size_t selectOffset) {
    Index entries;
    if (!entries.read(table, arrayOffset) || !entries.size()) return false;
    dictionaries.resize(entries.size());
    for (std::size_t fd = 0; fd < entries.size(); ++fd) {
        std::uint32_t length = 0, offset = 0, localSubrs = 0;
        if (!readDictionary(entries.entry(table, fd), [&](auto op, auto stack) {
            if (op == 0x107) return false;
            return op != 18 || (stack.size() == 2 && integer(stack[0], length) && integer(stack[1], offset));
        }) || offset > table.size() || length > table.size() - offset) return false;
        auto &dictionary = dictionaries[fd];
        if (!readDictionary(table.subspan(offset, length), [&](auto op, auto stack) {
            if (op == 19) return offsetOperand(stack, localSubrs);
            if (op == 22) return offsetOperand(stack, dictionary.variationData);
            return true;
        }) || dictionary.variationData >= variationData.size()) return false;
        std::size_t subrOffset = std::size_t(offset) + localSubrs;
        if (localSubrs && !dictionary.subroutines.read(table, subrOffset)) return false;
    }
    if (entries.size() == 1 && !selectOffset) return true;
    if (selectOffset >= table.size()) return false;
    Reader select{table, selectOffset + 1};
    glyphDictionaries.resize(glyphs.size());
    std::uint32_t count, first, next, fd;
    const auto format = table[selectOffset];
    if (format == 0) {
        for (auto &selected : glyphDictionaries) {
            if (!select.read(1, fd) || fd >= entries.size()) return false;
            selected = std::uint16_t(fd);
        }
        return true;
    }
    if (format != 3 && format != 4) return false;
    const unsigned indexWidth = format == 3 ? 2 : 4;
    const unsigned fdWidth = format == 3 ? 1 : 2;
    if (!select.read(indexWidth, count) || !select.read(indexWidth, next) || next != 0 || count > glyphs.size())
        return false;
    while (count--) {
        first = next;
        if (!select.read(fdWidth, fd) || fd >= entries.size() || !select.read(indexWidth, next) ||
            next <= first || next > glyphs.size()) return false;
        std::fill_n(glyphDictionaries.begin() + first, next - first, std::uint16_t(fd));
    }
    return next == glyphs.size();
}

bool Cff2Outline::readVariationStore(Bytes table, std::size_t offset) {
    if (offset > table.size() || table.size() - offset < 2) return false;
    const auto length = cff::read(table.subspan(offset), 2);
    table = table.subspan(offset + 2);
    if (length != 65535) {
        if (length > table.size()) return false;
        table = table.first(length);
    }
    Reader store{table};
    std::uint32_t format, regionOffset, count;
    if (!store.read(2, format) || format != 1 || !store.read(4, regionOffset) ||
        !store.read(2, count) || count == 0 || count > store.remaining() / 4 || regionOffset > table.size())
        return false;
    Reader regionList{table, regionOffset};
    std::uint32_t axes, regionCount;
    if (!regionList.read(2, axes) || !regionList.read(2, regionCount) ||
        !axes || axes > 64 || regionCount > regionList.remaining() / (6 * axes))
        return false;
    coordinates.resize(axes);
    regions.reserve(axes * regionCount);
    for (std::uint32_t i = 0; i < axes * regionCount; ++i) {
        std::uint32_t lo, peak, hi;
        if (!regionList.read(2, lo) || !regionList.read(2, peak) || !regionList.read(2, hi)) return false;
        const auto signedShort = [](auto bits) { return std::bit_cast<std::int16_t>(std::uint16_t(bits)); };
        regions.push_back({signedShort(lo), signedShort(peak), signedShort(hi)});
    }
    variationData.resize(count);
    for (auto &data : variationData) {
        std::uint32_t indexOffset, unused, indexes;
        if (!store.read(4, indexOffset) || indexOffset > table.size()) return false;
        Reader indexList{table, indexOffset};
        if (!indexList.read(4, unused) || !indexList.read(2, indexes) || indexes > indexList.remaining() / 2)
            return false;
        for (std::uint32_t i = 0; i < indexes; ++i) {
            std::uint32_t index;
            if (!indexList.read(2, index) || index >= regionCount) return false;
            data.push_back(std::uint16_t(index));
        }
    }
    return true;
}

bool Cff2Outline::select(FT_Face face) {
    if (FT_Get_Var_Blend_Coordinates(face, FT_UInt(coordinates.size()), coordinates.data())) return false;
    for (auto &coordinate : coordinates)
        coordinate = (coordinate + 2) >> 2;
    if (coordinates == selectedCoordinates) return fractional;
    selectedCoordinates = coordinates;
    weights.clear();
    fractional = false;
    for (std::size_t region = 0; region < regions.size(); region += coordinates.size()) {
        double weight = 1;
        for (std::size_t axis = 0; axis < coordinates.size(); ++axis) {
            const auto [start, peak, end] = regions[region + axis];
            if (!peak || start > peak || peak > end || (start < 0 && end > 0)) continue;
            const auto coord = coordinates[axis];
            if (coord == peak) continue;
            if (coord <= start || coord >= end) {
                weight = 0;
                break;
            }
            weight *= coord < peak ? double(coord - start) / (peak - start) : double(end - coord) / (end - peak);
        }
        fractional |= weight != 0 && weight != 1;
        weights.push_back(weight);
    }
    return fractional;
}

struct Cff2Outline::CharString {
    const Cff2Outline &font;
    const FontDict &dictionary;
    const OutlinePlacement &placement;
    Outline &outline;
    unsigned variationIndex;
    Point current{};
    std::vector<double> stack;
    unsigned stems{};
    unsigned budget = 262144;
    bool hasDrawn{}, hasBlend{};

    Point placed(Point point) const {
        const auto scale = placement.scale * 64;
        return {float(point.x * scale + placement.phaseX),
                float(placement.hint.apply(point.y * scale + placement.phaseY))};
    }

    Point offset(double x, double y) {
        current = current + Point{x, y};
        return placed(current);
    }

    void line(double x, double y) { outline.line(offset(x, y)); }

    void cubic(double x1, double y1, double x2, double y2, double x3, double y3) {
        const auto first = offset(x1, y1), second = offset(x2, y2), end = offset(x3, y3);
        outline.cubic(first, second, end);
    }

    bool blend() {
        std::uint32_t count;
        if (stack.empty() || !integer(stack.back(), count) || !count) return false;
        stack.pop_back();
        const auto &indexes = font.variationData[variationIndex];
        if (count > stack.size() / (indexes.size() + 1)) return false;
        const auto first = stack.size() - count * (indexes.size() + 1);
        const auto deltas = first + count;
        for (std::size_t i = 0; i < count; ++i) {
            double delta = 0;
            for (std::size_t region = 0; region < indexes.size(); ++region)
                delta = std::fma(stack[deltas + i * indexes.size() + region], font.weights[indexes[region]], delta);
            // The accumulated variation delta enters the charstring's 16.16
            // operand grid before it is added to the base operand.
            constexpr double fixedUnit = 65536;
            stack[first + i] += std::trunc(delta * fixedUnit) / fixedUnit;
        }
        stack.resize(deltas);
        hasBlend = true;
        return true;
    }

    bool subroutine(const Index &index, unsigned depth) {
        if (stack.empty() || std::abs(stack.back()) > 65536 || std::trunc(stack.back()) != stack.back()) return false;
        const int bias = index.size() < 1240 ? 107 : index.size() < 33900 ? 1131 : 32768;
        const int selected = int(stack.back()) + bias;
        stack.pop_back();
        return selected >= 0 && std::size_t(selected) < index.size() && run(index.entry(font.bytes, selected), depth + 1);
    }

    bool curve(unsigned op) {
        const auto n = stack.size();
        const auto *v = stack.data();
        if (op == 8 || op == 24 || op == 25) {
            const auto tail = op == 8 ? 0u : op == 24 ? 2u : 6u;
            const auto step = op == 25 ? 2u : 6u;
            if (n < step + tail || (n - tail) % step) return false;
            for (std::size_t i = 0; i < n - tail; i += step) {
                if (step == 2) line(v[i], v[i + 1]);
                else cubic(v[i], v[i + 1], v[i + 2], v[i + 3], v[i + 4], v[i + 5]);
            }
            if (op == 24) line(v[n - 2], v[n - 1]);
            if (op == 25) cubic(v[n - 6], v[n - 5], v[n - 4], v[n - 3], v[n - 2], v[n - 1]);
            return true;
        }
        if (n < 4 || n % 4 > 1) return false;
        if (op == 26 || op == 27) {
            for (std::size_t i = n % 4; i < n; i += 4) {
                const auto initial = i == 1 ? v[0] : 0.;
                if (op == 26) cubic(initial, v[i], v[i + 1], v[i + 2], 0, v[i + 3]);
                else cubic(v[i], initial, v[i + 1], v[i + 2], v[i + 3], 0);
            }
        } else {
            bool vertical = op == 30;
            for (std::size_t i = 0; i + 3 < n; i += 4) {
                const auto last = i + 5 == n ? v[i + 4] : 0.;
                if (vertical) cubic(0, v[i], v[i + 1], v[i + 2], v[i + 3], last);
                else cubic(v[i], 0, v[i + 1], v[i + 2], last, v[i + 3]);
                vertical = !vertical;
            }
        }
        return true;
    }

    bool flex(unsigned op) {
        const auto n = stack.size();
        const auto *v = stack.data();
        switch (op) {
        case 34:
            if (n != 7) return false;
            cubic(v[0], 0, v[1], v[2], v[3], 0);
            cubic(v[4], 0, v[5], -v[2], v[6], 0);
            return true;
        case 35:
            if (n != 13) return false;
            cubic(v[0], v[1], v[2], v[3], v[4], v[5]);
            cubic(v[6], v[7], v[8], v[9], v[10], v[11]);
            return true;
        case 36:
            if (n != 9) return false;
            cubic(v[0], v[1], v[2], v[3], v[4], 0);
            cubic(v[5], 0, v[6], v[7], v[8], -v[1] - v[3] - v[7]);
            return true;
        case 37: {
            if (n != 11) return false;
            const auto dx = v[0] + v[2] + v[4] + v[6] + v[8];
            const auto dy = v[1] + v[3] + v[5] + v[7] + v[9];
            const bool horizontal = std::abs(dx) > std::abs(dy);
            cubic(v[0], v[1], v[2], v[3], v[4], v[5]);
            cubic(v[6], v[7], v[8], v[9], horizontal ? v[10] : -dx, horizontal ? -dy : v[10]);
            return true;
        }
        default: return false;
        }
    }

    bool run(Bytes bytes, unsigned depth = 0) {
        if (depth > 10) return false;
        Reader reader{bytes};
        while (reader.remaining()) {
            if (!budget-- || outline.edges.size() > 65536) return false;
            const auto code = bytes[reader.offset++];
            if (code >= 32 || code == 28) {
                double value;
                if (stack.size() == 513 || !operand(reader, code, false, value)) return false;
                stack.push_back(value);
                continue;
            }
            const auto n = stack.size();
            switch (code) {
            case 1: case 3: case 18: case 23: case 19: case 20:
                if (n % 2 || stems + n / 2 > 96) return false;
                stems += unsigned(n / 2);
                if (code == 19 || code == 20) {
                    const auto maskLength = (stems + 7) / 8;
                    if (maskLength > reader.remaining()) return false;
                    reader.offset += maskLength;
                }
                break;
            case 4: case 21: case 22:
                if (n != (code == 21 ? 2u : 1u)) return false;
                outline.move(offset(code == 4 ? 0 : stack.front(), code == 22 ? 0 : stack.back()));
                hasDrawn = true;
                break;
            case 5:
                if (!hasDrawn || !n || n % 2) return false;
                for (std::size_t i = 0; i < n; i += 2) line(stack[i], stack[i + 1]);
                break;
            case 6: case 7:
                if (!hasDrawn || !n) return false;
                for (std::size_t i = 0; i < n; ++i) {
                    const bool horizontal = (code == 6) == (i % 2 == 0);
                    line(horizontal ? stack[i] : 0, horizontal ? 0 : stack[i]);
                }
                break;
            case 8: case 24: case 25: case 26: case 27: case 30: case 31:
                if (!hasDrawn || !curve(code)) return false;
                break;
            case 10: case 29:
                if (!subroutine(code == 10 ? dictionary.subroutines : font.globalSubroutines, depth)) return false;
                continue;
            case 11: return depth && !reader.remaining();
            case 12: {
                std::uint32_t op;
                if (!hasDrawn || !reader.read(1, op) || !flex(op)) return false;
                break;
            }
            case 15:
                if (hasBlend || n != 1 || !integer(stack.front(), variationIndex) ||
                    variationIndex >= font.variationData.size()) return false;
                break;
            case 16:
                if (!blend()) return false;
                continue;
            default: return false;
            }
            stack.clear();
        }
        return depth != 0 || stack.empty();
    }
};

bool Cff2Outline::prepare(FT_Face face, unsigned glyph, const OutlinePlacement &placement, Outline &outline) {
    if (!ready || glyph >= glyphs.size() || !select(face)) return false;
    const auto &dictionary = dictionaries[glyphDictionaries.empty() ? 0 : glyphDictionaries[glyph]];
    CharString program{*this, dictionary, placement, outline, dictionary.variationData};
    if (!program.run(glyphs.entry(bytes, glyph))) return false;
    outline.close();
    return true;
}

} // namespace contour_scan::detail
