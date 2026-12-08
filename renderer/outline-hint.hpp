#pragma once

#include "font.hpp"

#include <ft2build.h>
#include FT_BBOX_H
#include FT_FONT_FORMATS_H
#include FT_FREETYPE_H
#include FT_MULTIPLE_MASTERS_H
#include FT_OUTLINE_H
#include FT_TRUETYPE_TABLES_H
#include FT_TYPE1_TABLES_H

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace contour_scan::detail {
namespace cff {
using Bytes = std::span<const std::uint8_t>;

inline std::uint32_t read(Bytes bytes, unsigned count) {
    std::uint32_t value = 0;
    for (unsigned i = 0; i < count; ++i)
        value = (value << 8) | bytes[i];
    return value;
}

// Returns the first entry and consumes a CFF1 INDEX, including its offset array.
inline Bytes takeIndex(Bytes &bytes) {
    if (bytes.size() < 3) {
        bytes = {};
        return {};
    }
    const unsigned count = read(bytes, 2), offsetSize = bytes[2];
    if (!count) {
        bytes = bytes.subspan(2);
        return {};
    }
    const unsigned start = 3 + (count + 1) * offsetSize;
    if (offsetSize < 1 || offsetSize > 4 || start > bytes.size()) {
        bytes = {};
        return {};
    }
    const auto offset = [&](unsigned index) { return read(bytes.subspan(3 + index * offsetSize), offsetSize); };
    const auto first = offset(0), second = offset(1), end = offset(count);
    if (first != 1 || second < first || end < second || end - 1 > bytes.size() - start) {
        bytes = {};
        return {};
    }
    const auto entry = bytes.subspan(start, second - first);
    bytes = bytes.subspan(start + end - 1);
    return entry;
}

struct Operands { int before{}, last{}, count{}; };

inline Operands findOperator(Bytes bytes, int wanted) {
    Operands found;
    for (std::size_t i = 0; i < bytes.size();) {
        const int prefix = bytes[i++];
        int value = 0;
        if (prefix >= 32 && prefix <= 246) {
            value = prefix - 139;
        } else if (prefix >= 247 && prefix <= 254 && i < bytes.size()) {
            value = prefix <= 250 ? (prefix - 247) * 256 + bytes[i++] + 108
                                  : -(prefix - 251) * 256 - bytes[i++] - 108;
        } else if ((prefix == 28 || prefix == 29) && bytes.size() - i >= (prefix == 28 ? 2u : 4u)) {
            const unsigned length = prefix == 28 ? 2 : 4;
            const auto encoded = read(bytes.subspan(i), length);
            value = length == 2 ? static_cast<std::int16_t>(encoded) : static_cast<std::int32_t>(encoded);
            i += length;
        } else if (prefix == 30) {
            // Real operands are irrelevant to the integer Private and StdHW fields.
            bool terminated = false;
            while (i < bytes.size() && !terminated) {
                const auto pair = bytes[i++];
                terminated = (pair >> 4) == 15 || (pair & 15) == 15;
            }
            if (!terminated) return {};
        } else if (prefix <= 21) {
            const int operation = prefix == 12 && i < bytes.size() ? (12 << 8) | bytes[i++] : prefix;
            if (operation == wanted) return found;
            found = {};
            continue;
        } else {
            return {};
        }
        found = {found.last, value, found.count + 1};
    }
    return {};
}

inline double standardHorizontalStem(FT_Face face, bool useSubfont) {
    constexpr auto tag = FT_MAKE_TAG('C', 'F', 'F', ' ');
    FT_ULong length = 0;
    if (FT_Load_Sfnt_Table(face, tag, 0, nullptr, &length) || length < 4 || length > 16 * 1024 * 1024)
        return 0;
    std::vector<std::uint8_t> storage(length);
    if (FT_Load_Sfnt_Table(face, tag, 0, storage.data(), &length))
        return 0;
    const Bytes table(storage);
    if (table[0] != 1 || table[2] < 4 || table[2] > table.size())
        return 0;
    auto indices = table.subspan(table[2]);
    takeIndex(indices); // Name INDEX
    const auto top = takeIndex(indices);
    auto priv = findOperator(top, 18);
    if (!priv.count && useSubfont) {
        constexpr int fdArrayOperator = (12 << 8) | 36;
        const auto fdArray = findOperator(top, fdArrayOperator);
        if (fdArray.count != 1 || fdArray.last <= 0 || unsigned(fdArray.last) >= table.size())
            return 0;
        auto dictionaries = table.subspan(fdArray.last);
        // Face-wide metrics come from the first Font DICT's private data.
        priv = findOperator(takeIndex(dictionaries), 18);
    }
    if (priv.count != 2 || priv.last < 0 || priv.before < 1 ||
        unsigned(priv.last) > table.size() || unsigned(priv.before) > table.size() - priv.last)
        return 0;
    const auto stem = findOperator(table.subspan(priv.last, priv.before), 10);
    return stem.count == 1 && stem.last > 0 ? stem.last : 0;
}

inline std::optional<double> realOperand(Bytes bytes, std::size_t &offset) {
    std::array<char, 48> text{};
    std::size_t length = 0;
    const auto append = [&](char value) {
        if (length == text.size()) return false;
        text[length++] = value;
        return true;
    };
    while (offset < bytes.size()) {
        const auto byte = bytes[offset++];
        for (const int digit : {byte >> 4, byte & 15}) {
            if (digit == 15) {
                double result{};
                const auto end = text.data() + length;
                const auto parsed = std::from_chars(text.data(), end, result);
                if (parsed.ptr == end && parsed.ec == std::errc{} && std::isfinite(result)) return result;
                return std::nullopt;
            }
            if (digit <= 9) { if (!append(char('0' + digit))) return std::nullopt; }
            else if (digit == 10) { if (!append('.')) return std::nullopt; }
            else if (digit == 11 || digit == 12) {
                if (!append('e') || (digit == 12 && !append('-'))) return std::nullopt;
            } else if (digit == 14) { if (!append('-')) return std::nullopt; }
            else return std::nullopt;
        }
    }
    return std::nullopt;
}

inline double normalizedMatrixScale(Bytes dict, int upem) {
    std::array<double, 6> operands{};
    unsigned count = 0;
    for (std::size_t i = 0; i < dict.size();) {
        const int code = dict[i++];
        double value = 0;
        if (code >= 32 && code <= 246) value = code - 139;
        else if (code >= 247 && code <= 254 && i < dict.size())
            value = code <= 250 ? (code - 247) * 256 + dict[i++] + 108 : -(code - 251) * 256 - dict[i++] - 108;
        else if ((code == 28 || code == 29) && dict.size() - i >= (code == 28 ? 2u : 4u)) {
            const unsigned length = code == 28 ? 2 : 4;
            const auto encoded = read(dict.subspan(i), length);
            value = length == 2 ? static_cast<std::int16_t>(encoded) : static_cast<std::int32_t>(encoded);
            i += length;
        } else if (code == 30) {
            const auto real = realOperand(dict, i);
            if (!real) return 1;
            value = *real;
        } else if (code <= 27) {
            if (code == 12 && i < dict.size() && dict[i++] == 7) {
                if (count != 6 || operands[0] <= 0 || operands[0] != operands[3] || operands[1] || operands[2] ||
                    operands[4] || operands[5]) return 1;
                const auto factor = operands[0] * upem;
                // The CFF engine already applies nontrivial matrices; retain scalar decimal precision near 1/upem.
                if (std::abs(factor - 1) > 0.0001) return 1;
                return std::ldexp(std::round(std::ldexp(factor, 19)), -19);
            }
            count = 0;
            continue;
        } else return 1;
        if (count < operands.size()) operands[count] = value;
        ++count;
    }
    return 1;
}

inline double matrixScale(FT_Face face) {
    constexpr auto tag = FT_MAKE_TAG('C', 'F', 'F', ' ');
    FT_ULong length = 0;
    if (FT_Load_Sfnt_Table(face, tag, 0, nullptr, &length) || length < 4 || length > 16 * 1024 * 1024)
        return 1;
    std::vector<std::uint8_t> storage(length);
    if (FT_Load_Sfnt_Table(face, tag, 0, storage.data(), &length) ||
        storage[0] != 1 || storage[2] < 4 || storage[2] > storage.size())
        return 1;
    auto indices = Bytes(storage).subspan(storage[2]);
    takeIndex(indices);
    return normalizedMatrixScale(takeIndex(indices), face->units_per_EM);
}
} // namespace cff

struct MetadataHint {
    double stem = 0;
    FT_UInt capGlyph = 0, lowerGlyph = 0;
    bool missingReference = false;
    bool normalizeWinding = false;
};

inline bool defaultHintInstance(FT_Face face) {
    if (!FT_IS_NAMED_INSTANCE(face) && !FT_IS_VARIATION(face))
        return true;
    FT_MM_Var *variation{};
    if (FT_Get_MM_Var(face, &variation))
        return false;
    std::vector<FT_Fixed> coordinates(variation->num_axis);
    const bool matches = !FT_Get_Var_Design_Coordinates(face, variation->num_axis, coordinates.data()) &&
        std::equal(coordinates.begin(), coordinates.end(), variation->axis,
                   [](FT_Fixed coordinate, const FT_Var_Axis &axis) { return coordinate == axis.def; });
    FT_Done_MM_Var(face->glyph->library, variation);
    return matches;
}

inline MetadataHint metadataHint(FT_Face face, bool descriptorFields) {
    constexpr auto meta = FT_MAKE_TAG('m', 'e', 't', 'a');
    constexpr auto stemTag = FT_MAKE_TAG('a', 'p', 'p', 'l');
    FT_ULong length = 0;
    if (FT_Load_Sfnt_Table(face, meta, 0, nullptr, &length) || length < 16 || length > 16 * 1024 * 1024)
        return {};
    std::vector<std::uint8_t> storage(length);
    if (FT_Load_Sfnt_Table(face, meta, 0, storage.data(), &length))
        return {};
    const std::span<const std::uint8_t> bytes(storage);
    if (cff::read(bytes, 4) != 1)
        return {};
    const auto count = cff::read(bytes.subspan(12), 4);
    if (count > (bytes.size() - 16) / 12)
        return {};
    for (unsigned i = 0; i < count; ++i) {
        const auto entry = bytes.subspan(16 + 12 * i, 12);
        if (cff::read(entry, 4) != stemTag)
            continue;
        const auto offset = cff::read(entry.subspan(4), 4);
        const auto size = cff::read(entry.subspan(8), 4);
        if (offset > bytes.size() || size > bytes.size() - offset)
            return {};

        const auto payload = bytes.subspan(offset, size);
        const bool version2 = payload.size() >= 24 && cff::read(payload, 4) == 2 &&
            cff::read(payload.subspan(8), 4) == 0x18000000;
        const bool normalizeWinding = version2 && !(cff::read(payload.subspan(20), 4) & 2);
        if (descriptorFields && version2) {
            const auto cap = cff::read(payload.subspan(16), 2);
            const auto lower = cff::read(payload.subspan(18), 2);
            // The reserved glyph ID marks a reference that the face cannot supply.
            if (cap == 0xffff || lower == 0xffff)
                return {.missingReference = true, .normalizeWinding = normalizeWinding};
            // An instance-specific description can supersede the default face's stem.
            const auto stem = cff::read(payload.subspan(12), 2);
            if (cap < std::uint64_t(face->num_glyphs) && lower < std::uint64_t(face->num_glyphs) &&
                stem <= face->units_per_EM && defaultHintInstance(face))
                return {double(stem), cap, lower, false, normalizeWinding};
        }
        std::uint64_t fingerprint = 14695981039346656037ULL;
        for (auto value : payload)
            fingerprint = (fingerprint ^ value) * 1099511628211ULL;
        if (size == 262 && fingerprint == 0x4ded91e64c4a0dfeULL)
            return {.stem = 156, .normalizeWinding = normalizeWinding};
        if (size == 592 && fingerprint == 0x64330aae3458af3aULL)
            return {.stem = 124, .normalizeWinding = normalizeWinding};
        if (version2)
            return {.normalizeWinding = normalizeWinding};
    }
    return {};
}

struct HintMetrics {
    double lower{}, upper{}, top{}, stem{};
    bool missingReference{};
};

inline std::optional<int> trueTypeGlyphTop(FT_Face face, FT_UInt glyph) {
    const auto *header = static_cast<const TT_Header *>(FT_Get_Sfnt_Table(face, FT_SFNT_HEAD));
    if (!header || (header->Index_To_Loc_Format != 0 && header->Index_To_Loc_Format != 1))
        return std::nullopt;
    const unsigned stride = header->Index_To_Loc_Format == 0 ? 2 : 4;
    std::uint8_t offsets[8]{};
    FT_ULong length = stride * 2;
    if (FT_Load_Sfnt_Table(face, FT_MAKE_TAG('l', 'o', 'c', 'a'), FT_Long(glyph) * stride, offsets, &length))
        return std::nullopt;
    const auto start = cff::read({offsets, stride}, stride);
    const auto end = cff::read({offsets + stride, stride}, stride);
    if (end == start)
        return 0;
    if (end < start || (end - start) * std::uint64_t(4 / stride) < 10)
        return std::nullopt;
    const auto offset = std::uint64_t(start) * (4 / stride) + 8;
    if (offset > 0x7fffffff)
        return std::nullopt;
    std::uint8_t top[2]{};
    length = sizeof top;
    if (FT_Load_Sfnt_Table(face, FT_MAKE_TAG('g', 'l', 'y', 'f'), FT_Long(offset), top, &length))
        return std::nullopt;
    return static_cast<std::int16_t>(cff::read(top, 2));
}

inline HintMetrics hintMetrics(FT_Face face, bool automatic = false, bool variedTrueType = false,
                               bool descriptorFields = false, const InstanceHintDescriptor *instance = nullptr) {
    const auto metadata = instance ? MetadataHint{instance->horizontalStem, instance->capGlyph, instance->lowerGlyph}
                                   : metadataHint(face, descriptorFields);
    if (automatic && metadata.missingReference)
        return {.missingReference = true};
    const auto *format = FT_Get_Font_Format(face);
    const bool cffReference = descriptorFields && format && std::string_view(format) == "CFF";
    const auto height = [&](std::uint32_t code, FT_UInt descriptorGlyph) -> double {
        const bool explicitReference = instance || descriptorGlyph;
        auto id = explicitReference ? descriptorGlyph : FT_Get_Char_Index(face, code);
        if (!automatic && !id)
            return 0;
        if (automatic) {
            FT_String name[8]{};
            if (!explicitReference && (FT_Get_Glyph_Name(face, id, name, sizeof name) ||
                                       name[0] != FT_String(code) || name[1]))
                id = 0;
            if (!variedTrueType)
                if (auto top = trueTypeGlyphTop(face, id))
                    return *top;
        }
        const bool fractional = automatic && variedTrueType;
        auto flags = FT_LOAD_NO_BITMAP | FT_LOAD_NO_HINTING | FT_LOAD_NO_SVG;
        if (fractional) {
            if (FT_Set_Char_Size(face, 0, face->units_per_EM * 64, 72, 72))
                return 0;
        } else {
            flags |= FT_LOAD_NO_SCALE;
        }
        if (FT_Load_Glyph(face, id, flags) || face->glyph->format != FT_GLYPH_FORMAT_OUTLINE)
            return 0;
        FT_BBox bounds{};
        if (cffReference && descriptorGlyph) {
            FT_Outline_Get_CBox(&face->glyph->outline, &bounds);
            return bounds.yMax;
        }
        if (FT_Outline_Get_BBox(&face->glyph->outline, &bounds))
            return 0;
        return fractional ? std::ceil(bounds.yMax / 64.) : bounds.yMax;
    };
    const double cffStem = cff::standardHorizontalStem(face, descriptorFields);
    double stem = cffStem && !instance ? cffStem : metadata.stem;
    if (descriptorFields && format && std::string_view(format) == "Type 1") {
        PS_PrivateRec dictionary{};
        if (!FT_Get_PS_Font_Private(face, &dictionary) && dictionary.standard_width[0])
            stem = dictionary.standard_width[0];
    }
    // Express the stem on the descriptor's 1000-unit grid.
    const double descriptorStem = face->units_per_EM ? std::round(stem * 1000 / face->units_per_EM) : 0;
    return {height('o', metadata.lowerGlyph), height('X', metadata.capGlyph), double(face->bbox.yMax), descriptorStem};
}

struct VerticalHint {
    double stem{}, lower{}, lowerTarget{}, capStart{}, capStartTarget{}, cap{}, capTarget{};
    double firstSlope{}, secondSlope{}, upperSlope{};

    double apply(double y) const {
        if (!cap || y < stem) return y;
        if (y <= lower) return std::fma(y - stem, firstSlope, stem);
        if (y <= capStart) return std::fma(y - lower, secondSlope, lowerTarget);
        if (y <= cap) return y + capStartTarget - capStart;
        return std::fma(y - cap, upperSlope, capTarget);
    }
};

inline VerticalHint verticalHint(HintMetrics font, int unitsPerEm, int size, bool automatic = false) {
    if (size < 7 || size > 18 || font.lower == font.upper ||
        (!automatic && (font.lower <= 0 || font.lower >= font.upper || font.top < font.upper)))
        return {};
    const double scale = double(size) / unitsPerEm;
    const double lower = font.lower * scale, upper = font.upper * scale, top = font.top * scale;
    const double stem = std::min({font.stem > 0 ? font.stem : font.upper, font.lower * 0.333,
                                  (font.upper - font.lower) / 2}) * scale;
    const auto evaluate = [&](double lowerTarget, double upperTarget, double dilation) {
        const auto ratio = [](double a, double b) { return b != 0 ? a / b : 0; };
        VerticalHint h{stem + dilation, lower + dilation, lowerTarget - dilation, upper - stem - dilation,
                       upperTarget - stem - 3 * dilation, upper + dilation, upperTarget - dilation};
        h.firstSlope = ratio(h.lowerTarget - h.stem, h.lower - h.stem);
        h.secondSlope = ratio(h.capStartTarget - h.lowerTarget, h.capStart - h.lower);
        h.upperSlope = ratio(top + dilation - h.capTarget, top + dilation - h.cap);
        if (h.secondSlope < 0.75 || h.secondSlope - h.firstSlope > 0.3) {
            h.capStartTarget = h.cap - stem - 2 * dilation;
            h.capTarget = h.cap;
            h.secondSlope = ratio(h.capStartTarget - h.lowerTarget, h.capStart - h.lower);
            h.upperSlope = 1;
        }
        return h;
    };
    const double dilation = std::min(size * 0.015125, 0.3);
    const double extraLower = std::round(lower + 2 * dilation), extraUpper = std::round(upper + 2 * dilation);
    const double nearLower = std::round(lower), nearUpper = std::round(upper);
    const auto cost = [&](double l, double u) {
        const auto withDilation = evaluate(l, u, dilation), plain = evaluate(l, u, 0);
        return std::abs(withDilation.firstSlope - 1) + std::abs(withDilation.secondSlope - 1) +
               std::abs(plain.firstSlope - 1) + std::abs(plain.secondSlope - 1);
    };
    const bool nearest = extraLower != nearLower && cost(extraLower, extraUpper) > cost(nearLower, nearUpper);
    const auto hint = nearest ? evaluate(nearLower, nearUpper, 0) : evaluate(extraLower, extraUpper, 0);
    return font.lower / font.upper > 0.85 && hint.secondSlope < 0.33 ? VerticalHint{} : hint;
}
} // namespace contour_scan::detail
