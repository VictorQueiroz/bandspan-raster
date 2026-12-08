#pragma once

#include "font.hpp"
#include "joining-scripts.hpp"

#include <ft2build.h>
#include FT_TRUETYPE_TABLES_H

#include <algorithm>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace contour_scan::detail {

inline std::vector<FT_Byte> blendTable(FT_Face face, FT_ULong tag) {
    FT_ULong length = 0;
    if (FT_Load_Sfnt_Table(face, tag, 0, nullptr, &length) || !length || length > maxFontBytes)
        return {};
    std::vector<FT_Byte> bytes(length);
    if (FT_Load_Sfnt_Table(face, tag, 0, bytes.data(), &length))
        return {};
    return bytes;
}

inline unsigned blendU16(const FT_Byte *bytes) {
    return unsigned(bytes[0]) << 8 | bytes[1];
}

inline std::uint32_t blendU32(const FT_Byte *bytes) {
    return std::uint32_t(blendU16(bytes)) << 16 | blendU16(bytes + 2);
}

inline bool isConnectedLanguageTag(std::string_view tag) {
    using namespace std::string_view_literals;
    const auto first = tag.find_first_not_of(" \t\r\n"sv);
    if (first == tag.npos)
        return false;
    tag = tag.substr(first, tag.find_last_not_of(" \t\r\n"sv) - first + 1);
    if (tag.size() > 63)
        return false;
    std::string lower(tag);
    for (auto &ch : lower) {
        if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
    }
    std::string_view parts(lower);
    const auto language = parts.substr(0, parts.find('-'));
    if (language.size() == 4)
        return std::ranges::binary_search(joiningScripts, language);
    for (auto offset = parts.find('-'); offset != parts.npos; offset = parts.find('-')) {
        parts.remove_prefix(offset + 1);
        const auto part = parts.substr(0, parts.find('-'));
        if (part.size() == 1)
            break;
        if (part.size() == 4 && std::ranges::all_of(part, [](char ch) { return ch >= 'a' && ch <= 'z'; }))
            return std::ranges::binary_search(joiningScripts, part);
    }
    return std::ranges::binary_search(joiningLanguages, language);
}

inline bool hasConnectedDesignLanguage(FT_Face face) {
    const auto meta = blendTable(face, FT_MAKE_TAG('m', 'e', 't', 'a'));
    if (meta.size() < 16 || blendU32(meta.data()) != 1)
        return false;
    const auto count = blendU32(meta.data() + 12);
    if (count > (meta.size() - 16) / 12)
        return false;
    for (std::size_t i = 0; i < count; ++i) {
        const auto *record = meta.data() + 16 + 12 * i;
        if (blendU32(record) != FT_MAKE_TAG('d', 'l', 'n', 'g'))
            continue;
        const auto offset = blendU32(record + 4);
        const auto length = blendU32(record + 8);
        if (offset > meta.size() || length > meta.size() - offset)
            return false;
        std::string_view tags(reinterpret_cast<const char *>(meta.data() + offset), length);
        while (!tags.empty()) {
            const auto comma = tags.find(',');
            if (isConnectedLanguageTag(tags.substr(0, comma)))
                return true;
            if (comma == tags.npos)
                break;
            tags.remove_prefix(comma + 1);
        }
        break;
    }
    return false;
}

inline bool hasCursiveAttachment(FT_Face face) {
    const auto gpos = blendTable(face, FT_MAKE_TAG('G', 'P', 'O', 'S'));
    if (gpos.size() < 10 || blendU16(gpos.data()) != 1)
        return false;
    const auto offset = blendU16(gpos.data() + 6);
    if (offset < 10 || offset > gpos.size() - 2)
        return false;
    const auto count = blendU16(gpos.data() + offset);
    if (count > (gpos.size() - offset - 2) / 6)
        return false;
    for (std::size_t i = 0; i < count; ++i) {
        if (blendU32(gpos.data() + offset + 2 + 6 * i) == FT_MAKE_TAG('c', 'u', 'r', 's'))
            return true;
    }
    return false;
}

inline bool supportsConnectedLanguage(FT_Face face) {
    if (hasConnectedDesignLanguage(face))
        return true;
    // Use the character map, including symbols shared with a joining script.
    constexpr std::pair<FT_ULong, FT_ULong> ranges[] = {
        {0x0600, 0x06ff}, {0x0750, 0x077f}, {0x0700, 0x074f}, {0x07c0, 0x07ff},
        {0x0900, 0x097f}, {0x0980, 0x09ff}, {0x0a00, 0x0a7f}, {0x1800, 0x18af},
        {0xa840, 0xa87f},
    };
    for (const auto &[first, last] : ranges) {
        FT_UInt glyph{};
        const auto codePoint = FT_Get_Next_Char(face, first - 1, &glyph);
        if (glyph && codePoint <= last)
            return true;
    }
    return hasCursiveAttachment(face);
}

} // namespace contour_scan::detail
