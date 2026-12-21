#pragma once

#include <cstdint>
#include <string_view>

namespace QzssDcr
{
inline constexpr uint64_t FNV_OFFSET = 14695981039346656037ULL;
inline constexpr uint64_t FNV_PRIME = 1099511628211ULL;
inline constexpr std::string_view REPORT_ID_PREFIX = " [QZSS ID=";
inline constexpr size_t REPORT_ID_HEX_DIGITS = 12;
inline constexpr size_t REPORT_ID_SUFFIX_SIZE = REPORT_ID_PREFIX.size() + REPORT_ID_HEX_DIGITS + 1;

inline uint64_t reportId(const uint8_t *frame)
{
    uint64_t hash = FNV_OFFSET;
    const auto add = [&hash](uint8_t byte) { hash = (hash ^ byte) * FNV_PRIME; };
    const bool dcx = (frame[1] >> 2) == 44;
    // MT44's SD field describes the satellites, rather than the alert.
    add(dcx ? frame[1] & 0xfc : frame[1]);
    for (unsigned i = dcx ? 3 : 2; i < 27; ++i)
        add(frame[i]);
    add(frame[27] & 0xf0);
    return hash >> 16;
}

inline constexpr uint16_t reportVisibleId(uint64_t id)
{
    return static_cast<uint16_t>(id >> 32);
}

struct ChatPart {
    std::string_view text;
    uint8_t number = 1;
    uint8_t total = 1;
    bool dcx = false;
    uint64_t id = 0;
    bool hasId = false;
    uint16_t visibleId = 0;
    bool hasVisibleId = false;
};

inline bool appendReportId(char *text, size_t capacity, uint16_t &length, uint64_t id)
{
    if (length + REPORT_ID_SUFFIX_SIZE >= capacity)
        return false;

    constexpr char hex[] = "0123456789ABCDEF";
    auto *suffix = text + length;
    REPORT_ID_PREFIX.copy(suffix, REPORT_ID_PREFIX.size());
    auto *digits = suffix + REPORT_ID_PREFIX.size();
    for (size_t i = REPORT_ID_HEX_DIGITS; i > 0; --i) {
        digits[i - 1] = hex[id & 0xf];
        id >>= 4;
    }
    digits[REPORT_ID_HEX_DIGITS] = ']';
    length += REPORT_ID_SUFFIX_SIZE;
    text[length] = '\0';
    return true;
}

inline bool parseReportId(std::string_view &text, uint64_t &id)
{
    if (text.size() < REPORT_ID_SUFFIX_SIZE || text.back() != ']')
        return false;
    const auto suffix = text.substr(text.size() - REPORT_ID_SUFFIX_SIZE);
    if (suffix.substr(0, REPORT_ID_PREFIX.size()) != REPORT_ID_PREFIX)
        return false;

    uint64_t parsed = 0;
    for (char digit : suffix.substr(REPORT_ID_PREFIX.size(), REPORT_ID_HEX_DIGITS)) {
        if (digit >= '0' && digit <= '9')
            parsed = (parsed << 4) | (digit - '0');
        else if (digit >= 'A' && digit <= 'F')
            parsed = (parsed << 4) | (digit - 'A' + 10);
        else
            return false;
    }
    id = parsed;
    text.remove_suffix(REPORT_ID_SUFFIX_SIZE);
    return true;
}

inline bool isCurrentDcrHeader(std::string_view header)
{
    constexpr std::string_view prefixes[] = {"【未使用】 ", "【最優先】 ",     "【優先】 ",     "【通常】 ",
                                             "【予約】 ",   "【訓練・試験】 ", "【訓練/試験】 "};
    for (auto prefix : prefixes) {
        if (header.starts_with(prefix))
            return true;
    }
    return false;
}

inline bool isCurrentDcxHeader(std::string_view header)
{
    constexpr std::string_view prefixes[] = {"【試験】", "【警報】", "【更新】", "【解除】", "【避難解除】", "【誤報取消】"};
    for (auto prefix : prefixes) {
        if (header.starts_with(prefix))
            return true;
    }
    return false;
}

inline bool isVisiblePartMarkerPrefix(std::string_view line)
{
    if (line.size() < 6 || (line.front() != '[' && line.front() != '(') || line[5] != ' ')
        return false;
    for (size_t i = 1; i < 5; ++i) {
        if (!((line[i] >= '0' && line[i] <= '9') || (line[i] >= 'A' && line[i] <= 'F')))
            return false;
    }
    return true;
}

inline bool parseVisiblePartMarker(std::string_view line, uint8_t maxParts, uint16_t &id, uint8_t &number, uint8_t &total,
                                   bool allowTrailing = false)
{
    if (line.size() < 10 || !isVisiblePartMarkerPrefix(line))
        return false;
    const char closing = line.front() == '[' ? ']' : ')';
    uint16_t visibleId = 0;
    for (size_t i = 1; i < 5; ++i) {
        const unsigned digit = line[i] <= '9' ? line[i] - '0' : line[i] - 'A' + 10;
        visibleId = static_cast<uint16_t>((visibleId << 4) | digit);
    }
    size_t field = 6;
    const auto readNumber = [&](uint8_t &value) {
        unsigned parsed = 0;
        const size_t start = field;
        while (field < line.size() && line[field] >= '0' && line[field] <= '9') {
            parsed = parsed * 10 + static_cast<unsigned>(line[field++] - '0');
            if (parsed > maxParts)
                return false;
        }
        value = static_cast<uint8_t>(parsed);
        return field != start && value != 0;
    };
    if (!readNumber(number) || field >= line.size() || line[field++] != '/' || !readNumber(total) || field >= line.size() ||
        line[field] != closing || (!allowTrailing && field + 1 != line.size()) || total < 2 || number > total)
        return false;
    id = visibleId;
    return true;
}

inline bool parseChatPart(std::string_view text, uint8_t maxParts, ChatPart &part)
{
    const auto lineEnd = text.find('\n');
    if (lineEnd == text.npos || text.find('\0') != text.npos)
        return false;
    const auto header = text.substr(0, lineEnd);
    const auto type = header.substr(0, 3);
    const bool summaryDcr = header.starts_with("災危通報（DCR）");
    const bool summaryDcx = header.starts_with("災危通報（DCX）");
    const bool azarashiDcr = header.starts_with("防災気象情報(");
    const bool azarashiDcx = header.starts_with("### DCX Message - ");
    const bool legacyDcr = type == "DCR" && (header.size() == 3 || header[3] == ' ');
    const bool legacyDcx = type == "DCX" && (header.size() == 3 || header[3] == ' ');
    const bool continuation = isVisiblePartMarkerPrefix(header);
    const bool meshtasticDcr = isCurrentDcrHeader(header) || header.starts_with("【訓練】 ") ||
                               (header.size() >= 6 && header[2] == '/' && header[5] == ' ');
    const bool meshtasticDcx = isCurrentDcxHeader(header) || header.starts_with("[警報]") || header.starts_with("[更新]") ||
                               header.starts_with("[解除]") || header.starts_with("[避難解除]") ||
                               header.starts_with("[誤報取消]") || header.starts_with("[状態不明]");
    if (!summaryDcr && !summaryDcx && !azarashiDcr && !azarashiDcx && !legacyDcr && !legacyDcx && !meshtasticDcr &&
        !meshtasticDcx && !continuation)
        return false;

    part = {text, 1, 1, summaryDcx || azarashiDcx || legacyDcx || meshtasticDcx, 0, false};
    const size_t marker = (summaryDcr || summaryDcx || azarashiDcr || azarashiDcx) ? header.rfind(" (") : 3;
    if (marker != header.npos && header.substr(marker, 2) == " (") {
        size_t field = marker + 2;
        const auto readNumber = [&](uint8_t &value) {
            unsigned number = 0;
            while (field < header.size() && header[field] >= '0' && header[field] <= '9') {
                number = number * 10 + (header[field++] - '0');
                if (number > maxParts)
                    return false;
            }
            value = number;
            return value != 0;
        };
        if (!readNumber(part.number) || field >= header.size() || header[field++] != '/' || !readNumber(part.total) ||
            field >= header.size() || header[field++] != ')' || (field < header.size() && header[field] != ' ') ||
            part.total < 2 || part.number > part.total)
            return false;
    }

    std::string_view markerLine;
    if (continuation) {
        markerLine = header;
    } else {
        const size_t markerStart = text.find("\n\n");
        if (markerStart != text.npos) {
            const size_t start = markerStart + 2;
            const auto candidate = text.substr(start, text.find('\n', start) - start);
            if (isVisiblePartMarkerPrefix(candidate))
                markerLine = candidate;
        }
    }
    if (!markerLine.empty()) {
        if (!parseVisiblePartMarker(markerLine, maxParts, part.visibleId, part.number, part.total))
            return false;
        part.hasVisibleId = true;
    }
    if (continuation && (!part.hasVisibleId || part.number == 1))
        return false;
    if (!continuation && part.hasVisibleId && part.number != 1)
        return false;

    if (part.number == part.total)
        part.hasId = parseReportId(part.text, part.id);
    return true;
}
} // namespace QzssDcr
