#pragma once

#include "QzssDcrCodeTables.h"
#include "QzssMessageFormat.h"
#include "QzssReportId.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <iterator>
#include <string>
#include <string_view>
#include <time.h>
#include <utility>
#include <vector>

namespace QzssDcr
{
using DcrCode = QzssDcrCodeTables::Id;

inline constexpr size_t DCR_CHAT_PART_LIMIT = 200;
inline constexpr size_t DCR_CHAT_PART_NUMBER_RESERVE = sizeof("[FFFF 99/99]") - 1;
static_assert(MAX_DECODED_QZSS_MESSAGES <= 99);

struct DcrChatBlock {
    std::string text;
    bool target = false;
    bool instruction = false;
    bool gapBefore = false;
};

class DcrChat
{
  public:
    DcrChat(DecodedQzssMessages &messages, std::string_view header, uint64_t reportId)
        : messages(messages), header(header), visibleId(reportVisibleId(reportId))
    {
        messages.count = 0;
    }

    size_t bodyCapacity() const { return DCR_CHAT_PART_LIMIT - DCR_CHAT_PART_NUMBER_RESERVE - 2; }

    template <typename... Args> bool append(const char *format, Args... args)
    {
        char line[2048];
        const int length = std::snprintf(line, sizeof(line), format, args...);
        return length >= 0 && static_cast<size_t>(length) < sizeof(line) &&
               appendBlock(std::string_view(line, static_cast<size_t>(length)));
    }

    bool appendBlock(std::string_view text, bool target = false, bool instruction = false, bool gapBefore = false)
    {
        if (text.empty())
            return true;
        for (auto &block : blocks) {
            if (block.text == text) {
                block.target |= target;
                block.instruction |= instruction;
                block.gapBefore |= gapBefore;
                return true;
            }
        }
        blocks.push_back({std::string(text), target, instruction, gapBefore});
        return true;
    }

    bool appendTarget(std::string_view text) { return appendBlock(text, true); }
    bool appendInstruction(std::string_view text) { return appendBlock(text, false, true); }

    bool appendText(std::string_view text)
    {
        while (!text.empty()) {
            const size_t end = text.find('\n');
            auto line = text.substr(0, end);
            if (!line.empty() && line.back() == '\r')
                line.remove_suffix(1);
            while (!line.empty() && (line.front() == ' ' || line.front() == '\t'))
                line.remove_prefix(1);
            while (!line.empty() && (line.back() == ' ' || line.back() == '\t'))
                line.remove_suffix(1);
            if (!line.empty() && !appendBlock(line))
                return false;
            if (end == text.npos)
                break;
            text.remove_prefix(end + 1);
        }
        return true;
    }

    bool paragraphBreak() { return true; }
    bool headerBreak() { return true; }

    bool finish()
    {
        std::string complete(header);
        bool previousTarget = false;
        bool previousInstruction = false;
        std::string body;
        for (const auto &block : blocks) {
            if (!body.empty()) {
                const bool paragraph =
                    block.target || previousTarget || block.gapBefore || (previousInstruction && !block.instruction);
                body.append(paragraph ? "\n\n" : "\n");
            }
            body.append(block.text);
            previousTarget = block.target;
            previousInstruction = block.instruction;
        }
        if (!blocks.empty()) {
            complete.append("\n\n");
            complete.append(body);
        }

        const size_t partLimit = std::min(DCR_CHAT_PART_LIMIT, DCR_CHAT_CAPACITY - messages.tailReserve);
        if (complete.size() <= partLimit)
            return storeParts({complete});

        char shortId[5];
        std::snprintf(shortId, sizeof(shortId), "%04X", static_cast<unsigned>(visibleId));
        const std::string id(shortId);
        unsigned numberDigits = 1;
        std::vector<std::string> bodies;
        for (;;) {
            const std::string largest(numberDigits, '9');
            const std::string firstMarker = "[" + id + " 1/" + largest + "]";
            const std::string continuationMarker = "[" + id + " " + largest + "/" + largest + "]";
            const std::string firstPrefix = std::string(header) + "\n\n" + firstMarker + "\n";
            const std::string continuationPrefix = continuationMarker + "\n";
            if (firstPrefix.size() + 4 > partLimit || continuationPrefix.size() + 4 > partLimit)
                return false;
            const size_t firstRoom = partLimit - firstPrefix.size();
            const size_t continuationRoom = partLimit - continuationPrefix.size();

            bodies.clear();
            std::string current;
            previousTarget = false;
            previousInstruction = false;
            std::deque<DcrChatBlock> queue(blocks.begin(), blocks.end());
            while (!queue.empty()) {
                auto item = std::move(queue.front());
                queue.pop_front();
                const size_t room = bodies.empty() ? firstRoom : continuationRoom;
                const bool paragraph =
                    item.target || previousTarget || item.gapBefore || (previousInstruction && !item.instruction);
                const std::string separator = current.empty() ? "" : paragraph ? "\n\n" : "\n";
                const std::string next = current + separator + item.text;
                if (next.size() <= room) {
                    current = next;
                    previousTarget = item.target;
                    previousInstruction = item.instruction;
                } else if (const size_t cut = item.target && current.size() + separator.size() < room
                                                  ? targetRegionSplit(item.text, room - current.size() - separator.size())
                                                  : 0) {
                    bodies.push_back(current + separator + item.text.substr(0, cut));
                    current.clear();
                    item.text.erase(0, cut);
                    queue.push_front(std::move(item));
                    previousTarget = false;
                    previousInstruction = false;
                } else if (!current.empty()) {
                    bodies.push_back(std::move(current));
                    current.clear();
                    previousTarget = false;
                    previousInstruction = false;
                    queue.push_front(std::move(item));
                } else {
                    auto chunks = splitLongBlock(item.text, room, item.target);
                    if (chunks.empty())
                        return false;
                    bodies.push_back(std::move(chunks.front()));
                    if (chunks.size() > 1) {
                        DcrChatBlock remainder = item;
                        remainder.text.clear();
                        const char *separator = item.text.find('\n') != item.text.npos ? "\n" : "";
                        for (size_t i = 1; i < chunks.size(); ++i) {
                            if (!remainder.text.empty())
                                remainder.text.append(separator);
                            remainder.text.append(chunks[i]);
                        }
                        queue.push_front(std::move(remainder));
                    }
                    previousTarget = false;
                    previousInstruction = false;
                }
            }
            if (!current.empty())
                bodies.push_back(std::move(current));
            if (bodies.empty() || bodies.size() > MAX_DECODED_QZSS_MESSAGES)
                return false;
            if (std::to_string(bodies.size()).size() <= numberDigits)
                break;
            ++numberDigits;
        }

        std::vector<std::string> parts;
        parts.reserve(bodies.size());
        for (size_t i = 0; i < bodies.size(); ++i) {
            char marker[24];
            const int length = std::snprintf(marker, sizeof(marker), "[%s %u/%u]\n", id.c_str(), static_cast<unsigned>(i + 1),
                                             static_cast<unsigned>(bodies.size()));
            if (length < 0 || static_cast<size_t>(length) >= sizeof(marker))
                return false;
            std::string part;
            if (!i) {
                part.assign(header);
                part.append("\n\n");
            }
            part.append(marker, static_cast<size_t>(length));
            part.append(bodies[i]);
            if (part.size() > partLimit)
                return false;
            parts.push_back(std::move(part));
        }
        return storeParts(parts);
    }

  private:
    static size_t targetRegionSplit(std::string_view text, size_t room)
    {
        constexpr std::string_view separator = "・";
        size_t cut = 0;
        for (size_t at = text.find(separator); at != text.npos; at = text.find(separator, cut)) {
            const size_t end = at + separator.size();
            if (end > room || end == text.size())
                break;
            cut = end;
        }
        return cut;
    }

    static bool isBoundary(std::string_view character, bool allowNakaguro)
    {
        return character == "／" || character == "　" || character == " " || (allowNakaguro && character == "・");
    }

    static bool isPunctuation(std::string_view character)
    {
        constexpr std::string_view punctuation[] = {"、", "。", "，", "．", "・", "：", "；", "？",
                                                    "！", "）", "」", "』", "】", "〕", "〉", "》"};
        return std::find(std::begin(punctuation), std::end(punctuation), character) != std::end(punctuation);
    }

    static size_t nextCharacter(std::string_view text, size_t at)
    {
        if (at >= text.size())
            return text.size();
        const uint8_t lead = static_cast<uint8_t>(text[at]);
        const size_t length = (lead & 0x80) == 0 ? 1 : (lead & 0xE0) == 0xC0 ? 2 : (lead & 0xF0) == 0xE0 ? 3 : 4;
        return std::min(text.size(), at + length);
    }

    static std::vector<std::string> splitLongBlock(std::string_view text, size_t room, bool target)
    {
        std::vector<std::string> chunks;
        if (text.empty() || !room)
            return chunks;
        if (text.size() <= room) {
            chunks.emplace_back(text);
            return chunks;
        }
        if (text.find('\n') != text.npos) {
            std::string current;
            while (!text.empty()) {
                const size_t end = text.find('\n');
                const auto line = text.substr(0, end);
                const std::string joined = current.empty() ? std::string(line) : current + "\n" + std::string(line);
                if (joined.size() <= room) {
                    current = joined;
                } else {
                    if (!current.empty()) {
                        chunks.push_back(std::move(current));
                        current.clear();
                    }
                    auto lineChunks = splitLongBlock(line, room, target);
                    if (lineChunks.empty())
                        return {};
                    for (size_t i = 0; i + 1 < lineChunks.size(); ++i)
                        chunks.push_back(std::move(lineChunks[i]));
                    current = std::move(lineChunks.back());
                }
                if (end == text.npos)
                    break;
                text.remove_prefix(end + 1);
            }
            if (!current.empty())
                chunks.push_back(std::move(current));
            return chunks;
        }

        const bool allowNakaguro = target || text.starts_with("対象 ") || text.starts_with("震度") || text.starts_with("予報 ");
        while (text.size() > room) {
            size_t at = 0;
            size_t end = 0;
            size_t boundary = 0;
            while (at < text.size()) {
                const size_t next = nextCharacter(text, at);
                if (next > room)
                    break;
                end = next;
                if (isBoundary(text.substr(at, next - at), allowNakaguro))
                    boundary = end;
                at = next;
            }
            size_t cut = boundary ? boundary : end;
            if (!cut)
                return {};
            for (;;) {
                const size_t next = nextCharacter(text, cut);
                if (!isPunctuation(text.substr(cut, next - cut)))
                    break;
                size_t previous = cut - 1;
                while (previous && (static_cast<uint8_t>(text[previous]) & 0xC0) == 0x80)
                    --previous;
                if (!previous)
                    break;
                cut = previous;
            }
            chunks.emplace_back(text.substr(0, cut));
            text.remove_prefix(cut);
        }
        if (!text.empty())
            chunks.emplace_back(text);
        return chunks;
    }

    bool storeParts(const std::vector<std::string> &parts)
    {
        if (parts.empty() || parts.size() > MAX_DECODED_QZSS_MESSAGES)
            return false;
        messages.count = static_cast<uint8_t>(parts.size());
        for (size_t i = 0; i < parts.size(); ++i) {
            if (parts[i].size() >= DCR_CHAT_CAPACITY)
                return false;
            std::memcpy(messages.text[i], parts[i].data(), parts[i].size());
            messages.text[i][parts[i].size()] = '\0';
            messages.length[i] = static_cast<uint16_t>(parts[i].size());
        }
        return true;
    }

    DecodedQzssMessages &messages;
    std::string_view header;
    uint16_t visibleId;
    std::vector<DcrChatBlock> blocks;
};

const char *dcrName(DcrCode table, uint64_t code, const char *fallback);
bool formatDcrJapaneseTime(time_t timestamp, char *output, size_t capacity);
bool formatDcrMessage(const uint8_t *frame, uint64_t reportId, DecodedQzssMessages &messages);
bool formatDcxChatMessage(const uint8_t *frame, uint64_t reportId, DecodedQzssMessages &messages);
} // namespace QzssDcr
