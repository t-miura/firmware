#pragma once

#include "configuration.h"
#include <string>
#include <string_view>
#if defined(HAS_QZSS_DCR)
#include "gps/QzssDcr.h"
#include "gps/QzssReportId.h"
#endif

namespace graphics
{
#if defined(HAS_QZSS_DCR)
inline bool isQzssPartMarker(std::string_view line)
{
    uint16_t id = 0;
    uint8_t number = 0;
    uint8_t total = 0;
    return QzssDcr::parseVisiblePartMarker(line, 99, id, number, total, true);
}

inline bool isQzssPacketHeader(std::string_view line)
{
    constexpr std::string_view prefixes[] = {"【未使用】",     "【最優先】",    "【優先】", "【通常】",     "【予約】",
                                             "【訓練・試験】", "【訓練/試験】", "【試験】", "【避難解除】", "【誤報取消】",
                                             "【解除】",       "【更新】",      "【警報】"};
    for (auto prefix : prefixes) {
        if (line.starts_with(prefix))
            return true;
    }
    return false;
}

inline bool isQzssCompactRegionLine(std::string_view line)
{
    if (line.empty() || isQzssPartMarker(line) || line == "解除" || line.find("、") != line.npos || line.find("。") != line.npos)
        return false;
    constexpr std::string_view prefixes[] = {"☀ ",          "🌊 ",         "🌋 ",
                                             "🌀 ",         "⛄ ",         "🌧 ",
                                             "💨 ",         "🌪 ",         "🏔 ",
                                             "🌫 ",         "🚨 ",         "震源 ",
                                             "規模 ",       "震度",        "長周期地震動階級 ",
                                             "発生 ",       "震源座標 ",   "津波発生可能性 ",
                                             "基準時刻",    "大きさ ",     "強さ ",
                                             "中心気圧 ",   "最大風速 ",   "最大瞬間風速 ",
                                             "台風中心 ",   "重大度 ",     "発生見込み ",
                                             "継続見込み ", "主範囲中心 ", "追加範囲中心 ",
                                             "長半径 "};
    for (auto prefix : prefixes) {
        if (line.starts_with(prefix))
            return false;
    }
    constexpr std::string_view activity = " 活動 ";
    const size_t activityAt = line.rfind(activity);
    if (activityAt != line.npos) {
        const auto time = line.substr(activityAt + activity.size());
        if (time.size() == 11 && time[2] == '/' && time[5] == ' ' && time[8] == ':') {
            bool valid = true;
            for (size_t i = 0; i < time.size(); ++i) {
                if (i != 2 && i != 5 && i != 8 && (time[i] < '0' || time[i] > '9'))
                    valid = false;
            }
            if (valid)
                return false;
        }
    }
    return true;
}
#endif

#if defined(HAS_QZSS_DCR)
#if defined(T_LORA_PAGER)
inline constexpr size_t QZSS_COMPACT_REGION_LINE_CHARACTERS = 23;
#elif defined(T_DECK)
inline constexpr size_t QZSS_COMPACT_REGION_LINE_CHARACTERS = 15;
#else
inline constexpr size_t QZSS_COMPACT_REGION_LINE_CHARACTERS = 16;
#endif

inline size_t qzssCompactCharacterCount(std::string_view text)
{
    size_t count = 0;
    for (const unsigned char byte : text) {
        if ((byte & 0xC0) != 0x80)
            ++count;
    }
    return count;
}

inline void appendQzssCompactRegionLine(std::string &result, std::string_view line, size_t &lineCharacters, bool separatorBefore)
{
    bool needsSeparator = separatorBefore;
    while (true) {
        const size_t separator = line.find("・");
        const auto regionName = line.substr(0, separator);
        const size_t nameCharacters = qzssCompactCharacterCount(regionName);
        if (needsSeparator) {
            if (lineCharacters && lineCharacters + 1 + nameCharacters > QZSS_COMPACT_REGION_LINE_CHARACTERS) {
                result.append("・\n");
                lineCharacters = 0;
            } else {
                result.append("・");
                ++lineCharacters;
            }
        }
        result.append(regionName);
        lineCharacters += nameCharacters;
        if (separator == line.npos)
            break;
        line.remove_prefix(separator + std::string_view("・").size());
        needsSeparator = true;
    }
}
#endif

inline std::string formatQzssDisplayMessage(std::string_view packet)
{
#if defined(HAS_QZSS_DCR)
    if (QzssDcr::isCompactDisplayEnabled()) {
        const auto firstLine = packet.substr(0, packet.find('\n'));
        const bool hasHeader = isQzssPacketHeader(firstLine);
        if (hasHeader || isQzssPartMarker(firstLine)) {
            const auto firstSection = packet.substr(0, packet.find("\n\n"));
            const bool freeText = hasHeader && firstSection.find("\n南海トラフ地震臨時情報") != firstSection.npos;
            std::string result;
            result.reserve(packet.size());
            bool first = true;
            while (true) {
                const size_t sectionEnd = packet.find("\n\n");
                auto section = packet.substr(0, sectionEnd);
                if (!first)
                    result.push_back('\n');
                if ((first && hasHeader) || freeText) {
                    result.append(section);
                } else {
                    bool previousRegion = false;
                    bool firstLineInSection = true;
                    size_t regionLineCharacters = 0;
                    while (true) {
                        const size_t end = section.find('\n');
                        const auto line = section.substr(0, end);
                        const bool region = isQzssCompactRegionLine(line);
                        if (!firstLineInSection && !(previousRegion && region)) {
                            result.push_back('\n');
                            regionLineCharacters = 0;
                        }
                        if (region)
                            appendQzssCompactRegionLine(result, line, regionLineCharacters, previousRegion);
                        else
                            result.append(line);
                        firstLineInSection = false;
                        previousRegion = region;
                        if (end == section.npos)
                            break;
                        section.remove_prefix(end + 1);
                    }
                }
                if (sectionEnd == packet.npos)
                    break;
                packet.remove_prefix(sectionEnd + 2);
                first = false;
            }
            return result;
        }
    }
#endif
    return std::string(packet);
}
} // namespace graphics
