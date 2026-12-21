#include "configuration.h"
#if defined(HAS_QZSS_DCR)
#include "QzssDcrCodeTables.h"
#include "QzssDcxHazardNames.h"
#include "QzssFrameBits.h"
#include "QzssMessageFormat.h"
#include "QzssMunicipalityNames.h"
#include "UptimeClock.h"
#include "gps/RTC.h"
#include "mesh/Throttle.h"
#include "meshUtils.h"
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

#include "QzssChatFormatInternal.h"

namespace QzssDcr
{
namespace
{
const char *dcrHazardText(uint32_t hazard)
{
    switch (hazard) {
    case 1:
        return "緊急地震速報";
    case 2:
        return "震源";
    case 3:
        return "震度";
    case 4:
        return "南海トラフ地震";
    case 5:
        return "津波";
    case 6:
        return "北西太平洋津波";
    case 8:
        return "火山";
    case 9:
        return "降灰";
    case 10:
        return "気象";
    case 11:
        return "洪水";
    case 12:
        return "台風";
    case 14:
        return "海上";
    default:
        return "災危通報（種別不明）";
    }
}

const char *dcrReportClassificationText(uint32_t classification, char *fallback, size_t capacity)
{
    switch (classification) {
    case 0:
        return "未使用";
    case 1:
        return "最優先";
    case 2:
        return "優先";
    case 3:
        return "通常";
    case 4:
    case 5:
    case 6:
        return "予約";
    case 7:
        return "訓練・試験";
    default:
        std::snprintf(fallback, capacity, "コード %u", static_cast<unsigned>(classification));
        return fallback;
    }
}

const char *dcrInformationTypeText(uint32_t hazard, uint32_t infoType)
{
    (void)hazard;
    switch (infoType) {
    case 0:
        return "発表";
    case 1:
        return "訂正";
    case 2:
        return "取消";
    default:
        return "情報形態不明";
    }
}

time_t findDcrEventEpoch(time_t reportEpoch, unsigned day, unsigned hour, unsigned minute);

bool formatDcrJapaneseEventTime(const uint8_t *frame, unsigned firstBit, time_t issued, char *output, size_t capacity)
{
    const unsigned day = getBits(frame, firstBit, 5);
    const unsigned hour = getBits(frame, firstBit + 5, 5);
    const unsigned minute = getBits(frame, firstBit + 10, 6);
    if (!day || hour > 23 || minute > 59)
        return false;
    const time_t event = issued ? findDcrEventEpoch(issued, day, hour, minute) : 0;
    if (event) {
        const struct tm *localTimeValue = localtime(&event);
        if (!localTimeValue)
            return false;
        const int length =
            std::snprintf(output, capacity, "%u日%u時%u分", static_cast<unsigned>(localTimeValue->tm_mday),
                          static_cast<unsigned>(localTimeValue->tm_hour), static_cast<unsigned>(localTimeValue->tm_min));
        return length > 0 && static_cast<size_t>(length) < capacity;
    }
    const int length = std::snprintf(output, capacity, "%u日%u時%u分", day, hour, minute);
    return length > 0 && static_cast<size_t>(length) < capacity;
}

bool findDcrReportEpoch(unsigned month, unsigned day, unsigned hour, unsigned minute, time_t &reportEpoch)
{
    const time_t now = static_cast<time_t>(getValidTime(RTCQualityFromNet));
    if (!now)
        return false;
    const struct tm *nowUtcValue = gmtime(&now);
    if (!nowUtcValue)
        return false;

    const struct tm nowUtc = *nowUtcValue;
    const int currentYear = nowUtc.tm_year;
    uint64_t closestDistance = UINT64_MAX;
    // MT43 omits the year, so use the date closest to the device's current time.
    for (int year = currentYear - 1; year <= currentYear + 1; ++year) {
        struct tm reportUtc = {};
        reportUtc.tm_year = year;
        reportUtc.tm_mon = static_cast<int>(month) - 1;
        reportUtc.tm_mday = static_cast<int>(day);
        reportUtc.tm_hour = static_cast<int>(hour);
        reportUtc.tm_min = static_cast<int>(minute);
        const time_t candidate = gm_mktime(&reportUtc);
        const struct tm *normalized = gmtime(&candidate);
        if (!normalized || normalized->tm_year != year || normalized->tm_mon != static_cast<int>(month) - 1 ||
            normalized->tm_mday != static_cast<int>(day))
            continue;

        const uint64_t distance =
            candidate > now ? static_cast<uint64_t>(candidate - now) : static_cast<uint64_t>(now - candidate);
        if (distance < closestDistance) {
            closestDistance = distance;
            reportEpoch = candidate;
        }
    }
    return reportEpoch != 0;
}

bool formatDcrLocalTime(time_t timestamp, char *output, size_t capacity, const char *format = "%m月%d日 %H:%M")
{
    const struct tm *localTimeValue = localtime(&timestamp);
    return localTimeValue && strftime(output, capacity, format, localTimeValue) != 0;
}

time_t findDcrEventEpoch(time_t reportEpoch, unsigned day, unsigned hour, unsigned minute)
{
    const struct tm *reportUtcValue = gmtime(&reportEpoch);
    if (!reportUtcValue)
        return 0;
    const struct tm reportUtc = *reportUtcValue;
    time_t eventEpoch = 0;
    uint64_t closestDistance = UINT64_MAX;
    // The event fields omit month and year, so choose the matching date nearest
    // the report time.
    for (int monthOffset = -1; monthOffset <= 1; ++monthOffset) {
        struct tm monthStart = reportUtc;
        monthStart.tm_mday = 1;
        monthStart.tm_mon += monthOffset;
        monthStart.tm_hour = 0;
        monthStart.tm_min = 0;
        monthStart.tm_sec = 0;
        const time_t monthEpoch = gm_mktime(&monthStart);
        const struct tm *monthUtcValue = gmtime(&monthEpoch);
        if (!monthUtcValue)
            continue;
        const struct tm monthUtc = *monthUtcValue;

        struct tm candidateTime = monthUtc;
        candidateTime.tm_mday = static_cast<int>(day);
        candidateTime.tm_hour = static_cast<int>(hour);
        candidateTime.tm_min = static_cast<int>(minute);
        candidateTime.tm_sec = 0;
        const time_t candidate = gm_mktime(&candidateTime);
        const struct tm *normalizedValue = gmtime(&candidate);
        if (!normalizedValue || normalizedValue->tm_year != monthUtc.tm_year || normalizedValue->tm_mon != monthUtc.tm_mon ||
            normalizedValue->tm_mday != static_cast<int>(day))
            continue;

        const uint64_t distance = candidate > reportEpoch ? static_cast<uint64_t>(candidate - reportEpoch)
                                                          : static_cast<uint64_t>(reportEpoch - candidate);
        if (distance < closestDistance) {
            closestDistance = distance;
            eventEpoch = candidate;
        }
    }
    return eventEpoch;
}

std::string dcrCodeName(DcrCode table, uint64_t code)
{
    if (const char *name = dcrName(table, code, nullptr))
        return name;
    return "コード " + std::to_string(code);
}

const char *dcrComment(uint32_t code, char *unknownBuffer, size_t unknownBufferSize);

bool appendDcrNotifications(DcrChat &chat, const uint8_t *frame, bool tsunamiCleared = false)
{
    std::vector<std::string> seen;
    char commentBuffer[128];
    for (unsigned i = 0; i < 3; ++i) {
        const uint32_t code = getBits(frame, 53 + i * 9, 9);
        if (!code || (tsunamiCleared && code != 103))
            continue;
        const char *text = dcrComment(code, commentBuffer, sizeof(commentBuffer));
        if (std::find(seen.begin(), seen.end(), text) != seen.end())
            continue;
        seen.emplace_back(text);
        if (!chat.appendInstruction(text))
            return false;
    }
    return true;
}

template <typename Select>
bool appendDcrRegions(DcrChat &chat, const char *prefix, DcrCode table, unsigned count, Select select, bool target = false,
                      std::string_view separator = "・")
{
    if (target && table == DcrCode::EewForecastRegion) {
        unsigned selected = 0;
        for (unsigned i = 0; i < count; ++i)
            selected += select(i) != 0;
        if (selected == 47)
            return chat.appendTarget("全国");
    }
    std::string line(prefix);
    std::vector<uint64_t> seen;
    for (unsigned i = 0; i < count; ++i) {
        const uint64_t code = select(i);
        if (!code)
            continue;
        if (std::find(seen.begin(), seen.end(), code) != seen.end())
            continue;
        seen.push_back(code);
        if (line.size() > std::strlen(prefix))
            line.append(separator);
        if (const char *name = dcrName(table, code, nullptr))
            line.append(name);
        else
            line.append("コード ").append(std::to_string(code));
    }
    if (line.size() == std::strlen(prefix))
        return true;
    return target ? chat.appendTarget(line) : chat.appendBlock(line);
}

const char *dcrComment(uint32_t code, char *unknownBuffer, size_t unknownBufferSize)
{
    switch (code) {
    case 101:
        return "若干の海面変動のおそれ。";
    case 102:
        return "若干の海面変動のおそれ（被害の心配なし）。";
    case 103:
        return "しばらく海面変動が続く見込み。";
    case 104:
        return "海面変動が続く見込み。海水浴・磯釣り等に注意。";
    case 105:
        return "海面変動が続く見込み。磯釣り等に注意。";
    case 107:
        return "大津波警報・津波警報・注意報の発表なし。";
    case 109:
        return "満潮と重なるとより高くなる。厳重警戒。";
    case 110:
        return "満潮と重なるとより高くなる。十分注意。";
    case 111:
        return "観測値より高い津波が到達のおそれ。";
    case 112:
        return "津波がさらに高くなるおそれ。";
    case 113:
        return "沖合観測に基づく沿岸では既に到達と推定。";
    case 114:
        return "最大波まで数時間以上かかる場合あり。";
    case 115:
        return "沖合観測値のため沿岸ではさらに高くなる。";
    case 121:
        return "＜大津波警報＞甚大被害発生。直ちに避難、解除まで離れない。繰り返し襲来。";
    case 122:
        return "＜津波警報＞被害発生。直ちに高台等へ避難、解除まで離れない。繰り返し襲来。";
    case 123:
        return "＜津波注意報＞海・海岸は危険。直ちに海から離れ、解除まで入水・接近禁止。";
    case 124:
        return "＜津波予報＞若干の海面変動予想（被害の心配なし）。";
    case 131:
        return "直ちに避難、解除まで離れない。到達予想より数時間後に最大となる場合あり。";
    case 132:
        return "場所により予想より高い津波のおそれ。";
    case 141:
        return "東日本大震災クラスの津波が襲来。";
    case 142:
        return "沖合の高波観測で大津波・津波警報へ切替。";
    case 143:
        return "沖合の高波観測で大津波・津波警報を更新。";
    case 144:
        return "沖合の高波観測で大津波警報へ切替。";
    case 145:
        return "沖合の高波観測で大津波警報を更新。";
    case 146:
        return "沖合の高波観測で津波警報へ切替。";
    case 147:
        return "沖合の高波観測で津波警報を更新。";
    case 148:
        return "沖合の高波観測で津波の高さ予想を更新。";
    case 149:
        return "直ちに避難。";
    case 150:
        return "南海トラフ地震臨時情報を発表中。";
    case 201:
        return "強い揺れに警戒。";
    case 211:
        return "津波警報・注意報を発表中。";
    case 212:
        return "日本沿岸で若干の海面変動のおそれ（被害の心配なし）。";
    case 213:
        return "海面変動が続く見込み。海水浴・磯釣り等に注意。";
    case 214:
        return "海面変動が続く見込み。磯釣り等に注意。";
    case 215:
        return "津波の心配なし。";
    case 216:
        return "震源が海底なら津波のおそれ。";
    case 217:
        return "今後の情報に注意。";
    case 221:
        return "太平洋広域で津波のおそれ。";
    case 222:
        return "太平洋で津波のおそれ。";
    case 223:
        return "北西太平洋で津波のおそれ。";
    case 224:
        return "インド洋広域で津波のおそれ。";
    case 225:
        return "インド洋で津波のおそれ。";
    case 226:
        return "震源近傍で津波のおそれ。";
    case 227:
        return "震源近傍で小さな津波のおそれ（被害の心配なし）。";
    case 228:
        return "海域の浅い地震のため津波のおそれ。";
    case 229:
        return "日本への津波有無を調査中。";
    case 230:
        return "日本への津波影響なし。";
    case 241:
        return "緊急地震速報を発表中。";
    case 242:
        return "緊急地震速報を発表中（最大震度2）。";
    case 243:
        return "緊急地震速報を発表中（最大震度1）。";
    case 244:
        return "緊急地震速報を発表中（震度1以上未観測）。";
    case 245:
        return "緊急地震速報を発表したが強い揺れは未観測。";
    case 256:
        return "震源要素を訂正。";
    case 500:
        return "その他の防災上の留意事項。";
    default:
        if (const char *name = dcrName(DcrCode::NotificationOnDisasterPrevention, code, nullptr))
            return name;
        std::snprintf(unknownBuffer, unknownBufferSize, "コード %u", static_cast<unsigned>(code));
        return unknownBuffer;
    }
}

bool appendDcrComments(DcrChat &chat, const uint8_t *frame, bool warningEnded)
{
    const char *comments[3] = {};
    char unknownComments[3][64] = {};
    const char *evacuation = nullptr;
    for (unsigned i = 0; i < 3; ++i) {
        const uint32_t code = getBits(frame, 53 + i * 9, 9);
        if (code == 121 || code == 122)
            evacuation = warningEnded ? nullptr : dcrComment(code, unknownComments[i], sizeof(unknownComments[i]));
        else if (code && !(warningEnded && code == 149))
            comments[i] = dcrComment(code, unknownComments[i], sizeof(unknownComments[i]));
    }
    if (evacuation && !chat.appendInstruction(evacuation))
        return false;
    for (unsigned i = 0; i < 3; ++i) {
        const char *comment = comments[i];
        if (!comment || (evacuation && std::strcmp(comment, "直ちに避難。") == 0) ||
            (i > 0 && comments[0] && std::strcmp(comment, comments[0]) == 0) ||
            (i > 1 && comments[1] && std::strcmp(comment, comments[1]) == 0))
            continue;
        if (!chat.appendInstruction(comment))
            return false;
    }
    return true;
}

time_t dcrEventTime(const uint8_t *frame, unsigned firstBit, time_t issued, char *out, size_t capacity)
{
    const unsigned day = getBits(frame, firstBit, 5);
    const unsigned hour = getBits(frame, firstBit + 5, 5);
    const unsigned minute = getBits(frame, firstBit + 10, 6);
    *out = '\0';
    if (!day || hour > 23 || minute > 59)
        return 0;
    time_t reference = issued ? issued : static_cast<time_t>(getValidTime(RTCQualityFromNet));
    if (!reference)
        reference = time(nullptr);
    const time_t event = findDcrEventEpoch(reference, day, hour, minute);
    if (event && formatDcrJapaneseTime(event, out, capacity))
        return event;
    return 0;
}

bool formatDcrCoordinates(const uint8_t *frame, unsigned bit, char *out, size_t capacity)
{
    const unsigned latDegrees = getBits(frame, bit + 1, 7);
    const unsigned latMinutes = getBits(frame, bit + 8, 6);
    const unsigned latSeconds = getBits(frame, bit + 14, 6);
    const unsigned lonDegrees = getBits(frame, bit + 21, 8);
    const unsigned lonMinutes = getBits(frame, bit + 29, 6);
    const unsigned lonSeconds = getBits(frame, bit + 35, 6);
    if (latDegrees >= 90 || lonDegrees >= 180 || latMinutes >= 60 || lonMinutes >= 60 || latSeconds >= 60 || lonSeconds >= 60)
        return false;
    const unsigned lat = (latDegrees * 3600 + latMinutes * 60 + latSeconds + 18) / 36;
    const unsigned lon = (lonDegrees * 3600 + lonMinutes * 60 + lonSeconds + 18) / 36;
    std::snprintf(out, capacity, "%s%u.%02u° %s%u.%02u°", getBit(frame, bit) ? "南緯" : "北緯", lat / 100, lat % 100,
                  getBit(frame, bit + 20) ? "西経" : "東経", lon / 100, lon % 100);
    return true;
}

bool formatDcrCoordinatesDecimal(const uint8_t *frame, unsigned bit, char *out, size_t capacity)
{
    const unsigned latitudeDegrees = getBits(frame, bit + 1, 7);
    const unsigned latitudeMinutes = getBits(frame, bit + 8, 6);
    const unsigned latitudeSeconds = getBits(frame, bit + 14, 6);
    const unsigned longitudeDegrees = getBits(frame, bit + 21, 8);
    const unsigned longitudeMinutes = getBits(frame, bit + 29, 6);
    const unsigned longitudeSeconds = getBits(frame, bit + 35, 6);
    if (latitudeDegrees > 90 || longitudeDegrees > 180 || latitudeMinutes >= 60 || longitudeMinutes >= 60 ||
        latitudeSeconds >= 60 || longitudeSeconds >= 60)
        return false;
    const auto microdegrees = [](unsigned degrees, unsigned minutes, unsigned seconds) {
        const uint64_t totalSeconds = static_cast<uint64_t>(degrees) * 3600 + minutes * 60 + seconds;
        return static_cast<uint32_t>((totalSeconds * 1000000 + 1800) / 3600);
    };
    const int32_t latitude =
        static_cast<int32_t>(microdegrees(latitudeDegrees, latitudeMinutes, latitudeSeconds)) * (getBit(frame, bit) ? -1 : 1);
    const int32_t longitude = static_cast<int32_t>(microdegrees(longitudeDegrees, longitudeMinutes, longitudeSeconds)) *
                              (getBit(frame, bit + 20) ? -1 : 1);
    const auto decimal = [](int32_t value, char *text, size_t size) {
        const uint32_t magnitude = static_cast<uint32_t>(value < 0 ? -static_cast<int64_t>(value) : value);
        const int length = std::snprintf(text, size, "%s%u.%06u", value < 0 ? "-" : "", magnitude / 1000000, magnitude % 1000000);
        return length > 0 && static_cast<size_t>(length) < size;
    };
    char lat[20];
    char lon[20];
    if (!decimal(latitude, lat, sizeof(lat)) || !decimal(longitude, lon, sizeof(lon)))
        return false;
    const int length = std::snprintf(out, capacity, "%s,%s", lat, lon);
    return length > 0 && static_cast<size_t>(length) < capacity;
}

bool appendDcrEarthquake(DcrChat &chat, const uint8_t *frame, uint32_t hazard, time_t issued, bool cancelled)
{
    if (hazard == 1) {
        const uint32_t intensityLower = getBits(frame, 122, 4);
        const uint32_t intensityUpper = getBits(frame, 126, 4);
        if (!appendDcrRegions(
                chat, "", DcrCode::EewForecastRegion, 80, [&](unsigned i) { return getBit(frame, 130 + i) ? i + 1 : 0; }, true))
            return false;
        const std::string epicenter = dcrCodeName(DcrCode::EpicenterAndHypocenter, getBits(frame, 112, 10));
        const uint32_t magnitudeCode = getBits(frame, 105, 7);
        const uint32_t depthCode = getBits(frame, 96, 9);
        const char *magnitudeValue = dcrName(DcrCode::EewMagnitude, magnitudeCode, nullptr);
        const char *depthValue = dcrName(DcrCode::DepthOfHypocenter, depthCode, nullptr);
        const std::string magnitude =
            magnitudeValue ? std::string("M") + magnitudeValue : "Mコード " + std::to_string(magnitudeCode);
        const std::string depth = depthValue ? depthValue : "コード " + std::to_string(depthCode);
        if (!chat.append("震源 %s", epicenter.c_str()) || !chat.append("規模 %s / 深さ %s", magnitude.c_str(), depth.c_str()))
            return false;
        if (!cancelled) {
            const char *lowerValue = dcrName(DcrCode::SeismicIntensityLowerLimit, intensityLower, nullptr);
            const char *upperValue = dcrName(DcrCode::SeismicIntensityUpperLimit, intensityUpper, nullptr);
            char lowerCode[24];
            char upperCode[24];
            if (!lowerValue) {
                std::snprintf(lowerCode, sizeof(lowerCode), "コード %u", static_cast<unsigned>(intensityLower));
                lowerValue = lowerCode;
            }
            if (!upperValue) {
                std::snprintf(upperCode, sizeof(upperCode), "コード %u", static_cast<unsigned>(intensityUpper));
                upperValue = upperCode;
            }
            const char *lower = lowerValue;
            const char *upper = upperValue;
            std::string intensity;
            if (lower[0]) {
                intensity = lower;
                if (intensity.starts_with("震度"))
                    intensity = "震度 " + intensity.substr(std::strlen("震度"));
            }
            if (upper[0]) {
                if (intensity.empty()) {
                    intensity = upper;
                } else if (intensityUpper == 11 || std::strcmp(upper, "〜程度以上") == 0) {
                    intensity.append("以上");
                } else if (std::strncmp(upper, "〜", std::strlen("〜")) == 0) {
                    intensity.append(upper);
                } else {
                    intensity.append("〜");
                    intensity.append(std::strncmp(upper, "震度", std::strlen("震度")) == 0 ? upper + std::strlen("震度") : upper);
                }
            }
            if (!intensity.empty() && !chat.append("%s", intensity.c_str()))
                return false;
            const uint32_t motionLowerCode = getBits(frame, 47, 3);
            const uint32_t motionUpperCode = getBits(frame, 50, 3);
            const std::string motionLower = dcrCodeName(DcrCode::LongPeriodGroundMotionLowerLimit, motionLowerCode);
            const std::string motionUpper = dcrCodeName(DcrCode::LongPeriodGroundMotionUpperLimit, motionUpperCode);
            if (motionLowerCode && motionLower != "該当情報なし") {
                std::string motion = motionLower;
                constexpr std::string_view motionPrefix = "長周期地震動階級";
                if (motion.starts_with(motionPrefix))
                    motion = std::string(motionPrefix) + " " + motion.substr(motionPrefix.size());
                if (motionUpperCode && motionUpper != "該当情報なし") {
                    if (motionUpperCode == 6 || motionUpper == "〜程度以上") {
                        motion.append("以上");
                    } else if (motionUpper.starts_with("〜")) {
                        motion.append(motionUpper);
                    } else {
                        const std::string_view upperValue = motionUpper.starts_with(motionPrefix)
                                                                ? std::string_view(motionUpper).substr(motionPrefix.size())
                                                                : std::string_view(motionUpper);
                        motion.append("〜").append(upperValue);
                    }
                }
                if (!chat.append("%s", motion.c_str()))
                    return false;
            }
        }
        char occurrence[32];
        if (dcrEventTime(frame, 80, issued, occurrence, sizeof(occurrence)) && !chat.append("発生 %s", occurrence))
            return false;
        return true;
    }

    if (hazard == 3) {
        bool seen[8] = {};
        std::string regions;
        for (unsigned i = 0; i < 16; ++i) {
            const unsigned bit = 69 + i * 9;
            const uint32_t intensity = getBits(frame, bit, 3);
            if (intensity >= 8 || seen[intensity])
                continue;
            seen[intensity] = true;
            std::string group = "震度";
            group.append(dcrCodeName(DcrCode::SeismicIntensity, intensity));
            group.push_back(' ');
            bool firstRegion = true;
            std::vector<std::string> groupedRegions;
            for (unsigned j = 0; j < 16; ++j) {
                const unsigned regionBit = 69 + j * 9;
                if (getBits(frame, regionBit, 3) != intensity)
                    continue;
                const uint32_t regionCode = getBits(frame, regionBit + 3, 6);
                if (!regionCode)
                    continue;
                const std::string region = dcrCodeName(DcrCode::Prefecture, regionCode);
                if (std::find(groupedRegions.begin(), groupedRegions.end(), region) != groupedRegions.end())
                    continue;
                groupedRegions.push_back(region);
                if (!firstRegion)
                    group.append("・");
                group.append(region);
                firstRegion = false;
            }
            if (!firstRegion) {
                if (!regions.empty())
                    regions.push_back('\n');
                regions.append(group);
            }
        }
        if (!regions.empty() && !chat.appendTarget(regions))
            return false;
        char occurrence[32];
        if (dcrEventTime(frame, 53, issued, occurrence, sizeof(occurrence)) &&
            !chat.appendBlock(std::string("発生 ") + occurrence, false, false, true))
            return false;
        return true;
    }

    const uint32_t epicenterCode = getBits(frame, 112, 10);
    const std::string epicenter = dcrCodeName(DcrCode::EpicenterAndHypocenter, epicenterCode);
    const uint32_t magnitudeCode = getBits(frame, 105, 7);
    const uint32_t depthCode = getBits(frame, 96, 9);
    const char *magnitudeValue = dcrName(DcrCode::HypocenterMagnitude, magnitudeCode, nullptr);
    const char *depthValue = dcrName(DcrCode::DepthOfHypocenter, depthCode, nullptr);
    const std::string magnitude = magnitudeValue ? std::string("M") + magnitudeValue : "Mコード " + std::to_string(magnitudeCode);
    const std::string depth = depthValue ? depthValue : "コード " + std::to_string(depthCode);
    if (!chat.append("震源 %s", epicenter.c_str()) || !chat.append("規模 %s / 深さ %s", magnitude.c_str(), depth.c_str()))
        return false;
    if (hazard == 2) {
        char occurrence[32];
        if (dcrEventTime(frame, 80, issued, occurrence, sizeof(occurrence)) && !chat.append("発生 %s", occurrence))
            return false;
        char coordinates[40];
        if (formatDcrCoordinatesDecimal(frame, 122, coordinates, sizeof(coordinates)) && !chat.append("震源座標 %s", coordinates))
            return false;
    }
    return true;
}

const char *dcrTsunamiWarning(uint32_t code)
{
    return dcrName(DcrCode::TsunamiWarningCode, code, nullptr);
}

bool appendDcrTsunami(DcrChat &chat, const uint8_t *frame, uint32_t hazard, time_t issued, bool cancelled)
{
    (void)issued;
    const bool domestic = hazard == 5;
    const uint32_t warning = getBits(frame, 80, 4);
    const bool cleared = cancelled || (domestic && warning == 2);
    struct Forecast {
        std::string key;
        std::string region;
    };
    std::vector<Forecast> forecasts;
    for (unsigned i = 0; i < 5; ++i) {
        const unsigned bit = domestic ? 84 + i * 26 : 56 + i * 28;
        const unsigned heightWidth = domestic ? 4 : 9;
        const unsigned regionWidth = domestic ? 10 : 7;
        const uint32_t region = getBits(frame, bit + 12 + heightWidth, regionWidth);
        if (!region)
            continue;
        const char *name = dcrName(domestic ? DcrCode::TsunamiForecastRegion : DcrCode::CoastalRegion, region, nullptr);
        char fallbackRegion[32];
        if (!name) {
            std::snprintf(fallbackRegion, sizeof(fallbackRegion), "コード %u", static_cast<unsigned>(region));
            name = fallbackRegion;
        }
        const unsigned hour = getBits(frame, bit + 1, 5);
        const unsigned minute = getBits(frame, bit + 6, 6);
        const unsigned localHour = hour <= 23 ? (hour + 9) % 24 : 99;
        char timeText[8];
        if (localHour < 24 && minute <= 59)
            std::snprintf(timeText, sizeof(timeText), "%02u:%02u", localHour, minute);
        else
            std::snprintf(timeText, sizeof(timeText), "%s", domestic ? "不明" : "時刻不明");
        const uint32_t heightCode = getBits(frame, bit + 12, heightWidth);
        const char *height =
            dcrName(domestic ? DcrCode::TsunamiHeight : DcrCode::NorthwestPacificTsunamiHeight, heightCode, nullptr);
        char fallbackHeight[24];
        if (!height) {
            std::snprintf(fallbackHeight, sizeof(fallbackHeight), "コード %u", static_cast<unsigned>(heightCode));
            height = fallbackHeight;
        }
        std::string key;
        if (domestic)
            key = "🌊 到達 " + std::string(timeText) + "／高さ " + height;
        else
            key = "🌊 到達予想 " + std::string(timeText) + "／津波高 " + height;
        forecasts.push_back({std::move(key), name});
    }

    if (domestic) {
        if (!appendDcrNotifications(chat, frame, cleared))
            return false;
        if (cleared) {
            std::string text = "☀ 警報解除";
            std::vector<std::string> regions;
            for (const auto &forecast : forecasts) {
                if (std::find(regions.begin(), regions.end(), forecast.region) == regions.end())
                    regions.push_back(forecast.region);
            }
            for (const auto &region : regions)
                text.append("\n").append(region);
            return chat.appendTarget(text);
        }
        struct ForecastGroup {
            std::string key;
            std::vector<std::string> regions;
        };
        std::vector<ForecastGroup> groups;
        for (const auto &forecast : forecasts) {
            auto group =
                std::find_if(groups.begin(), groups.end(), [&](const ForecastGroup &item) { return item.key == forecast.key; });
            if (group == groups.end()) {
                groups.push_back({forecast.key, {forecast.region}});
            } else if (std::find(group->regions.begin(), group->regions.end(), forecast.region) == group->regions.end()) {
                group->regions.push_back(forecast.region);
            }
        }
        for (const auto &group : groups) {
            std::string text = group.key;
            for (const auto &region : group.regions)
                text.append("\n").append(region);
            if (!chat.appendBlock(text, false, false, true))
                return false;
        }
        return true;
    }

    const uint32_t potential = getBits(frame, 53, 3);
    static constexpr const char *potentialMessages[] = {
        "津波の可能性なし。",
        "広域で破壊的な津波のおそれ。",
        "地域的に破壊的な津波のおそれ。",
        "震源近傍で局地的な破壊的津波のおそれ。",
        "局地的な破壊的津波の可能性はごく小。",
    };
    if (potential < std::size(potentialMessages)) {
        if (!chat.appendBlock(potentialMessages[potential]))
            return false;
    } else if (!chat.append("津波発生可能性 %s", dcrCodeName(DcrCode::TsunamigenicPotential, potential).c_str())) {
        return false;
    }
    struct ForecastGroup {
        std::string key;
        std::vector<std::string> regions;
    };
    std::vector<ForecastGroup> groups;
    for (const auto &forecast : forecasts) {
        auto group =
            std::find_if(groups.begin(), groups.end(), [&](const ForecastGroup &item) { return item.key == forecast.key; });
        if (group == groups.end())
            groups.push_back({forecast.key, {forecast.region}});
        else if (std::find(group->regions.begin(), group->regions.end(), forecast.region) == group->regions.end())
            group->regions.push_back(forecast.region);
    }
    for (const auto &group : groups) {
        std::string text = group.key;
        for (const auto &region : group.regions)
            text.append("\n").append(region);
        if (!chat.appendBlock(text, false, false, true))
            return false;
    }
    return true;
}

const char *dcrNankaiStatus(uint32_t code)
{
    if (code >= 1 && code <= 3)
        return "調査中";
    return dcrName(DcrCode::InformationSerialCode, code, "区分不明");
}

bool appendDcrNankai(DcrChat &chat, const uint8_t *frame, bool training)
{
    constexpr unsigned PAGE_BYTES = 18;
    constexpr unsigned MAX_PAGES = 63;
    struct NankaiPages {
        uint64_t key = 0;
        uint64_t received = 0;
        uint32_t started = 0;
        char text[MAX_PAGES][PAGE_BYTES];
    };
    static NankaiPages pending[2];
    NankaiPages &pages = pending[training ? 1 : 0];
    const unsigned page = getBits(frame, 201, 6);
    const unsigned total = getBits(frame, 207, 6);
    if (!page || page > total)
        return false;

    const uint64_t key = (getBits64(frame, 14, 43) << 6) | total;
    const bool first = pages.key != key || Throttle::hasElapsed(pages.started, SEC_PER_DAY * 1000);
    if (first) {
        pages.key = key;
        pages.received = 0;
        pages.started = Time::getMillis();
    }
    const uint64_t pageMask = uint64_t{1} << (page - 1);
    if (pages.received & pageMask)
        return false;
    pages.received |= pageMask;
    for (unsigned i = 0; i < PAGE_BYTES; ++i)
        pages.text[page - 1][i] = static_cast<char>(getBits(frame, 57 + i * 8, 8));
    if (pages.received != (uint64_t{1} << total) - 1)
        return false;

    static char text[MAX_PAGES * PAGE_BYTES + 1];
    size_t size = 0;
    for (unsigned i = 0; i < total; ++i) {
        const size_t bytes = strnlen(pages.text[i], PAGE_BYTES);
        std::memcpy(text + size, pages.text[i], bytes);
        size += bytes;
    }
    text[size] = '\0';
    sanitizeUtf8(text, sizeof(text));
    return chat.appendText(text);
}

bool appendDcrVolcano(DcrChat &chat, const uint8_t *frame, time_t issued, bool cancelled)
{
    (void)cancelled;
    const unsigned volcanoCode = getBits(frame, 76, 12);
    const unsigned warningCode = getBits(frame, 69, 7);
    const char *volcanoName = dcrName(DcrCode::VolcanoName, volcanoCode, nullptr);
    const char *warningText = dcrName(DcrCode::VolcanicWarningCode, warningCode, nullptr);
    const std::string volcano = volcanoName ? volcanoName : "コード " + std::to_string(volcanoCode);
    const std::string warning = warningText ? warningText : "コード " + std::to_string(warningCode);
    if (!chat.append("🌋 %s %s", volcano.c_str(), warning.c_str()))
        return false;
    if (!appendDcrRegions(
            chat, "", DcrCode::LocalGovernment, 5, [&](unsigned i) { return getBits(frame, 88 + i * 23, 23); }, true, "\n"))
        return false;
    char activity[32];
    if (dcrEventTime(frame, 53, issued, activity, sizeof(activity)) && !chat.append("%s 活動 %s", volcano.c_str(), activity))
        return false;
    return true;
}

bool appendDcrAshFall(DcrChat &chat, const uint8_t *frame, time_t issued, bool cancelled)
{
    (void)cancelled;
    struct Forecast {
        std::string heading;
        std::string region;
    };
    std::vector<Forecast> forecasts;
    for (unsigned i = 0; i < 4; ++i) {
        const unsigned bit = 83 + i * 29;
        const uint32_t region = getBits(frame, bit + 6, 23);
        if (!region)
            continue;
        const char *regionName = dcrName(DcrCode::LocalGovernment, region, nullptr);
        const std::string name = regionName ? regionName : "コード " + std::to_string(region);
        const unsigned hours = getBits(frame, bit, 3);
        const char *elapsedText = dcrName(DcrCode::ExpectedAshFallTime, hours, nullptr);
        const unsigned warningCode = getBits(frame, bit + 3, 3);
        const char *warningText = dcrName(DcrCode::AshFallWarningCode, warningCode, nullptr);
        const std::string elapsed = elapsedText ? elapsedText : "コード " + std::to_string(hours);
        const std::string warning = warningText ? warningText : "コード " + std::to_string(warningCode);
        forecasts.push_back({std::string("🌋 ") + elapsed + "後 " + warning, name});
    }
    struct ForecastGroup {
        std::string heading;
        std::vector<std::string> regions;
    };
    std::vector<ForecastGroup> groups;
    for (const auto &forecast : forecasts) {
        auto group = std::find_if(groups.begin(), groups.end(),
                                  [&](const ForecastGroup &item) { return item.heading == forecast.heading; });
        if (group == groups.end())
            groups.push_back({forecast.heading, {forecast.region}});
        else if (std::find(group->regions.begin(), group->regions.end(), forecast.region) == group->regions.end())
            group->regions.push_back(forecast.region);
    }
    for (const auto &group : groups) {
        std::string text = group.heading;
        for (const auto &region : group.regions)
            text.append("\n").append(region);
        if (!chat.appendBlock(text, false, false, true))
            return false;
    }
    char activity[32];
    if (dcrEventTime(frame, 53, issued, activity, sizeof(activity)) &&
        !chat.append("%s 活動 %s", dcrCodeName(DcrCode::VolcanoName, getBits(frame, 71, 12)).c_str(), activity))
        return false;
    return true;
}

struct DcrRegionalWarnings {
    unsigned firstBit;
    unsigned warningBits;
    unsigned regionBits;
    unsigned count;
    DcrCode warningTable;
    DcrCode regionTable;

    unsigned recordBit(unsigned i) const { return firstBit + i * (warningBits + regionBits); }
    uint32_t warning(const uint8_t *frame, unsigned i) const { return getBits(frame, recordBit(i), warningBits); }
    uint64_t region(const uint8_t *frame, unsigned i) const { return getBits64(frame, recordBit(i) + warningBits, regionBits); }
};

constexpr DcrRegionalWarnings DCR_WEATHER{
    56, 5, 19, 6, DcrCode::WeatherRelatedDisasterSubCategory, DcrCode::WeatherForecastRegion};
constexpr DcrRegionalWarnings DCR_FLOOD{53, 4, 40, 3, DcrCode::FloodWarningLevel, DcrCode::FloodForecastRegion};
constexpr unsigned DCR_MARINE_HAZARD = 14;
constexpr DcrRegionalWarnings DCR_MARINE{53, 5, 14, 8, DcrCode::MarineWarningCode, DcrCode::MarineForecastRegion};

bool dcrRegionalWarningsCleared(const uint8_t *frame, const DcrRegionalWarnings &layout, uint32_t clearCode)
{
    bool anyWarning = false;
    for (unsigned i = 0; i < layout.count; ++i) {
        if (!layout.region(frame, i))
            continue;
        anyWarning = true;
        if (layout.warning(frame, i) != clearCode)
            return false;
    }
    return anyWarning;
}

const char *dcrWeatherEmoji(uint32_t code)
{
    switch (code) {
    case 1:
    case 4:
        return "⛄";
    case 2:
    case 7:
    case 21:
        return "🌧";
    case 3:
        return "💨";
    case 5:
    case 6:
        return "🌊";
    case 22:
        return "🌪";
    case 23:
        return "🏔";
    case 31:
    default:
        return "🚨";
    }
}

const char *dcrMarineEmoji(uint32_t code)
{
    switch (code) {
    case 0:
        return "☀";
    case 10:
        return "⛄";
    case 11:
        return "🌫";
    case 12:
        return "🌊";
    case 20:
    case 21:
    case 22:
        return "💨";
    case 23:
        return "🌀";
    case 31:
    default:
        return "🚨";
    }
}

bool appendDcrRegionalWarnings(DcrChat &chat, const uint8_t *frame, const DcrRegionalWarnings &layout, uint32_t weatherState)
{
    struct WarningGroup {
        uint32_t code;
        std::string name;
        std::vector<std::string> regions;
    };
    std::vector<WarningGroup> groups;
    bool allClear = layout.warningTable == DcrCode::MarineWarningCode;
    for (unsigned i = 0; i < layout.count; ++i) {
        const uint32_t code = layout.warning(frame, i);
        const uint64_t region = layout.region(frame, i);
        if (!region)
            continue;
        allClear &= code == 0;
        auto group = std::find_if(groups.begin(), groups.end(), [code](const WarningGroup &item) { return item.code == code; });
        if (group == groups.end()) {
            const char *name = dcrName(layout.warningTable, code, nullptr);
            const std::string warningName = name ? name : "コード " + std::to_string(code);
            groups.push_back({code, warningName, {}});
            group = std::prev(groups.end());
        }
        const char *name = dcrName(layout.regionTable, region, nullptr);
        const std::string regionName = name ? name : "コード " + std::to_string(region);
        if (std::find(group->regions.begin(), group->regions.end(), regionName) == group->regions.end())
            group->regions.emplace_back(regionName);
    }
    for (const auto &group : groups) {
        std::string heading;
        if (layout.warningTable == DcrCode::WeatherRelatedDisasterSubCategory) {
            if (weatherState == 2) {
                heading = "☀ 警報解除 ";
            } else {
                heading = dcrWeatherEmoji(group.code);
                heading.push_back(' ');
            }
            heading.append(group.name);
        } else if (layout.warningTable == DcrCode::FloodWarningLevel) {
            if (group.code == 1) {
                heading = "☀ 警報解除";
            } else {
                heading = group.code >= 2 && group.code <= 4 ? "🌊 " : "🚨 ";
                heading.append(group.name);
            }
        } else if (layout.warningTable == DcrCode::MarineWarningCode && group.code == 0) {
            heading = "☀ 警報解除";
        } else if (allClear) {
            heading = "☀ 警報解除";
        } else {
            heading = std::string(dcrMarineEmoji(group.code)) + " " + group.name;
        }
        std::string text = heading;
        for (const auto &region : group.regions)
            text.append("\n").append(region);
        if (!chat.appendBlock(text, false, false, true))
            return false;
    }
    return true;
}

bool appendDcrTyphoon(DcrChat &chat, const uint8_t *frame, time_t issued)
{
    const uint32_t number = getBits(frame, 87, 7);
    if (number && !chat.append("🌀 台風第%02u号", static_cast<unsigned>(number)))
        return false;
    char event[32];
    const std::string referenceType = dcrCodeName(DcrCode::TyphoonReferenceTimeType, getBits(frame, 69, 3));
    if (dcrEventTime(frame, 53, issued, event, sizeof(event)) && !chat.append("基準時刻 %s（%s）", event, referenceType.c_str()))
        return false;
    const uint32_t elapsed = getBits(frame, 80, 7);
    if (elapsed && !chat.append("基準時刻から%u時間後", static_cast<unsigned>(elapsed)))
        return false;
    const uint32_t scaleCode = getBits(frame, 94, 4);
    const uint32_t intensityCode = getBits(frame, 98, 4);
    const std::string scale = dcrCodeName(DcrCode::TyphoonScaleCategory, scaleCode);
    const std::string intensity = dcrCodeName(DcrCode::TyphoonIntensityCategory, intensityCode);
    if ((scaleCode && !chat.append("大きさ %s", scale.c_str())) || (intensityCode && !chat.append("強さ %s", intensity.c_str())))
        return false;
    const uint32_t pressure = getBits(frame, 143, 11);
    const uint32_t wind = getBits(frame, 154, 7);
    const uint32_t gust = getBits(frame, 161, 7);
    if ((pressure && !chat.append("中心気圧 %uhPa", static_cast<unsigned>(pressure))) ||
        (wind && !chat.append("最大風速 %um/s", static_cast<unsigned>(wind))) ||
        (gust && !chat.append("最大瞬間風速 %um/s", static_cast<unsigned>(gust))))
        return false;
    char coordinates[40];
    return !number || !formatDcrCoordinatesDecimal(frame, 102, coordinates, sizeof(coordinates)) ||
           chat.append("台風中心 %s", coordinates);
}

bool appendDcrIntro(DcrChat &chat, const uint8_t *frame, uint32_t hazard, time_t issued, bool cancelled)
{
    char event[40] = {};
    switch (hazard) {
    case 1:
        return chat.append("緊急地震速報") && appendDcrComments(chat, frame, false);
    case 2:
        if (formatDcrJapaneseEventTime(frame, 80, issued, event, sizeof(event))) {
            if (!chat.append("%sころ、地震がありました。", event))
                return false;
        } else if (!chat.append("地震がありました。")) {
            return false;
        }
        return appendDcrComments(chat, frame, false);
    case 3:
        if (formatDcrJapaneseEventTime(frame, 53, issued, event, sizeof(event)))
            return chat.append("%sころ、地震による強い揺れを感じました。", event);
        return chat.append("地震による強い揺れを感じました。");
    case 4:
        return chat.append("南海トラフ地震に関連する情報が発表されました。");
    case 5: {
        const uint32_t warning = getBits(frame, 80, 4);
        const char *tag = warning >= 3 && warning <= 5 ? "＜津波警報＞" : "＜津波予報＞";
        if (!chat.append("%s", tag))
            return false;
        const bool warningEnded = cancelled || warning == 1 || warning == 2;
        return warningEnded || appendDcrComments(chat, frame, false);
    }
    case 6:
        return chat.append("津波発生の可能性についての情報が発表されました。");
    case 8:
        return chat.append("火山に関連する情報をお知らせします。");
    case 9:
        return chat.append("降灰に関連する情報をお知らせします。");
    case 10:
    case 11:
    case 14:
        return true;
    case 12:
        return chat.append("台風解析・予報情報が発表されました。");
    default:
        return chat.append("防災気象情報が発表されました。");
    }
}

const char *dcrChatTitle(uint32_t hazard)
{
    switch (hazard) {
    case 1:
        return "緊急地震速報";
    case 2:
        return "地震情報（震源）";
    case 3:
        return "地震情報（震度）";
    case 4:
        return "南海トラフ地震臨時情報";
    case 5:
        return "津波情報";
    case 6:
        return "北西太平洋津波情報";
    case 8:
        return "火山情報";
    case 9:
        return "降灰予報";
    case 10:
        return "気象情報";
    case 11:
        return "洪水情報";
    case 12:
        return "台風情報";
    case 14:
        return "海洋情報";
    default:
        return nullptr;
    }
}

const char *dcrChatStatus(uint32_t hazard, uint32_t type)
{
    if (hazard == 6)
        return type == 0 ? "発表" : "";
    if (hazard == 14)
        return type == 0 ? "発表" : type == 1 ? "訂正" : "";
    if (hazard >= 1 && hazard <= 5)
        return type == 0 ? "発表" : type == 2 ? "取消" : "";
    return type == 0 ? "発表" : type == 1 ? "訂正" : type == 2 ? "取消" : "";
}

} // namespace

bool formatDcrMessage(const uint8_t *frame, uint64_t reportId, DecodedQzssMessages &messages)
{
    const uint32_t hazard = getBits(frame, 17, 4);
    const uint32_t info = getBits(frame, 41, 2);
    const uint32_t classification = getBits(frame, 14, 3);
    const bool training = classification == 7;
    const bool cancelled = info == 2;
    const DcrRegionalWarnings *regional = nullptr;
    switch (hazard) {
    case 10:
        regional = &DCR_WEATHER;
        break;
    case 11:
        regional = &DCR_FLOOD;
        break;
    case 12:
        break;
    case DCR_MARINE_HAZARD:
        regional = &DCR_MARINE;
        break;
    default:
        break;
    }

    const unsigned weatherState = getBits(frame, 53, 3);

    const unsigned month = getBits(frame, 21, 4);
    const unsigned day = getBits(frame, 25, 5);
    const unsigned hour = getBits(frame, 30, 5);
    const unsigned minute = getBits(frame, 35, 6);
    time_t issued = 0;
    char issuedText[40] = "発表時刻不明";
    if (month >= 1 && month <= 12 && day >= 1 && day <= 31 && hour <= 23 && minute <= 59)
        findDcrReportEpoch(month, day, hour, minute, issued);

    if (issued) {
        if (!formatDcrJapaneseTime(issued, issuedText, sizeof(issuedText)))
            std::snprintf(issuedText, sizeof(issuedText), "発表時刻不明");
    } else if (month >= 1 && month <= 12 && day >= 1 && day <= 31 && hour <= 23 && minute <= 59) {
        std::snprintf(issuedText, sizeof(issuedText), "%02u/%02u %02u:%02u", month, day, hour, minute);
    }
    const char *informationStatus = dcrChatStatus(hazard, info);
    const bool weatherCleared = hazard == 10 && weatherState == 2;
    const bool floodCleared = hazard == 11 && dcrRegionalWarningsCleared(frame, DCR_FLOOD, 1);
    const bool marineCleared = hazard == 14 && dcrRegionalWarningsCleared(frame, DCR_MARINE, 0);
    char fallbackTitle[64];
    const char *baseTitle = dcrChatTitle(hazard);
    if (!baseTitle) {
        std::snprintf(fallbackTitle, sizeof(fallbackTitle), "MT43 災害情報（コード %u）", static_cast<unsigned>(hazard));
        baseTitle = fallbackTitle;
    }
    std::string title = baseTitle;
    if (hazard == 5) {
        const uint32_t warning = getBits(frame, 80, 4);
        const char *warningName = dcrTsunamiWarning(warning);
        char unknownWarning[24];
        if (!warningName) {
            std::snprintf(unknownWarning, sizeof(unknownWarning), "コード %u", static_cast<unsigned>(warning));
            warningName = unknownWarning;
        }
        title.append("（").append(warningName).append("）");
    } else if (hazard == 4) {
        title.append("（").append(dcrCodeName(DcrCode::InformationSerialCode, getBits(frame, 53, 4))).append("）");
    } else if (hazard == 9) {
        const uint32_t warningCode = getBits(frame, 69, 2);
        const char *warningType = dcrName(DcrCode::AshFallWarningType, warningCode, nullptr);
        char unknownWarning[24];
        if (!warningType) {
            std::snprintf(unknownWarning, sizeof(unknownWarning), "コード %u", static_cast<unsigned>(warningCode));
            warningType = unknownWarning;
        }
        title.append("（").append(warningType).append("）");
    }
    if ((weatherCleared || floodCleared || marineCleared || (hazard == 12 && cancelled)) &&
        title.find("（解除）") == std::string::npos)
        title.append("（解除）");
    if (informationStatus[0] && std::strcmp(informationStatus, "発表") != 0 &&
        !(std::strcmp(informationStatus, "取消") == 0 && title.find("（解除）") != std::string::npos))
        title.append("（").append(informationStatus).append("）");
    std::string header;
    char classificationFallback[48];
    const char *classificationText =
        dcrReportClassificationText(classification, classificationFallback, sizeof(classificationFallback));
    header.append("【").append(classificationText).append("】 ");
    header.append(issuedText);
    header.append(" 発表\n");
    header.append(title);
    DcrChat chat(messages, header, reportId);
    bool ok = true;
    switch (hazard) {
    case 1:
    case 2:
        ok = appendDcrNotifications(chat, frame) && appendDcrEarthquake(chat, frame, hazard, issued, cancelled);
        break;
    case 3:
        ok = appendDcrEarthquake(chat, frame, hazard, issued, cancelled);
        break;
    case 4:
        ok = appendDcrNankai(chat, frame, training);
        break;
    case 5:
    case 6:
        ok = appendDcrTsunami(chat, frame, hazard, issued, cancelled);
        break;
    case 8:
        ok = appendDcrVolcano(chat, frame, issued, cancelled);
        break;
    case 9:
        ok = appendDcrAshFall(chat, frame, issued, cancelled);
        break;
    case 10:
    case 11:
    case 14:
        ok = appendDcrRegionalWarnings(chat, frame, *regional, weatherState);
        break;
    case 12:
        ok = cancelled ? chat.append("解除") : appendDcrTyphoon(chat, frame, issued);
        break;
    default:
        ok = chat.append("この災害種別の詳細項目は未対応。");
        break;
    }
    return ok && chat.finish();
}

} // namespace QzssDcr
#endif
