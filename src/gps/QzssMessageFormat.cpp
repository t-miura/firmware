#include "configuration.h"
#if defined(HAS_QZSS_DCR)
#include "QzssChatFormatInternal.h"
#include "gps/RTC.h"

namespace QzssDcr
{
bool formatDcrJapaneseTime(time_t timestamp, char *output, size_t capacity)
{
    const time_t jstTimestamp = timestamp + 9 * SEC_PER_HOUR;
    const struct tm *jstTimeValue = gmtime(&jstTimestamp);
    if (!jstTimeValue)
        return false;
    const int length = std::snprintf(output, capacity, "%02u/%02u %02u:%02u", static_cast<unsigned>(jstTimeValue->tm_mon + 1),
                                     static_cast<unsigned>(jstTimeValue->tm_mday), static_cast<unsigned>(jstTimeValue->tm_hour),
                                     static_cast<unsigned>(jstTimeValue->tm_min));
    return length > 0 && static_cast<size_t>(length) < capacity;
}

const char *dcrName(DcrCode table, uint64_t code, const char *fallback)
{
    const char *name = QzssDcrCodeTables::lookup(table, code, nullptr, 0);
    return name ? name : fallback;
}

bool formatReport(const uint8_t *frame, uint8_t messageType, uint64_t reportId, DecodedQzssMessages &messages)
{
    return messageType == 43 ? formatDcrMessage(frame, reportId, messages) : formatDcxChatMessage(frame, reportId, messages);
}
} // namespace QzssDcr
#endif
