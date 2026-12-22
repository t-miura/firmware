#include "configuration.h"
#ifdef L1S_AT6668
#include "At6668L1s.h"
#include "At6668L1sCodec.h"
#include "Channels.h"
#include "GPS.h"
#include "GPSLog.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "QzssDcr.h"
#include "Router.h"
#include "Throttle.h"
#include "UptimeClock.h"

#include <Arduino.h>
#include <cstring>

namespace
{
constexpr uint32_t QZQSM_STALE_MS = 60000UL;

bool hasInitOrQzqsm = false;
uint32_t lastQzqsmMs = 0;
uint32_t frames = 0;
bool uranus6 = false;
char line[192];
unsigned lineLen = 0;
unsigned lastMinutes = 5;

unsigned settingsWord()
{
    unsigned w = config.position.gps_attempt_time;
    return (w >> 16) == 0x4c53 ? w : 0x4c530000u;
}

bool channelOk(unsigned ch)
{
    return ch && ch < channels.getNumChannels() && channels.getByIndex(ch).role == meshtastic_Channel_Role_SECONDARY && service &&
           router;
}

void feedFrame(unsigned satId, const uint8_t frame[32])
{
    uint8_t pkt[48];
    if (!At6668L1sCodec::buildSfrbxPacket(satId, frame, pkt)) {
        LOG_WARN("AT6668: ignoring $QZQSM with unmapped satId=%u", satId);
        return;
    }
    if (QzssDcr::beginReceiveBatch()) {
        for (unsigned i = 0; i < sizeof(pkt); ++i)
            QzssDcr::consumeByte(pkt[i]);
    }
}

void handleLine(char *text)
{
    // Version reply contains commas ("$GPTXT,01,01,02,SW=URANUS6,V6.3.8.0*cs"), so match "SW=".
    if (strncmp(text, "$GPTXT", 6) == 0) {
        const char *sw = strstr(text, "SW=");
        if (sw) {
            if (strncmp(sw + 3, "URANUS6", 7) == 0)
                uranus6 = true;
            LOG_INFO("AT6668 firmware: %s (L1S needs V6.3.8.0+)", sw + 3);
        }
        return;
    }
    if (strncmp(text, "$QZQSM", 6) != 0)
        return;

    hasInitOrQzqsm = true;
    lastQzqsmMs = Time::getMillis();

    unsigned satId = 0;
    uint8_t frame[32] = {};
    const auto result = At6668L1sCodec::parseQzqsmLine(text, satId, frame);
#if GPS_DEBUG
    const bool dumpRaw =
        result == At6668L1sCodec::ParseResult::InvalidChecksum || result == At6668L1sCodec::ParseResult::InvalidFormat ||
        (result == At6668L1sCodec::ParseResult::Frame && (((frame[1] >> 2) & 0x3fu) == 43 || ((frame[1] >> 2) & 0x3fu) == 44));
    if (dumpRaw) {
        char hex[2 * sizeof(line) + 1];
        formatGpsHex(reinterpret_cast<const uint8_t *>(text), std::strlen(text), hex);
        LOG_DEBUG_GPS("AT6668 UART QZQSM %s raw: %s", result == At6668L1sCodec::ParseResult::Frame ? "valid" : "invalid", hex);
    }
#endif
    if (result == At6668L1sCodec::ParseResult::InvalidChecksum) {
        LOG_WARN("AT6668: $QZQSM checksum mismatch");
        return;
    }
    if (result != At6668L1sCodec::ParseResult::Frame)
        return;

    frames++;
    const unsigned mt = (frame[1] >> 2) & 0x3f;
    LOG_INFO("AT6668 $QZQSM sat=%u mt=%u frames=%lu en=%u", satId, mt, (unsigned long)frames, At6668L1s::receptionOn() ? 1 : 0);
    if (At6668L1s::receptionOn())
        feedFrame(satId, frame);
}

void persistSettingsWord(unsigned w, bool updateReceiver)
{
    config.position.gps_attempt_time = w;
    At6668L1s::applySettings();
    if (gps && config.position.gps_mode == meshtastic_Config_PositionConfig_GpsMode_ENABLED) {
        gps->wakeThread();
        if (updateReceiver)
            gps->requestQzssConfigUpdate();
    }
    if (nodeDB)
        nodeDB->saveToDisk(SEGMENT_CONFIG);
}
} // namespace

bool At6668L1s::receptionOn()
{
    unsigned w = settingsWord();
    return (w & 0x7f) > 0 && (w & 0x7f) <= 120;
}

uint8_t At6668L1s::postingChannel()
{
    return static_cast<uint8_t>((settingsWord() >> 9) & 7);
}

bool At6668L1s::setReceptionEnabled(bool enabled)
{
    unsigned w = settingsWord();
    if (enabled) {
        if ((w & 0x7f) == 0)
            w = (w & ~0x7fu) | (lastMinutes & 0x7f);
    } else {
        if (w & 0x7f)
            lastMinutes = w & 0x7f;
        w &= ~0x7fu;
    }
    persistSettingsWord(w, true);
    return true;
}

bool At6668L1s::setPostingChannel(uint8_t channel)
{
    if (channel > 7)
        return false;
    unsigned w = settingsWord();
    w = (w & ~(7u << 9)) | (static_cast<unsigned>(channel) << 9);
    QzssDcr::markChannelDefaultMigrated();
    persistSettingsWord(w, false);
    return true;
}

void At6668L1s::applySettings()
{
    unsigned w = settingsWord();
    unsigned ch = (w >> 9) & 7;
    const bool on = receptionOn();
    QzssDcr::setCmdPosting(channelOk(ch) ? static_cast<int>(ch) : -1, on, (w & 0x2000) != 0);
    if (gps && gps->supportsL1sReception() && QzssDcr::isEnabled() != on)
        QzssDcr::setEnabled(on);
}

void At6668L1s::markInitSent()
{
    hasInitOrQzqsm = true;
    lastQzqsmMs = Time::getMillis();
}

bool At6668L1s::initStale()
{
    return !hasInitOrQzqsm || Throttle::hasElapsed(lastQzqsmMs, QZQSM_STALE_MS);
}

bool At6668L1s::uranus6Detected()
{
    return uranus6;
}

void At6668L1s::feedByte(uint8_t byte)
{
    char c = static_cast<char>(byte);
    if (c == '$') {
        // Resync on NMEA start so preceding binary CASIC ACKs or truncated lines cannot corrupt $QZQSM.
        lineLen = 0;
        line[lineLen++] = c;
        return;
    }
    if (c == '\n') {
        line[lineLen] = '\0';
        if (lineLen && line[lineLen - 1] == '\r')
            line[--lineLen] = '\0';
        if (lineLen)
            handleLine(line);
        lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
        line[lineLen++] = c;
    } else {
        lineLen = 0;
    }
}
#endif // L1S_AT6668
