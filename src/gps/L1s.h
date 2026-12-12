#pragma once
#include "Channels.h"
#include "GPSLog.h"
#include "MeshService.h"
#include "PowerStatus.h"
#include "QzssDcr.h"
#include "Router.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include <cstring>

namespace L1s
{
static uint32_t start;
static bool running;
static uint32_t count43, count44, lastSeenMs, lastPrn;
static uint32_t lastDc, lastRc, rejected;
static uint32_t lastStatusMs;
static bool hasStatusMs;
static uint32_t seenPrns[8];
static unsigned seenPrnCount;
static uint32_t lastMt;
static bool activeDiagActive;
static uint32_t activeDiagEndMs, nextDiagMs;
static uint32_t uartBytes, frames2017, framesBad, lastFrameMs;
static bool hasFrameMs;
static bool pairRestart;
static bool activeWindowOpen;
static uint32_t activeUntilMs;

static unsigned settings()
{
    return config.position.gps_attempt_time;
}

// Low 16 bits of gps_attempt_time (magic 0x4C53 in high 16):
// bit0-6 minutes (1-120), bit8 USB-continuous, bit9-11 channel (0-7),
// bit13 Debug, bit14 active trigger, bit7/12 active duration code, bit15 dedup reset.
static unsigned minutes()
{
    return settings() & 0x7f;
}

static unsigned activeMinutes(unsigned w)
{
    static const unsigned table[4] = {1, 3, 5, 10};
    return table[((w >> 7) & 1) | (((w >> 12) & 1) << 1)];
}

static bool enabled()
{
    unsigned w = settings();
    return (w >> 16) == 0x4c53 && !(w & 0x8000) && minutes() > 0 && minutes() <= 120 && !config.position.fixed_position;
}

static bool debug()
{
    return (settings() & 0x2000) != 0;
}

static bool active()
{
    if (!activeWindowOpen)
        return false;
    if (Throttle::deadlinePassed(activeUntilMs)) {
        activeWindowOpen = false;
        return false;
    }
    return true;
}

static uint32_t period()
{
    return Default::getConfiguredOrDefaultMs(config.position.gps_update_interval, default_gps_update_interval);
}

static bool continuous()
{
    return (((settings() & 256) != 0) && ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0)) ||
           minutes() * 60000UL >= period();
}

static bool receiving()
{
    return enabled() || active();
}

static bool due()
{
    return active() || continuous() || Throttle::hasElapsed(start, period());
}

static bool done()
{
    return !active() && !continuous() && Throttle::hasElapsed(start, minutes() * 60000UL);
}

static unsigned channel()
{
    return (settings() >> 9) & 7;
}

static bool channelOk(unsigned ch)
{
    return ch && ch < channels.getNumChannels() && channels.getByIndex(ch).role == meshtastic_Channel_Role_SECONDARY && service &&
           router;
}

static void syncQzssDcr()
{
    unsigned ch = channel();
    QzssDcr::setT1000ePosting(channelOk(ch) ? static_cast<int>(ch) : -1, enabled() || active(), debug() || active());
}

struct Outbox {
    char text[200];
    uint8_t channel;
};
static Outbox outbox[8];
static unsigned outHead, outTail;
static uint32_t lastSendMs;
static bool hasSendMs;

static void sendNow(unsigned ch, const char *text, bool ccToPhone = true)
{
    auto packet = router->allocForSending();
    if (!packet)
        return;
    packet->channel = ch;
    packet->to = NODENUM_BROADCAST;
    packet->want_ack = false;
    packet->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
    auto &body = packet->decoded.payload;
    body.size = snprintf(reinterpret_cast<char *>(body.bytes), sizeof(body.bytes), "%s", text);
    service->sendToMesh(packet, RX_SRC_LOCAL, ccToPhone);
    lastSendMs = Time::getMillis();
    hasSendMs = true;
}

static void drainOutbox()
{
    if (outHead == outTail)
        return;
    if (hasSendMs && Throttle::isWithinTimespanMs(lastSendMs, 5000UL))
        return;
    sendNow(outbox[outHead].channel, outbox[outHead].text);
    outHead = (outHead + 1) % 8;
}

static void sendDiag(const char *text)
{
    if (!service || !router)
        return;
    auto packet = router->allocForSending();
    if (packet) {
        packet->channel = channel();
        packet->to = NODENUM_BROADCAST;
        packet->want_ack = false;
        packet->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
        auto &body = packet->decoded.payload;
        body.size = snprintf(reinterpret_cast<char *>(body.bytes), sizeof(body.bytes), "%s", text);
        service->sendToPhone(packet);
    }
}

static void postStatus(bool toPhone)
{
    const uint32_t now = Time::getMillis();
    lastStatusMs = now;
    hasStatusMs = true;
    const bool usb = (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
    const int batt = powerStatus && powerStatus->getHasBattery() ? powerStatus->getBatteryChargePercent() : -1;
    const uint32_t ago = lastSeenMs ? uint32_t(now - lastSeenMs) / 1000 : 0;
    char prns[48] = "";
    unsigned o = 0;
    for (unsigned i = 0; i < seenPrnCount && o < 40; i++)
        o += snprintf(prns + o, sizeof(prns) - o, "%s%lu", i ? "," : "", (unsigned long)seenPrns[i]);
    const bool isActive = active();
    const unsigned long remainSec = isActive ? static_cast<unsigned long>(uint32_t(activeUntilMs - now) / 1000) : 0UL;
    char text[260];
    snprintf(text, sizeof(text),
             "[QZSS] L1SSTAT run=%u cont=%u usb=%u batt=%d prn=%lu prns=%s mt=%lu mt43=%lu mt44=%lu ago=%lus ch=%u min=%u "
             "per=%lus dc=%lu rc=%lu rej=%lu dbg=%u act=%u remain=%lus en=%u uart=%lu f17=%lu bad=%lu sats=%d fix=%d",
             running ? 1 : 0, continuous() ? 1 : 0, usb ? 1 : 0, batt, (unsigned long)lastPrn, seenPrnCount ? prns : "-",
             (unsigned long)lastMt, (unsigned long)count43, (unsigned long)count44, (unsigned long)ago, channel(), minutes(),
             (unsigned long)(period() / 1000), (unsigned long)lastDc, (unsigned long)lastRc, (unsigned long)rejected,
             debug() ? 1 : 0, isActive ? 1 : 0, remainSec, enabled() ? 1 : 0, (unsigned long)uartBytes, (unsigned long)frames2017,
             (unsigned long)framesBad, gps ? (int)gps->p.sats_in_view : -1, gps ? (int)gps->p.fix_quality : -1);
    LOG_INFO("%s", text);
    if (toPhone)
        sendDiag(text);
}

static void tick()
{
    drainOutbox();
    unsigned w = settings();
    bool magic = (w >> 16) == 0x4c53;
    if (magic && (w & 0x8000)) {
        config.position.gps_attempt_time &= ~0x8000u;
        bool ok = QzssDcr::resetDedupCache();
        sendDiag(ok ? "[QZSS] L1S dedup cache reset" : "[QZSS] L1S dedup cache reset failed (not ready)");
        w = settings();
    }
    bool trigger = magic && (w & 0x4000);
    if (trigger) {
        config.position.gps_attempt_time &= ~(0x4000u | 0x1000u | 0x80u);
        if (!active()) {
            const uint32_t now = Time::getMillis();
            unsigned mins = activeMinutes(w);
            activeUntilMs = now + mins * 60000UL;
            activeWindowOpen = true;
            activeDiagEndMs = activeUntilMs;
            activeDiagActive = true;
            nextDiagMs = now + 60000UL;
            if (int32_t(nextDiagMs - activeDiagEndMs) > 0)
                nextDiagMs = activeDiagEndMs;
            seenPrnCount = 0;
            pairRestart = true;
            syncQzssDcr();
            return;
        }
    }
    syncQzssDcr();
    const uint32_t now = Time::getMillis();
    if (activeDiagActive && Throttle::deadlinePassedAt(now, nextDiagMs)) {
        postStatus(true);
        if (Throttle::deadlinePassedAt(now, activeDiagEndMs)) {
            activeDiagActive = false;
        } else {
            nextDiagMs += 60000UL;
            if (int32_t(nextDiagMs - activeDiagEndMs) > 0)
                nextDiagMs = activeDiagEndMs;
        }
        return;
    }
    if (!enabled() && !active())
        return;
    if (hasStatusMs && Throttle::isWithinTimespanMs(lastStatusMs, 60000UL))
        return;
    postStatus(false);
}

static uint32_t crc24q(const uint8_t *frame)
{
    uint32_t crc = 0;
    for (unsigned i = 0; i < 226; i++) {
        unsigned bit = (frame[i >> 3] >> (7 - (i & 7))) & 1;
        unsigned top = (crc >> 23) & 1;
        crc = ((crc << 1) & 0xffffff);
        if (top ^ bit)
            crc ^= 0x864cfb;
    }
    return crc;
}

static uint8_t prnToSvId(unsigned prn)
{
    if (prn >= 1 && prn <= 10)
        return static_cast<uint8_t>(prn);
    if (prn >= 183 && prn <= 192)
        return static_cast<uint8_t>(prn - 182);
    if (prn >= 193 && prn <= 202)
        return static_cast<uint8_t>(prn - 192);
    return 0;
}

static void feedQzssDcr(unsigned mt, uint8_t svId, const uint8_t *p)
{
    if (!svId || svId > 10)
        return;
    uint8_t frame[32] = {};
    unsigned pos = 0;
    auto put = [&](uint32_t v, unsigned n) {
        for (unsigned i = 0; i < n; i++) {
            unsigned b = (v >> (n - 1 - i)) & 1;
            frame[pos >> 3] |= b << (7 - (pos & 7));
            pos++;
        }
    };
    put(0x53, 8);
    put(mt, 6);
    for (unsigned i = 0; i < 212; i++)
        put((p[i >> 3] >> (7 - (i & 7))) & 1, 1);
    put(crc24q(frame), 24);
    uint8_t pkt[8 + 40] = {0xb5, 0x62, 0x02, 0x13, 40, 0, 5, svId, 1, 0, 8, 0, 0, 0};
    for (unsigned w = 0; w < 8; w++)
        for (unsigned i = 0; i < 4; i++)
            pkt[14 + w * 4 + i] = frame[w * 4 + (3 - i)];
    uint8_t a = 0, b = 0;
    for (unsigned i = 2; i < 46; i++) {
        a += pkt[i];
        b += a;
    }
    pkt[46] = a;
    pkt[47] = b;
    if (QzssDcr::beginReceiveBatch()) {
        for (unsigned i = 0; i < 48; i++)
            QzssDcr::consumeByte(pkt[i]);
    }
}

static void report(unsigned mt, unsigned prn, const uint8_t *p)
{
    LOG_INFO("L1S frame mt=%u prn=%u dc=%u rc=%u", mt, prn, (p[0] >> 1) & 15, p[0] >> 5);
    if (mt == 43)
        count43++;
    else if (mt == 44)
        count44++;
    lastSeenMs = Time::getMillis();
    lastMt = mt;
    if (prn) {
        lastPrn = prn;
        bool known = false;
        for (unsigned i = 0; i < seenPrnCount; i++)
            if (seenPrns[i] == prn)
                known = true;
        if (!known && seenPrnCount < 8)
            seenPrns[seenPrnCount++] = prn;
    }
    const uint8_t svId = prnToSvId(prn);
    if (!svId) {
        rejected++;
        return;
    }
    unsigned rc = p[0] >> 5, dc = (p[0] >> 1) & 15;
    if (mt == 43) {
        lastDc = dc;
        lastRc = rc;
    }
    if (mt == 43 && (!rc || !dc)) {
        rejected++;
        return;
    }
    if (mt == 44) {
        bool allZero = (p[26] & 0xF0) == 0;
        for (unsigned i = 0; i < 26 && allZero; i++)
            if (p[i])
                allZero = false;
        if (allZero)
            return;
    }
    syncQzssDcr();
    feedQzssDcr(mt, svId, p);
}
#include "L1sParser.h"
} // namespace L1s
