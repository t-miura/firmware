#include "JapanTxHook.h"
#include "GfskCarrierSenseBw.h"
#include "NodeDB.h"
#include "RadioInterface.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include <algorithm>
#include <cstdint>

JapanTxHook *japanTxHook = nullptr;
// Persist mandatory 50ms post-TX pause across dynamic hook recreations (e.g. MeshBeacon region switches).
static uint32_t lastTxEndTime = 0;
static bool pauseArmed = false;

void initJapanTxHook()
{
    bool shouldBeActive = JapanTxHook::isJapanRegion();
    if (shouldBeActive && !japanTxHook)
        japanTxHook = new JapanTxHook();
    else if (!shouldBeActive && japanTxHook) {
        delete japanTxHook;
        japanTxHook = nullptr;
    }
}

JapanTxHook::JapanTxHook() : RadioTxHook(HookOrder::Tail, /*isCarrierSense=*/true)
{
    if (pauseArmed && Throttle::hasElapsed(lastTxEndTime, INTER_TX_PAUSE_MS))
        pauseArmed = false;
}

JapanTxHook::~JapanTxHook()
{
    if (japanTxHook == this)
        japanTxHook = nullptr;
}

void JapanTxHook::resetPauseState()
{
    lastTxEndTime = 0;
    pauseArmed = false;
}

uint32_t JapanTxHook::getLastTxEndTime() const
{
    return lastTxEndTime;
}

void JapanTxHook::setLastTxEndTime(uint32_t t)
{
    lastTxEndTime = t;
    pauseArmed = (t != 0);
}

void JapanTxHook::reset()
{
    resetPauseState();
    backoffStartMs = 0;
    backoffDurationMs = 0;
    backoffArmed = false;
    busyCount = 0;
    consecutiveCsFaults = 0;
    backoffPacket = nullptr;
}

bool JapanTxHook::isJapanRegion()
{
    if (config.lora.region == meshtastic_Config_LoRaConfig_RegionCode_JP)
        return true;
    if (myRegion && myRegion->code == meshtastic_Config_LoRaConfig_RegionCode_JP)
        return true;
    return false;
}

uint32_t JapanTxHook::getTxPauseDurationMs()
{
    return isJapanRegion() ? INTER_TX_PAUSE_MS : 0;
}

uint32_t JapanTxHook::getTxPauseDurationMs(meshtastic_Config_LoRaConfig_RegionCode region)
{
    return (region == meshtastic_Config_LoRaConfig_RegionCode_JP) ? INTER_TX_PAUSE_MS : 0;
}

uint32_t JapanTxHook::getMaxTxDurationMs()
{
    return isJapanRegion() ? MAX_TX_DURATION_MS : UINT32_MAX;
}

uint32_t JapanTxHook::getMaxTxDurationMs(meshtastic_Config_LoRaConfig_RegionCode region)
{
    return (region == meshtastic_Config_LoRaConfig_RegionCode_JP) ? MAX_TX_DURATION_MS : UINT32_MAX;
}

uint32_t JapanTxHook::computeBackoffMs(uint32_t count)
{
    if (count == 0)
        return 0;
    uint32_t shift = (count > 8) ? 8 : count;
    uint32_t maxBackoff = std::min((uint32_t)(BACKOFF_BASE_MS * (1u << shift)), BACKOFF_MAX_MS);
    uint32_t minBackoff = maxBackoff / 2;
    return (uint32_t)random(minBackoff, maxBackoff + 1);
}

bool JapanTxHook::performCarrierSense(RadioInterface *iface, bool rearmRxOnClear)
{
    if (!iface || inCarrierSense)
        return false;

    struct ReentryGuard {
        bool &active;
        explicit ReentryGuard(bool &flag) : active(flag) { active = true; }
        ~ReentryGuard() { active = false; }
    } reentryGuard(inCarrierSense);

    struct CarrierSenseGuard {
        RadioInterface *iface;
        bool entryFault = false;
        bool entered = false;
        bool exited = false;
        CarrierSenseGuard(RadioInterface *i, float targetBwKHz)
            : iface(i), entered(i && i->enterCarrierSense(targetBwKHz, &entryFault))
        {
        }
        bool exit(bool rearmRx)
        {
            if (!entered || exited || !iface)
                return true;
            exited = true;
            return iface->exitCarrierSense(rearmRx);
        }
        ~CarrierSenseGuard() { (void)exit(true); }
    };

    auto recordCsFault = [&]() {
        if (consecutiveCsFaults < UINT8_MAX)
            consecutiveCsFaults++;
        if (consecutiveCsFaults >= MAX_CONSECUTIVE_CS_FAULTS) {
            consecutiveCsFaults = 0;
            iface->notifyCarrierSenseFault();
        }
    };

    const float targetBwKHz = computeBondedCarrierSenseBwKHz(iface->getBandwidthKHz());
    int16_t maxRssi = INT16_MIN;
    uint32_t sampleCount = 0;
    {
        CarrierSenseGuard guard(iface, targetBwKHz);
        if (!guard.entered) {
            if (guard.entryFault) {
                LOG_WARN("JP LBT: failed to enter carrier sense mode");
                recordCsFault();
            } else {
                LOG_DEBUG_RADIO("JP LBT: carrier sense deferred, radio busy");
            }
            return false;
        }

        const uint32_t start = Time::getMillis();
        while (!Throttle::hasElapsed(start, CARRIER_SENSE_TIME_MS)) {
            const int16_t rssi = iface->getCurrentRSSI();
            if (isValidRssi(rssi)) {
                sampleCount++;
                maxRssi = std::max(maxRssi, rssi);
                if (rssi >= CARRIER_SENSE_THRESHOLD_DBM) {
                    consecutiveCsFaults = 0;
                    LOG_INFO("JP LBT: carrier sensed during 5ms window (RSSI %d dBm >= %d dBm)", rssi,
                             CARRIER_SENSE_THRESHOLD_DBM);
                    if (!guard.exit(true)) {
                        LOG_ERROR("JP LBT: failed to restore LoRa after busy carrier sense");
                        recordCsFault();
                    }
                    return false;
                }
            }
            delayMicroseconds(250);
        }

        // Check inside guard scope so 0 valid samples restores RX/LNA before recording a fault.
        if (sampleCount == 0) {
            LOG_WARN("JP LBT: no valid RSSI sample obtained during 5ms window");
            (void)guard.exit(true);
            recordCsFault();
            return false;
        }
        if (!guard.exit(rearmRxOnClear)) {
            LOG_ERROR("JP LBT: failed to restore LoRa after carrier sense, aborting TX");
            recordCsFault();
            return false;
        }
    }
    consecutiveCsFaults = 0;
    LOG_DEBUG_RADIO("JP LBT: G/FSK sense clear (bw=%dkHz, max=%ddBm < %ddBm, n=%u)", static_cast<int>(targetBwKHz), maxRssi,
                    CARRIER_SENSE_THRESHOLD_DBM, (unsigned)sampleCount);
    return true;
}

RadioTxHook::PreTxAction JapanTxHook::preStageTransmit(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    (void)iface;
    if (!isJapanRegion() || !p)
        return PRETX_SEND;

    const uint32_t now = Time::getMillis();
    if (pauseArmed) {
        if (Throttle::remainingMsAt(now, lastTxEndTime, getTxPauseDurationMs()) > 0) {
            return PRETX_DEFER;
        }
        pauseArmed = false;
    }

    if (backoffArmed) {
        if (Throttle::remainingMsAt(now, backoffStartMs, backoffDurationMs) > 0) {
            return PRETX_DEFER;
        }
        backoffStartMs = 0;
        backoffDurationMs = 0;
        backoffArmed = false;
        backoffPacket = nullptr;
    }

    // Skip 5ms G/FSK LBT scan at ISR_TX; full carrier sense runs after CAD at TRANSMIT_DELAY_COMPLETED.
    return PRETX_SEND;
}

RadioTxHook::PreTxAction JapanTxHook::beforeTransmit(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    (void)iface;
    if (!isJapanRegion() || !p)
        return PRETX_SEND;

    const uint32_t now = Time::getMillis();
    if (pauseArmed) {
        const uint32_t pauseRem = Throttle::remainingMsAt(now, lastTxEndTime, getTxPauseDurationMs());
        if (pauseRem > 0) {
            LOG_INFO("JP LBT: deferring packet 0x%08x for mandatory 50ms pause (remaining %ums)", p->id, pauseRem);
            return PRETX_DEFER;
        }
        pauseArmed = false;
    }

    if (backoffArmed) {
        const uint32_t backoffRem = Throttle::remainingMsAt(now, backoffStartMs, backoffDurationMs);
        if (backoffRem > 0) {
            LOG_INFO("JP LBT: deferring packet 0x%08x during LBT backoff (remaining %ums)", p->id, backoffRem);
            return PRETX_DEFER;
        }
        backoffStartMs = 0;
        backoffDurationMs = 0;
        backoffArmed = false;
        backoffPacket = nullptr;
    }

    return PRETX_SEND;
}

RadioTxHook::PreTxAction JapanTxHook::checkCarrierSense(RadioInterface *iface, meshtastic_MeshPacket *p)
{
    if (!isJapanRegion() || !p)
        return PRETX_SEND;

    if (!performCarrierSense(iface, /*rearmRxOnClear=*/false)) {
        busyCount++;
        const uint32_t backoffMs = computeBackoffMs(busyCount);
        backoffStartMs = Time::getMillis();
        backoffDurationMs = backoffMs;
        backoffArmed = true;
        backoffPacket = p;
        LOG_INFO("JP LBT: channel busy (attempt %u), backing off %ums for packet 0x%08x", busyCount, backoffMs, p->id);
        return PRETX_DEFER;
    }

    busyCount = 0;
    backoffStartMs = 0;
    backoffDurationMs = 0;
    backoffArmed = false;
    backoffPacket = nullptr;
    LOG_DEBUG_RADIO("JP LBT: carrier sense clear (5ms window), transmit permitted for packet 0x%08x", p->id);
    return PRETX_SEND;
}

uint32_t JapanTxHook::getDeferDelayMs(uint32_t now) const
{
    if (!isJapanRegion())
        return 0;

    uint32_t remaining = 0;
    if (pauseArmed)
        remaining = Throttle::remainingMsAt(now, lastTxEndTime, getTxPauseDurationMs());
    if (backoffArmed)
        remaining = std::max(remaining, Throttle::remainingMsAt(now, backoffStartMs, backoffDurationMs));
    return remaining;
}

void JapanTxHook::onTransmit(const meshtastic_MeshPacket *p, bool completed)
{
    (void)p;
    if (!completed || !isJapanRegion())
        return;
    busyCount = 0;
    backoffStartMs = 0;
    backoffDurationMs = 0;
    backoffArmed = false;
    backoffPacket = nullptr;
    lastTxEndTime = Time::getMillis();
    pauseArmed = true;
}

void JapanTxHook::postTransmit(RadioInterface *iface, const meshtastic_MeshPacket *p)
{
    (void)iface;
    (void)p;
    if (!isJapanRegion())
        return;
    busyCount = 0;
    backoffStartMs = 0;
    backoffDurationMs = 0;
    backoffArmed = false;
    backoffPacket = nullptr;
    lastTxEndTime = Time::getMillis();
    pauseArmed = true;
}

void JapanTxHook::packetReleased(RadioInterface *iface, const meshtastic_MeshPacket *p)
{
    (void)iface;
    // Compare pointer identity only so cancelling a packet behind txQueue.front() leaves active backoff intact.
    if (p && p == backoffPacket) {
        busyCount = 0;
        backoffStartMs = 0;
        backoffDurationMs = 0;
        backoffArmed = false;
        backoffPacket = nullptr;
    }
}
