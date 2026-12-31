// ARIB STD-T108 Japan regulatory compliance tests: bonded unit-channel G/FSK carrier-sense
// bandwidth selection, discrete per-chip RX BW selectors, two-stage carrier-sense split
// (timer-only beforeTransmit()/preStageTransmit() vs post-CAD checkCarrierSense()),
// exitCarrierSense(bool rearmRx) clear/busy/no-sample symmetry, inter-transmission 50 ms pause
// (including #12446 persistence across MeshBeacon-style region switches), exponential backoff,
// deterministic Tail hook ordering, carrierSenseHookCount / non-JP zero-overhead isolation, and
// SimRadio JP TX pipeline ordering.
//
// Why: Japan's 920 MHz ARIB STD-T108 rules require 5 ms RSSI carrier sensing at -80 dBm over the
// full bonded unit-channel width (200 kHz * n) in G/FSK mode (with external FEM LNA and modem Rx
// boost disabled, so raw RSSI is compared directly against -80 dBm with zero offset), a 50 ms
// quiet pause after every TX, and exponential backoff on busy channels, while leaving non-JP
// regions completely untouched with zero virtual calls or SPI/I2C overhead.
//
// Regressions guarded:
//   - RadioLib's midpoint findRxBw() rounding 200 -> 187.2 kHz or 400 -> 373.6 kHz (narrower than
//     the bonded unit channel), or failing to clamp to chip hardware maximums.
//   - Re-introducing a fixed LNA RSSI offset (e.g. -16 dB) that would shift the -80 dBm gate.
//   - Unbalanced enterCarrierSense() / exitCarrierSense() calls, calling exitCarrierSense() when
//     enterCarrierSense() failed, or passing rearmRx=false on busy / 0-valid-sample exits.
//   - Running the 5 ms G/FSK carrier-sense scan inside beforeTransmit() or ISR_TX preStageTransmit()
//     instead of gating only pause/backoff there and running LBT after CAD in checkCarrierSense().
//   - #12446: losing the mandatory 50 ms pause when MeshBeaconTxHook::packetReleased() switches
//     region back to non-JP and deletes JapanTxHook before the next JP packet arrives, or arming
//     the 50 ms pause when packetReleased() fires without postTransmit() on a failed TX start.
//   - Hook registration order inversion: Head hooks (MeshBeaconTxHook / QzssDcr::ForwardingThread)
//     must always execute before Tail-registered JapanTxHook regardless of registration order.
//   - Non-JP regions (US, EU_868, ANZ, UNSET) having carrierSenseHookCount != 0, traversing
//     checkCarrierSense hooks, entering G/FSK carrier sense, or incurring TX pause/defer.

#include "Arduino.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "Router.h"
#include "TestUtil.h"
#include "UptimeClock.h"
#include "airtime.h"
#include "configuration.h"
#include "mesh/MeshRadio.h"
#include "mesh/MeshService.h"
#include "mesh/RadioInterface.h"
#include "mesh/RadioTxHook.h"
#include "mesh/Throttle.h"
#include "mesh/regulatory/GfskCarrierSenseBw.h"
#include "mesh/regulatory/JapanRegulatory.h"
#include "mesh/regulatory/JapanTxHook.h"
#if ARCH_PORTDUINO
#include "platform/portduino/SimRadio.h"
#endif
#include "support/MockMeshService.h"
#include <cmath>
#include <string>
#include <unity.h>
#include <vector>

namespace
{

class MockRadioInterface : public RadioInterface
{
  public:
    int16_t rssiToReturn = -100;
    std::vector<int16_t> rssiSequence;
    size_t sequenceIndex = 0;
    uint32_t sampleCount = 0;

    bool enterCarrierSenseReturn = true;
    bool enterCarrierSenseFault = true;
    bool exitCarrierSenseReturn = true;
    bool inCarrierSenseMode = false;
    uint32_t enterCarrierSenseCount = 0;
    uint32_t exitCarrierSenseCount = 0;
    bool lastExitRearmRx = true;
    uint32_t exitRearmTrueCount = 0;
    uint32_t exitRearmFalseCount = 0;
    uint32_t faultNotifyCount = 0;
    float lastTargetCenterMHz = 0.0f;
    float lastTargetDscBwKHz = 0.0f;
    uint32_t samplesInCarrierSense = 0;
    uint32_t samplesOutsideCarrierSense = 0;
    JapanTxHook *reentrantHook = nullptr;
    bool reentrantCalled = false;
    bool reentrantResult = true;

    MockRadioInterface() { savedFreq = 920.625f; }

    void setBwForTest(float b) { bw = b; }
    void setFreqForTest(float f) { savedFreq = f; }

    bool enterCarrierSense(float centerFreqMHz, float targetDscBwKHz, bool *outFault = nullptr) override
    {
        enterCarrierSenseCount++;
        lastTargetCenterMHz = centerFreqMHz;
        lastTargetDscBwKHz = targetDscBwKHz;
        if (!enterCarrierSenseReturn) {
            if (outFault)
                *outFault = enterCarrierSenseFault;
            inCarrierSenseMode = false;
            return false;
        }
        if (outFault)
            *outFault = false;
        inCarrierSenseMode = true;
        return true;
    }

    bool exitCarrierSense(bool rearmRx = true) override
    {
        exitCarrierSenseCount++;
        lastExitRearmRx = rearmRx;
        if (rearmRx)
            exitRearmTrueCount++;
        else
            exitRearmFalseCount++;
        inCarrierSenseMode = false;
        return exitCarrierSenseReturn;
    }

    void notifyCarrierSenseFault() override { faultNotifyCount++; }

    int16_t getCurrentRSSI() override
    {
        sampleCount++;
        if (reentrantHook && !reentrantCalled) {
            reentrantCalled = true;
            reentrantResult = reentrantHook->performCarrierSense(this);
        }
        if (inCarrierSenseMode) {
            samplesInCarrierSense++;
        } else {
            samplesOutsideCarrierSense++;
        }
        if (sampleCount % 4 == 0) {
            Time::advanceTestMillis(1);
        }
        if (!rssiSequence.empty()) {
            if (sequenceIndex < rssiSequence.size()) {
                return rssiSequence[sequenceIndex++];
            }
            return rssiSequence.back();
        }
        return rssiToReturn;
    }

    uint32_t packetTimeToReturn = 10;

    uint32_t getPacketTime(uint32_t totalPacketLen, bool received = false) override
    {
        (void)totalPacketLen;
        (void)received;
        return packetTimeToReturn;
    }

    float getBw() const { return bw; }
    uint8_t getSf() const { return sf; }
    uint8_t getCr() const { return cr; }
    int8_t getPower() const { return power; }
    void limitPowerPublic(int8_t loraMaxPower) { limitPower(loraMaxPower); }

    ErrorCode send(meshtastic_MeshPacket *p) override
    {
        (void)p;
        return ERRNO_OK;
    }
};

void setRegion(meshtastic_Config_LoRaConfig_RegionCode code)
{
    config.lora.region = code;
    initRegion();
}

#if ARCH_PORTDUINO
class TestSimRadio : public SimRadio
{
  public:
    uint32_t enterCount = 0;
    uint32_t exitCount = 0;
    bool lastExitRearmRx = true;
    uint32_t exitRearmTrueCount = 0;
    uint32_t exitRearmFalseCount = 0;
    uint32_t channelActiveCount = 0;
    uint32_t rssiCount = 0;
    float lastTargetCenterMHz = 0.0f;
    float lastTargetBwKHz = 0.0f;
    bool fakeChannelActive = false;
    int16_t rssiToReturn = -120;
    std::vector<std::string> *eventLog = nullptr;

    bool isChannelActive() override
    {
        channelActiveCount++;
        if (eventLog)
            eventLog->push_back("isChannelActive");
        return fakeChannelActive || SimRadio::isChannelActive();
    }

    bool enterCarrierSense(float centerFreqMHz, float targetDscBwKHz, bool *outFault = nullptr) override
    {
        enterCount++;
        lastTargetCenterMHz = centerFreqMHz;
        lastTargetBwKHz = targetDscBwKHz;
        if (eventLog)
            eventLog->push_back("enterCarrierSense");
        return SimRadio::enterCarrierSense(centerFreqMHz, targetDscBwKHz, outFault);
    }

    bool exitCarrierSense(bool rearmRx = true) override
    {
        exitCount++;
        lastExitRearmRx = rearmRx;
        if (rearmRx)
            exitRearmTrueCount++;
        else
            exitRearmFalseCount++;
        if (eventLog)
            eventLog->push_back(rearmRx ? "exitCarrierSense(true)" : "exitCarrierSense(false)");
        return SimRadio::exitCarrierSense(rearmRx);
    }

    int16_t getCurrentRSSI() override
    {
        rssiCount++;
        if (rssiCount % 4 == 0)
            Time::advanceTestMillis(1);
        return rssiToReturn;
    }

    int32_t stepOnce() { return runOnce(); }
};

MockMeshService *simTestService = nullptr;
Router *simTestRouter = nullptr;
AirTime *simTestAirTime = nullptr;
TestSimRadio *simTestRadio = nullptr;
MeshService *savedServicePtr = nullptr;
Router *savedRouterPtr = nullptr;
AirTime *savedAirTimePtr = nullptr;
bool simFixtureActive = false;

void drainSimQueues()
{
    if (!simTestService)
        return;
    while (meshtastic_MeshPacket *p = simTestService->getForPhone()) {
        simTestService->releaseToPool(p);
    }
    while (meshtastic_QueueStatus *qs = simTestService->getQueueStatusForPhone()) {
        simTestService->releaseQueueStatusToPool(qs);
    }
}

void teardownSimFixture()
{
    if (!simFixtureActive)
        return;
    drainSimQueues();
    delete simTestRadio;
    simTestRadio = nullptr;
    router = savedRouterPtr;
    delete simTestRouter;
    simTestRouter = nullptr;
    service = savedServicePtr;
    delete simTestService;
    simTestService = nullptr;
    airTime = savedAirTimePtr;
    delete simTestAirTime;
    simTestAirTime = nullptr;
    simFixtureActive = false;
}

void setupSimFixture()
{
    teardownSimFixture();
    channels.initDefaults();
    savedServicePtr = service;
    savedRouterPtr = router;
    savedAirTimePtr = airTime;
    service = simTestService = new MockMeshService();
    router = simTestRouter = new Router();
    airTime = simTestAirTime = new AirTime();
    simTestRadio = new TestSimRadio();
    simFixtureActive = true;
}
#endif

class CapturingComplianceService : public MeshService
{
  public:
    std::vector<std::string> messages;
    std::vector<meshtastic_ClientNotification_NotificationType> types;
    std::vector<meshtastic_LogRecord_Level> levels;

    void sendClientNotification(meshtastic_ClientNotification *n) override
    {
        messages.push_back(n->message);
        types.push_back(n->type);
        levels.push_back(n->level);
        releaseClientNotificationToPool(n);
    }
};

CapturingComplianceService *capturingComplianceService = nullptr;

} // namespace

void setUp(void)
{
    Time::useRealClock();
    Time::setTestMillis(10000);
    config.lora = meshtastic_Config_LoRaConfig_init_zero;
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
}

void tearDown(void)
{
#if ARCH_PORTDUINO
    teardownSimFixture();
#endif
    if (capturingComplianceService) {
        if (service == capturingComplianceService)
            service = nullptr;
        delete capturingComplianceService;
        capturingComplianceService = nullptr;
    }
    Time::useRealClock();
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_UNSET);
    initJapanTxHook();
    if (japanTxHook)
        japanTxHook->reset();
    JapanTxHook::resetPauseState();
}

// R2: Inter-Transmission Pause Duration Getter & Enforcement

void test_pause_duration_getter(void)
{
    TEST_ASSERT_EQUAL_UINT32(50, JapanTxHook::getTxPauseDurationMs(meshtastic_Config_LoRaConfig_RegionCode_JP));
    TEST_ASSERT_EQUAL_UINT32(0, JapanTxHook::getTxPauseDurationMs(meshtastic_Config_LoRaConfig_RegionCode_US));
    TEST_ASSERT_EQUAL_UINT32(0, JapanTxHook::getTxPauseDurationMs(meshtastic_Config_LoRaConfig_RegionCode_EU_868));

    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    TEST_ASSERT_EQUAL_UINT32(50, JapanTxHook::getTxPauseDurationMs());

    setRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    TEST_ASSERT_EQUAL_UINT32(0, JapanTxHook::getTxPauseDurationMs());
}

void test_pause_first_transmission_no_defer(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -95;

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x1001;

    // Node has not sent any packet yet (lastTxEndTime == 0); first TX must not defer
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
}

void test_pause_consecutive_transmission_held_before_50ms(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -95;

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x1001;
    Time::setTestMillis(1000);
    hook.postTransmit(&radio, &pkt1); // Packet 1 finished at t = 1000

    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x1002;

    // Attempt transmission 20ms later (t = 1020); 50ms pause not elapsed
    Time::setTestMillis(1020);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(0, pkt2.tx_after);
    TEST_ASSERT_EQUAL_UINT32(30, hook.getDeferDelayMs(1020));

    // Attempt transmission at 49ms (t = 1049); still inside quiet window
    Time::setTestMillis(1049);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(0, pkt2.tx_after);
    TEST_ASSERT_EQUAL_UINT32(1, hook.getDeferDelayMs(1049));

    // Attempt transmission at 50ms (t = 1050); pause elapsed -> allowed to proceed
    Time::setTestMillis(1050);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(1050));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt2));
}

void test_pause_does_not_shorten_existing_longer_tx_after(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -95;

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x1001;
    Time::setTestMillis(1000);
    hook.postTransmit(&radio, &pkt1);

    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x1002;
    pkt2.tx_after = 2000; // Existing late-rebroadcast deadline must remain untouched

    Time::setTestMillis(1020);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(2000, pkt2.tx_after);
    TEST_ASSERT_EQUAL_UINT32(30, hook.getDeferDelayMs(1020));
}

void test_failed_start_does_not_trigger_tx_pause(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -95;

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x1001;
    Time::setTestMillis(1000);

    // When startTransmit fails, only packetReleased is called (postTransmit is NOT called)
    hook.packetReleased(&radio, &pkt1);

    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x1002;

    // Immediately attempt next packet (t = 1005); since no transmit occurred, pause must NOT be triggered
    Time::setTestMillis(1005);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt2));
}

// R1: Continuous RSSI Carrier Sensing (5 ms window, -80 dBm threshold)

void test_carrier_sense_free_below_threshold(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -85;

    Time::setTestMillis(1000);
    TEST_ASSERT_TRUE(hook.performCarrierSense(&radio));
}

void test_carrier_sense_busy_at_threshold(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -80; // Exactly -80 dBm threshold per ARIB STD-T108

    Time::setTestMillis(1000);
    TEST_ASSERT_FALSE(hook.performCarrierSense(&radio));
}

void test_carrier_sense_busy_above_threshold(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -70; // Strong signal/interference

    Time::setTestMillis(1000);
    TEST_ASSERT_FALSE(hook.performCarrierSense(&radio));
}

void test_carrier_sense_busy_spike_during_window(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;
    // 20-sample sequence (5ms at 250us/sample): clear, spike on 9th sample (during 3rd ms), then clear
    radio.rssiSequence = {-90, -90, -90, -90, -90, -90, -90, -90, -75, -90, -90, -90, -90, -90, -90, -90, -90, -90, -90, -90};

    Time::setTestMillis(1000);
    TEST_ASSERT_FALSE(hook.performCarrierSense(&radio));
}

void test_carrier_sense_20_samples_clear_window(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -85;

    Time::setTestMillis(1000);
    TEST_ASSERT_TRUE(hook.performCarrierSense(&radio));
    // 5 ms window with 250 us sampling takes exactly 20 samples
    TEST_ASSERT_EQUAL_UINT32(20, radio.sampleCount);
}

void test_carrier_sense_threshold_boundaries(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;

    Time::setTestMillis(1000);
    radio.rssiToReturn = -81;
    TEST_ASSERT_TRUE_MESSAGE(hook.performCarrierSense(&radio), "-81 dBm must be considered free");

    Time::setTestMillis(1000);
    radio.rssiToReturn = -80;
    TEST_ASSERT_FALSE_MESSAGE(hook.performCarrierSense(&radio), "-80 dBm must be considered busy");

    Time::setTestMillis(1000);
    radio.rssiToReturn = -79;
    TEST_ASSERT_FALSE_MESSAGE(hook.performCarrierSense(&radio), "-79 dBm must be considered busy");
}

void test_before_transmit_busy_defers_and_backs_off(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -75; // Busy

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x2001;

    // Stage 1: beforeTransmit() and preStageTransmit() enforce timers only and never enter G/FSK sense
    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.preStageTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);

    // Stage 2: checkCarrierSense() performs 5 ms G/FSK LBT, exits with rearmRx=true on busy, and arms backoff
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);
    TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmTrueCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);
    TEST_ASSERT_TRUE(radio.lastExitRearmRx);
    // 1st backoff: range [250, 500]
    const uint32_t delay1 = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(delay1 >= 250);
    TEST_ASSERT_TRUE(delay1 <= 500);

    // While backoff is armed, beforeTransmit() and preStageTransmit() defer without scanning
    const uint32_t samplesAfterFirstSense = radio.sampleCount;
    Time::advanceTestMillis(10);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.preStageTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(samplesAfterFirstSense, radio.sampleCount);

    // 2nd consecutive busy (after 1st backoff has elapsed)
    Time::setTestMillis(6000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(2, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);
    TEST_ASSERT_EQUAL_UINT32(2, radio.exitRearmTrueCount);
    // 2nd backoff: range [500, 1000]
    const uint32_t delay2 = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(delay2 >= 500);
    TEST_ASSERT_TRUE(delay2 <= 1000);

    // Channel becomes free after 2nd backoff: checkCarrierSense() exits with rearmRx=false for immediate startSend()
    radio.rssiToReturn = -90;
    Time::setTestMillis(9000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(9000));
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmFalseCount);
    TEST_ASSERT_FALSE(radio.lastExitRearmRx);
}

void test_exponential_backoff_computation(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, JapanTxHook::computeBackoffMs(0));

    constexpr int NUM_BACKOFF_SAMPLES = 20;
    for (int i = 0; i < NUM_BACKOFF_SAMPLES; i++) {
        uint32_t b1 = JapanTxHook::computeBackoffMs(1);
        TEST_ASSERT_TRUE(b1 >= 250 && b1 <= 500);

        uint32_t b2 = JapanTxHook::computeBackoffMs(2);
        TEST_ASSERT_TRUE(b2 >= 500 && b2 <= 1000);

        uint32_t b3 = JapanTxHook::computeBackoffMs(3);
        TEST_ASSERT_TRUE(b3 >= 1000 && b3 <= 2000);

        uint32_t b4 = JapanTxHook::computeBackoffMs(4);
        TEST_ASSERT_TRUE(b4 >= 2000 && b4 <= 4000);

        // Clamping protects against bit-shift overflow
        uint32_t b10 = JapanTxHook::computeBackoffMs(10);
        TEST_ASSERT_TRUE(b10 >= 2000 && b10 <= 4000);
    }
}

// R3: Non-JP Region Isolation (Zero added delay, zero RSSI gating)

void test_non_jp_bypasses_carrier_sense(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -50; // Channel saturated with power

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x3001;

    // US region must ignore RSSI across both stages and return PRETX_SEND immediately
    Time::setTestMillis(1000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
}

void test_non_jp_bypasses_pause_enforcement(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    JapanTxHook hook;
    MockRadioInterface radio;

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x3001;
    Time::setTestMillis(1000);
    hook.postTransmit(&radio, &pkt1);

    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x3002;

    // Consecutive transmit attempt only 1ms after previous transmit
    Time::setTestMillis(1001);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt2));
}

// Edge Cases & Dispatcher Integration

void test_null_packet_is_noop(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -70;

    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, nullptr));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.preStageTransmit(&radio, nullptr));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.checkCarrierSense(&radio, nullptr));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
}

void test_dispatcher_integration(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -70; // Busy

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x4001;

    // Stage 1: beforeTransmit() enforces timers only and does not scan RSSI
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);

    // Stage 2: checkCarrierSense() scans and defers without mutating pkt.tx_after
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmTrueCount);
    const uint32_t backoff = RadioTxHooks::getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(backoff >= 250 && backoff <= 500);

    // Advance past backoff and clear channel
    Time::advanceTestMillis(backoff);
    radio.rssiToReturn = -90;
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmFalseCount);

    // Complete sending
    RadioTxHooks::postTransmit(&radio, &pkt);

    // Consecutive transmit immediately after must defer via beforeTransmit() & preStageTransmit() without scanning
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x4002;
    const uint32_t enterBeforePause = radio.enterCarrierSenseCount;
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(enterBeforePause, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, pkt2.tx_after);
    TEST_ASSERT_EQUAL_UINT32(50, RadioTxHooks::getDeferDelayMs(Time::getMillis()));
}

void test_millisecond_rollover_safety(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -90;

    // Near 32-bit wrap
    const uint32_t nearWrap = 0xFFFFFFE0u; // 32 ms before wrap
    Time::setTestMillis(nearWrap);

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x5001;
    hook.postTransmit(&radio, &pkt1);

    // 20 ms after transmit (still before wrap)
    Time::setTestMillis(nearWrap + 20);
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x5002;
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt2));

    // After wrap: 40 ms after transmit (total 40 < 50)
    const uint32_t pastWrap40 = nearWrap + 40; // 0x00000008 wrapped
    Time::setTestMillis(pastWrap40);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt2));

    // 55 ms after transmit (wrap passed, pause satisfied)
    const uint32_t pastWrap55 = nearWrap + 55;
    Time::setTestMillis(pastWrap55);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt2));
}

void test_carrier_sense_unavailable_and_invalid_rssi_does_not_block(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;

    // Transient 0 dBm (unavailable) alongside valid clear samples must not falsely trigger busy
    radio.rssiSequence = {-95, -95, JapanTxHook::RSSI_UNAVAILABLE, -95, -95};
    radio.sequenceIndex = 0;
    Time::setTestMillis(1000);
    TEST_ASSERT_TRUE_MESSAGE(hook.performCarrierSense(&radio), "0 dBm glitch alongside valid samples must not block");

    // Negative driver error codes (e.g. -706) alongside valid clear samples must not falsely trigger busy
    radio.rssiSequence = {-95, -95, JapanTxHook::RSSI_INVALID_DRIVER_ERROR, -95, -95};
    radio.sequenceIndex = 0;
    Time::setTestMillis(2000);
    TEST_ASSERT_TRUE_MESSAGE(hook.performCarrierSense(&radio), "-706 glitch alongside valid samples must not block");

    // Reading beyond physical receiver floor (< -192 dBm) alongside valid clear samples must not falsely trigger busy
    radio.rssiSequence = {-95, -95, -193, -95, -95};
    radio.sequenceIndex = 0;
    Time::setTestMillis(3000);
    TEST_ASSERT_TRUE_MESSAGE(hook.performCarrierSense(&radio), "-193 dBm glitch alongside valid samples must not block");
}

void test_carrier_sense_ultra_low_rssi_valid_and_clear(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;

    // Real-world quiet noise floor and high-sensitivity readings (-128 to -192 dBm)
    // (e.g. SX1262 down to -141 dBm, SX1276 down to -148 dBm, SX127x HF offset down to -164 dBm)
    // must be recognized as valid RSSI and deemed free (< -80 dBm)
    const int16_t lowLevels[] = {-128, -135, -141, -148, -150, -164, -192};
    for (int16_t lvl : lowLevels) {
        radio.rssiToReturn = lvl;
        Time::setTestMillis(1000);
        TEST_ASSERT_TRUE_MESSAGE(JapanTxHook::isValidRssi(lvl), "Must be recognized as valid RSSI");
        TEST_ASSERT_TRUE_MESSAGE(hook.performCarrierSense(&radio), "Ultra-low valid RSSI must be free channel");
    }
}

void test_packet_released_resets_busy_count(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -70; // Busy

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x6001;

    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt1));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());

    // Packet is released/dropped
    hook.packetReleased(&radio, &pkt1);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, hook.getBusyCount(), "packetReleased must reset busy count");

    // Next independent packet starts with fresh count 1 on busy
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x6002;
    Time::setTestMillis(6000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
}

void test_pause_armed_at_tick_zero_and_midnight_wrap(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -95;

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x7001;

    // Explicit pauseArmed flag ensures a TX completing at tick 0 enforces the full 50ms pause
    Time::setTestMillis(0);
    hook.postTransmit(&radio, &pkt);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(50, hook.getDeferDelayMs(0));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getDeferDelayMs(49));
    Time::setTestMillis(50);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(50));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));

    // Rollover when lastTxEndTime + 50 == 0: deadline 0 must still defer cleanly without remapping tx_after
    hook.reset();
    hook.setLastTxEndTime(0xFFFFFFCEu);
    Time::setTestMillis(0xFFFFFFCEu + 10);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);
    TEST_ASSERT_EQUAL_UINT32(40, hook.getDeferDelayMs(0xFFFFFFCEu + 10));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getDeferDelayMs(0xFFFFFFFFu));
    Time::setTestMillis(0);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(0));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
}

void test_is_valid_rssi_helper(void)
{
    // Unavailable / Default
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(0));
    // Positive values (garbage or error)
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(1));
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(10));
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(127));
    // Out of physical receiver range and RadioLib error codes (< -192)
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(-193));
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(-500));
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(-706));
    TEST_ASSERT_FALSE(JapanTxHook::isValidRssi(-1000));
    // Valid operational RSSI readings [-192, -1]
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-1));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-50));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-80));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-85));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-120));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-127));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-128));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-135));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-141));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-148));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-150));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-164));
    TEST_ASSERT_TRUE(JapanTxHook::isValidRssi(-192));
}

void test_carrier_sense_positive_rssi_and_error_codes_do_not_block(void)
{
    JapanTxHook hook;
    MockRadioInterface radio;

    // Positive RSSI (+10 dBm) glitch alongside valid samples must not be treated as valid busy signal
    radio.rssiSequence = {-95, -95, 10, -95, -95};
    radio.sequenceIndex = 0;
    Time::setTestMillis(1000);
    TEST_ASSERT_TRUE_MESSAGE(hook.performCarrierSense(&radio), "+10 dBm glitch alongside valid samples must not block");

    // Negative error code (-706) glitch alongside valid samples must not be treated as valid busy signal
    radio.rssiSequence = {-95, -95, -706, -95, -95};
    radio.sequenceIndex = 0;
    Time::setTestMillis(2000);
    TEST_ASSERT_TRUE_MESSAGE(hook.performCarrierSense(&radio), "-706 glitch alongside valid samples must not block");
}

void test_carrier_sense_null_iface_fails_safely(void)
{
    JapanTxHook hook;
    Time::setTestMillis(1000);
    TEST_ASSERT_FALSE(hook.performCarrierSense(nullptr));
}

void test_carrier_sense_no_valid_samples_defers_tx(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;

    // RSSI 0 (uninitialized / unavailable) throughout entire window must fail-safe and re-arm RX
    radio.rssiToReturn = 0;
    Time::setTestMillis(1000);
    TEST_ASSERT_FALSE_MESSAGE(hook.performCarrierSense(&radio, false), "All-zero RSSI must fail carrier sense");
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmTrueCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x8001;
    Time::setTestMillis(2000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(2, radio.exitRearmTrueCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);

    // All error codes (-706) throughout window must also fail-safe and re-arm RX
    radio.rssiToReturn = -706;
    Time::setTestMillis(3000);
    TEST_ASSERT_FALSE_MESSAGE(hook.performCarrierSense(&radio, false), "All-error RSSI must fail carrier sense");
    TEST_ASSERT_EQUAL_UINT32(3, radio.exitRearmTrueCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);
}

void test_dispatcher_packet_released_resets_busy_count(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -70;

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x6003;

    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());

    RadioTxHooks::packetReleased(&radio, &pkt);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
}

void test_defer_delay_rollover_across_uint32_max(void)
{
    // Verify real JapanTxHook::getDeferDelayMs() across 32-bit wrap when busy backoff crosses UINT32_MAX.
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -75;

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x7002;

    Time::setTestMillis(0xFFFFFFFEu);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);

    const uint32_t armedAt = Time::getMillis();
    const uint32_t delay = hook.getDeferDelayMs(armedAt);
    TEST_ASSERT_TRUE(delay >= 250 && delay <= 500);
    TEST_ASSERT_EQUAL_UINT32(1, hook.getDeferDelayMs(armedAt + delay - 1));
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(armedAt + delay));
}

void test_backoff_early_wakeup_preserves_count_and_skips_sense(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -75; // Busy

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x7003;

    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    const uint32_t enterAfterFirstSense = radio.enterCarrierSenseCount;
    const uint32_t samplesAfterFirstSense = radio.sampleCount;
    const uint32_t delay = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(delay >= 250 && delay <= 500);

    // An ISR_RX or allowShorten wakeup before backoff expires must defer without re-sensing or incrementing busyCount.
    Time::advanceTestMillis(delay - 10);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.preStageTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(enterAfterFirstSense, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(samplesAfterFirstSense, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(10, hook.getDeferDelayMs(Time::getMillis()));

    // Once backoff expires and channel clears, beforeTransmit() passes and checkCarrierSense() permits TX.
    Time::advanceTestMillis(10);
    radio.rssiToReturn = -90;
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(enterAfterFirstSense, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmFalseCount);
}

void test_packet_released_ignores_unrelated_queued_packet(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -75;

    meshtastic_MeshPacket frontPkt = meshtastic_MeshPacket_init_zero;
    frontPkt.id = 0x7004;
    meshtastic_MeshPacket otherPkt = meshtastic_MeshPacket_init_zero;
    otherPkt.id = 0x7005;

    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &frontPkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    TEST_ASSERT_GREATER_THAN_UINT32(0, hook.getDeferDelayMs(Time::getMillis()));

    // Cancelling a later queued packet must preserve frontPkt's active backoff and busyCount.
    hook.packetReleased(&radio, &otherPkt);
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    TEST_ASSERT_GREATER_THAN_UINT32(0, hook.getDeferDelayMs(Time::getMillis()));

    // Releasing frontPkt itself clears both.
    hook.packetReleased(&radio, &frontPkt);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(Time::getMillis()));
}

void test_dynamic_hook_attachment_on_region_switch(void)
{
    // US region: initJapanTxHook() must not allocate or attach
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    initJapanTxHook();
    TEST_ASSERT_NULL(japanTxHook);

    // JP region: initJapanTxHook() must instantiate and attach
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    initJapanTxHook();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    // Switch away from JP: must delete and clear instance
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    initJapanTxHook();
    TEST_ASSERT_NULL(japanTxHook);
}

void test_radio_reconfigure_region_switch(void)
{
    MockRadioInterface radio;

    // Start in JP: reconfigure attaches hook
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    // Switch to US: reconfigure must update myRegion first via applyModemConfig(), then detach hook
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    radio.reconfigure();
    TEST_ASSERT_NULL(japanTxHook);
}

void test_stack_allocated_hook_does_not_clobber_global(void)
{
    TEST_ASSERT_NULL(japanTxHook);
    {
        JapanTxHook stackHook;
        TEST_ASSERT_NULL(japanTxHook);
    }
    TEST_ASSERT_NULL(japanTxHook);

    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    initJapanTxHook();
    JapanTxHook *globalInstance = japanTxHook;
    TEST_ASSERT_NOT_NULL(globalInstance);
    {
        JapanTxHook stackHook;
        TEST_ASSERT_EQUAL_PTR(globalInstance, japanTxHook);
    }
    TEST_ASSERT_EQUAL_PTR(globalInstance, japanTxHook);

    setRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    initJapanTxHook();
    TEST_ASSERT_NULL(japanTxHook);
}

void test_max_tx_duration_getter(void)
{
    TEST_ASSERT_EQUAL_UINT32(4000, JapanTxHook::getMaxTxDurationMs(meshtastic_Config_LoRaConfig_RegionCode_JP));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, JapanTxHook::getMaxTxDurationMs(meshtastic_Config_LoRaConfig_RegionCode_US));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, JapanTxHook::getMaxTxDurationMs(meshtastic_Config_LoRaConfig_RegionCode_EU_868));

    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    TEST_ASSERT_EQUAL_UINT32(4000, JapanTxHook::getMaxTxDurationMs());

    setRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, JapanTxHook::getMaxTxDurationMs());
}

void test_calculate_lora_airtime_ms(void)
{
    // LONG_FAST params: BW 250, SF 11, CR 5, 255 bytes -> ~2157 ms (<= 4000)
    uint32_t fastAirtime = RadioInterface::calculateLoRaAirtimeMs(250.0f, 11, 5, 255);
    TEST_ASSERT_TRUE_MESSAGE(fastAirtime > 2000 && fastAirtime <= 4000, "LONG_FAST max airtime must be <= 4000ms");

    // LONG_SLOW params: BW 125, SF 12, CR 8, 255 bytes -> ~14295 ms (> 4000)
    uint32_t slowAirtime = RadioInterface::calculateLoRaAirtimeMs(125.0f, 12, 8, 255);
    TEST_ASSERT_TRUE_MESSAGE(slowAirtime > 10000, "LONG_SLOW max airtime must be > 10000ms");

    // Custom compliant: BW 125, SF 10, CR 5, 255 bytes -> ~2362 ms (<= 4000)
    uint32_t customOk = RadioInterface::calculateLoRaAirtimeMs(125.0f, 10, 5, 255);
    TEST_ASSERT_TRUE_MESSAGE(customOk > 2000 && customOk <= 4000, "SF10 BW125 CR5 max airtime must be <= 4000ms");

    // Invalid inputs
    TEST_ASSERT_EQUAL_UINT32(0, RadioInterface::calculateLoRaAirtimeMs(0, 10, 5, 255));
    TEST_ASSERT_EQUAL_UINT32(0, RadioInterface::calculateLoRaAirtimeMs(125, 4, 5, 255));
}

void test_validate_config_lora_jp_rejects_custom_settings_exceeding_4s(void)
{
    meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
    cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    cfg.use_preset = false;
    cfg.bandwidth = bwKHzToCode(125);
    cfg.spread_factor = 12;
    cfg.coding_rate = 8;

    TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
}

void test_validate_config_lora_jp_accepts_custom_settings_under_4s(void)
{
    meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
    cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    cfg.use_preset = false;
    cfg.bandwidth = bwKHzToCode(125);
    cfg.spread_factor = 10;
    cfg.coding_rate = 5;

    TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(cfg));
}

void test_clamp_config_lora_jp_clamps_custom_settings_exceeding_4s(void)
{
    meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
    cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    cfg.use_preset = false;
    cfg.bandwidth = bwKHzToCode(125);
    cfg.spread_factor = 12;
    cfg.coding_rate = 8;

    RadioInterface::clampConfigLora(cfg);

    TEST_ASSERT_TRUE(cfg.use_preset);
    TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, cfg.modem_preset);
}

void test_validate_config_lora_non_jp_allows_custom_settings_exceeding_4s(void)
{
    meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
    cfg.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    cfg.use_preset = false;
    cfg.bandwidth = bwKHzToCode(125);
    cfg.spread_factor = 12;
    cfg.coding_rate = 8;

    TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(cfg));
}

void test_apply_modem_config_jp_clamps_custom_over_4s(void)
{
    // Regression test: applyModemConfig() must clamp illegal custom >4s JP configs before branching
    // so persisted SF12/BW125/CR8 never falls through to program 14.3s hardware modulation.
    MockRadioInterface radio;
    config.lora = meshtastic_Config_LoRaConfig_init_zero;
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    config.lora.use_preset = false;
    config.lora.bandwidth = bwKHzToCode(125);
    config.lora.spread_factor = 12;
    config.lora.coding_rate = 8;

    radio.reconfigure();

    TEST_ASSERT_TRUE(config.lora.use_preset);
    TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, config.lora.modem_preset);
    TEST_ASSERT_EQUAL_UINT8(0, config.lora.coding_rate);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 125.0f, radio.getBw());
    TEST_ASSERT_EQUAL_UINT8(9, radio.getSf());
    TEST_ASSERT_EQUAL_UINT8(5, radio.getCr());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 923.000f, radio.getFreq());
}

// Bonded unit-channel G/FSK bandwidth calculation across all Meshtastic LoRa bandwidths.
void test_bonded_carrier_sense_bw_all_meshtastic_bws(void)
{
    struct Case {
        float loraBwKHz;
        float expectedBondedKHz;
    };
    const Case cases[] = {
        {-125.0f, 200.0f},  {0.0f, 200.0f},     {31.25f, 200.0f},   {41.7f, 200.0f},    {62.5f, 200.0f},    {101.56f, 200.0f},
        {125.0f, 200.0f},   {199.999f, 200.0f}, {200.0f, 200.0f},   {200.001f, 400.0f}, {203.125f, 400.0f}, {250.0f, 400.0f},
        {400.0f, 400.0f},   {400.001f, 600.0f}, {406.25f, 600.0f},  {500.0f, 600.0f},   {800.0f, 800.0f},   {812.5f, 1000.0f},
        {1600.0f, 1600.0f}, {1625.0f, 1800.0f}, {5000.0f, 5000.0f},
    };
    for (const auto &c : cases) {
        char msg[64];
        snprintf(msg, sizeof(msg), "loraBw=%.3f kHz", c.loraBwKHz);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01f, c.expectedBondedKHz, computeBondedCarrierSenseBwKHz(c.loraBwKHz), msg);
    }
}

// Discrete hardware G/FSK RX BW selection for all 5 chip families:
// - When !clamped, effectiveDscKHz >= target (never narrower than 200 kHz * n).
// - When exceeded, clamps to chip hardware max and sets clamped == true.
void test_discrete_gfsk_rx_bw_selectors_all_chips(void)
{
    struct Expected {
        float targetDscKHz;
        float selectedKHz;
        float effectiveDscKHz;
        uint8_t regValue;
        bool clamped;
    };

    auto checkSelector = [](const char *chipName, GfskRxBwSelection (*fn)(float), const Expected *cases, size_t count) {
        for (size_t i = 0; i < count; ++i) {
            const auto &c = cases[i];
            const GfskRxBwSelection got = fn(c.targetDscKHz);
            char msg[96];
            snprintf(msg, sizeof(msg), "%s target=%.2f", chipName, c.targetDscKHz);
            TEST_ASSERT_EQUAL_MESSAGE(c.clamped, got.clamped, msg);
            if (!got.clamped) {
                TEST_ASSERT_TRUE_MESSAGE(got.effectiveDscKHz + 1e-3f >= c.targetDscKHz, msg);
            }
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, c.selectedKHz, got.selectedKHz, msg);
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, c.effectiveDscKHz, got.effectiveDscKHz, msg);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(c.regValue, got.regValue, msg);
        }
    };

    // SX126x & LR11x0 share identical DSB RX BW encodings (max 467.0 kHz).
    const Expected sx126xLr11x0Cases[] = {
        {187.2f, 187.2f, 187.2f, 0x12, false}, {187.3f, 234.3f, 234.3f, 0x0A, false}, {200.0f, 234.3f, 234.3f, 0x0A, false},
        {373.6f, 373.6f, 373.6f, 0x11, false}, {373.7f, 467.0f, 467.0f, 0x09, false}, {400.0f, 467.0f, 467.0f, 0x09, false},
        {467.0f, 467.0f, 467.0f, 0x09, false}, {467.1f, 467.0f, 467.0f, 0x09, true},  {600.0f, 467.0f, 467.0f, 0x09, true},
        {800.0f, 467.0f, 467.0f, 0x09, true},  {1000.0f, 467.0f, 467.0f, 0x09, true}, {1600.0f, 467.0f, 467.0f, 0x09, true},
        {1800.0f, 467.0f, 467.0f, 0x09, true},
    };
    checkSelector("SX126x", selectSx126xGfskRxBw, sx126xLr11x0Cases, sizeof(sx126xLr11x0Cases) / sizeof(sx126xLr11x0Cases[0]));
    checkSelector("LR11x0", selectLr11x0GfskRxBw, sx126xLr11x0Cases, sizeof(sx126xLr11x0Cases) / sizeof(sx126xLr11x0Cases[0]));

    // LR2021 DSB RX BW encodings (max 3076.0 kHz).
    const Expected lr2021Cases[] = {
        {200.0f, 238.1f, 238.1f, 82, false},     {400.0f, 476.2f, 476.2f, 81, false},     {600.0f, 666.7f, 666.7f, 152, false},
        {800.0f, 1111.0f, 1111.0f, 200, false},  {1000.0f, 1111.0f, 1111.0f, 200, false}, {1600.0f, 2222.0f, 2222.0f, 192, false},
        {1800.0f, 2222.0f, 2222.0f, 192, false}, {3076.0f, 3076.0f, 3076.0f, 0, false},   {3077.0f, 3076.0f, 3076.0f, 0, true},
    };
    checkSelector("LR2021", selectLr2021GfskRxBw, lr2021Cases, sizeof(lr2021Cases) / sizeof(lr2021Cases[0]));

    // SX127x RegRxBw is SSB (effective DSB = 2 * selectedKHz, max 250.0 SSB / 500.0 DSB).
    const Expected sx127xCases[] = {
        {200.0f, 100.0f, 200.0f, 0x0A, false}, {400.0f, 200.0f, 400.0f, 0x09, false}, {500.0f, 250.0f, 500.0f, 0x01, false},
        {600.0f, 250.0f, 500.0f, 0x01, true},  {800.0f, 250.0f, 500.0f, 0x01, true},  {1800.0f, 250.0f, 500.0f, 0x01, true},
    };
    checkSelector("SX127x", selectSx127xFskRxBwSsb, sx127xCases, sizeof(sx127xCases) / sizeof(sx127xCases[0]));

    // SX128x coupled bit-rate / DSB RX BW (max 2400.0 kHz).
    const Expected sx128xCases[] = {
        {200.0f, 300.0f, 300.0f, 0xEF, false},    {400.0f, 600.0f, 600.0f, 0xCE, false},
        {600.0f, 600.0f, 600.0f, 0xCE, false},    {800.0f, 1200.0f, 1200.0f, 0xB1, false},
        {1000.0f, 1200.0f, 1200.0f, 0xB1, false}, {1600.0f, 2400.0f, 2400.0f, 0x70, false},
        {1800.0f, 2400.0f, 2400.0f, 0x70, false}, {2400.0f, 2400.0f, 2400.0f, 0x70, false},
        {2401.0f, 2400.0f, 2400.0f, 0x70, true},
    };
    checkSelector("SX128x", selectSx128xGfskBrBw, sx128xCases, sizeof(sx128xCases) / sizeof(sx128xCases[0]));
}

// CarrierSenseGuard must always balance enterCarrierSense(bondedBw)/exitCarrierSense(rearmRx) on clear, busy,
// and no-sample paths, and must never call exitCarrierSense() when enterCarrierSense() returns false.
void test_carrier_sense_guard_balance_and_target_bw(void)
{
    JapanTxHook hook;
    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x9001;

    // 1a. Clear channel with rearmRxOnClear=true (125 kHz -> 200 kHz bonded): exitCarrierSense(true)
    {
        MockRadioInterface radio;
        radio.setBwForTest(125.0f);
        radio.rssiToReturn = -85;
        Time::setTestMillis(1000);
        TEST_ASSERT_TRUE(hook.performCarrierSense(&radio));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmTrueCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, radio.lastTargetDscBwKHz);
        TEST_ASSERT_FALSE(radio.inCarrierSenseMode);
        TEST_ASSERT_GREATER_THAN_UINT32(0, radio.samplesInCarrierSense);
        TEST_ASSERT_EQUAL_UINT32(0, radio.samplesOutsideCarrierSense);
    }

    // 1b. Clear channel with rearmRxOnClear=false: exitCarrierSense(false) leaves LoRa Standby ready for TX
    {
        MockRadioInterface radio;
        radio.setBwForTest(125.0f);
        radio.rssiToReturn = -85;
        Time::setTestMillis(1500);
        TEST_ASSERT_TRUE(hook.performCarrierSense(&radio, false));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmTrueCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmFalseCount);
        TEST_ASSERT_FALSE(radio.lastExitRearmRx);
    }

    // 2. Busy channel (250 kHz -> 400 kHz bonded) even with rearmRxOnClear=false: must still call exitCarrierSense(true)
    {
        MockRadioInterface radio;
        radio.setBwForTest(250.0f);
        radio.rssiToReturn = -75;
        Time::setTestMillis(2000);
        TEST_ASSERT_FALSE(hook.performCarrierSense(&radio, false));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmTrueCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);
        TEST_ASSERT_TRUE(radio.lastExitRearmRx);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 400.0f, radio.lastTargetDscBwKHz);
        TEST_ASSERT_FALSE(radio.inCarrierSenseMode);
        TEST_ASSERT_EQUAL_UINT32(0, radio.samplesOutsideCarrierSense);
    }

    // 3. No valid RSSI sample (250 kHz -> 400 kHz bonded) with rearmRxOnClear=false: must still call exitCarrierSense(true)
    {
        MockRadioInterface radio;
        radio.setBwForTest(250.0f);
        radio.rssiToReturn = -706; // RADIOLIB_ERR_INVALID_RSSI / driver error
        Time::setTestMillis(3000);
        TEST_ASSERT_FALSE(hook.performCarrierSense(&radio, false));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmTrueCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);
        TEST_ASSERT_TRUE(radio.lastExitRearmRx);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 400.0f, radio.lastTargetDscBwKHz);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 920.700f, radio.lastTargetCenterMHz);
        TEST_ASSERT_FALSE(radio.inCarrierSenseMode);
    }

    // 3b. >250 kHz (500 kHz -> 3 ARIB unit channels) must fail closed before entering carrier sense
    {
        MockRadioInterface radio;
        radio.setFreqForTest(922.6f);
        radio.setBwForTest(500.0f);
        radio.rssiToReturn = -100;
        Time::setTestMillis(3500);
        TEST_ASSERT_FALSE(hook.performCarrierSense(&radio, false));
        TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.exitCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
    }

    // 4. enterCarrierSense() failure: beforeTransmit() does not touch RF; checkCarrierSense() skips exitCarrierSense(),
    // takes 0 RSSI samples, and returns PRETX_DEFER
    {
        setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
        MockRadioInterface radio;
        radio.setBwForTest(125.0f);
        radio.enterCarrierSenseReturn = false;
        radio.rssiToReturn = -100;
        Time::setTestMillis(4000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.exitCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
        TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
        TEST_ASSERT_FALSE(radio.inCarrierSenseMode);
    }
}

// Verify zero LNA offset on -80 dBm ARIB STD-T108 threshold (no hidden -16 dB offset).
void test_zero_lna_offset_threshold_no_hidden_offset(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x9002;

    // -81 dBm must clear (exitCarrierSense(false)); -80, -79, -65, -64 dBm must all defer (exitCarrierSense(true))
    const int16_t busyLevels[] = {-80, -79, -65, -64};
    for (int16_t lvl : busyLevels) {
        hook.reset();
        MockRadioInterface radio;
        radio.rssiToReturn = lvl;
        Time::setTestMillis(5000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmTrueCount);
        TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmFalseCount);
    }

    hook.reset();
    MockRadioInterface radio;
    radio.rssiToReturn = -81;
    Time::setTestMillis(6000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.checkCarrierSense(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, radio.exitRearmTrueCount);
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitRearmFalseCount);
}

// preStageTransmit() (ISR_TX) and beforeTransmit() must enforce pauseArmed and backoffArmed while skipping the 5 ms G/FSK LBT
// scan.
void test_pre_stage_transmit_enforces_pause_and_backoff_without_lbt_scan(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x9003;
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x9004;

    // 1. pauseArmed enforced at ISR_TX and beforeTransmit(); once elapsed, both return PRETX_SEND without scanning RSSI
    Time::setTestMillis(1000);
    hook.postTransmit(&radio, &pkt1);

    radio.rssiToReturn = -50; // Busy channel if scanned
    Time::setTestMillis(1020);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());

    Time::setTestMillis(1050);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());

    // 2. backoffArmed (armed by checkCarrierSense) enforced at ISR_TX and beforeTransmit() without scanning
    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    const uint32_t enterBeforePreStage = radio.enterCarrierSenseCount;
    const uint32_t samplesBeforePreStage = radio.sampleCount;
    const uint32_t backoffDelay = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(backoffDelay >= 250 && backoffDelay <= 500);

    Time::advanceTestMillis(10);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(enterBeforePreStage, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(samplesBeforePreStage, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());

    Time::advanceTestMillis(backoffDelay);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(enterBeforePreStage, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(samplesBeforePreStage, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
}

// Re-entering JapanTxHook::performCarrierSense() while inCarrierSense is active must return false
// without recursively calling enterCarrierSense(), and RAII cleanup must clear the guard on return.
void test_japan_tx_hook_in_carrier_sense_reentrancy_guard(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -100;
    radio.reentrantHook = &hook;

    Time::setTestMillis(1000);
    TEST_ASSERT_TRUE(hook.performCarrierSense(&radio));
    TEST_ASSERT_TRUE(radio.reentrantCalled);
    TEST_ASSERT_FALSE(radio.reentrantResult);
    TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);

    // Re-entrancy guard must have reset on exit so a subsequent non-recursive scan succeeds.
    radio.reentrantHook = nullptr;
    TEST_ASSERT_TRUE(hook.performCarrierSense(&radio));
    TEST_ASSERT_EQUAL_UINT32(2, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(2, radio.exitCarrierSenseCount);
}

// Verify carrierSenseHookCount tracks active carrier-sense hooks and non-JP regions short-circuit
// RadioTxHooks::checkCarrierSense() with zero virtual hook calls.
void test_carrier_sense_hook_count_and_non_jp_zero_overhead_isolation(void)
{
    class ProbeHeadHook : public RadioTxHook
    {
      public:
        uint32_t checkCarrierSenseCalls = 0;
        PreTxAction checkCarrierSense(RadioInterface *, meshtastic_MeshPacket *) override
        {
            checkCarrierSenseCalls++;
            return PRETX_DEFER;
        }
    };

    MockRadioInterface radio;
    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0xA101;

    ProbeHeadHook nonCsHeadHook;
    const meshtastic_Config_LoRaConfig_RegionCode nonJpRegions[] = {
        meshtastic_Config_LoRaConfig_RegionCode_US,
        meshtastic_Config_LoRaConfig_RegionCode_EU_868,
        meshtastic_Config_LoRaConfig_RegionCode_ANZ,
        meshtastic_Config_LoRaConfig_RegionCode_UNSET,
    };

    for (auto r : nonJpRegions) {
        setRegion(r);
        initJapanTxHook();
        TEST_ASSERT_NULL(japanTxHook);
        TEST_ASSERT_EQUAL_UINT8(0, RadioTxHooks::getCarrierSenseHookCount());
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::checkCarrierSense(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT32(0, nonCsHeadHook.checkCarrierSenseCalls);
    }

    // Switching to JP activates JapanTxHook and increments carrierSenseHookCount to 1
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    initJapanTxHook();
    TEST_ASSERT_NOT_NULL(japanTxHook);
    TEST_ASSERT_EQUAL_UINT8(1, RadioTxHooks::getCarrierSenseHookCount());

    // Destroying via region switch back to non-JP restores count to 0
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_EU_868);
    initJapanTxHook();
    TEST_ASSERT_NULL(japanTxHook);
    TEST_ASSERT_EQUAL_UINT8(0, RadioTxHooks::getCarrierSenseHookCount());

    // Stack-scoped JapanTxHook increments while alive and decrements on destruction
    {
        JapanTxHook scopedHook;
        TEST_ASSERT_EQUAL_UINT8(1, RadioTxHooks::getCarrierSenseHookCount());
    }
    TEST_ASSERT_EQUAL_UINT8(0, RadioTxHooks::getCarrierSenseHookCount());
}

// Head hooks (MeshBeaconTxHook / QzssDcr::ForwardingThread) registered before OR after
// initJapanTxHook() / reconfigure() must always execute before Tail-registered JapanTxHook.
void test_deterministic_tail_hook_ordering(void)
{
    class OrderProbeHeadHook : public RadioTxHook
    {
      public:
        std::string name;
        std::vector<std::string> *trace = nullptr;
        PreTxAction nextBeforeAction = PRETX_SEND;
        PreTxAction nextPreStageAction = PRETX_SEND;
        PreTxAction nextCsAction = PRETX_SEND;

        OrderProbeHeadHook(std::string n, std::vector<std::string> *t)
            : RadioTxHook(HookOrder::Head, false), name(std::move(n)), trace(t)
        {
        }

        PreTxAction beforeTransmit(RadioInterface *, meshtastic_MeshPacket *) override
        {
            if (trace)
                trace->push_back(name + ":before");
            return nextBeforeAction;
        }
        PreTxAction preStageTransmit(RadioInterface *, meshtastic_MeshPacket *) override
        {
            if (trace)
                trace->push_back(name + ":preStage");
            return nextPreStageAction;
        }
        PreTxAction checkCarrierSense(RadioInterface *, meshtastic_MeshPacket *) override
        {
            if (trace)
                trace->push_back(name + ":cs");
            return nextCsAction;
        }
    };

    class SenseOrderMockRadio : public MockRadioInterface
    {
      public:
        std::vector<std::string> *trace = nullptr;
        bool enterCarrierSense(float centerFreqMHz, float targetDscBwKHz, bool *outFault = nullptr) override
        {
            if (trace)
                trace->push_back("japan:enterCS");
            return MockRadioInterface::enterCarrierSense(centerFreqMHz, targetDscBwKHz, outFault);
        }
    };

    std::vector<std::string> trace;
    SenseOrderMockRadio radio;
    radio.trace = &trace;
    radio.rssiToReturn = -95;

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0xA201;

    // 1. Head hook registered BEFORE initJapanTxHook()
    OrderProbeHeadHook earlyHead("earlyHead", &trace);
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    initJapanTxHook();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    // 2. Head hook registered AFTER initJapanTxHook() (e.g. QzssDcr or late module)
    OrderProbeHeadHook lateHead("lateHead", &trace);

    // Trigger reconfigure() cycle (US -> JP) to recreate japanTxHook dynamically
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    radio.reconfigure();
    TEST_ASSERT_NULL(japanTxHook);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    // Both Head hooks must precede JapanTxHook across beforeTransmit, preStageTransmit, and checkCarrierSense
    trace.clear();
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::preStageTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::checkCarrierSense(&radio, &pkt));

    // LIFO among Head hooks: lateHead -> earlyHead -> japan:enterCS
    TEST_ASSERT_EQUAL_UINT32(7, trace.size());
    TEST_ASSERT_EQUAL_STRING("lateHead:before", trace[0].c_str());
    TEST_ASSERT_EQUAL_STRING("earlyHead:before", trace[1].c_str());
    TEST_ASSERT_EQUAL_STRING("lateHead:preStage", trace[2].c_str());
    TEST_ASSERT_EQUAL_STRING("earlyHead:preStage", trace[3].c_str());
    TEST_ASSERT_EQUAL_STRING("lateHead:cs", trace[4].c_str());
    TEST_ASSERT_EQUAL_STRING("earlyHead:cs", trace[5].c_str());
    TEST_ASSERT_EQUAL_STRING("japan:enterCS", trace[6].c_str());

    // If a Head hook defers in beforeTransmit() (e.g. MeshBeacon switching region), JapanTxHook is skipped
    trace.clear();
    lateHead.nextBeforeAction = RadioTxHook::PRETX_DEFER;
    Time::setTestMillis(1000);
    RadioTxHooks::postTransmit(&radio, &pkt); // arm 50ms pause on JapanTxHook
    Time::setTestMillis(1010);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, trace.size());
    TEST_ASSERT_EQUAL_STRING("lateHead:before", trace[0].c_str());
}

// #12446: Mandatory 50 ms post-TX pause must survive MeshBeacon-style JP <-> non-JP region
// switches across reconfigure() / initJapanTxHook() deletion/recreation, must not arm on
// failed startSend (packetReleased without postTransmit), and must clear on reset() / resetPauseState().
void test_persistent_pause_across_mesh_beacon_region_switches(void)
{
    MockRadioInterface radio;
    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0xA301;
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0xA302;

    // 1. JP -> non-JP -> JP transition via reconfigure():
    //    postTransmit() runs in detachSentPacket(true) while still in JP, BEFORE packetReleased() restores US.
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    Time::setTestMillis(1000);
    RadioTxHooks::postTransmit(&radio, &pkt1);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    radio.reconfigure(); // packetReleased switches region away -> deletes japanTxHook
    TEST_ASSERT_NULL(japanTxHook);

    // Non-JP TX at t=1010 must not defer
    Time::setTestMillis(1010);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));

    // Switch back to JP at t=1020 -> recreates japanTxHook without wiping static pauseArmed
    Time::setTestMillis(1020);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(30, RadioTxHooks::getDeferDelayMs(1020));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);

    Time::setTestMillis(1050);
    TEST_ASSERT_EQUAL_UINT32(0, RadioTxHooks::getDeferDelayMs(1050));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));

    // 2. non-JP -> JP -> non-JP -> JP (cross-region MeshBeacon from US home -> JP target -> US home -> JP target)
    JapanTxHook::resetPauseState();
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    radio.reconfigure();
    TEST_ASSERT_NULL(japanTxHook);

    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    Time::setTestMillis(2000);
    RadioTxHooks::postTransmit(&radio, &pkt1);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    radio.reconfigure();
    TEST_ASSERT_NULL(japanTxHook);

    Time::setTestMillis(2015);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);

    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(35, RadioTxHooks::getDeferDelayMs(2015));

    Time::setTestMillis(2050);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));

    // 3. Failed startSend (detachSentPacket(false): packetReleased without postTransmit) must NOT arm the 50 ms pause
    JapanTxHook::resetPauseState();
    Time::setTestMillis(3000);
    RadioTxHooks::packetReleased(&radio, &pkt1);
    Time::setTestMillis(3005);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(0, RadioTxHooks::getDeferDelayMs(3005));

    // 4. Both hook.reset() and JapanTxHook::resetPauseState() clear persistent pause state
    Time::setTestMillis(4000);
    RadioTxHooks::postTransmit(&radio, &pkt1);
    Time::setTestMillis(4010);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    japanTxHook->reset();
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));

    Time::setTestMillis(5000);
    RadioTxHooks::postTransmit(&radio, &pkt1);
    Time::setTestMillis(5010);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
    JapanTxHook::resetPauseState();
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt2));
}

// Persistent 50 ms pause and LBT backoff must not suffer unsigned half-range (~24.85-day) stall when
// remaining armed across a long quiet interval or region switch.
void test_persistent_pause_and_backoff_half_range_wrap_no_multiday_stall(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    MockRadioInterface radio;
    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0xA351;
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0xA352;

    // 1. Arm pause at t=1000, then jump ~24.86 days forward (past 0x80000000u).
    JapanTxHook hook;
    Time::setTestMillis(1000);
    hook.postTransmit(&radio, &pkt1);

    const uint32_t afterHalfRange = 1000u + 0x80000100u;
    Time::setTestMillis(afterHalfRange);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(afterHalfRange));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt2));

    // 2. Across JP -> US -> ~24.86 days -> JP, JapanTxHook constructor clears expired static pauseArmed.
    Time::setTestMillis(2000);
    hook.postTransmit(&radio, &pkt1);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    radio.reconfigure();
    TEST_ASSERT_NULL(japanTxHook);

    const uint32_t returnTime = 2000u + 0x80000100u;
    Time::setTestMillis(returnTime);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);
    TEST_ASSERT_EQUAL_UINT32(0, japanTxHook->getDeferDelayMs(returnTime));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, japanTxHook->beforeTransmit(&radio, &pkt2));

    // 3. Armed LBT backoff also clears cleanly past 0x80000000u instead of returning a multi-day delay.
    radio.rssiToReturn = -60;
    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt2));
    const uint32_t backoffHalfRange = 5000u + 0x80000100u;
    Time::setTestMillis(backoffHalfRange);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(backoffHalfRange));
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt2));
}

// Carrier-sense fault escalation: rxBusy contention (outFault=false) must never trigger chip recovery;
// consecutive hardware faults (outFault=true, 0 valid RSSI samples, or failed exitCarrierSense) must
// remain fail-closed (PRETX_DEFER) and escalate after MAX_CONSECUTIVE_CS_FAULTS; valid RSSI scans
// (clear or RF busy) clear fault tracking.
void test_carrier_sense_fault_escalation_and_double_failure_abort(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0xA361;

    // 1. Normal contention (rxBusy: outFault=false) defers without escalating faults.
    {
        MockRadioInterface radio;
        radio.enterCarrierSenseReturn = false;
        radio.enterCarrierSenseFault = false;
        for (uint8_t i = 0; i < 5; ++i) {
            Time::setTestMillis(1000 + i * 5000);
            TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        }
        TEST_ASSERT_EQUAL_UINT8(0, hook.getConsecutiveCsFaults());
        TEST_ASSERT_EQUAL_UINT32(0, radio.faultNotifyCount);
    }

    // 2. Three consecutive entry hardware faults (outFault=true) trigger notifyCarrierSenseFault once.
    {
        hook.reset();
        MockRadioInterface radio;
        radio.enterCarrierSenseReturn = false;
        radio.enterCarrierSenseFault = true;
        for (uint8_t i = 0; i < JapanTxHook::MAX_CONSECUTIVE_CS_FAULTS - 1; ++i) {
            Time::setTestMillis(2000 + i * 5000);
            TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
            TEST_ASSERT_EQUAL_UINT32(0, radio.faultNotifyCount);
        }
        Time::setTestMillis(20000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT32(1, radio.faultNotifyCount);
        TEST_ASSERT_EQUAL_UINT8(0, hook.getConsecutiveCsFaults());
    }

    // 3. Valid busy RF scan (-75 dBm) resets consecutive fault count and marks CS healthy.
    {
        hook.reset();
        MockRadioInterface radio;
        radio.rssiToReturn = -706; // 0 valid samples -> fault
        Time::setTestMillis(30000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT8(1, hook.getConsecutiveCsFaults());

        radio.rssiToReturn = -75; // real RF energy >= -80 dBm
        Time::setTestMillis(40000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT8(0, hook.getConsecutiveCsFaults());
        TEST_ASSERT_EQUAL_UINT32(0, radio.faultNotifyCount);
    }

    // 4. Failed exitCarrierSense(false) on an otherwise clear scan must abort TX (PRETX_DEFER) and escalate after 3 faults.
    {
        hook.reset();
        MockRadioInterface radio;
        radio.rssiToReturn = -95;
        radio.exitCarrierSenseReturn = false;
        for (uint8_t i = 0; i < JapanTxHook::MAX_CONSECUTIVE_CS_FAULTS; ++i) {
            Time::setTestMillis(50000 + i * 5000);
            TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        }
        TEST_ASSERT_EQUAL_UINT32(1, radio.faultNotifyCount);
    }

    // 5. Failed exitCarrierSense(true) on a BUSY scan must NOT reset consecutiveCsFaults; 3 consecutive restore failures
    //    must escalate to notifyCarrierSenseFault().
    {
        hook.reset();
        MockRadioInterface radio;
        radio.rssiToReturn = -70; // busy (>= -80 dBm)
        radio.exitCarrierSenseReturn = false;
        for (uint8_t i = 0; i < JapanTxHook::MAX_CONSECUTIVE_CS_FAULTS - 1; ++i) {
            Time::setTestMillis(80000 + i * 5000);
            TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
            TEST_ASSERT_EQUAL_UINT8(i + 1, hook.getConsecutiveCsFaults());
            TEST_ASSERT_EQUAL_UINT32(0, radio.faultNotifyCount);
        }
        Time::setTestMillis(95000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.checkCarrierSense(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT32(1, radio.faultNotifyCount);
        TEST_ASSERT_EQUAL_UINT8(0, hook.getConsecutiveCsFaults());
    }
}

// ARIB STD-T108 §3.2.3/§3.4.2 200 kHz unit-channel carrier-sense window mapping and JP <=250 kHz / <=2-unit enforcement.
void test_arib_carrier_sense_window_and_jp_config_caps(void)
{
    // 1. Pre-#11559 unrastered 125 kHz slot 1 (920.5625 MHz -> [920.5000, 920.6250]): unit 0, center 920.600 MHz, 200 kHz.
    {
        const AribCarrierSenseWindow w = computeAribCarrierSenseWindow(920.5625f, 125.0f, 2);
        TEST_ASSERT_TRUE(w.valid);
        TEST_ASSERT_EQUAL_UINT8(0, w.firstUnit);
        TEST_ASSERT_EQUAL_UINT8(1, w.numUnits);
        TEST_ASSERT_FLOAT_WITHIN(0.0005f, 920.600f, w.centerFreqMHz);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, w.senseBwKHz);
    }

    // 2. Pre-#11559 unrastered 125 kHz slot 2 (920.6875 MHz -> [920.6250, 920.7500]): straddles units 0+1 -> 920.700 MHz, 400
    // kHz.
    {
        const AribCarrierSenseWindow w = computeAribCarrierSenseWindow(920.6875f, 125.0f, 2);
        TEST_ASSERT_TRUE(w.valid);
        TEST_ASSERT_EQUAL_UINT8(0, w.firstUnit);
        TEST_ASSERT_EQUAL_UINT8(2, w.numUnits);
        TEST_ASSERT_FLOAT_WITHIN(0.0005f, 920.700f, w.centerFreqMHz);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 400.0f, w.senseBwKHz);
    }

    // 3. Pre-#11559 250 kHz slot 1 (920.625 MHz -> [920.500, 920.750]): units 0+1 -> 920.700 MHz, 400 kHz.
    {
        const AribCarrierSenseWindow w = computeAribCarrierSenseWindow(920.625f, 250.0f, 2);
        TEST_ASSERT_TRUE(w.valid);
        TEST_ASSERT_EQUAL_UINT8(0, w.firstUnit);
        TEST_ASSERT_EQUAL_UINT8(2, w.numUnits);
        TEST_ASSERT_FLOAT_WITHIN(0.0005f, 920.700f, w.centerFreqMHz);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 400.0f, w.senseBwKHz);
    }

    // 4. Aligned 125 kHz at 923.0 MHz (unit 12 / ARIB ch 36): 1 unit, center 923.000 MHz, 200 kHz.
    {
        const AribCarrierSenseWindow w = computeAribCarrierSenseWindow(923.0f, 125.0f, 2);
        TEST_ASSERT_TRUE(w.valid);
        TEST_ASSERT_EQUAL_UINT8(12, w.firstUnit);
        TEST_ASSERT_EQUAL_UINT8(1, w.numUnits);
        TEST_ASSERT_FLOAT_WITHIN(0.0005f, 923.000f, w.centerFreqMHz);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, w.senseBwKHz);
    }

    // 5. Off-grid 250 kHz at 923.0 MHz ([922.875, 923.125]) spans 3 units (11..13) -> rejected.
    {
        const AribCarrierSenseWindow w = computeAribCarrierSenseWindow(923.0f, 250.0f, 2);
        TEST_ASSERT_FALSE(w.valid);
        TEST_ASSERT_EQUAL_UINT8(3, w.numUnits);
    }

    // 6. 500 kHz emission (3 units) and out-of-band frequencies -> rejected.
    TEST_ASSERT_FALSE(computeAribCarrierSenseWindow(922.6f, 500.0f, 2).valid);
    TEST_ASSERT_FALSE(computeAribCarrierSenseWindow(920.45f, 125.0f, 2).valid);
    TEST_ASSERT_FALSE(computeAribCarrierSenseWindow(923.48f, 125.0f, 2).valid);

    // 7. JapanTxHook passes unit-channel center (920.600 MHz, 200 kHz) even when LoRa is tuned to 920.5625 MHz.
    {
        setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
        JapanTxHook hook;
        MockRadioInterface radio;
        radio.setFreqForTest(920.5625f);
        radio.setBwForTest(125.0f);
        radio.rssiToReturn = -95;
        Time::setTestMillis(100000);
        TEST_ASSERT_TRUE(hook.performCarrierSense(&radio, false));
        TEST_ASSERT_FLOAT_WITHIN(0.0005f, 920.600f, radio.lastTargetCenterMHz);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, radio.lastTargetDscBwKHz);
    }

    // 8. JP disallows *_TURBO (500 kHz) presets and custom >250 kHz, and rejects 3-unit override_frequency.
    for (auto turbo : {meshtastic_Config_LoRaConfig_ModemPreset_SHORT_TURBO, meshtastic_Config_LoRaConfig_ModemPreset_LONG_TURBO,
                       meshtastic_Config_LoRaConfig_ModemPreset_MEDIUM_TURBO}) {
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = turbo;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, cfg.modem_preset);
    }
    {
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = false;
        cfg.bandwidth = 500;
        cfg.spread_factor = 7;
        cfg.coding_rate = 5;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_TRUE(cfg.use_preset);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, cfg.modem_preset);
    }
    {
        // 923.0 MHz @ 250 kHz (SHORT_FAST) spans 3 units -> rejected & override cleared.
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST;
        cfg.override_frequency = 923.0f;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cfg.override_frequency);
    }
    {
        // 923.0 MHz @ 125 kHz (LITE_FAST) sits cleanly inside unit 12 -> accepted.
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        cfg.override_frequency = 923.0f;
        TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(cfg));
    }
}

// #12446: Static JapanTxHook storage with link/unlink must stay safe when a Head hook unlinks JP during packetReleased().
void test_static_japan_hook_unlink_during_packet_released_traversal(void)
{
    class RegionSwitchingHeadHook : public RadioTxHook
    {
      public:
        bool switched = false;
        RegionSwitchingHeadHook() : RadioTxHook(HookOrder::Head) {}
        void packetReleased(RadioInterface *iface, const meshtastic_MeshPacket *) override
        {
            if (iface) {
                config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
                iface->reconfigure();
                switched = true;
            }
        }
    };

    MockRadioInterface radio;
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    radio.reconfigure();
    TEST_ASSERT_NOT_NULL(japanTxHook);
    TEST_ASSERT_EQUAL_UINT8(1, RadioTxHooks::getCarrierSenseHookCount());

    RegionSwitchingHeadHook headHook;
    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0xA399;
    RadioTxHooks::packetReleased(&radio, &pkt);

    TEST_ASSERT_TRUE(headHook.switched);
    TEST_ASSERT_NULL(japanTxHook);
    TEST_ASSERT_EQUAL_UINT8(0, RadioTxHooks::getCarrierSenseHookCount());
}

#if ARCH_PORTDUINO
// SimRadio non-JP region isolation: US, EU_868, ANZ must never enter G/FSK carrier sense or incur pause/defer.
void test_simradio_non_jp_isolation(void)
{
    const meshtastic_Config_LoRaConfig_RegionCode nonJpRegions[] = {
        meshtastic_Config_LoRaConfig_RegionCode_US,
        meshtastic_Config_LoRaConfig_RegionCode_EU_868,
        meshtastic_Config_LoRaConfig_RegionCode_ANZ,
    };

    for (auto region : nonJpRegions) {
        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = region;
        config.lora.use_preset = true;
        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST;
        config.lora.tx_enabled = true;
        initRegion();
        initJapanTxHook();
        TEST_ASSERT_NULL(japanTxHook);
        TEST_ASSERT_EQUAL_UINT8(0, RadioTxHooks::getCarrierSenseHookCount());

        // Even with a JapanTxHook registered on RadioTxHooks, non-JP must completely bypass LBT and pause.
        JapanTxHook registeredHook;
        setupSimFixture();
        simTestRadio->reconfigure();

        auto sendAndDrive = [](uint32_t id, uint32_t txMillis) {
            meshtastic_MeshPacket *p = packetPool.allocZeroed();
            TEST_ASSERT_NOT_NULL(p);
            p->from = 0x11111111;
            p->to = NODENUM_BROADCAST;
            p->id = id;
            p->channel = 0x42;
            p->which_payload_variant = meshtastic_MeshPacket_encrypted_tag;
            p->encrypted.size = 16;
            for (pb_size_t i = 0; i < p->encrypted.size; ++i)
                p->encrypted.bytes[i] = static_cast<uint8_t>(0xA0 + i);

            Time::setTestMillis(txMillis);
            TEST_ASSERT_EQUAL(ERRNO_OK, simTestRadio->send(p));
            simTestRadio->stepOnce(); // TRANSMIT_DELAY_COMPLETED -> beforeTransmit -> startSend
            simTestRadio->stepOnce(); // ISR_TX -> postTransmit -> completeSending
            drainSimQueues();
        };

        sendAndDrive(0xA001, 1000);
        // Send immediately 1 ms later (< 50 ms JP pause) to verify zero inter-TX pause in non-JP
        sendAndDrive(0xA002, 1001);

        TEST_ASSERT_EQUAL_UINT32(2, simTestRadio->txGood);
        TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->enterCount);
        TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->exitCount);
        TEST_ASSERT_EQUAL_UINT32(0, registeredHook.getBusyCount());
        TEST_ASSERT_EQUAL_UINT32(0, registeredHook.getLastTxEndTime());
        TEST_ASSERT_EQUAL_UINT32(0, RadioTxHooks::getDeferDelayMs(1001));

        teardownSimFixture();
    }
}

// SimRadio JP TX pipeline ordering: beforeTransmit -> isChannelActive -> checkCarrierSense -> startSend.
// CAD busy defers before checkCarrierSense; LBT busy calls exitCarrierSense(true) and defers without
// startSend; LBT clear calls exitCarrierSense(false) and launches startSend; PRETX_DROP on a 1-packet
// txQueue dequeues/releases the packet and calls setTransmitDelay() on an empty queue cleanly.
void test_simradio_jp_tx_pipeline_ordering(void)
{
    class SimTraceHook : public RadioTxHook
    {
      public:
        std::vector<std::string> *log = nullptr;
        PreTxAction csAction = PRETX_SEND;
        uint32_t packetReleasedCalls = 0;
        const meshtastic_MeshPacket *lastReleasedPacket = nullptr;

        PreTxAction beforeTransmit(RadioInterface *, meshtastic_MeshPacket *) override
        {
            if (log)
                log->push_back("beforeTransmit");
            return PRETX_SEND;
        }
        PreTxAction checkCarrierSense(RadioInterface *, meshtastic_MeshPacket *) override
        {
            if (log)
                log->push_back("checkCarrierSense");
            return csAction;
        }
        void packetReleased(RadioInterface *, const meshtastic_MeshPacket *p) override
        {
            packetReleasedCalls++;
            lastReleasedPacket = p;
            if (log)
                log->push_back("packetReleased");
        }
    };

    config.lora = meshtastic_Config_LoRaConfig_init_zero;
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    config.lora.use_preset = true;
    config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST;
    config.lora.tx_enabled = true;
    initRegion();
    initJapanTxHook();
    TEST_ASSERT_NOT_NULL(japanTxHook);
    TEST_ASSERT_EQUAL_UINT8(1, RadioTxHooks::getCarrierSenseHookCount());

    setupSimFixture();
    simTestRadio->reconfigure();

    std::vector<std::string> events;
    simTestRadio->eventLog = &events;
    SimTraceHook traceHook;
    traceHook.log = &events;

    meshtastic_MeshPacket *pkt = packetPool.allocZeroed();
    TEST_ASSERT_NOT_NULL(pkt);
    pkt->from = 0x11111111;
    pkt->to = NODENUM_BROADCAST;
    pkt->id = 0xA401;
    pkt->channel = 0x42;
    pkt->which_payload_variant = meshtastic_MeshPacket_encrypted_tag;
    pkt->encrypted.size = 16;
    for (pb_size_t i = 0; i < pkt->encrypted.size; ++i)
        pkt->encrypted.bytes[i] = static_cast<uint8_t>(0xB0 + i);

    Time::setTestMillis(1000);
    TEST_ASSERT_EQUAL(ERRNO_OK, simTestRadio->send(pkt));

    // 1. CAD busy: defers before checkCarrierSense()
    simTestRadio->fakeChannelActive = true;
    simTestRadio->rssiToReturn = -100;
    events.clear();
    simTestRadio->stepOnce(); // TRANSMIT_DELAY_COMPLETED

    TEST_ASSERT_EQUAL_UINT32(2, events.size());
    TEST_ASSERT_EQUAL_STRING("beforeTransmit", events[0].c_str());
    TEST_ASSERT_EQUAL_STRING("isChannelActive", events[1].c_str());
    TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->enterCount);
    TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->exitCount);
    TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->rssiCount);
    TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->txGood);
    TEST_ASSERT_TRUE(simTestRadio->findInTxQueue(pkt->from, pkt->id));

    // 2. CAD free + LBT busy: checkCarrierSense runs, calls exitCarrierSense(true), defers without startSend
    simTestRadio->fakeChannelActive = false;
    simTestRadio->rssiToReturn = -70;
    events.clear();
    simTestRadio->stepOnce(); // TRANSMIT_DELAY_COMPLETED

    TEST_ASSERT_EQUAL_UINT32(5, events.size());
    TEST_ASSERT_EQUAL_STRING("beforeTransmit", events[0].c_str());
    TEST_ASSERT_EQUAL_STRING("isChannelActive", events[1].c_str());
    TEST_ASSERT_EQUAL_STRING("checkCarrierSense", events[2].c_str());
    TEST_ASSERT_EQUAL_STRING("enterCarrierSense", events[3].c_str());
    TEST_ASSERT_EQUAL_STRING("exitCarrierSense(true)", events[4].c_str());
    TEST_ASSERT_EQUAL_UINT32(1, simTestRadio->exitRearmTrueCount);
    TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->exitRearmFalseCount);
    TEST_ASSERT_TRUE(simTestRadio->lastExitRearmRx);
    TEST_ASSERT_EQUAL_UINT32(0, simTestRadio->txGood);
    TEST_ASSERT_EQUAL_UINT32(1, japanTxHook->getBusyCount());
    TEST_ASSERT_TRUE(simTestRadio->findInTxQueue(pkt->from, pkt->id));

    // 3. CAD free + LBT clear: advance past backoff, calls exitCarrierSense(false), launches startSend
    const uint32_t backoff = RadioTxHooks::getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_GREATER_THAN_UINT32(0, backoff);
    Time::advanceTestMillis(backoff);
    simTestRadio->rssiToReturn = -100;
    events.clear();
    simTestRadio->stepOnce(); // TRANSMIT_DELAY_COMPLETED -> startSend

    TEST_ASSERT_EQUAL_UINT32(5, events.size());
    TEST_ASSERT_EQUAL_STRING("beforeTransmit", events[0].c_str());
    TEST_ASSERT_EQUAL_STRING("isChannelActive", events[1].c_str());
    TEST_ASSERT_EQUAL_STRING("checkCarrierSense", events[2].c_str());
    TEST_ASSERT_EQUAL_STRING("enterCarrierSense", events[3].c_str());
    TEST_ASSERT_EQUAL_STRING("exitCarrierSense(false)", events[4].c_str());
    TEST_ASSERT_EQUAL_UINT32(1, simTestRadio->exitRearmTrueCount);
    TEST_ASSERT_EQUAL_UINT32(1, simTestRadio->exitRearmFalseCount);
    TEST_ASSERT_FALSE(simTestRadio->lastExitRearmRx);
    TEST_ASSERT_FALSE(simTestRadio->findInTxQueue(pkt->from, pkt->id));

    // Complete ISR_TX to release sendingPacket back to packetPool cleanly
    simTestRadio->stepOnce();
    TEST_ASSERT_EQUAL_UINT32(1, simTestRadio->txGood);
    drainSimQueues();

    // 4. PRETX_DROP in checkCarrierSense() on a 1-packet txQueue: dequeues/releases packet and calls
    //    setTransmitDelay() cleanly on empty queue without calling startSend()
    Time::advanceTestMillis(50);
    meshtastic_MeshPacket *pktDrop = packetPool.allocZeroed();
    TEST_ASSERT_NOT_NULL(pktDrop);
    pktDrop->from = 0x11111111;
    pktDrop->to = NODENUM_BROADCAST;
    pktDrop->id = 0xA402;
    pktDrop->channel = 0x42;
    pktDrop->which_payload_variant = meshtastic_MeshPacket_encrypted_tag;
    pktDrop->encrypted.size = 16;
    for (pb_size_t i = 0; i < pktDrop->encrypted.size; ++i)
        pktDrop->encrypted.bytes[i] = static_cast<uint8_t>(0xC0 + i);

    const NodeNum dropFrom = pktDrop->from;
    const PacketId dropId = pktDrop->id;
    TEST_ASSERT_EQUAL(ERRNO_OK, simTestRadio->send(pktDrop));
    traceHook.csAction = RadioTxHook::PRETX_DROP;
    traceHook.packetReleasedCalls = 0;
    traceHook.lastReleasedPacket = nullptr;
    events.clear();
    simTestRadio->stepOnce(); // TRANSMIT_DELAY_COMPLETED -> PRETX_DROP

    TEST_ASSERT_EQUAL_UINT32(4, events.size());
    TEST_ASSERT_EQUAL_STRING("beforeTransmit", events[0].c_str());
    TEST_ASSERT_EQUAL_STRING("isChannelActive", events[1].c_str());
    TEST_ASSERT_EQUAL_STRING("checkCarrierSense", events[2].c_str());
    TEST_ASSERT_EQUAL_STRING("packetReleased", events[3].c_str());
    TEST_ASSERT_EQUAL_UINT32(1, traceHook.packetReleasedCalls);
    TEST_ASSERT_EQUAL_PTR(pktDrop, traceHook.lastReleasedPacket);
    TEST_ASSERT_FALSE(simTestRadio->findInTxQueue(dropFrom, dropId));
    TEST_ASSERT_EQUAL_UINT32(1, simTestRadio->txGood);
    const meshtastic_QueueStatus qs = simTestRadio->getQueueStatus();
    TEST_ASSERT_EQUAL_UINT32(qs.maxlen, qs.free);

    simTestRadio->eventLog = nullptr;
    teardownSimFixture();
}
#endif

// ---------------------------------------------------------------------------
// Per-device JP Giteki frequency, bonded unit-channel, and bandwidth clamping
//
// Pinned:
//   - JapanRegulatory::getBondedUnitChannels(), isBandwidthAllowed(), isFrequencyRangeAllowed(),
//     isPresetAllowedForDevice(), getFallbackPresetForDevice(), and getFallbackSlotForDevice()
//     under ScopedTestGitekiLimits.
//   - M5Stack 1-unit limits ([921.9, 923.5], max 1 unit / <=125 kHz) and non-contiguous BACL mask
//     limits (allowedBwMask = JP_BW_BIT_125 | JP_BW_BIT_500, allowedUnitMask = JP_UNIT_BIT_1 |
//     JP_UNIT_BIT_3): 125 kHz valid on Slots 8..15 (922.0..923.4 MHz), 62.5/250 kHz rejected, and
//     500 kHz legal ONLY on 922.6/922.8/923.0/923.2 MHz (satisfying both certificate and ARIB
//     STD-T108 §3.2.3 split/edge containment).
//   - Single-channel LILYGO-like limits ([922.9, 923.1], 1 unit, <=125 kHz): only Slot 13 (923.0 MHz)
//     allowed; out-of-band slots clamp to Slot 13 for both 125 kHz and 62.5 kHz, and non-slot-13
//     single-channel limits pin to their valid fallback slot.
//   - frequency_offset combined with slot center or override_frequency checked against
//     [freqMinMHz, freqMaxMHz], bandSplitMHz = 922.3, and ARIB 200 kHz unit-channel alignment.
//   - Strict enforcement without any 180-day experimental bypass or owner.is_licensed Ham bypass.
//
// Regressions guarded:
//   - Contiguous min..max BW checks accidentally allowing 250 kHz when a certificate only covers
//     non-contiguous 125 kHz & 500 kHz, or allowing 500 kHz across the 922.3 split / band edges.
//   - Accepting half-step unaligned override_frequency (e.g. 922.9 MHz at 125 kHz) that straddles
//     two 200 kHz ARIB unit channels, or bypassing Giteki checks after 180 days or in Ham mode.
// ---------------------------------------------------------------------------

void test_giteki_bonded_unit_channels_and_bandwidth_allowance(void)
{
    struct BondCase {
        float bwKHz;
        uint32_t expectedUnits;
    };
    const BondCase bondCases[] = {
        {0.0f, 0},     {-125.0f, 0}, {NAN, 0},    {31.25f, 1},  {62.5f, 1},  {125.0f, 1}, {200.0f, 1},
        {203.125f, 2}, {250.0f, 2},  {400.0f, 2}, {406.25f, 3}, {500.0f, 3}, {800.0f, 4}, {812.5f, 5},
    };
    for (const auto &c : bondCases) {
        TEST_ASSERT_EQUAL_UINT32(c.expectedUnits, JapanRegulatory::getBondedUnitChannels(c.bwKHz));
    }

    // M5Stack 1-unit limits: <= 125 kHz (1 unit)
    const JapanRegulatory::GitekiLimits m5OneUnit = {921.9f, 923.5f, 0.0f, 125.0f, 0u, 1u, 0u};
    TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowed(62.5f, m5OneUnit));
    TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowed(125.0f, m5OneUnit));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(250.0f, m5OneUnit));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(500.0f, m5OneUnit));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(0.0f, m5OneUnit));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(-62.5f, m5OneUnit));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(NAN, m5OneUnit));

    // Non-contiguous M5Stack BACL mask: 125 kHz (1 unit) and 500 kHz (3 units) only; 62.5 & 250 rejected.
    const JapanRegulatory::GitekiLimits m5Bacl = {
        921.9f,
        923.5f,
        0.0f,
        0.0f,
        JapanRegulatory::JP_BW_BIT_125 | JapanRegulatory::JP_BW_BIT_500,
        0u,
        JapanRegulatory::JP_UNIT_BIT_1 | JapanRegulatory::JP_UNIT_BIT_3,
    };
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(62.5f, m5Bacl));
    TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowed(125.0f, m5Bacl));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(250.0f, m5Bacl));
    TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowed(500.0f, m5Bacl));

    // Single-channel LILYGO-like limits: <= 125 kHz (1 unit)
    const JapanRegulatory::GitekiLimits lilygoSingle = {922.9f, 923.1f, 0.0f, 125.0f, 0u, 1u, 0u};
    TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowed(62.5f, lilygoSingle));
    TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowed(125.0f, lilygoSingle));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(250.0f, lilygoSingle));
    TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(500.0f, lilygoSingle));
}

void test_giteki_m5stack_1unit_and_non_contiguous_bacl_mask(void)
{
    const RegionInfo *jp = getRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    TEST_ASSERT_NOT_NULL(jp);

    // 1. M5Stack 1-unit limits: [921.9, 923.5], 1 unit, <= 125 kHz
    {
        const JapanRegulatory::GitekiLimits m5Limits = {921.9f, 923.5f, 0.0f, 125.0f, 0u, 1u, 0u};
        JapanRegulatory::ScopedTestGitekiLimits scope(m5Limits);

        TEST_ASSERT_TRUE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, m5Limits));
        TEST_ASSERT_TRUE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_NARROW_SLOW, m5Limits));
        TEST_ASSERT_FALSE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST, m5Limits));
        TEST_ASSERT_FALSE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST, m5Limits));
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST,
                          JapanRegulatory::getFallbackPresetForDevice(jp, m5Limits));

        // Slots 8..15 (922.0..923.4 MHz) at 125 kHz allowed; Slot 7 (921.8 MHz) rejected
        const RegionInfo::SlotPlan plan125 = jp->getSlotPlan(125.0f);
        TEST_ASSERT_EQUAL_UINT32(15, plan125.count);
        for (uint32_t slot = 1; slot <= 7; slot++) {
            TEST_ASSERT_FALSE(
                JapanRegulatory::isFrequencyRangeAllowed(plan125.centerFreq(slot - 1), 125.0f, m5Limits, jp->bandSplitMHz));
        }
        for (uint32_t slot = 8; slot <= 15; slot++) {
            TEST_ASSERT_TRUE(
                JapanRegulatory::isFrequencyRangeAllowed(plan125.centerFreq(slot - 1), 125.0f, m5Limits, jp->bandSplitMHz));
        }

        // Unaligned ARIB 200 kHz raster (922.9 MHz at 125 kHz straddles [922.7, 922.9] & [922.9, 923.1]) rejected
        TEST_ASSERT_FALSE(JapanRegulatory::isFrequencyRangeAllowed(922.9f, 125.0f, m5Limits, jp->bandSplitMHz));
        TEST_ASSERT_FALSE(JapanRegulatory::isFrequencyRangeAllowed(921.8f, 125.0f, m5Limits, jp->bandSplitMHz));

        // SHORT_FAST clamps to LITE_FAST / Slot 13
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, cfg.modem_preset);
        TEST_ASSERT_EQUAL_UINT32(0, cfg.channel_num);

        // Slot 7 (921.8 MHz) clamps to Slot 13 (channel_num = 0)
        cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        cfg.channel_num = 7;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_EQUAL_UINT32(0, cfg.channel_num);
        TEST_ASSERT_EQUAL_UINT32(13, RadioInterface::resolveFrequencySlot(cfg, ""));

        // Invalid override_frequency (921.8 and unaligned 922.9) rejected and clamped
        for (float badFreq : {921.8f, 922.9f}) {
            cfg = meshtastic_Config_LoRaConfig_init_zero;
            cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
            cfg.use_preset = true;
            cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
            cfg.override_frequency = badFreq;
            TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
            RadioInterface::clampConfigLora(cfg);
            TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cfg.override_frequency);
            TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, cfg.modem_preset);
            TEST_ASSERT_EQUAL_UINT32(0, cfg.channel_num);
        }
    }

    // 2. Non-contiguous M5Stack BACL mask: allowedBwMask = JP_BW_BIT_125 | JP_BW_BIT_500, allowedUnitMask = JP_UNIT_BIT_1 |
    // JP_UNIT_BIT_3, [921.9, 923.5]
    {
        const JapanRegulatory::GitekiLimits m5Bacl = {
            921.9f,
            923.5f,
            0.0f,
            0.0f,
            JapanRegulatory::JP_BW_BIT_125 | JapanRegulatory::JP_BW_BIT_500,
            0u,
            JapanRegulatory::JP_UNIT_BIT_1 | JapanRegulatory::JP_UNIT_BIT_3,
        };
        JapanRegulatory::ScopedTestGitekiLimits scope(m5Bacl);

        // 125 kHz presets allowed; 62.5 kHz (NARROW_SLOW) & 250 kHz presets rejected
        TEST_ASSERT_TRUE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, m5Bacl));
        TEST_ASSERT_FALSE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_NARROW_SLOW, m5Bacl));
        TEST_ASSERT_FALSE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST, m5Bacl));
        TEST_ASSERT_FALSE(
            JapanRegulatory::isPresetAllowedForDevice(jp, meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST, m5Bacl));

        // 125 kHz allowed on Slots 8..15 (922.0..923.4)
        const RegionInfo::SlotPlan plan125 = jp->getSlotPlan(125.0f);
        for (uint32_t slot = 8; slot <= 15; slot++) {
            TEST_ASSERT_TRUE(
                JapanRegulatory::isFrequencyRangeAllowed(plan125.centerFreq(slot - 1), 125.0f, m5Bacl, jp->bandSplitMHz));
        }

        // 500 kHz: Slots 1..3 (920.8, 921.4, 922.0) rejected; Slots 4 & 5 (922.6, 923.2) allowed
        const RegionInfo::SlotPlan plan500 = jp->getSlotPlan(500.0f);
        TEST_ASSERT_EQUAL_UINT32(5, plan500.count);
        TEST_ASSERT_FALSE(JapanRegulatory::isFrequencyRangeAllowed(plan500.centerFreq(0), 500.0f, m5Bacl, jp->bandSplitMHz));
        TEST_ASSERT_FALSE(JapanRegulatory::isFrequencyRangeAllowed(plan500.centerFreq(1), 500.0f, m5Bacl, jp->bandSplitMHz));
        TEST_ASSERT_FALSE(JapanRegulatory::isFrequencyRangeAllowed(plan500.centerFreq(2), 500.0f, m5Bacl, jp->bandSplitMHz));
        TEST_ASSERT_TRUE(JapanRegulatory::isFrequencyRangeAllowed(plan500.centerFreq(3), 500.0f, m5Bacl, jp->bandSplitMHz));
        TEST_ASSERT_TRUE(JapanRegulatory::isFrequencyRangeAllowed(plan500.centerFreq(4), 500.0f, m5Bacl, jp->bandSplitMHz));

        // 500 kHz Giteki range check still matches BACL table (922.6/922.8/923.0/923.2),
        // while RadioInterface rejects and clamps >250 kHz to LITE_FAST under the single-window LBT cap.
        for (float okFreq : {922.6f, 922.8f, 923.0f, 923.2f}) {
            TEST_ASSERT_TRUE(JapanRegulatory::isFrequencyRangeAllowed(okFreq, 500.0f, m5Bacl, jp->bandSplitMHz));
            meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
            cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
            cfg.use_preset = false;
            cfg.bandwidth = 500;
            cfg.spread_factor = 7;
            cfg.coding_rate = 5;
            cfg.override_frequency = okFreq;
            TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
            RadioInterface::clampConfigLora(cfg);
            TEST_ASSERT_TRUE(cfg.use_preset);
            TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, cfg.modem_preset);
        }

        // Reject 922.0 (spills below 921.9), 922.2 & 922.4 (straddle 922.3 split), 923.4 (spills above 923.5),
        // and unaligned half-step 922.7 / 922.9 / 923.1.
        for (float badFreq : {922.0f, 922.2f, 922.4f, 922.7f, 922.9f, 923.1f, 923.4f}) {
            TEST_ASSERT_FALSE(JapanRegulatory::isFrequencyRangeAllowed(badFreq, 500.0f, m5Bacl, jp->bandSplitMHz));
            meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
            cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
            cfg.use_preset = false;
            cfg.bandwidth = 500;
            cfg.spread_factor = 7;
            cfg.coding_rate = 5;
            cfg.override_frequency = badFreq;
            TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        }

        // Custom 500 kHz clamps back to LITE_FAST regardless of slot (single-window LBT <= 250 kHz).
        for (uint32_t slot = 1; slot <= 5; slot++) {
            meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
            cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
            cfg.use_preset = false;
            cfg.bandwidth = 500;
            cfg.spread_factor = 7;
            cfg.coding_rate = 5;
            cfg.channel_num = slot;
            TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
            RadioInterface::clampConfigLora(cfg);
            TEST_ASSERT_TRUE(cfg.use_preset);
            TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, cfg.modem_preset);
        }
    }
}

void test_giteki_single_channel_lilygo_slot13_clamping(void)
{
    const RegionInfo *jp = getRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    TEST_ASSERT_NOT_NULL(jp);

    // 1. Single-channel LILYGO-like limits: [922.9, 923.1], 1 unit, <= 125 kHz (only Slot 13 = 923.0 MHz allowed)
    {
        const JapanRegulatory::GitekiLimits lilygoLimits = {922.9f, 923.1f, 0.0f, 125.0f, 0u, 1u, 0u};
        JapanRegulatory::ScopedTestGitekiLimits scope(lilygoLimits);

        const RegionInfo::SlotPlan plan125 = jp->getSlotPlan(125.0f);
        for (uint32_t slot = 1; slot <= 15; slot++) {
            const bool expected = (slot == 13);
            TEST_ASSERT_EQUAL(expected, JapanRegulatory::isFrequencyRangeAllowed(plan125.centerFreq(slot - 1), 125.0f,
                                                                                 lilygoLimits, jp->bandSplitMHz));
        }

        // LITE_FAST (125 kHz) and NARROW_SLOW (62.5 kHz): Slots 1..12 and 14..15 clamp to Slot 13 (channel_num = 0)
        for (auto preset :
             {meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, meshtastic_Config_LoRaConfig_ModemPreset_NARROW_SLOW}) {
            for (uint32_t slot = 1; slot <= 15; slot++) {
                meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
                cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
                cfg.use_preset = true;
                cfg.modem_preset = preset;
                cfg.channel_num = slot;
                if (slot == 13) {
                    TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(cfg));
                } else {
                    TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
                    RadioInterface::clampConfigLora(cfg);
                    TEST_ASSERT_EQUAL(preset, cfg.modem_preset);
                    TEST_ASSERT_EQUAL_UINT32(0, cfg.channel_num);
                    TEST_ASSERT_EQUAL_UINT32(13, RadioInterface::resolveFrequencySlot(cfg, ""));
                }
            }
        }

        // getFallbackSlotForDevice returns 0 when unpinned already resolves to Slot 13
        meshtastic_Config_LoRaConfig probe = meshtastic_Config_LoRaConfig_init_zero;
        probe.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        probe.use_preset = true;
        probe.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        TEST_ASSERT_EQUAL_UINT32(0, JapanRegulatory::getFallbackSlotForDevice(probe, "", jp, lilygoLimits));
    }

    // 2. Non-slot-13 single-channel limits ([922.5, 922.7] -> only Slot 11 = 922.6 MHz): getFallbackSlotForDevice pins to 11
    {
        const JapanRegulatory::GitekiLimits slot11Only = {922.5f, 922.7f, 0.0f, 125.0f, 0u, 1u, 0u};
        JapanRegulatory::ScopedTestGitekiLimits scope(slot11Only);

        meshtastic_Config_LoRaConfig probe = meshtastic_Config_LoRaConfig_init_zero;
        probe.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        probe.use_preset = true;
        probe.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        TEST_ASSERT_EQUAL_UINT32(11, JapanRegulatory::getFallbackSlotForDevice(probe, "", jp, slot11Only));

        // Slot 13 (even unpinned channel_num = 0) must clamp to explicit Slot 11
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(probe));
        RadioInterface::clampConfigLora(probe);
        TEST_ASSERT_EQUAL_UINT32(11, probe.channel_num);
        TEST_ASSERT_EQUAL_UINT32(11, RadioInterface::resolveFrequencySlot(probe, ""));
    }
}

void test_giteki_frequency_offset_and_no_180day_or_ham_bypass(void)
{
    const RegionInfo *jp = getRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    TEST_ASSERT_NOT_NULL(jp);

    const JapanRegulatory::GitekiLimits m5Limits = {921.9f, 923.5f, 0.0f, 125.0f, 0u, 1u, 0u};
    JapanRegulatory::ScopedTestGitekiLimits scope(m5Limits);

    // 1. frequency_offset combined with slot center:
    //    - Slot 13 (923.0) + 0.1 = 923.1 (unaligned 200 kHz raster) -> rejected & offset cleared
    //    - Slot 15 (923.4) + 0.2 = 923.6 (> freqMax 923.5) -> rejected & offset cleared
    //    - Slot 9 (922.2) + 0.1 = 922.3 (straddles bandSplit 922.3) -> rejected & offset cleared
    //    - Slot 12 (922.8) + 0.2 = 923.0 (aligned & inside [921.9, 923.5]) -> accepted
    for (const auto &badCase :
         {std::pair<uint32_t, float>{13, 0.1f}, std::pair<uint32_t, float>{15, 0.2f}, std::pair<uint32_t, float>{9, 0.1f}}) {
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        cfg.channel_num = badCase.first;
        cfg.frequency_offset = badCase.second;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cfg.frequency_offset);
        TEST_ASSERT_EQUAL_UINT32(0, cfg.channel_num);
    }

    {
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        cfg.channel_num = 12;
        cfg.frequency_offset = 0.2f;
        TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(cfg));
    }

    // 2. frequency_offset combined with override_frequency:
    //    - 922.8 + 0.2 = 923.0 -> valid
    //    - 922.8 + 0.1 = 922.9 (unaligned) -> rejected & cleared
    //    - 922.2 + 0.1 = 922.3 (straddles split) -> rejected & cleared
    {
        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = true;
        cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        cfg.override_frequency = 922.8f;
        cfg.frequency_offset = 0.2f;
        TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(cfg));

        cfg.frequency_offset = 0.1f;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cfg.override_frequency);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cfg.frequency_offset);

        cfg.override_frequency = 922.2f;
        cfg.frequency_offset = 0.1f;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        RadioInterface::clampConfigLora(cfg);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cfg.override_frequency);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, cfg.frequency_offset);
    }

    // 3. No 180-day experimental bypass and no Ham mode (owner.is_licensed) bypass
    const bool savedLicensed = devicestate.owner.is_licensed;
    devicestate.owner.is_licensed = true;
    Time::setTestMillis(0xFFFFFFFFu); // far past any uptime window

    meshtastic_Config_LoRaConfig bypassed = meshtastic_Config_LoRaConfig_init_zero;
    bypassed.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    bypassed.use_preset = true;
    bypassed.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST; // disallowed 250 kHz
    bypassed.override_frequency = 921.8f;                                        // disallowed < 921.9 MHz
    TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(bypassed));

    MockRadioInterface radio;
    config.lora = bypassed;
    radio.reconfigure();
    TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, config.lora.modem_preset);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, config.lora.override_frequency);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 923.000f, radio.getFreq());

    devicestate.owner.is_licensed = savedLicensed;
}

// Sub-62.5 kHz bandwidth handling (Option 1) in JapanRegulatory / RadioInterface:
//   - Discrete-mask C6L limits (allowedBwMask = JP_BW_BIT_125 | JP_BW_BIT_500): < 62.5 kHz
//     (31.25f, 15.6f, 7.8f, 41.7f) must be rejected by isBandwidthAllowed(), refused remotely
//     (validateConfigLora() == false), and clamped locally/at boot (use_preset=false, bw=31 ->
//     LITE_FAST with "for this device" notice).
//   - bwMaxKHz-only n=1 limits ({920.5, 923.5, 0, 125, 0, 1, 0}) and standard JP: 31.25f with
//     SF=7, CR=5 (airtime < 4 s) is allowed across all 15 1-unit slots (920.6..923.4 MHz), while
//     31.25f with SF=12, CR=8 (> 4 s) is rejected and clamped by the 4-second airtime limit.
void test_giteki_sub62_5kHz_option1_mask_vs_bwmax_and_airtime(void)
{
    const RegionInfo *jp = getRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    TEST_ASSERT_NOT_NULL(jp);

    capturingComplianceService = new CapturingComplianceService();
    service = capturingComplianceService;

    // 1. Discrete-mask C6L limits: reject all < 62.5 kHz BWs and clamp bw=31 -> LITE_FAST
    {
        const JapanRegulatory::GitekiLimits c6lMask = {
            921.9f,
            923.5f,
            0.0f,
            0.0f,
            JapanRegulatory::JP_BW_BIT_125 | JapanRegulatory::JP_BW_BIT_500,
            0u,
            JapanRegulatory::JP_UNIT_BIT_1 | JapanRegulatory::JP_UNIT_BIT_3,
        };
        JapanRegulatory::ScopedTestGitekiLimits scope(c6lMask);

        for (float subBw : {31.25f, 15.6f, 7.8f, 41.7f}) {
            TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowed(subBw, c6lMask));
            TEST_ASSERT_FALSE(JapanRegulatory::isBandwidthAllowedForDevice(jp, subBw, c6lMask));
        }

        meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
        cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        cfg.use_preset = false;
        cfg.bandwidth = 31; // 31.25 kHz
        cfg.spread_factor = 7;
        cfg.coding_rate = 5;

        // Remote refusal path (validation rejects without mutating or notifying)
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(cfg));
        TEST_ASSERT_EQUAL_UINT(0, (unsigned)capturingComplianceService->messages.size());

        // Local clamp path -> LITE_FAST with "for this device" notice
        meshtastic_Config_LoRaConfig clamped = cfg;
        RadioInterface::clampConfigLora(clamped);
        TEST_ASSERT_TRUE(clamped.use_preset);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, clamped.modem_preset);
        TEST_ASSERT_EQUAL_UINT32(0, clamped.channel_num);
        TEST_ASSERT_EQUAL_UINT(1, (unsigned)capturingComplianceService->messages.size());
        TEST_ASSERT_EQUAL(meshtastic_ClientNotification_NotificationType_LORA_BANDWIDTH_EXCEEDS_REGION,
                          capturingComplianceService->types[0]);
        TEST_ASSERT_EQUAL(meshtastic_LogRecord_Level_INFO, capturingComplianceService->levels[0]);
        TEST_ASSERT_NOT_EQUAL(std::string::npos, capturingComplianceService->messages[0].find("for this device"));
        TEST_ASSERT_NOT_EQUAL(std::string::npos, capturingComplianceService->messages[0].find("not allowed for this device"));

        // Boot/reconfigure path -> clamps persisted custom bw=31 to LITE_FAST
        MockRadioInterface radio;
        config.lora = cfg;
        radio.reconfigure();
        TEST_ASSERT_TRUE(config.lora.use_preset);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, config.lora.modem_preset);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 125.0f, radio.getBw());
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 923.000f, radio.getFreq());
    }

    // 2. bwMaxKHz-only n=1 limits and standard JP: 31.25 kHz SF7/CR5 (<4s) allowed on 920.6..923.4 MHz;
    //    31.25 kHz SF12/CR8 (>4s) rejected and clamped by the 4-second airtime limit.
    const JapanRegulatory::GitekiLimits bwMaxLimits[] = {
        {920.5f, 923.5f, 0.0f, 125.0f, 0u, 1u, 0u}, // bwMaxKHz-only n=1 limits
        {920.5f, 923.5f, 0.0f, 0.0f, 0u, 0u, 0u},   // standard JP limits
    };
    const uint32_t fastAirtimeMs = RadioInterface::calculateLoRaAirtimeMs(31.25f, 7, 5, MAX_LORA_PAYLOAD_LEN);
    const uint32_t slowAirtimeMs = RadioInterface::calculateLoRaAirtimeMs(31.25f, 12, 8, MAX_LORA_PAYLOAD_LEN);
    TEST_ASSERT_TRUE(fastAirtimeMs > 0 && fastAirtimeMs <= 4000);
    TEST_ASSERT_TRUE(slowAirtimeMs > 4000);

    for (const auto &lim : bwMaxLimits) {
        JapanRegulatory::ScopedTestGitekiLimits scope(lim);

        TEST_ASSERT_EQUAL_UINT32(1, JapanRegulatory::getBondedUnitChannels(31.25f));
        TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowed(31.25f, lim));
        TEST_ASSERT_TRUE(JapanRegulatory::isBandwidthAllowedForDevice(jp, 31.25f, lim));

        const RegionInfo::SlotPlan plan31 = jp->getSlotPlan(31.25f);
        TEST_ASSERT_EQUAL_UINT32(15, plan31.count);
        for (uint32_t slot = 1; slot <= 15; slot++) {
            const float center = plan31.centerFreq(slot - 1);
            TEST_ASSERT_TRUE(center >= 920.6f - 0.001f && center <= 923.4f + 0.001f);
            TEST_ASSERT_TRUE(JapanRegulatory::isFrequencyRangeAllowed(center, 31.25f, lim, jp->bandSplitMHz));
        }

        // Valid < 4s config (31.25 kHz, SF=7, CR=5) accepted across all 15 1-unit slots & unpinned
        for (uint32_t slot : {uint32_t(0), uint32_t(1), uint32_t(9), uint32_t(10), uint32_t(13), uint32_t(15)}) {
            meshtastic_Config_LoRaConfig okCfg = meshtastic_Config_LoRaConfig_init_zero;
            okCfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
            okCfg.use_preset = false;
            okCfg.bandwidth = 31;
            okCfg.spread_factor = 7;
            okCfg.coding_rate = 5;
            okCfg.channel_num = slot;
            TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(okCfg));

            meshtastic_Config_LoRaConfig afterClamp = okCfg;
            RadioInterface::clampConfigLora(afterClamp);
            TEST_ASSERT_FALSE(afterClamp.use_preset);
            TEST_ASSERT_EQUAL_UINT16(31, afterClamp.bandwidth);
            TEST_ASSERT_EQUAL_UINT8(7, afterClamp.spread_factor);
            TEST_ASSERT_EQUAL_UINT8(5, afterClamp.coding_rate);
            TEST_ASSERT_EQUAL_UINT32(slot, afterClamp.channel_num);
        }

        MockRadioInterface radio;
        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        config.lora.use_preset = false;
        config.lora.bandwidth = 31;
        config.lora.spread_factor = 7;
        config.lora.coding_rate = 5;
        config.lora.channel_num = 13;
        radio.reconfigure();
        TEST_ASSERT_FALSE(config.lora.use_preset);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 31.25f, radio.getBw());
        TEST_ASSERT_EQUAL_UINT8(7, radio.getSf());
        TEST_ASSERT_EQUAL_UINT8(5, radio.getCr());
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 923.000f, radio.getFreq());

        // > 4s airtime config (31.25 kHz, SF=12, CR=8) rejected & clamped to LITE_FAST
        meshtastic_Config_LoRaConfig overAirtime = meshtastic_Config_LoRaConfig_init_zero;
        overAirtime.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        overAirtime.use_preset = false;
        overAirtime.bandwidth = 31;
        overAirtime.spread_factor = 12;
        overAirtime.coding_rate = 8;
        overAirtime.channel_num = 13;
        TEST_ASSERT_FALSE(RadioInterface::validateConfigLora(overAirtime));

        RadioInterface::clampConfigLora(overAirtime);
        TEST_ASSERT_TRUE(overAirtime.use_preset);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, overAirtime.modem_preset);

        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        config.lora.use_preset = false;
        config.lora.bandwidth = 31;
        config.lora.spread_factor = 12;
        config.lora.coding_rate = 8;
        radio.reconfigure();
        TEST_ASSERT_TRUE(config.lora.use_preset);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, config.lora.modem_preset);
    }

    service = nullptr;
    delete capturingComplianceService;
    capturingComplianceService = nullptr;
}

// Pure beacon target helper regression guard:
//   - JapanRegulatory::isBeaconTargetAllowed() validates preset/custom BW, 4s airtime, and real frequency_offset
//     without touching RadioInterface's static slot/channel-name flags.
void test_giteki_beacon_target_helper_pure_and_offset_aware(void)
{
    const RegionInfo *jp = getRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    const JapanRegulatory::GitekiLimits singleCh = {922.9f, 923.1f, 0.0f, 125.0f, 0u, 1u, 0u};

    RadioInterface::uses_default_frequency_slot = false;
    RadioInterface::uses_custom_channel_name = true;

    meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
    cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
    cfg.use_preset = true;
    cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;

    TEST_ASSERT_TRUE(JapanRegulatory::isBeaconTargetAllowed(jp, cfg, 13, 0.0f, singleCh));
    TEST_ASSERT_TRUE(JapanRegulatory::isBeaconTargetAllowed(jp, cfg, 13, 0.010f, singleCh));
    TEST_ASSERT_FALSE(JapanRegulatory::isBeaconTargetAllowed(jp, cfg, 13, 0.050f, singleCh));
    TEST_ASSERT_FALSE(JapanRegulatory::isBeaconTargetAllowed(jp, cfg, 5, 0.0f, singleCh));

    cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST;
    TEST_ASSERT_FALSE(JapanRegulatory::isBeaconTargetAllowed(jp, cfg, 6, 0.0f, singleCh));

    // Custom >4s airtime (31.25 kHz SF12 CR8) rejected even on Slot 13
    cfg.use_preset = false;
    cfg.bandwidth = 31;
    cfg.spread_factor = 12;
    cfg.coding_rate = 8;
    TEST_ASSERT_FALSE(JapanRegulatory::isBeaconTargetAllowed(jp, cfg, 13, 0.0f, singleCh));

    // Custom <4s airtime (31.25 kHz SF7 CR5) allowed on Slot 13
    cfg.spread_factor = 7;
    cfg.coding_rate = 5;
    TEST_ASSERT_TRUE(JapanRegulatory::isBeaconTargetAllowed(jp, cfg, 13, 0.0f, singleCh));

    TEST_ASSERT_FALSE(RadioInterface::uses_default_frequency_slot);
    TEST_ASSERT_TRUE(RadioInterface::uses_custom_channel_name);
}

// ---------------------------------------------------------------------------
// Per-device JP Giteki TX power clamping, non-sticky tx_power=0, 0 dBm cap,
// low/negative power bounds, and no Ham bypass
//
// Pinned:
//   - JapanRegulatory::getEffectiveMaxTxPowerDbm(): returns region->powerLimit for non-JP;
//     on JP returns min(13, maxTxPowerDbm if >=0, matching unit maxTxPower{1,2,3}UnitDbm if >=0).
//   - RadioInterface::applyModemConfig() and limitPower(): on JP, tx_power == 0 stays 0 in
//     config.lora.tx_power across bandwidth switches while dynamically resolving member `power`
//     (Wio-LR2021 2 <-> 10 dBm, Unit C6L 6 <-> 1 dBm); explicit 0 dBm cap never hits 17/255;
//     owner.is_licensed == true on JP does NOT bypass Giteki TX power cap or TX_GAIN_LORA.
//   - Negative tx_power in [-9, -1] (e.g. -5, -9 dBm) is preserved as low power on JP without
//     jumping to maxTxPower; values < -9 (e.g. -20, -128) clamp to -9 dBm with a Level_INFO
//     "for this device" notice, and limitPower() saturates TX_GAIN_LORA subtraction without
//     int8_t underflow.
// ---------------------------------------------------------------------------

void test_giteki_effective_max_tx_power_dbm(void)
{
    const RegionInfo *jp = getRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    const RegionInfo *us = getRegion(meshtastic_Config_LoRaConfig_RegionCode_US);
    const RegionInfo *eu = getRegion(meshtastic_Config_LoRaConfig_RegionCode_EU_868);
    TEST_ASSERT_NOT_NULL(jp);
    TEST_ASSERT_NOT_NULL(us);
    TEST_ASSERT_NOT_NULL(eu);

    // 1. Default -1 across all power fields -> JP standard 13 dBm
    const JapanRegulatory::GitekiLimits defaultLimits = {920.5f, 923.5f, 0.0f, 0.0f, 0u, 0u, 0u};
    TEST_ASSERT_EQUAL_INT8(13, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 125.0f, defaultLimits));
    TEST_ASSERT_EQUAL_INT8(13, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 250.0f, defaultLimits));
    TEST_ASSERT_EQUAL_INT8(13, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 500.0f, defaultLimits));

    // 2. Flat per-device limits: T1000-E (12), Stamp LoRa-1262 (9), LILYGO (4), explicit 0 dBm (1 mW), and >13 clamped to 13
    struct FlatCase {
        int16_t maxDbm;
        int8_t expected;
    };
    const FlatCase flatCases[] = {{12, 12}, {9, 9}, {4, 4}, {0, 0}, {20, 13}};
    for (const auto &c : flatCases) {
        JapanRegulatory::GitekiLimits lim = defaultLimits;
        lim.maxTxPowerDbm = c.maxDbm;
        TEST_ASSERT_EQUAL_INT8(c.expected, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 62.5f, lim));
        TEST_ASSERT_EQUAL_INT8(c.expected, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 125.0f, lim));
        TEST_ASSERT_EQUAL_INT8(c.expected, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 250.0f, lim));

        // Non-JP regions always pass through their own powerLimit untouched
        TEST_ASSERT_EQUAL_INT8((int8_t)us->powerLimit, JapanRegulatory::getEffectiveMaxTxPowerDbm(us, 250.0f, lim));
        TEST_ASSERT_EQUAL_INT8((int8_t)eu->powerLimit, JapanRegulatory::getEffectiveMaxTxPowerDbm(eu, 125.0f, lim));
    }

    // 3. Unit C6L per-BW limits: 1-unit (62.5/125 kHz) -> 6 dBm, 3-unit (500 kHz) -> 1 dBm
    {
        JapanRegulatory::GitekiLimits c6l = {921.9f,
                                             923.5f,
                                             0.0f,
                                             0.0f,
                                             JapanRegulatory::JP_BW_BIT_125 | JapanRegulatory::JP_BW_BIT_500,
                                             0u,
                                             JapanRegulatory::JP_UNIT_BIT_1 | JapanRegulatory::JP_UNIT_BIT_3};
        c6l.maxTxPower1UnitDbm = 6;
        c6l.maxTxPower3UnitDbm = 1;
        TEST_ASSERT_EQUAL_INT8(6, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 62.5f, c6l));
        TEST_ASSERT_EQUAL_INT8(6, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 125.0f, c6l));
        TEST_ASSERT_EQUAL_INT8(1, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 500.0f, c6l));
        TEST_ASSERT_EQUAL_INT8((int8_t)us->powerLimit, JapanRegulatory::getEffectiveMaxTxPowerDbm(us, 125.0f, c6l));
    }

    // 4. Wio-LR2021 per-unit limits: 1-unit (125 kHz) -> 2 dBm, 2-unit (250 kHz) -> 10 dBm
    {
        JapanRegulatory::GitekiLimits lr2021 = {920.5f, 923.5f, 0.0f, 250.0f, 0u, 2u, 0u};
        lr2021.maxTxPower1UnitDbm = 2;
        lr2021.maxTxPower2UnitDbm = 10;
        TEST_ASSERT_EQUAL_INT8(2, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 125.0f, lr2021));
        TEST_ASSERT_EQUAL_INT8(10, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 250.0f, lr2021));

        // Combined flat + per-unit cap takes the minimum
        lr2021.maxTxPowerDbm = 8;
        TEST_ASSERT_EQUAL_INT8(2, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 125.0f, lr2021));
        TEST_ASSERT_EQUAL_INT8(8, JapanRegulatory::getEffectiveMaxTxPowerDbm(jp, 250.0f, lr2021));
    }
}

void test_giteki_tx_power_apply_modem_and_limit_power(void)
{
    const meshtastic_ChannelFile savedChannels = channelFile;
    const bool savedLicensed = devicestate.owner.is_licensed;
    channels.initDefaults();
    devicestate.owner.is_licensed = false;

    // 1. Unit C6L limits: tx_power = 0 stays 0 across 125 <-> 500 kHz switches while resolving 6 <-> 1 dBm
    {
        JapanRegulatory::GitekiLimits c6l = {921.9f,
                                             923.5f,
                                             0.0f,
                                             0.0f,
                                             JapanRegulatory::JP_BW_BIT_125 | JapanRegulatory::JP_BW_BIT_500,
                                             0u,
                                             JapanRegulatory::JP_UNIT_BIT_1 | JapanRegulatory::JP_UNIT_BIT_3};
        c6l.maxTxPower1UnitDbm = 6;
        c6l.maxTxPower3UnitDbm = 1;
        JapanRegulatory::ScopedTestGitekiLimits scope(c6l);

        MockRadioInterface radio;
        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        config.lora.use_preset = true;
        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        config.lora.tx_power = 0;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8_MESSAGE(0, config.lora.tx_power, "tx_power=0 must stay 0 in JP config");
        TEST_ASSERT_EQUAL_INT8(6, radio.getPower());
        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8(6, radio.getPower());

        // Custom 500 kHz is clamped back to LITE_FAST (125 kHz -> 6 dBm) under the single-window LBT <= 250 kHz cap.
        config.lora.use_preset = false;
        config.lora.bandwidth = 500;
        config.lora.spread_factor = 7;
        config.lora.coding_rate = 5;
        config.lora.channel_num = 4;
        radio.reconfigure();
        TEST_ASSERT_TRUE(config.lora.use_preset);
        TEST_ASSERT_EQUAL(meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST, config.lora.modem_preset);
        TEST_ASSERT_EQUAL_INT8(0, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(6, radio.getPower());
        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8(6, radio.getPower());

        // Explicit tx_power = 10 on LITE_FAST clamps down to 1-unit limit (6 dBm)
        config.lora.use_preset = true;
        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        config.lora.channel_num = 0;
        config.lora.tx_power = 10;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(6, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(6, radio.getPower());
    }

    // 2. Wio-LR2021 round trip (125 <-> 250 <-> 125 <-> 250 kHz) with tx_power = 0 tracks 2 <-> 10 dBm cleanly
    {
        JapanRegulatory::GitekiLimits lr2021 = {920.5f, 923.5f, 0.0f, 250.0f, 0u, 2u, 0u};
        lr2021.maxTxPower1UnitDbm = 2;
        lr2021.maxTxPower2UnitDbm = 10;
        JapanRegulatory::ScopedTestGitekiLimits scope(lr2021);

        MockRadioInterface radio;
        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        config.lora.use_preset = true;
        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        config.lora.tx_power = 0;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(0, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(2, radio.getPower());
        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8(2, radio.getPower());

        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(0, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(10, radio.getPower());
        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8(10, radio.getPower());

        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(0, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(2, radio.getPower());

        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(0, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(10, radio.getPower());
        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8(10, radio.getPower());
    }

    // 3. Explicit 0 dBm (1 mW) cap must NOT boost to 17 dBm or 255
    {
        JapanRegulatory::GitekiLimits zeroMw = {920.5f, 923.5f, 0.0f, 125.0f, 0u, 1u, 0u};
        zeroMw.maxTxPowerDbm = 0;
        JapanRegulatory::ScopedTestGitekiLimits scope(zeroMw);

        MockRadioInterface radio;
        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        config.lora.use_preset = true;
        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        config.lora.tx_power = 0;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(0, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(0, radio.getPower());
        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8(0, radio.getPower());

        config.lora.tx_power = 5;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(0, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(0, radio.getPower());
    }

    // 4. owner.is_licensed = true (Ham mode) on JP must NOT bypass Giteki TX power cap or TX_GAIN_LORA subtraction
    {
        JapanRegulatory::GitekiLimits cap10 = {920.5f, 923.5f, 0.0f, 125.0f, 0u, 1u, 0u};
        cap10.maxTxPowerDbm = 10;
        JapanRegulatory::ScopedTestGitekiLimits scope(cap10);
        devicestate.owner.is_licensed = true;

        MockRadioInterface radio;
        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        config.lora.use_preset = true;
        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        config.lora.tx_power = 20;
        radio.reconfigure();
        TEST_ASSERT_EQUAL_INT8(10, config.lora.tx_power);
        TEST_ASSERT_EQUAL_INT8(10, radio.getPower());

#if ARCH_PORTDUINO && !HAS_LORA_FEM
        const int savedPaPoints = portduino_config.num_pa_points;
        const uint16_t savedGain0 = portduino_config.tx_gain_lora[0];
        portduino_config.num_pa_points = 1;
        portduino_config.tx_gain_lora[0] = 3;

        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8_MESSAGE(7, radio.getPower(),
                                       "TX_GAIN_LORA must still be subtracted on JP when owner.is_licensed == true");

        // Saturating subtraction: negative power with TX_GAIN_LORA must never underflow int8_t into positive power
        config.lora.tx_power = -128;
        radio.limitPowerPublic(22);
        TEST_ASSERT_EQUAL_INT8(-12, radio.getPower()); // clamped to -9 then -3 = -12 dBm

        portduino_config.num_pa_points = savedPaPoints;
        portduino_config.tx_gain_lora[0] = savedGain0;
#endif
    }

    devicestate.owner.is_licensed = savedLicensed;
    channelFile = savedChannels;
    channels.onConfigChanged();
}

void test_giteki_tx_power_negative_floor_and_low_power_preserved(void)
{
    const meshtastic_ChannelFile savedChannels = channelFile;
    const bool savedLicensed = devicestate.owner.is_licensed;
    channels.initDefaults();
    devicestate.owner.is_licensed = false;

    capturingComplianceService = new CapturingComplianceService();
    service = capturingComplianceService;

    JapanRegulatory::GitekiLimits c6l = {921.9f,
                                         923.5f,
                                         0.0f,
                                         0.0f,
                                         JapanRegulatory::JP_BW_BIT_125 | JapanRegulatory::JP_BW_BIT_500,
                                         0u,
                                         JapanRegulatory::JP_UNIT_BIT_1 | JapanRegulatory::JP_UNIT_BIT_3};
    c6l.maxTxPower1UnitDbm = 6;
    c6l.maxTxPower3UnitDbm = 1;

    {
        JapanRegulatory::ScopedTestGitekiLimits scope(c6l);
        MockRadioInterface radio;

        // 1. Valid low negative power (-5, -9 dBm) is preserved untouched with 0 notifications (never jumped to max)
        for (int8_t lowPower : {int8_t(-5), int8_t(-9)}) {
            capturingComplianceService->messages.clear();
            capturingComplianceService->types.clear();
            capturingComplianceService->levels.clear();

            meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
            cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
            cfg.use_preset = true;
            cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
            cfg.tx_power = lowPower;

            TEST_ASSERT_TRUE(RadioInterface::validateConfigLora(cfg));
            RadioInterface::clampConfigLora(cfg);
            TEST_ASSERT_EQUAL_INT8(lowPower, cfg.tx_power);
            TEST_ASSERT_EQUAL_UINT(0, (unsigned)capturingComplianceService->messages.size());

            config.lora = cfg;
            radio.reconfigure();
            TEST_ASSERT_EQUAL_INT8(lowPower, config.lora.tx_power);
            TEST_ASSERT_EQUAL_INT8(lowPower, radio.getPower());
            radio.limitPowerPublic(22);
            TEST_ASSERT_EQUAL_INT8(lowPower, radio.getPower());

            devicestate.owner.is_licensed = true;
            radio.limitPowerPublic(22);
            TEST_ASSERT_EQUAL_INT8(lowPower, radio.getPower());
            devicestate.owner.is_licensed = false;
        }

        // 2. Out-of-range negative power (-20, -128) clamps to JP_MIN_TX_POWER_DBM (-9 dBm), NOT maxTxPower
        for (int8_t tooLow : {int8_t(-20), int8_t(-128)}) {
            capturingComplianceService->messages.clear();
            capturingComplianceService->types.clear();
            capturingComplianceService->levels.clear();

            meshtastic_Config_LoRaConfig cfg = meshtastic_Config_LoRaConfig_init_zero;
            cfg.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
            cfg.use_preset = true;
            cfg.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
            cfg.tx_power = tooLow;

            RadioInterface::clampConfigLora(cfg);
            TEST_ASSERT_EQUAL_INT8(JapanRegulatory::JP_MIN_TX_POWER_DBM, cfg.tx_power);
            TEST_ASSERT_EQUAL_UINT(1, (unsigned)capturingComplianceService->messages.size());
            TEST_ASSERT_EQUAL(meshtastic_LogRecord_Level_INFO, capturingComplianceService->levels[0]);
            TEST_ASSERT_NOT_EQUAL(std::string::npos, capturingComplianceService->messages[0].find("for this device"));

            config.lora = cfg;
            config.lora.tx_power = tooLow;
            radio.reconfigure();
            TEST_ASSERT_EQUAL_INT8(JapanRegulatory::JP_MIN_TX_POWER_DBM, config.lora.tx_power);
            TEST_ASSERT_EQUAL_INT8(JapanRegulatory::JP_MIN_TX_POWER_DBM, radio.getPower());

            config.lora.tx_power = tooLow;
            radio.limitPowerPublic(22);
            TEST_ASSERT_EQUAL_INT8(JapanRegulatory::JP_MIN_TX_POWER_DBM, radio.getPower());
        }

        // 3. Excess positive power (+13) clamps to maxTxPower (6 dBm) with Level_INFO "for this device"
        capturingComplianceService->messages.clear();
        capturingComplianceService->levels.clear();
        meshtastic_Config_LoRaConfig excess = meshtastic_Config_LoRaConfig_init_zero;
        excess.region = meshtastic_Config_LoRaConfig_RegionCode_JP;
        excess.use_preset = true;
        excess.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;
        excess.tx_power = 13;
        RadioInterface::clampConfigLora(excess);
        TEST_ASSERT_EQUAL_INT8(6, excess.tx_power);
        TEST_ASSERT_EQUAL_UINT(1, (unsigned)capturingComplianceService->messages.size());
        TEST_ASSERT_EQUAL(meshtastic_LogRecord_Level_INFO, capturingComplianceService->levels[0]);
        TEST_ASSERT_NOT_EQUAL(std::string::npos, capturingComplianceService->messages[0].find("for this device"));
    }

    service = nullptr;
    delete capturingComplianceService;
    capturingComplianceService = nullptr;
    devicestate.owner.is_licensed = savedLicensed;
    channelFile = savedChannels;
    channels.onConfigChanged();
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();

    RUN_TEST(test_pause_duration_getter);
    RUN_TEST(test_pause_first_transmission_no_defer);
    RUN_TEST(test_pause_consecutive_transmission_held_before_50ms);
    RUN_TEST(test_pause_does_not_shorten_existing_longer_tx_after);
    RUN_TEST(test_failed_start_does_not_trigger_tx_pause);

    RUN_TEST(test_carrier_sense_free_below_threshold);
    RUN_TEST(test_carrier_sense_busy_at_threshold);
    RUN_TEST(test_carrier_sense_busy_above_threshold);
    RUN_TEST(test_carrier_sense_busy_spike_during_window);
    RUN_TEST(test_carrier_sense_20_samples_clear_window);
    RUN_TEST(test_carrier_sense_threshold_boundaries);
    RUN_TEST(test_carrier_sense_unavailable_and_invalid_rssi_does_not_block);
    RUN_TEST(test_carrier_sense_ultra_low_rssi_valid_and_clear);
    RUN_TEST(test_is_valid_rssi_helper);
    RUN_TEST(test_carrier_sense_positive_rssi_and_error_codes_do_not_block);
    RUN_TEST(test_carrier_sense_null_iface_fails_safely);
    RUN_TEST(test_carrier_sense_no_valid_samples_defers_tx);
    RUN_TEST(test_before_transmit_busy_defers_and_backs_off);
    RUN_TEST(test_packet_released_resets_busy_count);
    RUN_TEST(test_packet_released_ignores_unrelated_queued_packet);
    RUN_TEST(test_backoff_early_wakeup_preserves_count_and_skips_sense);
    RUN_TEST(test_dispatcher_packet_released_resets_busy_count);
    RUN_TEST(test_exponential_backoff_computation);

    RUN_TEST(test_bonded_carrier_sense_bw_all_meshtastic_bws);
    RUN_TEST(test_discrete_gfsk_rx_bw_selectors_all_chips);
    RUN_TEST(test_carrier_sense_guard_balance_and_target_bw);
    RUN_TEST(test_zero_lna_offset_threshold_no_hidden_offset);
    RUN_TEST(test_pre_stage_transmit_enforces_pause_and_backoff_without_lbt_scan);
    RUN_TEST(test_japan_tx_hook_in_carrier_sense_reentrancy_guard);

    RUN_TEST(test_non_jp_bypasses_carrier_sense);
    RUN_TEST(test_non_jp_bypasses_pause_enforcement);
    RUN_TEST(test_carrier_sense_hook_count_and_non_jp_zero_overhead_isolation);
    RUN_TEST(test_deterministic_tail_hook_ordering);
    RUN_TEST(test_persistent_pause_across_mesh_beacon_region_switches);
    RUN_TEST(test_persistent_pause_and_backoff_half_range_wrap_no_multiday_stall);
    RUN_TEST(test_carrier_sense_fault_escalation_and_double_failure_abort);
    RUN_TEST(test_arib_carrier_sense_window_and_jp_config_caps);
    RUN_TEST(test_static_japan_hook_unlink_during_packet_released_traversal);
#if ARCH_PORTDUINO
    RUN_TEST(test_simradio_non_jp_isolation);
    RUN_TEST(test_simradio_jp_tx_pipeline_ordering);
#endif

    RUN_TEST(test_max_tx_duration_getter);
    RUN_TEST(test_calculate_lora_airtime_ms);
    RUN_TEST(test_validate_config_lora_jp_rejects_custom_settings_exceeding_4s);
    RUN_TEST(test_validate_config_lora_jp_accepts_custom_settings_under_4s);
    RUN_TEST(test_clamp_config_lora_jp_clamps_custom_settings_exceeding_4s);
    RUN_TEST(test_validate_config_lora_non_jp_allows_custom_settings_exceeding_4s);
    RUN_TEST(test_apply_modem_config_jp_clamps_custom_over_4s);

    RUN_TEST(test_null_packet_is_noop);
    RUN_TEST(test_dispatcher_integration);
    RUN_TEST(test_millisecond_rollover_safety);
    RUN_TEST(test_pause_armed_at_tick_zero_and_midnight_wrap);
    RUN_TEST(test_defer_delay_rollover_across_uint32_max);
    RUN_TEST(test_dynamic_hook_attachment_on_region_switch);
    RUN_TEST(test_radio_reconfigure_region_switch);
    RUN_TEST(test_stack_allocated_hook_does_not_clobber_global);

    RUN_TEST(test_giteki_bonded_unit_channels_and_bandwidth_allowance);
    RUN_TEST(test_giteki_m5stack_1unit_and_non_contiguous_bacl_mask);
    RUN_TEST(test_giteki_single_channel_lilygo_slot13_clamping);
    RUN_TEST(test_giteki_frequency_offset_and_no_180day_or_ham_bypass);
    RUN_TEST(test_giteki_sub62_5kHz_option1_mask_vs_bwmax_and_airtime);
    RUN_TEST(test_giteki_beacon_target_helper_pure_and_offset_aware);
    RUN_TEST(test_giteki_effective_max_tx_power_dbm);
    RUN_TEST(test_giteki_tx_power_apply_modem_and_limit_power);
    RUN_TEST(test_giteki_tx_power_negative_floor_and_low_power_preserved);

    exit(UNITY_END());
}

void loop() {}
