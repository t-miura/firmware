// ARIB STD-T108 Japan regulatory compliance tests: bonded unit-channel G/FSK carrier-sense
// bandwidth selection, discrete per-chip RX BW selectors, carrier-sense LBT decision logic,
// inter-transmission 50 ms pause, exponential backoff, preStageTransmit ISR_TX LBT skip, and
// non-JP region isolation (including full SimRadio TX isolation).
//
// Why: Japan's 920 MHz ARIB STD-T108 rules require 5 ms RSSI carrier sensing at -80 dBm over the
// full bonded unit-channel width (200 kHz * n) in G/FSK mode (with external FEM LNA and modem Rx
// boost disabled, so raw RSSI is compared directly against -80 dBm with zero offset), a 50 ms
// quiet pause after every TX, and exponential backoff on busy channels, while leaving non-JP
// regions completely untouched.
//
// Regressions guarded:
//   - RadioLib's midpoint findRxBw() rounding 200 -> 187.2 kHz or 400 -> 373.6 kHz (narrower than
//     the bonded unit channel), or failing to clamp to chip hardware maximums.
//   - Re-introducing a fixed LNA RSSI offset (e.g. -16 dB) that would shift the -80 dBm gate.
//   - Unbalanced enterCarrierSense() / exitCarrierSense() calls on busy/no-sample paths, or
//     calling exitCarrierSense() when enterCarrierSense() failed.
//   - Running the 5 ms G/FSK carrier-sense scan inside ISR_TX (preStageTransmit()) instead of
//     enforcing only pause/backoff there and deferring LBT to TRANSMIT_DELAY_COMPLETED.
//   - Non-JP regions (US, EU_868, ANZ) entering G/FSK carrier sense or incurring TX pause/defer.

#include "Arduino.h"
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
#include "mesh/regulatory/JapanTxHook.h"
#if ARCH_PORTDUINO
#include "platform/portduino/SimRadio.h"
#endif
#include "support/MockMeshService.h"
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
    bool inCarrierSenseMode = false;
    uint32_t enterCarrierSenseCount = 0;
    uint32_t exitCarrierSenseCount = 0;
    float lastTargetDscBwKHz = 0.0f;
    uint32_t samplesInCarrierSense = 0;
    uint32_t samplesOutsideCarrierSense = 0;
    JapanTxHook *reentrantHook = nullptr;
    bool reentrantCalled = false;
    bool reentrantResult = true;

    void setBwForTest(float b) { bw = b; }

    bool enterCarrierSense(float targetDscBwKHz) override
    {
        enterCarrierSenseCount++;
        lastTargetDscBwKHz = targetDscBwKHz;
        if (!enterCarrierSenseReturn) {
            inCarrierSenseMode = false;
            return false;
        }
        inCarrierSenseMode = true;
        return true;
    }

    void exitCarrierSense() override
    {
        exitCarrierSenseCount++;
        inCarrierSenseMode = false;
    }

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
    float lastTargetBwKHz = 0.0f;

    bool enterCarrierSense(float targetDscBwKHz) override
    {
        enterCount++;
        lastTargetBwKHz = targetDscBwKHz;
        return SimRadio::enterCarrierSense(targetDscBwKHz);
    }

    void exitCarrierSense() override
    {
        exitCount++;
        SimRadio::exitCarrierSense();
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
    Time::useRealClock();
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_UNSET);
    initJapanTxHook();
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

    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);
    // 1st backoff: range [250, 500]
    const uint32_t delay1 = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(delay1 >= 250);
    TEST_ASSERT_TRUE(delay1 <= 500);

    // 2nd consecutive busy (after 1st backoff has elapsed)
    Time::setTestMillis(6000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(2, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);
    // 2nd backoff: range [500, 1000]
    const uint32_t delay2 = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(delay2 >= 500);
    TEST_ASSERT_TRUE(delay2 <= 1000);

    // Channel becomes free after 2nd backoff: transmits and resets busy count
    radio.rssiToReturn = -90;
    Time::setTestMillis(9000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(0, hook.getDeferDelayMs(9000));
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

    // US region must ignore RSSI and return PRETX_SEND immediately
    Time::setTestMillis(1000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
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
}

void test_dispatcher_integration(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;
    radio.rssiToReturn = -70; // Busy

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x4001;

    // Calling via RadioTxHooks dispatcher must route to JapanTxHook without mutating pkt.tx_after
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, pkt.tx_after);
    const uint32_t backoff = RadioTxHooks::getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(backoff >= 250 && backoff <= 500);

    // Advance past backoff and clear channel
    Time::advanceTestMillis(backoff);
    radio.rssiToReturn = -90;
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::beforeTransmit(&radio, &pkt));

    // Complete sending
    RadioTxHooks::postTransmit(&radio, &pkt);

    // Consecutive transmit immediately after must defer via dispatcher for 50ms pause
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x4002;
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt2));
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
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt1));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());

    // Packet is released/dropped
    hook.packetReleased(&radio, &pkt1);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, hook.getBusyCount(), "packetReleased must reset busy count");

    // Next independent packet starts with fresh count 1 on busy
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x6002;
    Time::setTestMillis(6000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt2));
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

    // RSSI 0 (uninitialized / unavailable) throughout entire window must fail-safe
    radio.rssiToReturn = 0;
    Time::setTestMillis(1000);
    TEST_ASSERT_FALSE_MESSAGE(hook.performCarrierSense(&radio), "All-zero RSSI must fail carrier sense");

    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x8001;
    Time::setTestMillis(2000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());

    // All error codes (-706) throughout window must also fail-safe
    radio.rssiToReturn = -706;
    Time::setTestMillis(3000);
    TEST_ASSERT_FALSE_MESSAGE(hook.performCarrierSense(&radio), "All-error RSSI must fail carrier sense");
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
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::beforeTransmit(&radio, &pkt));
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
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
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
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    const uint32_t samplesAfterFirstSense = radio.sampleCount;
    const uint32_t delay = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(delay >= 250 && delay <= 500);

    // An ISR_RX or allowShorten wakeup before backoff expires must defer without re-sensing or incrementing busyCount.
    Time::advanceTestMillis(delay - 10);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    TEST_ASSERT_EQUAL_UINT32(samplesAfterFirstSense, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(10, hook.getDeferDelayMs(Time::getMillis()));

    // Once backoff expires and channel clears, transmission proceeds and resets busyCount.
    Time::advanceTestMillis(10);
    radio.rssiToReturn = -90;
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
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
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &frontPkt));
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

// CarrierSenseGuard must always balance enterCarrierSense(bondedBw)/exitCarrierSense() on clear, busy,
// and no-sample paths, and must never call exitCarrierSense() when enterCarrierSense() returns false.
void test_carrier_sense_guard_balance_and_target_bw(void)
{
    JapanTxHook hook;
    meshtastic_MeshPacket pkt = meshtastic_MeshPacket_init_zero;
    pkt.id = 0x9001;

    // 1. Clear channel (125 kHz -> 200 kHz bonded): 1 enter, 1 exit, all samples inside carrier sense
    {
        MockRadioInterface radio;
        radio.setBwForTest(125.0f);
        radio.rssiToReturn = -85;
        Time::setTestMillis(1000);
        TEST_ASSERT_TRUE(hook.performCarrierSense(&radio));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, radio.lastTargetDscBwKHz);
        TEST_ASSERT_FALSE(radio.inCarrierSenseMode);
        TEST_ASSERT_GREATER_THAN_UINT32(0, radio.samplesInCarrierSense);
        TEST_ASSERT_EQUAL_UINT32(0, radio.samplesOutsideCarrierSense);
    }

    // 2. Busy channel (250 kHz -> 400 kHz bonded): 1 enter, 1 exit, returns false
    {
        MockRadioInterface radio;
        radio.setBwForTest(250.0f);
        radio.rssiToReturn = -75;
        Time::setTestMillis(2000);
        TEST_ASSERT_FALSE(hook.performCarrierSense(&radio));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 400.0f, radio.lastTargetDscBwKHz);
        TEST_ASSERT_FALSE(radio.inCarrierSenseMode);
        TEST_ASSERT_EQUAL_UINT32(0, radio.samplesOutsideCarrierSense);
    }

    // 3. No valid RSSI sample (500 kHz -> 600 kHz bonded): 1 enter, 1 exit, returns false
    {
        MockRadioInterface radio;
        radio.setBwForTest(500.0f);
        radio.rssiToReturn = -706; // RADIOLIB_ERR_INVALID_RSSI / driver error
        Time::setTestMillis(3000);
        TEST_ASSERT_FALSE(hook.performCarrierSense(&radio));
        TEST_ASSERT_EQUAL_UINT32(1, radio.enterCarrierSenseCount);
        TEST_ASSERT_EQUAL_UINT32(1, radio.exitCarrierSenseCount);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 600.0f, radio.lastTargetDscBwKHz);
        TEST_ASSERT_FALSE(radio.inCarrierSenseMode);
    }

    // 4. enterCarrierSense() failure: exitCarrierSense() MUST NOT be called, no RSSI samples, PRETX_DEFER
    {
        setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
        MockRadioInterface radio;
        radio.setBwForTest(125.0f);
        radio.enterCarrierSenseReturn = false;
        radio.rssiToReturn = -100;
        Time::setTestMillis(4000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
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

    // -81 dBm must clear; -80, -79, -65, -64 dBm must all defer (no -16 dB shift to -96..-80)
    const int16_t busyLevels[] = {-80, -79, -65, -64};
    for (int16_t lvl : busyLevels) {
        hook.reset();
        MockRadioInterface radio;
        radio.rssiToReturn = lvl;
        Time::setTestMillis(5000);
        TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt));
        TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    }

    hook.reset();
    MockRadioInterface radio;
    radio.rssiToReturn = -81;
    Time::setTestMillis(6000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, hook.beforeTransmit(&radio, &pkt));
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());
}

// preStageTransmit() (ISR_TX) must enforce pauseArmed and backoffArmed while skipping the 5 ms G/FSK LBT scan.
void test_pre_stage_transmit_enforces_pause_and_backoff_without_lbt_scan(void)
{
    setRegion(meshtastic_Config_LoRaConfig_RegionCode_JP);
    JapanTxHook hook;
    MockRadioInterface radio;

    meshtastic_MeshPacket pkt1 = meshtastic_MeshPacket_init_zero;
    pkt1.id = 0x9003;
    meshtastic_MeshPacket pkt2 = meshtastic_MeshPacket_init_zero;
    pkt2.id = 0x9004;

    // 1. pauseArmed enforced at ISR_TX; once elapsed, returns PRETX_SEND without scanning RSSI
    Time::setTestMillis(1000);
    hook.postTransmit(&radio, &pkt1);

    radio.rssiToReturn = -50; // Busy channel if scanned
    Time::setTestMillis(1020);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());

    Time::setTestMillis(1050);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(0, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(0, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(0, hook.getBusyCount());

    // 2. backoffArmed enforced at ISR_TX; once elapsed, returns PRETX_SEND without touching busyCount or scanning
    Time::setTestMillis(5000);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, hook.beforeTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());
    const uint32_t enterBeforePreStage = radio.enterCarrierSenseCount;
    const uint32_t samplesBeforePreStage = radio.sampleCount;
    const uint32_t backoffDelay = hook.getDeferDelayMs(Time::getMillis());
    TEST_ASSERT_TRUE(backoffDelay >= 250 && backoffDelay <= 500);

    Time::advanceTestMillis(10);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_DEFER, RadioTxHooks::preStageTransmit(&radio, &pkt2));
    TEST_ASSERT_EQUAL_UINT32(enterBeforePreStage, radio.enterCarrierSenseCount);
    TEST_ASSERT_EQUAL_UINT32(samplesBeforePreStage, radio.sampleCount);
    TEST_ASSERT_EQUAL_UINT32(1, hook.getBusyCount());

    Time::advanceTestMillis(backoffDelay);
    TEST_ASSERT_EQUAL_INT(RadioTxHook::PRETX_SEND, RadioTxHooks::preStageTransmit(&radio, &pkt2));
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
#endif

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
#if ARCH_PORTDUINO
    RUN_TEST(test_simradio_non_jp_isolation);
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

    exit(UNITY_END());
}

void loop() {}
