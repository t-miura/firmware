#pragma once

// SPI byte-level verification of G/FSK carrier-sense enter/exit, standbyForCarrierSense(),
// preambleHoldPeekable() bypass, getCurrentRSSI() skipReceive across all 5 radio families
// (SX126x, LR11x0, LR2021, RF95/SX127x, SX128x), exitCarrierSense(bool rearmRx) standby-to-TX
// handoff (zero throwaway SET_RX before SET_TX), RadioLibInterface::onNotify(TRANSMIT_DELAY_COMPLETED)
// pipeline ordering (beforeTransmit -> isChannelActive -> checkCarrierSense -> startSend) and
// abort recovery, plus LR20x0Interface::endGfskCarrierSense() RX FIFO flush.

#include "RecordingHal.h"
#include "RecordingLockingHal.h"
#include "TestUtil.h"
#include "UptimeClock.h"
#include "airtime.h"
#include "lr11x0_tests.h"
#include "lr20x0_interface_tests.h"
#include "main.h"
#include "mesh/LR1121Interface.h"
#include "mesh/MeshRadio.h"
#include "mesh/MeshService.h"
#include "mesh/NodeDB.h"
#include "mesh/RF95Interface.h"
#include "mesh/RadioTxHook.h"
#include "mesh/SX1262Interface.h"
#include "mesh/SX1280Interface.h"
#include "support/MockMeshService.h"
#include "sx126x_tests.h"
#include "sx128x_tests.h"
#include <string>

namespace carrier_sense_test
{

inline const std::vector<uint8_t> *findWriteReg16(const RecordingHal &hal, uint8_t opcode, uint16_t regAddr)
{
    const uint8_t hi = static_cast<uint8_t>(regAddr >> 8);
    const uint8_t lo = static_cast<uint8_t>(regAddr & 0xFF);
    return hal.last({opcode, hi, lo});
}

inline bool hasTxPrefix(const RecordingHal &hal, const std::vector<uint8_t> &prefix)
{
    return hal.first(prefix) != nullptr;
}

inline void ensureAirTime()
{
    if (!airTime) {
        static AirTime *testAirTime = new AirTime();
        airTime = testAirTime;
    }
}

inline meshtastic_MeshPacket *allocTestTxPacket(uint32_t id)
{
    meshtastic_MeshPacket *p = packetPool.allocZeroed();
    TEST_ASSERT_NOT_NULL(p);
    p->from = 0x11223344;
    p->to = NODENUM_BROADCAST;
    p->id = id;
    p->channel = 0;
    p->hop_limit = 3;
    p->hop_start = 3;
    p->which_payload_variant = meshtastic_MeshPacket_encrypted_tag;
    p->encrypted.size = 16;
    for (pb_size_t i = 0; i < p->encrypted.size; ++i)
        p->encrypted.bytes[i] = static_cast<uint8_t>(0xA0 + i);
    return p;
}

// ---------------------------------------------------------------------------
// 1. SX126x (SX1262Interface)
// ---------------------------------------------------------------------------

class TestSx1262Interface : public SX1262Interface
{
  public:
    explicit TestSx1262Interface(RecordingLockingHal *hal) : SX1262Interface(hal, 1, 7, RADIOLIB_NC, 2) { sx126xFraming(module); }

    using RadioLibInterface::detachSentPacket;
    using RadioLibInterface::enterCarrierSense;
    using RadioLibInterface::exitCarrierSense;
    using RadioLibInterface::finishSentPacket;
    using RadioLibInterface::startSend;
    using SX126xInterface::getCurrentRSSI;
    using SX126xInterface::standbyForCarrierSense;

    void prepareForCarrierSense(RecordingHal &hal)
    {
        sx126xFraming(module);
        savedFreq = 922.8f;
        bw = 125.0f;
        sf = 9;
        cr = 5;
        power = 10;
        preambleLength = 16;
        disabled = false;
        rxOffline = false;
        isReceiving = true;
        inCarrierSense = false;
        carrierSenseSeqHeld = false;
#if HAS_LORA_FEM
        femLnaBypassedForCs = false;
#endif
        if (sendingPacket) {
            ensureAirTime();
            finishSentPacket(detachSentPacket(false));
        }
        preambleHoldStart = 0;
        preambleHoldHeaderSeen = false;
        (void)chip.setFrequency(922.8f, true);
        hal.transactions.clear();
    }

    void cleanupSentPacket()
    {
        if (sendingPacket) {
            ensureAirTime();
            finishSentPacket(detachSentPacket(false));
        }
    }

    bool getIsReceiving() const { return isReceiving; }
    bool getInCarrierSense() const { return inCarrierSense; }
    bool getRxOffline() const { return rxOffline; }
    void setSavedFreqForTest(float f) { savedFreq = f; }
    meshtastic_MeshPacket *getSendingPacket() const { return sendingPacket; }
    void schedulePendingNotify() { notify(TRANSMIT_DELAY_COMPLETED, true); }
    void clearPendingNotify() { checkNotification(); }
    uint32_t onNotifyCount = 0;

  protected:
    void onNotify(uint32_t notification) override
    {
        onNotifyCount++;
        (void)notification;
    }
};

inline TestSx1262Interface &sx126xInterface(RecordingHal &hal)
{
    static RecordingLockingHal lockingHal(hal);
    static TestSx1262Interface *iface = [] {
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
        initRegion();
        return new TestSx1262Interface(&lockingHal);
    }();
    sx126xAnswerLora(hal);
    hal.reply({RADIOLIB_SX126X_CMD_GET_IRQ_STATUS}, 0x00, {0x04, 0x04});
    iface->prepareForCarrierSense(hal);
    return *iface;
}

inline void test_sx126x_carrier_sense_enter_and_exit_spi()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());

    // PacketType -> GFSK (0x00)
    const auto *pktType = hal.first({RADIOLIB_SX126X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(pktType);
    TEST_ASSERT_EQUAL_UINT32(2, pktType->size());
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX126X_PACKET_TYPE_GFSK, (*pktType)[1]);

    // ModulationParamsFSK: 200 kHz target -> 234.3 kHz (0x0A)
    const auto *modParams = hal.first({RADIOLIB_SX126X_CMD_SET_MODULATION_PARAMS});
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_UINT32(9, modParams->size());
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX126X_GFSK_RX_BW_234_3, (*modParams)[5]);

    // DIO IRQs masked to NONE and cleared
    const auto *dioIrq = hal.first({RADIOLIB_SX126X_CMD_SET_DIO_IRQ_PARAMS});
    TEST_ASSERT_NOT_NULL(dioIrq);
    const uint8_t irqNone[] = {RADIOLIB_SX126X_CMD_SET_DIO_IRQ_PARAMS, 0, 0, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(irqNone, dioIrq->data(), sizeof(irqNone));
    TEST_ASSERT_TRUE(hasTxPrefix(hal, {RADIOLIB_SX126X_CMD_CLEAR_IRQ_STATUS}));

    // Rx boost disabled: reg 0x08AC = power-saving (0x94)
    const auto *rxGainOff = findWriteReg16(hal, RADIOLIB_SX126X_CMD_WRITE_REGISTER, RADIOLIB_SX126X_REG_RX_GAIN);
    TEST_ASSERT_NOT_NULL(rxGainOff);
    TEST_ASSERT_EQUAL_UINT32(4, rxGainOff->size());
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX126X_RX_GAIN_POWER_SAVING, (*rxGainOff)[3]);

    // Continuous GFSK RX started
    const auto *setRx = hal.last({RADIOLIB_SX126X_CMD_SET_RX});
    TEST_ASSERT_NOT_NULL(setRx);
    const uint8_t rxInf[] = {RADIOLIB_SX126X_CMD_SET_RX, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(rxInf, setRx->data(), sizeof(rxInf));

    // Exit carrier sense -> restore LoRa, CRC, IQ, Rx boost, 0x8B5, and re-arm RX
    hal.transactions.clear();
    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());

    const auto *loraPktType = hal.first({RADIOLIB_SX126X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(loraPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX126X_PACKET_TYPE_LORA, (*loraPktType)[1]);

    // Rx boost restored: reg 0x08AC = boosted (0x96)
    const auto *rxGainOn = findWriteReg16(hal, RADIOLIB_SX126X_CMD_WRITE_REGISTER, RADIOLIB_SX126X_REG_RX_GAIN);
    TEST_ASSERT_NOT_NULL(rxGainOn);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX126X_RX_GAIN_BOOSTED, (*rxGainOn)[3]);

    // 0x08B5 RX patch re-applied (bit 0 = 1)
    const auto *reg8B5 = findWriteReg16(hal, RADIOLIB_SX126X_CMD_WRITE_REGISTER, 0x08B5);
    TEST_ASSERT_NOT_NULL(reg8B5);
    TEST_ASSERT_EQUAL_HEX8(0x01, (*reg8B5)[3] & 0x01);

    // LoRa RX re-armed
    TEST_ASSERT_TRUE(hasTxPrefix(hal, {RADIOLIB_SX126X_CMD_SET_RX, 0xFF, 0xFF, 0xFF}));
}

inline void test_sx126x_carrier_sense_400khz_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = false;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 400.0f));
    const auto *modParams = hal.first({RADIOLIB_SX126X_CMD_SET_MODULATION_PARAMS});
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX126X_GFSK_RX_BW_467_0, (*modParams)[5]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_sx126x_carrier_sense_clamped_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = false;

    // Clamped G/FSK RX BW (600 kHz > 467 kHz max) must fail closed, report hardware fault, and restore LoRa RX.
    bool fault = false;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 600.0f, &fault));
    TEST_ASSERT_TRUE(fault);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    const auto *lastPktType = hal.last({RADIOLIB_SX126X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(lastPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX126X_PACKET_TYPE_LORA, (*lastPktType)[1]);
}

inline void test_sx126x_carrier_sense_offgrid_freq_and_restore_failure_recovery()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    // 1. Off-grid LoRa freq (920.5625 MHz) tunes G/FSK to unit-channel center (920.600 MHz), then restores 920.5625 MHz.
    iface.setSavedFreqForTest(920.5625f);
    hal.transactions.clear();
    TEST_ASSERT_TRUE(iface.enterCarrierSense(920.600f, 200.0f));
    const auto *gfskFreq = hal.last({RADIOLIB_SX126X_CMD_SET_RF_FREQUENCY});
    TEST_ASSERT_NOT_NULL(gfskFreq);
    TEST_ASSERT_EQUAL_UINT32(5, gfskFreq->size());
    const uint32_t gotGfskRaw = (uint32_t((*gfskFreq)[1]) << 24) | (uint32_t((*gfskFreq)[2]) << 16) |
                                (uint32_t((*gfskFreq)[3]) << 8) | uint32_t((*gfskFreq)[4]);
    const uint32_t expectedGfskRaw = static_cast<uint32_t>((920.600 * (1ULL << 25)) / 32.0);
    TEST_ASSERT_UINT32_WITHIN(128, expectedGfskRaw, gotGfskRaw);

    hal.transactions.clear();
    TEST_ASSERT_TRUE(iface.exitCarrierSense(true));
    const auto *loraFreq = hal.last({RADIOLIB_SX126X_CMD_SET_RF_FREQUENCY});
    TEST_ASSERT_NOT_NULL(loraFreq);
    const uint32_t gotLoraRaw = (uint32_t((*loraFreq)[1]) << 24) | (uint32_t((*loraFreq)[2]) << 16) |
                                (uint32_t((*loraFreq)[3]) << 8) | uint32_t((*loraFreq)[4]);
    const uint32_t expectedLoraRaw = static_cast<uint32_t>((920.5625 * (1ULL << 25)) / 32.0);
    TEST_ASSERT_UINT32_WITHIN(128, expectedLoraRaw, gotLoraRaw);
    TEST_ASSERT_NOT_EQUAL(gotGfskRaw, gotLoraRaw);

    // 2. Injecting a LoRa restore command failure in endGfskCarrierSense() must trigger recoverChipStateLoss().
    struct RecoverCountingSx1262Interface : TestSx1262Interface {
        using TestSx1262Interface::TestSx1262Interface;
        uint32_t recoverCalls = 0;
        bool recoverChipStateLoss() override
        {
            recoverCalls++;
            return true;
        }
    };
    static RecordingLockingHal recoverHal(hal);
    static RecoverCountingSx1262Interface *recoverIface = new RecoverCountingSx1262Interface(&recoverHal);
    recoverIface->recoverCalls = 0;
    sx126xAnswerLora(hal);
    hal.reply({RADIOLIB_SX126X_CMD_GET_IRQ_STATUS}, 0x00, {0x04, 0x04});
    recoverIface->prepareForCarrierSense(hal);
    TEST_ASSERT_TRUE(recoverIface->enterCarrierSense(920.600f, 200.0f));
    hal.transactions.clear();
    hal.reply({RADIOLIB_SX126X_CMD_SET_MODULATION_PARAMS}, RADIOLIB_SX126X_STATUS_CMD_FAILED);
    TEST_ASSERT_TRUE(recoverIface->exitCarrierSense(true));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, recoverIface->recoverCalls,
                                     "SX126x LoRa restore failure must escalate to recoverChipStateLoss()");
}

inline void test_sx126x_carrier_sense_strict_rx_gain_triggers_recovery()
{
    struct StrictGainSx1262Interface : TestSx1262Interface {
        using TestSx1262Interface::TestSx1262Interface;
        uint32_t recoverCalls = 0;
        bool recoverChipStateLoss() override
        {
            recoverCalls++;
            return true;
        }
    };
    RecordingHal &hal = freshHal();
    static RecordingLockingHal strictHal(hal);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    initRegion();
    static StrictGainSx1262Interface *strictIface = new StrictGainSx1262Interface(&strictHal);
    strictIface->recoverCalls = 0;
    sx126xAnswerLora(hal);
    hal.reply({RADIOLIB_SX126X_CMD_GET_IRQ_STATUS}, 0x00, {0x04, 0x04});
    strictIface->prepareForCarrierSense(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    TEST_ASSERT_TRUE(strictIface->enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();
    hal.reply({RADIOLIB_SX126X_CMD_WRITE_REGISTER, static_cast<uint8_t>((RADIOLIB_SX126X_REG_RX_GAIN >> 8) & 0xFF),
               static_cast<uint8_t>(RADIOLIB_SX126X_REG_RX_GAIN & 0xFF)},
              RADIOLIB_SX126X_STATUS_CMD_FAILED);
    TEST_ASSERT_TRUE(strictIface->exitCarrierSense(true));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, strictIface->recoverCalls,
                                     "SX126x checked REG_RX_GAIN write failure must escalate to recoverChipStateLoss()");

    // Without a stubbed recovery override, persistent REG_RX_GAIN failure fails closed and marks rxOffline.
    RecordingHal &hal2 = freshHal();
    auto &realIface = sx126xInterface(hal2);
    config.lora.sx126x_rx_boosted_gain = true;
    TEST_ASSERT_TRUE(realIface.enterCarrierSense(922.8f, 200.0f));
    hal2.transactions.clear();
    hal2.reply({RADIOLIB_SX126X_CMD_WRITE_REGISTER, static_cast<uint8_t>((RADIOLIB_SX126X_REG_RX_GAIN >> 8) & 0xFF),
                static_cast<uint8_t>(RADIOLIB_SX126X_REG_RX_GAIN & 0xFF)},
               RADIOLIB_SX126X_STATUS_CMD_FAILED);
    TEST_ASSERT_FALSE(realIface.exitCarrierSense(true));
    TEST_ASSERT_TRUE(realIface.getRxOffline());
}

inline void test_sx126x_beginGfsk_halfway_failure_rolls_back_to_lora_rx()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    // Fail mid-setup at FSK SetPacketParams (preambleLen=8 -> {0x8C, 0x00, 0x08}) after SetPacketType(GFSK)
    // and SetModulationParamsFSK; LoRa restore uses preambleLength=16 ({0x8C, 0x00, 0x10}) so it proceeds.
    hal.reply({RADIOLIB_SX126X_CMD_SET_PACKET_PARAMS, 0x00, 0x08}, RADIOLIB_SX126X_STATUS_CMD_FAILED);

    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());

    const auto *firstPktType = hal.first({RADIOLIB_SX126X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(firstPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX126X_PACKET_TYPE_GFSK, (*firstPktType)[1]);

    // Rollback must invoke endGfskCarrierSense() + startReceive(): restore LoRa packet type, Rx boost, 0x08B5, and RX.
    const auto *lastPktType = hal.last({RADIOLIB_SX126X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(lastPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX126X_PACKET_TYPE_LORA, (*lastPktType)[1]);

    const auto *rxGainRestored = findWriteReg16(hal, RADIOLIB_SX126X_CMD_WRITE_REGISTER, RADIOLIB_SX126X_REG_RX_GAIN);
    TEST_ASSERT_NOT_NULL(rxGainRestored);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX126X_RX_GAIN_BOOSTED, (*rxGainRestored)[3]);

    const auto *reg8B5 = findWriteReg16(hal, RADIOLIB_SX126X_CMD_WRITE_REGISTER, 0x08B5);
    TEST_ASSERT_NOT_NULL(reg8B5);
    TEST_ASSERT_EQUAL_HEX8(0x01, (*reg8B5)[3] & 0x01);

    TEST_ASSERT_TRUE(hasTxPrefix(hal, {RADIOLIB_SX126X_CMD_SET_RX, 0xFF, 0xFF, 0xFF}));
}

inline void test_sx126x_standbyForCarrierSense_avoids_reentrant_notify()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    iface.onNotifyCount = 0;
    iface.schedulePendingNotify();

    TEST_ASSERT_EQUAL_INT16(RADIOLIB_ERR_NONE, iface.standbyForCarrierSense());
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, iface.onNotifyCount, "standbyForCarrierSense must not dispatch onNotify()");
    TEST_ASSERT_FALSE(iface.getIsReceiving());
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count({RADIOLIB_SX126X_CMD_SET_STANDBY}));
    iface.clearPendingNotify();
}

inline void test_sx126x_exitCarrierSense_rearmRx_false_vs_true()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    // 1. exitCarrierSense(false): restores LoRa mode, params, Rx boost, and 0x8B5 WITHOUT emitting SET_RX
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();
    iface.exitCarrierSense(false);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_FALSE(iface.getIsReceiving());

    const auto *loraPktType = hal.first({RADIOLIB_SX126X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(loraPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX126X_PACKET_TYPE_LORA, (*loraPktType)[1]);

    const auto *rxGainOn = findWriteReg16(hal, RADIOLIB_SX126X_CMD_WRITE_REGISTER, RADIOLIB_SX126X_REG_RX_GAIN);
    TEST_ASSERT_NOT_NULL(rxGainOn);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX126X_RX_GAIN_BOOSTED, (*rxGainOn)[3]);

    const auto *reg8B5 = findWriteReg16(hal, RADIOLIB_SX126X_CMD_WRITE_REGISTER, 0x08B5);
    TEST_ASSERT_NOT_NULL(reg8B5);
    TEST_ASSERT_EQUAL_HEX8(0x01, (*reg8B5)[3] & 0x01);

    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, hal.count({RADIOLIB_SX126X_CMD_SET_RX}),
                                     "exitCarrierSense(false) must not emit throwaway SET_RX");

    // 2. exitCarrierSense(true): emits SET_RX and sets isReceiving == true
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();
    iface.exitCarrierSense(true);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    TEST_ASSERT_TRUE(hasTxPrefix(hal, {RADIOLIB_SX126X_CMD_SET_RX, 0xFF, 0xFF, 0xFF}));
}

inline void test_sx126x_exitCarrierSense_no_setRx_before_startSend_spi()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    ensureAirTime();
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    config.lora.tx_enabled = true;
    config.lora.sx126x_rx_boosted_gain = true;
    initRegion();

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();

    iface.exitCarrierSense(false);
    meshtastic_MeshPacket *pkt = allocTestTxPacket(0x5201);
    TEST_ASSERT_TRUE(iface.startSend(pkt));
    TEST_ASSERT_EQUAL_PTR(pkt, iface.getSendingPacket());

    // Locate SET_PACKET_TYPE(LORA) and SET_TX; assert zero SET_RX between them
    size_t pktTypeLoraIdx = hal.transactions.size();
    size_t setTxIdx = hal.transactions.size();
    for (size_t i = 0; i < hal.transactions.size(); ++i) {
        const auto &t = hal.transactions[i];
        if (pktTypeLoraIdx == hal.transactions.size() && t.size() >= 2 && t[0] == RADIOLIB_SX126X_CMD_SET_PACKET_TYPE &&
            t[1] == RADIOLIB_SX126X_PACKET_TYPE_LORA) {
            pktTypeLoraIdx = i;
        }
        if (pktTypeLoraIdx < hal.transactions.size() && !t.empty() && t[0] == RADIOLIB_SX126X_CMD_SET_TX) {
            setTxIdx = i;
            break;
        }
    }

    TEST_ASSERT_LESS_THAN_UINT32(hal.transactions.size(), pktTypeLoraIdx);
    TEST_ASSERT_LESS_THAN_UINT32(hal.transactions.size(), setTxIdx);
    TEST_ASSERT_LESS_THAN_UINT32(setTxIdx, pktTypeLoraIdx);

    for (size_t i = pktTypeLoraIdx; i <= setTxIdx; ++i) {
        TEST_ASSERT_TRUE_MESSAGE(hal.transactions[i].empty() || hal.transactions[i][0] != RADIOLIB_SX126X_CMD_SET_RX,
                                 "SET_RX must not appear between SET_PACKET_TYPE(LORA) and SET_TX");
    }

    iface.cleanupSentPacket();
}

// ---------------------------------------------------------------------------
// 2. LR11x0 (LR1121Interface)
// ---------------------------------------------------------------------------

class TestLr1121Interface : public LR1121Interface
{
  public:
    explicit TestLr1121Interface(RecordingLockingHal *hal) : LR1121Interface(hal, 1, 7, RADIOLIB_NC, 2) {}

    using LR11x0Interface<LR1121>::getCurrentRSSI;
    using LR11x0Interface<LR1121>::standbyForCarrierSense;
    using RadioLibInterface::enterCarrierSense;
    using RadioLibInterface::exitCarrierSense;

    void prepareForCarrierSense(RecordingHal &hal)
    {
        savedFreq = 922.8f;
        bw = 125.0f;
        sf = 9;
        cr = 5;
        power = 10;
        preambleLength = 16;
        isReceiving = true;
        inCarrierSense = false;
        sendingPacket = nullptr;
        preambleHoldStart = 0;
        preambleHoldHeaderSeen = false;
        (void)lora.setFrequency(922.8f);
        hal.transactions.clear();
    }

    bool getIsReceiving() const { return isReceiving; }
    bool getInCarrierSense() const { return inCarrierSense; }
};

inline TestLr1121Interface &lr11x0Interface(RecordingHal &hal)
{
    static RecordingLockingHal lockingHal(hal);
    static TestLr1121Interface *iface = [] {
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
        initRegion();
        return new TestLr1121Interface(&lockingHal);
    }();
    hal.reply(op16(RADIOLIB_LR11X0_CMD_GET_PACKET_TYPE), 0x04, {0x04, RADIOLIB_LR11X0_PACKET_TYPE_LORA}, 1);
    hal.reply({0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x00, {0x04, 0x04});
    iface->prepareForCarrierSense(hal);
    return *iface;
}

inline void test_lr11x0_carrier_sense_enter_exit_and_rssi_skip_receive()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr11x0Interface(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());

    // PacketType -> GFSK (0x01)
    const auto *pktType = hal.first(op16(RADIOLIB_LR11X0_CMD_SET_PACKET_TYPE));
    TEST_ASSERT_NOT_NULL(pktType);
    TEST_ASSERT_EQUAL_UINT32(3, pktType->size());
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR11X0_PACKET_TYPE_GFSK, (*pktType)[2]);

    // ModulationParamsGFSK: 200 kHz -> 234.3 kHz (0x0A) at byte [7]
    const auto *modParams = hal.first(op16(RADIOLIB_LR11X0_CMD_SET_MODULATION_PARAMS));
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_UINT32(12, modParams->size());
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_LR11X0_GFSK_RX_BW_234_3, (*modParams)[7]);

    // DIO IRQs masked & cleared
    TEST_ASSERT_TRUE(hasTxPrefix(hal, op16(RADIOLIB_LR11X0_CMD_SET_DIO_IRQ_PARAMS)));
    TEST_ASSERT_TRUE(hasTxPrefix(hal, op16(RADIOLIB_LR11X0_CMD_CLEAR_IRQ)));

    // Rx boost disabled: SET_RX_BOOSTED {0x01, 0x27, 0x00}
    const auto *boostOff = hal.last(op16(RADIOLIB_LR11X0_CMD_SET_RX_BOOSTED));
    TEST_ASSERT_NOT_NULL(boostOff);
    TEST_ASSERT_EQUAL_UINT8(0x00, (*boostOff)[2]);

    // Continuous RX
    const auto *setRx = hal.last(op16(RADIOLIB_LR11X0_CMD_SET_RX));
    TEST_ASSERT_NOT_NULL(setRx);
    TEST_ASSERT_EQUAL_UINT8(0xFF, (*setRx)[2]);

    // getCurrentRSSI() preserves skipReceive=true: sends GET_RSSI_INST without SET_RX or SET_STANDBY
    hal.transactions.clear();
    (void)iface.getCurrentRSSI();
    TEST_ASSERT_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR11X0_CMD_GET_RSSI_INST)));
    TEST_ASSERT_EQUAL_UINT32(0, hal.count(op16(RADIOLIB_LR11X0_CMD_SET_RX)));
    TEST_ASSERT_EQUAL_UINT32(0, hal.count(op16(RADIOLIB_LR11X0_CMD_SET_STANDBY)));

    // Exit restores LoRa, Rx boost = 1, and re-arms RX
    hal.transactions.clear();
    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());

    const auto *loraPktType = hal.first(op16(RADIOLIB_LR11X0_CMD_SET_PACKET_TYPE));
    TEST_ASSERT_NOT_NULL(loraPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR11X0_PACKET_TYPE_LORA, (*loraPktType)[2]);

    const auto *boostOn = hal.last(op16(RADIOLIB_LR11X0_CMD_SET_RX_BOOSTED));
    TEST_ASSERT_NOT_NULL(boostOn);
    TEST_ASSERT_EQUAL_UINT8(0x01, (*boostOn)[2]);

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR11X0_CMD_SET_RX)));
}

inline void test_lr11x0_carrier_sense_400khz_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr11x0Interface(hal);
    config.lora.sx126x_rx_boosted_gain = false;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 400.0f));
    const auto *modParams = hal.first(op16(RADIOLIB_LR11X0_CMD_SET_MODULATION_PARAMS));
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_LR11X0_GFSK_RX_BW_467_0, (*modParams)[7]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_lr11x0_carrier_sense_clamped_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr11x0Interface(hal);
    config.lora.sx126x_rx_boosted_gain = false;

    // Clamped G/FSK RX BW (600 kHz > 467 kHz max) must fail closed and restore LoRa RX.
    bool fault = false;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 600.0f, &fault));
    TEST_ASSERT_TRUE(fault);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    const auto *lastPktType = hal.last(op16(RADIOLIB_LR11X0_CMD_SET_PACKET_TYPE));
    TEST_ASSERT_NOT_NULL(lastPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR11X0_PACKET_TYPE_LORA, (*lastPktType)[2]);
}

inline void test_lr11x0_carrier_sense_strict_rx_gain_triggers_recovery()
{
    struct StrictGainLr1121Interface : TestLr1121Interface {
        using TestLr1121Interface::TestLr1121Interface;
        uint32_t recoverCalls = 0;
        bool recoverChipStateLoss() override
        {
            recoverCalls++;
            return true;
        }
    };
    RecordingHal &hal = freshHal();
    static RecordingLockingHal strictHal(hal);
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    initRegion();
    static StrictGainLr1121Interface *strictIface = new StrictGainLr1121Interface(&strictHal);
    strictIface->recoverCalls = 0;
    hal.reply(op16(RADIOLIB_LR11X0_CMD_GET_PACKET_TYPE), 0x04, {0x04, RADIOLIB_LR11X0_PACKET_TYPE_LORA}, 1);
    hal.reply({0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x00, {0x04, 0x04});
    strictIface->prepareForCarrierSense(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    TEST_ASSERT_TRUE(strictIface->enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();
    hal.reply({static_cast<uint8_t>(RADIOLIB_LR11X0_CMD_SET_RX_BOOSTED >> 8),
               static_cast<uint8_t>(RADIOLIB_LR11X0_CMD_SET_RX_BOOSTED & 0xFF), 0x01},
              0x02);
    TEST_ASSERT_TRUE(strictIface->exitCarrierSense(true));
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, strictIface->recoverCalls,
                                     "LR11x0 strictRxGain restore failure must escalate to recoverChipStateLoss()");
}

// ---------------------------------------------------------------------------
// 3. LR20x0 (LR2021Interface, reusing lr20x0Interface singleton)
// ---------------------------------------------------------------------------

inline void test_lr20x0_carrier_sense_enter_exit_and_rssi_skip_receive()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr20x0Interface(hal);
    hal.reply({0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x00, {0x04, 0x04});
    iface.setModemForCarrierSense(922.8f, 125.0f, 9, 5);
    config.lora.sx126x_rx_boosted_gain = true;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());

    // PacketType -> GFSK (0x02)
    const auto *pktType = hal.first(op16(RADIOLIB_LR2021_CMD_SET_PACKET_TYPE));
    TEST_ASSERT_NOT_NULL(pktType);
    TEST_ASSERT_EQUAL_UINT32(3, pktType->size());
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR2021_PACKET_TYPE_GFSK, (*pktType)[2]);

    // GfskModulationParams: 200 kHz -> 238.1 kHz (reg 82) at byte [7]
    const auto *modParams = hal.first(op16(RADIOLIB_LR2021_CMD_SET_GFSK_MODULATION_PARAMS));
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_UINT32(11, modParams->size());
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR2021_GFSK_OOK_RX_BW_238_1, (*modParams)[7]);

    TEST_ASSERT_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_SET_GFSK_PACKET_PARAMS)));
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_CLEAR_IRQ)));

    // Rx boost disabled: SET_RX_PATH boost byte == 0
    const auto *rxPathOff = hal.last(op16(RADIOLIB_LR2021_CMD_SET_RX_PATH));
    TEST_ASSERT_NOT_NULL(rxPathOff);
    TEST_ASSERT_EQUAL_UINT32(4, rxPathOff->size());
    TEST_ASSERT_EQUAL_UINT8(0, (*rxPathOff)[3]);

    // Continuous RX
    const auto *setRx = hal.last(op16(RADIOLIB_LR2021_CMD_SET_RX));
    TEST_ASSERT_NOT_NULL(setRx);
    TEST_ASSERT_EQUAL_UINT8(0xFF, (*setRx)[2]);

    // getCurrentRSSI() preserves skipReceive=true: sends GET_RSSI_INST without SET_RX or SET_STANDBY
    hal.transactions.clear();
    (void)iface.getCurrentRSSI();
    TEST_ASSERT_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_GET_RSSI_INST)));
    TEST_ASSERT_EQUAL_UINT32(0, hal.count(op16(RADIOLIB_LR2021_CMD_SET_RX)));
    TEST_ASSERT_EQUAL_UINT32(0, hal.count(op16(RADIOLIB_LR2021_CMD_SET_STANDBY)));

    // Exit restores LoRa, Rx boost level 7, and re-arms RX
    hal.transactions.clear();
    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());

    const auto *loraPktType = hal.first(op16(RADIOLIB_LR2021_CMD_SET_PACKET_TYPE));
    TEST_ASSERT_NOT_NULL(loraPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR2021_PACKET_TYPE_LORA, (*loraPktType)[2]);

    const auto *rxPathOn = hal.last(op16(RADIOLIB_LR2021_CMD_SET_RX_PATH));
    TEST_ASSERT_NOT_NULL(rxPathOn);
    TEST_ASSERT_EQUAL_UINT8(7, (*rxPathOn)[3]);

    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, hal.count(op16(RADIOLIB_LR2021_CMD_CLEAR_RX_FIFO)),
                                     "endGfskCarrierSense must clear G/FSK RX FIFO");
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_SET_RX)));
}

inline void test_lr20x0_exitCarrierSense_clears_rx_fifo_and_respects_rearmRx()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr20x0Interface(hal);
    hal.reply({0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x00, {0x04, 0x04});
    iface.setModemForCarrierSense(922.8f, 125.0f, 9, 5);
    config.lora.sx126x_rx_boosted_gain = false;

    // 1. exitCarrierSense(false): clears RX FIFO and restores LoRa without SET_RX
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();
    iface.exitCarrierSense(false);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_FALSE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_CLEAR_RX_FIFO)));
    const auto *loraPktType = hal.first(op16(RADIOLIB_LR2021_CMD_SET_PACKET_TYPE));
    TEST_ASSERT_NOT_NULL(loraPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR2021_PACKET_TYPE_LORA, (*loraPktType)[2]);
    TEST_ASSERT_EQUAL_UINT32(0, hal.count(op16(RADIOLIB_LR2021_CMD_SET_RX)));

    // 2. exitCarrierSense(true): clears RX FIFO, restores LoRa, and re-arms SET_RX
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();
    iface.exitCarrierSense(true);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_CLEAR_RX_FIFO)));
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_SET_RX)));
}

inline void test_lr20x0_carrier_sense_400khz_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr20x0Interface(hal);
    hal.reply({0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x00, {0x04, 0x04});
    iface.setModemForCarrierSense(922.8f, 250.0f, 11, 5);
    config.lora.sx126x_rx_boosted_gain = false;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 400.0f));
    const auto *modParams = hal.first(op16(RADIOLIB_LR2021_CMD_SET_GFSK_MODULATION_PARAMS));
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR2021_GFSK_OOK_RX_BW_476_2, (*modParams)[7]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_lr20x0_carrier_sense_clamped_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr20x0Interface(hal);
    hal.reply({0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x00, {0x04, 0x04});
    iface.setModemForCarrierSense(922.8f, 250.0f, 11, 5);
    config.lora.sx126x_rx_boosted_gain = false;

    bool fault = false;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 4000.0f, &fault));
    TEST_ASSERT_TRUE(fault);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    const auto *lastPktType = hal.last(op16(RADIOLIB_LR2021_CMD_SET_PACKET_TYPE));
    TEST_ASSERT_NOT_NULL(lastPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR2021_PACKET_TYPE_LORA, (*lastPktType)[2]);
}

// ---------------------------------------------------------------------------
// 4. SX127x / RF95 (RF95Interface)
// ---------------------------------------------------------------------------

class TestRf95Interface : public RF95Interface
{
  public:
    explicit TestRf95Interface(RecordingLockingHal *hal) : RF95Interface(hal, 1, 7, RADIOLIB_NC, RADIOLIB_NC) {}

    using RadioLibInterface::enterCarrierSense;
    using RadioLibInterface::exitCarrierSense;
    using RF95Interface::getCurrentRSSI;
    using RF95Interface::standbyForCarrierSense;

    bool getIsReceiving() const { return isReceiving; }
    bool getInCarrierSense() const { return inCarrierSense; }
    void setInCarrierSenseForTest(bool val) { inCarrierSense = val; }
};

inline TestRf95Interface &rf95Interface(RecordingHal &hal)
{
    static RecordingLockingHal lockingHal(hal);
    static MockMeshService *mockService = [] {
        auto *s = new MockMeshService();
        service = s;
        return s;
    }();
    (void)mockService;
    static TestRf95Interface *iface = nullptr;
    hal.registerEcho = true;
    hal.registers[RADIOLIB_SX127X_REG_VERSION] = RADIOLIB_SX1278_CHIP_VERSION;
    hal.registers[RADIOLIB_SX127X_REG_OP_MODE] = RADIOLIB_SX127X_LORA | RADIOLIB_SX127X_STANDBY;
    if (!iface) {
        channels.initDefaults();
        config.lora = meshtastic_Config_LoRaConfig_init_zero;
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
        config.lora.use_preset = true;
        config.lora.modem_preset = meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST;
        initRegion();
        iface = new TestRf95Interface(&lockingHal);
        TEST_ASSERT_TRUE(iface->init());
    }
    hal.registers[RADIOLIB_SX127X_REG_OP_MODE] = RADIOLIB_SX127X_LORA | RADIOLIB_SX127X_RXCONTINUOUS;
    hal.registers[RADIOLIB_SX127X_REG_IRQ_FLAGS] = 0;
    hal.transactions.clear();
    return *iface;
}

inline void test_rf95_carrier_sense_enter_exit_lna_and_skip_receive()
{
    RecordingHal &hal = freshHal();
    auto &iface = rf95Interface(hal);
    // Simulate LNA boost HF active (0x23: G1 + LNA_BOOST_HF 0x03) and LowFrequencyModeOn (bit 3 = 1) before carrier sense.
    hal.registers[RADIOLIB_SX127X_REG_LNA] = 0x23;
    hal.registers[RADIOLIB_SX127X_REG_OP_MODE] |= 0x08;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());

    // REG_OP_MODE switched to FSK_OOK (bit 7 = 0), preserved bit 3 (0x08), and RX (bits 2:0 = 0x05), followed by >=1ms settle
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_FSK_OOK, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x80);
    TEST_ASSERT_EQUAL_UINT8(0x08, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x08);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_RX, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x07);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32_MESSAGE(1, hal.delayMsAfterLastSpi,
                                                "FSK RX must delay >= 1ms after final REG_OP_MODE=RX write");

    // REG_RX_BW and REG_AFC_BW: 200 kHz DSB -> 100.0 kHz SSB (0x0A); clean REG_RX_CONFIG (continuous AGC, no AFC/trigger)
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_RX_BW_100, hal.registers[RADIOLIB_SX127X_REG_RX_BW] & 0x1F);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_RX_BW_100, hal.registers[RADIOLIB_SX127X_REG_AFC_BW] & 0x1F);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_AGC_AUTO_ON, hal.registers[RADIOLIB_SX127X_REG_RX_CONFIG]);

    // LNA boost disabled & preamble detector off
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_LNA_BOOST_OFF, hal.registers[RADIOLIB_SX127X_REG_LNA] & 0x03);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_PREAMBLE_DETECTOR_OFF, hal.registers[RADIOLIB_SX127X_REG_PREAMBLE_DETECT] & 0x80);

    // getCurrentRSSI() while inCarrierSense == true uses skipReceive=true: reads FSK RSSI without cycling OP_MODE
    hal.registers[RADIOLIB_SX127X_REG_RSSI_VALUE_FSK] = 176; // -88.0 dBm
    hal.transactions.clear();
    TEST_ASSERT_EQUAL_INT16(-88, iface.getCurrentRSSI());
    TEST_ASSERT_EQUAL_UINT32(0, hal.count({static_cast<uint8_t>(0x80 | RADIOLIB_SX127X_REG_OP_MODE)}));

    // When inCarrierSense == false in FSK mode, skipReceive=false calls standby() via REG_OP_MODE, knocking RX down.
    iface.setInCarrierSenseForTest(false);
    hal.transactions.clear();
    (void)iface.getCurrentRSSI();
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count({static_cast<uint8_t>(0x80 | RADIOLIB_SX127X_REG_OP_MODE)}));
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_STANDBY, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x07);
    iface.setInCarrierSenseForTest(true);

    // Exit restores LoRa mode, savedRegLna (0x23), and continuous LoRa RX
    hal.transactions.clear();
    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_LORA, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x80);
    TEST_ASSERT_EQUAL_UINT8(0x08, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x08);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_RXCONTINUOUS, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x07);
    TEST_ASSERT_EQUAL_HEX8(0x23, hal.registers[RADIOLIB_SX127X_REG_LNA]);
}

inline void test_rf95_carrier_sense_400khz_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = rf95Interface(hal);

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 400.0f));
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_RX_BW_200, hal.registers[RADIOLIB_SX127X_REG_RX_BW] & 0x1F);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_rf95_carrier_sense_clamped_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = rf95Interface(hal);

    bool fault = false;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 600.0f, &fault));
    TEST_ASSERT_TRUE(fault);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_LORA, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x80);
}

inline void test_rf95_carrier_sense_unconfirmed_fsk_rx_aborts_to_lora()
{
    RecordingHal &hal = freshHal();
    auto &iface = rf95Interface(hal);
    hal.acceptRegWrite = [](uint8_t reg, uint8_t val) {
        return !(reg == RADIOLIB_SX127X_REG_OP_MODE && (val & 0x87) == (RADIOLIB_SX127X_FSK_OOK | RADIOLIB_SX127X_RX));
    };

    bool fault = false;
    TEST_ASSERT_FALSE_MESSAGE(iface.enterCarrierSense(922.8f, 200.0f, &fault),
                              "RF95 must fail carrier-sense entry when REG_OP_MODE does not confirm FSK RX");
    TEST_ASSERT_TRUE(fault);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_LORA, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x80);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_RXCONTINUOUS, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x07);
}

// ---------------------------------------------------------------------------
// 5. SX128x (SX1280Interface)
// ---------------------------------------------------------------------------

class TestSx1280Interface : public SX1280Interface
{
  public:
    explicit TestSx1280Interface(RecordingLockingHal *hal) : SX1280Interface(hal, 1, 7, RADIOLIB_NC, 2) { sx128xFraming(module); }

    using RadioLibInterface::enterCarrierSense;
    using RadioLibInterface::exitCarrierSense;
    using SX128xInterface<SX1280>::standbyForCarrierSense;

    void prepareForCarrierSense(RecordingHal &hal)
    {
        sx128xFraming(module);
        savedFreq = 2440.0f;
        bw = 812.5f;
        sf = 9;
        cr = 5;
        power = 10;
        preambleLength = 12;
        isReceiving = true;
        inCarrierSense = false;
        sendingPacket = nullptr;
        preambleHoldStart = 0;
        preambleHoldHeaderSeen = false;
        hal.transactions.clear();
    }

    bool getIsReceiving() const { return isReceiving; }
    bool getInCarrierSense() const { return inCarrierSense; }
};

inline TestSx1280Interface &sx128xInterface(RecordingHal &hal)
{
    static RecordingLockingHal lockingHal(hal);
    static TestSx1280Interface *iface = [] {
        config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_LORA_24;
        initRegion();
        return new TestSx1280Interface(&lockingHal);
    }();
    hal.reply({RADIOLIB_SX128X_CMD_GET_PACKET_TYPE}, RADIOLIB_SX128X_PACKET_TYPE_LORA);
    hal.reply({RADIOLIB_SX128X_CMD_GET_IRQ_STATUS}, 0x00, {0x04, 0x04});
    hal.reply({RADIOLIB_SX128X_CMD_READ_REGISTER, RADIOLIB_SX128X_REG_GAIN_MODE >> 8, RADIOLIB_SX128X_REG_GAIN_MODE & 0xFF}, 0x04,
              {0x04, 0x04, 0x04, 0x04, 0xD5});
    iface->prepareForCarrierSense(hal);
    return *iface;
}

inline void test_sx128x_carrier_sense_enter_and_exit_spi()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx128xInterface(hal);

    TEST_ASSERT_TRUE(iface.enterCarrierSense(2440.0f, 200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());

    // High-sensitivity gain mode disabled (0xD5 & ~0xC0 == 0x15)
    const auto *gainOff = findWriteReg16(hal, RADIOLIB_SX128X_CMD_WRITE_REGISTER, RADIOLIB_SX128X_REG_GAIN_MODE);
    TEST_ASSERT_NOT_NULL(gainOff);
    TEST_ASSERT_EQUAL_UINT32(4, gainOff->size());
    TEST_ASSERT_EQUAL_HEX8(0x15, (*gainOff)[3]);

    // DIO IRQs masked & cleared
    TEST_ASSERT_TRUE(hasTxPrefix(hal, {RADIOLIB_SX128X_CMD_SET_DIO_IRQ_PARAMS, 0, 0, 0, 0, 0, 0, 0, 0}));
    TEST_ASSERT_TRUE(hasTxPrefix(hal, {RADIOLIB_SX128X_CMD_CLEAR_IRQ_STATUS}));

    // PacketType -> GFSK (0x00)
    const auto *pktType = hal.first({RADIOLIB_SX128X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(pktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX128X_PACKET_TYPE_GFSK, (*pktType)[1]);

    // ModulationParams: 200 kHz -> 300.0 kHz (0xEF)
    const auto *modParams = hal.first({RADIOLIB_SX128X_CMD_SET_MODULATION_PARAMS});
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_UINT32(4, modParams->size());
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX128X_BLE_GFSK_BR_0_125_BW_0_3, (*modParams)[1]);

    // GFSK RX started
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count({RADIOLIB_SX128X_CMD_SET_RX}));

    // Exit restores LoRa, exact savedGainMode (0xD5), CAD detPeak, and re-arms RX
    hal.transactions.clear();
    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());

    const auto *loraPktType = hal.first({RADIOLIB_SX128X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(loraPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX128X_PACKET_TYPE_LORA, (*loraPktType)[1]);

    const auto *gainRestore = findWriteReg16(hal, RADIOLIB_SX128X_CMD_WRITE_REGISTER, RADIOLIB_SX128X_REG_GAIN_MODE);
    TEST_ASSERT_NOT_NULL(gainRestore);
    TEST_ASSERT_EQUAL_HEX8(0xD5, (*gainRestore)[3]);

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count({RADIOLIB_SX128X_CMD_SET_RX}));
}

inline void test_sx128x_carrier_sense_400khz_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx128xInterface(hal);

    TEST_ASSERT_TRUE(iface.enterCarrierSense(2440.0f, 400.0f));
    const auto *modParams = hal.first({RADIOLIB_SX128X_CMD_SET_MODULATION_PARAMS});
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX128X_BLE_GFSK_BR_0_250_BW_0_6, (*modParams)[1]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_sx128x_carrier_sense_clamped_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx128xInterface(hal);

    bool fault = false;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(2440.0f, 4000.0f, &fault));
    TEST_ASSERT_TRUE(fault);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    const auto *lastPktType = hal.last({RADIOLIB_SX128X_CMD_SET_PACKET_TYPE});
    TEST_ASSERT_NOT_NULL(lastPktType);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX128X_PACKET_TYPE_LORA, (*lastPktType)[1]);
}

// ---------------------------------------------------------------------------
// 6. RadioLibInterface::enterCarrierSense() / preambleHoldPeekable() / Error Recovery
// ---------------------------------------------------------------------------

class FakeCarrierSensePhy : public PhysicalLayer
{
  public:
    uint32_t irqFlags = 0;

    FakeCarrierSensePhy()
    {
        for (uint8_t i = 0; i < sizeof(irqMap) / sizeof(irqMap[0]); i++)
            irqMap[i] = 1UL << i;
    }

    uint32_t getIrqFlags() override { return irqFlags; }
    int16_t clearIrqFlags(uint32_t irq) override
    {
        irqFlags &= ~irq;
        return RADIOLIB_ERR_NONE;
    }
    RadioLibTime_t calculateTimeOnAir(ModemType_t, DataRate_t, PacketConfig_t, size_t) override { return 159000; }
    Module *getMod() override { return nullptr; }
};

class FakeCarrierSenseInterface : public RadioLibInterface
{
  public:
    explicit FakeCarrierSenseInterface(FakeCarrierSensePhy *phy)
        : RadioLibInterface(nullptr, RADIOLIB_NC, RADIOLIB_NC, RADIOLIB_NC, RADIOLIB_NC, phy)
    {
        sf = 7;
        bw = 500.0f;
        cr = 5;
        preambleLength = 16;
    }

    using RadioLibInterface::detachSentPacket;
    using RadioLibInterface::finishSentPacket;
    using RadioLibInterface::onNotify;
    using RadioLibInterface::startSend;

    bool activeRx = false;
    bool irqPending = false;
    int16_t standbyReturn = RADIOLIB_ERR_NONE;
    bool beginGfskReturn = true;
    bool endGfskReturn = true;
    bool recoverReturn = false;
    bool channelActiveReturn = false;
    int16_t launchTransmitReturn = RADIOLIB_ERR_NONE;

    uint32_t standbyCalls = 0;
    uint32_t beginGfskCalls = 0;
    uint32_t endGfskCalls = 0;
    uint32_t recoverCalls = 0;
    uint32_t startReceiveCalls = 0;
    uint32_t isChannelActiveCalls = 0;
    uint32_t startSendCalls = 0;
    uint32_t launchTransmitCalls = 0;
    uint32_t exitCarrierSenseCalls = 0;
    bool lastExitRearmRx = true;
    std::vector<std::string> *eventLog = nullptr;

    void resetState()
    {
        activeRx = false;
        irqPending = false;
        standbyReturn = RADIOLIB_ERR_NONE;
        beginGfskReturn = true;
        endGfskReturn = true;
        recoverReturn = false;
        channelActiveReturn = false;
        launchTransmitReturn = RADIOLIB_ERR_NONE;
        standbyCalls = 0;
        beginGfskCalls = 0;
        endGfskCalls = 0;
        recoverCalls = 0;
        startReceiveCalls = 0;
        lastChipRecoveryMs = 0;
        chipRecoveryFailures = 0;
        isChannelActiveCalls = 0;
        startSendCalls = 0;
        launchTransmitCalls = 0;
        exitCarrierSenseCalls = 0;
        lastExitRearmRx = true;
        eventLog = nullptr;
        disabled = false;
        rxOffline = false;
        isReceiving = true;
        inCarrierSense = false;
        carrierSenseSeqHeld = false;
#if HAS_LORA_FEM
        femLnaBypassedForCs = false;
#endif
        sendingPacket = nullptr;
        preambleHoldStart = 0;
        preambleHoldHeaderSeen = false;
    }

    void setSendingPacket(meshtastic_MeshPacket *p) { sendingPacket = p; }
    meshtastic_MeshPacket *getSendingPacket() const { return sendingPacket; }
    void cleanupSentPacket()
    {
        if (sendingPacket) {
            ensureAirTime();
            finishSentPacket(detachSentPacket(false));
        }
    }
    void setPreambleHold(uint32_t startMs, bool headerSeen)
    {
        preambleHoldStart = startMs;
        preambleHoldHeaderSeen = headerSeen;
    }
    bool getInCarrierSense() const { return inCarrierSense; }
    bool getIsReceiving() const { return isReceiving; }
    bool getRxOffline() const { return rxOffline; }
#if HAS_LORA_FEM
    bool getFemLnaBypassedForCs() const { return femLnaBypassedForCs; }
    void setFemLnaBypassedForCsForTest(bool val) { femLnaBypassedForCs = val; }
#endif
    bool isPeekable() { return preambleHoldPeekable(); }
    int32_t stepOnce() { return runOnce(); }
    bool isNotifyScheduled() const { return enabled; }
    unsigned long getScheduledIntervalMs() const { return interval; }

    bool isIRQPending() override { return irqPending; }
    bool isActivelyReceiving() override { return activeRx; }
    bool isChannelActive() override
    {
        isChannelActiveCalls++;
        if (eventLog)
            eventLog->push_back("isChannelActive");
        return channelActiveReturn;
    }
    int16_t getCurrentRSSI() override { return -100; }
    uint32_t getPacketTime(uint32_t, bool) override { return 159; }
    void addReceiveMetadata(meshtastic_MeshPacket *) override {}
    void setRadioIsr(void (*)()) override {}
    void clearRadioIsr() override {}

    bool enterCarrierSense(float centerFreqMHz, float targetDscBwKHz, bool *outFault = nullptr) override
    {
        if (eventLog)
            eventLog->push_back("enterCarrierSense");
        return RadioLibInterface::enterCarrierSense(centerFreqMHz, targetDscBwKHz, outFault);
    }

    bool exitCarrierSense(bool rearmRx = true) override
    {
        exitCarrierSenseCalls++;
        lastExitRearmRx = rearmRx;
        if (eventLog)
            eventLog->push_back(rearmRx ? "exitCarrierSense(true)" : "exitCarrierSense(false)");
        return RadioLibInterface::exitCarrierSense(rearmRx);
    }

    void startReceive() override
    {
        startReceiveCalls++;
        if (eventLog)
            eventLog->push_back("startReceive");
        RadioLibInterface::startReceive();
    }

  protected:
    bool startSend(meshtastic_MeshPacket *txp) override
    {
        startSendCalls++;
        if (eventLog)
            eventLog->push_back("startSend");
        return RadioLibInterface::startSend(txp);
    }
    int16_t launchTransmit(size_t) override
    {
        launchTransmitCalls++;
        if (eventLog)
            eventLog->push_back("launchTransmit");
        return launchTransmitReturn;
    }
    int16_t standbyForCarrierSense() override
    {
        standbyCalls++;
        if (standbyReturn == RADIOLIB_ERR_NONE)
            isReceiving = false;
        return standbyReturn;
    }
    bool beginGfskCarrierSense(float, float) override
    {
        beginGfskCalls++;
        return beginGfskReturn;
    }
    bool endGfskCarrierSense() override
    {
        endGfskCalls++;
        return endGfskReturn;
    }
    bool recoverChipStateLoss() override
    {
        recoverCalls++;
        return recoverReturn;
    }
};

inline FakeCarrierSensePhy &fakeCsPhy()
{
    static FakeCarrierSensePhy phy;
    phy.irqFlags = 0;
    return phy;
}

inline FakeCarrierSenseInterface &fakeCsInterface()
{
    static FakeCarrierSenseInterface *iface = new FakeCarrierSenseInterface(&fakeCsPhy());
    iface->resetState();
    return *iface;
}

inline void test_radiolib_enterCarrierSense_standby_failure_recovers_rx()
{
    auto &iface = fakeCsInterface();
    iface.standbyReturn = RADIOLIB_ERR_SPI_CMD_TIMEOUT;
    bool fault = false;

    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f, &fault));
    TEST_ASSERT_TRUE_MESSAGE(fault, "standbyForCarrierSense error must report hardware fault");
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.beginGfskCalls);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, iface.startReceiveCalls, "failed standbyForCarrierSense must re-arm RX");
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_radiolib_enterCarrierSense_beginGfsk_failure_rolls_back_and_recovers_rx()
{
    auto &iface = fakeCsInterface();
    iface.beginGfskReturn = false;
    bool fault = false;

    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f, &fault));
    TEST_ASSERT_TRUE_MESSAGE(fault, "beginGfskCarrierSense error must report hardware fault");
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.beginGfskCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.endGfskCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_radiolib_enterCarrierSense_non_peekable_active_rx_bails_out()
{
    auto &iface = fakeCsInterface();
    auto &phy = fakeCsPhy();

    // 1. isActivelyReceiving() == true -> bail out without leaving LoRa RX, not a hardware fault
    bool fault = true;
    iface.activeRx = true;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f, &fault));
    TEST_ASSERT_FALSE_MESSAGE(fault, "active RX contention must not report hardware fault");
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.beginGfskCalls);

    // 2. isIRQPending() == true -> bail out
    iface.resetState();
    iface.irqPending = true;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);

    // 3. RX_DONE latched on phy -> bail out
    iface.resetState();
    phy.irqFlags = 1UL << RADIOLIB_IRQ_RX_DONE;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);
}

inline void test_radiolib_enterCarrierSense_preambleHoldPeekable_bypass()
{
    auto &iface = fakeCsInterface();
    auto &phy = fakeCsPhy();

    // SF7 BW500 preamble 16: grace = 8 ms, hold = 159 ms.
    // Set hold start = 1000, now = 1010 -> preambleHoldPeekable() == true.
    Time::setTestMillis(1010);
    iface.setPreambleHold(1000, false);
    TEST_ASSERT_TRUE(iface.isPeekable());

    // Even with activeRx=true and irqPending=true (latched preamble), peek bypasses and enters carrier sense.
    iface.activeRx = true;
    iface.irqPending = true;
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.beginGfskCalls);
    iface.exitCarrierSense();
    TEST_ASSERT_EQUAL_UINT32(1, iface.endGfskCalls);

    // If preambleHoldHeaderSeen is true, preambleHoldPeekable() is false and activeRx blocks entry.
    iface.resetState();
    iface.activeRx = true;
    iface.setPreambleHold(1000, true);
    TEST_ASSERT_FALSE(iface.isPeekable());
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);

    // While peekable, frame IRQs (RX_DONE, HEADER_VALID, CRC_ERR, HEADER_ERR) still block entry.
    const uint32_t blockingIrqs[] = {
        RADIOLIB_IRQ_RX_DONE,
        RADIOLIB_IRQ_HEADER_VALID,
        RADIOLIB_IRQ_CRC_ERR,
        RADIOLIB_IRQ_HEADER_ERR,
    };
    for (uint32_t irq : blockingIrqs) {
        iface.resetState();
        iface.setPreambleHold(1000, false);
        phy.irqFlags = 1UL << irq;
        TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f));
        TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);
    }

    Time::useRealClock();
}

inline void test_radiolib_enterCarrierSense_reentrancy_and_exit_noop()
{
    auto &iface = fakeCsInterface();

    // 1. exitCarrierSense() when !inCarrierSense must be a complete no-op.
    iface.exitCarrierSense();
    TEST_ASSERT_EQUAL_UINT32(0, iface.endGfskCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.startReceiveCalls);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());

    // 2. enterCarrierSense() when already inCarrierSense must return false without re-entering.
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.beginGfskCalls);

    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.beginGfskCalls);

    // Exit restores once; a second exitCarrierSense() is again a no-op.
    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_EQUAL_UINT32(1, iface.endGfskCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);

    iface.exitCarrierSense();
    TEST_ASSERT_EQUAL_UINT32(1, iface.endGfskCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);

    // 3. enterCarrierSense() while sendingPacket != nullptr must return false without standby.
    iface.resetState();
    meshtastic_MeshPacket txPkt = meshtastic_MeshPacket_init_zero;
    iface.setSendingPacket(&txPkt);
    TEST_ASSERT_FALSE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.beginGfskCalls);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    iface.setSendingPacket(nullptr);
}

inline void test_radiolib_exitCarrierSense_rearmRx_false_vs_true()
{
    auto &iface = fakeCsInterface();

    // exitCarrierSense(false): restores LoRa (endGfskCalls=1) without calling startReceive()
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());
    TEST_ASSERT_FALSE(iface.getIsReceiving());
    iface.exitCarrierSense(false);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_FALSE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT32(1, iface.endGfskCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.startReceiveCalls);

    // exitCarrierSense(true): restores LoRa and re-arms RX (startReceiveCalls=1, isReceiving=true)
    iface.resetState();
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    iface.exitCarrierSense(true);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT32(1, iface.endGfskCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);
}

// Helper RadioTxHook for RadioLibInterface::onNotify(TRANSMIT_DELAY_COMPLETED) pipeline tests.
class PipelineOrderTestHook : public RadioTxHook
{
  public:
    PreTxAction csAction = PRETX_SEND;
    uint32_t deferDelayMs = 0;
    bool enterAndExitCs = false;
    bool exitRearmRx = false;
    uint32_t beforeCalls = 0;
    uint32_t checkCsCalls = 0;
    uint32_t packetReleasedCalls = 0;
    const meshtastic_MeshPacket *lastReleasedPacket = nullptr;
    std::vector<std::string> *log = nullptr;

    PipelineOrderTestHook() : RadioTxHook(HookOrder::Tail, /*isCarrierSense=*/true) {}

    PreTxAction beforeTransmit(RadioInterface *, meshtastic_MeshPacket *) override
    {
        beforeCalls++;
        if (log)
            log->push_back("beforeTransmit");
        return PRETX_SEND;
    }

    PreTxAction checkCarrierSense(RadioInterface *iface, meshtastic_MeshPacket *) override
    {
        checkCsCalls++;
        if (log)
            log->push_back("checkCarrierSense");
        if (enterAndExitCs && iface) {
            if (!iface->enterCarrierSense(922.8f, 200.0f))
                return PRETX_DEFER;
            iface->exitCarrierSense(exitRearmRx);
        }
        return csAction;
    }

    uint32_t getDeferDelayMs(uint32_t) const override { return deferDelayMs; }

    void packetReleased(RadioInterface *, const meshtastic_MeshPacket *p) override
    {
        packetReleasedCalls++;
        lastReleasedPacket = p;
        if (log)
            log->push_back("packetReleased");
    }
};

inline void test_radiolib_onNotify_transmit_delay_pipeline_order()
{
    ensureAirTime();
    config.lora.region = meshtastic_Config_LoRaConfig_RegionCode_US;
    config.lora.tx_enabled = true;
    initRegion();

    // 1. CAD busy -> checkCarrierSense() skipped, rearmReceive() runs, packet stays queued
    {
        auto &iface = fakeCsInterface();
        std::vector<std::string> events;
        iface.eventLog = &events;
        iface.channelActiveReturn = true;

        PipelineOrderTestHook hook;
        hook.log = &events;

        meshtastic_MeshPacket *pkt = allocTestTxPacket(0x6101);
        Time::setTestMillis(1000);
        TEST_ASSERT_EQUAL(ERRNO_OK, iface.send(pkt));
        iface.stepOnce();

        TEST_ASSERT_EQUAL_UINT32(1, hook.beforeCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.isChannelActiveCalls);
        TEST_ASSERT_EQUAL_UINT32(0, hook.checkCsCalls);
        TEST_ASSERT_EQUAL_UINT32(0, iface.beginGfskCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);
        TEST_ASSERT_EQUAL_UINT32(0, iface.startSendCalls);
        TEST_ASSERT_TRUE(iface.getIsReceiving());
        TEST_ASSERT_TRUE(iface.findInTxQueue(pkt->from, pkt->id));
        TEST_ASSERT_TRUE(iface.cancelSending(pkt->from, pkt->id));
    }

    // 2. CAD free + LBT busy (PRETX_DEFER) -> startSend() skipped, exitCarrierSense(true) re-arms RX, defer scheduled
    {
        auto &iface = fakeCsInterface();
        std::vector<std::string> events;
        iface.eventLog = &events;
        iface.channelActiveReturn = false;

        PipelineOrderTestHook hook;
        hook.log = &events;
        hook.enterAndExitCs = true;
        hook.exitRearmRx = true;
        hook.csAction = RadioTxHook::PRETX_DEFER;
        hook.deferDelayMs = 300;

        meshtastic_MeshPacket *pkt = allocTestTxPacket(0x6102);
        Time::setTestMillis(2000);
        TEST_ASSERT_EQUAL(ERRNO_OK, iface.send(pkt));
        iface.stepOnce();

        TEST_ASSERT_EQUAL_UINT32(6, events.size());
        TEST_ASSERT_EQUAL_STRING("beforeTransmit", events[0].c_str());
        TEST_ASSERT_EQUAL_STRING("isChannelActive", events[1].c_str());
        TEST_ASSERT_EQUAL_STRING("checkCarrierSense", events[2].c_str());
        TEST_ASSERT_EQUAL_STRING("enterCarrierSense", events[3].c_str());
        TEST_ASSERT_EQUAL_STRING("exitCarrierSense(true)", events[4].c_str());
        TEST_ASSERT_EQUAL_STRING("startReceive", events[5].c_str());
        TEST_ASSERT_EQUAL_UINT32(0, iface.startSendCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls); // exitCarrierSense(true) armed RX; no duplicate rearmReceive()
        TEST_ASSERT_TRUE(iface.getIsReceiving());
        TEST_ASSERT_TRUE(iface.isNotifyScheduled());
        TEST_ASSERT_EQUAL_UINT32(300, iface.getScheduledIntervalMs());
        TEST_ASSERT_TRUE(iface.findInTxQueue(pkt->from, pkt->id));
        TEST_ASSERT_TRUE(iface.cancelSending(pkt->from, pkt->id));
    }

    // 3. CAD free + LBT clear (PRETX_SEND) -> exitCarrierSense(false) skips startReceive(), startSend() runs immediately
    {
        auto &iface = fakeCsInterface();
        std::vector<std::string> events;
        iface.eventLog = &events;
        iface.channelActiveReturn = false;

        PipelineOrderTestHook hook;
        hook.log = &events;
        hook.enterAndExitCs = true;
        hook.exitRearmRx = false;
        hook.csAction = RadioTxHook::PRETX_SEND;

        meshtastic_MeshPacket *pkt = allocTestTxPacket(0x6103);
        Time::setTestMillis(3000);
        TEST_ASSERT_EQUAL(ERRNO_OK, iface.send(pkt));
        iface.stepOnce();

        TEST_ASSERT_EQUAL_UINT32(7, events.size());
        TEST_ASSERT_EQUAL_STRING("beforeTransmit", events[0].c_str());
        TEST_ASSERT_EQUAL_STRING("isChannelActive", events[1].c_str());
        TEST_ASSERT_EQUAL_STRING("checkCarrierSense", events[2].c_str());
        TEST_ASSERT_EQUAL_STRING("enterCarrierSense", events[3].c_str());
        TEST_ASSERT_EQUAL_STRING("exitCarrierSense(false)", events[4].c_str());
        TEST_ASSERT_EQUAL_STRING("startSend", events[5].c_str());
        TEST_ASSERT_EQUAL_STRING("launchTransmit", events[6].c_str());
        TEST_ASSERT_EQUAL_UINT32(0, iface.startReceiveCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.startSendCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.launchTransmitCalls);
        TEST_ASSERT_FALSE(iface.lastExitRearmRx);
        TEST_ASSERT_FALSE(iface.getIsReceiving());
        TEST_ASSERT_EQUAL_PTR(pkt, iface.getSendingPacket());
        TEST_ASSERT_FALSE(iface.findInTxQueue(pkt->from, pkt->id));
        iface.cleanupSentPacket();
    }

    // 4. checkCarrierSense() returns PRETX_DROP -> packet dequeued/released, rearmReceive() runs, startSend() skipped
    {
        auto &iface = fakeCsInterface();
        std::vector<std::string> events;
        iface.eventLog = &events;
        iface.channelActiveReturn = false;

        PipelineOrderTestHook hook;
        hook.log = &events;
        hook.csAction = RadioTxHook::PRETX_DROP;

        meshtastic_MeshPacket *pkt = allocTestTxPacket(0x6104);
        const NodeNum dropFrom = pkt->from;
        const PacketId dropId = pkt->id;
        Time::setTestMillis(4000);
        TEST_ASSERT_EQUAL(ERRNO_OK, iface.send(pkt));
        iface.stepOnce();

        TEST_ASSERT_EQUAL_UINT32(1, hook.packetReleasedCalls);
        TEST_ASSERT_EQUAL_PTR(pkt, hook.lastReleasedPacket);
        TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);
        TEST_ASSERT_EQUAL_UINT32(0, iface.startSendCalls);
        TEST_ASSERT_TRUE(iface.getIsReceiving());
        TEST_ASSERT_FALSE(iface.findInTxQueue(dropFrom, dropId));
        TEST_ASSERT_NULL(iface.getSendingPacket());
    }

    // 5a. startSend() abort (!config.lora.tx_enabled) after exitCarrierSense(false) -> restores RX unconditionally
    {
        auto &iface = fakeCsInterface();
        std::vector<std::string> events;
        iface.eventLog = &events;

        PipelineOrderTestHook hook;
        hook.log = &events;
        hook.enterAndExitCs = true;
        hook.exitRearmRx = false;
        hook.csAction = RadioTxHook::PRETX_SEND;

        config.lora.tx_enabled = true;
        meshtastic_MeshPacket *pkt = allocTestTxPacket(0x6105);
        Time::setTestMillis(5000);
        TEST_ASSERT_EQUAL(ERRNO_OK, iface.send(pkt));
        config.lora.tx_enabled = false;
#if HAS_LORA_FEM
        iface.setFemLnaBypassedForCsForTest(true);
#endif
        iface.stepOnce();

        TEST_ASSERT_EQUAL_UINT32(1, iface.startSendCalls);
        TEST_ASSERT_EQUAL_UINT32(0, iface.launchTransmitCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);
        TEST_ASSERT_EQUAL_UINT32(1, hook.packetReleasedCalls);
        TEST_ASSERT_TRUE(iface.getIsReceiving());
        TEST_ASSERT_NULL(iface.getSendingPacket());
#if HAS_LORA_FEM
        TEST_ASSERT_FALSE(iface.getFemLnaBypassedForCs());
#endif
        config.lora.tx_enabled = true;
    }

    // 5b. startSend() abort (SPI error in launchTransmit) after exitCarrierSense(false) -> restores RX unconditionally
    {
        auto &iface = fakeCsInterface();
        std::vector<std::string> events;
        iface.eventLog = &events;
        iface.launchTransmitReturn = RADIOLIB_ERR_SPI_CMD_FAILED;

        PipelineOrderTestHook hook;
        hook.log = &events;
        hook.enterAndExitCs = true;
        hook.exitRearmRx = false;
        hook.csAction = RadioTxHook::PRETX_SEND;

        meshtastic_MeshPacket *pkt = allocTestTxPacket(0x6106);
        Time::setTestMillis(6000);
        TEST_ASSERT_EQUAL(ERRNO_OK, iface.send(pkt));
#if HAS_LORA_FEM
        iface.setFemLnaBypassedForCsForTest(true);
#endif
        iface.stepOnce();

        TEST_ASSERT_EQUAL_UINT32(1, iface.startSendCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.launchTransmitCalls);
        TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);
        TEST_ASSERT_EQUAL_UINT32(1, hook.packetReleasedCalls);
        TEST_ASSERT_TRUE(iface.getIsReceiving());
        TEST_ASSERT_NULL(iface.getSendingPacket());
#if HAS_LORA_FEM
        TEST_ASSERT_FALSE(iface.getFemLnaBypassedForCs());
#endif
    }

    Time::useRealClock();
}

inline void test_sx126x_endGfsk_double_failure_aborts_tx_and_marks_rxOffline()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    hal.transactions.clear();

    // Fail SET_PACKET_TYPE(LORA) so both direct restore and recoverChipStateLoss() fail.
    hal.reply({RADIOLIB_SX126X_CMD_SET_PACKET_TYPE, RADIOLIB_SX126X_PACKET_TYPE_LORA}, RADIOLIB_SX126X_STATUS_CMD_FAILED);

    TEST_ASSERT_FALSE_MESSAGE(iface.exitCarrierSense(false),
                              "exitCarrierSense(false) must return false when LoRa restore and recovery both fail");
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
    TEST_ASSERT_FALSE(iface.getIsReceiving());
    TEST_ASSERT_TRUE_MESSAGE(iface.getRxOffline(), "double failure must mark rxOffline for periodic recovery");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, hal.count({RADIOLIB_SX126X_CMD_SET_RX}),
                                     "must not arm SET_RX while chip could not leave G/FSK");
}

inline void test_radiolib_fault_recovery_escalation()
{
    auto &iface = fakeCsInterface();

    // 1. endGfskCarrierSense() failure leaves rxOffline=true, returns false without calling startReceive(),
    //    and stamps lastChipRecoveryMs so an immediate notifyCarrierSenseFault() skips a redundant second begin().
    iface.resetState();
    iface.endGfskReturn = false;
    iface.recoverReturn = true;
    Time::setTestMillis(5000);
    TEST_ASSERT_TRUE(iface.enterCarrierSense(922.8f, 200.0f));
    TEST_ASSERT_FALSE(iface.exitCarrierSense(false));
    TEST_ASSERT_TRUE(iface.getRxOffline());
    TEST_ASSERT_FALSE(iface.getIsReceiving());
    TEST_ASSERT_EQUAL_UINT32(0, iface.startReceiveCalls);
    TEST_ASSERT_NOT_EQUAL(0, iface.lastChipRecoveryMs);
    iface.notifyCarrierSenseFault();
    TEST_ASSERT_EQUAL_UINT32(0, iface.recoverCalls);

    // 2. Unthrottled failed recoverChipStateLoss() in notifyCarrierSenseFault() must invalidate stale RX and mark rxOffline,
    //    whereas a throttled call within the 30s window must leave healthy RX untouched.
    iface.resetState();
    iface.recoverReturn = false;
    Time::setTestMillis(8000);
    TEST_ASSERT_TRUE(iface.getIsReceiving());
    TEST_ASSERT_FALSE(iface.getRxOffline());
    iface.notifyCarrierSenseFault();
    TEST_ASSERT_EQUAL_UINT32(1, iface.recoverCalls);
    TEST_ASSERT_FALSE_MESSAGE(iface.getIsReceiving(), "failed recovery attempt must clear stale isReceiving");
    TEST_ASSERT_TRUE_MESSAGE(iface.getRxOffline(), "failed recovery attempt must mark rxOffline for maintenance retry");

    // 3. notifyCarrierSenseFault() runs throttled recovery and re-arms RX on success without triggering a boot-loop
    //    when LoRa RX remains healthy across > MAX_CHIP_RECOVERY_FAILURES throttle windows.
    iface.resetState();
    iface.recoverReturn = true;
    const uint32_t savedRebootAt = rebootAtMsec;
    rebootAtMsec = 0;
    Time::setTestMillis(10000);
    iface.notifyCarrierSenseFault();
    TEST_ASSERT_EQUAL_UINT32(1, iface.recoverCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.startReceiveCalls);

    // Within 30s throttle window, a second fault does not re-run begin() and leaves healthy RX online.
    Time::setTestMillis(15000);
    iface.recoverReturn = false;
    iface.notifyCarrierSenseFault();
    TEST_ASSERT_EQUAL_UINT32(1, iface.recoverCalls);
    TEST_ASSERT_TRUE_MESSAGE(iface.getIsReceiving(), "throttled recovery must not clear healthy isReceiving");
    TEST_ASSERT_FALSE_MESSAGE(iface.getRxOffline(), "throttled recovery must not mark healthy RX offline");
    iface.recoverReturn = true;

    for (uint8_t i = 1; i <= RadioLibInterface::MAX_CHIP_RECOVERY_FAILURES + 2; ++i) {
        Time::setTestMillis(10000 + i * 35000UL);
        iface.notifyCarrierSenseFault();
    }
    TEST_ASSERT_EQUAL_UINT32(1 + RadioLibInterface::MAX_CHIP_RECOVERY_FAILURES + 2, iface.recoverCalls);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, rebootAtMsec, "healthy RX must not reboot-loop on carrier-sense faults");
    rebootAtMsec = savedRebootAt;
    Time::useRealClock();
}

} // namespace carrier_sense_test

static void runCarrierSenseDriverTests()
{
    using namespace carrier_sense_test;
    RUN_TEST(test_sx126x_carrier_sense_enter_and_exit_spi);
    RUN_TEST(test_sx126x_carrier_sense_400khz_rxbw);
    RUN_TEST(test_sx126x_carrier_sense_clamped_rxbw);
    RUN_TEST(test_sx126x_carrier_sense_offgrid_freq_and_restore_failure_recovery);
    RUN_TEST(test_sx126x_carrier_sense_strict_rx_gain_triggers_recovery);
    RUN_TEST(test_sx126x_beginGfsk_halfway_failure_rolls_back_to_lora_rx);
    RUN_TEST(test_sx126x_standbyForCarrierSense_avoids_reentrant_notify);
    RUN_TEST(test_sx126x_exitCarrierSense_rearmRx_false_vs_true);
    RUN_TEST(test_sx126x_exitCarrierSense_no_setRx_before_startSend_spi);
    RUN_TEST(test_sx126x_endGfsk_double_failure_aborts_tx_and_marks_rxOffline);

    RUN_TEST(test_lr11x0_carrier_sense_enter_exit_and_rssi_skip_receive);
    RUN_TEST(test_lr11x0_carrier_sense_400khz_rxbw);
    RUN_TEST(test_lr11x0_carrier_sense_clamped_rxbw);
    RUN_TEST(test_lr11x0_carrier_sense_strict_rx_gain_triggers_recovery);

    RUN_TEST(test_rf95_carrier_sense_enter_exit_lna_and_skip_receive);
    RUN_TEST(test_rf95_carrier_sense_400khz_rxbw);
    RUN_TEST(test_rf95_carrier_sense_clamped_rxbw);
    RUN_TEST(test_rf95_carrier_sense_unconfirmed_fsk_rx_aborts_to_lora);

    RUN_TEST(test_sx128x_carrier_sense_enter_and_exit_spi);
    RUN_TEST(test_sx128x_carrier_sense_400khz_rxbw);
    RUN_TEST(test_sx128x_carrier_sense_clamped_rxbw);

    RUN_TEST(test_radiolib_enterCarrierSense_standby_failure_recovers_rx);
    RUN_TEST(test_radiolib_enterCarrierSense_beginGfsk_failure_rolls_back_and_recovers_rx);
    RUN_TEST(test_radiolib_enterCarrierSense_non_peekable_active_rx_bails_out);
    RUN_TEST(test_radiolib_enterCarrierSense_preambleHoldPeekable_bypass);
    RUN_TEST(test_radiolib_enterCarrierSense_reentrancy_and_exit_noop);
    RUN_TEST(test_radiolib_exitCarrierSense_rearmRx_false_vs_true);
    RUN_TEST(test_radiolib_onNotify_transmit_delay_pipeline_order);
    RUN_TEST(test_radiolib_fault_recovery_escalation);
}

static void runLr20x0CarrierSenseDriverTests()
{
    using namespace carrier_sense_test;
    RUN_TEST(test_lr20x0_carrier_sense_enter_exit_and_rssi_skip_receive);
    RUN_TEST(test_lr20x0_carrier_sense_400khz_rxbw);
    RUN_TEST(test_lr20x0_carrier_sense_clamped_rxbw);
    RUN_TEST(test_lr20x0_exitCarrierSense_clears_rx_fifo_and_respects_rearmRx);
}
