#pragma once

// SPI byte-level verification of G/FSK carrier-sense enter/exit, standbyForCarrierSense(),
// preambleHoldPeekable() bypass, and getCurrentRSSI() skipReceive across all 5 radio families:
// SX126x, LR11x0, LR2021, RF95 (SX127x), and SX128x.

#include "RecordingHal.h"
#include "RecordingLockingHal.h"
#include "TestUtil.h"
#include "UptimeClock.h"
#include "lr11x0_tests.h"
#include "lr20x0_interface_tests.h"
#include "mesh/LR1121Interface.h"
#include "mesh/MeshRadio.h"
#include "mesh/MeshService.h"
#include "mesh/NodeDB.h"
#include "mesh/RF95Interface.h"
#include "mesh/SX1262Interface.h"
#include "mesh/SX1280Interface.h"
#include "support/MockMeshService.h"
#include "sx126x_tests.h"
#include "sx128x_tests.h"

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

// ---------------------------------------------------------------------------
// 1. SX126x (SX1262Interface)
// ---------------------------------------------------------------------------

class TestSx1262Interface : public SX1262Interface
{
  public:
    explicit TestSx1262Interface(RecordingLockingHal *hal) : SX1262Interface(hal, 1, 7, RADIOLIB_NC, 2) { sx126xFraming(module); }

    using RadioLibInterface::enterCarrierSense;
    using RadioLibInterface::exitCarrierSense;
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
        isReceiving = true;
        inCarrierSense = false;
        sendingPacket = nullptr;
        preambleHoldStart = 0;
        preambleHoldHeaderSeen = false;
        (void)chip.setFrequency(922.8f, true);
        hal.transactions.clear();
    }

    bool getIsReceiving() const { return isReceiving; }
    bool getInCarrierSense() const { return inCarrierSense; }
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(200.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(400.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(600.0f));
    const auto *modParams = hal.first({RADIOLIB_SX126X_CMD_SET_MODULATION_PARAMS});
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX126X_GFSK_RX_BW_467_0, (*modParams)[5]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_sx126x_beginGfsk_halfway_failure_rolls_back_to_lora_rx()
{
    RecordingHal &hal = freshHal();
    auto &iface = sx126xInterface(hal);
    config.lora.sx126x_rx_boosted_gain = true;

    // Fail mid-setup at FSK SetPacketParams (preambleLen=8 -> {0x8C, 0x00, 0x08}) after SetPacketType(GFSK)
    // and SetModulationParamsFSK; LoRa restore uses preambleLength=16 ({0x8C, 0x00, 0x10}) so it proceeds.
    hal.reply({RADIOLIB_SX126X_CMD_SET_PACKET_PARAMS, 0x00, 0x08}, RADIOLIB_SX126X_STATUS_CMD_FAILED);

    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(200.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(400.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(600.0f));
    const auto *modParams = hal.first(op16(RADIOLIB_LR11X0_CMD_SET_MODULATION_PARAMS));
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_LR11X0_GFSK_RX_BW_467_0, (*modParams)[7]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(200.0f));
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

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(1, hal.count(op16(RADIOLIB_LR2021_CMD_SET_RX)));
}

inline void test_lr20x0_carrier_sense_400khz_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = lr20x0Interface(hal);
    hal.reply({0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 0x00, {0x04, 0x04});
    iface.setModemForCarrierSense(922.8f, 250.0f, 11, 5);
    config.lora.sx126x_rx_boosted_gain = false;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(400.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(4000.0f));
    const auto *modParams = hal.first(op16(RADIOLIB_LR2021_CMD_SET_GFSK_MODULATION_PARAMS));
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_LR2021_GFSK_OOK_RX_BW_3076, (*modParams)[7]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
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
    // Simulate LNA boost HF active (0x23: G1 + LNA_BOOST_HF 0x03) before carrier sense.
    hal.registers[RADIOLIB_SX127X_REG_LNA] = 0x23;

    TEST_ASSERT_TRUE(iface.enterCarrierSense(200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());

    // REG_OP_MODE switched to FSK_OOK (bit 7 = 0) and RX (bits 2:0 = 0x05)
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_FSK_OOK, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x80);
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_RX, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x07);

    // REG_RX_BW: 200 kHz DSB -> 100.0 kHz SSB (0x0A)
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_RX_BW_100, hal.registers[RADIOLIB_SX127X_REG_RX_BW] & 0x1F);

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
    TEST_ASSERT_EQUAL_UINT8(RADIOLIB_SX127X_RXCONTINUOUS, hal.registers[RADIOLIB_SX127X_REG_OP_MODE] & 0x07);
    TEST_ASSERT_EQUAL_HEX8(0x23, hal.registers[RADIOLIB_SX127X_REG_LNA]);
}

inline void test_rf95_carrier_sense_400khz_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = rf95Interface(hal);

    TEST_ASSERT_TRUE(iface.enterCarrierSense(400.0f));
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_RX_BW_200, hal.registers[RADIOLIB_SX127X_REG_RX_BW] & 0x1F);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_rf95_carrier_sense_clamped_rxbw()
{
    RecordingHal &hal = freshHal();
    auto &iface = rf95Interface(hal);

    TEST_ASSERT_TRUE(iface.enterCarrierSense(600.0f));
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX127X_RX_BW_250, hal.registers[RADIOLIB_SX127X_REG_RX_BW] & 0x1F);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(200.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(400.0f));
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

    TEST_ASSERT_TRUE(iface.enterCarrierSense(4000.0f));
    const auto *modParams = hal.first({RADIOLIB_SX128X_CMD_SET_MODULATION_PARAMS});
    TEST_ASSERT_NOT_NULL(modParams);
    TEST_ASSERT_EQUAL_HEX8(RADIOLIB_SX128X_BLE_GFSK_BR_0_800_BW_2_4, (*modParams)[1]);

    iface.exitCarrierSense();
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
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

    bool activeRx = false;
    bool irqPending = false;
    int16_t standbyReturn = RADIOLIB_ERR_NONE;
    bool beginGfskReturn = true;

    uint32_t standbyCalls = 0;
    uint32_t beginGfskCalls = 0;
    uint32_t endGfskCalls = 0;
    uint32_t startReceiveCalls = 0;

    void resetState()
    {
        activeRx = false;
        irqPending = false;
        standbyReturn = RADIOLIB_ERR_NONE;
        beginGfskReturn = true;
        standbyCalls = 0;
        beginGfskCalls = 0;
        endGfskCalls = 0;
        startReceiveCalls = 0;
        isReceiving = true;
        inCarrierSense = false;
        sendingPacket = nullptr;
        preambleHoldStart = 0;
        preambleHoldHeaderSeen = false;
    }

    void setSendingPacket(meshtastic_MeshPacket *p) { sendingPacket = p; }
    void setPreambleHold(uint32_t startMs, bool headerSeen)
    {
        preambleHoldStart = startMs;
        preambleHoldHeaderSeen = headerSeen;
    }
    bool getInCarrierSense() const { return inCarrierSense; }
    bool isPeekable() { return preambleHoldPeekable(); }

    bool isIRQPending() override { return irqPending; }
    bool isActivelyReceiving() override { return activeRx; }
    bool isChannelActive() override { return false; }
    int16_t getCurrentRSSI() override { return -100; }
    uint32_t getPacketTime(uint32_t, bool) override { return 159; }
    void addReceiveMetadata(meshtastic_MeshPacket *) override {}
    void setRadioIsr(void (*)()) override {}
    void clearRadioIsr() override {}

    void startReceive() override
    {
        startReceiveCalls++;
        RadioLibInterface::startReceive();
    }

  protected:
    int16_t standbyForCarrierSense() override
    {
        standbyCalls++;
        return standbyReturn;
    }
    bool beginGfskCarrierSense(float) override
    {
        beginGfskCalls++;
        return beginGfskReturn;
    }
    void endGfskCarrierSense() override { endGfskCalls++; }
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

    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.beginGfskCalls);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, iface.startReceiveCalls, "failed standbyForCarrierSense must re-arm RX");
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

inline void test_radiolib_enterCarrierSense_beginGfsk_failure_rolls_back_and_recovers_rx()
{
    auto &iface = fakeCsInterface();
    iface.beginGfskReturn = false;

    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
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

    // 1. isActivelyReceiving() == true -> bail out without leaving LoRa RX
    iface.activeRx = true;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.beginGfskCalls);

    // 2. isIRQPending() == true -> bail out
    iface.resetState();
    iface.irqPending = true;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);

    // 3. RX_DONE latched on phy -> bail out
    iface.resetState();
    phy.irqFlags = 1UL << RADIOLIB_IRQ_RX_DONE;
    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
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
    TEST_ASSERT_TRUE(iface.enterCarrierSense(200.0f));
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.beginGfskCalls);
    iface.exitCarrierSense();
    TEST_ASSERT_EQUAL_UINT32(1, iface.endGfskCalls);

    // If preambleHoldHeaderSeen is true, preambleHoldPeekable() is false and activeRx blocks entry.
    iface.resetState();
    iface.activeRx = true;
    iface.setPreambleHold(1000, true);
    TEST_ASSERT_FALSE(iface.isPeekable());
    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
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
        TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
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
    TEST_ASSERT_TRUE(iface.enterCarrierSense(200.0f));
    TEST_ASSERT_TRUE(iface.getInCarrierSense());
    TEST_ASSERT_EQUAL_UINT32(1, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(1, iface.beginGfskCalls);

    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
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
    TEST_ASSERT_FALSE(iface.enterCarrierSense(200.0f));
    TEST_ASSERT_EQUAL_UINT32(0, iface.standbyCalls);
    TEST_ASSERT_EQUAL_UINT32(0, iface.beginGfskCalls);
    TEST_ASSERT_FALSE(iface.getInCarrierSense());
}

} // namespace carrier_sense_test

static void runCarrierSenseDriverTests()
{
    using namespace carrier_sense_test;
    RUN_TEST(test_sx126x_carrier_sense_enter_and_exit_spi);
    RUN_TEST(test_sx126x_carrier_sense_400khz_rxbw);
    RUN_TEST(test_sx126x_carrier_sense_clamped_rxbw);
    RUN_TEST(test_sx126x_beginGfsk_halfway_failure_rolls_back_to_lora_rx);
    RUN_TEST(test_sx126x_standbyForCarrierSense_avoids_reentrant_notify);

    RUN_TEST(test_lr11x0_carrier_sense_enter_exit_and_rssi_skip_receive);
    RUN_TEST(test_lr11x0_carrier_sense_400khz_rxbw);
    RUN_TEST(test_lr11x0_carrier_sense_clamped_rxbw);

    RUN_TEST(test_rf95_carrier_sense_enter_exit_lna_and_skip_receive);
    RUN_TEST(test_rf95_carrier_sense_400khz_rxbw);
    RUN_TEST(test_rf95_carrier_sense_clamped_rxbw);

    RUN_TEST(test_sx128x_carrier_sense_enter_and_exit_spi);
    RUN_TEST(test_sx128x_carrier_sense_400khz_rxbw);
    RUN_TEST(test_sx128x_carrier_sense_clamped_rxbw);

    RUN_TEST(test_radiolib_enterCarrierSense_standby_failure_recovers_rx);
    RUN_TEST(test_radiolib_enterCarrierSense_beginGfsk_failure_rolls_back_and_recovers_rx);
    RUN_TEST(test_radiolib_enterCarrierSense_non_peekable_active_rx_bails_out);
    RUN_TEST(test_radiolib_enterCarrierSense_preambleHoldPeekable_bypass);
    RUN_TEST(test_radiolib_enterCarrierSense_reentrancy_and_exit_noop);
}

static void runLr20x0CarrierSenseDriverTests()
{
    using namespace carrier_sense_test;
    RUN_TEST(test_lr20x0_carrier_sense_enter_exit_and_rssi_skip_receive);
    RUN_TEST(test_lr20x0_carrier_sense_400khz_rxbw);
    RUN_TEST(test_lr20x0_carrier_sense_clamped_rxbw);
}
