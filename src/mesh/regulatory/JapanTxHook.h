#pragma once

#include "MeshRadio.h"
#include "MeshTypes.h"
#include "RadioTxHook.h"
#include "configuration.h"

class RadioInterface;

/// RadioTxHook enforcing ARIB STD-T108 carrier sensing and inter-transmission pause for Japan.
class JapanTxHook : public RadioTxHook
{
  public:
    static constexpr int16_t CARRIER_SENSE_THRESHOLD_DBM = -80;
    static constexpr uint32_t CARRIER_SENSE_TIME_MS = 5;
    static constexpr uint32_t INTER_TX_PAUSE_MS = 50;
    static constexpr uint32_t MAX_TX_DURATION_MS = 4000;
    static constexpr uint32_t BACKOFF_BASE_MS = 250;
    static constexpr uint32_t BACKOFF_MAX_MS = 4000;
    static constexpr int16_t RSSI_UNAVAILABLE = 0;
    // Lower bound accommodates SX126x (-141 dBm), SX127x (-164 dBm HF offset), and LR11x0, above SPI errors (< -500).
    static constexpr int16_t RSSI_VALID_MIN = -192;
    static constexpr int16_t RSSI_INVALID_DRIVER_ERROR = -706;
    static constexpr uint8_t MAX_CONSECUTIVE_CS_FAULTS = 3;
    // ARIB STD-T108 §3.4.2(4) simultaneous carrier sense caps JP TX at <=250 kHz (<=2 unit channels / <=400 kHz).
    static constexpr float MAX_TX_BW_KHZ = 250.0f;
    static constexpr uint8_t MAX_CARRIER_SENSE_UNITS = 2;

    JapanTxHook();
    virtual ~JapanTxHook();

    PreTxAction beforeTransmit(RadioInterface *iface, meshtastic_MeshPacket *p) override;
    PreTxAction preStageTransmit(RadioInterface *iface, meshtastic_MeshPacket *p) override;
    PreTxAction checkCarrierSense(RadioInterface *iface, meshtastic_MeshPacket *p) override;
    uint32_t getDeferDelayMs(uint32_t now) const override;
    void postTransmit(RadioInterface *iface, const meshtastic_MeshPacket *p) override;
    void onTransmit(const meshtastic_MeshPacket *p, bool completed) override;
    void packetReleased(RadioInterface *iface, const meshtastic_MeshPacket *p) override;

    static uint32_t getTxPauseDurationMs();
    static uint32_t getTxPauseDurationMs(meshtastic_Config_LoRaConfig_RegionCode region);
    static uint32_t getMaxTxDurationMs();
    static uint32_t getMaxTxDurationMs(meshtastic_Config_LoRaConfig_RegionCode region);
    static bool isJapanRegion();
    static uint32_t computeBackoffMs(uint32_t count);
    static void resetPauseState();

    // Valid RSSI must be strictly negative (< 0 rejects 0 fallback and positive saturation) and >= -192 dBm.
    static bool isValidRssi(int16_t rssi) { return rssi < RSSI_UNAVAILABLE && rssi >= RSSI_VALID_MIN; }

    bool performCarrierSense(RadioInterface *iface, bool rearmRxOnClear = true);

    uint32_t getLastTxEndTime() const;
    void setLastTxEndTime(uint32_t t);
    uint32_t getBusyCount() const { return busyCount; }
    uint8_t getConsecutiveCsFaults() const { return consecutiveCsFaults; }
    void resetBusyCount() { busyCount = 0; }
    void onAttach();
    void resetTransientState();
    void reset();

  private:
    uint32_t backoffStartMs = 0;
    uint32_t backoffDurationMs = 0;
    bool backoffArmed = false;
    uint32_t busyCount = 0;
    uint8_t consecutiveCsFaults = 0;
    const meshtastic_MeshPacket *backoffPacket = nullptr;
    bool inCarrierSense = false;
};

extern JapanTxHook *japanTxHook;
void initJapanTxHook();
