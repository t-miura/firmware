#pragma once

#include "configuration.h"
#include "mesh/MeshRadio.h"
#include "mesh/RadioInterface.h"
#include "mesh/generated/meshtastic/config.pb.h"
#include <cstdint>

#ifndef JP_GITEKI_FREQ_MIN_MHZ
#define JP_GITEKI_FREQ_MIN_MHZ 920.5f
#endif

#ifndef JP_GITEKI_FREQ_MAX_MHZ
#define JP_GITEKI_FREQ_MAX_MHZ 923.5f
#endif

#ifndef JP_GITEKI_BW_MIN_KHZ
#define JP_GITEKI_BW_MIN_KHZ 0.0f
#endif

#ifndef JP_GITEKI_BW_MAX_KHZ
#define JP_GITEKI_BW_MAX_KHZ 0.0f
#endif

#ifndef JP_GITEKI_ALLOWED_BW_MASK
#define JP_GITEKI_ALLOWED_BW_MASK 0u
#endif

#ifndef JP_GITEKI_MAX_BONDED_UNITS
#define JP_GITEKI_MAX_BONDED_UNITS 0u
#endif

#ifndef JP_GITEKI_ALLOWED_UNIT_MASK
#define JP_GITEKI_ALLOWED_UNIT_MASK 0u
#endif

#ifndef JP_GITEKI_MAX_TX_POWER_DBM
#define JP_GITEKI_MAX_TX_POWER_DBM (-1)
#endif

#ifndef JP_GITEKI_MAX_TX_POWER_1UNIT_DBM
#define JP_GITEKI_MAX_TX_POWER_1UNIT_DBM (-1)
#endif

#ifndef JP_GITEKI_MAX_TX_POWER_2UNIT_DBM
#define JP_GITEKI_MAX_TX_POWER_2UNIT_DBM (-1)
#endif

#ifndef JP_GITEKI_MAX_TX_POWER_3UNIT_DBM
#define JP_GITEKI_MAX_TX_POWER_3UNIT_DBM (-1)
#endif

static_assert(JP_GITEKI_FREQ_MIN_MHZ >= 920.5f - 1e-4f && JP_GITEKI_FREQ_MAX_MHZ <= 923.5f + 1e-4f,
              "JP Giteki frequency limits must lie within 920.5-923.5 MHz");
static_assert(JP_GITEKI_FREQ_MAX_MHZ - JP_GITEKI_FREQ_MIN_MHZ >= 0.2f - 1e-4f,
              "JP Giteki frequency range must span at least one 200 kHz ARIB unit channel");
static_assert(JP_GITEKI_BW_MIN_KHZ >= 0.0f && JP_GITEKI_BW_MAX_KHZ >= 0.0f &&
                  (JP_GITEKI_BW_MIN_KHZ == 0.0f || JP_GITEKI_BW_MAX_KHZ == 0.0f || JP_GITEKI_BW_MIN_KHZ <= JP_GITEKI_BW_MAX_KHZ),
              "JP Giteki BW min/max invalid");
static_assert(JP_GITEKI_MAX_BONDED_UNITS <= 5u, "JP Giteki max bonded units cannot exceed 5");
static_assert(JP_GITEKI_MAX_TX_POWER_DBM <= 13 && JP_GITEKI_MAX_TX_POWER_1UNIT_DBM <= 13 &&
                  JP_GITEKI_MAX_TX_POWER_2UNIT_DBM <= 13 && JP_GITEKI_MAX_TX_POWER_3UNIT_DBM <= 13,
              "JP Giteki max TX power cannot exceed 13 dBm (20 mW)");

namespace JapanRegulatory
{

constexpr uint32_t JP_BW_BIT_62_5 = (1u << 0);
constexpr uint32_t JP_BW_BIT_125 = (1u << 1);
constexpr uint32_t JP_BW_BIT_250 = (1u << 2);
constexpr uint32_t JP_BW_BIT_500 = (1u << 3);

constexpr uint8_t JP_MAX_ARIB_UNIT_CHANNELS = 5;
constexpr uint32_t JP_UNIT_BIT_1 = (1u << 0);
constexpr uint32_t JP_UNIT_BIT_2 = (1u << 1);
constexpr uint32_t JP_UNIT_BIT_3 = (1u << 2);
constexpr uint32_t JP_UNIT_BIT_4 = (1u << 3);
constexpr uint32_t JP_UNIT_BIT_5 = (1u << 4);

constexpr float kFreqEps = 1e-4f;
constexpr float kUnitChannelMHz = 0.2f;
constexpr float kBandStartMHz = 920.5f;
constexpr int8_t JP_MIN_TX_POWER_DBM = -9;

struct GitekiLimits {
    float freqMinMHz;
    float freqMaxMHz;
    float bwMinKHz;
    float bwMaxKHz;
    uint32_t allowedBwMask;
    uint8_t maxBondedUnits;
    uint32_t allowedUnitMask;
    int16_t maxTxPowerDbm = -1;
    int16_t maxTxPower1UnitDbm = -1;
    int16_t maxTxPower2UnitDbm = -1;
    int16_t maxTxPower3UnitDbm = -1;
};

inline GitekiLimits getCompileTimeGitekiLimits()
{
    return {static_cast<float>(JP_GITEKI_FREQ_MIN_MHZ),
            static_cast<float>(JP_GITEKI_FREQ_MAX_MHZ),
            static_cast<float>(JP_GITEKI_BW_MIN_KHZ),
            static_cast<float>(JP_GITEKI_BW_MAX_KHZ),
            static_cast<uint32_t>(JP_GITEKI_ALLOWED_BW_MASK),
            static_cast<uint8_t>(JP_GITEKI_MAX_BONDED_UNITS),
            static_cast<uint32_t>(JP_GITEKI_ALLOWED_UNIT_MASK),
            static_cast<int16_t>(JP_GITEKI_MAX_TX_POWER_DBM),
            static_cast<int16_t>(JP_GITEKI_MAX_TX_POWER_1UNIT_DBM),
            static_cast<int16_t>(JP_GITEKI_MAX_TX_POWER_2UNIT_DBM),
            static_cast<int16_t>(JP_GITEKI_MAX_TX_POWER_3UNIT_DBM)};
}

#ifdef PIO_UNIT_TESTING
bool isTestGitekiLimitsOverrideActive();
GitekiLimits getTestGitekiLimitsOverrideValue();
void setTestGitekiLimits(const GitekiLimits &limits);
void clearTestGitekiLimits();

struct ScopedTestGitekiLimits {
    bool prevActive;
    GitekiLimits prevValue;

    explicit ScopedTestGitekiLimits(const GitekiLimits &limits)
        : prevActive(isTestGitekiLimitsOverrideActive()), prevValue(getTestGitekiLimitsOverrideValue())
    {
        setTestGitekiLimits(limits);
    }

    ~ScopedTestGitekiLimits()
    {
        if (prevActive)
            setTestGitekiLimits(prevValue);
        else
            clearTestGitekiLimits();
    }
};
#endif

GitekiLimits getGitekiLimits();
uint32_t bwToAllowedBit(float bwKHz);
uint32_t getBondedUnitChannels(float bwKHz);
bool isBandwidthAllowed(float bwKHz, const GitekiLimits &limits);
bool isFrequencyRangeAllowed(float centerFreqMHz, float bwKHz, const GitekiLimits &limits, float bandSplitMHz = 922.3f);
bool isBandwidthAllowedForDevice(const RegionInfo *jpRegion, float bwKHz, const GitekiLimits &limits);
bool isPresetAllowedForDevice(const RegionInfo *jpRegion, meshtastic_Config_LoRaConfig_ModemPreset preset,
                              const GitekiLimits &limits);
meshtastic_Config_LoRaConfig_ModemPreset getFallbackPresetForDevice(const RegionInfo *jpRegion, const GitekiLimits &limits);
uint32_t getFallbackSlotForDevice(const meshtastic_Config_LoRaConfig &loraConfig, const char *channelName,
                                  const RegionInfo *jpRegion, const GitekiLimits &limits);
bool isBeaconTargetAllowed(const RegionInfo *jpRegion, const meshtastic_Config_LoRaConfig &loraConfig, uint32_t resolvedSlot,
                           float freqOffsetMHz, const GitekiLimits &limits);
int8_t getEffectiveMaxTxPowerDbm(const RegionInfo *jpRegion, float bwKHz, const GitekiLimits &limits);

} // namespace JapanRegulatory
