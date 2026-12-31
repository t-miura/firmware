#include "JapanRegulatory.h"
#include "GfskCarrierSenseBw.h"
#include "JapanTxHook.h"
#include <cmath>

namespace JapanRegulatory
{

#ifdef PIO_UNIT_TESTING
namespace
{
bool gTestLimitsOverrideActive = false;
GitekiLimits gTestLimitsOverrideValue = getCompileTimeGitekiLimits();
} // namespace

bool isTestGitekiLimitsOverrideActive()
{
    return gTestLimitsOverrideActive;
}

GitekiLimits getTestGitekiLimitsOverrideValue()
{
    return gTestLimitsOverrideValue;
}

void setTestGitekiLimits(const GitekiLimits &limits)
{
    gTestLimitsOverrideValue = limits;
    gTestLimitsOverrideActive = true;
}

void clearTestGitekiLimits()
{
    gTestLimitsOverrideActive = false;
    gTestLimitsOverrideValue = getCompileTimeGitekiLimits();
}
#endif

GitekiLimits getGitekiLimits()
{
#ifdef PIO_UNIT_TESTING
    if (gTestLimitsOverrideActive)
        return gTestLimitsOverrideValue;
#endif
    return getCompileTimeGitekiLimits();
}

uint32_t bwToAllowedBit(float bwKHz)
{
    if (std::fabs(bwKHz - 62.5f) <= 0.5f)
        return JP_BW_BIT_62_5;
    if (std::fabs(bwKHz - 125.0f) <= 0.5f)
        return JP_BW_BIT_125;
    if (std::fabs(bwKHz - 250.0f) <= 0.5f)
        return JP_BW_BIT_250;
    if (std::fabs(bwKHz - 500.0f) <= 0.5f)
        return JP_BW_BIT_500;
    return 0u;
}

uint32_t getBondedUnitChannels(float bwKHz)
{
    if (!std::isfinite(bwKHz) || bwKHz <= 0.0f)
        return 0;
    return static_cast<uint32_t>(((bwKHz / 1000.0f) / kUnitChannelMHz) * (1.0f - 1e-6f)) + 1;
}

bool isBandwidthAllowed(float bwKHz, const GitekiLimits &limits)
{
    if (!std::isfinite(bwKHz) || bwKHz <= 0.0f)
        return false;
    const uint32_t units = getBondedUnitChannels(bwKHz);
    if (units < 1 || units > JP_MAX_ARIB_UNIT_CHANNELS)
        return false;
    if (limits.maxBondedUnits > 0 && units > limits.maxBondedUnits)
        return false;
    if (limits.allowedUnitMask != 0u && (limits.allowedUnitMask & (1u << (units - 1))) == 0u)
        return false;
    if (limits.allowedBwMask != 0u && (limits.allowedBwMask & bwToAllowedBit(bwKHz)) == 0u)
        return false;
    if (limits.bwMinKHz > 0.0f && bwKHz < limits.bwMinKHz - 0.1f)
        return false;
    if (limits.bwMaxKHz > 0.0f && bwKHz > limits.bwMaxKHz + 0.1f)
        return false;
    return true;
}

bool isFrequencyRangeAllowed(float centerFreqMHz, float bwKHz, const GitekiLimits &limits, float bandSplitMHz)
{
    if (!std::isfinite(centerFreqMHz) || !std::isfinite(bwKHz) || centerFreqMHz <= 0.0f || bwKHz <= 0.0f)
        return false;
    if (!std::isfinite(limits.freqMinMHz) || !std::isfinite(limits.freqMaxMHz) || limits.freqMaxMHz <= limits.freqMinMHz)
        return false;

    const float bwMHz = bwKHz / 1000.0f;
    const float halfBwMHz = bwMHz * 0.5f;
    const float lowEdge = centerFreqMHz - halfBwMHz;
    const float highEdge = centerFreqMHz + halfBwMHz;

    if (lowEdge < limits.freqMinMHz - kFreqEps || highEdge > limits.freqMaxMHz + kFreqEps)
        return false;

    if (bandSplitMHz > 0.0f && lowEdge < bandSplitMHz - kFreqEps && highEdge > bandSplitMHz + kFreqEps)
        return false;

    // Enforce ARIB 200 kHz contiguous unit-channel containment matching RegionInfo::getSlotPlan().
    const uint32_t numUnits = getBondedUnitChannels(bwKHz);
    if (numUnits == 0)
        return false;
    const float uStartFloat = std::floor((lowEdge - kBandStartMHz + kFreqEps) / kUnitChannelMHz);
    if (uStartFloat < 0.0f)
        return false;

    const float unitStartFreq = kBandStartMHz + uStartFloat * kUnitChannelMHz;
    const float unitEndFreq = unitStartFreq + static_cast<float>(numUnits) * kUnitChannelMHz;
    if (lowEdge < unitStartFreq - kFreqEps || highEdge > unitEndFreq + kFreqEps)
        return false;

    return true;
}

bool isBandwidthAllowedForDevice(const RegionInfo *jpRegion, float bwKHz, const GitekiLimits &limits)
{
    if (!jpRegion || jpRegion->code != meshtastic_Config_LoRaConfig_RegionCode_JP)
        return bwKHz > 0.0f;
    if (!isBandwidthAllowed(bwKHz, limits))
        return false;
    const RegionInfo::SlotPlan plan = jpRegion->getSlotPlan(bwKHz);
    for (uint32_t i = 0; i < plan.count; i++) {
        if (isFrequencyRangeAllowed(plan.centerFreq(i), bwKHz, limits, jpRegion->bandSplitMHz))
            return true;
    }
    return false;
}

bool isPresetAllowedForDevice(const RegionInfo *jpRegion, meshtastic_Config_LoRaConfig_ModemPreset preset,
                              const GitekiLimits &limits)
{
    if (!jpRegion)
        return false;
    if (!jpRegion->supportsPreset(preset))
        return false;
    if (jpRegion->code != meshtastic_Config_LoRaConfig_RegionCode_JP)
        return true;

    const float bwKHz = modemPresetToBwKHz(preset, jpRegion->wideLora);
    return isBandwidthAllowedForDevice(jpRegion, bwKHz, limits);
}

meshtastic_Config_LoRaConfig_ModemPreset getFallbackPresetForDevice(const RegionInfo *jpRegion, const GitekiLimits &limits)
{
    if (!jpRegion)
        return meshtastic_Config_LoRaConfig_ModemPreset_LITE_FAST;

    const meshtastic_Config_LoRaConfig_ModemPreset defPreset = jpRegion->getDefaultPreset();
    if (isPresetAllowedForDevice(jpRegion, defPreset, limits))
        return defPreset;

    const meshtastic_Config_LoRaConfig_ModemPreset *presets = jpRegion->getAvailablePresets();
    for (size_t i = 0; presets[i] != MODEM_PRESET_END; i++) {
        if (isPresetAllowedForDevice(jpRegion, presets[i], limits))
            return presets[i];
    }
    return defPreset;
}

uint32_t getFallbackSlotForDevice(const meshtastic_Config_LoRaConfig &loraConfig, const char *channelName,
                                  const RegionInfo *jpRegion, const GitekiLimits &limits)
{
    if (!jpRegion || jpRegion->code != meshtastic_Config_LoRaConfig_RegionCode_JP)
        return 0;

    meshtastic_Config_LoRaConfig unpinned = loraConfig;
    unpinned.channel_num = 0;
    const uint32_t derivedSlot = RadioInterface::resolveFrequencySlot(unpinned, channelName);
    const float bwKHz = unpinned.use_preset ? modemPresetToBwKHz(unpinned.modem_preset, jpRegion->wideLora)
                                            : clampBandwidthKHz(bwCodeToKHz(unpinned.bandwidth));
    const RegionInfo::SlotPlan plan = jpRegion->getSlotPlan(bwKHz);
    if (derivedSlot >= 1 && derivedSlot <= plan.count &&
        isFrequencyRangeAllowed(plan.centerFreq(derivedSlot - 1), bwKHz, limits, jpRegion->bandSplitMHz)) {
        return 0;
    }

    for (uint32_t i = 0; i < plan.count; i++) {
        if (isFrequencyRangeAllowed(plan.centerFreq(i), bwKHz, limits, jpRegion->bandSplitMHz))
            return i + 1;
    }
    return 0;
}

bool isBeaconTargetAllowed(const RegionInfo *jpRegion, const meshtastic_Config_LoRaConfig &loraConfig, uint32_t resolvedSlot,
                           float freqOffsetMHz, const GitekiLimits &limits)
{
    if (!jpRegion || jpRegion->code != meshtastic_Config_LoRaConfig_RegionCode_JP)
        return true;

    float bwKHz = 0.0f;
    if (loraConfig.use_preset) {
        if (!isPresetAllowedForDevice(jpRegion, loraConfig.modem_preset, limits))
            return false;
        bwKHz = modemPresetToBwKHz(loraConfig.modem_preset, jpRegion->wideLora);
    } else {
        bwKHz = clampBandwidthKHz(bwCodeToKHz(loraConfig.bandwidth));
        if (bwKHz > JapanTxHook::MAX_TX_BW_KHZ + 0.1f)
            return false;
        if (!isBandwidthAllowedForDevice(jpRegion, bwKHz, limits))
            return false;
        const uint8_t sf = clampSpreadFactor(loraConfig.spread_factor);
        const uint8_t cr = clampCodingRate(loraConfig.coding_rate);
        if (RadioInterface::calculateLoRaAirtimeMs(bwKHz, sf, cr, MAX_LORA_PAYLOAD_LEN) >
            JapanTxHook::getMaxTxDurationMs(jpRegion->code))
            return false;
    }

    const RegionInfo::SlotPlan plan = jpRegion->getSlotPlan(bwKHz);
    if (resolvedSlot < 1 || resolvedSlot > plan.count)
        return false;
    const float targetCenter = plan.centerFreq(resolvedSlot - 1) + freqOffsetMHz;
    if (!computeAribCarrierSenseWindow(targetCenter, bwKHz, JapanTxHook::MAX_CARRIER_SENSE_UNITS).valid)
        return false;
    return isFrequencyRangeAllowed(targetCenter, bwKHz, limits, jpRegion->bandSplitMHz);
}

int8_t getEffectiveMaxTxPowerDbm(const RegionInfo *jpRegion, float bwKHz, const GitekiLimits &limits)
{
    if (!jpRegion)
        return 0;
    if (jpRegion->code != meshtastic_Config_LoRaConfig_RegionCode_JP)
        return static_cast<int8_t>(jpRegion->powerLimit);

    int32_t cap = (jpRegion->powerLimit > 0) ? jpRegion->powerLimit : 13;
    if (limits.maxTxPowerDbm >= 0 && limits.maxTxPowerDbm < cap)
        cap = limits.maxTxPowerDbm;

    const uint32_t units = getBondedUnitChannels(bwKHz);
    int16_t unitCap = -1;
    if (units == 1)
        unitCap = limits.maxTxPower1UnitDbm;
    else if (units == 2)
        unitCap = limits.maxTxPower2UnitDbm;
    else if (units == 3)
        unitCap = limits.maxTxPower3UnitDbm;
    if (unitCap >= 0 && unitCap < cap)
        cap = unitCap;

    if (cap < 0)
        cap = 0;
    if (cap > 127)
        cap = 127;
    return static_cast<int8_t>(cap);
}

} // namespace JapanRegulatory
