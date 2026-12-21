#pragma once

#include "configuration.h"
#include "mesh/generated/meshtastic/config.pb.h"
#include <cstdint>

namespace WifiRegulatory
{

// Conducted Wi-Fi TX power ceilings in 0.25 dBm steps (ESP-IDF esp_wifi_set_max_tx_power units).
// Centralized here so regional ceilings are easy to adjust if regulatory policy changes.
constexpr int8_t TX_POWER_MIN_QDBM = 8;             // 2.0 dBm (ESP-IDF minimum)
constexpr int8_t TX_POWER_MAX_QDBM = 80;            // 20.0 dBm (ESP32 PHY maximum)
constexpr int8_t TX_POWER_CAP_20DBM_EIRP_QDBM = 68; // 17.0 dBm (16.5 dBm ESP32 step; ~3.5 dBi antenna margin)
constexpr int8_t TX_POWER_CAP_10MW_MHZ_QDBM = 68;   // 17.0 dBm (keeps 802.11b PSD <= 10 mW/MHz for JP/KR)
constexpr int8_t TX_POWER_CAP_HIGH_QDBM = 80;       // 20.0 dBm (regions >= 23 dBm EIRP without 10 mW/MHz PSD cap)
constexpr int8_t TX_POWER_UNSET_QDBM = TX_POWER_CAP_20DBM_EIRP_QDBM;

struct Info {
    const char *countryCode;     // 2-char ISO 3166-1 alpha-2, "EU", or "01" (world safe)
    uint8_t startChannel;        // First 2.4 GHz channel
    uint8_t numChannels;         // Allowed 2.4 GHz channel count
    int8_t maxTxPowerQuarterDbm; // Regulatory conducted ceiling in 0.25 dBm steps
    bool isWorldSafe;            // True for UNSET and non-geographic regions (LORA_24, ITU*)
};

constexpr int8_t dbmToQuarterDbm(float dbm)
{
    if (dbm <= 0.0f)
        return 0;
    const float q = dbm * 4.0f + 0.5f;
    return (q > 127.0f) ? 127 : static_cast<int8_t>(q);
}

#if HAS_WIFI || defined(ARCH_PORTDUINO)
Info getInfo(meshtastic_Config_LoRaConfig_RegionCode region);

// Fallback ISO code if an older Wi-Fi SDK rejects a country code (e.g., "EU" -> "DE", others -> "01").
const char *getFallbackCountryCode(const char *countryCode);

// Returns opt-in variant cap in 0.25 dBm steps (from WIFI_MAX_TX_POWER_DBM), or 0 when unset.
int8_t getVariantMaxTxPowerQuarterDbm();

// Resolves final conducted TX power cap: min(regionCap, variantCap) clamped to [TX_POWER_MIN_QDBM, TX_POWER_MAX_QDBM].
int8_t resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode region, int8_t variantOverrideQuarterDbm);

int8_t getEffectiveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode region);
#endif

} // namespace WifiRegulatory
