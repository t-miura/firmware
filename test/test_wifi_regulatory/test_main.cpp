/*
 * Unit tests for WifiRegulatory::getInfo(), WifiRegulatory::getFallbackCountryCode(),
 * WifiRegulatory::dbmToQuarterDbm(), and WifiRegulatory::resolveMaxTxPowerQuarterDbm()
 * in src/mesh/regulatory/WifiRegulatory.{h,cpp}.
 *
 * Why this behavior is required:
 * - ESP-IDF's esp_wifi_set_country_code() does not lower PHY TX power when multi-PHY-init-data
 *   is disabled, so firmware must map every LoRa RegionCode to both a valid Wi-Fi country code
 *   and a conducted TX power ceiling that respects regional EIRP / PSD limits.
 * - Non-geographic LoRa regions (UNSET, LORA_24, and ITU amateur bands) are not tied to a single
 *   country and must fall back to world-safe ("01", channels 1-11) at the lowest regional TX cap.
 * - Opt-in per-variant TX power caps (WIFI_MAX_TX_POWER_DBM) may only reduce power further; they
 *   must never raise TX power above the active region's regulatory ceiling or pass values outside
 *   ESP-IDF's valid [8, 80] quarter-dBm range.
 *
 * Regressions guarded:
 * - Unmapped or newly added protobuf RegionCode values silently returning null/invalid country
 *   codes or exceeding legal 2.4 GHz TX power limits.
 * - Non-geographic regions (LORA_24, ITU*) inheriting a country-specific channel plan or high TX
 *   cap instead of world-safe mode.
 * - Variant TX power overrides bypassing regional limits or overflowing int8_t quarter-dBm math.
 */

#include "TestUtil.h"
#include "mesh/regulatory/WifiRegulatory.h"
#include <cstdlib>
#include <cstring>
#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

void test_unset_and_non_geographic_regions_map_to_world_safe(void)
{
    const meshtastic_Config_LoRaConfig_RegionCode nonGeo[] = {
        meshtastic_Config_LoRaConfig_RegionCode_UNSET,      meshtastic_Config_LoRaConfig_RegionCode_LORA_24,
        meshtastic_Config_LoRaConfig_RegionCode_ITU1_2M,    meshtastic_Config_LoRaConfig_RegionCode_ITU2_2M,
        meshtastic_Config_LoRaConfig_RegionCode_ITU3_2M,    meshtastic_Config_LoRaConfig_RegionCode_ITU1_70CM,
        meshtastic_Config_LoRaConfig_RegionCode_ITU2_70CM,  meshtastic_Config_LoRaConfig_RegionCode_ITU3_70CM,
        meshtastic_Config_LoRaConfig_RegionCode_ITU2_125CM,
    };

    for (auto region : nonGeo) {
        const auto info = WifiRegulatory::getInfo(region);
        TEST_ASSERT_EQUAL_STRING("01", info.countryCode);
        TEST_ASSERT_EQUAL_UINT8(1, info.startChannel);
        TEST_ASSERT_EQUAL_UINT8(11, info.numChannels);
        TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_UNSET_QDBM, info.maxTxPowerQuarterDbm);
        TEST_ASSERT_TRUE(info.isWorldSafe);
    }
}

void test_unknown_region_enum_falls_back_to_world_safe(void)
{
    // Stay within the enum's representable bit-width so UBSan does not flag the cast itself.
    const auto bogus = static_cast<meshtastic_Config_LoRaConfig_RegionCode>(_meshtastic_Config_LoRaConfig_RegionCode_MAX + 1);
    const auto info = WifiRegulatory::getInfo(bogus);
    TEST_ASSERT_EQUAL_STRING("01", info.countryCode);
    TEST_ASSERT_EQUAL_UINT8(1, info.startChannel);
    TEST_ASSERT_EQUAL_UINT8(11, info.numChannels);
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_UNSET_QDBM, info.maxTxPowerQuarterDbm);
    TEST_ASSERT_TRUE(info.isWorldSafe);
}

void test_all_protobuf_region_codes_return_valid_entries(void)
{
    int8_t lowestRegionalCap = WifiRegulatory::TX_POWER_MAX_QDBM;

    for (int raw = _meshtastic_Config_LoRaConfig_RegionCode_MIN; raw <= _meshtastic_Config_LoRaConfig_RegionCode_MAX; raw++) {
        const auto region = static_cast<meshtastic_Config_LoRaConfig_RegionCode>(raw);
        const auto info = WifiRegulatory::getInfo(region);
        TEST_ASSERT_NOT_NULL(info.countryCode);
        TEST_ASSERT_EQUAL_UINT32(2, strlen(info.countryCode));
        TEST_ASSERT_EQUAL_UINT8(1, info.startChannel);
        TEST_ASSERT_TRUE(info.numChannels == 11 || info.numChannels == 13 || info.numChannels == 14);
        TEST_ASSERT_GREATER_OR_EQUAL_INT8(WifiRegulatory::TX_POWER_MIN_QDBM, info.maxTxPowerQuarterDbm);
        TEST_ASSERT_LESS_OR_EQUAL_INT8(WifiRegulatory::TX_POWER_MAX_QDBM, info.maxTxPowerQuarterDbm);
        if (!info.isWorldSafe && info.maxTxPowerQuarterDbm < lowestRegionalCap) {
            lowestRegionalCap = info.maxTxPowerQuarterDbm;
        }
    }

    // World-safe cap must never exceed the strictest regional cap.
    TEST_ASSERT_LESS_OR_EQUAL_INT8(lowestRegionalCap, WifiRegulatory::TX_POWER_UNSET_QDBM);
}

void test_geographic_region_country_codes_and_caps(void)
{
    struct Expected {
        meshtastic_Config_LoRaConfig_RegionCode region;
        const char *cc;
        uint8_t nchan;
        int8_t maxQdbm;
    };

    const Expected cases[] = {
        {meshtastic_Config_LoRaConfig_RegionCode_US, "US", 11, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_EU_433, "EU", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_EU_868, "EU", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_EU_866, "EU", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_EU_874, "EU", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_EU_917, "EU", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_EU_N_868, "EU", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_CN, "CN", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_JP, "JP", 14, WifiRegulatory::TX_POWER_CAP_10MW_MHZ_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_ANZ, "AU", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_ANZ_433, "AU", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_NZ_865, "NZ", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_KR, "KR", 13, WifiRegulatory::TX_POWER_CAP_10MW_MHZ_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_TW, "TW", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_RU, "RU", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_IN, "IN", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_TH, "TH", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_UA_433, "UA", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_UA_868, "UA", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_MY_433, "MY", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_MY_919, "MY", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_SG_923, "SG", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_PH_433, "PH", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_PH_868, "PH", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_PH_915, "PH", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_KZ_433, "KZ", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_KZ_863, "KZ", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_NP_865, "NP", 13, WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM},
        {meshtastic_Config_LoRaConfig_RegionCode_BR_902, "BR", 13, WifiRegulatory::TX_POWER_CAP_HIGH_QDBM},
    };

    for (const auto &c : cases) {
        const auto info = WifiRegulatory::getInfo(c.region);
        TEST_ASSERT_EQUAL_STRING(c.cc, info.countryCode);
        TEST_ASSERT_EQUAL_UINT8(1, info.startChannel);
        TEST_ASSERT_EQUAL_UINT8(c.nchan, info.numChannels);
        TEST_ASSERT_EQUAL_INT8(c.maxQdbm, info.maxTxPowerQuarterDbm);
        TEST_ASSERT_FALSE(info.isWorldSafe);
    }
}

void test_fallback_country_codes(void)
{
    TEST_ASSERT_EQUAL_STRING("DE", WifiRegulatory::getFallbackCountryCode("EU"));
    TEST_ASSERT_EQUAL_STRING("01", WifiRegulatory::getFallbackCountryCode("RU"));
    TEST_ASSERT_EQUAL_STRING("01", WifiRegulatory::getFallbackCountryCode("JP"));
    TEST_ASSERT_EQUAL_STRING("01", WifiRegulatory::getFallbackCountryCode(nullptr));
}

void test_variant_override_clamped_by_region_and_bounds(void)
{
    // Unset variant cap (0) uses regional cap directly.
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_CAP_10MW_MHZ_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_JP, 0));
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_CAP_HIGH_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_US, 0));

    // Lower opt-in variant cap (13 dBm = 52) reduces TX power in both JP and US.
    TEST_ASSERT_EQUAL_INT8(52, WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_JP, 52));
    TEST_ASSERT_EQUAL_INT8(52, WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_US, 52));

    // Higher opt-in variant cap (20 dBm = 80) is clamped down to JP / EU / UNSET regional limit.
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_CAP_10MW_MHZ_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_JP, 80));
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_CAP_20DBM_EIRP_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_EU_868, 80));
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_UNSET_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_UNSET, 80));

    // Out-of-range variant values clamp to ESP-IDF's valid [8, 80] range; negative treated as unset.
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_MIN_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_US, 1));
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_CAP_HIGH_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_US, 127));
    TEST_ASSERT_EQUAL_INT8(WifiRegulatory::TX_POWER_CAP_10MW_MHZ_QDBM,
                           WifiRegulatory::resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode_JP, -4));
}

void test_dbm_to_quarter_dbm_conversion_and_saturation(void)
{
    TEST_ASSERT_EQUAL_INT8(52, WifiRegulatory::dbmToQuarterDbm(13.0f));
    TEST_ASSERT_EQUAL_INT8(34, WifiRegulatory::dbmToQuarterDbm(8.5f));
    TEST_ASSERT_EQUAL_INT8(68, WifiRegulatory::dbmToQuarterDbm(17.0f));
    TEST_ASSERT_EQUAL_INT8(80, WifiRegulatory::dbmToQuarterDbm(20.0f));
    TEST_ASSERT_EQUAL_INT8(0, WifiRegulatory::dbmToQuarterDbm(0.0f));
    TEST_ASSERT_EQUAL_INT8(0, WifiRegulatory::dbmToQuarterDbm(-5.0f));
    // Oversized macro value saturates at 127 rather than overflowing int8_t negative.
    TEST_ASSERT_EQUAL_INT8(127, WifiRegulatory::dbmToQuarterDbm(35.0f));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();

    RUN_TEST(test_unset_and_non_geographic_regions_map_to_world_safe);
    RUN_TEST(test_unknown_region_enum_falls_back_to_world_safe);
    RUN_TEST(test_all_protobuf_region_codes_return_valid_entries);
    RUN_TEST(test_geographic_region_country_codes_and_caps);
    RUN_TEST(test_fallback_country_codes);
    RUN_TEST(test_variant_override_clamped_by_region_and_bounds);
    RUN_TEST(test_dbm_to_quarter_dbm_conversion_and_saturation);

    exit(UNITY_END());
}

void loop() {}
