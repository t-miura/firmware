#include "configuration.h"

#include "WifiRegulatory.h"

#if HAS_WIFI || defined(ARCH_PORTDUINO)

namespace WifiRegulatory
{

static constexpr Info WORLD_SAFE_INFO = {"01", 1, 11, TX_POWER_UNSET_QDBM, true};

Info getInfo(meshtastic_Config_LoRaConfig_RegionCode region)
{
    switch (region) {
    case meshtastic_Config_LoRaConfig_RegionCode_US:
        return {"US", 1, 11, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_EU_433:
    case meshtastic_Config_LoRaConfig_RegionCode_EU_868:
    case meshtastic_Config_LoRaConfig_RegionCode_EU_866:
    case meshtastic_Config_LoRaConfig_RegionCode_EU_874:
    case meshtastic_Config_LoRaConfig_RegionCode_EU_917:
    case meshtastic_Config_LoRaConfig_RegionCode_EU_N_868:
        return {"EU", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_CN:
        return {"CN", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_JP:
        return {"JP", 1, 14, TX_POWER_CAP_10MW_MHZ_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_ANZ:
    case meshtastic_Config_LoRaConfig_RegionCode_ANZ_433:
        return {"AU", 1, 13, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_NZ_865:
        return {"NZ", 1, 13, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_KR:
        return {"KR", 1, 13, TX_POWER_CAP_10MW_MHZ_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_TW:
        return {"TW", 1, 13, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_RU:
        return {"RU", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_IN:
        return {"IN", 1, 13, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_TH:
        return {"TH", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_UA_433:
    case meshtastic_Config_LoRaConfig_RegionCode_UA_868:
        return {"UA", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_MY_433:
    case meshtastic_Config_LoRaConfig_RegionCode_MY_919:
        return {"MY", 1, 13, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_SG_923:
        return {"SG", 1, 13, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_PH_433:
    case meshtastic_Config_LoRaConfig_RegionCode_PH_868:
    case meshtastic_Config_LoRaConfig_RegionCode_PH_915:
        return {"PH", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_KZ_433:
    case meshtastic_Config_LoRaConfig_RegionCode_KZ_863:
        return {"KZ", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_NP_865:
        return {"NP", 1, 13, TX_POWER_CAP_20DBM_EIRP_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_BR_902:
        return {"BR", 1, 13, TX_POWER_CAP_HIGH_QDBM, false};

    case meshtastic_Config_LoRaConfig_RegionCode_UNSET:
    case meshtastic_Config_LoRaConfig_RegionCode_LORA_24:
    case meshtastic_Config_LoRaConfig_RegionCode_ITU1_2M:
    case meshtastic_Config_LoRaConfig_RegionCode_ITU2_2M:
    case meshtastic_Config_LoRaConfig_RegionCode_ITU3_2M:
    case meshtastic_Config_LoRaConfig_RegionCode_ITU1_70CM:
    case meshtastic_Config_LoRaConfig_RegionCode_ITU2_70CM:
    case meshtastic_Config_LoRaConfig_RegionCode_ITU3_70CM:
    case meshtastic_Config_LoRaConfig_RegionCode_ITU2_125CM:
    default:
        return WORLD_SAFE_INFO;
    }
}

const char *getFallbackCountryCode(const char *countryCode)
{
    if (countryCode && countryCode[0] == 'E' && countryCode[1] == 'U' && countryCode[2] == '\0')
        return "DE";
    return "01";
}

int8_t getVariantMaxTxPowerQuarterDbm()
{
#ifdef WIFI_MAX_TX_POWER_DBM
    return dbmToQuarterDbm(static_cast<float>(WIFI_MAX_TX_POWER_DBM));
#else
    return 0;
#endif
}

int8_t resolveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode region, int8_t variantOverrideQuarterDbm)
{
    int8_t limit = getInfo(region).maxTxPowerQuarterDbm;
    if (variantOverrideQuarterDbm > 0 && variantOverrideQuarterDbm < limit)
        limit = variantOverrideQuarterDbm;
    if (limit < TX_POWER_MIN_QDBM)
        return TX_POWER_MIN_QDBM;
    if (limit > TX_POWER_MAX_QDBM)
        return TX_POWER_MAX_QDBM;
    return limit;
}

int8_t getEffectiveMaxTxPowerQuarterDbm(meshtastic_Config_LoRaConfig_RegionCode region)
{
    return resolveMaxTxPowerQuarterDbm(region, getVariantMaxTxPowerQuarterDbm());
}

} // namespace WifiRegulatory

#endif // HAS_WIFI || defined(ARCH_PORTDUINO)
