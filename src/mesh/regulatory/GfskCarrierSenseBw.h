#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

inline constexpr float UNIT_CHANNEL_BW_KHZ = 200.0f;
inline constexpr float ARIB_T108_BAND_START_MHZ = 920.5f;
inline constexpr float ARIB_T108_BAND_END_MHZ = 923.5f;
inline constexpr float ARIB_T108_UNIT_BW_MHZ = 0.2f;
inline constexpr uint8_t ARIB_T108_TOTAL_UNITS = 15; // ARIB STD-T108 unit channels 24..38 (920.5-923.5 MHz)

// ARIB STD-T108 §3.4.2(4): carrier-sense bandwidth must cover (200 * n) kHz for the bonded unit channels.
constexpr float computeBondedCarrierSenseBwKHz(float loraBwKHz)
{
    if (loraBwKHz <= 0.0f) {
        return UNIT_CHANNEL_BW_KHZ;
    }
    const uint32_t numUnits = static_cast<uint32_t>((loraBwKHz / UNIT_CHANNEL_BW_KHZ) * (1.0f - 1e-6f)) + 1;
    return static_cast<float>(numUnits) * UNIT_CHANNEL_BW_KHZ;
}

struct AribCarrierSenseWindow {
    bool valid;
    uint8_t firstUnit;   // 0-based index from 920.5 MHz (ARIB unit channel = 24 + firstUnit)
    uint8_t numUnits;    // Contiguous 200 kHz unit channels overlapped by [txCenter - bw/2, txCenter + bw/2]
    float centerFreqMHz; // Center of the contiguous ARIB unit-channel block to sense in G/FSK mode
    float senseBwKHz;    // 200.0f * numUnits
};

// Map an arbitrary LoRa emission onto the ARIB STD-T108 §3.2.3 200 kHz unit-channel grid (920.5-923.5 MHz).
inline AribCarrierSenseWindow computeAribCarrierSenseWindow(float txCenterMHz, float loraBwKHz, uint8_t maxUnits = 2)
{
    if (!std::isfinite(txCenterMHz) || !std::isfinite(loraBwKHz) || txCenterMHz <= 0.0f || loraBwKHz <= 0.0f || maxUnits == 0) {
        return {false, 0, 0, 0.0f, 0.0f};
    }
    constexpr double kBandStart = 920.5;
    constexpr double kBandEnd = 923.5;
    constexpr double kUnitMHz = 0.2;
    constexpr double kEdgeEpsMHz = 2e-4; // 200 Hz tolerance (>3 float ULPs at 923 MHz)

    const double halfBwMHz = (static_cast<double>(loraBwKHz) / 1000.0) * 0.5;
    const double lowEdge = static_cast<double>(txCenterMHz) - halfBwMHz;
    const double highEdge = static_cast<double>(txCenterMHz) + halfBwMHz;
    if (lowEdge < kBandStart - kEdgeEpsMHz || highEdge > kBandEnd + kEdgeEpsMHz) {
        return {false, 0, 0, 0.0f, 0.0f};
    }

    int firstIdx = static_cast<int>(std::floor((lowEdge - kBandStart + kEdgeEpsMHz) / kUnitMHz));
    int lastIdx = static_cast<int>(std::floor((highEdge - kBandStart - kEdgeEpsMHz) / kUnitMHz));
    if (firstIdx < 0)
        firstIdx = 0;
    if (lastIdx < firstIdx)
        lastIdx = firstIdx;
    if (lastIdx >= static_cast<int>(ARIB_T108_TOTAL_UNITS)) {
        return {false, 0, 0, 0.0f, 0.0f};
    }

    const uint8_t numUnits = static_cast<uint8_t>(lastIdx - firstIdx + 1);
    const float centerMHz = static_cast<float>(kBandStart + 0.1 * static_cast<double>(firstIdx + lastIdx + 1));
    const float senseBwKHz = static_cast<float>(numUnits) * UNIT_CHANNEL_BW_KHZ;
    if (numUnits > maxUnits) {
        return {false, static_cast<uint8_t>(firstIdx), numUnits, centerMHz, senseBwKHz};
    }
    return {true, static_cast<uint8_t>(firstIdx), numUnits, centerMHz, senseBwKHz};
}

struct GfskRxBwSelection {
    float selectedKHz;     // Value programmed (DSB kHz for SX126x/LR11x0/LR2021/SX128x; SSB kHz for SX127x)
    float effectiveDscKHz; // Effective double-sideband RX filter width in kHz
    uint8_t regValue;      // Chip-specific ModulationParams / RegRxBw register value
    bool clamped;          // true if required BW exceeded chip maximum
};

namespace detail
{

struct GfskRxBwEntry {
    float bwKHz;
    uint8_t regValue;
};

inline constexpr float kGfskBwEpsilonKHz = 1e-3f;

template <size_t N> constexpr GfskRxBwSelection selectDsbRxBw(const GfskRxBwEntry (&table)[N], float targetDscBwKHz)
{
    for (size_t i = 0; i < N; ++i) {
        if (table[i].bwKHz + kGfskBwEpsilonKHz >= targetDscBwKHz) {
            return {table[i].bwKHz, table[i].bwKHz, table[i].regValue, false};
        }
    }
    const auto &maxEntry = table[N - 1];
    return {maxEntry.bwKHz, maxEntry.bwKHz, maxEntry.regValue, true};
}

template <size_t N> constexpr GfskRxBwSelection selectSsbRxBw(const GfskRxBwEntry (&table)[N], float targetDscBwKHz)
{
    const float targetSsbKHz = targetDscBwKHz * 0.5f;
    for (size_t i = 0; i < N; ++i) {
        if (table[i].bwKHz + kGfskBwEpsilonKHz >= targetSsbKHz) {
            return {table[i].bwKHz, table[i].bwKHz * 2.0f, table[i].regValue, false};
        }
    }
    const auto &maxEntry = table[N - 1];
    return {maxEntry.bwKHz, maxEntry.bwKHz * 2.0f, maxEntry.regValue, true};
}

// SX126x & LR11x0 share identical DSB RX BW encodings (SX126x_commands.h, LR11x0_commands.h).
inline constexpr GfskRxBwEntry kSx126xLr11x0RxBwTable[] = {
    {4.8f, 0x1F},   {5.8f, 0x17},   {7.3f, 0x0F},   {9.7f, 0x1E},   {11.7f, 0x16},  {14.6f, 0x0E},  {19.5f, 0x1D},
    {23.4f, 0x15},  {29.3f, 0x0D},  {39.0f, 0x1C},  {46.9f, 0x14},  {58.6f, 0x0C},  {78.2f, 0x1B},  {93.8f, 0x13},
    {117.3f, 0x0B}, {156.2f, 0x1A}, {187.2f, 0x12}, {234.3f, 0x0A}, {312.0f, 0x19}, {373.6f, 0x11}, {467.0f, 0x09},
};

// LR2021 DSB RX BW encodings (LR2021_commands.h, LR2021_config.cpp).
inline constexpr GfskRxBwEntry kLr2021RxBwTable[] = {
    {4.8f, 39},    {5.8f, 215},   {7.4f, 87},    {9.7f, 38},     {12.0f, 30},    {14.9f, 86},    {19.2f, 37},
    {23.1f, 213},  {29.8f, 85},   {38.5f, 36},   {46.3f, 212},   {59.5f, 84},    {76.9f, 35},    {92.6f, 211},
    {119.0f, 83},  {153.8f, 34},  {185.2f, 210}, {238.1f, 82},   {307.7f, 33},   {370.4f, 209},  {476.2f, 81},
    {555.6f, 216}, {666.7f, 152}, {769.2f, 24},  {1111.0f, 200}, {2222.0f, 192}, {2666.0f, 128}, {3076.0f, 0},
};

// SX127x RegRxBw SSB encodings (SX127x.h); effective DSB = 2 * selectedKHz.
inline constexpr GfskRxBwEntry kSx127xRxBwSsbTable[] = {
    {2.6f, 0x17},  {3.1f, 0x0F},  {3.9f, 0x07},   {5.2f, 0x16},   {6.3f, 0x0E},   {7.8f, 0x06},   {10.4f, 0x15},
    {12.5f, 0x0D}, {15.6f, 0x05}, {20.8f, 0x14},  {25.0f, 0x0C},  {31.3f, 0x04},  {41.7f, 0x13},  {50.0f, 0x0B},
    {62.5f, 0x03}, {83.3f, 0x12}, {100.0f, 0x0A}, {125.0f, 0x02}, {167.0f, 0x11}, {200.0f, 0x09}, {250.0f, 0x01},
};

// SX128x coupled bit-rate / DSB RX BW encodings (SX128x.h).
inline constexpr GfskRxBwEntry kSx128xBrBwTable[] = {
    {300.0f, 0xEF},  // RADIOLIB_SX128X_BLE_GFSK_BR_0_125_BW_0_3
    {600.0f, 0xCE},  // RADIOLIB_SX128X_BLE_GFSK_BR_0_250_BW_0_6
    {1200.0f, 0xB1}, // RADIOLIB_SX128X_BLE_GFSK_BR_0_400_BW_1_2
    {2400.0f, 0x70}, // RADIOLIB_SX128X_BLE_GFSK_BR_0_800_BW_2_4
};

} // namespace detail

constexpr GfskRxBwSelection selectSx126xGfskRxBw(float targetDscBwKHz)
{
    return detail::selectDsbRxBw(detail::kSx126xLr11x0RxBwTable, targetDscBwKHz);
}

constexpr GfskRxBwSelection selectLr11x0GfskRxBw(float targetDscBwKHz)
{
    return detail::selectDsbRxBw(detail::kSx126xLr11x0RxBwTable, targetDscBwKHz);
}

constexpr GfskRxBwSelection selectLr2021GfskRxBw(float targetDscBwKHz)
{
    return detail::selectDsbRxBw(detail::kLr2021RxBwTable, targetDscBwKHz);
}

constexpr GfskRxBwSelection selectSx127xFskRxBwSsb(float targetDscBwKHz)
{
    return detail::selectSsbRxBw(detail::kSx127xRxBwSsbTable, targetDscBwKHz);
}

constexpr GfskRxBwSelection selectSx128xGfskBrBw(float targetDscBwKHz)
{
    return detail::selectDsbRxBw(detail::kSx128xBrBwTable, targetDscBwKHz);
}
