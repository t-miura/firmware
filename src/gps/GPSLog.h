#pragma once

#include "DebugConfiguration.h"
#include <cstddef>
#include <cstdint>

// GPS_DEBUG=1 enables verbose GNSS diagnostics (probe/ACK byte dumps, pin states, NMEA ages).
// Costs no flash when off. Genuine LOG_WARN anomalies stay unconditional.
#ifndef GPS_DEBUG
#define GPS_DEBUG 0
#endif
#if GPS_DEBUG
#define LOG_DEBUG_GPS(...) LOG_DEBUG(__VA_ARGS__)

// Output needs two characters per byte plus the null terminator.
inline void formatGpsHex(const uint8_t *bytes, std::size_t length, char *output)
{
    static constexpr char digits[] = "0123456789ABCDEF";
    for (std::size_t i = 0; i < length; ++i) {
        output[2 * i] = digits[bytes[i] >> 4];
        output[2 * i + 1] = digits[bytes[i] & 0x0F];
    }
    output[2 * length] = '\0';
}
#else
#define LOG_DEBUG_GPS(...) ((void)0)
#endif
