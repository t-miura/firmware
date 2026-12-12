#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace At6668L1sCodec
{

enum class ParseResult : uint8_t {
    NotQzqsm,
    InvalidChecksum,
    InvalidFormat,
    Heartbeat,
    Frame,
};

inline int hexVal(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

// Parse one stripped NMEA line (without trailing CR/LF).
// 63 hex digits carry 252 bits: 250-bit L1S frame MSB-first + 2 trailing pad bits.
inline ParseResult parseQzqsmLine(const char *text, unsigned &satId, uint8_t frame[32])
{
    if (!text || std::strncmp(text, "$QZQSM", 6) != 0)
        return ParseResult::NotQzqsm;

    const char *star = std::strrchr(text, '*');
    if (!star || hexVal(star[1]) < 0 || hexVal(star[2]) < 0)
        return ParseResult::InvalidChecksum;
    if (star[3] != '\0')
        return ParseResult::InvalidFormat;

    unsigned cs = 0;
    for (const char *p = text + 1; p < star; ++p)
        cs ^= static_cast<unsigned char>(*p);
    if (cs != static_cast<unsigned>(hexVal(star[1]) * 16 + hexVal(star[2])))
        return ParseResult::InvalidChecksum;

    const char *comma1 = std::strchr(text, ',');
    if (!comma1 || comma1 >= star)
        return ParseResult::InvalidFormat;
    if (comma1 + 1 == star)
        return ParseResult::Heartbeat;
    const char *comma2 = std::strchr(comma1 + 1, ',');
    if (!comma2 || comma2 >= star)
        return ParseResult::InvalidFormat;
    if (comma2 == comma1 + 1 || comma2 + 1 == star)
        return ParseResult::Heartbeat;

    char *endSat = nullptr;
    unsigned long parsedSat = std::strtoul(comma1 + 1, &endSat, 10);
    if (!endSat || endSat != comma2)
        return ParseResult::InvalidFormat;

    const size_t hexLen = static_cast<size_t>(star - (comma2 + 1));
    if (hexLen != 63)
        return ParseResult::InvalidFormat;

    std::memset(frame, 0, 32);
    const char *hex = comma2 + 1;
    for (unsigned i = 0; i < 63; ++i) {
        int v = hexVal(hex[i]);
        if (v < 0)
            return ParseResult::InvalidFormat;
        const unsigned pos = i * 4;
        for (unsigned b = 0; b < 4; ++b) {
            const unsigned bitPos = pos + b;
            if (bitPos >= 250)
                break;
            if (v & (8 >> b))
                frame[bitPos >> 3] |= static_cast<uint8_t>(1u << (7 - (bitPos & 7)));
        }
    }

    satId = static_cast<unsigned>(parsedSat);
    return ParseResult::Frame;
}

// Map $QZQSM satId (0..10 short SV, 55..64 = L1S PRN 183..192 - 128, or PRN 183..202) to QZSS svId 1..10 (0 = invalid).
inline uint8_t mapSatIdToSvId(unsigned satId)
{
    if (satId <= 10)
        return static_cast<uint8_t>(satId == 0 ? 10 : satId);
    if (satId >= 55 && satId <= 64)
        return static_cast<uint8_t>(satId - 54);
    if (satId >= 183 && satId <= 192)
        return static_cast<uint8_t>(satId - 182);
    if (satId >= 193 && satId <= 202)
        return static_cast<uint8_t>(satId - 192);
    return 0;
}

// Synthesize a 48-byte u-blox RXM-SFRBX packet (gnssId=5, sigId=1, 8 LE words) for QzssDcr.
inline bool buildSfrbxPacket(unsigned satId, const uint8_t frame[32], uint8_t pkt[48])
{
    const uint8_t svId = mapSatIdToSvId(satId);
    if (!svId)
        return false;
    static constexpr uint8_t header[14] = {0xb5, 0x62, 0x02, 0x13, 40, 0, 5, 1, 1, 0, 8, 0, 0, 0};
    std::memcpy(pkt, header, sizeof(header));
    pkt[7] = svId;
    for (unsigned w = 0; w < 8; ++w) {
        for (unsigned i = 0; i < 4; ++i)
            pkt[14 + w * 4 + i] = frame[w * 4 + (3 - i)];
    }
    uint8_t a = 0;
    uint8_t b = 0;
    for (unsigned i = 2; i < 46; ++i) {
        a = static_cast<uint8_t>(a + pkt[i]);
        b = static_cast<uint8_t>(b + a);
    }
    pkt[46] = a;
    pkt[47] = b;
    return true;
}

} // namespace At6668L1sCodec
