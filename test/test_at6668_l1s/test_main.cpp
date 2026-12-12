// Pins the AT6668 $QZQSM NMEA line parser and u-blox RXM-SFRBX packet
// synthesis against four real URANUS6 V6.3.8.0 hardware captures across all
// three L1S preambles (0x53, 0x9A, 0xC6). Guards against regressions in NMEA
// checksum verification, 252-to-250-bit unpacking (trailing 2 pad bits),
// CRC-24Q bit alignment, satellite ID mapping, and UBX word byte reversal /
// Fletcher checksums expected by QzssDcr.

#include "TestUtil.h"
#include "gps/At6668L1sCodec.h"
#include "gps/QzssReportId.h"
#include <Arduino.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using At6668L1sCodec::buildSfrbxPacket;
using At6668L1sCodec::mapSatIdToSvId;
using At6668L1sCodec::parseQzqsmLine;
using At6668L1sCodec::ParseResult;

namespace
{
uint32_t getBits(const uint8_t *frame, unsigned startBit, unsigned count)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < count; ++i) {
        const unsigned bit = startBit + i;
        value = (value << 1) | ((frame[bit >> 3] >> (7 - (bit & 7))) & 1u);
    }
    return value;
}

uint32_t crc24q(const uint8_t *frame)
{
    uint32_t crc = 0;
    for (unsigned i = 0; i < 226; ++i) {
        const unsigned bit = (frame[i >> 3] >> (7 - (i & 7))) & 1u;
        const unsigned top = (crc >> 23) & 1u;
        crc = (crc << 1) & 0xFFFFFFu;
        if (top ^ bit)
            crc ^= 0x864CFBu;
    }
    return crc;
}

void formatQzqsmWithChecksum(char *out, size_t outSize, unsigned satId, const char *hex63)
{
    char body[128];
    std::snprintf(body, sizeof(body), "QZQSM,%u,%s", satId, hex63);
    unsigned cs = 0;
    for (const char *p = body; *p; ++p)
        cs ^= static_cast<unsigned char>(*p);
    std::snprintf(out, outSize, "$%s*%02X", body, cs);
}
} // namespace

void test_qzqsm_heartbeat_and_rejects()
{
    unsigned satId = 99;
    uint8_t frame[32] = {};

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::NotQzqsm),
                            static_cast<uint8_t>(parseQzqsmLine("$GNGGA,123519,4807.038,N*00", satId, frame)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::Heartbeat),
                            static_cast<uint8_t>(parseQzqsmLine("$QZQSM,,*44", satId, frame)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::Heartbeat),
                            static_cast<uint8_t>(parseQzqsmLine("$QZQSM,*68", satId, frame)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::InvalidFormat),
                            static_cast<uint8_t>(parseQzqsmLine("$QZQSM,,*44X", satId, frame)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::InvalidChecksum),
                            static_cast<uint8_t>(parseQzqsmLine("$QZQSM,,*45", satId, frame)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::InvalidChecksum),
                            static_cast<uint8_t>(parseQzqsmLine("$QZQSM,,", satId, frame)));

    char shortLine[128];
    formatQzqsmWithChecksum(shortLine, sizeof(shortLine), 56,
                            "53AD1E2DA10002D9D2050400000000000000000000000000000000115D5B08"); // 62 chars
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::InvalidFormat),
                            static_cast<uint8_t>(parseQzqsmLine(shortLine, satId, frame)));

    char badHexLine[128];
    formatQzqsmWithChecksum(badHexLine, sizeof(badHexLine), 56,
                            "53AD1E2DA10002D9D2050400000000000000000000000000000000115D5B08G");
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::InvalidFormat),
                            static_cast<uint8_t>(parseQzqsmLine(badHexLine, satId, frame)));
}

void test_qzqsm_vectors_crc24q()
{
    struct Vector {
        unsigned satId;
        uint8_t preamble;
        const char *hex63;
    };
    static const Vector vectors[] = {
        {61, 0x9A, "9AAD1E2DA10002D9D205040000000000000000000000000000000010C610B24"},
        {56, 0xC6, "C6AD162DA100035C00005B3A2D32300A6A011C0000000000000000112731960"},
        {56, 0x53, "53AD1E2DA10002D9D2050400000000000000000000000000000000115D5B08C"},
        {56, 0x9A, "9AADF62DD1800283F2507F8A101942082841AA08AD41182823500011A25A028"},
    };

    uint64_t reportIds[4] = {};
    for (unsigned idx = 0; idx < 4; ++idx) {
        char line[128];
        formatQzqsmWithChecksum(line, sizeof(line), vectors[idx].satId, vectors[idx].hex63);

        unsigned satId = 0;
        uint8_t frame[32] = {};
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::Frame),
                                static_cast<uint8_t>(parseQzqsmLine(line, satId, frame)));
        TEST_ASSERT_EQUAL_UINT32(vectors[idx].satId, satId);
        TEST_ASSERT_EQUAL_HEX8(vectors[idx].preamble, frame[0]);
        TEST_ASSERT_EQUAL_UINT32(43, getBits(frame, 8, 6));
        TEST_ASSERT_EQUAL_HEX32(crc24q(frame), getBits(frame, 226, 24));
        TEST_ASSERT_EQUAL_HEX8(0, frame[31] & 0x3Fu);
        reportIds[idx] = QzssDcr::reportId(frame);
    }

    // Vectors 0 (sat 61, preamble 0x9A) and 2 (sat 56, preamble 0x53) carry the same report.
    TEST_ASSERT_TRUE(reportIds[0] == reportIds[2]);
    TEST_ASSERT_TRUE(reportIds[0] != reportIds[1]);
    TEST_ASSERT_TRUE(reportIds[0] != reportIds[3]);
}

void test_sfrbx_synthesis_roundtrip()
{
    TEST_ASSERT_EQUAL_UINT8(10, mapSatIdToSvId(0));
    TEST_ASSERT_EQUAL_UINT8(1, mapSatIdToSvId(1));
    TEST_ASSERT_EQUAL_UINT8(10, mapSatIdToSvId(10));
    TEST_ASSERT_EQUAL_UINT8(0, mapSatIdToSvId(54));
    TEST_ASSERT_EQUAL_UINT8(1, mapSatIdToSvId(55));
    TEST_ASSERT_EQUAL_UINT8(2, mapSatIdToSvId(56));
    TEST_ASSERT_EQUAL_UINT8(7, mapSatIdToSvId(61));
    TEST_ASSERT_EQUAL_UINT8(10, mapSatIdToSvId(64));
    TEST_ASSERT_EQUAL_UINT8(0, mapSatIdToSvId(65));
    TEST_ASSERT_EQUAL_UINT8(1, mapSatIdToSvId(183));
    TEST_ASSERT_EQUAL_UINT8(10, mapSatIdToSvId(192));
    TEST_ASSERT_EQUAL_UINT8(1, mapSatIdToSvId(193));
    TEST_ASSERT_EQUAL_UINT8(10, mapSatIdToSvId(202));
    TEST_ASSERT_EQUAL_UINT8(0, mapSatIdToSvId(203));

    char line[128];
    formatQzqsmWithChecksum(line, sizeof(line), 61, "9AAD1E2DA10002D9D205040000000000000000000000000000000010C610B24");
    unsigned satId = 0;
    uint8_t frame[32] = {};
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ParseResult::Frame), static_cast<uint8_t>(parseQzqsmLine(line, satId, frame)));

    uint8_t pkt[48] = {};
    TEST_ASSERT_FALSE(buildSfrbxPacket(65, frame, pkt));
    TEST_ASSERT_TRUE(buildSfrbxPacket(satId, frame, pkt));

    TEST_ASSERT_EQUAL_HEX8(0xB5, pkt[0]);
    TEST_ASSERT_EQUAL_HEX8(0x62, pkt[1]);
    TEST_ASSERT_EQUAL_HEX8(0x02, pkt[2]);
    TEST_ASSERT_EQUAL_HEX8(0x13, pkt[3]);
    TEST_ASSERT_EQUAL_UINT8(40, pkt[4]);
    TEST_ASSERT_EQUAL_UINT8(0, pkt[5]);
    TEST_ASSERT_EQUAL_UINT8(5, pkt[6]);  // gnssId = QZSS
    TEST_ASSERT_EQUAL_UINT8(7, pkt[7]);  // svId for sat 61 (PRN 189)
    TEST_ASSERT_EQUAL_UINT8(1, pkt[8]);  // sigId = L1S
    TEST_ASSERT_EQUAL_UINT8(8, pkt[10]); // numWords = 8

    // Verify UBX Fletcher checksum.
    uint8_t a = 0;
    uint8_t b = 0;
    for (unsigned i = 2; i < 46; ++i) {
        a = static_cast<uint8_t>(a + pkt[i]);
        b = static_cast<uint8_t>(b + a);
    }
    TEST_ASSERT_EQUAL_HEX8(a, pkt[46]);
    TEST_ASSERT_EQUAL_HEX8(b, pkt[47]);

    // Reverse 4-byte LE words back out of RXM-SFRBX payload (mirroring QzssDcr::publishFrame).
    uint8_t recovered[32] = {};
    for (unsigned w = 0; w < 8; ++w) {
        const unsigned off = 14 + w * 4;
        recovered[w * 4] = pkt[off + 3];
        recovered[w * 4 + 1] = pkt[off + 2];
        recovered[w * 4 + 2] = pkt[off + 1];
        recovered[w * 4 + 3] = pkt[off];
    }
    TEST_ASSERT_EQUAL_UINT8_ARRAY(frame, recovered, 32);
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_qzqsm_heartbeat_and_rejects);
    RUN_TEST(test_qzqsm_vectors_crc24q);
    RUN_TEST(test_sfrbx_synthesis_roundtrip);
    std::exit(UNITY_END());
}

void loop() {}
