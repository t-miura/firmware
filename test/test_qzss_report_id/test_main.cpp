// Satellite repeats must retain the same internal ID when the satellite
// designation changes. LoRa peers must derive their shared hash from the
// ordered chat parts alone, including when restoring a chat with an old ID
// suffix. Changing the text, order or part boundaries must change that hash.

#include "TestUtil.h"
#include "gps/QzssReportId.h"
#include <Arduino.h>
#include <cstdlib>

using QzssDcr::ChatHash;
using QzssDcr::ChatPart;
using QzssDcr::parseChatPart;
using QzssDcr::reportId;

void test_mt43_hash_ignores_framing_and_keeps_alert_fields()
{
    uint8_t frame[32] = {};
    frame[1] = 43 << 2;
    frame[3] = 0xa5;
    frame[27] = 0x50;
    const uint64_t id = reportId(frame);
    TEST_ASSERT_TRUE(id == 0x1b9956addbe6ULL);
    frame[0] = 0x9a;
    frame[27] |= 0x0f;
    frame[31] = 0xc0;
    TEST_ASSERT_TRUE(id == reportId(frame));
    frame[1] ^= 1;
    TEST_ASSERT_TRUE(id != reportId(frame));
}

void test_mt44_hash_ignores_satellite_designation()
{
    uint8_t frame[32] = {};
    frame[1] = 44 << 2;
    frame[3] = 0xa5;
    frame[27] = 0x50;
    const uint64_t id = reportId(frame);
    TEST_ASSERT_TRUE(id == 0x4eaf6e09e6d0ULL);
    frame[1] |= 0x03;
    frame[2] = 0xff;
    TEST_ASSERT_TRUE(id == reportId(frame));
    frame[3] ^= 0x40;
    TEST_ASSERT_TRUE(id != reportId(frame));
}

void test_parses_split_headers_without_id()
{
    ChatPart part;
    TEST_ASSERT_TRUE(parseChatPart("DCR (1/3) warning\ntext", 16, part));
    TEST_ASSERT_EQUAL_UINT8(1, part.number);
    TEST_ASSERT_EQUAL_UINT8(3, part.total);
    TEST_ASSERT_FALSE(part.dcx);
    TEST_ASSERT_TRUE(parseChatPart("DCR (3/3)\ntext", 16, part));
    TEST_ASSERT_EQUAL_UINT8(3, part.number);
    TEST_ASSERT_TRUE(part.text == "DCR (3/3)\ntext");
    TEST_ASSERT_TRUE(parseChatPart("DCX alert (details)\ntext", 16, part));
    TEST_ASSERT_EQUAL_UINT8(1, part.number);
    TEST_ASSERT_EQUAL_UINT8(1, part.total);
    TEST_ASSERT_TRUE(part.dcx);
}

void test_rejects_invalid_chat_parts()
{
    ChatPart part;
    TEST_ASSERT_FALSE(parseChatPart("DCX (4/3)\ntext", 16, part));
    TEST_ASSERT_FALSE(parseChatPart("DCX (1/17)\ntext", 16, part));
    TEST_ASSERT_FALSE(parseChatPart("DCX (1/2)alert\ntext", 16, part));
    TEST_ASSERT_FALSE(parseChatPart("DCXYZ alert\ntext", 16, part));
    TEST_ASSERT_FALSE(parseChatPart("DCR message without newline", 16, part));
    TEST_ASSERT_FALSE(parseChatPart({"DCX\n\0text", 9}, 16, part));
}

void test_legacy_final_suffix_does_not_change_chat_hash()
{
    ChatPart part;
    TEST_ASSERT_TRUE(parseChatPart("DCX (2/2)\nalert [QZSS ID=0123456789AB]", 16, part));
    TEST_ASSERT_TRUE(part.text == "DCX (2/2)\nalert");
    ChatHash received;
    received.addPart("DCX (1/2) alert\nwarning");
    received.addPart(part.text);
    ChatHash local;
    local.addPart("DCX (1/2) alert\nwarning");
    local.addPart("DCX (2/2)\nalert");
    TEST_ASSERT_TRUE(local.value() == received.value());

    TEST_ASSERT_TRUE(parseChatPart("DCX alert\ntext [QZSS ID=000000000000]", 16, part));
    TEST_ASSERT_TRUE(part.text == "DCX alert\ntext");
    TEST_ASSERT_TRUE(parseChatPart("DCX alert\ntext [QZSS ID=0123456789A]", 16, part));
    TEST_ASSERT_TRUE(part.text == "DCX alert\ntext [QZSS ID=0123456789A]");
}

void test_chat_hash_keeps_text_order_and_part_boundaries()
{
    ChatHash original;
    original.addPart("ab");
    original.addPart("c");
    ChatHash changed;
    changed.addPart("ab");
    changed.addPart("d");
    ChatHash reversed;
    reversed.addPart("c");
    reversed.addPart("ab");
    ChatHash differentBoundary;
    differentBoundary.addPart("a");
    differentBoundary.addPart("bc");

    TEST_ASSERT_TRUE(original.value() != changed.value());
    TEST_ASSERT_TRUE(original.value() != reversed.value());
    TEST_ASSERT_TRUE(original.value() != differentBoundary.value());
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_mt43_hash_ignores_framing_and_keeps_alert_fields);
    RUN_TEST(test_mt44_hash_ignores_satellite_designation);
    RUN_TEST(test_parses_split_headers_without_id);
    RUN_TEST(test_rejects_invalid_chat_parts);
    RUN_TEST(test_legacy_final_suffix_does_not_change_chat_hash);
    RUN_TEST(test_chat_hash_keeps_text_order_and_part_boundaries);
    std::exit(UNITY_END());
}

void loop() {}
