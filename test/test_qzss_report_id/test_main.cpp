// Satellite repeats must retain the same ID when the satellite designation changes.
// Tagged chat parts must carry that ID without displaying the suffix, and the 64-entry
// report cache must keep IDs until the oldest entry is replaced.

#include "TestUtil.h"
#include "gps/QzssRecentReports.h"
#include "gps/QzssReportId.h"
#include <Arduino.h>
#include <cstdlib>

using QzssDcr::ChatPart;
using QzssDcr::parseChatPart;
using QzssDcr::RecentReports;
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

void test_report_id_suffix_is_parsed_and_stripped()
{
    ChatPart part;
    TEST_ASSERT_TRUE(parseChatPart("DCX (2/2)\nalert [QZSS ID=0123456789AB]", 16, part));
    TEST_ASSERT_TRUE(part.text == "DCX (2/2)\nalert");
    TEST_ASSERT_TRUE(part.hasId);
    TEST_ASSERT_TRUE(part.id == 0x0123456789abULL);

    TEST_ASSERT_TRUE(parseChatPart("DCX alert\ntext [QZSS ID=000000000000]", 16, part));
    TEST_ASSERT_TRUE(part.text == "DCX alert\ntext");
    TEST_ASSERT_TRUE(part.hasId);
    TEST_ASSERT_TRUE(part.id == 0);
    TEST_ASSERT_TRUE(parseChatPart("DCX alert\ntext [QZSS ID=0123456789A]", 16, part));
    TEST_ASSERT_FALSE(part.hasId);
    TEST_ASSERT_TRUE(part.text == "DCX alert\ntext [QZSS ID=0123456789A]");
}

void test_visible_id_is_high_four_hex_digits_of_report_id()
{
    TEST_ASSERT_TRUE(QzssDcr::reportVisibleId(0x0123456789abULL) == 0x0123);
    TEST_ASSERT_TRUE(QzssDcr::reportVisibleId(0xffff00112233ULL) == 0xffff);
    TEST_ASSERT_TRUE(QzssDcr::reportVisibleId(0x000000000000ULL) == 0);
}

void test_current_format_recognizes_single_and_multipart_reports()
{
    ChatPart part;
    TEST_ASSERT_TRUE(parseChatPart("【通常】 12/11 14:32 発表\n津波情報\n\n注意 [QZSS ID=0123456789AB]", 16, part));
    TEST_ASSERT_TRUE(part.hasId);
    TEST_ASSERT_EQUAL_UINT8(1, part.total);
    TEST_ASSERT_FALSE(part.dcx);
    TEST_ASSERT_TRUE(part.id == 0x0123456789abULL);
    TEST_ASSERT_TRUE(parseChatPart("【警報】 Jアラート・消防庁\nミサイル攻撃\n\n[7B92 1/2]\n避難", 16, part));
    TEST_ASSERT_TRUE(part.hasVisibleId);
    TEST_ASSERT_TRUE(part.visibleId == 0x7b92);
    TEST_ASSERT_EQUAL_UINT8(1, part.number);
    TEST_ASSERT_EQUAL_UINT8(2, part.total);
    TEST_ASSERT_TRUE(part.dcx);
    TEST_ASSERT_TRUE(parseChatPart("[7B92 2/2]\n対象地域 [QZSS ID=0123456789AB]", 16, part));
    TEST_ASSERT_EQUAL_UINT8(2, part.number);
    TEST_ASSERT_EQUAL_UINT8(2, part.total);
    TEST_ASSERT_TRUE(part.hasVisibleId && part.visibleId == 0x7b92);
    TEST_ASSERT_TRUE(part.hasId && part.id == 0x0123456789abULL);
    TEST_ASSERT_TRUE(part.text == "[7B92 2/2]\n対象地域");
    TEST_ASSERT_TRUE(parseChatPart("(7B92 2/2)\n対象地域 [QZSS ID=0123456789AB]", 16, part));
    TEST_ASSERT_TRUE(part.hasVisibleId && part.visibleId == 0x7b92);
    TEST_ASSERT_FALSE(parseChatPart("[7B92 2/2)\ninvalid", 16, part));
    TEST_ASSERT_FALSE(parseChatPart("[7B92 1/2]\nmissing header", 16, part));
    TEST_ASSERT_FALSE(parseChatPart("(7B92 3/2)\ninvalid", 16, part));
}

void test_recent_reports_keep_64_ids_until_evicted()
{
    RecentReports reports;
    auto &first = reports.remember(10);
    first.onLoRa = true;
    first.displayComplete = true;

    for (uint64_t id = 11; id <= 73; ++id)
        reports.remember(id);
    TEST_ASSERT_TRUE(&first == reports.find(10));
    TEST_ASSERT_TRUE(&first == &reports.remember(10));

    auto &next = reports.remember(74);
    TEST_ASSERT_NULL(reports.find(10));
    TEST_ASSERT_TRUE(&next == reports.find(74));
    TEST_ASSERT_FALSE(next.displayComplete);
    TEST_ASSERT_FALSE(next.onLoRa);
}

void test_distinct_report_ids_have_independent_state()
{
    RecentReports reports;
    reports.remember(10).displayComplete = true;

    TEST_ASSERT_NULL(reports.find(11));
    TEST_ASSERT_FALSE(reports.remember(11).displayComplete);
    TEST_ASSERT_TRUE(reports.remember(10).displayComplete);
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_mt43_hash_ignores_framing_and_keeps_alert_fields);
    RUN_TEST(test_mt44_hash_ignores_satellite_designation);
    RUN_TEST(test_parses_split_headers_without_id);
    RUN_TEST(test_rejects_invalid_chat_parts);
    RUN_TEST(test_report_id_suffix_is_parsed_and_stripped);
    RUN_TEST(test_current_format_recognizes_single_and_multipart_reports);
    RUN_TEST(test_visible_id_is_high_four_hex_digits_of_report_id);
    RUN_TEST(test_recent_reports_keep_64_ids_until_evicted);
    RUN_TEST(test_distinct_report_ids_have_independent_state);
    std::exit(UNITY_END());
}

void loop() {}
