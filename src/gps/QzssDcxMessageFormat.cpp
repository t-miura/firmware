#include "configuration.h"
#if defined(HAS_QZSS_DCR)
#include "QzssDcrCodeTables.h"
#include "QzssDcxHazardNames.h"
#include "QzssFrameBits.h"
#include "QzssMessageFormat.h"
#include "QzssMunicipalityNames.h"
#include "UptimeClock.h"
#include "gps/RTC.h"
#include "mesh/Throttle.h"
#include "meshUtils.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <iterator>
#include <string>
#include <string_view>
#include <time.h>
#include <utility>
#include <vector>

#include "QzssChatFormatInternal.h"

namespace QzssDcr
{
namespace
{
const char *dcxHazardText(uint32_t code)
{
    switch (code) {
    case 1:
        return "危険物質等による空爆";
    case 2:
        return "危険物質等を用いた情報システム攻撃";
    case 3:
        return "核兵器による攻撃";
    case 4:
        return "生物災害";
    case 5:
        return "化学災害";
    case 6:
        return "爆発物災害";
    case 7:
        return "隕石衝突";
    case 8:
        return "ミサイル攻撃";
    case 9:
        return "核災害";
    case 10:
        return "原子力発電所事故";
    case 11:
        return "放射線災害";
    case 12:
        return "宇宙デブリ再突入";
    case 13:
        return "サイレン試験";
    case 14:
        return "酸性雨";
    case 15:
        return "大気汚染";
    case 16:
        return "飲料水汚染";
    case 17:
        return "ガス漏れ";
    case 18:
        return "海洋汚染";
    case 19:
        return "騒音";
    case 20:
        return "害虫大量発生";
    case 21:
        return "河川汚染";
    case 22:
        return "浮遊粉じん";
    case 23:
        return "紫外線";
    case 24:
        return "大規模火災";
    case 25:
        return "消防出動";
    case 26:
        return "火災ガス";
    case 27:
        return "森林火災";
    case 28:
        return "煙・有害ガス";
    case 29:
        return "悪臭";
    case 30:
        return "火災危険";
    case 31:
        return "建物・工場火災";
    case 32:
        return "降灰";
    case 33:
        return "雪崩";
    case 34:
        return "地割れ・陥没";
    case 35:
        return "土石流";
    case 36:
        return "地震";
    case 37:
        return "地磁気・太陽嵐";
    case 38:
        return "氷河雪崩";
    case 39:
        return "地滑り";
    case 40:
        return "溶岩流";
    case 41:
        return "火砕流";
    case 42:
        return "吹きだまり";
    case 43:
        return "潮位・高波";
    case 44:
        return "津波";
    case 45:
        return "火山泥流";
    case 46:
        return "火山噴火";
    case 47:
        return "高潮・風浪";
    case 48:
        return "家畜伝染病";
    case 49:
        return "食品安全警報";
    case 50:
        return "健康被害";
    case 51:
        return "パンデミック";
    case 52:
        return "害虫被害";
    case 53:
        return "感染リスク";
    case 54:
        return "建物崩壊";
    case 55:
        return "緊急通報停止";
    case 56:
        return "ガス供給停止";
    case 57:
        return "情報システム停止";
    case 58:
        return "停電";
    case 59:
        return "下水未処理放出";
    case 60:
        return "電話回線停止";
    case 61:
        return "路面凍結";
    case 62:
        return "沿岸洪水";
    case 63:
        return "寒波";
    case 64:
        return "デレーチョ（直線状風）";
    case 65:
        return "干ばつ";
    case 66:
        return "砂嵐";
    case 67:
        return "流氷・氷山";
    case 68:
        return "洪水";
    case 69:
        return "霧";
    case 70:
        return "雹";
    case 71:
        return "熱波";
    case 72:
        return "雷";
    case 73:
        return "花粉";
    case 74:
        return "降雨";
    case 75:
        return "暴風雪";
    case 76:
        return "降雪";
    case 77:
        return "暴風雨・雷雨";
    case 78:
        return "雪解け";
    case 79:
        return "竜巻";
    case 80:
        return "熱帯低気圧・ハリケーン";
    case 81:
        return "風冷え・霜";
    case 82:
        return "台風";
    case 83:
        return "ダム決壊";
    case 84:
        return "堤防決壊";
    case 85:
        return "不発弾処理";
    case 86:
        return "工場事故";
    case 87:
        return "鉱山災害";
    case 88:
        return "爆弾・弾薬発見";
    case 89:
        return "デモ";
    case 90:
        return "危険物事故";
    case 91:
        return "生命の危険";
    case 92:
        return "大規模イベント";
    case 93:
        return "行方不明・誘拐";
    case 94:
        return "爆発の危険";
    case 95:
        return "安全上の警報";
    case 96:
        return "未確認飛行物体";
    case 97:
        return "未確認動物";
    case 98:
        return "化学攻撃";
    case 99:
        return "ゲリラ攻撃";
    case 100:
        return "ハイジャック";
    case 101:
        return "銃撃・武器の危険";
    case 102:
        return "特殊部隊攻撃";
    case 103:
        return "テロ";
    case 104:
        return "航空機事故";
    case 105:
        return "橋梁崩落";
    case 106:
        return "危険物事故";
    case 107:
        return "内陸水路事故";
    case 108:
        return "海上保安事故";
    case 109:
        return "油流出";
    case 110:
        return "道路交通事故";
    case 111:
        return "鉄道事故";
    case 112:
        return "トンネル事故";
    case 113:
        return "試験情報";
    case 0:
        return "未使用";
    default:
        return code <= 127 ? "予約" : nullptr;
    }
}

const char *dcxCountryText(uint32_t code)
{
    switch (code) {
    case 10:
        return "オーストラリア";
    case 71:
        return "フィジー";
    case 111:
        return "日本";
    case 219:
        return "タイ";
    case 500:
        return "欧州連合機関";
    case 501:
        return "国連機関";
    case 502:
        return "国際";
    default:
        return code <= 248 ? "国・地域名未登録" : "予約";
    }
}

const char *dcxProviderText(uint32_t country, uint32_t provider)
{
    static const char *const japan[] = {"未使用", "マルチメディア振興センター", "消防庁", "関係省庁", "自治体"};
    static const char *const australia[] = {"未使用",
                                            "国家緊急事態管理庁",
                                            "気象局",
                                            "気候サービス",
                                            "地球科学機構",
                                            "連邦科学産業研究機構",
                                            "統計局",
                                            "ニューサウスウェールズ州復興庁",
                                            "同州緊急サービス",
                                            "同州地方消防局",
                                            "合同津波警報センター",
                                            "洪水情報センター",
                                            "放送協会"};
    static const char *const fiji[] = {"未使用", "国家災害管理局", "気象局", "水道公社水文部門", "鉱物資源局", "放送協会"};
    static const char *const thailand[] = {"未使用",
                                           "防災軽減局",
                                           "気象局",
                                           "国家災害警報センター",
                                           "鉱物資源局",
                                           "海軍水路部",
                                           "水資源局",
                                           "灌漑局",
                                           "公害管理局",
                                           "地理情報・宇宙技術開発機関",
                                           "発電公社",
                                           "森林局",
                                           "国立公園・野生生物・植物保全局",
                                           "水危機対策センター"};
    const char *const *names = nullptr;
    size_t count = 0;
    switch (country) {
    case 10:
        names = australia;
        count = sizeof(australia) / sizeof(australia[0]);
        break;
    case 71:
        names = fiji;
        count = sizeof(fiji) / sizeof(fiji[0]);
        break;
    case 111:
        names = japan;
        count = sizeof(japan) / sizeof(japan[0]);
        break;
    case 219:
        names = thailand;
        count = sizeof(thailand) / sizeof(thailand[0]);
        break;
    default:
        return "国・地域別定義";
    }
    return provider < count ? names[provider] : "予約";
}

const char *dcxInternationalInstructionA(uint32_t code)
{
    static const char *const instructions[] = {"指示なし",
                                               "危険区域から直ちに退避。続報を確認。",
                                               "危険区域から直ちに指定避難先へ。続報を確認。",
                                               "直ちに建物内へ。屋内避難を続け、続報を確認。",
                                               "地下・低層階へ避難",
                                               "山地から下山",
                                               "屋内へ・車は路肩停車",
                                               "伏せて頭と首を保護",
                                               "避難準備",
                                               "非常物資を準備",
                                               "窓ガラスから離れる",
                                               "節電",
                                               "節水",
                                               "水道水は煮沸",
                                               "人との距離を確保・手洗い",
                                               "水道水を飲まない",
                                               "ガス漏れと火気に注意",
                                               "外出・車の使用を避ける",
                                               "不審物やがれきに触れない",
                                               "煙の充満した部屋に入らない",
                                               "地下室に入らない",
                                               "ペット・家畜を屋内へ",
                                               "死んだ動物に触れない",
                                               "運転を避ける",
                                               "雷の間は金属・水を避ける",
                                               "屋根直下や大空間を避ける",
                                               "屋外・高所・電線から離れる",
                                               "危険区域を避ける",
                                               "不要不急の外出を避ける",
                                               "試験情報・対応不要",
                                               "従来の警報を更新",
                                               "警報基準を下回った状態"};
    return code < sizeof(instructions) / sizeof(instructions[0]) ? instructions[code] : "未定義の行動指示";
}

const char *dcxInternationalInstructionB(uint32_t code)
{
    static const char *const instructions[] = {"指示なし",
                                               "気象機関・自治体に確認",
                                               "公式な情報提供先を確認",
                                               "要配慮者は外出を控える",
                                               "救助活動中・移動を控える",
                                               "要配慮者を支援",
                                               "警察・消防の発表を確認",
                                               "公式発表を継続確認",
                                               "避難支援を要請",
                                               "緊急時以外の通話を控える",
                                               "極端な悪天候・厳重警戒",
                                               "悪天候・事前の備え",
                                               "悪天候・最新情報を確認",
                                               "洪水に備える",
                                               "浸水場所に近づかない",
                                               "頑丈な建物内に避難",
                                               "高温・熱中症に注意",
                                               "山火事警戒・火気禁止",
                                               "火災を予防",
                                               "津波から高所へ避難",
                                               "海に出ず海岸から離れる",
                                               "影響区域から高所へ避難",
                                               "地震時は身を守り揺れ後に避難",
                                               "危険物質と風下を避ける",
                                               "換気を止め窓を閉める",
                                               "ヨウ素剤を準備・まだ服用しない",
                                               "指示に従いヨウ素剤を服用",
                                               "節水",
                                               "避難できない場合は屋内退避",
                                               "未定義の指示",
                                               "未定義の指示",
                                               "従来の警報を更新"};
    return code < sizeof(instructions) / sizeof(instructions[0]) ? instructions[code] : "未定義の行動指示";
}

const char *dcxSecondEllipseInstruction(uint32_t code)
{
    static const char *const instructions[32] = {"指示なし",
                                                 "避難準備",
                                                 "非常物資を準備",
                                                 "洪水に備える",
                                                 "ヨウ素剤を準備・まだ服用しない",
                                                 "スマートフォンを充電",
                                                 "エレベーターを使わない",
                                                 "危険区域を避ける",
                                                 "運転を避ける",
                                                 "救助活動中・移動を控える",
                                                 "気象機関・自治体に確認",
                                                 "公式な情報提供先を確認",
                                                 "要配慮者は外出を控える",
                                                 "要配慮者を支援",
                                                 "警察・消防の発表を確認",
                                                 "公式発表を継続確認",
                                                 "緊急時以外の通話を控える",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "未定義の指示",
                                                 "試験情報・対応不要",
                                                 "警報基準を下回った状態"};
    return instructions[code & 0x1F];
}

template <size_t N> const char *dcxDetailTableText(const char *const (&table)[N], uint32_t code)
{
    return code < N ? table[code] : "未定義コード";
}

const char *dcxHazardDetailText(uint8_t field, uint32_t code)
{
    static const char *const d1[] = {"マグニチュード1.0-1.9", "マグニチュード2.0-2.9", "マグニチュード3.0-3.9",
                                     "マグニチュード4.0-4.9", "マグニチュード5.0-5.9", "マグニチュード6.0-6.9",
                                     "マグニチュード7.0-7.9", "マグニチュード8.0-8.9", "マグニチュード9.0以上"};
    static const char *const d2[] = {"震度2", "震度3", "震度4", "震度5弱", "震度5強", "震度6弱", "震度6強", "震度7"};
    static const char *const d3[] = {"0°",   "22.5°",  "45°",  "67.5°",  "90°",  "112.5°", "135°", "157.5°",
                                     "180°", "202.5°", "225°", "247.5°", "270°", "292.5°", "315°", "337.5°"};
    static const char *const d4[] = {"0.25倍", "0.5倍", "0.75倍", "1倍",  "2倍",  "3倍",   "5倍",   "10倍",
                                     "20倍",   "30倍",  "40倍",   "50倍", "70倍", "100倍", "150倍", "200倍"};
    static const char *const d5[] = {"0.5m以下", "0.5-1.0m", "1.0-1.5m",  "1.5-2.0m",
                                     "2.0-3.0m", "3.0-5.0m", "5.0-10.0m", "10.0m超"};
    static const char *const d6[] = {"-30°C以下", "-30〜-25°C", "-25〜-20°C", "-20〜-15°C", "-15〜-10°C", "-10〜-5°C",
                                     "-5〜0°C",   "0〜5°C",     "5〜10°C",    "10〜15°C",   "15〜20°C",   "20〜25°C",
                                     "25〜30°C",  "30〜35°C",   "35〜45°C",   "45°C超"};
    static const char *const d7[] = {"ハリケーン1級(120-150km/h)", "ハリケーン2級(150-180km/h)", "ハリケーン3級(180-210km/h)",
                                     "ハリケーン4級(210-250km/h)", "ハリケーン5級(250km/h以上)"};
    static const char *const d8[] = {"風力0・静穏(<1km/h)",      "風力1・至軽風(1-5km/h)",     "風力2・軽風(6-11km/h)",
                                     "風力3・軟風(12-19km/h)",   "風力4・和風(20-30km/h)",     "風力5・疾風(31-39km/h)",
                                     "風力6・雄風(40-50km/h)",   "風力7・強風(51-61km/h)",     "風力8・疾強風(62-74km/h)",
                                     "風力9・大強風(75-88km/h)", "風力10・全強風(89-102km/h)", "風力11・暴風(103-117km/h)",
                                     "風力12・台風(118km/h超)"};
    static const char *const d9[] = {"2.5mm/h以下", "2.5-7.5mm/h", "7.5-10mm/h", "10-20mm/h",
                                     "20-30mm/h",   "30-50mm/h",   "50-80mm/h",  "80mm/h超"};
    static const char *const d10[] = {"被害分類1(規模1・強度1)", "被害分類2(規模1・強度2)", "被害分類3(規模1・強度3)",
                                      "被害分類4(規模2・強度1)", "被害分類5(規模2・強度2)", "被害分類5(規模3・強度3)"};
    static const char *const d11[] = {"竜巻の脅威なし", "非常に低い(2-4%)", "低い(5-14%)",
                                      "中程度(15-29%)", "高い(30-44%)",     "極めて高い(45%以上)"};
    static const char *const d12[] = {"H0・硬い雹(約5mm)",
                                      "H1・植物に軽微な被害(5-15mm)",
                                      "H2・農作物に被害(10-20mm)",
                                      "H3・窓や構造物に被害(20-30mm)",
                                      "H4・広範囲の窓・車両に被害(25-40mm)",
                                      "H5・ガラス破損・負傷のおそれ(30-50mm)",
                                      "H6・航空機や壁面に被害(40-60mm)",
                                      "H7・屋根損傷・重傷のおそれ(50-75mm)",
                                      "H8・航空機に重大な被害(60-90mm)",
                                      "H9・甚大な構造被害(75-100mm)",
                                      "H10・甚大な構造被害(100mm超)"};
    static const char *const d13[] = {"濃霧・視程20m未満",   "濃い霧・20-200m",   "中程度の霧・200-500m", "薄い霧・500-1000m",
                                      "もや・1-2km",         "煙霧・2-4km",       "薄い煙霧・4-10km",     "快晴・10-20km",
                                      "非常に良好・20-50km", "極めて良好・50km超"};
    static const char *const d14[] = {
        "20cm以下/日",  "20-40cm/日",   "40-60cm/日",   "60-80cm/日",   "80-100cm/日",  "100-120cm/日", "120-140cm/日",
        "140-160cm/日", "160-180cm/日", "180-200cm/日", "200-220cm/日", "220-240cm/日", "240-260cm/日", "260-280cm/日",
        "280-300cm/日", "300-320cm/日", "320-340cm/日", "340-360cm/日", "360-380cm/日", "380-400cm/日", "400-420cm/日",
        "420-440cm/日", "440-460cm/日", "460-480cm/日", "480-500cm/日", "500-520cm/日", "520-540cm/日", "540-560cm/日",
        "560-580cm/日", "580-600cm/日", "600cm超/日"};
    static const char *const d15[] = {"小規模浸水・被害軽微", "中規模浸水・一部避難", "大規模浸水・広域避難", "記録的な洪水"};
    static const char *const d16[] = {"雷雨なし", "孤立した雷雨", "散発的な雷雨", "広範囲の雷雨", "多数の雷雨", "雨を伴わない雷"};
    static const char *const d17[] = {"霧レベル1/5・薄い霧", "霧レベル2/5・やや濃い", "霧レベル3/5・交通に支障",
                                      "霧レベル4/5・交通規制", "霧レベル5/5・濃霧"};
    static const char *const d18[] = {"D1・中程度の干ばつ", "D2・深刻な干ばつ", "D3・極端な干ばつ", "D4・例外的な干ばつ"};
    static const char *const d19[] = {"雪崩危険度1・低", "雪崩危険度2・中", "雪崩危険度3・かなり高い", "雪崩危険度4・高い",
                                      "雪崩危険度5・非常に高い"};
    static const char *const d20[] = {"降灰1mm未満", "降灰1-5mm", "降灰5-100mm", "降灰100-300mm", "降灰300mm超"};
    static const char *const d21[] = {"G1・地磁気嵐/弱", "G2・中程度", "G3・強い", "G4・非常に強い", "G5・極端に強い"};
    static const char *const d22[] = {"テロ脅威・非常に低い", "テロ脅威・低い", "テロ脅威・中程度", "テロ脅威・高い",
                                      "テロ脅威・危機的"};
    static const char *const d23[] = {"火災危険度1/5・低い", "火災危険度2/5・中程度", "火災危険度3/5・かなり高い",
                                      "火災危険度4/5・高い", "火災危険度5/5・非常に高い"};
    static const char *const d24[] = {"水質・非常に良好", "水質・良好", "水質・不良", "水質・非常に不良", "飲用可能", "飲用不可"};
    static const char *const d25[] = {"紫外線指数0-2・低い",        "紫外線指数3/11・中程度",     "紫外線指数4/11・中程度",
                                      "紫外線指数5/11・高い",       "紫外線指数6/11・高い",       "紫外線指数7/11・高い",
                                      "紫外線指数8/11・非常に高い", "紫外線指数9/11・非常に高い", "紫外線指数10/11・極端",
                                      "紫外線指数11/11・極端"};
    static const char *const d26[] = {"0-9人",     "10-20人",   "21-50人",    "51-70人",   "71-100人",  "101-125人", "126-150人",
                                      "151-175人", "176-200人", "201-250人",  "251-300人", "301-350人", "351-400人", "401-450人",
                                      "451-500人", "501-750人", "751-1000人", "1000人超",  "2000人超",  "3000人超",  "5000人超"};
    static const char *const d27[] = {"40-45dB",
                                      "45-50dB",
                                      "50-60dB",
                                      "60-70dB",
                                      "70-80dB・大きい",
                                      "80-90dB・非常に大きい",
                                      "90-100dB・非常に大きい",
                                      "100-110dB・非常に大きい",
                                      "110-120dB・極めて大きい",
                                      "120-130dB・極めて大きい",
                                      "130-140dB・痛みを感じる",
                                      "140dB超・痛みを感じる"};
    static const char *const d28[] = {"大気質0-50・良好",      "大気質51-100・普通",          "大気質101-150・敏感な人に不健康",
                                      "大気質151-200・不健康", "大気質201-300・非常に不健康", "大気質301-500・危険"};
    static const char *const d29[] = {"30分未満", "30-45分",  "45分-1時間", "1-1.5時間", "1.5-2時間", "2-3時間", "3-4時間",
                                      "4-5時間",  "5-10時間", "10-24時間",  "1-2日",     "2-7日",     "7日以上"};
    static const char *const d30[] = {"不明",
                                      "国際原子力事象評価尺度0・安全上の影響なし",
                                      "同尺度1・逸脱",
                                      "同尺度2・異常事象",
                                      "同尺度3・重大な異常事象",
                                      "同尺度4・局所的影響を伴う事故",
                                      "同尺度5・広範な影響を伴う事故",
                                      "同尺度6・大事故",
                                      "同尺度7・深刻な事故"};
    static const char *const d31[] = {"爆発物",         "可燃性ガス",     "可燃性エアゾール", "支燃性ガス",
                                      "高圧ガス",       "可燃性液体",     "可燃性固体",       "自己反応性物質",
                                      "自然発火性液体", "自然発火性固体", "自己発熱性物質",   "水反応性・可燃性ガス発生",
                                      "酸化性液体",     "酸化性固体",     "有機過酸化物",     "金属腐食性物質"};
    static const char *const d32[] = {"バイオセーフティーレベル1", "バイオセーフティーレベル2", "バイオセーフティーレベル3",
                                      "バイオセーフティーレベル4"};
    static const char *const d33[] = {"生物病原体", "生物毒素", "血液・血液製剤", "環境試料"};
    static const char *const d34[] = {"PE1・大量爆発のおそれ", "PE2・飛散物の重大な危険", "PE3・火災・爆風・飛散の危険",
                                      "PE4・局所的な火災・爆発のおそれ"};
    static const char *const d35[] = {"炭疽",
                                      "ヒト鳥インフルエンザ",
                                      "ボツリヌス症",
                                      "ブルセラ症",
                                      "カンピロバクター症",
                                      "チクングニア熱",
                                      "クラミジア感染症",
                                      "コレラ",
                                      "新型コロナウイルス感染症",
                                      "変異型クロイツフェルト・ヤコブ病",
                                      "クリプトスポリジウム症",
                                      "デング熱",
                                      "ジフテリア",
                                      "エキノコックス症",
                                      "ジアルジア症",
                                      "淋菌感染症",
                                      "A型肝炎",
                                      "B型肝炎",
                                      "C型肝炎",
                                      "HIV感染症・後天性免疫不全症候群",
                                      "インフルエンザ菌b型感染症",
                                      "インフルエンザ",
                                      "侵襲性髄膜炎菌感染症",
                                      "侵襲性肺炎球菌感染症",
                                      "レジオネラ症",
                                      "レプトスピラ症",
                                      "リステリア症",
                                      "ライム神経ボレリア症",
                                      "マラリア",
                                      "麻疹",
                                      "侵襲性髄膜炎菌感染症",
                                      "流行性耳下腺炎",
                                      "百日咳",
                                      "ペスト",
                                      "侵襲性肺炎球菌感染症",
                                      "ポリオ",
                                      "Q熱",
                                      "狂犬病",
                                      "風疹",
                                      "先天性風疹",
                                      "サルモネラ症",
                                      "重症急性呼吸器症候群",
                                      "志賀毒素産生性大腸菌感染症",
                                      "細菌性赤痢",
                                      "天然痘",
                                      "梅毒",
                                      "先天性梅毒",
                                      "破傷風",
                                      "ダニ媒介性脳炎",
                                      "先天性トキソプラズマ症",
                                      "旋毛虫症",
                                      "結核",
                                      "野兎病",
                                      "腸チフス・パラチフス",
                                      "ウイルス性出血熱",
                                      "ウエストナイル熱",
                                      "黄熱",
                                      "エルシニア症",
                                      "ジカウイルス感染症",
                                      "先天性ジカウイルス感染症",
                                      "院内感染症",
                                      "薬剤耐性菌感染症",
                                      "原因不明の感染症"};
    static const char *const d36[] = {"台風規模1・強度1", "台風規模1・強度2", "台風規模1・強度3", "台風規模2・強度1",
                                      "台風規模2・強度2"};
    switch (field) {
    case 1:
        return dcxDetailTableText(d1, code);
    case 2:
        return dcxDetailTableText(d2, code);
    case 3:
        return dcxDetailTableText(d3, code);
    case 4:
        return dcxDetailTableText(d4, code);
    case 5:
        return dcxDetailTableText(d5, code);
    case 6:
        return dcxDetailTableText(d6, code);
    case 7:
        return dcxDetailTableText(d7, code);
    case 8:
        return dcxDetailTableText(d8, code);
    case 9:
        return dcxDetailTableText(d9, code);
    case 10:
        return dcxDetailTableText(d10, code);
    case 11:
        return dcxDetailTableText(d11, code);
    case 12:
        return dcxDetailTableText(d12, code);
    case 13:
        return dcxDetailTableText(d13, code);
    case 14:
        return dcxDetailTableText(d14, code);
    case 15:
        return dcxDetailTableText(d15, code);
    case 16:
        return dcxDetailTableText(d16, code);
    case 17:
        return dcxDetailTableText(d17, code);
    case 18:
        return dcxDetailTableText(d18, code);
    case 19:
        return dcxDetailTableText(d19, code);
    case 20:
        return dcxDetailTableText(d20, code);
    case 21:
        return dcxDetailTableText(d21, code);
    case 22:
        return dcxDetailTableText(d22, code);
    case 23:
        return dcxDetailTableText(d23, code);
    case 24:
        return dcxDetailTableText(d24, code);
    case 25:
        return dcxDetailTableText(d25, code);
    case 26:
        return dcxDetailTableText(d26, code);
    case 27:
        return dcxDetailTableText(d27, code);
    case 28:
        return dcxDetailTableText(d28, code);
    case 29:
        return dcxDetailTableText(d29, code);
    case 30:
        return dcxDetailTableText(d30, code);
    case 31:
        return dcxDetailTableText(d31, code);
    case 32:
        return dcxDetailTableText(d32, code);
    case 33:
        return dcxDetailTableText(d33, code);
    case 34:
        return dcxDetailTableText(d34, code);
    case 35:
        return dcxDetailTableText(d35, code);
    case 36:
        return dcxDetailTableText(d36, code);
    default:
        return "未対応項目";
    }
}

const char *dcxSeverityText(uint32_t severity)
{
    switch (severity) {
    case 0:
        return "不明";
    case 1:
        return "中程度";
    case 2:
        return "重大";
    case 3:
        return "極めて重大";
    default:
        return "未定義";
    }
}

bool appendDecodedQzssLine(DecodedQzssMessages &messages, const char *line)
{
    constexpr size_t capacity = meshtastic_Constants_DATA_PAYLOAD_LEN;
    static constexpr char continuation[] = "（続き）/";
    size_t index = messages.count - 1;
    const size_t length = std::strlen(line);
    if (messages.length[index] + length + 1 < capacity) {
        size_t position = messages.length[index];
        std::memcpy(messages.text[index] + position, line, length);
        position += length;
        messages.text[index][position++] = '/';
        messages.text[index][position] = '\0';
        messages.length[index] = static_cast<uint16_t>(position);
        return true;
    }

    size_t offset = 0;
    while (offset < length) {
        if (messages.count >= MAX_DECODED_QZSS_MESSAGES)
            return false;
        index = messages.count++;
        size_t position = sizeof(continuation) - 1;
        std::memcpy(messages.text[index], continuation, position);
        const size_t available = capacity - position - 1;
        const size_t remaining = length - offset;
        const bool completesLine = remaining < available;
        size_t count = completesLine ? remaining : available;
        if (!completesLine) {
            if (count == remaining)
                --count;
            while (count > 0 && (static_cast<uint8_t>(line[offset + count]) & 0xC0) == 0x80)
                --count;
            if (!count)
                return false;
        }
        std::memcpy(messages.text[index] + position, line + offset, count);
        position += count;
        offset += count;
        if (completesLine)
            messages.text[index][position++] = '/';
        messages.text[index][position] = '\0';
        messages.length[index] = static_cast<uint16_t>(position);
    }
    return true;
}

size_t formatUnsignedDecimal(char *output, size_t capacity, uint64_t value)
{
    char reversed[20];
    size_t length = 0;
    do {
        if (length == sizeof(reversed))
            return 0;
        reversed[length++] = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value);
    if (length >= capacity)
        return 0;
    for (size_t i = 0; i < length; ++i)
        output[i] = reversed[length - i - 1];
    output[length] = '\0';
    return length;
}

bool appendDecodedQzssNumber(DecodedQzssMessages &messages, const char *name, uint64_t value)
{
    char line[80];
    const size_t nameLength = std::strlen(name);
    if (nameLength + 1 >= sizeof(line))
        return false;
    std::memcpy(line, name, nameLength);
    line[nameLength] = '=';
    if (!formatUnsignedDecimal(line + nameLength + 1, sizeof(line) - nameLength - 1, value))
        return false;
    return appendDecodedQzssLine(messages, line);
}

bool appendDecodedQzssValue(DecodedQzssMessages &messages, const char *name, uint64_t value, const char *meaning)
{
    char line[meshtastic_Constants_DATA_PAYLOAD_LEN];
    char valueText[21];
    const size_t nameLength = std::strlen(name);
    const size_t valueLength = formatUnsignedDecimal(valueText, sizeof(valueText), value);
    if (nameLength + 1 >= sizeof(line) || !valueLength)
        return false;
    std::memcpy(line, name, nameLength);
    line[nameLength] = '=';
    size_t position = nameLength + 1;
    if (meaning) {
        const size_t meaningLength = std::strlen(meaning);
        if (position + meaningLength + valueLength + 3 > sizeof(line))
            return false;
        std::memcpy(line + position, meaning, meaningLength);
        position += meaningLength;
        line[position++] = '(';
    } else if (position + valueLength >= sizeof(line)) {
        return false;
    }
    std::memcpy(line + position, valueText, valueLength);
    position += valueLength;
    if (meaning)
        line[position++] = ')';
    line[position] = '\0';
    return appendDecodedQzssLine(messages, line);
}

bool appendDecodedQzssFixed(DecodedQzssMessages &messages, const char *name, int32_t scaledValue, uint8_t decimals,
                            const char *unit)
{
    static constexpr uint32_t scales[] = {1, 10, 100, 1000, 10000, 100000, 1000000};
    if (decimals >= sizeof(scales) / sizeof(scales[0]))
        return false;
    const int64_t signedValue = scaledValue;
    const uint64_t magnitude = signedValue < 0 ? static_cast<uint64_t>(-signedValue) : static_cast<uint64_t>(signedValue);
    const uint32_t scale = scales[decimals];
    char line[96];
    const size_t nameLength = std::strlen(name);
    if (nameLength + 1 >= sizeof(line))
        return false;
    std::memcpy(line, name, nameLength);
    size_t position = nameLength;
    line[position++] = '=';
    if (signedValue < 0) {
        if (position >= sizeof(line))
            return false;
        line[position++] = '-';
    }
    const size_t wholeLength = formatUnsignedDecimal(line + position, sizeof(line) - position, magnitude / scale);
    if (!wholeLength)
        return false;
    position += wholeLength;
    if (decimals) {
        if (position + decimals + 1 >= sizeof(line))
            return false;
        line[position++] = '.';
        uint32_t fraction = static_cast<uint32_t>(magnitude % scale);
        uint32_t divisor = scale / 10;
        for (uint8_t i = 0; i < decimals; ++i) {
            line[position++] = static_cast<char>('0' + fraction / divisor);
            fraction %= divisor;
            divisor /= 10;
        }
    }
    const size_t unitLength = std::strlen(unit);
    if (position + unitLength >= sizeof(line))
        return false;
    std::memcpy(line + position, unit, unitLength);
    position += unitLength;
    line[position] = '\0';
    return appendDecodedQzssLine(messages, line);
}

bool appendDecodedQzssHex(DecodedQzssMessages &messages, const char *name, uint32_t value, uint8_t digits)
{
    char line[48];
    static constexpr char hex[] = "0123456789ABCDEF";
    const size_t nameLength = std::strlen(name);
    size_t actualDigits = 1;
    for (uint32_t remaining = value; remaining >= 16; remaining >>= 4)
        ++actualDigits;
    const size_t hexLength = actualDigits > digits ? actualDigits : digits;
    if (nameLength + hexLength + 4 >= sizeof(line))
        return false;
    std::memcpy(line, name, nameLength);
    size_t position = nameLength;
    line[position++] = '=';
    line[position++] = '0';
    line[position++] = 'x';
    for (size_t i = 0; i < hexLength; ++i) {
        const size_t shift = (hexLength - i - 1) * 4;
        line[position++] = shift < 32 ? hex[(value >> shift) & 0xF] : '0';
    }
    line[position] = '\0';
    return appendDecodedQzssLine(messages, line);
}

bool appendDecodedQzssHex64(DecodedQzssMessages &messages, const char *name, uint64_t value)
{
    char line[64];
    static constexpr char hex[] = "0123456789ABCDEF";
    const size_t nameLength = std::strlen(name);
    if (nameLength + 20 >= sizeof(line))
        return false;
    std::memcpy(line, name, nameLength);
    size_t position = nameLength;
    line[position++] = '=';
    line[position++] = '0';
    line[position++] = 'x';
    for (int shift = 60; shift >= 0; shift -= 4)
        line[position++] = hex[(value >> shift) & 0xF];
    line[position] = '\0';
    return appendDecodedQzssLine(messages, line);
}

bool appendDecodedQzssBits(DecodedQzssMessages &messages, const uint8_t *frame, const char *name, uint16_t firstBit,
                           uint8_t bitCount)
{
    char line[meshtastic_Constants_DATA_PAYLOAD_LEN];
    const int prefix = std::snprintf(line, sizeof(line), "%s=", name);
    if (prefix < 0 || static_cast<size_t>(prefix) + bitCount >= sizeof(line))
        return false;
    for (uint8_t i = 0; i < bitCount; ++i)
        line[prefix + i] = getBit(frame, firstBit + i) ? '1' : '0';
    line[prefix + bitCount] = '\0';
    return appendDecodedQzssLine(messages, line);
}

bool formatDcxOnsetLocalTime(uint32_t onsetWeek, uint32_t onsetTimeOfWeek, char *output, size_t capacity)
{
    if (onsetWeek > 1 || onsetTimeOfWeek == 0 || onsetTimeOfWeek > 10080)
        return false;
    const time_t now = static_cast<time_t>(getValidTime(RTCQualityFromNet));
    if (!now)
        return false;
    const struct tm *nowUtcValue = gmtime(&now);
    if (!nowUtcValue)
        return false;
    struct tm weekStart = *nowUtcValue;
    weekStart.tm_mday -= (weekStart.tm_wday + 6) % 7;
    weekStart.tm_hour = 0;
    weekStart.tm_min = 0;
    weekStart.tm_sec = 0;
    const time_t currentWeekStart = gm_mktime(&weekStart);
    const time_t onsetEpoch =
        currentWeekStart + static_cast<time_t>(onsetWeek * 7 * SEC_PER_DAY + (onsetTimeOfWeek - 1) * SEC_PER_MIN);
    return formatDcrJapaneseTime(onsetEpoch, output, capacity);
}

void formatDcxOnsetDescription(uint32_t onsetWeek, uint32_t onsetTimeOfWeek, char *output, size_t capacity)
{
    static const char *const weekdays[] = {"月", "火", "水", "木", "金", "土", "日"};
    if (onsetTimeOfWeek == 0) {
        std::snprintf(output, capacity, "未使用");
    } else if (onsetTimeOfWeek <= 10080) {
        const uint32_t minuteOfWeek = onsetTimeOfWeek - 1;
        const uint32_t weekday = minuteOfWeek / 1440;
        const uint32_t minuteOfDay = minuteOfWeek % 1440;
        if (!formatDcxOnsetLocalTime(onsetWeek, onsetTimeOfWeek, output, capacity))
            std::snprintf(output, capacity, "%s%s曜 %02u:%02u UTC", onsetWeek ? "来週" : "今週", weekdays[weekday],
                          static_cast<unsigned>(minuteOfDay / 60), static_cast<unsigned>(minuteOfDay % 60));
    } else {
        std::snprintf(output, capacity, "未使用コード");
    }
}

bool formatDcxInstruction(uint32_t code, char *text, size_t capacity)
{
    switch (code) {
    case 0:
        text[0] = '\0';
        return true;
    case 1:
    case 127:
    case 255:
        std::snprintf(text, capacity, "直ちに命を守るための最善の行動を。");
        return true;
    case 126:
        std::snprintf(text, capacity, "これはDCXの試験です。");
        return true;
    case 128:
        std::snprintf(text, capacity, "ミサイル発射。建物内または地下へ避難。");
        return true;
    case 129:
        std::snprintf(text, capacity, "ミサイル通過。避難解除。不審物に近づかず警察・消防へ通報。");
        return true;
    case 130:
        std::snprintf(text, capacity, "ミサイルは海に落下。避難解除。不審物に注意。");
        return true;
    case 131:
        std::snprintf(text, capacity, "ミサイルは日本に飛来しない見込み。避難解除。");
        return true;
    case 132:
        std::snprintf(text, capacity, "直ちに建物内または地下へ避難。");
        return true;
    case 133:
        std::snprintf(text, capacity, "ミサイル迎撃。破片落下のおそれ。屋内へ避難。");
        return true;
    case 134:
        std::snprintf(text, capacity, "ミサイルが周辺に落下。続報に注意し屋内へ避難。");
        return true;
    case 135:
        std::snprintf(text, capacity, "ミサイルは日本に落下しない見込み。避難解除。");
        return true;
    case 136:
        std::snprintf(text, capacity, "これはJアラートのテストです。");
        return true;
    default:
        break;
    }

    const uint32_t action = code >> 8;
    const uint32_t location = code & 0xFF;
    static const char *const actions[] = {"", "留まってください", "移動してください", "近づかないでください"};
    static const char *const locations[] = {
        "", "頑丈な建物の中または下", "3階以上", "地下", "山", "水辺", "化学物質を扱う建物", "崖など崩れやすい場所"};
    if (action >= 1 && action <= 3 && location <= 7) {
        if (location == 0)
            std::snprintf(text, capacity, "%s。", actions[action]);
        else if (action == 1)
            std::snprintf(text, capacity, "%sで%s。", locations[location], actions[action]);
        else if (action == 2)
            std::snprintf(text, capacity, "%sへ%s。", locations[location], actions[action]);
        else
            std::snprintf(text, capacity, "%sに%s。", locations[location], actions[action]);
        return true;
    }
    std::snprintf(text, capacity, "コード %u", static_cast<unsigned>(code));
    return true;
}

const char *conciseDcxInstruction(uint32_t code)
{
    switch (code) {
    case 1:
    case 127:
    case 255:
        return "直ちに命を守る最善の行動を。";
    case 128:
        return "ミサイル発射。建物内か地下へ避難。";
    case 129:
        return "ミサイル通過。不審物に近づかず警察・消防へ通報。";
    case 130:
        return "ミサイルは海に落下。不審物に注意。";
    case 131:
        return "ミサイルは日本へ飛来しない見込み。";
    case 132:
        return "周辺に落下のおそれ。直ちに建物内か地下へ避難。";
    case 133:
        return "ミサイル迎撃。破片落下のおそれ。屋内へ避難。";
    case 134:
        return "周辺にミサイル落下。続報に注意し屋内へ避難。";
    case 135:
        return "ミサイルは日本へ落下しない見込み。";
    case 256:
        return "その場で待機。";
    case 257:
        return "頑丈な建物内・下で待機。";
    case 258:
        return "3階以上で待機。";
    case 259:
        return "地下で待機。";
    case 260:
        return "山で待機。";
    case 261:
        return "水辺で待機。";
    case 262:
        return "化学物質を扱う建物で待機。";
    case 263:
        return "崖など崩れやすい場所で待機。";
    case 512:
        return "速やかに移動。";
    case 513:
        return "頑丈な建物内・下へ移動。";
    case 514:
        return "3階以上へ移動。";
    case 515:
        return "地下へ移動。";
    case 516:
        return "山へ移動。";
    case 517:
        return "水辺へ移動。";
    case 518:
        return "化学物質を扱う建物へ移動。";
    case 519:
        return "崖など崩れやすい場所へ移動。";
    case 768:
        return "接近禁止。";
    case 769:
        return "頑丈な建物内・下に接近禁止。";
    case 770:
        return "3階以上に接近禁止。";
    case 771:
        return "地下に接近禁止。";
    case 772:
        return "山に接近禁止。";
    case 773:
        return "水辺に接近禁止。";
    case 774:
        return "化学物質を扱う建物に接近禁止。";
    case 775:
        return "崖など崩れやすい場所に接近禁止。";
    default:
        return nullptr;
    }
}

uint32_t dcxEllipseRadiusMilliKm(uint32_t code)
{
    static constexpr uint32_t radiusMilliKm[] = {216,    292,    395,    535,    723,     978,     1322,    1788,
                                                 2418,   3269,   4421,   5979,   8085,    10933,   14784,   19992,
                                                 27035,  36559,  49439,  66855,  90407,   122255,  165324,  223564,
                                                 302322, 408824, 552846, 747603, 1010970, 1367116, 1848727, 2500000};
    return code < sizeof(radiusMilliKm) / sizeof(radiusMilliKm[0]) ? radiusMilliKm[code] : 0;
}

bool appendDcxEllipseDetails(DecodedQzssMessages &messages, const uint8_t *frame)
{
    const uint32_t a12 = getBits(frame, 80, 16);
    const uint32_t a13 = getBits(frame, 96, 17);
    const uint32_t a14 = getBits(frame, 113, 5);
    const uint32_t a15 = getBits(frame, 118, 5);
    const uint32_t a16 = getBits(frame, 123, 6);
    const int32_t latitudeMilliDegrees = -90000 + static_cast<int32_t>((static_cast<uint64_t>(a12) * 180000 + 32767) / 65535);
    const int32_t longitudeMilliDegrees = -180000 + static_cast<int32_t>((static_cast<uint64_t>(a13) * 360000 + 65535) / 131071);
    const uint32_t majorRadius = dcxEllipseRadiusMilliKm(a14);
    const uint32_t minorRadius = dcxEllipseRadiusMilliKm(a15);
    const int32_t azimuthCentiDegrees = -9000 + static_cast<int32_t>((a16 * 18000 + 32) / 64);
    return appendDecodedQzssFixed(messages, "A12/楕円中心緯度", latitudeMilliDegrees, 3, "°") &&
           appendDecodedQzssFixed(messages, "A13/楕円中心経度", longitudeMilliDegrees, 3, "°") &&
           appendDecodedQzssFixed(messages, "A14/長半径", static_cast<int32_t>(majorRadius), 3, "km") &&
           appendDecodedQzssFixed(messages, "A15/短半径", static_cast<int32_t>(minorRadius), 3, "km") &&
           appendDecodedQzssFixed(messages, "A16/楕円方位", azimuthCentiDegrees, 2, "°");
}

bool formatDcxCoordinate(int32_t valueE6, char *output, size_t capacity)
{
    const uint32_t magnitude = static_cast<uint32_t>(valueE6 < 0 ? -static_cast<int64_t>(valueE6) : valueE6);
    const int length =
        std::snprintf(output, capacity, "%s%u.%06u", valueE6 < 0 ? "-" : "", magnitude / 1000000, magnitude % 1000000);
    return length > 0 && static_cast<size_t>(length) < capacity;
}

bool appendDcxChatEllipse(DcrChat &chat, const char *name, int32_t latitudeE6, int32_t longitudeE6, uint32_t majorRadiusMicroKm,
                          uint32_t minorRadiusMicroKm, int32_t azimuthMicroDegrees)
{
    char latitude[16];
    char longitude[16];
    char majorRadius[20];
    char minorRadius[20];
    char azimuth[20];
    if (!formatDcxCoordinate(latitudeE6, latitude, sizeof(latitude)) ||
        !formatDcxCoordinate(longitudeE6, longitude, sizeof(longitude)))
        return false;

    auto formatDecimal = [](uint32_t value, uint32_t scale, char *output, size_t capacity) {
        const uint32_t decimals = scale == 100 ? 2 : scale == 1000 ? 3 : 6;
        int length = std::snprintf(output, capacity, "%u.%0*u", static_cast<unsigned>(value / scale), static_cast<int>(decimals),
                                   static_cast<unsigned>(value % scale));
        if (length <= 0 || static_cast<size_t>(length) >= capacity)
            return false;
        while (length > 0 && output[length - 1] == '0')
            output[--length] = '\0';
        if (length > 0 && output[length - 1] == '.')
            output[--length] = '\0';
        return true;
    };
    const uint32_t azimuthMagnitude =
        static_cast<uint32_t>(azimuthMicroDegrees < 0 ? -static_cast<int64_t>(azimuthMicroDegrees) : azimuthMicroDegrees);
    if (!formatDecimal(majorRadiusMicroKm, 1000000, majorRadius, sizeof(majorRadius)) ||
        !formatDecimal(minorRadiusMicroKm, 1000000, minorRadius, sizeof(minorRadius)) ||
        !formatDecimal(azimuthMagnitude, 1000000, azimuth, sizeof(azimuth)))
        return false;
    if (azimuthMicroDegrees < 0) {
        char signedAzimuth[sizeof(azimuth) + 1];
        std::snprintf(signedAzimuth, sizeof(signedAzimuth), "-%s", azimuth);
        std::snprintf(azimuth, sizeof(azimuth), "%s", signedAzimuth);
    }

    return chat.append("%s %s,%s", name, latitude, longitude) &&
           chat.append("長半径 %skm／短半径 %skm／方位 %s°（東基準）", majorRadius, minorRadius, azimuth);
}

uint32_t dcxRefinedRadiusMicroKm(uint32_t radiusCode, uint32_t refinementCode)
{
    const uint64_t radius = static_cast<uint64_t>(dcxEllipseRadiusMilliKm(radiusCode)) * 1000;
    const uint64_t previous = radiusCode ? static_cast<uint64_t>(dcxEllipseRadiusMilliKm(radiusCode - 1)) * 1000 : 0;
    return static_cast<uint32_t>(radius - ((radius - previous) * refinementCode + 4) / 8);
}

bool appendDcxA18Fields(DecodedQzssMessages &messages, const uint8_t *frame, uint32_t hazard, DcrChat *chat = nullptr)
{
    const uint32_t settingType = getBits(frame, 129, 2);
    char label[64];
    if (settingType == 0) {
        static constexpr uint16_t centerRefinementMicroDegrees[] = {0, 343, 687, 1030, 1373, 1717, 2060, 2403};
        for (uint8_t i = 0; i < 2; ++i) {
            const uint32_t value = getBits(frame, 131 + i * 3, 3);
            std::snprintf(label, sizeof(label), "C%u/%s補正(コード=%u)", static_cast<unsigned>(i + 1), i == 0 ? "緯度" : "経度",
                          static_cast<unsigned>(value));
            if (!appendDecodedQzssFixed(messages, label, centerRefinementMicroDegrees[value], 6, "°"))
                return false;
        }
        for (uint8_t i = 0; i < 2; ++i) {
            const uint32_t value = getBits(frame, 137 + i * 3, 3);
            std::snprintf(label, sizeof(label), "C%u/%s補間率(コード=%u)", static_cast<unsigned>(i + 3),
                          i == 0 ? "長半径" : "短半径", static_cast<unsigned>(value));
            if (!appendDecodedQzssFixed(messages, label, static_cast<int32_t>(value * 125), 3, ""))
                return false;
        }
        return appendDecodedQzssNumber(messages, "A18/B1予約", getBits(frame, 143, 3));
    }

    if (settingType == 1) {
        const uint32_t latitude = getBits(frame, 131, 7);
        const uint32_t longitude = getBits(frame, 138, 7);
        const int32_t latitudeDelta = -1000000 + static_cast<int32_t>(latitude * 15625);
        const int32_t longitudeDelta = -1000000 + static_cast<int32_t>(longitude * 15625);
        std::snprintf(label, sizeof(label), "C5/中心緯度差(コード=%u)", static_cast<unsigned>(latitude));
        if (!appendDecodedQzssFixed(messages, label, latitudeDelta, 5, "°"))
            return false;
        std::snprintf(label, sizeof(label), "C6/中心経度差(コード=%u)", static_cast<unsigned>(longitude));
        return appendDecodedQzssFixed(messages, label, longitudeDelta, 5, "°") &&
               appendDecodedQzssNumber(messages, "A18/B2予約", getBits(frame, 145, 1));
    }

    if (settingType == 2) {
        static constexpr char homotheticFactors[][6] = {"0.25", "0.50", "0.75", "1.00", "1.25", "1.50", "1.75", "2.00"};
        const uint32_t shift = getBits(frame, 131, 2);
        const uint32_t factor = getBits(frame, 133, 3);
        const uint32_t bearing = getBits(frame, 136, 5);
        const uint32_t instruction = getBits(frame, 141, 5);
        char shiftText[16];
        char factorText[24];
        char instructionText[96];
        std::snprintf(label, sizeof(label), "C9/第2楕円方位(コード=%u)", static_cast<unsigned>(bearing));
        std::snprintf(shiftText, sizeof(shiftText), "%u/4長半径", static_cast<unsigned>(shift));
        std::snprintf(factorText, sizeof(factorText), "%s倍", homotheticFactors[factor]);
        std::snprintf(instructionText, sizeof(instructionText), "%s", dcxSecondEllipseInstruction(instruction));
        return appendDecodedQzssValue(messages, "C7/第2楕円中心シフト", shift, shiftText) &&
               appendDecodedQzssValue(messages, "C8/第2楕円軸倍率", factor, factorText) &&
               appendDecodedQzssFixed(messages, label, static_cast<int32_t>(bearing * 1125), 2, "°") &&
               appendDecodedQzssValue(messages, "C10/第2楕円行動指示", instruction + 1, instructionText);
    }

    struct DcxB4Field {
        const char *name;
        uint8_t width;
    };
    struct DcxB4Schema {
        uint8_t hazard;
        const DcxB4Field *fields;
        uint8_t count;
    };
    static constexpr DcxB4Field earthquake[] = {
        {"D1/マグニチュード", 4}, {"D2/震度係数", 3}, {"D3/震央方位", 4}, {"D4/震央距離", 4}};
    static constexpr DcxB4Field tidalWave[] = {{"D5/波高", 3}};
    static constexpr DcxB4Field temperature[] = {{"D6/気温範囲", 4}};
    static constexpr DcxB4Field hurricane[] = {{"D7/ハリケーン分類", 3}, {"D8/風速", 4}, {"D9/降雨量", 3}};
    static constexpr DcxB4Field typhoon[] = {{"D36/台風分類", 3}, {"D8/風速", 4}, {"D9/降雨量", 3}};
    static constexpr DcxB4Field tornado[] = {{"D8/風速", 4}, {"D9/降雨量", 3}, {"D11/竜巻確率", 3}};
    static constexpr DcxB4Field storm[] = {{"D8/風速", 4}, {"D9/降雨量", 3}, {"D10/被害分類", 3}, {"D16/雷強度", 3}};
    static constexpr DcxB4Field hail[] = {{"D12/雹スケール", 4}};
    static constexpr DcxB4Field rainfall[] = {{"D9/降雨量", 3}, {"D13/視程", 4}};
    static constexpr DcxB4Field snowfall[] = {{"D14/積雪深", 5}, {"D13/視程", 4}};
    static constexpr DcxB4Field flood[] = {{"D15/洪水深刻度", 2}};
    static constexpr DcxB4Field lightning[] = {{"D16/雷強度", 3}};
    static constexpr DcxB4Field windChill[] = {{"D8/風速", 4}, {"D6/気温範囲", 4}};
    static constexpr DcxB4Field derecho[] = {{"D8/風速", 4}, {"D9/降雨量", 3}, {"D16/雷強度", 3}, {"D11/竜巻確率", 3}};
    static constexpr DcxB4Field fog[] = {{"D17/霧レベル", 3}, {"D13/視程", 4}};
    static constexpr DcxB4Field blizzard[] = {{"D13/視程", 4}, {"D8/風速", 4}};
    static constexpr DcxB4Field drought[] = {{"D18/干ばつレベル", 2}};
    static constexpr DcxB4Field avalanche[] = {{"D19/雪崩警戒レベル", 3}};
    static constexpr DcxB4Field ashfall[] = {{"D20/降灰量・影響", 3}};
    static constexpr DcxB4Field windWave[] = {{"D8/風速", 4}, {"D5/波高", 3}};
    static constexpr DcxB4Field geomagnetic[] = {{"D21/地磁気スケール", 3}};
    static constexpr DcxB4Field terrorism[] = {{"D22/テロ脅威レベル", 3}};
    static constexpr DcxB4Field fireRisk[] = {{"D23/火災危険度", 3}};
    static constexpr DcxB4Field waterQuality[] = {{"D24/水質", 3}};
    static constexpr DcxB4Field uv[] = {{"D25/紫外線指数", 4}};
    static constexpr DcxB4Field infection[] = {{"D26/感染者数(10万人あたり)", 5}, {"D35/感染症種別", 6}};
    static constexpr DcxB4Field noise[] = {{"D27/騒音範囲", 4}};
    static constexpr DcxB4Field airQuality[] = {{"D28/大気汚染指数", 3}};
    static constexpr DcxB4Field outage[] = {{"D29/停止見込み時間", 5}};
    static constexpr DcxB4Field nuclear[] = {{"D30/原子力事象スケール", 4}};
    static constexpr DcxB4Field chemical[] = {{"D31/化学物質分類", 4}};
    static constexpr DcxB4Field biological[] = {{"D32/生物災害レベル", 2}, {"D33/生物災害種別", 2}};
    static constexpr DcxB4Field explosive[] = {{"D34/爆発物危険種別", 2}};
    static const DcxB4Schema schemas[] = {
        {36, earthquake, 4},   {43, tidalWave, 1},    {44, tidalWave, 1},    {63, temperature, 1}, {71, temperature, 1},
        {80, hurricane, 3},    {82, typhoon, 3},      {79, tornado, 3},      {77, storm, 4},       {70, hail, 1},
        {74, rainfall, 2},     {76, snowfall, 2},     {68, flood, 1},        {72, lightning, 1},   {81, windChill, 2},
        {64, derecho, 4},      {69, fog, 2},          {75, blizzard, 2},     {65, drought, 1},     {33, avalanche, 1},
        {32, ashfall, 1},      {47, windWave, 2},     {37, geomagnetic, 1},  {30, fireRisk, 1},    {27, fireRisk, 1},
        {16, waterQuality, 1}, {18, waterQuality, 1}, {21, waterQuality, 1}, {23, uv, 1},          {53, infection, 2},
        {51, infection, 2},    {19, noise, 1},        {15, airQuality, 1},   {56, outage, 1},      {57, outage, 1},
        {58, outage, 1},       {55, outage, 1},       {60, outage, 1},       {9, nuclear, 1},      {10, nuclear, 1},
        {11, nuclear, 1},      {5, chemical, 1},      {4, biological, 2},    {6, explosive, 1},    {103, terrorism, 1}};
    const DcxB4Schema *schema = nullptr;
    for (const DcxB4Schema &candidate : schemas) {
        if (candidate.hazard == hazard) {
            schema = &candidate;
            break;
        }
    }
    if (!schema)
        return chat || appendDecodedQzssBits(messages, frame, "A18/B4未対応詳細15ビット", 131, 15);

    uint16_t firstBit = 131;
    for (uint8_t i = 0; i < schema->count; ++i) {
        const DcxB4Field &field = schema->fields[i];
        const uint8_t fieldId = static_cast<uint8_t>((field.name[1] - '0') * (field.name[2] == '/' ? 1 : 10) +
                                                     (field.name[2] == '/' ? 0 : field.name[2] - '0'));
        const uint32_t value = getBits(frame, firstBit, field.width);
        const char *meaning = dcxHazardDetailText(fieldId, value);
        if (chat) {
            const char *name = std::strchr(field.name, '/') + 1;
            if (meaning && std::strcmp(meaning, "未定義コード") != 0 && !chat->append("%s %s", name, meaning))
                return false;
        } else if (!appendDecodedQzssValue(messages, field.name, value, meaning)) {
            return false;
        }
        firstBit += field.width;
    }
    const uint8_t reservedBitCount = static_cast<uint8_t>(146 - firstBit);
    return chat || reservedBitCount == 0 ||
           appendDecodedQzssBits(messages, frame, "A18/B4予約ビット", firstBit, reservedBitCount);
}

struct DcxJAlertInstruction {
    bool allClear = false;
};

const DcxJAlertInstruction *dcxJAlertInstruction(uint32_t code)
{
    static constexpr DcxJAlertInstruction instructions[] = {
        {false}, {true}, {true}, {true}, {false}, {false}, {false}, {true},
    };
    return code >= 128 && code <= 135 ? &instructions[code - 128] : nullptr;
}

bool appendDcxChatInstruction(DcrChat &chat, bool japan, uint32_t library, uint32_t libraryVersion, uint32_t code)
{
    if (!japan || !code || code == 126 || code == 136)
        return true;
    char text[144];
    if (libraryVersion == 0) {
        if (library == 1) {
            if (const char *instruction = conciseDcxInstruction(code))
                return chat.appendInstruction(instruction);
        }
        formatDcxInstruction(code, text, sizeof(text));
    } else {
        std::snprintf(text, sizeof(text), "コード %u", static_cast<unsigned>(code));
    }
    return !text[0] || chat.appendInstruction(text);
}

std::string dcxMunicipality(uint32_t code)
{
    if (!code)
        return {};
    const char *name = QzssMunicipalityNames::find(static_cast<uint16_t>(code));
    return name ? name : "コード " + std::to_string(code);
}

bool appendDcxChatTarget(DcrChat &chat, const uint8_t *frame, bool japan, bool jAlert, bool hasEllipse)
{
    (void)hasEllipse;
    if (jAlert) {
        if (getBit(frame, 146)) {
            if (!getBits64(frame, 147, 64))
                return true;
            std::string regions;
            std::vector<std::string> seen;
            for (unsigned i = 0; i < 4; ++i) {
                const std::string region = dcxMunicipality(getBits(frame, 147 + i * 16, 16));
                if (region.empty())
                    continue;
                if (std::find(seen.begin(), seen.end(), region) != seen.end())
                    continue;
                seen.push_back(region);
                if (!regions.empty())
                    regions.push_back('\n');
                regions.append(region);
            }
            return regions.empty() || chat.appendTarget(regions);
        }
        const uint64_t prefectures = getBits64(frame, 147, 47);
        if (!prefectures)
            return true;
        if (prefectures == ((uint64_t{1} << 47) - 1))
            return chat.appendTarget("全国");
        std::string regions;
        for (unsigned i = 0; i < 47; ++i) {
            if (!(prefectures & (uint64_t{1} << i)))
                continue;
            const char *region = dcrName(DcrCode::Prefecture, i + 1, nullptr);
            if (!region)
                continue;
            if (!regions.empty())
                regions.append("・");
            regions.append(region);
        }
        return regions.empty() || chat.appendTarget(regions);
    }
    const std::string municipality = japan ? dcxMunicipality(getBits(frame, 146, 16)) : std::string();
    if (!municipality.empty())
        return chat.appendTarget(municipality);
    return true;
}

const char *dcxChatHazardTitle(uint32_t hazard, char *fallback, size_t capacity)
{
    if (const char *name = QzssDcxHazardNames::lookup(hazard))
        return name;
    std::snprintf(fallback, capacity, "災害情報 コード %u", static_cast<unsigned>(hazard));
    return fallback;
}

const char *dcxChatProviderGroup(uint32_t country, uint32_t provider)
{
    if (country != 111)
        return nullptr;
    switch (provider) {
    case 1:
        return "Lアラート";
    case 2:
        return "Jアラート・消防庁";
    case 3:
        return "Jアラート・関係省庁";
    case 4:
        return "自治体";
    default:
        return nullptr;
    }
}

} // namespace

bool formatDcxChatMessage(const uint8_t *frame, uint64_t reportId, DecodedQzssMessages &messages)
{
    const uint32_t type = getBits(frame, 24, 2);
    const uint32_t country = getBits(frame, 26, 9);
    const uint32_t provider = getBits(frame, 35, 5);
    const uint32_t hazard = getBits(frame, 40, 7);
    const uint32_t severity = getBits(frame, 47, 2);
    const uint32_t onsetWeek = getBits(frame, 49, 1);
    const uint32_t onsetMinute = getBits(frame, 50, 14);
    const uint32_t duration = getBits(frame, 64, 2);
    const uint32_t code = getBits(frame, 70, 10);
    const uint32_t library = getBits(frame, 66, 1);
    const uint32_t libraryVersion = getBits(frame, 67, 3);
    const bool japan = country == 111;
    const bool jAlert = japan && (provider == 2 || provider == 3);
    const bool local = japan && provider == 4;
    const bool test = type == 0 || hazard == 13 || hazard == 113 || code == 126 || (jAlert && code == 136);
    const DcxJAlertInstruction *instruction = jAlert ? dcxJAlertInstruction(code) : nullptr;
    const bool allClear = instruction && instruction->allClear;
    const bool cancelled = type == 3;
    const bool cleared = allClear || cancelled;
    const char *status = test        ? "試験"
                         : allClear  ? "避難解除"
                         : cancelled ? (jAlert ? "誤報取消" : "解除")
                         : type == 2 ? "更新"
                                     : "警報";
    const char *hazardText = QzssDcxHazardNames::lookup(hazard);
    char fallbackHazard[48];
    if (!hazardText)
        hazardText = dcxChatHazardTitle(hazard, fallbackHazard, sizeof(fallbackHazard));
    const char *providerGroup = dcxChatProviderGroup(country, provider);
    std::string header = "【";
    header.append(status).append("】");
    if (providerGroup) {
        header.push_back(' ');
        header.append(providerGroup);
    }
    header.push_back('\n');
    header.append(hazardText);
    DcrChat chat(messages, header, reportId);

    if (!appendDcxChatInstruction(chat, japan, library, libraryVersion, code))
        return false;

    const uint32_t extraArea = getBits64(frame, 163, 49);
    const bool hasAdditionalArea = local && extraArea != 0;
    if (hasAdditionalArea && !chat.append(getBit(frame, 162) ? "追加範囲へ移動。" : "追加範囲から離れる。"))
        return false;

    if (!japan || provider < 1 || provider > 4) {
        if (!chat.append("対象範囲は未対応（国コード %u／配信元 %u）。元電文を確認。", static_cast<unsigned>(country),
                         static_cast<unsigned>(provider)))
            return false;
    }

    const bool hasMainArea = japan && provider >= 1 && provider <= 4 && !jAlert && getBits64(frame, 80, 49) != 0;
    const uint32_t setting = getBits(frame, 129, 2);
    if (hasMainArea && setting != 0 &&
        !chat.append("楕円補正コード %u は未対応（中心座標は基本値）。", static_cast<unsigned>(setting)))
        return false;
    if (japan && provider >= 1 && provider <= 4 && !appendDcxChatTarget(chat, frame, japan, jAlert, hasMainArea))
        return false;

    if (!test && !cleared && !jAlert && severity && !chat.append("重大度 %s", dcxSeverityText(severity)))
        return false;
    char onsetText[32];
    if (onsetMinute && formatDcxOnsetLocalTime(onsetWeek, onsetMinute, onsetText, sizeof(onsetText)) &&
        !chat.append("発生見込み %s", onsetText))
        return false;
    const uint32_t durationCode = duration;
    static constexpr const char *const durationText[] = {"", "〜6時間", "6時間〜12時間", "12時間〜24時間"};
    if (durationCode && !chat.append("継続見込み %s", durationText[durationCode]))
        return false;

    if (hasMainArea) {
        const uint32_t latitude = getBits(frame, 80, 16);
        const uint32_t longitude = getBits(frame, 96, 17);
        const uint32_t major = getBits(frame, 113, 5);
        const uint32_t minor = getBits(frame, 118, 5);
        const uint32_t bearing = getBits(frame, 123, 6);
        int32_t latitudeE6 = -90000000 + static_cast<int32_t>((static_cast<uint64_t>(latitude) * 180000000 + 32767) / 65535);
        int32_t longitudeE6 = -180000000 + static_cast<int32_t>((static_cast<uint64_t>(longitude) * 360000000 + 65535) / 131071);
        uint32_t majorMicroKm = static_cast<uint32_t>(dcxEllipseRadiusMilliKm(major) * 1000);
        uint32_t minorMicroKm = static_cast<uint32_t>(dcxEllipseRadiusMilliKm(minor) * 1000);
        if (setting == 0) {
            static constexpr int32_t latitudeRefinementMicroDegrees[] = {0, 343, 687, 1030, 1373, 1717, 2060, 2403};
            const uint32_t latitudeRefinement = getBits(frame, 131, 3);
            const uint32_t longitudeRefinement = getBits(frame, 134, 3);
            const uint32_t majorRefinement = getBits(frame, 137, 3);
            const uint32_t minorRefinement = getBits(frame, 140, 3);
            latitudeE6 += latitudeRefinementMicroDegrees[latitudeRefinement];
            longitudeE6 += static_cast<int32_t>((static_cast<uint64_t>(longitudeRefinement) * 360000000 + 524284) / 1048568);
            if (longitudeE6 > 180000000)
                longitudeE6 -= 360000000;
            else if (longitudeE6 < -180000000)
                longitudeE6 += 360000000;
            majorMicroKm = dcxRefinedRadiusMicroKm(major, majorRefinement);
            minorMicroKm = dcxRefinedRadiusMicroKm(minor, minorRefinement);
        }
        const int32_t azimuthMicroDegrees = -90000000 + static_cast<int32_t>(bearing * 180000000 / 64);
        if (!appendDcxChatEllipse(chat, "主範囲中心", latitudeE6, longitudeE6, majorMicroKm, minorMicroKm, azimuthMicroDegrees))
            return false;
    }

    if (hasAdditionalArea) {
        const uint32_t latitude = getBits(frame, 163, 17);
        const uint32_t longitude = getBits(frame, 180, 17);
        const uint32_t major = getBits(frame, 197, 5);
        const uint32_t minor = getBits(frame, 202, 5);
        const uint32_t bearing = getBits(frame, 207, 7);
        const int32_t latitudeE6 =
            -90000000 + static_cast<int32_t>((static_cast<uint64_t>(latitude) * 180000000 + 65535) / 131071);
        int32_t longitudeE6 = 45000000 + static_cast<int32_t>((static_cast<uint64_t>(longitude) * 180000000 + 65535) / 131071);
        if (longitudeE6 > 180000000)
            longitudeE6 -= 360000000;
        const int32_t azimuthMicroDegrees = -90000000 + static_cast<int32_t>(bearing * 180000000 / 128);
        const uint32_t majorMicroKm = static_cast<uint32_t>(dcxEllipseRadiusMilliKm(major) * 1000);
        const uint32_t minorMicroKm = static_cast<uint32_t>(dcxEllipseRadiusMilliKm(minor) * 1000);
        if (!appendDcxChatEllipse(chat, "追加範囲中心", latitudeE6, longitudeE6, majorMicroKm, minorMicroKm, azimuthMicroDegrees))
            return false;
    }
    return chat.finish();
}

[[maybe_unused]] bool formatDcxAllFields(const uint8_t *frame, uint8_t satelliteId, DecodedQzssMessages &messages)
{
    messages.count = 1;
    messages.length[0] = 0;
    messages.text[0][0] = '\0';
    if (!appendDecodedQzssLine(messages, "MT44詳細"))
        return false;

    const uint32_t messageType = getBits(frame, 24, 2);
    const uint32_t country = getBits(frame, 26, 9);
    const uint32_t provider = getBits(frame, 35, 5);
    const uint32_t hazard = getBits(frame, 40, 7);
    const uint32_t severity = getBits(frame, 47, 2);
    const uint32_t onsetWeek = getBits(frame, 49, 1);
    const uint32_t onsetTimeOfWeek = getBits(frame, 50, 14);
    const uint32_t duration = getBits(frame, 64, 2);
    const uint32_t library = getBits(frame, 66, 1);
    const uint32_t libraryVersion = getBits(frame, 67, 3);
    const uint32_t instruction = getBits(frame, 70, 10);
    const uint32_t satelliteMaskType = getBits(frame, 14, 1);
    static const char *const messageTypes[] = {"試験", "警報", "更新", "解除"};
    char line[200];

    static const char *const severities[] = {"不明", "中程度", "重大", "極めて重大"};
    static const char *const durations[] = {"不明", "6時間未満", "6-12時間", "12-24時間"};
    static const char *const specificSettings[] = {"B1 主楕円の高精度化", "B2 災害中心位置", "B3 第2楕円", "B4 災害詳細"};
    static const char *const libraries[] = {"国際指示表", "国・地域指示表"};
    const char *countryText = dcxCountryText(country);
    const char *providerText = dcxProviderText(country, provider);
    const bool japanJAlert = country == 111 && (provider == 2 || provider == 3);
    char a7Description[64];
    char libraryVersionText[12];
    std::snprintf(libraryVersionText, sizeof(libraryVersionText), "第%u版", static_cast<unsigned>(libraryVersion + 1));
    formatDcxOnsetDescription(onsetWeek, onsetTimeOfWeek, a7Description, sizeof(a7Description));

    if (!appendDecodedQzssHex(messages, "PAB", getBits(frame, 0, 8), 2) ||
        !appendDecodedQzssNumber(messages, "MT", getBits(frame, 8, 6)) ||
        !appendDecodedQzssNumber(messages, "SD/衛星指定10ビット", getBits(frame, 14, 10)) ||
        !appendDecodedQzssValue(messages, "SDMT/SDマスク種別", satelliteMaskType,
                                satelliteMaskType ? "MT44送信状態" : "サービス種別") ||
        !appendDecodedQzssBits(messages, frame, "SDM/SV1-SV9", 15, 9) ||
        !appendDecodedQzssNumber(messages, "SV/受信衛星", satelliteId) ||
        !appendDecodedQzssValue(messages, "A1/通報種別", messageType, messageTypes[messageType]) ||
        !appendDecodedQzssValue(messages, "A2/地域", country, countryText) ||
        !appendDecodedQzssValue(messages, "A3/配信元", provider, providerText) ||
        !appendDecodedQzssValue(messages, "A4/災害", hazard, dcxHazardText(hazard)) ||
        !appendDecodedQzssValue(messages, "A5/重大度", severity, severities[severity]) ||
        !appendDecodedQzssValue(messages, "A6/発生週", onsetWeek, onsetWeek ? "次週" : "今週") ||
        !appendDecodedQzssValue(messages, "A7/週内時刻", onsetTimeOfWeek, a7Description) ||
        !appendDecodedQzssValue(messages, "A8/継続時間", duration, durations[duration]) ||
        !appendDecodedQzssValue(messages, "A9/指示ライブラリ", library, libraries[library]) ||
        !appendDecodedQzssValue(messages, "A10/ライブラリ版", libraryVersion, libraryVersionText))
        return false;
    for (uint8_t i = 0; i < 9; ++i) {
        const uint32_t satelliteField = getBits(frame, 15 + i, 1);
        const char *meaning =
            satelliteMaskType ? (satelliteField ? "MT44送信中" : "MT44送信停止") : (satelliteField ? "海外向け" : "日本向け");
        std::snprintf(line, sizeof(line), "SDM.SV%u", static_cast<unsigned>(i + 1));
        if (!appendDecodedQzssValue(messages, line, satelliteField, meaning))
            return false;
    }
    if (country == 111 && library == 1) {
        char instructionText[144];
        if (!formatDcxInstruction(instruction, instructionText, sizeof(instructionText)))
            return false;
        if (instructionText[0])
            std::snprintf(line, sizeof(line), "A11/行動指示=%s(%u)", instructionText, static_cast<unsigned>(instruction));
        else
            std::snprintf(line, sizeof(line), "A11/行動指示=%u", static_cast<unsigned>(instruction));
        if (!appendDecodedQzssLine(messages, line))
            return false;
    } else if (library == 0) {
        const uint32_t actionA = instruction >> 5;
        const uint32_t actionB = instruction & 0x1F;
        if (!appendDecodedQzssNumber(messages, "A11/行動指示コード", instruction) ||
            !appendDecodedQzssValue(messages, "A11/行動指示A", actionA + 1, dcxInternationalInstructionA(actionA)) ||
            !appendDecodedQzssValue(messages, "A11/行動指示B", actionB + 1, dcxInternationalInstructionB(actionB)))
            return false;
    } else if (!japanJAlert) {
        std::snprintf(line, sizeof(line), "A11/行動指示=地域別定義・未対応(%u)", static_cast<unsigned>(instruction));
        if (!appendDecodedQzssLine(messages, line))
            return false;
    }

    if (!appendDecodedQzssNumber(messages, "A12/楕円中心緯度コード", getBits(frame, 80, 16)) ||
        !appendDecodedQzssNumber(messages, "A13/楕円中心経度コード", getBits(frame, 96, 17)) ||
        !appendDecodedQzssNumber(messages, "A14/長半径コード", getBits(frame, 113, 5)) ||
        !appendDecodedQzssNumber(messages, "A15/短半径コード", getBits(frame, 118, 5)) ||
        !appendDecodedQzssNumber(messages, "A16/楕円方位コード", getBits(frame, 123, 6)) ||
        !appendDecodedQzssNumber(messages, "A17/個別設定主題", getBits(frame, 129, 2)) ||
        !appendDecodedQzssNumber(messages, "A18/個別設定", getBits(frame, 131, 15)))
        return false;
    if (japanJAlert) {
        if (!appendDecodedQzssLine(messages, "A12-A18/Jアラートでは未使用"))
            return false;
    } else if (!appendDcxEllipseDetails(messages, frame))
        return false;

    if (!japanJAlert && (!appendDecodedQzssValue(messages, "A17/個別設定種別", getBits(frame, 129, 2),
                                                 specificSettings[getBits(frame, 129, 2)]) ||
                         !appendDcxA18Fields(messages, frame, hazard)))
        return false;

    if (country == 111 && (provider == 1 || provider == 4)) {
        const uint32_t targetCode = getBits(frame, 146, 16);
        char areaCode[32];
        std::snprintf(areaCode, sizeof(areaCode), "%05u", static_cast<unsigned>(targetCode));
        if (!appendDecodedQzssNumber(messages, "EX1/対象市区町村コード", targetCode))
            return false;
        std::snprintf(line, sizeof(line), "EX1/自治体コード=%s", areaCode);
        if (!appendDecodedQzssLine(messages, line))
            return false;
        if (provider == 1) {
            if (!appendDecodedQzssBits(messages, frame, "EX2-EX7/Lアラート未使用ビット", 162, 52))
                return false;
        } else {
            const uint32_t evacuateDirection = getBits(frame, 162, 1);
            const uint32_t extraLatitude = getBits(frame, 163, 17);
            const uint32_t extraLongitude = getBits(frame, 180, 17);
            const uint32_t extraMajor = getBits(frame, 197, 5);
            const uint32_t extraMinor = getBits(frame, 202, 5);
            const uint32_t extraAzimuth = getBits(frame, 207, 7);
            const int32_t extraLatMilliDegrees =
                -90000 + static_cast<int32_t>((static_cast<uint64_t>(extraLatitude) * 180000 + 65535) / 131071);
            const int32_t extraLonMilliDegrees =
                45000 + static_cast<int32_t>((static_cast<uint64_t>(extraLongitude) * 180000 + 65535) / 131071);
            const int32_t extraAzimuthCentiDegrees = -9000 + static_cast<int32_t>((extraAzimuth * 18000 + 64) / 128);
            if (!appendDecodedQzssValue(messages, "EX2/避難方向", evacuateDirection,
                                        evacuateDirection ? "追加対象範囲へ" : "追加対象範囲から離れる") ||
                !appendDecodedQzssNumber(messages, "EX3/追加楕円中心緯度コード", extraLatitude) ||
                !appendDecodedQzssFixed(messages, "EX3/追加楕円中心緯度", extraLatMilliDegrees, 3, "°") ||
                !appendDecodedQzssNumber(messages, "EX4/追加楕円中心経度コード", extraLongitude) ||
                !appendDecodedQzssFixed(messages, "EX4/追加楕円中心経度", extraLonMilliDegrees, 3, "°") ||
                !appendDecodedQzssNumber(messages, "EX5/追加楕円長半径コード", extraMajor) ||
                !appendDecodedQzssFixed(messages, "EX5/追加楕円長半径", static_cast<int32_t>(dcxEllipseRadiusMilliKm(extraMajor)),
                                        3, "km") ||
                !appendDecodedQzssNumber(messages, "EX6/追加楕円短半径コード", extraMinor) ||
                !appendDecodedQzssFixed(messages, "EX6/追加楕円短半径", static_cast<int32_t>(dcxEllipseRadiusMilliKm(extraMinor)),
                                        3, "km") ||
                !appendDecodedQzssNumber(messages, "EX7/追加楕円方位コード", extraAzimuth) ||
                !appendDecodedQzssFixed(messages, "EX7/追加楕円方位", extraAzimuthCentiDegrees, 2, "°"))
                return false;
        }
    } else if (country == 111 && (provider == 2 || provider == 3)) {
        if (!appendDecodedQzssValue(messages, "EX8/対象地域コード種別", getBits(frame, 146, 1),
                                    getBits(frame, 146, 1) ? "市区町村" : "都道府県") ||
            !appendDecodedQzssHex64(messages, "EX9/対象地域コード一覧64ビット", getBits64(frame, 147, 64)) ||
            !appendDecodedQzssNumber(messages, "EX10/予約", getBits(frame, 211, 3)))
            return false;
    } else if (!appendDecodedQzssBits(messages, frame, "EX11/未対応の国外組織固有情報68ビット", 146, 68)) {
        return false;
    }

    return appendDecodedQzssNumber(messages, "Vn/仕様バージョン", getBits(frame, 214, 6)) &&
           appendDecodedQzssNumber(messages, "予約", getBits(frame, 220, 6)) &&
           appendDecodedQzssHex(messages, "CRC24Q", getBits(frame, 226, 24), 6);
}

bool isDcxNullMessage(const uint8_t *frame)
{
    return getBits(frame, 24, 2) == 0 && getBits(frame, 26, 9) == 111 && getBits64(frame, 35, 64) == 0 &&
           getBits64(frame, 99, 47) == 0 && getBits64(frame, 146, 64) == 0 && getBits(frame, 210, 10) == 0;
}

} // namespace QzssDcr
#endif
