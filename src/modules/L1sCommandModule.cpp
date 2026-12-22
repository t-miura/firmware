#include "configuration.h"
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
#include "Channels.h"
#include "FSCommon.h"
#include "L1sCommandModule.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "SPILock.h"
#include "SafeFile.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include "concurrency/LockGuard.h"
#include "gps/GPS.h"
#ifdef L1S_AT6668
#include "gps/At6668L1s.h"
#endif
#include "gps/QzssDcr.h"

#include <cctype>
#include <cstdlib>
#include <cstring>

L1sCommandModule *l1sCommandModule;

static const char *CMD_CHANNEL = "l1s-cmd";
static const char *REMOTE_FILE = "/prefs/l1s_cmd.dat";
static const uint32_t REMOTE_MAGIC = 0x4c31434d; // "L1CM"

// v2 appends hop/mqttOk/channelMigrated (owned by QzssDcr); keep layout aligned with CmdSettingsRecord.
struct RemoteRecord {
    uint32_t magic;
    uint8_t version;
    uint8_t remoteAllowed;
    uint8_t langEnglish;
    uint8_t reserved1;
    uint8_t hop;
    uint8_t mqttOk;
    uint8_t channelMigrated;
    uint8_t reserved2;
};
static_assert(sizeof(RemoteRecord) == 12);

L1sCommandModule::L1sCommandModule() : SinglePortModule("l1s-cmd", meshtastic_PortNum_TEXT_MESSAGE_APP)
{
    boundChannel = CMD_CHANNEL;
}

void L1sCommandModule::loadRemote()
{
    if (remoteLoaded)
        return;
    remoteLoaded = true;
    remoteAllowed = false;
    langEnglish = false;
#ifdef FSCom
    RemoteRecord record = {};
    size_t bytesRead = 0;
    {
        concurrency::LockGuard guard(spiLock);
        if (!FSCom.exists(REMOTE_FILE))
            return;
        auto file = FSCom.open(REMOTE_FILE, FILE_O_READ);
        if (!file)
            return;
        bytesRead = file.read(reinterpret_cast<uint8_t *>(&record), sizeof(record));
        file.close();
    }
    if (record.magic == REMOTE_MAGIC &&
        ((record.version == 1 && bytesRead >= 8) || (record.version == 2 && bytesRead == sizeof(record)))) {
        remoteAllowed = record.remoteAllowed != 0;
        langEnglish = record.langEnglish != 0;
    }
#endif
}

bool L1sCommandModule::saveRemote()
{
#ifdef FSCom
    const RemoteRecord record = {REMOTE_MAGIC,
                                 2,
                                 static_cast<uint8_t>(remoteAllowed ? 1 : 0),
                                 static_cast<uint8_t>(langEnglish ? 1 : 0),
                                 0,
                                 QzssDcr::postingHopLimit(),
                                 static_cast<uint8_t>(QzssDcr::postingMqttOk() ? 1 : 0),
                                 static_cast<uint8_t>(QzssDcr::channelDefaultMigrated() ? 1 : 0),
                                 0};
    {
        concurrency::LockGuard guard(spiLock);
        FSCom.mkdir("/prefs");
    }
    auto file = SafeFile(REMOTE_FILE, true);
    size_t written = 0;
    {
        // SafeFile acquires spiLock in ctor/close, not write().
        concurrency::LockGuard guard(spiLock);
        written = file.write(reinterpret_cast<const uint8_t *>(&record), sizeof(record));
    }
    return written == sizeof(record) && file.close();
#else
    return true;
#endif
}

bool L1sCommandModule::alreadySeen(uint32_t from, uint32_t id)
{
    if (!id)
        return false;
    for (auto &s : seen) {
        if (s.from == from && s.id == id)
            return true;
    }
    seen[seenIdx] = {from, id};
    seenIdx = (seenIdx + 1) % 16;
    return false;
}

void L1sCommandModule::reply(const meshtastic_MeshPacket &mp, bool local, const char *text)
{
    if (!service || !router)
        return;
    const char *p = text;
    while (*p) {
        unsigned len = strlen(p);
        if (len > 180) {
            len = 180;
            while (len && p[len] != '\n')
                len--;
            if (!len) {
                len = 180;
                while (len && (p[len] & 0xc0) == 0x80)
                    len--;
            }
        }
        auto packet = router->allocForSending();
        if (!packet)
            return;
        packet->channel = mp.channel;
        packet->to = NODENUM_BROADCAST;
        packet->want_ack = false;
        packet->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
        auto &body = packet->decoded.payload;
        body.size = snprintf(reinterpret_cast<char *>(body.bytes), sizeof(body.bytes), "%.*s", static_cast<int>(len), p);
        if (local) {
            service->sendToPhone(packet);
        } else {
            service->sendToMesh(packet, RX_SRC_LOCAL, true);
        }
        p += len;
        if (*p == '\n')
            p++;
    }
}

static unsigned settingsWord()
{
    unsigned w = config.position.gps_attempt_time;
    return (w >> 16) == 0x4c53 ? w : 0x4c530000u;
}

void L1sCommandModule::replyStatus(const meshtastic_MeshPacket &mp, bool local, const char *prefix)
{
    loadRemote();
    unsigned w = settingsWord();
    unsigned min = w & 0x7f;
#ifdef L1S_AT6668
    bool en = min > 0 && min <= 120 && config.position.gps_mode == meshtastic_Config_PositionConfig_GpsMode_ENABLED;
#else
    bool en = min > 0 && min <= 120 && !config.position.fixed_position;
#endif
    char text[256];
#ifdef L1S_AT6668
    snprintf(text, sizeof(text), "%s en=%u ch=%u dbg=%u hop=%u mqtt=%u remote=%u lang=%s node=!%08lx", prefix, en ? 1 : 0,
             (w >> 9) & 7, (w & 0x2000) ? 1 : 0, QzssDcr::postingHopLimit(), QzssDcr::postingMqttOk() ? 1 : 0,
             remoteAllowed ? 1 : 0, langEnglish ? "en" : "ja", (unsigned long)nodeDB->getNodeNum());
#else
    snprintf(text, sizeof(text), "%s en=%u min=%u per=%lus usb=%u ch=%u dbg=%u hop=%u mqtt=%u remote=%u lang=%s node=!%08lx",
             prefix, en ? 1 : 0, min, (unsigned long)config.position.gps_update_interval, (w & 0x100) ? 1 : 0, (w >> 9) & 7,
             (w & 0x2000) ? 1 : 0, QzssDcr::postingHopLimit(), QzssDcr::postingMqttOk() ? 1 : 0, remoteAllowed ? 1 : 0,
             langEnglish ? "en" : "ja", (unsigned long)nodeDB->getNodeNum());
#endif
    reply(mp, local, text);
}

static bool parseOnOff(const char *s, bool &out)
{
    if (!s)
        return false;
    if (!strcasecmp(s, "on") || !strcmp(s, "1") || !strcasecmp(s, "true")) {
        out = true;
        return true;
    }
    if (!strcasecmp(s, "off") || !strcmp(s, "0") || !strcasecmp(s, "false")) {
        out = false;
        return true;
    }
    return false;
}

static bool parseUInt(const char *s, unsigned max, unsigned &out)
{
    if (!s || !*s)
        return false;
    char *end = nullptr;
    long v = strtol(s, &end, 10);
    if (!end || *end || v < 0 || static_cast<unsigned>(v) > max)
        return false;
    out = static_cast<unsigned>(v);
    return true;
}

void L1sCommandModule::replyHelp(const meshtastic_MeshPacket &mp, bool local)
{
    loadRemote();
    if (langEnglish) {
        reply(mp, local,
#ifdef L1S_AT6668
              "[QZSS] L1S help (AT6668/MAX-M10S): post on the l1s-cmd channel\n"
              "!l1s ? - status / !help - this help\n"
              "!l1s on|off - reception on/off (continuous)\n"
              "!l1s ch <0-7> - posting channel (0=none, local display on l1s-cmd only)\n"
              "!l1s dbg on|off - debug (dedup bypass)\n"
              "!l1s hop <0-7> - posting hop limit (default 0, no relay)\n"
              "!l1s mqtt on|off - allow others to uplink posts to MQTT (default off)\n"
              "!l1s reset - reset dedup cache\n"
              "!l1s remote on|off - allow LoRa commands (local only to change, default off)\n"
              "!l1s lang ja|en - reply language (default ja)\n"
              "!l1s @xxxx <cmd> - target node (required for remote broadcast)\n"
              "MQTT-origin commands are rejected."
#else
              "[QZSS] L1S help: post on the l1s-cmd channel\n"
              "!l1s ? - status / !help - this help\n"
              "!l1s on|off - reception on/off\n"
              "!l1s min <0-120> - reception minutes\n"
              "!l1s per <sec> - GPS update interval (0=default)\n"
              "!l1s usb on|off - continuous while USB powered\n"
              "!l1s ch <0-7> - posting channel (0=none, local display on l1s-cmd only)\n"
              "!l1s dbg on|off - debug (dedup bypass)\n"
              "!l1s hop <0-7> - posting hop limit (default 0, no relay)\n"
              "!l1s mqtt on|off - allow others to uplink posts to MQTT (default off)\n"
              "!l1s act [1|3|5|10] - active reception minutes\n"
              "!l1s reset - reset dedup cache\n"
              "!l1s remote on|off - allow LoRa commands (local only to change, default off)\n"
              "!l1s lang ja|en - reply language (default ja)\n"
              "!l1s @xxxx <cmd> - target node (required for remote broadcast)\n"
              "MQTT-origin commands are rejected."
#endif
        );
        return;
    }
    reply(mp, local,
#ifdef L1S_AT6668
          "[QZSS] L1S ヘルプ (AT6668/MAX-M10S): l1s-cmd チャネルに投稿してください\n"
          "!l1s ? - 現在の設定 / !help - このヘルプ\n"
          "!l1s on|off - 受信の有効/無効（常時受信）\n"
          "!l1s ch <0-7> - 投稿先チャネル（0=投稿なし、手元表示はl1s-cmdのみ）\n"
          "!l1s dbg on|off - Debug（重複排除の無効化）\n"
          "!l1s hop <0-7> - 投稿のhop limit（既定0、中継なし）\n"
          "!l1s mqtt on|off - 他ノードのMQTT uplink許可（既定OFF）\n"
          "!l1s reset - 重複排除キャッシュのリセット\n"
          "!l1s remote on|off - LoRa経由コマンドの許可（変更はローカルのみ、既定OFF）\n"
          "!l1s lang ja|en - 応答言語（既定 ja）\n"
          "!l1s @xxxx <cmd> - 対象ノード指定（リモートのブロードキャストでは必須）\n"
          "MQTT由来のコマンドは拒否します。"
#else
          "[QZSS] L1S ヘルプ: l1s-cmd チャネルに投稿してください\n"
          "!l1s ? - 現在の設定 / !help - このヘルプ\n"
          "!l1s on|off - 受信の有効/無効\n"
          "!l1s min <0-120> - 受信時間（分）\n"
          "!l1s per <秒> - GPS更新間隔（0=既定値）\n"
          "!l1s usb on|off - USB給電中は常時受信\n"
          "!l1s ch <0-7> - 投稿先チャネル（0=投稿なし、手元表示はl1s-cmdのみ）\n"
          "!l1s dbg on|off - Debug（重複排除の無効化）\n"
          "!l1s hop <0-7> - 投稿のhop limit（既定0、中継なし）\n"
          "!l1s mqtt on|off - 他ノードのMQTT uplink許可（既定OFF）\n"
          "!l1s act [1|3|5|10] - 能動的受信（分）\n"
          "!l1s reset - 重複排除キャッシュのリセット\n"
          "!l1s remote on|off - LoRa経由コマンドの許可（変更はローカルのみ、既定OFF）\n"
          "!l1s lang ja|en - 応答言語（既定 ja）\n"
          "!l1s @xxxx <cmd> - 対象ノード指定（リモートのブロードキャストでは必須）\n"
          "MQTT由来のコマンドは拒否します。"
#endif
    );
}

ProcessMessage L1sCommandModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    // boundChannel is bypassed for local packets (mp.from == 0), so verify channel name explicitly.
    if (mp.channel >= channels.getNumChannels())
        return ProcessMessage::CONTINUE;
    const auto &ch = channels.getByIndex(mp.channel);
    if (ch.role == meshtastic_Channel_Role_DISABLED || strcasecmp(ch.settings.name, CMD_CHANNEL) != 0)
        return ProcessMessage::CONTINUE;

    char buf[200];
    unsigned len = mp.decoded.payload.size;
    if (len >= sizeof(buf))
        len = sizeof(buf) - 1;
    memcpy(buf, mp.decoded.payload.bytes, len);
    buf[len] = '\0';
    const bool isHelp = strncasecmp(buf, "!help", 5) == 0 && (!buf[5] || isspace(static_cast<unsigned char>(buf[5])));
    if (!isHelp && (strncasecmp(buf, "!l1s", 4) != 0 || (buf[4] && !isspace(static_cast<unsigned char>(buf[4])))))
        return ProcessMessage::CONTINUE;

    const bool local = currentRequestSource == RX_SRC_USER || mp.from == 0;
    if (currentRequestSource == RX_SRC_LOCAL)
        return ProcessMessage::CONTINUE;
    if (!local) {
        if (mp.via_mqtt || mp.transport_mechanism == meshtastic_MeshPacket_TransportMechanism_TRANSPORT_MQTT)
            return ProcessMessage::CONTINUE;
        if (isFromUs(&mp))
            return ProcessMessage::CONTINUE;
    }
    uint32_t fromKey = local ? nodeDB->getNodeNum() : mp.from;
    if (alreadySeen(fromKey, mp.id))
        return ProcessMessage::CONTINUE;

    char *save = nullptr;
    char *tok[4] = {};
    unsigned ntok = 0;
    for (char *t = strtok_r(buf, " \t\r\n", &save); t && ntok < 4; t = strtok_r(nullptr, " \t\r\n", &save))
        tok[ntok++] = t;
    unsigned i = 1;
    bool targeted = false;
    if (i < ntok && tok[i][0] == '@') {
        char *end = nullptr;
        unsigned long v = strtoul(tok[i] + 1, &end, 16);
        if (!end || *end || end == tok[i] + 1)
            return ProcessMessage::CONTINUE;
        uint32_t me = nodeDB->getNodeNum();
        if (v != me && v != (me & 0xffff))
            return ProcessMessage::CONTINUE;
        targeted = true;
        i++;
    }
    if (!local) {
        loadRemote();
        if (!remoteAllowed)
            return ProcessMessage::CONTINUE;
        if (!targeted && isBroadcast(mp.to))
            return ProcessMessage::CONTINUE;
        if (hasRemoteMs && Throttle::isWithinTimespanMs(lastRemoteMs, 5000UL))
            return ProcessMessage::CONTINUE;
        lastRemoteMs = Time::getMillis();
        hasRemoteMs = true;
    }

    if (isHelp) {
        replyHelp(mp, local);
        return ProcessMessage::CONTINUE;
    }
    const char *cmd = i < ntok ? tok[i] : "?";
    const char *arg = i + 1 < ntok ? tok[i + 1] : nullptr;
    unsigned w = settingsWord();
    bool changed = false;
#ifdef L1S_AT6668
    bool receiverConfigChanged = false;
#endif

    loadRemote();
    auto usage = [&]() {
        if (langEnglish)
            reply(mp, local,
#ifdef L1S_AT6668
                  "[QZSS] L1S usage: !l1s [@xxxx] on|off|ch <0-7>|dbg on|off|hop <0-7>|mqtt on|off|reset|remote on|off|lang "
                  "ja|en|help|?"
#else
                  "[QZSS] L1S usage: !l1s [@xxxx] on|off|min <0-120>|per <sec>|usb on|off|ch <0-7>|dbg on|off|hop <0-7>|mqtt "
                  "on|off|act "
                  "[1|3|5|10]|reset|remote on|off|lang ja|en|help|?"
#endif
            );
        else
            reply(mp, local,
#ifdef L1S_AT6668
                  "[QZSS] L1S 使い方: !l1s [@xxxx] on|off|ch <0-7>|dbg on|off|hop <0-7>|mqtt on|off|reset|remote on|off|lang "
                  "ja|en|help|?"
#else
                  "[QZSS] L1S 使い方: !l1s [@xxxx] on|off|min <0-120>|per <秒>|usb on|off|ch <0-7>|dbg on|off|hop <0-7>|mqtt "
                  "on|off|act "
                  "[1|3|5|10]|reset|remote on|off|lang ja|en|help|?"
#endif
            );
    };

    if (!strcmp(cmd, "?") || !strcasecmp(cmd, "status")) {
        replyStatus(mp, local, "[QZSS] L1S");
        return ProcessMessage::CONTINUE;
    }
    if (!strcasecmp(cmd, "help")) {
        replyHelp(mp, local);
        return ProcessMessage::CONTINUE;
    }
    if (!strcasecmp(cmd, "lang")) {
        if (!arg || (strcasecmp(arg, "ja") && strcasecmp(arg, "en") && strcasecmp(arg, "jp"))) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        loadRemote();
        langEnglish = !strcasecmp(arg, "en");
        if (!saveRemote())
            LOG_WARN("L1S command: failed to save language flag");
        replyStatus(mp, local, "[QZSS] L1S ok");
        return ProcessMessage::CONTINUE;
    }
    if (!strcasecmp(cmd, "remote")) {
        bool on;
        if (!parseOnOff(arg, on)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        if (!local) {
            reply(mp, local,
                  langEnglish ? "[QZSS] L1S remote toggle is local-only" : "[QZSS] L1S remote の変更はローカル投稿のみです");
            return ProcessMessage::CONTINUE;
        }
        loadRemote();
        remoteAllowed = on;
        if (!saveRemote())
            LOG_WARN("L1S command: failed to save remote-access flag");
        replyStatus(mp, local, "[QZSS] L1S ok");
        return ProcessMessage::CONTINUE;
    }
    if (!strcasecmp(cmd, "on")) {
        if ((w & 0x7f) == 0)
            w = (w & ~0x7fu) | (lastMinutes & 0x7f);
        changed = true;
#ifdef L1S_AT6668
        receiverConfigChanged = true;
#endif
    } else if (!strcasecmp(cmd, "off")) {
        if (w & 0x7f)
            lastMinutes = w & 0x7f;
        w &= ~0x7fu;
        changed = true;
#ifdef L1S_AT6668
        receiverConfigChanged = true;
#endif
    }
#ifdef L1S_AT6668
    else if (!strcasecmp(cmd, "min") || !strcasecmp(cmd, "per") || !strcasecmp(cmd, "usb") || !strcasecmp(cmd, "act")) {
        usage();
        return ProcessMessage::CONTINUE;
    }
#endif
    else if (!strcasecmp(cmd, "min")) {
        unsigned v;
        if (!parseUInt(arg, 120, v)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        w = (w & ~0x7fu) | v;
        if (v)
            lastMinutes = v;
        changed = true;
    } else if (!strcasecmp(cmd, "per")) {
        unsigned v;
        if (!parseUInt(arg, 86400, v) || (v && v < 10)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        config.position.gps_update_interval = v;
        changed = true;
    } else if (!strcasecmp(cmd, "usb") || !strcasecmp(cmd, "dbg")) {
        bool on;
        if (!parseOnOff(arg, on)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        unsigned bit = !strcasecmp(cmd, "usb") ? 0x100u : 0x2000u;
        w = on ? (w | bit) : (w & ~bit);
        changed = true;
    } else if (!strcasecmp(cmd, "ch")) {
        unsigned v;
        if (!parseUInt(arg, 7, v)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        w = (w & ~(7u << 9)) | (v << 9);
        changed = true;
        // Explicit ch selection takes precedence over the one-time QZSS-DCR default.
        QzssDcr::markChannelDefaultMigrated();
    } else if (!strcasecmp(cmd, "act")) {
        unsigned v = 1;
        if (arg && !parseUInt(arg, 10, v)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        unsigned code;
        switch (v) {
        case 1:
            code = 0;
            break;
        case 3:
            code = 1;
            break;
        case 5:
            code = 2;
            break;
        case 10:
            code = 3;
            break;
        default:
            usage();
            return ProcessMessage::CONTINUE;
        }
        w = (w & ~(0x4000u | 0x1000u | 0x80u)) | 0x4000u | ((code & 1) << 7) | ((code >> 1) << 12);
        changed = true;
    } else if (!strcasecmp(cmd, "hop")) {
        unsigned v;
        if (!parseUInt(arg, 7, v)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        if (!QzssDcr::setPostingHopLimit(static_cast<uint8_t>(v)))
            LOG_WARN("L1S command: failed to save hop setting");
        replyStatus(mp, local, "[QZSS] L1S ok");
        return ProcessMessage::CONTINUE;
    } else if (!strcasecmp(cmd, "mqtt")) {
        bool on;
        if (!parseOnOff(arg, on)) {
            usage();
            return ProcessMessage::CONTINUE;
        }
        if (!QzssDcr::setPostingMqttOk(on))
            LOG_WARN("L1S command: failed to save mqtt setting");
        replyStatus(mp, local, "[QZSS] L1S ok");
        return ProcessMessage::CONTINUE;
    } else if (!strcasecmp(cmd, "reset")) {
#ifdef L1S_AT6668
        bool ok = QzssDcr::resetDedupCache();
        reply(mp, local,
              ok ? (langEnglish ? "[QZSS] L1S dedup cache reset" : "[QZSS] L1S 重複排除キャッシュをリセットしました")
                 : (langEnglish ? "[QZSS] L1S dedup cache reset failed (not ready)"
                                : "[QZSS] L1S 重複排除キャッシュのリセットに失敗しました（未準備）"));
        return ProcessMessage::CONTINUE;
#else
        w |= 0x8000u;
        changed = true;
#endif
    } else {
        usage();
        return ProcessMessage::CONTINUE;
    }

    if (changed) {
        config.position.gps_attempt_time = w;
#ifdef L1S_AT6668
        At6668L1s::applySettings();
        if (gps && config.position.gps_mode == meshtastic_Config_PositionConfig_GpsMode_ENABLED) {
            gps->wakeThread();
            if (receiverConfigChanged)
                gps->requestQzssConfigUpdate();
        }
#else
        l1sTick();
#endif
        nodeDB->saveToDisk(SEGMENT_CONFIG);
    }
    replyStatus(mp, local, "[QZSS] L1S ok");
    return ProcessMessage::CONTINUE;
}
#endif // TRACKER_T1000_E || L1S_AT6668
