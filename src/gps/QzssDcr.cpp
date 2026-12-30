#include "configuration.h"
#if defined(HAS_QZSS_DCR)
#if HAS_SCREEN || defined(MESHTASTIC_INCLUDE_NICHE_GRAPHICS)
#include "MessageStore.h"
#endif
#include "FSCommon.h"
#include "GPSLog.h"
#include "PowerFSM.h"
#include "QzssDcr.h"
#include "QzssFrameBits.h"
#include "QzssMessageFormat.h"
#include "QzssRecentReports.h"
#include "QzssReportId.h"
#include "SPILock.h"
#include "SafeFile.h"
#include "UptimeClock.h"
#include "concurrency/Lock.h"
#include "concurrency/LockGuard.h"
#include "concurrency/OSThread.h"
#include "gps/RTC.h"
#include "graphics/MuiScreen.h"
#include "graphics/Screen.h"
#include "mesh/Channels.h"
#include "mesh/MeshService.h"
#include "mesh/NodeDB.h"
#include "mesh/RadioTxHook.h"
#include "mesh/Router.h"
#include "mesh/Throttle.h"
#include "mesh/TypeConversions.h"
#include "meshUtils.h"
#include "modules/ExternalNotificationModule.h"
#ifdef MESHTASTIC_INCLUDE_INKHUD
#include "modules/TextMessageModule.h"
#endif
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
#include "security/EncryptedStorage.h"
#endif
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <deque>
#include <iterator>
#include <new>
#include <string>
#include <string_view>
#include <strings.h>
#include <time.h>

namespace QzssDcr
{
namespace
{
constexpr char CHANNEL_NAME[] = "QZSS-DCR";
constexpr uint8_t NO_CHANNEL = UINT8_MAX;
constexpr uint16_t MAX_UBX_PAYLOAD = 1024;
constexpr uint32_t CRC24Q_POLY = 0x864CFB;
constexpr uint32_t CRC24_MASK = 0xFFFFFF;
constexpr uint8_t L1S_PREAMBLES[] = {0x53, 0x9A, 0xC6};
constexpr uint32_t SETTINGS_MAGIC = 0x515A4C31;
constexpr uint8_t SETTINGS_VERSION = 4;
constexpr char RECENT_CACHE_FILE_NAME[] = "/prefs/qzss_dcr_recent.dat";
constexpr uint32_t RECENT_CACHE_MAGIC = 0x51445243;
constexpr uint8_t RECENT_CACHE_VERSION = 3;
constexpr uint32_t RECENT_CACHE_FLUSH_INTERVAL_MS = 5 * 60 * 1000UL;
constexpr uint32_t CAPTURE_TIMEOUT_MS = 60000;
constexpr uint32_t DIAGNOSTIC_LOG_INTERVAL_MS = 30000;
constexpr uint32_t NODE_HEARD_UPDATE_INTERVAL_MS = 10000;
constexpr uint8_t MAX_MICHIBIKI_SV_ID = MAX_QZSS_SATELLITES;
constexpr uint8_t QZSS_L1CA_SIG_ID = 0;
constexpr uint8_t QZSS_L1S_SIG_ID = 1;
#if defined(M5STACK_UNITC6L) && defined(HAS_RGB_LED)
constexpr uint32_t QZSS_DCR_LED_ALERT_MS = 1000;
#endif
#ifdef QZSS_DISABLE_LORA_FORWARDING
constexpr bool LORA_FORWARDING_AVAILABLE = false;
#else
constexpr bool LORA_FORWARDING_AVAILABLE = true;
#endif
constexpr uint32_t FORWARD_WAIT_MS = 6000;
constexpr uint32_t MULTIPART_TIMEOUT_MS = 60000;
constexpr uint32_t TX_QUEUE_TIMEOUT_MS = 45000;
constexpr size_t MAX_PENDING_REPORTS = 8;
constexpr size_t MAX_RECEIVED_REPORTS = 8;
constexpr uint8_t RECENT_USED_FLAG = 1 << 0;
constexpr uint8_t RECENT_ON_LORA_FLAG = 1 << 1;
constexpr uint8_t RECENT_DISPLAY_COMPLETE_FLAG = 1 << 2;
constexpr uint8_t RECENT_KNOWN_FLAGS = RECENT_USED_FLAG | RECENT_ON_LORA_FLAG | RECENT_DISPLAY_COMPLETE_FLAG;

struct __attribute__((packed)) PersistedRecentReport {
    uint64_t id;
    uint16_t displayedParts;
    uint8_t flags;
};

struct __attribute__((packed)) PersistedRecentCache {
    uint32_t magic;
    uint8_t version;
    uint8_t count;
    uint8_t nextIndex;
    uint8_t reserved;
    PersistedRecentReport entries[RecentReports::CAPACITY];
    uint32_t checksum;
};

static_assert(sizeof(PersistedRecentReport) == 11);

struct ChatBuffers {
    RecentReports recent;
    DecodedQzssMessages decoded;
};

ChatBuffers *chatBuffers = nullptr;
PersistedRecentCache recentCacheFileBuffer{};
concurrency::Lock recentCachePersistenceLock;
std::atomic<bool> recentCacheDirty{false};
std::atomic<uint32_t> lastRecentCacheFlushCheckMs{0};
std::atomic<bool> recentCacheFlushTimerStarted{false};
std::atomic<bool> recentCacheLoaded{false};
std::atomic<uint8_t> diagnosticQzssCno[MAX_MICHIBIKI_SV_ID] = {};
std::atomic<uint8_t> lastQzssCno[MAX_MICHIBIKI_SV_ID] = {};
std::atomic<uint32_t> lastL1SBySatelliteMs[MAX_MICHIBIKI_SV_ID] = {};
std::atomic<uint8_t> lastMessageTypeBySatellite[MAX_MICHIBIKI_SV_ID] = {};
std::atomic<bool> hasL1SBySatellite[MAX_MICHIBIKI_SV_ID] = {};
uint32_t lastNodeHeardUpdateMs = 0;
bool hasNodeHeardUpdate = false;

uint8_t channelIndex = NO_CHANNEL;
// Default off on every device; screen toggle or l1s-cmd enables it (persisted settings kept).
std::atomic<bool> enabled{false};
std::atomic<bool> forwardingEnabled{false};
std::atomic<bool> wakeOnMessageEnabled{true};
std::atomic<bool> compactDisplayEnabled{true};
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
std::atomic<int> t1000ePostingChannel{-1};
std::atomic<bool> t1000eForwarding{false};
std::atomic<bool> t1000eDedupBypass{false};
#endif

bool receptionEnabled()
{
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
    return enabled.load() || t1000eForwarding.load();
#else
    return enabled.load();
#endif
}

std::atomic<bool> cancelForwarding{false};
std::atomic<uint8_t> postingHop{0};
std::atomic<bool> postingMqtt{false};
std::atomic<bool> cmdChannelMigrated{false};
std::atomic<bool> cmdSettingsLoaded{false};
std::atomic<bool> m10Detected{false};
std::atomic<bool> settingsLoaded{false};
std::atomic<bool> parserResetPending{false};
std::atomic<bool> hasCapturedSatellite{false};
std::atomic<uint32_t> lastCaptureMs{0};
std::atomic<uint8_t> lastCaptureSvId{0};
std::atomic<bool> hasSatelliteReport{false};
std::atomic<uint32_t> lastSatelliteReportMs{0};
uint32_t lastDiagnosticLogMs = 0;
uint32_t sfrbxMessages = 0;
uint32_t sfrbxChecksumErrors = 0;
uint32_t sfrbxOversizeMessages = 0;
uint32_t sfrbxLengthErrors = 0;
uint32_t nonL1sSfrbxMessages = 0;
uint32_t l1sSfrbxMessages = 0;
uint32_t qzssSfrbxBySatelliteSignal[MAX_MICHIBIKI_SV_ID][2] = {};
uint32_t l1sWordCountErrors = 0;
uint32_t l1sPreambleRejects = 0;
uint32_t l1sPreambleMatches = 0;
uint32_t l1sCrcRejects = 0;
uint32_t l1sCrcMatches = 0;
uint32_t l1sMessageTypeCounts[64] = {};
uint32_t l1sFramesBySatellite[MAX_MICHIBIKI_SV_ID] = {};
uint32_t lastValidL1SMs = 0;
uint32_t lastMt43Or44Ms = 0;
bool hasValidL1S = false;
bool hasMt43Or44 = false;

struct SettingsRecord {
    uint32_t magic;
    uint8_t version;
    uint8_t enabled;
    uint8_t forwarding;
    uint8_t displayFlags;
};
static_assert(sizeof(SettingsRecord) == 8);

void loadSettings()
{
    if (settingsLoaded.exchange(true))
        return;

#ifdef FSCom
    {
        concurrency::LockGuard guard(spiLock);
        if (!FSCom.exists(SETTINGS_FILE_NAME))
            return;
    }

    SettingsRecord record = {};
    size_t bytesRead = 0;
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
    if (EncryptedStorage::isLockdownActive()) {
        if (!EncryptedStorage::readAndDecrypt(SETTINGS_FILE_NAME, reinterpret_cast<uint8_t *>(&record), sizeof(record),
                                              bytesRead))
            return;
    } else
#endif
    {
        concurrency::LockGuard guard(spiLock);
        auto file = FSCom.open(SETTINGS_FILE_NAME, FILE_O_READ);
        if (!file)
            return;
        bytesRead = file.read(reinterpret_cast<uint8_t *>(&record), sizeof(record));
        file.close();
    }

    const bool supportedVersion = (record.version == 1 && record.forwarding == 0 && record.displayFlags == 0) ||
                                  (record.version == 2 && record.displayFlags == 0) ||
                                  (record.version == 3 && record.displayFlags <= 1) ||
                                  (record.version == SETTINGS_VERSION && record.displayFlags <= 3);
    if (bytesRead == sizeof(record) && record.magic == SETTINGS_MAGIC && supportedVersion) {
        enabled.store(record.enabled != 0);
        forwardingEnabled.store(record.forwarding == 1);
        if (record.version >= 3)
            wakeOnMessageEnabled.store((record.displayFlags & 1) != 0);
        if (record.version == SETTINGS_VERSION)
            compactDisplayEnabled.store((record.displayFlags & 2) != 0);
    }
#endif
}

bool saveSettings()
{
#ifdef FSCom
    const SettingsRecord record = {
        SETTINGS_MAGIC, SETTINGS_VERSION, static_cast<uint8_t>(enabled.load()), static_cast<uint8_t>(forwardingEnabled.load()),
        static_cast<uint8_t>((wakeOnMessageEnabled.load() ? 1 : 0) | (compactDisplayEnabled.load() ? 2 : 0))};
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
    if (EncryptedStorage::isLockdownActive()) {
        if (!EncryptedStorage::isUnlocked()) {
            LOG_WARN("Can't save QZSS L1S setting while storage is locked");
            return false;
        }
        return EncryptedStorage::encryptAndWrite(SETTINGS_FILE_NAME, reinterpret_cast<const uint8_t *>(&record), sizeof(record),
                                                 true);
    }
#endif
    {
        concurrency::LockGuard guard(spiLock);
        FSCom.mkdir("/prefs");
    }
    auto file = SafeFile(SETTINGS_FILE_NAME, true);
    return file.write(reinterpret_cast<const uint8_t *>(&record), sizeof(record)) == sizeof(record) && file.close();
#else
    return true;
#endif
}

// /prefs/l1s_cmd.dat v2 shares remote/lang (L1sCommandModule) with hop/mqttOk/channelMigrated (QzssDcr).
constexpr char CMD_SETTINGS_FILE_NAME[] = "/prefs/l1s_cmd.dat";
constexpr uint32_t CMD_SETTINGS_MAGIC = 0x4c31434d; // "L1CM"
struct CmdSettingsRecord {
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
static_assert(sizeof(CmdSettingsRecord) == 12);

bool readCmdSettingsRecord(CmdSettingsRecord &record)
{
    record = {};
#ifdef FSCom
    size_t bytesRead = 0;
    {
        concurrency::LockGuard guard(spiLock);
        if (!FSCom.exists(CMD_SETTINGS_FILE_NAME))
            return false;
        auto file = FSCom.open(CMD_SETTINGS_FILE_NAME, FILE_O_READ);
        if (!file)
            return false;
        bytesRead = file.read(reinterpret_cast<uint8_t *>(&record), sizeof(record));
        file.close();
    }
    if (record.magic != CMD_SETTINGS_MAGIC)
        return false;
    if (record.version == 1)
        return bytesRead >= 8;
    return record.version == 2 && bytesRead == sizeof(record);
#else
    return false;
#endif
}

void loadCmdSettings()
{
    if (cmdSettingsLoaded.exchange(true))
        return;
    CmdSettingsRecord record;
    if (readCmdSettingsRecord(record) && record.version == 2) {
        postingHop.store(record.hop <= 7 ? record.hop : 0);
        postingMqtt.store(record.mqttOk != 0);
        cmdChannelMigrated.store(record.channelMigrated != 0);
    }
}

bool saveCmdSettings()
{
#ifdef FSCom
    CmdSettingsRecord record;
    const bool hadRecord = readCmdSettingsRecord(record);
    record.magic = CMD_SETTINGS_MAGIC;
    record.version = 2;
    if (!hadRecord) {
        record.remoteAllowed = 0;
        record.langEnglish = 0;
    }
    record.reserved1 = 0;
    record.hop = postingHop.load();
    record.mqttOk = postingMqtt.load() ? 1 : 0;
    record.channelMigrated = cmdChannelMigrated.load() ? 1 : 0;
    record.reserved2 = 0;
    {
        concurrency::LockGuard guard(spiLock);
        FSCom.mkdir("/prefs");
    }
    auto file = SafeFile(CMD_SETTINGS_FILE_NAME, true);
    size_t written = 0;
    {
        concurrency::LockGuard guard(spiLock);
        written = file.write(reinterpret_cast<const uint8_t *>(&record), sizeof(record));
    }
    return written == sizeof(record) && file.close();
#else
    return true;
#endif
}

bool isEmptyChannelSettings(const meshtastic_ChannelSettings &settings)
{
    return settings.channel_num == 0 && settings.psk.size == 0 && settings.name[0] == '\0' && settings.id == 0 &&
           !settings.uplink_enabled && !settings.downlink_enabled && !settings.has_module_settings &&
           settings.module_settings.position_precision == 0 && !settings.module_settings.is_muted && !settings.use_aead;
}

enum class ParserState : uint8_t { Sync1, Sync2, Class, Id, LengthLow, LengthHigh, Payload, ChecksumA, ChecksumB };

struct UbxParser {
    ParserState state = ParserState::Sync1;
    uint8_t messageClass = 0;
    uint8_t messageId = 0;
    uint8_t checksumA = 0;
    uint8_t checksumB = 0;
    uint8_t receivedChecksumA = 0;
    uint16_t length = 0;
    uint16_t position = 0;
    uint8_t payload[MAX_UBX_PAYLOAD] = {};
    bool payloadTooLarge = false;

    void reset()
    {
        state = ParserState::Sync1;
        length = 0;
        position = 0;
        payloadTooLarge = false;
    }

    void checksum(uint8_t byte)
    {
        checksumA = static_cast<uint8_t>(checksumA + byte);
        checksumB = static_cast<uint8_t>(checksumB + checksumA);
    }

#if GPS_DEBUG
    void logL1s(uint8_t receivedChecksumB, bool checksumValid) const
    {
        constexpr uint16_t maxLength = 8 + 9 * 4;
        if (payloadTooLarge || messageClass != 0x02 || messageId != 0x13 || (length != 8 + 8 * 4 && length != maxLength) ||
            payload[0] != 5 || payload[2] != 1)
            return;
        const unsigned messageType = payload[10] >> 2;
        if (checksumValid && messageType != 43 && messageType != 44)
            return;

        uint8_t wire[6 + maxLength + 2] = {
            0xB5, 0x62, messageClass, messageId, static_cast<uint8_t>(length), static_cast<uint8_t>(length >> 8)};
        std::memcpy(wire + 6, payload, length);
        wire[6 + length] = receivedChecksumA;
        wire[7 + length] = receivedChecksumB;
        char hex[2 * sizeof(wire) + 1];
        formatGpsHex(wire, 8 + length, hex);
        LOG_DEBUG_GPS("M10 UART UBX-RXM-SFRBX MT%u SV%u %s raw: %s", messageType, 192u + payload[1],
                      checksumValid ? "valid" : "invalid", hex);
    }
#endif
};

UbxParser parser;

uint32_t crc24q(const uint8_t *frame)
{
    uint32_t crc = 0;
    for (uint16_t bit = 0; bit < 226; ++bit) {
        const bool feedback = ((crc >> 23) & 1) != getBit(frame, bit);
        crc = (crc << 1) & CRC24_MASK;
        if (feedback)
            crc ^= CRC24Q_POLY;
    }
    return crc;
}

bool validateL1sFrame(const uint8_t *frame, uint32_t &preambleRejects, uint32_t &preambleMatches, uint32_t &crcRejects,
                      uint32_t &crcMatches)
{
    const uint8_t preamble = frame[0];
    if (preamble != L1S_PREAMBLES[0] && preamble != L1S_PREAMBLES[1] && preamble != L1S_PREAMBLES[2]) {
        ++preambleRejects;
        return false;
    }
    ++preambleMatches;
    if (crc24q(frame) != getBits(frame, 226, 24)) {
        ++crcRejects;
        return false;
    }
    ++crcMatches;
    return true;
}

std::atomic<uint16_t> qzssSatelliteData[MAX_MICHIBIKI_SV_ID] = {};

// Local-only identity attributes DCR chat without making QZSS a radio peer.
bool isMichibikiNode(const meshtastic_NodeInfoLite *node)
{
    if (!node || node->num != MICHIBIKI_NODE_NUM || !nodeInfoLiteHasUser(node) || node->public_key.size != 0 ||
        !nodeInfoLiteHasIsUnmessagable(node))
        return false;

    return std::strcmp(node->long_name, "Michibiki") == 0 && std::strcmp(node->short_name, "QZSS") == 0;
}

void sendMichibikiIdentityToPhone();

bool registerMichibikiNode(uint8_t svId)
{
    if (!nodeDB || svId == 0 || svId > MAX_MICHIBIKI_SV_ID)
        return false;

    const NodeNum nodeNum = MICHIBIKI_NODE_NUM;
    const meshtastic_NodeInfoLite *existing = nodeDB->getMeshNode(nodeNum);
    if (existing && !isMichibikiNode(existing))
        return false;
    if (existing && existing->channel == channelIndex && existing->hw_model == meshtastic_HardwareModel_UNSET &&
        existing->role == meshtastic_Config_DeviceConfig_Role_CLIENT && !nodeInfoLiteIsLicensed(existing) &&
        !nodeInfoLiteIsUnmessagable(existing))
        return true;

    meshtastic_User qzss = meshtastic_User_init_zero;
    std::snprintf(qzss.short_name, sizeof(qzss.short_name), "QZSS");
    std::snprintf(qzss.long_name, sizeof(qzss.long_name), "Michibiki");
    qzss.hw_model = meshtastic_HardwareModel_UNSET;
    qzss.role = meshtastic_Config_DeviceConfig_Role_CLIENT;
    qzss.has_is_unmessagable = true;
    qzss.is_unmessagable = false;
    nodeDB->updateLocalUser(nodeNum, qzss, channelIndex);
    if (!isMichibikiNode(nodeDB->getMeshNode(nodeNum)))
        return false;
    // Announce once on registration or attribute change; NodeDB sync resolves the name on connect.
    sendMichibikiIdentityToPhone();
    return true;
}

void sendMichibikiIdentityToPhone()
{
    if (!nodeDB || !router || !service)
        return;

    const auto *node = nodeDB->getMeshNode(MICHIBIKI_NODE_NUM);
    if (!isMichibikiNode(node))
        return;

    meshtastic_MeshPacket *packet = router->allocForSending();
    if (!packet)
        return;

    const meshtastic_User satellite = TypeConversions::ConvertToUser(node);
    packet->from = MICHIBIKI_NODE_NUM;
    packet->to = 0xffffffff;
    packet->channel = channelIndex < MAX_NUM_CHANNELS ? channelIndex : 0;
    if (!packet->has_rx_time)
        packet->rx_time = Time::getUptimeSecs();
    packet->decoded.portnum = meshtastic_PortNum_NODEINFO_APP;
    packet->decoded.want_response = false;
    packet->decoded.payload.size = pb_encode_to_bytes(packet->decoded.payload.bytes, sizeof(packet->decoded.payload.bytes),
                                                      &meshtastic_User_msg, &satellite);
    if (!packet->decoded.payload.size) {
        service->releaseToPool(packet);
        return;
    }
    service->sendToPhone(packet);
}

void recordMichibikiReception()
{
    if (hasNodeHeardUpdate && !Throttle::hasElapsed(lastNodeHeardUpdateMs, NODE_HEARD_UPDATE_INTERVAL_MS))
        return;

    lastNodeHeardUpdateMs = Time::stampMillis();
    hasNodeHeardUpdate = true;
    meshtastic_MeshPacket packet = meshtastic_MeshPacket_init_zero;
    packet.which_payload_variant = meshtastic_MeshPacket_decoded_tag;
    packet.from = MICHIBIKI_NODE_NUM;
    packet.rx_time = getValidTime(RTCQualityFromNet);
    packet.has_rx_time = packet.rx_time != 0;
    if (!packet.has_rx_time)
        packet.rx_time = Time::getUptimeSecs();
    nodeDB->updateFrom(packet);
}

struct PendingReport {
    uint64_t id;
    uint32_t due;
    uint8_t nextPart = 0;
    bool started = false;
    std::deque<std::string> parts;
};

struct IncomingPart {
    std::string text;
    PacketId packetId = 0;
};

struct IncomingReport {
    NodeNum sender;
    uint8_t channel;
    uint8_t total;
    bool loRa;
    bool dcx;
    uint32_t lastPartAt;
    uint64_t id;
    bool hasId;
    uint16_t visibleId;
    bool hasVisibleId;
    std::array<IncomingPart, MAX_DECODED_QZSS_MESSAGES> parts;
};

std::deque<PendingReport> pendingReports;
std::deque<IncomingReport> incomingReports;
std::atomic<PacketId> queuedPacket{0};
enum class TxResult : uint8_t { Pending, Sending, Sent, Released };
std::atomic<TxResult> txResult{TxResult::Pending};
uint32_t queuedAt = 0;

uint8_t effectiveChannel();

bool canForward()
{
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
    return LORA_FORWARDING_AVAILABLE && receptionEnabled() && t1000eForwarding.load() && effectiveChannel() != NO_CHANNEL &&
           !cancelForwarding.load();
#else
    return LORA_FORWARDING_AVAILABLE && enabled.load() && forwardingEnabled.load() && !cancelForwarding.load();
#endif
}

uint8_t effectiveChannel()
{
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
    const int appChannel = t1000ePostingChannel.load();
    if (appChannel > 0 && appChannel < channelFile.channels_count &&
        channels.getByIndex(appChannel).role == meshtastic_Channel_Role_SECONDARY)
        return static_cast<uint8_t>(appChannel);
    return NO_CHANNEL;
#else
    return channelIndex;
#endif
}

#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
// Local-only display channel when ch=0: l1s-cmd if present, never primary channel 0.
uint8_t localDisplayChannel()
{
    for (int i = 0; i < channelFile.channels_count; i++) {
        const auto &channel = channels.getByIndex(i);
        if (channel.role != meshtastic_Channel_Role_DISABLED && channel.has_settings &&
            strcasecmp(channel.settings.name, "l1s-cmd") == 0)
            return static_cast<uint8_t>(i);
    }
    return NO_CHANNEL;
}
#endif

bool isQzssChannel(uint8_t index)
{
    if (index >= channelFile.channels_count)
        return false;
    const auto &channel = channels.getByIndex(index);
    return channel.role != meshtastic_Channel_Role_DISABLED && channel.has_settings &&
           std::strcmp(channel.settings.name, CHANNEL_NAME) == 0;
}

uint16_t partBit(uint8_t part)
{
    return static_cast<uint16_t>(1U << (part - 1));
}

bool allPartsDisplayed(const RecentReport &report, uint8_t total)
{
    const uint32_t mask = (1U << total) - 1;
    return (report.displayedParts & mask) == mask;
}

uint8_t firstUnsentPart(const RecentReport &report, size_t total)
{
    for (size_t i = 0; i < total; ++i) {
        if (!(report.sentParts & partBit(static_cast<uint8_t>(i + 1))))
            return static_cast<uint8_t>(i);
    }
    return static_cast<uint8_t>(total);
}

uint32_t recentCacheChecksum(const PersistedRecentCache &cache)
{
    const auto *bytes = reinterpret_cast<const uint8_t *>(&cache);
    uint32_t checksum = 2166136261U;
    for (size_t i = 0; i < sizeof(cache) - sizeof(cache.checksum); ++i)
        checksum = (checksum ^ bytes[i]) * 16777619U;
    return checksum;
}

void clearRecentCache()
{
    RecentReports::EntryArray empty{};
    chatBuffers->recent.restore(empty, 0);
    recentCacheDirty.store(true);
}

bool shouldFlushOnLoRa()
{
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
    return !t1000eDedupBypass.load();
#else
    return true;
#endif
}

bool loadRecentCache()
{
#ifdef FSCom
    concurrency::LockGuard cacheGuard(&recentCachePersistenceLock);
    {
        concurrency::LockGuard spiGuard(spiLock);
        if (!FSCom.exists(RECENT_CACHE_FILE_NAME))
            return false;
    }

    auto &record = recentCacheFileBuffer;
    record = {};
    size_t bytesRead = 0;
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
    if (EncryptedStorage::isLockdownActive()) {
        if (!EncryptedStorage::readAndDecrypt(RECENT_CACHE_FILE_NAME, reinterpret_cast<uint8_t *>(&record), sizeof(record),
                                              bytesRead))
            return false;
    } else
#endif
    {
        concurrency::LockGuard spiGuard(spiLock);
        auto file = FSCom.open(RECENT_CACHE_FILE_NAME, FILE_O_READ);
        if (!file)
            return false;
        bytesRead = file.read(reinterpret_cast<uint8_t *>(&record), sizeof(record));
        file.close();
    }

    const auto invalidCache = [&] {
        clearRecentCache();
        LOG_WARN("Discarding invalid QZSS recent-message cache");
        return false;
    };
    if (bytesRead != sizeof(record) || record.magic != RECENT_CACHE_MAGIC || record.version != RECENT_CACHE_VERSION ||
        record.reserved != 0 || record.nextIndex >= RecentReports::CAPACITY || record.count > RecentReports::CAPACITY ||
        record.checksum != recentCacheChecksum(record))
        return invalidCache();

    RecentReports::EntryArray entries{};
    size_t count = 0;
    for (size_t i = 0; i < RecentReports::CAPACITY; ++i) {
        const auto &stored = record.entries[i];
        if (stored.flags & ~RECENT_KNOWN_FLAGS)
            return invalidCache();
        if (!(stored.flags & RECENT_USED_FLAG))
            continue;

        entries[i] = {stored.id,
                      stored.displayedParts,
                      true,
                      static_cast<bool>(stored.flags & RECENT_ON_LORA_FLAG),
                      static_cast<bool>(stored.flags & RECENT_DISPLAY_COMPLETE_FLAG),
                      0};
        ++count;
    }
    if (count != record.count)
        return invalidCache();

    chatBuffers->recent.restore(entries, record.nextIndex);
    recentCacheDirty.store(false);
    return true;
#else
    return false;
#endif
}

void tryLoadRecentCache()
{
    if (recentCacheLoaded.load())
        return;
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
    if (EncryptedStorage::isLockdownActive() && !EncryptedStorage::isUnlocked())
        return;
#endif
    recentCacheLoaded.store(true);
    loadRecentCache();
}

bool saveRecentCache(bool force = false)
{
    const uint32_t now = Time::getMillis();
    if (!recentCacheFlushTimerStarted.load()) {
        lastRecentCacheFlushCheckMs.store(now);
        recentCacheFlushTimerStarted.store(true);
        if (!force)
            return true;
    }
    if (!force && !Throttle::hasElapsed(lastRecentCacheFlushCheckMs.load(), RECENT_CACHE_FLUSH_INTERVAL_MS))
        return true;
    lastRecentCacheFlushCheckMs.store(now);
    if (!recentCacheDirty.exchange(false))
        return true;
#ifdef FSCom
    concurrency::LockGuard cacheGuard(&recentCachePersistenceLock);
    auto &record = recentCacheFileBuffer;
    record = {};
    record.magic = RECENT_CACHE_MAGIC;
    record.version = RECENT_CACHE_VERSION;
    record.nextIndex = static_cast<uint8_t>(chatBuffers->recent.nextIndex());
    const auto &entries = chatBuffers->recent.entries();
    for (size_t i = 0; i < RecentReports::CAPACITY; ++i) {
        const auto &recent = entries[i];
        if (!recent.used)
            continue;
        auto &stored = record.entries[i];
        stored.id = recent.id;
        stored.displayedParts = recent.displayedParts;
        stored.flags = RECENT_USED_FLAG | (recent.onLoRa ? RECENT_ON_LORA_FLAG : 0) |
                       (recent.displayComplete ? RECENT_DISPLAY_COMPLETE_FLAG : 0);
        ++record.count;
    }
    record.checksum = recentCacheChecksum(record);

    bool saved = false;
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
    if (EncryptedStorage::isLockdownActive()) {
        saved = EncryptedStorage::isUnlocked() &&
                EncryptedStorage::encryptAndWrite(RECENT_CACHE_FILE_NAME, reinterpret_cast<const uint8_t *>(&record),
                                                  sizeof(record), true);
    } else
#endif
    {
        {
            concurrency::LockGuard spiGuard(spiLock);
            FSCom.mkdir("/prefs");
        }
        auto file = SafeFile(RECENT_CACHE_FILE_NAME, true);
        const bool written = file.write(reinterpret_cast<const uint8_t *>(&record), sizeof(record)) == sizeof(record);
        const bool closed = file.close();
        saved = written && closed;
    }
    if (!saved) {
        recentCacheDirty.store(true);
        LOG_WARN("Failed to save QZSS recent-message cache");
    }
    return saved;
#else
    return true;
#endif
}

// iOS sorts equal receive times by packet ID, so keep split report parts ordered by display time.
uint32_t latestDisplayRxTime()
{
    const uint32_t epochTime = getValidTime(RTCQualityFromNet);
    return epochTime ? epochTime : Time::getUptimeSecs();
}

uint32_t orderedPartRxTime(uint32_t latestTime, size_t partIndex, size_t partCount)
{
    latestTime = std::max(latestTime, static_cast<uint32_t>(partCount));
    return latestTime - static_cast<uint32_t>(partCount - partIndex - 1);
}

bool publishChat(std::string_view text, NodeNum sender, uint8_t channel, bool loRa, PacketId id = 0, uint32_t rxTime = 0)
{
    auto *packet = router->allocForSending();
    if (!packet)
        return false;
    packet->from = sender;
    packet->channel = channel;
    if (id)
        packet->id = id;
    if (rxTime)
        packet->rx_time = rxTime;
    packet->transport_mechanism = loRa ? meshtastic_MeshPacket_TransportMechanism_TRANSPORT_LORA
                                       : meshtastic_MeshPacket_TransportMechanism_TRANSPORT_INTERNAL;
    packet->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
    packet->decoded.payload.size = text.size();
    std::memcpy(packet->decoded.payload.bytes, text.data(), text.size());
#if defined(MESHTASTIC_INCLUDE_INKHUD)
    if (messageStore.tryAddFromPacket(*packet) && textMessageModule)
        textMessageModule->notifyObservers(packet);
#elif HAS_SCREEN || defined(MESHTASTIC_INCLUDE_NICHE_GRAPHICS)
    messageStore.tryAddFromPacket(*packet);
#endif
    char line[sizeof(packet->decoded.payload.bytes) + 1];
    const size_t copyLen = std::min(text.size(), sizeof(packet->decoded.payload.bytes));
    std::replace_copy_if(text.begin(), text.begin() + copyLen, line, [](char c) { return c == '\r' || c == '\n'; }, ' ');
    line[copyLen] = '\0';
    LOG_INFO("QZSS chat id=0x%08lx from=0x%08lx: %s", static_cast<unsigned long>(packet->id), static_cast<unsigned long>(sender),
             line);
    service->sendToPhone(packet);
    return true;
}

class ForwardingThread : public concurrency::OSThread, private RadioTxHook
{
  public:
    ForwardingThread() : concurrency::OSThread("QZSS forward") {}

  private:
    PreTxAction beforeTransmit(RadioInterface *, meshtastic_MeshPacket *packet) override
    {
        return packet && isFromUs(packet) && packet->id == queuedPacket.load() && !canForward() ? PRETX_DROP : PRETX_SEND;
    }

    void onTransmit(const meshtastic_MeshPacket *packet, bool completed) override
    {
        if (packet->id == queuedPacket.load() && isFromUs(packet))
            txResult.store(completed ? TxResult::Sent : TxResult::Sending);
    }

    void packetReleased(RadioInterface *, const meshtastic_MeshPacket *packet) override
    {
        if (packet->id == queuedPacket.load() && isFromUs(packet) && txResult.load() != TxResult::Sent)
            txResult.store(TxResult::Released);
    }

    int32_t runOnce() override;
};

ForwardingThread *forwardingThread = nullptr;

void wakeForwarding()
{
    if (forwardingThread)
        forwardingThread->setIntervalFromNow(0);
}

void cancelMatchingReport(uint64_t id)
{
    for (auto report = pendingReports.begin(); report != pendingReports.end(); ++report) {
        if (report->id != id)
            continue;
        if (report == pendingReports.begin()) {
            if (const auto packetId = queuedPacket.exchange(0))
                service->cancelSending(packetId);
        }
        pendingReports.erase(report);
        return;
    }
}

void deferForwarding(uint32_t now)
{
    if (pendingReports.empty())
        return;
    if (const auto queued = queuedPacket.load(); queued && service->cancelSending(queued)) {
        queuedPacket.store(0);
        auto &front = pendingReports.front();
        if (auto *recent = chatBuffers ? chatBuffers->recent.find(front.id) : nullptr)
            front.nextPart = firstUnsentPart(*recent, front.parts.size());
        else
            front.nextPart = 0;
        front.started = false;
        front.due = now + static_cast<uint32_t>(random(FORWARD_WAIT_MS + 1));
    }
}

void wakeScreenForAlert(uint8_t channel)
{
    if (channel < channelFile.channels_count && channels.getByIndex(channel).settings.module_settings.is_muted)
        return;
    graphics::showMuiScreenForReceivedMessage();
    if (shouldWakeOnReceivedMessage())
        powerFSM.trigger(EVENT_RECEIVED_MSG);
}

void notifyNewReport(uint8_t channel)
{
    wakeScreenForAlert(channel);
    if (externalNotificationModule)
        externalNotificationModule->startNotification(false);
}

void publishIncoming(const IncomingReport &incoming)
{
    RecentReport *report = nullptr;
    bool flushNow = false;
    if (incoming.hasId) {
        report = &chatBuffers->recent.remember(incoming.id);
        if (incoming.loRa) {
            if (!report->onLoRa) {
                recentCacheDirty.store(true);
                flushNow = shouldFlushOnLoRa();
            }
            report->onLoRa = true;
            cancelMatchingReport(incoming.id);
        }
        recentCacheDirty.store(true);
        if (report->displayComplete) {
            saveRecentCache(flushNow);
            return;
        }
    }
    const bool firstDisplay = !report || report->displayedParts == 0;
    bool displayed = false;
    const uint32_t latestRxTime = latestDisplayRxTime();
    for (uint8_t i = 0; i < incoming.total; ++i) {
        const auto mask = partBit(i + 1);
        const auto &part = incoming.parts[i];
        if ((!report || !(report->displayedParts & mask)) &&
            publishChat(part.text, incoming.sender, incoming.channel, incoming.loRa, part.packetId,
                        orderedPartRxTime(latestRxTime, i, incoming.total))) {
            if (report)
                report->displayedParts |= mask;
            displayed = true;
        }
    }
    if (report) {
        report->displayComplete = allPartsDisplayed(*report, incoming.total);
        recentCacheDirty.store(true);
    }
    if (firstDisplay && displayed)
        notifyNewReport(incoming.channel);
    saveRecentCache(flushNow);
}

int32_t ForwardingThread::runOnce()
{
    tryLoadRecentCache();
    saveRecentCache();
    for (auto incoming = incomingReports.begin(); incoming != incomingReports.end();) {
        if (Throttle::hasElapsed(incoming->lastPartAt, MULTIPART_TIMEOUT_MS)) {
            incoming = incomingReports.erase(incoming);
        } else {
            ++incoming;
        }
    }

    if (cancelForwarding.exchange(false) || !canForward() || effectiveChannel() == NO_CHANNEL) {
        if (const auto id = queuedPacket.exchange(0)) {
            if (txResult.load() == TxResult::Sent && !pendingReports.empty()) {
                auto &front = pendingReports.front();
                if (auto *report = chatBuffers->recent.find(front.id)) {
                    report->sentParts |= partBit(front.nextPart + 1);
                    if (firstUnsentPart(*report, front.parts.size()) >= front.parts.size()) {
                        const bool newlyOnLoRa = !report->onLoRa;
                        if (newlyOnLoRa)
                            recentCacheDirty.store(true);
                        report->onLoRa = true;
                        saveRecentCache(newlyOnLoRa && shouldFlushOnLoRa());
                    }
                }
            }
            service->cancelSending(id);
        }
        pendingReports.clear();
    }
    if (pendingReports.empty())
        return incomingReports.empty() ? 1000 : 25;

    if (const auto id = queuedPacket.load()) {
        const auto result = txResult.load();
        if (result == TxResult::Sending)
            return 25;
        if (result == TxResult::Pending) {
            if (!Throttle::hasElapsed(queuedAt, TX_QUEUE_TIMEOUT_MS))
                return 25;
            service->cancelSending(id);
            LOG_WARN("QZSS transfer expired in LoRa queue");
        }
        queuedPacket.store(0);
        auto &report = pendingReports.front();
        if (result == TxResult::Sent) {
            if (auto *recent = chatBuffers->recent.find(report.id)) {
                recent->sentParts |= partBit(report.nextPart + 1);
                report.nextPart = firstUnsentPart(*recent, report.parts.size());
                if (report.nextPart >= report.parts.size()) {
                    const bool newlyOnLoRa = !recent->onLoRa;
                    if (newlyOnLoRa)
                        recentCacheDirty.store(true);
                    recent->onLoRa = true;
                    saveRecentCache(newlyOnLoRa && shouldFlushOnLoRa());
                    pendingReports.pop_front();
                } else {
                    report.started = true;
                }
            } else if (++report.nextPart >= report.parts.size()) {
                pendingReports.pop_front();
            } else {
                report.started = true;
            }
        } else {
            pendingReports.pop_front();
        }
    }
    if (pendingReports.empty())
        return incomingReports.empty() ? 1000 : 25;

    if (std::any_of(incomingReports.begin(), incomingReports.end(), [](const auto &report) { return report.loRa; }))
        return 25;

    if (!pendingReports.front().started) {
        const uint32_t now = Time::getMillis();
        const auto ready = std::find_if(pendingReports.begin(), pendingReports.end(),
                                        [now](const auto &report) { return Throttle::deadlinePassedAt(now, report.due); });
        if (ready == pendingReports.end()) {
            uint32_t wait = FORWARD_WAIT_MS;
            for (const auto &report : pendingReports)
                wait = std::min(wait, report.due - now);
            return wait;
        }
        std::rotate(pendingReports.begin(), ready, std::next(ready));
    }

    const auto &report = pendingReports.front();
    const uint8_t sendChannel = effectiveChannel();
    if (sendChannel == NO_CHANNEL || !canForward()) {
        pendingReports.clear();
        return 1000;
    }
    if (auto *packet = router->allocForSending()) {
        packet->channel = sendChannel;
        // Presetting has_bitfield makes Router::perhapsEncode() keep this ok_to_mqtt value.
        packet->hop_limit = postingHop.load();
        packet->decoded.has_bitfield = true;
        packet->decoded.bitfield = postingMqtt.load() ? 1 : 0;
        packet->want_ack = false;
        packet->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
        const auto &text = report.parts[report.nextPart];
        packet->decoded.payload.size = text.size();
        std::memcpy(packet->decoded.payload.bytes, text.data(), text.size());
        queuedAt = Time::getMillis();
        txResult.store(TxResult::Pending);
        queuedPacket.store(packet->id);
        if (service->sendToMesh(packet) != ERRNO_OK) {
            queuedPacket.store(0);
            pendingReports.pop_front();
            LOG_WARN("Could not queue QZSS LoRa transfer");
        }
    }
    return 25;
}

void processL1sFrame(const uint8_t *frame, uint8_t svId)
{
    const uint32_t now = Time::getMillis();
    lastValidL1SMs = now;
    hasValidL1S = true;
    const uint8_t messageType = static_cast<uint8_t>(getBits(frame, 8, 6));
    if (svId > 0 && svId <= MAX_MICHIBIKI_SV_ID) {
        ++l1sFramesBySatellite[svId - 1];
        lastL1SBySatelliteMs[svId - 1].store(now);
        lastMessageTypeBySatellite[svId - 1].store(messageType);
        hasL1SBySatellite[svId - 1].store(true);
    }
    const bool qzssNodeRegistered = registerMichibikiNode(svId);
    if (qzssNodeRegistered)
        recordMichibikiReception();

    lastCaptureSvId.store(svId);
    lastCaptureMs.store(Time::getMillis());
    hasCapturedSatellite.store(true);

    ++l1sMessageTypeCounts[messageType];
    if (messageType == 63 || (messageType != 43 && messageType != 44))
        return;

    if constexpr (GPS_DEBUG) {
        static constexpr char hexDigits[] = "0123456789ABCDEF";
        char rawFrameHex[32 * 3] = {};
        for (size_t i = 0; i < 32; ++i) {
            const size_t position = i * 3;
            rawFrameHex[position] = hexDigits[frame[i] >> 4];
            rawFrameHex[position + 1] = hexDigits[frame[i] & 0x0F];
            if (i + 1 < 32)
                rawFrameHex[position + 2] = ' ';
        }
        LOG_INFO("QZSS MT%u SV%u raw: %s", static_cast<unsigned>(messageType), static_cast<unsigned>(192 + svId), rawFrameHex);
    }

    lastMt43Or44Ms = now;
    hasMt43Or44 = true;
#if defined(M5STACK_UNITC6L) && defined(HAS_RGB_LED)
    if (ambientLightingThread)
        ambientLightingThread->flashLighting(QZSS_DCR_LED_ALERT_MS, 255, 0, 0);
#endif
    if (messageType == 44 && isDcxNullMessage(frame))
        return;

    const uint8_t postChannel = effectiveChannel();
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
    const uint8_t displayChannel = postChannel == NO_CHANNEL ? localDisplayChannel() : postChannel;
#else
    // Screen devices fall back to local ch 0 display when no posting channel exists (never forwarded).
    const uint8_t displayChannel = postChannel == NO_CHANNEL ? 0 : postChannel;
#endif
    const bool canPublish = chatBuffers && router && service;
    if (!canPublish)
        return;

    tryLoadRecentCache();
    const uint64_t id = reportId(frame);
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
    const bool dedupBypass = t1000eDedupBypass.load();
#else
    constexpr bool dedupBypass = false;
#endif
    const auto shouldForward = [&](const RecentReport *report) {
        const auto alreadyPending =
            std::any_of(pendingReports.begin(), pendingReports.end(), [&](const auto &pending) { return pending.id == id; });
        return canForward() && (dedupBypass || !report || !report->onLoRa) && !alreadyPending;
    };
    auto *cached = chatBuffers->recent.find(id);
    const bool needsForwarding = shouldForward(cached);
    if (!dedupBypass && cached && cached->displayComplete && !needsForwarding)
        return;

    auto &messages = chatBuffers->decoded;
    messages.tailReserve = 0;
    if (!formatReport(frame, messageType, id, messages))
        return;
    if (needsForwarding && messages.length[messages.count - 1] + REPORT_ID_SUFFIX_SIZE >= DCR_CHAT_CAPACITY) {
        messages.tailReserve = REPORT_ID_SUFFIX_SIZE + 1;
        if (!formatReport(frame, messageType, id, messages))
            return;
    }

    auto &report = chatBuffers->recent.remember(id);
    if (dedupBypass) {
        report.displayedParts = 0;
        report.sentParts = 0;
        report.displayComplete = false;
        report.onLoRa = false;
    }
    recentCacheDirty.store(true);

    const bool firstDisplay = report.displayedParts == 0;
    bool displayed = false;
    const uint32_t latestRxTime = latestDisplayRxTime();

    for (uint8_t i = 0; i < messages.count; ++i) {
        const auto mask = partBit(i + 1);
        if (report.displayComplete || (report.displayedParts & mask))
            continue;
        if (displayChannel == NO_CHANNEL) {
            report.displayedParts |= mask;
            displayed = true;
        } else if (publishChat({messages.text[i], messages.length[i]},
                               qzssNodeRegistered ? MICHIBIKI_NODE_NUM : nodeDB->getNodeNum(), displayChannel, false, 0,
                               orderedPartRxTime(latestRxTime, i, messages.count))) {
            report.displayedParts |= mask;
            displayed = true;
        }
    }
    report.displayComplete |= allPartsDisplayed(report, messages.count);
    recentCacheDirty.store(true);
    if (firstDisplay && displayed)
        notifyNewReport(displayChannel);

    if (needsForwarding) {
        const uint8_t startPart = firstUnsentPart(report, messages.count);
        if (startPart >= messages.count) {
            const bool newlyOnLoRa = !report.onLoRa;
            if (newlyOnLoRa)
                recentCacheDirty.store(true);
            report.onLoRa = true;
            saveRecentCache(newlyOnLoRa && shouldFlushOnLoRa());
            return;
        }
        if (pendingReports.size() < MAX_PENDING_REPORTS) {
            auto &pending = pendingReports.emplace_back(
                PendingReport{id, now + static_cast<uint32_t>(random(FORWARD_WAIT_MS + 1)), startPart, false, {}});
            for (uint8_t i = 0; i < messages.count; ++i)
                pending.parts.emplace_back(messages.text[i], messages.length[i]);
            auto &lastPart = pending.parts.back();
            std::array<char, meshtastic_Constants_DATA_PAYLOAD_LEN> taggedPart{};
            uint16_t taggedLength = static_cast<uint16_t>(lastPart.size());
            std::memcpy(taggedPart.data(), lastPart.data(), lastPart.size());
            if (appendReportId(taggedPart.data(), DCR_CHAT_CAPACITY, taggedLength, id)) {
                lastPart.assign(taggedPart.data(), taggedLength);
                wakeForwarding();
            } else {
                pendingReports.pop_back();
                LOG_WARN("Could not add QZSS report ID to LoRa transfer");
            }
        } else {
            LOG_WARN("QZSS forwarding buffer full");
        }
    }
    saveRecentCache();
}

void publishFrame(const uint8_t *payload)
{
    if (payload[0] == 5) {
        const uint8_t svId = payload[1];
        const uint8_t sigId = payload[2];
        if (svId > 0 && svId <= MAX_MICHIBIKI_SV_ID && sigId <= QZSS_L1S_SIG_ID)
            ++qzssSfrbxBySatelliteSignal[svId - 1][sigId];
    }

    if (payload[0] != 5 || payload[2] != 1) {
        ++nonL1sSfrbxMessages;
        return;
    }
    ++l1sSfrbxMessages;
    if (payload[4] != 8 && payload[4] != 9) {
        ++l1sWordCountErrors;
        return;
    }
    const uint8_t svId = payload[1];

    uint8_t frame[32];
    for (uint8_t word = 0; word < 8; ++word) {
        const uint8_t offset = 8 + word * 4;
        frame[word * 4] = payload[offset + 3];
        frame[word * 4 + 1] = payload[offset + 2];
        frame[word * 4 + 2] = payload[offset + 1];
        frame[word * 4 + 3] = payload[offset];
    }

    if (validateL1sFrame(frame, l1sPreambleRejects, l1sPreambleMatches, l1sCrcRejects, l1sCrcMatches))
        processL1sFrame(frame, svId);
}

void processUbxMessage()
{
    if (parser.messageClass == 0x02 && parser.messageId == 0x13) {
        ++sfrbxMessages;
        if (parser.length >= 8 && parser.length == 8 + static_cast<uint16_t>(parser.payload[4]) * 4)
            publishFrame(parser.payload);
        else
            ++sfrbxLengthErrors;
    } else if (parser.messageClass == 0x01 && parser.messageId == 0x35 && parser.length >= 8) {
        const uint8_t numSvs = parser.payload[5];
        if (parser.length != 8 + static_cast<uint16_t>(numSvs) * 12)
            return;
        uint16_t satellites[MAX_MICHIBIKI_SV_ID] = {};
        uint8_t diagnosticCno[MAX_MICHIBIKI_SV_ID] = {};
        uint8_t receivedSatellite = 0;
        for (uint8_t i = 0; i < numSvs; ++i) {
            const uint8_t *entry = parser.payload + 8 + static_cast<uint16_t>(i) * 12;
            if (entry[0] != 5 || entry[1] == 0 || entry[1] > MAX_MICHIBIKI_SV_ID)
                continue;

            const uint8_t svId = entry[1];
            if (entry[2] == 0)
                continue;
            diagnosticCno[svId - 1] = entry[2];
            lastQzssCno[svId - 1].store(entry[2]);
            receivedSatellite = svId;

            const uint32_t flags = static_cast<uint32_t>(entry[8]) | (static_cast<uint32_t>(entry[9]) << 8) |
                                   (static_cast<uint32_t>(entry[10]) << 16) | (static_cast<uint32_t>(entry[11]) << 24);
            const uint8_t quality = flags & 0x07;
            if (quality < 2)
                continue;

            satellites[svId - 1] = static_cast<uint16_t>(svId) | (static_cast<uint16_t>(entry[2]) << 8);
        }
        if (receivedSatellite && registerMichibikiNode(receivedSatellite))
            recordMichibikiReception();

        for (uint8_t i = 0; i < MAX_MICHIBIKI_SV_ID; ++i) {
            qzssSatelliteData[i].store(satellites[i]);
            diagnosticQzssCno[i].store(diagnosticCno[i]);
        }
        lastSatelliteReportMs.store(Time::getMillis());
        hasSatelliteReport.store(true);
    }
}
} // namespace

bool setupChannel(bool createIfMissing);

void begin()
{
    loadCmdSettings();
    ensureChannel();
    if (!chatBuffers) {
#if defined(ARCH_ESP32) && defined(BOARD_HAS_PSRAM)
        if (auto *memory = ps_malloc(sizeof(ChatBuffers)))
            chatBuffers = new (memory) ChatBuffers{};
#endif
        if (!chatBuffers)
            chatBuffers = new (std::nothrow) ChatBuffers{};
        if (!chatBuffers) {
            LOG_WARN("QZSS chat buffers unavailable");
            return;
        }
    }
    tryLoadRecentCache();
    if (!forwardingThread)
        forwardingThread = new ForwardingThread();
}

bool isDisplayChannel(uint8_t index)
{
    if (isQzssChannel(index))
        return true;
    const uint8_t active = effectiveChannel();
    return active != NO_CHANNEL && index == active;
}

bool isMeshText(const meshtastic_MeshPacket &packet)
{
    if (!chatBuffers || packet.which_payload_variant != meshtastic_MeshPacket_decoded_tag ||
        packet.decoded.portnum != meshtastic_PortNum_TEXT_MESSAGE_APP || !isBroadcast(packet.to) ||
        !isDisplayChannel(packet.channel))
        return false;
    const auto &payload = packet.decoded.payload;
    ChatPart part;
    return payload.size <= sizeof(payload.bytes) &&
           parseChatPart({reinterpret_cast<const char *>(payload.bytes), payload.size}, MAX_DECODED_QZSS_MESSAGES, part);
}

void handleMeshText(const meshtastic_MeshPacket &packet)
{
    tryLoadRecentCache();
    const auto &payload = packet.decoded.payload;
    const std::string_view text{reinterpret_cast<const char *>(payload.bytes), payload.size};
    ChatPart part;
    if (!parseChatPart(text, MAX_DECODED_QZSS_MESSAGES, part))
        return;

    const bool loRa = packet.transport_mechanism == meshtastic_MeshPacket_TransportMechanism_TRANSPORT_LORA;
    const uint32_t now = Time::getMillis();
    if (part.total == 1) {
        RecentReport *report = part.hasId ? &chatBuffers->recent.remember(part.id) : nullptr;
        bool flushNow = false;
        if (report)
            recentCacheDirty.store(true);
        if (report && loRa) {
            if (!report->onLoRa)
                flushNow = shouldFlushOnLoRa();
            report->onLoRa = true;
            cancelMatchingReport(part.id);
            recentCacheDirty.store(true);
        }
        const bool firstDisplay = !report || report->displayedParts == 0;
        if ((!report || !report->displayComplete) && publishChat(part.text, packet.from, packet.channel, loRa, packet.id)) {
            if (report) {
                report->displayedParts |= 1;
                report->displayComplete = true;
                recentCacheDirty.store(true);
            }
            if (firstDisplay)
                notifyNewReport(packet.channel);
        }
        if (!part.hasId && loRa)
            deferForwarding(now);
        saveRecentCache(flushNow);
        return;
    }

    auto incoming = std::find_if(incomingReports.begin(), incomingReports.end(), [&](const auto &report) {
        if (report.sender != packet.from || report.channel != packet.channel || report.loRa != loRa ||
            report.hasVisibleId != part.hasVisibleId)
            return false;
        if (!part.hasVisibleId)
            return report.dcx == part.dcx;
        if (report.visibleId != part.visibleId || report.total != part.total ||
            Throttle::hasElapsed(report.lastPartAt, MULTIPART_TIMEOUT_MS) || (report.hasId && part.hasId && report.id != part.id))
            return false;
        const auto &received = report.parts[part.number - 1];
        return received.text.empty() || received.text == part.text;
    });
    if (!part.hasVisibleId && incoming != incomingReports.end() &&
        (incoming->total != part.total || Throttle::hasElapsed(incoming->lastPartAt, MULTIPART_TIMEOUT_MS) ||
         (part.number == 1 && !incoming->parts[0].text.empty() && incoming->parts[0].packetId != packet.id))) {
        incomingReports.erase(incoming);
        incoming = incomingReports.end();
    }
    if (incoming == incomingReports.end()) {
        if (incomingReports.size() == MAX_RECEIVED_REPORTS)
            incomingReports.pop_front();
        incomingReports.push_back(
            {packet.from, packet.channel, part.total, loRa, part.dcx, now, 0, false, part.visibleId, part.hasVisibleId, {}});
        incoming = std::prev(incomingReports.end());
    }
    if (part.hasId) {
        incoming->id = part.id;
        incoming->hasId = true;
    }
    auto &received = incoming->parts[part.number - 1];
    if (received.text.empty()) {
        received = {std::string(part.text), packet.id};
        incoming->lastPartAt = now;
    }
    if (std::all_of(incoming->parts.begin(), incoming->parts.begin() + incoming->total,
                    [](const auto &entry) { return !entry.text.empty(); })) {
        publishIncoming(*incoming);
        incomingReports.erase(incoming);
    } else if (loRa) {
        deferForwarding(now);
    }
    wakeForwarding();
}

bool setupChannel(bool createIfMissing)
{
    loadSettings();
    if (channelFile.channels_count == 0)
        return false;
    if (channelIndex != NO_CHANNEL)
        return true;

    for (ChannelIndex i = 0; i < channelFile.channels_count; ++i) {
        meshtastic_Channel &channel = channels.getByIndex(i);
        if (channel.has_settings && std::strcmp(channel.settings.name, CHANNEL_NAME) == 0) {
            if (channel.role == meshtastic_Channel_Role_DISABLED) {
                if (!createIfMissing)
                    return false;
                channel.role = meshtastic_Channel_Role_SECONDARY;
                channels.onConfigChanged();
                nodeDB->saveToDisk(SEGMENT_CHANNELS);
            }
            channelIndex = i;
            return true;
        }
    }

    if (!createIfMissing)
        return false;

    for (ChannelIndex i = 1; i < channelFile.channels_count; ++i) {
        meshtastic_Channel &channel = channels.getByIndex(i);
        if (channel.role != meshtastic_Channel_Role_DISABLED ||
            (channel.has_settings && !isEmptyChannelSettings(channel.settings)))
            continue;

        channel = meshtastic_Channel_init_zero;
        channel.index = i;
        channel.role = meshtastic_Channel_Role_SECONDARY;
        channel.has_settings = true;
        std::strncpy(channel.settings.name, CHANNEL_NAME, sizeof(channel.settings.name) - 1);
        channel.settings.psk.size = 0;
        channels.onConfigChanged();
        channelIndex = i;
        nodeDB->saveToDisk(SEGMENT_CHANNELS);
        return true;
    }

    LOG_WARN("No unused channel for QZSS DCR messages");
    return false;
}

void ensureChannel()
{
    loadCmdSettings();
    if (channelIndex == NO_CHANNEL)
        setupChannel(true);
    if (channelIndex == NO_CHANNEL || cmdChannelMigrated.load())
        return;
    // One-time migration: make the auto-created QZSS-DCR channel the default posting destination.
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
    if (channelIndex == 0)
        return; // ch bits cannot express the primary channel; retry later
    unsigned w = config.position.gps_attempt_time;
    if ((w >> 16) != 0x4c53)
        w = 0x4c530000u; // reception stays off (minutes = 0)
    w = (w & ~(7u << 9)) | (static_cast<unsigned>(channelIndex) << 9);
    config.position.gps_attempt_time = w;
    nodeDB->saveToDisk(SEGMENT_CONFIG);
    t1000ePostingChannel.store(channelIndex);
#endif
    if (markChannelDefaultMigrated())
        LOG_INFO("QZSS-DCR channel %u is now the default posting channel", channelIndex);
}

bool isEnabled()
{
    loadSettings();
    return enabled.load();
}

bool isReceptionEnabled()
{
    loadSettings();
    return receptionEnabled();
}

bool isUbloxM10Detected()
{
    return m10Detected.load();
}

bool getCapturedSatellite(uint8_t &svId, uint8_t *ageSeconds)
{
    const uint32_t lastFrameMs = lastCaptureMs.load();
    if (!hasCapturedSatellite.load() || Throttle::hasElapsed(lastFrameMs, CAPTURE_TIMEOUT_MS))
        return false;

    svId = lastCaptureSvId.load();
    if (ageSeconds)
        *ageSeconds = static_cast<uint8_t>((Time::getMillis() - lastFrameMs) / 1000);
    return true;
}

bool getSatelliteStatus(SatelliteStatus *satellites, uint8_t &count)
{
    count = 0;
    if (!satellites || !hasSatelliteReport.load() || Throttle::hasElapsed(lastSatelliteReportMs.load(), 5000))
        return false;

    for (uint8_t i = 0; i < MAX_MICHIBIKI_SV_ID; ++i) {
        const uint32_t packed = qzssSatelliteData[i].load();
        if (!packed)
            continue;
        satellites[count++] = {static_cast<uint8_t>(packed), static_cast<uint8_t>(packed >> 8)};
    }
    return true;
}

bool getLastSatelliteCno(uint8_t svId, uint8_t &cno)
{
    if (svId == 0 || svId > MAX_MICHIBIKI_SV_ID)
        return false;

    cno = lastQzssCno[svId - 1].load();
    return cno != 0;
}

bool getSatelliteReceptionStatus(uint8_t svId, SatelliteReceptionStatus &status)
{
    if (svId == 0 || svId > MAX_MICHIBIKI_SV_ID)
        return false;

    const uint8_t index = svId - 1;
    status = {};
    status.cno = lastQzssCno[index].load();
    status.hasL1S = hasL1SBySatellite[index].load();
    if (status.hasL1S) {
        status.messageType = lastMessageTypeBySatellite[index].load();
        status.lastL1SAgeSeconds = (Time::getMillis() - lastL1SBySatelliteMs[index].load()) / 1000;
    }
    return true;
}

void logDiagnostics(const char *powerState)
{
    const uint32_t now = Time::getMillis();
    if (!Throttle::hasElapsed(lastDiagnosticLogMs, DIAGNOSTIC_LOG_INTERVAL_MS))
        return;

    LOG_INFO("QZSS L1S/30s: SFRBX=%lu badCK=%lu large=%lu badLen=%lu "
             "otherSig=%lu L1S=%lu badWords=%lu "
             "PAB=%lu/%lu CRC=%lu/%lu",
             static_cast<unsigned long>(sfrbxMessages), static_cast<unsigned long>(sfrbxChecksumErrors),
             static_cast<unsigned long>(sfrbxOversizeMessages), static_cast<unsigned long>(sfrbxLengthErrors),
             static_cast<unsigned long>(nonL1sSfrbxMessages), static_cast<unsigned long>(l1sSfrbxMessages),
             static_cast<unsigned long>(l1sWordCountErrors), static_cast<unsigned long>(l1sPreambleMatches),
             static_cast<unsigned long>(l1sPreambleRejects), static_cast<unsigned long>(l1sCrcMatches),
             static_cast<unsigned long>(l1sCrcRejects));

    char messageTypeSummary[128] = {};
    size_t messageTypePosition = 0;
    for (uint8_t messageType = 0; messageType < 64; ++messageType) {
        const uint32_t count = l1sMessageTypeCounts[messageType];
        if (!count)
            continue;
        char entry[24];
        const int entryLength =
            std::snprintf(entry, sizeof(entry), "%u=%lu", static_cast<unsigned>(messageType), static_cast<unsigned long>(count));
        if (entryLength < 0 || static_cast<size_t>(entryLength) >= sizeof(entry))
            continue;
        const size_t separatorLength = messageTypePosition ? 1 : 0;
        if (messageTypePosition + separatorLength + static_cast<size_t>(entryLength) >= sizeof(messageTypeSummary)) {
            LOG_INFO("QZSS MT/30s: %s", messageTypeSummary);
            messageTypePosition = 0;
            messageTypeSummary[0] = '\0';
        }
        if (messageTypePosition)
            messageTypeSummary[messageTypePosition++] = ',';
        std::memcpy(messageTypeSummary + messageTypePosition, entry, static_cast<size_t>(entryLength));
        messageTypePosition += static_cast<size_t>(entryLength);
        messageTypeSummary[messageTypePosition] = '\0';
    }
    LOG_INFO("QZSS MT/30s: %s", messageTypePosition ? messageTypeSummary : "none");

    char satelliteSummary[768] = {};
    size_t position = 0;
    const bool satelliteReportFresh = hasSatelliteReport.load() && !Throttle::hasElapsed(lastSatelliteReportMs.load(), 5000);
    for (uint8_t i = 0; i < MAX_MICHIBIKI_SV_ID; ++i) {
        const uint8_t cno = satelliteReportFresh ? diagnosticQzssCno[i].load() : 0;
        const uint32_t l1caMessages = qzssSfrbxBySatelliteSignal[i][QZSS_L1CA_SIG_ID];
        const uint32_t l1sMessages = qzssSfrbxBySatelliteSignal[i][QZSS_L1S_SIG_ID];
        const uint32_t validFrames = l1sFramesBySatellite[i];
        if (!cno && !l1caMessages && !l1sMessages && !validFrames)
            continue;
        char cnoText[4] = "-";
        if (cno)
            std::snprintf(cnoText, sizeof(cnoText), "%u", static_cast<unsigned>(cno));
        const uint8_t svId = i + 1;
        const int length = std::snprintf(satelliteSummary + position, sizeof(satelliteSummary) - position,
                                         "%sSV%u C/N0=%s L1CA=%lu L1S=%lu ok=%lu", position ? ", " : "",
                                         static_cast<unsigned>(192 + svId), cnoText, static_cast<unsigned long>(l1caMessages),
                                         static_cast<unsigned long>(l1sMessages), static_cast<unsigned long>(validFrames));
        if (length < 0 || static_cast<size_t>(length) >= sizeof(satelliteSummary) - position)
            break;
        position += static_cast<size_t>(length);
    }
    if (!position)
        std::strncpy(satelliteSummary, "NONE", sizeof(satelliteSummary) - 1);

    char lastL1SAge[16] = "never";
    char lastMtAge[16] = "never";
    if (hasValidL1S)
        std::snprintf(lastL1SAge, sizeof(lastL1SAge), "%lus", static_cast<unsigned long>((now - lastValidL1SMs) / 1000));
    if (hasMt43Or44)
        std::snprintf(lastMtAge, sizeof(lastMtAge), "%lus", static_cast<unsigned long>((now - lastMt43Or44Ms) / 1000));
    LOG_INFO("QZSS sats: %s; lastL1S=%s lastMT43/44=%s pwr=%s", satelliteSummary, lastL1SAge, lastMtAge, powerState);

    lastDiagnosticLogMs = now;
    sfrbxMessages = 0;
    sfrbxChecksumErrors = 0;
    sfrbxOversizeMessages = 0;
    sfrbxLengthErrors = 0;
    nonL1sSfrbxMessages = 0;
    l1sSfrbxMessages = 0;
    l1sWordCountErrors = 0;
    l1sPreambleRejects = 0;
    l1sPreambleMatches = 0;
    l1sCrcRejects = 0;
    l1sCrcMatches = 0;
    std::memset(l1sMessageTypeCounts, 0, sizeof(l1sMessageTypeCounts));
    std::memset(l1sFramesBySatellite, 0, sizeof(l1sFramesBySatellite));
    std::memset(qzssSfrbxBySatelliteSignal, 0, sizeof(qzssSfrbxBySatelliteSignal));
}

void setUbloxM10Detected(bool detected)
{
    m10Detected.store(detected);
    if (!detected) {
        hasCapturedSatellite.store(false);
        hasSatelliteReport.store(false);
        for (auto &satellite : qzssSatelliteData)
            satellite.store(0);
        for (auto &cno : diagnosticQzssCno)
            cno.store(0);
    }
}

bool setEnabled(bool value)
{
    loadSettings();
    if (enabled.load() == value)
        return true;

    const bool previous = enabled.load();
    enabled.store(value);
    if (!saveSettings()) {
        enabled.store(previous);
        LOG_WARN("Failed to save QZSS L1S setting");
        return false;
    }
    if (!value)
        cancelForwarding.store(true);
    else
        ensureChannel();
    hasCapturedSatellite.store(false);
    hasSatelliteReport.store(false);
    for (auto &satellite : qzssSatelliteData)
        satellite.store(0);
    for (auto &cno : diagnosticQzssCno)
        cno.store(0);
    parserResetPending.store(true);
    return true;
}

bool isForwardingEnabled()
{
    loadSettings();
    return LORA_FORWARDING_AVAILABLE && forwardingEnabled.load();
}

uint8_t postingHopLimit()
{
    loadCmdSettings();
    return postingHop.load();
}

bool postingMqttOk()
{
    loadCmdSettings();
    return postingMqtt.load();
}

bool setPostingHopLimit(uint8_t hop)
{
    loadCmdSettings();
    if (hop > 7)
        return false;
    const uint8_t previous = postingHop.exchange(hop);
    if (previous == hop)
        return true;
    if (!saveCmdSettings()) {
        postingHop.store(previous);
        LOG_WARN("Failed to save QZSS posting hop setting");
        return false;
    }
    return true;
}

bool setPostingMqttOk(bool ok)
{
    loadCmdSettings();
    const bool previous = postingMqtt.exchange(ok);
    if (previous == ok)
        return true;
    if (!saveCmdSettings()) {
        postingMqtt.store(previous);
        LOG_WARN("Failed to save QZSS posting mqtt setting");
        return false;
    }
    return true;
}

bool channelDefaultMigrated()
{
    loadCmdSettings();
    return cmdChannelMigrated.load();
}

bool markChannelDefaultMigrated()
{
    loadCmdSettings();
    if (cmdChannelMigrated.exchange(true))
        return true;
    if (!saveCmdSettings()) {
        cmdChannelMigrated.store(false);
        LOG_WARN("Failed to save QZSS channel migration flag");
        return false;
    }
    return true;
}

bool setForwardingEnabled(bool value)
{
    if (!LORA_FORWARDING_AVAILABLE)
        return !value;
    loadSettings();
    const bool previous = forwardingEnabled.exchange(value);
    if (previous == value)
        return true;
    if (!saveSettings()) {
        forwardingEnabled.store(previous);
        LOG_WARN("Failed to save QZSS forwarding setting");
        return false;
    }
    if (!value)
        cancelForwarding.store(true);
    return true;
}

bool isWakeOnMessageEnabled()
{
    loadSettings();
    return wakeOnMessageEnabled.load();
}

bool setWakeOnMessageEnabled(bool value)
{
    loadSettings();
    const bool previous = wakeOnMessageEnabled.exchange(value);
    if (previous == value)
        return true;
    if (!saveSettings()) {
        wakeOnMessageEnabled.store(previous);
        LOG_WARN("Failed to save QZSS message wake setting");
        return false;
    }
    return true;
}

bool isCompactDisplayEnabled()
{
    loadSettings();
    return compactDisplayEnabled.load();
}

bool setCompactDisplayEnabled(bool value)
{
    loadSettings();
    const bool previous = compactDisplayEnabled.exchange(value);
    if (previous == value)
        return true;
    if (!saveSettings()) {
        compactDisplayEnabled.store(previous);
        LOG_WARN("Failed to save QZSS compact display setting");
        return false;
    }
    return true;
}

#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
void setT1000ePosting(int channel, bool forwarding, bool dedupBypass)
{
    t1000ePostingChannel.store(channel);
    t1000eForwarding.store(forwarding);
    t1000eDedupBypass.store(dedupBypass);
}

bool resetDedupCache()
{
    if (!chatBuffers)
        return false;
    recentCacheLoaded.store(true);
    clearRecentCache();
    return saveRecentCache(true);
}
#endif

void reset()
{
    parser.reset();
    hasCapturedSatellite.store(false);
    hasSatelliteReport.store(false);
    for (auto &satellite : qzssSatelliteData)
        satellite.store(0);
    for (auto &cno : diagnosticQzssCno)
        cno.store(0);
}

bool beginReceiveBatch()
{
    if (parserResetPending.exchange(false))
        parser.reset();
    return receptionEnabled();
}

bool consumeByte(uint8_t byte)
{
    switch (parser.state) {
    case ParserState::Sync1:
        if (byte != 0xB5)
            return false;
        parser.state = ParserState::Sync2;
        return true;
    case ParserState::Sync2:
        if (byte == 0x62) {
            parser.state = ParserState::Class;
            parser.checksumA = 0;
            parser.checksumB = 0;
        } else if (byte != 0xB5) {
            parser.reset();
        }
        return true;
    case ParserState::Class:
        parser.messageClass = byte;
        parser.checksum(byte);
        parser.state = ParserState::Id;
        return true;
    case ParserState::Id:
        parser.messageId = byte;
        parser.checksum(byte);
        parser.state = ParserState::LengthLow;
        return true;
    case ParserState::LengthLow:
        parser.length = byte;
        parser.checksum(byte);
        parser.state = ParserState::LengthHigh;
        return true;
    case ParserState::LengthHigh:
        parser.length |= static_cast<uint16_t>(byte) << 8;
        parser.checksum(byte);
        parser.position = 0;
        parser.payloadTooLarge = parser.length > sizeof(parser.payload);
        parser.state = parser.length ? ParserState::Payload : ParserState::ChecksumA;
        return true;
    case ParserState::Payload:
        if (!parser.payloadTooLarge)
            parser.payload[parser.position] = byte;
        parser.checksum(byte);
        if (++parser.position == parser.length)
            parser.state = ParserState::ChecksumA;
        return true;
    case ParserState::ChecksumA:
        parser.receivedChecksumA = byte;
        parser.state = ParserState::ChecksumB;
        return true;
    case ParserState::ChecksumB: {
        const bool checksumValid = parser.receivedChecksumA == parser.checksumA && byte == parser.checksumB;
#if GPS_DEBUG
        if (isUbloxM10Detected())
            parser.logL1s(byte, checksumValid);
#endif
        if (parser.payloadTooLarge && parser.messageClass == 0x02 && parser.messageId == 0x13)
            ++sfrbxOversizeMessages;
        else if (!checksumValid) {
            if (parser.messageClass == 0x02 && parser.messageId == 0x13)
                ++sfrbxChecksumErrors;
        } else if (receptionEnabled()) {
            processUbxMessage();
        }
        parser.reset();
        return true;
    }
    }
    parser.reset();
    return false;
}
} // namespace QzssDcr
#endif
