#pragma once

#include <cstdint>

struct _meshtastic_MeshPacket;

namespace QzssDcr
{
inline constexpr char SETTINGS_FILE_NAME[] = "/prefs/qzss_dcr.dat";
inline constexpr uint8_t MAX_QZSS_SATELLITES = 10;
inline constexpr uint32_t MICHIBIKI_NODE_NUM = 0x515A5301;
inline constexpr uint32_t MICHIBIKI_NODE_NUM_BASE = MICHIBIKI_NODE_NUM - 1;

struct SatelliteStatus {
    uint8_t svId;
    uint8_t cno;
};

struct SatelliteReceptionStatus {
    uint8_t cno;
    uint8_t messageType;
    uint32_t lastL1SAgeSeconds;
    bool hasL1S;
};

// Creates the QZSS-DCR secondary channel if missing and once migrates it as the default posting channel.
void ensureChannel();
void begin();
bool isEnabled();
// Screen toggle or l1s-cmd reception (command devices with AT6668 / MAX-M10S).
bool isReceptionEnabled();
bool isForwardingEnabled();
uint8_t postingHopLimit();
bool postingMqttOk();
bool setPostingHopLimit(uint8_t hop);
bool setPostingMqttOk(bool ok);
bool channelDefaultMigrated();
bool markChannelDefaultMigrated();
bool setForwardingEnabled(bool enabled);
bool isWakeOnMessageEnabled();
bool setWakeOnMessageEnabled(bool enabled);
bool isCompactDisplayEnabled();
bool setCompactDisplayEnabled(bool enabled);
bool isDisplayChannel(uint8_t index);
#if defined(TRACKER_T1000_E) || defined(L1S_AT6668)
void setT1000ePosting(int channel, bool forwarding, bool dedupBypass);
inline void setCmdPosting(int channel, bool forwarding, bool dedupBypass)
{
    setT1000ePosting(channel, forwarding, dedupBypass);
}
bool resetDedupCache();
#endif
bool isMeshText(const _meshtastic_MeshPacket &packet);
void handleMeshText(const _meshtastic_MeshPacket &packet);
bool isUbloxM10Detected();
bool getCapturedSatellite(uint8_t &svId, uint8_t *ageSeconds = nullptr);
bool getSatelliteStatus(SatelliteStatus *satellites, uint8_t &count);
bool getLastSatelliteCno(uint8_t svId, uint8_t &cno);
bool getSatelliteReceptionStatus(uint8_t svId, SatelliteReceptionStatus &status);
void logDiagnostics(const char *powerState);
void setUbloxM10Detected(bool detected);
bool setEnabled(bool enabled);
void setReceptionEnabled(bool enabled);
void reset();
bool beginReceiveBatch();
bool consumeByte(uint8_t byte);
} // namespace QzssDcr
