#pragma once

#include <cstddef>
#include <cstdint>

namespace meshtastic::bq27220
{

// Standard commands (16-bit little-endian)
static constexpr uint8_t REG_CONTROL = 0x00;
static constexpr uint8_t REG_BATTERY_STATUS = 0x0A;
static constexpr uint8_t REG_FULL_CHARGE_CAPACITY = 0x12;
static constexpr uint8_t REG_STATE_OF_CHARGE = 0x2C;
static constexpr uint8_t REG_OPERATION_STATUS = 0x3A;
static constexpr uint8_t REG_DESIGN_CAPACITY = 0x3C;
static constexpr uint8_t REG_MAC_SELECT = 0x3E;
static constexpr uint8_t REG_MAC_DATA = 0x40;
static constexpr uint8_t REG_MAC_DATA_SUM = 0x60;
static constexpr uint8_t REG_MAC_DATA_LEN = 0x61;

// Control() subcommands (never issue RESET 0x0041 or SHUTDOWN 0x0010)
static constexpr uint16_t SUBCMD_SEALED = 0x0030;
static constexpr uint16_t SUBCMD_ENTER_CFG_UPDATE = 0x0090;
static constexpr uint16_t SUBCMD_EXIT_CFG_UPDATE_REINIT = 0x0091;
static constexpr uint16_t SUBCMD_EXIT_CFG_UPDATE = 0x0092;
static constexpr uint16_t UNSEAL_KEY_1 = 0x0414;
static constexpr uint16_t UNSEAL_KEY_2 = 0x3672;
static constexpr uint16_t FULL_ACCESS_KEY = 0xFFFF;

// OperationStatus() (0x3A) fields per TI SLUUBD4A
static constexpr uint8_t OP_STATUS_SEC_SHIFT = 1;
static constexpr uint8_t OP_STATUS_SEC_MASK = 0x03;
static constexpr uint8_t SEC_FULL_ACCESS = 0x01;
static constexpr uint8_t SEC_UNSEALED = 0x02;
static constexpr uint8_t SEC_SEALED = 0x03;
static constexpr uint16_t OP_STATUS_INITCOMP_BIT = (1u << 5);
static constexpr uint16_t OP_STATUS_CFGUPDATE_BIT = (1u << 10);

// Volatile RAM Data Memory addresses per TI SLUUBD4A Table 3-2 & §4.6 (big-endian values)
static constexpr uint16_t DM_CHARGING_VOLTAGE = 0x91FD;
static constexpr uint16_t DM_TAPER_CURRENT = 0x9201;
static constexpr uint16_t DM_OP_CONFIG_A = 0x9206;
static constexpr uint16_t DM_OP_CONFIG_B = 0x9208;
static constexpr uint16_t DM_HIBERNATE_I_LSB = 0x9221;
static constexpr uint16_t DM_SMOOTHING_CONFIG = 0x9271;
static constexpr uint16_t DM_GAUGING_CONFIG = 0x929B;
static constexpr uint16_t DM_FULL_CHARGE_CAPACITY = 0x929D;
static constexpr uint16_t DM_DESIGN_CAPACITY = 0x929F;
static constexpr uint16_t DM_DESIGN_VOLTAGE = 0x92A3;
static constexpr uint16_t DM_CHARGE_TERM_VOLTAGE = 0x92A5;
static constexpr uint16_t DM_FIXED_EDV_0 = 0x92B4;
static constexpr uint16_t DM_FIXED_EDV_1 = 0x92B7;
static constexpr uint16_t DM_FIXED_EDV_2 = 0x92BA;

/// Transport abstraction so the RAM configuration protocol can be unit-tested on host without hardware.
struct Bus {
    void *ctx = nullptr;
    /// Write data[0..len-1] (data[0] is the register address) in one atomic I2C transaction.
    bool (*write)(void *ctx, const uint8_t *data, size_t len) = nullptr;
    /// Write register address reg and read len bytes with repeated-start in one atomic I2C transaction.
    bool (*writeRead)(void *ctx, uint8_t reg, uint8_t *out, size_t len) = nullptr;
    void (*delayMs)(void *ctx, uint32_t ms) = nullptr;
    void (*delayUs)(void *ctx, uint32_t us) = nullptr;
};

/// Target volatile-RAM Data Memory configuration profile for BQ27220.
struct Profile {
    uint16_t designCapacityMah = 1500;
    uint16_t minValidFccMah = 500;
    /// Optional persisted learned FCC used to seed 0x929D on POR/OOR; 0 falls back to designCapacityMah.
    uint16_t seedFccMah = 0;
    uint16_t designVoltageMv = 3700;
    uint16_t chargingVoltageMv = 4200;
    uint16_t chargeTermVoltageMv = 100;
    uint16_t taperCurrentMa = 180;
    uint16_t opConfigA = 0x0484;
    uint16_t opConfigB = 0x1000;
    uint16_t gaugingConfig = 0x0132;
    uint16_t fixedEdv0Mv = 3200;
    uint16_t fixedEdv1Mv = 3350;
    uint16_t fixedEdv2Mv = 3500;
    uint8_t smoothingConfig = 0x0D;
    uint8_t hibernateCurrentLsbMa = 0;
};

// Host-side persistence format for surviving BQ27220 UVLO / battery-disconnect POR resets.
static constexpr uint32_t PERSIST_MAGIC = 0x37325142u; // "BQ27" little-endian
static constexpr uint16_t PERSIST_VERSION = 1;
static constexpr size_t PERSIST_RECORD_SIZE = 16;
static constexpr uint16_t FCC_PERSIST_DELTA_MAH = 10;

struct PersistedState {
    uint16_t designCapacityMah = 0;
    uint16_t learnedFccMah = 0;
    uint16_t totalCycles = 0;
};

enum class SyncStatus : uint8_t {
    Verified,         ///< Warm boot: all static DM entries matched and FCC was valid; CFGUPDATE skipped
    Updated,          ///< POR/mismatch repaired in CFGUPDATE, verified, reinitialized, and re-sealed
    InvalidArgs,      ///< Invalid Bus callbacks or Profile bounds
    UnsealFailed,     ///< Unseal keys did not unlock SEALED state (e.g. within 4 s lockout)
    FullAccessFailed, ///< Full-access keys did not reach FULL_ACCESS state
    EnterCfgFailed,   ///< Timed out waiting for CFGUPDATE=1
    ReadFailed,       ///< I2C read or MAC address echo failed
    WriteFailed,      ///< DM write or readback verify failed inside CFGUPDATE (cleanup attempted)
    ExitCfgFailed,    ///< Timed out waiting for CFGUPDATE=0 or INITCOMP=1 after EXIT_CFG_UPDATE_REINIT
};

struct SyncResult {
    SyncStatus status = SyncStatus::ReadFailed;
    uint8_t updatedCount = 0;
    bool seededFcc = false;
    uint16_t fccBefore = 0;
    uint16_t fccAfter = 0;
    uint16_t failedAddress = 0;
    uint16_t firstMismatchAddr = 0;
    uint16_t firstMismatchActual = 0;
    uint16_t firstMismatchExpected = 0;

    bool ok() const { return status == SyncStatus::Verified || status == SyncStatus::Updated; }
};

/// Compute BQ27220 MAC checksum: 0xFF - (sum(bytes) & 0xFF).
uint8_t computeMacChecksum(const uint8_t *bytes, size_t len);

/// Encode a 1- or 2-byte big-endian Data Memory write frame starting with addr_lo, addr_hi.
/// Writes (2 + size) bytes into out (which must hold at least 4 bytes).
bool encodeDmPayload(uint16_t address, uint16_t value, uint8_t size, uint8_t *out);

/// Decode a 1- or 2-byte big-endian Data Memory value.
bool decodeDmValue(const uint8_t *bytes, uint8_t size, uint16_t &out);

/// Verify BQ27220 volatile RAM against profile; only enter CFGUPDATE and rewrite mismatched entries.
/// Preserves learned FullChargeCapacity when DesignCapacity matches and FCC is within [minValidFccMah, designCapacityMah].
/// Always seals the gauge before returning when reachable, and never issues RESET or SHUTDOWN.
SyncResult verifyAndSync(const Bus &bus, const Profile &profile);

const char *syncStatusName(SyncStatus status);

/// Standard IEEE 802.3 CRC-32 over data[0..len-1].
uint32_t computeCrc32(const uint8_t *data, size_t len);

/// Serialize PersistedState to a fixed 16-byte little-endian buffer with trailing CRC-32.
bool encodePersistedState(const PersistedState &state, uint8_t *out, size_t outLen);

/// Validate and deserialize a 16-byte buffer against magic, version, CRC-32, and profile bounds.
bool decodePersistedState(const uint8_t *in, size_t inLen, const Profile &profile, PersistedState &out);

/// Decide whether live gauge readings warrant a flash write and compute the updated PersistedState.
/// Rejects mid-session POR readings (liveDesignCap != profile.designCapacityMah) and out-of-range FCC.
bool shouldPersistState(const Profile &profile, bool hasPersisted, const PersistedState &persisted, uint16_t liveDesignCap,
                        uint16_t liveFcc, uint16_t liveCycles, uint16_t lastObservedCycles, PersistedState &nextOut);

} // namespace meshtastic::bq27220
