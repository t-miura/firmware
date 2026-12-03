#include "BQ27220Config.h"
#include "configuration.h"

#if defined(BQ27220_USE_GAUGE_SOC) || defined(PIO_UNIT_TESTING)

namespace meshtastic::bq27220
{

namespace
{

static constexpr uint32_t KEY_DELAY_MS = 5;
static constexpr uint32_t SEAL_DELAY_MS = 5;
static constexpr uint32_t DM_SELECT_DELAY_MS = 2;
static constexpr uint32_t DM_MAC_WRITE_DELAY_US = 250; // > 66 us t_BUF (SLUUBD4A §5.3)
static constexpr uint32_t DM_COMMIT_DELAY_MS = 10;
static constexpr uint32_t POLL_STEP_MS = 50;
static constexpr uint32_t ENTER_CFG_TIMEOUT_MS = 2000;
static constexpr uint32_t EXIT_CFG_TIMEOUT_MS = 2500;
static constexpr uint32_t INITCOMP_TIMEOUT_MS = 1500;

static constexpr uint16_t OP_CONFIG_B_DEFAULT_SEAL_BIT = 0x0800u;

struct DmEntry {
    uint16_t address;
    uint16_t value;
    uint16_t compareMask;
    uint8_t size;
};

static bool readU16Le(const Bus &bus, uint8_t reg, uint16_t &out)
{
    uint8_t buf[2] = {0, 0};
    if (!bus.writeRead(bus.ctx, reg, buf, sizeof(buf)))
        return false;
    out = static_cast<uint16_t>((static_cast<uint16_t>(buf[1]) << 8) | buf[0]);
    return true;
}

static bool writeSubCmd(const Bus &bus, uint16_t subCmd)
{
    const uint8_t buf[3] = {
        REG_CONTROL,
        static_cast<uint8_t>(subCmd & 0xFFu),
        static_cast<uint8_t>((subCmd >> 8) & 0xFFu),
    };
    return bus.write(bus.ctx, buf, sizeof(buf));
}

static bool readOpStatus(const Bus &bus, uint16_t &opStatus)
{
    return readU16Le(bus, REG_OPERATION_STATUS, opStatus) && opStatus != 0xFFFFu;
}

static uint8_t securityLevel(uint16_t opStatus)
{
    return static_cast<uint8_t>((opStatus >> OP_STATUS_SEC_SHIFT) & OP_STATUS_SEC_MASK);
}

static void sealBestEffort(const Bus &bus)
{
    if (writeSubCmd(bus, SUBCMD_SEALED))
        bus.delayMs(bus.ctx, SEAL_DELAY_MS);
}

static bool pollCfgUpdate(const Bus &bus, bool wantSet, uint32_t timeoutMs)
{
    const uint32_t attempts = (timeoutMs / POLL_STEP_MS) + 1;
    for (uint32_t i = 0; i < attempts; i++) {
        uint16_t opStatus = 0;
        if (readOpStatus(bus, opStatus)) {
            const bool isSet = (opStatus & OP_STATUS_CFGUPDATE_BIT) != 0;
            if (isSet == wantSet)
                return true;
        }
        bus.delayMs(bus.ctx, POLL_STEP_MS);
    }
    return false;
}

static bool pollInitComp(const Bus &bus, uint32_t timeoutMs)
{
    const uint32_t attempts = (timeoutMs / POLL_STEP_MS) + 1;
    for (uint32_t i = 0; i < attempts; i++) {
        uint16_t opStatus = 0;
        if (readOpStatus(bus, opStatus) && (opStatus & OP_STATUS_INITCOMP_BIT) != 0)
            return true;
        bus.delayMs(bus.ctx, POLL_STEP_MS);
    }
    return false;
}

static void cleanupCfgUpdate(const Bus &bus)
{
    if (writeSubCmd(bus, SUBCMD_EXIT_CFG_UPDATE))
        (void)pollCfgUpdate(bus, false, EXIT_CFG_TIMEOUT_MS);
    sealBestEffort(bus);
}

static bool readDm(const Bus &bus, uint16_t address, uint8_t size, uint16_t &out)
{
    if (size != 1 && size != 2)
        return false;

    const uint8_t addrLo = static_cast<uint8_t>(address & 0xFFu);
    const uint8_t addrHi = static_cast<uint8_t>((address >> 8) & 0xFFu);
    const uint8_t selectFrame[3] = {REG_MAC_SELECT, addrLo, addrHi};
    if (!bus.write(bus.ctx, selectFrame, sizeof(selectFrame)))
        return false;

    bus.delayMs(bus.ctx, DM_SELECT_DELAY_MS);

    // Start read at 0x3E to verify active MAC address echo per SLUUBD4A §2.29.
    uint8_t buf[4] = {0, 0, 0, 0};
    if (!bus.writeRead(bus.ctx, REG_MAC_SELECT, buf, static_cast<size_t>(2 + size)))
        return false;
    if (buf[0] != addrLo || buf[1] != addrHi)
        return false;

    return decodeDmValue(buf + 2, size, out);
}

static bool writeAndVerifyDm(const Bus &bus, uint16_t address, uint8_t size, uint16_t value)
{
    if (size != 1 && size != 2)
        return false;

    uint8_t frame[5] = {REG_MAC_SELECT, 0, 0, 0, 0};
    if (!encodeDmPayload(address, value, size, frame + 1))
        return false;

    if (!bus.write(bus.ctx, frame, static_cast<size_t>(3 + size)))
        return false;

    bus.delayUs(bus.ctx, DM_MAC_WRITE_DELAY_US);

    // Commit exact 2-byte {MACDataSum, MACDataLen} word at 0x60 per SLUUBD4A §2.31.
    const uint8_t cksum = computeMacChecksum(frame + 1, static_cast<size_t>(2 + size));
    const uint8_t macLen = static_cast<uint8_t>(4u + size);
    const uint8_t commitFrame[3] = {REG_MAC_DATA_SUM, cksum, macLen};
    if (!bus.write(bus.ctx, commitFrame, sizeof(commitFrame)))
        return false;

    bus.delayMs(bus.ctx, DM_COMMIT_DELAY_MS);

    uint16_t readback = 0;
    return readDm(bus, address, size, readback) && readback == value;
}

} // namespace

uint8_t computeMacChecksum(const uint8_t *bytes, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++)
        sum = static_cast<uint8_t>(sum + bytes[i]);
    return static_cast<uint8_t>(0xFFu - sum);
}

bool encodeDmPayload(uint16_t address, uint16_t value, uint8_t size, uint8_t *out)
{
    if (!out || (size != 1 && size != 2))
        return false;

    out[0] = static_cast<uint8_t>(address & 0xFFu);
    out[1] = static_cast<uint8_t>((address >> 8) & 0xFFu);
    if (size == 1) {
        out[2] = static_cast<uint8_t>(value & 0xFFu);
    } else {
        out[2] = static_cast<uint8_t>((value >> 8) & 0xFFu);
        out[3] = static_cast<uint8_t>(value & 0xFFu);
    }
    return true;
}

bool decodeDmValue(const uint8_t *bytes, uint8_t size, uint16_t &out)
{
    if (!bytes || (size != 1 && size != 2))
        return false;

    if (size == 1) {
        out = bytes[0];
    } else {
        out = static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
    }
    return true;
}

SyncResult verifyAndSync(const Bus &bus, const Profile &profile)
{
    SyncResult result = {};
    if (!bus.write || !bus.writeRead || !bus.delayMs || !bus.delayUs || profile.designCapacityMah == 0 ||
        profile.minValidFccMah == 0 || profile.minValidFccMah > profile.designCapacityMah) {
        result.status = SyncStatus::InvalidArgs;
        return result;
    }

    uint16_t opStatus = 0;
    if (!readOpStatus(bus, opStatus)) {
        result.status = SyncStatus::ReadFailed;
        return result;
    }
    if ((opStatus & OP_STATUS_CFGUPDATE_BIT) != 0) {
        cleanupCfgUpdate(bus);
        if (!readOpStatus(bus, opStatus) || (opStatus & OP_STATUS_CFGUPDATE_BIT) != 0) {
            result.status = SyncStatus::ExitCfgFailed;
            return result;
        }
    }

    uint16_t designCap = 0;
    uint16_t fcc = 0;
    if (!readU16Le(bus, REG_DESIGN_CAPACITY, designCap) || !readU16Le(bus, REG_FULL_CHARGE_CAPACITY, fcc)) {
        result.status = SyncStatus::ReadFailed;
        return result;
    }
    result.fccBefore = fcc;
    const bool fccValid =
        (designCap == profile.designCapacityMah) && (fcc >= profile.minValidFccMah) && (fcc <= profile.designCapacityMah);

    // Unseal if currently SEALED so Data Memory can be audited without entering CFGUPDATE.
    if (securityLevel(opStatus) == SEC_SEALED) {
        if (!writeSubCmd(bus, UNSEAL_KEY_1)) {
            result.status = SyncStatus::UnsealFailed;
            return result;
        }
        bus.delayMs(bus.ctx, KEY_DELAY_MS);
        if (!writeSubCmd(bus, UNSEAL_KEY_2)) {
            result.status = SyncStatus::UnsealFailed;
            return result;
        }
        bus.delayMs(bus.ctx, KEY_DELAY_MS);
        if (!readOpStatus(bus, opStatus) || securityLevel(opStatus) == SEC_SEALED) {
            result.status = SyncStatus::UnsealFailed;
            return result;
        }
    }

    const DmEntry entries[] = {
        {DM_OP_CONFIG_A, profile.opConfigA, 0xFFFFu, 2},
        // BQ27220 silicon sets Operation Config B bit 11 (Default Seal = 0x0800) when Control_SEALED is issued.
        {DM_OP_CONFIG_B, profile.opConfigB, static_cast<uint16_t>(~OP_CONFIG_B_DEFAULT_SEAL_BIT), 2},
        {DM_DESIGN_CAPACITY, profile.designCapacityMah, 0xFFFFu, 2},
        {DM_DESIGN_VOLTAGE, profile.designVoltageMv, 0xFFFFu, 2},
        {DM_CHARGING_VOLTAGE, profile.chargingVoltageMv, 0xFFFFu, 2},
        {DM_CHARGE_TERM_VOLTAGE, profile.chargeTermVoltageMv, 0xFFFFu, 2},
        {DM_TAPER_CURRENT, profile.taperCurrentMa, 0xFFFFu, 2},
        {DM_GAUGING_CONFIG, profile.gaugingConfig, 0xFFFFu, 2},
        {DM_FIXED_EDV_0, profile.fixedEdv0Mv, 0xFFFFu, 2},
        {DM_FIXED_EDV_1, profile.fixedEdv1Mv, 0xFFFFu, 2},
        {DM_FIXED_EDV_2, profile.fixedEdv2Mv, 0xFFFFu, 2},
        {DM_SMOOTHING_CONFIG, profile.smoothingConfig, 0x00FFu, 1},
        {DM_HIBERNATE_I_LSB, profile.hibernateCurrentLsbMa, 0x00FFu, 1},
    };
    constexpr size_t kEntryCount = sizeof(entries) / sizeof(entries[0]);
    bool mismatch[kEntryCount] = {};
    bool anyMismatch = false;

    for (size_t i = 0; i < kEntryCount; i++) {
        uint16_t currentVal = 0;
        if (!readDm(bus, entries[i].address, entries[i].size, currentVal)) {
            sealBestEffort(bus);
            result.status = SyncStatus::ReadFailed;
            result.failedAddress = entries[i].address;
            return result;
        }
        if ((currentVal & entries[i].compareMask) != (entries[i].value & entries[i].compareMask)) {
            if (!anyMismatch) {
                result.firstMismatchAddr = entries[i].address;
                result.firstMismatchActual = currentVal;
                result.firstMismatchExpected = entries[i].value;
            }
            mismatch[i] = true;
            anyMismatch = true;
        }
    }

    // Fast path: warm boot where RAM already matches profile and learned FCC is sane.
    if (!anyMismatch && fccValid) {
        sealBestEffort(bus);
        result.status = SyncStatus::Verified;
        result.fccAfter = result.fccBefore;
        return result;
    }

    // Upgrade to FULL ACCESS before entering CFGUPDATE.
    if (securityLevel(opStatus) != SEC_FULL_ACCESS) {
        if (!writeSubCmd(bus, FULL_ACCESS_KEY)) {
            sealBestEffort(bus);
            result.status = SyncStatus::FullAccessFailed;
            return result;
        }
        bus.delayMs(bus.ctx, KEY_DELAY_MS);
        if (!writeSubCmd(bus, FULL_ACCESS_KEY)) {
            sealBestEffort(bus);
            result.status = SyncStatus::FullAccessFailed;
            return result;
        }
        bus.delayMs(bus.ctx, KEY_DELAY_MS);
        if (!readOpStatus(bus, opStatus) || securityLevel(opStatus) != SEC_FULL_ACCESS) {
            sealBestEffort(bus);
            result.status = SyncStatus::FullAccessFailed;
            return result;
        }
    }

    if (!writeSubCmd(bus, SUBCMD_ENTER_CFG_UPDATE) || !pollCfgUpdate(bus, true, ENTER_CFG_TIMEOUT_MS)) {
        cleanupCfgUpdate(bus);
        result.status = SyncStatus::EnterCfgFailed;
        return result;
    }

    for (size_t i = 0; i < kEntryCount; i++) {
        if (!mismatch[i])
            continue;
        if (!writeAndVerifyDm(bus, entries[i].address, entries[i].size, entries[i].value)) {
            cleanupCfgUpdate(bus);
            result.status = SyncStatus::WriteFailed;
            result.failedAddress = entries[i].address;
            return result;
        }
        result.updatedCount++;
    }

    if (!fccValid) {
        const uint16_t seedFcc = (profile.seedFccMah >= profile.minValidFccMah && profile.seedFccMah <= profile.designCapacityMah)
                                     ? profile.seedFccMah
                                     : profile.designCapacityMah;
        if (!writeAndVerifyDm(bus, DM_FULL_CHARGE_CAPACITY, 2, seedFcc)) {
            cleanupCfgUpdate(bus);
            result.status = SyncStatus::WriteFailed;
            result.failedAddress = DM_FULL_CHARGE_CAPACITY;
            return result;
        }
        result.updatedCount++;
        result.seededFcc = true;
    }

    if (!writeSubCmd(bus, SUBCMD_EXIT_CFG_UPDATE_REINIT)) {
        cleanupCfgUpdate(bus);
        result.status = SyncStatus::ExitCfgFailed;
        return result;
    }
    bus.delayMs(bus.ctx, POLL_STEP_MS * 2);
    if (!pollCfgUpdate(bus, false, EXIT_CFG_TIMEOUT_MS) || !pollInitComp(bus, INITCOMP_TIMEOUT_MS)) {
        sealBestEffort(bus);
        result.status = SyncStatus::ExitCfgFailed;
        return result;
    }

    sealBestEffort(bus);

    uint16_t fccAfter = result.fccBefore;
    (void)readU16Le(bus, REG_FULL_CHARGE_CAPACITY, fccAfter);
    result.fccAfter = fccAfter;
    result.status = SyncStatus::Updated;
    return result;
}

const char *syncStatusName(SyncStatus status)
{
    switch (status) {
    case SyncStatus::Verified:
        return "verified";
    case SyncStatus::Updated:
        return "updated";
    case SyncStatus::InvalidArgs:
        return "invalid_args";
    case SyncStatus::UnsealFailed:
        return "unseal_failed";
    case SyncStatus::FullAccessFailed:
        return "full_access_failed";
    case SyncStatus::EnterCfgFailed:
        return "enter_cfg_failed";
    case SyncStatus::ReadFailed:
        return "read_failed";
    case SyncStatus::WriteFailed:
        return "write_failed";
    case SyncStatus::ExitCfgFailed:
        return "exit_cfg_failed";
    }
    return "unknown";
}

uint32_t computeCrc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            const uint32_t mask = (crc & 1u) ? 0xEDB88320u : 0u;
            crc = (crc >> 1) ^ mask;
        }
    }
    return ~crc;
}

static void putLe16(uint8_t *dst, uint16_t v)
{
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

static void putLe32(uint8_t *dst, uint32_t v)
{
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

static uint16_t getLe16(const uint8_t *src)
{
    return static_cast<uint16_t>((static_cast<uint16_t>(src[1]) << 8) | src[0]);
}

static uint32_t getLe32(const uint8_t *src)
{
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) | (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

bool encodePersistedState(const PersistedState &state, uint8_t *out, size_t outLen)
{
    if (!out || outLen < PERSIST_RECORD_SIZE || state.designCapacityMah == 0 || state.learnedFccMah == 0)
        return false;

    putLe32(out + 0, PERSIST_MAGIC);
    putLe16(out + 4, PERSIST_VERSION);
    putLe16(out + 6, state.designCapacityMah);
    putLe16(out + 8, state.learnedFccMah);
    putLe16(out + 10, state.totalCycles);
    putLe32(out + 12, computeCrc32(out, 12));
    return true;
}

bool decodePersistedState(const uint8_t *in, size_t inLen, const Profile &profile, PersistedState &out)
{
    if (!in || inLen < PERSIST_RECORD_SIZE || profile.designCapacityMah == 0 || profile.minValidFccMah == 0 ||
        profile.minValidFccMah > profile.designCapacityMah)
        return false;

    if (getLe32(in + 0) != PERSIST_MAGIC || getLe16(in + 4) != PERSIST_VERSION)
        return false;

    if (computeCrc32(in, 12) != getLe32(in + 12))
        return false;

    const uint16_t designCap = getLe16(in + 6);
    const uint16_t learnedFcc = getLe16(in + 8);
    const uint16_t totalCycles = getLe16(in + 10);
    if (designCap != profile.designCapacityMah || learnedFcc < profile.minValidFccMah || learnedFcc > profile.designCapacityMah)
        return false;

    out.designCapacityMah = designCap;
    out.learnedFccMah = learnedFcc;
    out.totalCycles = totalCycles;
    return true;
}

bool shouldPersistState(const Profile &profile, bool hasPersisted, const PersistedState &persisted, uint16_t liveDesignCap,
                        uint16_t liveFcc, uint16_t liveCycles, uint16_t lastObservedCycles, PersistedState &nextOut)
{
    if (profile.designCapacityMah == 0 || profile.minValidFccMah == 0 || profile.minValidFccMah > profile.designCapacityMah)
        return false;
    if (liveDesignCap != profile.designCapacityMah)
        return false;
    if (liveFcc < profile.minValidFccMah || liveFcc > profile.designCapacityMah)
        return false;

    const uint16_t refFcc = hasPersisted ? persisted.learnedFccMah : profile.designCapacityMah;
    const uint16_t fccDelta =
        (liveFcc >= refFcc) ? static_cast<uint16_t>(liveFcc - refFcc) : static_cast<uint16_t>(refFcc - liveFcc);
    const uint16_t cycleDelta = (liveCycles > lastObservedCycles) ? static_cast<uint16_t>(liveCycles - lastObservedCycles) : 0;

    if (fccDelta < FCC_PERSIST_DELTA_MAH && cycleDelta == 0)
        return false;

    const uint32_t baseCycles = hasPersisted ? persisted.totalCycles : lastObservedCycles;
    const uint32_t sumCycles = baseCycles + cycleDelta;
    nextOut.designCapacityMah = profile.designCapacityMah;
    nextOut.learnedFccMah = liveFcc;
    nextOut.totalCycles = (sumCycles > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(sumCycles);
    return true;
}

} // namespace meshtastic::bq27220

#endif
