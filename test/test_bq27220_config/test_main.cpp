// Unit tests for meshtastic::bq27220::verifyAndSync() and MAC codec in src/power/BQ27220Config.cpp.
//
// Models a stateful BQ27220 over the Bus transport abstraction so every protocol invariant from
// TI SLUUBD4A (big-endian DM encoding, exact 2-byte {MACDataSum, MACDataLen} commit, MAC echo
// verification, learned-FCC preservation, warm-boot CFGUPDATE skip, mid-update cleanup, and
// zero RESET/SHUTDOWN subcommands) is exercised before touching hardware.
#include "Arduino.h"
#include "TestUtil.h"
#include "power/BQ27220Config.h"
#include <cstdint>
#include <cstring>
#include <map>
#include <unity.h>

using namespace meshtastic::bq27220;

namespace
{

struct MockBq27220 {
    uint8_t sec = SEC_SEALED;
    bool cfgUpdate = false;
    bool initComp = true;
    uint16_t stdDesignCap = 3000;
    uint16_t stdFcc = 3000;
    uint16_t lastControlCmd = 0;

    uint16_t macAddr = 0;
    uint8_t stagedData[32] = {};
    uint8_t stagedLen = 0;

    std::map<uint16_t, uint8_t> dm;

    // Telemetry counters & fault injection
    uint32_t enterCfgCount = 0;
    uint32_t exitReinitCount = 0;
    uint32_t exitNoReinitCount = 0;
    uint32_t sealCount = 0;
    uint32_t dmCommitCount = 0;
    bool sawForbiddenCmd = false;
    bool rejectUnseal = false;
    uint16_t failWriteAtAddr = 0;
    uint16_t corruptEchoAtAddr = 0;

    MockBq27220() { loadTiRomDefaults(); }

    void setDmU16(uint16_t addr, uint16_t val)
    {
        dm[addr] = static_cast<uint8_t>((val >> 8) & 0xFFu);
        dm[static_cast<uint16_t>(addr + 1)] = static_cast<uint8_t>(val & 0xFFu);
    }

    void setDmU8(uint16_t addr, uint8_t val) { dm[addr] = val; }

    uint16_t getDmU16(uint16_t addr) const
    {
        const auto hi = dm.find(addr);
        const auto lo = dm.find(static_cast<uint16_t>(addr + 1));
        if (hi == dm.end() || lo == dm.end())
            return 0xFFFF;
        return static_cast<uint16_t>((static_cast<uint16_t>(hi->second) << 8) | lo->second);
    }

    uint8_t getDmU8(uint16_t addr) const
    {
        const auto it = dm.find(addr);
        return it == dm.end() ? 0xFF : it->second;
    }

    void loadTiRomDefaults()
    {
        dm.clear();
        sec = SEC_UNSEALED; // BQ27220 boots UNSEALED after POR (DefaultSeal=0)
        cfgUpdate = false;
        initComp = true;
        stdDesignCap = 3000;
        stdFcc = 3000;
        setDmU16(DM_OP_CONFIG_A, 0x0484);
        setDmU16(DM_OP_CONFIG_B, 0x1000);
        setDmU16(DM_DESIGN_CAPACITY, 3000);
        setDmU16(DM_FULL_CHARGE_CAPACITY, 3000);
        setDmU16(DM_DESIGN_VOLTAGE, 3700);
        setDmU16(DM_CHARGING_VOLTAGE, 4200);
        setDmU16(DM_CHARGE_TERM_VOLTAGE, 100);
        setDmU16(DM_TAPER_CURRENT, 100);
        setDmU16(DM_GAUGING_CONFIG, 0x102A);
        setDmU16(DM_FIXED_EDV_0, 3031);
        setDmU16(DM_FIXED_EDV_1, 3385);
        setDmU16(DM_FIXED_EDV_2, 3501);
        setDmU8(DM_SMOOTHING_CONFIG, 0x08);
        setDmU8(DM_HIBERNATE_I_LSB, 0x08);
    }

    void loadConfiguredProfile(const Profile &p, uint16_t learnedFcc)
    {
        dm.clear();
        sec = SEC_SEALED;
        cfgUpdate = false;
        initComp = true;
        stdDesignCap = p.designCapacityMah;
        stdFcc = learnedFcc;
        setDmU16(DM_OP_CONFIG_A, p.opConfigA);
        setDmU16(DM_OP_CONFIG_B, p.opConfigB);
        setDmU16(DM_DESIGN_CAPACITY, p.designCapacityMah);
        setDmU16(DM_FULL_CHARGE_CAPACITY, learnedFcc);
        setDmU16(DM_DESIGN_VOLTAGE, p.designVoltageMv);
        setDmU16(DM_CHARGING_VOLTAGE, p.chargingVoltageMv);
        setDmU16(DM_CHARGE_TERM_VOLTAGE, p.chargeTermVoltageMv);
        setDmU16(DM_TAPER_CURRENT, p.taperCurrentMa);
        setDmU16(DM_GAUGING_CONFIG, p.gaugingConfig);
        setDmU16(DM_FIXED_EDV_0, p.fixedEdv0Mv);
        setDmU16(DM_FIXED_EDV_1, p.fixedEdv1Mv);
        setDmU16(DM_FIXED_EDV_2, p.fixedEdv2Mv);
        setDmU8(DM_SMOOTHING_CONFIG, p.smoothingConfig);
        setDmU8(DM_HIBERNATE_I_LSB, p.hibernateCurrentLsbMa);
    }

    uint16_t opStatus() const
    {
        uint16_t s = static_cast<uint16_t>((sec & OP_STATUS_SEC_MASK) << OP_STATUS_SEC_SHIFT);
        if (initComp)
            s |= OP_STATUS_INITCOMP_BIT;
        if (cfgUpdate)
            s |= OP_STATUS_CFGUPDATE_BIT;
        return s;
    }

    bool handleWrite(const uint8_t *data, size_t len)
    {
        if (!data || len == 0)
            return false;

        const uint8_t reg = data[0];
        if (reg == REG_CONTROL) {
            if (len != 3)
                return false;
            const uint16_t subCmd = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[1]);
            if (subCmd == 0x0041 || subCmd == 0x0010) {
                sawForbiddenCmd = true;
                return false;
            }
            if (subCmd == UNSEAL_KEY_2 && lastControlCmd == UNSEAL_KEY_1) {
                if (!rejectUnseal && sec == SEC_SEALED)
                    sec = SEC_UNSEALED;
            } else if (subCmd == FULL_ACCESS_KEY && lastControlCmd == FULL_ACCESS_KEY) {
                if (sec == SEC_UNSEALED)
                    sec = SEC_FULL_ACCESS;
            } else if (subCmd == SUBCMD_ENTER_CFG_UPDATE) {
                if (sec == SEC_FULL_ACCESS) {
                    cfgUpdate = true;
                    enterCfgCount++;
                }
            } else if (subCmd == SUBCMD_EXIT_CFG_UPDATE_REINIT) {
                cfgUpdate = false;
                initComp = true;
                stdDesignCap = getDmU16(DM_DESIGN_CAPACITY);
                stdFcc = getDmU16(DM_FULL_CHARGE_CAPACITY);
                exitReinitCount++;
            } else if (subCmd == SUBCMD_EXIT_CFG_UPDATE) {
                cfgUpdate = false;
                exitNoReinitCount++;
            } else if (subCmd == SUBCMD_SEALED) {
                sec = SEC_SEALED;
                // Model observed BQ27220 silicon behavior: Control_SEALED sets Operation Config B [Default Seal] (0x0800).
                setDmU16(DM_OP_CONFIG_B, static_cast<uint16_t>(getDmU16(DM_OP_CONFIG_B) | 0x0800u));
                sealCount++;
            }
            lastControlCmd = subCmd;
            return true;
        }

        if (reg == REG_MAC_SELECT) {
            if (len < 3 || len > 35)
                return false;
            macAddr = static_cast<uint16_t>((static_cast<uint16_t>(data[2]) << 8) | data[1]);
            stagedLen = static_cast<uint8_t>(len - 3);
            if (stagedLen > 0) {
                if (failWriteAtAddr != 0 && macAddr == failWriteAtAddr)
                    return false;
                std::memcpy(stagedData, data + 3, stagedLen);
            }
            return true;
        }

        if (reg == REG_MAC_DATA_SUM) {
            // SLUUBD4A §2.31: exact 2-byte {checksum, len} word commit.
            if (len != 3 || !cfgUpdate || stagedLen == 0)
                return false;
            const uint8_t expectedLen = static_cast<uint8_t>(4u + stagedLen);
            if (data[2] != expectedLen)
                return false;
            uint8_t frame[34] = {};
            frame[0] = static_cast<uint8_t>(macAddr & 0xFFu);
            frame[1] = static_cast<uint8_t>((macAddr >> 8) & 0xFFu);
            std::memcpy(frame + 2, stagedData, stagedLen);
            if (data[1] != computeMacChecksum(frame, static_cast<size_t>(2 + stagedLen)))
                return false;
            for (uint8_t i = 0; i < stagedLen; i++)
                dm[static_cast<uint16_t>(macAddr + i)] = stagedData[i];
            stagedLen = 0;
            dmCommitCount++;
            return true;
        }

        return false;
    }

    bool handleWriteRead(uint8_t reg, uint8_t *out, size_t len)
    {
        if (!out || len == 0)
            return false;

        if (reg == REG_OPERATION_STATUS && len == 2) {
            const uint16_t s = opStatus();
            out[0] = static_cast<uint8_t>(s & 0xFFu);
            out[1] = static_cast<uint8_t>((s >> 8) & 0xFFu);
            return true;
        }
        if (reg == REG_DESIGN_CAPACITY && len == 2) {
            out[0] = static_cast<uint8_t>(stdDesignCap & 0xFFu);
            out[1] = static_cast<uint8_t>((stdDesignCap >> 8) & 0xFFu);
            return true;
        }
        if (reg == REG_FULL_CHARGE_CAPACITY && len == 2) {
            out[0] = static_cast<uint8_t>(stdFcc & 0xFFu);
            out[1] = static_cast<uint8_t>((stdFcc >> 8) & 0xFFu);
            return true;
        }
        if (reg == REG_MAC_SELECT && len >= 3 && sec != SEC_SEALED) {
            const uint16_t echoAddr = (corruptEchoAtAddr != 0 && macAddr == corruptEchoAtAddr) ? 0xDEADu : macAddr;
            out[0] = static_cast<uint8_t>(echoAddr & 0xFFu);
            out[1] = static_cast<uint8_t>((echoAddr >> 8) & 0xFFu);
            for (size_t i = 0; i < len - 2; i++) {
                const auto it = dm.find(static_cast<uint16_t>(macAddr + i));
                out[2 + i] = it == dm.end() ? 0 : it->second;
            }
            return true;
        }
        return false;
    }

    Bus bus()
    {
        return Bus{
            this,
            [](void *ctx, const uint8_t *data, size_t len) { return static_cast<MockBq27220 *>(ctx)->handleWrite(data, len); },
            [](void *ctx, uint8_t reg, uint8_t *out, size_t len) {
                return static_cast<MockBq27220 *>(ctx)->handleWriteRead(reg, out, len);
            },
            [](void *, uint32_t) {},
            [](void *, uint32_t) {},
        };
    }
};

} // namespace

void setUp(void) {}
void tearDown(void) {}

void test_mac_checksum_and_codec_vectors(void)
{
    // Exact TI SLUUBD4A §4.6 vector: Hibernate I LSB (0x9221) = 0x00 -> {0x21, 0x92, 0x00}, cksum = 0x4C.
    uint8_t hib[4] = {};
    TEST_ASSERT_TRUE(encodeDmPayload(DM_HIBERNATE_I_LSB, 0x00, 1, hib));
    TEST_ASSERT_EQUAL_UINT8(0x21, hib[0]);
    TEST_ASSERT_EQUAL_UINT8(0x92, hib[1]);
    TEST_ASSERT_EQUAL_UINT8(0x00, hib[2]);
    TEST_ASSERT_EQUAL_UINT8(0x4C, computeMacChecksum(hib, 3));

    // Big-endian 2-byte Design Capacity = 1500 (0x05DC) at 0x929F -> {0x9F, 0x92, 0x05, 0xDC}.
    uint8_t dc[4] = {};
    TEST_ASSERT_TRUE(encodeDmPayload(DM_DESIGN_CAPACITY, 1500, 2, dc));
    TEST_ASSERT_EQUAL_UINT8(0x9F, dc[0]);
    TEST_ASSERT_EQUAL_UINT8(0x92, dc[1]);
    TEST_ASSERT_EQUAL_UINT8(0x05, dc[2]);
    TEST_ASSERT_EQUAL_UINT8(0xDC, dc[3]);
    TEST_ASSERT_EQUAL_UINT8(0xED, computeMacChecksum(dc, 4));

    uint16_t decoded = 0;
    TEST_ASSERT_TRUE(decodeDmValue(dc + 2, 2, decoded));
    TEST_ASSERT_EQUAL_UINT16(1500, decoded);
    TEST_ASSERT_TRUE(decodeDmValue(hib + 2, 1, decoded));
    TEST_ASSERT_EQUAL_UINT16(0, decoded);

    TEST_ASSERT_FALSE(encodeDmPayload(DM_DESIGN_CAPACITY, 1500, 3, dc));
    TEST_ASSERT_FALSE(decodeDmValue(dc, 0, decoded));
}

void test_por_rom_defaults_syncs_and_seals(void)
{
    MockBq27220 mock;
    Profile profile = {};

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Updated), static_cast<int>(res.status));
    TEST_ASSERT_TRUE(res.ok());
    TEST_ASSERT_TRUE(res.seededFcc);
    TEST_ASSERT_EQUAL_UINT16(3000, res.fccBefore);
    TEST_ASSERT_EQUAL_UINT16(1500, res.fccAfter);
    TEST_ASSERT_EQUAL_UINT32(1, mock.enterCfgCount);
    TEST_ASSERT_EQUAL_UINT32(1, mock.exitReinitCount);
    TEST_ASSERT_EQUAL_UINT32(0, mock.exitNoReinitCount);
    TEST_ASSERT_FALSE(mock.sawForbiddenCmd);
    TEST_ASSERT_FALSE(mock.cfgUpdate);
    TEST_ASSERT_EQUAL_UINT8(SEC_SEALED, mock.sec);

    TEST_ASSERT_EQUAL_UINT16(1500, mock.getDmU16(DM_DESIGN_CAPACITY));
    TEST_ASSERT_EQUAL_UINT16(1500, mock.getDmU16(DM_FULL_CHARGE_CAPACITY));
    TEST_ASSERT_EQUAL_UINT16(180, mock.getDmU16(DM_TAPER_CURRENT));
    TEST_ASSERT_EQUAL_UINT16(0x0132, mock.getDmU16(DM_GAUGING_CONFIG));
    TEST_ASSERT_EQUAL_UINT16(3200, mock.getDmU16(DM_FIXED_EDV_0));
    TEST_ASSERT_EQUAL_UINT16(3350, mock.getDmU16(DM_FIXED_EDV_1));
    TEST_ASSERT_EQUAL_UINT16(3500, mock.getDmU16(DM_FIXED_EDV_2));
    TEST_ASSERT_EQUAL_UINT8(0x0D, mock.getDmU8(DM_SMOOTHING_CONFIG));
    TEST_ASSERT_EQUAL_UINT8(0x00, mock.getDmU8(DM_HIBERNATE_I_LSB));
}

void test_legacy_corruption_preserves_learned_fcc(void)
{
    MockBq27220 mock;
    Profile profile = {};
    // Simulate a Pager previously touched by mverch67/BQ27220 with valid learned FCC=1430 mAh.
    mock.sec = SEC_SEALED;
    mock.stdDesignCap = 1500;
    mock.stdFcc = 1430;
    mock.setDmU16(DM_DESIGN_CAPACITY, 1500);
    mock.setDmU16(DM_FULL_CHARGE_CAPACITY, 1430);
    mock.setDmU16(DM_OP_CONFIG_A, 0x0C8C);
    mock.setDmU16(DM_OP_CONFIG_B, 0x4C00);
    mock.setDmU16(DM_DESIGN_VOLTAGE, 3743);

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Updated), static_cast<int>(res.status));
    TEST_ASSERT_FALSE(res.seededFcc);
    TEST_ASSERT_EQUAL_UINT16(1430, res.fccBefore);
    TEST_ASSERT_EQUAL_UINT16(1430, res.fccAfter);
    TEST_ASSERT_EQUAL_UINT16(1430, mock.getDmU16(DM_FULL_CHARGE_CAPACITY));
    TEST_ASSERT_EQUAL_UINT16(0x0484, mock.getDmU16(DM_OP_CONFIG_A));
    TEST_ASSERT_EQUAL_UINT16(0x1800, mock.getDmU16(DM_OP_CONFIG_B));
    TEST_ASSERT_EQUAL_UINT16(3700, mock.getDmU16(DM_DESIGN_VOLTAGE));
    TEST_ASSERT_EQUAL_UINT8(SEC_SEALED, mock.sec);
    TEST_ASSERT_FALSE(mock.sawForbiddenCmd);
}

void test_warm_boot_skips_cfgupdate_and_preserves_fcc(void)
{
    MockBq27220 mock;
    Profile profile = {};
    mock.loadConfiguredProfile(profile, 1380);
    // Simulate post-Control_SEALED silicon state where Operation Config B has Default Seal (0x0800) set.
    mock.setDmU16(DM_OP_CONFIG_B, static_cast<uint16_t>(profile.opConfigB | 0x0800u));

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Verified), static_cast<int>(res.status));
    TEST_ASSERT_TRUE(res.ok());
    TEST_ASSERT_EQUAL_UINT8(0, res.updatedCount);
    TEST_ASSERT_FALSE(res.seededFcc);
    TEST_ASSERT_EQUAL_UINT16(1380, res.fccBefore);
    TEST_ASSERT_EQUAL_UINT16(1380, res.fccAfter);
    TEST_ASSERT_EQUAL_UINT32(0, mock.enterCfgCount);
    TEST_ASSERT_EQUAL_UINT32(0, mock.exitReinitCount);
    TEST_ASSERT_EQUAL_UINT32(0, mock.dmCommitCount);
    TEST_ASSERT_EQUAL_UINT8(SEC_SEALED, mock.sec);

    // Also verify a full POR sync followed immediately by a warm boot hits the Verified fast path.
    MockBq27220 porMock;
    const SyncResult firstBoot = verifyAndSync(porMock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Updated), static_cast<int>(firstBoot.status));
    TEST_ASSERT_EQUAL_UINT16(0x1800, porMock.getDmU16(DM_OP_CONFIG_B));
    const SyncResult secondBoot = verifyAndSync(porMock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Verified), static_cast<int>(secondBoot.status));
    TEST_ASSERT_EQUAL_UINT32(1, porMock.enterCfgCount);
    TEST_ASSERT_EQUAL_UINT32(1, porMock.exitReinitCount);
}

void test_mid_update_write_failure_cleans_up_cfgupdate(void)
{
    MockBq27220 mock;
    Profile profile = {};
    mock.failWriteAtAddr = DM_GAUGING_CONFIG;

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::WriteFailed), static_cast<int>(res.status));
    TEST_ASSERT_FALSE(res.ok());
    TEST_ASSERT_EQUAL_UINT16(DM_GAUGING_CONFIG, res.failedAddress);
    TEST_ASSERT_FALSE_MESSAGE(mock.cfgUpdate, "must never leave gauge stranded in CFGUPDATE");
    TEST_ASSERT_EQUAL_UINT32(1, mock.exitNoReinitCount);
    TEST_ASSERT_EQUAL_UINT32(0, mock.exitReinitCount);
    TEST_ASSERT_EQUAL_UINT8(SEC_SEALED, mock.sec);
    TEST_ASSERT_FALSE(mock.sawForbiddenCmd);
}

void test_bad_mac_echo_aborts_read_safely(void)
{
    MockBq27220 mock;
    Profile profile = {};
    mock.corruptEchoAtAddr = DM_TAPER_CURRENT;

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::ReadFailed), static_cast<int>(res.status));
    TEST_ASSERT_EQUAL_UINT16(DM_TAPER_CURRENT, res.failedAddress);
    TEST_ASSERT_EQUAL_UINT32(0, mock.enterCfgCount);
    TEST_ASSERT_EQUAL_UINT8(SEC_SEALED, mock.sec);
}

void test_unseal_lockout_fails_without_cfgupdate(void)
{
    MockBq27220 mock;
    Profile profile = {};
    mock.sec = SEC_SEALED;
    mock.rejectUnseal = true;

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::UnsealFailed), static_cast<int>(res.status));
    TEST_ASSERT_EQUAL_UINT32(0, mock.enterCfgCount);
    TEST_ASSERT_EQUAL_UINT8(SEC_SEALED, mock.sec);
}

void test_invalid_args_rejected_early(void)
{
    Bus emptyBus = {};
    Profile profile = {};
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::InvalidArgs), static_cast<int>(verifyAndSync(emptyBus, profile).status));

    MockBq27220 mock;
    profile.minValidFccMah = profile.designCapacityMah + 1;
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::InvalidArgs), static_cast<int>(verifyAndSync(mock.bus(), profile).status));
}

void test_persist_record_roundtrip_and_crc_checks(void)
{
    Profile profile = {};
    const PersistedState original = {1500, 1365, 7};
    uint8_t buf[PERSIST_RECORD_SIZE] = {};
    TEST_ASSERT_TRUE(encodePersistedState(original, buf, sizeof(buf)));

    PersistedState decoded = {};
    TEST_ASSERT_TRUE(decodePersistedState(buf, sizeof(buf), profile, decoded));
    TEST_ASSERT_EQUAL_UINT16(1500, decoded.designCapacityMah);
    TEST_ASSERT_EQUAL_UINT16(1365, decoded.learnedFccMah);
    TEST_ASSERT_EQUAL_UINT16(7, decoded.totalCycles);

    // Flip 1 bit in payload -> CRC mismatch must reject.
    uint8_t corrupt[PERSIST_RECORD_SIZE] = {};
    std::memcpy(corrupt, buf, sizeof(buf));
    corrupt[8] ^= 0x01u;
    TEST_ASSERT_FALSE(decodePersistedState(corrupt, sizeof(corrupt), profile, decoded));

    // Wrong magic -> reject.
    std::memcpy(corrupt, buf, sizeof(buf));
    corrupt[0] ^= 0xFFu;
    TEST_ASSERT_FALSE(decodePersistedState(corrupt, sizeof(corrupt), profile, decoded));

    // Wrong design capacity (e.g. different board/pack) -> reject.
    Profile otherPack = profile;
    otherPack.designCapacityMah = 1400;
    TEST_ASSERT_FALSE(decodePersistedState(buf, sizeof(buf), otherPack, decoded));

    // Out-of-range learned FCC (below minValidFccMah or above designCapacityMah) -> reject.
    const PersistedState tooLow = {1500, 499, 1};
    TEST_ASSERT_TRUE(encodePersistedState(tooLow, buf, sizeof(buf)));
    TEST_ASSERT_FALSE(decodePersistedState(buf, sizeof(buf), profile, decoded));

    const PersistedState tooHigh = {1500, 3000, 1};
    TEST_ASSERT_TRUE(encodePersistedState(tooHigh, buf, sizeof(buf)));
    TEST_ASSERT_FALSE(decodePersistedState(buf, sizeof(buf), profile, decoded));

    // Buffer too short -> reject.
    TEST_ASSERT_FALSE(encodePersistedState(original, buf, PERSIST_RECORD_SIZE - 1));
    TEST_ASSERT_FALSE(decodePersistedState(buf, PERSIST_RECORD_SIZE - 1, profile, decoded));
}

void test_por_seeds_fcc_from_persisted_value(void)
{
    MockBq27220 mock; // Boots at TI ROM defaults (3000 mAh / 3000 mAh)
    Profile profile = {};
    profile.seedFccMah = 1360;

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Updated), static_cast<int>(res.status));
    TEST_ASSERT_TRUE(res.seededFcc);
    TEST_ASSERT_EQUAL_UINT16(3000, res.fccBefore);
    TEST_ASSERT_EQUAL_UINT16(1360, res.fccAfter);
    TEST_ASSERT_EQUAL_UINT16(1360, mock.getDmU16(DM_FULL_CHARGE_CAPACITY));

    // Out-of-range seedFccMah falls back safely to designCapacityMah.
    MockBq27220 mock2;
    profile.seedFccMah = 2500;
    const SyncResult res2 = verifyAndSync(mock2.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Updated), static_cast<int>(res2.status));
    TEST_ASSERT_EQUAL_UINT16(1500, res2.fccAfter);
}

void test_warm_boot_prefers_live_fcc_over_seed(void)
{
    MockBq27220 mock;
    Profile profile = {};
    profile.seedFccMah = 1360;
    mock.loadConfiguredProfile(profile, 1320);
    mock.setDmU16(DM_OP_CONFIG_B, static_cast<uint16_t>(profile.opConfigB | 0x0800u));

    const SyncResult res = verifyAndSync(mock.bus(), profile);
    TEST_ASSERT_EQUAL(static_cast<int>(SyncStatus::Verified), static_cast<int>(res.status));
    TEST_ASSERT_EQUAL_UINT16(1320, res.fccAfter);
    TEST_ASSERT_EQUAL_UINT16(1320, mock.getDmU16(DM_FULL_CHARGE_CAPACITY));
    TEST_ASSERT_EQUAL_UINT32(0, mock.enterCfgCount);
}

void test_should_persist_hysteresis_and_cycles(void)
{
    Profile profile = {};
    PersistedState persisted = {};
    PersistedState next = {};

    // Fresh cell at design capacity, 0 cycles -> no spurious flash write.
    TEST_ASSERT_FALSE(shouldPersistState(profile, false, persisted, 1500, 1500, 0, 0, next));
    // Sub-threshold drift (< 10 mAh) with no new cycle -> skipped.
    TEST_ASSERT_FALSE(shouldPersistState(profile, false, persisted, 1500, 1491, 0, 0, next));
    // Learned drop >= 10 mAh -> persisted!
    TEST_ASSERT_TRUE(shouldPersistState(profile, false, persisted, 1500, 1440, 1, 0, next));
    TEST_ASSERT_EQUAL_UINT16(1500, next.designCapacityMah);
    TEST_ASSERT_EQUAL_UINT16(1440, next.learnedFccMah);
    TEST_ASSERT_EQUAL_UINT16(1, next.totalCycles);

    // Subsequent check with same FCC & cycle count -> skipped.
    persisted = next;
    TEST_ASSERT_FALSE(shouldPersistState(profile, true, persisted, 1500, 1440, 1, 1, next));
    TEST_ASSERT_FALSE(shouldPersistState(profile, true, persisted, 1500, 1435, 1, 1, next));

    // After a POR (gauge CycleCount reset to 0 -> 1), cumulative totalCycles increments from 1 -> 2.
    TEST_ASSERT_TRUE(shouldPersistState(profile, true, persisted, 1500, 1438, 1, 0, next));
    TEST_ASSERT_EQUAL_UINT16(1438, next.learnedFccMah);
    TEST_ASSERT_EQUAL_UINT16(2, next.totalCycles);

    // Mid-session POR (DesignCapacity=3000) or out-of-range FCC -> never persisted.
    TEST_ASSERT_FALSE(shouldPersistState(profile, true, persisted, 3000, 1400, 2, 1, next));
    TEST_ASSERT_FALSE(shouldPersistState(profile, true, persisted, 1500, 3000, 2, 1, next));
    TEST_ASSERT_FALSE(shouldPersistState(profile, true, persisted, 1500, 400, 2, 1, next));
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_mac_checksum_and_codec_vectors);
    RUN_TEST(test_por_rom_defaults_syncs_and_seals);
    RUN_TEST(test_legacy_corruption_preserves_learned_fcc);
    RUN_TEST(test_warm_boot_skips_cfgupdate_and_preserves_fcc);
    RUN_TEST(test_mid_update_write_failure_cleans_up_cfgupdate);
    RUN_TEST(test_bad_mac_echo_aborts_read_safely);
    RUN_TEST(test_unseal_lockout_fails_without_cfgupdate);
    RUN_TEST(test_invalid_args_rejected_early);
    RUN_TEST(test_persist_record_roundtrip_and_crc_checks);
    RUN_TEST(test_por_seeds_fcc_from_persisted_value);
    RUN_TEST(test_warm_boot_prefers_live_fcc_over_seed);
    RUN_TEST(test_should_persist_hysteresis_and_cycles);
    exit(UNITY_END());
}

void loop() {}
