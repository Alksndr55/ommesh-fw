#include "mc_core.h"
#include "mc_comp.h"
#include "mc_ota.h"
#include "test_harness.h"
#include "../src/app/promicro_recovery_usb.h"

#define R90 0x0007B000u
#define HOME 0x0008F000u
#define LEGACY 0x0009C000u
#define LFS 0x000ED000u
#define N (1u << 20)
static ALIGN4 u8 flash_data[N], scratch[4096], record[96];
static NodeState node;
static u32 writes, erases, rng_calls, fail_at, unreadable;

static i32 rd(void *ctx, u32 addr, u8 *buf, u32 n) {
    (void)ctx;
    if (addr > N || n > N - addr || (unreadable && addr <= unreadable && unreadable - addr < n)) return -1;
    memcpy(buf, flash_data + addr, n);
    return MC_FL_OK;
}
static i32 wr(void *ctx, u32 addr, const u8 *buf, u32 n) {
    (void)ctx;
    if (++writes == fail_at || addr < HOME || addr > HOME + 4096u || n > HOME + 4096u - addr)
        return -1;
    for (u32 i = 0u; i < n; i++) flash_data[addr + i] &= buf[i];
    return MC_FL_OK;
}
static i32 erase(void *ctx, u32 addr, u32 n) {
    (void)ctx;
    erases++;
    if (addr != HOME || n != 4096u) return -1;
    memset(flash_data + addr, 0xFF, n);
    return MC_FL_OK;
}
static const FlashOps fl = { rd, wr, erase, NULL };
static void rng(u8 *out, u32 n) { rng_calls++; memset(out, 0x22, n); }
static void clear(void) {
    memset(flash_data, 0xFF, sizeof(flash_data));
    writes = erases = rng_calls = fail_at = unreadable = 0u;
}
static u32 boot(void) {
    memset(&node, 0, sizeof(node));
    node.board_id = BOARD_PROMICRO;
    node.role = MC_ADV_TYPE_CHAT;
    u32 fem = 0u;
    return mc_promicro_companion_identity_boot(&node, &fl, scratch, &fem,
                                               flash_data + LFS, 0x7000u, rng);
}
static void put_identity(u32 a, u32 seq, const u8 *id) {
    mc_wr_le32(flash_data + a, 0x5352434du);
    mc_wr_le32(flash_data + a + 4u, seq);
    mc_wr_le32(flash_data + a + 8u, 96u);
    mc_wr_le32(flash_data + a + 12u, mc_crc32(0u, id, 96u));
    memcpy(flash_data + a + 16u, id, 96u);
}

static u32 usb_polls, usb_writes, usb_resets;
static i32 usb_next = -1;
static void test_poll(void) { usb_polls++; }
static i32 test_read(void) { return usb_next; }
static void test_reset(void) { usb_resets++; }
static void test_write(const u8 *buf, u32 len) {
    static const u8 prefix[] = "Pro Micro identity unresolved. Radio/BLE off.";
    static const u8 wiping[] = "Wiping Pro Micro storage";
    if (len >= sizeof(wiping) - 1u && memcmp(buf, wiping, sizeof(wiping) - 1u) == 0) {
        usb_writes++;
        return;
    }
    CHECK(len > sizeof(prefix), "usb_nonempty_status");
    CHECK_MEM(buf, prefix, sizeof(prefix) - 1u, "usb_fixed_status");
    usb_writes++;
}

static void put_lnt_identity(u32 a, const u8 *id) {
    mc_wr_le32(flash_data + a + 0u, 0x5352434Du); /* "MCRS" */
    mc_wr_le32(flash_data + a + 4u, 0x544E4C2Du); /* "-LNT" */
    mc_wr_le32(flash_data + a + 8u, 1u);
    mc_wr_le32(flash_data + a + 12u, 0u);
    u32 r = a + 16u;
    mc_wr_le32(flash_data + r + 0u, 0x5252434Du); /* "MCRR" */
    flash_data[r + 4u] = 1u; /* TAG_BLOB */
    flash_data[r + 5u] = 0u; /* key 0 = identity */
    mc_wr_le16(flash_data + r + 6u, 96u);
    mc_wr_le32(flash_data + r + 8u, mc_crc32(0u, id, 96u));
    memcpy(flash_data + r + 12u, id, 96u);
}

static void feed_usb(PromicroRecoveryUsb *st, const char *s) {
    while (*s) {
        usb_next = (u8)*s++;
        (void)promicro_recovery_usb_poll_ex(st, test_poll, test_read, test_write, test_reset);
    }
}

void test_main(void) {
    u8 seed[32];
    memset(seed, 0x51, sizeof(seed));
    mc_ed25519_from_seed(seed, record, record + 64u);

    clear();
    put_identity(R90 + 4096u, 7u, record);
    /* Unrelated spill bytes are not a second candidate; recognizable broken
     * LittleFS is handled separately, and never permits fresh generation. */
    flash_data[LFS + 0x423u] = 0xA5u;
    CHECK_EQ(boot(), MC_ID_OK, "r90_migrates");
    CHECK_MEM(node.pub_key, record + 64u, 32u, "r90_same_public_identity");
    CHECK_MEM(flash_data + R90 + 4096u + 16u, record, 96u, "origin_unchanged");
    CHECK_EQ(rng_calls, 0u, "no_r90_generation");
    CHECK_EQ(erases, 1u, "only_blank_native_first_slot_erased");
    writes = erases = 0u;
    CHECK_EQ(boot(), MC_ID_OK, "restart_uses_primary");
    CHECK_EQ(writes | erases | rng_calls, 0u, "healthy_restart_readonly");
    t_pass("r90_alt_slot_to_verified_native_then_read_only_restart");

    clear();
    put_identity(LEGACY, 4u, record);
    CHECK_EQ(boot(), MC_ID_OK, "legacy_pair_loads");
    CHECK_MEM(node.pub_key, record + 64u, 32u, "legacy_same_public_identity");
    CHECK_EQ(writes | erases | rng_calls, 0u, "legacy_readonly_on_boot");
    t_pass("legacy_0x9c000_remains_read_compatible");

    clear();
    flash_data[HOME + 255u] = 3u;
    put_identity(R90, 2u, record);
    CHECK_EQ(boot(), MC_ID_HOLD, "dirty_primary_holds_even_with_source");
    CHECK_EQ(writes | erases | rng_calls, 0u, "dirty_primary_inert");
    clear();
    flash_data[0xDA000u] = 'M';
    CHECK_EQ(boot(), MC_ID_HOLD, "shared_log_is_evidence_not_key_source");
    CHECK_EQ(writes | erases | rng_calls, 0u, "shared_log_not_modified");
    clear();
    flash_data[HOME + 0x2034u] = 5u;
    CHECK_EQ(boot(), MC_ID_HOLD, "preferences_without_identity_are_not_blank");
    CHECK_EQ(writes | erases | rng_calls, 0u, "prefs_not_modified");
    t_pass("dirty_home_and_role_shared_log_cannot_trigger_generation_or_erase");

    clear();
    put_identity(R90, 8u, record);
    unreadable = HOME + 4096u;
    CHECK_EQ(boot(), MC_ID_HOLD, "unreadable_peer_holds");
    CHECK_EQ(writes | erases | rng_calls, 0u, "read_error_inert");
    clear();
    record[64] ^= 1u;
    put_identity(R90, 8u, record);
    CHECK_EQ(boot(), MC_ID_HOLD, "valid_crc_wrong_public_identity_holds");
    CHECK_EQ(writes | erases | rng_calls, 0u, "corrupt_identity_inert");
    record[64] ^= 1u;
    t_pass("read_error_and_invalid_ed25519_fail_closed");

    clear();
    put_identity(R90, 9u, record);
    fail_at = 2u; /* first chunk written, interrupt before commit */
    CHECK_EQ(boot(), MC_ID_HOLD, "interrupted_copy_not_used");
    CHECK_MEM(flash_data + R90 + 16u, record, 96u, "interrupted_source_unchanged");
    writes = erases = fail_at = 0u;
    CHECK_EQ(boot(), MC_ID_HOLD, "torn_destination_remains_recoverable");
    CHECK_EQ(writes | erases | rng_calls, 0u, "torn_destination_not_reformatted");
    t_pass("interrupted_native_copy_preserves_source_and_never_automatically_reformats");

    clear();
    /* Residual installer RECORD page at 0xD9000 must not block blank provisioning. */
    mc_wr_le32(flash_data + 0x000D9000u, 0x5352434Du);
    CHECK_EQ(boot(), MC_ID_OK, "proven_blank_with_record_page_can_provision");
    CHECK_EQ(rng_calls, 1u, "one_new_identity");
    u8 pub[32];
    memcpy(pub, node.pub_key, 32u);
    writes = erases = 0u;
    CHECK_EQ(boot(), MC_ID_OK, "provisioned_restart");
    CHECK_MEM(node.pub_key, pub, sizeof(pub), "fresh_identity_stable");
    CHECK_EQ(writes | erases, 0u, "fresh_restart_readonly");
    CHECK_EQ(rng_calls, 1u, "no_second_key_generation");
    t_pass("blank_provisioning_readback_and_restart");

    /* In-place OTA MCRS-LNT boot: HOME holds raw firmware staging bytes until take-back. */
    clear();
    put_lnt_identity(0x000D1000u, record);
    memset(flash_data + HOME, 0x3Cu, 256u);
    CHECK_EQ(boot(), MC_ID_OK, "lnt_boots_with_ota_staging_in_home");
    CHECK_MEM(node.pub_key, record + 64u, 32u, "lnt_same_public_identity");
    CHECK_EQ(g_comp_mcrs_lent, 1u, "lnt_flag_set_for_take_back");
    CHECK_EQ(writes | erases | rng_calls, 0u, "lnt_boot_readonly");
    /* Conflicting valid MCRS identity in HOME must still hold. */
    u8 other_seed[32], other_rec[96];
    memset(other_seed, 0x77, sizeof(other_seed));
    mc_ed25519_from_seed(other_seed, other_rec, other_rec + 64u);
    put_identity(HOME, 1u, other_rec);
    CHECK_EQ(boot(), MC_ID_HOLD, "lnt_conflicting_native_identity_holds");
    t_pass("mcrs_lnt_inplace_ota_boot_and_conflict_guard");

    CHECK_EQ(promicro_recovery_usb_poll(test_poll, test_read, test_write), (u32)-1, "late_usb_attach");
    usb_next = 0x71; /* other input never enters the normal dispatcher */
    (void)promicro_recovery_usb_poll(test_poll, test_read, test_write);
    CHECK_EQ(usb_writes, 0u, "no_banner_lost_on_early_boot");
    usb_next = '\n';
    (void)promicro_recovery_usb_poll(test_poll, test_read, test_write);
    (void)promicro_recovery_usb_poll(test_poll, test_read, test_write);
    CHECK_EQ(usb_writes, 2u, "repeatable_status_on_enter");
    CHECK_EQ(usb_polls, 4u, "unconditional_usb_poll_services_touch");
    PromicroRecoveryUsb rst = { { 0u }, 0u, 0u };
    feed_usb(&rst, "<reset\n");
    feed_usb(&rst, "reset1\n");
    feed_usb(&rst, "re\n");
    CHECK_EQ(usb_resets, 0u, "partial_or_binary_input_never_wipes");
    feed_usb(&rst, "resX\bet\r");
    CHECK_EQ(usb_resets, 1u, "exact_reset_line_triggers_wipe");
    t_pass("recovery_usb_replies_on_enter_and_accepts_explicit_reset");
    sys_exit(0);
}
