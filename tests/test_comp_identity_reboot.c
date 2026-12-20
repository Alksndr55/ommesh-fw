/* Test the actual ESP32-S3 shutdown path with a RAM NOR backend.
 * Unused hardware paths from the application are discarded at link time. */
#include "test_harness.h"
#include "../src/app/app_companion.c"

#define assert(cond) CHECK(cond, "companion_identity_reboot")


u8 g_comp_identity_dirty;
u32 g_esp_sim_flash_ptr;
u32 g_esp_comp_base = 4096u;
u32 g_esp_comp_size = 0x15000u;
CliPrefs g_cli_prefs;
static u8 nor[0x16000u];
static u32 connected, erased, stopped, rebooted;
static u32 fwstate_confirmed, ota_confirmed, boot_outcome, boot_has_rb;

u32 hal_ble_is_connected(void) { return connected; }
static u32 confirm_ok = 1u;
u32 hal_esp_ota_confirm(void) { ota_confirmed++; return confirm_ok; }
void mc_fwstate_confirm(void *st) { (void)st; fwstate_confirmed++; }
void mc_fwpull_set_boot_outcome(u8 outcome, u8 has_rollback) {
    boot_outcome = outcome;
    boot_has_rb = has_rollback;
}
void hal_ble_stop(void) { stopped++; connected = 0u; }
void hal_wdt_feed(void) {}
void hal_reboot(void) { rebooted++; }
static i32 mock_read(void *ctx, u32 addr, u8 *out, u32 len) {
    memcpy(out, nor + addr, len);
    return MC_FL_OK;
}
static i32 mock_write(void *ctx, u32 addr, const u8 *data, u32 len) {
    assert(!connected);
    for (u32 i = 0; i < len; i++) nor[addr + i] &= data[i];
    return MC_FL_OK;
}
static i32 mock_erase(void *ctx, u32 addr, u32 len) {
    assert(!connected);
    memset(nor + addr, 0xff, len);
    erased++;
    return MC_FL_OK;
}
const FlashOps g_esp_flash_ops = {mock_read, mock_write, mock_erase, 0};

int test_main(void) {
    u8 prior[96], saved[96], expected[96];
    memset(nor, 0xff, sizeof(nor));
    memset(prior, 10, sizeof(prior));
    assert(mc_storage_save_pair_safe(&g_esp_flash_ops, 4096u, 8192u, prior, 96u) == 1u);
    comp_reboot(); /* no pending identity: no extra write */
    assert(erased == 1u && rebooted == 1u);
    t_pass("clean_reboot_does_not_write_identity");
    memset(g_node_state.prv_key, 20, 64u);
    memset(g_node_state.pub_key, 30, 32u);
    memset(expected, 20, 64u);
    memset(expected + 64u, 30, 32u);

    connected = 1u;
    g_comp_identity_dirty = 1u; /* valid import accepted by core */
    comp_identity_poll_save(0u);
    assert(erased == 1u && stopped == 0u && g_comp_identity_dirty == 1u);
    comp_reboot();
    assert(stopped == 1u && rebooted == 2u);
    assert(erased == 2u && g_comp_identity_dirty == 0u);
    memset(&g_node_state, 0u, sizeof(g_node_state));
    assert(mc_storage_load_pair_safe(&g_esp_flash_ops, 4096u, 8192u, saved, 96u) == 96);
    CHECK_MEM(saved, expected, 96u, "persist_identity_on_ble_reboot");
    t_pass("persist_identity_on_ble_reboot");

    g_comp_identity_dirty = 1u;
    g_cli_prefs.erase_req = 1u;
    comp_factory_erase_flash();
    u32 before_reboot = erased;
    comp_reboot();
    assert(erased == before_reboot && rebooted == 3u);
    assert(mc_storage_load_pair_safe(&g_esp_flash_ops, 4096u, 8192u, saved, 96u) < 0);
    t_pass("factory_reset_does_not_restore_pending_identity");

    fwstate_confirmed = 0u; ota_confirmed = 0u; boot_outcome = 0xFFu; boot_has_rb = 0xFFu;
    app_plat_ota_confirm(0u, 1u);
    assert(fwstate_confirmed == 1u && ota_confirmed == 1u);
    assert(app_plat_boot_outcome(0u) == (u32)FWP_BOOT_NORMAL);
    t_pass("esp_ota_normal_startup_unchanged");

    fwstate_confirmed = 0u; ota_confirmed = 0u; boot_outcome = 0xFFu; boot_has_rb = 0xFFu;
    app_plat_ota_confirm(2u, 1u);
    assert(fwstate_confirmed == 0u && ota_confirmed == 0u);
    assert(app_plat_boot_outcome(2u) == (u32)FWP_BOOT_ROLLED_BACK);
    t_pass("esp_ota_rollback_not_confirmed");

    fwstate_confirmed = 0u; ota_confirmed = 0u; boot_outcome = 0xFFu; boot_has_rb = 0xFFu;
    connected = 0u;
    app_plat_ota_confirm(1u, 0u);
    assert(fwstate_confirmed == 0u && ota_confirmed == 0u);
    assert(app_plat_boot_outcome(1u) == (u32)FWP_BOOT_TRIAL);
    app_plat_ota_deferred_confirm(120000u, 1u);
    assert(ota_confirmed == 0u && boot_outcome == 0xFFu);
    t_pass("esp_ota_unhealthy_trial_not_confirmed");

    fwstate_confirmed = 0u; ota_confirmed = 0u; boot_outcome = 0xFFu; boot_has_rb = 0xFFu;
    app_plat_ota_confirm(1u, 1u);
    assert(fwstate_confirmed == 1u && ota_confirmed == 1u);
    assert(app_plat_boot_outcome(1u) == (u32)FWP_BOOT_UPDATED);
    t_pass("esp_ota_healthy_trial_confirmed");

    confirm_ok = 0u;
    fwstate_confirmed = 0u;
    app_plat_ota_confirm(1u, 1u);
    assert(fwstate_confirmed == 0u);
    assert(app_plat_boot_outcome(1u) == (u32)FWP_BOOT_TRIAL);
    t_pass("esp_ota_failed_confirmation_stays_trial");

    /* #07: unavailable store must perform 0 erases and preserve dirty flag until retry */
    u32 er_before = erased;
    g_esp_comp_size = 0u;
    g_comp_identity_dirty = 1u;
    comp_identity_poll_save(1u);
    assert(erased == er_before);
    assert(g_comp_identity_dirty == 1u);
    g_esp_comp_size = 0x15000u;
    comp_identity_poll_save(1u);
    assert(erased == er_before + 1u);
    assert(g_comp_identity_dirty == 0u);
    t_pass("comp_save_preserves_dirty_when_store_unavailable");
    return 0;
}
