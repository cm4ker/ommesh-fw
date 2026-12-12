/* Run the real companion shutdown/OTA gates with a RAM NOR backend.
 * Only the application and pair store are under test here. The contact,
 * channel, and text prefs serializers have their own console-api tests. */
#include "test_harness.h"
#include "../src/app/app_companion.c"

#define assert(cond) CHECK(cond, "companion_identity_reboot")
#define BASE 4096u
#define SIZE 0x15000u

u8 g_comp_identity_dirty, g_comp_gps_dirty, g_comp_gps_en, g_comp_cli_non_serial;
u8 g_comp_ui_show_clock, g_comp_screen_mode, g_comp_ble_name[32];
u32 g_comp_ble_pin, g_comp_contacts_dirty, g_comp_channels_dirty;
CliPrefs g_cli_prefs;
PowerSaveState g_ps_state;
static u32 connected, erased, stopped, rebooted, now, contact_fail, pending, fail_addr;
static u32 contacts_saved, channels_saved, prefs_saved;
static u8 bonds[50];
#if defined(ARCH_ARM)
u8 g_ota_sess[4096], g_plan_buf[4160], g_comp_bonds_buf[200];
u8 g_app_flash_ops[24] ALIGN4;
u32 g_nrf_sim_flash_ptr, g_ota_apply_len, g_comp_mcrs_lent;
u32 g_comp_mcrs_base = BASE, g_comp_mcrs_size = SIZE;
#define store_base g_comp_mcrs_base
#define ops ((const FlashOps *)g_app_flash_ops)
static u8 nor[0x8E000u];
void _app_apply_ota_if_ready(void) { g_ota_apply_len = 0u; rebooted++; }
static void request_ota(void) {
    wr_le32(g_ota_sess + 12u, 2u);
    g_ota_apply_len = 4096u;
}
u32 sd_ble_take_bonds_dirty(const u8 **out) {
#else
u32 g_esp_sim_flash_ptr, g_esp_ota_reboot_req;
u32 g_esp_comp_base = BASE, g_esp_comp_size = SIZE;
#define store_base g_esp_comp_base
#define ops (&g_esp_flash_ops)
static u8 nor[BASE + SIZE];
#if defined(ARCH_RV32)
u8 g_app_ota_slot[OTA_SLOT_SIZE];
#else
u8 g_nvm_stage[NVM_STAGE_SIZE];
#endif
static void request_ota(void) { g_esp_ota_reboot_req = 1u; }
u32 hal_ble_take_bonds_dirty(const u8 **out) {
#endif
    if (!pending) return 0u;
    pending = 0u;
    *out = bonds;
    return sizeof(bonds);
}
u32 hal_millis(void) { return now; }
void hal_delay_ms(u32 ms) { now += ms; }
void hal_serial_write(const u8 *buf, u32 len) {}
void hal_ble_poll(u32 ms) {}
void hal_ble_start(const u8 *name, u32 pin, const u8 *data, u32 len, u32 ota) {}
u32 hal_ble_is_connected(void) { return connected; }
void hal_ble_stop(void) { stopped++; connected = 0u; }
static u32 feeds;
void hal_wdt_feed(void) { feeds++; }
void hal_reboot(void) { rebooted++; }
void mc_stats_note_err_event(void) {}
u32 mc_companion_save_contacts(const FlashOps *fl, u32 base, u32 size) {
    if (contact_fail) return 0u;
    contacts_saved++;
    return 1u;
}
u32 mc_companion_save_channels(const FlashOps *fl, u32 base, u8 *scratch) {
    channels_saved++;
    return 1u;
}
u32 mc_companion_flush_prefs(NodeState *node, const FlashOps *fl,
                             u32 base, u8 *scratch, u32 ms, McPersistRetry *retry,
                             void (*log)(const u8 *, u32)) {
    prefs_saved++;
    g_cli_prefs.prefs_dirty = 0u;
    return 1u;
}
static i32 mock_read(void *ctx, u32 addr, u8 *out, u32 len) {
    assert(addr + len <= sizeof(nor));
    memcpy(out, nor + addr, len);
    return MC_FL_OK;
}
static i32 mock_write(void *ctx, u32 addr, const u8 *data, u32 len) {
    assert(!connected && addr + len <= sizeof(nor));
    for (u32 i = 0; i < len; i++) nor[addr + i] &= data[i];
    return MC_FL_OK;
}
#if defined(ARCH_RV32)
static i32 mock_erase(void *ctx, u32 addr) {
    const u32 len = 4096u;
#else
static i32 mock_erase(void *ctx, u32 addr, u32 len) {
#endif
    assert(!connected && addr + len <= sizeof(nor));
    if (fail_addr && addr == fail_addr) return MC_FL_ERR;
    memset(nor + addr, 0xff, len);
    erased++;
    return MC_FL_OK;
}
#if defined(ARCH_ARM)
u32 _app_fl_erase(void *ctx, u32 addr, u32 len) { return mock_erase(ctx, addr, len); }
static const FlashOps test_ops = {mock_read, mock_write, mock_erase, 0};
#elif defined(ARCH_RV32)
const FlashOps g_esp_flash_ops = {mock_read, mock_write, (i32 (*)(void *, u32, u32))mock_erase, 0};
#else
const FlashOps g_esp_flash_ops = {mock_read, mock_write, mock_erase, 0};
#endif

int test_main(void) {
    u8 prior[96], saved[96], expected[96];
#if defined(ARCH_ARM)
    memcpy(g_app_flash_ops, &test_ops, sizeof(test_ops));
#endif
    memset(nor, 0xff, sizeof(nor));
    memset(prior, 10, sizeof(prior));
    assert(mc_storage_save_pair_safe(ops, BASE, BASE + 4096u, prior, 96u) == 1u);
    request_ota();
    comp_apply_pending_ota();
    assert(erased == 1u && rebooted == 1u);
    t_pass("clean_reboot_does_not_write_identity");

    memset(g_node_state.prv_key, 20, 64u);
    memset(g_node_state.pub_key, 30, 32u);
    memset(expected, 20, 64u);
    memset(expected + 64u, 30, 32u);
    g_comp_identity_dirty = 1u;
#if defined(ARCH_XTENSA)
    connected = 1u;
    comp_identity_poll_save(0u);
    assert(erased == 1u && stopped == 0u && g_comp_identity_dirty == 1u);
#endif
    request_ota();
    comp_apply_pending_ota();
#if defined(ARCH_XTENSA)
    assert(stopped == 1u);
#endif
    assert(erased == 2u && rebooted == 2u && g_comp_identity_dirty == 0u);
    memset(&g_node_state, 0u, sizeof(g_node_state));
    assert(mc_storage_load_pair_safe(ops, BASE, BASE + 4096u, saved, 96u) == 96);
    CHECK_MEM(saved, expected, 96u, "persist_identity_on_ble_reboot");
    t_pass("persist_identity_on_ble_reboot");

    g_comp_contacts_dirty = g_comp_channels_dirty = g_cli_prefs.prefs_dirty = 1u;
    g_ps_state.prefs_dirty = 1u;
    contact_fail = 1u;
    request_ota();
    comp_apply_pending_ota();
    assert(rebooted == 2u && g_comp_contacts_dirty && !contacts_saved);
    assert(channels_saved == 1u && prefs_saved == 1u && !g_comp_gps_dirty);
    assert(erased == 3u && !g_ps_state.prefs_dirty);
    contact_fail = 0u;
    comp_apply_pending_ota();
    assert(rebooted == 2u && !contacts_saved);
    now += 3000u;
    comp_apply_pending_ota();
    assert(rebooted == 3u && contacts_saved == 1u && !g_comp_contacts_dirty);
    assert(channels_saved == 1u && prefs_saved == 1u);
    t_pass("ota_waits_for_contact_retry_and_flushes_all_state");

    g_comp_channels_dirty = g_comp_identity_dirty = g_cli_prefs.prefs_dirty = 1u;
    store_base = 0u;
    request_ota();
    comp_apply_pending_ota();
    assert(rebooted == 3u && g_comp_channels_dirty && g_comp_identity_dirty && g_cli_prefs.prefs_dirty);
    store_base = BASE;
    now += 3000u;
    comp_apply_pending_ota();
    assert(rebooted == 4u && !g_comp_channels_dirty && !g_comp_identity_dirty && !g_cli_prefs.prefs_dirty);
    t_pass("ota_requires_writable_store");

    memset(bonds, 0x5a, sizeof(bonds));
    pending = 1u;
    fail_addr = BASE + 0x8000u;
    request_ota();
    comp_apply_pending_ota();
    assert(rebooted == 4u && !pending);
    fail_addr = 0u;
    now += 3000u;
    comp_apply_pending_ota();
    assert(rebooted == 5u);
    assert(mc_storage_load_pair_safe(ops, BASE + 0x8000u, BASE + 0x9000u, saved, 96u) == 50);
    CHECK_MEM(saved, bonds, sizeof(bonds), "bonds_readback");
    t_pass("ota_retries_consumed_dirty_bonds");

    g_comp_identity_dirty = 1u;
    g_cli_prefs.erase_req = 1u;
    request_ota();
    comp_apply_pending_ota();
    assert(rebooted == 5u);
    g_cli_prefs.erase_req = 0u;
    fail_addr = BASE + 0x4000u;
    feeds = 0u;
    assert(app_companion_begin_reset() == ERR_CODE_FILE_IO_ERROR);
#if !defined(ARCH_RV32)
    assert(feeds >= (SIZE - 0x4000u) / 4096u);
#endif
    assert(rebooted == 5u && g_comp_identity_dirty);
    assert(mc_storage_load_pair_safe(ops, BASE, BASE + 4096u, saved, 96u) == 96);
    t_pass("reset_io_error_keeps_identity_and_blocks_reboot");
#if defined(ARCH_XTENSA)
    connected = 1u;
    g_comp_cli_non_serial = 1u;
    u32 before = erased;
    assert(app_companion_begin_reset() == 0u && erased == before);
    g_cli_prefs.erase_req = 1u;
    assert(comp_force_save(1u) && !connected);
    assert(!comp_finish_ble_reset() && !g_cli_prefs.erase_req);
    assert(rebooted == 5u && g_comp_identity_dirty);
    t_pass("ble_ack_accepts_only_no_reboot_after_erase_failure");
    connected = 1u;
    assert(app_companion_begin_reset() == 0u);
    g_cli_prefs.erase_req = 1u;
    fail_addr = 0u;
    assert(comp_force_save(1u) && comp_finish_ble_reset());
#else
    fail_addr = 0u;
    assert(app_companion_begin_reset() == 0u);
    g_cli_prefs.erase_req = 1u;
#endif
    u32 before_reboot = erased;
    assert(comp_force_save(1u));
    hal_reboot();
    assert(erased == before_reboot && rebooted == 6u && !g_comp_identity_dirty);
    assert(mc_storage_load_pair_safe(ops, BASE, BASE + 4096u, saved, 96u) < 0);
    t_pass("factory_reset_does_not_restore_pending_identity");
    return 0;
}
