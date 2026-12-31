/* ESP32-C6 / ESP32-S3 repeater OTA health gating against the common runtime. */
#include "test_harness.h"
#define ROLE_REPEATER 1
#include "../src/app/app_common.c"

#define assert(cond) CHECK(cond, "esp_ota_health")

FwState g_fw_st;
static u32 ota_confirm_calls;
static u32 fwstate_confirm_calls;
static u32 boot_outcome;
static u32 boot_has_rb;
static u32 ble_connected;

u32 g_esp_sim_flash_ptr;
u32 g_esp_run_base;
u32 g_esp_run_size;
u32 g_esp_comp_base;
u32 g_esp_comp_size;

u32 hal_ble_is_connected(void) { return ble_connected; }
u32 hal_esp_ota_confirm(void) { ota_confirm_calls++; return 1u; }
void mc_fwstate_confirm(void *st) { (void)st; fwstate_confirm_calls++; }
void mc_fwpull_set_boot_outcome(u8 outcome, u8 has_rollback) {
    boot_outcome = outcome;
    boot_has_rb = has_rollback;
}

static void reset_ota_case(void) {
    ota_confirm_calls = 0u;
    fwstate_confirm_calls = 0u;
    boot_outcome = 0xFFu;
    boot_has_rb = 0xFFu;
    ble_connected = 0u;
}

int test_main(void) {
    const u32 size = 2u * FWSHARE_SLOT_SIZE + 0x80000u;
    assert(esp_fwstore_slots(0x10000u, size, 0x7F000u) == 2u);
    assert(esp_fwstore_slots(0x10000u, size, 0x7F001u) == 1u);
    assert(esp_fwstore_slots(0x10000u, size, 0x7F001u + FWSHARE_SLOT_SIZE) == 0u);
    assert(esp_fwstore_slots(0x10000u, size, 0u) == 0u);
    assert(esp_fwstore_slots(0xFFFF0000u, size, 1u) == 0u);
    t_pass("esp_fwstore_slot_guard");

    reset_ota_case();
    app_plat_ota_confirm(0u, 1u);
    app_plat_ota_deferred_confirm(60000u, 0u);
    assert(fwstate_confirm_calls == 1u && ota_confirm_calls == 1u);
    assert(app_plat_boot_outcome(0u) == (u32)FWP_BOOT_NORMAL);
    t_pass("esp_rptr_normal_startup_unchanged");

    reset_ota_case();
    app_plat_ota_confirm(2u, 1u);
    assert(fwstate_confirm_calls == 0u && ota_confirm_calls == 0u);
    assert(app_plat_boot_outcome(2u) == (u32)FWP_BOOT_ROLLED_BACK);
#if defined(ARCH_XTENSA)
    app_plat_ota_deferred_confirm(60000u, 2u);
    assert(ota_confirm_calls == 0u && boot_outcome == 0xFFu);
#endif
    t_pass("esp_rptr_rollback_not_confirmed");

    reset_ota_case();
    app_plat_ota_confirm(1u, 0u);
    assert(fwstate_confirm_calls == 0u && ota_confirm_calls == 0u);
    assert(app_plat_boot_outcome(1u) == (u32)FWP_BOOT_TRIAL);
#if defined(ARCH_XTENSA)
    app_plat_ota_deferred_confirm(120000u, 1u);
    assert(ota_confirm_calls == 0u && boot_outcome == 0xFFu);
#endif
    t_pass("esp_rptr_radio_health_gate");

#if defined(ARCH_XTENSA)
    reset_ota_case();
    ble_connected = 1u;
    app_plat_ota_confirm(1u, 1u);
    assert(fwstate_confirm_calls == 0u && ota_confirm_calls == 0u);
    assert(app_plat_boot_outcome(1u) == (u32)FWP_BOOT_TRIAL);
    app_plat_ota_deferred_confirm(59999u, 1u);
    assert(ota_confirm_calls == 0u);
    app_plat_ota_deferred_confirm(60000u, 1u);
    assert(ota_confirm_calls == 0u);
    ble_connected = 0u;
    app_plat_ota_deferred_confirm(60000u, 1u);
    assert(ota_confirm_calls == 1u);
    assert(boot_outcome == (u32)FWP_BOOT_UPDATED && boot_has_rb == 1u);
    app_plat_ota_deferred_confirm(120000u, 1u);
    assert(ota_confirm_calls == 1u);
    t_pass("esp_rptr_s3_delay_and_health_confirm");
#else
    reset_ota_case();
    app_plat_ota_confirm(1u, 1u);
    assert(fwstate_confirm_calls == 1u && ota_confirm_calls == 1u);
    assert(app_plat_boot_outcome(1u) == (u32)FWP_BOOT_UPDATED);
    app_plat_ota_deferred_confirm(60000u, 1u);
    assert(ota_confirm_calls == 1u);
    t_pass("esp_rptr_c6_immediate_health_confirm");
#endif
    return 0;
}
