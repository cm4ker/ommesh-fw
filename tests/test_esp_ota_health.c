/* ESP32-C6 / ESP32-S3 repeater OTA health gating against the common runtime. */
#include "test_harness.h"
#define ROLE_REPEATER 1
#include "../src/app/app_common.c"

#define assert(cond) CHECK(cond, "esp_ota_health")

FwState g_fw_st;
static u32 ota_confirm_calls, fail_attempts;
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
u32 hal_esp_ota_confirm(void) { return ++ota_confirm_calls > fail_attempts; }
void mc_fwstate_confirm(void *st) { (void)st; fwstate_confirm_calls++; }
void mc_fwpull_set_boot_outcome(u8 outcome, u8 has_rollback) {
    boot_outcome = outcome;
    boot_has_rb = has_rollback;
}

static void reset_ota_case(void) {
    ota_confirm_calls = fail_attempts = 0u;
    fwstate_confirm_calls = 0u;
    boot_outcome = 0xFFu;
    boot_has_rb = 0xFFu;
    ble_connected = 0u;
}

#if defined(ARCH_XTENSA)
static void fake_md5(const u8 *p, u32 n, u8 *hash) {
    (void)p;
    memset(hash, n == 160u ? 0x42 : 0, 16u);
}

static void test_s3_layout(void) {
    static const u32 entries[][3] = {
        {0x0001u, 0xe000u, 0x2000u}, {0x1000u, 0x10000u, 0x3f0000u},
        {0x0601u, 0x400000u, 0x10000u}, {0x1100u, 0x410000u, 0x3f0000u},
        {0x0601u, 0x800000u, 0x100000u}
    };
    S3Layout l;
    u8 *p = g_nvm_stage;
    const u32 cap = 16u << 20;
    memset(p, 0xff, 4096u);
    memset(p, 0, 160u);
    for (u32 i = 0u; i < 5u; i++) {
        u8 *e = p + i * 32u;
        wr_le16(e, 0x50aau);
        wr_le16(e + 2, (u16)entries[i][0]);
        wr_le32(e + 4, entries[i][1]);
        wr_le32(e + 8, entries[i][2]);
    }
    memcpy(p + 76, "meshcore", 8u);
    memcpy(p + 140, "companion", 9u);
    wr_le16(p + 160, 0xebebu);
    memset(p + 176, 0x42, 16u);
    assert(s3_parse_table(p, cap, &l, fake_md5));
    assert(s3_mapped_slot(&l, 1u) == 1u && s3_mapped_slot(&l, 0x41u) == 2u);
    assert(!s3_mapped_slot(&l, 0x4001u) && !s3_mapped_slot(&l, 0x8001u));
    assert(!s3_mapped_slot(&l, 0x20u));
    p[176] ^= 1u;
    assert(!s3_parse_table(p, cap, &l, fake_md5));
    p[176] ^= 1u;
    assert(!s3_parse_table(p, cap >> 1, &l, fake_md5));
    wr_le32(p + 100, 0x400000u);
    assert(!s3_parse_table(p, cap, &l, fake_md5));
    wr_le32(p + 100, 0x411000u);
    assert(!s3_parse_table(p, cap, &l, fake_md5));
    wr_le32(p + 100, 0x410000u);
    p[99] = 0x10u;
    assert(!s3_parse_table(p, cap, &l, fake_md5));
    p[99] = 0x11u;
    wr_le32(p + 104, 0u);
    assert(!s3_parse_table(p, cap, &l, fake_md5));
    t_pass("esp_s3_partitions_md5_bounds_and_mmu");
}
#endif

int test_main(void) {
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
    test_s3_layout();
    for (u32 fail = 2u; fail <= 3u; fail++) {
        reset_ota_case();
        fail_attempts = fail;
        app_plat_ota_confirm(1u, 1u);
        app_plat_ota_deferred_confirm(60000u, 1u);
        app_plat_ota_deferred_confirm(120000u, 1u);
        assert(ota_confirm_calls == 3u);
        assert(fwstate_confirm_calls == (fail == 2u));
        assert(app_plat_boot_outcome(1u) == (fail == 2u ? FWP_BOOT_UPDATED : FWP_BOOT_TRIAL));
    }
    t_pass("esp_s3_confirmation_bounded_retry");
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
