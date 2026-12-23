/* ============================================================================
 * ARM nRF52840 FlashOps error-propagation regression (QEMU, no hardware).
 *
 * Links the real ARM app_common.c FlashOps wrappers, real storage_fs.c
 * consumers, and the real arch/arm/hal/nvmc_rng.S HAL. Only the leaf
 * SoftDevice flash sync calls and external QSPI HAL calls are mocked.
 * Verifies the canonical HAL ABI (0=ok, non-zero=err) is preserved and
 * propagated through FlashOps and storage_fs on all three routes:
 *   - SoftDevice S140 (sd_flash_*_sync returns 1=ok / 0=err)
 *   - raw NVMC (in-range/out-of-range ABI)
 *   - external QSPI (addresses >= 0x01000000)
 * ============================================================================ */
#include "mc_board.h"
#include "mc_core.h"
#include "mc_hal.h"
#include "mc_ota.h"
#include "test_harness.h"

const McBoardDesc g_board_desc = { 0 };
NodeState g_node_state;

extern u32 g_nrf_sim_flash_ptr;
extern const FlashOps g_app_flash_ops;
extern void app_plat_ota_confirm(u32 trial_boot, u32 radio_ok);
extern u32  app_plat_boot_outcome(u32 trial_boot);

static u32 fwstate_confirmed;
void mc_fwstate_confirm(void *st) { (void)st; fwstate_confirmed++; }

static u32 sd_enabled;
static u32 sd_write_rc, sd_erase_rc, sd_erase_fail_at;
static u32 sd_write_calls, sd_erase_calls;
static u32 sd_last_addr, sd_last_words;
static const u8 *sd_last_src;

static u32 qspi_read_rc, qspi_write_rc, qspi_erase_rc;
static u32 qspi_read_calls, qspi_write_calls, qspi_erase_calls;
static u32 qspi_last_off;
#define QSPI_MEM_SIZE 0x4000u
static u8 qspi_mem[QSPI_MEM_SIZE];

/* ---- Mocked SoftDevice flash leaves (positive logic: 1=ok, 0=err) ---- */
u32 sd_is_enabled(void) { return sd_enabled; }

u32 sd_flash_write_sync(u32 addr, const u8 *src, u32 words) {
    sd_write_calls++;
    sd_last_addr = addr;
    sd_last_src = src;
    sd_last_words = words;
    return sd_write_rc;
}

u32 sd_flash_erase_sync(u32 addr) {
    sd_erase_calls++;
    sd_last_addr = addr;
    if (sd_erase_rc == 0u) return 0u;
    if (sd_erase_fail_at != 0u && sd_erase_calls == sd_erase_fail_at) return 0u;
    return 1u;
}

/* Remaining symbols referenced by the retained nvmc_rng.S .text section. */
u32 sd_rand_application_vector_get(u8 *buf, u32 len) {
    if (buf) memset(buf, 0x11, len);
    return 0u;
}
u32 sd_temp_get(i32 *out) {
    if (out) *out = 0;
    return 0u;
}
u32 hal_millis(void) { return 0u; }
void hal_delay_ms(u32 ms) { (void)ms; }
void hal_wdt_feed(void) {}
void hal_gpio_cfg_out(u32 pin, u32 initial_level) { (void)pin; (void)initial_level; }
void hal_gpio_write(u32 pin, u32 level) { (void)pin; (void)level; }

/* ---- Mocked external QSPI HAL leaves (canonical 0=ok, non-zero=err) ---- */
u32 hal_qspi_read(u32 off, u8 *dst, u32 len) {
    qspi_read_calls++;
    qspi_last_off = off;
    if (qspi_read_rc != 0u) return qspi_read_rc;
    if (off > QSPI_MEM_SIZE || len > QSPI_MEM_SIZE - off) return 1u;
    memcpy(dst, qspi_mem + off, len);
    return 0u;
}

u32 hal_qspi_write(u32 off, const u8 *src, u32 len) {
    qspi_write_calls++;
    qspi_last_off = off;
    if (qspi_write_rc != 0u) return qspi_write_rc;
    if (off > QSPI_MEM_SIZE || len > QSPI_MEM_SIZE - off) return 1u;
    for (u32 i = 0u; i < len; i++) qspi_mem[off + i] &= src[i];
    return 0u;
}

u32 hal_qspi_erase_sector(u32 off) {
    qspi_erase_calls++;
    off &= ~0x0FFFu;
    qspi_last_off = off;
    if (qspi_erase_rc != 0u) return qspi_erase_rc;
    if (off > QSPI_MEM_SIZE - 0x1000u) return 1u;
    memset(qspi_mem + off, 0xFF, 0x1000u);
    return 0u;
}

static void reset_state(void) {
    memset(qspi_mem, 0xFF, sizeof(qspi_mem));
    g_nrf_sim_flash_ptr = 0u;

    sd_enabled = 1u;
    sd_write_rc = 1u;
    sd_erase_rc = 1u;
    sd_erase_fail_at = 0u;
    sd_write_calls = 0u;
    sd_erase_calls = 0u;
    sd_last_addr = 0u;
    sd_last_words = 0u;
    sd_last_src = NULL;

    qspi_read_rc = 0u;
    qspi_write_rc = 0u;
    qspi_erase_rc = 0u;
    qspi_read_calls = 0u;
    qspi_write_calls = 0u;
    qspi_erase_calls = 0u;
    qspi_last_off = 0u;
}

extern u32 app_promicro_wipe_verified(const FlashOps *fl);
static u8 reset_pages[256];
static u32 reset_last, reset_fail;

static i32 reset_read(void *ctx, u32 addr, u8 *buf, u32 len) {
    (void)ctx;
    if (addr >= 0x100000u || !reset_pages[addr >> 12]) return MC_FL_ERR;
    memset(buf, 0xff, len);
    if (addr == reset_fail) buf[len - 1u] = 0u;
    return MC_FL_OK;
}

static i32 reset_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if (addr >= 0x100000u || len != 4096u || (addr & 4095u)) return MC_FL_ERR;
    reset_last = addr;
    ++reset_pages[addr >> 12];
    return MC_FL_OK;
}

static void test_promicro_reset(void) {
    const FlashOps fl = { reset_read, 0, reset_erase, 0 };
    reset_fail = 0xD9000u;
    CHECK(!app_promicro_wipe_verified(&fl) && !reset_pages[0x8F] && !reset_pages[0x90],
          "failed reset preserves native identity");
    memset(reset_pages, 0, sizeof(reset_pages));
    reset_fail = 0u;
    CHECK(app_promicro_wipe_verified(&fl), "verified Pro Micro reset");
    u32 correct = 1u;
    for (u32 i = 0; i < 256u; i++) {
        u32 wanted = (i >= 0x7B && i < 0x7D) || (i >= 0x8A && i < 0x8E) ||
                     (i >= 0x8F && i < 0xD6) || (i >= 0xD9 && i < 0xEA) ||
                     (i >= 0xED && i < 0xF4);
        if (reset_pages[i] != wanted) correct = 0u;
    }
    CHECK(correct && reset_last == 0x8F000u, "exact recovery ranges, no gap or double erase");
    t_pass("promicro_verified_reset_map");
}

extern u32 hal_flash_write(u32 addr, const u8 *src, u32 len);
extern u32 hal_flash_erase_sector(u32 addr);

static u32 map_at(u32 addr, u32 len) {
    register u32 r0 __asm__("r0") = addr;
    register u32 r1 __asm__("r1") = len;
    register u32 r2 __asm__("r2") = 3u;     /* PROT_READ | PROT_WRITE */
    register u32 r3 __asm__("r3") = 0x32u;  /* MAP_PRIVATE | MAP_FIXED | MAP_ANONYMOUS */
    register u32 r4 __asm__("r4") = 0xFFFFFFFFu;
    register u32 r5 __asm__("r5") = 0u;
    register u32 r7 __asm__("r7") = 192u;   /* __NR_mmap2 */
    __asm__ volatile("svc #0" : "+r"(r0) : "r"(r1), "r"(r2), "r"(r3), "r"(r4), "r"(r5), "r"(r7) : "memory");
    return r0;
}

/* The bare NVMC path on RAM mapped over the flash page and the NVMC registers */
static void test_nvmc_tail_and_range(void) {
    CHECK_EQ(map_at(0x000A0000u, 0x1000u), 0x000A0000u, "nvmc_map_flash");
    CHECK_EQ(map_at(0x4001E000u, 0x1000u), 0x4001E000u, "nvmc_map_regs");
    *(volatile u32 *)(uintptr_t)0x4001E400u = 1u;   /* READY */
    u32 was = sd_enabled;
    sd_enabled = 0u;
    u8 *flash = (u8 *)(uintptr_t)0x000A0000u;
    static const u8 src[8] __attribute__((aligned(4))) = { 1, 2, 3, 4, 5, 6, 7, 8 };
    for (u32 len = 0u; len <= 8u; len++) {
        memset(flash, 0xFF, 16);
        CHECK_EQ(hal_flash_write(0x000A0000u, src, len), 0u, "nvmc_tail_rc");
        for (u32 i = 0u; i < 16u; i++) CHECK_EQ(flash[i], i < len ? i + 1u : 0xFFu, "nvmc_tail_byte");
    }
    CHECK(hal_flash_write(0x00025FFCu, src, 4u) != 0u, "nvmc_softdevice_write_refused");
    CHECK(hal_flash_write(0x000F3FFCu, src, 8u) != 0u, "nvmc_bootloader_write_refused");
    CHECK(hal_flash_erase_sector(0x00025000u) != 0u, "nvmc_softdevice_erase_refused");
    CHECK(hal_flash_erase_sector(0x000F4000u) != 0u, "nvmc_bootloader_erase_refused");
    sd_enabled = was;
    t_pass("arm_nvmc_tail_and_protected_ranges");
}

void test_main(void) {
    test_promicro_reset();
    test_nvmc_tail_and_range();
    u8 data[32], out[32];
    for (u32 i = 0u; i < sizeof(data); i++) data[i] = (u8)(i * 3u + 1u);

    /* SoftDevice write path: SD returns 1=ok, HAL/FlashOps must return 0=ok. */
    reset_state();
    CHECK_EQ(hal_flash_write(0x00030000u, data, 12u), 0u, "sd_write_ok_hal");
    CHECK_EQ(sd_write_calls, 1u, "sd_write_called");
    CHECK_EQ(sd_last_addr, 0x00030000u, "sd_write_addr");
    CHECK_EQ(sd_last_words, 3u, "sd_write_word_count");
    CHECK(sd_last_src == data, "sd_write_src_ptr");
    CHECK_EQ(g_app_flash_ops.write(NULL, 0x00030000u, data, 12u), MC_FL_OK, "sd_write_ok_fops");

    /* SoftDevice write error: SD returns 0=err, must propagate as non-zero. */
    sd_write_rc = 0u;
    CHECK(hal_flash_write(0x00030000u, data, 12u) != 0u, "sd_write_err_hal");
    CHECK_EQ(g_app_flash_ops.write(NULL, 0x00030000u, data, 12u), MC_FL_ERR, "sd_write_err_fops");
    t_pass("softdevice_write_error_propagates");

    /* SoftDevice erase path: SD 1=ok -> HAL 0=ok, SD 0=err -> HAL/FlashOps err. */
    reset_state();
    CHECK_EQ(hal_flash_erase_sector(0x00031000u), 0u, "sd_erase_ok_hal");
    CHECK_EQ(g_app_flash_ops.erase(NULL, 0x00031000u, 0x1000u), MC_FL_OK, "sd_erase_ok_fops");
    sd_erase_rc = 0u;
    CHECK(hal_flash_erase_sector(0x00031000u) != 0u, "sd_erase_err_hal");
    CHECK_EQ(g_app_flash_ops.erase(NULL, 0x00031000u, 0x1000u), MC_FL_ERR, "sd_erase_err_fops");

    /* Multi-sector erase must stop and propagate the first failed sector. */
    reset_state();
    sd_erase_fail_at = 2u;
    CHECK_EQ(g_app_flash_ops.erase(NULL, 0x00031000u, 0x3000u), MC_FL_ERR, "sd_erase_partial_err");
    CHECK_EQ(sd_erase_calls, 2u, "sd_erase_stops_on_error");
    t_pass("softdevice_erase_error_propagates");

    /* Raw NVMC internal path: out-of-range access returns non-zero and propagates. */
    reset_state();
    sd_enabled = 0u;
    memset(out, 0u, sizeof(out));
    CHECK(hal_flash_read(0x00100000u, out, 4u) != 0u, "raw_read_oob_hal");
    CHECK_EQ(out[0], 0xFFu, "raw_read_oob_fills_ff");
    CHECK_EQ(g_app_flash_ops.read(NULL, 0x00100000u, out, 4u), MC_FL_ERR, "raw_read_oob_fops");
    CHECK(hal_flash_read(0x000FFFFEu, out, 4u) != 0u, "raw_read_cross_oob_hal");
    CHECK(hal_flash_write(0x00100000u, data, 4u) != 0u, "raw_write_oob_hal");
    CHECK_EQ(g_app_flash_ops.write(NULL, 0x00100000u, data, 4u), MC_FL_ERR, "raw_write_oob_fops");
    CHECK(hal_flash_erase_sector(0x00100000u) != 0u, "raw_erase_oob_hal");
    CHECK_EQ(g_app_flash_ops.erase(NULL, 0x00100000u, 0x1000u), MC_FL_ERR, "raw_erase_oob_fops");
    CHECK_EQ(hal_flash_read(0x00030000u, out, 0u), 0u, "raw_read_zero_len_ok");
    CHECK_EQ(hal_flash_write(0x00030000u, data, 0u), 0u, "raw_write_zero_len_ok");
    t_pass("raw_internal_hal_abi_and_propagation");

    /* External QSPI route: success round-trip and error propagation. */
    reset_state();
    CHECK_EQ(g_app_flash_ops.write(NULL, 0x01000000u, data, 8u), MC_FL_OK, "qspi_write_ok");
    CHECK_EQ(qspi_write_calls, 1u, "qspi_write_called");
    CHECK_EQ(qspi_last_off, 0u, "qspi_write_offset");
    CHECK_EQ(g_app_flash_ops.read(NULL, 0x01000000u, out, 8u), MC_FL_OK, "qspi_read_ok");
    CHECK_MEM(out, data, 8u, "qspi_readback");
    CHECK_EQ(g_app_flash_ops.erase(NULL, 0x01000000u, 0x2000u), MC_FL_OK, "qspi_erase_ok");
    CHECK_EQ(qspi_erase_calls, 2u, "qspi_erase_two_sectors");
    CHECK_EQ(g_app_flash_ops.read(NULL, 0x01000000u, out, 8u), MC_FL_OK, "qspi_erased_read_ok");
    for (u32 i = 0u; i < 8u; i++) CHECK_EQ(out[i], 0xFFu, "qspi_erased_ff");

    qspi_read_rc = 1u;
    CHECK(hal_flash_read(0x01000000u, out, 4u) != 0u, "qspi_read_err_hal");
    CHECK_EQ(g_app_flash_ops.read(NULL, 0x01000000u, out, 4u), MC_FL_ERR, "qspi_read_err_fops");
    qspi_write_rc = 1u;
    CHECK(hal_flash_write(0x01000000u, data, 4u) != 0u, "qspi_write_err_hal");
    CHECK_EQ(g_app_flash_ops.write(NULL, 0x01000000u, data, 4u), MC_FL_ERR, "qspi_write_err_fops");
    qspi_erase_rc = 1u;
    CHECK(hal_flash_erase_sector(0x01000000u) != 0u, "qspi_erase_err_hal");
    CHECK_EQ(g_app_flash_ops.erase(NULL, 0x01000000u, 0x1000u), MC_FL_ERR, "qspi_erase_err_fops");
    t_pass("qspi_route_hal_abi_and_propagation");

    /* Production storage_fs over production ARM FlashOps/mocked QSPI leaves. */
    reset_state();
    u8 payload[24];
    memset(payload, 0x5Au, sizeof(payload));
    CHECK_EQ(mc_storage_save_pair_safe(&g_app_flash_ops, 0x01000000u, 0x01001000u,
                                       payload, sizeof(payload)), 1u, "pair_save_ok");
    memset(out, 0u, sizeof(out));
    CHECK_EQ(mc_storage_load_pair_safe(&g_app_flash_ops, 0x01000000u, 0x01001000u,
                                       out, sizeof(out)), (u32)sizeof(payload), "pair_load_ok");
    CHECK_MEM(out, payload, sizeof(payload), "pair_payload");

    qspi_erase_rc = 1u;
    CHECK_EQ(mc_storage_save_pair_safe(&g_app_flash_ops, 0x01000000u, 0x01001000u,
                                       payload, sizeof(payload)), 0u, "pair_save_erase_err");
    reset_state();
    qspi_write_rc = 1u;
    CHECK_EQ(mc_storage_save_pair_safe(&g_app_flash_ops, 0x01000000u, 0x01001000u,
                                       payload, sizeof(payload)), 0u, "pair_save_write_err");
    reset_state();
    CHECK_EQ(mc_storage_load_pair_safe(&g_app_flash_ops, 0x01000000u, 0x01001000u,
                                       out, sizeof(out)), (u32)-1, "pair_load_empty_minus1");
    qspi_read_rc = 1u;
    CHECK_EQ(mc_storage_save_pair_safe(&g_app_flash_ops, 0x01000000u, 0x01001000u,
                                       payload, sizeof(payload)), 0u, "pair_save_read_err");
    CHECK_EQ(mc_storage_load_pair_safe(&g_app_flash_ops, 0x01000000u, 0x01001000u,
                                       out, sizeof(out)), (u32)-2, "pair_load_read_err_minus2");
    t_pass("storage_fs_propagates_arm_flashops_errors");

    /* A3: ARM OTA trial confirmation & boot outcome honesty matrix */
    static u8 sim_flash[0x100000u];
    memset(sim_flash, 0xFF, sizeof(sim_flash));
    reset_state();
    g_nrf_sim_flash_ptr = (u32)(uintptr_t)sim_flash;

    /* radio_ok=0 must NOT confirm trial or claim UPDATED */
    fwstate_confirmed = 0u;
    app_plat_ota_confirm(1u, 0u);
    CHECK_EQ(fwstate_confirmed, 0u, "a3_radio0_no_confirm");
    CHECK_EQ(app_plat_boot_outcome(1u), (u32)FWP_BOOT_TRIAL, "a3_radio0_stays_trial");

    /* trial_boot=2 on non-T-Echo board (no rollback performed) must NOT claim ROLLED_BACK */
    CHECK_EQ(app_plat_boot_outcome(2u), (u32)FWP_BOOT_ROLLBACK_PEND, "a3_no_rb_not_rolled_back");

    /* radio_ok=1 with flash write failure must NOT claim UPDATED (reports CONFIRM_ERR) */
    g_nrf_sim_flash_ptr = 0u;
    sd_enabled = 1u;
    sd_write_rc = 0u;
    sd_erase_rc = 0u;
    fwstate_confirmed = 0u;
    app_plat_ota_confirm(1u, 1u);
    CHECK_EQ(fwstate_confirmed, 0u, "a3_flash_err_no_confirm");
    CHECK_EQ(app_plat_boot_outcome(1u), (u32)FWP_BOOT_CONFIRM_ERR, "a3_flash_err_outcome");

    /* radio_ok=1 with working flash writes 0xFF, reads back, and reports UPDATED */
    g_nrf_sim_flash_ptr = (u32)(uintptr_t)sim_flash;
    fwstate_confirmed = 0u;
    app_plat_ota_confirm(1u, 1u);
    CHECK_EQ(fwstate_confirmed, 1u, "a3_ok_confirmed");
    CHECK_EQ(app_plat_boot_outcome(1u), (u32)FWP_BOOT_UPDATED, "a3_ok_updated");
    CHECK_EQ(app_plat_boot_outcome(0u), (u32)FWP_BOOT_NORMAL, "a3_normal_boot");
    t_pass("arm_ota_trial_confirm_and_boot_outcome_honesty");
    sys_exit(0);
}
