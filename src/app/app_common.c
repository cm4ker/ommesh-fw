/* ============================================================================
 * MeshCore Freestanding C — Platform Seam & Shared App Runtime Support
 *
 * This is the ONLY file in src/app/ containing MCU/architecture/board #ifs.
 * All platform differences (nRF52840 / ESP32-C6 / ESP32-S3) are isolated
 * behind direct link-time app_plat_* helpers (zero dynamic vtables).
 * ============================================================================ */
#if defined(ROLE_COMPANION)
#include "mc_comp.h"
#endif
#include "app_runtime.h"
#if defined(MC_ALERT_FEATURE)
#include "mc_alerts.h"
#endif
#if defined(ARCH_XTENSA)
#include "mc_ble_recovery.h"
#endif
#if !defined(ARCH_ARM)
#include "mc_spooler.h"
#endif

extern u32 mc_lfs_read_upstream_key(const u8 *flash, u32 flash_len, u8 *out_pub32, u8 *out_prv64);

/* Canonical OTA & FwState globals (shared by all 3 ISAs) */
OtaSession g_ota_sess __attribute__((aligned(8)));
FwState    g_fw_st    __attribute__((aligned(4)));

#if defined(ARCH_ARM)
/* ============================================================================
 * ARM Cortex-M4 (nRF52840): NVMC FlashOps, OTA Staging + SRAM Self-Updater
 * ============================================================================ */
#define SD_APP_VECTORS          0x00026000u
#if defined(ROLE_COMPANION)
/* Companion flash map (promicro/t114/t096/mesh-pocket):
 *   0x26000..0x56FFF (196 KiB) running app
 *   0x57000..0x89FFF (204 KiB) OTA staging (below BLE_BONDS @ 0x8A000) */
#define OTA_NRF_STAGE_BASE      0x00057000u
#define OTA_NRF_STAGE_CAP_STD   0x00033000u
#define OTA_NRF_STAGE_CAP_T096  0x00033000u
#else
/* Repeater flash map (promicro/t114):
 *   0x26000..0x5FFFF (232 KiB) running app
 *   0x60000..0xD7FFF (480 KiB) OTA staging (below SAVED_FIRST @ 0xD8000 / flash_data @ 0xDA000) */
#define OTA_NRF_STAGE_BASE      0x00060000u
#define OTA_NRF_STAGE_CAP_STD   0x00078000u
#define OTA_NRF_STAGE_CAP_T096  0x00038000u
#endif
#define OTA_NRF_MAX_APP_LEN     (OTA_NRF_STAGE_BASE - SD_APP_VECTORS)
#define OTA_TECHO_STAGE_BASE    0x01110000u
#define OTA_TECHO_STAGE_CAP     0x000E0000u
#define OTA_TECHO_SAVED_FIRST   0x011FE000u
#define OTA_TECHO_RECORD        0x011FF000u
#define OTA_TECHO_INSTALLER     0x000ED000u
#define LFS_UPSTREAM_ADDR       0x000ED000u
#define LFS_UPSTREAM_SIZE       0x00007000u
#define BLE_BONDS_FLASH_A       0x0008A000u
#define BLE_BONDS_FLASH_B       0x0008B000u
#define UI_PREFS_FLASH_A        0x0008C000u
#define UI_PREFS_FLASH_B        0x0008D000u

extern void sd_disable_if_enabled(void);
extern void hal_sleep_wfe(void);
extern void hal_btn_wake_arm(u32 enable);
extern u32  g_fem_lna_en        __attribute__((weak));
extern u32  g_ui_ble_redraw     __attribute__((weak));
extern const u8 g_techo_inst_bin[] __attribute__((weak));
extern const u8 g_techo_inst_end[] __attribute__((weak));

u8  g_plan_buf[4160] __attribute__((aligned(8)));
u32 g_ota_apply_len;
u32 g_nrf_sim_flash_ptr;
u32 g_nrf_sim_rebooted;
static u8 g_techo_touch_st[4]; /* [0]=inited, [1]=idle_lvl */

static u32 nrf_sim_off(u32 addr) {
    if (addr >= 0x01000000u) return (addr - 0x01000000u) + 0x00100000u;
    return addr;
}

static u32 arm_trial_sector(u8 stage_kind) {
#if defined(TARGET_BOARD_T096) || defined(TARGET_BOARD_MESH_POCKET)
    (void)stage_kind; return 0x00090000u;
#elif defined(TARGET_BOARD_T_ECHO)
    (void)stage_kind; return 0x01008000u;
#elif defined(TARGET_BOARD_PROMICRO) || defined(TARGET_BOARD_T114)
    (void)stage_kind; return 0x000E2000u;
#else
    if (stage_kind == OTA_STAGE_NRF_T096 || stage_kind == OTA_STAGE_NRF_MESHPOCKET) return 0x00090000u;
    if (stage_kind == OTA_STAGE_NRF_TECHO_QSPI) return 0x01008000u;
    return 0x000E2000u;
#endif
}

static u32 arm_record_sector(u8 stage_kind) {
#if defined(TARGET_BOARD_T096) || defined(TARGET_BOARD_MESH_POCKET)
    (void)stage_kind; return 0x0008F000u;
#elif defined(TARGET_BOARD_T_ECHO)
    (void)stage_kind; return 0x011FF000u;
#elif defined(TARGET_BOARD_PROMICRO) || defined(TARGET_BOARD_T114)
    (void)stage_kind; return 0x000D9000u;
#else
    if (stage_kind == OTA_STAGE_NRF_T096 || stage_kind == OTA_STAGE_NRF_MESHPOCKET) return 0x0008F000u;
    if (stage_kind == OTA_STAGE_NRF_TECHO_QSPI) return 0x011FF000u;
    return 0x000D9000u;
#endif
}

i32 _app_fl_read(void *ctx, u32 addr, u8 *out, u32 len) {
    (void)ctx;
    if (addr == 0u) return MC_FL_ERR;
    if (g_nrf_sim_flash_ptr != 0u) {
        const u8 *src = (const u8 *)(uintptr_t)g_nrf_sim_flash_ptr + nrf_sim_off(addr);
        memcpy(out, src, len);
        return MC_FL_OK;
    }
    if (hal_flash_read(addr, out, len) != 0u) return MC_FL_ERR;
    return MC_FL_OK;
}

i32 _app_fl_write(void *ctx, u32 addr, const u8 *src, u32 len) {
    (void)ctx;
    if (addr == 0u) return MC_FL_ERR;
    if (g_nrf_sim_flash_ptr != 0u) {
        u8 *dst = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr + nrf_sim_off(addr);
        for (u32 i = 0; i < len; i++) dst[i] &= src[i];
        return MC_FL_OK;
    }
    if (hal_flash_write(addr, src, len) != 0u) return MC_FL_ERR;
    return MC_FL_OK;
}

i32 _app_fl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if (addr == 0u) return MC_FL_ERR;
    if (g_nrf_sim_flash_ptr != 0u) {
        u8 *dst = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr + nrf_sim_off(addr);
        memset(dst, 0xFF, len);
        return MC_FL_OK;
    }
    i32 rem = (i32)len;
    while (rem > 0) {
        hal_wdt_feed();
        if (hal_flash_erase_sector(addr) != 0u) return MC_FL_ERR;
        addr += OTA_SECTOR_SIZE;
        rem  -= (i32)OTA_SECTOR_SIZE;
    }
    return MC_FL_OK;
}

const FlashOps g_app_flash_ops = {
    _app_fl_read, _app_fl_write, _app_fl_erase, 0
};

#if defined(TARGET_BOARD_T_ECHO) || \
    (!defined(TARGET_BOARD_PROMICRO) && !defined(TARGET_BOARD_T114) && \
     !defined(TARGET_BOARD_T096) && !defined(TARGET_BOARD_MESH_POCKET))
#  define APP_HAS_TECHO_QSPI 1
#else
#  define APP_HAS_TECHO_QSPI 0
#endif

static void _app_ota_stage_geom(const void *ctx, u32 *out_base, u32 *out_cap) {
    const McBoardDesc *bd = ctx ? (const McBoardDesc *)ctx : &g_board_desc;
    u8 kind = bd->ota_stage_kind;
#if APP_HAS_TECHO_QSPI
    if (kind == OTA_STAGE_NRF_TECHO_QSPI) {
        *out_base = OTA_TECHO_STAGE_BASE;
        *out_cap  = OTA_TECHO_STAGE_CAP;
        return;
    }
#endif
    *out_base = OTA_NRF_STAGE_BASE;
    *out_cap  = (kind == OTA_STAGE_NRF_T096) ? OTA_NRF_STAGE_CAP_T096 : OTA_NRF_STAGE_CAP_STD;
}

#if APP_HAS_TECHO_QSPI
static u32 _app_find_running_len(u32 max_cap) {
    if (max_cap < 64u) return 0u;
    u32 limit = max_cap - 64u;
    for (u32 off = 0u; off <= limit; off += 4u) {
        u8 hdr[20];
        if (_app_fl_read(0, SD_APP_VECTORS + off, hdr, 20u) != MC_FL_OK) return 0u;
        if (mc_rd_le32(hdr + 0u) == 0x5352434Du &&  /* "MCRS" */
            mc_rd_le32(hdr + 4u) == 0x46524E2Du &&  /* "-NRF" */
            mc_rd_le32(hdr + 8u) == off &&
            mc_rd_le32(hdr + 12u) == SD_APP_VECTORS &&
            mc_rd_le32(hdr + 16u) == (u32)OTA_NRF_CHIP_NRF52840) {
            return off + 64u;
        }
    }
    return 0u;
}
#endif

static u32 _app_ota_addr(void *ctx, u32 off, u32 len) {
    u32 base, cap;
    _app_ota_stage_geom(ctx, &base, &cap);
    return (off + len > cap) ? 0u : (base + off);
}

u32 _app_ota_cap(void *ctx) {
    u32 base, cap;
    _app_ota_stage_geom(ctx, &base, &cap);
    return cap;
}

u32 _app_ota_erase(void *ctx, u32 off, u32 len) {
    u32 addr = _app_ota_addr(ctx, off, len);
    return (addr && _app_fl_erase(0, addr, len) == MC_FL_OK) ? 1u : 0u;
}

u32 _app_ota_write(void *ctx, u32 off, const u8 *src, u32 len) {
    u32 addr = _app_ota_addr(ctx, off, len);
    return (addr && _app_fl_write(0, addr, src, len) == MC_FL_OK) ? 1u : 0u;
}

u32 _app_ota_read(void *ctx, u32 off, u8 *dst, u32 len) {
    u32 addr = _app_ota_addr(ctx, off, len);
    return (addr && _app_fl_read(0, addr, dst, len) == MC_FL_OK) ? 1u : 0u;
}

u32 _app_ota_activate(void *ctx, u32 img_len, u32 allow_no_rollback) {
    (void)allow_no_rollback;
    const McBoardDesc *bd = ctx ? (const McBoardDesc *)ctx : &g_board_desc;
    u8 kind = bd->ota_stage_kind;

#if APP_HAS_TECHO_QSPI
    if (kind == OTA_STAGE_NRF_TECHO_QSPI) {
        u32 old_len = _app_find_running_len(0x000C7000u);
        if (old_len == 0u) old_len = 0x00020000u;

        _app_fl_read(0, SD_APP_VECTORS, g_plan_buf, OTA_SECTOR_SIZE);
        _app_fl_erase(0, OTA_TECHO_SAVED_FIRST, OTA_SECTOR_SIZE);
        _app_fl_write(0, OTA_TECHO_SAVED_FIRST, g_plan_buf, OTA_SECTOR_SIZE);

        _app_fl_erase(0, OTA_TECHO_RECORD, OTA_SECTOR_SIZE);
        u8 rec[24];
        mc_wr_le32(rec + 0u,  0x5352434Du); /* "MCRS" */
        mc_wr_le32(rec + 4u,  0x324E492Du); /* "-IN2" */
        mc_wr_le32(rec + 8u,  img_len);
        mc_wr_le32(rec + 12u, ~img_len);
        mc_wr_le32(rec + 16u, old_len);
        mc_wr_le32(rec + 20u, ~old_len);
        _app_fl_write(0, OTA_TECHO_RECORD, rec, 24u);
    } else
#endif
    {
        if (img_len > OTA_NRF_MAX_APP_LEN) return OTA_ERR_TOO_LARGE;
    }

    u32 trial_sec = arm_trial_sector(kind);
    u8 trial_blob[4] = { 0u, 0u, 0u, 0u };
    mc_storage_save_pair_safe(&g_app_flash_ops, trial_sec, trial_sec + 0x1000u, trial_blob, 3u);

    g_ota_apply_len = img_len;
    mc_fwstate_start_trial(&g_fw_st, 0u, 0u);
    mc_fwstate_boot_trial(&g_fw_st);
    return OTA_ERR_OK;
}

u32 _app_ota_run_cap(void *ctx) {
#if defined(TARGET_BOARD_T096)
    (void)ctx; return 0x0005E000u;
#elif defined(TARGET_BOARD_MESH_POCKET)
    (void)ctx; return 0x00066000u;
#elif defined(TARGET_BOARD_T_ECHO)
    (void)ctx; return 0x000C7000u;
#elif defined(TARGET_BOARD_PROMICRO) || defined(TARGET_BOARD_T114)
    (void)ctx; return 0x00069000u;
#else
    const McBoardDesc *bd = ctx ? (const McBoardDesc *)ctx : &g_board_desc;
    switch (bd->ota_stage_kind) {
        case OTA_STAGE_NRF_T096:       return 0x0005E000u;
        case OTA_STAGE_NRF_MESHPOCKET: return 0x00066000u;
        case OTA_STAGE_NRF_TECHO_QSPI: return 0x000C7000u;
        default:                       return 0x00069000u;
    }
#endif
}

u32 _app_ota_run_read(void *ctx, u32 off, u8 *dst, u32 len) {
    (void)ctx;
    return (_app_fl_read(0, SD_APP_VECTORS + off, dst, len) == MC_FL_OK) ? 1u : 0u;
}

const OtaTargetVtable g_app_ota_vt = {
    _app_ota_cap,
    _app_ota_erase,
    _app_ota_write,
    _app_ota_read,
    _app_ota_activate,
    _app_ota_run_cap,
    _app_ota_run_read,
    1u,
    OTA_NRF_CHIP_NRF52840,
    SD_APP_VECTORS,
    NULL,
};

extern void _sram_switch_to_installer(u32 app_start, u32 inst_sp, u32 inst_reset);
extern void _sram_nvmc_apply_app(u32 len_aligned, u32 stage_base);

void _app_apply_ota_if_ready(void) {
    if (mc_ota_get_state(&g_ota_sess) != 2u) return;
    u32 len = g_ota_apply_len;
    if (len == 0u) return;
    g_ota_apply_len = 0u;

    if (g_nrf_sim_flash_ptr != 0u) {
        u32 n = (len + 4095u) & ~4095u;
        u8 *base = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr;
#if APP_HAS_TECHO_QSPI
        if (g_board_desc.ota_stage_kind == OTA_STAGE_NRF_TECHO_QSPI) {
            u32 *a = (u32 *)(base + SD_APP_VECTORS);
            u32 *b = (u32 *)(base + 0x00210000u); /* QSPI + 0x110000 */
            for (u32 i = 0u; i < n / 4u; i++) {
                u32 tmp = a[i];
                a[i] = b[i];
                b[i] = tmp;
            }
        } else
#endif
        {
            memcpy(base + SD_APP_VECTORS, base + OTA_NRF_STAGE_BASE, n);
        }
        g_nrf_sim_rebooted = 1u;
        return;
    }

    hal_serial_poll();
    hal_delay_ms(120u);
    hal_serial_poll();
#ifdef ROLE_COMPANION
    hal_ble_stop();
#else
    sd_disable_if_enabled();
#endif

#if APP_HAS_TECHO_QSPI
    if (g_board_desc.ota_stage_kind == OTA_STAGE_NRF_TECHO_QSPI) {
        const u8 *b = (const u8 *)mc_weak_ptr((void *)g_techo_inst_bin);
        const u8 *e = (const u8 *)mc_weak_ptr((void *)g_techo_inst_end);
        if (b && e && e > b) {
            u32 ilen = (u32)(e - b);
            u32 aligned = (ilen + 4095u) & ~4095u;
            _app_fl_erase(0, OTA_TECHO_INSTALLER, aligned);
            _app_fl_write(0, OTA_TECHO_INSTALLER, b, (ilen + 3u) & ~3u);
        }
        const volatile u32 *inst = (const volatile u32 *)(uintptr_t)OTA_TECHO_INSTALLER;
        u32 sp_v = inst[0];
        u32 rs_v = inst[1];
        if ((sp_v & 0xFFF00000u) == 0x20000000u) {
            _sram_switch_to_installer(SD_APP_VECTORS, sp_v, rs_v);
        }
        return;
    }
#endif

    if (len > OTA_NRF_MAX_APP_LEN) return;
    _sram_nvmc_apply_app((len + 3u) & ~3u, OTA_NRF_STAGE_BASE);
}

u32 app_techo_rollback(void) {
#if !APP_HAS_TECHO_QSPI
    return 0u;
#else
    u8 hdr[20];
    if (_app_fl_read(0, OTA_TECHO_STAGE_BASE, hdr, 20u) != MC_FL_OK) return 0u;
    u32 sp0 = mc_rd_le32(hdr + 0u);
    if ((sp0 & 0xFFF00000u) != 0x20000000u) return 0u;

    u32 old_len = 0x00040000u;
    for (u32 off = 0u; off <= 0x000C7000u - 64u; off += 4u) {
        if (_app_fl_read(0, OTA_TECHO_STAGE_BASE + off, hdr, 20u) != MC_FL_OK) break;
        if (mc_rd_le32(hdr + 0u) == 0x5352434Du &&
            mc_rd_le32(hdr + 4u) == 0x46524E2Du &&
            mc_rd_le32(hdr + 8u) == off &&
            mc_rd_le32(hdr + 12u) == SD_APP_VECTORS &&
            mc_rd_le32(hdr + 16u) == (u32)OTA_NRF_CHIP_NRF52840) {
            old_len = off + 64u;
            break;
        }
    }

    u32 cur_len = _app_find_running_len(0x000C7000u);
    if (cur_len == 0u) cur_len = 0x00020000u;

    u8 rec[24];
    mc_wr_le32(rec + 0u,  0x5352434Du);
    mc_wr_le32(rec + 4u,  0x324E492Du);
    mc_wr_le32(rec + 8u,  old_len);
    mc_wr_le32(rec + 12u, ~old_len);
    mc_wr_le32(rec + 16u, cur_len);
    mc_wr_le32(rec + 20u, ~cur_len);

    _app_fl_read(0, SD_APP_VECTORS, g_plan_buf, OTA_SECTOR_SIZE);
    _app_fl_erase(0, OTA_TECHO_SAVED_FIRST, OTA_SECTOR_SIZE);
    _app_fl_write(0, OTA_TECHO_SAVED_FIRST, g_plan_buf, OTA_SECTOR_SIZE);
    _app_fl_erase(0, OTA_TECHO_RECORD, OTA_SECTOR_SIZE);
    _app_fl_write(0, OTA_TECHO_RECORD, rec, 24u);

    /* Mark Blob::OtaTrial = 0xFE (FAILED) so next boot knows rollback happened */
    u8 tblob[4] = { 0xFEu, 0u, 0u, 0u };
    mc_storage_save_pair_safe(&g_app_flash_ops, 0x01008000u, 0x01009000u, tblob, 3u);

    if (g_nrf_sim_flash_ptr != 0u) {
        u32 n = (old_len + 4095u) & ~4095u;
        u8 *base = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr;
        u32 *a = (u32 *)(base + SD_APP_VECTORS);
        u32 *b = (u32 *)(base + 0x00210000u);
        for (u32 i = 0u; i < n / 4u; i++) {
            u32 tmp = a[i];
            a[i] = b[i];
            b[i] = tmp;
        }
        g_nrf_sim_rebooted = 1u;
        return 1u;
    }

    const volatile u32 *inst = (const volatile u32 *)(uintptr_t)OTA_TECHO_INSTALLER;
    u32 sp_v = inst[0];
    u32 rs_v = inst[1];
    if ((sp_v & 0xFFF00000u) == 0x20000000u) {
        _sram_switch_to_installer(SD_APP_VECTORS, sp_v, rs_v);
    }
    return 0u;
#endif
}

/* Preserve the Pro Micro recovery map, including the legacy stores.
 * The active native identity pair is erased last. No OTA gaps are filled. */
u32 app_promicro_wipe_verified(const FlashOps *fl) {
    static const struct { u32 base, size; } ranges[] = {
        { 0x0007B000u, 0x00002000u }, /* r90 identity */
        { 0x0008A000u, 0x00004000u }, /* BLE bonds + UI */
        { 0x000D1000u, 0x00005000u }, /* MCRS-LNT */
        { 0x000D9000u, 0x00011000u }, /* record + shared log */
        { LFS_UPSTREAM_ADDR, LFS_UPSTREAM_SIZE },
        { 0x0008F000u, 0x00042000u }, /* native MCRS/MCLG */
    };
    for (u32 i = 0u; i < sizeof(ranges) / sizeof(ranges[0]); ++i) {
        for (u32 left = ranges[i].size; left; left -= OTA_SECTOR_SIZE) {
            if (!mc_storage_erase_verified(fl, ranges[i].base + left - OTA_SECTOR_SIZE)) return 0u;
        }
    }
    return 1u;
}

#if defined(TARGET_BOARD_PROMICRO) && defined(ROLE_COMPANION)
#include "promicro_recovery_usb.h"

static void _arm_promicro_recovery_reset(void) {
    if (!app_promicro_wipe_verified(&g_app_flash_ops)) return;
    for (u32 i = 0u; i < 20u; i++) {
        hal_wdt_feed();
        hal_serial_poll();
        hal_delay_ms(10u);
    }
    hal_reboot();
}

static __attribute__((noreturn)) void _arm_promicro_identity_recovery(void) {
    PromicroRecoveryUsb st = { { 0u }, 0u, 0u };
    for (;;) {
        hal_wdt_feed();
        if (promicro_recovery_usb_poll_ex(&st, hal_serial_poll, hal_serial_read_byte,
                                          hal_serial_write, _arm_promicro_recovery_reset) < 0)
            hal_sleep_wfe();
    }
}
#endif

/* --- ARM AppPlatEnv & app_plat_* implementations --- */
const AppPlatEnv g_app_plat = {
    .flash_ops            = &g_app_flash_ops,
    .ota_vt               = &g_app_ota_vt,
    .ota_ctx              = (void *)&g_board_desc,
    .scratch_4k           = g_plan_buf,
    .sim_ptr              = &g_nrf_sim_flash_ptr,
    .ota_pend_ptr         = &g_ota_apply_len,
    .ble_redraw_ptr       = &g_ui_ble_redraw,
    .comp_base_ptr        = NULL,
    .comp_size_ptr        = NULL,
    .ui_prefs_a           = UI_PREFS_FLASH_A,
    .ui_prefs_b           = UI_PREFS_FLASH_B,
    .ble_bonds_a          = BLE_BONDS_FLASH_A,
    .ble_bonds_b          = BLE_BONDS_FLASH_B,
    .ble_blocks_flash     = 0u,
    .ble_poll_before_wifi = 0u,
    .comp_1hz_ui_poll     = 0u,
    .gps_direct_nmea_rtc  = 0u,
    .radio_init_tries     = 1u,
    .comp_ui_adv_flood    = 0u,
};

u32 app_plat_rptr_store_base(void) {
#if APP_HAS_TECHO_QSPI
    if (g_board_desc.ota_stage_kind == OTA_STAGE_NRF_TECHO_QSPI) return 0x01000000u;
#endif
    return 0x000DA000u;
}

static u8 g_arm_trial_confirmed;
static u8 g_arm_trial_confirm_failed;
static u8 g_arm_rollback_verified;

u32 app_plat_trial_boot(u8 *log_buf, u32 log_cap) {
    g_arm_trial_confirmed      = 0u;
    g_arm_trial_confirm_failed = 0u;
    g_arm_rollback_verified    = 0u;
    u8 kind = g_board_desc.ota_stage_kind;
    u32 rec_addr = arm_record_sector(kind);
    if (rec_addr != 0u) {
        u8 tmp4[4];
        if (_app_fl_read(NULL, rec_addr, tmp4, 4u) == MC_FL_OK &&
            mc_rd_le32(tmp4) != 0xFFFFFFFFu) {
            _app_fl_erase(NULL, rec_addr, OTA_SECTOR_SIZE);
        }
    }

    mc_fwstate_init(&g_fw_st);
    u32 trial_sec = arm_trial_sector(kind);
    u32 rb_hit = 0u;
    u32 trial = 0u;
    i32 tlen = mc_storage_load_pair_safe(&g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, 256u);
    if (tlen >= 1 && g_plan_buf[0] < 0xFEu) {
        if (g_plan_buf[0] >= 3u) {
            trial = 2u;
            rb_hit = 1u;
        } else {
            g_plan_buf[0]++;
            u32 wlen = (tlen < 3) ? 3u : (u32)tlen;
            mc_storage_save_pair_safe(&g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, wlen);
            mc_fwstate_start_trial(&g_fw_st, 0u, 0u);
        }
    }
    if (!rb_hit) trial = mc_fwstate_boot_trial(&g_fw_st);
    if (trial == 2u) {
        mc_crash_record(NULL, CRASH_OTA_ROLLBACK, (u32)(uintptr_t)&app_plat_trial_boot, 0u, 0u, 0u, 0u);
#if APP_HAS_TECHO_QSPI
        if (kind == OTA_STAGE_NRF_TECHO_QSPI) {
            if (app_techo_rollback() != 0u) g_arm_rollback_verified = 1u;
        }
#endif
    }
    u32 clen = mc_crash_format(NULL, log_buf, log_cap < 128u ? log_cap : 128u);
    if (clen > 0u) hal_serial_write(log_buf, clen);
    mc_fault_marker_report();
    return trial;
}

void app_plat_ota_confirm(u32 trial_boot, u32 radio_ok) {
    g_arm_trial_confirmed      = 0u;
    g_arm_trial_confirm_failed = 0u;
    if (!radio_ok || trial_boot != 1u) return;
    u32 trial_sec = arm_trial_sector(g_board_desc.ota_stage_kind);
    i32 tl = mc_storage_load_pair_safe(&g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, 256u);
    if (tl < 3) {
        g_plan_buf[1] = 0u;
        g_plan_buf[2] = 0u;
        tl = 3;
    }
    g_plan_buf[0] = 0xFFu;
    if (!mc_storage_save_pair_safe(&g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, (u32)tl)) {
        g_arm_trial_confirm_failed = 1u;
        return;
    }
    u8 rb[16];
    i32 rl = mc_storage_load_pair_safe(&g_app_flash_ops, trial_sec, trial_sec + 0x1000u, rb, sizeof(rb));
    if (rl < 3 || rb[0] != 0xFFu) {
        g_arm_trial_confirm_failed = 1u;
        return;
    }
    mc_fwstate_confirm(&g_fw_st);
    g_arm_trial_confirmed = 1u;
}

u32 app_plat_ota_apply_now(void) {
    if (g_ota_apply_len == 0u) return 0u;
    _app_apply_ota_if_ready();
    return 1u;
}
void app_plat_ota_request_ready_reboot(void) { _app_apply_ota_if_ready(); }

u32 app_plat_migrate_upstream_key(u8 *pub32, u8 *prv64) {
    return mc_lfs_read_upstream_key((const u8 *)(uintptr_t)LFS_UPSTREAM_ADDR,
                                    LFS_UPSTREAM_SIZE, pub32, prv64);
}

u32 app_plat_promicro_guarded_boot(NodeState *node, u32 *out_loaded) {
#if defined(TARGET_BOARD_PROMICRO) && defined(ROLE_COMPANION)
    if (g_board_desc.board_id == BOARD_PROMICRO && g_nrf_sim_flash_ptr == 0u) {
        u32 *fem = (u32 *)mc_weak_ptr((void *)&g_fem_lna_en);
        u32 loaded = mc_promicro_companion_identity_boot(node, &g_app_flash_ops,
                      g_plan_buf, fem, (const u8 *)(uintptr_t)LFS_UPSTREAM_ADDR,
                      LFS_UPSTREAM_SIZE, hal_rng_fill);
        if (loaded != MC_ID_OK) _arm_promicro_identity_recovery();
        *out_loaded = loaded;
        return 1u;
    }
#else
    (void)node; (void)out_loaded;
#endif
    return 0u;
}

void app_plat_erase_legacy_rptr(u32 mcrs_base) {
    u32 flash_base = g_board_desc.flash_data_addr;
    if (flash_base != 0u && flash_base != mcrs_base) {
        _app_fl_erase(NULL, flash_base, 16384u);
    }
}

u32 app_plat_comp_load_mcrs(NodeState *node) {
#if defined(ROLE_COMPANION)
    u32 *fem = (u32 *)mc_weak_ptr((void *)&g_fem_lna_en);
    return mc_companion_load_mcrs_flash(node, &g_app_flash_ops, g_plan_buf, fem);
#else
    (void)node;
    return 0u;
#endif
}

void app_plat_comp_lnt_take_back(NodeState *node) {
#if defined(ROLE_COMPANION)
    if (g_comp_mcrs_lent != 0u) {
        mc_companion_lnt_take_back(node, &g_app_flash_ops, g_plan_buf);
    }
#else
    (void)node;
#endif
}

u32 app_plat_comp_init_native_id_addr(u32 *out_base, u32 *out_size) {
    if (g_nrf_sim_flash_ptr != 0u) return 0u;
#if defined(ROLE_COMPANION)
    if (g_comp_mcrs_lent != 0u || g_comp_mcrs_io_err != 0u) return 0u;
#endif
    u32 cb = g_board_desc.comp_store_base;
    u32 cs = g_board_desc.comp_store_size;
    u32 probe = 0u;
    if (cb == 0u || cs < 0x14000u ||
        _app_fl_read(NULL, cb, (u8 *)&probe, 4u) != MC_FL_OK ||
        _app_fl_read(NULL, cb + 0x1000u, (u8 *)&probe, 4u) != MC_FL_OK) {
        return 0u;
    }
    *out_base = cb;
    *out_size = cs;
    return 1u;
}

u32 app_plat_comp_default_store_geom(u32 *out_base, u32 *out_size) {
    if (g_nrf_sim_flash_ptr != 0u) return 0u;
    u32 cb = g_board_desc.comp_store_base;
    u32 cs = g_board_desc.comp_store_size;
    if (cb == 0u || cs < 0x2000u) return 0u;
    if (out_base) *out_base = cb;
    if (out_size) *out_size = cs;
    return 1u;
}

u32 app_plat_comp_factory_wipe_extra(const FlashOps *fl) {
    if (!fl || !fl->erase || !fl->read) return 0u;
    u8 bid = g_board_desc.board_id;
    u32 fb = g_board_desc.flash_data_addr;
    /* Erase MCRS-LNT aside0 if present for this board */
    u32 lnt_base = 0u, lnt_size = 0u;
    if (bid == BOARD_T096 || bid == BOARD_MESHPOCKET) {
        lnt_base = 0x00092000u; lnt_size = 0x0000A000u;
    } else if (bid != BOARD_TECHO) {
        lnt_base = 0x000D1000u; lnt_size = 0x00005000u;
    }
    for (u32 off = lnt_size; off; off -= OTA_SECTOR_SIZE) {
        if (!mc_storage_erase_verified(fl, lnt_base + off - OTA_SECTOR_SIZE)) return 0u;
    }
    /* T-Echo legacy internal fallback identity pair (0x9C000/0x9D000) */
    if (bid == BOARD_TECHO) {
        if (!mc_storage_erase_verified(fl, 0x0009D000u) ||
            !mc_storage_erase_verified(fl, 0x0009C000u)) return 0u;
    }
    /* Legacy Companion MCLG log at flash_data_addr..+16K so stale keys cannot resurrect */
    if (fb != 0u) {
        for (u32 off = 16384u; off; off -= OTA_SECTOR_SIZE) {
            if (!mc_storage_erase_verified(fl, fb + off - OTA_SECTOR_SIZE)) return 0u;
        }
    }
    /* Upstream LittleFS _main.id (NEVER erase on T-Echo: 0xED000 holds OTA_TECHO_INSTALLER!) */
    if (bid != BOARD_TECHO) {
        for (u32 off = LFS_UPSTREAM_SIZE; off; off -= OTA_SECTOR_SIZE) {
            if (!mc_storage_erase_verified(fl, LFS_UPSTREAM_ADDR + off - OTA_SECTOR_SIZE)) return 0u;
        }
    }
    return 1u;
}

void app_plat_comp_legacy_id_fallback(NodeState *node) {
    static McLogState s_log_st;
    u8 id_buf[96];
    u32 flash_base = g_board_desc.flash_data_addr;
    if (flash_base != 0u &&
        mc_log_read_latest(&g_app_flash_ops, flash_base, flash_base + 16384u, id_buf, 96u) == 96) {
        memcpy(node->pub_key, id_buf, 32u);
        memcpy(node->prv_key, id_buf + 32u, 64u);
        return;
    }
    if (app_plat_migrate_upstream_key(node->pub_key, node->prv_key) != 1u) {
        u8 seed[MC_SEED_SIZE];
        app_rt_identity_seed(seed);
        mc_ed25519_from_seed(seed, node->prv_key, node->pub_key);
    }
    /* Only fall back to legacy flash_data_addr storage if the board has no native
     * comp_store_base; otherwise role_load_storage() persists cleanly to comp_store_base
     * without colliding with Repeater's flash_data_addr region. */
    if (g_board_desc.comp_store_base == 0u &&
        flash_base != 0u && *(const volatile u32 *)(uintptr_t)flash_base == 0xFFFFFFFFu) {
        memcpy(id_buf, node->pub_key, 32u);
        memcpy(id_buf + 32u, node->prv_key, 64u);
        s_log_st.start_addr = flash_base;
        s_log_st.end_addr   = flash_base + 16384u;
        mc_log_append_safe(&g_app_flash_ops, &s_log_st, id_buf, 96u);
    }
}

u32 app_plat_rptr_legacy_id_read(NodeState *node) {
    u8 id_buf[96];
    u32 flash_base = g_board_desc.flash_data_addr;
    if (flash_base != 0u &&
        mc_log_read_latest(&g_app_flash_ops, flash_base, flash_base + 16384u, id_buf, 96u) == 96) {
        memcpy(node->pub_key, id_buf, 32u);
        memcpy(node->prv_key, id_buf + 32u, 64u);
        return 1u;
    }
    return 0u;
}

#if MC_HAS_SW_BLE
void app_plat_sw_ble_init(const NodeState *node) {
    u8 rnd[8];
    hal_rng_fill(rnd, 8u);
    mc_ble_init(&g_ble_host, node->pub_key, mc_umod32(mc_rd_le32(rnd), 1000000u));
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 4u);
    if (g_ble_host.prng_state == 0u) g_ble_host.prng_state = 1u;
    mc_ble_find_bond(&g_ble_host, 1u, node->pub_key);
}

u32 app_plat_ble_tunnel_dispatch(u8 op, const u8 *body, u32 plen, u32 now_ms,
                                 u8 *out, u32 *out_len, u32 ble_allowed) {
    (void)now_ms;
    if (!ble_allowed) return 0u;
    if (op == 0xB0u) {
        *out_len = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, out, 251u);
        return 1u;
    }
    if (op == 0xB1u) {
        *out_len = mc_ble_handle_smp_no_ll(&g_ble_host, hal_millis(), body + 1, plen - 1u, out, 128u);
        return 1u;
    }
    return 0u;
}
#endif

void app_plat_rptr_device_info(u8 *dst82) {
    dst82[2] = 8u;
    app_rt_strlcpy(dst82 + 20, OMMESH_FW_VER " Repeater", 40u);
    app_rt_strlcpy(dst82 + 60, OMMESH_FW_VER_RS, 20u);
    dst82[80] = 1u;
}

u32 app_plat_boot_outcome(u32 trial_boot) {
    if (trial_boot == 2u) {
        return g_arm_rollback_verified ? (u32)FWP_BOOT_ROLLED_BACK
                                       : (u32)FWP_BOOT_ROLLBACK_PEND;
    }
    if (trial_boot == 1u) {
        if (g_arm_trial_confirmed)      return (u32)FWP_BOOT_UPDATED;
        if (g_arm_trial_confirm_failed) return (u32)FWP_BOOT_CONFIRM_ERR;
        return (u32)FWP_BOOT_TRIAL;
    }
    return (u32)FWP_BOOT_NORMAL;
}

void app_plat_idle_sleep(u32 now_ms, u32 ps_on, u32 busy, u32 active_net,
                         u32 ble_active, u32 arm_ms, u32 arm_alert_hold) {
    (void)now_ms; (void)active_net; (void)ble_active;
    if (arm_alert_hold) {
        (void)hal_idle_sleep_ms(20u);
        return;
    }
#if MC_HAS_DISPLAY
    if (!busy && mc_ui_btn_busy(&g_ui_st) != 0u) busy = 1u;
#endif
    if (!busy) {
        u32 wait_ms = role_limit_idle_ms(arm_ms);
        /* T-Echo capacitive touch pad is polled (no GPIOTE SENSE): keep responsive 100 ms
         * cadence while powersaving is off; all other nRF52840 wake sources are IRQ-driven. */
        if (!ps_on && (g_board_desc.hw_caps & HW_CAP_TOUCH) && wait_ms > 100u) {
            wait_ms = 100u;
        }
        hal_btn_wake_arm(1u);
        u32 slept = hal_idle_sleep_ms(wait_ms);
        hal_btn_wake_arm(0u);
        if (slept > 0u) {
            mc_powersave_record(slept, hal_millis());
        }
    } else {
        hal_sleep_wfe();
    }
}

static void _arm_shutdown_hw(void) {
    for (u32 i = 0u; i < 50u; i++) {
        hal_wdt_feed();
        hal_serial_poll();
        hal_delay_ms(10u);
    }
    role_on_before_poweroff(0u);
    (void)mc_radio_sleep();
    if (APP_IS_REPEATER || g_app_ble_active != 0u) {
        hal_ble_stop();
        g_app_ble_active = 0u;
    }
    {
        void (*gpwr)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_gps_set_power);
        if (gpwr) gpwr(0u);
    }
    hal_display_off();
    hal_delay_ms(10u);
}

void app_plat_low_batt_sleep(u32 sleep_s) {
    if (g_nrf_sim_flash_ptr != 0u) return;
    _arm_shutdown_hw();
    for (;;) {
        u32 wake = hal_deep_sleep_sec(sleep_s);
        if (wake != 0u) break;
        u32 mv = hal_read_batt_mv();
        if (!mc_batt_resume_should_sleep(mv, hal_is_ext_powered())) break;
    }
    hal_reboot();
}

void app_plat_poweroff_hw(void) {
    if (g_nrf_sim_flash_ptr != 0u) return;
    _arm_shutdown_hw();
    hal_power_off();
}

void app_plat_reboot_hw(void) {
    if (g_nrf_sim_flash_ptr == 0u) {
        hal_wdt_feed();
        if (APP_IS_REPEATER) role_on_before_reboot();
        hal_delay_ms(400u);
    }
    if (!APP_IS_REPEATER && g_app_ble_active != 0u) {
        hal_ble_stop();
        g_app_ble_active = 0u;
    }
    hal_reboot();
}

#else /* ARCH_RV32 (ESP32-C6) or ARCH_XTENSA (ESP32-S3) */
/* ============================================================================
 * ESP32-C6 (RV32IMAC) & ESP32-S3 (Xtensa LX7) Platform Seam
 * ============================================================================ */
#define ESP_SCRATCH_SIZE        4096u

extern u32  g_esp_sim_flash_ptr;
extern u32  g_esp_run_base;
extern u32  g_esp_run_size;
extern u32  g_esp_tgt_base  __attribute__((weak));
extern u32  g_esp_tgt_size  __attribute__((weak));
extern u32  g_esp_comp_base;
extern u32  g_esp_comp_size;
extern u32  g_esp_mc_base   __attribute__((weak));
extern u32                   g_esp_ota_reboot_req __attribute__((weak));
extern const FlashOps        g_esp_flash_ops      __attribute__((weak));
extern const OtaTargetVtable g_esp_ota_vt         __attribute__((weak));

extern void hal_esp_ota_init(void);
extern u32  hal_esp_ota_boot_trial(void);
extern u32  hal_esp_ota_confirm(void);
extern u32  hal_radio_irq(void) __attribute__((weak));

#if defined(ARCH_RV32)
u8 g_app_ota_slot[ESP_SCRATCH_SIZE] __attribute__((aligned(16)));
extern u32  g_c6_ble_up  __attribute__((weak));
extern u32  g_c6_wifi_up __attribute__((weak));
extern void hal_cpu_set_xtal20(void);
extern void hal_cpu_set_pll160(void);
static u8   g_ble_ntf[260] __attribute__((aligned(4)));
#else /* ARCH_XTENSA */
u8 g_nvm_stage[ESP_SCRATCH_SIZE] __attribute__((aligned(4)));

#if !defined(TARGET_BOARD_M5STACK_E22)
/* ESP32-S3: the bootloader maps the first image page at DROM 0x3c000000.
 * The ROM digest covers every 32-byte partition entry before the MD5 marker. */
typedef struct {
    u32 base[2], size[2], otadata, meshcore, companion, comp_size;
} S3Layout;
_Static_assert(sizeof(S3Layout) == 32u, "hal_esp_ota_init layout");

extern void hal_s3_table_md5(const u8 *p, u32 len, u8 *out);

static u32 s3_parse_table(const u8 *p, u32 cap, S3Layout *l,
                          void (*md5)(const u8 *, u32, u8 *)) {
    memset(l, 0, sizeof(*l));
    for (u32 off = 0; off < 0xc00u; off += 32u) {
        const u8 *e = p + off;
        if (mc_rd_le16(e) == 0xebebu) {
            u32 digest[4];
            for (u32 i = 2; i < 16u; i++) if (e[i] != 0xffu) return 0u;
            for (u32 i = off + 32u; i < 0x1000u; i++) if (p[i] != 0xffu) return 0u;
            md5(p, off, (u8 *)digest);
            return memcmp(e + 16, digest, 16u) == 0 && l->base[0] && l->base[1] &&
                   l->otadata && l->meshcore && l->companion;
        }
        u32 base = mc_rd_le32(e + 4), size = mc_rd_le32(e + 8);
        if (mc_rd_le16(e) != 0x50aau || base < 0x9000u || !size ||
            ((base | size) & 4095u) || base >= cap || size > cap - base) return 0u;
        for (u32 i = 0; i < off; i += 32u) {
            u32 prev = mc_rd_le32(p + i + 4);
            if (prev < base + size && base < prev + mc_rd_le32(p + i + 8)) return 0u;
        }
        u32 *dest;
        if (e[2] == 0u) {
            /* The sequence parity rule requires exactly two OTA apps. */
            if ((e[3] != 0x10u && e[3] != 0x11u) || (base & 0xffffu)) return 0u;
            u32 slot = e[3] & 1u;
            dest = &l->base[slot];
            l->size[slot] = size;
        } else if (e[2] == 1u && e[3] == 0u) {
            if (size != 0x2000u) return 0u;
            dest = &l->otadata;
        } else if (!memcmp(e + 12, "meshcore", 9u)) {
            if (e[2] != 1u || e[3] != 6u || size < 0x10000u) return 0u;
            dest = &l->meshcore;
        } else if (!memcmp(e + 12, "companion", 10u)) {
            if (e[2] != 1u || e[3] != 6u || size < 0x14000u) return 0u;
            dest = &l->companion;
            l->comp_size = size;
        } else continue;
        if (*dest || mc_rd_le32(e + 28)) return 0u;
        *dest = base;
    }
    return 0u;
}

/* Return 1/2 for physical ota_0/ota_1, zero for an invalid/non-flash map. */
static u32 s3_mapped_slot(const S3Layout *l, u32 entry) {
    if (entry & 0xc000u) return 0u; /* invalid or external RAM */
    u32 base = (entry & 0x3fffu) << 16;
    return base == l->base[0] ? 1u : base == l->base[1] ? 2u : 0u;
}

u32 app_s3_read_layout(S3Layout *l, u32 entry) {
    if (hal_flash_read(0x8000u, g_nvm_stage, ESP_SCRATCH_SIZE) ||
        !s3_parse_table(g_nvm_stage, (u32)g_board_desc.flash_mb << 20, l, hal_s3_table_md5))
        return 0u;
    return s3_mapped_slot(l, entry);
}

/* The trial journal reserves bytes 3..6 for the failed release counter.
 * Preserve it across the slot switch, including bootloader-initiated fallback. */
u32 app_s3_trial_counter(void) {
    return g_ota_sess.has_release ? g_ota_sess.manifest.counter : 0u;
}

u32 app_s3_save_trial(const FlashOps *fl, u32 a, u32 b, const u8 *blob, u32 len) {
    u8 check[64];
    return len <= sizeof(check) && mc_storage_save_pair_safe(fl, a, b, blob, len) &&
           mc_storage_load_pair_safe(fl, a, b, check, sizeof(check)) == (i32)len &&
           memcmp(check, blob, len) == 0;
}
#endif

extern u32  g_s3_ble_running       __attribute__((weak));
extern u32  g_s3_link_epoch        __attribute__((weak));
extern u32  g_s3_supervision_ms    __attribute__((weak));
extern u32  g_s3_coex_llcp_holds   __attribute__((weak));
extern u32  g_s3_coex_llcp_hold_ms __attribute__((weak));
extern u32  g_s3_conn_intv_ms      __attribute__((weak));
extern u32  g_s3_wifi_queue_stats[3] __attribute__((weak));
extern u32  g_s3_coex_tx_aborts    __attribute__((weak));
extern u32  g_s3_coex_grants[4]    __attribute__((weak));
extern u32  g_s3_ble_wedge_cnt     __attribute__((weak));
extern u32  hal_s3_ble_link_info(void) __attribute__((weak));
extern void hal_s3_ble_diag_coex(u32 out[7]) __attribute__((weak));
extern void hal_s3_ble_diag_err(u32 out[15]) __attribute__((weak));
extern u32  hal_s3_ble_rearm_idle(void) __attribute__((weak));
extern u32  hal_s3_ble_snapshot_bonds(const u8 **out_ptr, u32 *out_dirty) __attribute__((weak));
extern void hal_s3_ble_mark_bonds_dirty(void) __attribute__((weak));
extern u32  mc_wifi_rt_is_awake(void)  __attribute__((weak));
extern u32  mc_wifi_rt_is_active(void) __attribute__((weak));
extern void hal_cpu_set_xtal10(void);
extern void hal_cpu_set_xtal40(void);
extern void hal_cpu_restore_clock(void) __attribute__((weak));
extern void hal_idle_ms(u32 ms);

static McBleRecovery g_s3_ble_rec;
static u32           g_s3_ble_last_sample;
static u32           g_s3_ble_restarts;
static u32           g_s3_prev_epoch;
static u32           g_s3_ota_pending;
static u32           g_s3_wdog_err_snap[16];
#endif

static McCrashRecord g_crash_log;
static u32           g_last_rf_ms;
static u32           g_esp_ota_confirmed;

const AppPlatEnv g_app_plat = {
    .flash_ops            = &g_esp_flash_ops,
    .ota_vt               = &g_esp_ota_vt,
    .ota_ctx              = NULL,
#if defined(ARCH_RV32)
    .scratch_4k           = g_app_ota_slot,
    .ble_blocks_flash     = 0u,
    .ble_poll_before_wifi = 0u,
    .comp_1hz_ui_poll     = 0u,
    .gps_direct_nmea_rtc  = 1u,
    .radio_init_tries     = 1u,
    .comp_ui_adv_flood    = 0u,
#else
    .scratch_4k           = g_nvm_stage,
    .ble_blocks_flash     = 1u,
    .ble_poll_before_wifi = 1u,
    .comp_1hz_ui_poll     = 1u,
    .gps_direct_nmea_rtc  = 0u,
    .radio_init_tries     = 3u,
    .comp_ui_adv_flood    = 1u,
#endif
    .sim_ptr              = &g_esp_sim_flash_ptr,
    .ota_pend_ptr         = &g_esp_ota_reboot_req,
    .ble_redraw_ptr       = NULL,
    .comp_base_ptr        = &g_esp_comp_base,
    .comp_size_ptr        = &g_esp_comp_size,
};

u32 app_plat_rptr_store_base(void) {
    const u32 *p = (const u32 *)mc_weak_ptr((void *)&g_esp_mc_base);
    return p ? *p : 0u;
}

u32 app_plat_trial_boot(u8 *log_buf, u32 log_cap) {
    hal_esp_ota_init();
    u32 esp_trial = hal_esp_ota_boot_trial();
    if (esp_trial == 2u) {
        mc_crash_record(&g_crash_log, CRASH_OTA_ROLLBACK, 0u, 0u, 2u, 1u, 0u);
    }
    mc_fault_marker_report();
    mc_fwstate_init(&g_fw_st);
#if defined(ARCH_RV32) && APP_IS_REPEATER
    u32 cl = mc_crash_format(&g_crash_log, log_buf, log_cap < 256u ? log_cap : 256u);
    if (cl > 0u) {
        hal_serial_write(log_buf, cl);
        app_rt_serial_puts("\r\n");
    }
#elif defined(ARCH_RV32)
    (void)log_buf; (void)log_cap;
#else
    (void)log_buf; (void)log_cap;
    mc_fwstate_boot_trial(&g_fw_st);
    mc_crash_record(&g_crash_log, 8u, 0u, 0u, 1u, 28u, 0u);
#endif
    return esp_trial;
}

static void esp_confirm_running_slot(void) {
    for (u32 attempt = 0; attempt < 3u; attempt++) {
        if (hal_esp_ota_confirm()) {
            g_esp_ota_confirmed = 1u;
            mc_fwstate_confirm(&g_fw_st);
            break;
        }
    }
}

void app_plat_ota_confirm(u32 trial_boot, u32 radio_ok) {
    g_esp_ota_confirmed = 0u;
    /* A normal boot can still need otadata validation without a trial record. */
    u32 ready = radio_ok && trial_boot != 2u;
#if defined(ARCH_XTENSA)
    if (APP_IS_REPEATER) {
        g_s3_ota_pending = ready;
        return;
    }
#endif
    if (ready) esp_confirm_running_slot();
}

void app_plat_ota_deferred_confirm(u32 now_ms, u32 trial_boot) {
#if defined(ARCH_XTENSA)
    if (g_s3_ota_pending && now_ms >= 60000u && hal_ble_is_connected() == 0u) {
        g_s3_ota_pending = 0u;
        esp_confirm_running_slot();
        if (trial_boot == 1u && g_esp_ota_confirmed) {
            mc_fwpull_set_boot_outcome((u8)FWP_BOOT_UPDATED, 1u);
        }
    }
#else
    (void)now_ms; (void)trial_boot;
#endif
}

void app_plat_ota_prime_running_info(void) {
#if defined(ARCH_XTENSA)
    if (g_esp_sim_flash_ptr == 0u) {
        hal_wdt_feed();
        mc_ota_prime_running_info(&g_ota_sess);
        hal_wdt_feed();
    }
#endif
}

u32 app_plat_ota_apply_now(void) {
    if (g_esp_ota_reboot_req == 0u) return 0u;
    g_esp_ota_reboot_req = 0u;
    if (g_esp_sim_flash_ptr != 0u) return 1u;
    if (APP_IS_REPEATER) {
        u32 t_end = hal_millis() + 250u;
        while ((i32)(t_end - hal_millis()) > 0) {
            hal_ble_poll(hal_millis());
#if MC_HAS_WIFI
            mc_wifi_rt_poll(hal_millis());
#endif
            hal_delay_ms(5u);
        }
        role_on_before_reboot();
        hal_reboot();
    } else {
        hal_delay_ms(100u);
        role_on_before_reboot();
    }
    return 1u;
}

void app_plat_ota_request_ready_reboot(void) {
    g_esp_ota_reboot_req = 1u;
    g_node_state.flags |= NODE_FLAG_REBOOT;
}

#if defined(ROLE_REPEATER)
static u32 _esp_spool_fl_read(void *ctx, u32 addr, u8 *out, u32 len) {
    const FlashOps *fl = (const FlashOps *)ctx;
    return (fl->read(fl->ctx, addr, out, len) == MC_FL_OK) ? 1u : 0u;
}
static u32 _esp_spool_fl_write(void *ctx, u32 addr, const u8 *data, u32 len) {
    const FlashOps *fl = (const FlashOps *)ctx;
    return (fl->write(fl->ctx, addr, data, len) == MC_FL_OK) ? 1u : 0u;
}
static u32 _esp_spool_fl_erase(void *ctx, u32 addr) {
    const FlashOps *fl = (const FlashOps *)ctx;
    return (fl->erase(fl->ctx, addr, SPOOL_SECTOR_SIZE) == MC_FL_OK) ? 1u : 0u;
}
#endif

void app_plat_fwstore_mount(void) {
    if (g_esp_run_size >= (FWSHARE_SLOT_SIZE * 2u + 0x80000u)) {
        mc_fwstore_init(&g_esp_flash_ops, g_esp_run_base + g_esp_run_size - (FWSHARE_SLOT_SIZE * 2u),
                        FWSHARE_SLOT_SIZE, 2u);
    } else if (g_esp_run_size >= (FWSHARE_SLOT_SIZE + 0x60000u)) {
        mc_fwstore_init(&g_esp_flash_ops, g_esp_run_base + g_esp_run_size - FWSHARE_SLOT_SIZE,
                        FWSHARE_SLOT_SIZE, 1u);
    }
#if defined(ROLE_REPEATER)
    if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size != 0u) {
        const u32 *tb = (const u32 *)mc_weak_ptr((void *)&g_esp_tgt_base);
        const u32 *ts = (const u32 *)mc_weak_ptr((void *)&g_esp_tgt_size);
        const u32 *mb = (const u32 *)mc_weak_ptr((void *)&g_esp_mc_base);
        SpoolFlashOps sp_ops = { _esp_spool_fl_read, _esp_spool_fl_write, _esp_spool_fl_erase,
                                 (void *)&g_esp_flash_ops };
        mc_spool_esp_mount_safe(&g_spool_server, &sp_ops,
                                g_esp_comp_base, g_esp_comp_size,
                                g_esp_run_base, g_esp_run_size,
                                tb ? *tb : 0u, ts ? *ts : 0u,
                                mb ? *mb : 0u, 0x10000u,
                                g_spool_server.epoch_id ? g_spool_server.epoch_id : 1u, 0u);
    }
#endif
}

u32 app_plat_migrate_upstream_key(u8 *pub32, u8 *prv64) {
#if defined(ARCH_XTENSA)
    if (g_esp_sim_flash_ptr == 0u) {
#if defined(TARGET_BOARD_M5STACK_E22)
        return mc_lfs_read_upstream_key((const u8 *)(uintptr_t)0x3F400020u, 1024u, pub32, prv64);
#else
        return mc_lfs_read_upstream_key((const u8 *)(uintptr_t)0x3C000020u, 1024u, pub32, prv64);
#endif
    }
#else
    (void)pub32; (void)prv64;
#endif
    return 0u;
}

u32 app_plat_comp_load_mcrs(NodeState *node) {
#if defined(ROLE_COMPANION)
    return mc_companion_load_mcrs_flash(node, &g_esp_flash_ops,
                                        g_esp_comp_base, g_esp_comp_size, app_plat_scratch_4k());
#else
    (void)node;
    return 0u;
#endif
}

u32 app_plat_comp_init_native_id_addr(u32 *out_base, u32 *out_size) {
    if (g_esp_sim_flash_ptr != 0u || g_esp_comp_base == 0u || g_esp_comp_size <= 0x14000u) return 0u;
    *out_base = g_esp_comp_base;
    *out_size = g_esp_comp_size;
    return 1u;
}

u32 app_plat_comp_default_store_geom(u32 *out_base, u32 *out_size) {
    if (g_esp_sim_flash_ptr != 0u || g_esp_comp_base == 0u || g_esp_comp_size < 0x2000u) return 0u;
    if (out_base) *out_base = g_esp_comp_base;
    if (out_size) *out_size = g_esp_comp_size;
    return 1u;
}

u32 app_plat_comp_factory_wipe_extra(const FlashOps *fl) {
    (void)fl;
    return 1u;
}

void app_plat_comp_legacy_id_fallback(NodeState *node) {
    if (app_plat_migrate_upstream_key(node->pub_key, node->prv_key) != 1u) {
        u8 seed[MC_SEED_SIZE];
        app_rt_identity_seed(seed);
        mc_ed25519_from_seed(seed, node->prv_key, node->pub_key);
    }
}

u32 app_plat_boot_low_batt_check(u16 batt_mv) {
#if defined(ARCH_XTENSA)
    if (g_esp_sim_flash_ptr == 0u && hal_woke_from_low_batt() != 0u &&
        mc_batt_resume_should_sleep(batt_mv, hal_is_ext_powered()) != 0u) {
        (void)hal_deep_sleep_sec((u32)g_cli_prefs.batt_sleep_min * 60u);
        return 1u;
    }
#else
    (void)batt_mv;
#endif
    return 0u;
}

#if MC_HAS_SW_BLE
void app_plat_sw_ble_init(const NodeState *node) {
#if defined(ARCH_RV32)
    u8 addr[6];
    memcpy(addr, node->pub_key, 6u);
    addr[5] |= 0xC0u;
    u8 r4[4];
    hal_rng_fill(r4, 4u);
    mc_ble_init(&g_ble_host, addr, mc_umod32(mc_rd_le32(r4), 1000000u));
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 8u);
    g_ble_host.prng_state |= 1u;
    hal_rng_fill(g_ble_host.local_irk, 16u);
#else
    mc_ble_init(&g_ble_host, node->pub_key, BLE_PIN_RANDOM);
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 4u);
    if (g_ble_host.prng_state == 0u) g_ble_host.prng_state = 0x5A3C9617u;
#endif
}
#endif

void app_plat_ble_pre_start(void) {
#if MC_HAS_WIFI
    void (*wake)(void) = (void (*)(void))mc_weak_ptr((void *)mc_wifi_rt_wake_now);
    if (wake) wake();
#endif
}

void app_plat_ble_stop_quiesce(u32 polls, u32 delay_ms) {
    if (hal_ble_is_connected() != 0u) {
        for (u32 i = 0u; i < polls; i++) {
            hal_wdt_feed();
            hal_ble_poll(hal_millis());
            hal_delay_ms(delay_ms);
        }
    }
}

u32 app_plat_ble_quiesce_for_save(u32 for_reboot, u32 any_dirty, u32 *out_stopped) {
    if (out_stopped) *out_stopped = 0u;
#if defined(ARCH_XTENSA)
    u32 ble_conn = (hal_ble_is_connected() != 0u) ? 1u : 0u;
    if (!any_dirty && !(for_reboot && ble_conn)) return 1u;
    if (ble_conn) {
        app_plat_ble_stop_quiesce(12u, 10u);
        hal_ble_stop();
        g_app_ble_active = 0u;
        if (out_stopped) *out_stopped = 1u;
        if (hal_ble_is_connected() != 0u) return 0u;
    }
#else
    (void)for_reboot; (void)any_dirty;
#endif
    return 1u;
}

void app_plat_ble_stop_if_connected_for_id(u32 id_dirty) {
#if defined(ARCH_XTENSA)
    if (id_dirty != 0u && hal_ble_is_connected() != 0u) {
        hal_ble_stop();
        g_app_ble_active = 0u;
    }
#else
    (void)id_dirty;
#endif
}

u32 app_plat_ble_link_ready(void) {
#if defined(ARCH_XTENSA)
    u32 (*info)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_s3_ble_link_info);
    return (info && (info() & 0x30000u) == 0x30000u) ? 1u : 0u;
#else
    return 1u;
#endif
}

u32 app_plat_ble_epoch_changed(void) {
#if defined(ARCH_XTENSA)
    const u32 *p = (const u32 *)mc_weak_ptr((void *)&g_s3_link_epoch);
    u32 epoch = p ? *p : 0u;
    if (epoch != g_s3_prev_epoch) {
        g_s3_prev_epoch = epoch;
        return 1u;
    }
#endif
    return 0u;
}

u32 app_plat_ble_tx_ready(void) {
#if defined(ARCH_XTENSA)
    return hal_ble_tx_has_room();
#else
    return 1u;
#endif
}

/* USB/NUS-borne BLE host tunnel opcodes (ESP32 software BLE): ATT = 0xE4, SMP = 0xE6, RPA = 0xE7.
 * They must stay clear of the Companion command range (CMD_* up to 66, incl. CMD_SEND_RAW_PACKET
 * = 65 = 'A'), MCEP (0x70), 'B' (bridge) and OTA (0xF0..0xF6); identical on RV32 and Xtensa. */
#define MC_BLE_TUN_ATT 0xE4u
#define MC_BLE_TUN_SMP 0xE6u
#define MC_BLE_TUN_RPA 0xE7u

#if MC_HAS_SW_BLE
u32 app_plat_ble_tunnel_dispatch(u8 op, const u8 *body, u32 plen, u32 now_ms,
                                 u8 *out, u32 *out_len, u32 ble_allowed) {
#if defined(ARCH_RV32)
    if (!ble_allowed) return 0u;
    if (op == MC_BLE_TUN_ATT) {
        app_rt_set_ota_src("BLE");
        *out_len = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, out, 256u);
        if (g_ble_host.rx_len != 0u) {
            u32 rlen = g_ble_host.rx_len;
            g_ble_host.rx_len = 0u;
            mc_ble_build_notify(&g_ble_host, g_ble_host.rx_buf, rlen, g_ble_ntf, 260u);
        }
        return 1u;
    }
    if (op == MC_BLE_TUN_SMP) {
        *out_len = mc_ble_handle_smp_no_ll(&g_ble_host, now_ms, body + 1, plen - 1u, out, 256u);
        return 1u;
    }
#else /* ARCH_XTENSA */
    (void)ble_allowed;
    if (op == MC_BLE_TUN_ATT) {
        app_rt_set_ota_src("BLE");
        *out_len = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, out, 256u);
        return 1u;
    }
    if (op == MC_BLE_TUN_SMP) {
        *out_len = mc_ble_handle_smp_no_ll(&g_ble_host, now_ms, body + 1, plen - 1u, out, 256u);
        return 1u;
    }
    if (op == MC_BLE_TUN_RPA) {
        out[0] = (u8)mc_ble_match_rpa(&g_ble_host, body + 1);
        *out_len = 1u;
        return 1u;
    }
#endif
    return 0u;
}
#endif

#if defined(ARCH_XTENSA)
static void _s3_write_hex_words(const char *tag, u32 tag_len, const u32 *words, u32 nwords) {
    u8 out[180];
    if (tag_len + nwords * 9u + 2u > sizeof(out)) return;
    memcpy(out, tag, tag_len);
    u32 p = tag_len;
    for (u32 i = 0u; i < nwords; ++i) {
        out[p++] = ' ';
        for (u32 j = 0u; j < 8u; ++j) {
            out[p++] = (u8)"0123456789ABCDEF"[(words[i] >> (28u - 4u * j)) & 15u];
        }
    }
    out[p++] = '\r';
    out[p++] = '\n';
    hal_serial_write(out, p);
}
#endif

u32 app_plat_serial_dollar_cmd(const u8 *line, u32 len) {
#if defined(ARCH_XTENSA)
    if (mc_str_eq(line, len, "$OMMESH,RECOVERY")) {
        const u32 *ep = (const u32 *)mc_weak_ptr((void *)&g_s3_link_epoch);
        const McBleRecovery *s = &g_s3_ble_rec;
        const u32 words[] = { hal_millis(), ep ? *ep : 0u, g_s3_ble_restarts,
            s->hard_ms[0], s->last_irq_ms, s->last_progress_ms, s->supervision_ms,
            s->ready_samples, s->irq, s->hci };
        _s3_write_hex_words("[REC]", 5u, words, 10u);
        return 1u;
    }
    if (mc_str_eq(line, len, "$OMMESH,LLCP")) {
        const u32 *hc = (const u32 *)mc_weak_ptr((void *)&g_s3_coex_llcp_holds);
        const u32 *hm = (const u32 *)mc_weak_ptr((void *)&g_s3_coex_llcp_hold_ms);
        const u32 words[] = { hal_millis(), hc ? *hc : 0u, hm ? *hm : 0u };
        _s3_write_hex_words("[LLCP]", 6u, words, 3u);
        return 1u;
    }
    if (mc_str_eq(line, len, "$OMMESH,COEX")) {
        const u32 *interval = (const u32 *)mc_weak_ptr(&g_s3_conn_intv_ms);
        const u32 *q = (const u32 *)mc_weak_ptr(g_s3_wifi_queue_stats);
        const u32 *aborts = (const u32 *)mc_weak_ptr(&g_s3_coex_tx_aborts);
        const u32 *wedges = (const u32 *)mc_weak_ptr(&g_s3_ble_wedge_cnt);
        const u32 *g = (const u32 *)mc_weak_ptr(g_s3_coex_grants);
        const u32 words[] = { hal_millis(), interval ? *interval : 0u,
            q ? q[0] : 0u, q ? q[1] : 0u, q ? q[2] : 0u,
            aborts ? *aborts : 0u, wedges ? *wedges : 0u,
            g ? g[0] : 0u, g ? g[1] : 0u, g ? g[2] : 0u, g ? g[3] : 0u };
        _s3_write_hex_words("[COEX]", 6u, words, 11u);
        return 1u;
    }
    if (mc_str_eq(line, len, "$OMMESH,BLEERR")) {
        u32 live[15];
        memset(live, 0, sizeof(live));
        void (*diag_err)(u32 *) = (void (*)(u32 *))mc_weak_ptr((void *)hal_s3_ble_diag_err);
        if (diag_err) diag_err(live);
        _s3_write_hex_words("[BLEERR]", 8u, live, 15u);
        _s3_write_hex_words("[WDOGERR]", 9u, g_s3_wdog_err_snap, 16u);
        return 1u;
    }
#else
    (void)line; (void)len;
#endif
    return 0u;
}

void app_plat_ble_watch(u32 now_ms, u32 enabled, u32 defer,
                        const u8 *name, u32 pin, u32 is_ota,
                        u8 *bonds_buf, u32 bonds_cap,
                        u8 *last_name, u32 last_name_cap, u32 *last_pin) {
#if defined(ARCH_XTENSA)
    if (g_esp_sim_flash_ptr != 0u) return;
    if ((u32)(now_ms - g_s3_ble_last_sample) < 250u) return;
    g_s3_ble_last_sample = now_ms;
    void (*diag_ble)(u32 *) = (void (*)(u32 *))mc_weak_ptr((void *)hal_ble_diag);
    void (*diag_coex)(u32 *) = (void (*)(u32 *))mc_weak_ptr((void *)hal_s3_ble_diag_coex);
    if (!diag_ble || !diag_coex) return;
    u32 h[4], c[7];
    diag_ble(h);
    diag_coex(c);
    u32 en = enabled && c[0] && (c[6] & (1u << 13)) && !g_esp_ota_reboot_req;
    g_s3_ble_rec.defer_actions = defer;
    const u32 *sv = (const u32 *)mc_weak_ptr((void *)&g_s3_supervision_ms);
    g_s3_ble_rec.supervision_ms = sv ? *sv : 0u;
    const u32 *ep = (const u32 *)mc_weak_ptr((void *)&g_s3_link_epoch);
    u32 action = mc_ble_recovery_tick(&g_s3_ble_rec, now_ms, c[4],
                                      h[2] >> 16u, en,
                                      (h[1] >> 8u) & 1u, h[1] & 1u, c[1],
                                      ep ? *ep : 0u, app_plat_ble_link_ready());
    if (action == MC_BLE_RECOVERY_NONE) return;
    if (action == MC_BLE_RECOVERY_REARM) {
        u32 (*rearm)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_s3_ble_rearm_idle);
        if (rearm) (void)rearm();
        return;
    }
    ++g_s3_ble_restarts;
    {
        void (*diag_err)(u32 *) = (void (*)(u32 *))mc_weak_ptr((void *)hal_s3_ble_diag_err);
        if (diag_err) diag_err(g_s3_wdog_err_snap);
        g_s3_wdog_err_snap[15] = g_s3_ble_rec.last_irq_ms;
    }
    if (!APP_IS_REPEATER) role_on_ble_disconnect();
    hal_wdt_feed();
    hal_ble_stop();
    u32 dirty = 0u, n = 0u;
    if (!APP_IS_REPEATER && bonds_buf && bonds_cap) {
        u32 (*snap)(const u8 **, u32 *) = (u32 (*)(const u8 **, u32 *))mc_weak_ptr((void *)hal_s3_ble_snapshot_bonds);
        const u8 *pairs = NULL;
        if (snap) {
            n = snap(&pairs, &dirty);
            if (pairs && n && n <= bonds_cap) memcpy(bonds_buf, pairs, n);
            else n = 0u;
        }
    }
    if (last_name && last_name_cap) app_rt_strlcpy(last_name, (const char *)name, last_name_cap);
    if (last_pin) *last_pin = pin;
    hal_ble_start(name, pin, n ? bonds_buf : NULL, n, is_ota);
    g_app_ble_active = 1u;
    if (dirty && n) {
        void (*mkdirty)(void) = (void (*)(void))mc_weak_ptr((void *)hal_s3_ble_mark_bonds_dirty);
        if (mkdirty) mkdirty();
    }
    hal_wdt_feed();
#else
    (void)now_ms; (void)enabled; (void)defer;
    (void)name; (void)pin; (void)is_ota; (void)bonds_buf; (void)bonds_cap;
    (void)last_name; (void)last_name_cap; (void)last_pin;
#endif
}

u32 app_plat_radio_rx_gate(u32 now_ms) {
    u32 (*irq_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_radio_irq);
    if (irq_fn && irq_fn() == 0u) {
        if ((now_ms - g_last_rf_ms) < 200u) return 0u;
        g_last_rf_ms = now_ms;
    }
    return 1u;
}

void app_plat_rptr_device_info(u8 *dst82) {
    dst82[2] = 100u;
    dst82[3] = 8u;
    const char *bname = mc_board_desc_model(&g_board_desc, false, "ESP32");
    app_rt_strlcpy(dst82 + 8,  OMMESH_ESP_RPTR_BUILD, 12u);
    app_rt_strlcpy(dst82 + 20, bname, 40u);
    app_rt_strlcpy(dst82 + 60, OMMESH_FW_VER_RS, 20u);
}

u32 app_plat_boot_outcome(u32 trial_boot) {
    if (trial_boot == 2u) return FWP_BOOT_ROLLED_BACK;
    if (trial_boot != 1u) return FWP_BOOT_NORMAL;
    return g_esp_ota_confirmed ? FWP_BOOT_UPDATED : FWP_BOOT_TRIAL;
}

void app_plat_idle_sleep(u32 now_ms, u32 ps_on, u32 busy, u32 active_net,
                         u32 ble_active, u32 arm_ms, u32 arm_alert_hold) {
    (void)arm_ms; (void)arm_alert_hold;
#if defined(ARCH_RV32)
    (void)now_ms;
    if (active_net != 0u || g_frm_state != 0u || g_line_len != 0u) return;
#ifdef MC_ALERT_FEATURE
    if (!APP_IS_REPEATER) {
        u32 alert_wait = mc_alert_wait(hal_millis());
        if (alert_wait != 0u) {
            hal_idle_sleep_ms(alert_wait < 10u ? alert_wait : 10u);
            return;
        }
    }
#endif
    u32 *wifi_up = (u32 *)mc_weak_ptr(&g_c6_wifi_up);
    if (wifi_up && *wifi_up != 0u) {
#if MC_HAS_WIFI
        u32 (*fwf_prog)(u32 *, u32 *) =
            (u32 (*)(u32 *, u32 *))mc_weak_ptr((void *)mc_wifi_rt_fwfetch_progress);
        if (fwf_prog && fwf_prog(0, 0) != 0u) return;
#endif
        hal_idle_sleep_ms(1u);
        return;
    }
    if (!ps_on) {
        hal_idle_sleep_ms(role_limit_idle_ms((ble_active != 0u || hal_ble_is_connected()) ? 2u : 10u));
        return;
    }
    if (busy) {
        hal_idle_sleep_ms(2u);
        return;
    }
    u32 *ble_up = (u32 *)mc_weak_ptr(&g_c6_ble_up);
    if (ble_active != 0u || (ble_up && *ble_up != 0u)) {
        hal_idle_sleep_ms(2u);
        return;
    }
    u32 dur = hal_usb_host_active() ? 250u : 1000u;
    hal_cpu_set_xtal20();
    u32 slept = hal_idle_sleep_ms(role_limit_idle_ms(dur));
    hal_cpu_set_pll160();
    if (slept > 0u) mc_powersave_record(slept, hal_millis());
#else /* ARCH_XTENSA */
    if (active_net != 0u) return;
#if MC_HAS_WIFI
    u32 (*wifi_awake)(void) = (u32 (*)(void))mc_weak_ptr(mc_wifi_rt_is_awake);
    u32 wifi_on = (wifi_awake && wifi_awake() != 0u) ? 1u : 0u;
    if (wifi_on) {
        u32 (*fwf_prog)(u32 *, u32 *) =
            (u32 (*)(u32 *, u32 *))mc_weak_ptr((void *)mc_wifi_rt_fwfetch_progress);
        if (fwf_prog && fwf_prog(0, 0) != 0u) return;
    }
#else
    u32 wifi_on = 0u;
#endif
    u32 *ble_run = (u32 *)mc_weak_ptr(&g_s3_ble_running);
    u32 ble_on = (ble_active != 0u || (ble_run && *ble_run != 0u)) ? 1u : 0u;
#ifdef MC_ALERT_FEATURE
    if (!APP_IS_REPEATER) {
        u32 alert_wait = mc_alert_wait(hal_millis());
        if (alert_wait != 0u) {
            u32 cap = (wifi_on || ble_on) ? 1u : 8u;
            hal_idle_ms(alert_wait < cap ? alert_wait : cap);
            return;
        }
    }
#endif
    if (!busy) {
#if MC_HAS_DISPLAY
        if (mc_ui_btn_busy(&g_ui_st) != 0u) busy = 1u;
#endif
        if (wifi_on || ble_on) busy = 1u;
    }
    if (!ps_on || busy) {
        u32 idle_cap = APP_IS_REPEATER ? 20u : 8u;
        hal_idle_ms(role_limit_idle_ms((wifi_on || ble_on) ? 1u : idle_cap));
        return;
    }
    u32 (*wifi_active_fn)(void) = (u32 (*)(void))mc_weak_ptr(mc_wifi_rt_is_active);
    u32 wifi_act = (wifi_active_fn && wifi_active_fn() != 0u) ? 1u : 0u;
    u32 gps_act  = (g_gps_cli_cfg.hw_on != 0u) ? 1u : 0u;
    u32 usb_act  = hal_usb_host_active();
    u32 dur = (wifi_act || gps_act) ? 50u : (usb_act ? 250u : ((now_ms < 120000u) ? 1000u : 2000u));
    /* Never drop APB to 10 MHz while USB-Serial/JTAG host or Wi-Fi Modem-Sleep is active:
     * ESP32-S3 USB-Serial/JTAG requires >= 40 MHz APB, and 40 MHz XTAL + waiti already runs cool. */
    if (!usb_act && !wifi_act && !gps_act) hal_cpu_set_xtal10();
    u32 slept = hal_idle_sleep_ms(role_limit_idle_ms(dur));
    if (!usb_act && !wifi_act && !gps_act) {
        void (*rst_clk)(void) = (void (*)(void))mc_weak_ptr((void *)hal_cpu_restore_clock);
        if (rst_clk) rst_clk();
        else hal_cpu_set_xtal40();
    }
    if (slept > 0u) mc_powersave_record(slept, hal_millis());
#endif
}

void app_plat_low_batt_sleep(u32 sleep_s) {
    if (g_esp_sim_flash_ptr != 0u) {
        if (!APP_IS_REPEATER) (void)role_force_save(1u);
        return;
    }
    hal_delay_ms(500u);
    if (APP_IS_REPEATER) role_on_before_poweroff(0u);
    (void)mc_radio_sleep();
#if defined(ARCH_XTENSA)
    if (!APP_IS_REPEATER) (void)role_force_save(1u);
    hal_ble_stop();
    g_app_ble_active = 0u;
    void (*wslp)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wifi_rf_sleep);
    if (wslp) wslp();
    void (*gpwr)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_gps_set_power);
    if (gpwr) gpwr(0u);
    hal_display_off();
    hal_delay_ms(10u);
    (void)hal_deep_sleep_sec(sleep_s);
    hal_reboot();
#else /* ARCH_RV32 */
    if (!APP_IS_REPEATER) (void)role_force_save(1u);
    if (g_app_ble_active != 0u) {
        role_stop_ble();
    }
    for (;;) {
        u32 wake = hal_deep_sleep_sec(sleep_s);
        if (wake != 0u) break;
        u32 mv = hal_read_batt_mv();
        if (!mc_batt_resume_should_sleep(mv, hal_is_ext_powered())) break;
    }
    hal_reboot();
#endif
}

void app_plat_poweroff_hw(void) {
    if (g_esp_sim_flash_ptr != 0u) {
        if (!APP_IS_REPEATER) {
            role_poll_save(hal_millis(), 1u);
            app_rt_refresh_ui(hal_millis());
        }
        return;
    }
    if (APP_IS_REPEATER) {
        hal_delay_ms(500u);
        role_on_before_poweroff(0u);
        (void)mc_radio_sleep();
        role_stop_ble();
    } else {
#if defined(ARCH_XTENSA)
        if (hal_ble_is_connected() != 0u) app_plat_ble_stop_quiesce(12u, 10u);
        else hal_delay_ms(100u);
#else
        hal_delay_ms(100u);
#endif
        if (g_app_ble_active != 0u || hal_ble_is_connected() != 0u) {
            hal_ble_stop();
            g_app_ble_active = 0u;
        }
        role_on_before_poweroff(hal_millis());
        app_rt_refresh_ui(hal_millis());
        hal_wdt_feed();
        hal_delay_ms(400u);
        (void)mc_radio_sleep();
    }
#if defined(ARCH_XTENSA)
    void (*wslp)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wifi_rf_sleep);
    if (wslp) wslp();
    void (*gpwr)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_gps_set_power);
    if (gpwr) gpwr(0u);
    hal_display_off();
    hal_delay_ms(10u);
#endif
    hal_power_off();
}

void app_plat_reboot_hw(void) {
    if (g_esp_sim_flash_ptr != 0u) return;
    if (APP_IS_REPEATER) {
        if (g_app_ble_active != 0u) {
            u32 t_end = hal_millis() + 250u;
            while ((i32)(t_end - hal_millis()) > 0) {
                hal_wdt_feed();
                hal_ble_poll(hal_millis());
                hal_delay_ms(5u);
            }
        }
        role_on_before_reboot();
        hal_wdt_feed();
        hal_delay_ms(950u);
        hal_reboot();
    } else {
        hal_wdt_feed();
        hal_delay_ms(1200u);
        role_on_before_reboot();
    }
}
#endif

/* ============================================================================
 * Unified Button & Touch Polling (All ISAs)
 * ============================================================================ */
i32 app_poll_button(McUiState *ui, u32 now_ms) {
#if !MC_HAS_DISPLAY
    (void)ui; (void)now_ms;
    return 0;
#else
    if (!ui) return 0;
#if defined(ARCH_ARM)
    /* Capacitive touch pad (auto-calibrated polarity) -> momentary frontlight */
    if ((g_board_desc.hw_caps & HW_CAP_TOUCH) && g_board_desc.touch_pin != BDESC_PIN_NONE) {
        u32 lvl = hal_gpio_read(g_board_desc.touch_pin);
        u32 on = 0u;
        if (!g_techo_touch_st[0]) {
            g_techo_touch_st[0] = 1u;
            g_techo_touch_st[1] = (u8)lvl;
        } else {
            on = (lvl ^ g_techo_touch_st[1]) & 1u;
        }
        if (ui->mode == UI_MODE_OFF) on = 0u;
        if (g_board_desc.disp_bl != BDESC_PIN_NONE) hal_gpio_write(g_board_desc.disp_bl, on);
    }
#endif
    u32 down     = hal_btn_read();
    u8  was_down = ui->is_down;
    u32 ev       = mc_ui_btn_event(ui, down, now_ms);
    if (ev != 0u) return (i32)ev;

    if (down && !was_down && ui->mode != UI_MODE_OFF && !mc_ui_is_screen_lit(ui, now_ms)) {
        ui->waking     = 1u;
        ui->manual_off = 0u;
        mc_ui_wake_to_home(ui, now_ms);
        return -1;
    }
    return 0;
#endif
}
