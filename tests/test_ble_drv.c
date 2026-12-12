/* ============================================================================
 * Unified Freestanding C BLE Driver / Transport Test Suite (ARM, RV32, Xtensa)
 *
 * Exercises the REAL hardware BLE driver/bridge layers in QEMU without RF MMIO:
 *   - ARCH_ARM:    SoftDevice S140 6.1.1 driver (arch/arm/hal/softdevice_svc.S
 *                  via SVC macro intercept in tests/ble_drv_arm_wrap.S)
 *   - ARCH_RV32:   ESP32-C6 BLE 5.3 L2CAP/Host bridge (ble_c6_host.inc)
 *   - ARCH_XTENSA: ESP32-S3 BLE 5.0 HCI/L2CAP bridge (ble_s3_hci.inc)
 *
 * Covers:
 *   - Advertising/Scan Response name building (MeshCore-, MeshCore-OTA-, custom)
 *   - MCRS 50-byte bond import, RPA/LTK lookup, and dirty bond export
 *   - Connect -> MTU exchange -> CCCD enable -> multi-fragment NUS RX -> recv_frame
 *   - NUS TX framing, backpressure/credit flow control, HVX/L2CAP segmentation
 *   - Authentication/LESC DHKey/PIN display UI globals & lockout backoff (ARM)
 *   - Clean disconnect, state cleanup, and automatic advertising restart
 *   - Graceful hal_ble_stop / sd_ble_stop teardown
 * ============================================================================ */
#include "test_harness.h"
#if defined(ARCH_XTENSA)
#include "../src/include/mc_ble_recovery.h"
#endif

/* ============================================================================
 * ARCH_ARM: Nordic SoftDevice S140 6.1.1 Driver Simulator & Tests
 * ============================================================================ */
#if defined(ARCH_ARM)

/* Driver public API + wrapper helpers */
extern u32  sd_ble_start(const char *node_name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void sd_ble_stop(void);
extern void sd_ble_poll(u32 now_ms);
extern u32  sd_ble_recv_frame(u8 *out_buf, u32 max_len);
extern u32  sd_ble_send_frame(const u8 *buf, u32 len);
extern u32  sd_ble_tx_has_room(void);
extern u32  sd_ble_is_connected(void);
extern void sd_ble_set_pin(u32 pin);
extern void sd_ble_update_name(const char *node_name, u32 is_ota);
extern u32  sd_ble_take_bonds_dirty(const u8 **out_ptr);
extern u32  mc_p256_pubkey(const u8 *priv32, u8 *pub64);
extern u32  mc_p256_ecdh(const u8 *priv32, const u8 *peer_pub64, u8 *dh32);

extern void qemu_sd_set_enabled(u32 v);
extern void qemu_sd_reset_state(void);
extern u8  *qemu_sd_get_sh_own_enc(void);
extern u8  *qemu_sd_get_sh_peer_id(void);
extern u8  *qemu_sd_get_sh_own_pk(void);
extern u8  *qemu_sd_get_ble_priv_be(void);

extern u32 g_ble_connected;
extern u32 g_ui_ble_pin;
extern u32 g_ui_ble_pin_active;
extern u32 g_ui_ble_redraw;

/* Board/HAL glue expected by softdevice_svc.S */
u8 board_config[64] = { 5 };
char g_comp_ble_name[32] = { 0 };
static u32 g_delay_ms = 0;
static u32 g_arm_rng = 0x13579BDFu;
void hal_delay_ms(u32 ms) { g_delay_ms += ms; }
u32  hal_millis(void) { return g_delay_ms; }
void hal_wdt_feed(void) {}
void hal_reboot(void) { t_fail("arm_sd_reboot", "unexpected hal_reboot", 0, 1); }
void hal_rng_fill(u8 *dst, u32 len) {
    for (u32 i = 0; i < len; i++) {
        g_arm_rng = g_arm_rng * 1664525u + 1013904223u;
        dst[i] = (u8)(g_arm_rng >> 24);
    }
}
u32  sd_present(void) { return 1; }
void sd_disable_if_enabled(void) { qemu_sd_set_enabled(0); }

/* S140 SVC Numbers */
#define SVC_SD_RAND_GET             0x31
#define SVC_SD_EVT_GET              0x4B
#define SVC_SD_BLE_ENABLE           0x60
#define SVC_SD_BLE_EVT_GET          0x61
#define SVC_SD_BLE_UUID_VS_ADD      0x62
#define SVC_SD_BLE_USER_MEM_REPLY   0x66
#define SVC_SD_BLE_OPT_SET          0x67
#define SVC_SD_BLE_CFG_SET          0x69
#define SVC_SD_GAP_ADV_CONFIGURE    0x72
#define SVC_SD_GAP_ADV_START        0x73
#define SVC_SD_GAP_ADV_STOP         0x74
#define SVC_SD_GAP_CONN_PARAM_UPD   0x75
#define SVC_SD_GAP_DISCONNECT       0x76
#define SVC_SD_GAP_TX_POWER_SET     0x77
#define SVC_SD_GAP_DEV_NAME_SET     0x7C
#define SVC_SD_GAP_SEC_PARAMS_REPLY 0x7F
#define SVC_SD_GAP_LESC_DHKEY_REPLY 0x81
#define SVC_SD_GAP_SEC_INFO_REPLY   0x86
#define SVC_SD_GAP_PHY_UPDATE       0x8F
#define SVC_SD_GAP_DATA_LEN_UPDATE  0x90
#define SVC_SD_GATTS_SERVICE_ADD    0xA8
#define SVC_SD_GATTS_CHAR_ADD       0xAA
#define SVC_SD_GATTS_HVX            0xAE
#define SVC_SD_GATTS_RW_AUTH_REPLY  0xB0
#define SVC_SD_GATTS_SYS_ATTR_SET   0xB1
#define SVC_SD_GATTS_MTU_REPLY      0xB5

/* SoftDevice Event Queue */
#define SD_EVQ_CAP 16
static struct {
    u8  buf[SD_EVQ_CAP][128];
    u16 len[SD_EVQ_CAP];
    u32 head, tail, cnt;
} g_evq;

static struct {
    u32 ble_enable_cnt;
    u32 svc_add_cnt;
    u32 char_add_cnt;
    u32 adv_cfg_cnt;
    u32 adv_start_cnt;
    u32 conn_param_upd_cnt;
    u32 disconnect_cnt;
    u32 mtu_reply_val;
    u32 sys_attr_set_cnt;
    u32 phy_upd_cnt;
    u32 dlen_upd_cnt;
    u32 user_mem_cnt;
    u32 sec_params_cnt;
    u32 last_sec_status;
    u32 sec_info_cnt;
    u32 sec_info_has_key;
    u8  sec_info_ltk[16];
    u32 dhkey_reply_cnt;
    u8  dhkey_reply[32];
    u32 rw_auth_cnt;
    u16 rw_auth_status;
    u32 hvx_cnt;
    u32 hvx_fail_mode;   /* 0=ok, 1=NRF_ERROR_RESOURCES(19), 2=SYS_ATTR_MISSING(0x3401) */
    u8  last_hvx[256];
    u32 last_hvx_len;
    u8  dev_name[40];
    u32 dev_name_len;
    u8  adv_data[32];
    u32 adv_data_len;
    u8  scan_data[32];
    u32 scan_data_len;
    u8  opt_pin[6];
    u32 opt_pin_set;
    u32 rng_seed;
} g_sd;

static void sd_sim_reset(void) {
    memset(&g_evq, 0, sizeof(g_evq));
    memset(&g_sd, 0, sizeof(g_sd));
    g_comp_ble_name[0] = 0;
    g_sd.rng_seed = 0x13579BDFu;
    qemu_sd_reset_state();
    qemu_sd_set_enabled(1);
}

static void sd_push_evt(const u8 *ev, u16 len) {
    CHECK(g_evq.cnt < SD_EVQ_CAP, "sd_evq_room");
    u32 idx = g_evq.tail % SD_EVQ_CAP;
    memcpy(g_evq.buf[idx], ev, len);
    g_evq.len[idx] = len;
    g_evq.tail++;
    g_evq.cnt++;
}

u32 qemu_sd_svc_handler(u32 num, u32 r0, u32 r1, u32 r2, u32 r3) {
    (void)r3;
    switch (num) {
    case SVC_SD_RAND_GET: {
        u8 *dst = (u8 *)r0;
        u32 n = r1;
        for (u32 i = 0; i < n; i++) {
            g_sd.rng_seed = g_sd.rng_seed * 1664525u + 1013904223u;
            dst[i] = (u8)(g_sd.rng_seed >> 24);
        }
        return 0;
    }
    case SVC_SD_EVT_GET:
        return 5; /* NRF_ERROR_NOT_FOUND */
    case SVC_SD_BLE_CFG_SET:
        return 0;
    case SVC_SD_BLE_ENABLE:
        g_sd.ble_enable_cnt++;
        return 0;
    case SVC_SD_BLE_UUID_VS_ADD:
        if (r1) *(u8 *)r1 = 2; /* vs_kind = 2 */
        return 0;
    case SVC_SD_GATTS_SERVICE_ADD:
        g_sd.svc_add_cnt++;
        if (r2) wr_le16((u8 *)r2, 0x0010);
        return 0;
    case SVC_SD_GATTS_CHAR_ADD: {
        g_sd.char_add_cnt++;
        u8 *h = (u8 *)r3; /* BleGattsCharHandles (4 x u16) */
        if (h) {
            u16 base = (g_sd.char_add_cnt == 1) ? 0x0012 : 0x0015;
            wr_le16(h + 0, base);     /* value_handle */
            wr_le16(h + 2, 0);
            wr_le16(h + 4, base + 1); /* cccd_handle */
            wr_le16(h + 6, 0);
        }
        return 0;
    }
    case SVC_SD_GAP_DEV_NAME_SET: {
        u32 n = r2 < sizeof(g_sd.dev_name) - 1 ? r2 : sizeof(g_sd.dev_name) - 1;
        memcpy(g_sd.dev_name, (const u8 *)r1, n);
        g_sd.dev_name[n] = 0;
        g_sd.dev_name_len = n;
        return 0;
    }
    case SVC_SD_BLE_OPT_SET: {
        /* r0 = opt_id (0x22 = BLE_GAP_OPT_PASSKEY), r1 = ptr to ptr to 6-byte ASCII passkey */
        if (r0 == 0x22 && r1) {
            const u8 *p = *(const u8 *const *)r1;
            if (p) {
                memcpy(g_sd.opt_pin, p, 6);
                g_sd.opt_pin_set++;
            }
        }
        return 0;
    }
    case SVC_SD_GAP_ADV_CONFIGURE: {
        g_sd.adv_cfg_cnt++;
        if (r0) *(u8 *)r0 = 0; /* adv_handle = 0 */
        if (r1) {
            const u8 *ad = (const u8 *)r1;
            const u8 *ap = (const u8 *)(uintptr_t)rd_le32(ad + 0);
            u16 al = rd_le16(ad + 4);
            const u8 *sp = (const u8 *)(uintptr_t)rd_le32(ad + 8);
            u16 sl = rd_le16(ad + 12);
            if (ap && al <= sizeof(g_sd.adv_data)) { memcpy(g_sd.adv_data, ap, al); g_sd.adv_data_len = al; }
            if (sp && sl <= sizeof(g_sd.scan_data)) { memcpy(g_sd.scan_data, sp, sl); g_sd.scan_data_len = sl; }
        }
        return 0;
    }
    case SVC_SD_GAP_ADV_START:
        g_sd.adv_start_cnt++;
        return 0;
    case SVC_SD_GAP_ADV_STOP:
    case SVC_SD_GAP_TX_POWER_SET:
        return 0;
    case SVC_SD_GAP_CONN_PARAM_UPD:
        g_sd.conn_param_upd_cnt++;
        return 0;
    case SVC_SD_GAP_DISCONNECT:
        g_sd.disconnect_cnt++;
        return 0;
    case SVC_SD_GATTS_MTU_REPLY:
        g_sd.mtu_reply_val = r1;
        return 0;
    case SVC_SD_GATTS_SYS_ATTR_SET:
        g_sd.sys_attr_set_cnt++;
        return 0;
    case SVC_SD_GAP_PHY_UPDATE:
        g_sd.phy_upd_cnt++;
        return 0;
    case SVC_SD_GAP_DATA_LEN_UPDATE:
        g_sd.dlen_upd_cnt++;
        return 0;
    case SVC_SD_BLE_USER_MEM_REPLY:
        g_sd.user_mem_cnt++;
        return 0;
    case SVC_SD_GAP_SEC_PARAMS_REPLY:
        g_sd.sec_params_cnt++;
        g_sd.last_sec_status = r1;
        return 0;
    case SVC_SD_GAP_LESC_DHKEY_REPLY:
        g_sd.dhkey_reply_cnt++;
        if (r1) memcpy(g_sd.dhkey_reply, (const u8 *)r1, 32);
        return 0;
    case SVC_SD_GAP_SEC_INFO_REPLY:
        g_sd.sec_info_cnt++;
        if (r1) {
            g_sd.sec_info_has_key = 1;
            memcpy(g_sd.sec_info_ltk, (const u8 *)r1, 16);
        } else {
            g_sd.sec_info_has_key = 0;
        }
        return 0;
    case SVC_SD_GATTS_RW_AUTH_REPLY:
        g_sd.rw_auth_cnt++;
        if (r1) g_sd.rw_auth_status = rd_le16((const u8 *)r1 + 4);
        return 0;
    case SVC_SD_GATTS_HVX: {
        if (g_sd.hvx_fail_mode == 1) return 19;     /* NRF_ERROR_RESOURCES */
        if (g_sd.hvx_fail_mode == 2) {
            g_sd.hvx_fail_mode = 0;                 /* recover after SYS_ATTR_SET! */
            return 0x3401;                          /* BLE_ERROR_GATTS_SYS_ATTR_MISSING */
        }
        const u8 *hp = (const u8 *)r1;
        u16 *plen = (u16 *)(uintptr_t)rd_le32(hp + 8);
        const u8 *pdata = (const u8 *)(uintptr_t)rd_le32(hp + 12);
        u32 n = plen ? *plen : 0;
        if (n <= sizeof(g_sd.last_hvx) && pdata) {
            memcpy(g_sd.last_hvx, pdata, n);
            g_sd.last_hvx_len = n;
        }
        g_sd.hvx_cnt++;
        return 0;
    }
    case SVC_SD_BLE_EVT_GET: {
        if (g_evq.cnt == 0) return 5; /* NRF_ERROR_NOT_FOUND */
        u32 idx = g_evq.head % SD_EVQ_CAP;
        u16 n = g_evq.len[idx];
        memcpy((u8 *)r0, g_evq.buf[idx], n);
        if (r1) wr_le16((u8 *)r1, n);
        g_evq.head++;
        g_evq.cnt--;
        return 0;
    }
    default:
        return 0;
    }
}

static void arm_test_1_start_and_names(void) {
    sd_sim_reset();
    CHECK_EQ(sd_ble_start("Repeater1", 654321, 0, 0, 0), 1u, "arm_sd_start");
    CHECK_EQ(g_sd.ble_enable_cnt, 1u, "arm_ble_enable");
    CHECK_EQ(g_sd.svc_add_cnt, 1u, "arm_nus_svc");
    CHECK_EQ(g_sd.char_add_cnt, 2u, "arm_nus_chars");
    CHECK_EQ(g_sd.adv_start_cnt, 1u, "arm_adv_started");
    CHECK_MEM(g_sd.dev_name, "MeshCore-Repeater1", 18, "arm_name_default");
    CHECK_MEM(g_sd.opt_pin, "654321", 6, "arm_pin_654321");
    CHECK_EQ(g_sd.adv_data_len, 21u, "arm_adv_21b");
    CHECK_EQ(g_sd.adv_data[2], 0x06u, "arm_adv_flags");

    /* Custom companion BLE name override */
    strcpy(g_comp_ble_name, "CustomNode");
    sd_ble_update_name("Ignored", 0);
    CHECK_MEM(g_sd.dev_name, "CustomNode", 10, "arm_name_custom");

    /* OTA name ignores custom override */
    sd_ble_update_name("Box", 1);
    CHECK_MEM(g_sd.dev_name, "MeshCore-OTA-Box", 16, "arm_name_ota");
    g_comp_ble_name[0] = 0;

    t_pass("arm_sd_start_nus_gatt_names_and_adv");
}

static void arm_test_2_lesc_pair_bond_and_nus_io(void) {
    sd_sim_reset();
    CHECK_EQ(sd_ble_start("NodeA", 123456, 0, 0, 0), 1u, "arm_t2_start");

    /* 1. CONNECTED (0x10) */
    u8 ev[64];
    memset(ev, 0, sizeof(ev));
    wr_le16(ev + 0, 0x0010); wr_le16(ev + 4, 0x0001);
    ev[8] = 0; /* public */
    ev[9]=0x11; ev[10]=0x22; ev[11]=0x33; ev[12]=0x44; ev[13]=0x55; ev[14]=0x66;
    sd_push_evt(ev, 24);

    /* 2. MTU_REQ (0x55), PHY (0x21), DLE (0x23), SYS_ATTR (0x52), USER_MEM (0x01) */
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0055); wr_le16(ev + 4, 1); sd_push_evt(ev, 12);
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0021); wr_le16(ev + 4, 1); sd_push_evt(ev, 12);
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0023); wr_le16(ev + 4, 1); sd_push_evt(ev, 12);
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0052); wr_le16(ev + 4, 1); sd_push_evt(ev, 12);
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0001); wr_le16(ev + 4, 1); sd_push_evt(ev, 12);

    /* 3. SEC_PARAMS_REQ (0x13) + PASSKEY_DISPLAY (0x15) */
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0013); wr_le16(ev + 4, 1); sd_push_evt(ev, 16);
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0015); wr_le16(ev + 4, 1);
    memcpy(ev + 8, "123456", 6);
    sd_push_evt(ev, 16);

    sd_ble_poll(1000);
    CHECK_EQ(g_sd.mtu_reply_val, 247u, "arm_mtu_247");
    CHECK_EQ(g_sd.phy_upd_cnt, 1u, "arm_phy_upd");
    CHECK_EQ(g_sd.dlen_upd_cnt, 1u, "arm_dlen_upd");
    CHECK_EQ(g_sd.sys_attr_set_cnt, 1u, "arm_sys_attr");
    CHECK_EQ(g_sd.user_mem_cnt, 1u, "arm_user_mem");
    CHECK_EQ(g_sd.sec_params_cnt, 1u, "arm_sec_params");
    CHECK_EQ(g_sd.last_sec_status, 0u, "arm_sec_params_ok");
    CHECK_EQ(g_ui_ble_pin, 123456u, "arm_ui_pin_123456");
    CHECK_EQ(g_ui_ble_pin_active, 1u, "arm_ui_pin_active");

    /* 4. LESC_DHKEY_REQ (0x18): generate real non-debug peer P-256 keypair and verify ECDH! */
    static const u8 peer_priv_be[32] = {
        0x52,0x9A,0xA0,0x67,0x0D,0x72,0xCD,0x64,0x97,0x50,0x2E,0xD4,0x73,0x50,0x2B,0x03,
        0x7E,0x88,0x03,0xB5,0xC6,0x08,0x29,0xA5,0xA3,0xCA,0xA2,0x19,0x50,0x55,0x30,0xBA
    };
    ALIGN4 u8 peer_pub_be[64], peer_pub_le[64], exp_dh_be[32], exp_dh_le[32];
    CHECK_EQ(mc_p256_pubkey(peer_priv_be, peer_pub_be), 1u, "arm_peer_p256_pub");
    for (u32 i = 0; i < 32; i++) {
        peer_pub_le[i]      = peer_pub_be[31 - i];
        peer_pub_le[32 + i] = peer_pub_be[63 - i];
    }
    /* Compute expected DHKey using driver's own generated priv_be */
    CHECK_EQ(mc_p256_ecdh(qemu_sd_get_ble_priv_be(), peer_pub_be, exp_dh_be), 1u, "arm_exp_ecdh");
    for (u32 i = 0; i < 32; i++) exp_dh_le[i] = exp_dh_be[31 - i];

    memset(ev, 0, sizeof(ev));
    wr_le16(ev + 0, 0x0018); wr_le16(ev + 4, 1);
    wr_le32(ev + 8, (u32)(uintptr_t)peer_pub_le);
    sd_push_evt(ev, 16);

    /* Populate sh_own_enc & sh_peer_id as S140 does before AUTH_STATUS */
    u8 *own_enc = qemu_sd_get_sh_own_enc();
    u8 *peer_id = qemu_sd_get_sh_peer_id();
    for (u32 i = 0; i < 16; i++) own_enc[i] = (u8)(0xA0 + i);
    own_enc[16] = 0x3F;
    wr_le16(own_enc + 18, 0x4321); /* ediv */
    for (u32 i = 0; i < 8; i++) own_enc[20 + i] = (u8)(0x50 + i);
    for (u32 i = 0; i < 16; i++) peer_id[i] = (u8)(0xC0 + i); /* IRK */
    peer_id[16] = 0x00;
    peer_id[17]=0x11; peer_id[18]=0x22; peer_id[19]=0x33; peer_id[20]=0x44; peer_id[21]=0x55; peer_id[22]=0x66;

    /* 5. AUTH_STATUS (0x19: status=0, bonded=0x04, lv4=0x08, kdist_peer=0x02) + CONN_SEC_UPDATE (0x1A: sm1/lv4=0x41) */
    memset(ev, 0, sizeof(ev));
    wr_le16(ev + 0, 0x0019); wr_le16(ev + 4, 1);
    ev[8] = 0x00; ev[9] = 0x04; ev[10] = 0x08; ev[13] = 0x02;
    sd_push_evt(ev, 16);

    memset(ev, 0, sizeof(ev));
    wr_le16(ev + 0, 0x001A); wr_le16(ev + 4, 1);
    ev[8] = 0x41; /* sm=1, lv=4 */
    sd_push_evt(ev, 12);

    sd_ble_poll(1200);
    CHECK_EQ(g_sd.dhkey_reply_cnt, 1u, "arm_dhkey_replied");
    CHECK_MEM(g_sd.dhkey_reply, exp_dh_le, 32, "arm_dhkey_exact_match");
    CHECK_EQ(g_ui_ble_pin_active, 0u, "arm_pin_cleared_after_auth");
    CHECK_EQ(sd_ble_is_connected(), 1u, "arm_connected_after_auth");
    CHECK_EQ(g_sd.conn_param_upd_cnt, 1u, "arm_fast_conn_params");

    /* Verify 50-byte MCRS bond exported dirty! */
    const u8 *bptr = 0;
    u32 blen = sd_ble_take_bonds_dirty(&bptr);
    CHECK_EQ(blen, 50u, "arm_bond_dirty_50b");
    CHECK(bptr != 0, "arm_bond_ptr");
    CHECK_MEM(bptr + 23, own_enc, 16, "arm_bond_ltk_match");
    CHECK_EQ(sd_ble_take_bonds_dirty(&bptr), 0u, "arm_bond_clean_after_take");

    /* 6. NUS RX via WriteNoRsp (0x50) and WriteReq (0x51) + OTA 0xF0 fast-conn trigger */
    memset(ev, 0, sizeof(ev));
    wr_le16(ev + 0, 0x0050); wr_le16(ev + 4, 1); wr_le16(ev + 6, 0x0012);
    wr_le16(ev + 16, 4); memcpy(ev + 18, "PING", 4);
    sd_push_evt(ev, 24);

    memset(ev, 0, sizeof(ev));
    wr_le16(ev + 0, 0x0051); wr_le16(ev + 4, 1);
    ev[6] = 2; /* WRITE */ wr_le16(ev + 8, 0x0012); ev[14] = 1; /* WRITE_REQ */
    wr_le16(ev + 16, 0); wr_le16(ev + 18, 3);
    ev[20] = 0xF0; ev[21] = 0x01; ev[22] = 0x02; /* OTA BEGIN */
    sd_push_evt(ev, 24);

    sd_ble_poll(1300);
    CHECK_EQ(g_sd.rw_auth_cnt, 1u, "arm_rw_auth_replied");
    CHECK_EQ(g_sd.rw_auth_status, 0u, "arm_rw_auth_ok");
    CHECK_EQ(g_sd.conn_param_upd_cnt, 2u, "arm_ota_fast_conn_upd");

    u8 rx[32];
    CHECK_EQ(sd_ble_recv_frame(rx, sizeof(rx)), 4u, "arm_rx1_len");
    CHECK_MEM(rx, "PING", 4, "arm_rx1_data");
    CHECK_EQ(sd_ble_recv_frame(rx, sizeof(rx)), 3u, "arm_rx2_len");
    CHECK_EQ(rx[0], 0xF0u, "arm_rx2_ota");
    CHECK_EQ(sd_ble_recv_frame(rx, sizeof(rx)), 0u, "arm_rx_empty");

    /* 7. NUS TX + NRF_ERROR_RESOURCES backpressure + SYS_ATTR_MISSING auto-recovery */
    g_sd.hvx_fail_mode = 1; /* queue busy */
    CHECK_EQ(sd_ble_send_frame((const u8 *)"HELLO", 5), 1u, "arm_tx_queued_busy");
    CHECK_EQ(g_sd.hvx_cnt, 0u, "arm_tx_deferred_on_busy");
    g_sd.hvx_fail_mode = 2; /* first try -> 0x3401 SYS_ATTR_MISSING, auto-sets & retries! */
    sd_ble_poll(1400);
    CHECK_EQ(g_sd.sys_attr_set_cnt, 2u, "arm_sys_attr_auto_recovered");
    CHECK_EQ(g_sd.hvx_cnt, 1u, "arm_tx_sent_after_recover");
    CHECK_EQ(g_sd.last_hvx_len, 5u, "arm_tx_len");
    CHECK_MEM(g_sd.last_hvx, "HELLO", 5, "arm_tx_data");

    /* 8. DISCONNECTED (0x11) -> auto re-advertise + SEC_INFO_REQ bonded reconnect! */
    u32 adv_before = g_sd.adv_start_cnt;
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0011); wr_le16(ev + 4, 1); sd_push_evt(ev, 12);
    sd_ble_poll(1500);
    CHECK_EQ(sd_ble_is_connected(), 0u, "arm_disconnected");
    CHECK_EQ(g_sd.adv_start_cnt, adv_before + 1, "arm_auto_readv");

    /* Reconnect & verify LESC SEC_INFO_REQ finds stored bond LTK! */
    memset(ev, 0, sizeof(ev));
    wr_le16(ev + 0, 0x0014); wr_le16(ev + 4, 2);
    ev[8] = 0x00;
    ev[9]=0x11; ev[10]=0x22; ev[11]=0x33; ev[12]=0x44; ev[13]=0x55; ev[14]=0x66;
    sd_push_evt(ev, 28);
    sd_ble_poll(1600);
    CHECK_EQ(g_sd.sec_info_cnt, 1u, "arm_sec_info_replied");
    CHECK_EQ(g_sd.sec_info_has_key, 1u, "arm_sec_info_found_bond");
    CHECK_MEM(g_sd.sec_info_ltk, own_enc, 16, "arm_sec_info_ltk_exact");

    t_pass("arm_sd_lesc_ecdh_bond_nus_io_backpressure_and_readv");
}

static void arm_test_3_lockout_and_stop(void) {
    sd_sim_reset();
    CHECK_EQ(sd_ble_start("LockTest", 123456, 0, 0, 0), 1u, "arm_t3_start");

    u8 ev[24];
    /* 3 failed pairing attempts trigger 60s lockout on the 4th */
    for (u32 i = 0; i < 3; i++) {
        memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0013); wr_le16(ev + 4, 1);
        sd_push_evt(ev, 16);
        /* AUTH_STATUS fail (status=0x85) */
        memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0019); wr_le16(ev + 4, 1); ev[8] = 0x85;
        sd_push_evt(ev, 16);
        sd_ble_poll(10000 + i * 100);
        CHECK_EQ(g_sd.last_sec_status, 0u, "arm_free_attempt_allowed");
    }

    /* 4th attempt within 60s MUST be rejected with 0x85 + disconnect! */
    u32 disc_before = g_sd.disconnect_cnt;
    memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0013); wr_le16(ev + 4, 1);
    sd_push_evt(ev, 16);
    sd_ble_poll(10500);
    CHECK_EQ(g_sd.last_sec_status, 0x85u, "arm_4th_attempt_locked_out");
    CHECK_EQ(g_sd.disconnect_cnt, disc_before + 1, "arm_lockout_disconnects");

    /* sd_ble_stop tears down cleanly */
    sd_ble_stop();
    t_pass("arm_sd_lockout_backoff_and_stop");
}

/* ============================================================================
 * ARCH_RV32: ESP32-C6 BLE 5.3 Host Bridge Simulator & Tests
 * ============================================================================ */
#elif defined(ARCH_RV32)

extern u32  hal_ble_start(const char *node_name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void hal_ble_stop(void);
extern void hal_ble_poll(u32 now_ms);
extern u32  hal_ble_recv_frame(u8 *out_buf, u32 max_len);
extern u32  hal_ble_send_frame(const u8 *buf, u32 len);
extern u32  hal_ble_tx_has_room(void);
extern u32  hal_ble_is_connected(void);
extern void hal_ble_set_pin(u32 pin);
extern void hal_ble_update_name(const char *node_name, u32 is_ota);
extern u32  hal_ble_take_bonds_dirty(const u8 **out_ptr);
extern void hal_ble_diag(u32 *out4);
extern void _c6_host_on_l2cap_frag(u32 llid, const u8 *data, u32 len);

/* Shared LL/BB globals expected by ble_c6_host.inc */
u32 g_c6_ble_up = 0;
u32 g_c6_ll_conn_pend_evt = 0;
u32 g_c6_ll_enc_pend_evt = 0;
u32 g_c6_ll_disc_pend = 0;
u32 g_c6_ll_irq_cnt = 0;
u32 g_c6_ll_adv_cnt = 0;
u32 g_c6_ll_rx_cnt = 0;
u32 g_c6_ll_state = 0;
u32 g_c6_ll_ce_cnt = 0;
u32 g_c6_ll_last_st0 = 0;
u8  g_c6_ll_peer_addr[8] = { 0 };
char g_comp_ble_name[32] = { 0 };
u32 g_ui_ble_pin = 0;
u32 g_ui_ble_pin_active = 0;

static struct {
    u32 hw_init_cnt;
    u32 hw_deinit_cnt;
    u32 ll_init_cnt;
    u32 ll_stop_cnt;
    u32 adv_cnt;
    u32 connected;
    u32 tx_free;
    u32 ltk_set_cnt;
    u32 ltk_valid;
    u8  ltk[16];
    u8  adv_data[32];
    u32 adv_len;
    u8  srsp_data[32];
    u32 srsp_len;
    /* Reassembled L2CAP TX log */
    u8  tx_l2cap[280];
    u32 tx_l2cap_len;
    u32 tx_pdu_cnt;
} g_c6;

static void c6_sim_reset(void) {
    memset(&g_c6, 0, sizeof(g_c6));
    g_c6_ble_up = 0;
    g_c6_ll_conn_pend_evt = 0;
    g_c6_ll_enc_pend_evt = 0;
    g_c6_ll_disc_pend = 0;
    memset(g_c6_ll_peer_addr, 0, sizeof(g_c6_ll_peer_addr));
    g_comp_ble_name[0] = 0;
    g_c6.tx_free = 8;
}

void hal_wifi_read_mac(u8 *mac6) {
    mac6[0]=0xAA; mac6[1]=0xBB; mac6[2]=0xCC; mac6[3]=0xDD; mac6[4]=0xEE; mac6[5]=0x01;
}
void hal_rng_fill(u8 *dst, u32 len) {
    static u32 s = 0x2468ACE1u;
    for (u32 i = 0; i < len; i++) { s = s * 1664525u + 1013904223u; dst[i] = (u8)(s >> 24); }
}
u32  c6_ble_hw_init(void)   { g_c6.hw_init_cnt++; g_c6_ble_up = 1; return 0; }
void c6_ble_hw_deinit(void) { g_c6.hw_deinit_cnt++; g_c6_ble_up = 0; }
void c6_ll_init(const u8 *bdaddr) { (void)bdaddr; g_c6.ll_init_cnt++; }
void c6_ll_stop(void) { g_c6.ll_stop_cnt++; g_c6.connected = 0; }
void c6_ll_start_adv(const u8 *adv, u32 alen, const u8 *srsp, u32 slen) {
    g_c6.adv_cnt++;
    if (adv && alen <= sizeof(g_c6.adv_data)) { memcpy(g_c6.adv_data, adv, alen); g_c6.adv_len = alen; }
    if (srsp && slen <= sizeof(g_c6.srsp_data)) { memcpy(g_c6.srsp_data, srsp, slen); g_c6.srsp_len = slen; }
}
void c6_ll_poll(u32 now_ms) { (void)now_ms; }
u32  c6_ll_is_connected(void) { return g_c6.connected; }
u32  c6_ll_tx_free_slots(void) { return g_c6.tx_free; }
void c6_ll_set_ltk(const u8 *ltk16, u32 valid) {
    g_c6.ltk_set_cnt++;
    g_c6.ltk_valid = valid;
    if (ltk16 && valid) memcpy(g_c6.ltk, ltk16, 16);
}
u32  c6_ll_tx_l2cap_pdu(u32 llid, const u8 *data, u32 len) {
    if (g_c6.tx_free == 0) return 0;
    if (llid == 2) g_c6.tx_l2cap_len = 0;
    if (g_c6.tx_l2cap_len + len <= sizeof(g_c6.tx_l2cap)) {
        memcpy(g_c6.tx_l2cap + g_c6.tx_l2cap_len, data, len);
        g_c6.tx_l2cap_len += len;
    }
    g_c6.tx_pdu_cnt++;
    return 1;
}

static void c6_inject_att(const u8 *att, u32 att_len, int split_frags) {
    u8 sdu[264];
    wr_le16(sdu + 0, (u16)att_len);
    wr_le16(sdu + 2, 0x0004); /* CID = ATT */
    memcpy(sdu + 4, att, att_len);
    u32 total = 4 + att_len;
    if (!split_frags || total <= 10) {
        _c6_host_on_l2cap_frag(2, sdu, total);
    } else {
        /* Exercise multi-fragment L2CAP reassembly! */
        _c6_host_on_l2cap_frag(2, sdu, 10);
        _c6_host_on_l2cap_frag(1, sdu + 10, total - 10);
    }
}

static void rv32_test_1_start_names_and_bonds(void) {
    c6_sim_reset();
    /* Build 1 50-byte MCRS bond for public addr 11:22:33:44:55:66 */
    u8 bond[50];
    memset(bond, 0, sizeof(bond));
    bond[0] = 0; /* public */
    bond[1]=0x11; bond[2]=0x22; bond[3]=0x33; bond[4]=0x44; bond[5]=0x55; bond[6]=0x66;
    for (u32 i = 0; i < 16; i++) bond[23 + i] = (u8)(0xB0 + i); /* LTK */

    CHECK_EQ(hal_ble_start("XiaoC6", 123456, bond, 50, 0), 1u, "c6_start");
    CHECK_EQ(g_c6.hw_init_cnt, 1u, "c6_hw_init");
    CHECK_EQ(g_c6.adv_cnt, 1u, "c6_adv_started");
    CHECK_MEM(g_c6.srsp_data + 2, "MeshCore-XiaoC6", 15, "c6_srsp_name");

    /* Connect with bonded peer -> hal_ble_poll must match bond & preload LTK! */
    g_c6.connected = 1;
    g_c6_ll_peer_addr[0]=0x11; g_c6_ll_peer_addr[1]=0x22; g_c6_ll_peer_addr[2]=0x33;
    g_c6_ll_peer_addr[3]=0x44; g_c6_ll_peer_addr[4]=0x55; g_c6_ll_peer_addr[5]=0x66;
    g_c6_ll_peer_addr[6]=0;
    g_c6_ll_conn_pend_evt = 1;
    hal_ble_poll(100);
    CHECK_EQ(hal_ble_is_connected(), 1u, "c6_is_conn");
    CHECK_EQ(g_c6.ltk_valid, 1u, "c6_bond_ltk_preloaded");
    CHECK_MEM(g_c6.ltk, bond + 23, 16, "c6_bond_ltk_exact");

    /* Encryption active unlocks ATT NUS */
    g_c6_ll_enc_pend_evt = 1;
    hal_ble_poll(150);

    t_pass("rv32_c6_start_srsp_bond_import_and_ltk_preload");
}

static void rv32_test_2_l2cap_frag_att_nus_io_and_readv(void) {
    /* MTU exchange (0x02, client MTU=247) */
    const u8 mtu_req[3] = { 0x02, 247, 0 };
    c6_inject_att(mtu_req, 3, 0);
    CHECK(g_c6.tx_l2cap_len >= 7, "c6_mtu_rsp_sent");
    CHECK_EQ(g_c6.tx_l2cap[4], 0x03u, "c6_mtu_rsp_op");

    /* Enable NUS TX CCCD (handle 0x000C = 0x0001) */
    const u8 cccd_wr[5] = { 0x12, 0x0C, 0x00, 0x01, 0x00 };
    c6_inject_att(cccd_wr, 5, 0);
    CHECK_EQ(g_c6.tx_l2cap[4], 0x13u, "c6_cccd_write_rsp");

    /* Multi-fragment NUS RX Write Command (handle 0x0009) with 40-byte payload */
    u8 rx_att[43];
    rx_att[0] = 0x52; rx_att[1] = 0x09; rx_att[2] = 0x00;
    for (u32 i = 0; i < 40; i++) rx_att[3 + i] = (u8)(0x30 + i);
    c6_inject_att(rx_att, 43, 1); /* split across 2 LL PDUs */

    u8 got[64];
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 40u, "c6_rx_40b_reassembled");
    CHECK_MEM(got, rx_att + 3, 40, "c6_rx_40b_exact");
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 0u, "c6_rx_drained");

    /* NUS TX with LL backpressure (tx_free=0 -> deferred, then drained in multiple 27B PDUs!) */
    u8 tx_frame[40];
    for (u32 i = 0; i < 40; i++) tx_frame[i] = (u8)(0x80 + i);
    g_c6.tx_free = 0;
    g_c6.tx_pdu_cnt = 0;
    CHECK_EQ(hal_ble_send_frame(tx_frame, 40), 1u, "c6_tx_queued");
    hal_ble_poll(200);
    CHECK_EQ(g_c6.tx_pdu_cnt, 0u, "c6_tx_backpressure_held");

    g_c6.tx_free = 8;
    hal_ble_poll(250);
    CHECK(g_c6.tx_pdu_cnt >= 2, "c6_tx_segmented_pdus");
    CHECK_EQ(g_c6.tx_l2cap[4], 0x1Bu, "c6_tx_att_notify");
    CHECK_MEM(g_c6.tx_l2cap + 7, tx_frame, 40, "c6_tx_40b_exact");

    /* Disconnect -> restarts advertising automatically */
    u32 adv_before = g_c6.adv_cnt;
    g_c6.connected = 0;
    g_c6_ll_disc_pend = 1;
    hal_ble_poll(300);
    CHECK_EQ(g_c6.adv_cnt, adv_before + 1, "c6_disc_auto_readv");

    /* Stop cleans up controller & hardware */
    hal_ble_stop();
    CHECK_EQ(g_c6.ll_stop_cnt, 1u, "c6_ll_stopped");
    CHECK_EQ(g_c6.hw_deinit_cnt, 1u, "c6_hw_deinited");

    t_pass("rv32_c6_l2cap_frag_nus_io_backpressure_and_readv");
}

/* ============================================================================
 * ARCH_XTENSA: ESP32-S3 BLE 5.0 HCI/L2CAP Bridge Simulator & Tests
 * ============================================================================ */
#elif defined(ARCH_XTENSA)

extern u32  hal_ble_start(const char *node_name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void hal_ble_stop(void);
extern void hal_ble_poll(u32 now_ms);
extern u32  hal_ble_recv_frame(u8 *out_buf, u32 max_len);
extern u32  hal_ble_send_frame(const u8 *buf, u32 len);
extern u32  hal_ble_tx_has_room(void);
extern u32  hal_ble_is_connected(void);
extern void hal_ble_set_pin(u32 pin);
extern void hal_ble_update_name(const char *node_name, u32 is_ota);
extern u32  hal_ble_take_bonds_dirty(const u8 **out_ptr);
extern void hal_ble_diag(u32 *out4);
extern void s3_hci_on_rx_from_ctrl(const u8 *data, u32 len);
extern u32 hal_s3_ble_rearm_idle(void);
extern u32 hal_s3_ble_link_info(void);
extern volatile u32 g_s3_supervision_ms;
extern volatile u32 g_s3_phase_stats[8];
extern u32 hal_s3_ble_snapshot_bonds(const u8 **out_ptr, u32 *dirty);
extern void hal_s3_ble_mark_bonds_dirty(void);

/* Shared ROM/BB globals referenced by ble_s3_hci.inc */
u32 g_s3_ble_running = 0;
u32 g_s3_ble_adv_active = 0;
u32 g_s3_coex_bt_boost_ms = 0;
u32 g_s3_llc_enc_state = 0;
u32 g_s3_ble_sched_pend = 0;
u32 g_s3_ble_diag_stage = 0;
u32 g_xt_irq_cnt = 0;
u8  g_s3_ble_bdaddr[8] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0, 0 };
u32 g_esp_sim_flash_ptr = 0;
char g_comp_ble_name[32] = { 0 };

static struct {
    u32 ctrl_start_cnt;
    u32 ctrl_stop_cnt;
    u32 ctrl_poll_cnt;
    u32 adv_start_cnt;
    u32 adv_failures;
    u32 adv_stop_cnt;
    u8  adv_data[32];
    u32 adv_len;
    u8  srsp_data[32];
    u32 srsp_len;
    /* Captured HCI CMD & ACL TX */
    u32 hci_cmd_cnt;
    u16 last_cmd_op;
    u8  last_cmd_pkt[40];
    u32 last_cmd_len;
    u32 acl_frag_cnt;
    u8  acl_l2cap[280];
    u32 acl_l2cap_len;
} g_s3;

static void s3_sim_reset(void) {
    memset(&g_s3, 0, sizeof(g_s3));
    g_s3_ble_running = 0;
    g_s3_ble_adv_active = 0;
    g_s3_coex_bt_boost_ms = 0;
    g_s3_llc_enc_state = 0;
    g_comp_ble_name[0] = 0;
}

u32  s3_osi_rand(void) { static u32 s = 0xCAFEBABEu; s = s * 1664525u + 1013904223u; return s; }
u32  s3_ble_ctrl_start(void) { g_s3.ctrl_start_cnt++; g_s3_ble_running = 1; return 0; }
void s3_ble_ctrl_stop(void)  { g_s3.ctrl_stop_cnt++;  g_s3_ble_running = 0; }
void s3_ble_ctrl_poll(void)  { g_s3.ctrl_poll_cnt++; }
u32  s3_ble_ctrl_start_adv(const u8 *adv, u32 alen, const u8 *srsp, u32 slen) {
    g_s3.adv_start_cnt++;
    if (g_s3.adv_failures) {
        g_s3.adv_failures--;
        g_s3_ble_adv_active = 0;
        return 0x0Cu;
    }
    g_s3_ble_adv_active = 1;
    if (adv && alen <= sizeof(g_s3.adv_data)) { memcpy(g_s3.adv_data, adv, alen); g_s3.adv_len = alen; }
    if (srsp && slen <= sizeof(g_s3.srsp_data)) { memcpy(g_s3.srsp_data, srsp, slen); g_s3.srsp_len = slen; }
    return 0;
}
void s3_ble_ctrl_stop_adv(void) { g_s3.adv_stop_cnt++; g_s3_ble_adv_active = 0; }
u32  s3_ble_ctrl_send_hci(const u8 *pkt, u32 len) {
    if (len < 4) return 1;
    if (pkt[0] == 0x01) { /* HCI Command */
        g_s3.hci_cmd_cnt++;
        g_s3.last_cmd_op = rd_le16(pkt + 1);
        u32 n = len < sizeof(g_s3.last_cmd_pkt) ? len : sizeof(g_s3.last_cmd_pkt);
        memcpy(g_s3.last_cmd_pkt, pkt, n);
        g_s3.last_cmd_len = n;
        return 0;
    }
    if (pkt[0] == 0x02 && len >= 5) { /* HCI ACL Data */
        u8 pb = (pkt[2] >> 4) & 3;
        u16 dlen = rd_le16(pkt + 3);
        if (pb == 0 || pb == 2) g_s3.acl_l2cap_len = 0;
        if (g_s3.acl_l2cap_len + dlen <= sizeof(g_s3.acl_l2cap)) {
            memcpy(g_s3.acl_l2cap + g_s3.acl_l2cap_len, pkt + 5, dlen);
            g_s3.acl_l2cap_len += dlen;
        }
        g_s3.acl_frag_cnt++;
        return 0;
    }
    return 0;
}

static void s3_inject_acl_att(u16 handle, const u8 *att, u32 att_len, int split_frags) {
    u8 sdu[264];
    wr_le16(sdu + 0, (u16)att_len);
    wr_le16(sdu + 2, 0x0004);
    memcpy(sdu + 4, att, att_len);
    u32 total = 4 + att_len;
    u8 acl[128];
    if (!split_frags || total <= 12) {
        acl[0] = 0x02;
        wr_le16(acl + 1, (u16)(handle | (2u << 12))); /* PB=2 (start) */
        wr_le16(acl + 3, (u16)total);
        memcpy(acl + 5, sdu, total);
        s3_hci_on_rx_from_ctrl(acl, 5 + total);
    } else {
        acl[0] = 0x02;
        wr_le16(acl + 1, (u16)(handle | (2u << 12)));
        wr_le16(acl + 3, 12);
        memcpy(acl + 5, sdu, 12);
        s3_hci_on_rx_from_ctrl(acl, 17);

        acl[0] = 0x02;
        wr_le16(acl + 1, (u16)(handle | (1u << 12))); /* PB=1 (continuation) */
        wr_le16(acl + 3, (u16)(total - 12));
        memcpy(acl + 5, sdu + 12, total - 12);
        s3_hci_on_rx_from_ctrl(acl, 5 + (total - 12));
    }
}

extern void s3_bt_track_rfpll(void);
extern u32 g_s3_rf_ref_cap, g_s3_rf_cal_cnt, g_s3_rf_track_timeouts;
u32 mock_rf_ctrl, mock_rf_read, mock_rf_write;
static u32 rf_polls, rf_lock_after, rf_cap, rf_fixed, rf_masks, rf_restores;
void s3_osi_int_disable(void) { rf_masks++; }
void s3_osi_int_restore(void) { rf_restores++; }
void mock_rf_delay(u32 us) { (void)us; }
u32 mock_rf_i2crd(u32 dev, u32 host, u32 reg) {
    (void)dev; (void)host; (void)reg;
    return rf_cap & 255u;
}
static void rf_write(u32 dev, u32 host, u32 reg, u32 val) {
    (void)dev; (void)host; (void)reg; (void)val;
}
static void rf_mask(u32 dev, u32 host, u32 reg, u32 hi, u32 lo, u32 val) {
    (void)host;
    if (dev == 98u && reg == 11u && hi == 6u && lo == 6u) rf_fixed = val;
}
static u32 rf_read_mask(u32 dev, u32 host, u32 reg, u32 hi, u32 lo) {
    (void)dev; (void)host; (void)reg; (void)lo;
    if (hi == 1u) return ++rf_polls >= rf_lock_after;
    return rf_cap >> 8u;
}
static const void *const rf_phy[] = {
    [0x190 / 4] = rf_write, [0x194 / 4] = rf_read_mask, [0x198 / 4] = rf_mask
};
const void *g_s3_phy_funs = rf_phy;

extern u32 s3_ble_phase_budget(u32 ble, u32 boost, u32 connected);
static u32 test_idle_sta, idle_checks;
u32 mc_wifi_rt_idle_for_ble(void) {
    ++idle_checks;
    return test_idle_sta;
}
static void xtensa_test_idle_station_budget(void) {
    for (u32 idle = 0u; idle <= 1u; ++idle) {
        test_idle_sta = idle;
        for (u32 bt = 0u; bt <= 1u; ++bt) {
            idle_checks = 0u;
            CHECK_EQ(s3_ble_phase_budget(bt,0u,0u),bt ? 47u : 32u,"preserve advertising budget");
            CHECK_EQ(s3_ble_phase_budget(bt,1u,0u),bt ? 160u : 25u,"discovery boost before link");
            CHECK_EQ(s3_ble_phase_budget(bt,1u,1u),bt ? 160u : 25u,"discovery boost after link");
            CHECK_EQ(idle_checks,0u,"no STA query on advertising or discovery");
            CHECK_EQ(s3_ble_phase_budget(bt,0u,1u),
                     idle ? (bt ? 67u : 12u) : (bt ? 47u : 32u),"use idle STA grant only with link");
            CHECK_EQ(idle_checks,1u,"reevaluate network demand");
        }
    }
    test_idle_sta = 0u;
    t_pass("S3 connected BLE budget follows idle STA and preserves discovery");
}

static void xtensa_test_rfpll_timeout(void) {
    mock_rf_ctrl = 0x41000000u;
    mock_rf_read = 0x8040u;
    mock_rf_write = 0xdeadbeefu;
    g_s3_rf_ref_cap = 256u;
    g_s3_rf_cal_cnt = 0u;
    g_s3_rf_track_timeouts = 0u;
    rf_cap = 19u;
    rf_lock_after = 51u;   /* no lock before timeout */
    s3_bt_track_rfpll();
    CHECK_EQ(rf_polls, 50u, "RFPLL: lock wait is bounded");
    CHECK_EQ(g_s3_rf_ref_cap, 256u, "RFPLL: timeout preserves last good reference");
    CHECK_EQ(mock_rf_write, 0xdeadbeefu, "RFPLL: no LUT write after timeout");
    CHECK_EQ(g_s3_rf_cal_cnt, 0u, "RFPLL: no invalid adjustment");
    CHECK_EQ(g_s3_rf_track_timeouts, 1u, "RFPLL: counted exactly one failed sample");
    CHECK_EQ(rf_fixed, 1u, "RFPLL: fixed-cap mode restored");
    CHECK_EQ(mock_rf_ctrl, 0x41000000u, "RFPLL: hopping re-enabled");
    CHECK_EQ(rf_masks, 1u, "RFPLL: IRQ masked once");
    CHECK_EQ(rf_restores, 1u, "RFPLL: IRQ unmasked on error");

    rf_lock_after = 50u;   /* last permitted read is valid */
    rf_polls = 0u;
    rf_cap = 257u;
    s3_bt_track_rfpll();
    CHECK_EQ(rf_polls, 50u, "RFPLL: lock at boundary");
    CHECK_EQ(g_s3_rf_ref_cap, 257u, "RFPLL: next valid 9-bit measurement applied");
    CHECK_EQ(g_s3_rf_cal_cnt, 1u, "RFPLL: normal drift still adjusts LUT");
    CHECK_EQ(mock_rf_write, 0x8041u, "RFPLL: drift measured from last good value");
    CHECK_EQ(g_s3_rf_track_timeouts, 1u, "RFPLL: no spurious timeout");
    CHECK_EQ(rf_restores, 2u, "RFPLL: IRQ restored after adjustment");
    t_pass("xtensa_rfpll_thermal_timeout");
}

static void xtensa_test_1_start_conn_ltk_and_enc(void) {
    s3_sim_reset();
    u8 bond[50];
    memset(bond, 0, sizeof(bond));
    bond[0] = 0; /* public */
    bond[1]=0x21; bond[2]=0x32; bond[3]=0x43; bond[4]=0x54; bond[5]=0x65; bond[6]=0x76;
    for (u32 i = 0; i < 16; i++) bond[23 + i] = (u8)(0xD0 + i); /* LTK */

    CHECK_EQ(hal_ble_start("HeltecV4", 123456, bond, 50, 0), 1u, "s3_start");
    CHECK_EQ(g_s3.ctrl_start_cnt, 1u, "s3_ctrl_started");
    CHECK_EQ(g_s3.adv_start_cnt, 1u, "s3_adv_started");
    CHECK_MEM(g_s3.srsp_data + 2, "MeshCore-HeltecV4", 17, "s3_srsp_name");

    /* Inject HCI LE Connection Complete (0x04 0x3E len sub=0x01 status=0 handle=0x0040 ...) */
    u8 evt[24];
    memset(evt, 0, sizeof(evt));
    evt[0] = 0x04; evt[1] = 0x3E; evt[2] = 19; evt[3] = 0x01; evt[4] = 0x00;
    wr_le16(evt + 5, 0x0040);
    evt[7] = 0x01; /* slave */
    evt[8] = 0x00; /* peer public */
    memcpy(evt + 9, bond + 1, 6);
    s3_hci_on_rx_from_ctrl(evt, 22);
    CHECK_EQ(hal_ble_is_connected(), 1u, "s3_connected");

    /* Inject LE Long Term Key Request (subevt 0x05) -> must reply 0x201A with exact bonded LTK! */
    memset(evt, 0, sizeof(evt));
    evt[0] = 0x04; evt[1] = 0x3E; evt[2] = 13; evt[3] = 0x05;
    wr_le16(evt + 4, 0x0040);
    s3_hci_on_rx_from_ctrl(evt, 16);
    CHECK_EQ(g_s3.last_cmd_op, 0x201Au, "s3_ltk_req_reply_op");
    CHECK_EQ(g_s3.last_cmd_len, 22u, "s3_ltk_req_reply_len");
    CHECK_MEM(g_s3.last_cmd_pkt + 6, bond + 23, 16, "s3_ltk_exact_match");

    /* Inject HCI Encryption Change (0x04 0x08 len status=0 handle=0x0040 enc=1) */
    memset(evt, 0, sizeof(evt));
    evt[0] = 0x04; evt[1] = 0x08; evt[2] = 4; evt[3] = 0x00;
    wr_le16(evt + 4, 0x0040); evt[6] = 0x01;
    s3_hci_on_rx_from_ctrl(evt, 7);

    /* Inject LE Remote Conn Param Req (subevt 0x06) -> must accept via 0x2020 */
    memset(evt, 0, sizeof(evt));
    evt[0] = 0x04; evt[1] = 0x3E; evt[2] = 11; evt[3] = 0x06;
    wr_le16(evt + 4, 0x0040);
    wr_le16(evt + 6, 6); wr_le16(evt + 8, 12); wr_le16(evt + 10, 0); wr_le16(evt + 12, 500);
    s3_hci_on_rx_from_ctrl(evt, 14);
    CHECK_EQ(g_s3.last_cmd_op, 0x2020u, "s3_conn_param_reply_2020");

    t_pass("xtensa_s3_start_conn_bonded_ltk_reply_and_enc");
}

static void xtensa_test_2_acl_frag_nus_io_disc_and_stop(void) {
    /* MTU exchange (0x02, 247) */
    const u8 mtu_req[3] = { 0x02, 247, 0 };
    s3_inject_acl_att(0x0040, mtu_req, 3, 0);
    CHECK(g_s3.acl_l2cap_len >= 7, "s3_mtu_rsp_sent");
    CHECK_EQ(g_s3.acl_l2cap[4], 0x03u, "s3_mtu_rsp_op");

    /* Enable NUS TX CCCD (handle 0x000C = 0x0001) */
    const u8 cccd_wr[5] = { 0x12, 0x0C, 0x00, 0x01, 0x00 };
    s3_inject_acl_att(0x0040, cccd_wr, 5, 0);
    CHECK_EQ(g_s3.acl_l2cap[4], 0x13u, "s3_cccd_rsp");

    /* Multi-fragment NUS RX Write Command (handle 0x0009), 40-byte payload */
    u8 rx_att[43];
    rx_att[0] = 0x52; rx_att[1] = 0x09; rx_att[2] = 0x00;
    for (u32 i = 0; i < 40; i++) rx_att[3 + i] = (u8)(0x41 + (i & 15));
    s3_inject_acl_att(0x0040, rx_att, 43, 1);

    u8 got[64];
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 40u, "s3_rx_40b_reassembled");
    CHECK_MEM(got, rx_att + 3, 40, "s3_rx_40b_exact");
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 0u, "s3_rx_drained");

    /* NUS TX 40-byte frame -> segments into 27-byte ACL fragments! */
    u8 tx_frame[40];
    for (u32 i = 0; i < 40; i++) tx_frame[i] = (u8)(0x90 + i);
    g_s3.acl_frag_cnt = 0;
    CHECK_EQ(hal_ble_send_frame(tx_frame, 40), 1u, "s3_tx_queued");
    hal_ble_poll(500);
    CHECK(g_s3.acl_frag_cnt >= 2, "s3_tx_acl_segmented");
    CHECK_EQ(g_s3.acl_l2cap[4], 0x1Bu, "s3_tx_att_notify");
    CHECK_MEM(g_s3.acl_l2cap + 7, tx_frame, 40, "s3_tx_40b_exact");

    /* Number of Completed Packets (0x13) replenishes credits */
    const u8 num_cmp[8] = { 0x04, 0x13, 5, 1, 0x40, 0x00, 2, 0 };
    s3_hci_on_rx_from_ctrl(num_cmp, 8);

    /* Disconnection Complete (0x05, reason=0x13) -> auto restarts advertising on hal_ble_poll */
    u32 adv_before = g_s3.adv_start_cnt;
    const u8 disc[7] = { 0x04, 0x05, 4, 0x00, 0x40, 0x00, 0x13 };
    s3_hci_on_rx_from_ctrl(disc, 7);
    CHECK_EQ(hal_ble_is_connected(), 0u, "s3_disconnected");
    hal_ble_poll(600);
    CHECK_EQ(g_s3.adv_start_cnt, adv_before + 1, "s3_auto_readv");

    /* Reconnect with unknown peer -> LTK Request must send Negative Reply (0x201B) */
    u8 evt[24];
    memset(evt, 0, sizeof(evt));
    evt[0] = 0x04; evt[1] = 0x3E; evt[2] = 19; evt[3] = 0x01; evt[4] = 0x00;
    wr_le16(evt + 5, 0x0041); evt[7] = 0x01; evt[8] = 0x00;
    evt[9]=0x99; evt[10]=0x88; evt[11]=0x77; evt[12]=0x66; evt[13]=0x55; evt[14]=0x44;
    s3_hci_on_rx_from_ctrl(evt, 22);
    memset(evt, 0, sizeof(evt));
    evt[0] = 0x04; evt[1] = 0x3E; evt[2] = 13; evt[3] = 0x05;
    wr_le16(evt + 4, 0x0041);
    s3_hci_on_rx_from_ctrl(evt, 16);
    CHECK_EQ(g_s3.last_cmd_op, 0x201Bu, "s3_unknown_ltk_neg_reply");

    /* hal_ble_stop while connected sends HCI_Disconnect (0x0406) + stops adv + stops ctrl */
    hal_ble_stop();
    CHECK_EQ(g_s3.last_cmd_op, 0x0406u, "s3_stop_sends_hci_disc");
    CHECK_EQ(g_s3.adv_stop_cnt, 1u, "s3_stop_adv");
    CHECK_EQ(g_s3.ctrl_stop_cnt, 1u, "s3_stop_ctrl");

    t_pass("xtensa_s3_acl_frag_nus_io_readv_neg_ltk_and_stop");
}

static void xtensa_test_3_adv_retry(void) {
    const u8 conn[22] = { 0x04, 0x3E, 19, 1, 0, 0x40, 0, 1 };
    const u8 disc[7] = { 0x04, 0x05, 4, 0, 0x40, 0, 0x13 };
    s3_sim_reset();
    g_s3.adv_failures = 2;
    CHECK_EQ(hal_ble_start("HeltecV4", 123456, 0, 0, 0), 0u, "s3_adv_initial_error");
    hal_ble_poll(0xfffffff0u);
    hal_ble_poll(33);
    CHECK_EQ(g_s3.adv_start_cnt, 1u, "s3_adv_wrap_wait");
    hal_ble_poll(34);
    hal_ble_poll(133);
    CHECK_EQ(g_s3.adv_start_cnt, 2u, "s3_adv_initial_backoff");
    hal_ble_poll(134);
    hal_ble_poll(900);
    CHECK_EQ(g_s3.adv_start_cnt, 3u, "s3_adv_no_duplicate");
    CHECK_EQ(g_s3_ble_adv_active, 1u, "s3_adv_recovered");
    CHECK_EQ(g_s3.ctrl_start_cnt, 1u, "s3_adv_ctrl_not_restarted");

    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    g_s3.adv_failures = 1;
    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    hal_ble_poll(1000);
    hal_ble_poll(1049);
    CHECK_EQ(g_s3.adv_start_cnt, 4u, "s3_adv_disc_wait");
    hal_ble_poll(1050);
    CHECK_EQ(g_s3.adv_start_cnt, 5u, "s3_adv_disc_retry");

    g_s3.adv_failures = 1;
    hal_ble_update_name("test", 0);
    hal_ble_poll(1100);
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    hal_ble_poll(1200);
    CHECK_EQ(g_s3.adv_start_cnt, 6u, "s3_adv_cancel_connected");

    g_s3.adv_failures = 10;
    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    hal_ble_poll(1300);
    hal_ble_poll(1350);
    hal_ble_poll(1450);
    hal_ble_poll(1650);
    hal_ble_poll(2050);
    hal_ble_poll(2850);
    hal_ble_poll(5000);
    CHECK_EQ(g_s3.adv_start_cnt, 12u, "s3_adv_bounded");
    hal_ble_update_name("off", 0);
    hal_ble_poll(5100);
    hal_ble_stop();
    hal_ble_poll(6000);
    CHECK_EQ(g_s3.adv_start_cnt, 13u, "s3_adv_cancel_stop");
    t_pass("xtensa_s3_adv_retry");
}

static void xtensa_test_4_adv_lifecycle(void) {
    const u8 conn[22] = { 0x04, 0x3E, 19, 1, 0, 0x40, 0, 1 };
    const u8 failed_conn[5] = { 0x04, 0x3E, 2, 1, 0x3E };
    const u8 bad_disc[7] = { 0x04, 0x05, 4, 0x0C, 0x40, 0, 0x13 };
    const u8 other_disc[7] = { 0x04, 0x05, 4, 0, 0x41, 0, 0x13 };
    const u8 own_disc[7] = { 0x04, 0x05, 4, 0, 0x40, 0, 0x13 };
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("T3S3", 123456, 0, 0, 0), 1u, "lifecycle start");
    g_s3_ble_adv_active = 0u; /* ROM has consumed the advertising activity */
    s3_hci_on_rx_from_ctrl(failed_conn, sizeof(failed_conn));
    hal_ble_poll(1000u);
    CHECK_EQ(g_s3.adv_start_cnt, 2u, "failed connect re-advertises");
    CHECK_EQ(g_s3_ble_adv_active, 1u, "new advertising active");
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    s3_hci_on_rx_from_ctrl(failed_conn, sizeof(failed_conn));
    s3_hci_on_rx_from_ctrl(bad_disc, sizeof(bad_disc));
    s3_hci_on_rx_from_ctrl(other_disc, sizeof(other_disc));
    s3_hci_on_rx_from_ctrl(own_disc, sizeof(own_disc) - 1u);
    hal_ble_poll(1010u);
    CHECK_EQ(hal_ble_is_connected(), 1u, "failed, foreign and truncated events preserve live link");
    CHECK_EQ(g_s3.adv_start_cnt, 2u, "does not advertise over live link");
    s3_hci_on_rx_from_ctrl(own_disc, sizeof(own_disc));
    g_s3.adv_failures = 6u;
    hal_ble_poll(1100u); hal_ble_poll(1150u); hal_ble_poll(1250u);
    hal_ble_poll(1450u); hal_ble_poll(1850u); hal_ble_poll(2650u);
    CHECK_EQ(hal_ble_is_connected(), 0u, "valid disconnect clears link");
    CHECK_EQ(g_s3.adv_start_cnt, 8u, "six attempts with bounded fast retry");
    hal_ble_poll(32649u);
    CHECK_EQ(g_s3.adv_start_cnt, 8u, "slow-retry wait");
    hal_ble_poll(32650u);
    CHECK_EQ(g_s3.adv_start_cnt, 9u, "retry after 30 seconds");
    CHECK_EQ(g_s3_ble_adv_active, 1u, "back on air in mock");
    hal_ble_stop();
    t_pass("xtensa_s3_adv_lifecycle");
}

static void xtensa_test_5_frozen_irq(void) {
    McBleRecovery st = {0};
    CHECK_EQ(mc_ble_recovery_tick(&st, 1u, 42u, 0u, 1u, 0u, 1u, 0u), 0u, "initialize sample");
    CHECK_EQ(mc_ble_recovery_tick(&st, 100u, 43u, 0u, 1u, 0u, 1u, 0u), 0u, "healthy IRQ progress");
    for (u32 t = 1100u; t <= 7100u; t += 1000u)
        CHECK_EQ(mc_ble_recovery_tick(&st, t, 43u, 0u, 1u, 0u, 1u, 0u), 0u, "short pause not actionable");
    CHECK_EQ(mc_ble_recovery_tick(&st, 8100u, 43u, 0u, 1u, 0u, 1u, 0u), MC_BLE_RECOVERY_REARM, "confirmed idle IRQ stall rearms");
    for (u32 t = 9100u; t <= 17100u; t += 1000u)
        CHECK_EQ(mc_ble_recovery_tick(&st, t, 43u, 0u, 1u, 0u, 0u, 3u), 0u, "wait after soft even when ADV is off");
    CHECK_EQ(mc_ble_recovery_tick(&st, 18100u, 43u, 0u, 1u, 0u, 0u, 3u), MC_BLE_RECOVERY_RESTART, "hard recovery after unsuccessful soft");
    for (u32 t = 19000u; t < 62000u; t += 1000u)
        CHECK_EQ(mc_ble_recovery_tick(&st, t, 43u, 10u, 1u, 1u, 0u, 0u), 0u, "cooldown survives controller reset");

    memset(&st, 0, sizeof(st));
    for (u32 t = 0u; t < 40000u; t += 1000u)
        CHECK_EQ(mc_ble_recovery_tick(&st, t, 12u, 3u, 1u, 1u, 0u, 0u), 0u, "never preempt normal supervision deadline");
    CHECK_EQ(mc_ble_recovery_tick(&st, 40000u, 12u, 4u, 1u, 1u, 0u, 0u), 0u, "HCI progress overrides stalled IRQ");
    for (u32 t = 41000u; t < 80000u; t += 1000u)
        CHECK_EQ(mc_ble_recovery_tick(&st, t, 12u, 4u, 1u, 1u, 0u, 0u), 0u, "new deadline after HCI progress");
    CHECK_EQ(mc_ble_recovery_tick(&st, 80000u, 12u, 4u, 1u, 1u, 0u, 0u), MC_BLE_RECOVERY_RESTART, "silent connected controller restarts");
    CHECK_EQ(mc_ble_recovery_tick(&st, 81000u, 12u, 4u, 0u, 1u, 0u, 0u), 0u, "OTA blocks recovery");
    CHECK_EQ(mc_ble_recovery_tick(&st, 180000u, 12u, 4u, 1u, 1u, 0u, 0u), 0u, "long sample gap does not trigger a restart");
    memset(&st, 0, sizeof(st));
    mc_ble_recovery_tick(&st, 10u, 1u, 0u, 1u, 0u, 1u, 0u);
    mc_ble_recovery_tick(&st, 20u, 2u, 0u, 1u, 0u, 1u, 0u);
    mc_ble_recovery_tick(&st, 5010u, 2u, 0u, 0u, 0u, 1u, 0u);
    mc_ble_recovery_tick(&st, 6000u, 2u, 0u, 1u, 0u, 1u, 0u);
    CHECK_EQ(mc_ble_recovery_tick(&st, 10000u, 2u, 0u, 1u, 0u, 1u, 0u), 0u, "fresh sampling after guards");
    CHECK_EQ(mc_ble_recovery_tick(&st, 14000u, 2u, 0u, 1u, 0u, 1u, 0u), MC_BLE_RECOVERY_REARM, "idle stall that began during a guard can recover");
    CHECK_EQ(mc_ble_recovery_tick(&st, 15000u, 3u, 1u, 1u, 0u, 1u, 0u), 0u, "one IRQ is not a restart trigger");
    CHECK_EQ(mc_ble_recovery_tick(&st, 19000u, 3u, 2u, 1u, 0u, 1u, 0u), 0u, "HCI response alone is not resumed advertising");
    CHECK_EQ(mc_ble_recovery_tick(&st, 23000u, 3u, 3u, 1u, 0u, 1u, 0u), 0u, "wait for RF progress");
    CHECK_EQ(mc_ble_recovery_tick(&st, 24000u, 3u, 4u, 1u, 0u, 1u, 0u), MC_BLE_RECOVERY_RESTART, "isolated RF event and HCI acks do not suppress a needed restart");

    s3_sim_reset();
    CHECK_EQ(hal_ble_start("T3S3", 123456, 0, 0, 0), 1u, "controller started");
    CHECK_EQ(hal_s3_ble_rearm_idle(), 1u, "queue existing HAL rearm");
    CHECK_EQ(hal_s3_ble_rearm_idle(), 0u, "coalesce duplicate");
    hal_ble_poll(1100u);
    CHECK_EQ(g_s3.adv_start_cnt, 2u, "single restart through HAL");
    const u8 conn[22] = { 0x04, 0x3E, 19, 1, 0, 0x40, 0, 1 };
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    CHECK_EQ(hal_s3_ble_rearm_idle(), 0u, "never intentionally rearm during a link");
    hal_ble_stop();
    CHECK_EQ(hal_s3_ble_rearm_idle(), 0u, "never wake stopped controller");
    s3_sim_reset();
    u8 bond[50];
    memset(bond, 0, sizeof(bond));
    bond[1] = 0x21; bond[2] = 0x32; bond[3] = 0x43;
    for (u32 i = 0; i < 16; i++) bond[23 + i] = (u8)(0xD0 + i);
    CHECK_EQ(hal_ble_start("HeltecV4", 123456, bond, sizeof(bond), 0), 1u, "start with pair");
    /* Same RAM handoff used across an automatic controller restart. */
    const u8 *saved = 0; u32 dirty = 77;
    hal_s3_ble_mark_bonds_dirty();
    hal_ble_stop();
    CHECK_EQ(hal_s3_ble_snapshot_bonds(&saved, &dirty), 50u, "snapshot retains pair");
    CHECK_EQ(dirty, 1u, "snapshot does not consume dirty state");
    CHECK_MEM(saved, bond, 50, "snapshot preserves peer and keys");
    u8 copy[50];
    memcpy(copy, saved, sizeof(copy));
    CHECK_EQ(hal_ble_start("HeltecV4", 123456, copy, sizeof(copy), 0), 1u, "restart from RAM snapshot");
    if (dirty) hal_s3_ble_mark_bonds_dirty();
    CHECK_EQ(hal_ble_take_bonds_dirty(&saved), 50u, "existing persistence still sees dirty pair");
    CHECK_MEM(saved, bond, 50, "pair unchanged across recovery");

    hal_ble_stop();
    t_pass("xtensa_s3_frozen_irq");
}

/* RS host lifecycle: only a peripheral Connection Complete owns the link.
 * In particular, a late ACL must not steal the disconnect's pending rearm. */
static void xtensa_test_6_acl_link_ownership(void) {
    const u8 conn[22] = { 0x04, 0x3E, 19, 1, 0, 0x40, 1, 1 };
    const u8 other[22] = { 0x04, 0x3E, 19, 1, 0, 0x40, 2, 1 };
    const u8 central[22] = { 0x04, 0x3E, 19, 1, 0, 0x40, 1, 0 };
    const u8 disc[7] = { 0x04, 0x05, 4, 0, 0x40, 1, 0x13 };
    const u8 mtu[3] = { 0x02, 247, 0 };
    const u8 write[4] = { 0x52, 0x09, 0, 0x54 };
    const u8 short_acl[13] = { 0x02, 0x40, 0x21, 9, 0, 4, 0, 4, 0, 0x52, 9, 0, 0x55 };
    u8 got[8];
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("T3S3", 0, 0, 0, 0), 1u, "link owner start");
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    CHECK_EQ(hal_ble_is_connected(), 1u, "initial peripheral link");
    u32 diag[4];
    const u8 foreign_enc[7] = {0x04, 0x08, 4, 0, 0x40, 2, 1};
    const u8 foreign_refresh[6] = {0x04, 0x30, 3, 0, 0x40, 2};
    const u8 own_enc[7] = {0x04, 0x08, 4, 0, 0x40, 1, 1};
    const u8 own_clear[7] = {0x04, 0x08, 4, 0, 0x40, 1, 0};
    s3_hci_on_rx_from_ctrl(foreign_enc, sizeof(foreign_enc));
    s3_hci_on_rx_from_ctrl(foreign_refresh, sizeof(foreign_refresh));
    hal_ble_diag(diag);
    CHECK_EQ((diag[1] >> 16) & 1u, 0u, "other handle cannot mark current link encrypted");
    s3_hci_on_rx_from_ctrl(own_enc, sizeof(own_enc));
    hal_ble_diag(diag);
    CHECK_EQ((diag[1] >> 16) & 1u, 1u, "current handle encryption accepted");
    s3_hci_on_rx_from_ctrl(own_clear, sizeof(own_clear));
    hal_ble_diag(diag);
    CHECK_EQ((diag[1] >> 16) & 1u, 0u, "current handle encryption off");

    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    s3_inject_acl_att(0x0140, mtu, sizeof(mtu), 0);
    hal_ble_poll(1000u);
    CHECK_EQ(hal_ble_is_connected(), 0u, "late ACL cannot resurrect a disconnected peer");
    CHECK_EQ(g_s3_ble_adv_active, 1u, "late ACL did not suppress advertising");
    CHECK_EQ(g_s3.adv_start_cnt, 2u, "disconnect rearmed exactly once");
    CHECK_EQ(g_s3.acl_frag_cnt, 0u, "no reply to stale ACL");

    s3_hci_on_rx_from_ctrl(central, sizeof(central));
    CHECK_EQ(hal_ble_is_connected(), 0u, "wrong role cannot claim the link");
    hal_ble_poll(1100u);
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn) - 1u);
    CHECK_EQ(hal_ble_is_connected(), 0u, "truncated event ignored");
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    s3_hci_on_rx_from_ctrl(other, sizeof(other));
    s3_inject_acl_att(0x0240, write, sizeof(write), 0);
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 0u, "foreign peer with same low byte ignored");
    s3_hci_on_rx_from_ctrl(short_acl, sizeof(short_acl));
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 0u, "truncated ACL ignored");
    s3_inject_acl_att(0x0140, write, sizeof(write), 0);
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 1u, "current peer accepted");
    CHECK_EQ(got[0], 0x54u, "received current peer data");
    s3_inject_acl_att(0x0140, write, sizeof(write), 0);
    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    CHECK_EQ(hal_ble_is_connected(), 0u, "duplicate complete did not replace current link");
    s3_hci_on_rx_from_ctrl(other, sizeof(other));
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 0u, "RX queue isolated between links");
    hal_ble_stop();
    t_pass("xtensa_s3_acl_link_ownership");
}

static void xtensa_test_link_progress(void) {
    /* Replay the symptom observed on Heltec V4: no HCI, but a
       short burst of RWBLE interrupts after ~26 seconds. */
    McBleRecovery st = {0};
    u32 irq = 0x13c11u;
    for (u32 t = 0u; t <= 40000u; t += 250u) {
        if (t == 26250u) irq += 2u;
        u32 a = mc_ble_recovery_tick(&st, t, irq, 0x5f6u, 1u, 1u, 0u, 0u);
        CHECK_EQ(a, t < 40000u ? 0u : MC_BLE_RECOVERY_RESTART,
                 "sparse controller IRQ does not mask a stale link");
    }
    memset(&st, 0, sizeof(st));
    st.supervision_ms = 5000u;
    for (u32 t = 0u; t <= 8000u; t += 250u) {
        u32 a = mc_ble_recovery_tick(&st, 0xfffff000u + t, 3u, 1u, 1u, 1u, 0u, 0u);
        CHECK_EQ(a, t < 8000u ? 0u : MC_BLE_RECOVERY_RESTART, "guarded timeout through wrap");
    }
    memset(&st, 0, sizeof(st));
    st.supervision_ms = 32000u;
    for (u32 t = 0u; t <= 120000u; t += 250u) {
        if (t % 15750u == 0u) ++irq;
        CHECK_EQ(mc_ble_recovery_tick(&st,t,irq,0u,1u,1u,0u,0u),0u,
                 "idle legal high latency link remains connected");
    }
    CHECK_EQ(mc_ble_stall_limit(32000u),34000u,"never preempt max supervision");
    CHECK_EQ(mc_ble_stall_limit(32001u),40000u,"unknown deadline fallback");
    t_pass("S3 sparse IRQ stall, valid idle connection and timer wrap");
}

static void xtensa_test_recurrent_stall(void) {
    McBleRecovery st = {0};
    u32 irq = 24066u;
    st.did_restart = 1u;
    for (u32 t = 0u; t <= 120000u; t += 250u) {
        if (t <= 40000u || (t > 58000u && t <= 82000u)) irq += 5u;
        u32 a = mc_ble_recovery_tick(&st,t,irq,0u,1u,0u,1u,0u);
        u32 expected = (t == 48000u || t == 120000u) ? MC_BLE_RECOVERY_REARM :
                       (t == 58000u ? MC_BLE_RECOVERY_RESTART : 0u);
        CHECK_EQ(a, expected, "bounded recovery after another advertising freeze");
    }
    memset(&st,0,sizeof(st));
    st.did_restart = 1u;
    for (u32 t = 0u; t < 120000u; t += 250u) {
        if (t == 1000u) ++irq;
        CHECK_EQ(mc_ble_recovery_tick(&st,t,irq,0u,1u,0u,1u,0u),0u,
                 "retain cooldown after one spurious startup IRQ");
    }
    t_pass("S3 repeated advertising stalls and restart rate limit");
}

static void xtensa_test_link_parameters(void) {
    u8 conn[22] = {4,0x3e,19,1,0,0x40,1,1};
    u8 enhanced[34] = {4,0x3e,31,10,0,0x40,1,1};
    u8 update[13] = {4,0x3e,10,3,0,0x40,2};
    const u8 disc[7] = {4,5,4,0,0x40,1,0x13};
    const u8 cccd[] = {0x12,12,0,1,0};
    const u8 mtu[] = {2,5,2}; /* Android 14+ initial request 517 */
    const u8 other[8] = {4,0x13,5,1,0x40,2,10,0};
    const u8 many[12] = {4,0x13,9,2,0x40,2,7,0,0x40,1,1,0};
    const u8 reply[82] = {13};
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("T3S3",0,0,0,0),1u,"start test controller");
    wr_le16(conn+19,500);
    wr_le16(conn+15,24);
    wr_le16(conn+17,1);
    s3_hci_on_rx_from_ctrl(conn,sizeof(conn));
    CHECK_EQ(g_s3_supervision_ms,5000u,"legacy timeout in milliseconds");
    CHECK_EQ(g_s3_phase_stats[0],24u,"legacy connection interval");
    CHECK_EQ(g_s3_phase_stats[1],1u,"legacy connection latency");
    wr_le16(update+11,700);
    wr_le16(update+7,320);
    s3_hci_on_rx_from_ctrl(update,sizeof(update));
    CHECK_EQ(g_s3_supervision_ms,5000u,"ignore foreign connection update");
    update[6]=1;
    update[4]=1;
    s3_hci_on_rx_from_ctrl(update,sizeof(update));
    CHECK_EQ(g_s3_supervision_ms,5000u,"ignore failed update");
    CHECK_EQ(g_s3_phase_stats[0],24u,"ignore unconfirmed interval");
    update[4]=0;
    s3_hci_on_rx_from_ctrl(update,sizeof(update));
    CHECK_EQ(g_s3_supervision_ms,7000u,"new timeout replaces old");
    CHECK_EQ(g_s3_phase_stats[0],320u,"update preserves both bytes");
    s3_hci_on_rx_from_ctrl(disc,sizeof(disc));
    CHECK_EQ(g_s3_supervision_ms,0u,"old timer cleared");
    CHECK_EQ(hal_s3_ble_link_info(),0u,"no stale diagnostics");
    wr_le16(enhanced+31,3200);
    wr_le16(enhanced+27,36);
    s3_hci_on_rx_from_ctrl(enhanced,sizeof(enhanced));
    CHECK_EQ(g_s3_supervision_ms,32000u,"enhanced event includes two RPAs");
    CHECK_EQ(g_s3_phase_stats[0],36u,"enhanced link interval");
    CHECK_EQ(hal_s3_ble_link_info() & 65535u,23u,"default MTU");
    s3_inject_acl_att(0x140,cccd,sizeof(cccd),0);
    CHECK_EQ(hal_ble_send_frame(reply,sizeof(reply)),0u,"no partial DEVICE_INFO");
    CHECK_EQ(hal_s3_ble_link_info() >> 24,0u,"short MTU does not poison queue");
    extern volatile u32 g_s3_att_diag[3];
    u32 before = g_s3_att_diag[0], unsupported = g_s3_att_diag[2] >> 8;
    /* A remote service indication can arrive while negotiating MTU. */
    const u8 indicate[] = {0x1d,3,0,1,0,0xff,0xff};
    const u8 notify[] = {0x1b,3,0,1};
    const u8 multi[] = {0x23,3,0,1,0,1};
    s3_inject_acl_att(0x140,indicate,sizeof(indicate),0);
    CHECK_EQ(g_s3.acl_l2cap_len,5u,"one-byte ATT confirmation");
    CHECK_EQ(g_s3.acl_l2cap[4],0x1eu,"confirm peer indication");
    u32 count = g_s3.acl_frag_cnt;
    s3_inject_acl_att(0x140,notify,sizeof(notify),0);
    s3_inject_acl_att(0x140,multi,sizeof(multi),0);
    s3_inject_acl_att(0x140,indicate,2,0);
    CHECK_EQ(g_s3.acl_frag_cnt,count,"no responses to notifications or truncated indication");
    CHECK_EQ(g_s3_att_diag[2] >> 8,unsupported,"no unsolicited ATT error before MTU");
    CHECK_EQ(hal_s3_ble_link_info() & 65535u,23u,"peer indication preserves MTU");
    t_pass("S3 confirms remote indications without breaking MTU exchange");
    const u8 unknown[] = { 0x20, 9, 0 };
    s3_inject_acl_att(0x140,unknown,sizeof(unknown),0);
    CHECK_EQ(g_s3_att_diag[2], ((unsupported+1u)<<8)|0x20u, "unsupported request recorded");
    s3_inject_acl_att(0x140,mtu,sizeof(mtu),0);
    CHECK_EQ(g_s3_att_diag[0], before+1u, "one MTU response built");
    CHECK_EQ(g_s3_att_diag[1], (ATT_MTU_MAX<<16)|517u, "517 requested, capped at server MTU");
    CHECK_EQ(g_s3.acl_l2cap[4],3u,"MTU response opcode");
    CHECK_EQ(rd_le16(g_s3.acl_l2cap+5),ATT_MTU_MAX,"S3 server advertises correct MTU");
    t_pass("S3 Android MTU 517 exchange and unsupported ATT diagnosis");
    CHECK_EQ(hal_s3_ble_link_info() & 0x3ffffu,0x30000u|ATT_MTU_MAX,"MTU, auth, notifications");
    CHECK_EQ(hal_ble_send_frame(reply,sizeof(reply)),1u,"full DEVICE_INFO admitted");
    CHECK_EQ(g_s3.acl_l2cap_len,89u,"untruncated DEVICE_INFO + ATT + L2CAP");
    u32 credits = (hal_s3_ble_link_info() >> 20) & 15u;
    s3_hci_on_rx_from_ctrl(other,sizeof(other));
    CHECK_EQ((hal_s3_ble_link_info() >> 20) & 15u,credits,"old handle gives no credits");
    s3_hci_on_rx_from_ctrl(many,sizeof(many));
    CHECK_EQ((hal_s3_ble_link_info() >> 20) & 15u,credits+1u,"find current credit tuple");
    hal_ble_stop();
    t_pass("S3 HCI supervision, MTU and ACL credit ownership");
}

static void xtensa_test_android_queued_write(void) {
    const u8 conn[22] = {4,0x3e,19,1,0,0x40,1,1};
    const u8 disc[7] = {4,5,4,0,0x40,1,0x13};
    const u8 prepare[23] = {0x16,9,0,0,0,1,3};
    const u8 last[] = {0x16,9,0,18,0,0x6d,0x65,0x73,0x68};
    const u8 execute[] = {0x18,1};
    const u8 write[] = {0x52,9,0,42};
    u8 got[180];
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("S3",0,0,0,0),1u,"start test controller");
    s3_hci_on_rx_from_ctrl(conn,sizeof(conn));
    s3_inject_acl_att(0x140,prepare,sizeof(prepare),1);
    CHECK_EQ(g_s3.acl_l2cap[4],0x17u,"prepare echoed");
    s3_inject_acl_att(0x140,last,sizeof(last),0);
    CHECK_EQ(hal_ble_recv_frame(got,sizeof(got)),0u,"nothing until execute");
    s3_inject_acl_att(0x140,execute,sizeof(execute),0);
    CHECK_EQ(g_s3.acl_l2cap[4],0x19u,"execute acknowledged");
    CHECK_EQ(hal_ble_recv_frame(got,sizeof(got)),22u,"one complete APP_START");
    CHECK_EQ(got[21],0x68u,"tail delivered");
    s3_inject_acl_att(0x140,prepare,sizeof(prepare),0);
    s3_hci_on_rx_from_ctrl(disc,sizeof(disc));
    s3_hci_on_rx_from_ctrl(conn,sizeof(conn));
    s3_inject_acl_att(0x140,execute,sizeof(execute),0);
    CHECK_EQ(hal_ble_recv_frame(got,sizeof(got)),0u,"no stale write after reconnect");
    for (u32 i=0;i<4;i++) s3_inject_acl_att(0x140,write,sizeof(write),0);
    s3_inject_acl_att(0x140,prepare,sizeof(prepare),0);
    s3_inject_acl_att(0x140,execute,sizeof(execute),0);
    CHECK_EQ(g_s3.acl_l2cap[4],1u,"full queue rejects execute");
    CHECK_EQ(g_s3.acl_l2cap[8],0x11u,"insufficient resources");
    for (u32 i=0;i<4;i++) CHECK_EQ(hal_ble_recv_frame(got,sizeof(got)),1u,"existing frames intact");
    s3_inject_acl_att(0x140,execute,sizeof(execute),0);
    CHECK_EQ(hal_ble_recv_frame(got,sizeof(got)),0u,"failed execute cannot replay");
    hal_ble_stop();
    t_pass("S3 queued APP_START, reconnect and RX ring admission");
}

#endif

void test_main(void) {
    t_puts("=== Hardware BLE Driver / Transport Suite ===\n");
#if defined(ARCH_ARM)
    arm_test_1_start_and_names();
    arm_test_2_lesc_pair_bond_and_nus_io();
    arm_test_3_lockout_and_stop();
#elif defined(ARCH_RV32)
    rv32_test_1_start_names_and_bonds();
    rv32_test_2_l2cap_frag_att_nus_io_and_readv();
#elif defined(ARCH_XTENSA)
    xtensa_test_idle_station_budget();
    xtensa_test_rfpll_timeout();
    xtensa_test_1_start_conn_ltk_and_enc();
    xtensa_test_2_acl_frag_nus_io_disc_and_stop();
    xtensa_test_3_adv_retry();
    xtensa_test_4_adv_lifecycle();
    xtensa_test_5_frozen_irq();
    xtensa_test_6_acl_link_ownership();
    xtensa_test_link_progress();
    xtensa_test_recurrent_stall();
    xtensa_test_link_parameters();
    xtensa_test_android_queued_write();
#endif
    t_puts("=== ALL BLE DRIVER TESTS PASSED ===\n");
    sys_exit(0);
}
