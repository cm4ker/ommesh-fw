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
#include "mc_board.h"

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
const McBoardDesc g_board_desc = { .board_id = 5u };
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

    /* Re-entering sd_ble_start while already running switches PIN & re-advertises OTA name */
    u32 adv_before = g_sd.adv_start_cnt;
    CHECK_EQ(sd_ble_start("OtaNode", 123456, 0, 0, 1), 1u, "arm_sd_restart_ota");
    CHECK_MEM(g_sd.opt_pin, "123456", 6, "arm_pin_restarted_123456");
    CHECK_MEM(g_sd.dev_name, "MeshCore-OTA-OtaNode", 20, "arm_name_restarted_ota");
    CHECK_EQ(g_sd.adv_start_cnt, adv_before + 1u, "arm_adv_restarted_on_ota");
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
    /* Off-curve peer key: the reply is a fresh random DHKey, never a known constant */
    {
        static u8 bad_pub[64], prev[32];
        const u8 zero[32] = { 0 };
        memcpy(bad_pub, peer_pub_le, 64); bad_pub[32] ^= 1u;
        memset(prev, 0, 32);
        for (u32 k = 0; k < 2u; k++) {
            u8 bev[16];
            memset(bev, 0, sizeof(bev));
            wr_le16(bev + 0, 0x0018); wr_le16(bev + 4, 1);
            wr_le32(bev + 8, (u32)(uintptr_t)bad_pub);
            sd_push_evt(bev, 16);
            sd_ble_poll(1200);
            CHECK_EQ(g_sd.dhkey_reply_cnt, 2u + k, "arm_bad_key_replied");
            CHECK(memcmp(g_sd.dhkey_reply, zero, 32) != 0, "arm_bad_key_dhkey_not_zero");
            CHECK(memcmp(g_sd.dhkey_reply, prev, 32) != 0, "arm_bad_key_dhkey_not_constant");
            memcpy(prev, g_sd.dhkey_reply, 32);
        }
    }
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
    /* An expired lockout must not come back when the ms clock wraps around */
    sd_push_evt(ev, 16);
    sd_ble_poll(10500u + 0x80000000u);
    CHECK_EQ(g_sd.last_sec_status, 0u, "arm_lockout_not_back_after_24_days");
    /* PIN 0 = random PIN per pairing: the pause stays at 30 s however many failures there were */
    sd_ble_set_pin(0u);
    for (u32 i = 0; i < 6; i++) {
        memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0013); wr_le16(ev + 4, 1);
        sd_push_evt(ev, 16);
        memset(ev, 0, sizeof(ev)); wr_le16(ev + 0, 0x0019); wr_le16(ev + 4, 1); ev[8] = 0x85;
        sd_push_evt(ev, 16);
        sd_ble_poll(20000 + i * 30100);
        CHECK_EQ(g_sd.last_sec_status, 0u, "arm_random_pin_short_pause");
    }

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

    /* Before CCCD is subscribed, send_frame & tx_has_room must reject */
    CHECK_EQ(hal_ble_send_frame(mtu_req, sizeof(mtu_req)), 0u, "c6_no_tx_before_cccd");
    CHECK_EQ(hal_ble_tx_has_room(), 0u, "c6_no_room_before_cccd");

    /* Android 17 ATT Indication (0x1D -> 0x1E confirm) & Notification ignore (0x1B) */
    const u8 ind[4] = { 0x1D, 0x01, 0x00, 0xAA };
    c6_inject_att(ind, sizeof(ind), 0);
    CHECK_EQ(g_c6.tx_l2cap[4], 0x1Eu, "c6_att_ind_confirm");
    u32 pdus_before = g_c6.tx_pdu_cnt;
    const u8 ntf[4] = { 0x1B, 0x01, 0x00, 0x55 };
    c6_inject_att(ntf, sizeof(ntf), 0);
    CHECK_EQ(g_c6.tx_pdu_cnt, pdus_before, "c6_att_ntf_ignored");

    /* Enable NUS TX CCCD (handle 0x000C = 0x0001) */
    const u8 cccd_wr[5] = { 0x12, 0x0C, 0x00, 0x01, 0x00 };
    c6_inject_att(cccd_wr, 5, 0);
    CHECK_EQ(g_c6.tx_l2cap[4], 0x13u, "c6_cccd_write_rsp");
    CHECK_EQ(hal_ble_tx_has_room(), 1u, "c6_room_after_cccd");

    /* Android 17 Prepare Write (0x16) + Execute Write (0x18) on RV32 C6 */
    const u8 prep1[9] = { 0x16, 0x09, 0x00, 0x00, 0x00, 'A', 'B', 'C', 'D' };
    const u8 prep2[8] = { 0x16, 0x09, 0x00, 0x04, 0x00, 'E', 'F', 'G' };
    const u8 exec_wr[2] = { 0x18, 0x01 };
    c6_inject_att(prep1, sizeof(prep1), 0);
    CHECK_EQ(g_c6.tx_l2cap[4], 0x17u, "c6_prep1_rsp");
    c6_inject_att(prep2, sizeof(prep2), 0);
    CHECK_EQ(g_c6.tx_l2cap[4], 0x17u, "c6_prep2_rsp");
    c6_inject_att(exec_wr, sizeof(exec_wr), 0);
    CHECK_EQ(g_c6.tx_l2cap[4], 0x19u, "c6_exec_rsp");
    u8 prep_got[16];
    CHECK_EQ(hal_ble_recv_frame(prep_got, sizeof(prep_got)), 7u, "c6_prep_rx_len");
    CHECK_MEM(prep_got, "ABCDEFG", 7, "c6_prep_rx_data");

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

    /* Oversized frame (> MTU-3) must be rejected without silent truncation */
    u8 over[245];
    memset(over, 0x5A, sizeof(over));
    CHECK_EQ(hal_ble_send_frame(over, sizeof(over)), 0u, "c6_tx_reject_oversize");

    /* A write that does not fit into the RX ring is refused, not confirmed and dropped */
    u8 wreq[8] = { 0x12, 0x09, 0x00, 'q', 0, 0, 0, 0 };
    for (u32 i = 0; i < 5; i++) {
        wreq[4] = (u8)('0' + i);
        c6_inject_att(wreq, 5, 0);
        if (i < 4) CHECK_EQ(g_c6.tx_l2cap[4], 0x13u, "c6_rx_ring_write_ok");
    }
    CHECK(g_c6.tx_l2cap[4] == 0x01u && g_c6.tx_l2cap[5] == 0x12u && g_c6.tx_l2cap[8] == 0x11u,
          "c6_rx_ring_full_refused");
    for (u32 i = 0; i < 4; i++) {
        CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 2u, "c6_rx_ring_frame");
        CHECK_EQ(got[1], (u32)('0' + i), "c6_rx_ring_order");
    }
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 0u, "c6_rx_ring_drained");

    /* Queue an unread RX frame, then disconnect -> RXQ & link state must be flushed */
    c6_inject_att(rx_att, 43, 0);
    u32 adv_before = g_c6.adv_cnt;
    g_c6.connected = 0;
    g_c6_ll_disc_pend = 1;
    hal_ble_poll(300);
    CHECK_EQ(g_c6.adv_cnt, adv_before + 1, "c6_disc_auto_readv");
    CHECK_EQ(hal_ble_recv_frame(got, sizeof(got)), 0u, "c6_disc_flushed_rxq");
    CHECK_EQ(hal_ble_send_frame(tx_frame, 40), 0u, "c6_disc_rejects_tx");

    /* Stop cleans up controller & hardware */
    hal_ble_stop();
    CHECK_EQ(g_c6.ll_stop_cnt, 1u, "c6_ll_stopped");
    CHECK_EQ(g_c6.hw_deinit_cnt, 1u, "c6_hw_deinited");

    t_pass("rv32_c6_l2cap_frag_nus_io_backpressure_and_readv");
}

/* ---- M4: a repeated pairing updates the bond in place; it must be saved and used ---- */
extern u8   g_c6_ble_host[];
extern u32  mc_p256_pubkey(const u8 *priv32, u8 *pub64);
extern u32  mc_p256_ecdh(const u8 *priv32, const u8 *peer_pub64, u8 *dhkey32);
extern void mc_ble_f4(const u8 *u32_p, const u8 *v32_p, const u8 *x16, u8 z, u8 *out16);
extern void mc_ble_f5(const u8 *dhkey32, const u8 *n1_16, const u8 *n2_16,
                      const u8 *a1_7, const u8 *a2_7, u8 *mackey16, u8 *ltk16);
extern void mc_ble_f6(const u8 *w16, const u8 *n1_16, const u8 *n2_16, const u8 *r16,
                      const u8 *iocap3, const u8 *a1_7, const u8 *a2_7, u8 *out16);

static void c6_smp(const u8 *pdu, u32 len) {
    u8 sdu[80];
    wr_le16(sdu + 0, (u16)len);
    wr_le16(sdu + 2, 0x0006);
    memcpy(sdu + 4, pdu, len);
    g_c6.tx_l2cap_len = 0;
    _c6_host_on_l2cap_frag(2, sdu, 4 + len);
}
static void c6_rev(u8 *dst, const u8 *src, u32 n) {
    for (u32 i = 0; i < n; i++) dst[i] = src[n - 1u - i];
}

/* Full pairing with the peer 11:22:33:44:55:66; id_key = the peer distributes its identity */
static void c6_pair(u32 pin, u32 id_key, u8 *ltk_air) {
    static const u8 priv[32] = {
        0x52,0x9A,0xA0,0x67,0x0D,0x72,0xCD,0x64,0x97,0x50,0x2E,0xD4,0x73,0x50,0x2B,0x03,
        0x7E,0x88,0x03,0xB5,0xC6,0x08,0x29,0xA5,0xA3,0xCA,0xA2,0x19,0x50,0x55,0x30,0xBA
    };
    const u8 *rsp = g_c6.tx_l2cap + 4;
    u8 preq[7] = { 0x01, 0x04, 0x00, 0x0D, 0x10, (u8)(id_key ? 2u : 0u), 0x00 };
    u8 pdu[65], pub[64], npub[64], dh[32], na[16], nb[16], c[16], mk[16], ltk[16];
    c6_smp(preq, 7);
    CHECK_EQ(rsp[0], 0x02u, "c6_pair_rsp");
    u8 iob[3] = { preq[3], preq[2], preq[1] };
    CHECK_EQ(mc_p256_pubkey(priv, pub), 1u, "c6_pair_pub");
    pdu[0] = 0x0C; c6_rev(pdu + 1, pub, 32); c6_rev(pdu + 33, pub + 32, 32);
    c6_smp(pdu, 65);
    CHECK_EQ(rsp[0], 0x0Cu, "c6_pair_pub_rsp");
    c6_rev(npub, rsp + 1, 32); c6_rev(npub + 32, rsp + 33, 32);
    CHECK_EQ(mc_p256_ecdh(priv, npub, dh), 1u, "c6_pair_ecdh");
    for (u32 bit = 0; bit < 20u; bit++) {
        memset(na, (u8)(0x11u + bit), 16);
        mc_ble_f4(pub, npub, na, (u8)(0x80u | ((pin >> bit) & 1u)), c);
        pdu[0] = 0x03; c6_rev(pdu + 1, c, 16); c6_smp(pdu, 17);
        pdu[0] = 0x04; c6_rev(pdu + 1, na, 16); c6_smp(pdu, 17);
        CHECK_EQ(rsp[0], 0x04u, "c6_pair_round");
        c6_rev(nb, rsp + 1, 16);
    }
    /* The key is not derived yet: the link layer must not have been given anything */
    CHECK_EQ(g_c6.ltk_set_cnt, 0u, "c6_no_ltk_before_check");
    u8 a1[7] = { 0, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 }, a2[7], r16[16], ea[16];
    a2[0] = g_c6_ble_host[BLE_OFF_LOCAL_TYPE];
    c6_rev(a2 + 1, g_c6_ble_host + BLE_OFF_LOCAL_ADDR, 6);
    mc_ble_f5(dh, na, nb, a1, a2, mk, ltk);
    memset(r16, 0, 16); wr_be32(r16 + 12, pin);
    mc_ble_f6(mk, na, nb, r16, iob, a1, a2, ea);
    pdu[0] = 0x0D; c6_rev(pdu + 1, ea, 16); c6_smp(pdu, 17);
    CHECK_EQ(rsp[0], 0x0Du, "c6_pair_check_rsp");
    if (id_key) {
        const u8 *none = NULL;
        (void)hal_ble_take_bonds_dirty(&none);
        pdu[0] = 0x08; memset(pdu + 1, 0x77, 16); c6_smp(pdu, 17);
        pdu[0] = 0x09; pdu[1] = 0; c6_rev(pdu + 2, a1 + 1, 6); c6_smp(pdu, 8);
    }
    c6_rev(ltk_air, ltk, 16);
}

static void rv32_test_3_repeated_pairing_saved(void) {
    u8 bond[50], ltk[16];
    const u8 *out = NULL;
    memset(bond, 0, sizeof(bond));
    bond[1]=0x11; bond[2]=0x22; bond[3]=0x33; bond[4]=0x44; bond[5]=0x55; bond[6]=0x66;
    memset(bond + 23, 0xB0, 16);
    for (u32 id_key = 0; id_key < 2u; id_key++) {
        c6_sim_reset();
        CHECK_EQ(hal_ble_start("XiaoC6", 482910u, bond, 50, 0), 1u, "c6_m4_start");
        g_c6.connected = 1;
        for (u32 i = 0; i < 7u; i++) g_c6_ll_peer_addr[i] = (i < 6u) ? bond[1 + i] : 0u;
        g_c6_ll_conn_pend_evt = 1;
        hal_ble_poll(100);
        g_c6.ltk_set_cnt = 0;
        CHECK_EQ(hal_ble_take_bonds_dirty(&out), 0u, "c6_m4_clean_before");
        c6_pair(482910u, id_key, ltk);
        CHECK_EQ(g_c6.ltk_set_cnt, 1u, "c6_m4_ltk_to_ll");
        CHECK_MEM(g_c6.ltk, ltk, 16, "c6_m4_ltk_to_ll_value");
        CHECK_EQ(hal_ble_take_bonds_dirty(&out), 50u, "c6_m4_bond_dirty_same_count");
        CHECK_MEM(out + 23, ltk, 16, "c6_m4_bond_saved_new_ltk");
        hal_ble_stop();
    }
    t_pass("rv32_c6_repeated_pairing_saved_and_ltk_loaded");
}

/* ============================================================================
 * ARCH_XTENSA: ESP32-S3 BLE 5.0 HCI/L2CAP Bridge Simulator & Tests
 * ============================================================================ */
#elif defined(ARCH_XTENSA)

#include "../src/include/mc_ble_recovery.h"
#include "mc_ble.h"

extern u32  hal_s3_ble_link_info(void);
extern u32  hal_s3_ble_snapshot_bonds(const u8 **out_ptr, u32 *dirty);
extern u32  g_s3_supervision_ms;

extern u32  hal_ble_start(const char *node_name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern u32  g_s3_coex_llcp_hold_ms;
extern u32  g_s3_coex_llcp_holds;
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
extern void hal_ble_log(u32 *out16);
extern void s3_hci_on_rx_from_ctrl(const u8 *data, u32 len);
extern u32  g_s3_txq_tail;
extern u8   g_s3_ble_host[];

/* Shared ROM/BB globals referenced by ble_s3_hci.inc */
u32 g_s3_ble_running = 0;
u32 g_s3_ble_adv_active = 0;
u32 g_s3_wifi_up = 0;
u32 g_s3_wifi_ch_pend = 0;
u32 g_s3_coex_bt_boost_ms = 0;
u32 g_s3_llc_enc_state = 0;
u32 g_s3_ble_sched_pend = 0;
u32 g_s3_coex_phase = 1;
u32 g_xt_irq_rwble = 0;
static u32 s3_et_busy = 0;
u32 _s3_et_is_active(void) { return s3_et_busy; }
static u32 s3_track_calls;
void s3_bt_track_rfpll(void) { ++s3_track_calls; }
u32 g_s3_ble_diag_stage = 0;
u32 g_xt_irq_btbb = 0;
u8  g_s3_ble_bdaddr[8] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0, 0 };
u32 g_esp_sim_flash_ptr = 0;
char g_comp_ble_name[32] = { 0 };

static struct {
    u32 ctrl_start_cnt;
    u32 ctrl_stop_cnt;
    u32 ctrl_poll_cnt;
    u32 adv_start_cnt;
    u32 adv_stop_cnt;
    u8  adv_data[32];
    u32 adv_len;
    u8  srsp_data[32];
    u32 srsp_len;
    /* Captured HCI CMD & ACL TX */
    u32 hci_cmd_cnt;
    u16 last_cmd_op;
    u8  hci_cmd_rc;
    u8  last_cmd_pkt[40];
    u32 last_cmd_len;
    u32 acl_frag_cnt;
    u8  acl_l2cap[280];
    u32 acl_l2cap_len;
} g_s3;

static void (*g_s3_poll_hook)(void) = 0;

static void s3_sim_reset(void) {
    memset(&g_s3, 0, sizeof(g_s3));
    g_s3_ble_running = 0;
    g_s3_ble_adv_active = 0;
    g_s3_wifi_up = 0;
    g_s3_wifi_ch_pend = 0;
    g_s3_coex_bt_boost_ms = 0;
    g_s3_llc_enc_state = 0;
    g_xt_irq_rwble = 0;
    s3_et_busy = 0;
    g_comp_ble_name[0] = 0;
    g_s3_poll_hook = 0;
}

u32  s3_osi_rand(void) { static u32 s = 0xCAFEBABEu; s = s * 1664525u + 1013904223u; return s; }
u32  s3_ble_ctrl_start(void) { g_s3.ctrl_start_cnt++; g_s3_ble_running = 1; return 0; }
void s3_ble_ctrl_stop(void)  { g_s3.ctrl_stop_cnt++;  g_s3_ble_running = 0; }
void s3_ble_ctrl_poll(void)  { g_s3.ctrl_poll_cnt++; if (g_s3_poll_hook) g_s3_poll_hook(); }
u32  s3_ble_ctrl_start_adv(const u8 *adv, u32 alen, const u8 *srsp, u32 slen) {
    g_s3.adv_start_cnt++;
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
        return g_s3.hci_cmd_rc;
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

static void s3_inject_l2cap(u16 handle, u16 cid, const u8 *pdu, u32 len, int split_frags) {
    u8 sdu[264];
    wr_le16(sdu + 0, (u16)len);
    wr_le16(sdu + 2, cid);
    memcpy(sdu + 4, pdu, len);
    u32 total = 4 + len;
    u8 acl[280];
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

static void s3_inject_acl_att(u16 handle, const u8 *att, u32 len, int split_frags) {
    s3_inject_l2cap(handle, 4, att, len, split_frags);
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
    /* A true enqueue result commits the inbox head in Companion. */
    CHECK_EQ(hal_ble_send_frame(mtu_req, sizeof(mtu_req)), 0u, "s3_no_commit_before_subscribe");
    /* A client may write APP_START before CCCD. Companion must leave the
     * command in RX until the response can be queued on the same link. */
    const u8 early[25] = {0x52, 0x09, 0x00, 0x01};
    s3_inject_acl_att(0x0040, early, sizeof(early), 0);
    CHECK_EQ(hal_ble_tx_has_room(), 0u, "s3_defer_early_hello");

    /* Enable NUS TX CCCD (handle 0x000C = 0x0001) */
    const u8 cccd_wr[5] = { 0x12, 0x0C, 0x00, 0x01, 0x00 };
    s3_inject_acl_att(0x0040, cccd_wr, 5, 0);
    CHECK_EQ(g_s3.acl_l2cap[4], 0x13u, "s3_cccd_rsp");
    CHECK_EQ(hal_ble_tx_has_room(), 1u, "s3_hello_after_subscribe");
    u8 hello[32];
    CHECK_EQ(hal_ble_recv_frame(hello, sizeof(hello)), 22u, "s3_hello_retained");
    CHECK_MEM(hello, early + 3, 22, "s3_hello_exact");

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

static void xtensa_test_link_maintenance(void) {
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("Test", 123456, 0, 0, 0), 1u, "s3_maint_start");
    hal_ble_poll(1000u);
    u8 conn[22] = {4, 0x3e, 19, 1, 0, 0x40, 0, 1};
    u8 params[14] = {4, 0x3e, 11, 6, 0x40, 0, 12, 0, 24, 0, 0, 0, 0xf4, 1};
    const u8 upd_ok[13] = {4, 0x3e, 10, 3, 0, 0x40, 0, 32, 0, 0, 0, 0xf4, 1};
    const u8 disc[7] = {4, 5, 4, 0, 0x40, 0, 0x13};
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 1200u, "s3_arm_initial_conn_hold");
    u32 before = s3_track_calls;
    hal_ble_poll(16000u);
    CHECK_EQ(s3_track_calls, before, "s3_no_retune_on_live_link");
    hal_ble_poll(32000u);
    CHECK_EQ(s3_track_calls, before, "s3_no_retune_on_long_link");
    u32 cmds = g_s3.hci_cmd_cnt;
    params[4] = 0x41;
    g_s3_coex_llcp_hold_ms = 0u;
    s3_hci_on_rx_from_ctrl(params, sizeof(params));
    CHECK_EQ(g_s3.hci_cmd_cnt, cmds, "s3_ignore_old_param_request");
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_no_llcp_hold_on_stale_handle");
    params[4] = 0x40;
    u32 holds_before = g_s3_coex_llcp_holds;
    s3_hci_on_rx_from_ctrl(params, sizeof(params));
    CHECK_EQ(g_s3.hci_cmd_cnt, cmds + 1u, "s3_one_param_reply");
    CHECK_EQ(g_s3.last_cmd_op, 0x2020u, "s3_accept_current_params");
    CHECK_MEM(g_s3.last_cmd_pkt + 4, params + 4, 10, "s3_echo_current_params");
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 32650u, "s3_arm_llcp_hold_on_param_req");
    CHECK_EQ(g_s3_coex_llcp_holds, holds_before + 1u, "s3_count_llcp_hold_on_param_req");
    /* LE Connection Update Complete releases the LLCP Phase-1 hold early */
    s3_hci_on_rx_from_ctrl(upd_ok, sizeof(upd_ok));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_clear_llcp_hold_on_update_complete");
    /* Encryption Change & Key Refresh also release any active LLCP hold */
    g_s3_coex_llcp_hold_ms = 33000u;
    const u8 enc_chg[7] = {4, 0x08, 4, 0, 0x40, 0, 1};
    s3_hci_on_rx_from_ctrl(enc_chg, sizeof(enc_chg));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_clear_llcp_hold_on_enc_chg");
    g_s3_coex_llcp_hold_ms = 33000u;
    const u8 key_ref[6] = {4, 0x30, 3, 0, 0x40, 0};
    s3_hci_on_rx_from_ctrl(key_ref, sizeof(key_ref));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_clear_llcp_hold_on_key_ref");
    /* Stale/wrong-handle LTK request must be ignored without arming LLCP hold */
    u32 cmds_ltk = g_s3.hci_cmd_cnt;
    g_s3_coex_llcp_hold_ms = 0u;
    u8 stale_ltk[16] = {4, 0x3e, 13, 5, 0x41, 0};
    s3_hci_on_rx_from_ctrl(stale_ltk, sizeof(stale_ltk));
    CHECK_EQ(g_s3.hci_cmd_cnt, cmds_ltk, "s3_ignore_stale_ltk_req");
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_no_llcp_hold_on_stale_ltk");
    /* Valid-handle LTK request arms LLCP Phase-1 hold across encryption start */
    u8 valid_ltk[16] = {4, 0x3e, 13, 5, 0x40, 0};
    s3_hci_on_rx_from_ctrl(valid_ltk, sizeof(valid_ltk));
    CHECK_EQ(g_s3.hci_cmd_cnt, cmds_ltk + 1u, "s3_valid_ltk_reply");
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 32500u, "s3_arm_llcp_hold_on_ltk_req");
    s3_hci_on_rx_from_ctrl(enc_chg, sizeof(enc_chg));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_clear_ltk_llcp_hold_on_enc_chg");
    /* Shorter rename must NUL-terminate GAP device_name (no stale tail chars) */
    hal_ble_update_name("VeryLongBoardName", 0);
    hal_ble_update_name("Hi", 0);
    const u8 rd_name[3] = { 0x0A, 0x03, 0x00 }; /* ATT Read Req handle 3 (GAP Name) */
    s3_inject_acl_att(0x0040, rd_name, sizeof(rd_name), 0);
    CHECK_EQ(g_s3.acl_l2cap[4], 0x0Bu, "s3_read_name_rsp");
    CHECK_EQ(g_s3.acl_l2cap_len, 4u + 1u + 11u, "s3_short_name_nul_trimmed"); /* "MeshCore-Hi" = 11B */
    /* Connected RFPLL tracking: quiet >=60s link without boost/hold runs thermal check */
    g_s3_coex_bt_boost_ms = 0u;
    g_s3_coex_llcp_hold_ms = 0u;
    g_s3_ble_sched_pend = 0u;
    g_s3_coex_phase = 1u;
    hal_ble_poll(62000u);
    CHECK_EQ(s3_track_calls, before + 1u, "s3_long_conn_idle_retune");
    before = s3_track_calls;
    /* Disconnect also clears any pending LLCP hold */
    g_s3_coex_llcp_hold_ms = 63000u;
    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_clear_llcp_hold_on_disconnect");
    /* Disconnected LTK request must be ignored without arming LLCP hold */
    cmds_ltk = g_s3.hci_cmd_cnt;
    stale_ltk[4] = 0x40;
    s3_hci_on_rx_from_ctrl(stale_ltk, sizeof(stale_ltk));
    CHECK_EQ(g_s3.hci_cmd_cnt, cmds_ltk, "s3_ignore_disconnected_ltk_req");
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u, "s3_no_llcp_hold_on_disconn_ltk");
    s3_hci_on_rx_from_ctrl(params, sizeof(params));
    CHECK_EQ(g_s3.hci_cmd_cnt, cmds_ltk, "s3_ignore_disconnected_params");
    hal_ble_poll(78050u);
    CHECK_EQ(s3_track_calls, before, "s3_wait_for_advertising");
    g_s3_ble_sched_pend = 1;
    hal_ble_poll(78051u);
    CHECK_EQ(s3_track_calls, before, "s3_run_pending_work_first");
    g_s3_ble_sched_pend = 0;
    g_s3_coex_phase = 0;
    hal_ble_poll(78052u);
    CHECK_EQ(s3_track_calls, before, "s3_no_retune_on_wifi");
    g_s3_coex_phase = 1;
    hal_ble_poll(78053u);
    CHECK_EQ(s3_track_calls, before + 1u, "s3_idle_retune");
    hal_ble_poll(79000u);
    CHECK_EQ(s3_track_calls, before + 1u, "s3_no_catchup_burst");
    /* Connected post-event RFPLL tracking gate: with live g_xt_irq_rwble active,
     * defer mid-interval and while _s3_et_is_active()!=0, fire right after event finishes. */
    s3_hci_on_rx_from_ctrl(conn, sizeof(conn));
    g_s3_coex_bt_boost_ms = 0u;
    g_s3_coex_llcp_hold_ms = 0u;
    g_s3_ble_sched_pend = 0u;
    g_s3_coex_phase = 1u;
    g_xt_irq_rwble = 100u;
    before = s3_track_calls;
    hal_ble_poll(138000u); /* < 60s since 78053 -> syncs prev_irq = 100 */
    CHECK_EQ(s3_track_calls, before, "s3_post_evt_wait_60s");
    hal_ble_poll(140000u); /* >= 60s, but cur_irq == prev_irq (mid-interval) -> defer */
    CHECK_EQ(s3_track_calls, before, "s3_post_evt_defer_mid_interval");
    g_xt_irq_rwble = 101u;
    s3_et_busy = 1u;
    hal_ble_poll(140001u); /* event started, ET still active -> defer without advancing prev_irq */
    CHECK_EQ(s3_track_calls, before, "s3_post_evt_defer_et_busy");
    s3_et_busy = 0u;
    hal_ble_poll(140002u); /* event completed (cur_irq != prev_irq && ET idle) -> fire! */
    CHECK_EQ(s3_track_calls, before + 1u, "s3_post_evt_fire_after_end");
    g_xt_irq_rwble = 0u;
    hal_ble_stop();
    t_pass("xtensa_s3_defer_tracking_llcp_hold_and_stale_params");
}

/* 250 ms samples. Three outages model the Heltec V4 trace. The stall limit is
 * 3/4 of the supervision timeout (+250 ms), so the first restart lands before
 * the phone's own 5 s supervision timeout. The rolling budget (30 s spacing,
 * three per 120 s, a third only for a renewed/ready link) is unchanged. */
static void recovery_trace(u32 origin, u32 renew, u32 ready) {
    McBleRecovery s;
    memset(&s, 0, sizeof(s));
    s.supervision_ms = 5000u;
    const u32 lim   = mc_ble_stall_limit(5000u);
    const u32 r1    = 10000u + lim;             /* first outage starts after t = 10 s */
    const u32 r2    = r1 + 30000u;              /* second outage waits for the 30 s spacing */
    const u32 last  = r1 + 120000u;             /* the oldest restart leaves the 120 s window */
    const u32 third = (renew && ready) ? 77000u + lim : last;
    u32 irq = 0u, hci = 0u, epoch = 1u;
    for (u32 t = 0; t <= last; t += 250u) {
        if (t <= 10000u || (t > r1 && t <= 30000u) ||
            (t > r2 && t <= 77000u) ||
            (third != last && t > third && t <= 100000u)) {
            irq += 25u;
            ++hci;
        }
        if (t == 102000u || t == 132000u) irq += 2u;
        u32 action = mc_ble_recovery_tick(&s, origin + t, irq, hci, 1, 1, 0, 0, epoch, ready);
        u32 expected = (t == r1 || t == r2 || t == third || t == last)
                      ? MC_BLE_RECOVERY_RESTART : MC_BLE_RECOVERY_NONE;
        CHECK_EQ(action, expected, "s3_rolling_restart_limit");
        if (action == MC_BLE_RECOVERY_RESTART && renew) ++epoch;
    }
}

static void xtensa_test_recovery(void) {
    recovery_trace(0u, 1u, 1u);
    recovery_trace(0xffff0000u, 1u, 1u);
    recovery_trace(0u, 0u, 1u);
    recovery_trace(0u, 1u, 0u);
    t_pass("xtensa_s3_recovery_rolling_window_epoch_and_wrap");

    McBleRecovery s;
    memset(&s, 0, sizeof(s));
    s.supervision_ms = 5000u;
    const u32 lim = mc_ble_stall_limit(5000u);
    for (u32 t = 0; t <= 120000u; t += 250u)
        CHECK_EQ(mc_ble_recovery_tick(&s, t, t, 0, 1, 1, 0, 0, 1, 1), 0u, "s3_live_silent_app");
    for (u32 t = 120250u; t <= 120000u + lim; t += 250u) {
        s.defer_actions = (t % 2000u == 0u);
        CHECK_EQ(mc_ble_recovery_tick(&s, t, 120000, 0, 1, 1, 0, 0, 1, 1), 0u, "s3_wait_usb_boundary");
    }
    s.defer_actions = 0u;
    CHECK_EQ(mc_ble_recovery_tick(&s, 120250u + lim, 120000, 0, 1, 1, 0, 0, 1, 1),
             MC_BLE_RECOVERY_RESTART, "s3_usb_did_not_erase_progress");
    t_pass("xtensa_s3_recovery_live_irq_and_partial_usb");

    memset(&s, 0, sizeof(s));
    CHECK_EQ(mc_ble_stall_limit(5000u), 4000u, "s3_stall_before_5s_supervision");
    CHECK_EQ(mc_ble_stall_limit(720u), 1000u, "s3_stall_floor_1s");
    CHECK_EQ(mc_ble_stall_limit(32000u), 24250u, "s3_max_supervision");
    CHECK_EQ(mc_ble_stall_limit(0u), 40000u, "s3_unknown_supervision");
    for (u32 t = 0; t <= 45000u; t += 250u)
        CHECK_EQ(mc_ble_recovery_tick(&s, t, 1, 1, t < 7500u, 1, 0, 0, 1, 1), 0u, "s3_guard");
    for (u32 t = 45250u; t < 85250u; t += 250u)
        CHECK_EQ(mc_ble_recovery_tick(&s, t, 1, 1, 1, 1, 0, 0, 1, 1), 0u, "s3_after_guard");
    CHECK_EQ(mc_ble_recovery_tick(&s, 85250u, 1, 1, 1, 1, 0, 0, 1, 1),
             MC_BLE_RECOVERY_RESTART, "s3_after_guard_unknown_timeout");
    t_pass("xtensa_s3_recovery_guard_and_supervision");

    memset(&s, 0, sizeof(s));
    for (u32 t = 0; t <= 19250u; t += 250u) {
        u32 action = mc_ble_recovery_tick(&s, t, t <= 1000u ? t : 1000u, 0,
                                          1, 0, 1, t == 19000u, 1, 0);
        u32 expected = t == 9000u ? MC_BLE_RECOVERY_REARM :
                       (t == 19250u ? MC_BLE_RECOVERY_RESTART : MC_BLE_RECOVERY_NONE);
        CHECK_EQ(action, expected, "s3_preserve_idle_grace_and_pending");
    }
    t_pass("xtensa_s3_recovery_advertising");

    /* S3_ADV_COOLDOWN (advertising==0, pending==3, after_soft==0) must escalate to RESTART at 8s */
    memset(&s, 0, sizeof(s));
    for (u32 t = 0; t <= 9000u; t += 250u) {
        u32 adv = (t <= 1000u) ? 1u : 0u;
        u32 pend = (t <= 1000u) ? 0u : (t < 2000u ? 50u : 3u);
        u32 action = mc_ble_recovery_tick(&s, t, t <= 1000u ? t : 1000u, 0,
                                          1, 0, adv, pend, 1, 0);
        u32 expected = (t == 9000u) ? MC_BLE_RECOVERY_RESTART : MC_BLE_RECOVERY_NONE;
        CHECK_EQ(action, expected, "s3_adv_cooldown_escalates_restart");
    }
    t_pass("xtensa_s3_recovery_adv_cooldown");
}

/* ---- Link fixes: conn param request, MTU request, credit-safe replies,
 *      RWBLE wedge self-recovery and the flash guard ---- */
u8 g_s3_em_et[256] __attribute__((aligned(16)));    /* weak in ble_s3_hci.inc */
extern u32  g_s3_ble_wedge_cnt;
extern void hal_s3_ble_flash_quiet(void);

static void s3_connect_as(u16 handle, const u8 *peer6, u16 intv_units, u8 type) {
    u8 evt[34] = {4, 0x3e};
    u8 n = (type >= 2) ? 34 : 22;
    evt[2] = n - 3;
    evt[3] = (type >= 2) ? 0x0a : 1;
    wr_le16(evt + 5, handle);
    evt[7] = 0x01; evt[8] = type;
    memcpy(evt + 9, peer6, 6);
    wr_le16(evt + n - 7, intv_units);
    wr_le16(evt + n - 3, 500);                       /* 5000 ms supervision */
    s3_hci_on_rx_from_ctrl(evt, n);
}

static void s3_connect(u16 handle, const u8 *peer6, u16 intv_units) {
    s3_connect_as(handle, peer6, intv_units, 0);
}

static void s3_enc_on(u16 handle) {
    u8 e[7] = { 4, 0x08, 4, 0, (u8)handle, (u8)(handle >> 8), 1 };
    s3_hci_on_rx_from_ctrl(e, 7);
}

static void s3_disconnect(u16 handle) {
    u8 d[7] = { 4, 0x05, 4, 0, (u8)handle, (u8)(handle >> 8), 0x13 };
    s3_hci_on_rx_from_ctrl(d, 7);
}

/* Reconnect through H4 events only. A matching address, successful encryption
 * without an LTK reply, and an LTK reply alone are all insufficient. */
static void s3_ltk_request(u16 handle, const u8 *key) {
    u8 req[16] = {4, 0x3e, 13, 5};
    wr_le16(req + 4, handle);
    u32 before = g_s3.hci_cmd_cnt;
    s3_hci_on_rx_from_ctrl(req, sizeof(req));
    CHECK_EQ(g_s3.hci_cmd_cnt, before + 1, "cccd_ltk_reply_count");
    CHECK_EQ(g_s3.last_cmd_op, key ? 0x201a : 0x201b, "cccd_ltk_reply");
    if (key) CHECK_MEM(g_s3.last_cmd_pkt + 6, key, 16, "cccd_same_ltk");
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_not_before_encryption");
}

static void s3_cccd_write(u16 handle, u8 opcode, u16 value) {
    u8 write[5] = {opcode, 12, 0};
    wr_le16(write + 3, value);
    s3_inject_acl_att(handle, write, sizeof(write), 0);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, value & 1, "cccd_write_accepted");
}

static void xtensa_test_llcp_boundaries(void) {
    extern u32 g_s3_conn_intv_ms;
    const u8 peer[6] = {1,2,3,4,5,6};
    u8 params[14] = {4,0x3e,11,6,0x33,0,6,0,12,0,0,0,0xf4,1};
    u8 update[13] = {4,0x3e,10,3,0,0x33,0,6,0,0,0,10,0};
    const u8 stale_ltk[16] = {4,0x3e,13,5,0x33,0x10};
    const u8 stale_disc[7] = {4,5,4,0,0x33,0x10,8};
    const u8 stale_refresh[6] = {4,0x30,3,0,0x34,0};
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("LLCP", 123456, 0, 0, 0), 1, "llcp_start");
    hal_ble_poll(0u - 650u);
    s3_connect_as(0x33, peer, 6, 4);
    CHECK_EQ(hal_ble_is_connected(), 0, "llcp_reserved_peer_type");
    s3_connect(0x0f00, peer, 6);
    CHECK_EQ(hal_ble_is_connected(), 0, "llcp_reserved_handle");
    s3_connect(0x1033, peer, 6);
    CHECK_EQ(hal_ble_is_connected(), 0, "llcp_no_high_bits_alias");
    s3_connect(0x33, peer, 6);
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0u - 450u, "llcp_initial_near_wrap");
    u32 cmds = g_s3.hci_cmd_cnt;
    params[5] = 0x10; /* reserved high bits are not ACL flags on HCI events */
    s3_hci_on_rx_from_ctrl(params, sizeof(params));
    s3_hci_on_rx_from_ctrl(stale_ltk, sizeof(stale_ltk));
    s3_hci_on_rx_from_ctrl(stale_disc, sizeof(stale_disc));
    CHECK_EQ(g_s3.hci_cmd_cnt, cmds, "llcp_reject_reserved_bits");
    CHECK_EQ(hal_ble_is_connected(), 1, "llcp_reject_reserved_disconnect");
    params[5] = 0;
    s3_hci_on_rx_from_ctrl(params, sizeof(params));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 1, "llcp_never_wrap_to_zero");
    s3_ltk_request(0x33, 0);
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 1, "llcp_shorter_hold_never_truncates");
    s3_hci_on_rx_from_ctrl(stale_refresh, sizeof(stale_refresh));
    update[4] = 8;
    s3_hci_on_rx_from_ctrl(update, sizeof(update));
    update[4] = 0;
    s3_hci_on_rx_from_ctrl(update, sizeof(update) - 1);
    CHECK_EQ(g_s3_supervision_ms, 5000, "llcp_unconfirmed_timeout_ignored");
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 1, "llcp_only_current_success_releases");
    /* Exercise every 16-bit decoder input, including reserved values.
     * These are field tests, not 65536 physically negotiated links. */
    for (u32 raw = 0; raw < 65536; raw++) {
        wr_le16(update + 7, (u16)raw);
        wr_le16(update + 11, (u16)raw);
        s3_hci_on_rx_from_ctrl(update, sizeof(update));
        CHECK_EQ(g_s3_supervision_ms, raw >= 10 && raw <= 3200 ? raw * 10 : 0,
                 "llcp_supervision_units");
        CHECK_EQ(g_s3_conn_intv_ms, raw >= 6 && raw <= 3200 ? (raw * 5) >> 2 : 0,
                 "llcp_interval_units");
    }
    wr_le16(update + 7, 3200);
    wr_le16(update + 11, 3200);
    s3_hci_on_rx_from_ctrl(update, sizeof(update));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0, "llcp_confirmed_released");
    s3_hci_on_rx_from_ctrl(params, sizeof(params));
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 1850, "llcp_2500_cap_crossing_wrap");
    s3_disconnect(0x33);
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0, "llcp_disconnect_released");
    hal_ble_stop();
    t_pass("xtensa_s3_llcp_wrap_and_65536_parameter_values");
}

static void xtensa_test_cccd_reconnect(void) {
    u8 bonds[4][50] = {{0}};
    for (u32 i = 0; i < 4; i++) {
        bonds[i][1] = (u8)(i + 1);
        bonds[i][6] = 0xd4;
        bonds[i][23] = (u8)(0x20 + i);
    }
    for (u32 i = 0; i < 16; i++) bonds[0][7+i] = (u8)(0xa0 + i);
    const u8 *addr = bonds[0] + 1, *key = bonds[0] + 23;
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("CCCD", 123456, (const u8 *)bonds, sizeof(bonds), 0), 1, "cccd_start");
    s3_connect(1, addr, 6);
    s3_ltk_request(1, key);
    s3_enc_on(1);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 2, "cccd_initial_off");
    const u8 *packed;
    CHECK_EQ(hal_ble_take_bonds_dirty(&packed), sizeof(bonds), "cccd_lru_export");
    CHECK_MEM(packed + 150, bonds[0], 50, "cccd_lru_moved_key");
    CHECK_MEM(packed, (const u8 *)bonds + 50, 150, "cccd_lru_unchanged_others");
    s3_cccd_write(1, 0x12, 1);
    CHECK_EQ(hal_ble_take_bonds_dirty(&packed), 0, "cccd_no_extra_flash_write");
    u32 diag[4];
    u8 disc[7] = {4, 5, 4, 0, 2, 0, 8};
    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    CHECK_EQ(hal_ble_is_connected(), 1, "supervision_stale_handle");
    disc[4] = 1; disc[3] = 8;
    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    CHECK_EQ(hal_ble_is_connected(), 1, "supervision_disconnect_failed");
    CHECK_EQ(g_s3_supervision_ms, 5000, "supervision_still_live");
    disc[3] = 0;
    s3_hci_on_rx_from_ctrl(disc, sizeof(disc));
    hal_ble_diag(diag);
    CHECK_EQ(diag[1] >> 24, 8, "supervision_reason_08");
    CHECK_EQ(diag[3] >> 24, 8, "supervision_event_reason");
    CHECK_EQ(g_s3_supervision_ms, 0, "supervision_expired");
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 0, "supervision_releases_llcp");
    t_pass("xtensa_s3_supervision_timeout_08");

    for (u32 i = 1; i < 4; i++) {
        s3_connect(1, bonds[i] + 1, 6); /* same handle, different LRU slot */
        s3_ltk_request(1, bonds[i] + 23);
        s3_enc_on(1);
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 2, "cccd_no_crossover");
        s3_disconnect(1);
    }
    s3_connect(2, addr, 6);
    s3_enc_on(2);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_requires_ltk");
    s3_disconnect(2);
    s3_connect(3, addr, 6);
    g_s3.hci_cmd_rc = 1;
    s3_ltk_request(3, key);
    g_s3.hci_cmd_rc = 0;
    s3_enc_on(3);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_ltk_send_failed");
    s3_disconnect(3);
    s3_connect(4, addr, 6);
    s3_ltk_request(4, key);
    const u8 fail[7] = {4, 8, 4, 5, 4, 0, 1};
    s3_hci_on_rx_from_ctrl(fail, sizeof(fail));
    CHECK_EQ(g_s3.last_cmd_op, 0x0406, "cccd_failed_enc_disconnect");
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 0, "cccd_failed_enc");
    s3_enc_on(4);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_late_enc");
    s3_disconnect(4);
    s3_connect(5, addr, 6);
    s3_ltk_request(5, key);
    const u8 reject[9] = {4, 0x0e, 6, 1, 0x1a, 0x20, 0x0c, 5, 0};
    s3_hci_on_rx_from_ctrl(reject, sizeof(reject));
    s3_enc_on(5);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_command_failed");
    s3_disconnect(5);
    s3_connect_as(5, addr, 6, 1); /* public address bytes presented as random */
    s3_ltk_request(5, key);
    s3_enc_on(5);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_random_alias");
    s3_disconnect(5);
    t_pass("xtensa_s3_cccd_requires_confirmed_bond");

    /* Use the stack's standard RPA generator and two successive prands. */
    u8 irk[16], prand[3] = {0x5a, 0x12, 0x34}, hash[3], rpa[6];
    for (u32 i = 0; i < 16; i++) irk[i] = bonds[0][22-i];
    for (u32 i = 0; i < 2; i++) {
        prand[2]++;
        mc_ble_ah(irk, prand, hash);
        for (u32 j = 0; j < 3; j++) { rpa[j] = hash[2-j]; rpa[j+3] = prand[2-j]; }
        s3_connect_as(6, rpa, 6, 1);
        s3_ltk_request(6, key);
        u32 hold = g_s3_coex_llcp_hold_ms;
        CHECK(hold, "cccd_llcp_armed");
        s3_hci_on_rx_from_ctrl(reject, sizeof(reject)); /* late response for 5 */
        const u8 malformed[7] = {4, 8, 4, 0, 6, 0, 2};
        s3_hci_on_rx_from_ctrl(malformed, sizeof(malformed));
        CHECK_EQ(g_s3_coex_llcp_hold_ms, hold, "cccd_malformed_enc_keeps_hold");
        s3_enc_on(5);
        CHECK_EQ(g_s3_coex_llcp_hold_ms, hold, "cccd_stale_enc_keeps_hold");
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 0, "cccd_stale_enc");
        const u8 deny[5] = {0x12, 12, 0, 0, 0};
        s3_inject_acl_att(6, deny, sizeof(deny), 0);
        CHECK_EQ(g_s3.acl_l2cap[4], 1, "cccd_unencrypted_write_denied");
        s3_enc_on(6);
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 3, "cccd_resolved_rpa");
        CHECK_EQ(g_s3_coex_llcp_hold_ms, 0, "cccd_enc_releases_llcp");
        CHECK_EQ(g_s3_coex_bt_boost_ms, 0, "cccd_resume_tdm");
        CHECK_EQ(g_s3.acl_l2cap[4], 2, "cccd_restore_mtu_req");
        CHECK_EQ(hal_ble_tx_has_room(), 0, "cccd_wait_mtu");
        const u8 mtu[3] = {3, 247, 0};
        s3_inject_acl_att(6, mtu, sizeof(mtu), 0);
        CHECK_EQ(hal_ble_tx_has_room(), 1, "cccd_after_mtu");
        CHECK_EQ(hal_ble_send_frame(mtu, sizeof(mtu)), 1, "cccd_restored_notify");
        CHECK_EQ(g_s3.acl_l2cap[4], 0x1b, "cccd_notify_pdu");
        s3_disconnect(6);
    }
    rpa[0] ^= 0x80;
    s3_connect_as(6, rpa, 6, 1);
    s3_ltk_request(6, 0);
    s3_enc_on(6);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_unresolved_rpa");
    s3_disconnect(6);
    t_pass("xtensa_s3_cccd_irk_rotation_and_nus");

    s3_connect_as(6, addr, 6, 2);
    s3_ltk_request(6, key);
    s3_enc_on(6);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 1, "cccd_resolved_public_id");
    s3_cccd_write(6, 0x12, 0);
    s3_enc_on(6);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_no_rearm_on_duplicate");
    s3_disconnect(6);
    s3_connect(6, addr, 6);
    s3_ltk_request(6, key);
    s3_enc_on(6);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_unsubscribe_persists");
    s3_cccd_write(6, 0x52, 1);
    s3_disconnect(6);
    t_pass("xtensa_s3_cccd_resolved_public_and_unsubscribe");

    /* Exercise every CCCD low byte alongside alternating LRU moves. */
    u8 expected[4] = {1,0,0,0};
    for (u32 i = 0; i < 1024; ++i) {
        u32 idx = i & 3u;
        s3_connect(7, bonds[idx] + 1, 6);
        s3_ltk_request(7, bonds[idx] + 23);
        s3_enc_on(7);
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, expected[idx], "cccd_lru");
        u16 value = (u16)(i >> 2);
        s3_cccd_write(7, (i & 1) ? 0x52 : 0x12, value);
        expected[idx] = (value == 1);
        s3_enc_on(7); /* duplicate must not undo unsubscribe */
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, value & 1, "cccd_duplicate_enc");
        s3_disconnect(7);
    }
    s3_connect(8, addr, 6);
    s3_ltk_request(8, key);
    s3_enc_on(8);
    s3_cccd_write(8, 0x52, 1);
    const u8 disable[7] = {4, 8, 4, 0, 8, 0, 0};
    s3_hci_on_rx_from_ctrl(disable, sizeof(disable));
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 0, "cccd_disable");
    s3_disconnect(8);
    hal_ble_stop();
    CHECK_EQ(hal_ble_start("CCCD", 123456, (const u8 *)bonds, sizeof(bonds), 0), 1, "cccd_reload");
    s3_connect(9, addr, 6);
    s3_ltk_request(9, key);
    s3_enc_on(9);
    CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_reload_empty");
    s3_disconnect(9);
    hal_ble_stop();
    t_pass("xtensa_s3_cccd_lru_unsubscribe_and_reload");
}

static void xtensa_test_cccd_static_identity(void) {
    u8 record[50] = {1, 1, 2, 3, 4, 5, 0xd5};
    record[23] = 7;
    memset(record + 39, 0xff, 11); /* garbage in the legacy reserved area */
    for (u32 kind = 0; kind < 4; kind++) {
        record[6] = (u8)(0x15 | (kind << 6));
        s3_sim_reset();
        CHECK_EQ(hal_ble_start("CCCD", 123456, record, 50, 0), 1, "cccd_random_start");
        s3_connect_as(1, record + 1, 12, 1);
        s3_ltk_request(1, record + 23);
        s3_enc_on(1);
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, 0, "cccd_no_garbage_import");
        s3_cccd_write(1, 0x52, 1);
        s3_disconnect(1);
        for (u32 type = 0; type < 4; type++) {
            s3_connect_as(2, record + 1, 12, (u8)type);
            s3_ltk_request(2, record + 23);
            s3_enc_on(2);
            CHECK_EQ(hal_s3_ble_link_info() >> 16 & 1, kind == 3 && (type & 1),
                     "cccd_static_identity_requires_type");
            s3_disconnect(2);
        }
        hal_ble_stop();
    }
    t_pass("xtensa_s3_cccd_typed_static_random_and_reserved_bytes");
}

/* Peer for the transport test, using exactly the SMP primitives exercised
 * by test_ble.c. Every incoming and outgoing PDU crosses the real H4 bridge. */
static const u8 *s3_smp(const u8 *pdu, u32 len, u8 reply) {
    u32 before = g_s3.acl_frag_cnt;
    s3_inject_l2cap(1, 6, pdu, len, 1);
    if (reply) {
        CHECK(g_s3.acl_frag_cnt > before, "cccd_smp_reply_sent");
        CHECK_EQ(rd_le16(g_s3.acl_l2cap + 2), 6, "cccd_smp_cid");
        CHECK_EQ(g_s3.acl_l2cap[4], reply, "cccd_smp_opcode");
        u8 completed[8] = {4, 0x13, 5, 1, 1, 0};
        wr_le16(completed + 6, (u16)(g_s3.acl_frag_cnt - before));
        s3_hci_on_rx_from_ctrl(completed, sizeof(completed));
    }
    return g_s3.acl_l2cap + 4;
}

static void xtensa_test_cccd_pairing(void) {
    const u8 peer[6] = {0x13,0x24,0x35,0x46,0x57,0x68};
    const u8 *packed, *rsp;
    u8 prior[50] = {0}, key[16];
    s3_sim_reset();
    CHECK_EQ(hal_ble_start("CCCD", 123456, 0, 0, 0), 1, "cccd_smp_start");
    for (u32 distribute = 0; distribute <= 1; ++distribute) {
        /* Same address, second handshake deliberately replaces the bond. */
        s3_connect(1, peer, 6);
        u8 req[65] = {1, 2, 0, 0x0d, 16, (u8)(distribute * 2), 0};
        s3_smp(req, 7, 2);
        u8 sk[32] = {0x31}, pk[64], remote[64], dh[32];
        sk[31] = (u8)(1 + distribute);
        CHECK_EQ(mc_p256_pubkey(sk, pk), 1, "cccd_smp_peer_key");
        req[0] = 12;
        ble_flip_copy(req + 1, pk, 32);
        ble_flip_copy(req + 33, pk + 32, 32);
        rsp = s3_smp(req, 65, 12);
        ble_flip_copy(remote, rsp + 1, 32);
        ble_flip_copy(remote + 32, rsp + 33, 32);
        CHECK_EQ(mc_p256_ecdh(sk, remote, dh), 1, "cccd_smp_dh");
        u8 na[16], nb[16], check[16];
        for (u32 bit = 0; bit < 20; ++bit) {
            memset(na, (u8)(0x40 + bit), 16);
            mc_ble_f4(pk, remote, na, (u8)(0x80 | ((123456u >> bit) & 1)), check);
            req[0] = 3;
            ble_flip_copy(req + 1, check, 16);
            s3_smp(req, 17, 3);
            req[0] = 4;
            ble_flip_copy(req + 1, na, 16);
            rsp = s3_smp(req, 17, 4);
            ble_flip_copy(nb, rsp + 1, 16);
        }
        u8 a1[7] = {0}, a2[7] = {0}, mk[16], ltk[16], pin[16] = {0};
        const u8 io[3] = {0x0d,0,2};
        ble_flip_copy(a1 + 1, peer, 6);
        ble_flip_copy(a2 + 1, g_s3_ble_bdaddr, 6);
        mc_ble_f5(dh, na, nb, a1, a2, mk, ltk);
        wr_be32(pin + 12, 123456);
        mc_ble_f6(mk, na, nb, pin, io, a1, a2, check);
        req[0] = 13;
        ble_flip_copy(req + 1, check, 16);
        s3_smp(req, 17, 13);
        ble_flip_copy(key, ltk, 16);
        CHECK(memcmp(prior + 23, key, 16), "cccd_smp_key_changed");
        s3_ltk_request(1, key);
        s3_enc_on(1);
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 2, "cccd_fresh_no_inheritance");
        s3_cccd_write(1, 0x12, 1);
        if (distribute) {
            /* The client wrote its CCCD before finishing identity distribution. */
            req[0] = 8; memset(req + 1, 0xa5, 16);
            s3_smp(req, 17, 0);
            req[0] = 9; req[1] = 0; memcpy(req + 2, peer, 6);
            s3_smp(req, 8, 0);
        }
        CHECK_EQ(hal_ble_take_bonds_dirty(&packed), 50, "cccd_smp_export");
        CHECK_MEM(packed + 1, peer, 6, "cccd_smp_identity");
        CHECK_MEM(packed + 23, key, 16, "cccd_smp_ltk");
        for (u32 i = 39; i < 50; i++) CHECK_EQ(packed[i], 0, "cccd_no_persistent_marker");
        memcpy(prior, packed, 50);
        s3_disconnect(1);
        s3_connect(2, peer, 6);
        s3_ltk_request(2, key);
        s3_enc_on(2);
        CHECK_EQ(hal_s3_ble_link_info() >> 16 & 3, 3, "cccd_fresh_restores");
        s3_cccd_write(2, 0x12, 0);
        u32 dirty = 1;
        CHECK_EQ(hal_s3_ble_snapshot_bonds(&packed, &dirty), 50, "cccd_smp_snapshot");
        CHECK_EQ(dirty, 0, "cccd_smp_no_extra_save");
        CHECK_MEM(prior, packed, 50, "cccd_smp_unsubscribe_preserves_export");
        s3_cccd_write(2, 0x52, 1);
        s3_disconnect(2);
    }
    hal_ble_stop();
    t_pass("xtensa_s3_cccd_full_smp_repair_and_late_identity");
}

static void xtensa_test_bond_replacement(void) {
    BleHost host;
    u8 addr[6] = {0}, key[16] = {0};
    mc_ble_init(&host, addr, 123456);
    for (u32 i = 1; i <= 4; ++i) {
        addr[0] = key[0] = (u8)i;
        u32 slot = mc_ble_add_bond(&host, 0, addr, key, 0);
        CHECK_EQ(slot, i-1, "cccd_add_slot");
        host.bonds[slot].notify = 1;
    }
    host.notify_bond = 42;
    key[0] = 5;
    u32 slot = mc_ble_add_bond(&host, 0, addr, key, 0);
    CHECK_EQ(slot, 3, "cccd_replace_same_slot");
    CHECK_EQ(host.bonds[slot].notify, 0, "cccd_replace_key");
    CHECK_EQ(host.notify_bond, 0, "cccd_invalidate_selection");
    host.bonds[slot].notify = 1;
    addr[0] = key[0] = 6;
    slot = mc_ble_add_bond(&host, 0, addr, key, 0);
    CHECK_EQ(host.bonds[slot].notify, 0, "cccd_evicted");
    CHECK_EQ(host.bonds[2].notify, 1, "cccd_lru_retained");
    t_pass("xtensa_s3_cccd_replacement_and_eviction");
}

static void xtensa_test_link_fixes(void) {
    s3_sim_reset();
    memset(g_s3_em_et, 0, sizeof(g_s3_em_et));
    u8 bond[50];
    memset(bond, 0, sizeof(bond));
    bond[1]=0x31; bond[2]=0x42; bond[3]=0x53; bond[4]=0x64; bond[5]=0x75; bond[6]=0x86;
    for (u32 i = 0; i < 16; i++) bond[23 + i] = (u8)(0xA0 + i);
    CHECK_EQ(hal_ble_start("Fix", 123456, bond, 50, 0), 1u, "fix_start");
    hal_ble_poll(1000u);
    const u8 peer[6] = { 1, 2, 3, 4, 5, 6 };

    /* 1. L2CAP Connection Parameter Update Request, once per link, 2 s after encryption */
    s3_connect(0x0040, peer, 24);                    /* 30 ms: outside 45..60 ms */
    s3_enc_on(0x0040);
    u32 frags = g_s3.acl_frag_cnt;
    hal_ble_poll(2500u);
    CHECK_EQ(g_s3.acl_frag_cnt, frags, "cpu_req_waits_2s");
    hal_ble_poll(3001u);
    static const u8 cpu[16] = { 12, 0, 5, 0, 0x12, 0x5A, 8, 0, 36, 0, 48, 0, 0, 0, 0xF4, 0x01 };
    CHECK_EQ(g_s3.acl_frag_cnt, frags + 1u, "cpu_req_sent");
    CHECK_EQ(g_s3.acl_l2cap_len, 16u, "cpu_req_len");
    CHECK_MEM(g_s3.acl_l2cap, cpu, 16, "cpu_req_pdu");
    frags = g_s3.acl_frag_cnt;
    hal_ble_poll(9000u);
    CHECK_EQ(g_s3.acl_frag_cnt, frags, "cpu_req_once_per_link");
    s3_disconnect(0x0040);
    hal_ble_poll(9100u);

    /* A link that already runs at 50 ms / 5 s is left alone */
    s3_connect(0x0041, peer, 40);
    s3_enc_on(0x0041);
    frags = g_s3.acl_frag_cnt;
    hal_ble_poll(11200u);
    CHECK_EQ(g_s3.acl_frag_cnt, frags, "cpu_req_skipped_when_params_ok");
    t_pass("xtensa_s3_conn_param_update_request");

    /* 2. Client subscribes without an MTU exchange -> we ask; replies wait for the answer */
    const u8 cccd_wr[5] = { 0x12, 0x0C, 0x00, 0x01, 0x00 };
    s3_inject_acl_att(0x0041, cccd_wr, 5, 0);
    CHECK(g_s3.acl_l2cap[4] == 0x02u && g_s3.acl_l2cap[5] == 0xFBu && g_s3.acl_l2cap[6] == 0x00u,
          "mtu_req_sent_after_cccd");
    CHECK_EQ(hal_ble_tx_has_room(), 0u, "mtu_req_holds_replies");
    const u8 mtu_rsp[3] = { 0x03, 185, 0 };
    frags = g_s3.acl_frag_cnt;
    s3_inject_acl_att(0x0041, mtu_rsp, 3, 0);
    CHECK_EQ(g_s3.acl_frag_cnt, frags, "mtu_rsp_not_answered");
    CHECK_EQ(hal_ble_tx_has_room(), 1u, "mtu_rsp_releases_replies");
    t_pass("xtensa_s3_peripheral_mtu_request");

    /* 3. Credit-safe control replies: a reply that needs more ROM ACL buffers than are
     *    free is parked and sent before any further notification once credits return. */
    u8 big[170];
    for (u32 i = 0; i < sizeof(big); i++) big[i] = (u8)i;
    const u8 nocp0[8] = { 0x04, 0x13, 5, 1, 0x41, 0x00, 12, 0 };  /* CCCD rsp + MTU req done */
    s3_hci_on_rx_from_ctrl(nocp0, 8);
    frags = g_s3.acl_frag_cnt;
    CHECK_EQ(hal_ble_send_frame(big, sizeof(big)), 1u, "credit_big_notify_queued");
    CHECK_EQ(g_s3.acl_frag_cnt, frags + 7u, "credit_big_notify_7_frags");   /* 5 credits left */
    u8 pw[155];
    pw[0] = 0x16; pw[1] = 0x09; pw[2] = 0x00; pw[3] = 0x00; pw[4] = 0x00;
    for (u32 i = 5; i < sizeof(pw); i++) pw[i] = (u8)(0x30 + (i & 15));
    frags = g_s3.acl_frag_cnt;
    s3_inject_acl_att(0x0041, pw, sizeof(pw), 1);     /* echo = 155B + 4 = 6 fragments */
    CHECK_EQ(g_s3.acl_frag_cnt, frags, "credit_reply_parked");
    const u8 small[4] = { 9, 8, 7, 6 };
    CHECK_EQ(hal_ble_send_frame(small, 4), 1u, "credit_small_notify_queued");
    CHECK_EQ(g_s3.acl_frag_cnt, frags, "credit_notify_waits_for_reply");
    const u8 nocp[8] = { 0x04, 0x13, 5, 1, 0x41, 0x00, 7, 0 };
    s3_hci_on_rx_from_ctrl(nocp, 8);
    CHECK_EQ(g_s3.acl_frag_cnt, frags + 6u, "credit_reply_sent_on_nocp");
    CHECK_EQ(g_s3.acl_l2cap[4], 0x17u, "credit_reply_is_prepare_write_rsp");
    CHECK_EQ(g_s3.acl_l2cap_len, 4u + sizeof(pw), "credit_reply_complete");
    CHECK_MEM(g_s3.acl_l2cap + 9, pw + 5, sizeof(pw) - 5u, "credit_reply_exact");
    const u8 exec_cancel[2] = { 0x18, 0x00 };
    s3_inject_acl_att(0x0041, exec_cancel, 2, 0);
    CHECK_EQ(g_s3.acl_l2cap[4], 0x19u, "credit_exec_rsp");
    const u8 nocp2[8] = { 0x04, 0x13, 5, 1, 0x41, 0x00, 12, 0 };
    s3_hci_on_rx_from_ctrl(nocp2, 8);
    hal_ble_poll(11300u);
    CHECK_EQ(g_s3.acl_l2cap[4], 0x1Bu, "credit_notify_after_reply");
    CHECK_MEM(g_s3.acl_l2cap + 7, small, 4, "credit_notify_exact");
    t_pass("xtensa_s3_credit_safe_control_replies");
    s3_disconnect(0x0041);
    hal_ble_poll(11400u);

    /* 4. RWBLE wedge: an EM_ET slot stuck in STARTED with a frozen RWBLE IRQ counter
     *    -> controller restarted by hal_ble_poll itself, bonds kept */
    s3_connect(0x0042, bond + 1, 40);
    g_xt_irq_rwble = 500u;
    g_s3_em_et[0] = 0x01u;                          /* used slot, READY: a normal future event */
    u32 stops = g_s3.ctrl_stop_cnt, starts = g_s3.ctrl_start_cnt;
    for (u32 t = 12000u; t <= 14000u; t += 100u) hal_ble_poll(t);
    CHECK_EQ(g_s3.ctrl_stop_cnt, stops, "wedge_ready_slot_ignored");
    g_s3_em_et[2 * 16] = 0x08u;                     /* slot 2 STARTED */
    hal_ble_poll(14100u);                            /* stuck slot seen: timer starts */
    hal_ble_poll(14500u);
    CHECK_EQ(g_s3.ctrl_stop_cnt, stops, "wedge_waits_500ms");
    g_xt_irq_rwble = 501u;                           /* an IRQ means the event is alive */
    hal_ble_poll(14700u);                            /* progress: timer reset */
    hal_ble_poll(14800u);                            /* timer restarts */
    hal_ble_poll(15200u);
    CHECK_EQ(g_s3.ctrl_stop_cnt, stops, "wedge_irq_progress_resets");
    hal_ble_poll(15301u);
    CHECK_EQ(g_s3.ctrl_stop_cnt, stops + 1u, "wedge_ctrl_stopped");
    CHECK_EQ(g_s3.ctrl_start_cnt, starts + 1u, "wedge_ctrl_restarted");
    CHECK_EQ(g_s3.last_cmd_op, 0x0406u, "wedge_disconnect_sent");
    CHECK_EQ(hal_ble_is_connected(), 0u, "wedge_link_dropped");
    CHECK_EQ(g_s3_ble_wedge_cnt, 1u, "wedge_counted");
    CHECK_EQ(g_s3_ble_adv_active, 1u, "wedge_readvertising");
    CHECK_MEM(g_s3.srsp_data + 2, "MeshCore-Fix", 12, "wedge_same_name");
    memset(g_s3_em_et, 0, sizeof(g_s3_em_et));
    s3_connect(0x0043, bond + 1, 40);
    u8 ltk_req[16] = { 4, 0x3e, 13, 5, 0x43, 0 };
    s3_hci_on_rx_from_ctrl(ltk_req, sizeof(ltk_req));
    CHECK_EQ(g_s3.last_cmd_op, 0x201Au, "wedge_bond_kept_ltk_reply");
    CHECK_MEM(g_s3.last_cmd_pkt + 6, bond + 23, 16, "wedge_bond_kept_ltk");
    s3_disconnect(0x0043);
    t_pass("xtensa_s3_rwble_wedge_self_recovery");

    /* 5. Flash guard: advertising stops for flash work and resumes 300 ms after it */
    hal_ble_poll(30000u);
    CHECK_EQ(g_s3_ble_adv_active, 1u, "quiet_adv_running");
    u32 adv_stops = g_s3.adv_stop_cnt, adv_starts = g_s3.adv_start_cnt;
    hal_s3_ble_flash_quiet();
    CHECK_EQ(g_s3.adv_stop_cnt, adv_stops + 1u, "quiet_stops_adv");
    CHECK_EQ(g_s3_ble_adv_active, 0u, "quiet_adv_off");
    hal_ble_poll(30200u);
    CHECK_EQ(g_s3.adv_start_cnt, adv_starts, "quiet_holds_adv");
    hal_s3_ble_flash_quiet();                        /* next write extends the hold to 30500 */
    CHECK_EQ(g_s3.adv_stop_cnt, adv_stops + 1u, "quiet_no_double_stop");
    hal_ble_poll(30400u);
    CHECK_EQ(g_s3.adv_start_cnt, adv_starts, "quiet_extended");
    hal_ble_poll(30501u);
    CHECK_EQ(g_s3.adv_start_cnt, adv_starts + 1u, "quiet_adv_resumes");
    s3_connect(0x0044, peer, 40);
    adv_stops = g_s3.adv_stop_cnt;
    hal_s3_ble_flash_quiet();
    CHECK_EQ(g_s3.adv_stop_cnt, adv_stops, "quiet_noop_when_connected");
    s3_disconnect(0x0044);
    t_pass("xtensa_s3_flash_guard_holds_advertising");

    /* A delayed update must not lend a different peer our shorter RF guard. */
    extern u32 g_s3_tdm_cadence, g_s3_conn_intv_ms;
    for (u32 i = 0; i < 4096; ++i) {
        u16 handle = (u16)(1u + (i & 0x7ffu));
        u16 units = (u16)(6 + (i & 63u));
        u8 update[13] = {4, 0x3e, 10, 3, 0, 0, 0, 20, 0, 0, 0, 0xf4, 1};
        s3_connect(handle, peer, units);
        CHECK_EQ(hal_ble_is_connected(), 1, "reconnected");
        CHECK_EQ(g_s3_tdm_cadence, 0, "fresh cadence");
        u32 period = ((u32)units * 5u) >> 2;
        CHECK_EQ(g_s3_conn_intv_ms, period, "fractional LE period");
        g_s3_tdm_cadence = 0u - period;
        wr_le16(update + 5, (u16)(handle - 1));
        s3_hci_on_rx_from_ctrl(update, sizeof(update));
        CHECK_EQ(g_s3_tdm_cadence, 0u - period, "ignore old handle");
        wr_le16(update + 5, handle);
        update[4] = 0x1e;
        s3_hci_on_rx_from_ctrl(update, sizeof(update));
        CHECK_EQ(g_s3_tdm_cadence, 0u - period, "failed update ignored");
        update[4] = 0;
        s3_hci_on_rx_from_ctrl(update, sizeof(update));
        CHECK_EQ(g_s3_tdm_cadence, 0, "confirmed update invalidates cadence");
        CHECK_EQ(g_s3_conn_intv_ms, 25, "updated interval");
        g_s3_tdm_cadence = 0u - 25u;
        s3_disconnect(handle);
        CHECK_EQ(g_s3_tdm_cadence, 0, "discard cadence at disconnect");
        CHECK_EQ(hal_ble_is_connected(), 0, "disconnect handled");
    }
    hal_ble_stop();
    t_pass("xtensa_s3_4096_reconnections_and_interval_updates");
}

static u32 g_m13_hook_mode = 0;
static u16 g_m13_hook_hdl  = 0;
static u32 g_m13_after_frags = 0;

static void s3_m13_poll_hook(void) {
    u32 mode = g_m13_hook_mode;
    if (!mode || g_s3.acl_frag_cnt <= g_m13_after_frags) return;
    g_m13_hook_mode = 0;
    if (mode == 1u) {
        /* Unsubscribe CCCD mid-drain */
        s3_cccd_write(g_m13_hook_hdl, 0x12u, 0u);
    } else if (mode == 2u) {
        /* Stage ATT Prepare Write on NUS RX handle 0x0009 mid-drain */
        const u8 prep[7] = { 0x16u, 0x09u, 0x00u, 0x00u, 0x00u, 0xAAu, 0xBBu };
        s3_inject_acl_att(g_m13_hook_hdl, prep, sizeof(prep), 0);
    } else if (mode == 3u) {
        /* Disconnect mid-drain */
        s3_disconnect(g_m13_hook_hdl);
    }
}

static void xtensa_test_m13_m17_regressions(void) {
    const u8 peer[6] = { 0x55, 0x44, 0x33, 0x22, 0x11, 0xC0 };
    const u8 f1[4]   = { 0x11, 0x22, 0x33, 0x44 };
    const u8 f2[4]   = { 0xDE, 0xAD, 0xBE, 0xEF };
    u32 log[16];

    s3_sim_reset();
    CHECK_EQ(hal_ble_start("M13M17", 123456u, 0, 0, 0), 1u, "m13_start");

    /* M17: s3_bt_track_rfpll re-arms g_s3_wifi_ch_pend = 1 only when Wi-Fi is up */
    hal_ble_poll(1000u);
    CHECK_EQ(g_s3_ble_adv_active, 1u, "m17_adv_up");
    g_s3_wifi_up = 1u;
    g_s3_wifi_ch_pend = 0u;
    u32 tracks = s3_track_calls;
    hal_ble_poll(16500u);
    CHECK_EQ(s3_track_calls, tracks + 1u, "m17_track_ran_wifi_up");
    CHECK_EQ(g_s3_wifi_ch_pend, 1u, "m17_track_rearms_wifi_ch_pend");
    g_s3_wifi_up = 0u;
    g_s3_wifi_ch_pend = 0u;
    hal_ble_poll(32000u);
    CHECK_EQ(s3_track_calls, tracks + 2u, "m17_track_ran_wifi_down");
    CHECK_EQ(g_s3_wifi_ch_pend, 0u, "m17_track_leaves_ch_pend_zero_when_wifi_down");
    t_pass("xtensa_s3_m17_rfpll_track_rearms_wifi_ch_pend");

    /* M13-A: CCCD=0 written mid-drain stops drain immediately without dropping frame #2 */
    const u8 prep_req[7]    = { 0x16u, 0x09u, 0x00u, 0x00u, 0x00u, 0xAAu, 0xBBu };
    const u8 exec_cancel[2] = { 0x18u, 0x00u };
    s3_connect(0x0045u, peer, 24u);
    s3_enc_on(0x0045u);
    const u8 mtu_req[3] = { 0x02u, 247u, 0u };
    s3_inject_acl_att(0x0045u, mtu_req, sizeof(mtu_req), 0);
    s3_cccd_write(0x0045u, 0x12u, 1u);
    /* Pause drain via ATT Prepare Write while queuing 2 frames, then release into poll */
    s3_inject_acl_att(0x0045u, prep_req, sizeof(prep_req), 0);
    CHECK_EQ(hal_ble_send_frame(f1, sizeof(f1)), 1u, "m13a_q1");
    CHECK_EQ(hal_ble_send_frame(f2, sizeof(f2)), 1u, "m13a_q2");
    hal_ble_log(log);
    CHECK_EQ((log[12] >> 8) & 0xFFu, 2u, "m13a_two_queued");
    s3_inject_acl_att(0x0045u, exec_cancel, sizeof(exec_cancel), 0);
    u32 frags_before  = g_s3.acl_frag_cnt;
    g_m13_after_frags = frags_before;
    g_s3_poll_hook    = s3_m13_poll_hook;
    g_m13_hook_hdl    = 0x0045u;
    g_m13_hook_mode   = 1u; /* flip CCCD=0 during s3_ble_ctrl_poll AFTER f1 is sent */
    hal_ble_poll(32100u);
    hal_ble_log(log);
    CHECK_EQ((log[12] >> 8) & 0xFFu, 1u, "m13a_f2_preserved_on_cccd0");
    CHECK_EQ(g_s3.acl_frag_cnt, frags_before + 2u, "m13a_only_f1_and_cccd_rsp_sent");
    /* Re-enable CCCD=1 -> f2 drains cleanly intact */
    s3_cccd_write(0x0045u, 0x12u, 1u);
    hal_ble_poll(32120u);
    hal_ble_log(log);
    CHECK_EQ((log[12] >> 8) & 0xFFu, 0u, "m13a_f2_drained_on_resubscribe");
    CHECK_EQ(g_s3.acl_l2cap[4], 0x1Bu, "m13a_f2_notify_op");
    CHECK_MEM(g_s3.acl_l2cap + 7, f2, sizeof(f2), "m13a_f2_payload_intact");

    /* M13-B: ATT Prepare Write staged mid-drain pauses drain without dropping frame #2 */
    const u8 nocp8[8] = { 0x04u, 0x13u, 5u, 1u, 0x45u, 0x00u, 8u, 0u };
    s3_hci_on_rx_from_ctrl(nocp8, sizeof(nocp8));
    s3_inject_acl_att(0x0045u, prep_req, sizeof(prep_req), 0);
    CHECK_EQ(hal_ble_send_frame(f1, sizeof(f1)), 1u, "m13b_q1");
    CHECK_EQ(hal_ble_send_frame(f2, sizeof(f2)), 1u, "m13b_q2");
    s3_inject_acl_att(0x0045u, exec_cancel, sizeof(exec_cancel), 0);
    g_m13_after_frags = g_s3.acl_frag_cnt;
    g_m13_hook_mode   = 2u; /* inject ATT Prepare Write during s3_ble_ctrl_poll AFTER f1 */
    hal_ble_poll(32200u);
    hal_ble_log(log);
    CHECK_EQ((log[12] >> 8) & 0xFFu, 1u, "m13b_f2_preserved_during_prep_write");
    s3_inject_acl_att(0x0045u, exec_cancel, sizeof(exec_cancel), 0);
    hal_ble_poll(32220u);
    hal_ble_log(log);
    CHECK_EQ((log[12] >> 8) & 0xFFu, 0u, "m13b_f2_drained_after_prep_cancel");
    CHECK_MEM(g_s3.acl_l2cap + 7, f2, sizeof(f2), "m13b_f2_payload_intact");

    /* M13-C: Peek-before-dequeue preserves tail & count when mc_ble_build_notify() returns 0 */
    s3_hci_on_rx_from_ctrl(nocp8, sizeof(nocp8));
    s3_inject_acl_att(0x0045u, prep_req, sizeof(prep_req), 0);
    u32 tail_before = g_s3_txq_tail;
    CHECK_EQ(hal_ble_send_frame(f2, sizeof(f2)), 1u, "m13c_q_f2");
    s3_inject_acl_att(0x0045u, exec_cancel, sizeof(exec_cancel), 0);
    u16 saved_mtu = rd_le16(g_s3_ble_host + BLE_OFF_MTU);
    wr_le16(g_s3_ble_host + BLE_OFF_MTU, 2u); /* forces mc_ble_build_notify() -> 0 */
    frags_before = g_s3.acl_frag_cnt;
    hal_ble_poll(32300u);
    hal_ble_log(log);
    CHECK_EQ((log[12] >> 8) & 0xFFu, 1u, "m13c_zero_drop_on_build_notify_0");
    CHECK_EQ(g_s3_txq_tail, tail_before, "m13c_tail_not_advanced");
    CHECK_EQ(g_s3.acl_frag_cnt, frags_before, "m13c_no_l2cap_tx");
    wr_le16(g_s3_ble_host + BLE_OFF_MTU, saved_mtu);
    hal_ble_poll(32320u);
    hal_ble_log(log);
    CHECK_EQ((log[12] >> 8) & 0xFFu, 0u, "m13c_drained_once_mtu_valid");
    CHECK_EQ(g_s3_txq_tail, (tail_before + 1u) & 31u, "m13c_tail_advanced_once");
    CHECK_MEM(g_s3.acl_l2cap + 7, f2, sizeof(f2), "m13c_payload_intact");

    /* M13-D: Disconnect mid-drain halts immediately before frame #2 */
    s3_hci_on_rx_from_ctrl(nocp8, sizeof(nocp8));
    s3_inject_acl_att(0x0045u, prep_req, sizeof(prep_req), 0);
    CHECK_EQ(hal_ble_send_frame(f1, sizeof(f1)), 1u, "m13d_q1");
    CHECK_EQ(hal_ble_send_frame(f2, sizeof(f2)), 1u, "m13d_q2");
    s3_inject_acl_att(0x0045u, exec_cancel, sizeof(exec_cancel), 0);
    frags_before      = g_s3.acl_frag_cnt;
    g_m13_after_frags = frags_before;
    g_m13_hook_mode   = 3u; /* disconnect AFTER f1 */
    hal_ble_poll(32400u);
    CHECK_EQ(hal_ble_is_connected(), 0u, "m13d_disconnected_mid_drain");
    CHECK_EQ(g_s3.acl_frag_cnt, frags_before + 1u, "m13d_only_f1_sent_not_f2");

    g_s3_poll_hook = 0;
    hal_ble_stop();
    t_pass("xtensa_s3_m13_txq_drain_guards_and_zero_drop");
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
    rv32_test_3_repeated_pairing_saved();
#elif defined(ARCH_XTENSA)
    xtensa_test_1_start_conn_ltk_and_enc();
    xtensa_test_2_acl_frag_nus_io_disc_and_stop();
    xtensa_test_link_maintenance();
    xtensa_test_recovery();
    xtensa_test_link_fixes();
    xtensa_test_llcp_boundaries();
    xtensa_test_cccd_reconnect();
    xtensa_test_cccd_static_identity();
    xtensa_test_bond_replacement();
    xtensa_test_cccd_pairing();
    xtensa_test_m13_m17_regressions();
#endif
    t_puts("=== ALL BLE DRIVER TESTS PASSED ===\n");
    sys_exit(0);
}
