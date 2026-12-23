/* ============================================================================
 * MeshCore Core — Repeater MCRS Flash Blob Loader & OTA Policy
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"
#include "mc_rs_prefs.h"

/* Optional cross-module symbols (weak so minimal QEMU suites link cleanly) */
extern i32  mc_storage_load_pair_safe(const FlashOps *fl, u32 a0, u32 a1, u8 *buf, u32 cap) __attribute__((weak));
extern u32  mc_storage_save_pair_safe(const FlashOps *fl, u32 a0, u32 a1, const u8 *buf, u32 len) __attribute__((weak));
extern u32  mc_timesync_get_mode(void) __attribute__((weak));
extern void mc_timesync_set_mode(u32 mode) __attribute__((weak));
extern void mc_timesync_set_key(const u8 *key32) __attribute__((weak));
extern void mc_timeserve_set_enabled(NodeState *node, u32 en) __attribute__((weak));
extern void mc_timeserve_set_beacons(u32 en) __attribute__((weak));
extern void mc_timeserve_set_server(const u8 *host, u32 len) __attribute__((weak));
extern u32  mc_acl_add(const u8 *pub6, u8 perm) __attribute__((weak));
extern u32  g_fem_lna_en __attribute__((weak));
extern u8   g_tserve[96] __attribute__((weak));
extern GpsCliCfg g_gps_cli_cfg __attribute__((weak));
extern u8   g_comp_ble_name[32] __attribute__((weak));

OtaPolicy g_rptr_ota_policy;
u8  g_rptr_ota_roots[128];
u8  g_rptr_ota_owners[128];
u8  g_rptr_wifi_ssid[36];
u8  g_rptr_wifi_pwd[68];
u32 g_rptr_wifi_en;
u32 g_rptr_wifi_ps = 1u;
u32 g_rptr_wifi_wpa3;     /* 1 = join WPA3 networks only */
u32 g_rptr_ble_en;
u8  g_rptr_mqtt_iata[16];
u32 g_rptr_mqtt_brokers;

extern void mc_spool_prefs_load_kv(const u8 *line) __attribute__((weak));
extern void mc_spool_prefs_save_kv(u8 *buf, u32 cap, u32 *pos) __attribute__((weak));

static const u8 *match_pfx(const u8 *line, const char *pfx) {
    while (*pfx) {
        if (*line != (u8)*pfx) {
            return NULL;
        }
        line++;
        pfx++;
    }
    return line;
}

static void copy_cstr(const u8 *src, u8 *dst, u32 max_chars) {
    u32 i = 0u;
    while (i < max_chars && src[i] != 0u) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = 0u;
}

static u32 parse_scaled(const u8 *s, u32 scale) {
    u32 val = 0u;
    while (*s >= '0' && *s <= '9') {
        val = val * 10u + (u32)(*s - '0');
        s++;
    }
    val *= scale;
    if (*s == '.') {
        s++;
        for (;;) {
            scale = mc_udiv32(scale, 10u);
            if (scale == 0u) break;
            u8 c = *s++;
            if (c < '0' || c > '9') break;
            val += (u32)(c - '0') * scale;
        }
    }
    return val;
}

static i32 parse_i32(const u8 *s) {
    bool neg = false;
    if (*s == '-') {
        neg = true;
        s++;
    }
    u32 val = 0u;
    while (*s >= '0' && *s <= '9') {
        val = val * 10u + (u32)(*s - '0');
        s++;
    }
    return neg ? -(i32)val : (i32)val;
}

static i32 hex_nib(u8 c) {
    if (c >= '0' && c <= '9') return (i32)(c - '0');
    c |= 0x20u;
    if (c >= 'a' && c <= 'f') return (i32)(c - 'a' + 10u);
    return -1;
}

static u32 parse_fps(const u8 *s, u8 *dst_4x32) {
    u32 cnt = 0u;
    while (cnt < 4u) {
        u8 *out = dst_4x32 + cnt * 32u;
        for (u32 i = 0u; i < 32u; i++) {
            i32 hi = hex_nib(s[0]);
            if (hi < 0) return cnt;
            i32 lo = hex_nib(s[1]);
            if (lo < 0) return cnt;
            out[i] = (u8)((hi << 4) | lo);
            s += 2;
        }
        cnt++;
        if (*s != ',') break;
        s++;
    }
    return cnt;
}

#ifndef MCFW_COUNTER
#define MCFW_COUNTER 0u
#endif

u32 mc_repeater_load_mcrs_flash(NodeState *node, const FlashOps *fl, u32 data_base, u8 *scratch_4k) {
    u32 got_id = 0u;

    memset(&g_rptr_ota_policy, 0, sizeof(g_rptr_ota_policy));
    g_rptr_ota_policy.roots     = g_rptr_ota_roots;
    g_rptr_ota_policy.owners    = g_rptr_ota_owners;
    const McBoardDesc *bd = mc_board_desc();
    g_rptr_ota_policy.board_id  = bd ? bd->mcep_board_id : 0u;
    g_rptr_ota_policy.role_id   = MCEP_ROLE_REPEATER;
    g_rptr_ota_policy.min_build = (u32)(MCFW_COUNTER);

    mc_cli_prefs_ensure_init();
#if defined(MCFW_DEFAULT_ROOT_EN) && MCFW_DEFAULT_ROOT_EN
    {
        const u32 def_root[8] = {
            (u32)(MCFW_ROOT_W0), (u32)(MCFW_ROOT_W1), (u32)(MCFW_ROOT_W2), (u32)(MCFW_ROOT_W3),
            (u32)(MCFW_ROOT_W4), (u32)(MCFW_ROOT_W5), (u32)(MCFW_ROOT_W6), (u32)(MCFW_ROOT_W7),
        };
        for (u32 i = 0u; i < 8u; i++) {
            mc_wr_le32(g_rptr_ota_roots + i * 4u, def_root[i]);
        }
        g_rptr_ota_policy.root_cnt = 1u;
        g_cli_prefs.fw_root_cnt    = 1u;
    }
#endif

    if (!mc_storage_load_pair_safe) {
        return 0u;
    }

    /* 1. Blob::Identity (+0x0000 / +0x1000): prv[64] || pub[32] */
    if (mc_storage_load_pair_safe(fl, data_base, data_base + 0x1000u, scratch_4k, 128u) == 96) {
        memcpy(node->prv_key, &scratch_4k[0], 64u);
        memcpy(node->pub_key, &scratch_4k[64], 32u);
        got_id = 1u;
    }

    /* 2. Blob::Clock (+0x6000 / +0x7000) + 8-byte journal scan */
    i32 clk_len = mc_storage_load_pair_safe(fl, data_base + 0x6000u, data_base + 0x7000u, scratch_4k, 32u);
    if (clk_len >= 4) {
        u32 best_ts = mc_rd_le32(scratch_4k);
        if (clk_len == 8) {
            u32 active_pg = data_base + 0x6000u;
            u32 seq0 = 0u;
            fl->read(fl->ctx, data_base + 0x6000u, scratch_4k, 24u);
            if (mc_rd_le32(&scratch_4k[0]) == 0x5352434Du) {
                seq0 = mc_rd_le32(&scratch_4k[4]);
            }
            fl->read(fl->ctx, data_base + 0x7000u, scratch_4k, 24u);
            if (mc_rd_le32(&scratch_4k[0]) == 0x5352434Du) {
                u32 seq1 = mc_rd_le32(&scratch_4k[4]);
                if (seq0 == 0u || (i32)(seq1 - seq0) > 0) {
                    active_pg = data_base + 0x7000u;
                }
            }
            if (fl->read(fl->ctx, active_pg, scratch_4k, 4096u) == 0) {
                for (u32 off = 24u; off < 4096u; off += 8u) {
                    u32 ts  = mc_rd_le32(&scratch_4k[off]);
                    u32 inv = mc_rd_le32(&scratch_4k[off + 4u]);
                    if (ts == 0xFFFFFFFFu && inv == 0xFFFFFFFFu) {
                        break;
                    }
                    if (inv == ~ts) {
                        best_ts = ts;
                    }
                }
            }
        }
        best_ts += 1u;
        if (best_ts > node->rtc_sec) {
            node->rtc_sec = best_ts;
        }
    }

    /* 3. Blob::Prefs (+0x2000 / +0x3000) */
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    g_rptr_wifi_en      = 1u;
    g_rptr_wifi_ps      = 1u;
    g_rptr_wifi_wpa3    = 0u;
#if !MC_HAS_SW_BLE && defined(ROLE_REPEATER)
    g_rptr_ble_en       = 1u;
#else
    g_rptr_ble_en       = 0u;
#endif
    g_rptr_mqtt_brokers = 0x08u;

    i32 prefs_len = mc_storage_load_pair_safe(fl, data_base + 0x2000u, data_base + 0x3000u, scratch_4k, 3584u);
    if (prefs_len > 0) {
        const bool rs = mc_rs_prefs_record(scratch_4k, (u32)prefs_len);
        u8 *bname_rst = (u8 *)mc_weak_ptr((void *)g_comp_ble_name);
        if (bname_rst) bname_rst[0] = 0u;
        scratch_4k[prefs_len] = 0u;
        u8 *cur = scratch_4k;
        while (*cur) {
            if (*cur == '\r' || *cur == '\n') {
                cur++;
                continue;
            }
            u8 *end = cur;
            while (*end && *end != '\r' && *end != '\n') {
                end++;
            }
            u8 *next = end;
            if (*end) {
                *end = 0u;
                next = end + 1;
            }

            const u8 *v;
            if ((v = match_pfx(cur, "name=")) != NULL) {
                if (*v) copy_cstr(v, node->node_name, 31u);
            } else if ((v = match_pfx(cur, "password=")) != NULL) {
                if (*v) copy_cstr(v, node->admin_pass, 15u);
            } else if ((v = match_pfx(cur, "guest_password=")) != NULL) {
                copy_cstr(v, node->guest_pass, 15u);
            } else if ((v = match_pfx(cur, "ro_password=")) != NULL) {
                copy_cstr(v, g_rptr_ro_pass, 15u);
            } else if ((v = match_pfx(cur, "owner_info=")) != NULL) {
                u32 oi = 0u;
                while (oi < 120u && v[oi] != 0u) {
                    g_rptr_owner_info[oi] = (v[oi] == '|') ? '\n' : v[oi];
                    oi++;
                }
                g_rptr_owner_info[oi] = 0u;
            } else if ((v = match_pfx(cur, "freq=")) != NULL) {
                u32 f = parse_scaled(v, 1000000u);
                if (f >= 150000000u && f <= 2500000000u) node->radio.freq_hz = f;
            } else if ((v = match_pfx(cur, "bw=")) != NULL) {
                u32 bw = parse_scaled(v, 1000u);
                if (bw >= 7000u && bw <= 500000u) node->radio.bw_hz = mc_radio_snap_bw_hz(bw);
            } else if ((v = match_pfx(cur, "sf=")) != NULL) {
                u32 sf = parse_scaled(v, 1u);
                if (sf >= 5u && sf <= 12u) {
                    node->radio.sf = (u8)sf;
                    node->radio.preamble_len = (sf <= 8u) ? 32u : 16u;
                }
            } else if ((v = match_pfx(cur, "cr=")) != NULL) {
                u32 cr = parse_scaled(v, 1u);
                if (cr >= 5u && cr <= 8u) node->radio.cr = (u8)cr;
            } else if ((v = match_pfx(cur, "tx=")) != NULL) {
                i32 tx = parse_i32(v);
                if (tx >= -9 && tx <= 22) node->radio.tx_power = (i8)tx;
            } else if ((v = match_pfx(cur, "rxgain=")) != NULL) {
                u32 rg = parse_scaled(v, 1u);
                cp->rx_boosted_gain = rg ? 1u : 0u;
                if (rg) node->radio.flags |= 1u;
                else    node->radio.flags &= (u8)~1u;
            } else if ((v = match_pfx(cur, "fem_rxgain=")) != NULL) {
                u32 g = parse_scaled(v, 1u) ? 1u : 0u;
                cp->fem_rxgain = (u8)g;
                u32 *lna = (u32 *)mc_weak_ptr((void *)&g_fem_lna_en);
                if (lna) *lna = g;
            } else if ((v = match_pfx(cur, "fem_txgain=")) != NULL) {
                cp->fem_txgain = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "disable_fwd=")) != NULL) {
                u32 df = parse_scaled(v, 1u);
                if (!df) node->flags |= 1u;
                else     node->flags &= (u16)~1u;
            } else if ((v = match_pfx(cur, "af=")) != NULL) {
                u32 af_x1000 = parse_scaled(v, 1000u);
                if (af_x1000 <= 99000u) {
                    cp->af_x1000  = af_x1000;
                }
            } else if ((v = match_pfx(cur, "seen_size=")) != NULL) {
                u32 ss = parse_scaled(v, 1u);
                if (ss >= RPTR_SEEN_MIN && ss <= RPTR_SEEN_MAX) {
                    node->seen_size = (u16)ss;
                    g_rptr_seen_size = ss;
                }
            } else if ((v = match_pfx(cur, "flood_ttl=")) != NULL) {
                u32 ft = parse_scaled(v, 1u);
                if (ft <= 60u) {
                    node->flood_ttl = (u8)ft;
                    g_rptr_flood_ttl = ft;
                }
            } else if ((v = match_pfx(cur, "flood_max=")) != NULL) {
                u32 fm = parse_scaled(v, 1u);
                if (fm <= 64u) {
                    node->max_hops = (u8)fm;
                    node->flags |= NODE_FLAG_FLOOD_MAX_SET;
                }
            } else if ((v = match_pfx(cur, "flood_max_unscoped=")) != NULL) {
                u32 fmu = parse_scaled(v, 1u);
                if (fmu <= 64u) {
                    node->flood_max_unscoped = (u8)fmu;
                    node->flags |= NODE_FLAG_FLOOD_UNSCOPED_SET;
                }
            } else if ((v = match_pfx(cur, "flood_max_advert=")) != NULL) {
                u32 fma = parse_scaled(v, 1u);
                if (fma <= 64u) {
                    node->flood_max_advert = (u8)fma;
                    node->flags |= NODE_FLAG_FLOOD_ADVERT_SET;
                }
            } else if ((v = match_pfx(cur, "allow_read_only=")) != NULL) {
                cp->allow_read_only = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "loop_detect=")) != NULL) {
                u32 ld = parse_scaled(v, 1u);
                if (ld <= 3u) cp->loop_detect = (u8)ld;
            } else if ((v = match_pfx(cur, "advert_interval=")) != NULL) {
                u32 ai = parse_scaled(v, 1u);
                if (ai <= 120u) cp->advert_interval_2m = (u8)ai;
            } else if ((v = match_pfx(cur, "flood_advert_interval=")) != NULL) {
                u32 fai = parse_scaled(v, 1u);
                if (fai <= 168u) cp->flood_advert_interval = (u8)fai;
            } else if ((v = match_pfx(cur, "int_thresh=")) != NULL || (rs && (v = match_pfx(cur, "int_thr=")) != NULL)) {
                u32 it = parse_scaled(v, 1u);
                if (it <= 255u) cp->int_thresh = (u8)it;
            } else if ((v = match_pfx(cur, "cad=")) != NULL) {
                cp->cad_enabled = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "rxdelay=")) != NULL) {
                u32 rd = parse_scaled(v, 1000u);
                if (rd <= 20000u) cp->rx_delay_x1000 = (u16)rd;
            } else if ((v = match_pfx(cur, "txdelay=")) != NULL || (rs && (v = match_pfx(cur, "f_txdelay=")) != NULL)) {
                u32 td = parse_scaled(v, 1000u);
                if (td <= 2000u) cp->tx_delay_x1000 = (u16)td;
            } else if ((v = match_pfx(cur, "direct_txdelay=")) != NULL || (rs && (v = match_pfx(cur, "d_txdelay=")) != NULL)) {
                u32 dtd = parse_scaled(v, 1000u);
                if (dtd <= 2000u) cp->direct_tx_delay_x1000 = (u16)dtd;
            } else if ((v = match_pfx(cur, "agc_reset_interval=")) != NULL || (rs && (v = match_pfx(cur, "agc_int=")) != NULL)) {
                u32 agc = parse_scaled(v, 1u);
                if (rs && match_pfx(cur, "agc_int=")) agc = agc <= 255u ? agc * 4u : 1021u;
                if (agc <= 1020u) cp->agc_reset_s = (u16)agc;
            } else if ((v = match_pfx(cur, "multi_acks=")) != NULL || (rs && (v = match_pfx(cur, "multi_ack=")) != NULL)) {
                u32 ma = parse_scaled(v, 1u);
                if (ma <= 1u) cp->multi_acks = (u8)ma;
            } else if ((v = match_pfx(cur, "max_resend=")) != NULL) {
                u32 mr = parse_scaled(v, 1u);
                cp->max_resend_attempts = (mr <= 3u) ? (u8)mr : 3u;
            } else if ((v = match_pfx(cur, "dyncr=")) != NULL || (rs && (v = match_pfx(cur, "dyn_cr=")) != NULL)) {
                cp->dyncr = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "room=")) != NULL) {
                cp->hosted_room = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "buzzer_quiet=")) != NULL) {
                cp->buzzer_quiet = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "gps_interval=")) != NULL) {
                u32 gi = parse_scaled(v, 1u);
                if (rs && gi >= 1u && gi <= 2880u) gi = mc_udiv32(gi + 59u, 60u);
                if (gi >= 1u && gi <= 168u) cp->gps_interval_h = (u8)gi;
            } else if ((v = match_pfx(cur, "led=")) != NULL) {
                u32 le = parse_scaled(v, 1u);
                if (le) node->flags &= (u16)~NODE_FLAG_LED_OFF;
                else    node->flags |= NODE_FLAG_LED_OFF;
            } else if ((v = match_pfx(cur, "bridge_enabled=")) != NULL) {
                g_ps_state.bridge_active = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "bridge_delay=")) != NULL) {
                u32 bd = parse_scaled(v, 1u);
                if (bd <= 10000u) cp->bridge_delay_ms = (u16)bd;
            } else if ((v = match_pfx(cur, "bridge_source=")) != NULL) {
                cp->bridge_source_rx = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "bridge_channel=")) != NULL) {
                u32 bc = parse_scaled(v, 1u);
                if (bc >= 1u && bc <= 14u) cp->bridge_channel = (u8)bc;
            } else if ((v = match_pfx(cur, "bridge_secret=")) != NULL) {
                copy_cstr(v, (u8 *)cp->bridge_secret, 15u);
            } else if ((v = match_pfx(cur, "bridge_baud=")) != NULL) {
                u32 bb = parse_scaled(v, 1u);
                if (bb >= 9600u && bb <= 115200u) cp->bridge_baud = bb;
            } else if ((v = match_pfx(cur, "ota_root=")) != NULL) {
                /* "off" was also written by builds that had no root at all, so it is no proof
                 * of consent: only "unpinned" drops the built-in root. A damaged list keeps it. */
                u8  fps[128];
                u32 rc = parse_fps(v, fps);
                if (rc != 0u) {
                    memcpy(g_rptr_ota_roots, fps, rc * 32u);
                    g_rptr_ota_policy.root_cnt = rc;
                    cp->fw_root_cnt = (u8)rc;
                } else if (match_pfx(v, "unpinned") != NULL) {
                    g_rptr_ota_policy.root_cnt = 0u;
                    cp->fw_root_cnt = 0u;
                    cp->fw_root_off = 1u;
                }
            } else if ((v = match_pfx(cur, "ota_floor=")) != NULL) {
                cp->ota_floor = parse_scaled(v, 1u);
                if (cp->ota_floor > g_rptr_ota_policy.min_build) g_rptr_ota_policy.min_build = cp->ota_floor;
            } else if ((v = match_pfx(cur, "ota_owner=")) != NULL) {
                u32 oc = parse_fps(v, g_rptr_ota_owners);
                g_rptr_ota_policy.owner_cnt = oc;
                cp->fw_owner_cnt = (u8)oc;
            } else if ((v = match_pfx(cur, "fw_mode=")) != NULL || (v = match_pfx(cur, "fw_auto=")) != NULL) {
                u32 fa = parse_scaled(v, 1u);
                if (fa <= 2u) cp->fw_mode = (u8)fa;
            } else if ((v = match_pfx(cur, "fw_channel=")) != NULL) {
                cp->fw_channel = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "fw_serve=")) != NULL) {
                cp->fw_serve = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "fw_server=")) != NULL) {
                copy_cstr(v, (u8 *)cp->fw_server, 63u);
            } else if ((v = match_pfx(cur, "fw_source=")) != NULL) {
                u32 sl = 0u;
                while (sl < 32u) {
                    i32 hi = hex_nib(v[sl * 2u]);
                    if (hi < 0) break;
                    i32 lo = hex_nib(v[sl * 2u + 1u]);
                    if (lo < 0) break;
                    cp->fw_source[sl++] = (u8)((hi << 4) | lo);
                }
                cp->fw_source_len = (u8)sl;
            } else if ((v = match_pfx(cur, "wifi_ssid=")) != NULL) {
                mc_rs_copy_wifi(g_rptr_wifi_ssid, 32u, (const u8 *)v, rs);
            } else if ((v = match_pfx(cur, "wifi_pwd=")) != NULL) {
                mc_rs_copy_wifi(g_rptr_wifi_pwd, 64u, (const u8 *)v, rs);
            } else if ((v = match_pfx(cur, "wifi_enabled=")) != NULL) {
                g_rptr_wifi_en = parse_scaled(v, 1u);
            } else if ((v = match_pfx(cur, "wifi_ps=")) != NULL) {
                g_rptr_wifi_ps = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "wifi_wpa3=")) != NULL) {
                g_rptr_wifi_wpa3 = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "ble_enabled=")) != NULL) {
                g_rptr_ble_en = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "mqtt_iata=")) != NULL) {
                copy_cstr(v, g_rptr_mqtt_iata, 15u);
            } else if ((v = match_pfx(cur, "mqtt_brokers=")) != NULL) {
                g_rptr_mqtt_brokers = parse_scaled(v, 1u);
            } else if ((v = match_pfx(cur, "mqtt_status=")) != NULL) {
                cp->mqtt_status_cfg = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "mqtt_packets=")) != NULL) {
                cp->mqtt_packets = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "mqtt_tx=")) != NULL) {
                cp->mqtt_tx = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "mqtt_raw=")) != NULL) {
                cp->mqtt_raw = parse_scaled(v, 1u) ? 1u : 0u;
            } else if ((v = match_pfx(cur, "mqtt_owner=")) != NULL) {
                copy_cstr(v, (u8 *)cp->mqtt_owner, 64u);
            } else if ((v = match_pfx(cur, "mqtt_email=")) != NULL) {
                copy_cstr(v, (u8 *)cp->mqtt_email, 96u);
            } else if ((v = match_pfx(cur, "sensor_desc=")) != NULL) {
                if (cp->sensor_desc_cnt < 8u && *v) {
                    copy_cstr(v, (u8 *)cp->sensor_descs[cp->sensor_desc_cnt], 95u);
                    cp->sensor_desc_cnt++;
                }
            } else if (match_pfx(cur, "spooler_") != NULL) {
                if (mc_spool_prefs_load_kv) mc_spool_prefs_load_kv(cur);
            } else if ((v = match_pfx(cur, "time_sync=")) != NULL) {
                u32 m = parse_scaled(v, 1u);
                if (mc_timesync_set_mode) mc_timesync_set_mode(m);
            } else if ((v = match_pfx(cur, "time_key=")) != NULL) {
                u8 key[128];
                if (parse_fps(v, key) > 0u) {
                    memcpy(cp->time_key_pub, key, 32u);
                    cp->time_key_custom = 1u;
                    if (mc_timesync_set_key) mc_timesync_set_key(key);
                }
            } else if ((v = match_pfx(cur, "time_serve=")) != NULL) {
                u32 en = parse_scaled(v, 1u);
                void (*fn)(NodeState *, u32) = (void (*)(NodeState *, u32))mc_weak_ptr((void *)mc_timeserve_set_enabled);
                if (fn) fn(node, en);
            } else if ((v = match_pfx(cur, "time_beacons=")) != NULL) {
                u32 en = parse_scaled(v, 1u);
                void (*fn)(u32) = (void (*)(u32))mc_weak_ptr((void *)mc_timeserve_set_beacons);
                if (fn) fn(en);
            } else if ((v = match_pfx(cur, "time_server=")) != NULL) {
                u32 len = 0u;
                while (len < 63u && v[len] != 0u) len++;
                void (*fn)(const u8 *, u32) = (void (*)(const u8 *, u32))mc_weak_ptr((void *)mc_timeserve_set_server);
                if (len > 0u && fn) fn(v, len);
            } else if ((v = match_pfx(cur, "screen=")) != NULL) {
                u32 sm = parse_scaled(v, 1u);
                if (sm > 2u) sm = 0u;
                g_rptr_screen_mode  = (u8)sm;
                g_rptr_screen_dirty = 1u;
            } else if ((v = match_pfx(cur, "screen_timeout=")) != NULL) {
                u32 sec = parse_scaled(v, 1u);
                if (sec >= UI_SCREEN_TIMEOUT_MIN_S && sec <= UI_SCREEN_TIMEOUT_MAX_S) {
                    cp->screen_timeout_s = (u16)sec;
                    g_rptr_screen_dirty  = 1u;
                }
            } else if ((v = match_pfx(cur, "screen_home=")) != NULL) {
                u32 hp = parse_scaled(v, 1u);
                if (hp <= 5u) {
                    cp->screen_home     = (u8)hp;
                    g_rptr_screen_dirty = 1u;
                }
            } else if ((v = match_pfx(cur, "lat=")) != NULL) {
                bool neg = (*v == '-');
                if (neg) v++;
                u32 mag = parse_scaled(v, 1000000u);
                node->lat_udeg = neg ? -(i32)mag : (i32)mag;
            } else if ((v = match_pfx(cur, "lon=")) != NULL) {
                bool neg = (*v == '-');
                if (neg) v++;
                u32 mag = parse_scaled(v, 1000000u);
                node->lon_udeg = neg ? -(i32)mag : (i32)mag;
#if defined(ARCH_ARM)
            } else if ((v = match_pfx(cur, "adc_mult_lsb=")) != NULL) {
                u32 am = parse_scaled(v, 1000u);
                if (am <= 10000u) node->adc_mult_x1000 = (u16)(am ? am | MC_ADC_SCALE_LSB : 0u);
#endif
            } else if ((v = match_pfx(cur, "adc_mult=")) != NULL) {
                u32 am = parse_scaled(v, 1000u);
                if (am <= 10000u) node->adc_mult_x1000 = (u16)mc_rs_adc_divider(node->board_id, am, rs, false);
            } else if ((v = match_pfx(cur, "batt_cutoff=")) != NULL) {
                u32 bc = parse_scaled(v, 1u);
                if (bc == 0u || (bc >= BATT_CUTOFF_MIN_MV && bc <= BATT_CUTOFF_MAX_MV)) {
                    cp->batt_cutoff_mv = (u16)bc;
                }
            } else if ((v = match_pfx(cur, "batt_resume=")) != NULL) {
                u32 br = parse_scaled(v, 1u);
                if (br == 0u || (br >= BATT_RESUME_MIN_MV && br <= BATT_RESUME_MAX_MV)) {
                    cp->batt_resume_mv = (u16)br;
                }
            } else if ((v = match_pfx(cur, "batt_sleep=")) != NULL) {
                u32 bs = parse_scaled(v, 1u);
                if (bs >= BATT_SLEEP_MIN_MIN && bs <= BATT_SLEEP_MAX_MIN) {
                    cp->batt_sleep_min = (u16)bs;
                }
            } else if ((v = match_pfx(cur, "advert_loc_policy=")) != NULL) {
                u32 ap = parse_scaled(v, 1u);
                if (ap <= 2u) node->advert_loc_policy = (u8)ap;
            } else if ((v = match_pfx(cur, "powersaving=")) != NULL) {
                u8 c0 = v[0] | 0x20u;
                if (v[0] == '1' || c0 == 't' || (c0 == 'o' && (v[1] | 0x20u) == 'n')) {
                    node->flags |= NODE_FLAG_POWERSAVING;
                } else if (v[0] == '0' || c0 == 'f' || (c0 == 'o' && (v[1] | 0x20u) == 'f')) {
                    node->flags &= (u16)~NODE_FLAG_POWERSAVING;
                }
            } else if ((v = match_pfx(cur, "hash_mode=")) != NULL) {
                u32 hm = parse_scaled(v, 1u);
                if (hm <= 2u) {
                    node->flags = (u16)((node->flags & ~NODE_FLAG_HASH_MODE_MASK) |
                                        (hm << NODE_FLAG_HASH_MODE_SHIFT));
                }
            } else if ((v = match_pfx(cur, "gps_en=")) != NULL || (rs && (v = match_pfx(cur, "gps=")) != NULL)) {
                u32 ge = parse_scaled(v, 1u) ? 1u : 0u;
                GpsCliCfg *gcfg = (GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
                if (gcfg) {
                    gcfg->enabled = (u8)ge;
                    gcfg->hw_on   = (u8)ge;
                }
            } else if ((v = match_pfx(cur, "gps_period=")) != NULL) {
                u32 gp = parse_scaled(v, 1u);
                if (gp <= 86400u) {
                    node->gps_period_s = (gp > 0xFFFFu) ? 0xFFFFu : (u16)gp;
                    GpsCliCfg *gcfg = (GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
                    if (gcfg) gcfg->period_s = gp;
                }
            } else if ((v = match_pfx(cur, "gps_firstfix=")) != NULL) {
                u32 ff = parse_scaled(v, 1u);
                if (ff <= 86400u) {
                    GpsCliCfg *gcfg = (GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
                    if (gcfg) {
                        gcfg->firstfix_s = ff;
                        gcfg->flags |= 0x08u; /* GPS_FLAG_FIRSTFIX_SET */
                    }
                }
            } else if ((v = match_pfx(cur, "tz_offset=")) != NULL) {
                i32 tz = parse_i32(v);
                if (tz >= -48 && tz <= 56) {
                    node->tz_quarter_hrs = (i8)tz;
                }
            } else if ((v = match_pfx(cur, "ble_name=")) != NULL) {
                u8 *bname = (u8 *)mc_weak_ptr((void *)g_comp_ble_name);
                if (bname) copy_cstr(v, bname, 31u);
            }

            cur = next;
        }
    }

    /* 4. Blob::Acl (+0x4000 / +0x5000): 136B records -> neighbors & ACL */
    i32 acl_len = mc_storage_load_pair_safe(fl, data_base + 0x4000u, data_base + 0x5000u, scratch_4k, 4080u);
    if (acl_len >= 136) {
        u32 nbr_cnt = 0u;
        u32 recs = mc_udiv32((u32)acl_len, 136u);
        u32 tail = recs * 136u;
        const u8 *stamps = NULL;
        if ((u32)acl_len == tail + 2u + 4u * recs &&
            scratch_4k[tail] == 'T' && scratch_4k[tail + 1u] == 'S') {
            stamps = scratch_4k + tail + 2u;
        }
        for (u32 off = 0u; off + 136u <= (u32)acl_len && nbr_cnt < NEIGHBOR_MAX; off += 136u) {
            const u8 *rec = &scratch_4k[off];
            u8 perm = rec[32];
            if (perm == 0u) continue;
            Neighbor *nb = &node->neighbors[nbr_cnt];
            memset(nb, 0, sizeof(*nb));
            memcpy(nb->pub_key, rec, 32u);
            nb->flags = perm;
            mc_repeater_acl_upsert(nb->pub_key, perm, stamps ? mc_rd_le32(stamps + 4u * mc_udiv32(off, 136u)) : 0u);
            u32 (*acl_add)(const u8 *, u8) = (u32 (*)(const u8 *, u8))mc_weak_ptr(mc_acl_add);
            if (acl_add) acl_add(nb->pub_key, perm);
            nbr_cnt++;
        }
        node->neighbor_count = nbr_cnt;
    }

    /* 5. Blob::Regions (+0xA000 / +0xB000): meshcore-rs text RegionMap */
    i32 reg_len = mc_storage_load_pair_safe(fl, data_base + 0xA000u, data_base + 0xB000u, scratch_4k, 3584u);
    if (reg_len > 0) {
        mc_cli_region_deserialize(scratch_4k, (u32)reg_len);
    }

    return got_id;
}

static void kv_str(u8 *out, u32 cap, u32 *pos, const char *k, const char *v) {
    if (!v || !v[0]) return;
    mc_buf_puts(out, cap, pos, k);
    mc_buf_putc(out, cap, pos, '=');
    /* M19: strip CR/LF so arbitrary string values cannot inject key=value lines */
    for (; *v; v++) {
        if (*v != '\r' && *v != '\n') mc_buf_putc(out, cap, pos, (u8)*v);
    }
    mc_buf_putc(out, cap, pos, '\n');
}

static void kv_u32(u8 *out, u32 cap, u32 *pos, const char *k, u32 v) {
    mc_buf_puts(out, cap, pos, k);
    mc_buf_putc(out, cap, pos, '=');
    mc_buf_put_u32(out, cap, pos, v);
    mc_buf_putc(out, cap, pos, '\n');
}

static void kv_i32(u8 *out, u32 cap, u32 *pos, const char *k, i32 v) {
    mc_buf_puts(out, cap, pos, k);
    mc_buf_putc(out, cap, pos, '=');
    mc_buf_put_i32(out, cap, pos, v);
    mc_buf_putc(out, cap, pos, '\n');
}

static void kv_fixed(u8 *out, u32 cap, u32 *pos, const char *k, u32 v, u32 scale) {
    mc_buf_puts(out, cap, pos, k);
    mc_buf_putc(out, cap, pos, '=');
    mc_cli_put_fixed(out, cap, pos, v, scale, 1u);
    mc_buf_putc(out, cap, pos, '\n');
}

static void kv_udeg(u8 *out, u32 cap, u32 *pos, const char *k, i32 udeg) {
    mc_buf_puts(out, cap, pos, k);
    mc_buf_putc(out, cap, pos, '=');
    if (udeg < 0) {
        mc_buf_putc(out, cap, pos, '-');
        udeg = -udeg;
    }
    u32 rem = 0u;
    u32 deg = mc_udivmod32((u32)udeg, 1000000u, &rem);
    mc_buf_put_u32(out, cap, pos, deg);
    mc_buf_putc(out, cap, pos, '.');
    u32 lo = 0u;
    u32 hi = mc_udivmod32(rem, 1000u, &lo);
    mc_buf_put_3dig(out, cap, pos, hi);
    mc_buf_put_3dig(out, cap, pos, lo);
    mc_buf_putc(out, cap, pos, '\n');
}

static void kv_fps(u8 *out, u32 cap, u32 *pos, const char *k, const u8 *fps, u32 cnt) {
    if (cnt == 0u) return;
    if (cnt > 4u) cnt = 4u;
    mc_buf_puts(out, cap, pos, k);
    mc_buf_putc(out, cap, pos, '=');
    for (u32 i = 0u; i < cnt; i++) {
        if (i > 0u) mc_buf_putc(out, cap, pos, ',');
        mc_buf_put_hex(out, cap, pos, fps + i * 32u, 32u);
    }
    mc_buf_putc(out, cap, pos, '\n');
}

u32 mc_repeater_save_prefs(NodeState *node, const FlashOps *fl, u32 data_base, u8 *scratch_4k) {
    if (!node || !fl || !scratch_4k || !mc_storage_save_pair_safe) {
        return 0u;
    }
    mc_cli_prefs_ensure_init();
    const CliPrefs *cp = &g_cli_prefs;

    const u32 cap = 3584u;
    u32 pos = 0u;

    kv_str(scratch_4k, cap, &pos, "name", (const char *)node->node_name);
    kv_str(scratch_4k, cap, &pos, "password", (const char *)node->admin_pass);
    kv_str(scratch_4k, cap, &pos, "guest_password", (const char *)node->guest_pass);
    kv_str(scratch_4k, cap, &pos, "ro_password", (const char *)g_rptr_ro_pass);
    if (g_rptr_owner_info[0]) {
        mc_buf_puts(scratch_4k, cap, &pos, "owner_info=");
        for (u32 i = 0u; i < 120u && g_rptr_owner_info[i] != 0u; i++) {
            /* '\r' ends a line for the loader too: any other control byte could add settings */
            u8 c = g_rptr_owner_info[i];
            mc_buf_putc(scratch_4k, cap, &pos, (c == '\n') ? '|' : (c < 0x20u) ? ' ' : c);
        }
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }

    /* Radio (M18: never persist temporary tempradio parameters to flash, even during chained 2s wait!) */
    const RadioParams *rp = (cp->temp_radio_saved != 0u) ? &cp->saved_radio : &node->radio;
    u32 freq_rem = 0u;
    u32 freq_mhz = mc_udivmod32(rp->freq_hz, 1000000u, &freq_rem);
    u32 freq_lo  = 0u;
    u32 freq_hi  = mc_udivmod32(freq_rem, 1000u, &freq_lo);
    mc_buf_puts(scratch_4k, cap, &pos, "freq=");
    mc_buf_put_u32(scratch_4k, cap, &pos, freq_mhz);
    mc_buf_putc(scratch_4k, cap, &pos, '.');
    mc_buf_put_3dig(scratch_4k, cap, &pos, freq_hi);
    mc_buf_put_3dig(scratch_4k, cap, &pos, freq_lo);
    mc_buf_putc(scratch_4k, cap, &pos, '\n');

    kv_fixed(scratch_4k, cap, &pos, "bw", rp->bw_hz, 1000u);
    kv_u32(scratch_4k, cap, &pos, "sf", rp->sf);
    kv_u32(scratch_4k, cap, &pos, "cr", rp->cr);
    kv_i32(scratch_4k, cap, &pos, "tx", (i32)rp->tx_power);
    kv_u32(scratch_4k, cap, &pos, "rxgain", (rp->flags & 1u) ? 1u : 0u);
    kv_u32(scratch_4k, cap, &pos, "fem_rxgain", cp->fem_rxgain);
    kv_u32(scratch_4k, cap, &pos, "fem_txgain", cp->fem_txgain);

    /* Routing & timing */
    kv_u32(scratch_4k, cap, &pos, "disable_fwd", (node->flags & 1u) ? 0u : 1u);
    kv_fixed(scratch_4k, cap, &pos, "af", cp->af_x1000, 1000u);
    if (node->seen_size >= RPTR_SEEN_MIN) kv_u32(scratch_4k, cap, &pos, "seen_size", node->seen_size);
    kv_u32(scratch_4k, cap, &pos, "flood_ttl", node->flood_ttl);
    {
        u32 fm_save = ((node->flags & NODE_FLAG_FLOOD_MAX_SET) != 0u || node->max_hops != 0u)
                      ? (u32)node->max_hops : (u32)RPTR_MAX_FLOOD_HOPS;
        kv_u32(scratch_4k, cap, &pos, "flood_max", fm_save);
    }
    if ((node->flags & NODE_FLAG_FLOOD_UNSCOPED_SET) != 0u || node->flood_max_unscoped != 0u) {
        kv_u32(scratch_4k, cap, &pos, "flood_max_unscoped", node->flood_max_unscoped);
    }
    if ((node->flags & NODE_FLAG_FLOOD_ADVERT_SET) != 0u || node->flood_max_advert != 0u) {
        kv_u32(scratch_4k, cap, &pos, "flood_max_advert", node->flood_max_advert);
    }
    kv_u32(scratch_4k, cap, &pos, "allow_read_only", cp->allow_read_only);
    kv_u32(scratch_4k, cap, &pos, "loop_detect", cp->loop_detect);
    kv_u32(scratch_4k, cap, &pos, "advert_interval", cp->advert_interval_2m);
    kv_u32(scratch_4k, cap, &pos, "flood_advert_interval", cp->flood_advert_interval);
    kv_u32(scratch_4k, cap, &pos, "int_thresh", cp->int_thresh);
    kv_u32(scratch_4k, cap, &pos, "cad", cp->cad_enabled);
    kv_fixed(scratch_4k, cap, &pos, "rxdelay", cp->rx_delay_x1000, 1000u);
    kv_fixed(scratch_4k, cap, &pos, "txdelay", cp->tx_delay_x1000, 1000u);
    kv_fixed(scratch_4k, cap, &pos, "direct_txdelay", cp->direct_tx_delay_x1000, 1000u);
    kv_u32(scratch_4k, cap, &pos, "agc_reset_interval", cp->agc_reset_s);
    kv_u32(scratch_4k, cap, &pos, "multi_acks", cp->multi_acks);
    kv_u32(scratch_4k, cap, &pos, "max_resend", cp->max_resend_attempts);
    kv_u32(scratch_4k, cap, &pos, "dyncr", cp->dyncr);
    kv_u32(scratch_4k, cap, &pos, "room", cp->hosted_room);
    kv_u32(scratch_4k, cap, &pos, "buzzer_quiet", cp->buzzer_quiet);
    kv_u32(scratch_4k, cap, &pos, "gps_interval", cp->gps_interval_h);
    kv_u32(scratch_4k, cap, &pos, "led", (node->flags & NODE_FLAG_LED_OFF) ? 0u : 1u);
    kv_u32(scratch_4k, cap, &pos, "screen", g_rptr_screen_mode);
    kv_u32(scratch_4k, cap, &pos, "screen_timeout",
           cp->screen_timeout_s ? cp->screen_timeout_s : UI_SCREEN_TIMEOUT_DEFAULT_S);
    kv_u32(scratch_4k, cap, &pos, "screen_home", cp->screen_home);
    kv_udeg(scratch_4k, cap, &pos, "lat", node->lat_udeg);
    kv_udeg(scratch_4k, cap, &pos, "lon", node->lon_udeg);
    u32 adc = node->adc_mult_x1000;
    kv_fixed(scratch_4k, cap, &pos, (adc & MC_ADC_SCALE_LSB) ? "adc_mult_lsb" : "adc_mult",
             adc & (u32)~MC_ADC_SCALE_LSB, 1000u);
    kv_u32(scratch_4k, cap, &pos, "batt_cutoff", cp->batt_cutoff_mv);
    kv_u32(scratch_4k, cap, &pos, "batt_resume", cp->batt_resume_mv);
    kv_u32(scratch_4k, cap, &pos, "batt_sleep", cp->batt_sleep_min);
    kv_u32(scratch_4k, cap, &pos, "advert_loc_policy", node->advert_loc_policy);

    /* Bridge */
    kv_u32(scratch_4k, cap, &pos, "bridge_enabled", g_ps_state.bridge_active ? 1u : 0u);
    kv_u32(scratch_4k, cap, &pos, "bridge_delay", cp->bridge_delay_ms);
    kv_u32(scratch_4k, cap, &pos, "bridge_source", cp->bridge_source_rx);
    kv_u32(scratch_4k, cap, &pos, "bridge_channel", cp->bridge_channel);
    kv_str(scratch_4k, cap, &pos, "bridge_secret", cp->bridge_secret);
    kv_u32(scratch_4k, cap, &pos, "bridge_baud", cp->bridge_baud);

    /* WiFi / MQTT */
    kv_str(scratch_4k, cap, &pos, "wifi_ssid", (const char *)g_rptr_wifi_ssid);
    kv_str(scratch_4k, cap, &pos, "wifi_pwd", (const char *)g_rptr_wifi_pwd);
    kv_u32(scratch_4k, cap, &pos, "wifi_enabled", g_rptr_wifi_en);
    kv_u32(scratch_4k, cap, &pos, "wifi_ps", g_rptr_wifi_ps ? 1u : 0u);
    if (g_rptr_wifi_wpa3) kv_u32(scratch_4k, cap, &pos, "wifi_wpa3", 1u);
    kv_u32(scratch_4k, cap, &pos, "ble_enabled", g_rptr_ble_en ? 1u : 0u);
    kv_str(scratch_4k, cap, &pos, "mqtt_iata", (const char *)g_rptr_mqtt_iata);
    kv_u32(scratch_4k, cap, &pos, "mqtt_brokers", g_rptr_mqtt_brokers);
    kv_u32(scratch_4k, cap, &pos, "mqtt_status", cp->mqtt_status_cfg);
    kv_u32(scratch_4k, cap, &pos, "mqtt_packets", cp->mqtt_packets);
    kv_u32(scratch_4k, cap, &pos, "mqtt_tx", cp->mqtt_tx);
    kv_u32(scratch_4k, cap, &pos, "mqtt_raw", cp->mqtt_raw);
    kv_str(scratch_4k, cap, &pos, "mqtt_owner", cp->mqtt_owner);
    kv_str(scratch_4k, cap, &pos, "mqtt_email", cp->mqtt_email);

    /* OTA / Time */
    if (g_rptr_ota_policy.root_cnt == 0u) {
        if (cp->fw_root_off) mc_buf_puts(scratch_4k, cap, &pos, "ota_root=unpinned\n");
    } else {
        kv_fps(scratch_4k, cap, &pos, "ota_root", g_rptr_ota_roots, g_rptr_ota_policy.root_cnt);
    }
    if (cp->ota_floor != 0u) kv_u32(scratch_4k, cap, &pos, "ota_floor", cp->ota_floor);
    kv_fps(scratch_4k, cap, &pos, "ota_owner", g_rptr_ota_owners, g_rptr_ota_policy.owner_cnt);
    kv_u32(scratch_4k, cap, &pos, "fw_mode", cp->fw_mode);
    kv_u32(scratch_4k, cap, &pos, "fw_channel", cp->fw_channel);
    kv_u32(scratch_4k, cap, &pos, "fw_serve", cp->fw_serve);
    kv_str(scratch_4k, cap, &pos, "fw_server", cp->fw_server);
    if (cp->fw_source_len > 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "fw_source=");
        mc_buf_put_hex(scratch_4k, cap, &pos, cp->fw_source, cp->fw_source_len);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (mc_timesync_get_mode) {
        kv_u32(scratch_4k, cap, &pos, "time_sync", mc_timesync_get_mode());
    }
    if (mc_spool_prefs_save_kv) {
        mc_spool_prefs_save_kv(scratch_4k, cap, &pos);
    }
    if (cp->time_key_custom) {
        mc_buf_puts(scratch_4k, cap, &pos, "time_key=");
        mc_buf_put_hex(scratch_4k, cap, &pos, cp->time_key_pub, 32u);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    {
        const u8 *tsrv = (const u8 *)mc_weak_ptr((void *)g_tserve);
        if (tsrv && tsrv[2] != 0u) {
            kv_u32(scratch_4k, cap, &pos, "time_serve", tsrv[0] ? 1u : 0u);
            kv_u32(scratch_4k, cap, &pos, "time_beacons", (u32)tsrv[1]);
            kv_str(scratch_4k, cap, &pos, "time_server", (const char *)(tsrv + 28u));
        }
    }

    /* Sensors */
    for (u32 i = 0u; i < cp->sensor_desc_cnt && i < 8u; i++) {
        kv_str(scratch_4k, cap, &pos, "sensor_desc", cp->sensor_descs[i]);
    }

    /* Powersaving & hash_mode */
    mc_buf_puts(scratch_4k, cap, &pos,
                (node->flags & NODE_FLAG_POWERSAVING) ? "powersaving=on\n" : "powersaving=off\n");
    u32 hm = (node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u;
    if (hm > 2u) hm = 0u;
    kv_u32(scratch_4k, cap, &pos, "hash_mode", hm);

    /* v1.19 periodic GPS, timezone offset & BLE name */
    {
        const GpsCliCfg *gcfg = (const GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
        if (gcfg) {
            kv_u32(scratch_4k, cap, &pos, "gps_en", gcfg->enabled ? 1u : 0u);
            u32 gp = gcfg->period_s ? gcfg->period_s : (u32)node->gps_period_s;
            kv_u32(scratch_4k, cap, &pos, "gps_period", gp);
            if ((gcfg->flags & 0x08u) != 0u) {
                kv_u32(scratch_4k, cap, &pos, "gps_firstfix", gcfg->firstfix_s);
            }
        } else if (node->gps_period_s != 0u) {
            kv_u32(scratch_4k, cap, &pos, "gps_period", (u32)node->gps_period_s);
        }
    }
    kv_i32(scratch_4k, cap, &pos, "tz_offset", (i32)node->tz_quarter_hrs);
    {
        const u8 *bname = (const u8 *)mc_weak_ptr((void *)g_comp_ble_name);
        if (bname && bname[0] != 0u) {
            kv_str(scratch_4k, cap, &pos, "ble_name", (const char *)bname);
        }
    }

    return mc_storage_save_pair_safe(fl, data_base + 0x2000u, data_base + 0x3000u, scratch_4k, pos);
}

u32 mc_repeater_save_powersaving(NodeState *node, const FlashOps *fl, u32 data_base, u8 *scratch_4k) {
    return mc_repeater_save_prefs(node, fl, data_base, scratch_4k);
}

u32 mc_repeater_save_regions(const FlashOps *fl, u32 data_base, u8 *scratch_4k) {
    if (!fl || !scratch_4k || !mc_storage_save_pair_safe) return 0u;
    u32 len = mc_cli_region_serialize(scratch_4k, 3584u);
    if (len == 0u) return 0u;
    return mc_storage_save_pair_safe(fl, data_base + 0xA000u, data_base + 0xB000u, scratch_4k, len);
}

u32 mc_repeater_save_acl(const FlashOps *fl, u32 data_base, u8 *scratch_4k) {
    if (!fl || !scratch_4k || !mc_storage_save_pair_safe) return 0u;
    u32 cnt = g_rptr_admin_cnt;
    if (cnt > 16u) cnt = 16u;
    u32 pos = 0u;
    u32 stamps[16];
    u32 nstamps = 0u;
    for (u32 i = 0u; i < cnt; i++) {
        const AdminAclEntry *e = &g_rptr_admin_acl[i];
        if (e->perm == 0u || e->shared_login != 0u) continue;
        if (pos + 136u > 3584u) break;
        memset(scratch_4k + pos, 0, 136u);
        memcpy(scratch_4k + pos, e->pub32, 32u);
        scratch_4k[pos + 32u] = e->perm;
        pos += 136u;
        stamps[nstamps++] = e->last_ts;
    }
    if (pos == 0u) {
        /* Write a single cleared 136-byte tombstone record so load_mcrs_flash yields empty ACL */
        memset(scratch_4k, 0, 136u);
        pos = 136u;
    } else {
        scratch_4k[pos++] = 'T';
        scratch_4k[pos++] = 'S';
        for (u32 i = 0u; i < nstamps; ++i, pos += 4u)
            mc_wr_le32(scratch_4k + pos, stamps[i]);
    }
    return mc_storage_save_pair_safe(fl, data_base + 0x4000u, data_base + 0x5000u, scratch_4k, pos);
}

u32 mc_repeater_save_identity(const NodeState *node, const FlashOps *fl, u32 data_base) {
    if (!node || !fl || !mc_storage_save_pair_safe) return 0u;
    u8 id96[96];
    memcpy(&id96[0],  node->prv_key, 64u);
    memcpy(&id96[64], node->pub_key, 32u);
    return mc_storage_save_pair_safe(fl, data_base, data_base + 0x1000u, id96, 96u);
}

#if defined(ARCH_ARM)
extern u32 app_repeater_erase_legacy(const FlashOps *fl, u32 base) __attribute__((weak));
#endif

u32 mc_repeater_erase_storage(const FlashOps *fl, u32 data_base) {
    if (!fl || !fl->read || !fl->erase) return 0u;
#if defined(ARCH_ARM)
    if (app_repeater_erase_legacy && !app_repeater_erase_legacy(fl, data_base)) return 0u;
#endif
    /* Erase the identity pair last, not before a possible data-page failure. */
    for (u32 off = 0x10000u; off; off -= 0x1000u)
        if (!mc_storage_erase_verified(fl, data_base + off - 0x1000u)) return 0u;
    return 1u;
}

/* BLE bonds (HAL export format, up to 4 x 50 bytes) live at +0xC000/+0xD000 of the store.
 * +0x8000/+0x9000, where companions keep theirs, holds the OTA trial mark on repeaters. */
u32 mc_repeater_save_bonds(const FlashOps *fl, u32 data_base, const u8 *bonds, u32 len) {
    if (!fl || !bonds || len == 0u || len > RPTR_BONDS_MAX_LEN) return 0u;
    return mc_storage_save_pair_safe(fl, data_base + 0xC000u, data_base + 0xD000u, bonds, len);
}

u32 mc_repeater_load_bonds(const FlashOps *fl, u32 data_base, u8 *out) {
    if (!fl || !out) return 0u;
    i32 n = mc_storage_load_pair_safe(fl, data_base + 0xC000u, data_base + 0xD000u, out, RPTR_BONDS_MAX_LEN);
    for (u32 len = 50u; len <= RPTR_BONDS_MAX_LEN; len += 50u) {
        if (n == (i32)len) return len;
    }
    return 0u;
}

u32 mc_repeater_erase_bonds(const FlashOps *fl, u32 data_base) {
    if (!fl) return 0u;
    u32 ok = mc_storage_erase_verified(fl, data_base + 0xC000u) ? 1u : 0u;
    return (mc_storage_erase_verified(fl, data_base + 0xD000u) && ok) ? 1u : 0u;
}

#define RPTR_CLOCK_MIN_SEC 1715806200u

u32 mc_repeater_save_clock(NodeState *node, const FlashOps *fl, u32 data_base) {
    if (!node || !fl || !mc_storage_save_pair_safe) {
        return 0u;
    }
    u32 rtc = node->rtc_sec;
    if (rtc < RPTR_CLOCK_MIN_SEC) {
        return 0u;
    }
    u8 buf[4];
    mc_wr_le32(buf, rtc);
    return mc_storage_save_pair_safe(fl, data_base + 0x6000u, data_base + 0x7000u, buf, 4u);
}

static void report_flash_fail(void (*log_write)(const u8 *buf, u32 len),
                              const char *kind, u32 wait_ms) {
    if (!log_write) return;
    u8 line[96];
    u32 pos = 0u;
    mc_buf_puts(line, sizeof(line), &pos, "ERR: flash save failed (");
    mc_buf_puts(line, sizeof(line), &pos, kind ? kind : "prefs");
    mc_buf_puts(line, sizeof(line), &pos, "), retry in ");
    mc_buf_put_u32(line, sizeof(line), &pos, mc_udiv32(wait_ms + 999u, 1000u));
    mc_buf_puts(line, sizeof(line), &pos, "s\r\n");
    log_write(line, pos);
}

/* Turn moved admin timestamps into an ACL save: at once before a reboot or poweroff,
 * otherwise at most one flash write per RPTR_ACL_TS_SAVE_MS of command traffic. */
void mc_repeater_acl_ts_poll(u32 now_ms, u32 force) {
    if (g_cli_prefs.acl_ts_dirty == 0u) return;
    if (!force && (u32)(now_ms - g_cli_prefs.acl_ts_since_ms) < RPTR_ACL_TS_SAVE_MS) return;
    g_cli_prefs.acl_ts_dirty = 0u;
    g_cli_prefs.acl_dirty    = 1u;
}

u32 mc_repeater_flush_dirty(NodeState *node, PowerSaveState *ps,
                            const FlashOps *fl, u32 data_base, u8 *scratch_4k,
                            u32 now_ms, McPersistRetry *retry,
                            void (*log_write)(const u8 *buf, u32 len)) {
    if (!node || !fl || !scratch_4k) return 0u;

    u8 pd = ps ? ps->prefs_dirty : 0u;
    u8 do_prefs = pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty;
    u8 do_reg   = g_cli_prefs.regions_dirty;
    u8 do_id    = g_cli_prefs.identity_dirty;
    u8 do_acl   = g_cli_prefs.acl_dirty;
    u8 do_erase = g_cli_prefs.erase_req;
    u8 do_clock = (node->flags & MC_RPTR_CLOCK_DIRTY) != 0u;
    if (do_clock && node->rtc_sec < RPTR_CLOCK_MIN_SEC) {
        /* No usable time to store. This is not a flash error. */
        node->flags &= (u16)~MC_RPTR_CLOCK_DIRTY;
        do_clock = 0u;
    }
    if ((do_prefs | do_reg | do_id | do_acl | do_erase | do_clock) == 0u) {
        if (retry) {
            retry->fail_streak   = 0u;
            retry->next_retry_ms = 0u;
        }
        return 0u;
    }

    /* Honor backoff pause after a previous flash write failure */
    if (retry && retry->fail_streak != 0u &&
        (i32)(now_ms - retry->next_retry_ms) < 0) {
        return 0u;
    }

    u32 res = 0u;
    const char *failed_kind = NULL;

    if (do_erase) {
        if (mc_repeater_erase_storage(fl, data_base) != 0u) {
            if (ps) ps->prefs_dirty    = 0u;
            g_rptr_hash_dirty          = 0u;
            g_cli_prefs.prefs_dirty    = 0u;
            g_cli_prefs.regions_dirty  = 0u;
            g_cli_prefs.identity_dirty = 0u;
            g_cli_prefs.acl_dirty      = 0u;
            g_cli_prefs.erase_req      = 0u;
            node->flags &= (u16)~MC_RPTR_CLOCK_DIRTY;
            node->flags |= NODE_FLAG_REBOOT;
            res |= 5u; /* saved + erased_reboot */
            static const u8 done[] = "File system erase: OK\r\n";
            if (log_write) log_write(done, sizeof(done) - 1u);
        } else {
            failed_kind = "erase";
            res |= 2u;
        }
    } else {
        if (do_prefs) {
            if (mc_repeater_save_prefs(node, fl, data_base, scratch_4k) != 0u) {
                if (ps) ps->prefs_dirty = 0u;
                g_rptr_hash_dirty       = 0u;
                g_cli_prefs.prefs_dirty = 0u;
                res |= 1u;
            } else {
                failed_kind = "prefs";
                res |= 2u;
            }
        }
        if (do_reg) {
            if (mc_repeater_save_regions(fl, data_base, scratch_4k) != 0u) {
                g_cli_prefs.regions_dirty = 0u;
                res |= 1u;
            } else {
                if (!failed_kind) failed_kind = "regions";
                res |= 2u;
            }
        }
        if (do_id) {
            if (mc_repeater_save_identity(node, fl, data_base) != 0u) {
                g_cli_prefs.identity_dirty = 0u;
                res |= 1u;
            } else {
                if (!failed_kind) failed_kind = "identity";
                res |= 2u;
            }
        }
        if (do_acl) {
            if (mc_repeater_save_acl(fl, data_base, scratch_4k) != 0u) {
                g_cli_prefs.acl_dirty = 0u;
                res |= 1u;
            } else {
                if (!failed_kind) failed_kind = "acl";
                res |= 2u;
            }
        }
        if (do_clock) {
            if (mc_repeater_save_clock(node, fl, data_base) != 0u) {
                node->flags &= (u16)~MC_RPTR_CLOCK_DIRTY;
                res |= 1u;
            } else {
                if (!failed_kind) failed_kind = "clock";
                res |= 2u;
            }
        }
    }

    if ((res & 2u) != 0u) {
        mc_stats_note_err_event();
        u32 shift = retry ? (u32)retry->fail_streak : 0u;
        if (shift > 4u) shift = 4u;
        u32 wait_ms = 2000u << shift;
        if (wait_ms > 30000u) wait_ms = 30000u;
        if (retry) {
            if (retry->fail_streak < 255u) retry->fail_streak++;
            retry->next_retry_ms = now_ms + wait_ms;
        }
        report_flash_fail(log_write, failed_kind, wait_ms);
    } else if (retry) {
        retry->fail_streak   = 0u;
        retry->next_retry_ms = 0u;
    }

    return res;
}

u32 mc_repeater_flush_dirty_force(NodeState *node, PowerSaveState *ps,
                                  const FlashOps *fl, u32 data_base, u8 *scratch_4k,
                                  u32 now_ms, McPersistRetry *retry,
                                  void (*log_write)(const u8 *buf, u32 len)) {
    if (retry) {
        retry->fail_streak   = 0u;
        retry->next_retry_ms = 0u;
    }
    return mc_repeater_flush_dirty(node, ps, fl, data_base, scratch_4k, now_ms, retry, log_write);
}
