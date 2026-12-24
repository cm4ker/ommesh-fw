/* ============================================================================
 * MeshCore Freestanding C — Companion MCRS/MCLG/LNT Flash Loader & Weak Stubs
 * Replaces arch/{arm,rv32,xtensa}/core/companion/comp_storage.inc.
 * ============================================================================ */
#include "mc_comp.h"
#include "mc_board.h"
#include "mc_rs_prefs.h"
#include "mc_alerts.h"

extern u32 mc_storage_save_pair_safe(const FlashOps *fl, u32 a, u32 b, const u8 *in, u32 len) __attribute__((weak));
extern u32 mc_storage_log_append_stream(const FlashOps *fl, u32 start, u32 end,
                                        u32 len,
                                        void (*read_fn)(void *sctx, u32 offset, u8 *dst, u32 len),
                                        void *sctx) __attribute__((weak));
extern u32 mc_storage_log_migrate_stream(const FlashOps *fl, u32 new_start, u32 old_start, u32 end,
                                         u32 len,
                                         void (*read_fn)(void *sctx, u32 offset, u8 *dst, u32 len),
                                         void *sctx) __attribute__((weak));
extern i32 mc_storage_log_find_latest(const FlashOps *fl, u32 start, u32 end,
                                      u32 *out_data_addr) __attribute__((weak));
extern u32  g_fem_lna_en __attribute__((weak));
extern GpsCliCfg g_gps_cli_cfg __attribute__((weak));
extern void mc_stats_note_err_event(void) __attribute__((weak));
extern void mc_mcsp_client_prefs_load_kv(const u8 *line) __attribute__((weak));
extern void mc_mcsp_client_prefs_save_kv(u8 *buf, u32 cap, u32 *pos) __attribute__((weak));
extern void mc_mcsp_client_prefs_committed(void) __attribute__((weak));

OtaPolicy g_comp_ota_policy;
u8        g_comp_ota_roots[128];
u8        g_comp_ota_owners[128];
u8        g_comp_contacts_load_err;

static u32 commit_and_verify_ring_tag(const FlashOps *fl, u32 comp_base);
static u8  s_ring_tag_pending;
static u32 s_ring_tag_base;
static u32 s_ring_tag_size;
static u32 s_ring_tag_cnt;
static u32 s_ring_tag_hash;

static const char *match_pfx(const char *line, const char *pfx) {
    while (*pfx) {
        if (*line != *pfx) return 0;
        line++;
        pfx++;
    }
    return line;
}

static u32 parse_scaled(const char *s, u32 scale) {
    u32 acc = 0;
    while (*s >= '0' && *s <= '9') {
        acc = acc * 10u + (u32)(*s - '0');
        s++;
    }
    acc *= scale;
    if (*s == '.') {
        s++;
        while (scale >= 10u && *s >= '0' && *s <= '9') {
            scale = mc_udiv32(scale, 10u);
            acc += (u32)(*s - '0') * scale;
            s++;
        }
    }
    return acc;
}

static i32 parse_i32(const char *s) {
    int neg = 0;
    if (*s == '-') { neg = 1; s++; }
    else if (*s == '+') { s++; }
    u32 acc = 0;
    while (*s >= '0' && *s <= '9') {
        acc = acc * 10u + (u32)(*s - '0');
        s++;
    }
    return neg ? -(i32)acc : (i32)acc;
}

static u32 parse_fps(const char *s, u8 *out128) {
    u32 cnt = 0;
    while (cnt < 4u) {
        for (u32 i = 0; i < 32u; i++) {
            i32 hi = mc_hex_nibble((u8)s[0]);
            if (hi < 0) return cnt;
            i32 lo = mc_hex_nibble((u8)s[1]);
            if (lo < 0) return cnt;
            out128[cnt * 32u + i] = (u8)((hi << 4) | lo);
            s += 2;
        }
        cnt++;
        if (*s != ',') break;
        s++;
    }
    return cnt;
}

/* rcli_seen=<floor:4B LE>[,<pub6><ts:4B LE>]... (hex) */
static u32 parse_hex_n(const char *s, u8 *out, u32 n) {
    for (u32 i = 0u; i < n; i++) {
        i32 hi = mc_hex_nibble((u8)s[0]);
        if (hi < 0) return 0u;
        i32 lo = mc_hex_nibble((u8)s[1]);
        if (lo < 0) return 0u;
        out[i] = (u8)((hi << 4) | lo);
        s += 2;
    }
    return 1u;
}

static void load_rcli_seen(const char *v) {
    u8 rec[10];
    memset(g_comp_rcli_seen, 0, sizeof(g_comp_rcli_seen));
    g_comp_rcli_floor = 0u;
    if (!parse_hex_n(v, rec, 4u)) return;
    g_comp_rcli_floor = mc_rd_le32(rec);
    v += 8;
    for (u32 i = 0u; i < COMP_RCLI_ADMINS && *v == ','; i++) {
        if (!parse_hex_n(v + 1, rec, sizeof(rec))) return;
        memcpy(g_comp_rcli_seen[i].pub6, rec, 6u);
        g_comp_rcli_seen[i].ts = mc_rd_le32(rec + 6u);
        v += 21;
    }
}

static void save_rcli_seen(u8 *out, u32 cap, u32 *pos) {
    u8 rec[10];
    u32 any = g_comp_rcli_floor;
    for (u32 i = 0u; i < COMP_RCLI_ADMINS; i++) any |= g_comp_rcli_seen[i].ts;
    if (any == 0u) return;
    mc_buf_puts(out, cap, pos, "rcli_seen=");
    mc_wr_le32(rec, g_comp_rcli_floor);
    mc_buf_put_hex(out, cap, pos, rec, 4u);
    for (u32 i = 0u; i < COMP_RCLI_ADMINS; i++) {
        if (g_comp_rcli_seen[i].ts == 0u) continue;
        memcpy(rec, g_comp_rcli_seen[i].pub6, 6u);
        mc_wr_le32(rec + 6u, g_comp_rcli_seen[i].ts);
        mc_buf_putc(out, cap, pos, ',');
        mc_buf_put_hex(out, cap, pos, rec, sizeof(rec));
    }
    mc_buf_putc(out, cap, pos, '\n');
}

static void apply_id(NodeState *node, const u8 *buf96) {
    memcpy(node->prv_key, buf96, 64u);
    memcpy(node->pub_key, buf96 + 64u, 32u);
}

static void commit_one_contact(const u8 *rec151, u32 *cnt_io) {
    u32 idx = *cnt_io;
    if (idx >= COMP_MAX_CONTACTS) return;
    u8 *dst = (u8 *)&g_comp_contacts[idx];
    memcpy(dst, rec151, 67u);
    dst[63] = 0u;
    dst[67] = 0u;
    memcpy(dst + 68u, rec151 + 67u, 84u);
    *cnt_io = idx + 1u;
}

/* Both MCLG and the lent partition can contain a newer sync cursor
 * than the clock journal. Only publish it after loading the snapshot. */
static void publish_loaded_contacts(u32 cnt) {
    for (u32 i = 0u; i < cnt; i++) {
        if (g_comp_contacts[i].lastmod > g_comp_contact_floor)
            g_comp_contact_floor = g_comp_contacts[i].lastmod;
    }
    g_comp_contact_cnt = cnt;
}

static void apply_channels(const u8 *buf, u32 len) {
    u32 saved_dirty = g_comp_channels_dirty;
    for (u32 off = 0; off + 65u <= len; off += 65u) {
        mc_companion_set_channel(buf[off], buf + off + 1u, buf + off + 33u, 32u);
    }
    g_comp_channels_dirty = saved_dirty;
}

/* Use existing RS-compatible fixed-width records; include empty slots so
 * deletion (including the built-in Public slot) survives restart. */
u32 mc_companion_save_channels(const FlashOps *fl, u32 base, u8 *scratch) {
    if (!fl || !scratch || !mc_storage_save_pair_safe) return 0u;
    for (u32 i = 0u; i < COMP_MAX_CHANNELS; ++i) {
        u8 *p = scratch + i * 65u;
        const CompChannel *ch = &g_comp_channels[i];
        memset(p, 0, 65u);
        p[0] = (u8)i;
        if (ch->used) {
            memcpy(p + 1u, ch->name, 32u);
            memcpy(p + 33u, ch->secret, 32u);
        }
    }
    return mc_storage_save_pair_safe(fl, base + 0x4000u, base + 0x5000u,
                                     scratch, COMP_MAX_CHANNELS * 65u);
}

u32 mc_companion_load_channels(const FlashOps *fl, u32 base, u8 *scratch) {
    if (!fl || !scratch || !mc_storage_load_pair_safe) return 0u;
    mc_companion_init_channels();
    i32 n = mc_storage_load_pair_safe(fl, base + 0x4000u, base + 0x5000u, scratch, 3072u);
    if (n < 65) return 0u;
    apply_channels(scratch, (u32)n);
    return 1u;
}

static void copy_cstr_lim(const char *src, u8 *dst, u32 max_chars) {
    u32 i = 0u;
    while (i < max_chars && src[i] != '\0') {
        dst[i] = (u8)src[i];
        i++;
    }
    dst[i] = 0u;
}

/* Only the exact stored enum is a consent to advertise location. */
static u8 parse_advert_loc(const char *v) {
    if ((v[0] == '1' || v[0] == '2') && v[1] == '\0') return (u8)(v[0] - '0');
    return ADVERT_LOC_NONE;
}

/* A prefix of a corrupted opt-in (e.g. "47oops") is not permission. */
static u8 parse_comp_interval(const char *v, const char *end, u8 min, u8 max) {
    u32 value;
    return mc_cli_parse_u32((const u8 *)v, (u32)(end - v), &value) &&
           value >= min && value <= max ? (u8)value : 0u;
}

static void apply_prefs(NodeState *node, u8 *buf, u32 len, u32 *out_fem_lna) {
    const bool rs = mc_rs_prefs_record(buf, len);
    u8 rust_loc = 0xffu, old_loc = ADVERT_LOC_NONE, force_none = 0u;
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    cp->comp_local_2m = cp->comp_flood_h = 0u;
    cp->comp_advert_rearm = MC_COMP_ADV_LOCAL | MC_COMP_ADV_FLOOD;
#if defined(ARCH_ARM)
    /* Both serializers use adc_mult. Rust CompanionPrefs::serialize uses
     * multi_ack/rt_path; our native save_prefs uses multi_acks/rtpath.
     * Recognize the complete pair, regardless of record order. If absent or
     * mixed, don't guess from the numeric calibration alone. */
    enum { ADC_SEEN = 1u, RUST_ACK = 2u, RUST_PATH = 4u, NATIVE_PREF = 8u };
    u32 adc_format = 0u;
#endif
    buf[len] = 0u;
    char *p = (char *)buf;
    while (*p) {
        if (*p == '\r' || *p == '\n') { p++; continue; }
        char *end = p;
        while (*end && *end != '\r' && *end != '\n') end++;
        char *next = *end ? (end + 1) : end;
        *end = '\0';

        const char *v;
#ifdef MC_ALERT_FEATURE
#ifdef MC_ALERT_EXT_LED
        if ((v = match_pfx(p, "alert_v2=")) != 0) {
            mc_alert_store_load_v2(v);
        } else
#endif
        if ((v = match_pfx(p, "alert_v1=")) != 0) {
            mc_alert_store_load(v);
        } else if ((v = match_pfx(p, "alert_r1=")) != 0) {
            mc_alert_load_repeat(v);
        } else
#endif
        if ((v = match_pfx(p, "name=")) != 0) {
            if (*v != '\0') copy_cstr_lim(v, node->node_name, 31u);
        } else if ((v = match_pfx(p, "comp_lat_udeg=")) != 0) {
            i32 lat = parse_i32(v);
            if (lat >= -90000000 && lat <= 90000000) node->lat_udeg = lat;
        } else if ((v = match_pfx(p, "comp_lon_udeg=")) != 0) {
            i32 lon = parse_i32(v);
            if (lon >= -180000000 && lon <= 180000000) node->lon_udeg = lon;
        } else if ((v = match_pfx(p, "comp_rx_delay_ms=")) != 0) {
            g_comp_rx_delay_ms = parse_scaled(v, 1u);
        } else if ((v = match_pfx(p, "comp_airtime_milli=")) != 0) {
            g_comp_airtime_milli = parse_scaled(v, 1u);
        } else if ((v = match_pfx(p, "comp_other=")) != 0) {
            u32 u = parse_scaled(v, 1u);
            g_comp_manual_add = (u8)(u & 1u);
            g_comp_telem_modes = (u8)(u >> 8u);
            g_comp_multi_acks = (u8)((u >> 24u) & 1u);
            cp->multi_acks    = g_comp_multi_acks;
        } else if ((v = match_pfx(p, "comp_autoadd=")) != 0) {
            u32 u = parse_scaled(v, 1u);
            u32 hops = (u >> 8u) & 0xFFu;
            g_comp_autoadd_cfg = (u8)u;
            g_comp_autoadd_hops = (hops > 64u) ? 64u : (u8)hops;
        } else if ((v = match_pfx(p, "flood_max=")) != 0) {
            u32 u = parse_scaled(v, 1u);
            if (u <= 64u) {
                node->max_hops = (u8)u;
                node->flags |= NODE_FLAG_FLOOD_MAX_SET;
            }
        } else if ((v = match_pfx(p, "flood_max_unscoped=")) != 0) {
            u32 u = parse_scaled(v, 1u);
            if (u <= 64u) {
                node->flood_max_unscoped = (u8)u;
                node->flags |= NODE_FLAG_FLOOD_UNSCOPED_SET;
            }
        } else if ((v = match_pfx(p, "flood_max_advert=")) != 0) {
            u32 u = parse_scaled(v, 1u);
            if (u <= 64u) {
                node->flood_max_advert = (u8)u;
                node->flags |= NODE_FLAG_FLOOD_ADVERT_SET;
            }
        } else if ((v = match_pfx(p, "freq=")) != 0) {
            u32 f = parse_scaled(v, 1000000u);
            if (f >= 150000000u && f <= 2500000000u) node->radio.freq_hz = f;
        } else if ((v = match_pfx(p, "bw=")) != 0) {
            u32 bw = parse_scaled(v, 1000u);
            if (bw >= 7000u && bw <= 500000u) node->radio.bw_hz = mc_radio_snap_bw_hz(bw);
        } else if ((v = match_pfx(p, "sf=")) != 0) {
            u32 sf = parse_scaled(v, 1u);
            if (sf >= 5u && sf <= 12u) {
                node->radio.sf = (u8)sf;
                node->radio.preamble_len = (sf <= 8u) ? 32u : 16u;
            }
        } else if ((v = match_pfx(p, "cr=")) != 0) {
            u32 cr = parse_scaled(v, 1u);
            if (cr >= 5u && cr <= 8u) node->radio.cr = (u8)cr;
        } else if ((v = match_pfx(p, "tx=")) != 0) {
            i32 tx = parse_i32(v);
            if (tx >= -9 && tx <= 22) node->radio.tx_power = (i8)tx;
        } else if ((v = match_pfx(p, "rxgain=")) != 0) {
            u32 g = parse_scaled(v, 1u);
            cp->rx_boosted_gain = g ? 1u : 0u;
            if (g) node->radio.flags |= 1u;
            else   node->radio.flags &= (u8)~1u;
        } else if ((v = match_pfx(p, "fem_rxgain=")) != 0) {
            u32 g = parse_scaled(v, 1u) ? 1u : 0u;
            cp->fem_rxgain = (u8)g;
            if (out_fem_lna) {
                *out_fem_lna = g;
            } else {
                u32 *lna = (u32 *)mc_weak_ptr((void *)&g_fem_lna_en);
                if (lna) *lna = g;
            }
        } else if ((v = match_pfx(p, "fem_txgain=")) != 0) {
            cp->fem_txgain = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "pin=")) != 0) {
            u32 pin = parse_scaled(v, 1u);
            if (pin <= 999999u) {
                g_comp_ble_pin = pin;
                cp->ble_pin    = pin;
            }
        } else if ((v = match_pfx(p, "ble_name=")) != 0) {
            copy_cstr_lim(v, g_comp_ble_name, 31u);
#if defined(ARCH_ARM)
        } else if (!rs && match_pfx(p, "multi_ack=")) {
            adc_format |= RUST_ACK;
        } else if (!rs && match_pfx(p, "rt_path=")) {
            adc_format |= RUST_PATH;
#endif
        } else if ((v = match_pfx(p, "rtpath=")) != 0 || (rs && (v = match_pfx(p, "rt_path=")) != 0)) {
#if defined(ARCH_ARM)
            adc_format |= NATIVE_PREF;
#endif
            cp->rtpath = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "flood_guard=")) != 0) {
            g_comp_fg_en = parse_scaled(v, 1u) ? 1u : 0u;
        /* Legacy advert_interval/flood_advert_interval were never scheduled on
         * Companion, and even an untouched old config serializes flood=47. */
        } else if ((v = match_pfx(p, "comp_local_2m=")) != 0) {
            cp->comp_local_2m = parse_comp_interval(v, end, 30u, 120u);
        } else if ((v = match_pfx(p, "comp_flood_h=")) != 0) {
            cp->comp_flood_h = parse_comp_interval(v, end, 3u, 168u);
        } else if ((v = match_pfx(p, "int_thresh=")) != 0 || (rs && (v = match_pfx(p, "int_thr=")) != 0)) {
            u32 it = parse_scaled(v, 1u);
            if (it <= 255u) cp->int_thresh = (u8)it;
        } else if ((v = match_pfx(p, "cad=")) != 0) {
            cp->cad_enabled = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "rxdelay=")) != 0) {
            u32 rd = parse_scaled(v, 1000u);
            if (rd <= 20000u) cp->rx_delay_x1000 = (u16)rd;
        } else if ((v = match_pfx(p, "txdelay=")) != 0 || (rs && (v = match_pfx(p, "f_txdelay=")) != 0)) {
            u32 td = parse_scaled(v, 1000u);
            if (td <= 2000u) cp->tx_delay_x1000 = (u16)td;
        } else if ((v = match_pfx(p, "direct_txdelay=")) != 0 || (rs && (v = match_pfx(p, "d_txdelay=")) != 0)) {
            u32 dtd = parse_scaled(v, 1000u);
            if (dtd <= 2000u) cp->direct_tx_delay_x1000 = (u16)dtd;
        } else if ((v = match_pfx(p, "af=")) != 0) {
            u32 af_x1000 = parse_scaled(v, 1000u);
            if (af_x1000 <= 99000u) {
                cp->af_x1000  = af_x1000;
            }
        } else if ((v = match_pfx(p, "agc_reset_interval=")) != 0 || (rs && (v = match_pfx(p, "agc_int=")) != 0)) {
            u32 agc = parse_scaled(v, 1u);
            if (rs && match_pfx(p, "agc_int=")) agc = agc <= 255u ? agc * 4u : 1021u;
            if (agc <= 1020u) cp->agc_reset_s = (u16)agc;
        } else if ((v = match_pfx(p, "multi_acks=")) != 0 || (rs && (v = match_pfx(p, "multi_ack=")) != 0)) {
#if defined(ARCH_ARM)
            adc_format |= NATIVE_PREF;
#endif
            u32 ma = parse_scaled(v, 1u);
            if (ma <= 1u) {
                cp->multi_acks    = (u8)ma;
                g_comp_multi_acks = (u8)ma;
            }
        } else if ((v = match_pfx(p, "max_resend=")) != 0) {
            u32 mr = parse_scaled(v, 1u);
            cp->max_resend_attempts = (mr <= 3u) ? (u8)mr : 3u;
        } else if ((v = match_pfx(p, "gps_interval=")) != 0) {
            u32 gi = parse_scaled(v, 1u);
            if (gi >= 1u && gi <= 168u) cp->gps_interval_h = (u8)gi;
        } else if ((v = match_pfx(p, "led=")) != 0) {
            if (parse_scaled(v, 1u)) {
                node->flags &= (u16)~NODE_FLAG_LED_OFF;
                g_comp_led_en = 1u;
            } else {
                node->flags |= NODE_FLAG_LED_OFF;
                g_comp_led_en = 0u;
            }
        } else if ((v = match_pfx(p, "lat=")) != 0) {
            int neg = (*v == '-');
            if (neg) v++;
            u32 mag = parse_scaled(v, 1000000u);
            node->lat_udeg = neg ? -(i32)mag : (i32)mag;
        } else if ((v = match_pfx(p, "lon=")) != 0) {
            int neg = (*v == '-');
            if (neg) v++;
            u32 mag = parse_scaled(v, 1000000u);
            node->lon_udeg = neg ? -(i32)mag : (i32)mag;
#if defined(ARCH_ARM)
        } else if ((v = match_pfx(p, "adc_mult_lsb=")) != 0) {
            u32 am = parse_scaled(v, 1000u);
            if (am <= 10000u) {
                node->adc_mult_x1000 = (u16)(am ? am | MC_ADC_SCALE_LSB : 0u);
                adc_format |= ADC_SEEN | NATIVE_PREF;
            }
#endif
        } else if ((v = match_pfx(p, "adc_mult=")) != 0) {
            u32 am = parse_scaled(v, 1000u);
            if (am <= 10000u) {
                node->adc_mult_x1000 = (u16)mc_rs_adc_divider(node->board_id, am, rs, true);
#if defined(ARCH_ARM)
                adc_format |= ADC_SEEN;
#endif
            }
        } else if ((v = match_pfx(p, "batt_cutoff=")) != 0) {
            u32 bc = parse_scaled(v, 1u);
            if (bc == 0u || (bc >= BATT_CUTOFF_MIN_MV && bc <= BATT_CUTOFF_MAX_MV)) {
                cp->batt_cutoff_mv = (u16)bc;
            }
        } else if ((v = match_pfx(p, "batt_resume=")) != 0) {
            u32 br = parse_scaled(v, 1u);
            if (br == 0u || (br >= BATT_RESUME_MIN_MV && br <= BATT_RESUME_MAX_MV)) {
                cp->batt_resume_mv = (u16)br;
            }
        } else if ((v = match_pfx(p, "batt_sleep=")) != 0) {
            u32 bs = parse_scaled(v, 1u);
            if (bs >= BATT_SLEEP_MIN_MIN && bs <= BATT_SLEEP_MAX_MIN) {
                cp->batt_sleep_min = (u16)bs;
            }
        } else if ((v = match_pfx(p, "adv_loc=")) != 0) {
            rust_loc = parse_advert_loc(v);
            if (rust_loc == ADVERT_LOC_NONE) force_none = 1u;
        } else if ((v = match_pfx(p, "advert_loc_policy=")) != 0) {
            old_loc = parse_advert_loc(v);
            if (old_loc == ADVERT_LOC_NONE) force_none = 1u;
        } else if ((v = match_pfx(p, "manual_add=")) != 0 || (rs && (v = match_pfx(p, "man_add=")) != 0)) {
            g_comp_manual_add = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "telem_modes=")) != 0) {
            u32 tm = parse_scaled(v, 1u);
            if (tm <= 255u) g_comp_telem_modes = (u8)tm;
        } else if ((v = match_pfx(p, "autoadd_cfg=")) != 0 || (rs && (v = match_pfx(p, "auto_add=")) != 0)) {
            u32 ac = parse_scaled(v, 1u);
            if (ac <= 255u) g_comp_autoadd_cfg = (u8)ac;
        } else if ((v = match_pfx(p, "autoadd_hops=")) != 0 || (rs && (v = match_pfx(p, "auto_max=")) != 0)) {
            u32 ah = parse_scaled(v, 1u);
            if (ah <= 64u) g_comp_autoadd_hops = (u8)ah;
        } else if ((v = match_pfx(p, "tune_rx_ms=")) != 0) {
            g_comp_rx_delay_ms = parse_scaled(v, 1u);
        } else if ((v = match_pfx(p, "tune_af=")) != 0) {
            g_comp_airtime_milli = parse_scaled(v, 1u);
        } else if ((v = match_pfx(p, "repeat=")) != 0) {
            if (parse_scaled(v, 1u)) node->flags |= 1u;
            else                     node->flags &= (u16)~1u;
        } else if ((v = match_pfx(p, "gps_en=")) != 0 || (rs && (v = match_pfx(p, "gps=")) != 0)) {
            u8 en = parse_scaled(v, 1u) ? 1u : 0u;
            GpsCliCfg *gps = (GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
            if (gps) {
                gps->enabled = en;
                gps->hw_on   = en;
            }
            g_comp_gps_en = en;
            {
                u8 *gv = (u8 *)mc_weak_ptr((void *)&g_ui_gps_valid);
                if (gv) *gv = en ? 0u : 0xFFu;
            }
        } else if ((v = match_pfx(p, "gps_period=")) != 0 || (rs && (v = match_pfx(p, "gps_int=")) != 0)) {
            u32 ps = parse_scaled(v, 1u);
            if (ps <= 86400u) {
                node->gps_period_s = (ps > 0xFFFFu) ? 0xFFFFu : (u16)ps;
                GpsCliCfg *gps = (GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
                if (gps) gps->period_s = ps;
            }
        } else if ((v = match_pfx(p, "gps_firstfix=")) != 0) {
            u32 ff = parse_scaled(v, 1u);
            if (ff <= 86400u) {
                GpsCliCfg *gps = (GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
                if (gps) {
                    gps->firstfix_s = ff;
                    gps->flags     |= 0x08u; /* GPS_FLAG_FIRSTFIX_SET */
                }
            }
        } else if ((v = match_pfx(p, "wifi_ssid=")) != 0) {
            mc_rs_copy_wifi(g_rptr_wifi_ssid, 32u, (const u8 *)v, rs);
        } else if ((v = match_pfx(p, "wifi_pwd=")) != 0) {
            mc_rs_copy_wifi(g_rptr_wifi_pwd, 64u, (const u8 *)v, rs);
        } else if ((v = match_pfx(p, "wifi_enabled=")) != 0) {
            g_rptr_wifi_en = parse_scaled(v, 1u);
        } else if ((v = match_pfx(p, "wifi_ps=")) != 0) {
            g_rptr_wifi_ps = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "wifi_wpa3=")) != 0) {
            g_rptr_wifi_wpa3 = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "ble_enabled=")) != 0) {
            g_rptr_ble_en = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "fw_mode=")) != 0 || (v = match_pfx(p, "fw_auto=")) != 0) {
            u32 fa = parse_scaled(v, 1u);
            if (fa <= 2u) cp->fw_mode = (u8)fa;
        } else if ((v = match_pfx(p, "fw_channel=")) != 0) {
            cp->fw_channel = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "fw_server=")) != 0) {
            copy_cstr_lim(v, (u8 *)cp->fw_server, 63u);
        } else if ((v = match_pfx(p, "fw_source=")) != 0) {
            u32 sl = 0u;
            while (sl < 32u) {
                i32 hi = mc_hex_nibble((u8)v[sl * 2u]);
                if (hi < 0) break;
                i32 lo = mc_hex_nibble((u8)v[sl * 2u + 1u]);
                if (lo < 0) break;
                cp->fw_source[sl++] = (u8)((hi << 4) | lo);
            }
            cp->fw_source_len = (u8)sl;
        } else if ((v = match_pfx(p, "hash_mode=")) != 0) {
            u32 hm = parse_scaled(v, 1u);
            if (hm <= 2u) {
                g_comp_hash_mode = (u8)hm;
                node->flags = (u16)((node->flags & (u16)~NODE_FLAG_HASH_MODE_MASK) |
                                    ((u16)hm << NODE_FLAG_HASH_MODE_SHIFT));
            }
        } else if ((v = match_pfx(p, "defs_nm=")) != 0) {
            copy_cstr_lim(v, g_comp_scope_name, 31u);
        } else if ((v = match_pfx(p, "defs_key=")) != 0) {
            for (u32 i = 0; i < 16u; i++) {
                i32 hi = mc_hex_nibble((u8)v[0]);
                i32 lo = mc_hex_nibble((u8)v[1]);
                if (hi < 0 || lo < 0) break;
                g_comp_scope_key[i] = (u8)((hi << 4) | lo);
                v += 2;
            }
        } else if ((v = match_pfx(p, "rcli_seen=")) != 0) {
            load_rcli_seen(v);
        } else if ((v = match_pfx(p, "ota_root=")) != 0) {
            /* Same rule as repeater_storage.c: only "unpinned" drops the built-in root. */
            u8  fps[128];
            u32 rc = parse_fps(v, fps);
            if (rc != 0u) {
                memcpy(g_comp_ota_roots, fps, rc * 32u);
                g_comp_ota_policy.root_cnt = rc;
                cp->fw_root_cnt = (u8)rc;
            } else if (match_pfx(v, "unpinned") != 0) {
                g_comp_ota_policy.root_cnt = 0u;
                cp->fw_root_cnt = 0u;
                cp->fw_root_off = 1u;
            }
        } else if ((v = match_pfx(p, "ota_floor=")) != 0) {
            cp->ota_floor = parse_scaled(v, 1u);
            if (cp->ota_floor > g_comp_ota_policy.min_build) g_comp_ota_policy.min_build = cp->ota_floor;
        } else if ((v = match_pfx(p, "ota_owner=")) != 0) {
            u32 oc = parse_fps(v, g_comp_ota_owners);
            g_comp_ota_policy.owner_cnt = oc;
            cp->fw_owner_cnt = (u8)oc;
        } else if ((v = match_pfx(p, "tz_offset=")) != 0) {
            int neg = 0;
            if (*v == '-') { neg = 1; v++; }
            else if (*v == '+') { v++; }
            u32 sec = parse_scaled(v, 3600u);
            if (sec > 50400u) sec = 50400u;
            u32 qh = mc_udiv32(sec, 900u);
            g_comp_tz_sec = neg ? -(i32)sec : (i32)sec;
            node->tz_quarter_hrs = (i8)(neg ? -(i32)qh : (i32)qh);
        } else if ((v = match_pfx(p, "ui_show_clock=")) != 0) {
            g_comp_ui_show_clock = parse_scaled(v, 1u) ? 1u : 0u;
        } else if ((v = match_pfx(p, "screen=")) != 0) {
            u32 m = parse_scaled(v, 1u);
            if (m > 2u) m = 0u;
            g_comp_screen_mode = (u8)m;
            g_comp_screen_dirty = 1u;
        } else if ((v = match_pfx(p, "screen_timeout=")) != 0) {
            u32 sec = parse_scaled(v, 1u);
            if (sec >= UI_SCREEN_TIMEOUT_MIN_S && sec <= UI_SCREEN_TIMEOUT_MAX_S) {
                cp->screen_timeout_s = (u16)sec;
                g_comp_screen_dirty  = 1u;
            }
        } else if ((v = match_pfx(p, "screen_home=")) != 0) {
            u32 hp = parse_scaled(v, 1u);
            if (hp <= 6u) {
                cp->screen_home     = (u8)hp;
                g_comp_screen_dirty = 1u;
            }
        } else if ((v = match_pfx(p, "time_sync=")) != 0) {
            u32 m = parse_scaled(v, 1u);
            if (mc_timesync_set_mode) mc_timesync_set_mode(m);
        } else if ((v = match_pfx(p, "time_key=")) != 0) {
            u8 key32[32];
            u32 ok = 1u;
            for (u32 i = 0; i < 32u; i++) {
                i32 hi = mc_hex_nibble((u8)v[0]);
                i32 lo = mc_hex_nibble((u8)v[1]);
                if (hi < 0 || lo < 0) { ok = 0u; break; }
                key32[i] = (u8)((hi << 4) | lo);
                v += 2;
            }
            if (ok) {
                memcpy(cp->time_key_pub, key32, 32u);
                cp->time_key_custom = 1u;
                if (mc_timesync_set_key) mc_timesync_set_key(key32);
            }
        } else if (match_pfx(p, "mcsp_cur=") != 0) {
            if (mc_mcsp_client_prefs_load_kv) mc_mcsp_client_prefs_load_kv((const u8 *)p);
        }
        p = next;
    }
#if defined(ARCH_ARM)
    if (!rs && adc_format == (ADC_SEEN | RUST_ACK | RUST_PATH)) {
        const McBoardDesc *bd = mc_board_desc();
        u32 am = node->adc_mult_x1000;
        /* Recognized legacy Rust record: use the default board scale only
         * when the imported divider ratio maps to it (T096: 4.900 -> 4307).
         * Native records already use mV per ADC LSB. */
        if (bd && am != 0u && am <= 10000u && ((am * 3600u + 2048u) / 4096u) == (u32)bd->batt_scale)
            node->adc_mult_x1000 = 0u;
    }
#endif
    /* Legacy C wrote PREFS even without user opt-in. SHARE was explicit.
     * If records disagree, never override an explicit opt-out. */
    node->advert_loc_policy = force_none ? ADVERT_LOC_NONE
                            : rust_loc != 0xffu ? rust_loc
                            : old_loc == ADVERT_LOC_SHARE ? ADVERT_LOC_SHARE : ADVERT_LOC_NONE;
}

/* A checkpoint is a lower bound, never proof that time kept running
 * without power. Only a fresh clock source can enable new checkpoints. */
static u32 s_clock_saved;
static u32 s_clock_retry_ms;

static void restore_clock(NodeState *node, u32 epoch) {
    s_clock_saved = epoch;
    s_clock_retry_ms = 0u;
    if (epoch && epoch + 1u > node->rtc_sec) node->rtc_sec = epoch + 1u;
}

u32 mc_companion_clock_due(const NodeState *node, u32 now_ms) {
    if (s_clock_retry_ms) {
        if ((i32)(now_ms - s_clock_retry_ms) < 0) return 0u;
        s_clock_retry_ms = 0u;
    }
    u32 utc = node->rtc_sec;
    if (utc < 1715806200u || utc > 4102444800u) return 0u;
    u32 diff = utc >= s_clock_saved ? utc - s_clock_saved : s_clock_saved - utc;
    if (diff < 15u * 60u) return 0u;
    u32 state = mc_timesync_get_clock_state();
    return state == TIME_CLOCK_TRUSTED || (state == TIME_CLOCK_APPROX && utc > s_clock_saved);
}

void mc_companion_checkpoint_clock(const NodeState *node, const FlashOps *fl,
                                   u32 base, u8 *scratch, u32 now_ms) {
    u32 utc = node->rtc_sec;
    if (mc_storage_save_clock(fl, base + 0x6000u, scratch, utc)) s_clock_saved = utc;
    /* Bound repeated time corrections and failed writes using monotonic time. */
    s_clock_retry_ms = now_ms + 60000u;
    if (!s_clock_retry_ms) s_clock_retry_ms = 1u;
}

/* A deleted record may have held the latest cursor. Store it in the same
 * checksummed snapshot, only when no live record covers it. D336 readers
 * consume whole records and ignore a short tail, even for an empty list. */
#define CONTACT_FLOOR_TAG 0x31465343u /* CSF1 */
#define CONTACT_FLOOR_LEN 8u

static u32 load_mclg_contacts(const FlashOps *fl, u32 base, u32 end, u8 *scratch_4k) {
    u32 best_data = 0u, best_len = 0u;
    if (mc_storage_log_find_latest) {
        i32 n = mc_storage_log_find_latest(fl, base, end, &best_data);
        if (n == -1) {
            /* Legitimately empty log (no snapshots written yet) */
            g_comp_contact_cnt = 0u;
            g_comp_contacts_load_err = 0u;
            return 1u;
        }
        if (n < -1) {
            /* Flash I/O read failure: refuse to publish partial/empty state */
            g_comp_contacts_load_err = 1u;
            return 0u;
        }
        best_len = (u32)n;
    } else {
        u32 best_seq = 0u;
        u32 at = base;
        while (at + 16u <= end) {
            if (fl->read(fl->ctx, at, scratch_4k, 16u) != MC_FL_OK) {
                g_comp_contacts_load_err = 1u;
                return 0u;
            }
            if (mc_rd_le32(scratch_4k) != 0x474C434Du) { /* "MCLG" */
                at = ((at >> 12) + 1u) << 12;
                continue;
            }
            u32 seq = mc_rd_le32(scratch_4k + 4u);
            u32 len = mc_rd_le32(scratch_4k + 8u);
            u32 dstart = at + 16u;
            if (dstart + len > end) {
                at = ((at >> 12) + 1u) << 12;
                continue;
            }
            if (best_seq == 0u || (i32)(seq - best_seq) > 0) {
                best_seq = seq;
                best_data = dstart;
                best_len = len;
            }
            at += (len + 19u) & ~3u;
        }
        if (best_seq == 0u) {
            g_comp_contact_cnt = 0u;
            g_comp_contacts_load_err = 0u;
            return 1u;
        }
    }

    u32 cnt = 0u;
    while (best_len >= COMP_CONT_DISK_LEN && cnt < COMP_MAX_CONTACTS) {
        if (fl->read(fl->ctx, best_data, scratch_4k, COMP_CONT_DISK_LEN) != MC_FL_OK) {
            /* Mid-snapshot flash read error: NEVER publish a truncated prefix as loaded! */
            g_comp_contact_cnt = 0u;
            g_comp_contacts_load_err = 1u;
            return 0u;
        }
        commit_one_contact(scratch_4k, &cnt);
        best_data += COMP_CONT_DISK_LEN;
        best_len  -= COMP_CONT_DISK_LEN;
    }
    if (best_len == CONTACT_FLOOR_LEN) {
        if (fl->read(fl->ctx, best_data, scratch_4k, CONTACT_FLOOR_LEN) != MC_FL_OK) {
            g_comp_contact_cnt = 0u;
            g_comp_contacts_load_err = 1u;
            return 0u;
        }
        if (mc_rd_le32(scratch_4k) == CONTACT_FLOOR_TAG &&
            mc_rd_le32(scratch_4k + 4u) > g_comp_contact_floor)
            g_comp_contact_floor = mc_rd_le32(scratch_4k + 4u);
    }
    publish_loaded_contacts(cnt);
    g_comp_contacts_load_err = 0u;
    return 1u;
}

/* Resolve contacts layout tag at +0xA000/+0xB000 and load MCLG contacts (#01/#87):
 * - n == -1 (genuinely absent tag): legacy 0x28000 layout
 * - n == 4 && "ring":               wide 0x14000 ring layout
 * - I/O read error (n == -2/-3) or unknown valid tag: refuse to guess or overwrite! */
static u32 comp_load_layout_contacts(const FlashOps *fl, u32 comp_base, u32 comp_size, u8 *scratch_4k) {
    s_ring_tag_pending = 0u;
    u32 log_off = 0x28000u;
    if (mc_storage_load_pair_safe) {
        i32 n = mc_storage_load_pair_safe(fl, comp_base + 0xA000u, comp_base + 0xB000u, scratch_4k, 32u);
        if (n == -2 || n == -3) {
            g_comp_contact_cnt = 0u;
            g_comp_contacts_load_err = 1u;
            g_comp_mclg_off = 0u;
            return 0u;
        }
        if (n >= 0) {
            if (n == 4 && mc_rd_le32(scratch_4k) == 0x676E6972u) {
                log_off = 0x14000u; /* "ring" */
            } else {
                g_comp_contact_cnt = 0u;
                g_comp_contacts_load_err = 1u;
                g_comp_mclg_off = 0u;
                return 0u;
            }
        }
    }
    g_comp_mclg_off = log_off;
    if (log_off >= comp_size) {
        g_comp_contact_cnt = 0u;
        g_comp_contacts_load_err = 0u;
        return 0u;
    }
    return load_mclg_contacts(fl, comp_base + log_off, comp_base + comp_size, scratch_4k);
}

#ifdef MC_ALERT_FEATURE
/* Only recognize existing text prefs in the documented primary pair; never
 * reinterpret a valid generic blob (e.g. identity/keys) as prefs. */
static u32 alert_is_prefs(const u8 *buf, u32 n) {
    if (n < 5u || (memcmp(buf, "name=", 5u) && memcmp(buf, "freq=", 5u))) return 0u;
    for (u32 i = 0u; i < n; ++i) if (!buf[i]) return 0u;
    return 1u;
}
static u32 alert_slot_ok(const FlashOps *fl, u32 addr, u8 *buf) {
    i32 n = mc_storage_load_pair_safe(fl, addr, addr, buf, 3584u);
    if (n > 0) return alert_is_prefs(buf, (u32)n);
    /* An unreadable, corrupt, occupied or partly erased sibling is NOT free. */
    if (fl->read(fl->ctx, addr, buf, 4096u) != MC_FL_OK) return 0u;
    for (u32 i = 0u; i < 4096u; ++i) if (buf[i] != 255u) return 0u;
    return 1u;
}
static u32 alert_slots_ok(const FlashOps *fl, u32 base, u8 *buf) {
    return alert_slot_ok(fl, base + 0x2000u, buf) && alert_slot_ok(fl, base + 0x3000u, buf);
}

static const char alert_key[] = "alert_v1=";
static const char reminder_key[] = "alert_r1=";
#define REMINDER_ROW (sizeof(reminder_key) + 4u)
#define ALERT_ROWS (sizeof(alert_key) + 2u * MC_ALERT_CFG_LEN + REMINDER_ROW)
static u32 alert_append(u8 *buf, u32 *pos) {
    if (3584u - *pos < ALERT_ROWS) return 0u;
#ifdef MC_ALERT_EXT_LED
    /* Rollback: old firmware must never interpret LED=2 as its onboard LED. */
    const char *key = mc_alert_config[0] == 2u ? "alert_v2=" : alert_key;
#else
    const char *key = alert_key;
#endif
    mc_buf_puts(buf, 3584u, pos, key);
    mc_buf_put_hex(buf, 3584u, pos, mc_alert_config, MC_ALERT_CFG_LEN);
    mc_buf_putc(buf, 3584u, pos, '\n');
    u8 minutes[2];
    mc_wr_le16(minutes, mc_alert_repeat_minutes);
    mc_buf_puts(buf, 3584u, pos, reminder_key);
    mc_buf_put_hex(buf, 3584u, pos, minutes, sizeof(minutes));
    mc_buf_putc(buf, 3584u, pos, '\n');
    return 1u;
}

static void alert_verify_commit(const FlashOps *fl, u32 base, u8 *buf, u32 pos) {
    /* Read through the CRC+generation selector and verify the appended line. */
    u8 expect[ALERT_ROWS];
    memcpy(expect, buf + pos - sizeof(expect), sizeof(expect));
    if (mc_storage_load_pair_safe(fl, base + 0x2000u, base + 0x3000u, buf, 3584u) == (i32)pos &&
        !memcmp(buf + pos - sizeof(expect), expect, sizeof(expect))) mc_alert_store_committed();
}

/* SET alone must not rewrite the rest of the user's prefs (unknown fields
 * included). Copy their bytes verbatim, changing only our tagged line(s).
 * A failed attempt is not reported as durable; the next SET can retry. */
void mc_alert_store_poll(NodeState *node, const FlashOps *fl, u32 base, u8 *buf) {
    if (!mc_alert_store_take_pending() || !mc_alert_store_enabled() || !node || !fl || !base) return;
    if (!alert_slots_ok(fl, base, buf)) return;
    i32 n = mc_storage_load_pair_safe(fl, base + 0x2000u, base + 0x3000u, buf, 3584u);
    if (n <= 0) {
        /* Only let the native serializer initialize a verified empty pair. */
        for (u32 off = 0x2000u; off <= 0x3000u; off += 0x1000u) {
            if (fl->read(fl->ctx, base + off, buf, 4096u) != MC_FL_OK) return;
            for (u32 i = 0u; i < 4096u; ++i) if (buf[i] != 255u) return;
        }
        (void)mc_companion_save_prefs(node, fl, base, buf);
        return;
    }
    if (!alert_is_prefs(buf, (u32)n)) return;
    u32 pos = 0u;
    for (u32 i = 0u; i < (u32)n; ) {
        u32 begin = i;
        while (i < (u32)n && buf[i] != '\r' && buf[i] != '\n') ++i;
        u32 ours = (i - begin >= sizeof(alert_key) - 1u && !memcmp(buf + begin, alert_key, sizeof(alert_key) - 1u));
#ifdef MC_ALERT_EXT_LED
        if (!ours && i - begin >= sizeof(alert_key) - 1u &&
            (!memcmp(buf + begin, "alert_v2=", sizeof(alert_key) - 1u) )) ours = 1u;
#endif
        if (!ours && i - begin >= sizeof(reminder_key) - 1u &&
            !memcmp(buf + begin, reminder_key, sizeof(reminder_key) - 1u)) ours = 1u;
        while (i < (u32)n && (buf[i] == '\r' || buf[i] == '\n')) ++i;
        if (!ours) { memmove(buf + pos, buf + begin, i - begin); pos += i - begin; }
    }
    if (pos && buf[pos-1u] != '\n' && buf[pos-1u] != '\r') mc_buf_putc(buf, 3584u, &pos, '\n');
    if (!alert_append(buf, &pos)) return;
    if (!mc_storage_save_pair_safe(fl, base + 0x2000u, base + 0x3000u, buf, pos)) return;
    alert_verify_commit(fl, base, buf, pos);
}
#endif

#if defined(ARCH_ARM)

typedef struct {
    const FlashOps *fl;
    u32 a0_base, a0_end;
    u32 a1_base, a1_end;
} LntView;

static i32 lnt_read(const LntView *v, u32 voff, u8 *dst, u32 len) {
    u32 len0 = v->a0_end - v->a0_base;
    while (len > 0u) {
        u32 phys, chunk;
        if (voff < len0) {
            phys = v->a0_base + voff;
            chunk = len0 - voff;
        } else {
            u32 off1 = voff - len0;
            u32 len1 = v->a1_end - v->a1_base;
            if (off1 >= len1) return 1;
            phys = v->a1_base + off1;
            chunk = len1 - off1;
        }
        if (chunk > len) chunk = len;
        if (v->fl->read(v->fl->ctx, phys, dst, chunk) != MC_FL_OK) return 1;
        voff += chunk;
        dst  += chunk;
        len  -= chunk;
    }
    return 0;
}

static u32 lnt_crc32_checked(const LntView *v, u32 voff, u32 len, u8 *buf, u32 *out_crc) {
    u32 crc = 0xFFFFFFFFu;
    while (len > 0u) {
        u32 chunk = (len > 512u) ? 512u : len;
        if (lnt_read(v, voff, buf, chunk) != 0) return 0u;
        for (u32 i = 0; i < chunk; i++) {
            crc ^= (u32)buf[i];
            for (u32 b = 0; b < 8u; b++) {
                u32 mask = -(crc & 1u);
                crc = (crc >> 1) ^ (0xEDB88320u & mask);
            }
        }
        voff += chunk;
        len  -= chunk;
    }
    if (out_crc) *out_crc = ~crc;
    return 1u;
}

static u32 lnt_crc32(const LntView *v, u32 voff, u32 len, u8 *buf) {
    u32 crc = 0u;
    return lnt_crc32_checked(v, voff, len, buf, &crc) ? crc : 0u;
}

static void lnt_stream_contacts(const LntView *v, u32 voff, u32 rem, u8 *scratch_4k) {
    u8 rec[COMP_CONT_DISK_LEN];
    u32 fill = 0, cnt = 0, expect_run = 0;
    while (rem > 0u) {
        u32 chunk = (rem > 2048u) ? 2048u : rem;
        if (lnt_read(v, voff, scratch_4k, chunk) != 0) break;
        voff += chunk;
        rem  -= chunk;
        for (u32 i = 0; i < chunk; i++) {
            u8 b = scratch_4k[i];
            if (expect_run) {
                expect_run = 0u;
                for (u32 z = 0; z < (u32)b; z++) {
                    rec[fill++] = 0u;
                    if (fill >= COMP_CONT_DISK_LEN) {
                        commit_one_contact(rec, &cnt);
                        fill = 0u;
                    }
                }
            } else if (b == 0u) {
                expect_run = 1u;
            } else {
                rec[fill++] = b;
                if (fill >= COMP_CONT_DISK_LEN) {
                    commit_one_contact(rec, &cnt);
                    fill = 0u;
                }
            }
        }
    }
    publish_loaded_contacts(cnt);
}

#ifndef MCFW_COUNTER
#define MCFW_COUNTER 0u
#endif

static void comp_init_ota_policy(u8 board_id) {
    g_comp_ota_policy.roots     = g_comp_ota_roots;
    g_comp_ota_policy.root_cnt  = 0u;
    g_comp_ota_policy.owners    = g_comp_ota_owners;
    g_comp_ota_policy.owner_cnt = 0u;
    g_comp_ota_policy.board_id  = board_id;
    g_comp_ota_policy.role_id   = MCEP_ROLE_COMPANION;
    g_comp_ota_policy._pad      = 0u;
    g_comp_ota_policy.min_build = (u32)(MCFW_COUNTER);

    mc_cli_prefs_ensure_init();
    g_rptr_wifi_en = 1u;
    g_rptr_wifi_ps = 1u;
    g_rptr_wifi_wpa3 = 0u;
    g_rptr_ble_en  = 1u;
#if defined(MCFW_DEFAULT_ROOT_EN) && MCFW_DEFAULT_ROOT_EN
    {
        const u32 def_root[8] = {
            (u32)(MCFW_ROOT_W0), (u32)(MCFW_ROOT_W1), (u32)(MCFW_ROOT_W2), (u32)(MCFW_ROOT_W3),
            (u32)(MCFW_ROOT_W4), (u32)(MCFW_ROOT_W5), (u32)(MCFW_ROOT_W6), (u32)(MCFW_ROOT_W7),
        };
        for (u32 i = 0u; i < 8u; i++) {
            mc_wr_le32(g_comp_ota_roots + i * 4u, def_root[i]);
        }
        g_comp_ota_policy.root_cnt = 1u;
        g_cli_prefs.fw_root_cnt    = 1u;
    }
#endif
}

static inline __attribute__((always_inline)) u32 comp_load_mcrs_flash(
    NodeState *node, const FlashOps *fl,
    u8 *scratch_4k, u32 *out_fem_lna, u32 strict_id) {
    u32 got_id = 0u;
    comp_init_ota_policy(0u);
#ifdef MC_ALERT_FEATURE
    mc_alert_store_native(0u);
#endif
    g_comp_ble_pin   = 0u;
    g_rptr_ble_en    = 1u;
    g_comp_bonds_len = 0u;
    g_comp_mcrs_base = 0u;
    g_comp_mcrs_lent = 0u;

    mc_companion_init_channels();

    u32 comp_base, comp_size, fallback_base = 0u;
    LntView lv = { fl, 0u, 0u, 0u, 0u };
    if (node->board_id == BOARD_T096 || node->board_id == BOARD_MESHPOCKET) {
        comp_base = 0x0009C000u; comp_size = 0x00038000u;
        lv.a0_base = 0x00092000u; lv.a0_end = 0x0009C000u;
    } else if (node->board_id == BOARD_TECHO) {
        comp_base = 0x01010000u; comp_size = 0x00100000u;
        fallback_base = 0x0009C000u;
    } else {
        comp_base = 0x0008F000u; comp_size = 0x00042000u;
        lv.a0_base = 0x000D1000u; lv.a0_end = 0x000D6000u;
        lv.a1_base = 0x000ED000u; lv.a1_end = 0x000F4000u;
        fallback_base = 0x0009C000u;
    }

    /* Step A: MCRS-LNT lent-partition rescue */
    i32 lent = lv.a0_base != 0u ? lnt_read(&lv, 0u, scratch_4k, 16u) : -1;
    if (strict_id && lent != 0) return MC_ID_HOLD;
    if (lv.a0_base != 0u && lent == 0 &&
        mc_rd_le32(scratch_4k) == 0x5352434Du &&
        mc_rd_le32(scratch_4k + 4u) == 0x544E4C2Du) {
        u32 vcap = (lv.a0_end - lv.a0_base) + (lv.a1_end - lv.a1_base);
        u32 at = 16u;
        while (at + 12u <= vcap) {
            u8 hdr[12];
            if (lnt_read(&lv, at, hdr, 12u) != 0) {
                if (strict_id) return MC_ID_HOLD;
                break;
            }
            if (mc_rd_le32(hdr) != 0x5252434Du) break; /* "MCRR" */
            u8  tag  = hdr[4];
            u8  key  = hdr[5];
            u16 dlen = mc_rd_le16(hdr + 6u);
            u32 want_crc = mc_rd_le32(hdr + 8u);
            u32 rec_sz = ((u32)dlen + 15u) & ~3u;
            if (at + rec_sz > vcap) {
                if (strict_id) return MC_ID_HOLD;
                break;
            }
            u32 crc_ok = lnt_crc32(&lv, at + 12u, dlen, scratch_4k) == want_crc;
            if (strict_id && tag == 1u && key == 0u && (dlen != 96u || !crc_ok))
                return MC_ID_HOLD;
            if (crc_ok) {
                if (tag == 2u) {
                    lnt_stream_contacts(&lv, at + 12u, dlen, scratch_4k);
                } else if (tag == 1u && dlen <= 3584u) {
                    if (dlen == 0u || lnt_read(&lv, at + 12u, scratch_4k, dlen) == 0) {
                        if (key == 0u && dlen == 96u) {
                            if (strict_id && mc_identity_decode(scratch_4k, 0u, NULL, NULL) != MC_ID_OK)
                                return MC_ID_HOLD;
                            if (strict_id && got_id && memcmp(node->pub_key, scratch_4k + 64u, 32u))
                                return MC_ID_HOLD;
                            apply_id(node, scratch_4k);
                            got_id = 1u;
                        } else if (key == 1u) {
                            apply_prefs(node, scratch_4k, dlen, out_fem_lna);
                        } else if (key == 2u) {
                            apply_channels(scratch_4k, dlen);
                        } else if (key == 3u && dlen >= 4u) {
                            restore_clock(node, mc_rd_le32(scratch_4k));
                        } else if (key == 4u) {
                            u32 blen = (dlen > 200u) ? 200u : dlen;
                            g_comp_bonds_len = blen;
                            memcpy(g_comp_bonds_buf, scratch_4k, blen);
                        }
                    } else if (strict_id && key == 0u) {
                        return MC_ID_HOLD;
                    }
                }
            }
            at += rec_sz;
        }
        if (got_id) {
            if (strict_id) {
                /* During in-place OTA, comp_base (STAGING_IP) legitimately holds
                 * raw firmware staging bytes until mc_companion_lnt_take_back().
                 * Only hold if comp_base still contains a different valid MCRS key. */
                u32 native = mc_identity_read_pair(fl, comp_base, scratch_4k, 1u);
                if (native == MC_ID_OK &&
                    (mc_identity_decode(scratch_4k, 0u, NULL, NULL) != MC_ID_OK ||
                     memcmp(node->pub_key, scratch_4k + 64u, 32u) != 0))
                    return MC_ID_HOLD;
            }
            g_comp_mcrs_lent = 1u;
            return 1u;
        }
        if (strict_id) return MC_ID_HOLD;
    }

#ifdef MC_ALERT_FEATURE
    const u32 primary_base = comp_base;
#endif
    /* Step B: Direct COMPANION_REGION CompBlob + Clock Journal + MCLG */
    if (!mc_storage_load_pair_safe) return 0u;
    if (strict_id) {
        u32 evidence = mc_identity_read_pair(fl, comp_base, scratch_4k, 0u);
        if (evidence == MC_ID_EMPTY && fallback_base != 0u) {
            comp_base = fallback_base;
            comp_size = 0x00038000u;
            evidence = mc_identity_read_pair(fl, comp_base, scratch_4k, 1u);
        }
        if (evidence != MC_ID_OK) return evidence;
        if (mc_identity_decode(scratch_4k, 0u, NULL, NULL) != MC_ID_OK) return MC_ID_HOLD;
    } else {
    i32 id_len = mc_storage_load_pair_safe(fl, comp_base, comp_base + 0x1000u, scratch_4k, 128u);
    if (id_len != 96) {
        if (fallback_base == 0u) return 0u;
        comp_base = fallback_base;
        comp_size = 0x00038000u;
        id_len = mc_storage_load_pair_safe(fl, comp_base, comp_base + 0x1000u, scratch_4k, 128u);
        if (id_len != 96) return 0u;
    }

    }

    g_comp_mcrs_base = comp_base;
    g_comp_mcrs_size = comp_size;
    apply_id(node, scratch_4k);
    got_id = 1u;

    restore_clock(node, mc_storage_load_clock(fl, comp_base + 0x6000u, scratch_4k));
#ifdef MC_ALERT_FEATURE
    if (comp_base == primary_base && alert_slots_ok(fl, comp_base, scratch_4k))
        mc_alert_store_native(1u);
#endif

    i32 n = mc_storage_load_pair_safe(fl, comp_base + 0x2000u, comp_base + 0x3000u, scratch_4k, 3584u);
    if (n > 0) apply_prefs(node, scratch_4k, (u32)n, out_fem_lna);

    (void)mc_companion_load_channels(fl, comp_base, scratch_4k);

    n = mc_storage_load_pair_safe(fl, comp_base + 0x8000u, comp_base + 0x9000u, scratch_4k, 200u);
    if (n > 0) {
        u32 blen = ((u32)n > 200u) ? 200u : (u32)n;
        g_comp_bonds_len = blen;
        memcpy(g_comp_bonds_buf, scratch_4k, blen);
    }

    (void)comp_load_layout_contacts(fl, comp_base, comp_size, scratch_4k);
    return got_id;
}

u32 mc_companion_load_mcrs_flash(NodeState *node, const FlashOps *fl,
                                 u8 *scratch_4k, u32 *out_fem_lna) {
    return comp_load_mcrs_flash(node, fl, scratch_4k, out_fem_lna, 0u);
}

u32 mc_promicro_companion_identity_boot(NodeState *node, const FlashOps *fl, u8 *scratch,
                                       u32 *out_fem_lna, const u8 *lfs, u32 lfs_size,
                                       void (*rng_fill)(u8 *, u32)) {
    const u32 home = 0x0008F000u, home_len = 0x00042000u;
    if (!node || !fl || !scratch || node->board_id != BOARD_PROMICRO ||
        node->role != MC_ADV_TYPE_CHAT) return MC_ID_HOLD;
    u32 result = comp_load_mcrs_flash(node, fl, scratch, out_fem_lna, 1u);
    if (result != MC_ID_EMPTY) return result;

    /* Only documented r90 Companion slots. Never write these old addresses. */
    u8 legacy[96];
    u32 old = mc_identity_read_pair(fl, 0x0007B000u, legacy, 1u);
    if (old == MC_ID_HOLD ||
        (old == MC_ID_OK &&
         mc_identity_decode(legacy, 0u, node->prv_key, node->pub_key) != MC_ID_OK))
        return MC_ID_HOLD;

    /* _main.id is a verified named source; a nonblank unreadable filesystem
     * is not a blank device. No import from the role-shared ASM log. */
    if (!lfs || lfs_size == 0u) return MC_ID_HOLD;
    u32 named = mc_identity_read_lfs(lfs, lfs_size, scratch);
    if (named == MC_ID_HOLD) return MC_ID_HOLD;
    if (named == MC_ID_OK &&
        ((old == MC_ID_OK && memcmp(node->pub_key, scratch, 32u)) ||
         mc_identity_decode(scratch, 1u, node->prv_key, node->pub_key) != MC_ID_OK))
        return MC_ID_HOLD;

    if (old == MC_ID_EMPTY && named == MC_ID_EMPTY) {
        if (!mc_identity_proven_blank(fl, 0x000ED000u, lfs_size)) return MC_ID_HOLD;
        /* Inspect fixed role-owned and shared settings/log regions for occupancy,
         * never scan for or import keys from arbitrary application bytes. */
        if (!rng_fill || !mc_identity_proven_blank(fl, home, home_len) ||
            !mc_identity_proven_blank(fl, 0x0008A000u, 0x00004000u) ||
            !mc_identity_proven_blank(fl, 0x000D1000u, 0x00005000u) ||
            !mc_identity_proven_blank(fl, 0x000DA000u, 0x00010000u)) return MC_ID_HOLD;
        u8 seed[MC_SEED_SIZE];
        rng_fill(seed, sizeof(seed));
        mc_ed25519_from_seed(seed, node->prv_key, node->pub_key);
    }

    memcpy(legacy, node->prv_key, 64u);
    memcpy(legacy + 64u, node->pub_key, 32u);
    if (!mc_storage_save_pair_safe ||
        !mc_storage_save_pair_safe(fl, home, home + 0x1000u, legacy, 96u) ||
        mc_identity_read_pair(fl, home, scratch, 0u) != MC_ID_OK ||
        memcmp(legacy, scratch, 96u) != 0) return MC_ID_HOLD;
    g_comp_mcrs_base = home;
    g_comp_mcrs_size = home_len;
    g_comp_mclg_off = 0u;
#ifdef MC_ALERT_FEATURE
    mc_alert_store_native(1u);
#endif
    return MC_ID_OK;
}

static u32 crc32_step(u32 crc, u8 byte) {
    crc ^= (u32)byte;
    for (u32 b = 0u; b < 8u; b++) {
        u32 mask = -(crc & 1u);
        crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
    return crc;
}

u32 mc_companion_lnt_take_back(NodeState *node, const FlashOps *fl, u8 *scratch_4k) {
    if (!node || !fl || !scratch_4k) return 0u;
    if (g_comp_mcrs_lent == 0u || !mc_storage_save_pair_safe) return 0u;
    if (node->board_id == BOARD_TECHO) return 0u;

    u32 comp_base, comp_size;
    LntView lv = { fl, 0u, 0u, 0u, 0u };
    if (node->board_id == BOARD_T096 || node->board_id == BOARD_MESHPOCKET) {
        comp_base = 0x0009C000u; comp_size = 0x00038000u;
        lv.a0_base = 0x00092000u; lv.a0_end = 0x0009C000u;
    } else {
        comp_base = 0x0008F000u; comp_size = 0x00042000u;
        lv.a0_base = 0x000D1000u; lv.a0_end = 0x000D6000u;
        lv.a1_base = 0x000ED000u; lv.a1_end = 0x000F4000u;
    }

    if (lnt_read(&lv, 0u, scratch_4k, 16u) != 0) return 0u;
    if (mc_rd_le32(scratch_4k) != 0x5352434Du ||
        mc_rd_le32(scratch_4k + 4u) != 0x544E4C2Du) {
        return 0u;
    }

    /* Step 1: Index newest valid TAG_BLOB (keys 0..4) and TAG_CONTACTS (tag 2).
     * Distinguish genuine EOF (0xFFFFFFFF / non-MCRR after valid read) from flash I/O
     * read errors (#06): ANY I/O error aborts before touching COMPANION_REGION or MCRS-LNT! */
    if (!mc_storage_load_pair_safe) return 0u;
    u32 blob_at[6]  = {0u, 0u, 0u, 0u, 0u, 0u};
    u32 blob_len[6] = {0u, 0u, 0u, 0u, 0u, 0u};
    u32 contacts_at = 0u, contacts_len = 0u;
    u32 vcap = (lv.a0_end - lv.a0_base) + (lv.a1_end - lv.a1_base);
    u32 at = 16u;
    while (at + 12u <= vcap) {
        u8 hdr[12];
        if (lnt_read(&lv, at, hdr, 12u) != 0) return 0u;
        if (mc_rd_le32(hdr) != 0x5252434Du) break; /* "MCRR" -> clean EOF */
        u8  tag  = hdr[4];
        u8  key  = hdr[5];
        u16 dlen = mc_rd_le16(hdr + 6u);
        u32 want_crc = mc_rd_le32(hdr + 8u);
        u32 rec_sz = ((u32)dlen + 15u) & ~3u;
        if (at + rec_sz > vcap) return 0u;
        u32 got_crc = 0u;
        if (!lnt_crc32_checked(&lv, at + 12u, dlen, scratch_4k, &got_crc)) return 0u;
        if (got_crc == want_crc) {
            if (tag == 1u && key <= 5u && dlen <= 3584u) {
                blob_at[key]  = at + 12u;
                blob_len[key] = dlen;
            } else if (tag == 2u && dlen > 0u) {
                contacts_at  = at + 12u;
                contacts_len = dlen;
            }
        }
        at += rec_sz;
    }

    /* Must have valid CompBlob::Identity (key 0, len 96) before touching COMPANION_REGION */
    if (blob_at[0] == 0u || blob_len[0] != 96u) return 0u;

    /* Step 2: Erase COMPANION_REGION [comp_base .. comp_base + comp_size) */
    for (u32 addr = comp_base; addr < comp_base + comp_size; addr += 4096u) {
        if (fl->erase(fl->ctx, addr, 4096u) != MC_FL_OK) return 0u;
    }

    /* Step 3: Write CompBlob keys 0..4 (Identity, Prefs, Channels, Clock, Bonds) */
    for (u32 key = 0u; key < 5u; key++) {
        if (blob_at[key] == 0u || blob_len[key] == 0u) continue;
        if (lnt_read(&lv, blob_at[key], scratch_4k, blob_len[key]) != 0) return 0u;
        u32 sec_a = comp_base + key * 0x2000u;
        if (mc_storage_save_pair_safe(fl, sec_a, sec_a + 0x1000u, scratch_4k, blob_len[key]) == 0u) {
            return 0u;
        }
    }

    /* Step 4: Write CompBlob::Layout (key=5, +0xA000/+0xB000) = "ring" */
    if (!commit_and_verify_ring_tag(fl, comp_base)) return 0u;

    /* Step 5: Stream-unpack TAG_CONTACTS -> MCLG snapshot at comp_base + 0x14000 */
    if (contacts_at != 0u && comp_size > 0x14000u + 16u) {
        u32 mclg_base = comp_base + 0x14000u;
        u32 max_mclg  = comp_size - 0x14000u - 16u;
        u8 *wbuf = scratch_4k;
        u8 *rbuf = scratch_4k + 256u;

        /* Pass 1: Measure unpacked_len & CRC32 */
        u32 unpacked_len = 0u;
        u32 crc = 0xFFFFFFFFu;
        u32 expect_run = 0u;
        u32 cur_at = contacts_at;
        u32 rem = contacts_len;
        while (rem > 0u) {
            u32 ch = (rem > 256u) ? 256u : rem;
            if (lnt_read(&lv, cur_at, rbuf, ch) != 0) return 0u;
            cur_at += ch;
            rem    -= ch;
            for (u32 i = 0u; i < ch; i++) {
                u8 b = rbuf[i];
                if (expect_run) {
                    expect_run = 0u;
                    for (u32 z = 0u; z < (u32)b; z++) {
                        unpacked_len++;
                        crc = crc32_step(crc, 0u);
                    }
                } else if (b == 0u) {
                    expect_run = 1u;
                } else {
                    unpacked_len++;
                    crc = crc32_step(crc, b);
                }
            }
        }
        u32 unpacked_crc = ~crc;

        if (unpacked_len > max_mclg) return 0u;
        if (unpacked_len > 0u) {
            /* Pass 2: Stream-unpack straight into MCLG body @ mclg_base + 16 */
            u32 dst_addr = mclg_base + 16u;
            u32 wfill = 0u;
            expect_run = 0u;
            cur_at = contacts_at;
            rem = contacts_len;
            while (rem > 0u) {
                u32 ch = (rem > 256u) ? 256u : rem;
                if (lnt_read(&lv, cur_at, rbuf, ch) != 0) return 0u;
                cur_at += ch;
                rem    -= ch;
                for (u32 i = 0u; i < ch; i++) {
                    u8 b = rbuf[i];
                    if (expect_run) {
                        expect_run = 0u;
                        for (u32 z = 0u; z < (u32)b; z++) {
                            wbuf[wfill++] = 0u;
                            if (wfill == 256u) {
                                if (fl->write(fl->ctx, dst_addr, wbuf, 256u) != MC_FL_OK) return 0u;
                                dst_addr += 256u;
                                wfill = 0u;
                            }
                        }
                    } else if (b == 0u) {
                        expect_run = 1u;
                    } else {
                        wbuf[wfill++] = b;
                        if (wfill == 256u) {
                            if (fl->write(fl->ctx, dst_addr, wbuf, 256u) != MC_FL_OK) return 0u;
                            dst_addr += 256u;
                            wfill = 0u;
                        }
                    }
                }
            }
            if (wfill > 0u) {
                u32 a4 = (wfill + 3u) & ~3u;
                for (u32 i = wfill; i < a4; i++) wbuf[i] = 0xFFu;
                if (fl->write(fl->ctx, dst_addr, wbuf, a4) != MC_FL_OK) return 0u;
            }

            /* Commit MCLG header: [seq=1, len, crc] at +4..+15 FIRST, then "MCLG" at +0..+3 LAST */
            u8 mhdr[16];
            mc_wr_le32(mhdr + 0u, 0x474C434Du); /* "MCLG" */
            mc_wr_le32(mhdr + 4u, 1u);
            mc_wr_le32(mhdr + 8u, unpacked_len);
            mc_wr_le32(mhdr + 12u, unpacked_crc);
            if (fl->write(fl->ctx, mclg_base + 4u, mhdr + 4u, 12u) != MC_FL_OK) return 0u;
            if (fl->write(fl->ctx, mclg_base, mhdr, 4u) != MC_FL_OK) return 0u;

            /* Read-back verify written MCLG header + body CRC before retiring MCRS-LNT (#06) */
            u8 vhdr[16];
            if (fl->read(fl->ctx, mclg_base, vhdr, 16u) != MC_FL_OK) return 0u;
            if (mc_rd_le32(vhdr + 0u) != 0x474C434Du || mc_rd_le32(vhdr + 4u) != 1u ||
                mc_rd_le32(vhdr + 8u) != unpacked_len || mc_rd_le32(vhdr + 12u) != unpacked_crc) {
                return 0u;
            }
            u32 vcrc = 0xFFFFFFFFu;
            u32 voff = 0u;
            while (voff < unpacked_len) {
                u32 ch = unpacked_len - voff;
                if (ch > 256u) ch = 256u;
                if (fl->read(fl->ctx, mclg_base + 16u + voff, rbuf, ch) != MC_FL_OK) return 0u;
                for (u32 i = 0u; i < ch; i++) vcrc = crc32_step(vcrc, rbuf[i]);
                voff += ch;
            }
            if (~vcrc != unpacked_crc) return 0u;
        }
    }

    /* Step 5b: Read-back verify all restored CompBlobs and "ring" tag before retiring MCRS-LNT (#06) */
    for (u32 key = 0u; key < 5u; key++) {
        if (blob_at[key] == 0u || blob_len[key] == 0u) continue;
        u32 sec_a = comp_base + key * 0x2000u;
        i32 rn = mc_storage_load_pair_safe(fl, sec_a, sec_a + 0x1000u, scratch_4k, 3584u);
        if (rn != (i32)blob_len[key]) return 0u;
    }
    {
        i32 tn = mc_storage_load_pair_safe(fl, comp_base + 0xA000u, comp_base + 0xB000u, scratch_4k, 32u);
        if (tn != 4 || mc_rd_le32(scratch_4k) != 0x676E6972u) return 0u;
    }

    /* Step 6: Retire MCRS-LNT by zeroing 8-byte header magic without erasing */
    {
        static const u8 zeros8[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
        if (fl->write(fl->ctx, lv.a0_base, zeros8, 8u) != MC_FL_OK) return 0u;
    }
    g_comp_mcrs_lent = 0u;
    g_comp_mcrs_base = comp_base;
    g_comp_mcrs_size = comp_size;
    g_comp_mclg_off  = 0x14000u;
    return 1u;
}

#else /* RV32 / Xtensa (ESP32-C6 / ESP32-S3) */

#ifndef MCFW_COUNTER
#define MCFW_COUNTER 0u
#endif

u32 mc_companion_load_mcrs_flash(NodeState *node, const FlashOps *fl,
                                 u32 comp_base, u32 comp_size, u8 *scratch_4k) {
    g_comp_ota_policy.roots     = g_comp_ota_roots;
    g_comp_ota_policy.root_cnt  = 0u;
    g_comp_ota_policy.owners    = g_comp_ota_owners;
    g_comp_ota_policy.owner_cnt = 0u;
    const McBoardDesc *bd = mc_board_desc();
    g_comp_ota_policy.board_id  = bd ? bd->mcep_board_id : 0u;
    g_comp_ota_policy.role_id   = MCEP_ROLE_COMPANION;
    g_comp_ota_policy._pad      = 0u;
    g_comp_ota_policy.min_build = (u32)(MCFW_COUNTER);

    mc_cli_prefs_ensure_init();
    g_rptr_wifi_en = 1u;
    g_rptr_wifi_ps = 1u;
    g_rptr_wifi_wpa3 = 0u;
    g_rptr_ble_en  = 1u;
#if defined(MCFW_DEFAULT_ROOT_EN) && MCFW_DEFAULT_ROOT_EN
    {
        const u32 def_root[8] = {
            (u32)(MCFW_ROOT_W0), (u32)(MCFW_ROOT_W1), (u32)(MCFW_ROOT_W2), (u32)(MCFW_ROOT_W3),
            (u32)(MCFW_ROOT_W4), (u32)(MCFW_ROOT_W5), (u32)(MCFW_ROOT_W6), (u32)(MCFW_ROOT_W7),
        };
        for (u32 i = 0u; i < 8u; i++) {
            mc_wr_le32(g_comp_ota_roots + i * 4u, def_root[i]);
        }
        g_comp_ota_policy.root_cnt = 1u;
        g_cli_prefs.fw_root_cnt    = 1u;
    }
#endif

    mc_companion_init_channels();
#ifdef MC_ALERT_FEATURE
    mc_alert_store_native(0u);
#endif
    if (!mc_storage_load_pair_safe) return 0u;

    i32 n = mc_storage_load_pair_safe(fl, comp_base, comp_base + 0x1000u, scratch_4k, 128u);
    if (n != 96) return 0u;
    apply_id(node, scratch_4k);

    restore_clock(node, mc_storage_load_clock(fl, comp_base + 0x6000u, scratch_4k));
#ifdef MC_ALERT_FEATURE
    if (alert_slots_ok(fl, comp_base, scratch_4k))
        mc_alert_store_native(1u);
#endif

    n = mc_storage_load_pair_safe(fl, comp_base + 0x2000u, comp_base + 0x3000u, scratch_4k, 3584u);
    if (n > 0) apply_prefs(node, scratch_4k, (u32)n, 0);

    (void)mc_companion_load_channels(fl, comp_base, scratch_4k);

    g_comp_mcrs_base = comp_base;
    g_comp_mcrs_size = comp_size;

    (void)comp_load_layout_contacts(fl, comp_base, comp_size, scratch_4k);
    return 1u;
}

#endif

static void comp_put_udeg(u8 *out, u32 cap, u32 *pos, const char *k, i32 udeg) {
    mc_buf_puts(out, cap, pos, k);
    mc_buf_putc(out, cap, pos, '=');
    u32 mag;
    if (udeg < 0) {
        mc_buf_putc(out, cap, pos, '-');
        mag = (u32)(0u - (u32)udeg);
    } else {
        mag = (u32)udeg;
    }
    u32 rem = 0u;
    u32 deg = mc_udivmod32(mag, 1000000u, &rem);
    mc_buf_put_u32(out, cap, pos, deg);
    mc_buf_putc(out, cap, pos, '.');
    u32 lo = 0u;
    u32 hi = mc_udivmod32(rem, 1000u, &lo);
    mc_buf_put_3dig(out, cap, pos, hi);
    mc_buf_put_3dig(out, cap, pos, lo);
    mc_buf_putc(out, cap, pos, '\n');
}

u32 mc_companion_save_identity(const NodeState *node, const FlashOps *fl, u32 comp_base) {
    if (!node || !fl || !mc_storage_save_pair_safe) return 0u;
    u8 id96[96];
    memcpy(id96,       node->prv_key, 64u);
    memcpy(id96 + 64u, node->pub_key, 32u);
    return mc_storage_save_pair_safe(fl, comp_base, comp_base + 0x1000u, id96, 96u);
}

u32 mc_companion_save_prefs(NodeState *node, const FlashOps *fl, u32 comp_base, u8 *scratch_4k) {
    if (!node || !fl || !scratch_4k || !mc_storage_save_pair_safe) return 0u;
    mc_cli_prefs_ensure_init();
    const CliPrefs *cp = &g_cli_prefs;

    const u32 cap = 3584u;
    u32 pos = 0u;

    if (node->node_name[0]) {
        mc_buf_puts(scratch_4k, cap, &pos, "name=");
        mc_buf_puts(scratch_4k, cap, &pos, (const char *)node->node_name);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }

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

    if ((node->flags & NODE_FLAG_FLOOD_MAX_SET) != 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "flood_max=");
        mc_buf_put_u32(scratch_4k, cap, &pos, node->max_hops);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if ((node->flags & NODE_FLAG_FLOOD_UNSCOPED_SET) != 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "flood_max_unscoped=");
        mc_buf_put_u32(scratch_4k, cap, &pos, node->flood_max_unscoped);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if ((node->flags & NODE_FLAG_FLOOD_ADVERT_SET) != 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "flood_max_advert=");
        mc_buf_put_u32(scratch_4k, cap, &pos, node->flood_max_advert);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    mc_buf_puts(scratch_4k, cap, &pos, "comp_lat_udeg="); mc_buf_put_i32(scratch_4k, cap, &pos, node->lat_udeg); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "comp_lon_udeg="); mc_buf_put_i32(scratch_4k, cap, &pos, node->lon_udeg); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "comp_rx_delay_ms="); mc_buf_put_u32(scratch_4k, cap, &pos, g_comp_rx_delay_ms); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "comp_airtime_milli="); mc_buf_put_u32(scratch_4k, cap, &pos, g_comp_airtime_milli); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "comp_other=");
    mc_buf_put_u32(scratch_4k, cap, &pos, (u32)(g_comp_manual_add & 1u) | ((u32)g_comp_telem_modes << 8u) | ((u32)node->advert_loc_policy << 16u) | ((u32)(g_comp_multi_acks & 1u) << 24u));
    mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "comp_autoadd=");
    mc_buf_put_u32(scratch_4k, cap, &pos, (u32)g_comp_autoadd_cfg | ((u32)g_comp_autoadd_hops << 8u));
    mc_buf_putc(scratch_4k, cap, &pos, '\n');

    mc_buf_puts(scratch_4k, cap, &pos, "bw=");
    mc_cli_put_fixed(scratch_4k, cap, &pos, rp->bw_hz, 1000u, 1u);
    mc_buf_putc(scratch_4k, cap, &pos, '\n');

    mc_buf_puts(scratch_4k, cap, &pos, "sf="); mc_buf_put_u32(scratch_4k, cap, &pos, rp->sf); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "cr="); mc_buf_put_u32(scratch_4k, cap, &pos, rp->cr); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "tx="); mc_buf_put_i32(scratch_4k, cap, &pos, (i32)rp->tx_power); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "rxgain="); mc_buf_put_u32(scratch_4k, cap, &pos, (rp->flags & 1u) ? 1u : 0u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "fem_rxgain="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->fem_rxgain); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "fem_txgain="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->fem_txgain); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "pin="); mc_buf_put_u32(scratch_4k, cap, &pos, g_comp_ble_pin); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    if (g_comp_ble_name[0]) {
        mc_buf_puts(scratch_4k, cap, &pos, "ble_name=");
        mc_buf_puts(scratch_4k, cap, &pos, (const char *)g_comp_ble_name);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    mc_buf_puts(scratch_4k, cap, &pos, "rtpath="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->rtpath); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "flood_guard="); mc_buf_put_u32(scratch_4k, cap, &pos, g_comp_fg_en); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "hash_mode="); mc_buf_put_u32(scratch_4k, cap, &pos, g_comp_hash_mode); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "comp_local_2m="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->comp_local_2m); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "comp_flood_h="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->comp_flood_h); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "int_thresh="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->int_thresh); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "cad="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->cad_enabled); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "rxdelay="); mc_cli_put_fixed(scratch_4k, cap, &pos, cp->rx_delay_x1000, 1000u, 1u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "txdelay="); mc_cli_put_fixed(scratch_4k, cap, &pos, cp->tx_delay_x1000, 1000u, 1u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "direct_txdelay="); mc_cli_put_fixed(scratch_4k, cap, &pos, cp->direct_tx_delay_x1000, 1000u, 1u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "af="); mc_cli_put_fixed(scratch_4k, cap, &pos, cp->af_x1000, 1000u, 1u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "agc_reset_interval="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->agc_reset_s); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "multi_acks="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->multi_acks); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "max_resend="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->max_resend_attempts); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "gps_interval="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->gps_interval_h); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "led="); mc_buf_put_u32(scratch_4k, cap, &pos, (node->flags & NODE_FLAG_LED_OFF) ? 0u : 1u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "ui_show_clock="); mc_buf_put_u32(scratch_4k, cap, &pos, g_comp_ui_show_clock ? 1u : 0u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "screen="); mc_buf_put_u32(scratch_4k, cap, &pos, g_comp_screen_mode); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "screen_timeout="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->screen_timeout_s ? cp->screen_timeout_s : UI_SCREEN_TIMEOUT_DEFAULT_S); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "screen_home="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->screen_home); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    u32 adc = node->adc_mult_x1000;
    mc_buf_puts(scratch_4k, cap, &pos, (adc & MC_ADC_SCALE_LSB) ? "adc_mult_lsb=" : "adc_mult=");
    mc_cli_put_fixed(scratch_4k, cap, &pos, adc & (u32)~MC_ADC_SCALE_LSB, 1000u, 1u);
    mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "batt_cutoff="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->batt_cutoff_mv); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "batt_resume="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->batt_resume_mv); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "batt_sleep="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->batt_sleep_min); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    /* Write both aliases so Rust and previous C versions retain opt-outs. */
    mc_buf_puts(scratch_4k, cap, &pos, "adv_loc="); mc_buf_put_u32(scratch_4k, cap, &pos, node->advert_loc_policy); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "advert_loc_policy="); mc_buf_put_u32(scratch_4k, cap, &pos, node->advert_loc_policy); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    comp_put_udeg(scratch_4k, cap, &pos, "lat", node->lat_udeg);
    comp_put_udeg(scratch_4k, cap, &pos, "lon", node->lon_udeg);
    mc_buf_puts(scratch_4k, cap, &pos, "repeat="); mc_buf_put_u32(scratch_4k, cap, &pos, (node->flags & 1u) ? 1u : 0u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    {
        GpsCliCfg *gps = (GpsCliCfg *)mc_weak_ptr((void *)&g_gps_cli_cfg);
        if (gps) {
            mc_buf_puts(scratch_4k, cap, &pos, "gps_en="); mc_buf_put_u32(scratch_4k, cap, &pos, gps->enabled ? 1u : 0u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
            mc_buf_puts(scratch_4k, cap, &pos, "gps_period="); mc_buf_put_u32(scratch_4k, cap, &pos, gps->period_s); mc_buf_putc(scratch_4k, cap, &pos, '\n');
            if (gps->flags & 0x08u) {
                mc_buf_puts(scratch_4k, cap, &pos, "gps_firstfix="); mc_buf_put_u32(scratch_4k, cap, &pos, gps->firstfix_s); mc_buf_putc(scratch_4k, cap, &pos, '\n');
            }
        } else if (node->gps_period_s != 0u) {
            mc_buf_puts(scratch_4k, cap, &pos, "gps_period="); mc_buf_put_u32(scratch_4k, cap, &pos, node->gps_period_s); mc_buf_putc(scratch_4k, cap, &pos, '\n');
        }
    }
    {
        i32 q = (i32)node->tz_quarter_hrs;
        mc_buf_puts(scratch_4k, cap, &pos, "tz_offset=");
        if (q < 0) { mc_buf_putc(scratch_4k, cap, &pos, '-'); q = -q; }
        mc_buf_put_u32(scratch_4k, cap, &pos, (u32)q >> 2);
        u32 rq = (u32)q & 3u;
        if (rq == 1u)      mc_buf_puts(scratch_4k, cap, &pos, ".25");
        else if (rq == 2u) mc_buf_puts(scratch_4k, cap, &pos, ".5");
        else if (rq == 3u) mc_buf_puts(scratch_4k, cap, &pos, ".75");
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (g_comp_scope_name[0]) {
        mc_buf_puts(scratch_4k, cap, &pos, "defs_nm=");
        mc_buf_puts(scratch_4k, cap, &pos, (const char *)g_comp_scope_name);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
        mc_buf_puts(scratch_4k, cap, &pos, "defs_key=");
        mc_buf_put_hex(scratch_4k, cap, &pos, g_comp_scope_key, 16u);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (g_rptr_wifi_ssid[0]) {
        mc_buf_puts(scratch_4k, cap, &pos, "wifi_ssid=");
        mc_buf_puts(scratch_4k, cap, &pos, (const char *)g_rptr_wifi_ssid);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (g_rptr_wifi_pwd[0]) {
        mc_buf_puts(scratch_4k, cap, &pos, "wifi_pwd=");
        mc_buf_puts(scratch_4k, cap, &pos, (const char *)g_rptr_wifi_pwd);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    mc_buf_puts(scratch_4k, cap, &pos, "wifi_enabled="); mc_buf_put_u32(scratch_4k, cap, &pos, g_rptr_wifi_en); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    if (g_rptr_wifi_wpa3) mc_buf_puts(scratch_4k, cap, &pos, "wifi_wpa3=1\n");
    mc_buf_puts(scratch_4k, cap, &pos, "wifi_ps="); mc_buf_put_u32(scratch_4k, cap, &pos, g_rptr_wifi_ps ? 1u : 0u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "ble_enabled="); mc_buf_put_u32(scratch_4k, cap, &pos, g_rptr_ble_en ? 1u : 0u); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "fw_mode="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->fw_mode); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    mc_buf_puts(scratch_4k, cap, &pos, "fw_channel="); mc_buf_put_u32(scratch_4k, cap, &pos, cp->fw_channel); mc_buf_putc(scratch_4k, cap, &pos, '\n');
    if (cp->fw_server[0]) {
        mc_buf_puts(scratch_4k, cap, &pos, "fw_server=");
        mc_buf_puts(scratch_4k, cap, &pos, cp->fw_server);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (cp->fw_source_len > 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "fw_source=");
        mc_buf_put_hex(scratch_4k, cap, &pos, cp->fw_source, cp->fw_source_len);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (mc_timesync_get_mode) {
        mc_buf_puts(scratch_4k, cap, &pos, "time_sync=");
        mc_buf_put_u32(scratch_4k, cap, &pos, mc_timesync_get_mode());
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (cp->time_key_custom) {
        mc_buf_puts(scratch_4k, cap, &pos, "time_key=");
        mc_buf_put_hex(scratch_4k, cap, &pos, cp->time_key_pub, 32u);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    save_rcli_seen(scratch_4k, cap, &pos);
    if (g_comp_ota_policy.root_cnt > 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "ota_root=");
        for (u32 i = 0u; i < g_comp_ota_policy.root_cnt && i < 4u; i++) {
            if (i > 0u) mc_buf_putc(scratch_4k, cap, &pos, ',');
            mc_buf_put_hex(scratch_4k, cap, &pos, g_comp_ota_roots + i * 32u, 32u);
        }
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    } else if (cp->fw_root_off) {
        mc_buf_puts(scratch_4k, cap, &pos, "ota_root=unpinned\n");
    }
    if (cp->ota_floor != 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "ota_floor=");
        mc_buf_put_u32(scratch_4k, cap, &pos, cp->ota_floor);
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }
    if (g_comp_ota_policy.owner_cnt > 0u) {
        mc_buf_puts(scratch_4k, cap, &pos, "ota_owner=");
        for (u32 i = 0u; i < g_comp_ota_policy.owner_cnt && i < 4u; i++) {
            if (i > 0u) mc_buf_putc(scratch_4k, cap, &pos, ',');
            mc_buf_put_hex(scratch_4k, cap, &pos, g_comp_ota_owners + i * 32u, 32u);
        }
        mc_buf_putc(scratch_4k, cap, &pos, '\n');
    }

    if (mc_mcsp_client_prefs_save_kv) {
        mc_mcsp_client_prefs_save_kv(scratch_4k, cap, &pos);
    }

#ifdef MC_ALERT_FEATURE
    if (mc_alert_store_enabled() && !alert_append(scratch_4k, &pos)) return 0u;
#endif
    u32 ok = mc_storage_save_pair_safe(fl, comp_base + 0x2000u, comp_base + 0x3000u, scratch_4k, pos);
    if (ok && mc_mcsp_client_prefs_committed) mc_mcsp_client_prefs_committed();
#ifdef MC_ALERT_FEATURE
    if (ok && mc_alert_store_enabled()) alert_verify_commit(fl, comp_base, scratch_4k, pos);
#endif
    return ok;
}

u32 mc_companion_load_prefs(NodeState *node, const FlashOps *fl, u32 comp_base, u8 *scratch_4k) {
    if (!node || !fl || !scratch_4k || !mc_storage_load_pair_safe) return 0u;
    i32 n = mc_storage_load_pair_safe(fl, comp_base + 0x2000u, comp_base + 0x3000u, scratch_4k, 3584u);
    if (n <= 0) return 0u;
    apply_prefs(node, scratch_4k, (u32)n, 0);
    return 1u;
}

static void comp_report_flash_fail(void (*log_write)(const u8 *buf, u32 len),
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

u32 mc_companion_flush_prefs(NodeState *node, const FlashOps *fl,
                             u32 comp_base, u8 *scratch_4k,
                             u32 now_ms, McPersistRetry *retry,
                             void (*log_write)(const u8 *buf, u32 len)) {
    if (!node || !fl || !scratch_4k) return 0u;
    if (g_cli_prefs.prefs_dirty == 0u) {
        if (retry) {
            retry->fail_streak   = 0u;
            retry->next_retry_ms = 0u;
        }
        return 0u;
    }
    if (retry && retry->fail_streak != 0u &&
        (i32)(now_ms - retry->next_retry_ms) < 0) {
        return 0u;
    }
    if (mc_companion_save_prefs(node, fl, comp_base, scratch_4k) != 0u) {
        g_cli_prefs.prefs_dirty = 0u;
        if (retry) {
            retry->fail_streak   = 0u;
            retry->next_retry_ms = 0u;
        }
        return 1u;
    }
    void (*err_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_stats_note_err_event);
    if (err_fn) err_fn();
    u32 shift = retry ? (u32)retry->fail_streak : 0u;
    if (shift > 4u) shift = 4u;
    u32 wait_ms = 2000u << shift;
    if (wait_ms > 30000u) wait_ms = 30000u;
    if (retry) {
        if (retry->fail_streak < 255u) retry->fail_streak++;
        retry->next_retry_ms = now_ms + wait_ms;
    }
    comp_report_flash_fail(log_write, "prefs", wait_ms);
    return 2u;
}

typedef struct {
    u32 cnt;
    u8 tail[CONTACT_FLOOR_LEN];
} ContactSnapshot;

static void pack_contacts_stream(void *sctx, u32 offset, u8 *dst, u32 len) {
    const ContactSnapshot *snapshot = sctx;
    u32 cnt = snapshot->cnt;
    u32 rem = len;
    u32 pos = 0u;
    u32 rec_idx = mc_udivmod32(offset, COMP_CONT_DISK_LEN, &pos);
    while (rem > 0u) {
        if (rec_idx >= cnt) {
            *dst++ = pos < CONTACT_FLOOR_LEN ? snapshot->tail[pos] : 0u;
            ++pos;
            rem--;
            continue;
        }
        const u8 *raw = (const u8 *)&g_comp_contacts[rec_idx];
        u32 take = COMP_CONT_DISK_LEN - pos;
        if (take > rem) take = rem;
        for (u32 i = 0u; i < take; i++) {
            u32 ro = pos + i;
            *dst++ = (ro < 67u) ? raw[ro] : raw[ro + 1u];
        }
        rem -= take;
        pos += take;
        if (pos >= COMP_CONT_DISK_LEN) {
            pos = 0u;
            rec_idx++;
        }
    }
}

static u32 contacts_snapshot_hash(u32 cnt) {
    u32 h = 2166136261u;
    for (u32 i = 0u; i < cnt; i++) {
        const u8 *raw = (const u8 *)&g_comp_contacts[i];
        for (u32 ro = 0u; ro < COMP_CONT_DISK_LEN; ro++) {
            u8 b = (ro < 67u) ? raw[ro] : raw[ro + 1u];
            h ^= (u32)b;
            h *= 16777619u;
        }
    }
    return h;
}

static u32 commit_and_verify_ring_tag(const FlashOps *fl, u32 comp_base) {
    static const u8 ring_tag[4] = { 'r', 'i', 'n', 'g' };
    u8 rb[16];
    if (!mc_storage_save_pair_safe || !mc_storage_load_pair_safe) return 0u;
    if (!mc_storage_save_pair_safe(fl, comp_base + 0xA000u, comp_base + 0xB000u, ring_tag, 4u)) {
        return 0u;
    }
    i32 n = mc_storage_load_pair_safe(fl, comp_base + 0xA000u, comp_base + 0xB000u, rb, sizeof(rb));
    return (n == 4 && mc_rd_le32(rb) == 0x676E6972u) ? 1u : 0u;
}

u32 mc_companion_save_contacts(const FlashOps *fl, u32 comp_base, u32 comp_size) {
    if (!fl || comp_base == 0u || comp_size <= 0x14000u || !mc_storage_log_append_stream) return 0u;
    if (g_comp_contacts_load_err != 0u) return 0u;
    u32 cnt = g_comp_contact_cnt;
    if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
    ContactSnapshot snapshot = { .cnt = cnt };
    u32 len = cnt * COMP_CONT_DISK_LEN;
    u32 cur_hash = contacts_snapshot_hash(cnt);
    u32 floor = g_comp_contact_floor;
    for (u32 i = 0u; i < cnt && floor != 0u; ++i) {
        if (g_comp_contacts[i].lastmod >= floor) floor = 0u;
    }
    if (floor) {
        mc_wr_le32(snapshot.tail, CONTACT_FLOOR_TAG);
        mc_wr_le32(snapshot.tail + 4u, floor);
        len += CONTACT_FLOOR_LEN;
        cur_hash ^= floor;
    }
    u32 total = (16u + len + 3u) & ~3u;

    /* Finish a previously interrupted ring-tag commit without appending a duplicate snapshot */
    if (s_ring_tag_pending != 0u &&
        s_ring_tag_base == comp_base && s_ring_tag_size == comp_size &&
        s_ring_tag_cnt == cnt && s_ring_tag_hash == cur_hash) {
        if (!commit_and_verify_ring_tag(fl, comp_base)) {
            return 0u;
        }
        s_ring_tag_pending = 0u;
        g_comp_mclg_off = 0x14000u;
        return 1u;
    }

    u32 log_off = g_comp_mclg_off;
    u32 need_ring_tag = 0u;
    u32 upgrading_legacy = 0u;
    if (log_off == 0u) {
        log_off = 0x14000u;
        need_ring_tag = 1u;
    } else if (log_off == 0x28000u &&
               (comp_size <= 0x28000u || total > ((comp_size - 0x28000u) >> 1)) &&
               total <= ((comp_size - 0x14000u) >> 1)) {
        /* Upgrade legacy 0x28000 layout -> 0x14000 "ring" layout power-fail-safely (#87):
         * keep legacy [0x28000, comp_size) untouched until "ring" tag is written & verified. */
        log_off = 0x14000u;
        need_ring_tag = 1u;
        upgrading_legacy = (comp_size > 0x28000u) ? 1u : 0u;
    }
    if (log_off >= comp_size) return 0u;
    if (need_ring_tag && (!mc_storage_save_pair_safe || !mc_storage_load_pair_safe)) return 0u;

    if (upgrading_legacy) {
        if (!mc_storage_log_migrate_stream) return 0u;
        if (!mc_storage_log_migrate_stream(fl, comp_base + 0x14000u, comp_base + 0x28000u,
                                           comp_base + comp_size, len, pack_contacts_stream, &snapshot)) {
            return 0u;
        }
    } else {
        if (!mc_storage_log_append_stream(fl, comp_base + log_off, comp_base + comp_size,
                                          len, pack_contacts_stream, &snapshot)) {
            return 0u;
        }
    }
    if (need_ring_tag) {
        if (!commit_and_verify_ring_tag(fl, comp_base)) {
            /* Snapshot bytes are already written at 0x14000; retry will commit tag only */
            s_ring_tag_pending = 1u;
            s_ring_tag_base = comp_base;
            s_ring_tag_size = comp_size;
            s_ring_tag_cnt  = cnt;
            s_ring_tag_hash = cur_hash;
            return 0u;
        }
    }
    s_ring_tag_pending = 0u;
    g_comp_mclg_off = log_off;
    return 1u;
}

u32 mc_companion_load_contacts(const FlashOps *fl, u32 comp_base, u32 comp_size, u8 *scratch_4k) {
    if (!fl || comp_base == 0u || comp_size <= 0x14000u || !scratch_4k) return 0u;
    return comp_load_layout_contacts(fl, comp_base, comp_size, scratch_4k);
}

u32 mc_companion_find_pub_by_prefix6(const u8 *prefix6, u8 *out_pub32) {
    u32 cnt = g_comp_contact_cnt;
    if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_comp_contacts[i].pub_key, prefix6, 6u) == 0) {
            memcpy(out_pub32, g_comp_contacts[i].pub_key, 32u);
            return 1u;
        }
    }
    return 0u;
}

/* Weak fallbacks when mcrs_ext / timesync are not linked (e.g. minimal QEMU suites) */
__attribute__((weak)) u32  mc_mcep_handle_cmd(NodeState *n, const u8 *i, u32 il, u8 *o, u32 oc) { (void)n; (void)i; (void)il; (void)o; (void)oc; return 0u; }
__attribute__((weak)) u32  mc_timesync_rx_packet(NodeState *n, const Packet *p) { (void)n; (void)p; return 0u; }
__attribute__((weak)) u32  mc_timesync_build_req(NodeState *n, Packet *p) { (void)n; (void)p; return 0u; }
__attribute__((weak)) void mc_timesync_note_set(NodeState *n, u32 s) { (void)n; (void)s; }
__attribute__((weak)) u32  mc_timesync_get_mode(void) { return TIME_MODE_LISTEN; }
__attribute__((weak)) void mc_timesync_set_mode(u32 m) { (void)m; }
__attribute__((weak)) u32  mc_timesync_get_clock_state(void) { return TIME_CLOCK_UNKNOWN; }
__attribute__((weak)) void mc_timesync_set_key(const u8 *k) { (void)k; }
__attribute__((weak)) void mc_timesync_learn_pub(const u8 *p) { (void)p; }
__attribute__((weak)) u32  mc_mcep_push_peer_data(const u8 *f, u32 l) { (void)f; (void)l; return 0u; }
__attribute__((weak)) u32  mc_flood_guard_peer_data(void *fg, const u8 *p, u32 ts, u32 a, const u8 *d, u32 l) { (void)fg; (void)p; (void)ts; (void)a; (void)d; (void)l; return 0u; }
__attribute__((weak)) u32  mc_flood_guard_peer_is_seen(void *fg, const u8 *p, u32 ts, u32 a, const u8 *d, u32 l) { (void)fg; (void)p; (void)ts; (void)a; (void)d; (void)l; return 0u; }
__attribute__((weak)) void mc_flood_guard_peer_mark_seen(void *fg, const u8 *p, u32 ts, u32 a, const u8 *d, u32 l) { (void)fg; (void)p; (void)ts; (void)a; (void)d; (void)l; }
