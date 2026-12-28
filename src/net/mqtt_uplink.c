/* ============================================================================
 * MeshCore Freestanding C — MQTT Observer Uplink Formatters (nw.ommesh.ru)
 * Replaces arch/{arm,rv32,xtensa}/net/mqtt_uplink.S.
 * ============================================================================ */
#include "mc_core.h"
#include "mc_net.h"
#include "mc_ui.h"

#ifndef OMMESH_BUILD_COMMIT
#define OMMESH_BUILD_COMMIT "dev"
#endif

static const char k_mqu_hex[]   = "0123456789ABCDEF";
static const char k_mqu_snr_q[] = "0358";

static u32 mqu_putc(u8 *out, u32 cap, u32 pos, u8 c) {
    if (pos < cap) out[pos++] = c;
    return pos;
}

static u32 mqu_puts(u8 *out, u32 cap, u32 pos, const char *s) {
    while (*s && pos < cap) out[pos++] = (u8)*s++;
    return pos;
}

static u32 mqu_put_hex(u8 *out, u32 cap, u32 pos, const u8 *src, u32 len) {
    for (u32 i = 0; i < len; i++) {
        u8 b = src[i];
        if (pos >= cap) break;
        out[pos++] = (u8)k_mqu_hex[b >> 4];
        if (pos >= cap) break;
        out[pos++] = (u8)k_mqu_hex[b & 0x0Fu];
    }
    return pos;
}

static u32 mqu_put_u32(u8 *out, u32 cap, u32 pos, u32 val) {
    u8 buf[12];
    u32 n = 0;
    if (val == 0u) {
        buf[n++] = (u8)'0';
    } else {
        while (val != 0u) {
            u32 rem = 0;
            val = mc_udivmod32(val, 10u, &rem);
            buf[n++] = (u8)('0' + rem);
        }
    }
    while (n > 0u && pos < cap) out[pos++] = buf[--n];
    return pos;
}

static u32 mqu_put_i32(u8 *out, u32 cap, u32 pos, i32 val) {
    if (val < 0) {
        if (pos >= cap) return pos;
        out[pos++] = (u8)'-';
        return mqu_put_u32(out, cap, pos, (u32)(-(val + 1)) + 1u);
    }
    return mqu_put_u32(out, cap, pos, (u32)val);
}

static u32 mqu_put_u_pad(u8 *out, u32 cap, u32 pos, u32 val, u32 width) {
    u8 buf[12];
    u32 n = 0;
    while (n < width) {
        u32 rem = 0;
        val = mc_udivmod32(val, 10u, &rem);
        buf[n++] = (u8)('0' + rem);
    }
    while (n > 0u && pos < cap) out[pos++] = buf[--n];
    return pos;
}

static u32 mqu_put_origin(u8 *out, u32 cap, u32 pos, const NodeState *node) {
    if (node->node_name[0] == 0u) {
        return mqu_put_hex(out, cap, pos, node->pub_key, MC_PUB_KEY_SIZE);
    }
    for (u32 i = 0; i < 32u && node->node_name[i] != 0u; i++) {
        u8 c = node->node_name[i];
        u8 esc = 0u;
        if (c == (u8)'"' || c == (u8)'\\') esc = c;
        else if (c == (u8)'\n') esc = (u8)'n';
        else if (c == (u8)'\r') esc = (u8)'r';
        else if (c == (u8)'\t') esc = (u8)'t';
        if (esc != 0u) {
            if (pos >= cap || cap - pos < 2u) break;
            out[pos++] = (u8)'\\';
            out[pos++] = esc;
        } else {
            if (c < 0x20u) c = (u8)'_';
            if (pos >= cap) break;
            out[pos++] = c;
        }
    }
    return pos;
}

/* Howard Hinnant Unix epoch -> UTC (year, month, day, hour, min, sec) */
static void mqu_epoch_to_ymdhms(u32 epoch, u32 out[6]) {
    u32 rem = 0;
    u32 days = mc_udivmod32(epoch, 86400u, &rem);
    u32 hour = mc_udivmod32(rem, 3600u, &rem);
    u32 min  = mc_udivmod32(rem, 60u, &rem);
    out[3] = hour;
    out[4] = min;
    out[5] = rem;

    u32 z   = days + 719468u;
    u32 doe = 0;
    u32 era = mc_udivmod32(z, 146097u, &doe);
    u32 yoe = mc_udiv32(doe - mc_udiv32(doe, 1460u) + mc_udiv32(doe, 36524u) - mc_udiv32(doe, 146096u), 365u);
    u32 y   = era * 400u + yoe;
    u32 doy = doe - (365u * yoe + (yoe >> 2) - mc_udiv32(yoe, 100u));
    u32 mp  = mc_udiv32(5u * doy + 2u, 153u);
    u32 d   = doy - mc_udiv32(153u * mp + 2u, 5u) + 1u;
    u32 m;
    if (mp >= 10u) { m = mp - 9u; y += 1u; }
    else           { m = mp + 3u; }
    out[0] = y;
    out[1] = m;
    out[2] = d;
}

static u32 mqu_put_iso(u8 *out, u32 cap, u32 pos, const u32 dt[6]) {
    pos = mqu_put_u_pad(out, cap, pos, dt[0], 4u);
    pos = mqu_putc(out, cap, pos, (u8)'-');
    pos = mqu_put_u_pad(out, cap, pos, dt[1], 2u);
    pos = mqu_putc(out, cap, pos, (u8)'-');
    pos = mqu_put_u_pad(out, cap, pos, dt[2], 2u);
    pos = mqu_putc(out, cap, pos, (u8)'T');
    pos = mqu_put_u_pad(out, cap, pos, dt[3], 2u);
    pos = mqu_putc(out, cap, pos, (u8)':');
    pos = mqu_put_u_pad(out, cap, pos, dt[4], 2u);
    pos = mqu_putc(out, cap, pos, (u8)':');
    pos = mqu_put_u_pad(out, cap, pos, dt[5], 2u);
    pos = mqu_puts(out, cap, pos, ".000000");
    return pos;
}

u32 mc_mqtt_format_topic(const u8 *iata, const u8 *pub32, const u8 *leaf, u8 *out, u32 cap) {
    u32 pos = mqu_puts(out, cap, 0u, "meshcore/");
    if (!iata || iata[0] == 0u) {
        pos = mqu_puts(out, cap, pos, "OMS");
    } else {
        for (u32 i = 0; i < 7u && iata[i] != 0u; i++) {
            u8 c = iata[i];
            if (c >= (u8)'a' && c <= (u8)'z') c = (u8)(c - 32u);
            if (!((c >= (u8)'A' && c <= (u8)'Z') ||
                  (c >= (u8)'0' && c <= (u8)'9') ||
                  c == (u8)'_' || c == (u8)'-')) {
                c = (u8)'_';
            }
            if (pos >= cap) break;
            out[pos++] = c;
        }
    }
    pos = mqu_putc(out, cap, pos, (u8)'/');
    pos = mqu_put_hex(out, cap, pos, pub32, MC_PUB_KEY_SIZE);
    pos = mqu_putc(out, cap, pos, (u8)'/');
    pos = mqu_puts(out, cap, pos, (const char *)leaf);
    if (pos < cap) out[pos] = 0u;
    return pos;
}

u32 mc_mqtt_format_packet_json(const void *node_ptr, const u8 *raw,
                               u32 raw_len, u32 rx_meta, u8 *out, u32 cap) {
    if (!node_ptr || !raw || !out || cap == 0u || raw_len == 0u || raw_len > MC_MAX_TRANS_UNIT) return 0u;
    const NodeState *node = (const NodeState *)node_ptr;
    Packet pkt;
    const bool parsed = mc_packet_parse(raw, raw_len, &pkt) != 0u;
    u32 dt[6];
    mqu_epoch_to_ymdhms(node->rtc_sec, dt);

    u32 pos = 0;
    pos = mqu_puts(out, cap, pos, "{\"origin\":\"");
    pos = mqu_put_origin(out, cap, pos, node);
    pos = mqu_puts(out, cap, pos, "\",\"origin_id\":\"");
    pos = mqu_put_hex(out, cap, pos, node->pub_key, MC_PUB_KEY_SIZE);
    pos = mqu_puts(out, cap, pos, "\",\"timestamp\":\"");
    pos = mqu_put_iso(out, cap, pos, dt);
    pos = mqu_puts(out, cap, pos, "\",\"type\":\"PACKET\",\"direction\":\"");
    pos = mqu_puts(out, cap, pos, (rx_meta & (1u << 16)) ? "tx" : "rx");
    pos = mqu_puts(out, cap, pos, "\",\"time\":\"");
    pos = mqu_put_u_pad(out, cap, pos, dt[3], 2u);
    pos = mqu_putc(out, cap, pos, (u8)':');
    pos = mqu_put_u_pad(out, cap, pos, dt[4], 2u);
    pos = mqu_putc(out, cap, pos, (u8)':');
    pos = mqu_put_u_pad(out, cap, pos, dt[5], 2u);
    pos = mqu_puts(out, cap, pos, "\",\"date\":\"");
    pos = mqu_put_u_pad(out, cap, pos, dt[2], 2u);
    pos = mqu_putc(out, cap, pos, (u8)'/');
    pos = mqu_put_u_pad(out, cap, pos, dt[1], 2u);
    pos = mqu_putc(out, cap, pos, (u8)'/');
    pos = mqu_put_u_pad(out, cap, pos, dt[0], 4u);
    pos = mqu_puts(out, cap, pos, "\",\"len\":\"");
    pos = mqu_put_u32(out, cap, pos, raw_len);
    pos = mqu_puts(out, cap, pos, "\",\"packet_type\":\"");
    u32 ptype = (raw_len > 0u) ? (((u32)raw[0] >> MC_PH_TYPE_SHIFT) & 0x0Fu) : 0u;
    pos = mqu_put_u32(out, cap, pos, ptype);
    pos = mqu_puts(out, cap, pos, "\",\"route\":\"");
    u8 rch = (raw_len > 0u && (raw[0] & 3u) >= 2u) ? (u8)'D' : (u8)'F';
    pos = mqu_putc(out, cap, pos, rch);
    if (parsed) {
        pos = mqu_puts(out, cap, pos, "\",\"payload_len\":\"");
        pos = mqu_put_u32(out, cap, pos, pkt.payload_len);
    }
    pos = mqu_puts(out, cap, pos, "\",\"raw\":\"");
    pos = mqu_put_hex(out, cap, pos, raw, raw_len);
    pos = mqu_puts(out, cap, pos, "\",\"SNR\":\"");
    i32 snr_x4 = (i32)(i8)(rx_meta & 0xFFu);
    if (snr_x4 < 0) {
        pos = mqu_putc(out, cap, pos, (u8)'-');
        snr_x4 = -snr_x4;
    }
    pos = mqu_put_u32(out, cap, pos, (u32)snr_x4 >> 2);
    pos = mqu_putc(out, cap, pos, (u8)'.');
    pos = mqu_putc(out, cap, pos, (u8)k_mqu_snr_q[(u32)snr_x4 & 3u]);
    pos = mqu_puts(out, cap, pos, "\",\"RSSI\":\"");
    i32 rssi = -(i32)((rx_meta >> 8) & 0xFFu);
    pos = mqu_put_i32(out, cap, pos, rssi);
    if (parsed) {
        u8 hash[MC_MAX_HASH_SIZE];
        mc_packet_hash(&pkt, hash);
        pos = mqu_puts(out, cap, pos, "\",\"hash\":\"");
        pos = mqu_put_hex(out, cap, pos, hash, sizeof(hash));
        const u32 count = pkt.path_len & MC_PATH_HASH_COUNT_MASK;
        if (rch == (u8)'D' && count != 0u) {
            const u32 size = (pkt.path_len >> 6) + 1u;
            pos = mqu_puts(out, cap, pos, "\",\"path\":\"path_");
            pos = mqu_put_u32(out, cap, pos, count);
            pos = mqu_putc(out, cap, pos, (u8)'x');
            pos = mqu_put_u32(out, cap, pos, size);
            pos = mqu_putc(out, cap, pos, (u8)'_');
            pos = mqu_put_u32(out, cap, pos, count * size);
            pos = mqu_putc(out, cap, pos, (u8)'b');
        }
    }
    pos = mqu_puts(out, cap, pos, "\"}");
    if (pos >= cap) return 0u;
    out[pos] = 0u;
    return pos;
}

u32 mc_mqtt_format_status_json(const void *node_ptr, const u8 *model_cstr,
                               i32 noise_floor, u32 online, u8 *out, u32 cap) {
    const NodeState *node = (const NodeState *)node_ptr;
    u32 dt[6];
    mqu_epoch_to_ymdhms(node->rtc_sec, dt);

    u32 pos = 0;
    pos = mqu_puts(out, cap, pos, online
                   ? "{\"status\":\"online\",\"timestamp\":\""
                   : "{\"status\":\"offline\",\"timestamp\":\"");
    pos = mqu_put_iso(out, cap, pos, dt);
    pos = mqu_puts(out, cap, pos, "\",\"origin\":\"");
    pos = mqu_put_origin(out, cap, pos, node);
    pos = mqu_puts(out, cap, pos, "\",\"origin_id\":\"");
    pos = mqu_put_hex(out, cap, pos, node->pub_key, MC_PUB_KEY_SIZE);
    pos = mqu_puts(out, cap, pos, "\",\"model\":\"");
    const char *mod = (model_cstr && model_cstr[0]) ? (const char *)model_cstr : "ommesh-fw";
    pos = mqu_puts(out, cap, pos, mod);
    pos = mqu_puts(out, cap, pos, "\",\"firmware_version\":\"" OMMESH_FW_VER_MQ "\",\"radio\":\"");

    u32 f_rem = 0;
    u32 f_mhz = mc_udivmod32(node->radio.freq_hz, 1000000u, &f_rem);
    pos = mqu_put_u32(out, cap, pos, f_mhz);
    pos = mqu_putc(out, cap, pos, (u8)'.');
    pos = mqu_put_u_pad(out, cap, pos, f_rem, 6u);
    pos = mqu_putc(out, cap, pos, (u8)',');

    u32 bw_rem = 0;
    u32 bw_khz = mc_udivmod32(node->radio.bw_hz, 1000u, &bw_rem);
    pos = mqu_put_u32(out, cap, pos, bw_khz);
    pos = mqu_putc(out, cap, pos, (u8)'.');
    pos = mqu_put_u32(out, cap, pos, mc_udiv32(bw_rem, 100u));
    pos = mqu_putc(out, cap, pos, (u8)',');
    pos = mqu_put_u32(out, cap, pos, node->radio.sf);
    pos = mqu_putc(out, cap, pos, (u8)',');
    pos = mqu_put_u32(out, cap, pos, node->radio.cr);
    pos = mqu_puts(out, cap, pos, "\",\"client_version\":\"" OMMESH_BUILD_COMMIT "\"");

    if (online) {
        pos = mqu_puts(out, cap, pos, ",\"stats\":{\"battery_mv\":");
        pos = mqu_put_u32(out, cap, pos, node->batt_mv);
        pos = mqu_puts(out, cap, pos, ",\"uptime_secs\":");
        pos = mqu_put_u32(out, cap, pos, mc_udiv32(node->uptime_ms, 1000u));
        pos = mqu_puts(out, cap, pos, ",\"errors\":");
        pos = mqu_put_u32(out, cap, pos, node->err_count);
        pos = mqu_puts(out, cap, pos, ",\"queue_len\":0,\"noise_floor\":");
        pos = mqu_put_i32(out, cap, pos, noise_floor);
        pos = mqu_puts(out, cap, pos, ",\"tx_air_secs\":");
        pos = mqu_put_u32(out, cap, pos, g_node_stats.tx_air_secs);
        pos = mqu_puts(out, cap, pos, ",\"rx_air_secs\":");
        pos = mqu_put_u32(out, cap, pos, g_node_stats.rx_air_secs);
        pos = mqu_puts(out, cap, pos, ",\"recv_errors\":");
        pos = mqu_put_u32(out, cap, pos, node->err_count);
        pos = mqu_putc(out, cap, pos, (u8)'}');
        {
            u32 (*sp_fn)(const NodeState *, UiSpoolInfo *) =
                (u32 (*)(const NodeState *, UiSpoolInfo *))mc_weak_ptr((void *)mc_spool_ui_get_server_info);
            UiSpoolInfo si;
            if (sp_fn && sp_fn(node, &si) != 0u) {
                pos = mqu_puts(out, cap, pos, ",\"spooler\":{\"enabled\":");
                pos = mqu_puts(out, cap, pos, si.enabled ? "true" : "false");
                pos = mqu_puts(out, cap, pos, ",\"mode\":\"");
                pos = mqu_puts(out, cap, pos, si.public_mode ? "public" : "acl");
                pos = mqu_puts(out, cap, pos, "\",\"dm\":");
                pos = mqu_put_u32(out, cap, pos, si.dm_cnt);
                pos = mqu_puts(out, cap, pos, ",\"grp\":");
                pos = mqu_put_u32(out, cap, pos, si.grp_cnt);
                pos = mqu_puts(out, cap, pos, ",\"fill_pct\":");
                pos = mqu_put_u32(out, cap, pos, si.fill_pct);
                pos = mqu_puts(out, cap, pos, ",\"ttl_h\":");
                pos = mqu_put_u32(out, cap, pos, si.ttl_hours);
                pos = mqu_puts(out, cap, pos, ",\"epoch\":");
                pos = mqu_put_u32(out, cap, pos, si.epoch_id);
                pos = mqu_puts(out, cap, pos, ",\"served\":");
                pos = mqu_put_u32(out, cap, pos, si.served_cnt);
                pos = mqu_puts(out, cap, pos, ",\"timesync\":");
                pos = mqu_puts(out, cap, pos, si.timesync_ok ? "true" : "false");
                pos = mqu_puts(out, cap, pos, ",\"needs_format\":");
                pos = mqu_puts(out, cap, pos, si.needs_format ? "true" : "false");
                pos = mqu_putc(out, cap, pos, (u8)'}');
            }
        }
        pos = mqu_putc(out, cap, pos, (u8)'}');
    } else {
        pos = mqu_putc(out, cap, pos, (u8)'}');
    }
    if (pos < cap) out[pos] = 0u;
    return pos;
}
