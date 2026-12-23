/* ============================================================================
 * MeshCore Core — Repeater Telemetry Push Engine (v1.19 #3892, #3936, #4014)
 * ============================================================================ */
#include "mc_core.h"

TelemSub g_telem_subs[TELEM_SUB_MAX];

static u32 lpp_size(u8 type) {
    switch (type) {
        case 0x00u: /* DIGITAL_IN */
        case 0x01u: /* DIGITAL_OUT */
        case 0x66u: /* PRESENCE */
        case 0x68u: /* HUMIDITY */
            return 1u;
        case 0x82u: /* LPP_DISTANCE */
            return 4u;
        case 0x88u: /* LPP_GPS */
            return 9u;
        default:
            return 2u;
    }
}

static const u8 *find_lpp(const u8 *buf, u32 len, u8 ch, u8 type) {
    u32 i = 0u;
    while (i + 2u < len) {
        u8 cur_ch   = buf[i];
        u8 cur_type = buf[i + 1u];
        u32 sz = lpp_size(cur_type);
        if (i + 2u + sz > len) {
            break;
        }
        if (cur_ch == ch && cur_type == type) {
            return &buf[i + 2u];
        }
        i += 2u + sz;
    }
    return NULL;
}

static i32 read_lpp_val(const u8 *p, u8 type, u32 sz) {
    if (!p) {
        return 0;
    }
    if (sz == 1u) {
        return (i32)p[0];
    }
    if (sz == 4u) {
        return (i32)(((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8) | (u32)p[3]);
    }
    u16 raw = (u16)(((u16)p[0] << 8) | (u16)p[1]);
    if (type == LPP_ANALOG_IN || type == LPP_TEMPERATURE) {
        return (i32)(i16)raw;
    }
    return (i32)raw;
}

static i32 read_s24_be(const u8 *p) {
    u32 v = ((u32)p[0] << 24) | ((u32)p[1] << 16) | ((u32)p[2] << 8);
    return (i32)v >> 8;
}

static bool has_gps_delta(const u8 *deltas, u32 len) {
    u32 i = 0u;
    while (i + 2u < len) {
        u8 t = deltas[i + 1u];
        if (t == LPP_GPS) {
            return true;
        }
        i += 2u + lpp_size(t);
    }
    return false;
}

void mc_telem_sub_reset(void) {
    memset(g_telem_subs, 0, sizeof(g_telem_subs));
}

/* An end further away than any subscription lasts was set before the clock was turned back. */
static bool telem_sub_live(const TelemSub *s, u32 now_sec) {
    return s->expiry_sec != 0u && now_sec <= s->expiry_sec &&
           s->expiry_sec - now_sec <= TELEM_SUBSCRIBE_MAX_SECS;
}

u32 mc_telem_handle_sub(NodeState *node, const u8 *acl_slot,
                        const u8 *payload, u32 pay_len, u8 *reply_after_ts) {
    if (!acl_slot || (acl_slot[32] & PERM_ACL_ROLE_MASK) < PERM_ACL_RO || pay_len < 8u) {
        return 0u;
    }

    u8 min_deltas_len = payload[7];
    u8 shared_login   = acl_slot[33];
    if (min_deltas_len < 3u || min_deltas_len > 24u || pay_len < 8u + (u32)min_deltas_len ||
        (shared_login != 0u && has_gps_delta(&payload[8], min_deltas_len))) {
        memset(reply_after_ts, 0, 4u);
        return 4u;
    }

    u32 now_sec = node->rtc_sec;
    TelemSub *slot = NULL;
    for (u32 i = 0u; i < TELEM_SUB_MAX; i++) {
        if (memcmp(g_telem_subs[i].pub32, acl_slot, MC_PUB_KEY_SIZE) == 0) {
            slot = &g_telem_subs[i];
            break;
        }
        if (!slot && !telem_sub_live(&g_telem_subs[i], now_sec)) {
            slot = &g_telem_subs[i];
        }
    }
    if (!slot) {
        /* All slots are in use: refuse, do not push out somebody's live subscription */
        memset(reply_after_ts, 0, 4u);
        return 4u;
    }

    memset(slot, 0, sizeof(*slot));
    memcpy(slot->pub32, acl_slot, MC_PUB_KEY_SIZE);
    slot->push_tag = mc_rd_le32(&payload[0]);

    u32 timeout_s = mc_rd_le16(&payload[4]);
    if (timeout_s > TELEM_SUBSCRIBE_MAX_SECS) {
        timeout_s = TELEM_SUBSCRIBE_MAX_SECS;
    }
    slot->expiry_sec     = now_sec + timeout_s;
    slot->min_deltas_len = min_deltas_len;
    slot->shared_login   = shared_login;
    memcpy(slot->min_deltas, &payload[8], min_deltas_len);

    mc_wr_le16(&reply_after_ts[0], (u16)timeout_s);
    reply_after_ts[2] = 0u;
    reply_after_ts[3] = 0u;
    return 4u;
}

u32 mc_telem_handle_unsub(NodeState *node, const u8 *acl_slot, u8 *reply_after_ts) {
    if (!acl_slot || (acl_slot[32] & PERM_ACL_ROLE_MASK) < PERM_ACL_RO) {
        return 0u;
    }

    for (u32 i = 0u; i < TELEM_SUB_MAX; i++) {
        if (memcmp(g_telem_subs[i].pub32, acl_slot, MC_PUB_KEY_SIZE) == 0) {
            g_telem_subs[i].push_tag       = 0u;
            g_telem_subs[i].expiry_sec     = 0u;
            g_telem_subs[i].min_deltas_len = 0u;
            break;
        }
    }

    memset(reply_after_ts, 0, 8u);
    mc_wr_le16(&reply_after_ts[8], (u16)node->uptime_ms);
    return 10u;
}

static bool gps_moved_beyond(const u8 *curr_ptr, const u8 *prev_ptr, u32 min_dist_mm) {
    i32 curr_lat = curr_ptr ? read_s24_be(curr_ptr)      : 0;
    i32 curr_lon = curr_ptr ? read_s24_be(curr_ptr + 3u) : 0;
    i32 prev_lat = read_s24_be(prev_ptr);
    i32 prev_lon = read_s24_be(prev_ptr + 3u);

    i32 dlat_i = curr_lat - prev_lat;
    i32 dlon_i = curr_lon - prev_lon;
    u32 dlat = (dlat_i < 0) ? (u32)(-dlat_i) : (u32)dlat_i;
    u32 dlon = (dlon_i < 0) ? (u32)(-dlon_i) : (u32)dlon_i;

    if (dlat > 300000u || dlon > 300000u) {
        return true;
    }

    u32 dy_mm = dlat * 11132u;
    u32 abs_lat = (curr_lat < 0) ? (u32)(-curr_lat) : (u32)curr_lat;
    u32 lat_deg = mc_udiv32(abs_lat, 10000u);
    u32 cos_drop = mc_udiv32(lat_deg * lat_deg * 155u, 1000u);
    i32 cos_1024 = 1024 - (i32)cos_drop;
    if (cos_1024 < 64) {
        cos_1024 = 64;
    }

    u32 dx_mm = ((dlon * 11132u) >> 10) * (u32)cos_1024;
    u32 mx = (dy_mm >= dx_mm) ? dy_mm : dx_mm;
    u32 mn = (dy_mm >= dx_mm) ? dx_mm : dy_mm;
    u32 dist_mm = mx + ((mn * 3u) >> 3);
    return dist_mm > min_dist_mm;
}

/* A sizing pass and the actual copy must filter exactly the same records. */
static u32 filtered_lpp(const u8 *buf, u32 len, u8 shared, u8 *dst) {
    u32 pos = 0u;
    for (u32 i = 0u; len - i >= 2u; ) {
        u8 type = buf[i + 1u];
        u32 size = 2u + lpp_size(type);
        if (size > len - i) break;
        if (!shared || type != LPP_GPS) {
            if (dst) memcpy(dst + pos, buf + i, size);
            pos += size;
        }
        i += size;
    }
    return pos;
}

u32 mc_telem_push_check(NodeState *node, const u8 *lpp_buf, u32 lpp_len,
                        u8 *out_pub32, u8 *out_resp, u32 out_cap) {
    u32 now_sec = node->rtc_sec;

    for (u32 s = 0u; s < TELEM_SUB_MAX; s++) {
        TelemSub *sub = &g_telem_subs[s];
        if (!telem_sub_live(sub, now_sec) || sub->min_deltas_len < 3u) {
            continue;
        }

        u32 md_len = sub->min_deltas_len;
        bool changed = false;

        for (u32 i = 0u; i + 2u < md_len; ) {
            u8 ch   = sub->min_deltas[i];
            u8 type = sub->min_deltas[i + 1u];
            u32 sz  = lpp_size(type);
            if (i + 2u + sz > md_len) {
                break;
            }
            const u8 *curr_ptr = find_lpp(lpp_buf, lpp_len, ch, type);
            if (type == LPP_GPS) {
                u32 min_dist_mm = (u32)read_lpp_val(&sub->min_deltas[i + 2u], LPP_DISTANCE, 4u);
                if (gps_moved_beyond(curr_ptr, &sub->prev_telem[i + 2u], min_dist_mm)) {
                    changed = true;
                    break;
                }
            } else {
                i32 curr_val  = read_lpp_val(curr_ptr, type, sz);
                i32 prev_val  = read_lpp_val(&sub->prev_telem[i + 2u], type, sz);
                i32 diff      = curr_val - prev_val;
                if (diff < 0) diff = -diff;
                i32 min_delta = read_lpp_val(&sub->min_deltas[i + 2u], type, sz);
                if (diff > min_delta) {
                    changed = true;
                    break;
                }
            }
            i += 2u + sz;
        }

        if (!changed) {
            continue;
        }

        /* Keep the threshold event pending until the full report fits. */
        if (!out_resp || out_cap < 8u ||
            filtered_lpp(lpp_buf, lpp_len, sub->shared_login, NULL) > out_cap - 8u) {
            return 0u;
        }

        /* Snapshot monitored LPP entries into prev_telem */
        for (u32 i = 0u; i + 2u < md_len; ) {
            u8 ch   = sub->min_deltas[i];
            u8 type = sub->min_deltas[i + 1u];
            u32 sz  = lpp_size(type);
            if (i + 2u + sz > md_len) {
                break;
            }
            sub->prev_telem[i]      = ch;
            sub->prev_telem[i + 1u] = type;
            const u8 *curr_ptr = find_lpp(lpp_buf, lpp_len, ch, type);
            if (curr_ptr) {
                memcpy(&sub->prev_telem[i + 2u], curr_ptr, sz);
            } else {
                memset(&sub->prev_telem[i + 2u], 0, sz);
            }
            i += 2u + sz;
        }

        sub->push_count++;
        if (out_pub32) {
            memcpy(out_pub32, sub->pub32, MC_PUB_KEY_SIZE);
        }
        mc_wr_le32(&out_resp[0], sub->push_tag);
        mc_wr_le32(&out_resp[4], now_sec);

        return 8u + filtered_lpp(lpp_buf, lpp_len, sub->shared_login, out_resp + 8u);
    }

    return 0u;
}

/* Repeater loop telemetry push poll (E1):
 * Checks TX availability BEFORE calling mc_telem_push_check so prev_telem and
 * push_count are NEVER mutated while the TX queue is full/busy. Builds an
 * encrypted MC_PT_RESPONSE packet ready for mc_txq_enqueue(). */
u32 mc_telem_push_poll(NodeState *node, const u8 *lpp_buf, u32 lpp_len,
                       u32 can_send, Packet *out_pkt) {
    if (!node || !lpp_buf || lpp_len == 0u || !can_send || !out_pkt) return 0u;

    u8 peer_pub[MC_PUB_KEY_SIZE];
    u8 resp[144];
    u32 rlen = mc_telem_push_check(node, lpp_buf, lpp_len, peer_pub, resp, sizeof(resp));
    if (rlen == 0u) return 0u;

    u8 secret[32];
    if (!mc_ed25519_key_exchange(node->prv_key, peer_pub, secret)) return 0u;

    memset(out_pkt, 0, PKT_OFF_PATH);
    u32 hm = ((u32)node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u;
    if (hm > 2u) hm = 0u;
    out_pkt->header     = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD);
    out_pkt->path_len   = (u8)(hm << 6);
    out_pkt->payload[0] = peer_pub[0];
    out_pkt->payload[1] = node->pub_key[0];
    u32 elen = mc_encrypt_then_mac(secret, &out_pkt->payload[2], resp, rlen);
    if (elen == 0u || elen + 2u > MC_MAX_PACKET_PAYLOAD) return 0u;
    out_pkt->payload_len = (u16)(elen + 2u);
    return 1u;
}
