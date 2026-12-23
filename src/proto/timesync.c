/* ============================================================================
 * MeshCore Shared Freestanding C — Signed Network Time Sync (timesync.rs)
 * Replaces arch/{arm,rv32,xtensa}/proto/timesync.S
 * ============================================================================ */

#include "mc_types.h"
#include "mc_core.h"

/* Weak hooks into optional subsystems */
__attribute__((weak)) u32  mc_companion_find_pub_by_prefix6(const u8 *pfx6, u8 *out_pub32);
__attribute__((weak)) void hal_rng_fill(u8 *buf, u32 len);
__attribute__((weak)) void mc_timeserve_on_beacon_heard(const void *node, const u8 *gw_prefix6);

/* Fixed ABI layout (72B, referenced by timeserve & UI): */
typedef struct {
    u64 unix_ms;         /* +0..7   */
    u32 last_rtc_sec;    /* +8..11  */
    u32 trusted_at_ms;   /* +12..15 */
    u8  mode_plus1;      /* +16 (0 -> default LISTEN=1, else mode+1) */
    u8  clock_state;     /* +17 (0=Unknown, 1=Approx, 2=Trusted) */
    u8  has_custom_key;  /* +18 */
    u8  ask_due;         /* +19 */
    u8  src_type;        /* +20 (0=none, 1=beacon, 2=answer) */
    u8  src_hops;        /* +21 */
    u16 last_rtt_ms;     /* +22..23 */
    u8  src_gw_pfx6[6];  /* +24..29 */
    u8  beacon_heard;    /* +30 */
    u8  gw_count;        /* +31 */
    u32 beacon_at_ms;    /* +32..35 */
    u32 beacon_ahead_ms; /* +36..39 */
    u8  custom_key[32];  /* +40..71 */
} TimeSyncCtx;

_Static_assert(sizeof(TimeSyncCtx) == 72, "TimeSyncCtx must be 72 bytes");

typedef struct {
    u8  prefix6[6];      /* +0 */
    u8  has_pub;         /* +6 */
    u8  has_route;       /* +7 */
    u8  pub_key[32];     /* +8 */
    u8  path_len;        /* +40 */
    u8  path[64];        /* +41 */
    u8  _pad[3];         /* +105 */
    u32 heard_ms;        /* +108 */
} TimeGatewaySlot;

_Static_assert(sizeof(TimeGatewaySlot) == TS_GW_STRIDE, "TimeGatewaySlot must be 112 bytes");

typedef struct {
    u8  active;          /* +0 */
    u8  hops;            /* +1 */
    u8  _pad[2];         /* +2 */
    u32 tag;             /* +4 */
    u32 sent_ms;         /* +8 */
    u8  nonce[8];        /* +12 */
    u8  gw_pub[32];      /* +20 */
    u8  secret32[32];    /* +52 */
    u32 prng_ctr;        /* +84 */
    u32 _pad2;           /* +88 */
} TimePendingReq;

/* Global state exported as g_ts_ctx */
__attribute__((aligned(8))) TimeSyncCtx g_ts_ctx;
static TimeGatewaySlot g_ts_gateways[TS_GW_MAX];
static TimePendingReq  g_ts_pending;

/* SHA-256("#time")[0..16] padded with 16 zero bytes for 32B HMAC-SHA256 secret */
static const u8 k_time_chan_secret32[32] = {
    0x5d, 0x13, 0x04, 0x3d, 0x9a, 0x5e, 0x61, 0xbc,
    0x61, 0xae, 0xb6, 0x32, 0x08, 0xf5, 0xc6, 0x4e,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

/* Built-in nw.ommesh.ru Ed25519 time server public key (key_id = be02833c) */
static const u8 k_time_server_pub32[32] = {
    0x98, 0xe9, 0x6c, 0x7e, 0x4b, 0xa3, 0x76, 0xea,
    0xa8, 0x19, 0xd9, 0xac, 0xc4, 0x6a, 0xc4, 0x30,
    0x6a, 0xe0, 0xf9, 0xdb, 0x9e, 0xbd, 0x7d, 0x7c,
    0x01, 0x3d, 0xd7, 0xc2, 0xf1, 0xfe, 0x65, 0x80
};

static const char k_ts_ctx_str[15] = {
    'm','e','s','h','c','o','r','e','-','t','i','m','e','/','1'
};

/* 64-bit u32 * 1000 via mc_u64_mul (never emits Xtensa muluh) */
static inline u64 ts_sec_to_ms(u32 sec) {
    return mc_u64_mul((u64)sec, 1000ULL);
}

static inline const u8 *ts_active_key(void) {
    return g_ts_ctx.has_custom_key ? g_ts_ctx.custom_key : k_time_server_pub32;
}

static void ts_sync_from_node(const NodeState *node) {
    u32 rtc = node->rtc_sec;
    u32 last = g_ts_ctx.last_rtc_sec;
    if (rtc == last) return;
    g_ts_ctx.last_rtc_sec = rtc;
    if (last != 0 && rtc == last + 1u) {
        g_ts_ctx.unix_ms += 1000ULL;
    } else {
        g_ts_ctx.unix_ms = ts_sec_to_ms(rtc);
    }
}

/* ============================================================================
 * Token verification & core apply
 * ============================================================================ */

u32 mc_timesync_verify_token(const u8 *tok85, const u8 *server_pub32,
                             const u8 *expected_nonce8_or_null, u64 *out_unix_ms) {
    u8 digest[32];
    u8 msg[32];

    if (!tok85 || !server_pub32) return 0;
    if (tok85[0] != TIME_TOKEN_VERSION) return 0;

    if (expected_nonce8_or_null) {
        if (memcmp(tok85 + 9, expected_nonce8_or_null, 8) != 0) return 0;
    }

    mc_sha256(server_pub32, MC_PUB_KEY_SIZE, digest);
    if (memcmp(digest, tok85 + 17, 4) != 0) return 0;

    memcpy(msg, k_ts_ctx_str, 15);
    memcpy(msg + 15, tok85, 17);

    if (mc_ed25519_verify(server_pub32, msg, 32, tok85 + 21) != 1) return 0;

    if (out_unix_ms) {
        memcpy(out_unix_ms, tok85 + 1, 8);
    }
    return 1;
}

#if defined(ARCH_RV32)
typedef struct {
    u32 unix_ms_lo;
    u32 unix_ms_hi;
    u32 trusted;
} TimeSyncStateRV32;

u32 mc_timesync_apply(void *st_ptr, const u8 *tok85, const u8 *server_pub32,
                      const u8 *expected_nonce8_or_null, u32 rtt_ms) {
    TimeSyncStateRV32 *st = (TimeSyncStateRV32 *)st_ptr;
    u64 tok_ms = 0;

    if (!st) return 0;
    if (expected_nonce8_or_null && rtt_ms > TIME_MAX_RTT_MS) return 0;
    if (mc_timesync_verify_token(tok85, server_pub32, expected_nonce8_or_null, &tok_ms) != 1)
        return 0;

    if (expected_nonce8_or_null) {
        tok_ms += (u64)(rtt_ms >> 1);
    } else {
        u64 cur_ms = ((u64)st->unix_ms_hi << 32) | (u64)st->unix_ms_lo;
        if (tok_ms <= cur_ms) return 0;
    }
    st->unix_ms_lo = (u32)tok_ms;
    st->unix_ms_hi = (u32)(tok_ms >> 32);
    st->trusted = 1;
    return 1;
}
#else
u32 mc_timesync_apply(u64 *cur_unix_ms, const u8 *tok85, const u8 *server_pub32,
                      const u8 *expected_nonce8_or_null, u32 rtt_ms) {
    u64 tok_ms = 0;

    if (!cur_unix_ms) return 0;
    if (expected_nonce8_or_null && rtt_ms > TIME_MAX_RTT_MS) return 0;
    if (mc_timesync_verify_token(tok85, server_pub32, expected_nonce8_or_null, &tok_ms) != 1)
        return 0;

    if (expected_nonce8_or_null) {
        *cur_unix_ms = tok_ms + (u64)(rtt_ms >> 1);
        return 1;
    } else {
        u64 cur_ms = *cur_unix_ms;
#if defined(ARCH_XTENSA)
        if (tok_ms <= cur_ms || (tok_ms - cur_ms) < TIME_MIN_STEP_MS) return 0;
#else
        if (tok_ms <= cur_ms) return 0;
#endif
        *cur_unix_ms = tok_ms;
        return 1;
    }
}
#endif

/* ============================================================================
 * Mode / Clock State / Key / Peer Pubkey Learning
 * ============================================================================ */

u32 mc_timesync_get_mode(void) {
    u8 mp1 = g_ts_ctx.mode_plus1;
    return mp1 ? (u32)(mp1 - 1u) : TIME_MODE_LISTEN;
}

void mc_timesync_set_mode(u32 mode) {
    if (mode > 2u) mode = TIME_MODE_LISTEN;
    g_ts_ctx.mode_plus1 = (u8)(mode + 1u);
    g_ts_ctx.ask_due = 0;
}

u32 mc_timesync_get_clock_state(void) {
    return (u32)g_ts_ctx.clock_state;
}

void mc_timesync_note_set(const NodeState *node, u32 clock_state) {
    g_ts_ctx.clock_state = (u8)clock_state;
    if (!node) return;
    g_ts_ctx.last_rtc_sec = node->rtc_sec;
    g_ts_ctx.unix_ms = ts_sec_to_ms(node->rtc_sec);
    if (clock_state == TIME_CLOCK_TRUSTED) {
        g_ts_ctx.trusted_at_ms = node->uptime_ms;
    }
}

void mc_timesync_set_key(const u8 *pub32_or_null) {
    if (!pub32_or_null) {
        g_ts_ctx.has_custom_key = 0;
        return;
    }
    memcpy(g_ts_ctx.custom_key, pub32_or_null, 32);
    g_ts_ctx.has_custom_key = 1;
}

void mc_timesync_learn_pub(const u8 *pub32) {
    if (!pub32) return;
    u32 cnt = g_ts_ctx.gw_count;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_ts_gateways[i].prefix6, pub32, 6) == 0) {
            memcpy(g_ts_gateways[i].pub_key, pub32, 32);
            g_ts_gateways[i].has_pub = 1;
            return;
        }
    }
}

/* ============================================================================
 * Internal helpers: gateway upsert & trusted commit
 * ============================================================================ */

static void ts_upsert_gw_route(const NodeState *node, const Packet *pkt,
                               const u8 *prefix6, const u8 *full_pub32_or_null) {
    TimeGatewaySlot *slot = NULL;
    u32 cnt = g_ts_ctx.gw_count;

    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_ts_gateways[i].prefix6, prefix6, 6) == 0) {
            slot = &g_ts_gateways[i];
            break;
        }
    }
    if (!slot) {
        if (cnt < TS_GW_MAX) {
            slot = &g_ts_gateways[cnt];
            g_ts_ctx.gw_count = (u8)(cnt + 1u);
        } else {
            /* Evict oldest heard_ms */
            slot = &g_ts_gateways[0];
            for (u32 i = 1; i < TS_GW_MAX; i++) {
                if (g_ts_gateways[i].heard_ms < slot->heard_ms) {
                    slot = &g_ts_gateways[i];
                }
            }
        }
        slot->has_pub = 0;
        slot->has_route = 0;
        memcpy(slot->prefix6, prefix6, 6);
    }

    if (full_pub32_or_null) {
        memcpy(slot->pub_key, full_pub32_or_null, 32);
        slot->has_pub = 1;
    } else if (!slot->has_pub) {
        /* Try node->neighbors */
        u32 ncnt = node->neighbor_count;
        if (ncnt > NEIGHBOR_MAX) ncnt = NEIGHBOR_MAX;
        for (u32 i = 0; i < ncnt; i++) {
            const u8 *npub = node->neighbors[i].pub_key;
            if (memcmp(npub, slot->prefix6, 6) == 0) {
                memcpy(slot->pub_key, npub, 32);
                slot->has_pub = 1;
                break;
            }
        }
        if (!slot->has_pub) {
            u32 (*find_fn)(const u8 *, u8 *) =
                (u32 (*)(const u8 *, u8 *))mc_weak_ptr((void *)mc_companion_find_pub_by_prefix6);
            if (find_fn && find_fn(slot->prefix6, slot->pub_key)) {
                slot->has_pub = 1;
            }
        }
    }

    if (!pkt) return;
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    if (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) {
        u8 plen = pkt->path_len;
        slot->path_len = plen;
        u32 mode = (u32)(plen >> 6);
        if (mode == 3u) return;
        u32 hsz = mode + 1u;
        u32 hops = (u32)(plen & MC_PATH_HASH_COUNT_MASK);
        u32 pbytes = hops * hsz;
        if (pbytes > MC_MAX_PATH_SIZE) pbytes = MC_MAX_PATH_SIZE;
        memcpy(slot->path, pkt->path, pbytes);
        slot->has_route = 1;
    } else {
        slot->path_len = 0;
        slot->has_route = 1;
    }
    slot->heard_ms = node->uptime_ms;
}

/* A signed time can be replayed, but only later than it was signed, so it never runs ahead of
 * the real time. A jump forward is therefore always right, and it is what repairs a clock that
 * a replayed old beacon set after a cold start. A jump back is taken beyond the small window
 * only when `fresh` is set: the token carries the nonce of our own request. */
static u32 ts_commit_trusted(u64 est_ms, NodeState *node, u32 fresh) {
    u64 cur_ms = g_ts_ctx.unix_ms;
    if (g_ts_ctx.clock_state == TIME_CLOCK_TRUSTED && !fresh && est_ms < cur_ms) {
        u64 diff = cur_ms - est_ms;
        if ((diff >> 32) != 0) return 0;
        u32 elapsed = node->uptime_ms - g_ts_ctx.trusted_at_ms;
        u32 window = 30000u + mc_udiv32(elapsed, 200u);
        if ((u32)diff > window) return 0;
    }

    g_ts_ctx.unix_ms = est_ms;
    u32 secs = mc_udiv64_32((u32)(est_ms >> 32), (u32)est_ms, 1000u);
    node->rtc_sec = secs;
    g_ts_ctx.last_rtc_sec = secs;
    g_ts_ctx.clock_state = TIME_CLOCK_TRUSTED;
    g_ts_ctx.trusted_at_ms = node->uptime_ms;
    g_ts_ctx.ask_due = 0;
    return 1;
}

/* ============================================================================
 * Live Air Packet Handler
 * ============================================================================ */

u32 mc_timesync_rx_packet(NodeState *node, const Packet *pkt) {
    u64 tok_ms = 0;
    u8 plain_buf[192];

    if (!node || !pkt) return 0;

    ts_sync_from_node(node);
    u32 mode = mc_timesync_get_mode();
    u8 ptype = (pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK;

    /* Case A: ADVERT (0x04) with FEAT1_TIME_SERVER */
    if (ptype == MC_PT_ADVERT) {
        if (mode == TIME_MODE_OFF) return 0;
        u32 plen = pkt->payload_len;
        if (plen < 103u) return 0;
        u32 app_len = plen - 100u;
        const u8 *app = pkt->payload + 100;
        u8 flags = app[0];
        if (!(flags & MC_ADV_FEAT1_MASK)) return 0;
        u32 off = 1u + ((flags & MC_ADV_LATLON_MASK) ? 8u : 0u);
        if (off + 2u > app_len) return 0;
        u16 feat1 = mc_rd_le16(app + off);
        if (!(feat1 & FEAT1_TIME_SERVER)) return 0;
        ts_upsert_gw_route(node, pkt, pkt->payload, pkt->payload);
        return 0;
    }

    /* Case B: GRP_DATA (0x06) in #time channel (hash 0xE4) */
    if (ptype == MC_PT_GRP_DATA) {
        u32 plen = pkt->payload_len;
        if (plen < TIME_BEACON_MIN_RAW_LEN || plen > MC_MAX_PACKET_PAYLOAD) return 0;
        if (pkt->payload[0] != TIME_CHAN_HASH) return 0;

        i32 dec_len = mc_mac_then_decrypt(k_time_chan_secret32, plain_buf,
                                          pkt->payload + 1, plen - 1u);
        if (dec_len < TIME_BEACON_PLAIN_LEN) return 0;

        if (mc_rd_le16(plain_buf) != TIME_BEACON_DATA_TYPE) return 0;
        if (plain_buf[2] != TIME_BEACON_PAYLOAD_LEN) return 0;

        if (mc_timesync_verify_token(plain_buf + 9, ts_active_key(), NULL, &tok_ms) != 1)
            return 0;

        /* Valid signed #time beacon */
        g_ts_ctx.beacon_heard = 1;
        g_ts_ctx.beacon_at_ms = node->uptime_ms;
        void (*on_heard)(const void *, const u8 *) =
            (void (*)(const void *, const u8 *))mc_weak_ptr((void *)mc_timeserve_on_beacon_heard);
        if (on_heard) on_heard(node, plain_buf + 3);

        if (mode == TIME_MODE_OFF) return 1;

        ts_upsert_gw_route(node, pkt, plain_buf + 3, NULL);

        /* Compute airtime lag correction: air_ms * min(hops + 1, 8) */
        u8 route = pkt->header & MC_PH_ROUTE_MASK;
        u32 hops = 0;
        u32 raw_hdr = 2u;
        if (route == MC_ROUTE_TRANSPORT_FLOOD || route == MC_ROUTE_TRANSPORT_DIRECT) {
            raw_hdr += 4u;
        }
        u8 path_len = pkt->path_len;
        u32 hsz = (u32)(path_len >> 6) + 1u;
        u32 pcnt = (u32)(path_len & MC_PATH_HASH_COUNT_MASK);
        u32 pbytes = pcnt * hsz;
        if (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) {
            hops = pcnt;
        }
        u32 air_ms = mc_radio_airtime_ms(&node->radio, raw_hdr + pbytes + plen);
        u32 mult = hops + 1u;
        if (mult > TIME_MAX_CORRECTED_HOPS) mult = TIME_MAX_CORRECTED_HOPS;
        u64 est_ms = tok_ms + (u64)(air_ms * mult);

        u64 cur_ms = g_ts_ctx.unix_ms;
        g_ts_ctx.beacon_ahead_ms = (u32)(cur_ms - est_ms);

        if (est_ms >= cur_ms + TIME_MIN_STEP_MS) {
            if (!ts_commit_trusted(est_ms, node, 0u)) return 1;
            g_ts_ctx.src_type = 1;
            g_ts_ctx.src_hops = (u8)hops;
            g_ts_ctx.last_rtt_ms = 0;
            memcpy(g_ts_ctx.src_gw_pfx6, plain_buf + 3, 6);
            return 2;
        }
        if (cur_ms > est_ms + TIME_AHEAD_MS) {
            if (mode == TIME_MODE_AUTO) {
                g_ts_ctx.ask_due = 1;
            }
            return 1;
        }
        if (g_ts_ctx.clock_state == TIME_CLOCK_UNKNOWN) {
            g_ts_ctx.clock_state = TIME_CLOCK_APPROX;
        }
        return 1;
    }

    /* Case C: RESPONSE (0x01) or PATH (0x08) bundling RESPONSE */
    if (ptype == MC_PT_RESPONSE || ptype == MC_PT_PATH) {
        if (!g_ts_pending.active) return 0;
        u32 plen = pkt->payload_len;
        if (plen < 20u || plen > MC_MAX_PACKET_PAYLOAD) return 0;
        if (pkt->payload[0] != node->pub_key[0]) return 0;
        if (pkt->payload[1] != g_ts_pending.gw_pub[0]) return 0;

        i32 dec_len = mc_mac_then_decrypt(g_ts_pending.secret32, plain_buf,
                                          pkt->payload + 2, plen - 2u);
        if (dec_len < 5) return 0;

        const u8 *data = plain_buf;
        u32 dlen = (u32)dec_len;

        if (ptype == MC_PT_PATH) {
            u8 b0 = data[0];
            u32 hmode = (u32)(b0 >> 6);
            if (hmode == 3u) return 0;
            u32 pbytes = (u32)(b0 & MC_PATH_HASH_COUNT_MASK) * (hmode + 1u);
            if (pbytes > MC_MAX_PATH_SIZE) return 0;
            u32 et_off = pbytes + 1u;
            if (et_off >= dlen) return 0;
            if ((data[et_off] & 0x0Fu) != MC_PT_RESPONSE) return 0;
            data += et_off + 1u;
            dlen -= et_off + 1u;
            if (dlen < 5u) return 0;
        }

        if (mc_rd_le32(data) != g_ts_pending.tag) return 0;
        g_ts_pending.active = 0;

        if (data[4] != TIME_STATUS_READY || dlen < (5u + TIME_TOKEN_LEN)) return 1;

        u32 rtt_ms = node->uptime_ms - g_ts_pending.sent_ms;
        if (rtt_ms > TIME_MAX_RTT_MS) return 1;

        if (mc_timesync_verify_token(data + 5, ts_active_key(), g_ts_pending.nonce, &tok_ms) != 1)
            return 1;

        u64 est_ms = tok_ms + (u64)(rtt_ms >> 1);
        if (!ts_commit_trusted(est_ms, node, 1u)) return 1;

        g_ts_ctx.src_type = 2;
        g_ts_ctx.src_hops = g_ts_pending.hops;
        g_ts_ctx.last_rtt_ms = (u16)rtt_ms;
        memcpy(g_ts_ctx.src_gw_pfx6, g_ts_pending.gw_pub, 6);
        return 2;
    }

    return 0;
}

/* ============================================================================
 * Active ANON_REQ (0x1E) Builder & Poll
 * ============================================================================ */

u32 mc_timesync_build_req(const NodeState *node, Packet *out_pkt) {
    u8 rng[32];
    u8 plain[96];

    if (!node || !out_pkt) return 0;
    u32 cnt = g_ts_ctx.gw_count;
    if (cnt == 0) return 0;

    /* Try resolving any missing gateway pub_key from companion contacts */
    u32 (*find_fn)(const u8 *, u8 *) =
        (u32 (*)(const u8 *, u8 *))mc_weak_ptr((void *)mc_companion_find_pub_by_prefix6);
    if (find_fn) {
        for (u32 i = 0; i < cnt; i++) {
            if (!g_ts_gateways[i].has_pub &&
                find_fn(g_ts_gateways[i].prefix6, g_ts_gateways[i].pub_key)) {
                g_ts_gateways[i].has_pub = 1;
            }
        }
    }

    /* Pick gateway with has_pub && has_route, min hops, then latest heard */
    TimeGatewaySlot *best = NULL;
    u32 best_hops = 255u;
    for (u32 i = 0; i < cnt; i++) {
        TimeGatewaySlot *g = &g_ts_gateways[i];
        if (!g->has_pub || !g->has_route) continue;
        u32 hops = (u32)(g->path_len & MC_PATH_HASH_COUNT_MASK);
        if (hops < best_hops || (hops == best_hops && (!best || g->heard_ms > best->heard_ms))) {
            best = g;
            best_hops = hops;
        }
    }
    if (!best) return 0;

    if (!mc_ed25519_key_exchange(node->prv_key, best->pub_key, g_ts_pending.secret32))
        return 0;

    /* Generate 12 random bytes (4B tag + 8B nonce) */
    void (*rng_fn)(u8 *, u32) = (void (*)(u8 *, u32))mc_weak_ptr((void *)hal_rng_fill);
    if (rng_fn) {
        rng_fn(rng, 12);
    } else {
        g_ts_pending.prng_ctr++;
        mc_wr_le32(plain + 0, g_ts_pending.prng_ctr);
        mc_wr_le32(plain + 4, node->uptime_ms);
        memcpy(plain + 8, node->pub_key, 32);
        mc_sha256(plain, 40, rng);
    }

    u32 tag = mc_rd_le32(rng);
    if (tag == 0) tag = 1u;
    g_ts_pending.tag = tag;

    mc_wr_le32(plain + 0, tag);
    plain[4] = ANON_REQ_TYPE_TIME;

    u8 rplen = best->path_len;
    plain[5] = rplen;
    u32 hsz = (u32)(rplen >> 6) + 1u;
    u32 hops = (u32)(rplen & MC_PATH_HASH_COUNT_MASK);
    u32 pbytes = hops * hsz;
    if (pbytes > MC_MAX_PATH_SIZE) pbytes = MC_MAX_PATH_SIZE;

    memcpy(plain + 6, best->path, pbytes);
    memcpy(plain + 6 + pbytes, rng + 4, 8);
    memcpy(g_ts_pending.nonce, rng + 4, 8);
    u32 plain_len = 6u + pbytes + 8u;

    memset(out_pkt, 0, 12);
    u32 enc_len = mc_encrypt_then_mac(g_ts_pending.secret32, out_pkt->payload + 33,
                                      plain, plain_len);
    if (enc_len == 0) return 0;

    out_pkt->payload_len = (u16)(enc_len + 33u);
    out_pkt->header = (u8)((MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT);
    out_pkt->payload[0] = best->pub_key[0];
    memcpy(out_pkt->payload + 1, node->pub_key, 32);

    if (hops == 0) {
        out_pkt->path_len = 0;
    } else {
        out_pkt->path_len = rplen;
        for (u32 k = 0; k < hops; k++) {
            u32 src_off = (hops - 1u - k) * hsz;
            memcpy(out_pkt->path + k * hsz, best->path + src_off, hsz);
        }
    }

    memcpy(g_ts_pending.gw_pub, best->pub_key, 32);
    g_ts_pending.sent_ms = node->uptime_ms;
    g_ts_pending.hops = (u8)hops;
    g_ts_pending.active = 1;
    g_ts_ctx.ask_due = 0;
    return 1;
}

u32 mc_timesync_poll(const NodeState *node, Packet *out_pkt) {
    if (g_ts_pending.active) {
        if ((node->uptime_ms - g_ts_pending.sent_ms) <= TIME_MAX_RTT_MS) {
            return 0;
        }
        g_ts_pending.active = 0;
    }
    if (g_ts_ctx.ask_due && mc_timesync_get_mode() == TIME_MODE_AUTO) {
        return mc_timesync_build_req(node, out_pkt);
    }
    return 0;
}
