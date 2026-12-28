/* ============================================================================
 * MeshCore Core — Mesh Routing Engine (Flood / Direct / Trace / Advert)
 * ============================================================================ */
#include "mc_core.h"

McNodeStats g_node_stats;
u32 g_ui_air_tx_permille;
u32 g_ui_air_rx_permille;

static u32 stats_calc_permille_u64(u64 num, u64 den) {
    if (den == 0u || num == 0u) return 0u;
    if (num >= den) return 1000u;
    while (den > 0xFFFFFFFFull) {
        num >>= 1;
        den >>= 1;
    }
    /* Shift-add *1000 avoids 64-bit mul/muluh on Xtensa dc232b; num < den <= 2^32-1 so no u64 overflow. */
    u64 scaled = ((num << 10) - (num << 4) - (num << 3)) + (den >> 1);
    u32 pm = mc_udiv64_32((u32)(scaled >> 32), (u32)scaled, (u32)den);
    return (pm > 1000u) ? 1000u : pm;
}

void mc_stats_reset(NodeState *node) {
    if (node) {
        node->rx_count       = 0u;
        node->tx_count       = 0u;
        node->fwd_count      = 0u;
        node->dup_drop_count = 0u;
        node->err_count      = 0u;
    }
    i16 nf = g_node_stats.noise_floor;
    memset(&g_node_stats, 0, sizeof(g_node_stats));
    g_node_stats.noise_floor = nf;
    if (node) {
        g_node_stats.air_last_ms = node->uptime_ms;
        mc_ack_dedup_reset(node);
    }
    g_ui_air_tx_permille = 0u;
    g_ui_air_rx_permille = 0u;
}

/* Per-owner table of last accepted 0-hop advert timestamps for direct neighbors.
 * Kept out of Neighbor.reserved[8], which mirrors short UTF-8 neighbor names. */
#define NBR_ADV_TS_OWNERS 3u
typedef struct {
    uintptr_t owner;
    u32       ts[NEIGHBOR_MAX];
} NbrAdvTsTbl;

static NbrAdvTsTbl s_nbr_adv_ts[NBR_ADV_TS_OWNERS];
static u32         s_nbr_adv_ts_next;

static NbrAdvTsTbl *nbr_adv_ts_tbl(const NodeState *node, bool create) {
    uintptr_t key = (uintptr_t)node;
    for (u32 i = 0u; i < NBR_ADV_TS_OWNERS; i++) {
        if (s_nbr_adv_ts[i].owner == key) return &s_nbr_adv_ts[i];
    }
    if (!create) return NULL;
    for (u32 i = 0u; i < NBR_ADV_TS_OWNERS; i++) {
        if (s_nbr_adv_ts[i].owner == 0u) {
            memset(&s_nbr_adv_ts[i], 0, sizeof(s_nbr_adv_ts[i]));
            s_nbr_adv_ts[i].owner = key;
            return &s_nbr_adv_ts[i];
        }
    }
    NbrAdvTsTbl *t = &s_nbr_adv_ts[s_nbr_adv_ts_next];
    if (++s_nbr_adv_ts_next >= NBR_ADV_TS_OWNERS) s_nbr_adv_ts_next = 0u;
    memset(t, 0, sizeof(*t));
    t->owner = key;
    return t;
}

void mc_stats_note_rx_radio(i16 rssi_dbm, i8 snr_x4, u32 air_ms) {
    if (rssi_dbm < 0) {
        g_node_stats.last_rssi = rssi_dbm;
    }
    g_node_stats.last_snr_x4 = (i16)snr_x4;
    if (air_ms != 0u) {
        u32 tot = (u32)g_node_stats.rx_air_ms_rem + air_ms;
        u32 add = mc_udiv32(tot, 1000u);
        g_node_stats.rx_air_secs += add;
        g_node_stats.rx_air_ms_rem = (u16)(tot - add * 1000u);
    }
}

void mc_stats_note_tx_packet(const Packet *pkt, u32 air_ms) {
    if (pkt) {
        u8 route = pkt->header & MC_PH_ROUTE_MASK;
        if (route == MC_ROUTE_DIRECT || route == MC_ROUTE_TRANSPORT_DIRECT) {
            g_node_stats.sent_direct++;
        } else {
            g_node_stats.sent_flood++;
        }
    }
    if (air_ms != 0u) {
        u32 tot = (u32)g_node_stats.tx_air_ms_rem + air_ms;
        u32 add = mc_udiv32(tot, 1000u);
        g_node_stats.tx_air_secs += add;
        g_node_stats.tx_air_ms_rem = (u16)(tot - add * 1000u);
    }
}

void mc_stats_update_air_ui(const NodeState *node) {
    if (!node) return;
    u32 now_ms = node->uptime_ms;
    u32 delta = now_ms - g_node_stats.air_last_ms;
    if (g_node_stats.air_elapsed_ms == 0u || (i32)delta > 0) {
        g_node_stats.air_last_ms = now_ms;
        g_node_stats.air_elapsed_ms += (u64)delta;
    }

    u64 tx_s = (u64)g_node_stats.tx_air_secs;
    u64 rx_s = (u64)g_node_stats.rx_air_secs;
    u64 tx_ms = ((tx_s << 10) - (tx_s << 4) - (tx_s << 3)) + (u64)g_node_stats.tx_air_ms_rem;
    u64 rx_ms = ((rx_s << 10) - (rx_s << 4) - (rx_s << 3)) + (u64)g_node_stats.rx_air_ms_rem;

    g_ui_air_tx_permille = stats_calc_permille_u64(tx_ms, g_node_stats.air_elapsed_ms);
    g_ui_air_rx_permille = stats_calc_permille_u64(rx_ms, g_node_stats.air_elapsed_ms);
}

void mc_stats_note_rx_err(NodeState *node) {
    if (node) {
        node->err_count++;
    }
}

void mc_stats_note_err_event(void) {
    if (g_node_stats.err_events < 0xFFFFu) {
        g_node_stats.err_events++;
    }
}

void mc_stats_set_noise_floor(i16 nf_dbm) {
    if (nf_dbm < 0 && nf_dbm >= -140) {
        g_node_stats.noise_floor = nf_dbm;
    }
}

i16 mc_stats_get_noise_floor(void) {
    return (g_node_stats.noise_floor != 0) ? g_node_stats.noise_floor : (i16)-115;
}

void mc_stats_note_fwd_done(NodeState *node) {
    if (node) {
        node->fwd_count++;
    }
}

#define NBR_NAME_CACHE_CAP 32u
typedef struct {
    u8   pub6[6];
    char name[20];
} NbrNameEntry;

static NbrNameEntry g_nbr_names[NBR_NAME_CACHE_CAP];
static u32          g_nbr_name_next;

static u32 nbr_utf8_copy(char *dst, u32 cap, const u8 *src, u32 len) {
    u32 off = 0u;
    if (cap == 0u) return 0u;
    u32 max_b = cap - 1u;
    while (off < len && src[off] != 0u) {
        u8 b0 = src[off];
        u32 seq = (b0 < 0x80u) ? 1u : (b0 < 0xC2u) ? 0u : (b0 <= 0xDFu) ? 2u : (b0 <= 0xEFu) ? 3u : (b0 <= 0xF4u) ? 4u : 0u;
        if (seq == 0u || off + seq > len || off + seq > max_b) break;
        bool ok = true;
        for (u32 k = 1u; k < seq; k++) {
            if ((src[off + k] & 0xC0u) != 0x80u) { ok = false; break; }
        }
        if (!ok) break;
        for (u32 k = 0u; k < seq; k++) dst[off + k] = (char)src[off + k];
        off += seq;
    }
    dst[off] = '\0';
    return off;
}

void mc_mesh_set_neighbor_name(const u8 *pub32, const u8 *name, u32 name_len) {
    if (!pub32 || !name || name_len == 0u || name[0] == 0u) return;
    NbrNameEntry *slot = NULL;
    for (u32 i = 0u; i < NBR_NAME_CACHE_CAP; i++) {
        if (g_nbr_names[i].name[0] != '\0' && memcmp(g_nbr_names[i].pub6, pub32, 6u) == 0) {
            slot = &g_nbr_names[i];
            break;
        }
    }
    if (!slot) {
        for (u32 i = 0u; i < NBR_NAME_CACHE_CAP; i++) {
            if (g_nbr_names[i].name[0] == '\0') {
                slot = &g_nbr_names[i];
                break;
            }
        }
    }
    if (!slot) {
        slot = &g_nbr_names[g_nbr_name_next & (NBR_NAME_CACHE_CAP - 1u)];
        g_nbr_name_next++;
    }
    if (nbr_utf8_copy(slot->name, sizeof(slot->name), name, name_len) > 0u) {
        memcpy(slot->pub6, pub32, 6u);
    }
}

const char *mc_mesh_get_neighbor_name(const u8 *pub32) {
    if (!pub32) return NULL;
    for (u32 i = 0u; i < NBR_NAME_CACHE_CAP; i++) {
        if (g_nbr_names[i].name[0] != '\0' && memcmp(g_nbr_names[i].pub6, pub32, 6u) == 0) {
            return g_nbr_names[i].name;
        }
    }
    return NULL;
}

void mc_mesh_upsert_neighbor(NodeState *node, const u8 *pub32, i8 snr, i8 rssi, u8 flags) {
    if (!node || !pub32) return;
    if (memcmp(pub32, node->pub_key, MC_PUB_KEY_SIZE) == 0) return;

    u32 count = node->neighbor_count;
    if (count > NEIGHBOR_MAX) {
        count = NEIGHBOR_MAX;
    }

    Neighbor *slot = NULL;
    for (u32 i = 0u; i < count; i++) {
        if (memcmp(node->neighbors[i].pub_key, pub32, MC_PUB_KEY_SIZE) == 0) {
            slot = &node->neighbors[i];
            break;
        }
    }

    if (!slot) {
        NbrAdvTsTbl *tst = nbr_adv_ts_tbl(node, false);
        if (count == 0u && tst) {
            memset(tst->ts, 0, sizeof(tst->ts));
        }
        if (count < NEIGHBOR_MAX) {
            slot = &node->neighbors[count];
            node->neighbor_count = count + 1u;
        } else {
            /* Evict oldest neighbor (minimum last_seen timestamp) */
            u32 oldest_idx = 0u;
            u32 oldest_ts  = node->neighbors[0].last_seen;
            for (u32 i = 1u; i < NEIGHBOR_MAX; i++) {
                if (node->neighbors[i].last_seen < oldest_ts) {
                    oldest_ts  = node->neighbors[i].last_seen;
                    oldest_idx = i;
                }
            }
            slot = &node->neighbors[oldest_idx];
        }
        memset(slot, 0, sizeof(*slot));
        memcpy(slot->pub_key, pub32, MC_PUB_KEY_SIZE);
        if (tst) tst->ts[(u32)(slot - node->neighbors)] = 0u;
    }

    slot->last_seen = node->rtc_sec ? node->rtc_sec : 1u;
    slot->snr       = snr;
    slot->rssi      = rssi;
    slot->hops      = 0u;
    slot->flags     = flags;
}

#define ADV_SYNCED_MIN_SEC 1767225600u     /* 2026-01-01 */

static void update_neighbor(NodeState *node, const Packet *pkt) {
    /* Only directly heard (0-hop) Repeaters belong in direct neighbors */
    if ((pkt->path_len & MC_PATH_HASH_COUNT_MASK) != 0u) return;
    if (pkt->payload_len <= 100u) return;
    u8 adv_flags = pkt->payload[100];
    if ((adv_flags & 0x0Fu) != MC_ADV_TYPE_REPEATER) return;
    /* A replayed old advert must not make a silent neighbour look alive. Unsynced clocks start
     * before 2026 and may go back at a reboot; a stored time from the future is not trusted. */
    u32 ts = mc_rd_le32(&pkt->payload[MC_PUB_KEY_SIZE]);
    u32 cnt = (node->neighbor_count > NEIGHBOR_MAX) ? NEIGHBOR_MAX : node->neighbor_count;
    NbrAdvTsTbl *tst = nbr_adv_ts_tbl(node, false);
    for (u32 i = 0u; i < cnt; i++) {
        const Neighbor *nb = &node->neighbors[i];
        if (memcmp(nb->pub_key, &pkt->payload[0], MC_PUB_KEY_SIZE) != 0) continue;
        u32 last = tst ? tst->ts[i] : 0u;
        if (ts <= last && ts >= ADV_SYNCED_MIN_SEC &&
            (last <= node->rtc_sec || (last - node->rtc_sec) <= 86400u)) {
            return;
        }
        break;
    }
    mc_mesh_upsert_neighbor(node, &pkt->payload[0], pkt->snr, pkt->rssi, adv_flags);
    cnt = (node->neighbor_count > NEIGHBOR_MAX) ? NEIGHBOR_MAX : node->neighbor_count;
    tst = nbr_adv_ts_tbl(node, true);
    for (u32 i = 0u; i < cnt; i++) {
        if (memcmp(node->neighbors[i].pub_key, &pkt->payload[0], MC_PUB_KEY_SIZE) == 0) {
            if (tst) tst->ts[i] = ts;
            break;
        }
    }
    if ((adv_flags & MC_ADV_NAME_MASK) != 0u) {
        u32 noff = 101u;
        if (adv_flags & MC_ADV_LATLON_MASK) noff += 8u;
        if (adv_flags & MC_ADV_FEAT1_MASK)  noff += 2u;
        if (adv_flags & MC_ADV_FEAT2_MASK)  noff += 2u;
        if (noff < (u32)pkt->payload_len) {
            u32 nlen = (u32)pkt->payload_len - noff;
            const u8 *nptr = &pkt->payload[noff];
            mc_mesh_set_neighbor_name(&pkt->payload[0], nptr, nlen);
            /* Mirror short names (<=7 UTF-8 bytes) inline in Neighbor.reserved[8] */
            u32 cnt = node->neighbor_count;
            if (cnt > NEIGHBOR_MAX) cnt = NEIGHBOR_MAX;
            for (u32 i = 0u; i < cnt; i++) {
                if (memcmp(node->neighbors[i].pub_key, &pkt->payload[0], MC_PUB_KEY_SIZE) == 0) {
                    if (nlen <= 7u) {
                        nbr_utf8_copy((char *)node->neighbors[i].reserved, sizeof(node->neighbors[i].reserved), nptr, nlen);
                    }
                    break;
                }
            }
        }
    }
}

void mc_mesh_dedup_hash(const Packet *pkt, u8 *hash8) {
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (ptype == MC_PT_MULTIPART && pkt->payload_len >= 5u &&
        (pkt->payload[0] & 0x0Fu) == MC_PT_ACK) {
        Packet inner;
        inner.header = (u8)((MC_PT_ACK << MC_PH_TYPE_SHIFT) | (pkt->header & MC_PH_ROUTE_MASK));
        inner.path_len = 0u;
        inner.payload_len = (u16)(pkt->payload_len - 1u);
        memcpy(inner.payload, pkt->payload + 1u, inner.payload_len);
        mc_packet_hash(&inner, hash8);
        return;
    }
    mc_packet_hash(pkt, hash8);
}

/* ============================================================================
 * Dedicated 64-Entry ACK Deduplication Table (PR #2670)
 * Keyed on up to the first 5 bytes of the ACK payload: ack_crc[4] + extended
 * attempt byte (the random 6th byte is intentionally ignored). Multi-ACK and
 * ACK resend traffic never evicts flood hashes from NodeState.seen.
 * Supports up to 3 independent NodeState owners for multi-node tests while
 * keeping NodeState ABI offsets untouched.
 * ============================================================================ */
#define MC_ACK_DEDUP_CAP     64u
#define MC_ACK_DEDUP_KEY_LEN 5u
#define MC_ACK_DEDUP_OWNERS  3u

typedef struct {
    uintptr_t owner;
    u32       lru_tick;
    u32       last_seen_count;
    u32       next_idx;
    u8        keys[MC_ACK_DEDUP_CAP][MC_ACK_DEDUP_KEY_LEN];
    u8        lens[MC_ACK_DEDUP_CAP];
} McAckDedupTbl;

static McAckDedupTbl g_ack_dedup[MC_ACK_DEDUP_OWNERS];
static u32           g_ack_dedup_tick;

static u32 ack_extract_key(const Packet *pkt, u8 *key5, u8 *out_len) {
    if (!pkt) return 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    const u8 *src = NULL;
    u32 slen = 0u;
    if (ptype == MC_PT_ACK) {
        if (pkt->payload_len == 0u) return 0u;
        src  = pkt->payload;
        slen = pkt->payload_len;
    } else if (ptype == MC_PT_MULTIPART && pkt->payload_len >= 5u &&
               (pkt->payload[0] & 0x0Fu) == MC_PT_ACK) {
        src  = pkt->payload + 1u;
        slen = (u32)pkt->payload_len - 1u;
    } else {
        return 0u;
    }
    u8 klen = (slen < MC_ACK_DEDUP_KEY_LEN) ? (u8)slen : (u8)MC_ACK_DEDUP_KEY_LEN;
    memcpy(key5, src, klen);
    *out_len = klen;
    return 1u;
}

static McAckDedupTbl *ack_dedup_get(const NodeState *node, u32 create) {
    uintptr_t id = (uintptr_t)node;
    McAckDedupTbl *free_slot = NULL;
    McAckDedupTbl *lru_slot  = &g_ack_dedup[0];
    for (u32 i = 0u; i < MC_ACK_DEDUP_OWNERS; i++) {
        if (g_ack_dedup[i].owner == id) {
            g_ack_dedup[i].lru_tick = ++g_ack_dedup_tick;
            if (node && node->seen.count == 0u && g_ack_dedup[i].last_seen_count > 0u) {
                memset(g_ack_dedup[i].keys, 0, sizeof(g_ack_dedup[i].keys));
                memset(g_ack_dedup[i].lens, 0, sizeof(g_ack_dedup[i].lens));
                g_ack_dedup[i].next_idx = 0u;
                g_ack_dedup[i].last_seen_count = 0u;
            }
            return &g_ack_dedup[i];
        }
        if (g_ack_dedup[i].owner == 0u && !free_slot) {
            free_slot = &g_ack_dedup[i];
        }
        if (g_ack_dedup[i].lru_tick < lru_slot->lru_tick) {
            lru_slot = &g_ack_dedup[i];
        }
    }
    if (!create) return NULL;
    McAckDedupTbl *slot = free_slot ? free_slot : lru_slot;
    memset(slot, 0, sizeof(*slot));
    slot->owner    = id;
    slot->lru_tick = ++g_ack_dedup_tick;
    return slot;
}

void mc_ack_dedup_reset(const NodeState *node) {
    if (!node) {
        memset(g_ack_dedup, 0, sizeof(g_ack_dedup));
        return;
    }
    McAckDedupTbl *tbl = ack_dedup_get(node, 0u);
    if (tbl) {
        memset(tbl->keys, 0, sizeof(tbl->keys));
        memset(tbl->lens, 0, sizeof(tbl->lens));
        tbl->next_idx        = 0u;
        tbl->last_seen_count = 0u;
    }
}

u32 mc_ack_dedup_check_add(const NodeState *node, const Packet *pkt) {
    u8 key[MC_ACK_DEDUP_KEY_LEN];
    u8 klen = 0u;
    if (!node || !ack_extract_key(pkt, key, &klen)) return 0u;
    McAckDedupTbl *tbl = ack_dedup_get(node, 1u);
    tbl->last_seen_count = node->seen.count;

    for (u32 i = 0u; i < MC_ACK_DEDUP_CAP; i++) {
        if (tbl->lens[i] == klen && memcmp(tbl->keys[i], key, klen) == 0) {
            return 1u;
        }
    }

    u32 idx = tbl->next_idx;
    if (idx >= MC_ACK_DEDUP_CAP) idx = 0u;
    memset(tbl->keys[idx], 0, MC_ACK_DEDUP_KEY_LEN);
    memcpy(tbl->keys[idx], key, klen);
    tbl->lens[idx] = klen;
    tbl->next_idx  = (idx + 1u) & (MC_ACK_DEDUP_CAP - 1u);
    return 0u;
}

void mc_ack_dedup_remove(const NodeState *node, const Packet *pkt) {
    u8 key[MC_ACK_DEDUP_KEY_LEN];
    u8 klen = 0u;
    if (!node || !ack_extract_key(pkt, key, &klen)) return;
    McAckDedupTbl *tbl = ack_dedup_get(node, 0u);
    if (!tbl) return;
    for (u32 i = 0u; i < MC_ACK_DEDUP_CAP; i++) {
        if (tbl->lens[i] == klen && memcmp(tbl->keys[i], key, klen) == 0) {
            tbl->lens[i] = 0u;
        }
    }
}

void mc_mesh_note_rx(NodeState *node, const Packet *pkt) {
    if (node->rx_count == 0u) mc_ack_dedup_reset(node);
    node->rx_count++;
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    if (route == MC_ROUTE_DIRECT || route == MC_ROUTE_TRANSPORT_DIRECT)
        g_node_stats.recv_direct++;
    else
        g_node_stats.recv_flood++;
}

u32 mc_mesh_route_rx(NodeState *node, Packet *pkt) {
    mc_mesh_note_rx(node, pkt);
    return mc_mesh_route_counted_rx(node, pkt);
}

u32 mc_mesh_route_counted_rx(NodeState *node, Packet *pkt) {
    if (!node || !pkt) return ROUTE_DROP;
    u8 hdr   = pkt->header;
    u8 route = hdr & MC_PH_ROUTE_MASK;
    u8 ptype = (u8)((hdr >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u32 is_direct = (route == MC_ROUTE_DIRECT || route == MC_ROUTE_TRANSPORT_DIRECT) ? 1u : 0u;

    /* Phase 2 #58: reject malformed ADVERT BEFORE seen-table insertion */
    if (ptype == MC_PT_ADVERT) {
        if (pkt->payload_len < 100u || pkt->payload_len > 100u + MC_MAX_ADVERT_DATA_SIZE) {
            node->err_count++;
            return ROUTE_DROP;
        }
    }

    /* A DIRECT frame addressed to another node must not consume a SeenTable
     * or AckDedup slot: only a matching next-hop hash may mark it seen.
     * TRACE is excluded (its path_len is a hop counter, not a next-hop hash). */
    if (is_direct && ptype != MC_PT_TRACE &&
        (pkt->path_len & MC_PATH_HASH_COUNT_MASK) != 0u) {
        u32 hm = (u32)(pkt->path_len >> 6);
        if (hm != 3u && memcmp(pkt->path, node->pub_key, hm + 1u) != 0) {
            return ROUTE_DROP;
        }
    }

    u32 is_dup = 0u;
    if ((ptype == MC_PT_ACK && pkt->payload_len > 0u) ||
        (ptype == MC_PT_MULTIPART && pkt->payload_len >= 5u &&
         (pkt->payload[0] & 0x0Fu) == MC_PT_ACK)) {
        is_dup = mc_ack_dedup_check_add(node, pkt);
    } else {
        u8 hash8[MC_MAX_HASH_SIZE];
        mc_mesh_dedup_hash(pkt, hash8);
        u32 seen_cap = node->seen_size;
        if (seen_cap == 0u) seen_cap = g_rptr_seen_size;
        if (seen_cap < RPTR_SEEN_MIN || seen_cap > RPTR_SEEN_MAX) {
            seen_cap = RPTR_SEEN_MIN;
        }
        is_dup = mc_seen_check_add_cap(&node->seen, hash8, seen_cap);
    }
    if (is_dup) {
        node->dup_drop_count++;
        if (is_direct) {
            g_node_stats.direct_dups++;
        } else {
            g_node_stats.flood_dups++;
        }
        return ROUTE_DROP;
    }

    /* --- DIRECT / TRANSPORT_DIRECT --- */
    if (route == MC_ROUTE_DIRECT || route == MC_ROUTE_TRANSPORT_DIRECT) {
        if (ptype == MC_PT_TRACE) {
            u32 plen = pkt->payload_len;
            u32 path_len = pkt->path_len;
            if (plen < 9u || path_len >= MC_MAX_PATH_SIZE) {
                return ROUTE_DROP;
            }
            u32 path_sz = (u32)(pkt->payload[8] & 3u);
            u32 hash_len = 1u << path_sz;
            u32 offset = path_len << path_sz;
            u32 avail = plen - 9u;

            /* Validate trace hop table: avail % hash_len == 0 and (avail / hash_len) <= 63 */
            if ((avail & (hash_len - 1u)) != 0u || (avail >> path_sz) > RPTR_MAX_TRACE_HOPS) {
                return ROUTE_DROP;
            }
            if (offset >= avail) {
                return ROUTE_LOCAL;
            }
            if (offset + hash_len > avail) {
                return ROUTE_DROP;
            }
            if (memcmp(&pkt->payload[9u + offset], node->pub_key, hash_len) != 0) {
                return ROUTE_DROP;
            }
            if ((node->flags & 1u) == 0u || path_len >= RPTR_MAX_TRACE_HOPS) {
                return ROUTE_DROP;
            }
            pkt->path[path_len] = (u8)pkt->snr;
            pkt->path_len = (u8)(path_len + 1u);
            return ROUTE_FORWARD_TRACE;
        }

        u8 path_len = pkt->path_len;
        u32 hash_count = path_len & MC_PATH_HASH_COUNT_MASK;
        if (hash_count == 0u) {
            if (ptype == MC_PT_ADVERT) {
                if (!mc_advert_verify_packet(pkt)) {
                    node->err_count++;
                    return ROUTE_DROP;
                }
                update_neighbor(node, pkt);
            }
            return ROUTE_LOCAL;
        }

        u32 hash_size = (u32)(path_len >> 6) + 1u;
        if (memcmp(pkt->path, node->pub_key, hash_size) != 0) {
            return ROUTE_DROP;
        }
        if ((node->flags & 1u) == 0u) {
            return ROUTE_DROP;
        }
        /* Flooded adverts are verified before they are repeated; routed ones are no better */
        if (ptype == MC_PT_ADVERT && !mc_advert_verify_packet(pkt)) {
            node->err_count++;
            return ROUTE_DROP;
        }
        if (ptype == MC_PT_MULTIPART &&
            (pkt->payload_len < 5u || (pkt->payload[0] & 0x0Fu) != MC_PT_ACK)) {
            return ROUTE_DROP;
        }

        hash_count--;
        u32 rem_bytes = hash_count * hash_size;
        if (rem_bytes > 0u) {
            memmove(&pkt->path[0], &pkt->path[hash_size], rem_bytes);
        }
        pkt->path_len = (u8)((path_len & 0xC0u) | hash_count);
        return ROUTE_FORWARD_DIRECT;
    }

    /* --- FLOOD / TRANSPORT_FLOOD --- */
    if (ptype == MC_PT_ADVERT) {
        if (pkt->payload_len < 100u) {
            node->err_count++;
            return ROUTE_DROP;
        }
        /* Drop own echoed advert */
        if (memcmp(&pkt->payload[0], node->pub_key, MC_PUB_KEY_SIZE) == 0) {
            return ROUTE_DROP;
        }
        if (!mc_advert_verify_packet(pkt)) {
            node->err_count++;
            return ROUTE_DROP;
        }
        update_neighbor(node, pkt);
    }

    if ((node->flags & 1u) == 0u) {
        return ROUTE_LOCAL;
    }

    /* RegionMap flood scope filtering (wildcard '*' and scoped '#region' transport codes) */
    if (!mc_cli_region_allows_flood(pkt)) {
        return ROUTE_LOCAL;
    }

    u8 path_len = pkt->path_len;
    u32 hash_size_m1 = (u32)(path_len >> 6);
    if (hash_size_m1 == 3u) {
        return ROUTE_DROP;
    }
    u32 hash_size = hash_size_m1 + 1u;
    u32 hash_count = path_len & MC_PATH_HASH_COUNT_MASK;

    u32 max_hops = node->max_hops;
    if ((node->flags & NODE_FLAG_FLOOD_MAX_SET) == 0u && max_hops == 0u) {
        max_hops = RPTR_MAX_FLOOD_HOPS;
    }
    if (max_hops > RPTR_MAX_FLOOD_HOPS) {
        max_hops = RPTR_MAX_FLOOD_HOPS;
    }
    if (hash_count >= max_hops || hash_count >= RPTR_MAX_FLOOD_HOPS) {
        g_node_stats.flood_expired++;
        /* flood.max is a forwarding limit; the addressed role may still consume the packet. */
        return ROUTE_LOCAL;
    }

    /* v1.19 (#3682) & RS parity (#15): Scope 0 rule (explicit 0 blocks unscoped flood) */
    if ((node->flags & NODE_FLAG_FLOOD_UNSCOPED_SET) != 0u || node->flood_max_unscoped != 0u) {
        if (route == MC_ROUTE_FLOOD || (route == MC_ROUTE_TRANSPORT_FLOOD && pkt->tc0 == 0u)) {
            if (hash_count >= node->flood_max_unscoped) {
                return ROUTE_LOCAL;
            }
        }
    }
    if (ptype == MC_PT_ADVERT &&
        ((node->flags & NODE_FLAG_FLOOD_ADVERT_SET) != 0u || node->flood_max_advert != 0u)) {
        if (hash_count >= node->flood_max_advert) {
            return ROUTE_LOCAL;
        }
    }

    if ((hash_count + 1u) * hash_size > MC_MAX_PATH_SIZE) {
        g_node_stats.flood_expired++;
        return ROUTE_DROP;
    }

    /* Loop detection (off / minimal / moderate / strict) */
    {
        u8 ld = g_cli_prefs.loop_detect;
        if (ld != 0u) {
            static const u8 k_loop_max[3][4] = {
                { 0u, 4u, 2u, 1u }, /* 1 = minimal */
                { 0u, 2u, 1u, 1u }, /* 2 = moderate */
                { 0u, 1u, 1u, 1u }, /* 3 = strict */
            };
            u32 lim = k_loop_max[(ld <= 3u) ? (ld - 1u) : 2u][hash_size];
            u32 matches = 0u;
            for (u32 k = 0u; k < hash_count; k++) {
                if (memcmp(&pkt->path[k * hash_size], node->pub_key, hash_size) == 0) {
                    matches++;
                    if (matches >= lim) {
                        return ROUTE_DROP;
                    }
                }
            }
        }
    }

    memcpy(&pkt->path[hash_count * hash_size], node->pub_key, hash_size);
    pkt->path_len = (u8)((path_len & 0xC0u) | (hash_count + 1u));
    return ROUTE_FORWARD_FLOOD;
}
