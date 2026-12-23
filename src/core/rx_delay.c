/* RS r291: RadioParams::packet_score, Repeater::calc_rx_delay, Mesh::on_rx_frame.
 * Integer arithmetic for the freestanding ABI (including targets without an FPU). */
#include "mc_rx_delay.h"

#define Q24 (1u << 24)

/* Return (num/den)^exponent in Q24. Caller has made num >= den, after
 * reciprocating bases below one. exponent = numerator/10240, in (0, 0.85].
 * Binary log by repeated squaring (Q30), then binary exp via the set bits. */
static u32 rx_power_q24(u32 num, u32 den, u32 numerator) {
    u32 log_q24 = 0u;
    while (num >= den * 2u) { den *= 2u; log_q24 += Q24; }
    u32 x = mc_udiv64_32(num >> 2, num << 30, den);
    for (u32 bit = Q24 >> 1; bit; bit >>= 1) {
        x = (u32)(mc_u64_mul(x, x) >> 30);
        if (x >= (2u << 30)) { x >>= 1; log_q24 += bit; }
    }
    u64 scaled = mc_u64_mul(log_q24, numerator);
    u32 z = mc_udiv64_32((u32)(scaled >> 32), (u32)scaled, 10240u);
    /* round(2^(2^-i) * 2^24), i = 1..24. */
    static const u32 roots[] = {
        23726566u, 19951585u, 18295684u, 17520007u,
        17144589u, 16959908u, 16868315u, 16822704u,
        16799944u, 16788576u, 16782895u, 16780055u,
        16778636u, 16777926u, 16777571u, 16777393u,
        16777305u, 16777260u, 16777238u, 16777227u,
        16777222u, 16777219u, 16777217u, 16777217u,
    };
    u32 m = Q24;
    for (u32 i = 0; i < 24u; ++i) {
        if (z & ((Q24 >> 1) >> i))
            m = (u32)((mc_u64_mul(m, roots[i]) + (Q24 >> 1)) >> 24);
    }
    return m << (z >> 24);
}

u32 mc_rx_delay_ms(u16 base_x1000, u8 sf, i8 snr_x4, u32 len, u32 air_ms) {
    if (!base_x1000 || base_x1000 == 1000u || !air_ms || !len || len > 255u) return 0u;
    /* score = clamp((snr - floor)/10 * (1 - len/256), 0, 1).
     * With SNR in quarter-dB, the exact score denominator is 40*256. */
    i32 margin = (i32)snr_x4 + 10 * ((i32)(sf > 12u ? 12u : sf) - 4);
    u32 score = sf < 7u || margin <= 0 ? 0u : (u32)margin * (256u - len);
    if (score > 10240u) score = 10240u;
    /* 0.85 * 10240 = 8704. Nonpositive delay goes straight to the router.
     * Bases below 1 can give a *positive* delay on high-scoring frames. */
    u32 power;
    if (base_x1000 > 1000u && score < 8704u)
        power = rx_power_q24(base_x1000, 1000u, 8704u - score);
    else if (base_x1000 < 1000u && score > 8704u)
        power = rx_power_q24(1000u, base_x1000, score - 8704u);
    else
        return 0u;
    u64 ms = mc_u64_mul(power - Q24, air_ms) >> 24;
    if (ms < MC_RX_DELAY_MIN_MS) return 0u;
    return ms > MC_RX_DELAY_MAX_MS ? MC_RX_DELAY_MAX_MS : (u32)ms;
}

bool mc_rx_delay_offer(McRxDelayQueue *q, NodeState *node, const Packet *pkt,
                       u32 wire_len, u32 now_ms, u16 base_x1000) {
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    if (!base_x1000 || (route != MC_ROUTE_FLOOD && route != MC_ROUTE_TRANSPORT_FLOOD))
        return false;
    u32 delay = mc_rx_delay_ms(base_x1000, node->radio.sf, pkt->snr, wire_len,
                               mc_radio_airtime_ms(&node->radio, wire_len));
    if (!delay) return false;
    mc_mesh_note_rx(node, pkt);
    /* Echoes of a packet that already waits here would only fill the queue: keep one copy,
     * the one that is due first */
    u8 hash[MC_MAX_HASH_SIZE], other[MC_MAX_HASH_SIZE];
    mc_mesh_dedup_hash(pkt, hash);
    for (u32 k = 0u; k < q->count; ++k) {
        McRxDelaySlot *s = &q->slots[q->order[k]];
        mc_mesh_dedup_hash(&s->pkt, other);
        if (memcmp(hash, other, 8u) != 0) continue;
        if ((i32)(now_ms + delay - s->due) < 0) {
            memcpy(&s->pkt, pkt, sizeof(*pkt));
            s->wire_len = (u8)wire_len;
            s->due = now_ms + delay;
        }
        return true;
    }
    if (q->count == MC_RX_DELAY_CAP) {
        mc_stats_note_err_event();
        return true; /* never bypass the delay when congested */
    }
    u8 i = 0;
    while (q->slots[i].wire_len) ++i; /* count < CAP guarantees a free slot */
    McRxDelaySlot *slot = &q->slots[i];
    memcpy(&slot->pkt, pkt, sizeof(*pkt));
    slot->wire_len = (u8)wire_len;
    slot->due = now_ms + delay;
    q->order[q->count++] = i;
    return true;
}

u32 mc_rx_delay_take(McRxDelayQueue *q, u32 now_ms, Packet *out) {
    for (u32 i = 0; i < q->count; ++i) {
        McRxDelaySlot *slot = &q->slots[q->order[i]];
        if ((i32)(now_ms - slot->due) < 0) continue;
        u32 len = slot->wire_len;
        memcpy(out, &slot->pkt, sizeof(*out));
        slot->wire_len = 0;
        --q->count;
        memmove(q->order + i, q->order + i + 1, q->count - i);
        return len;
    }
    return 0u;
}

u32 mc_rx_delay_limit_idle(const McRxDelayQueue *q, u32 now_ms, u32 duration) {
    for (u32 i = 0; i < q->count; ++i) {
        i32 left = (i32)(q->slots[q->order[i]].due - now_ms);
        u32 limit = left > 0 ? (u32)left : 1u;
        if (duration > limit) duration = limit;
    }
    return duration;
}
