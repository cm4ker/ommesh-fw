/* ============================================================================
 * MeshCore Core — Pure Integer LoRa Airtime & Dynamic Coding Rate
 * Matches meshcore::radio::RadioParams::{est_airtime_ms, dynamic_cr}.
 * ============================================================================ */
#include "mc_core.h"

static inline u32 clamp_u32(u32 v, u32 lo, u32 hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

u32 mc_radio_airtime_ms(const RadioParams *cfg, u32 pkt_len) {
    if (!cfg || cfg->bw_hz == 0u) {
        return 0u;
    }

    u32 bw_hz = cfg->bw_hz;
    u32 sf = clamp_u32(cfg->sf, 5u, 12u);
    u32 cr = clamp_u32(cfg->cr, 5u, 8u);
    u32 preamble = cfg->preamble_len;
    if (preamble == 0u) {
        preamble = (sf <= 8u) ? 32u : 16u;
    }

    /* LDRO: symbol_ms >= 16.0  <=>  (1000 << sf) >= 16 * bw_hz */
    u32 ldro = ((1000u << sf) >= (bw_hz << 4)) ? 1u : 0u;

    /* sf_divisor = 4 * (sf - 2 * ldro) */
    u32 sf_div = (sf - (ldro << 1)) << 2;

    /* bit_count = max(0, 8 * pkt_len + 36 - 4 * sf) */
    i32 bits_i = (i32)(pkt_len << 3) + 36 - (i32)(sf << 2);
    u32 bit_count = (bits_i > 0) ? (u32)bits_i : 0u;

    /* pre_coded = ceil(bit_count / sf_div) */
    u32 pre_coded = mc_udiv32(bit_count + sf_div - 1u, sf_div);

    /* n_sym_x4 = 4 * preamble + 4 * pre_coded * cr + (sf <= 6 ? 25 : 49) */
    u32 n_sym_x4 = ((preamble + pre_coded * cr) << 2) + ((sf <= 6u) ? 25u : 49u);

    /* 64-bit numerator: ((n_sym_x4 * 250) << sf) / bw_hz */
    u32 val = n_sym_x4 * 250u;
    u32 hi = val >> (32u - sf);
    u32 lo = val << sf;
    return mc_udiv64_32(hi, lo, bw_hz);
}

u8 mc_radio_dynamic_cr(const RadioParams *cfg, i8 snr_x4) {
    if (!cfg) {
        return 5u;
    }

    u32 sf = clamp_u32(cfg->sf, 5u, 12u);
    u32 cr = clamp_u32(cfg->cr, 5u, 8u);

    /* floor_x4 = -10 * (sf - 4)  =>  margin_x4 = snr_x4 + 10 * (sf - 4) */
    i32 margin_x4 = (i32)snr_x4 + (i32)((sf - 4u) * 10u);

    if (margin_x4 >= 60) {
        return 5u;  /* >= +15.0 dB margin -> CR 4/5 */
    }
    if (margin_x4 < 28) {
        return 8u;  /* < +7.0 dB margin   -> CR 4/8 */
    }
    return (u8)cr;
}

/* Supported LoRa bandwidth table per radio chip (Hz) */
#if defined(ARCH_RV32)
/* LR2021 supported LoRa bandwidths within 7..500 kHz */
static const u32 k_radio_bws[] = {
    31250u, 41670u, 62500u, 83340u, 101563u,
    125000u, 203125u, 250000u, 406250u, 500000u
};
#else
/* SX1262 supported LoRa bandwidths */
static const u32 k_radio_bws[] = {
    7812u, 10417u, 15625u, 20833u, 31250u,
    41667u, 62500u, 125000u, 250000u, 500000u
};
#endif

#define RADIO_BW_COUNT ((u32)(sizeof(k_radio_bws) / sizeof(k_radio_bws[0])))

u32 mc_radio_match_bw_hz(u32 bw_hz) {
    u32 best_hz = 0u;
    u32 best_diff = 251u; /* +/- 250 Hz accepts shorthand (7.8, 10.4, 15.6, 20.8, 31.2, 41.7, 62.5) */
    for (u32 i = 0u; i < RADIO_BW_COUNT; i++) {
        u32 hz = k_radio_bws[i];
        u32 diff = (hz >= bw_hz) ? (hz - bw_hz) : (bw_hz - hz);
        if (diff < best_diff) {
            best_diff = diff;
            best_hz = hz;
        }
    }
    return best_hz;
}

u32 mc_radio_snap_bw_hz(u32 bw_hz) {
#if defined(ARCH_RV32)
    u32 best_hz = 62500u;
    u32 best_diff = 0xFFFFFFFFu;
    for (u32 i = 0u; i < RADIO_BW_COUNT; i++) {
        u32 hz = k_radio_bws[i];
        u32 diff = (hz >= bw_hz) ? (hz - bw_hz) : (bw_hz - hz);
        if (diff < best_diff) {
            best_diff = diff;
            best_hz = hz;
        }
    }
    return best_hz;
#else
    if      (bw_hz <= 9000u)   return 7812u;
    else if (bw_hz <= 13000u)  return 10417u;
    else if (bw_hz <= 18000u)  return 15625u;
    else if (bw_hz <= 26000u)  return 20833u;
    else if (bw_hz <= 36000u)  return 31250u;
    else if (bw_hz <= 52000u)  return 41667u;
    else if (bw_hz <= 93750u)  return 62500u;
    else if (bw_hz <= 187500u) return 125000u;
    else if (bw_hz <= 375000u) return 250000u;
    else                       return 500000u;
#endif
}

/* Upstream MeshCore BaseChatMesh / MyMesh ACK timeout estimation (pure integer):
 *   Flood:  500 + airtime * 16
 *   Direct: 500 + (airtime * 6 + 250) * (hops + 1) */
u32 mc_radio_est_timeout_ms(const RadioParams *cfg, const Packet *pkt) {
    if (!cfg || !pkt) return 5000u;
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u32 has_tc = (route == MC_ROUTE_TRANSPORT_FLOOD || route == MC_ROUTE_TRANSPORT_DIRECT) ? 4u : 0u;
    u32 hcnt = pkt->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 hsz  = ((u32)(pkt->path_len >> 6) & 3u) + 1u;
    u32 raw_len = 2u + has_tc + (hcnt * hsz) + (u32)pkt->payload_len;
    u32 air = mc_radio_airtime_ms(cfg, raw_len);
    if (air == 0u) air = 100u;

    if (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) {
        return 500u + (air << 4);
    }
    u32 hops = hcnt;
    if (ptype == MC_PT_TRACE && pkt->payload_len >= 9u) {
        u32 psz = pkt->payload[8] & 3u;
        hops = ((u32)pkt->payload_len - 9u) >> psz;
    }
    return 500u + ((air * 6u + 250u) * (hops + 1u));
}

/* ----------------------------------------------------------------------------
 * Software LBT hooks. Weak defaults keep QEMU/unit builds linkable; the radio
 * drivers provide strong definitions (SX1262 on ARM/Xtensa, LR2021 on RV32).
 * ------------------------------------------------------------------------- */
__attribute__((weak)) u32 mc_radio_is_receiving(void) { return 0u; }
__attribute__((weak)) i32 mc_radio_rssi_inst(void) { return 0; }

u32 mc_radio_lbt_busy(u32 int_thresh) {
    if (mc_radio_is_receiving() != 0u) return 1u;
    if (int_thresh == 0u) return 0u;
    i32 rssi = mc_radio_rssi_inst();
    if (rssi >= 0) return 0u; /* no RSSI sample; IRQ guard already passed */
    i32 nf   = (i32)mc_stats_get_noise_floor();
    return (rssi > nf + (i32)int_thresh) ? 1u : 0u;
}
