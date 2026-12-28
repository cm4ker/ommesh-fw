/* ============================================================================
 * MeshCore Freestanding C — Coherent GPS NMEA Parser (FIX #48, v1.19 #3972)
 * Replaces arch/{arm,rv32,xtensa}/proto/gps_nmea.S.
 * ============================================================================ */
#include "mc_core.h"

/* Canonical GpsState is defined in mc_core.h (identical across ARM/RV32/Xtensa). */

static i32 gps_2dig(const u8 *p) {
    u32 d0 = (u32)(p[0] - '0');
    u32 d1 = (u32)(p[1] - '0');
    if (d0 > 9u || d1 > 9u) return -1;
    return (i32)(d0 * 10u + d1);
}

static u32 gps_parse_coord(const u8 *p, u32 len, u32 max_deg, i32 *out_udeg) {
    if (len < 4u) return 0u;
    u32 idx = 0, ipart = 0;
    while (idx < len && p[idx] != '.') {
        u32 d = (u32)(p[idx] - '0');
        if (d > 9u || idx >= 7u) return 0u;
        ipart = ipart * 10u + d;
        idx++;
    }
    u32 frac6 = 0;
    if (idx < len && p[idx] == '.') {
        idx++;
        u32 left = 6u;
        while (idx < len) {
            u32 d = (u32)(p[idx] - '0');
            if (d > 9u) return 0u;
            if (left > 0u) {
                frac6 = frac6 * 10u + d;
                left--;
            }
            idx++;
        }
        while (left > 0u) { frac6 *= 10u; left--; }
    }
    u32 min_int = 0;
    u32 deg = mc_udivmod32(ipart, 100u, &min_int);
    if (deg > max_deg || min_int > 59u) return 0u;
    u32 min_u = min_int * 1000000u + frac6;
    u32 udeg = deg * 1000000u + mc_udiv32(min_u, 60u);
    if (udeg > max_deg * 1000000u) return 0u;
    *out_udeg = (i32)udeg;
    return 1u;
}

static u32 gps_parse_dec(const u8 *p, u32 len, u32 scale, i32 *out) {
    if (len == 0u) return 0u;
    int neg = 0;
    if (p[0] == '-') {
        neg = 1;
        p++;
        len--;
        if (len == 0u) return 0u;
    }
    u32 val = 0, idx = 0, saw = 0;
    while (idx < len && p[idx] != '.') {
        u32 d = (u32)(p[idx] - '0');
        if (d > 9u) return 0u;
        val = val * 10u + d;
        saw = 1u;
        idx++;
    }
    if (idx < len && p[idx] == '.') {
        if (!saw) return 0u;
        idx++;
        while (idx < len) {
            u32 d = (u32)(p[idx] - '0');
            if (d > 9u) return 0u;
            if (scale > 0u) {
                val = val * 10u + d;
                scale--;
            }
            idx++;
        }
    }
    if (!saw) return 0u;
    while (scale > 0u) { val *= 10u; scale--; }
    *out = neg ? -(i32)val : (i32)val;
    return 1u;
}

u32 mc_gps_parse_nmea(GpsState *g, const u8 *line, u32 len, u32 now_ms) {
    if (!g || !line) return 0u;
    while (len > 0u && (line[len - 1u] == '\r' || line[len - 1u] == '\n')) len--;
    if (len < 9u || line[0] != '$') return 0u;
    u32 star = len - 3u;
    if (line[star] != '*') return 0u;

    u8 xsum = 0;
    for (u32 i = 1u; i < star; i++) {
        if (line[i] == '*') return 0u;
        xsum ^= line[i];
    }
    i32 hi = mc_hex_nibble(line[star + 1u]);
    i32 lo = mc_hex_nibble(line[star + 2u]);
    if (hi < 0 || lo < 0 || (u8)((hi << 4) | lo) != xsum) return 0u;

    const u8 *fp[14];
    u32 fl[14];
    memset((void *)fp, 0, sizeof(fp));
    memset(fl, 0, sizeof(fl));

    const u8 *p = line + 1u;
    const u8 *end = line + star;
    u32 nf = 0;
    while (nf < 14u) {
        fp[nf] = p;
        const u8 *s = p;
        while (p < end && *p != ',') p++;
        fl[nf] = (u32)(p - s);
        nf++;
        if (p >= end) break;
        p++;
    }

    if (fl[0] != 5u) return 0u;
    const u8 *id = fp[0];
    int is_rmc = (id[2] == 'R' && id[3] == 'M' && id[4] == 'C');
    int is_gga = (id[2] == 'G' && id[3] == 'G' && id[4] == 'A');
    if (!is_rmc && !is_gga) return 0u;

    if (is_gga) {
        g->fix_at_ms = now_ms;
        g->last_rmc = 0u;
        g->gga_cnt++;
        g->valid = (fl[6] >= 1u && fp[6][0] >= '1' && fp[6][0] <= '5') ? 1u : 0u;

        i32 lat = 0, lon = 0;
        if (gps_parse_coord(fp[2], fl[2], 90u, &lat) && gps_parse_coord(fp[4], fl[4], 180u, &lon)) {
            if (fl[3] == 1u && fp[3][0] == 'S') lat = -lat;
            if (fl[5] == 1u && fp[5][0] == 'W') lon = -lon;
            g->lat_udeg = lat;
            g->lon_udeg = lon;
        }
        i32 sats = 0;
        if (gps_parse_dec(fp[7], fl[7], 0u, &sats)) {
            if (sats < 0) sats = 0;
            if (sats > 255) sats = 255;
            g->sats = (u8)sats;
        }
        i32 alt = 0;
        if (gps_parse_dec(fp[9], fl[9], 3u, &alt)) {
            g->alt_mm = alt;
        }
        if (g->has_utc && (now_ms - g->rmc_at_ms) >= GPS_FRESH_MS) {
            g->has_utc = 0u;
            g->utc_sec = 0u;
        }
        return 1u;
    }

    /* $xxRMC */
    g->fix_at_ms = now_ms;
    g->last_rmc = 1u;
    g->rmc_cnt++;
    u32 valid = (fl[2] == 1u && fp[2][0] == 'A') ? 1u : 0u;
    g->valid = (u8)valid;

    i32 lat = 0, lon = 0;
    if (gps_parse_coord(fp[3], fl[3], 90u, &lat) && gps_parse_coord(fp[5], fl[5], 180u, &lon)) {
        if (fl[4] == 1u && fp[4][0] == 'S') lat = -lat;
        if (fl[6] == 1u && fp[6][0] == 'W') lon = -lon;
        g->lat_udeg = lat;
        g->lon_udeg = lon;
    }

    int utc_ok = 0;
    u32 epoch = 0u;
    if (valid && fl[1] >= 6u && fl[9] == 6u) {
        int frac_ok = 1;
        if (fl[1] > 6u) {
            if (fl[1] < 8u || fp[1][6] != '.') frac_ok = 0;
            else {
                for (u32 i = 7u; i < fl[1]; i++) {
                    if (fp[1][i] < '0' || fp[1][i] > '9') { frac_ok = 0; break; }
                }
            }
        }
        if (frac_ok) {
            i32 hh  = gps_2dig(fp[1] + 0u);
            i32 mm  = gps_2dig(fp[1] + 2u);
            i32 ss  = gps_2dig(fp[1] + 4u);
            i32 dd  = gps_2dig(fp[9] + 0u);
            i32 mon = gps_2dig(fp[9] + 2u);
            i32 yy  = gps_2dig(fp[9] + 4u);
            /* v1.19 (#3972): reject GPS dates before 2020 (yy < 20) & leap second 60 */
            if (hh >= 0 && hh <= 23 && mm >= 0 && mm <= 59 && ss >= 0 && ss <= 59 &&
                dd >= 1 && dd <= 31 && mon >= 1 && mon <= 12 && yy >= 20 && yy <= 99) {
                epoch = mc_ymd_to_epoch((u32)yy, (u32)mon, (u32)dd, (u32)hh, (u32)mm, (u32)ss);
                if (epoch != 0u) utc_ok = 1;
            }
        }
    }

    if (utc_ok) {
        g->utc_sec   = epoch;
        g->has_utc   = 1u;
        g->rmc_at_ms = now_ms;
    } else {
        g->has_utc = 0u;
        g->utc_sec = 0u;
    }
    return 1u;
}


/* GpsGuard (upstream e4f89eb9): only accept a GPS UTC that is sane in absolute
 * terms and, once the local clock is trusted, plausible relative to it. Protects
 * RTC/signed telemetry from GPS rollover, cold-start garbage and spoofed dates. */
u32 mc_gps_utc_guard(u32 utc, u32 rtc_now, u32 clock_state) {
    if (utc < 1577836800u || utc > 4102444800u) return 0u; /* 2020-01-01 .. 2100-01-01 */
    if (clock_state == TIME_CLOCK_TRUSTED) {
        u32 diff = (utc >= rtc_now) ? (utc - rtc_now) : (rtc_now - utc);
        if (diff > 259200u) return 0u; /* +-3 days around the trusted clock */
    }
    return 1u;
}

u32 mc_gps_get_fresh_utc(const GpsState *g, u32 now_ms) {
    if (!g || !g->has_utc) return 0u;
    if ((now_ms - g->rmc_at_ms) >= GPS_FRESH_MS) return 0u;
    return g->utc_sec;
}

/* Consume fresh RMC UTC at most once per RMC sample (B3: prevents re-applying the
 * same second across multiple 1 Hz ticks and artificially extending clock trust). */
u32 mc_gps_consume_fresh_utc(const GpsState *g, u32 now_ms, u32 *last_rmc_cnt) {
    if (!g || !last_rmc_cnt) return 0u;
    if (g->rmc_cnt == *last_rmc_cnt) return 0u;
    u32 utc = mc_gps_get_fresh_utc(g, now_ms);
    if (utc == 0u) return 0u;
    *last_rmc_cnt = g->rmc_cnt;
    return utc;
}
