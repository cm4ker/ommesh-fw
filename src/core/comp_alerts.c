/* Local companion notifications. No heap, blocking delays or per-message flash writes. */
#include "mc_alerts.h"
#include "mc_comp.h"
#ifdef MC_ALERT_FEATURE

/* Config: LED, tone (off/single/bridge), pattern, local start/end minutes LE.
 * Both times 0xffff disables quiet hours. One, two or three 100ms pulses.
 * Opt-in: until configured, receiving an ordinary DM does nothing. */
u8 mc_alert_config[MC_ALERT_CFG_LEN] = {0, 0, 0, 255, 255, 255, 255};
static u8 native_store, committed, pending, tx_led, alert_led;
u16 mc_alert_repeat_minutes = 15u;
static u8 repeat_saved, repeat_armed, repeat_playing;
static u32 repeat_at;
static struct {
    u32 start;
    u32 tiny_at; /* independent timestamp when external LED is still playing */
#if !MC_ALERT_HW_SEQ
    u8 tiny_phase;
#endif
    u8 led, tone, count, last_edge;
} seq;

static int valid(const u8 *p) {
    u16 from = mc_rd_le16(p + 3), to = mc_rd_le16(p + 5);
    if (p[0] > MC_ALERT_MAX_LAYOUT || p[1] > 2u || p[2] > 2u) return 0;
    if (p[1] && !(mc_alert_outputs() & (1u << p[1]))) return 0;
    return (from == 0xffffu && to == 0xffffu) || (from < 1440u && to < 1440u && from != to);
}

void mc_alert_store_native(u8 yes) {
    native_store = yes; committed = pending = 0u;
    repeat_saved = repeat_armed = 0u;
    mc_alert_repeat_minutes = 15u;
}
u32 mc_alert_store_is_pending(void) { return (pending && native_store) ? 1u : 0u; }
u32 mc_alert_store_take_pending(void) { u8 v = pending; pending = 0u; return v; }
u32 mc_alert_store_enabled(void) { return native_store; }
void mc_alert_store_committed(void) {
    committed = native_store; pending = 0u;
    repeat_saved = native_store;
}
#ifdef MC_ALERT_EXT_LED
static void load_layout(const char *hex, u8 layout) {
#else
void mc_alert_store_load(const char *hex) {
#endif
    if (!native_store) return;
    u8 p[MC_ALERT_CFG_LEN];
    for (u32 i = 0u; i < MC_ALERT_CFG_LEN; ++i) {
        i32 h = mc_hex_nibble((u8)*hex++);
        if (h < 0) return;
        i32 l = mc_hex_nibble((u8)*hex++);
        if (l < 0) return;
        p[i] = (u8)((h << 4) | l);
    }
#ifdef MC_ALERT_EXT_LED
    if (p[0] > layout) return; /* Never interpret an out-of-range v1 row as external. */
#endif
    if (*hex == 0 && valid(p)) {
        memcpy(mc_alert_config, p, sizeof(p));
        committed = native_store;
    }
}

#ifdef MC_ALERT_EXT_LED
void mc_alert_store_load(const char *hex) { load_layout(hex, 1u); }
void mc_alert_store_load_v2(const char *hex) { load_layout(hex, 2u); }
static u8 ext_led;
#endif

void mc_alert_set_tx_led(u32 on) {
    tx_led = (u8)(on != 0u);
    mc_alert_board_led(tx_led | alert_led);
}
static void alert_light(u8 on) {
#ifdef MC_ALERT_EXT_LED
    if (seq.led == 2u) {
        if (on && !mc_alert_board_light_allowed()) on = 0u;
        if (ext_led != on) { ext_led = on; mc_alert_board_ext_led(on); }
        return; /* Do not write the ordinary board/TX LED for an external signal. */
    }
#endif
    if (alert_led != on) {
        alert_led = on;
        mc_alert_board_led(tx_led | on);
    }
}

void mc_alert_silence(void) {
    repeat_playing = 0u;
    if (seq.count) {
        if (seq.tone) mc_alert_board_tone(0u, 0u);
        alert_light(0u);
        seq.count = 0u;
    }
}

#if !MC_ALERT_HW_SEQ
/* Software-sequenced Tiny motif (55 ms @ 3000 Hz, 45 ms gap, 75 ms @ 3367 Hz)
 * for ESP32-S3 and ESP32-C6 LEDC hardware PWM. */
static void sw_tiny_tick(u32 now) {
    if (!seq.tone || seq.count != 1u) return;
    u32 ran = now - seq.tiny_at;
    u8 phase = (ran < 55u) ? 0u : (ran < 100u) ? 1u : (ran < 175u) ? 2u : 3u;
    if (phase == seq.tiny_phase) return;
    seq.tiny_phase = phase;
    if (phase == 0u)      mc_alert_board_freq(seq.tone, 3000u);
    else if (phase == 2u) mc_alert_board_freq(seq.tone, 3367u);
    else                  mc_alert_board_tone(0u, 0u);
}

static u32 sw_tiny_wait(u32 now) {
    if (!seq.tone || seq.count != 1u) return 0u;
    u32 ran = now - seq.tiny_at;
    if (ran < 55u)  return 55u - ran;
    if (ran < 100u) return 100u - ran;
    if (ran < 175u) return 175u - ran;
    return 0u;
}
#endif

#ifdef MC_ALERT_EXT_LED
static u32 ext_tiny_left(u32 now) {
    u32 ran = now - seq.tiny_at;
    return seq.tone && seq.count == 1u && ran < 175u ? 175u - ran : 0u;
}
#if MC_ALERT_HW_SEQ
/* PWM2 sets the three fixed 500ms slots. Wait only for cleanup, never
 * for the physical LED edges. The 2s bound is for a failed peripheral. */
#define EXT_DONE_MS 1502u
#define EXT_FAILSAFE_MS 2000u
static void ext_tick(u32 elapsed) {
    u32 tone_end = seq.tone && seq.count > 1u ? (2u * seq.count - 1u) * 100u : 0u;
    if (ext_led && (elapsed >= EXT_FAILSAFE_MS || mc_alert_board_ext_stopped())) alert_light(0u);
    if (!ext_led && !ext_tiny_left(seq.start + elapsed) && elapsed >= tone_end) {
        mc_alert_silence();
        return;
    }
    if (!seq.tone || seq.count == 1u) return; /* Tiny also runs independently of CPU. */
    u8 edge = elapsed >= tone_end ? 255u : (u8)mc_udiv32(elapsed, 100u);
    if (edge == seq.last_edge) return;
    seq.last_edge = edge;
    u8 tone = edge == 255u || (edge & 1u) ? 0u : seq.tone;
    mc_alert_board_tone(tone, tone ? 100u - mc_umod32(elapsed, 100u) : 0u);
}

static u32 ext_wait(u32 elapsed) {
    u32 led = 0u;
    if (ext_led) {
        if (mc_alert_board_ext_stopped() || elapsed >= EXT_FAILSAFE_MS) return 1u;
        led = elapsed < EXT_DONE_MS ? EXT_DONE_MS - elapsed : 10u;
        if (led > EXT_FAILSAFE_MS - elapsed) led = EXT_FAILSAFE_MS - elapsed;
    }
    if (!seq.tone) return led ? led : 1u;
    u32 wait = 0u;
    if (seq.count == 1u) {
        wait = ext_tiny_left(seq.start + elapsed);
    } else {
        u32 limit = (2u * seq.count - 1u) * 100u;
        u8 edge = elapsed >= limit ? 255u : (u8)mc_udiv32(elapsed, 100u);
        if (edge != seq.last_edge) return 1u;
        if (edge != 255u) wait = 100u - mc_umod32(elapsed, 100u);
    }
    if (!led) return wait ? wait : 1u;
    return !wait || led < wait ? led : wait;
}
#else /* !MC_ALERT_HW_SEQ: software-timed 500/500/500 ms external LED + LEDC tone */
static void ext_tick(u32 elapsed) {
    u32 now = seq.start + elapsed;
    u32 tone_end = seq.tone && seq.count > 1u ? (2u * seq.count - 1u) * 100u : 0u;
    u8 led_on = (u8)((elapsed < 500u) || (elapsed >= 1000u && elapsed < 1500u));
    alert_light(led_on);
    if (seq.tone && seq.count == 1u) sw_tiny_tick(now);
    if (elapsed >= 1500u && !ext_tiny_left(now) && elapsed >= tone_end) {
        mc_alert_silence();
        return;
    }
    if (!seq.tone || seq.count == 1u) return;
    u8 edge = elapsed >= tone_end ? 255u : (u8)mc_udiv32(elapsed, 100u);
    if (edge == seq.last_edge) return;
    seq.last_edge = edge;
    u8 tone = edge == 255u || (edge & 1u) ? 0u : seq.tone;
    mc_alert_board_tone(tone, tone ? 100u - mc_umod32(elapsed, 100u) : 0u);
}

static u32 ext_wait(u32 elapsed) {
    u32 led = (elapsed < 500u) ? (500u - elapsed)
            : (elapsed < 1000u) ? (1000u - elapsed)
            : (elapsed < 1500u) ? (1500u - elapsed) : 0u;
    if (!seq.tone) return led ? led : 1u;
    u32 wait = 0u;
    if (seq.count == 1u) {
        wait = sw_tiny_wait(seq.start + elapsed);
    } else {
        u32 limit = (2u * seq.count - 1u) * 100u;
        u8 edge = elapsed >= limit ? 255u : (u8)mc_udiv32(elapsed, 100u);
        if (edge != seq.last_edge) return 1u;
        if (edge != 255u) wait = 100u - mc_umod32(elapsed, 100u);
    }
    if (!led) return wait ? wait : 1u;
    return !wait || led < wait ? led : wait;
}
#endif
#endif /* MC_ALERT_EXT_LED */

void mc_alert_tick(u32 now) {
    if (!seq.count) return;
#ifdef MC_ALERT_EXT_LED
    if (ext_led && !mc_alert_board_light_allowed()) alert_light(0u);
#endif
    u32 elapsed = now - seq.start; /* unsigned: milliseconds wrap */
#ifdef MC_ALERT_EXT_LED
    if (seq.led == 2u) { ext_tick(elapsed); return; }
#endif
    if (seq.count == 1u && seq.tone) {
#if !MC_ALERT_HW_SEQ
        sw_tiny_tick(now);
#endif
        if (elapsed >= 175u) { mc_alert_silence(); return; }
        alert_light((u8)(seq.led && elapsed < 100u));
        return;
    }
    if (elapsed >= (2u * seq.count - 1u) * 100u) { mc_alert_silence(); return; }
    u8 edge = (u8)mc_udiv32(elapsed, 100u);
    if (edge == seq.last_edge) return;
    seq.last_edge = edge;
    u8 on = (u8)((edge & 1u) == 0u);
    alert_light((u8)(seq.led && on));
    if (seq.tone) mc_alert_board_tone(on ? seq.tone : 0u, 100u - mc_umod32(elapsed, 100u));
}

u32 mc_alert_wait(u32 now) {
    if (!seq.count) return 0u;
    u32 elapsed = now - seq.start;
#ifdef MC_ALERT_EXT_LED
    if (seq.led == 2u) return ext_wait(elapsed);
#endif
    if (seq.count == 1u && seq.tone) {
        if (elapsed >= 175u) return 1u;
#if !MC_ALERT_HW_SEQ
        u32 tw = sw_tiny_wait(now);
        u32 lw = (seq.led && elapsed < 100u) ? (100u - elapsed) : (175u - elapsed);
        return (tw && tw < lw) ? tw : lw;
#else
        return seq.led && elapsed < 100u ? 100u - elapsed : 175u - elapsed;
#endif
    }
    if (elapsed >= (2u * seq.count - 1u) * 100u || mc_udiv32(elapsed, 100u) != seq.last_edge) return 1u;
    return 100u - mc_umod32(elapsed, 100u);
}

/* The existing ARM post-RX ACK hold is 200ms, longer than the entire motif.
 * Keep that original deadline and only split the pre-existing wait at alert
 * boundaries. No new stall or wake is added to the normal RX/idle path. */
void mc_alert_rx_dwell(u32 budget_ms, void (*delay_ms)(u32)) {
    if (!seq.count || (seq.led != 2u && (seq.count != 1u || !seq.tone))) {
        delay_ms(budget_ms); return;
    }
    u32 now = mc_alert_board_now(), end = now + budget_ms;
    for (;;) {
        mc_alert_tick(now);
        u32 remain = end - now;
        if ((i32)remain <= 0) return;
        u32 step = mc_alert_wait(now);
        if (!step || step >= remain) {
            delay_ms(remain);
            mc_alert_tick(mc_alert_board_now());
            return;
        }
        delay_ms(step);
        u32 next = mc_alert_board_now();
        /* Preserve the HAL's own bounded behavior with a failed/stalled RTC. */
        if (next == now) { mc_alert_silence(); delay_ms(remain - step); return; }
        now = next;
    }
}

static void start(u32 now, const u8 *p, u8 allow_tone) {
    mc_alert_silence();
    if (!p[0] && (!allow_tone || !p[1])) return;
    /* Decryption, routing or a previous USB call can predate the loop snapshot.
     * Timestamp the actual onset instead of losing later notes to that work. */
    if (p[0] == 2u || (allow_tone && p[1] && p[2] == 0u)) now = mc_alert_board_now();
    seq.start = now; seq.led = p[0]; seq.tone = allow_tone ? p[1] : 0u;
    seq.count = (u8)(1u + p[2]); seq.last_edge = 255u;
    seq.tiny_at = now;
#if !MC_ALERT_HW_SEQ
    seq.tiny_phase = 255u;
#else
    if (seq.tone && seq.count == 1u) mc_alert_board_tiny_start(seq.tone);
#endif
#ifdef MC_ALERT_EXT_LED
    if (seq.led == 2u) alert_light(1u);
#endif
    mc_alert_tick(now);
}

static u8 sound_allowed(const NodeState *node, const u8 *p) {
    u8 sound = 1u;
    u32 from = mc_rd_le16(p + 3), to = mc_rd_le16(p + 5);
    if (p[1] && from != 0xffffu) {
        sound = 0u;
        u32 (*clock_state)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
        u32 state = clock_state ? clock_state() : TIME_CLOCK_UNKNOWN;
        if (state == TIME_CLOCK_APPROX || state == TIME_CLOCK_TRUSTED) {
            /* Reduce UTC first so signed offset works at either end of u32 time. */
            i32 local = (i32)mc_umod32(node->rtc_sec, 86400u) + ((i32)node->tz_quarter_hrs * 900);
            if (local < 0) local += 86400;
            if (local >= 86400) local -= 86400;
            u32 m = mc_udiv32((u32)local, 60u);
            sound = (u8)!(from < to ? (m >= from && m < to) : (m >= from || m < to));
        }
    }
    return sound;
}

static void alert_message(const NodeState *node, u8 sound) {
    const u8 *p = mc_alert_config;
    if (!p[0] && !p[1]) return;
    sound = (u8)(sound && sound_allowed(node, p));
    /* A real arriving message has priority over the sound-only reminder. */
    if (repeat_playing) mc_alert_silence();
    if (seq.count) {
#ifdef MC_ALERT_EXT_LED
        /* A long double flash must not create a new 1.5-second mute.
         * Coalesce only while a Tiny motif is already playing. Do not
         * restart the external LED sequence or alter either 500 ms pulse. */
        if (seq.led == 2u && seq.count == 1u && p[1] && p[2] == 0u && sound) {
            u32 now = mc_alert_board_now();
            if (!ext_tiny_left(now)) {
                seq.tiny_at = now;
                seq.tone = p[1];
#if MC_ALERT_HW_SEQ
                mc_alert_board_tiny_start(seq.tone);
#else
                seq.tiny_phase = 255u;
                sw_tiny_tick(now);
#endif
            }
        }
#endif
        return;
    }
    start(node->uptime_ms, p, sound);
}

void mc_alert_dm(const NodeState *node) { alert_message(node, 1u); }

static u8 focus_key[32], focus_active;
static u32 focus_deadline;
void mc_alert_clear_focus(void) { focus_active = 0u; }
u32 mc_alert_focus_command(const NodeState *node, const u8 *in, u32 len, u8 *out, u32 cap) {
    if (cap < 2u) return 0u;
    if (len != 2u && len != 34u) {
        out[0] = RESP_CODE_ERR; out[1] = 6u; return 2u;
    }
    focus_active = (len == 34u);
    if (focus_active) {
        memcpy(focus_key, in + 2u, sizeof(focus_key));
        focus_deadline = node->uptime_ms + 12000u;
    }
    out[0] = MCEP_OPCODE; out[1] = MCEP_SUB_ALERT_FOCUS;
    return 2u;
}

u32 mc_alert_for_peer(const NodeState *node, const u8 *key) {
    if (focus_active && (i32)(node->uptime_ms - focus_deadline) >= 0) mc_alert_clear_focus();
    u8 sound = (u8)!(focus_active && !memcmp(focus_key, key, sizeof(focus_key)));
    alert_message(node, sound);
    return sound;
}

static u32 mention_boundary(u8 c) {
    return c == ' ' || c == '\n' || c == '\r' || c == '\t' || c == ':' ||
           c == ',' || c == '!' || c == '?' || c == '(' || c == ')' || c == ';';
}

/* Bounded UTF-8 needed only to separate the protocol's one-emoji
 * reaction forms from actual addressed text. Unknown clusters are not muted. */
static u32 reaction_cp(const u8 *p, u32 len, u32 *used) {
    u32 a = p[0], k = 1u, min = 0u;
    if (a >= 0x80u) {
        if (a >= 0xc2u && a <= 0xdfu) { k = 2u; a &= 0x1fu; min = 0x80u; }
        else if (a >= 0xe0u && a <= 0xefu) { k = 3u; a &= 0x0fu; min = 0x800u; }
        else if (a >= 0xf0u && a <= 0xf4u) { k = 4u; a &= 0x07u; min = 0x10000u; }
        else return 0u;
        if (k > len) return 0u;
        for (u32 j = 1u; j < k; ++j) {
            if ((p[j] & 0xc0u) != 0x80u) return 0u;
            a = (a << 6) | (p[j] & 0x3fu);
        }
        if (a < min || a > 0x10ffffu || (a >= 0xd800u && a <= 0xdfffu)) return 0u;
    }
    *used = k;
    return a;
}

static u32 reaction_pictographic(u32 c) {
    return (c >= 0x1f300u && c <= 0x1faffu) || (c >= 0x2600u && c <= 0x27bfu);
}

static u32 reaction_emoji(const u8 *p, u32 len) {
    u32 k, first = reaction_cp(p, len, &k);
    if (!first) return 0u;
    u32 pos = k, count = 1u, emoji = first >= 0x2000u, pictographic = reaction_pictographic(first);
    u32 regional = first >= 0x1f1e6u && first <= 0x1f1ffu;
    while (pos < len && count < 32u) {
        u32 c = reaction_cp(p + pos, len - pos, &k);
        if (!c) return 0u;
        pos += k;
        ++count;
        if (c == 0xfe0fu || c == 0x20e3u) { emoji = 1u; continue; }
        if (c == 0xfe0eu || (c >= 0x0300u && c <= 0x036fu) ||
            (c >= 0x1f3fbu && c <= 0x1f3ffu) || (c >= 0xe0020u && c <= 0xe007fu)) continue;
        if (regional && count == 2u && c >= 0x1f1e6u && c <= 0x1f1ffu) continue;
        if (c != 0x200du || !pictographic || pos == len || count == 32u) return 0u;
        c = reaction_cp(p + pos, len - pos, &k);
        if (!reaction_pictographic(c)) return 0u;
        pos += k;
        ++count;
    }
    return emoji && pos == len;
}

/* MeshCore One uses either @[Name]emoji or emoji@[Name], followed by a
 * single LF and exactly eight Crockford characters. Match the exact addressed
 * tag already found by the group parser; do not mute a prose message ending in a hash. */
static u32 addressed_text_reaction(const u8 *p, u32 len, u32 at, u32 name_len) {
    u32 tag_end = at + name_len + 3u;
    if (len <= tag_end || len < 10u || p[len - 9u] != '\n') return 0u;
    u32 line_end = len - 9u;
    if (tag_end > line_end) return 0u;
    for (u32 i = at + 2u; i + 1u < tag_end; ++i) if (p[i] == ']') return 0u;
    for (u32 i = line_end + 1u; i < len; ++i) {
        u32 c = p[i];
        if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z' && c != 'U'))) return 0u;
    }
    if (!at && tag_end < line_end) return reaction_emoji(p + tag_end, line_end - tag_end);
    if (at && tag_end == line_end) return reaction_emoji(p, at);
    return 0u;
}

/* Skip UTF-8 variation selectors U+FE0E (VS15) and U+FE0F (VS16), which clients
 * often add or strip around emoji or invisible glyphs when inserting mentions. */
static u32 skip_vs(const u8 *p, u32 len, u32 pos) {
    while (pos + 3u <= len && p[pos] == 0xefu && p[pos + 1u] == 0xb8u &&
           (p[pos + 2u] == 0x8eu || p[pos + 2u] == 0x8fu)) {
        pos += 3u;
    }
    return pos;
}

static u32 mention_name_eq(const u8 *cand, u32 clen, const u8 *name, u32 nlen) {
    u32 ci = 0u, ni = 0u, matched_any = 0u;
    for (;;) {
        ci = skip_vs(cand, clen, ci);
        ni = skip_vs(name, nlen, ni);
        if (ci == clen && ni == nlen) {
            return matched_any || (clen == nlen && memcmp(cand, name, nlen) == 0);
        }
        if (ci == clen || ni == nlen || cand[ci] != name[ni]) return 0u;
        ++ci;
        ++ni;
        matched_any = 1u;
    }
}

static u32 mention_bare_match(const u8 *s, u32 slen, const u8 *name, u32 nlen) {
    u32 si = 0u, ni = 0u, matched_any = 0u;
    for (;;) {
        si = skip_vs(s, slen, si);
        ni = skip_vs(name, nlen, ni);
        if (ni == nlen) {
            if (!matched_any) {
                if (slen < nlen || memcmp(s, name, nlen) != 0) return 0u;
                si = nlen;
            }
            return si == slen || mention_boundary(s[si]) ||
                   (s[si] == '.' && (si + 1u == slen || mention_boundary(s[si + 1u])));
        }
        if (si == slen || s[si] != name[ni]) return 0u;
        ++si;
        ++ni;
        matched_any = 1u;
    }
}

/* Scan only admitted text, without the standard channel sender prefix.
 * Accept Ommesh's @[name] and a bounded plain @name used by bots. */
u32 mc_alert_group(const NodeState *node, const u8 *body, u32 len, u32 channel) {
    u32 start = 0u, end = 0u;
    while (end < sizeof(node->node_name) && node->node_name[end]) ++end;
    while (end > start && node->node_name[end-1u] == ' ') --end;
    while (start < end && node->node_name[start] == ' ') ++start;
    u32 n = end - start;
    if (!n || len < 2u) return 0u;
    const u8 *name = node->node_name + start;
    u32 sender_prefix = 0u;
    if (channel) {
        for (u32 j = 0; j < len && j <= 40u && j + 1u < len; ++j) {
            if (body[j] != ':' || body[j + 1u] != ' ') continue;
            if (j) { body += j + 2u; len -= j + 2u; sender_prefix = 1u; }
            break;
        }
    }
    for (u32 i = 0; i + 1u < len; ++i) {
        if (body[i] != '@') continue;
        if (i + 2u < len && body[i + 1u] == '[') {
            u32 close = i + 2u;
            while (close < len && close - (i + 2u) <= 48u &&
                   body[close] != ']' && body[close] != '\n' && body[close] != '\r') {
                ++close;
            }
            if (close < len && body[close] == ']' &&
                mention_name_eq(body + i + 2u, close - (i + 2u), name, n)) {
                u32 mlen = close - (i + 2u);
                if (sender_prefix && addressed_text_reaction(body, len, i, mlen)) return 0u;
                alert_message(node, 1u);
                return 1u;
            }
        }
        if ((!i || mention_boundary(body[i - 1u])) &&
            mention_bare_match(body + i + 1u, len - (i + 1u), name, n)) {
            alert_message(node, 1u);
            return 1u;
        }
    }
    return 0u;
}

void mc_alert_load_repeat(const char *hex) {
    if (!native_store) return;
    u8 b[2];
    for (u32 i = 0u; i < 2u; ++i) {
        i32 h = mc_hex_nibble((u8)*hex++);
        if (h < 0) return;
        i32 l = mc_hex_nibble((u8)*hex++);
        if (l < 0) return;
        b[i] = (u8)((h << 4) | l);
    }
    u16 v = mc_rd_le16(b);
    if (!*hex && v <= MC_ALERT_REPEAT_MAX_MINUTES) {
        mc_alert_repeat_minutes = v;
        repeat_saved = 1u;
    }
}

void mc_alert_repeat_tick(const NodeState *node, u32 connected) {
    if (connected || !mc_alert_repeat_minutes || !mc_alert_config[1] || !mc_alert_queue_waiting()) {
        if (repeat_playing) mc_alert_silence();
        repeat_armed = 0u;
        return;
    }
    u32 delay = 60000u * mc_alert_repeat_minutes;
    if (!repeat_armed) { repeat_at = node->uptime_ms + delay; repeat_armed = 1u; return; }
    if ((i32)(node->uptime_ms - repeat_at) < 0) return;
    /* Quiet hours defer checks without generating a backlog of missed tones. */
    if (!sound_allowed(node, mc_alert_config) || seq.count) {
        repeat_at = node->uptime_ms + 1000u;
        return;
    }
    u8 p[MC_ALERT_CFG_LEN];
    memcpy(p, mc_alert_config, sizeof(p));
    p[0] = 0u;
    start(node->uptime_ms, p, 1u);
    repeat_playing = 1u;
    repeat_at = node->uptime_ms + delay;
}

/* ============================================================================
 * Companion CLI interface for sound & light alerts
 * ============================================================================ */

static const u8 *alert_next_tok(const u8 *s, u32 len, u32 *off, u32 *tlen) {
    u32 i = *off;
    while (i < len && s[i] == ' ') i++;
    u32 start = i;
    while (i < len && s[i] != ' ') i++;
    *off = i;
    *tlen = i - start;
    return s + start;
}

static u32 alert_parse_led_tok(const u8 *a, u32 alen, u8 *out, const char **err) {
    u8 v = 0xFFu;
    if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0")) v = 0u;
    else if (mc_str_eq(a, alen, "stock") || mc_str_eq(a, alen, "onboard") ||
             mc_str_eq(a, alen, "1")) v = 1u;
    else if (mc_str_eq(a, alen, "ext") || mc_str_eq(a, alen, "external") ||
             mc_str_eq(a, alen, "2")) v = 2u;
    if (v == 0xFFu) {
        *err = MC_ALERT_MAX_LAYOUT >= 2u
                   ? "Error: must be off, stock, or ext"
                   : "Error: must be off or stock";
        return 0u;
    }
    if (v > MC_ALERT_MAX_LAYOUT) {
        *err = "Error: external LED not supported";
        return 0u;
    }
    *out = v;
    return 1u;
}

static u32 alert_parse_tone_tok(const u8 *a, u32 alen, u8 *out, const char **err) {
    u8 v = 0xFFu;
    if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0")) v = 0u;
    else if (mc_str_eq(a, alen, "single") || mc_str_eq(a, alen, "1")) v = 1u;
    else if (mc_str_eq(a, alen, "bridge") || mc_str_eq(a, alen, "2")) v = 2u;
    if (v == 0xFFu) {
        *err = "Error: must be off, single, or bridge";
        return 0u;
    }
    if (v != 0u && !(mc_alert_outputs() & (1u << v))) {
        *err = "Error: buzzer not supported";
        return 0u;
    }
    *out = v;
    return 1u;
}

static u32 alert_parse_pat_tok(const u8 *a, u32 alen, u8 *out, const char **err) {
    u8 v = 0xFFu;
    if (mc_str_eq(a, alen, "tiny") || mc_str_eq(a, alen, "0")) v = 0u;
    else if (mc_str_eq(a, alen, "two") || mc_str_eq(a, alen, "1")) v = 1u;
    else if (mc_str_eq(a, alen, "three") || mc_str_eq(a, alen, "2")) v = 2u;
    if (v == 0xFFu) {
        *err = "Error: must be tiny, two, or three";
        return 0u;
    }
    *out = v;
    return 1u;
}

static void alert_put_2dig(u8 *out, u32 cap, u32 *pos, u32 v) {
    u32 tens = 0u;
    while (v >= 10u) { v -= 10u; tens++; }
    mc_buf_putc(out, cap, pos, (u8)('0' + tens));
    mc_buf_putc(out, cap, pos, (u8)('0' + v));
}

static void alert_put_hhmm(u8 *out, u32 cap, u32 *pos, u16 mins) {
    u32 mm = 0u;
    u32 hh = mc_udivmod32((u32)mins, 60u, &mm);
    alert_put_2dig(out, cap, pos, hh);
    mc_buf_putc(out, cap, pos, ':');
    alert_put_2dig(out, cap, pos, mm);
}

static void alert_put_quiet(u8 *out, u32 cap, u32 *pos) {
    u16 from = mc_rd_le16(mc_alert_config + 3u);
    u16 to   = mc_rd_le16(mc_alert_config + 5u);
    if (from == 0xFFFFu || to == 0xFFFFu) {
        mc_buf_puts(out, cap, pos, "off");
        return;
    }
    alert_put_hhmm(out, cap, pos, from);
    mc_buf_putc(out, cap, pos, '-');
    alert_put_hhmm(out, cap, pos, to);
}

static const char *alert_led_name(u8 v) {
    return (v == 2u) ? "ext" : (v == 1u) ? "stock" : "off";
}

static const char *alert_tone_name(u8 v) {
    return (v == 2u) ? "bridge" : (v == 1u) ? "single" : "off";
}

static const char *alert_pat_name(u8 v) {
    return (v == 2u) ? "three" : (v == 1u) ? "two" : "tiny";
}

static u32 alert_parse_hhmm(const u8 *s, u32 len, u32 *used, u16 *out_min) {
    u32 i = 0u, hh = 0u, hdig = 0u;
    while (i < len && s[i] >= '0' && s[i] <= '9' && hdig < 2u) {
        hh = hh * 10u + (u32)(s[i] - '0');
        i++;
        hdig++;
    }
    if (hdig == 0u || i >= len || s[i] != ':' || hh >= 24u) return 0u;
    i++;
    if (i + 2u > len) return 0u;
    if (s[i] < '0' || s[i] > '9' || s[i + 1u] < '0' || s[i + 1u] > '9') return 0u;
    u32 mm = (u32)(s[i] - '0') * 10u + (u32)(s[i + 1u] - '0');
    if (mm >= 60u) return 0u;
    *used = i + 2u;
    *out_min = (u16)(hh * 60u + mm);
    return 1u;
}

static void alert_apply_cfg(const u8 *next) {
    if (memcmp(mc_alert_config, next, MC_ALERT_CFG_LEN) != 0) {
        u8 old_tone = mc_alert_config[1];
        mc_alert_silence();
        memcpy(mc_alert_config, next, MC_ALERT_CFG_LEN);
        if (next[1] < old_tone) mc_alert_board_tone(0u, 0u);
        committed = 0u;
    }
    if (!committed) pending = 1u;
}

u32 mc_alert_cli_cmd(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    u32 pos = 0u;
    u32 pfx;

    /* alert help / alert ? */
    if (mc_str_eq(cmd, len, "alert help") || mc_str_eq(cmd, len, "alert ?")) {
        mc_buf_puts(resp, cap, &pos,
                    "> alert [test|stop|off] | set alert.{led,tone,pattern,quiet,reminder}");
        return pos;
    }

    /* alert / get alert — compact status summary */
    if (mc_str_eq(cmd, len, "alert") || mc_str_eq(cmd, len, "get alert")) {
        u8 outs = mc_alert_outputs();
#ifdef MC_ALERT_EXT_LED
        outs |= 8u;
#endif
#if MC_ALERT_HAS_PIEZO
        u32 saved = (native_store && committed && repeat_saved) ? 1u : 0u;
#else
        u32 saved = (native_store && committed) ? 1u : 0u;
#endif
        mc_buf_puts(resp, cap, &pos, "> led:");
        mc_buf_puts(resp, cap, &pos, alert_led_name(mc_alert_config[0]));
        mc_buf_puts(resp, cap, &pos, " tone:");
        mc_buf_puts(resp, cap, &pos, alert_tone_name(mc_alert_config[1]));
        mc_buf_puts(resp, cap, &pos, " pat:");
        mc_buf_puts(resp, cap, &pos, alert_pat_name(mc_alert_config[2]));
        mc_buf_puts(resp, cap, &pos, " quiet:");
        alert_put_quiet(resp, cap, &pos);
        mc_buf_puts(resp, cap, &pos, " rem:");
#if MC_ALERT_HAS_PIEZO
        if (mc_alert_repeat_minutes == 0u) {
            mc_buf_puts(resp, cap, &pos, "off");
        } else {
            mc_buf_put_u32(resp, cap, &pos, mc_alert_repeat_minutes);
            mc_buf_putc(resp, cap, &pos, 'm');
        }
#else
        mc_buf_puts(resp, cap, &pos, "off");
#endif
        mc_buf_puts(resp, cap, &pos, " out:0x");
        mc_buf_put_hex_byte(resp, cap, &pos, outs);
        mc_buf_puts(resp, cap, &pos, " saved:");
        mc_buf_putc(resp, cap, &pos, (u8)('0' + saved));
        return pos;
    }

    /* alert test [led tone pattern] / alert preview [led tone pattern] */
    if (mc_str_eq(cmd, len, "alert test") || mc_str_eq(cmd, len, "alert preview")) {
        if (mc_alert_config[0] == 0u && mc_alert_config[1] == 0u) {
            mc_buf_puts(resp, cap, &pos,
                        "Error: alert is off (set alert.led or alert.tone first)");
            return pos;
        }
        start(node ? node->uptime_ms : mc_alert_board_now(), mc_alert_config, 1u);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "alert test ")) != 0u ||
        (pfx = mc_str_starts(cmd, len, "alert preview ")) != 0u) {
        u32 off = pfx, tl = 0u;
        const u8 *tok;
        const char *err = NULL;
        u8 tmp[MC_ALERT_CFG_LEN] = {0, 0, 0, 255, 255, 255, 255};
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (!tl || !alert_parse_led_tok(tok, tl, &tmp[0], &err)) {
            mc_buf_puts(resp, cap, &pos, err ? err : "Error: use alert test <led> <tone> <pattern>");
            return pos;
        }
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (!tl || !alert_parse_tone_tok(tok, tl, &tmp[1], &err)) {
            mc_buf_puts(resp, cap, &pos, err ? err : "Error: use alert test <led> <tone> <pattern>");
            return pos;
        }
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (!tl || !alert_parse_pat_tok(tok, tl, &tmp[2], &err)) {
            mc_buf_puts(resp, cap, &pos, err ? err : "Error: use alert test <led> <tone> <pattern>");
            return pos;
        }
        (void)alert_next_tok(cmd, len, &off, &tl);
        if (tl != 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: use alert test <led> <tone> <pattern>");
            return pos;
        }
        if (tmp[0] == 0u && tmp[1] == 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: alert is off");
            return pos;
        }
        start(node ? node->uptime_ms : mc_alert_board_now(), tmp, 1u);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* alert stop */
    if (mc_str_eq(cmd, len, "alert stop")) {
        mc_alert_silence();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* alert off */
    if (mc_str_eq(cmd, len, "alert off")) {
        u8 next[MC_ALERT_CFG_LEN];
        memcpy(next, mc_alert_config, sizeof(next));
        next[0] = 0u;
        next[1] = 0u;
        mc_alert_silence();
        alert_apply_cfg(next);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* set alert <led> <tone> <pattern> <quiet> [reminder] — atomic apply */
    if ((pfx = mc_str_starts(cmd, len, "set alert ")) != 0u) {
        u32 off = pfx, tl = 0u;
        const u8 *tok;
        const char *err = NULL;
        u8 next[MC_ALERT_CFG_LEN];
        memcpy(next, mc_alert_config, sizeof(next));
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (!tl || !alert_parse_led_tok(tok, tl, &next[0], &err)) {
            mc_buf_puts(resp, cap, &pos, err ? err : "Error: use set alert <led> <tone> <pattern> <quiet> [rem]");
            return pos;
        }
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (!tl || !alert_parse_tone_tok(tok, tl, &next[1], &err)) {
            mc_buf_puts(resp, cap, &pos, err ? err : "Error: use set alert <led> <tone> <pattern> <quiet> [rem]");
            return pos;
        }
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (!tl || !alert_parse_pat_tok(tok, tl, &next[2], &err)) {
            mc_buf_puts(resp, cap, &pos, err ? err : "Error: use set alert <led> <tone> <pattern> <quiet> [rem]");
            return pos;
        }
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (!tl) {
            mc_buf_puts(resp, cap, &pos, "Error: use set alert <led> <tone> <pattern> <quiet> [rem]");
            return pos;
        }
        u16 from = 0xFFFFu, to = 0xFFFFu;
        if (!(mc_str_eq(tok, tl, "off") || mc_str_eq(tok, tl, "none") || mc_str_eq(tok, tl, "0"))) {
            u32 u1 = 0u, u2 = 0u;
            if (!alert_parse_hhmm(tok, tl, &u1, &from) || u1 >= tl || tok[u1] != '-' ||
                !alert_parse_hhmm(tok + u1 + 1u, tl - u1 - 1u, &u2, &to) ||
                u1 + 1u + u2 != tl || from == to) {
                mc_buf_puts(resp, cap, &pos, "Error: use off or HH:MM-HH:MM");
                return pos;
            }
        }
        mc_wr_le16(next + 3u, from);
        mc_wr_le16(next + 5u, to);
        u32 has_rem = 0u, rem_mins = 0u;
#if MC_ALERT_HAS_PIEZO
        tok = alert_next_tok(cmd, len, &off, &tl);
        if (tl != 0u) {
            if (!mc_str_eq(tok, tl, "off")) {
                if (!mc_cli_parse_u32(tok, tl, &rem_mins) || rem_mins > MC_ALERT_REPEAT_MAX_MINUTES) {
                    mc_buf_puts(resp, cap, &pos, "Error: must be off or 0-1440");
                    return pos;
                }
            }
            has_rem = 1u;
            (void)alert_next_tok(cmd, len, &off, &tl);
            if (tl != 0u) {
                mc_buf_puts(resp, cap, &pos, "Error: too many arguments");
                return pos;
            }
        }
#else
        (void)alert_next_tok(cmd, len, &off, &tl);
        if (tl != 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: buzzer not supported");
            return pos;
        }
#endif
        alert_apply_cfg(next);
#if MC_ALERT_HAS_PIEZO
        if (has_rem) {
            u16 rv = (u16)rem_mins;
            if (rv != mc_alert_repeat_minutes) {
                mc_alert_repeat_minutes = rv;
                repeat_saved = 0u;
                repeat_armed = 0u;
                if (repeat_playing) mc_alert_silence();
            }
            if (!repeat_saved && native_store) pending = 1u;
        }
#else
        (void)has_rem; (void)rem_mins;
#endif
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set alert.led */
    if (mc_str_eq(cmd, len, "get alert.led")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, alert_led_name(mc_alert_config[0]));
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set alert.led ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        while (alen > 0u && *a == ' ') { a++; alen--; }
        u8 v = 0u;
        const char *err = NULL;
        if (!alert_parse_led_tok(a, alen, &v, &err)) {
            mc_buf_puts(resp, cap, &pos, err);
            return pos;
        }
        u8 next[MC_ALERT_CFG_LEN];
        memcpy(next, mc_alert_config, sizeof(next));
        next[0] = v;
        alert_apply_cfg(next);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set alert.tone (alias: alert.buzzer) */
    if (mc_str_eq(cmd, len, "get alert.tone") || mc_str_eq(cmd, len, "get alert.buzzer")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, alert_tone_name(mc_alert_config[1]));
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set alert.tone ")) != 0u ||
        (pfx = mc_str_starts(cmd, len, "set alert.buzzer ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        while (alen > 0u && *a == ' ') { a++; alen--; }
        u8 v = 0u;
        const char *err = NULL;
        if (!alert_parse_tone_tok(a, alen, &v, &err)) {
            mc_buf_puts(resp, cap, &pos, err);
            return pos;
        }
        u8 next[MC_ALERT_CFG_LEN];
        memcpy(next, mc_alert_config, sizeof(next));
        next[1] = v;
        alert_apply_cfg(next);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set alert.pattern */
    if (mc_str_eq(cmd, len, "get alert.pattern")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, alert_pat_name(mc_alert_config[2]));
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set alert.pattern ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        while (alen > 0u && *a == ' ') { a++; alen--; }
        u8 v = 0u;
        const char *err = NULL;
        if (!alert_parse_pat_tok(a, alen, &v, &err)) {
            mc_buf_puts(resp, cap, &pos, err);
            return pos;
        }
        u8 next[MC_ALERT_CFG_LEN];
        memcpy(next, mc_alert_config, sizeof(next));
        next[2] = v;
        alert_apply_cfg(next);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set alert.quiet */
    if (mc_str_eq(cmd, len, "get alert.quiet")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        alert_put_quiet(resp, cap, &pos);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set alert.quiet ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        while (alen > 0u && *a == ' ') { a++; alen--; }
        u16 from = 0xFFFFu, to = 0xFFFFu;
        if (!(mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "none") ||
              mc_str_eq(a, alen, "0"))) {
            u32 u1 = 0u, u2 = 0u;
            if (!alert_parse_hhmm(a, alen, &u1, &from) || u1 >= alen ||
                (a[u1] != '-' && a[u1] != ' ')) {
                mc_buf_puts(resp, cap, &pos, "Error: use off or HH:MM-HH:MM");
                return pos;
            }
            u32 off2 = u1 + 1u;
            while (off2 < alen && a[off2] == ' ') off2++;
            if (!alert_parse_hhmm(a + off2, alen - off2, &u2, &to) ||
                off2 + u2 != alen || from == to) {
                mc_buf_puts(resp, cap, &pos, "Error: use off or HH:MM-HH:MM");
                return pos;
            }
        }
        u8 next[MC_ALERT_CFG_LEN];
        memcpy(next, mc_alert_config, sizeof(next));
        mc_wr_le16(next + 3u, from);
        mc_wr_le16(next + 5u, to);
        alert_apply_cfg(next);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set alert.reminder */
    if (mc_str_eq(cmd, len, "get alert.reminder")) {
#if MC_ALERT_HAS_PIEZO
        mc_buf_puts(resp, cap, &pos, "> ");
        if (mc_alert_repeat_minutes == 0u) {
            mc_buf_puts(resp, cap, &pos, "off");
        } else {
            mc_buf_put_u32(resp, cap, &pos, mc_alert_repeat_minutes);
            mc_buf_puts(resp, cap, &pos, " min");
        }
#else
        mc_buf_puts(resp, cap, &pos, "> unsupported");
#endif
        return pos;
    }
#if MC_ALERT_HAS_PIEZO
    if ((pfx = mc_str_starts(cmd, len, "set alert.reminder ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        while (alen > 0u && *a == ' ') { a++; alen--; }
        u32 mins = 0u;
        if (!mc_str_eq(a, alen, "off")) {
            if (!mc_cli_parse_u32(a, alen, &mins) || mins > MC_ALERT_REPEAT_MAX_MINUTES) {
                mc_buf_puts(resp, cap, &pos, "Error: must be off or 0-1440");
                return pos;
            }
        }
        u16 v = (u16)mins;
        if (v != mc_alert_repeat_minutes) {
            mc_alert_repeat_minutes = v;
            repeat_saved = 0u;
            repeat_armed = 0u;
            if (repeat_playing) mc_alert_silence();
        }
        if (!repeat_saved && native_store) pending = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
#else
    if (mc_str_starts(cmd, len, "set alert.reminder ") != 0u) {
        mc_buf_puts(resp, cap, &pos, "Error: buzzer not supported");
        return pos;
    }
#endif

    return 0u;
}
#endif
