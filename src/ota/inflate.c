/* ============================================================================
 * MeshCore Shared Freestanding C — DEFLATE / zlib / Adler-32 / CRC-32 / bsdiff
 * Portable across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * Supports RFC 1951 stored, fixed Huffman, dynamic Huffman (including empty
 * and 1-symbol zopfli distance trees), 32 KiB streaming ring inflate, and
 * both raw interleaved bsdiff and BSDIFF40 container streams.
 * ============================================================================ */
#include "mc_ota.h"
#include "mc_hal.h"

/* RFC 1951 §3.2.7 code-length alphabet order */
static const u8 k_cl_order[19] = {
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
};

/* ============================================================================
 * Adler-32 (RFC 1950) & IEEE 802.3 CRC-32
 * ============================================================================ */
u32 mc_adler32(u32 state, const u8 *buf, u32 len) {
    u32 s1 = state & 0xFFFFu;
    u32 s2 = state >> 16;
    if (s1 >= 65521u) s1 -= 65521u;
    if (s2 >= 65521u) s2 -= 65521u;
    for (u32 i = 0; i < len; i++) {
        s1 += buf[i];
        if (s1 >= 65521u) s1 -= 65521u;
        s2 += s1;
        if (s2 >= 65521u) s2 -= 65521u;
    }
    return (s2 << 16) | s1;
}

u32 mc_crc32(u32 state, const u8 *buf, u32 len) {
    u32 crc = ~state;
    for (u32 i = 0; i < len; i++) {
        crc ^= buf[i];
        for (u32 b = 0; b < 8u; b++) {
            u32 mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

/* ============================================================================
 * Canonical Huffman Tree Construction & Symbol Decoding (RFC 1951)
 * mode: 0 = complete only, 1 = allow single 1-bit code, 2 = allow empty or 1-bit
 * ============================================================================ */
static i32 inflate_build_tree(const u8 *lengths, u32 n_syms,
                              u16 *counts16, u16 *symbols, u32 mode) {
    memset(counts16, 0, 16u * sizeof(u16));
    u32 max_len = 0;
    u32 total = 0;
    for (u32 i = 0; i < n_syms; i++) {
        u32 l = lengths[i];
        if (l > 15u) return -1;
        if (l != 0u) {
            counts16[l]++;
            total++;
            if (l > max_len) max_len = l;
        }
    }
    if (total == 0u) {
        return (mode >= 2u) ? 0 : -1;
    }
    i32 left = 1;
    for (u32 l = 1u; l <= max_len; l++) {
        left = (left << 1) - (i32)counts16[l];
        if (left < 0) return -1; /* over-subscribed */
    }
    if (left != 0) {
        if (mode < 1u || total != 1u || counts16[1] != 1u) return -1;
    }
    u16 offsets[16];
    u16 sum = 0;
    for (u32 l = 1u; l <= max_len; l++) {
        offsets[l] = sum;
        sum = (u16)(sum + counts16[l]);
    }
    for (u32 sym = 0; sym < n_syms; sym++) {
        u32 l = lengths[sym];
        if (l != 0u) {
            symbols[offsets[l]++] = (u16)sym;
        }
    }
    return (i32)max_len;
}

typedef struct {
    const u8           *in;
    u32                 in_len;
    u32                 in_pos;
    u32                 bitbuf;
    u32                 bitcnt;
    u8                 *out;
    u32                 out_cap;
    u32                 out_pos;
    const McZlibStream *st;
    u32                 adler;
    u32                 flushed;
    u32                 io_eof; /* 0=open, 1=eof, 2=err */
} InfState;

static void inf_refill(InfState *s) {
    while (s->bitcnt <= 24u) {
        if (s->in_pos >= s->in_len) {
            if (!s->st || s->io_eof != 0u) break;
            i32 n = s->st->read_fn(s->st->read_ctx, s->st->in_buf, s->st->in_buf_cap);
            if (n <= 0) {
                s->io_eof = (n < 0) ? 2u : 1u;
                break;
            }
            s->in = s->st->in_buf;
            s->in_len = (u32)n;
            s->in_pos = 0;
        }
        s->bitbuf |= ((u32)s->in[s->in_pos++]) << s->bitcnt;
        s->bitcnt += 8u;
    }
}

static i32 inf_decode_sym(InfState *s, const u16 *counts16, const u16 *symbols, u32 max_len) {
    inf_refill(s);
    if (max_len == 0u) return -1;
    u32 bits = s->bitbuf;
    u32 code = 0, first = 0, index = 0;
    for (u32 len = 1u; len <= max_len; len++) {
        if (s->bitcnt < len) return -1;
        code |= (bits & 1u);
        bits >>= 1;
        u32 cnt = counts16[len];
        if (code < first + cnt) {
            s->bitbuf >>= len;
            s->bitcnt -= len;
            return (i32)symbols[index + (code - first)];
        }
        index += cnt;
        first = (first + cnt) << 1;
        code <<= 1;
    }
    return -1;
}

static i32 inf_flush_stream(InfState *s) {
    u32 n = s->out_pos - s->flushed;
    if (n == 0u) return 0;
    const u8 *ptr = s->out + (s->flushed & 0x7FFFu);
    s->adler = mc_adler32(s->adler, ptr, n);
    if (s->st->write_fn(s->st->write_ctx, ptr, n) < 0) return -1;
    s->flushed = s->out_pos;
    return 0;
}

static i32 inf_emit_byte(InfState *s, u8 b) {
    if (s->out_pos >= s->out_cap) return -1;
    if (!s->st) {
        s->out[s->out_pos++] = b;
        return 0;
    }
    s->out[s->out_pos & 0x7FFFu] = b;
    s->out_pos++;
    if ((s->out_pos & 4095u) == 0u) {
        return inf_flush_stream(s);
    }
    return 0;
}

static i32 inf_check_zlib_hdr(u8 cmf, u8 flg) {
    if ((cmf & 0x0Fu) != 8u) return 0;
    if ((cmf >> 4) > 7u) return 0;
    if ((flg & 0x20u) != 0u) return 0;
    u32 hdr = ((u32)cmf << 8) | flg;
    return (mc_umod32(hdr, 31u) == 0u) ? 1 : 0;
}

static i32 inflate_raw_ex_inner(const u8 *in, u32 in_len, u8 *out, u32 out_cap,
                                u32 *out_consumed, const McZlibStream *st) {
    InfState s;
    s.in = in;
    s.in_len = in_len;
    s.in_pos = 0;
    s.bitbuf = 0;
    s.bitcnt = 0;
    s.out = out;
    s.out_cap = out_cap;
    s.out_pos = 0;
    s.st = st;
    s.adler = 1u;
    s.flushed = 0;
    s.io_eof = 0;

    if (st) {
        inf_refill(&s);
        if (s.bitcnt < 16u) return -1;
        u8 cmf = (u8)(s.bitbuf & 0xFFu);
        u8 flg = (u8)((s.bitbuf >> 8) & 0xFFu);
        s.bitbuf >>= 16;
        s.bitcnt -= 16u;
        if (!inf_check_zlib_hdr(cmf, flg)) return -1;
    }

    u16 lit_cnt[16], dist_cnt[16];
    u16 lit_sym[288], dist_sym[32];
    u8  code_len[320];

    for (;;) {
        inf_refill(&s);
        if (s.bitcnt < 3u) return -1;
        u32 bfinal = s.bitbuf & 1u;
        u32 btype  = (s.bitbuf >> 1) & 3u;
        s.bitbuf >>= 3;
        s.bitcnt -= 3u;

        if (btype == 0u) {
            /* Stored block */
            u32 drop = s.bitcnt & 7u;
            s.bitbuf >>= drop;
            s.bitcnt -= drop;

            inf_refill(&s);
            if (s.bitcnt < 16u) return -1;
            u32 blen = s.bitbuf & 0xFFFFu;
            s.bitbuf >>= 16;
            s.bitcnt -= 16u;

            inf_refill(&s);
            if (s.bitcnt < 16u) return -1;
            u32 nlen = s.bitbuf & 0xFFFFu;
            s.bitbuf >>= 16;
            s.bitcnt -= 16u;

            if (((blen ^ nlen) & 0xFFFFu) != 0xFFFFu) return -1;
            if (blen > s.out_cap - s.out_pos) return -1;

            for (u32 i = 0; i < blen; i++) {
                inf_refill(&s);
                if (s.bitcnt < 8u) return -1;
                u8 b = (u8)(s.bitbuf & 0xFFu);
                s.bitbuf >>= 8;
                s.bitcnt -= 8u;
                if (inf_emit_byte(&s, b) < 0) return -1;
            }
        } else if (btype == 1u || btype == 2u) {
            i32 lit_max, dist_max;
            if (btype == 1u) {
                /* Fixed Huffman */
                for (u32 i = 0; i < 144u; i++) code_len[i] = 8u;
                for (u32 i = 144u; i < 256u; i++) code_len[i] = 9u;
                for (u32 i = 256u; i < 280u; i++) code_len[i] = 7u;
                for (u32 i = 280u; i < 288u; i++) code_len[i] = 8u;
                lit_max = inflate_build_tree(code_len, 288u, lit_cnt, lit_sym, 0u);
                for (u32 i = 0; i < 32u; i++) code_len[i] = 5u;
                dist_max = inflate_build_tree(code_len, 32u, dist_cnt, dist_sym, 0u);
                if (lit_max < 0 || dist_max < 0) return -1;
            } else {
                /* Dynamic Huffman */
                inf_refill(&s);
                if (s.bitcnt < 14u) return -1;
                u32 hlit  = (s.bitbuf & 0x1Fu) + 257u;
                u32 hdist = ((s.bitbuf >> 5) & 0x1Fu) + 1u;
                u32 hclen = ((s.bitbuf >> 10) & 0x0Fu) + 4u;
                s.bitbuf >>= 14;
                s.bitcnt -= 14u;
                if (hlit > 286u || hdist > 30u) return -1;

                u8 cl_lens[19];
                memset(cl_lens, 0, sizeof(cl_lens));
                for (u32 i = 0; i < hclen; i++) {
                    inf_refill(&s);
                    if (s.bitcnt < 3u) return -1;
                    cl_lens[k_cl_order[i]] = (u8)(s.bitbuf & 7u);
                    s.bitbuf >>= 3;
                    s.bitcnt -= 3u;
                }
                i32 cl_max = inflate_build_tree(cl_lens, 19u, lit_cnt, lit_sym, 1u);
                if (cl_max <= 0) return -1;

                u32 total_codes = hlit + hdist;
                u32 idx = 0;
                while (idx < total_codes) {
                    i32 sym = inf_decode_sym(&s, lit_cnt, lit_sym, (u32)cl_max);
                    if (sym < 0) return -1;
                    if (sym < 16) {
                        code_len[idx++] = (u8)sym;
                    } else {
                        u32 rep_val = 0, rep_cnt = 0, ebits = 0, base = 0;
                        if (sym == 16) {
                            if (idx == 0u) return -1;
                            rep_val = code_len[idx - 1u];
                            ebits = 2u; base = 3u;
                        } else if (sym == 17) {
                            rep_val = 0u; ebits = 3u; base = 3u;
                        } else if (sym == 18) {
                            rep_val = 0u; ebits = 7u; base = 11u;
                        } else {
                            return -1;
                        }
                        inf_refill(&s);
                        if (s.bitcnt < ebits) return -1;
                        rep_cnt = base + (s.bitbuf & ((1u << ebits) - 1u));
                        s.bitbuf >>= ebits;
                        s.bitcnt -= ebits;
                        if (idx + rep_cnt > total_codes) return -1;
                        for (u32 r = 0; r < rep_cnt; r++) code_len[idx++] = (u8)rep_val;
                    }
                }
                lit_max  = inflate_build_tree(code_len, hlit, lit_cnt, lit_sym, 1u);
                dist_max = inflate_build_tree(code_len + hlit, hdist, dist_cnt, dist_sym, 2u);
                if (lit_max <= 0 || dist_max < 0) return -1;
            }

            /* Decode literal/length/distance symbols */
            for (;;) {
                i32 sym = inf_decode_sym(&s, lit_cnt, lit_sym, (u32)lit_max);
                if (sym < 0) return -1;
                if (sym < 256) {
                    if (inf_emit_byte(&s, (u8)sym) < 0) return -1;
                } else if (sym == 256) {
                    break;
                } else {
                    if (sym > 285) return -1;
                    u32 mlen, lebits;
                    if (sym == 285) {
                        mlen = 258u; lebits = 0u;
                    } else if (sym < 265) {
                        mlen = (u32)(sym - 254); lebits = 0u;
                    } else {
                        u32 t = (u32)(sym - 261);
                        lebits = t >> 2;
                        mlen = (((4u | (t & 3u)) << lebits) + 3u);
                    }
                    if (lebits != 0u) {
                        inf_refill(&s);
                        if (s.bitcnt < lebits) return -1;
                        mlen += s.bitbuf & ((1u << lebits) - 1u);
                        s.bitbuf >>= lebits;
                        s.bitcnt -= lebits;
                    }

                    i32 dsym = inf_decode_sym(&s, dist_cnt, dist_sym, (u32)dist_max);
                    if (dsym < 0 || dsym >= 30) return -1;
                    u32 dist, debits;
                    if (dsym < 4) {
                        dist = (u32)(dsym + 1); debits = 0u;
                    } else {
                        debits = (u32)(dsym - 2) >> 1;
                        dist = (((2u | ((u32)dsym & 1u)) << debits) + 1u);
                    }
                    if (debits != 0u) {
                        inf_refill(&s);
                        if (s.bitcnt < debits) return -1;
                        dist += s.bitbuf & ((1u << debits) - 1u);
                        s.bitbuf >>= debits;
                        s.bitcnt -= debits;
                    }
                    if (dist == 0u || dist > s.out_pos || dist > 32768u) return -1;
                    if (mlen > s.out_cap - s.out_pos) return -1;

                    u32 src = s.out_pos - dist;
                    if (!st) {
                        for (u32 k = 0; k < mlen; k++) {
                            s.out[s.out_pos++] = s.out[src++];
                        }
                    } else {
                        for (u32 k = 0; k < mlen; k++) {
                            u8 b = s.out[src & 0x7FFFu];
                            src++;
                            if (inf_emit_byte(&s, b) < 0) return -1;
                        }
                    }
                }
            }
        } else {
            return -1;
        }

        if (bfinal != 0u) break;
    }

    if (st) {
        if (inf_flush_stream(&s) < 0) return -1;
        if (s.io_eof == 2u) return -1;
        u32 drop = s.bitcnt & 7u;
        s.bitbuf >>= drop;
        s.bitcnt -= drop;
        u32 expected_adler = 0;
        for (u32 i = 0; i < 4u; i++) {
            inf_refill(&s);
            if (s.bitcnt < 8u) return -1;
            expected_adler = (expected_adler << 8) | (s.bitbuf & 0xFFu);
            s.bitbuf >>= 8;
            s.bitcnt -= 8u;
        }
        if (s.io_eof == 2u || s.adler != expected_adler) return -1;
    } else if (out_consumed) {
        *out_consumed = s.in_pos - (s.bitcnt >> 3);
    }

    return (i32)s.out_pos;
}

static i32 inflate_raw_ex(const u8 *in, u32 in_len, u8 *out, u32 out_cap,
                          u32 *out_consumed, const McZlibStream *st) {
    mc_cpu_boost_enter();
    i32 rc = inflate_raw_ex_inner(in, in_len, out, out_cap, out_consumed, st);
    mc_cpu_boost_exit();
    return rc;
}

i32 mc_inflate_raw(const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    return inflate_raw_ex(in, in_len, out, out_cap, 0, 0);
}

i32 mc_zlib_inflate_stream(const McZlibStream *st) {
    if (!st || !st->read_fn || !st->write_fn || !st->ring || !st->in_buf || st->in_buf_cap == 0u) {
        return -1;
    }
    u32 max_out = st->max_out ? st->max_out : 0x7FFFFFFFu;
    if ((i32)max_out < 0) return -1;
    return inflate_raw_ex(st->in_buf, 0u, st->ring, max_out, 0, st);
}

i32 mc_zlib_decompress(const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    if (!in || in_len < 6u) return -1;
    if (!inf_check_zlib_hdr(in[0], in[1])) return -1;
    u32 consumed = 0;
    i32 out_len = inflate_raw_ex(in + 2u, in_len - 2u, out, out_cap, &consumed, 0);
    if (out_len < 0) return -1;
    u32 tr_off = consumed + 2u;
    if (tr_off + 4u > in_len) return -1;
    u32 expected = mc_rd_be32(in + tr_off);
    if (mc_adler32(1u, out, (u32)out_len) != expected) return -1;
    return out_len;
}

/* ============================================================================
 * bsdiff40 & Raw Interleaved bsdiff Patcher
 * ============================================================================ */
static u32 bsdiff_offtin(const u8 *p, u32 *hi_out, u32 *neg_out) {
    u32 lo = mc_rd_le32(p);
    u32 hi = mc_rd_le32(p + 4u);
    *neg_out = (hi >> 31) & 1u;
    *hi_out  = hi & 0x7FFFFFFFu;
    return lo;
}

static i32 bsdiff_apply_inner(const u8 *old_img, u32 old_len,
                              const u8 *patch, u32 patch_len,
                              u8 *new_out, u32 new_cap) {
    const u8 *ctrl_ptr, *ctrl_end;
    const u8 *diff_ptr, *diff_end;
    const u8 *extra_ptr, *extra_end;
    u32 is_container = 0;
    u32 expected_new = 0xFFFFFFFFu;

    if (patch_len >= 32u && memcmp(patch, "BSDIFF40", 8u) == 0) {
        u32 hi, neg;
        u32 ctrl_len = bsdiff_offtin(patch + 8u, &hi, &neg);
        if (hi || neg) return -1;
        u32 diff_len = bsdiff_offtin(patch + 16u, &hi, &neg);
        if (hi || neg) return -1;
        u32 new_size = bsdiff_offtin(patch + 24u, &hi, &neg);
        if (hi || neg || new_size > new_cap) return -1;
        u32 rem = patch_len - 32u;
        if (ctrl_len > rem || diff_len > rem - ctrl_len) return -1;
        is_container = 1u;
        expected_new = new_size;
        ctrl_ptr  = patch + 32u;
        ctrl_end  = ctrl_ptr + ctrl_len;
        diff_ptr  = ctrl_end;
        diff_end  = diff_ptr + diff_len;
        extra_ptr = diff_end;
        extra_end = patch + patch_len;
    } else {
        ctrl_ptr  = patch;
        ctrl_end  = patch + patch_len;
        diff_ptr  = patch;
        diff_end  = ctrl_end;
        extra_ptr = patch;
        extra_end = ctrl_end;
    }

    u32 old_pos = 0, out_pos = 0;
    while (ctrl_ptr < ctrl_end) {
        if ((u32)(ctrl_end - ctrl_ptr) < 24u) return -1;
        u32 hi, neg, seek_neg;
        u32 mix  = bsdiff_offtin(ctrl_ptr + 0u,  &hi, &neg);
        if (hi || neg) return -1;
        u32 copy = bsdiff_offtin(ctrl_ptr + 8u,  &hi, &neg);
        if (hi || neg) return -1;
        u32 seek = bsdiff_offtin(ctrl_ptr + 16u, &hi, &seek_neg);
        if (hi) return -1;
        ctrl_ptr += 24u;

        if (!is_container) diff_ptr = ctrl_ptr;

        if (mix > old_len - old_pos) return -1;
        if (mix > new_cap - out_pos || copy > (new_cap - out_pos) - mix) return -1;
        if (mix > (u32)(diff_end - diff_ptr)) return -1;

        for (u32 i = 0; i < mix; i++) {
            new_out[out_pos++] = (u8)(old_img[old_pos++] + *diff_ptr++);
        }

        if (!is_container) extra_ptr = diff_ptr;
        if (copy > (u32)(extra_end - extra_ptr)) return -1;
        if (copy != 0u) {
            memcpy(new_out + out_pos, extra_ptr, copy);
            extra_ptr += copy;
            out_pos += copy;
        }
        if (!is_container) ctrl_ptr = extra_ptr;

        if (seek_neg) {
            if (seek > old_pos) return -1;
            old_pos -= seek;
        } else {
            if (seek > old_len - old_pos) return -1;
            old_pos += seek;
        }
    }

    if (expected_new != 0xFFFFFFFFu && out_pos != expected_new) return -1;
    return (i32)out_pos;
}

i32 mc_bsdiff_apply(const u8 *old_img, u32 old_len,
                    const u8 *patch, u32 patch_len,
                    u8 *new_out, u32 new_cap) {
    mc_cpu_boost_enter();
    i32 rc = bsdiff_apply_inner(old_img, old_len, patch, patch_len, new_out, new_cap);
    mc_cpu_boost_exit();
    return rc;
}
