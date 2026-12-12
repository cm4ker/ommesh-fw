/* ============================================================================
 * MeshCore Freestanding C — Common Types, Endian Helpers & Cross-ISA Math
 * Zero libc/libgcc dependencies; Xtensa dc232b + ESP32-S3 safe.
 * ============================================================================ */
#ifndef MC_TYPES_H
#define MC_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t   i8;
typedef int16_t  i16;
typedef int32_t  i32;
typedef int64_t  i64;

/* Firmware version string (overridden via -DMCFW_VERSION_STR="..." from toolchain.py / CI) */
#ifndef MCFW_VERSION_STR
#define MCFW_VERSION_STR "1"
#endif
#define OMMESH_FW_VER     "ommesh-fw " MCFW_VERSION_STR
#define OMMESH_FW_VER_RS  OMMESH_FW_VER
#define OMMESH_FW_VER_MQ  "ommesh-fw #" MCFW_VERSION_STR

/* Freestanding memory primitives (provided by src/runtime/mem.c or tests/test_runtime.c) */
void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int v, size_t n);
void *memmove(void *dst, const void *src, size_t n);
int   memcmp(const void *a, const void *b, size_t n);

/* Shared compact buffer & string helpers (src/runtime/str.c) */
void mc_buf_putc(u8 *out, u32 cap, u32 *pos, u8 ch);
void mc_buf_puts(u8 *out, u32 cap, u32 *pos, const char *s);
void mc_buf_put_u32(u8 *out, u32 cap, u32 *pos, u32 v);
void mc_buf_put_i32(u8 *out, u32 cap, u32 *pos, i32 v);
void mc_buf_put_3dig(u8 *out, u32 cap, u32 *pos, u32 v);
void mc_buf_put_hex_byte(u8 *out, u32 cap, u32 *pos, u8 b);
void mc_buf_put_hex(u8 *out, u32 cap, u32 *pos, const u8 *buf, u32 len);
i32  mc_hex_nibble(u8 c);
bool mc_str_eq(const u8 *buf, u32 len, const char *lit);
u32  mc_str_starts(const u8 *buf, u32 len, const char *prefix);

static inline u16 mc_rd_le16(const u8 *p) {
    return (u16)((u16)p[0] | ((u16)p[1] << 8));
}

static inline void mc_wr_le16(u8 *p, u16 v) {
    p[0] = (u8)(v & 0xFFu);
    p[1] = (u8)((v >> 8) & 0xFFu);
}

static inline u32 mc_rd_le32(const u8 *p) {
    return (u32)p[0]
         | ((u32)p[1] << 8)
         | ((u32)p[2] << 16)
         | ((u32)p[3] << 24);
}

static inline void mc_wr_le32(u8 *p, u32 v) {
    p[0] = (u8)(v & 0xFFu);
    p[1] = (u8)((v >> 8) & 0xFFu);
    p[2] = (u8)((v >> 16) & 0xFFu);
    p[3] = (u8)((v >> 24) & 0xFFu);
}

static inline u16 mc_rd_be16(const u8 *p) {
    return (u16)(((u16)p[0] << 8) | (u16)p[1]);
}

static inline void mc_wr_be16(u8 *p, u16 v) {
    p[0] = (u8)((v >> 8) & 0xFFu);
    p[1] = (u8)(v & 0xFFu);
}

static inline u32 mc_rd_be32(const u8 *p) {
    return ((u32)p[0] << 24)
         | ((u32)p[1] << 16)
         | ((u32)p[2] << 8)
         | (u32)p[3];
}

static inline void mc_wr_be32(u8 *p, u32 v) {
    p[0] = (u8)((v >> 24) & 0xFFu);
    p[1] = (u8)((v >> 16) & 0xFFu);
    p[2] = (u8)((v >> 8) & 0xFFu);
    p[3] = (u8)(v & 0xFFu);
}

/* FlashOps return convention (Xtensa uses 1=ok/0=err, ARM/RV32 use 0=ok/nonzero=err) */
#if defined(ARCH_XTENSA)
#define MC_FL_OK  1
#define MC_FL_ERR 0
#else
#define MC_FL_OK  0
#define MC_FL_ERR 1
#endif

static inline void *mc_weak_ptr(void *p) {
    __asm__("" : "+r"(p));
    return p;
}

/* Freestanding 64-bit / signed division & calendar helpers (src/runtime/math64.c) */
i32 mc_sdiv32(i32 num, i32 den);
u64 mc_u64_mul(u64 a, u64 b);
u64 mc_u64_div(u64 num, u64 den);
i64 mc_s64_div(i64 num, i64 den);
u32 mc_ymd_to_epoch(u32 yy, u32 mon, u32 day, u32 hr, u32 min, u32 sec);

/* ============================================================================
 * Cross-ISA Safe Unsigned Division (avoids quou/remu/muluh on Xtensa dc232b
 * and avoids libgcc __aeabi_uldivmod / __udivdi3 on ARM & RV32).
 * ============================================================================ */
#if defined(ARCH_XTENSA)

extern u32 xt_udiv32(u32 num, u32 den);
extern u32 xt_udivmod32_c(u32 num, u32 den, u32 *rem_out);
extern u32 xt_udiv64_32(u32 hi, u32 lo, u32 den);

static inline u32 mc_udiv32(u32 num, u32 den) {
    return xt_udiv32(num, den);
}

static inline u32 mc_udivmod32(u32 num, u32 den, u32 *rem_out) {
    return xt_udivmod32_c(num, den, rem_out);
}

static inline u32 mc_umod32(u32 num, u32 den) {
    u32 rem = 0;
    xt_udivmod32_c(num, den, &rem);
    return rem;
}

static inline u32 mc_udiv64_32(u32 hi, u32 lo, u32 den) {
    return xt_udiv64_32(hi, lo, den);
}

#else

static inline u32 mc_udiv32(u32 num, u32 den) {
    return den ? (num / den) : 0u;
}

static inline u32 mc_umod32(u32 num, u32 den) {
    return den ? (num % den) : 0u;
}

static inline u32 mc_udivmod32(u32 num, u32 den, u32 *rem_out) {
    if (!den) {
        if (rem_out) *rem_out = 0u;
        return 0u;
    }
    u32 q = num / den;
    if (rem_out) *rem_out = num - q * den;
    return q;
}

static inline u32 mc_udiv64_32(u32 hi, u32 lo, u32 den) {
    if (!den) return 0u;
    if (hi == 0u) return lo / den;
    u32 q = 0u;
    u32 r = 0u;
    for (u32 i = 0u; i < 64u; i++) {
        u32 r_carry = r >> 31;
        r = (r << 1) | (hi >> 31);
        hi = (hi << 1) | (lo >> 31);
        lo <<= 1;
        q <<= 1;
        if (r_carry || r >= den) {
            r -= den;
            q |= 1u;
        }
    }
    return q;
}

#endif /* ARCH_XTENSA */

#endif /* MC_TYPES_H */
