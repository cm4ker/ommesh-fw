/* ============================================================================
 * MeshCore Pure Assembly — Xtensa LX7 (ESP32-S3, Windowed ABI)
 * Constant-Time NIST P-256 (secp256r1) ECDH for BLE LE Secure Connections
 *
 * Compatible with BOTH qemu-xtensa-static (-cpu dc232b) AND ESP32-S3 silicon.
 * Uses ONLY core Xtensa ISA + `mull` (32x32->32 low); ZERO muluh/mulsh/quou/remu!
 *
 * Representation:
 *   Field elements F_p are 256-bit little-endian values stored as 16 x u16
 *   (32 bytes, 4-byte aligned) in Montgomery form (R = 2^256 mod p).
 *   Because p[0] = 0xFFFF, -p^-1 mod 2^16 == 1, so every 16-bit CIOS step
 *   has m = t[0] and max limb product+sum = 0xFFFF + 0xFFFF + 0xFFFF^2 = 0xFFFFFFFF
 *   (fits in a single u32 with ZERO 64-bit arithmetic and ZERO muluh!).
 *
 *   Projective points are 96 bytes: (X: +0, Y: +32, Z: +64) in Montgomery form.
 *   Point addition uses Renes-Costello-Batina (2015) Algorithm 4 (complete, a=-3).
 *   Scalar multiplication uses a constant-time 256-bit Montgomery ladder.
 *
 * Public API:
 *   u32 mc_p256_pubkey(const u8 *priv32_be, u8 *pub64_be)                -> 1=ok, 0=err
 *   u32 mc_p256_ecdh(const u8 *priv32_be, const u8 *peer_pub64_be,
 *                    u8 *dhkey32_be)                                     -> 1=ok, 0=err
 * ============================================================================ */

#include "rodata/p256_consts.inc"

    .section .rodata
    .align 4
.Lp256_p:         MC_P256_P
.Lp256_n:         MC_P256_N
.Lp256_p_minus_2: MC_P256_P_MINUS_2
.Lp256_one_m:     MC_P256_ONE_M
.Lp256_r2:        MC_P256_R2
.Lp256_b_m:       MC_P256_B_M
.Lp256_gx:        MC_P256_GX
.Lp256_gy:        MC_P256_GY
.Lp256_one:       MC_P256_FE_ONE
.Lp256_debug_pub: MC_P256_DEBUG_PUB

    .weak hal_cpu_boost_enter
    .weak hal_cpu_boost_exit

    .text

.macro S3_BOOST_ENTER
    movi    a8, hal_cpu_boost_enter
    beqz    a8, 98f
    callx8  a8
98:
.endm

.macro S3_BOOST_EXIT
    movi    a8, hal_cpu_boost_exit
    beqz    a8, 99f
    callx8  a8
99:
.endm

/* Helper: load effective stack address (sp + off) safely for any offset */
.macro LEA_SP_P256 reg, off
    .if (\off) == 0
        mov     \reg, sp
    .elseif (\off) >= -128 && (\off) <= 127
        addi    \reg, sp, (\off)
    .else
        movi    \reg, (\off)
        add     \reg, sp, \reg
    .endif
.endm

/* ============================================================================
 * INTERNAL UTILITIES
 * ============================================================================ */

/* void .Lp256_rev32(u8 *dst=a2, const u8 *src=a3)
 * Reverse 32 bytes (BE <-> LE). Unaligned-safe and aliasing-safe. */
    .align 4
.Lp256_rev32:
    entry   sp, 32
    mov     a4, a3
    addi    a5, a3, 31
    mov     a6, a2
    addi    a7, a2, 31
    movi    a8, 16
.Lrev32_loop:
    l8ui    a9, a4, 0
    l8ui    a10, a5, 0
    s8i     a9, a7, 0
    s8i     a10, a6, 0
    addi    a4, a4, 1
    addi    a5, a5, -1
    addi    a6, a6, 1
    addi    a7, a7, -1
    addi    a8, a8, -1
    bnez    a8, .Lrev32_loop
    retw.n

/* void .Lp256_copy32(u32 *dst=a2, const u32 *src=a3) */
    .align 4
.Lp256_copy32:
    entry   sp, 32
    movi    a4, 8
.Lcp32_loop:
    l32i    a5, a3, 0
    s32i    a5, a2, 0
    addi    a2, a2, 4
    addi    a3, a3, 4
    addi    a4, a4, -1
    bnez    a4, .Lcp32_loop
    retw.n

/* void .Lp256_zero32(u32 *dst=a2) */
    .align 4
.Lp256_zero32:
    entry   sp, 32
    movi    a3, 0
    s32i    a3, a2, 0
    s32i    a3, a2, 4
    s32i    a3, a2, 8
    s32i    a3, a2, 12
    s32i    a3, a2, 16
    s32i    a3, a2, 20
    s32i    a3, a2, 24
    s32i    a3, a2, 28
    retw.n

/* u32 .Lp256_is_zero(const u32 *a=a2) -> 1 if zero, 0 else (constant-time) */
    .align 4
.Lp256_is_zero:
    entry   sp, 32
    movi    a3, 0
    movi    a4, 8
.Liz_loop:
    l32i    a5, a2, 0
    or      a3, a3, a5
    addi    a2, a2, 4
    addi    a4, a4, -1
    bnez    a4, .Liz_loop
    /* Constant-time (a3 == 0) ? 1 : 0 */
    neg     a4, a3
    or      a3, a3, a4              /* bit 31 = 1 iff non-zero */
    srli    a3, a3, 31              /* 1 if non-zero, 0 if zero */
    movi    a2, 1
    sub     a2, a2, a3
    retw.n

/* u32 .Lp256_ct_eq(const u8 *a=a2, const u8 *b=a3, u32 len=a4) -> 1 if equal, 0 else */
    .align 4
.Lp256_ct_eq:
    entry   sp, 32
    movi    a5, 0
.Lcteq_loop:
    beqz    a4, .Lcteq_done
    l8ui    a6, a2, 0
    l8ui    a7, a3, 0
    xor     a6, a6, a7
    or      a5, a5, a6
    addi    a2, a2, 1
    addi    a3, a3, 1
    addi    a4, a4, -1
    j       .Lcteq_loop
.Lcteq_done:
    neg     a6, a5
    or      a5, a5, a6
    srli    a5, a5, 31
    movi    a2, 1
    sub     a2, a2, a5
    retw.n

/* u32 .Lp256_lt(const u16 *a=a2, const u16 *b=a3) -> 1 if a < b, 0 else (constant-time) */
    .align 4
.Lp256_lt:
    entry   sp, 32
    movi    a4, 0                   /* borrow: 0 or -1 */
    movi    a5, 16
.Llt_loop:
    l16ui   a6, a2, 0
    l16ui   a7, a3, 0
    sub     a6, a6, a7
    add     a6, a6, a4
    srai    a4, a6, 16
    addi    a2, a2, 2
    addi    a3, a3, 2
    addi    a5, a5, -1
    bnez    a5, .Llt_loop
    neg     a2, a4                  /* 1 if borrow==-1 (a<b), 0 if borrow==0 */
    retw.n

/* ============================================================================
 * FIELD ARITHMETIC F_p (16 x u16 limbs, Montgomery form, constant-time)
 * ============================================================================ */

/* void .Lp256_reduce_p(u16 *out=a2, const u16 *a=a3, u32 carry=a4)
 * If (carry != 0 || a >= P) out = a - P, else out = a.
 * Aliasing-safe (out may equal a). Locals: sub[32] at sp+0 -> frame 64. */
    .align 4
.Lp256_reduce_p:
    entry   sp, 64
    mov     a5, a3
    movi    a6, .Lp256_p
    mov     a7, sp
    movi    a8, 0                   /* borrow: 0 or -1 */
    movi    a9, 16
.Lredp_sub:
    l16ui   a10, a5, 0
    l16ui   a11, a6, 0
    sub     a10, a10, a11
    add     a10, a10, a8
    s16i    a10, a7, 0
    srai    a8, a10, 16
    addi    a5, a5, 2
    addi    a6, a6, 2
    addi    a7, a7, 2
    addi    a9, a9, -1
    bnez    a9, .Lredp_sub

    /* mask = (carry != 0 || borrow == 0) ? 0xFFFFFFFF : 0 */
    neg     a10, a4
    or      a4, a4, a10
    srai    a4, a4, 31              /* 0xFFFFFFFF if carry!=0, else 0 */
    movi    a10, -1
    xor     a8, a8, a10             /* ~borrow: 0xFFFFFFFF if borrow==0, else 0 */
    or      a4, a4, a8              /* mask */

    mov     a5, a3
    mov     a6, a2
    mov     a7, sp
    movi    a9, 8
.Lredp_sel:
    l32i    a10, a5, 0              /* a[w] */
    l32i    a11, a7, 0              /* sub[w] */
    xor     a11, a11, a10
    and     a11, a11, a4
    xor     a10, a10, a11
    s32i    a10, a6, 0
    addi    a5, a5, 4
    addi    a6, a6, 4
    addi    a7, a7, 4
    addi    a9, a9, -1
    bnez    a9, .Lredp_sel
    retw.n

/* void .Lp256_fe_add(u16 *out=a2, const u16 *a=a3, const u16 *b=a4)
 * Constant-time, aliasing-safe. */
    .align 4
.Lp256_fe_add:
    entry   sp, 32
    mov     a5, a2
    movi    a6, 0                   /* carry */
    movi    a7, 16
.Lfeadd_loop:
    l16ui   a8, a3, 0
    l16ui   a9, a4, 0
    add     a6, a6, a8
    add     a6, a6, a9
    s16i    a6, a5, 0
    srli    a6, a6, 16
    addi    a3, a3, 2
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a7, a7, -1
    bnez    a7, .Lfeadd_loop

    mov     a10, a2
    mov     a11, a2
    mov     a12, a6
    call8   .Lp256_reduce_p
    retw.n

/* void .Lp256_fe_sub(u16 *out=a2, const u16 *a=a3, const u16 *b=a4)
 * Constant-time, aliasing-safe. */
    .align 4
.Lp256_fe_sub:
    entry   sp, 32
    mov     a5, a2
    movi    a6, 0                   /* borrow: 0 or -1 */
    movi    a7, 16
.Lfesub_p1:
    l16ui   a8, a3, 0
    l16ui   a9, a4, 0
    sub     a8, a8, a9
    add     a8, a8, a6
    s16i    a8, a5, 0
    srai    a6, a8, 16
    addi    a3, a3, 2
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a7, a7, -1
    bnez    a7, .Lfesub_p1

    /* Add (P & mask) where mask = a6 (0 or 0xFFFFFFFF) */
    mov     a5, a2
    movi    a3, .Lp256_p
    movi    a4, 0                   /* carry */
    movi    a7, 16
.Lfesub_p2:
    l16ui   a8, a5, 0
    l16ui   a9, a3, 0
    and     a9, a9, a6
    add     a4, a4, a8
    add     a4, a4, a9
    s16i    a4, a5, 0
    srli    a4, a4, 16
    addi    a5, a5, 2
    addi    a3, a3, 2
    addi    a7, a7, -1
    bnez    a7, .Lfesub_p2
    retw.n

/* void .Lp256_mont_mul(u16 *out=a2, const u16 *a=a3, const u16 *b=a4)
 * 16-limb CIOS Montgomery multiplication: out = a * b * R^-1 mod p.
 * Pure `mull` (ZERO muluh!), constant-time, aliasing-safe.
 * Locals: t[0..17] (36B) at sp+0..35 -> frame 80. */
    .align 4
.Lp256_mont_mul:
    entry   sp, 80

    /* Zero t[0..17] (36 bytes) */
    movi    a6, 0
    s32i    a6, sp, 0
    s32i    a6, sp, 4
    s32i    a6, sp, 8
    s32i    a6, sp, 12
    s32i    a6, sp, 16
    s32i    a6, sp, 20
    s32i    a6, sp, 24
    s32i    a6, sp, 28
    s32i    a6, sp, 32

    movi    a14, .Lp256_p
    movi    a5, 16                  /* i = 0..15 */

.Lmm_outer:
    l16ui   a6, a3, 0               /* ai = a[i] */
    addi    a3, a3, 2

    /* Multiply-accumulate: t += ai * b */
    movi    a7, 0                   /* c = 0 */
    mov     a8, sp                  /* &t[j] */
    mov     a9, a4                  /* &b[j] */
    movi    a10, 16
.Lmm_mul_j:
    l16ui   a11, a8, 0              /* t[j] */
    l16ui   a12, a9, 0              /* b[j] */
    mull    a12, a6, a12            /* ai * b[j] <= 0xFFFE0001 */
    add     a11, a11, a7            /* t[j] + c <= 0x1FFFE */
    add     a11, a11, a12           /* v <= 0xFFFFFFFF (exact u32!) */
    s16i    a11, a8, 0
    srli    a7, a11, 16             /* c = v >> 16 */
    addi    a8, a8, 2
    addi    a9, a9, 2
    addi    a10, a10, -1
    bnez    a10, .Lmm_mul_j

    l16ui   a11, sp, 32             /* t[16] */
    add     a11, a11, a7
    s16i    a11, sp, 32
    srli    a13, a11, 16            /* t17 */

    /* Montgomery reduction: m = t[0], (t + m * P) >> 16
     * At j=0: t[0] + m * 0xFFFF = m * 2^16 -> low16=0, carry c = m! */
    l16ui   a6, sp, 0               /* m */
    mov     a7, a6                  /* c = m */
    mov     a8, sp                  /* &t[j-1], reads t[j] at +2 */
    addi    a9, a14, 2              /* &P[1] */
    movi    a10, 15                 /* j = 1..15 */
.Lmm_red_j:
    l16ui   a11, a8, 2              /* t[j] */
    l16ui   a12, a9, 0              /* P[j] */
    mull    a12, a6, a12            /* m * P[j] <= 0xFFFE0001 */
    add     a11, a11, a7
    add     a11, a11, a12           /* v <= 0xFFFFFFFF */
    s16i    a11, a8, 0              /* t[j-1] = v & 0xFFFF */
    srli    a7, a11, 16
    addi    a8, a8, 2
    addi    a9, a9, 2
    addi    a10, a10, -1
    bnez    a10, .Lmm_red_j

    l16ui   a11, sp, 32             /* t[16] */
    add     a11, a11, a7
    s16i    a11, sp, 30             /* t[15] */
    srli    a11, a11, 16
    add     a11, a11, a13           /* t17 + (v >> 16) */
    s16i    a11, sp, 32             /* t[16] */

    addi    a5, a5, -1
    bnez    a5, .Lmm_outer

    /* Final conditional reduction mod p into out */
    mov     a10, a2
    mov     a11, sp
    l16ui   a12, sp, 32
    call8   .Lp256_reduce_p
    retw.n

/* void .Lp256_fe_inv(u16 *out=a2, const u16 *a=a3)
 * Computes a^(p-2) mod p in Montgomery form (p-2 is public).
 * Locals: res(0, 32B), base(32, 32B) -> frame 96. */
    .align 4
.Lp256_fe_inv:
    entry   sp, 96

    /* res = ONE_M, base = *a */
    LEA_SP_P256 a10, 0
    movi    a11, .Lp256_one_m
    call8   .Lp256_copy32

    LEA_SP_P256 a10, 32
    mov     a11, a3
    call8   .Lp256_copy32

    movi    a4, .Lp256_p_minus_2
    movi    a5, 0                   /* bit_idx = 0..255 */
    movi    a6, 256
.Linv_loop:
    extui   a7, a5, 3, 5            /* byte_idx = bit_idx >> 3 */
    add     a7, a4, a7
    l8ui    a7, a7, 0
    extui   a8, a5, 0, 3            /* bit_off = bit_idx & 7 */
    ssr     a8
    srl     a7, a7
    bbci    a7, 0, .Linv_sq

    /* res = res * base */
    LEA_SP_P256 a10, 0
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 32
    call8   .Lp256_mont_mul

.Linv_sq:
    /* base = base * base */
    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 32
    call8   .Lp256_mont_mul

    addi    a5, a5, 1
    blt     a5, a6, .Linv_loop

    mov     a10, a2
    LEA_SP_P256 a11, 0
    call8   .Lp256_copy32
    retw.n

/* ============================================================================
 * COMPLETE PROJECTIVE POINT ARITHMETIC (Renes-Costello-Batina Alg. 4, a=-3)
 * Point layout (96 bytes): X(+0), Y(+32), Z(+64) in Montgomery form.
 * ============================================================================ */

/* void .Lp256_point_cswap(Point *a=a2, Point *b=a3, u32 swap=a4)
 * Constant-time conditional swap of two 96-byte projective points. */
    .align 4
.Lp256_point_cswap:
    entry   sp, 32
    extui   a4, a4, 0, 1
    neg     a4, a4                  /* mask = 0 or 0xFFFFFFFF */
    movi    a5, 24                  /* 96 bytes = 24 words */
.Lpcs_loop:
    l32i    a6, a2, 0
    l32i    a7, a3, 0
    xor     a8, a6, a7
    and     a8, a8, a4
    xor     a6, a6, a8
    xor     a7, a7, a8
    s32i    a6, a2, 0
    s32i    a7, a3, 0
    addi    a2, a2, 4
    addi    a3, a3, 4
    addi    a5, a5, -1
    bnez    a5, .Lpcs_loop
    retw.n

/* void .Lp256_point_add(Point *out=a2, const Point *p1=a3, const Point *p2=a4)
 * Complete projective addition (works for doubling, infinity, aliasing out==p1/p2).
 * Locals (256B):
 *   t0(+0), t1(+32), t2(+64), t3(+96), t4(+128), x3(+160), y3(+192), z3(+224)
 * Frame: 256 + 32 = 288. */
    .align 4
.Lp256_point_add:
    entry   sp, 288

    /* t0 = x1 * x2 */
    LEA_SP_P256 a10, 0
    mov     a11, a3
    mov     a12, a4
    call8   .Lp256_mont_mul

    /* t1 = y1 * y2 */
    LEA_SP_P256 a10, 32
    addi    a11, a3, 32
    addi    a12, a4, 32
    call8   .Lp256_mont_mul

    /* t2 = z1 * z2 */
    LEA_SP_P256 a10, 64
    addi    a11, a3, 64
    addi    a12, a4, 64
    call8   .Lp256_mont_mul

    /* t3 = x1 + y1; t4 = x2 + y2; t3 = t3 * t4 */
    LEA_SP_P256 a10, 96
    mov     a11, a3
    addi    a12, a3, 32
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 128
    mov     a11, a4
    addi    a12, a4, 32
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 96
    LEA_SP_P256 a11, 96
    LEA_SP_P256 a12, 128
    call8   .Lp256_mont_mul

    /* t4 = t0 + t1; t3 = t3 - t4 */
    LEA_SP_P256 a10, 128
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 32
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 96
    LEA_SP_P256 a11, 96
    LEA_SP_P256 a12, 128
    call8   .Lp256_fe_sub

    /* t4 = y1 + z1; x3 = y2 + z2; t4 = t4 * x3 */
    LEA_SP_P256 a10, 128
    addi    a11, a3, 32
    addi    a12, a3, 64
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 160
    addi    a11, a4, 32
    addi    a12, a4, 64
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 128
    LEA_SP_P256 a11, 128
    LEA_SP_P256 a12, 160
    call8   .Lp256_mont_mul

    /* x3 = t1 + t2; t4 = t4 - x3 */
    LEA_SP_P256 a10, 160
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 64
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 128
    LEA_SP_P256 a11, 128
    LEA_SP_P256 a12, 160
    call8   .Lp256_fe_sub

    /* x3 = x1 + z1; y3 = x2 + z2; x3 = x3 * y3 */
    LEA_SP_P256 a10, 160
    mov     a11, a3
    addi    a12, a3, 64
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 192
    mov     a11, a4
    addi    a12, a4, 64
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 160
    LEA_SP_P256 a11, 160
    LEA_SP_P256 a12, 192
    call8   .Lp256_mont_mul

    /* y3 = t0 + t2; y3 = x3 - y3 */
    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 64
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 160
    LEA_SP_P256 a12, 192
    call8   .Lp256_fe_sub

    /* z3 = B_M * t2 */
    LEA_SP_P256 a10, 224
    movi    a11, .Lp256_b_m
    LEA_SP_P256 a12, 64
    call8   .Lp256_mont_mul

    /* x3 = y3 - z3; z3 = x3 + x3; x3 = x3 + z3 */
    LEA_SP_P256 a10, 160
    LEA_SP_P256 a11, 192
    LEA_SP_P256 a12, 224
    call8   .Lp256_fe_sub

    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 160
    LEA_SP_P256 a12, 160
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 160
    LEA_SP_P256 a11, 160
    LEA_SP_P256 a12, 224
    call8   .Lp256_fe_add

    /* z3 = t1 - x3; x3 = t1 + x3 */
    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 160
    call8   .Lp256_fe_sub

    LEA_SP_P256 a10, 160
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 160
    call8   .Lp256_fe_add

    /* y3 = B_M * y3 */
    LEA_SP_P256 a10, 192
    movi    a11, .Lp256_b_m
    LEA_SP_P256 a12, 192
    call8   .Lp256_mont_mul

    /* t1 = t2 + t2; t2 = t1 + t2 */
    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 64
    LEA_SP_P256 a12, 64
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 64
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 64
    call8   .Lp256_fe_add

    /* y3 = y3 - t2; y3 = y3 - t0 */
    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 192
    LEA_SP_P256 a12, 64
    call8   .Lp256_fe_sub

    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 192
    LEA_SP_P256 a12, 0
    call8   .Lp256_fe_sub

    /* t1 = y3 + y3; y3 = t1 + y3 */
    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 192
    LEA_SP_P256 a12, 192
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 192
    call8   .Lp256_fe_add

    /* t1 = t0 + t0; t0 = t1 + t0; t0 = t0 - t2 */
    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 0
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 0
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 0
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 0
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 64
    call8   .Lp256_fe_sub

    /* t1 = t4 * y3; t2 = t0 * y3 */
    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 128
    LEA_SP_P256 a12, 192
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 64
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 192
    call8   .Lp256_mont_mul

    /* y3 = x3 * z3; y3 = y3 + t2 */
    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 160
    LEA_SP_P256 a12, 224
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 192
    LEA_SP_P256 a12, 64
    call8   .Lp256_fe_add

    /* x3 = t3 * x3; x3 = x3 - t1 */
    LEA_SP_P256 a10, 160
    LEA_SP_P256 a11, 96
    LEA_SP_P256 a12, 160
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 160
    LEA_SP_P256 a11, 160
    LEA_SP_P256 a12, 32
    call8   .Lp256_fe_sub

    /* z3 = t4 * z3; t1 = t3 * t0; z3 = z3 + t1 */
    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 128
    LEA_SP_P256 a12, 224
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 96
    LEA_SP_P256 a12, 0
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 224
    LEA_SP_P256 a12, 32
    call8   .Lp256_fe_add

    /* Copy (x3, y3, z3) -> out */
    mov     a10, a2
    LEA_SP_P256 a11, 160
    call8   .Lp256_copy32

    addi    a10, a2, 32
    LEA_SP_P256 a11, 192
    call8   .Lp256_copy32

    addi    a10, a2, 64
    LEA_SP_P256 a11, 224
    call8   .Lp256_copy32
    retw.n

/* u32 .Lp256_scalar_mul(Fe *out_x=a2, Fe *out_y=a3, const u8 *k_be=a4, const Point *p=a5)
 * Constant-time 256-bit Montgomery ladder. Outputs standard-form LE (out_x, out_y).
 * Returns 1 if non-infinity (Z != 0), 0 if infinity.
 * Locals (256B): r0(0, 96B), r1(96, 96B), zi(192, 32B), tmp(224, 32B) -> frame 288. */
    .align 4
.Lp256_scalar_mul:
    entry   sp, 288

    /* r0 = (0, ONE_M, 0) (point at infinity) */
    LEA_SP_P256 a10, 0
    call8   .Lp256_zero32
    LEA_SP_P256 a10, 32
    movi    a11, .Lp256_one_m
    call8   .Lp256_copy32
    LEA_SP_P256 a10, 64
    call8   .Lp256_zero32

    /* r1 = p (96 bytes = 3 x 32B) */
    LEA_SP_P256 a10, 96
    mov     a11, a5
    call8   .Lp256_copy32
    LEA_SP_P256 a10, 128
    addi    a11, a5, 32
    call8   .Lp256_copy32
    LEA_SP_P256 a10, 160
    addi    a11, a5, 64
    call8   .Lp256_copy32

    /* Loop bit_pos = 0..255 (MSB first: byte = bit_pos>>3, bit = 7-(bit_pos&7))
     * Only a2..a7 are preserved across call8! Reuse a5 for current bit b. */
    movi    a6, 0                   /* bit_pos = 0..255 */
    movi    a7, 256
.Lsm_bit:
    extui   a8, a6, 3, 5            /* byte_idx = bit_pos >> 3 */
    add     a8, a4, a8
    l8ui    a8, a8, 0               /* byte = k_be[byte_idx] */
    extui   a9, a6, 0, 3            /* bit_pos & 7 */
    movi    a10, 7
    sub     a9, a10, a9             /* shift = 7 - (bit_pos & 7) */
    ssr     a9
    srl     a8, a8
    extui   a5, a8, 0, 1            /* b = (byte >> shift) & 1 (saved in a5!) */

    /* cswap(r0, r1, b) */
    LEA_SP_P256 a10, 0
    LEA_SP_P256 a11, 96
    mov     a12, a5
    call8   .Lp256_point_cswap

    /* r1 = point_add(r0, r1) */
    LEA_SP_P256 a10, 96
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 96
    call8   .Lp256_point_add

    /* r0 = point_add(r0, r0) */
    LEA_SP_P256 a10, 0
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 0
    call8   .Lp256_point_add

    /* cswap(r0, r1, b) */
    LEA_SP_P256 a10, 0
    LEA_SP_P256 a11, 96
    mov     a12, a5
    call8   .Lp256_point_cswap

    addi    a6, a6, 1
    blt     a6, a7, .Lsm_bit

    /* Reject infinity (r0.Z == 0) */
    LEA_SP_P256 a10, 64
    call8   .Lp256_is_zero
    bnez    a10, .Lsm_fail

    /* zi = fe_inv(r0.Z) */
    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 64
    call8   .Lp256_fe_inv

    /* out_x = from_mont(mont_mul(r0.X, zi)) */
    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 0
    LEA_SP_P256 a12, 192
    call8   .Lp256_mont_mul

    mov     a10, a2
    LEA_SP_P256 a11, 224
    movi    a12, .Lp256_one
    call8   .Lp256_mont_mul

    /* out_y = from_mont(mont_mul(r0.Y, zi)) */
    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 192
    call8   .Lp256_mont_mul

    mov     a10, a3
    LEA_SP_P256 a11, 224
    movi    a12, .Lp256_one
    call8   .Lp256_mont_mul

    movi    a2, 1
    retw.n

.Lsm_fail:
    movi    a2, 0
    retw.n

/* ============================================================================
 * PUBLIC API
 * ============================================================================ */

/* ----------------------------------------------------------------------------
 * u32 mc_p256_pubkey(const u8 *priv32_be, u8 *pub64_be)
 *   a2 = priv32_be, a3 = pub64_be
 *   Returns 1 on success, 0 if priv == 0 or priv >= N.
 * Locals (192B): d(0, 32B), G_m(32, 96B), ox(128, 32B), oy(160, 32B)
 * Frame: 192 + 32 = 224.
 * ---------------------------------------------------------------------------- */
    .global mc_p256_pubkey
    .align 4
    .type mc_p256_pubkey, @function
mc_p256_pubkey:
    entry   sp, 224

    /* d = from_be(priv32_be); check 1 <= d < N */
    LEA_SP_P256 a10, 0
    mov     a11, a2
    call8   .Lp256_rev32

    LEA_SP_P256 a10, 0
    call8   .Lp256_is_zero
    bnez    a10, .Lpub_fail_nb

    LEA_SP_P256 a10, 0
    movi    a11, .Lp256_n
    call8   .Lp256_lt
    beqz    a10, .Lpub_fail_nb

    S3_BOOST_ENTER

    /* G_m = (to_mont(GX), to_mont(GY), ONE_M) */
    LEA_SP_P256 a10, 32
    movi    a11, .Lp256_gx
    movi    a12, .Lp256_r2
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 64
    movi    a11, .Lp256_gy
    movi    a12, .Lp256_r2
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 96
    movi    a11, .Lp256_one_m
    call8   .Lp256_copy32

    /* (ox, oy) = scalar_mul(priv32_be, G_m) */
    LEA_SP_P256 a10, 128
    LEA_SP_P256 a11, 160
    mov     a12, a2
    LEA_SP_P256 a13, 32
    call8   .Lp256_scalar_mul
    beqz    a10, .Lpub_fail

    /* Encode pub64_be = to_be(ox) || to_be(oy) */
    mov     a10, a3
    LEA_SP_P256 a11, 128
    call8   .Lp256_rev32

    addi    a10, a3, 32
    LEA_SP_P256 a11, 160
    call8   .Lp256_rev32

    /* Zeroize secret copy d on stack */
    LEA_SP_P256 a10, 0
    call8   .Lp256_zero32

    S3_BOOST_EXIT
    movi    a2, 1
    retw.n

.Lpub_fail:
    S3_BOOST_EXIT
.Lpub_fail_nb:
    LEA_SP_P256 a10, 0
    call8   .Lp256_zero32
    movi    a2, 0
    retw.n
    .size mc_p256_pubkey, .-mc_p256_pubkey

/* ----------------------------------------------------------------------------
 * u32 mc_p256_ecdh(const u8 *priv32_be, const u8 *peer_pub64_be, u8 *dhkey32_be)
 *   a2 = priv32_be, a3 = peer_pub64_be, a4 = dhkey32_be
 *   Returns 1 on success, 0 on any invalid input:
 *     - d == 0 or d >= N
 *     - peer_pub64 == Bluetooth DEBUG_PUBLIC_KEY
 *     - peer_pub64 == own public key ([d]G)
 *     - peer x >= P or y >= P
 *     - point at infinity or off-curve (y^2 != x^3 - 3x + b mod p)
 * Locals (320B):
 *   d(0, 32B), px(32, 32B), py(64, 32B), P_m(96, 96B),
 *   t0(192, 32B), t1(224, 32B), own_pub(256, 64B)
 * Frame: 320 + 32 = 352.
 * ---------------------------------------------------------------------------- */
    .global mc_p256_ecdh
    .align 4
    .type mc_p256_ecdh, @function
mc_p256_ecdh:
    entry   sp, 352

    /* 1. Validate secret scalar 1 <= d < N */
    LEA_SP_P256 a10, 0
    mov     a11, a2
    call8   .Lp256_rev32

    LEA_SP_P256 a10, 0
    call8   .Lp256_is_zero
    bnez    a10, .Lecdh_fail_nb

    LEA_SP_P256 a10, 0
    movi    a11, .Lp256_n
    call8   .Lp256_lt
    beqz    a10, .Lecdh_fail_nb

    /* 2. Reject Bluetooth DEBUG_PUBLIC_KEY */
    mov     a10, a3
    movi    a11, .Lp256_debug_pub
    movi    a12, 64
    call8   .Lp256_ct_eq
    bnez    a10, .Lecdh_fail_nb

    /* 3. Parse peer_pub64_be -> px, py; validate px < P and py < P */
    LEA_SP_P256 a10, 32
    mov     a11, a3
    call8   .Lp256_rev32

    LEA_SP_P256 a10, 64
    addi    a11, a3, 32
    call8   .Lp256_rev32

    LEA_SP_P256 a10, 32
    movi    a11, .Lp256_p
    call8   .Lp256_lt
    beqz    a10, .Lecdh_fail_nb

    LEA_SP_P256 a10, 64
    movi    a11, .Lp256_p
    call8   .Lp256_lt
    beqz    a10, .Lecdh_fail_nb

    S3_BOOST_ENTER

    /* 4. Convert peer point to Montgomery form P_m = (xm, ym, ONE_M) */
    LEA_SP_P256 a10, 96
    LEA_SP_P256 a11, 32
    movi    a12, .Lp256_r2
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 128
    LEA_SP_P256 a11, 64
    movi    a12, .Lp256_r2
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 160
    movi    a11, .Lp256_one_m
    call8   .Lp256_copy32

    /* 5. Verify on curve: y^2 == x^3 - 3x + b (mod p)
     *    (Also rejects (0,0) since 0 != b mod p) */
    /* t0 = lhs = ym^2 */
    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 128
    LEA_SP_P256 a12, 128
    call8   .Lp256_mont_mul

    /* t1 = x2 = xm^2; t1 = x3 = x2 * xm */
    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 96
    LEA_SP_P256 a12, 96
    call8   .Lp256_mont_mul

    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 224
    LEA_SP_P256 a12, 96
    call8   .Lp256_mont_mul

    /* px = 3 * xm (reuse px slot at sp+32) */
    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 96
    LEA_SP_P256 a12, 96
    call8   .Lp256_fe_add

    LEA_SP_P256 a10, 32
    LEA_SP_P256 a11, 32
    LEA_SP_P256 a12, 96
    call8   .Lp256_fe_add

    /* t1 = x3 - 3x + B_M */
    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 224
    LEA_SP_P256 a12, 32
    call8   .Lp256_fe_sub

    LEA_SP_P256 a10, 224
    LEA_SP_P256 a11, 224
    movi    a12, .Lp256_b_m
    call8   .Lp256_fe_add

    /* Check lhs (t0) == rhs (t1) */
    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 224
    movi    a12, 32
    call8   .Lp256_ct_eq
    beqz    a10, .Lecdh_fail

    /* 6. Reject own public key ([d]G == peer_pub64_be) */
    mov     a10, a2
    LEA_SP_P256 a11, 256
    call8   mc_p256_pubkey
    beqz    a10, .Lecdh_fail

    mov     a10, a3
    LEA_SP_P256 a11, 256
    movi    a12, 64
    call8   .Lp256_ct_eq
    bnez    a10, .Lecdh_fail

    /* 7. Compute shared point (sx, sy) = [d] * P_m into (t0, t1) */
    LEA_SP_P256 a10, 192
    LEA_SP_P256 a11, 224
    mov     a12, a2
    LEA_SP_P256 a13, 96
    call8   .Lp256_scalar_mul
    beqz    a10, .Lecdh_fail

    /* Write dhkey32_be = to_be(sx) */
    mov     a10, a4
    LEA_SP_P256 a11, 192
    call8   .Lp256_rev32

    /* Zeroize secret stack data */
    LEA_SP_P256 a10, 0
    call8   .Lp256_zero32
    LEA_SP_P256 a10, 192
    call8   .Lp256_zero32
    LEA_SP_P256 a10, 224
    call8   .Lp256_zero32

    S3_BOOST_EXIT
    movi    a2, 1
    retw.n

.Lecdh_fail:
    S3_BOOST_EXIT
.Lecdh_fail_nb:
    LEA_SP_P256 a10, 0
    call8   .Lp256_zero32
    movi    a2, 0
    retw.n
    .size mc_p256_ecdh, .-mc_p256_ecdh
