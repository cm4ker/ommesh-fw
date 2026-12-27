/* ============================================================================
 * MeshCore Pure Assembly — Xtensa LX7 (ESP32-S3, Windowed ABI)
 * Full Ed25519 + X25519 (Curve25519 / orlp/ed25519 expanded key format)
 *
 * Compatible with BOTH qemu-xtensa-static (-cpu dc232b) AND ESP32-S3 silicon.
 * Uses ONLY core Xtensa ISA + `mull` (32x32->32 low); ZERO muluh/mulsh/quou/remu!
 *
 * Field representation (F_{2^255 - 19}):
 *   16 unsigned 16-bit limbs (u16[16], 32 bytes, 4-byte aligned),
 *   invariant 0 <= limb[i] <= 65535, reduced modulo 2^256 - 38 during arithmetic
 *   and canonically reduced into [0, p-1] by .Lfe_reduce.
 *   Because limbs are u16, every limb*limb product fits in u32 via a single `mull`.
 *
 * Edwards extended point representation (128 bytes):
 *   +0: X (32B), +32: Y (32B), +64: Z (32B), +96: T (32B)
 * ============================================================================ */

#include "rodata/ed25519_consts.inc"

    .section .rodata
    .align 4
.Lfe_p:      MC_ED25519_FE_P
.Lfe_d:      MC_ED25519_FE_D
.Lfe_2d:     MC_ED25519_FE_2D
.Lfe_sqrtm1: MC_ED25519_FE_SQRTM1
.Lfe_bx:     MC_ED25519_FE_BX
.Lfe_by:     MC_ED25519_FE_BY
.Lfe_bt:     MC_ED25519_FE_BT
.Lfe_a24:    MC_ED25519_FE_A24
.Lsc_l:      MC_ED25519_SC_L
.Lsc_l_shl3: MC_ED25519_SC_L_SHL3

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
.macro LEA_SP reg, off
    .if (\off) == 0
        mov     \reg, sp
    .elseif (\off) >= -128 && (\off) <= 127
        addi    \reg, sp, (\off)
    .else
        movi    \reg, (\off)
        add     \reg, sp, \reg
    .endif
.endm

/* Helper: 64-bit unsigned add (r_lo, r_hi) += (b_lo, b_hi). r_lo != b_lo. */
.macro ADD64_ED r_lo, r_hi, b_lo, b_hi
    add     \r_lo, \r_lo, \b_lo
    add     \r_hi, \r_hi, \b_hi
    bgeu    \r_lo, \b_lo, 92f
    addi    \r_hi, \r_hi, 1
92:
.endm

/* ============================================================================
 * FIELD ARITHMETIC F_{2^255 - 19}
 * ============================================================================ */

    .align 4
.Lfe_zero:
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

    .align 4
.Lfe_one:
    entry   sp, 32
    movi    a3, 1
    s32i    a3, a2, 0
    movi    a3, 0
    s32i    a3, a2, 4
    s32i    a3, a2, 8
    s32i    a3, a2, 12
    s32i    a3, a2, 16
    s32i    a3, a2, 20
    s32i    a3, a2, 24
    s32i    a3, a2, 28
    retw.n

    .align 4
.Lfe_copy:
    entry   sp, 32
    movi    a4, 8
.Lfe_copy_loop:
    l32i    a5, a3, 0
    s32i    a5, a2, 0
    addi    a2, a2, 4
    addi    a3, a3, 4
    addi    a4, a4, -1
    bnez    a4, .Lfe_copy_loop
    retw.n

/* Constant-time conditional swap of two 32-byte field elements (a4 = 0 or 1) */
    .align 4
.Lfe_cswap:
    entry   sp, 32
    extui   a4, a4, 0, 1
    neg     a4, a4                  /* mask = 0 or 0xffffffff */
    movi    a5, 8
.Lfe_cswap_loop:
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
    bnez    a5, .Lfe_cswap_loop
    retw.n

/* fe_add(out=a2, a=a3, b=a4): aliasing-safe, constant-time, preserves u16 invariant */
    .align 4
.Lfe_add:
    entry   sp, 32
    mov     a5, a2                  /* out ptr */
    movi    a6, 0                   /* carry */
    movi    a7, 16
.Lfe_add_p1:
    l16ui   a8, a3, 0
    l16ui   a9, a4, 0
    add     a6, a6, a8
    add     a6, a6, a9
    s16i    a6, a5, 0
    extui   a6, a6, 16, 16
    addi    a3, a3, 2
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a7, a7, -1
    bnez    a7, .Lfe_add_p1

    /* Fold carry * 38 across out[0..15] */
    movi    a8, 38
    mull    a6, a6, a8
    mov     a5, a2
    movi    a7, 16
.Lfe_add_p2:
    l16ui   a9, a5, 0
    add     a6, a6, a9
    s16i    a6, a5, 0
    extui   a6, a6, 16, 16
    addi    a5, a5, 2
    addi    a7, a7, -1
    bnez    a7, .Lfe_add_p2

    /* Final fold (cannot overflow limb 0) */
    mull    a6, a6, a8
    l16ui   a9, a2, 0
    add     a9, a9, a6
    s16i    a9, a2, 0
    retw.n

/* fe_sub(out=a2, a=a3, b=a4): aliasing-safe, constant-time, preserves u16 invariant */
    .align 4
.Lfe_sub:
    entry   sp, 32
    mov     a5, a2
    movi    a6, 0                   /* signed borrow: 0 or -1 */
    movi    a7, 16
.Lfe_sub_p1:
    l16ui   a8, a3, 0
    l16ui   a9, a4, 0
    sub     a8, a8, a9
    add     a8, a8, a6
    s16i    a8, a5, 0
    srai    a6, a8, 16              /* 0 or -1 */
    addi    a3, a3, 2
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a7, a7, -1
    bnez    a7, .Lfe_sub_p1

    /* If borrow == -1, subtract 38 from out[0..15] (i.e. add 2p = 2^256 - 38) */
    neg     a6, a6                  /* 0 or 1 */
    movi    a8, 38
    mull    a6, a6, a8              /* 0 or 38 */
    l16ui   a9, a2, 0
    sub     a9, a9, a6
    s16i    a9, a2, 0
    srai    a6, a9, 16              /* borrow: 0 or -1 */

    addi    a5, a2, 2
    movi    a7, 15
.Lfe_sub_p2:
    l16ui   a9, a5, 0
    add     a9, a9, a6
    s16i    a9, a5, 0
    srai    a6, a9, 16
    addi    a5, a5, 2
    addi    a7, a7, -1
    bnez    a7, .Lfe_sub_p2

    /* Second borrow fold (cannot borrow out of out[0]) */
    neg     a6, a6
    mull    a6, a6, a8
    l16ui   a9, a2, 0
    sub     a9, a9, a6
    s16i    a9, a2, 0
    retw.n

/* fe_mul(out=a2, a=a3, b=a4): pure `mull` cyclic convolution mod (2^256 - 38).
 * Locals: tmp[16] at sp+0..31 (32B) -> frame 64. Aliasing-safe. */
    .align 4
.Lfe_mul:
    entry   sp, 64

    movi    a5, 0                   /* k2 = 0, 2, ..., 30 */
    movi    a6, 0                   /* acc_lo */
    movi    a7, 0                   /* acc_hi */

.Lfe_mul_k:
    /* S_high = sum_{i=k+1..15} a[i] * b[k+16-i] into (a8, a9) */
    movi    a8, 0
    movi    a9, 0
    movi    a12, 30
    sub     a12, a12, a5            /* (15 - k) * 2 */
    beqz    a12, .Lfe_mul_low       /* if k == 15, S_high is empty */

    srli    a12, a12, 1             /* count = 15 - k */
    add     a10, a3, a5
    addi    a10, a10, 2             /* &a[k + 1] */
    addi    a11, a4, 30             /* &b[15] */
.Lfe_mul_hi_loop:
    l16ui   a13, a10, 0
    l16ui   a14, a11, 0
    mull    a13, a13, a14           /* u16 * u16 fits in u32! */
    add     a8, a8, a13
    bgeu    a8, a13, .Lfe_mul_hi_nc
    addi    a9, a9, 1
.Lfe_mul_hi_nc:
    addi    a10, a10, 2
    addi    a11, a11, -2
    addi    a12, a12, -1
    bnez    a12, .Lfe_mul_hi_loop

    /* acc += 38 * (a8, a9) = (<<1) + (<<2) + (<<5) */
    /* x2 = (a8, a9) << 1 -> (a10, a11) */
    extui   a11, a8, 31, 1
    slli    a12, a9, 1
    or      a11, a11, a12
    slli    a10, a8, 1
    ADD64_ED a6, a7, a10, a11

    /* x4 = x2 << 1 -> (a10, a11) */
    extui   a12, a10, 31, 1
    slli    a11, a11, 1
    or      a11, a11, a12
    slli    a10, a10, 1
    ADD64_ED a6, a7, a10, a11

    /* x32 = x4 << 3 -> (a10, a11) */
    extui   a12, a10, 29, 3
    slli    a11, a11, 3
    or      a11, a11, a12
    slli    a10, a10, 3
    ADD64_ED a6, a7, a10, a11

.Lfe_mul_low:
    /* S_low = sum_{i=0..k} a[i] * b[k-i] added directly into (a6, a7) */
    mov     a10, a3                 /* &a[0] */
    add     a11, a4, a5             /* &b[k] */
    srli    a12, a5, 1
    addi    a12, a12, 1             /* count = k + 1 */
.Lfe_mul_lo_loop:
    l16ui   a13, a10, 0
    l16ui   a14, a11, 0
    mull    a13, a13, a14
    add     a6, a6, a13
    bgeu    a6, a13, .Lfe_mul_lo_nc
    addi    a7, a7, 1
.Lfe_mul_lo_nc:
    addi    a10, a10, 2
    addi    a11, a11, -2
    addi    a12, a12, -1
    bnez    a12, .Lfe_mul_lo_loop

    /* tmp[k] = acc_lo & 0xffff; acc >>= 16 */
    add     a10, sp, a5
    s16i    a6, a10, 0
    ssai    16
    src     a6, a7, a6
    extui   a7, a7, 16, 16

    addi    a5, a5, 2
    bnei    a5, 32, .Lfe_mul_k

    /* Fold top carry (< 2^26) * 38 (< 2^31) across tmp[0..15] */
    movi    a8, 38
    mull    a6, a6, a8
    mov     a10, sp
    movi    a11, 16
.Lfe_mul_carry:
    l16ui   a12, a10, 0
    add     a6, a6, a12
    s16i    a6, a10, 0
    extui   a6, a6, 16, 16
    addi    a10, a10, 2
    addi    a11, a11, -1
    bnez    a11, .Lfe_mul_carry

    /* Final carry (0 or 1) * 38 into tmp[0..1] (mathematically cannot overflow tmp[1]) */
    mull    a6, a6, a8
    l16ui   a12, sp, 0
    add     a6, a6, a12
    s16i    a6, sp, 0
    extui   a6, a6, 16, 16
    l16ui   a12, sp, 2
    add     a6, a6, a12
    s16i    a6, sp, 2

    /* Copy 32 bytes tmp -> out */
    mov     a10, sp
    mov     a11, a2
    movi    a12, 8
.Lfe_mul_out:
    l32i    a13, a10, 0
    s32i    a13, a11, 0
    addi    a10, a10, 4
    addi    a11, a11, 4
    addi    a12, a12, -1
    bnez    a12, .Lfe_mul_out

    retw.n

/* fe_sq_n(out=a2, in=a3, n=a4): out = in^(2^n) */
    .align 4
.Lfe_sq_n:
    entry   sp, 32
    beq     a2, a3, .Lfe_sq_n_loop
    mov     a10, a2
    mov     a11, a3
    call8   .Lfe_copy
.Lfe_sq_n_loop:
    beqz    a4, .Lfe_sq_n_done
    mov     a10, a2
    mov     a11, a2
    mov     a12, a2
    call8   .Lfe_mul
    addi    a4, a4, -1
    j       .Lfe_sq_n_loop
.Lfe_sq_n_done:
    retw.n

/* fe_reduce(a=a2): constant-time in-place canonical reduction into [0, p-1]
 * Locals: tmp[32] at sp+0 -> frame 64. */
    .align 4
.Lfe_reduce:
    entry   sp, 64
    movi    a3, 2                   /* 2 conditional subtractions of p */
.Lfe_red_pass:
    mov     a4, a2                  /* a ptr */
    movi    a5, .Lfe_p              /* p ptr */
    mov     a6, sp                  /* tmp ptr */
    movi    a7, 0                   /* borrow (0 or -1) */
    movi    a8, 16
.Lfe_red_sub:
    l16ui   a9, a4, 0
    l16ui   a10, a5, 0
    sub     a9, a9, a10
    add     a9, a9, a7
    s16i    a9, a6, 0
    srai    a7, a9, 16
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a6, a6, 2
    addi    a8, a8, -1
    bnez    a8, .Lfe_red_sub

    /* mask = (borrow == 0) ? 0xffffffff : 0  <=>  borrow ^ -1 */
    movi    a8, -1
    xor     a7, a7, a8

    mov     a4, a2
    mov     a6, sp
    movi    a8, 8
.Lfe_red_sel:
    l32i    a9, a4, 0
    l32i    a10, a6, 0
    xor     a10, a10, a9
    and     a10, a10, a7
    xor     a9, a9, a10
    s32i    a9, a4, 0
    addi    a4, a4, 4
    addi    a6, a6, 4
    addi    a8, a8, -1
    bnez    a8, .Lfe_red_sel

    addi    a3, a3, -1
    bnez    a3, .Lfe_red_pass
    retw.n

/* fe_is_zero(a=a2) -> u32 (1 if canonical a == 0, else 0) */
    .align 4
.Lfe_is_zero:
    entry   sp, 64
    mov     a10, sp
    mov     a11, a2
    call8   .Lfe_copy
    mov     a10, sp
    call8   .Lfe_reduce

    movi    a4, 0
    mov     a5, sp
    movi    a6, 8
.Lfe_iz_loop:
    l32i    a7, a5, 0
    or      a4, a4, a7
    addi    a5, a5, 4
    addi    a6, a6, -1
    bnez    a6, .Lfe_iz_loop

    movi    a2, 0
    bnez    a4, .Lfe_iz_done
    movi    a2, 1
.Lfe_iz_done:
    retw.n

/* fe_tobytes(out32=a2, a=a3): canonical 32-byte LE encoding (unaligned safe) */
    .align 4
.Lfe_tobytes:
    entry   sp, 64
    mov     a10, sp
    mov     a11, a3
    call8   .Lfe_copy
    mov     a10, sp
    call8   .Lfe_reduce

    mov     a4, sp
    mov     a5, a2
    movi    a6, 16
.Lfe_tb_loop:
    l16ui   a7, a4, 0
    s8i     a7, a5, 0
    extui   a8, a7, 8, 8
    s8i     a8, a5, 1
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a6, a6, -1
    bnez    a6, .Lfe_tb_loop
    retw.n

/* fe_frombytes_check(out=a2, in32=a3) -> u32 (1 if decoded y < p, else 0) */
    .align 4
.Lfe_frombytes_check:
    entry   sp, 32
    mov     a4, a2
    mov     a5, a3
    movi    a6, 16
.Lfe_fb_loop:
    l8ui    a7, a5, 0
    l8ui    a8, a5, 1
    slli    a8, a8, 8
    or      a7, a7, a8
    s16i    a7, a4, 0
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a6, a6, -1
    bnez    a6, .Lfe_fb_loop

    /* Mask bit 255 (sign bit of Edwards point) */
    l16ui   a7, a2, 30
    extui   a7, a7, 0, 15
    s16i    a7, a2, 30

    /* Check out < p by computing borrow of (out - p) */
    mov     a4, a2
    movi    a5, .Lfe_p
    movi    a6, 0                   /* borrow: 0 or -1 */
    movi    a7, 16
.Lfe_fb_cmp:
    l16ui   a8, a4, 0
    l16ui   a9, a5, 0
    sub     a8, a8, a9
    add     a8, a8, a6
    srai    a6, a8, 16
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a7, a7, -1
    bnez    a7, .Lfe_fb_cmp

    /* borrow == -1 iff out < p */
    neg     a2, a6                  /* 1 if out < p, 0 if out >= p */
    retw.n

/* fe_pow_core(out=a2, z=a3, mode=a4):
 *   mode == 0 -> z^(p-2) = z^(2^255 - 21) (modular inverse)
 *   mode == 1 -> z^((p-5)/8) = z^(2^252 - 3) (square root helper)
 * Locals (288B): z_copy(0), z2(32), z9(64), z11(96), t0(128), t1(160), t2(192), t3(224), t4(256)
 * Frame: 288 + 32 = 320 */
    .align 4
.Lfe_pow_core:
    entry   sp, 320

    /* z_copy = z (aliasing safe) */
    LEA_SP  a10, 0
    mov     a11, a3
    call8   .Lfe_copy

    /* z2 = z^2 */
    LEA_SP  a10, 32
    LEA_SP  a11, 0
    movi    a12, 1
    call8   .Lfe_sq_n

    /* t0 = z^8 */
    LEA_SP  a10, 128
    LEA_SP  a11, 32
    movi    a12, 2
    call8   .Lfe_sq_n

    /* z9 = z^9 */
    LEA_SP  a10, 64
    LEA_SP  a11, 128
    LEA_SP  a12, 0
    call8   .Lfe_mul

    /* z11 = z^11 */
    LEA_SP  a10, 96
    LEA_SP  a11, 64
    LEA_SP  a12, 32
    call8   .Lfe_mul

    /* t0 = z^22 * z^9 = z^(2^5 - 1) */
    LEA_SP  a10, 128
    LEA_SP  a11, 96
    movi    a12, 1
    call8   .Lfe_sq_n
    LEA_SP  a10, 128
    LEA_SP  a11, 128
    LEA_SP  a12, 64
    call8   .Lfe_mul

    /* t1 = z^(2^10 - 1) */
    LEA_SP  a10, 160
    LEA_SP  a11, 128
    movi    a12, 5
    call8   .Lfe_sq_n
    LEA_SP  a10, 160
    LEA_SP  a11, 160
    LEA_SP  a12, 128
    call8   .Lfe_mul

    /* t2 = z^(2^20 - 1) */
    LEA_SP  a10, 192
    LEA_SP  a11, 160
    movi    a12, 10
    call8   .Lfe_sq_n
    LEA_SP  a10, 192
    LEA_SP  a11, 192
    LEA_SP  a12, 160
    call8   .Lfe_mul

    /* t3 = z^(2^40 - 1) */
    LEA_SP  a10, 224
    LEA_SP  a11, 192
    movi    a12, 20
    call8   .Lfe_sq_n
    LEA_SP  a10, 224
    LEA_SP  a11, 224
    LEA_SP  a12, 192
    call8   .Lfe_mul

    /* t3 = z^(2^50 - 1) */
    LEA_SP  a10, 224
    LEA_SP  a11, 224
    movi    a12, 10
    call8   .Lfe_sq_n
    LEA_SP  a10, 224
    LEA_SP  a11, 224
    LEA_SP  a12, 160
    call8   .Lfe_mul

    /* t4 = z^(2^100 - 1) */
    LEA_SP  a10, 256
    LEA_SP  a11, 224
    movi    a12, 50
    call8   .Lfe_sq_n
    LEA_SP  a10, 256
    LEA_SP  a11, 256
    LEA_SP  a12, 224
    call8   .Lfe_mul

    /* t0 = z^(2^200 - 1) */
    LEA_SP  a10, 128
    LEA_SP  a11, 256
    movi    a12, 100
    call8   .Lfe_sq_n
    LEA_SP  a10, 128
    LEA_SP  a11, 128
    LEA_SP  a12, 256
    call8   .Lfe_mul

    /* t0 = z^(2^250 - 1) */
    LEA_SP  a10, 128
    LEA_SP  a11, 128
    movi    a12, 50
    call8   .Lfe_sq_n
    LEA_SP  a10, 128
    LEA_SP  a11, 128
    LEA_SP  a12, 224
    call8   .Lfe_mul

    bnez    a4, .Lfe_pow_22523

    /* fe_inv: t0^(2^5) * z11 = z^(2^255 - 21) */
    LEA_SP  a10, 128
    LEA_SP  a11, 128
    movi    a12, 5
    call8   .Lfe_sq_n
    mov     a10, a2
    LEA_SP  a11, 128
    LEA_SP  a12, 96
    call8   .Lfe_mul
    retw.n

.Lfe_pow_22523:
    /* fe_pow22523: t0^(2^2) * z = z^(2^252 - 3) */
    LEA_SP  a10, 128
    LEA_SP  a11, 128
    movi    a12, 2
    call8   .Lfe_sq_n
    mov     a10, a2
    LEA_SP  a11, 128
    LEA_SP  a12, 0
    call8   .Lfe_mul
    retw.n

/* ============================================================================
 * EDWARDS CURVE POINT ARITHMETIC (EXTENDED COORDINATES X, Y, Z, T)
 * ============================================================================ */

    .align 4
.Led_neutral:
    entry   sp, 32
    mov     a10, a2                 /* X = 0 */
    call8   .Lfe_zero
    addi    a10, a2, 32             /* Y = 1 */
    call8   .Lfe_one
    addi    a10, a2, 64             /* Z = 1 */
    call8   .Lfe_one
    addi    a10, a2, 96             /* T = 0 */
    call8   .Lfe_zero
    retw.n

    .align 4
.Led_basepoint:
    entry   sp, 32
    mov     a10, a2
    movi    a11, .Lfe_bx
    call8   .Lfe_copy
    addi    a10, a2, 32
    movi    a11, .Lfe_by
    call8   .Lfe_copy
    addi    a10, a2, 64
    call8   .Lfe_one
    addi    a10, a2, 96
    movi    a11, .Lfe_bt
    call8   .Lfe_copy
    retw.n

/* Constant-time conditional move of 128-byte Edwards point (a4 = 0 or 1) */
    .align 4
.Led_cmov:
    entry   sp, 32
    extui   a4, a4, 0, 1
    neg     a4, a4                  /* mask = 0 or 0xffffffff */
    movi    a5, 32
.Led_cmov_loop:
    l32i    a6, a2, 0
    l32i    a7, a3, 0
    xor     a7, a7, a6
    and     a7, a7, a4
    xor     a6, a6, a7
    s32i    a6, a2, 0
    addi    a2, a2, 4
    addi    a3, a3, 4
    addi    a5, a5, -1
    bnez    a5, .Led_cmov_loop
    retw.n

/* Complete unified Edwards point addition: R(a2) = P(a3) + Q(a4).
 * Works for all points including P==Q (doubling) and aliasing R==P or R==Q.
 * Locals (320B): A(0), B(32), C(64), D(96), E(128), F(160), G(192), H(224), t1(256), t2(288)
 * Frame: 320 + 32 = 352 */
    .align 4
.Led_add:
    entry   sp, 352

    /* A = (Y1 - X1) * (Y2 - X2) */
    LEA_SP  a10, 256
    addi    a11, a3, 32
    mov     a12, a3
    call8   .Lfe_sub
    LEA_SP  a10, 288
    addi    a11, a4, 32
    mov     a12, a4
    call8   .Lfe_sub
    LEA_SP  a10, 0
    LEA_SP  a11, 256
    LEA_SP  a12, 288
    call8   .Lfe_mul

    /* B = (Y1 + X1) * (Y2 + X2) */
    LEA_SP  a10, 256
    addi    a11, a3, 32
    mov     a12, a3
    call8   .Lfe_add
    LEA_SP  a10, 288
    addi    a11, a4, 32
    mov     a12, a4
    call8   .Lfe_add
    LEA_SP  a10, 32
    LEA_SP  a11, 256
    LEA_SP  a12, 288
    call8   .Lfe_mul

    /* C = T1 * T2 * 2d */
    LEA_SP  a10, 256
    addi    a11, a3, 96
    addi    a12, a4, 96
    call8   .Lfe_mul
    LEA_SP  a10, 64
    LEA_SP  a11, 256
    movi    a12, .Lfe_2d
    call8   .Lfe_mul

    /* D = 2 * Z1 * Z2 */
    LEA_SP  a10, 256
    addi    a11, a3, 64
    addi    a12, a4, 64
    call8   .Lfe_mul
    LEA_SP  a10, 96
    LEA_SP  a11, 256
    LEA_SP  a12, 256
    call8   .Lfe_add

    /* E = B - A, F = D - C, G = D + C, H = B + A */
    LEA_SP  a10, 128
    LEA_SP  a11, 32
    LEA_SP  a12, 0
    call8   .Lfe_sub

    LEA_SP  a10, 160
    LEA_SP  a11, 96
    LEA_SP  a12, 64
    call8   .Lfe_sub

    LEA_SP  a10, 192
    LEA_SP  a11, 96
    LEA_SP  a12, 64
    call8   .Lfe_add

    LEA_SP  a10, 224
    LEA_SP  a11, 32
    LEA_SP  a12, 0
    call8   .Lfe_add

    /* R.X = E*F, R.Y = G*H, R.Z = F*G, R.T = E*H */
    mov     a10, a2
    LEA_SP  a11, 128
    LEA_SP  a12, 160
    call8   .Lfe_mul

    addi    a10, a2, 32
    LEA_SP  a11, 192
    LEA_SP  a12, 224
    call8   .Lfe_mul

    addi    a10, a2, 64
    LEA_SP  a11, 160
    LEA_SP  a12, 192
    call8   .Lfe_mul

    addi    a10, a2, 96
    LEA_SP  a11, 128
    LEA_SP  a12, 224
    call8   .Lfe_mul

    retw.n

/* Constant-time Edwards scalar multiplication: R(a2) = [scalar32(a3)] * P(a4)
 * Locals (384B): acc(0), tmp(128), P_copy(256) -> frame 416 */
    .align 4
.Led_scalarmult:
    entry   sp, 416

    /* Copy P into P_copy (aliasing safe) */
    LEA_SP  a5, 256
    mov     a6, a4
    movi    a7, 32
.Led_sm_copyp:
    l32i    a8, a6, 0
    s32i    a8, a5, 0
    addi    a5, a5, 4
    addi    a6, a6, 4
    addi    a7, a7, -1
    bnez    a7, .Led_sm_copyp

    LEA_SP  a10, 0
    call8   .Led_neutral

    movi    a5, 255                 /* bit = 255 down to 0 */
.Led_sm_loop:
    /* acc = acc + acc */
    LEA_SP  a10, 0
    LEA_SP  a11, 0
    LEA_SP  a12, 0
    call8   .Led_add

    /* tmp = acc + P_copy */
    LEA_SP  a10, 128
    LEA_SP  a11, 0
    LEA_SP  a12, 256
    call8   .Led_add

    /* Extract scalar bit (a5) */
    extui   a8, a5, 3, 5            /* byte index */
    add     a8, a3, a8
    l8ui    a8, a8, 0
    extui   a9, a5, 0, 3            /* bit offset */
    ssr     a9
    srl     a8, a8
    extui   a12, a8, 0, 1

    /* acc = b ? tmp : acc */
    LEA_SP  a10, 0
    LEA_SP  a11, 128
    call8   .Led_cmov

    addi    a5, a5, -1
    bgez    a5, .Led_sm_loop

    /* Copy acc -> R */
    mov     a5, sp
    mov     a6, a2
    movi    a7, 32
.Led_sm_out:
    l32i    a8, a5, 0
    s32i    a8, a6, 0
    addi    a5, a5, 4
    addi    a6, a6, 4
    addi    a7, a7, -1
    bnez    a7, .Led_sm_out

    retw.n

/* Encode Edwards point P(a3) to 32 bytes out32(a2).
 * Locals (96B): zi(0), x(32), y(64) -> frame 128 */
    .align 4
.Led_encode:
    entry   sp, 128

    /* zi = inv(P.Z) */
    LEA_SP  a10, 0
    addi    a11, a3, 64
    movi    a12, 0
    call8   .Lfe_pow_core

    /* x = P.X * zi, canonically reduced */
    LEA_SP  a10, 32
    mov     a11, a3
    LEA_SP  a12, 0
    call8   .Lfe_mul
    LEA_SP  a10, 32
    call8   .Lfe_reduce

    /* y = P.Y * zi -> out32 */
    LEA_SP  a10, 64
    addi    a11, a3, 32
    LEA_SP  a12, 0
    call8   .Lfe_mul
    mov     a10, a2
    LEA_SP  a11, 64
    call8   .Lfe_tobytes

    /* Pack x parity bit into bit 7 of out32[31] */
    l16ui   a8, sp, 32
    extui   a8, a8, 0, 1
    slli    a8, a8, 7
    l8ui    a9, a2, 31
    or      a9, a9, a8
    s8i     a9, a2, 31

    retw.n

/* Decompress 32-byte Edwards point in32(a3) into P(a2). Returns 1=ok, 0=invalid.
 * Locals (256B): y(0), y2(32), u(64), v(96), v3(128), x(160), t1(192), t2(224)
 * Frame: 256 + 32 = 288 */
    .align 4
.Led_decode:
    entry   sp, 288

    l8ui    a4, a3, 31
    extui   a4, a4, 7, 1            /* a4 = sign bit */

    /* Decode y and check y < p */
    LEA_SP  a10, 0
    mov     a11, a3
    call8   .Lfe_frombytes_check
    beqz    a10, .Led_dec_fail

    /* y2 = y^2 */
    LEA_SP  a10, 32
    LEA_SP  a11, 0
    movi    a12, 1
    call8   .Lfe_sq_n

    /* t1 = 1; u = y2 - 1 */
    LEA_SP  a10, 192
    call8   .Lfe_one
    LEA_SP  a10, 64
    LEA_SP  a11, 32
    LEA_SP  a12, 192
    call8   .Lfe_sub

    /* v = d * y2 + 1 */
    LEA_SP  a10, 224
    movi    a11, .Lfe_d
    LEA_SP  a12, 32
    call8   .Lfe_mul
    LEA_SP  a10, 96
    LEA_SP  a11, 224
    LEA_SP  a12, 192
    call8   .Lfe_add

    /* v3 = v^3 */
    LEA_SP  a10, 192
    LEA_SP  a11, 96
    movi    a12, 1
    call8   .Lfe_sq_n
    LEA_SP  a10, 128
    LEA_SP  a11, 192
    LEA_SP  a12, 96
    call8   .Lfe_mul

    /* t1 = v^7 = (v3)^2 * v */
    LEA_SP  a10, 192
    LEA_SP  a11, 128
    movi    a12, 1
    call8   .Lfe_sq_n
    LEA_SP  a10, 192
    LEA_SP  a11, 192
    LEA_SP  a12, 96
    call8   .Lfe_mul

    /* t2 = u * v^7; t1 = (u * v^7)^((p-5)/8) */
    LEA_SP  a10, 224
    LEA_SP  a11, 64
    LEA_SP  a12, 192
    call8   .Lfe_mul
    LEA_SP  a10, 192
    LEA_SP  a11, 224
    movi    a12, 1
    call8   .Lfe_pow_core

    /* x = u * v^3 * t1 */
    LEA_SP  a10, 224
    LEA_SP  a11, 64
    LEA_SP  a12, 128
    call8   .Lfe_mul
    LEA_SP  a10, 160
    LEA_SP  a11, 224
    LEA_SP  a12, 192
    call8   .Lfe_mul

    /* Check vx2 = v * x^2 against u and -u */
    LEA_SP  a10, 192
    LEA_SP  a11, 160
    movi    a12, 1
    call8   .Lfe_sq_n
    LEA_SP  a10, 224
    LEA_SP  a11, 96
    LEA_SP  a12, 192
    call8   .Lfe_mul

    /* Check vx2 - u == 0 */
    LEA_SP  a10, 192
    LEA_SP  a11, 224
    LEA_SP  a12, 64
    call8   .Lfe_sub
    LEA_SP  a10, 192
    call8   .Lfe_is_zero
    bnez    a10, .Led_dec_root_ok

    /* Check vx2 + u == 0 */
    LEA_SP  a10, 192
    LEA_SP  a11, 224
    LEA_SP  a12, 64
    call8   .Lfe_add
    LEA_SP  a10, 192
    call8   .Lfe_is_zero
    beqz    a10, .Led_dec_fail

    /* Multiply x by sqrt(-1) */
    LEA_SP  a10, 160
    LEA_SP  a11, 160
    movi    a12, .Lfe_sqrtm1
    call8   .Lfe_mul

.Led_dec_root_ok:
    LEA_SP  a10, 160
    call8   .Lfe_reduce

    /* RFC 8032: reject x == 0 with sign == 1 */
    LEA_SP  a10, 160
    call8   .Lfe_is_zero
    beqz    a10, .Led_dec_sign
    bnez    a4, .Led_dec_fail

.Led_dec_sign:
    l16ui   a8, sp, 160
    extui   a8, a8, 0, 1
    beq     a8, a4, .Led_dec_store

    /* Negate x */
    LEA_SP  a10, 192
    call8   .Lfe_zero
    LEA_SP  a10, 160
    LEA_SP  a11, 192
    LEA_SP  a12, 160
    call8   .Lfe_sub

.Led_dec_store:
    /* P.X = x, P.Y = y, P.Z = 1, P.T = x * y */
    mov     a10, a2
    LEA_SP  a11, 160
    call8   .Lfe_copy
    addi    a10, a2, 32
    LEA_SP  a11, 0
    call8   .Lfe_copy
    addi    a10, a2, 64
    call8   .Lfe_one
    addi    a10, a2, 96
    LEA_SP  a11, 160
    LEA_SP  a12, 0
    call8   .Lfe_mul

    movi    a2, 1
    retw.n

.Led_dec_fail:
    movi    a2, 0
    retw.n

/* ============================================================================
 * SCALAR ARITHMETIC MODULO L
 * ============================================================================ */

/* sc_reduce(out32=a2, in64=a3): exact 512-bit -> [0, L-1] shift-subtract reduction.
 * Locals (128B): X[16] at sp+0..63, Ls[16] at sp+64..127 -> frame 160 */
    .align 4
.Lsc_reduce:
    entry   sp, 160

    /* Load 64 LE bytes from in64 into X[0..15] */
    mov     a4, a3
    mov     a5, sp
    movi    a6, 16
.Lsc_red_load:
    l8ui    a7, a4, 0
    l8ui    a8, a4, 1
    l8ui    a9, a4, 2
    l8ui    a10, a4, 3
    slli    a8, a8, 8
    slli    a9, a9, 16
    slli    a10, a10, 24
    or      a7, a7, a8
    or      a7, a7, a9
    or      a7, a7, a10
    s32i    a7, a5, 0
    addi    a4, a4, 4
    addi    a5, a5, 4
    addi    a6, a6, -1
    bnez    a6, .Lsc_red_load

    /* Init Ls[0..7] = 0, Ls[8..15] = L << 3 (equals L << 259) */
    addi    a5, sp, 64
    movi    a7, 0
    movi    a6, 8
.Lsc_red_zls:
    s32i    a7, a5, 0
    addi    a5, a5, 4
    addi    a6, a6, -1
    bnez    a6, .Lsc_red_zls

    movi    a4, .Lsc_l_shl3
    movi    a6, 8
.Lsc_red_cls:
    l32i    a7, a4, 0
    s32i    a7, a5, 0
    addi    a4, a4, 4
    addi    a5, a5, 4
    addi    a6, a6, -1
    bnez    a6, .Lsc_red_cls

    /* 260 shift-subtract iterations (shift 259 down to 0) */
    movi    a4, 260
.Lsc_red_iter:
    /* X holds secrets, so the subtraction always runs, without a data dependent branch:
     * pass 1 finds the borrow of X - Ls, pass 2 subtracts Ls or 0. Per word d = x - l - b and
     * borrow = msb((~x & l) | ((~x | l) & d)). a7 = borrow, a14 = mask. */
    movi    a14, -1                 /* pass 1 looks at the full Ls */
    movi    a15, 2                  /* passes left */
.Lsc_red_pass:
    mov     a5, sp                  /* &X[0] */
    addi    a6, sp, 64              /* &Ls[0] */
    movi    a7, 0
    movi    a8, 16
.Lsc_red_word:
    l32i    a9, a5, 0               /* x */
    l32i    a10, a6, 0              /* l */
    and     a10, a10, a14
    sub     a11, a9, a10
    sub     a11, a11, a7            /* d */
    movi    a12, -1
    xor     a12, a9, a12            /* ~x */
    and     a13, a12, a10
    or      a12, a12, a10
    and     a12, a12, a11
    or      a12, a12, a13
    extui   a7, a12, 31, 1          /* new borrow */
    beqi    a15, 2, .Lsc_red_dry    /* the pass number is public */
    s32i    a11, a5, 0
.Lsc_red_dry:
    addi    a5, a5, 4
    addi    a6, a6, 4
    addi    a8, a8, -1
    bnez    a8, .Lsc_red_word
    addi    a14, a7, -1             /* borrow 0 -> all ones (X >= Ls), 1 -> 0 */
    addi    a15, a15, -1
    bnez    a15, .Lsc_red_pass

    /* Shift Ls >>= 1 (from word 15 down to 0) */
    addi    a6, sp, 124             /* &Ls[15] */
    movi    a7, 0                   /* carry bit in bit 31 */
    movi    a8, 16
.Lsc_red_shr:
    l32i    a9, a6, 0
    srli    a10, a9, 1
    or      a10, a10, a7
    slli    a7, a9, 31
    s32i    a10, a6, 0
    addi    a6, a6, -4
    addi    a8, a8, -1
    bnez    a8, .Lsc_red_shr

    addi    a4, a4, -1
    bnez    a4, .Lsc_red_iter

    /* Store X[0..7] as 32 LE bytes to out32 */
    mov     a4, sp
    mov     a5, a2
    movi    a6, 8
.Lsc_red_out:
    l32i    a7, a4, 0
    s8i     a7, a5, 0
    extui   a8, a7, 8, 8
    s8i     a8, a5, 1
    extui   a8, a7, 16, 8
    s8i     a8, a5, 2
    extui   a8, a7, 24, 8
    s8i     a8, a5, 3
    addi    a4, a4, 4
    addi    a5, a5, 4
    addi    a6, a6, -1
    bnez    a6, .Lsc_red_out

    retw.n

/* sc_muladd(out32=a2, a32=a3, b32=a4, c32=a5): out32 = (a32 * b32 + c32) mod L
 * Locals (128B): al[16] at sp+0, bl[16] at sp+32, prod[32] at sp+64 -> frame 160 */
    .align 4
.Lsc_muladd:
    entry   sp, 160

    /* Load a32 -> al[0..15] (sp+0), b32 -> bl[0..15] (sp+32), c32 -> prod[0..15] (sp+64) */
    mov     a6, sp                  /* al */
    addi    a7, sp, 32              /* bl */
    addi    a8, sp, 64              /* prod */
    movi    a9, 16
.Lsc_ma_load:
    l8ui    a10, a3, 0
    l8ui    a11, a3, 1
    slli    a11, a11, 8
    or      a10, a10, a11
    s16i    a10, a6, 0

    l8ui    a10, a4, 0
    l8ui    a11, a4, 1
    slli    a11, a11, 8
    or      a10, a10, a11
    s16i    a10, a7, 0

    l8ui    a10, a5, 0
    l8ui    a11, a5, 1
    slli    a11, a11, 8
    or      a10, a10, a11
    s16i    a10, a8, 0

    addi    a3, a3, 2
    addi    a4, a4, 2
    addi    a5, a5, 2
    addi    a6, a6, 2
    addi    a7, a7, 2
    addi    a8, a8, 2
    addi    a9, a9, -1
    bnez    a9, .Lsc_ma_load

    /* Zero prod[16..31] (sp+96..127) */
    movi    a10, 0
    movi    a9, 8
.Lsc_ma_zero:
    s32i    a10, a8, 0
    addi    a8, a8, 4
    addi    a9, a9, -1
    bnez    a9, .Lsc_ma_zero

    /* Schoolbook 16x16 multiply-accumulate:
     *   for i2 = 0,2..30:
     *     carry = 0
     *     for j2 = 0,2..30:
     *       t = prod[(i+j)] + al[i]*bl[j] + carry   (max 0xffffffff, no overflow!)
     *       prod[i+j] = t & 0xffff; carry = t >> 16
     *     prod[i+16] = carry */
    movi    a3, 0                   /* i2 = 0..30 step 2 */
.Lsc_ma_i:
    add     a6, sp, a3
    l16ui   a6, a6, 0               /* a6 = al[i] */
    movi    a7, 0                   /* carry */
    addi    a8, sp, 32              /* &bl[0] */
    addi    a9, sp, 64
    add     a9, a9, a3              /* &prod[i] */
    movi    a10, 16
.Lsc_ma_j:
    l16ui   a11, a8, 0              /* bl[j] */
    mull    a11, a6, a11            /* al[i] * bl[j] */
    l16ui   a12, a9, 0              /* prod[i+j] */
    add     a11, a11, a12
    add     a11, a11, a7
    s16i    a11, a9, 0
    extui   a7, a11, 16, 16
    addi    a8, a8, 2
    addi    a9, a9, 2
    addi    a10, a10, -1
    bnez    a10, .Lsc_ma_j

    s16i    a7, a9, 0               /* prod[i + 16] = carry */
    addi    a3, a3, 2
    bnei    a3, 32, .Lsc_ma_i

    /* Reduce 64-byte product mod L */
    mov     a10, a2
    addi    a11, sp, 64
    call8   .Lsc_reduce
    retw.n

/* sc_is_canonical(s32=a2) -> u32 (1 if s32 < L, 0 if s32 >= L) */
    .align 4
.Lsc_is_canonical:
    entry   sp, 32
    addi    a3, a2, 28              /* &s32[28] (word 7) */
    movi    a4, .Lsc_l
    addi    a4, a4, 28              /* &L[7] */
    movi    a5, 8
.Lsc_can_loop:
    l8ui    a6, a3, 0
    l8ui    a7, a3, 1
    l8ui    a8, a3, 2
    l8ui    a9, a3, 3
    slli    a7, a7, 8
    slli    a8, a8, 16
    slli    a9, a9, 24
    or      a6, a6, a7
    or      a6, a6, a8
    or      a6, a6, a9

    l32i    a7, a4, 0
    bltu    a6, a7, .Lsc_can_ok
    bltu    a7, a6, .Lsc_can_bad
    addi    a3, a3, -4
    addi    a4, a4, -4
    addi    a5, a5, -1
    bnez    a5, .Lsc_can_loop

.Lsc_can_bad:
    movi    a2, 0
    retw.n
.Lsc_can_ok:
    movi    a2, 1
    retw.n

/* Helper: copy 32 bytes from src(a3) to dst(a2) and clamp Ed25519 scalar */
    .align 4
.Lsc_copy_clamp:
    entry   sp, 32
    mov     a4, a2
    mov     a5, a3
    movi    a6, 32
.Lsc_cc_loop:
    l8ui    a7, a5, 0
    s8i     a7, a4, 0
    addi    a4, a4, 1
    addi    a5, a5, 1
    addi    a6, a6, -1
    bnez    a6, .Lsc_cc_loop

    l8ui    a7, a2, 0
    movi    a8, 248
    and     a7, a7, a8
    s8i     a7, a2, 0

    l8ui    a7, a2, 31
    movi    a8, 63
    and     a7, a7, a8
    movi    a8, 64
    or      a7, a7, a8
    s8i     a7, a2, 31
    retw.n

/* ============================================================================
 * PUBLIC ED25519 / X25519 API
 * ============================================================================ */

/* void mc_ed25519_derive_pub(const u8 *prv64, u8 *pub32)
 *   a2 = prv64, a3 = pub32
 * Locals (288B): scalar(0), B(32), P(160) -> frame 320 */
    .global mc_ed25519_derive_pub
    .align 4
    .type mc_ed25519_derive_pub, @function
mc_ed25519_derive_pub:
    entry   sp, 320
    S3_BOOST_ENTER

    LEA_SP  a10, 0
    mov     a11, a2
    call8   .Lsc_copy_clamp

    LEA_SP  a10, 32
    call8   .Led_basepoint

    LEA_SP  a10, 160
    LEA_SP  a11, 0
    LEA_SP  a12, 32
    call8   .Led_scalarmult

    mov     a10, a3
    LEA_SP  a11, 160
    call8   .Led_encode

    S3_BOOST_EXIT
    retw.n
    .size mc_ed25519_derive_pub, .-mc_ed25519_derive_pub

/* void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32)
 *   a2 = seed32, a3 = prv64, a4 = pub32 */
    .global mc_ed25519_from_seed
    .align 4
    .type mc_ed25519_from_seed, @function
mc_ed25519_from_seed:
    entry   sp, 32

    mov     a10, a2
    movi    a11, 32
    mov     a12, a3
    call8   mc_sha512

    /* Clamp prv64[0..31] in-place (orlp/ed25519 format) */
    l8ui    a5, a3, 0
    movi    a6, 248
    and     a5, a5, a6
    s8i     a5, a3, 0

    l8ui    a5, a3, 31
    movi    a6, 63
    and     a5, a5, a6
    movi    a6, 64
    or      a5, a5, a6
    s8i     a5, a3, 31

    mov     a10, a3
    mov     a11, a4
    call8   mc_ed25519_derive_pub

    retw.n
    .size mc_ed25519_from_seed, .-mc_ed25519_from_seed

/* void mc_ed25519_sign(const u8 *prv64, const u8 *pub32,
 *                      const u8 *msg, u32 msg_len, u8 *sig64)
 *   a2 = prv64, a3 = pub32, a4 = msg, a5 = msg_len, a6 = sig64
 * Locals (640B):
 *   sp+0   : sha512_ctx[216] (224B)
 *   sp+224 : hash64[64]
 *   sp+288 : r_sc[32]
 *   sp+320 : k_sc[32]
 *   sp+352 : a_clamped[32]
 *   sp+384 : B[128]
 *   sp+512 : R[128]
 * Frame: 640 + 32 = 672 */
    .global mc_ed25519_sign
    .align 4
    .type mc_ed25519_sign, @function
mc_ed25519_sign:
    entry   sp, 672
    S3_BOOST_ENTER

    /* r = SHA-512(prv64[32..64] || msg) mod L */
    LEA_SP  a10, 0
    call8   mc_sha512_init

    LEA_SP  a10, 0
    addi    a11, a2, 32
    movi    a12, 32
    call8   mc_sha512_update

    LEA_SP  a10, 0
    mov     a11, a4
    mov     a12, a5
    call8   mc_sha512_update

    LEA_SP  a10, 0
    LEA_SP  a11, 224
    call8   mc_sha512_final

    LEA_SP  a10, 288
    LEA_SP  a11, 224
    call8   .Lsc_reduce

    /* R = [r] * B -> sig64[0..31] */
    LEA_SP  a10, 384
    call8   .Led_basepoint

    LEA_SP  a10, 512
    LEA_SP  a11, 288
    LEA_SP  a12, 384
    call8   .Led_scalarmult

    mov     a10, a6
    LEA_SP  a11, 512
    call8   .Led_encode

    /* k = SHA-512(R || pub32 || msg) mod L */
    LEA_SP  a10, 0
    call8   mc_sha512_init

    LEA_SP  a10, 0
    mov     a11, a6
    movi    a12, 32
    call8   mc_sha512_update

    LEA_SP  a10, 0
    mov     a11, a3
    movi    a12, 32
    call8   mc_sha512_update

    LEA_SP  a10, 0
    mov     a11, a4
    mov     a12, a5
    call8   mc_sha512_update

    LEA_SP  a10, 0
    LEA_SP  a11, 224
    call8   mc_sha512_final

    LEA_SP  a10, 320
    LEA_SP  a11, 224
    call8   .Lsc_reduce

    /* a_clamped = clamp(prv64[0..31]) */
    LEA_SP  a10, 352
    mov     a11, a2
    call8   .Lsc_copy_clamp

    /* S = (k * a_clamped + r) mod L -> sig64[32..63] */
    addi    a10, a6, 32
    LEA_SP  a11, 320
    LEA_SP  a12, 352
    LEA_SP  a13, 288
    call8   .Lsc_muladd

    S3_BOOST_EXIT
    retw.n
    .size mc_ed25519_sign, .-mc_ed25519_sign

/* u32 mc_ed25519_verify(const u8 *pub32, const u8 *msg, u32 msg_len, const u8 *sig64)
 *   a2 = pub32, a3 = msg, a4 = msg_len, a5 = sig64
 *   Returns: 1 if valid, 0 if invalid
 * Locals (896B):
 *   sp+0   : sha512_ctx[216] (224B)
 *   sp+224 : hash64[64]
 *   sp+288 : k_sc[32]
 *   sp+320 : R_check[32]
 *   sp+352 : A[128]
 *   sp+480 : B[128]
 *   sp+608 : P1[128]
 *   sp+736 : P2[128]
 *   sp+864 : zero_fe[32]
 * Frame: 896 + 32 = 928 */
    .global mc_ed25519_verify
    .align 4
    .type mc_ed25519_verify, @function
mc_ed25519_verify:
    entry   sp, 928

    /* Reject S >= L */
    addi    a10, a5, 32
    call8   .Lsc_is_canonical
    beqz    a10, .Led_ver_fail_nb

    S3_BOOST_ENTER

    /* Decompress pub32 -> A */
    LEA_SP  a10, 352
    mov     a11, a2
    call8   .Led_decode
    beqz    a10, .Led_ver_fail

    /* Negate A: (-X, Y, Z, -T) */
    LEA_SP  a10, 864
    call8   .Lfe_zero
    LEA_SP  a10, 352
    LEA_SP  a11, 864
    LEA_SP  a12, 352
    call8   .Lfe_sub
    LEA_SP  a10, 448                /* A.T = 352 + 96 */
    LEA_SP  a11, 864
    LEA_SP  a12, 448
    call8   .Lfe_sub

    /* k = SHA-512(R || pub32 || msg) mod L */
    LEA_SP  a10, 0
    call8   mc_sha512_init

    LEA_SP  a10, 0
    mov     a11, a5
    movi    a12, 32
    call8   mc_sha512_update

    LEA_SP  a10, 0
    mov     a11, a2
    movi    a12, 32
    call8   mc_sha512_update

    LEA_SP  a10, 0
    mov     a11, a3
    mov     a12, a4
    call8   mc_sha512_update

    LEA_SP  a10, 0
    LEA_SP  a11, 224
    call8   mc_sha512_final

    LEA_SP  a10, 288
    LEA_SP  a11, 224
    call8   .Lsc_reduce

    /* P1 = [S] * B */
    LEA_SP  a10, 480
    call8   .Led_basepoint
    LEA_SP  a10, 608
    addi    a11, a5, 32
    LEA_SP  a12, 480
    call8   .Led_scalarmult

    /* P2 = [k] * (-A) */
    LEA_SP  a10, 736
    LEA_SP  a11, 288
    LEA_SP  a12, 352
    call8   .Led_scalarmult

    /* P1 = P1 + P2; encode to R_check */
    LEA_SP  a10, 608
    LEA_SP  a11, 608
    LEA_SP  a12, 736
    call8   .Led_add

    LEA_SP  a10, 320
    LEA_SP  a11, 608
    call8   .Led_encode

    /* Constant-time compare R_check[0..31] == sig64[0..31] */
    LEA_SP  a6, 320
    mov     a7, a5
    movi    a8, 0
    movi    a9, 32
.Led_ver_cmp:
    l8ui    a10, a6, 0
    l8ui    a11, a7, 0
    xor     a10, a10, a11
    or      a8, a8, a10
    addi    a6, a6, 1
    addi    a7, a7, 1
    addi    a9, a9, -1
    bnez    a9, .Led_ver_cmp

    bnez    a8, .Led_ver_fail
    S3_BOOST_EXIT
    movi    a2, 1
    retw.n

.Led_ver_fail:
    S3_BOOST_EXIT
.Led_ver_fail_nb:
    movi    a2, 0
    retw.n
    .size mc_ed25519_verify, .-mc_ed25519_verify

/* u32 mc_ed25519_key_exchange(const u8 *prv64, const u8 *other_pub32, u8 *shared32)
 *   a2 = prv64, a3 = other_pub32, a4 = shared32
 *   Returns: 1 if ok, 0 if invalid/off-curve/small-order
 * Locals (640B):
 *   sp+0   : P[128]
 *   sp+128 : k[32]
 *   sp+160 : x1[32]
 *   sp+192 : x2[32]
 *   sp+224 : z2[32]
 *   sp+256 : x3[32]
 *   sp+288 : z3[32]
 *   sp+320 : A[32]
 *   sp+352 : AA[32]
 *   sp+384 : B[32]
 *   sp+416 : BB[32]
 *   sp+448 : E[32]
 *   sp+480 : C[32]
 *   sp+512 : D[32]
 *   sp+544 : DA[32]
 *   sp+576 : CB[32]
 *   sp+608 : out_tmp[32]
 * Frame: 640 + 32 = 672 */
    .section .bss.mc_ed25519_kex_cache, "aw", @nobits
    .align 4
g_kex_cache:
    .space 800                      /* 8 slots x 100B: valid(4) + prv(32) + pub(32) + shared(32) */
g_kex_cache_next:
    .space 4

    .text
    .global mc_ed25519_key_exchange
    .align 4
    .type mc_ed25519_key_exchange, @function
mc_ed25519_key_exchange:
    entry   sp, 672

    /* 0. Fast 8-slot shared-secret cache lookup on (prv64[0..31], other_pub32[0..31]) */
    movi    a5, g_kex_cache
    movi    a6, 8
.Lkex_cscan:
    l32i    a7, a5, 0
    beqz    a7, .Lkex_cnext
    addi    a7, a5, 4
    mov     a8, a2
    movi    a9, 32
.Lkex_cprv:
    l8ui    a10, a7, 0
    l8ui    a11, a8, 0
    bne     a10, a11, .Lkex_cnext
    addi    a7, a7, 1
    addi    a8, a8, 1
    addi    a9, a9, -1
    bnez    a9, .Lkex_cprv
    addi    a7, a5, 36
    mov     a8, a3
    movi    a9, 32
.Lkex_cpub:
    l8ui    a10, a7, 0
    l8ui    a11, a8, 0
    bne     a10, a11, .Lkex_cnext
    addi    a7, a7, 1
    addi    a8, a8, 1
    addi    a9, a9, -1
    bnez    a9, .Lkex_cpub
    /* Cache hit: copy shared32 -> a4 and return 1 */
    addi    a7, a5, 68
    mov     a8, a4
    movi    a9, 32
.Lkex_chit:
    l8ui    a10, a7, 0
    s8i     a10, a8, 0
    addi    a7, a7, 1
    addi    a8, a8, 1
    addi    a9, a9, -1
    bnez    a9, .Lkex_chit
    movi    a2, 1
    retw.n
.Lkex_cnext:
    addi    a5, a5, 100
    addi    a6, a6, -1
    bnez    a6, .Lkex_cscan

    S3_BOOST_ENTER

    /* Validate other_pub32 is a valid Edwards curve point */
    LEA_SP  a10, 0
    mov     a11, a3
    call8   .Led_decode
    beqz    a10, .Lkex_fail

    /* Convert Edwards y = P.Y (with P.Z = 1) -> Montgomery u = (1 + y) / (1 - y) */
    LEA_SP  a10, 320
    call8   .Lfe_one                /* A = 1 */
    LEA_SP  a10, 384
    LEA_SP  a11, 320
    LEA_SP  a12, 32                 /* P.Y */
    call8   .Lfe_add                /* B = 1 + y */
    LEA_SP  a10, 480
    LEA_SP  a11, 320
    LEA_SP  a12, 32
    call8   .Lfe_sub                /* C = 1 - y */
    LEA_SP  a10, 512
    LEA_SP  a11, 480
    movi    a12, 0
    call8   .Lfe_pow_core           /* D = inv(1 - y) */
    LEA_SP  a10, 160
    LEA_SP  a11, 384
    LEA_SP  a12, 512
    call8   .Lfe_mul                /* x1 = u */

    /* Clamp scalar k = clamp(prv64[0..31]) */
    LEA_SP  a10, 128
    mov     a11, a2
    call8   .Lsc_copy_clamp

    /* Init Montgomery ladder: x2=1, z2=0, x3=x1, z3=1, swap=0 */
    LEA_SP  a10, 192
    call8   .Lfe_one
    LEA_SP  a10, 224
    call8   .Lfe_zero
    LEA_SP  a10, 256
    LEA_SP  a11, 160
    call8   .Lfe_copy
    LEA_SP  a10, 288
    call8   .Lfe_one

    movi    a5, 0                   /* swap */
    movi    a6, 254                 /* bit t = 254 down to 0 */

.Lkex_ladder:
    /* k_t = (k[t>>3] >> (t&7)) & 1 -> a7 */
    LEA_SP  a8, 128
    extui   a9, a6, 3, 5
    add     a8, a8, a9
    l8ui    a8, a8, 0
    extui   a9, a6, 0, 3
    ssr     a9
    srl     a8, a8
    extui   a7, a8, 0, 1

    xor     a5, a5, a7              /* swap ^= k_t */

    LEA_SP  a10, 192
    LEA_SP  a11, 256
    mov     a12, a5
    call8   .Lfe_cswap
    LEA_SP  a10, 224
    LEA_SP  a11, 288
    mov     a12, a5
    call8   .Lfe_cswap

    mov     a5, a7                  /* swap = k_t */

    /* A = x2 + z2; AA = A^2 */
    LEA_SP  a10, 320
    LEA_SP  a11, 192
    LEA_SP  a12, 224
    call8   .Lfe_add
    LEA_SP  a10, 352
    LEA_SP  a11, 320
    movi    a12, 1
    call8   .Lfe_sq_n

    /* B = x2 - z2; BB = B^2 */
    LEA_SP  a10, 384
    LEA_SP  a11, 192
    LEA_SP  a12, 224
    call8   .Lfe_sub
    LEA_SP  a10, 416
    LEA_SP  a11, 384
    movi    a12, 1
    call8   .Lfe_sq_n

    /* E = AA - BB */
    LEA_SP  a10, 448
    LEA_SP  a11, 352
    LEA_SP  a12, 416
    call8   .Lfe_sub

    /* C = x3 + z3; D = x3 - z3 */
    LEA_SP  a10, 480
    LEA_SP  a11, 256
    LEA_SP  a12, 288
    call8   .Lfe_add
    LEA_SP  a10, 512
    LEA_SP  a11, 256
    LEA_SP  a12, 288
    call8   .Lfe_sub

    /* DA = D * A; CB = C * B */
    LEA_SP  a10, 544
    LEA_SP  a11, 512
    LEA_SP  a12, 320
    call8   .Lfe_mul
    LEA_SP  a10, 576
    LEA_SP  a11, 480
    LEA_SP  a12, 384
    call8   .Lfe_mul

    /* x3 = (DA + CB)^2 */
    LEA_SP  a10, 256
    LEA_SP  a11, 544
    LEA_SP  a12, 576
    call8   .Lfe_add
    LEA_SP  a10, 256
    LEA_SP  a11, 256
    movi    a12, 1
    call8   .Lfe_sq_n

    /* z3 = x1 * (DA - CB)^2 */
    LEA_SP  a10, 288
    LEA_SP  a11, 544
    LEA_SP  a12, 576
    call8   .Lfe_sub
    LEA_SP  a10, 288
    LEA_SP  a11, 288
    movi    a12, 1
    call8   .Lfe_sq_n
    LEA_SP  a10, 288
    LEA_SP  a11, 160
    LEA_SP  a12, 288
    call8   .Lfe_mul

    /* x2 = AA * BB */
    LEA_SP  a10, 192
    LEA_SP  a11, 352
    LEA_SP  a12, 416
    call8   .Lfe_mul

    /* z2 = E * (AA + a24 * E) */
    LEA_SP  a10, 224
    movi    a11, .Lfe_a24
    LEA_SP  a12, 448
    call8   .Lfe_mul
    LEA_SP  a10, 224
    LEA_SP  a11, 352
    LEA_SP  a12, 224
    call8   .Lfe_add
    LEA_SP  a10, 224
    LEA_SP  a11, 448
    LEA_SP  a12, 224
    call8   .Lfe_mul

    addi    a6, a6, -1
    bgez    a6, .Lkex_ladder

    /* Final conditional swap */
    LEA_SP  a10, 192
    LEA_SP  a11, 256
    mov     a12, a5
    call8   .Lfe_cswap
    LEA_SP  a10, 224
    LEA_SP  a11, 288
    mov     a12, a5
    call8   .Lfe_cswap

    /* result = x2 * inv(z2) -> out_tmp[32] */
    LEA_SP  a10, 224
    LEA_SP  a11, 224
    movi    a12, 0
    call8   .Lfe_pow_core
    LEA_SP  a10, 192
    LEA_SP  a11, 192
    LEA_SP  a12, 224
    call8   .Lfe_mul
    LEA_SP  a10, 608
    LEA_SP  a11, 192
    call8   .Lfe_tobytes

    /* Reject all-zero output (small-order / neutral points) */
    LEA_SP  a5, 608
    movi    a6, 0
    movi    a7, 32
.Lkex_chkz:
    l8ui    a8, a5, 0
    or      a6, a6, a8
    addi    a5, a5, 1
    addi    a7, a7, -1
    bnez    a7, .Lkex_chkz
    beqz    a6, .Lkex_fail

    /* Copy out_tmp -> shared32 */
    LEA_SP  a5, 608
    mov     a6, a4
    movi    a7, 32
.Lkex_out:
    l8ui    a8, a5, 0
    s8i     a8, a6, 0
    addi    a5, a5, 1
    addi    a6, a6, 1
    addi    a7, a7, -1
    bnez    a7, .Lkex_out

    /* Store (prv64[0..31], other_pub32[0..31], shared32) into 8-slot cache */
    movi    a5, g_kex_cache_next
    l32i    a6, a5, 0
    extui   a6, a6, 0, 3
    addi    a7, a6, 1
    extui   a7, a7, 0, 3
    s32i    a7, a5, 0
    movi    a7, 100
    mull    a6, a6, a7
    movi    a5, g_kex_cache
    add     a5, a5, a6
    movi    a7, 1
    s32i    a7, a5, 0
    addi    a6, a5, 4
    mov     a7, a2
    movi    a8, 32
.Lkex_cs1:
    l8ui    a9, a7, 0
    s8i     a9, a6, 0
    addi    a7, a7, 1
    addi    a6, a6, 1
    addi    a8, a8, -1
    bnez    a8, .Lkex_cs1
    addi    a6, a5, 36
    mov     a7, a3
    movi    a8, 32
.Lkex_cs2:
    l8ui    a9, a7, 0
    s8i     a9, a6, 0
    addi    a7, a7, 1
    addi    a6, a6, 1
    addi    a8, a8, -1
    bnez    a8, .Lkex_cs2
    addi    a6, a5, 68
    mov     a7, a4
    movi    a8, 32
.Lkex_cs3:
    l8ui    a9, a7, 0
    s8i     a9, a6, 0
    addi    a7, a7, 1
    addi    a6, a6, 1
    addi    a8, a8, -1
    bnez    a8, .Lkex_cs3

    S3_BOOST_EXIT
    movi    a2, 1
    retw.n

.Lkex_fail:
    S3_BOOST_EXIT
    movi    a2, 0
    retw.n
    .size mc_ed25519_key_exchange, .-mc_ed25519_key_exchange
