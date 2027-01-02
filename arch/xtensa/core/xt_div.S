/* ============================================================================
 * MeshCore Xtensa LX7 — Software Unsigned Division Helpers (dc232b safe)
 * Windowed ABI, dc232b + ESP32-S3 compatible (NO quou/remu/muluh/mulsh).
 * ============================================================================ */

    .text

/* ----------------------------------------------------------------------------
 * (u32 quot, u32 rem) xt_udiv32(u32 num, u32 den)
 *   a2 = num, a3 = den
 *   Returns quotient in a2, remainder in a3. (Returns 0, 0 if den == 0.)
 * ---------------------------------------------------------------------------- */
    .section .text.xt_udiv32, "ax", @progbits
    .align 4
    .global xt_udiv32
    .type xt_udiv32, @function
xt_udiv32:
    entry   sp, 16

    beqz    a3, .Ludiv32_zero
    movi    a4, 0                   /* quot */
    movi    a5, 0                   /* rem */
    movi    a6, 32

.Ludiv32_loop:
    extui   a8, a5, 31, 1           /* carry out of rem << 1 */
    extui   a7, a2, 31, 1           /* MSB of num */
    slli    a2, a2, 1
    slli    a5, a5, 1
    or      a5, a5, a7
    slli    a4, a4, 1
    bnez    a8, .Ludiv32_sub
    bltu    a5, a3, .Ludiv32_next
.Ludiv32_sub:
    sub     a5, a5, a3
    addi    a4, a4, 1
.Ludiv32_next:
    addi    a6, a6, -1
    bnez    a6, .Ludiv32_loop

    mov     a2, a4
    mov     a3, a5
    retw.n

.Ludiv32_zero:
    movi    a2, 0
    movi    a3, 0
    retw.n
    .size xt_udiv32, .-xt_udiv32


/* ----------------------------------------------------------------------------
 * u32 xt_udivmod32_c(u32 num, u32 den, u32 *rem_out)
 *   C-callable wrapper returning quotient and storing remainder if rem_out != NULL.
 * ---------------------------------------------------------------------------- */
    .section .text.xt_udivmod32_c, "ax", @progbits
    .align 4
    .global xt_udivmod32_c
    .type xt_udivmod32_c, @function
xt_udivmod32_c:
    entry   sp, 32
    mov     a10, a2
    mov     a11, a3
    call8   xt_udiv32
    beqz    a4, .Ludm_norem
    s32i    a11, a4, 0
.Ludm_norem:
    mov     a2, a10
    retw.n
    .size xt_udivmod32_c, .-xt_udivmod32_c


/* ----------------------------------------------------------------------------
 * (u32 quot, u32 rem) xt_udiv64_32(u32 hi, u32 lo, u32 den)
 *   a2 = hi, a3 = lo, a4 = den
 *   Returns low 32 bits of quotient in a2, remainder in a3.
 * ---------------------------------------------------------------------------- */
    .section .text.xt_udiv64_32, "ax", @progbits
    .align 4
    .global xt_udiv64_32
    .type xt_udiv64_32, @function
xt_udiv64_32:
    entry   sp, 16

    beqz    a4, .Ludiv64_zero
    movi    a5, 0                   /* quot */
    movi    a6, 0                   /* rem */
    movi    a7, 64

.Ludiv64_loop:
    extui   a8, a6, 31, 1           /* carry out of rem << 1 */
    extui   a9, a2, 31, 1           /* MSB of hi */
    extui   a10, a3, 31, 1          /* MSB of lo */
    slli    a2, a2, 1
    or      a2, a2, a10
    slli    a3, a3, 1
    slli    a6, a6, 1
    or      a6, a6, a9
    slli    a5, a5, 1
    bnez    a8, .Ludiv64_sub
    bltu    a6, a4, .Ludiv64_next
.Ludiv64_sub:
    sub     a6, a6, a4
    addi    a5, a5, 1
.Ludiv64_next:
    addi    a7, a7, -1
    bnez    a7, .Ludiv64_loop

    mov     a2, a5
    mov     a3, a6
    retw.n

.Ludiv64_zero:
    movi    a2, 0
    movi    a3, 0
    retw.n
    .size xt_udiv64_32, .-xt_udiv64_32

/* Low 32 bits of floor(SYSTIMER UNIT0 / 16000) for the S3 52-bit
 * count. Use only low products. The normal division loop alone takes
 * longer than a tight Wi-Fi launch can spend checking the clock. */
    .section .text.xt_systimer_millis, "ax", @progbits
    .align 4
    .literal_position
    .global xt_systimer_millis
    .type xt_systimer_millis, @function
xt_systimer_millis:
    entry   sp, 16
    /* Drop seven bits, then divide by 125.
     * 2^25 = 268435 * 125 + 57. The residue fits in 27 bits. */
    slli    a2, a2, 12
    srli    a2, a2, 12
    srli    a3, a3, 7
    movi    a4, 57
    mull    a4, a2, a4
    add     a3, a3, a4
    movi    a4, 268435
    mull    a2, a2, a4
    /* 2^14 = 131 * 125 + 9. Reduce once more to r < 68000. */
    srli    a5, a3, 14
    movi    a4, 131
    mull    a4, a5, a4
    add     a2, a2, a4
    extui   a3, a3, 0, 14
    addx8   a5, a5, a5
    add     a3, a3, a5
    /* 16777 * 125 = 2^21 - 27. Since 27 * (r+1) < 2^21,
     * the scaled value is strictly between r/125 and (r+1)/125. */
    addi    a3, a3, 1
    movi    a4, 16777
    mull    a3, a3, a4
    extui   a3, a3, 21, 11
    add     a2, a2, a3
    retw.n
    .size xt_systimer_millis, .-xt_systimer_millis
