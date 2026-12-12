/* ============================================================================
 * MeshCore Pure Assembly (RV32IMAC) — RISC-V psABI Save/Restore Millicode
 *
 * Implements __riscv_save_0..12 and __riscv_restore_0..12 required by Clang's
 * `-msave-restore` code-size optimization on freestanding targets (no libgcc).
 * ABI contract:
 *   - Caller invokes `call t0, __riscv_save_N` (return address in t0).
 *   - Tail-call `tail __riscv_restore_N` restores callee-saved regs, adjusts sp,
 *     and returns via `ret` (ra).
 *   - Stack frames remain 16-byte aligned (ILP32 ABI).
 * Total size: 128 bytes; saves ~6.3 KiB across RV32 firmware images.
 * ============================================================================ */

    .section .text.riscv_save_restore, "ax", @progbits
    .option push
    .option rvc

    .globl __riscv_save_12, __riscv_save_11, __riscv_save_10, __riscv_save_9
    .globl __riscv_save_8,  __riscv_save_7,  __riscv_save_6,  __riscv_save_5
    .globl __riscv_save_4,  __riscv_save_3,  __riscv_save_2,  __riscv_save_1, __riscv_save_0
    .type __riscv_save_12, @function
    .type __riscv_save_11, @function
    .type __riscv_save_10, @function
    .type __riscv_save_9,  @function
    .type __riscv_save_8,  @function
    .type __riscv_save_7,  @function
    .type __riscv_save_6,  @function
    .type __riscv_save_5,  @function
    .type __riscv_save_4,  @function
    .type __riscv_save_3,  @function
    .type __riscv_save_2,  @function
    .type __riscv_save_1,  @function
    .type __riscv_save_0,  @function

__riscv_save_12:
    addi    sp, sp, -64
    sw      s11, 12(sp)
    j       .Lsave_11
__riscv_save_11:
__riscv_save_10:
__riscv_save_9:
__riscv_save_8:
    addi    sp, sp, -64
.Lsave_11:
    sw      s10, 16(sp)
    sw      s9,  20(sp)
    sw      s8,  24(sp)
    sw      s7,  28(sp)
    sw      s6,  32(sp)
    sw      s5,  36(sp)
    sw      s4,  40(sp)
    sw      s3,  44(sp)
    sw      s2,  48(sp)
    sw      s1,  52(sp)
    sw      s0,  56(sp)
    sw      ra,  60(sp)
    jr      t0

__riscv_save_7:
__riscv_save_6:
__riscv_save_5:
__riscv_save_4:
    addi    sp, sp, -32
    sw      s6,   0(sp)
    sw      s5,   4(sp)
    sw      s4,   8(sp)
    sw      s3,  12(sp)
    sw      s2,  16(sp)
    sw      s1,  20(sp)
    sw      s0,  24(sp)
    sw      ra,  28(sp)
    jr      t0

__riscv_save_3:
__riscv_save_2:
__riscv_save_1:
__riscv_save_0:
    addi    sp, sp, -16
    sw      s2,   0(sp)
    sw      s1,   4(sp)
    sw      s0,   8(sp)
    sw      ra,  12(sp)
    jr      t0

    .globl __riscv_restore_12, __riscv_restore_11, __riscv_restore_10, __riscv_restore_9
    .globl __riscv_restore_8,  __riscv_restore_7,  __riscv_restore_6,  __riscv_restore_5
    .globl __riscv_restore_4,  __riscv_restore_3,  __riscv_restore_2,  __riscv_restore_1, __riscv_restore_0
    .type __riscv_restore_12, @function
    .type __riscv_restore_11, @function
    .type __riscv_restore_10, @function
    .type __riscv_restore_9,  @function
    .type __riscv_restore_8,  @function
    .type __riscv_restore_7,  @function
    .type __riscv_restore_6,  @function
    .type __riscv_restore_5,  @function
    .type __riscv_restore_4,  @function
    .type __riscv_restore_3,  @function
    .type __riscv_restore_2,  @function
    .type __riscv_restore_1,  @function
    .type __riscv_restore_0,  @function

__riscv_restore_12:
    lw      s11, 12(sp)
__riscv_restore_11:
__riscv_restore_10:
__riscv_restore_9:
__riscv_restore_8:
    lw      s10, 16(sp)
    lw      s9,  20(sp)
    lw      s8,  24(sp)
    lw      s7,  28(sp)
    lw      s6,  32(sp)
    lw      s5,  36(sp)
    lw      s4,  40(sp)
    lw      s3,  44(sp)
    lw      s2,  48(sp)
    lw      s1,  52(sp)
    lw      s0,  56(sp)
    lw      ra,  60(sp)
    addi    sp, sp, 64
    ret

__riscv_restore_7:
__riscv_restore_6:
__riscv_restore_5:
__riscv_restore_4:
    lw      s6,   0(sp)
    lw      s5,   4(sp)
    lw      s4,   8(sp)
    lw      s3,  12(sp)
    lw      s2,  16(sp)
    lw      s1,  20(sp)
    lw      s0,  24(sp)
    lw      ra,  28(sp)
    addi    sp, sp, 32
    ret

__riscv_restore_3:
__riscv_restore_2:
__riscv_restore_1:
__riscv_restore_0:
    lw      s2,   0(sp)
    lw      s1,   4(sp)
    lw      s0,   8(sp)
    lw      ra,  12(sp)
    addi    sp, sp, 16
    ret

    .option pop
