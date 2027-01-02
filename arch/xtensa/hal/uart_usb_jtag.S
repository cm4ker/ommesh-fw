/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Serial HAL
 * Supports BOTH:
 *   - USB_SERIAL_JTAG (0x60038000): Heltec V4, LilyGo T3-S3 (serial_type = 0)
 *   - UART0           (0x60000000): Heltec V3, Wireless Paper (serial_type = 1)
 * Windowed ABI, dc232b + ESP32-S3 compatible.
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

.equ UART0_BASE,                0x60000000
.equ UART_FIFO_OFF,             0x00
.equ UART_CLKDIV_OFF,           0x14
.equ UART_STATUS_OFF,           0x1C
.equ UART_CLK_CONF_OFF,         0x78
.equ UART_ID_OFF,               0x80

.equ USB_JTAG_BASE,             0x60038000
.equ USB_JTAG_EP1_OFF,          0x00
.equ USB_JTAG_EP1_CONF_OFF,     0x04
.equ USB_JTAG_INT_RAW_OFF,      0x08
.equ USB_JTAG_INT_CLR_OFF,      0x14
.equ USB_JTAG_FRAM_NUM_OFF,     0x24


    .weak g_ps_state
    .weak g_esp_sim_flash_ptr
    .weak g_s3_ble_running
    .weak hal_ble_poll
    .weak hal_millis

/* USB_SERIAL_JTAG TX policy (see _usb_jtag_put):
 *   USB_TX_WAIT_MS  host must drain a committed 64 B packet within this many hal_millis() ticks
 *                   (5 ticks = 4..5 ms = several USB full-speed frames), otherwise the host is
 *                   treated as absent and the "stalled" latch is set.
 *   USB_TAIL_CAP    room for the unsent rest of a frame that was cut by an absent host. */
.equ USB_TX_WAIT_MS,            5
.equ USB_TAIL_CAP,              320

    .bss
    .align 4
g_usb_jtag_stalled: .space 4
g_usb_tail_len:     .space 4        /* bytes of a cut frame still owed to the host */
g_usb_tail:         .space USB_TAIL_CAP

    .text

/* ----------------------------------------------------------------------------
 * void hal_serial_init(void)
 *   For UART0 (serial_type == 1): ensures 115200 baud divider (40MHz / 115200
 *   = 347 = 0x15B, frac = 4). USB_SERIAL_JTAG is already active from ROM boot.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_serial_init
    .type hal_serial_init, @function
hal_serial_init:
    entry   sp, 16
    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    beqz    a8, .Lsinit_done

    /* Lock UART0 core clock to 40 MHz XTAL (SCLK_SEL=3, div=1, TX/RX/SCLK_EN=1)
     * so 115200 baud stays exact across 40 MHz XTAL <-> 80 MHz PLL CPU scaling. */
    movi    a5, UART0_BASE
    movi    a9, 50000
.Lsinit_drain:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8           /* TXFIFO_CNT */
    beqz    a8, .Lsinit_clk
    addi    a9, a9, -1
    bnez    a9, .Lsinit_drain
.Lsinit_clk:
    movi    a8, 0x03700000          /* RX_SCLK_EN(25)|TX_SCLK_EN(24)|SCLK_EN(22)|SCLK_SEL=3(21:20), div=1 */
    s32i    a8, a5, UART_CLK_CONF_OFF
    movi    a8, (4 << 20) | 347     /* 40 MHz / 115200 = 347.222 -> int=347, frag=4 */
    s32i    a8, a5, UART_CLKDIV_OFF
    movi    a8, 0x80000500          /* HIGH_SPEED=0, REG_UPDATE=1 -> sync into UART core clock */
    s32i    a8, a5, UART_ID_OFF
    memw
    movi    a9, 50000
.Lsinit_sync:
    l32i    a8, a5, UART_ID_OFF
    bbci    a8, 31, .Lsinit_done
    addi    a9, a9, -1
    bnez    a9, .Lsinit_sync
.Lsinit_done:
    retw.n
    .size hal_serial_init, .-hal_serial_init


/* ----------------------------------------------------------------------------
 * u32 _usb_jtag_put(const u8 *buf, u32 len) -> bytes NOT written (0 = all queued)
 *   Pushes bytes into the 64 B USB_SERIAL_JTAG IN FIFO.
 *   Register map: a2=buf a3=bytes left a4=bytes written by this call (0 = frame not
 *   started) a5=USB base a6=&g_usb_jtag_stalled a7=bytes in the current 64 B packet;
 *   sp+0 = wait start ms, sp+4 = last sampled ms.
 *   - Every full 64 B packet is committed with WR_DONE at once; the last short packet
 *     is committed at the end.
 *   - A frame never starts while the stalled latch is set and EP1 is busy: it returns
 *     with 0 bytes written, so nothing half-written reaches the host.
 *   - Once a frame has started, each packet gets USB_TX_WAIT_MS for the host to drain
 *     EP1 (an active host drains in <1 ms). BLE is polled while waiting so the Wi-Fi/BLE
 *     TDM keeps running. Only a truly absent host runs into the timeout.
 * ---------------------------------------------------------------------------- */
    .align 4
    .type _usb_jtag_put, @function
_usb_jtag_put:
    entry   sp, 48
    movi    a5, USB_JTAG_BASE
    movi    a6, g_usb_jtag_stalled
    movi    a4, 0
    movi    a7, 0
.Lup_loop:
    beqz    a3, .Lup_done
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lup_put
    /* EP1 busy: at frame start with the latch set drop the whole frame (0 bytes written) */
    bnez    a4, .Lup_wait
    l32i    a8, a6, 0
    bnez    a8, .Lup_exit
.Lup_wait:
    movi    a8, hal_millis
    beqz    a8, .Lup_spin           /* no clock: bounded spin */
    callx8  a8                      /* a10 = now_ms (a2..a7 preserved) */
    s32i    a10, sp, 0
    s32i    a10, sp, 4
.Lup_wl:
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lup_put
    l32i    a9, sp, 4
    l32i    a8, sp, 0
    sub     a9, a9, a8              /* elapsed ticks since the wait began */
    movi    a8, USB_TX_WAIT_MS
    bgeu    a9, a8, .Lup_timeout
    movi    a8, g_s3_ble_running
    beqz    a8, .Lup_tick
    l32i    a8, a8, 0
    beqz    a8, .Lup_tick
    movi    a8, hal_ble_poll
    beqz    a8, .Lup_tick
    l32i    a10, sp, 4
    callx8  a8                      /* keep the BLE/Wi-Fi TDM running while we wait */
.Lup_tick:
    movi    a8, hal_millis
    callx8  a8
    s32i    a10, sp, 4
    j       .Lup_wl
.Lup_spin:
    movi    a9, 60000
.Lup_sl:
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lup_put
    addi    a9, a9, -1
    bnez    a9, .Lup_sl
.Lup_timeout:
    movi    a8, 1
    s32i    a8, a6, 0               /* latch: host is not draining EP1 */
    beqz    a7, .Lup_exit
    movi    a8, 1                   /* commit a partial packet so it is not glued to later data */
    s32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    memw
    j       .Lup_exit
.Lup_put:
    movi    a8, 0
    s32i    a8, a6, 0               /* EP1 accepts data again: clear the latch */
    l8ui    a8, a2, 0
    s32i    a8, a5, USB_JTAG_EP1_OFF
    memw
    addi    a2, a2, 1
    addi    a3, a3, -1
    addi    a4, a4, 1
    addi    a7, a7, 1
    bnei    a7, 64, .Lup_loop
    movi    a8, 1                   /* WR_DONE: send the full 64 B packet now */
    s32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    memw
    movi    a7, 0
    j       .Lup_loop
.Lup_done:
    beqz    a4, .Lup_exit           /* 0 bytes written -> no flush/ZLP */
    bnez    a7, .Lup_flush          /* final short packet (1..63 B) -> immediate WR_DONE */

    /* Exact 64*N-byte transfer: HW auto-flushed the final 64 B packet. Wait bounded
     * for host to drain EP1 (SERIAL_IN_EP_DATA_FREE == 1) then write WR_DONE = 1
     * with 0 bytes (ZLP), matching ESP-IDF vfs_usb_serial_jtag.c:271-276. */
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lup_flush
    movi    a8, hal_millis
    beqz    a8, .Lup_zlp_spin
    callx8  a8                      /* a10 = now_ms */
    s32i    a10, sp, 0
    s32i    a10, sp, 4
.Lup_zlp_wl:
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lup_flush
    l32i    a9, sp, 4
    l32i    a8, sp, 0
    sub     a9, a9, a8
    movi    a8, USB_TX_WAIT_MS
    bgeu    a9, a8, .Lup_zlp_to
    movi    a8, g_s3_ble_running
    beqz    a8, .Lup_zlp_tick
    l32i    a8, a8, 0
    beqz    a8, .Lup_zlp_tick
    movi    a8, hal_ble_poll
    beqz    a8, .Lup_zlp_tick
    l32i    a10, sp, 4
    callx8  a8
.Lup_zlp_tick:
    movi    a8, hal_millis
    callx8  a8
    s32i    a10, sp, 4
    j       .Lup_zlp_wl
.Lup_zlp_spin:
    movi    a9, 60000
.Lup_zlp_sl:
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbsi    a8, 1, .Lup_flush
    addi    a9, a9, -1
    bnez    a9, .Lup_zlp_sl
.Lup_zlp_to:
    movi    a8, 1
    s32i    a8, a6, 0               /* host stopped draining: latch stall, do not hang */
    j       .Lup_exit
.Lup_flush:
    movi    a8, 1                   /* WR_DONE (final short packet or 0-byte ZLP) */
    s32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    memw
.Lup_exit:
    mov     a2, a3
    retw.n
    .size _usb_jtag_put, .-_usb_jtag_put

/* ----------------------------------------------------------------------------
 * u32 hal_serial_write(const u8 *buf, u32 len) / hal_serial_try_write -> 1 = accepted
 *   a2 = buf, a3 = len
 *   USB_SERIAL_JTAG: 0 = nothing was written (frame dropped whole, host absent).
 *   If the host disappears mid-frame the unsent rest is kept (g_usb_tail) and sent
 *   before anything else once EP1 drains again, so the host never sees a truncated
 *   frame glued to the next one; the call still returns 1 (frame accepted).
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_serial_try_write
    .type hal_serial_try_write, @function
hal_serial_try_write:
    .global hal_serial_write
    .type hal_serial_write, @function
hal_serial_write:
    entry   sp, 32
    beqz    a3, .Lsw_ok

    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    bnez    a8, .Lsw_uart0

    /* --- USB_SERIAL_JTAG (0x60038000): frame-atomic write, see _usb_jtag_put --- */
    movi    a4, g_usb_tail_len
    l32i    a5, a4, 0               /* a5 = bytes of an earlier, cut frame still owed */
    beqz    a5, .Lsw_usb_frame
    movi    a10, g_usb_tail
    mov     a11, a5
    call8   _usb_jtag_put           /* a10 = bytes still unsent */
    mov     a6, a10
    s32i    a6, a4, 0
    beqz    a6, .Lsw_usb_frame      /* cut frame completed: now the new frame */
    beq     a6, a5, .Lsw_fail       /* host still absent: drop this frame whole, keep the tail */
    sub     a7, a5, a6              /* part of the tail went out: move the rest to the front */
    movi    a8, g_usb_tail
    add     a9, a8, a7
.Lsw_tl_mv:
    l8ui    a10, a9, 0
    s8i     a10, a8, 0
    addi    a9, a9, 1
    addi    a8, a8, 1
    addi    a6, a6, -1
    bnez    a6, .Lsw_tl_mv
    j       .Lsw_fail
.Lsw_usb_frame:
    mov     a10, a2
    mov     a11, a3
    call8   _usb_jtag_put           /* a10 = bytes NOT written */
    beqz    a10, .Lsw_ok
    beq     a10, a3, .Lsw_fail      /* nothing written: clean whole-frame drop */
    /* Host stopped draining in the middle of the frame: keep the unsent rest */
    sub     a7, a3, a10             /* bytes already in the FIFO */
    add     a9, a2, a7              /* first unsent byte */
    movi    a6, USB_TAIL_CAP
    mov     a5, a10
    bgeu    a6, a5, .Lsw_tl_fit
    mov     a5, a6                  /* (never for binary frames) */
.Lsw_tl_fit:
    movi    a4, g_usb_tail_len
    s32i    a5, a4, 0
    movi    a8, g_usb_tail
.Lsw_tl_sv:
    l8ui    a10, a9, 0
    s8i     a10, a8, 0
    addi    a9, a9, 1
    addi    a8, a8, 1
    addi    a5, a5, -1
    bnez    a5, .Lsw_tl_sv
    j       .Lsw_ok

    /* --- UART0 (0x60000000): bounded wait + BLE poll while TXFIFO >= 120 --- */
.Lsw_uart0:
    movi    a5, UART0_BASE
.Lsw_u0_next:
    movi    a6, 200000              /* bounded spin per byte so UART0 never hangs */
.Lsw_u0_loop:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8           /* TXFIFO_CNT */
    movi    a9, 120
    bltu    a8, a9, .Lsw_u0_put
    addi    a6, a6, -1
    beqz    a6, .Lsw_fail
    movi    a8, g_s3_ble_running
    beqz    a8, .Lsw_u0_loop
    l32i    a8, a8, 0
    beqz    a8, .Lsw_u0_loop
    movi    a8, hal_ble_poll
    beqz    a8, .Lsw_u0_loop
    movi    a8, hal_millis
    beqz    a8, .Lsw_u0_loop
    callx8  a8                      /* a10 = now_ms (a2,a3,a5,a6 preserved) */
    movi    a8, hal_ble_poll
    callx8  a8
    j       .Lsw_u0_loop
.Lsw_u0_put:
    l8ui    a8, a2, 0
    s32i    a8, a5, UART_FIFO_OFF
    memw
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lsw_u0_next

.Lsw_ok:
    movi    a2, 1
    retw.n
.Lsw_fail:
    movi    a2, 0
    retw.n
    .size hal_serial_write, .-hal_serial_write


/* ----------------------------------------------------------------------------
 * i32 hal_serial_read_byte(void)
 *   Non-blocking read: returns 0..255 or -1 if no byte is available.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_serial_read_byte
    .type hal_serial_read_byte, @function
hal_serial_read_byte:
    entry   sp, 16

    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    bnez    a8, .Lsr_uart0

    /* --- USB_SERIAL_JTAG (0x60038000) --- */
    movi    a5, USB_JTAG_BASE
    l32i    a8, a5, USB_JTAG_EP1_CONF_OFF
    bbci    a8, 2, .Lsr_empty       /* bit 2 = SERIAL_OUT_EP_DATA_AVAIL */
    movi    a4, g_usb_jtag_stalled
    movi    a8, 0
    s32i    a8, a4, 0               /* host active -> unlatch TX stall */
    l32i    a2, a5, USB_JTAG_EP1_OFF
    extui   a2, a2, 0, 8
    retw.n

    /* --- UART0 (0x60000000) --- */
.Lsr_uart0:
    movi    a5, UART0_BASE
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 0, 8            /* RXFIFO_CNT */
    beqz    a8, .Lsr_empty
    l32i    a2, a5, UART_FIFO_OFF
    extui   a2, a2, 0, 8
    retw.n

.Lsr_empty:
    movi    a2, -1
    retw.n
    .size hal_serial_read_byte, .-hal_serial_read_byte

/* ----------------------------------------------------------------------------
 * u32 hal_usb_host_active(void) -> 1 if USB-Serial/JTAG host active, else 0
 *   Always returns 0 on UART0 CP2102 boards (Heltec V3, Heltec Paper) and QEMU.
 *   On native USB-Serial/JTAG boards (Heltec V4, T3-S3), tracks SOF counter
 *   changes in USB_SERIAL_JTAG_FRAM_NUM (0x60038024) within 3000 ms window.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_serial_poll, "ax", @progbits
    .align 4
    .global hal_serial_poll
    .type hal_serial_poll, @function
hal_serial_poll:
    entry   sp, 16
    retw.n
    .size hal_serial_poll, .-hal_serial_poll

/* ----------------------------------------------------------------------------
 * void hal_usb_on_bus_reset(void)
 *   Drops any orphaned pre-reset cut-frame tail bytes and clears the TX stall
 *   latch whenever USB_BUS_RESET_INT_RAW (bit 9) is observed & cleared (both
 *   from hal_usb_host_active() and from hal_idle_sleep_ms() in wdt_clk.S).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_usb_on_bus_reset, "ax", @progbits
    .align 4
    .global hal_usb_on_bus_reset
    .type hal_usb_on_bus_reset, @function
hal_usb_on_bus_reset:
    entry   sp, 16
    movi    a9, 0
    movi    a8, g_usb_tail_len
    s32i    a9, a8, 0               /* drop stale pre-reset cut-frame bytes */
    movi    a8, g_usb_jtag_stalled
    s32i    a9, a8, 0               /* clear stall latch on fresh USB reset */
    memw
    retw.n
    .size hal_usb_on_bus_reset, .-hal_usb_on_bus_reset

    .section .text.hal_usb_host_active, "ax", @progbits
    .align 4
    .global hal_is_ext_powered
    .type hal_is_ext_powered, @function
hal_is_ext_powered:
    .global hal_usb_host_active
    .type hal_usb_host_active, @function
hal_usb_host_active:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Luha_no
1:
    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    bnez    a8, .Luha_no

    movi    a7, USB_JTAG_BASE
    l32i    a4, a7, USB_JTAG_FRAM_NUM_OFF
    extui   a4, a4, 0, 11           /* FRAM_NUM[10:0] */
    l32i    a7, a7, USB_JTAG_INT_RAW_OFF
    extui   a7, a7, 9, 1            /* USB_BUS_RESET_INT_RAW (bit 9) */
    beqz    a7, 15f
    movi    a8, USB_JTAG_BASE
    movi    a9, (1 << 9)
    s32i    a9, a8, USB_JTAG_INT_CLR_OFF
    call8   hal_usb_on_bus_reset
15:
    call8   hal_millis
    mov     a5, a10                 /* now_ms */

    movi    a6, g_ps_state
    beqz    a6, .Luha_no
    bnez    a7, .Luha_active        /* USB bus reset detected -> hold 40 MHz for enumeration */
    l16ui   a8, a6, PS_OFF_LAST_SOF_NUM
    beq     a4, a8, .Luha_same
.Luha_active:
    s16i    a4, a6, PS_OFF_LAST_SOF_NUM
    bnez    a5, 16f
    movi    a5, 1
16: s32i    a5, a6, PS_OFF_LAST_SOF_MS
    movi    a8, 1
    s8i     a8, a6, PS_OFF_USB_ACTIVE
    movi    a2, 1
    retw.n

.Luha_same:
    l32i    a8, a6, PS_OFF_LAST_SOF_MS
    bnez    a8, 2f
    beqz    a4, .Luha_clear
2:
    sub     a9, a5, a8
    movi    a10, 3000
    bgeu    a9, a10, .Luha_clear
    movi    a8, 1
    s8i     a8, a6, PS_OFF_USB_ACTIVE
    movi    a2, 1
    retw.n

.Luha_clear:
    movi    a8, 0
    s8i     a8, a6, PS_OFF_USB_ACTIVE
.Luha_no:
    movi    a2, 0
    retw.n
    .size hal_usb_host_active, .-hal_usb_host_active
