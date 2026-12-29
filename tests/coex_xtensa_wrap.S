/* Exercise the production TDM, ET check, TX FIFO and WMAC programming together.
 * The test supplies the ROM scheduler and replaces the privileged interrupt
 * mask functions with C hooks via weak linkage. No firmware test switches. */
#include "ble_consts.inc"
    .section .bss.irq_event,"aw",@nobits
    .align 4
    .globl g_xt_irq_event
g_xt_irq_event: .space 4
    .weak s3_rwble_hw_disable
    .weak s3_osi_int_disable
    .weak s3_osi_int_restore
    .set test_irq_masked, 0
/* QEMU dc232b user memory ends at 0x3fffffff. Redirect only the
 * peripheral address literals used by this test to offsets in a RAM array.
 * An unexpected hardware access will still fault. */
    .macro coex_timer dst, val, mock
#ifdef COEX_ROM_ELF
    movi    \dst, (\val - 0x3F000000)
#else
    movi    \dst, \mock
#endif
    .endm
    .macro coex_movi dst, val:vararg
    /* Boot the real controller state machine without installing the
     * silicon-only ROM callbacks. A scratch area absorbs table stores. */
    .set boot_target, 0
    .irp addr, ROM_R_OSI_FUNCS_P, ROM_R_PLF_FUNCS_P, ROM_R_MOD_FUNCS_P, ROM_R_IP_FUNCS_P, ROM_R_HLI_FUNCS_P, ROM_BT_LOG_LEVEL, ROM_CO_DEF_BDADDR, ROM_SDK_CFG_PRIV_OPTS, ROM_BTDM_ENV_P
    .ifc "\val","\addr"
    .set boot_target, 1
    .endif
    .endr
    .irp ptr, g_s3_osi_funcs, g_s3_plf_funcs, g_s3_modules_funcs, g_s3_ip_funcs
    .ifc "\val","\ptr"
    .set boot_target, 2
    .endif
    .endr
    .if boot_target == 1
    movi    \dst, test_boot_scratch
    .exitm
    .elseif boot_target == 2
    movi    \dst, 0
    .exitm
    .endif
    .ifc "\val","ROM_S3_COEX_TIMER_SET"
    coex_timer \dst, \val, test_timer_set
    .exitm
    .endif
    .ifc "\val","ROM_S3_COEX_TIMER_ENABLE"
    coex_timer \dst, \val, test_timer_enable
    .exitm
    .endif
    .ifc "\val","ROM_S3_COEX_TIMER_DISABLE"
    coex_timer \dst, \val, test_timer_disable
    .exitm
    .endif
    .if test_irq_masked
    .ifc "\val","ROM_S3_ETS_DELAY_US"
    movi    \dst, test_tune_pulse
    .exitm
    .endif
    .endif
    .ifc "\val","ROM_S3_ETS_DELAY_US"
    movi    \dst, test_tx_delay
    .exitm
    .endif
    .set mock_rom, 0
    .irp rom, ROM_S3_SET_CHAN_REG, hal_wifi_rf_wake, ROM_BT_DATA_INIT, ROM_SDK_CFG_SET_OPTS, ROM_SDK_CFG_SET_HL_DER, ROM_BLE_UTIL_BUF_ENV_INIT
    .ifc "\val","\rom"
    .set mock_rom, 1
    .endif
    .endr
    .set mock_reg, 0
    .irp addr, 0x60006110, S3_WMAC_BASE, (S3_WMAC_BASE+S3_WMAC_INT_CLR), 0x60033C50, 0x6001C01C, 0x6001C02C, 0x6001C034, 0x6001C080, 0x6001C0A0, \
               0x6000E048, 0x6000E0C4, 0x6000E130, 0x6000E150, 0x6000E170, 0x60035000, \
               0x6000E168, 0x6002600C, 0x6003100C, 0x60031150, 0x6003115C, 0x60031160, \
               0x60033CA4, 0x60033CA8, 0x60033CAC, 0x60033CB0, 0x60033D04, 0x60033D08, \
               0x60034310, 0x60034320, 0x600332AC, 0x6003507C, 0x60035090, 0x60035094, 0x60035084, 0x600350A8, 0x600350AC, 0x600350B0, 0x60035100
    .ifc "\val","\addr"
    .set mock_reg, 1
    .endif
    .endr
    .irp field, PLCP0, PLCP1, PLCP2, CTRL2, DUR
    .ifc "\val","(S3_WMAC_BASE+S3_WMAC_TXQ0_\field)"
    .set mock_reg, 1
    .endif
    .endr
    .if mock_rom
    movi    \dst, coex_rom_noop
    .elseif mock_reg
    movi    \dst, (regs + (\val - 0x60000000))
    .else
    movi    \dst, \val
    .endif
    .endm
#define movi coex_movi
#include "s3_irq_consts.inc"
    .section .text.test_rwble_stamp,"ax",@progbits
    .align 4
    .literal_position
    .globl test_rwble_stamp
test_rwble_stamp:
    entry   sp, 16
    mov     a6, a2
    mov     a7, a3
    S3_RWBLE_STAMP
    retw.n
    .macro coex_call target
    .set boot_stub, 0
    .irp hook, hal_wifi_read_mac, s3_bt_power_clocks_init, s3_lld_env_init, s3_llm_env_init, s3_emi_em_base_init, s3_hci_tl_env_init, s3_intc_init, s3_rwip_init, s3_intc_enable, mc_ble_bond_store, s3_ble_ctrl_stop_adv
    .ifc "\target","\hook"
    .set boot_stub, 1
    .endif
    .endr
    .if boot_stub
    call8   coex_rom_noop
    .exitm
    .endif
    .ifc "\target","s3_osi_rand"
    movi    a10, 1
    .exitm
    .endif
    .ifc "\target","s3_ble_ctrl_start_adv"
    call8   test_start_adv
    .exitm
    .endif
    .ifc "\target","s3_ble_ctrl_send_hci"
    call8   test_send_hci
    .exitm
    .endif
    call8   \target
    .endm
#define call8 coex_call
#include "../arch/xtensa/hal/ble/ble_s3_rom_init.inc"
#include "../arch/xtensa/hal/ble/ble_s3_hci.inc"
#undef call8
    .globl _s3_rxq_push
    .globl g_s3_ble_host
    .globl g_s3_ble_is_ota
    .globl g_s3_coex_shared
    .globl g_s3_hci_conn_handle
    .globl g_s3_hci_encrypted
/* The independent busy input models a hop beginning just after
 * _s3_et_is_active checked the actual RFPLL register. */
#define S3_RFPLL_CTRL  0x6000E0C4
#define S3_RFPLL_BUSY  test_rfpll_busy
#define S3_RFPLL_READ  0x6000E0C0
#define S3_RFPLL_WRITE 0x6000E148
#define S3_RFPLL_DELAY ROM_S3_ETS_DELAY_US
#define S3_RFPLL_I2CRD 0x40005D48
#include "../arch/xtensa/hal/ble/ble_s3_rf_freq.inc"
#undef S3_RFPLL_CTRL
#undef S3_RFPLL_BUSY
#undef S3_RFPLL_READ
#undef S3_RFPLL_WRITE
#undef S3_RFPLL_DELAY
#undef S3_RFPLL_I2CRD
/* Exercise the real LUT programming loop. Replace only privileged PS
 * accesses and the simulated lock response after the hardware pulse. */
    .macro test_rsil dst, level
    .set test_irq_masked, 1
    movi \dst, 0
    .endm
    .macro test_rsr dst, reg
    movi \dst, 0
    .endm
    .macro test_wsr src, reg
    .set test_irq_masked, 0
    .endm
#define rsil test_rsil
#define rsr test_rsr
#define wsr test_wsr
#define rsync
#include "../arch/xtensa/hal/wifi_s3.S"
    .globl s3_ble_ctrl_stop
    .globl s3_ble_ctrl_poll
    .globl g_s3_coex_last_us
    .globl g_s3_coex_bt_boost_ms
    .globl g_s3_coex_et_forced
    .globl g_s3_ble_adv_active
    .globl g_s3_tdm_p0_len
    .globl g_s3_tdm_p0_grace
    .globl g_s3_tdm_sample_ms
    .globl g_s3_tdm_observed_ms
    .globl g_s3_tdm_irq_ms
    .globl g_s3_tdm_irq_seen
    .globl g_s3_coex_et_wait_ms
    .globl g_s3_tx_pend_cnt
    .globl g_s3_tx_pend_len
    .globl g_s3_tx_pend_head
    .globl g_s3_tx_pend_tail
    .globl g_s3_tx_desc
    .globl g_s3_tx_pend_buf
    .globl g_s3_tx_buf
    .globl s3_ble_dyn_prio_get
    .globl s3_wifi_tx_result
    .globl g_s3_rx_desc
    .globl _s3_wifi_i2c_rf_cfg
