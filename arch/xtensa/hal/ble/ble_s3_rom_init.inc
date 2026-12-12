/* ============================================================================
 * ommesh-fw Pure Xtensa LX7 — ESP32-S3 Mask ROM BLE 5.0 Controller Shim
 * Provides the cooperative bare-metal OSI vtable, static heap, ROM init
 * wrappers, VHCI callbacks, and direct ROM advertising/connection control.
 *
 * ZERO Espressif .a blobs, ZERO FreeRTOS threads!
 * Compatible with BOTH qemu-xtensa-static (-cpu dc232b) AND ESP32-S3 silicon.
 * ============================================================================ */

/* --- ESP32-S3 Mask ROM BLE DRAM Addresses (esp32s3.rom.ld) --- */
.equ ROM_BTDM_ENV_P,            0x3FCEFFA0
.equ ROM_P_BLE_UTIL_BUF_ENV,    0x3FCEFF7C
.equ ROM_P_LLD_ENV,             0x3FCEFF78
.equ ROM_P_LLM_ENV,             0x3FCEFF74
.equ ROM_R_HLI_FUNCS_P,         0x3FCEFF6C
.equ ROM_R_IP_FUNCS_P,          0x3FCEFF68
.equ ROM_R_MOD_FUNCS_P,         0x3FCEFF64
.equ ROM_R_OSI_FUNCS_P,         0x3FCEFF60
.equ ROM_R_PLF_FUNCS_P,         0x3FCEFF5C
.equ ROM_VHCI_ENV_P,            0x3FCEFF58
.equ ROM_AA_GEN,                0x3FCEFF54
.equ ROM_BTDM_PWR_STATE,        0x3FCEFEF4
.equ ROM_HCI_ENV,               0x3FCEFE21
.equ ROM_HCI_EXT_HOST,          0x3FCEFE20
.equ ROM_HCI_TL_ENV,            0x3FCEFDEC
.equ ROM_LLC_ENV,               0x3FCEFCD8
.equ ROM_LLD_EXP_SYNC_POS,      0x3FCEFC80
.equ ROM_RWIP_ENV,              0x3FCEFBFC
.equ ROM_RWIP_PARAM,            0x3FCEFBF0
.equ ROM_RWIP_PROG_DELAY,       0x3FCEFBEC
.equ ROM_RWIP_RF,               0x3FCEFBB4
.equ ROM_TASK_DESC_LLC,         0x3FCEFA08
.equ ROM_TASK_DESC_LLM,         0x3FCEF9FC
.equ ROM_CO_DEF_BDADDR,         0x3FCEF9E8
.equ ROM_BT_LOG_LEVEL,          0x3FCEF9E0
.equ ROM_SDK_CFG_PRIV_OPTS,     0x3FCEF958

/* --- Key ESP32-S3 Mask ROM BLE Entry Points --- */
.equ ROM_SDK_CFG_SET_OPTS,      0x4000507C  /* r_sdk_config_set_opts */
.equ ROM_SDK_CFG_GET_OPTS,      0x4000504C  /* r_sdk_config_get_opts */
.equ ROM_SDK_CFG_SET_HL_DER,    0x40005070  /* r_sdk_config_set_hl_derived_opts */
.equ ROM_BLE_UTIL_BUF_ENV_INIT, 0x40003204  /* r_ble_util_buf_env_init */
.equ ROM_BLE_UTIL_BUF_RX_ALLOC, 0x40003240  /* r_ble_util_buf_rx_alloc */
.equ ROM_BLE_UTIL_BUF_ADV_ALLOC,0x400031D4  /* r_ble_util_buf_adv_tx_alloc */
.equ ROM_BLE_UTIL_BUF_ADV_FREE, 0x400031E0  /* r_ble_util_buf_adv_tx_free */
.equ ROM_BLE_UTIL_BUF_RX_NB,    0x40003210  /* r_ble_util_buf_get_rx_buf_nb */
.equ ROM_EMI_GET_ADDR_BY_OFF,   0x40003648  /* r_emi_get_mem_addr_by_offset */
.equ ROM_KE_INIT,               0x40003A08  /* r_ke_init */
.equ ROM_KE_MEM_INIT,           0x40003A2C  /* r_ke_mem_init */
.equ ROM_KE_TASK_CREATE,        0x40003B1C  /* r_ke_task_create */
.equ ROM_KE_TASK_HANDLER_GET,   0x40003B34  /* r_ke_task_handler_get */
.equ ROM_KE_EVENT_CB_SET,       0x40003984  /* r_ke_event_callback_set */
.equ ROM_CO_LIST_POOL_INIT,     0x400034EC  /* r_co_list_pool_init */
.equ ROM_CO_LIST_INIT,          0x400034BC  /* r_co_list_init */
.equ ROM_HCI_EVT_MASK_SET,      0x40003828  /* r_hci_evt_mask_set */
.equ ROM_HCI_FC_INIT,           0x40003870  /* r_hci_fc_init */
.equ ROM_HCI_TL_SAVE_PKT,       0x40003930  /* r_hci_tl_save_pkt */
.equ ROM_HCI_TL_PKT_HANDLER,    0x4000390C  /* r_hci_tl_hci_pkt_handler */
.equ ROM_HCI_TL_CMD_HDR_CB,     0x400038E8  /* r_hci_tl_cmd_hdr_rx_evt_handler */
.equ ROM_HCI_TL_CMD_PLD_CB,     0x400038F4  /* r_hci_tl_cmd_pld_rx_evt_handler */
.equ ROM_HCI_TL_TX_DONE_CB,     0x40003918  /* r_hci_tl_hci_tx_done_evt_handler */
.equ ROM_HCI_BASIC_CMD_SEND,    0x40003780  /* r_hci_basic_cmd_send_2_controller */
.equ ROM_RW_CRYPTO_AES_INIT,    0x40004C98  /* r_rw_crypto_aes_init */
.equ ROM_VSHCI_INIT,            0x400050DC  /* r_vshci_init */
.equ ROM_BT_RMA_INIT,           0x40003390  /* r_bt_rma_init */
.equ ROM_BT_RTP_INIT,           0x400033F0  /* r_bt_rtp_init */
.equ ROM_MISC_INIT,             0x40004BA8  /* r_misc_init */
.equ ROM_SCH_ALARM_INIT,        0x40004E84  /* r_sch_alarm_init */
.equ ROM_SCH_ARB_INIT,          0x40004ED8  /* r_sch_arb_init */
.equ ROM_SCH_PLAN_INIT,         0x40004F2C  /* r_sch_plan_init */
.equ ROM_SCH_PROG_INIT,         0x40004F98  /* r_sch_prog_init */
.equ ROM_SCH_SLICE_INIT,        0x40005010  /* r_sch_slice_init */
.equ ROM_LLD_ADV_INIT,          0x40004080  /* r_lld_adv_init */
.equ ROM_LLD_ADV_START,         0x400040EC  /* r_lld_adv_start */
.equ ROM_LLD_ADV_STOP,          0x400040F8  /* r_lld_adv_stop */
.equ ROM_LLD_ADV_DATA_SET,      0x40003FB4  /* r_lld_adv_adv_data_set */
.equ ROM_LLD_SCAN_RSP_SET,      0x400040C8  /* r_lld_adv_scan_rsp_data_set */
.equ ROM_LLD_CON_INIT,          0x4000426C  /* r_lld_con_init */
.equ ROM_LLD_CON_START,         0x40004344  /* r_lld_con_start */
.equ ROM_LLC_START,             0x40003F6C  /* r_llc_start */
.equ ROM_LLC_CLEANUP,           0x40003C0C  /* r_llc_cleanup */
.equ ROM_LLC_HCI_TAB_GET,       0x40003CA8  /* r_llc_hci_cmd_handler_tab_p_get */
.equ ROM_LLC_LLCP_TAB_GET,      0x40003F9C  /* r_llcp_pdu_handler_tab_p_get */
.equ ROM_LLM_ACT_FREE_GET,      0x400049BC  /* r_llm_activity_free_get */
.equ ROM_RWIP_PREVENT_SLP_SET,  0x40004DC4  /* r_rwip_prevent_sleep_set */
.equ ROM_RWIP_TIME_GET,         0x40004E00  /* r_rwip_time_get */
.equ ROM_RWIP_WLCOEX_SET,       0x40004E6C  /* r_rwip_wlcoex_set */
.equ ROM_LLD_ADV_END_IND_HND,   0x40002EE0  /* lld_adv_end_ind_handler */

    .weak g_s3_wifi_ch_pend
    .weak hal_wifi_set_channel
    .weak s3_wifi_flush_pending_tx
    .weak hal_delay_ms

/* --- Static BSS State & Cooperative Pool for ROM BLE Controller --- */
    .section .bss.s3_ble_ctrl, "aw", @nobits
    .align 16
g_s3_ble_heap:          .space 12288        /* 12 KB static allocator for ROM structs */
g_s3_ble_heap_pos:      .space 4
    .align 16
g_s3_ke_heap_env:       .space 2560         /* KE_MEM_ENV (2.5 KB) */
g_s3_ke_heap_msg:       .space 8192         /* KE_MEM_KE_MSG (8 KB) */
g_s3_ke_heap_nonret:    .space 2048         /* KE_MEM_NON_RETENTION (2 KB) */
    .align 4
g_s3_btdm_env:          .space 44           /* btdm_env_t (40B) */
g_s3_vhci_env:          .space 32           /* vhci_env_t */
g_s3_sdk_opts_ext:      .space 44           /* sdk_cfg_opts_ext */
g_s3_sdk_priv_ext:      .space 16           /* sdk_cfg_priv_opts_extend */
g_s3_hli_null_tbl:      .space 32           /* null HLI hooks */
g_s3_llm_act_cfg0:      .space 64           /* legacy adv set 0 param block for ROM llm */
g_s3_int_nest_sp:       .space 4            /* critical section PS nesting depth */
g_s3_int_nest_ps:       .space 64           /* up to 16 nested PS saves */
g_s3_prng_state:        .space 4
g_s3_ble_sched_pend:    .space 4            /* cooperative r_rwip_schedule pending flag */
g_s3_ble_adv_em_buf:    .space 4            /* EM offset of current ADV data buffer */
g_s3_ble_srsp_em_buf:   .space 4            /* EM offset of current SCAN_RSP buffer */
g_s3_ble_adv_active:    .space 4
g_s3_ble_bdaddr:        .space 8            /* 6-byte LE public BD_ADDR from eFuse */
g_s3_ble_diag_stage:    .space 4            /* boot progress diagnostic word */
g_s3_coex_last_us:      .space 4            /* last TDM phase switch (ms) */
    .globl g_s3_coex_phase
g_s3_coex_phase:        .space 4            /* 0 = Wi-Fi phase (32ms), 1 = BT phase (47ms) */
g_s3_coex_bt_boost_ms:  .space 4            /* hold BT phase until this ms (1.5s conn setup) */
g_s3_llc_enc_state:     .space 4            /* 4B LLC encryption state bitmap for ROM */
g_s3_ble_qa_cfg:        .space 40           /* 40B ble_ll_qa_config for ROM */
g_s3_ble_isr_err:       .space 96           /* 96B ble_isr_error_state for ROM */
g_s3_lld_cntl_info:     .space 96           /* 96B lld_con_cntl_pkt_info for ROM */
g_s3_sch_prog_st:       .space 32           /* 32B sch_prog_state for ROM */
    .globl g_s3_ble_running
g_s3_ble_running:       .space 4

/* --- Static ROM Config & OSI Function Table (.rodata) --- */
    .section .rodata.s3_ble_cfg, "a", @progbits
    .align 4

/* Default HCI event masks (matches hci.o) & BLE 4.2 local features (1M PHY + LE Enc + DLE) */
g_s3_hci_def_evt_mask:
    .byte 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x3F
g_s3_hci_le_def_evt_mask:
    .byte 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0x00, 0x00
g_s3_le_feats_42:
    .byte 0x2D, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00

/* esp_bt_controller_config_t (72 bytes, BLE-only VHCI, max_act=2, no sleep) */
    .align 4
g_s3_bt_cfg:
    .word 0x5A5AA5A5                /* +0  magic */
    .word 0x02509280                /* +4  version */
    .hword 4096                     /* +8  controller_task_stack_size */
    .byte 23                        /* +10 controller_task_prio */
    .byte 0                         /* +11 controller_task_run_cpu */
    .byte 1                         /* +12 bluetooth_mode = BLE (1) */
    .byte 2                         /* +13 ble_max_act = 2 (1 adv + 1 conn) */
    .byte 0                         /* +14 sleep_mode = 0 (disabled) */
    .byte 0                         /* +15 sleep_clock = 0 */
    .byte 12                        /* +16 ble_st_acl_tx_buf_nb = 12 (matches EM pool) */
    .byte 0                         /* +17 ble_hw_cca_check = 0 */
    .hword 30                       /* +18 ble_adv_dup_filt_max */
    .byte 0                         /* +20 coex_param_en = false */
    .byte 0                         /* +21 ce_len_type = 0 */
    .byte 0                         /* +22 coex_use_hooks = false */
    .byte 1                         /* +23 hci_tl_type = 1 (VHCI) */
    .word 0                         /* +24 hci_tl_funcs = NULL */
    .byte 0                         /* +28 txant_dft = 0 */
    .byte 0                         /* +29 rxant_dft = 0 */
    .byte 12                        /* +30 txpwr_dft = +9 dBm */
    .byte 0                         /* +31 pad */
    .word 0x00000001                /* +32 cfg_mask */
    .byte 0                         /* +36 scan_duplicate_mode */
    .byte 0                         /* +37 scan_duplicate_type */
    .hword 100                      /* +38 normal_adv_size */
    .hword 0                        /* +40 mesh_adv_size */
    .byte 0                         /* +42 coex_phy_coded_tx_rx_time_limit */
    .byte 0                         /* +43 pad */
    .word 0x02010000                /* +44 hw_target_code (ESP32-S3) */
    .byte 5                         /* +48 slave_ce_len_min = 5 */
    .byte 0                         /* +49 hw_recorrect_en = 0 */
    .byte 75                        /* +50 cca_thresh = 75 */
    .byte 0                         /* +51 pad */
    .hword 0                        /* +52 scan_backoff_upperlimitmax */
    .hword 0                        /* +54 dup_list_refresh_period */
    .byte 0                         /* +56 ble_50_feat_supp = false (4.2 legacy) */
    .byte 0                         /* +57 ble_cca_mode = 0 */
    .byte 0                         /* +58 ble_data_lenth_zero_aux = 0 */
    .byte 0                         /* +59 ble_chan_ass_en = 0 */
    .byte 0                         /* +60 ble_ping_en = 0 */
    .byte 0                         /* +61 ble_llcp_disc_flag = 0 */
    .byte 0                         /* +62 run_in_flash = false */
    .byte 0                         /* +63 dtm_en = false */
    .byte 1                         /* +64 enc_en = true */
    .byte 0                         /* +65 qa_test = false */
    .byte 1                         /* +66 connect_en = true */
    .byte 0                         /* +67 scan_en = false */
    .byte 0                         /* +68 ble_aa_check = false */
    .byte 1                         /* +69 adv_en = true */
    .byte 0, 0                      /* +70 pad -> 72B */

/* osi_funcs_s (63 words, magic=0xFADEBEAD, version=0x0001000B) */
    .align 4
g_s3_osi_funcs:
    .word 0xFADEBEAD                /* +0   magic */
    .word 0x0001000B                /* +4   version */
    .word s3_ret0                   /* +8   interrupt_alloc */
    .word s3_ret0                   /* +12  interrupt_free */
    .word s3_ret0                   /* +16  interrupt_handler_set */
    .word s3_osi_int_disable        /* +20  interrupt_disable */
    .word s3_osi_int_restore        /* +24  interrupt_restore */
    .word s3_ret0                   /* +28  task_yield */
    .word s3_ret0                   /* +32  task_yield_from_isr */
    .word s3_ret1                   /* +36  semphr_create -> non-null handle */
    .word s3_ret0                   /* +40  semphr_delete */
    .word s3_ret1                   /* +44  semphr_take_from_isr */
    .word s3_osi_sem_give           /* +48  semphr_give_from_isr */
    .word s3_ret1                   /* +52  semphr_take */
    .word s3_osi_sem_give           /* +56  semphr_give */
    .word s3_ret1                   /* +60  mutex_create */
    .word s3_ret0                   /* +64  mutex_delete */
    .word s3_ret1                   /* +68  mutex_lock */
    .word s3_ret1                   /* +72  mutex_unlock */
    .word s3_ret1                   /* +76  queue_create */
    .word s3_ret0                   /* +80  queue_delete */
    .word s3_osi_sem_give           /* +84  queue_send */
    .word s3_osi_sem_give           /* +88  queue_send_from_isr */
    .word s3_ret0                   /* +92  queue_recv */
    .word s3_ret0                   /* +96  queue_recv_from_isr */
    .word s3_ret1                   /* +100 task_create */
    .word s3_ret0                   /* +104 task_delete */
    .word s3_ret0                   /* +108 is_in_isr */
    .word s3_ret0                   /* +112 cause_sw_intr_to_core */
    .word s3_osi_malloc             /* +116 malloc */
    .word s3_osi_malloc             /* +120 malloc_internal */
    .word s3_ret0                   /* +124 free (bump arena reset on stop) */
    .word s3_osi_read_efuse_mac     /* +128 read_efuse_mac */
    .word s3_osi_srand              /* +132 srand */
    .word s3_osi_rand               /* +136 rand */
    .word s3_ret0                   /* +140 btdm_lpcycles_2_hus */
    .word s3_ret0                   /* +144 btdm_hus_2_lpcycles */
    .word s3_ret0                   /* +148 btdm_sleep_check_duration */
    .word s3_ret0                   /* +152 btdm_sleep_enter_phase1 */
    .word s3_ret0                   /* +156 btdm_sleep_enter_phase2 */
    .word s3_ret0                   /* +160 btdm_sleep_exit_phase1 */
    .word s3_ret0                   /* +164 btdm_sleep_exit_phase2 */
    .word s3_ret0                   /* +168 btdm_sleep_exit_phase3 */
    .word s3_ret0                   /* +172 coex_wifi_sleep_set */
    .word s3_ret0                   /* +176 coex_core_ble_conn_dyn_prio_get */
    .word s3_ret0                   /* +180 coex_schm_register_btdm_callback */
    .word s3_ret0                   /* +184 coex_schm_status_bit_set */
    .word s3_ret0                   /* +188 coex_schm_status_bit_clear */
    .word s3_ret0                   /* +192 coex_schm_interval_get */
    .word s3_ret0                   /* +196 coex_schm_curr_period_get */
    .word s3_ret0                   /* +200 coex_schm_curr_phase_get */
    .word s3_ret0                   /* +204 interrupt_on */
    .word s3_ret0                   /* +208 interrupt_off */
    .word s3_ret0                   /* +212 esp_hw_power_down */
    .word s3_ret0                   /* +216 esp_hw_power_up */
    .word s3_ret0                   /* +220 ets_backup_dma_copy */
    .word s3_osi_malloc             /* +224 malloc_retention */
    .word 0x40000600                /* +228 ets_delay_us (Mask ROM) */
    .word s3_ret0                   /* +232 btdm_rom_table_ready */
    .word s3_ret0                   /* +236 coex_bt_wakeup_request */
    .word s3_ret0                   /* +240 coex_bt_wakeup_request_end */
    .word s3_osi_get_time_us        /* +244 get_time_us */
    .word s3_ret0                   /* +248 assert */

/* ============================================================================
 * Minimal OSI Callbacks & Trivial Stubs
 * ============================================================================ */
    .section .text.s3_ble_osi, "ax", @progbits
    .align 4
    .literal_position

    .align 4
s3_ret0:
s3_platform_reset:
s3_assert_err:
s3_assert_param:
s3_assert_warn:
    entry   sp, 16
    movi    a2, 0
    retw.n

    .align 4
s3_ret1:
    entry   sp, 16
    movi    a2, 1
    retw.n

    .align 4
s3_coex_pti_tbl_get:
    /* Returns 0xFFFFFFFF (PTI=15 for all 16 BLE packet priority slots) so
     * ROM r_rwip_wlcoex_set(1) programs 0x6003115C/60 > Wi-Fi default PTI=4! */
    entry   sp, 16
    movi    a2, -1
    retw.n

    .align 4
s3_ret_nvds_fail:
    entry   sp, 16
    movi    a2, 8                   /* NVDS_FAIL */
    retw.n

    .align 4
s3_sdk_cfg_opts_ext_get:
    entry   sp, 16
    movi    a2, g_s3_sdk_opts_ext
    retw.n

    .align 4
s3_sdk_cfg_priv_ext_get:
    entry   sp, 16
    movi    a2, g_s3_sdk_priv_ext
    retw.n

    .align 4
s3_osi_int_disable:
    entry   sp, 16
    rsil    a3, 3                   /* mask Level 1..3 interrupts, a3 = old PS */
    movi    a4, g_s3_int_nest_sp
    l32i    a5, a4, 0
    bgeui   a5, 16, 1f
    movi    a6, g_s3_int_nest_ps
    addx4   a6, a5, a6
    s32i    a3, a6, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
1:  retw.n

    .align 4
s3_osi_int_restore:
    entry   sp, 16
    movi    a4, g_s3_int_nest_sp
    l32i    a5, a4, 0
    beqz    a5, 1f
    addi    a5, a5, -1
    s32i    a5, a4, 0
    movi    a6, g_s3_int_nest_ps
    addx4   a6, a5, a6
    l32i    a3, a6, 0
    extui   a3, a3, 0, 4            /* restore ONLY PS.INTLEVEL (bits 3:0) */
    rsr     a4, ps
    movi    a5, ~0xF
    and     a4, a4, a5
    or      a4, a4, a3
    wsr     a4, ps
    rsync
1:  retw.n

    .align 4
s3_osi_malloc:
    /* a2 = size -> returns 4-byte aligned zeroed pointer from g_s3_ble_heap */
    entry   sp, 16
    addi    a2, a2, 3
    movi    a3, -4
    and     a2, a2, a3
    movi    a4, g_s3_ble_heap_pos
    l32i    a5, a4, 0
    add     a6, a5, a2
    movi    a7, 12288
    bltu    a7, a6, .Ls3m_oom
    s32i    a6, a4, 0
    movi    a4, g_s3_ble_heap
    add     a2, a4, a5              /* result ptr */
    add     a6, a4, a6              /* end ptr */
    mov     a7, a2
    movi    a8, 0
1:  bgeu    a7, a6, 2f
    s32i    a8, a7, 0
    addi    a7, a7, 4
    j       1b
2:  retw.n
.Ls3m_oom:
    movi    a2, 0
    retw.n

    .align 4
s3_osi_sem_give:
    entry   sp, 16
    movi    a4, g_s3_ble_sched_pend
    movi    a5, 1
    s32i    a5, a4, 0
    movi    a2, 1
    retw.n

    .align 4
s3_btdm_task_post_impl:
    entry   sp, 16
    movi    a4, g_s3_ble_sched_pend
    movi    a5, 1
    s32i    a5, a4, 0
    movi    a2, 1
    retw.n

    .align 4
s3_osi_read_efuse_mac:
    /* a2 = u8 mac6[6]: read ESP32-S3 eFuse base MAC + 2 (Bluetooth MAC offset) */
    entry   sp, 32
    mov     a10, a2
    call8   hal_wifi_read_mac
    l8ui    a4, a2, 5
    addi    a4, a4, 2
    s8i     a4, a2, 5
    movi    a2, 0
    retw.n

    .align 4
s3_osi_srand:
    entry   sp, 16
    bnez    a2, 1f
    movi    a2, 0x5A3C9617
1:  movi    a4, g_s3_prng_state
    s32i    a2, a4, 0
    retw.n

    .align 4
s3_osi_rand:
    entry   sp, 16
    movi    a4, g_s3_prng_state
    l32i    a2, a4, 0
    bnez    a2, 1f
    movi    a2, 0x5A3C9617
1:  slli    a5, a2, 13; xor a2, a2, a5
    srli    a5, a2, 17; xor a2, a2, a5
    slli    a5, a2, 5;  xor a2, a2, a5
    s32i    a2, a4, 0
    slli    a2, a2, 1
    srli    a2, a2, 1
    retw.n

    .align 4
s3_osi_get_time_us:
    /* Returns u64 microseconds in (a2=lo, a3=hi) from hal_millis() * 1000 */
    entry   sp, 32
    call8   hal_millis
    movi    a4, 1000
    mull    a2, a10, a4
    movi    a3, 0
    retw.n

    .align 4
s3_nvds_get:
    /* a2 = tag, a3 = u8 *len_ptr, a4 = u8 *buf -> 0=OK, 8=NVDS_FAIL
     * Tag 1 (PARAM_ID_BD_ADDRESS): supply our 6-byte LE public BD_ADDR! */
    entry   sp, 16
    bnei    a2, 1, .Lnv_fail
    movi    a5, g_s3_ble_bdaddr
    l8ui    a6, a5, 0; s8i a6, a4, 0
    l8ui    a6, a5, 1; s8i a6, a4, 1
    l8ui    a6, a5, 2; s8i a6, a4, 2
    l8ui    a6, a5, 3; s8i a6, a4, 3
    l8ui    a6, a5, 4; s8i a6, a4, 4
    l8ui    a6, a5, 5; s8i a6, a4, 5
    movi    a6, 6
    s8i     a6, a3, 0
    movi    a2, 0
    retw.n
.Lnv_fail:
    movi    a2, 8
    retw.n

/* ============================================================================
 * ROM BLE Controller Hook Passthroughs & VHCI Glue
 * ============================================================================ */
    .section .text.s3_ble_hooks, "ax", @progbits
    .align 4
    .literal_position

s3_ke_task_handler_get_ow:
    /* a2 = struct ke_msg* -> forward to ROM r_ke_task_handler_get(msg_id, dest_id) */
    entry   sp, 32
    l16ui   a10, a2, 4              /* msg_id */
    l16ui   a11, a2, 6              /* dest_id */
    movi    a8, ROM_KE_TASK_HANDLER_GET
    callx8  a8
    mov     a2, a10
    retw.n

    .align 4
s3_llc_hci_cmd_search:
    /* a2 = u16 opcode -> scan 19-entry ROM LLC HCI command table */
    entry   sp, 32
    extui   a4, a2, 0, 16
    movi    a8, ROM_LLC_HCI_TAB_GET
    callx8  a8                      /* a10 = table ptr */
    movi    a5, 19
1:  beqz    a5, 2f
    l16ui   a6, a10, 0
    beq     a6, a4, 3f
    addi    a10, a10, 8
    addi    a5, a5, -1
    j       1b
2:  movi    a2, 0
    retw.n
3:  l32i    a2, a10, 4
    retw.n

    .align 4
s3_llc_hci_cmd_get:
    entry   sp, 32
    mov     a10, a2
    call8   s3_llc_hci_cmd_search
    mov     a2, a10
    retw.n

    .align 4
s3_llc_llcp_pdu_get_ow:
    /* a2 = u8 opcode -> return ROM LLCP handler table[opcode].handler */
    entry   sp, 32
    extui   a4, a2, 0, 8
    movi    a8, ROM_LLC_LLCP_TAB_GET
    callx8  a8
    addx2   a5, a4, a4              /* opcode * 3 */
    addx4   a5, a5, a10             /* + opcode * 12 */
    l32i    a2, a5, 0
    retw.n

    .align 4
s3_llc_enc_state_get:
    entry   sp, 16
    movi    a2, g_s3_llc_enc_state
    retw.n

    .align 4
s3_ble_ll_qa_config_get:
    entry   sp, 16
    movi    a2, g_s3_ble_qa_cfg
    retw.n

    .align 4
s3_ble_isr_error_state_get:
    entry   sp, 16
    movi    a2, g_s3_ble_isr_err
    retw.n

    .align 4
s3_lld_con_cntl_pkt_info_get:
    entry   sp, 16
    movi    a2, g_s3_lld_cntl_info
    retw.n

    .align 4
s3_sch_prog_state_get:
    entry   sp, 16
    movi    a2, g_s3_sch_prog_st
    retw.n

    .align 4
s3_llm_get_preferred_phys:
    entry   sp, 16
    movi    a8, ROM_P_LLM_ENV
    l32i    a8, a8, 0
    l8ui    a9, a8, 162
    s8i     a9, a2, 0
    l8ui    a9, a8, 163
    s8i     a9, a3, 0
    retw.n

    .align 4
s3_llm_le_features_get:
    /* Return BLE 4.2 local LE features (1M PHY + LE Encryption + DLE, no 2M/Coded PHY) */
    entry   sp, 16
    movi    a2, g_s3_le_feats_42
    retw.n

    .align 4
s3_llm_hci_cmd_tab_get:
    entry   sp, 16
    movi    a2, 0
    retw.n

    .align 4
s3_llm_hci_cmd_handler:
    entry   sp, 16
    movi    a2, 0
    retw.n

    .align 4
s3_lld_con_count_get:
    entry   sp, 16
    movi    a4, g_s3_hci_conn_valid
    l32i    a2, a4, 0
    retw.n

    .align 4
s3_vhci_init:
    entry   sp, 16
    movi    a4, g_s3_vhci_env
    movi    a5, 1
    s8i     a5, a4, 0               /* flow_on = 1 */
    s32i    a5, a4, 4               /* sem = 1 */
    movi    a5, ROM_VHCI_ENV_P
    s32i    a4, a5, 0
    retw.n

    .align 4
s3_vhci_check_packet_allow:
    entry   sp, 16
    movi    a2, 1
    retw.n

    .align 4
s3_vhci_notify_send_avail:
    entry   sp, 16
    retw.n

    .align 4
s3_vhci_send_to_host:
    /* Called by Mask ROM HCI whenever an Event (0x04) or ACL RX (0x02) is ready!
     * a2 = u8 *data, a3 = u16 len */
    entry   sp, 32
    mov     a10, a2
    extui   a11, a3, 0, 16
    call8   s3_hci_on_rx_from_ctrl
    movi    a2, 0
    retw.n

/* ============================================================================
 * ROM BLE Controller Init Wrappers (mirroring ESP32-S3 libbtdm_app init path)
 * ============================================================================ */
    .section .text.s3_ble_init_wrap, "ax", @progbits
    .align 4
    .literal_position

s3_hci_tl_env_init:
    entry   sp, 32
    movi    a10, 0x104
    call8   s3_osi_malloc
    movi    a4, ROM_HCI_TL_ENV
    s32i    a10, a4, 40             /* hci_tl_env.curr_p_buf (+40, after 40B struct) */
    movi    a2, 1
    retw.n

    .align 4
s3_hci_tl_init:
    /* a2 = init_type (0=init, 1=reset, 2=reinit) */
    entry   sp, 32
    extui   a4, a2, 0, 8
    bnez    a4, .Lhtl_tail
    /* Zero hci_tl_env[0..39] (40B at 0x3FCEFDEC), preserving buf ptr at +40 */
    movi    a5, ROM_HCI_TL_ENV
    movi    a7, 0
    movi    a8, 0
    movi    a9, 40
1:  s32i    a7, a5, 0
    addi    a5, a5, 4
    addi    a8, a8, 4
    bltu    a8, a9, 1b
    movi    a5, ROM_HCI_TL_ENV
    mov     a10, a5
    movi    a8, ROM_CO_LIST_INIT; callx8 a8
    addi    a10, a5, 8
    movi    a8, ROM_CO_LIST_INIT; callx8 a8
    movi    a7, 1
    s8i     a7, a5, 20
    /* Register KE events 6 (CMD HDR), 7 (CMD PLD), 5 (TX DONE) */
    movi    a10, 6; movi a11, ROM_HCI_TL_CMD_HDR_CB; movi a8, ROM_KE_EVENT_CB_SET; callx8 a8
    movi    a10, 7; movi a11, ROM_HCI_TL_CMD_PLD_CB; movi a8, ROM_KE_EVENT_CB_SET; callx8 a8
    movi    a10, 5; movi a11, ROM_HCI_TL_TX_DONE_CB; movi a8, ROM_KE_EVENT_CB_SET; callx8 a8
.Lhtl_tail:
    movi    a5, ROM_HCI_TL_ENV
    movi    a7, 5                   /* nb_h2c_cmd_pkts = 5 */
    s8i     a7, a5, 21
    retw.n

    .align 4
s3_hci_init:
    /* a2 = init_type */
    entry   sp, 32
    extui   a4, a2, 0, 8
    bnez    a4, .Lhci_chk2
    movi    a5, ROM_HCI_EXT_HOST
    movi    a6, 1
    s8i     a6, a5, 0
    j       .Lhci_clr
.Lhci_chk2:
    bnei    a4, 2, .Lhci_tl
.Lhci_clr:
    /* Zero hci_env (34 bytes at 0x3FCEFE21) */
    movi    a5, ROM_HCI_ENV
    movi    a6, 0
    movi    a7, 0
    movi    a8, 34
1:  s8i     a6, a5, 0
    addi    a5, a5, 1
    addi    a7, a7, 1
    bltu    a7, a8, 1b
    /* Set default event mask (page 1 & LE) */
    movi    a10, g_s3_hci_def_evt_mask
    movi    a11, 3
    movi    a8, ROM_HCI_EVT_MASK_SET; callx8 a8
    movi    a10, g_s3_hci_le_def_evt_mask
    movi    a11, 4
    movi    a8, ROM_HCI_EVT_MASK_SET; callx8 a8
    movi    a8, ROM_HCI_FC_INIT; callx8 a8
.Lhci_tl:
    mov     a10, a4
    call8   s3_hci_tl_init
    retw.n

    .align 4
s3_ble_util_buf_init:
    /* a2 = init_type (0=populate EM buffer offsets, 1/2=init co_list pools) */
    entry   sp, 32
    extui   a4, a2, 0, 8
    movi    a5, ROM_P_BLE_UTIL_BUF_ENV
    l32i    a5, a5, 0               /* a5 = ble_util_buf_env* */
    bnez    a4, .Lbub_pools

    /* init_type == 0: zero 0x1BC bytes and fill exact EM offsets */
    mov     a6, a5
    movi    a7, 0
    movi    a8, 0
    movi    a9, 0x1BC
1:  s32i    a7, a6, 0
    addi    a6, a6, 4
    addi    a8, a8, 4
    bltu    a8, a9, 1b

    movi    a6, 9
    movi    a7, 0x1BA
    add     a7, a5, a7
    s8i     a6, a7, 0               /* rx_buf_nb = 9 */
    movi    a6, 12
    s8i     a6, a7, 1               /* acl_tx_buf_nb = 12 (matches 12 EM TX bufs) */
    addi    a7, a7, -2
    movi    a6, 0x110
    s16i    a6, a7, 0               /* rx_buf_size = 0x110 (+0x1B8) */

    /* 20 LLCP TX bufs: off = 0x1E01 stepping -27 down to 0x1BE5 (20 entries at +32..+188) */
    movi    a6, 188
    add     a6, a5, a6
    movi    a7, 0x1E01
    movi    a8, 20
2:  s16i    a7, a6, 0
    addi    a7, a7, -27
    addi    a6, a6, -8
    addi    a8, a8, -1
    bnez    a8, 2b

    /* 9 RX bufs: off = 0x7805 + i*0x400 at +196 + i*8 */
    movi    a8, 0
    movi    a7, 0x7805
3:  addx8   a6, a8, a5
    s16i    a7, a6, 196
    movi    a9, 0x400
    add     a7, a7, a9
    addi    a8, a8, 1
    movi    a9, 9
    bltu    a8, a9, 3b

    /* 12 ACL TX bufs: off = 0xC800 stepping -0x400 down to 0x9C00 at +0x164 down by 8 */
    movi    a6, 0x164
    add     a6, a5, a6
    movi    a7, 0xC800
    movi    a8, 12
4:  s16i    a7, a6, 0
    movi    a9, -0x400
    add     a7, a7, a9
    addi    a6, a6, -8
    addi    a8, a8, -1
    bnez    a8, 4b

    /* 10 ADV TX bufs: 0x6C00, 0x6400, ..., 0x2400 at +0x1B4 down to +0x16C */
    movi    a6, 0x1B4
    add     a6, a5, a6
    movi    a7, 0x6C00
    movi    a8, 10
5:  s16i    a7, a6, 0
    movi    a9, -0x800
    add     a7, a7, a9
    addi    a6, a6, -8
    addi    a8, a8, -1
    bnez    a8, 5b
    retw.n

.Lbub_pools:
    /* init_type == 1/2: initialize 4 co_list pools in ble_util_buf_env */
    mov     a10, a5;          addi a11, a5, 32;    movi a12, 8; movi a13, 20
    movi    a8, ROM_CO_LIST_POOL_INIT; callx8 a8
    addi    a10, a5, 8;       movi a11, 192; add a11, a5, a11; movi a12, 8; movi a13, 9
    movi    a8, ROM_CO_LIST_POOL_INIT; callx8 a8
    addi    a10, a5, 16;      movi a11, 0x108; add a11, a5, a11; movi a12, 8; movi a13, 12
    movi    a8, ROM_CO_LIST_POOL_INIT; callx8 a8
    addi    a10, a5, 24;      movi a11, 0x168; add a11, a5, a11; movi a12, 8; movi a13, 10
    movi    a8, ROM_CO_LIST_POOL_INIT; callx8 a8
    retw.n

    .align 4
s3_lld_env_init:
    entry   sp, 32
    movi    a10, 0x11C
    call8   s3_osi_malloc
    movi    a4, ROM_P_LLD_ENV
    s32i    a10, a4, 0
    movi    a2, 1
    retw.n

    .align 4
s3_lld_core_init:
    /* a2 = init_type (1=init, 2=reset): programs RW-BLE core regs & RX desc ring */
    entry   sp, 32
    extui   a4, a2, 0, 8
    beqi    a4, 1, .Llci_go
    bnei    a4, 2, .Llci_ret
    /* Reset: zero ET[0..11] status halfwords at EM 0x0C00 (wait: 0x0000) */
.Llci_go:
    /* 1. RWBLECNTL (0x60031000) = 0x00100600 | ((txrx_delay+1)>>1) */
    movi    a4, 0x60031000
    movi    a5, 0x00100608
    s32i    a5, a4, 0
    /* 2. TIMGENCNTL (0x600310E0) = (223<<17) | 250 = 0x01BE00FA */
    movi    a4, 0x600310E0
    movi    a5, 0x01BE00FA
    s32i    a5, a4, 0
    /* 3. INTCNTL0 (0x6003100C) = 0x00040166 | (35<<7) (RX/TX/END/SKIP/ERR + FINETGT/TIMESTAMP/SWINT) */
    movi    a4, 0x6003100C
    movi    a5, 0x000411E6
    s32i    a5, a4, 0
    /* 4. Standard RW-BLE 5.0 WL/RAL/TXRX registers */
    movi    a4, 0x60031120; movi a5, 0xFFFF02D9; s32i a5, a4, 0
    movi    a4, 0x60031130; movi a5, 0x000C0C00; s32i a5, a4, 0
    movi    a4, 0x60031134; movi a5, 0x00000C00; s32i a5, a4, 0
    movi    a4, 0x60031138; movi a5, 0x000C0C00; s32i a5, a4, 0
    movi    a4, 0x6003113C; movi a5, 0x00000C00; s32i a5, a4, 0
    movi    a4, 0x60031170; movi a5, 0x000A0C60; s32i a5, a4, 0
    movi    a4, 0x60031174; movi a5, 0x00000C60; s32i a5, a4, 0
    movi    a4, 0x60031148; movi a5, 16;         s32i a5, a4, 0
    /* Max RX len (0x600312D4): bits[8:0] = 255 */
    movi    a4, 0x600312D4; l32i a5, a4, 0; movi a6, 0xFFFFFE00; and a5, a5, a6
    movi    a6, 255; or a5, a5, a6; s32i a5, a4, 0
    memw

    /* 5. Build 10-entry circular RX descriptor ring at EM 0x1000 (20B each) */
    movi    a4, 0                   /* i = 0..9 */
.Llci_rxd:
    movi    a10, 0x1000
    movi    a8, ROM_EMI_GET_ADDR_BY_OFF; callx8 a8
    movi    a5, 20
    mull    a5, a4, a5              /* i * 20 */
    add     a6, a10, a5             /* &rxdesc[i] */
    addi    a7, a4, 1
    bltui   a7, 10, 1f
    movi    a7, 0
1:  movi    a8, 20
    mull    a7, a7, a8
    movi    a8, 0x1000
    add     a7, a7, a8
    s16i    a7, a6, 0               /* next_ptr */
    /* Allocate RX data buffer for i < 9; 0 for i == 9 */
    movi    a7, 9
    bgeu    a4, a7, 2f
    movi    a8, ROM_BLE_UTIL_BUF_RX_ALLOC; callx8 a8
    s16i    a10, a6, 18             /* rxdataptr */
    movi    a7, ROM_P_LLD_ENV
    l32i    a7, a7, 0
    s8i     a4, a7, 217             /* lld_env->curr_rxdesc_index */
    j       3f
2:  movi    a7, 0
    s16i    a7, a6, 18
    /* Sentinel RX descriptor (i == 9) MUST have RXDONE (bit 15) set at +0! */
    l16ui   a7, a6, 0
    movi    a8, 0x8000
    or      a7, a7, a8
    s16i    a7, a6, 0
3:  /* All RX descriptors (i = 0..9) have bit 15 set at +2 (r_lld_core_init) */
    l16ui   a7, a6, 2
    movi    a8, 0x8000
    or      a7, a7, a8
    s16i    a7, a6, 2
    addi    a4, a4, 1
    bltui   a4, 10, .Llci_rxd

    /* 6. Point CURRENTRXDESCPTR (0x60031024) = 0x1000 */
    movi    a4, 0x60031024
    movi    a5, 0x1000
    s32i    a5, a4, 0

    /* 7. Initialize 12 CS link labels at EM 0x0400 + i*90 + 2 */
    movi    a4, 0
.Llci_cs:
    movi    a10, 0x0400
    movi    a8, ROM_EMI_GET_ADDR_BY_OFF; callx8 a8
    movi    a5, 90
    mull    a5, a4, a5
    add     a6, a10, a5
    l16ui   a7, a6, 2
    movi    a8, -32
    and     a7, a7, a8
    or      a7, a7, a4
    s16i    a7, a6, 2
    addi    a4, a4, 1
    bltui   a4, 12, .Llci_cs

    /* 8. Populate lld_exp_sync_pos_tab (0x3FCEFC80) from RF RX timing regs */
    movi    a4, ROM_LLD_EXP_SYNC_POS
    movi    a5, 0x60031090; l32i a6, a5, 0; extui a6, a6, 8, 7; addi a6, a6, 40; s16i a6, a4, 0
    movi    a5, 0x60031094; l32i a6, a5, 0; extui a6, a6, 8, 7; addi a6, a6, 24; s16i a6, a4, 2
    movi    a5, 0x60031098; l32i a6, a5, 0; extui a6, a6, 8, 8; movi a7, 0x150; add a6, a6, a7
    s16i    a6, a4, 4
    s16i    a6, a4, 6

    /* 9. Seed RPA/TRNG registers (0x60031178/7C) & enable RWBLE_EN (0x60031000 |= 0x100) */
    call8   s3_osi_rand
    movi    a5, 0x003FFFFF; and a10, a10, a5
    movi    a6, 0x80000000; or  a10, a10, a6
    movi    a4, 0x60031178; s32i a10, a4, 0
    call8   s3_osi_rand
    movi    a5, 0x003FFFFF; and a10, a10, a5
    movi    a6, 0x80000000; or  a10, a10, a6
    movi    a4, 0x6003117C; s32i a10, a4, 0
    movi    a4, 0x60031000
    l32i    a5, a4, 0
    movi    a6, 0x100
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
.Llci_ret:
    retw.n

    .align 4
s3_lld_init:
    /* a2 = init_type */
    entry   sp, 32
    extui   a4, a2, 0, 8
    movi    a5, ROM_P_LLD_ENV
    l32i    a5, a5, 0
    bnei    a4, 1, .Lldi_sub
    /* Zero lld_env (0x11C) and set default clock drift / LE params */
    mov     a6, a5
    movi    a7, 0
    movi    a8, 0
    movi    a9, 0x11C
1:  s32i    a7, a6, 0
    addi    a6, a6, 4
    addi    a8, a8, 4
    bltu    a8, a9, 1b
    /* Copy 6-byte BD_ADDR into lld_env+0 & set default_subrate/sca/max_tx_pwr */
    movi    a6, g_s3_ble_bdaddr
    l8ui    a7, a6, 0; s8i a7, a5, 0
    l8ui    a7, a6, 1; s8i a7, a5, 1
    l8ui    a7, a6, 2; s8i a7, a5, 2
    l8ui    a7, a6, 3; s8i a7, a5, 3
    l8ui    a7, a6, 4; s8i a7, a5, 4
    l8ui    a7, a6, 5; s8i a7, a5, 5
    movi    a7, 500
    s16i    a7, a5, 6               /* local_drift = 500 ppm */
    movi    a7, 251
    s16i    a7, a5, 10              /* dft_tx_octets = 251 */
    movi    a7, 2120
    s16i    a7, a5, 12              /* dft_tx_time = 2120 us */
    movi    a7, 0x0F
    s8i     a7, a5, 14              /* max_tx_pwr = 15 */
    /* Seed aa_gen (0x3FCEFF54) */
    call8   s3_osi_rand
    movi    a6, ROM_AA_GEN
    s32i    a10, a6, 0
.Lldi_sub:
    mov     a10, a4; call8 s3_lld_core_init
    mov     a10, a4; movi a8, ROM_LLD_ADV_INIT; callx8 a8
    mov     a10, a4; movi a8, ROM_LLD_CON_INIT; callx8 a8
    retw.n

    .align 4
s3_llm_env_init:
    entry   sp, 32
    movi    a10, 220
    call8   s3_osi_malloc
    movi    a4, ROM_P_LLM_ENV
    s32i    a10, a4, 0
    /* Allocate act_info[ble_max_act=2] (2 * 68 = 136 bytes) -> p_llm_env->act_info (+8) */
    mov     a5, a10
    movi    a10, 136
    call8   s3_osi_malloc
    s32i    a10, a5, 8
    movi    a2, 1
    retw.n

    .align 4
s3_llm_init:
    /* a2 = init_type */
    entry   sp, 32
    extui   a4, a2, 0, 8
    bnez    a4, .Llmi_rst
    /* init_type == 0: create TASK_LLM (id=0) */
    movi    a10, 0
    movi    a11, ROM_TASK_DESC_LLM
    movi    a8, ROM_KE_TASK_CREATE
    callx8  a8
    retw.n
.Llmi_rst:
    movi    a5, ROM_P_LLM_ENV
    l32i    a5, a5, 0
    l32i    a6, a5, 8               /* preserve act_info ptr */
    /* Zero act_info (136B) and llm_env (220B) */
    mov     a7, a6
    movi    a8, 0
    movi    a9, 0
    movi    a10, 136
1:  s32i    a8, a7, 0; addi a7, a7, 4; addi a9, a9, 4; bltu a9, a10, 1b
    mov     a7, a5
    movi    a9, 0
    movi    a10, 220
2:  s32i    a8, a7, 0; addi a7, a7, 4; addi a9, a9, 4; bltu a9, a10, 2b
    s32i    a6, a5, 8               /* restore act_info ptr */
    /* Copy BD_ADDR to llm_env+12 (local_pub_addr) */
    movi    a7, g_s3_ble_bdaddr
    l8ui    a8, a7, 0; s8i a8, a5, 12
    l8ui    a8, a7, 1; s8i a8, a5, 13
    l8ui    a8, a7, 2; s8i a8, a5, 14
    l8ui    a8, a7, 3; s8i a8, a5, 15
    l8ui    a8, a7, 4; s8i a8, a5, 16
    l8ui    a8, a7, 5; s8i a8, a5, 17
    /* Default LE event mask (+0..+7), channel maps (+24..+33), DLE (+156), PHYs (+162), RPA (+196) */
    movi    a7, g_s3_hci_le_def_evt_mask
    l32i    a8, a7, 0; s32i a8, a5, 0
    l32i    a8, a7, 4; s32i a8, a5, 4
    movi    a8, 0xFFFFFFFF
    s32i    a8, a5, 24              /* ch_map[0..3] = 0xFF */
    movi    a8, 0x1F
    s8i     a8, a5, 28              /* ch_map[4] = 0x1F (all 37 data ch) */
    movi    a8, 0xFF
    s8i     a8, a5, 29              /* host_ch_map[0..3] = 0xFF */
    s8i     a8, a5, 30
    s8i     a8, a5, 31
    s8i     a8, a5, 32
    movi    a8, 0x1F
    s8i     a8, a5, 33              /* host_ch_map[4] = 0x1F */
    movi    a8, 1
    s8i     a8, a5, 34              /* le_ext_adv_mode = legacy */
    movi    a7, 0x0148001B          /* suggested_max_tx_octets=27, time=328us */
    s32i    a7, a5, 156
    movi    a7, 0x0101              /* tx_phys=1M, rx_phys=1M (stay on 1M PHY) */
    s16i    a7, a5, 162
    movi    a7, 0x0384              /* rpa_renew_to = 900s */
    s16i    a7, a5, 196
    movi    a8, 1
    s8i     a8, a5, 213             /* rpa_en default */
    s8i     a8, a5, 216
    retw.n

    .align 4
s3_llc_init:
    /* a2 = init_type */
    entry   sp, 32
    extui   a4, a2, 0, 8
    bnez    a4, .Llci2_rst
    movi    a10, 1                  /* TASK_LLC = 1 */
    movi    a11, ROM_TASK_DESC_LLC
    movi    a8, ROM_KE_TASK_CREATE
    callx8  a8
    retw.n
.Llci2_rst:
    /* Zero llc_env[0..9] (40 bytes at 0x3FCEFCD8) */
    movi    a5, ROM_LLC_ENV
    movi    a6, 0
    movi    a7, 0
    movi    a8, 40
1:  s32i    a6, a5, 0; addi a5, a5, 4; addi a7, a7, 4; bltu a7, a8, 1b
    retw.n

    .align 4
s3_rwble_hw_disable:
    entry   sp, 16
    movi    a4, 0x60031000
    l32i    a5, a4, 0
    movi    a6, ~0x100
    and     a5, a5, a6
    s32i    a5, a4, 0
    memw
    retw.n

    .align 4
s3_rwble_init:
    /* a2 = init_type */
    entry   sp, 32
    extui   a4, a2, 0, 8
    mov     a10, a4; movi a8, ROM_SCH_ALARM_INIT; callx8 a8
    mov     a10, a4; movi a8, ROM_SCH_ARB_INIT;   callx8 a8
    mov     a10, a4; movi a8, ROM_SCH_PLAN_INIT;  callx8 a8
    mov     a10, a4; movi a8, ROM_SCH_PROG_INIT;  callx8 a8
    mov     a10, a4; movi a8, ROM_SCH_SLICE_INIT; callx8 a8
    mov     a10, a4; call8 s3_ble_util_buf_init
    beqz    a4, 1f
    mov     a10, a4; call8 s3_lld_init
1:  mov     a10, a4; call8 s3_llc_init
    mov     a10, a4; call8 s3_llm_init
    retw.n

    .align 4
s3_rwip_driver_init:
    /* a2 = init_type */
    entry   sp, 32
    extui   a4, a2, 0, 8
    bnez    a4, .Lrdi_rst
    /* init_type == 0: register KE_EVENT 2 (crypt), enable RWIP IRQs & prevent sleep */
    movi    a10, 2
    movi    a11, 0x40004D64         /* r_rwip_crypt_evt_handler */
    movi    a8, ROM_KE_EVENT_CB_SET
    callx8  a8
    movi    a5, 0x6003100C
    l32i    a6, a5, 0
    movi    a7, (35 << 7)
    or      a6, a6, a7
    s32i    a6, a5, 0
    memw
    movi    a10, 0x100
    movi    a8, ROM_RWIP_PREVENT_SLP_SET; callx8 a8
    retw.n
.Lrdi_rst:
    /* init_type == 1/2: reset rwip_env timers & pulse MASTER_SOFT_RST (bit 31) */
    movi    a5, ROM_RWIP_ENV
    movi    a6, -1
    s32i    a6, a5, 0
    s32i    a6, a5, 4
    s32i    a6, a5, 8
    movi    a6, 0
    s16i    a6, a5, 22
    movi    a5, 0x60031000
    l32i    a6, a5, 0
    movi    a7, 0x80000000
    or      a6, a6, a7
    s32i    a6, a5, 0
    memw
    movi    a8, 50000
1:  l32i    a6, a5, 0
    bgez    a6, 2f
    addi    a8, a8, -1
    bnez    a8, 1b
2:  movi    a10, 0x100
    movi    a8, ROM_RWIP_PREVENT_SLP_SET; callx8 a8
    movi    a5, ROM_RWIP_PROG_DELAY
    movi    a6, 3
    s8i     a6, a5, 0
    retw.n

    .align 4
s3_rwip_reset:
    entry   sp, 32
    call8   s3_osi_int_disable
    movi    a10, 1; call8 s3_rwip_driver_init
    /* Re-apply EM MMU & RW-BLE RF timing after MASTER_SOFT_RST */
    call8   s3_emi_em_base_init
    movi    a10, ROM_RWIP_RF; call8 s3_rw_rf_init
    movi    a10, 1; movi a8, ROM_RW_CRYPTO_AES_INIT; callx8 a8
    movi    a10, 1; movi a8, ROM_VSHCI_INIT; callx8 a8
    movi    a10, 1; movi a8, ROM_MISC_INIT; callx8 a8
    movi    a10, 1; call8 s3_hci_init
    movi    a10, 1; call8 s3_rwble_init
    movi    a10, g_s3_coex_rmw_tbl
    call8   _s3_mmio_rmw_tbl
    movi    a10, 0; movi a8, ROM_RWIP_WLCOEX_SET; callx8 a8
    call8   s3_osi_int_restore
    movi    a5, ROM_BTDM_PWR_STATE
    movi    a6, 0
    s32i    a6, a5, 0
    retw.n

    .align 4
s3_rwip_init:
    entry   sp, 32
    /* 1. Wire rwip_param = { s3_nvds_get, s3_ret_nvds_fail, s3_ret_nvds_fail } */
    movi    a5, ROM_RWIP_PARAM
    movi    a6, s3_nvds_get;      s32i a6, a5, 0
    movi    a6, s3_ret_nvds_fail; s32i a6, a5, 4
    s32i    a6, a5, 8
    /* 2. Init KE kernel + 3 static KE heaps (ENV=0, MSG=2, NON_RET=3) */
    movi    a8, ROM_KE_INIT; callx8 a8
    movi    a10, 0; movi a11, g_s3_ke_heap_env;    movi a12, 2560; movi a8, ROM_KE_MEM_INIT; callx8 a8
    movi    a10, 2; movi a11, g_s3_ke_heap_msg;    movi a12, 8192; movi a8, ROM_KE_MEM_INIT; callx8 a8
    movi    a10, 3; movi a11, g_s3_ke_heap_nonret; movi a12, 2048; movi a8, ROM_KE_MEM_INIT; callx8 a8
    /* 3. Init crypto, VSHCI, RMA/RTP, RF, VHCI, MISC, HCI, RWBLE, Driver */
    movi    a10, 0; movi a8, ROM_RW_CRYPTO_AES_INIT; callx8 a8
    movi    a10, 0; movi a8, ROM_VSHCI_INIT; callx8 a8
    movi    a8, ROM_BT_RMA_INIT; callx8 a8
    movi    a8, ROM_BT_RTP_INIT; callx8 a8
    movi    a10, ROM_RWIP_RF; call8 s3_rw_rf_init
    call8   s3_vhci_init
    movi    a10, 0; movi a8, ROM_MISC_INIT; callx8 a8
    movi    a10, 0; call8 s3_hci_init
    movi    a10, 0; call8 s3_rwble_init
    movi    a10, 0; call8 s3_rwip_driver_init
    /* 4. Reset pass (init_type = 1) to arm HW descriptors & pools */
    call8   s3_rwip_reset
    retw.n

/* ============================================================================
 * High-Level ESP32-S3 Mask ROM BLE Controller Lifecycle
 *   i32  s3_ble_ctrl_start(void) -> 0=ok
 *   void s3_ble_ctrl_stop(void)
 *   void s3_ble_ctrl_poll(void)
 *   i32  s3_ble_ctrl_start_adv(const u8 *adv, u32 adv_len, const u8 *srsp, u32 srsp_len)
 *   void s3_ble_ctrl_stop_adv(void)
 *   i32  s3_ble_ctrl_send_hci(const u8 *pkt, u32 len)
 * ============================================================================ */
    .section .text.s3_ble_ctrl_start, "ax", @progbits
    .align 4
    .literal_position
    .type s3_ble_ctrl_start, @function
s3_ble_ctrl_start:
    entry   sp, 48

    /* Reset static heap & nesting counters */
    movi    a4, g_s3_ble_heap_pos; movi a5, 0; s32i a5, a4, 0
    movi    a4, g_s3_int_nest_sp;              s32i a5, a4, 0
    movi    a4, g_s3_ble_sched_pend;           s32i a5, a4, 0
    movi    a4, g_s3_ble_adv_active;           s32i a5, a4, 0
    movi    a4, g_s3_ble_adv_em_buf;           s32i a5, a4, 0
    movi    a4, g_s3_ble_srsp_em_buf;          s32i a5, a4, 0
    movi    a4, g_s3_llc_enc_state;            s32i a5, a4, 0
    movi    a4, g_s3_ble_qa_cfg
    movi    a6, (40 + 96 + 96 + 32)
10: s32i    a5, a4, 0; addi a4, a4, 4; addi a6, a6, -4; bnez a6, 10b
    movi    a4, g_s3_ble_diag_stage; movi a5, 1; s32i a5, a4, 0

    /* Read our 6-byte LE public BD_ADDR (reverse of big-endian eFuse MAC + 2) */
    movi    a10, g_s3_ble_bdaddr
    call8   hal_wifi_read_mac
    movi    a4, g_s3_ble_bdaddr
    l8ui    a5, a4, 5; addi a5, a5, 2; s8i a5, a4, 5
    /* Reverse to Bluetooth LE air byte order (LSB first) */
    l8ui    a5, a4, 0; l8ui a6, a4, 5; s8i a6, a4, 0; s8i a5, a4, 5
    l8ui    a5, a4, 1; l8ui a6, a4, 4; s8i a6, a4, 1; s8i a5, a4, 4
    l8ui    a5, a4, 2; l8ui a6, a4, 3; s8i a6, a4, 2; s8i a5, a4, 3

    /* 1. Power up BT digital domain, clocks, shared 2.4GHz RF/PHY & BT_BB v2 */
    call8   s3_bt_power_clocks_init
    movi    a4, g_s3_ble_diag_stage; movi a5, 2; s32i a5, a4, 0

    /* 2. Initialize silicon Mask ROM BLE .data/.bss */
    movi    a8, ROM_BT_DATA_INIT
    callx8  a8
    movi    a4, g_s3_ble_diag_stage; movi a5, 3; s32i a5, a4, 0

    /* 3. Install our 4 ROM function pointer tables + null HLI + silent log */
    movi    a4, ROM_R_OSI_FUNCS_P; movi a5, g_s3_osi_funcs;     s32i a5, a4, 0
    movi    a4, ROM_R_PLF_FUNCS_P; movi a5, g_s3_plf_funcs;     s32i a5, a4, 0
    movi    a4, ROM_R_MOD_FUNCS_P; movi a5, g_s3_modules_funcs; s32i a5, a4, 0
    movi    a4, ROM_R_IP_FUNCS_P;  movi a5, g_s3_ip_funcs;      s32i a5, a4, 0
    movi    a4, ROM_R_HLI_FUNCS_P; movi a5, g_s3_hli_null_tbl;  s32i a5, a4, 0
    movi    a4, ROM_BT_LOG_LEVEL;  movi a5, 0;                  s32i a5, a4, 0

    /* Copy our BD_ADDR into ROM co_default_bdaddr (0x3FCEF9E8) */
    movi    a4, g_s3_ble_bdaddr
    movi    a5, ROM_CO_DEF_BDADDR
    l32i    a6, a4, 0; s32i a6, a5, 0
    l16ui   a6, a4, 4; s16i a6, a5, 4

    /* 4. Apply sdk_config options via Mask ROM */
    movi    a10, g_s3_bt_cfg
    movi    a8, ROM_SDK_CFG_SET_OPTS
    callx8  a8
    movi    a4, ROM_SDK_CFG_PRIV_OPTS
    movi    a5, 0x02E5; s16i a5, a4, 52
    movi    a5, 0;      s8i  a5, a4, 69
    /* Copy tail of g_s3_bt_cfg (+32..+71) into g_s3_sdk_opts_ext */
    movi    a4, g_s3_bt_cfg + 32
    movi    a5, g_s3_sdk_opts_ext
    movi    a6, 0
    movi    a8, 40
1:  l32i    a7, a4, 0; s32i a7, a5, 0
    addi    a4, a4, 4; addi a5, a5, 4; addi a6, a6, 4
    bltu    a6, a8, 1b
    /* Set hl_derived_opts: zero 16B first, then {ble_max_act=2, adv_sets=1} */
    movi    a5, 0
    s32i    a5, sp, 0
    s32i    a5, sp, 4
    s32i    a5, sp, 8
    s32i    a5, sp, 12
    movi    a5, 2; s8i a5, sp, 0
    movi    a5, 1; s8i a5, sp, 1
    mov     a10, sp
    movi    a8, ROM_SDK_CFG_SET_HL_DER
    callx8  a8

    /* 5. Wire btdm_env_p (0x3FCEFFA0) to our static KE heaps + vhci_env */
    movi    a4, g_s3_btdm_env
    movi    a5, g_s3_ke_heap_env;    s32i a5, a4, 0
    movi    a5, 2560;                s16i a5, a4, 4
    movi    a5, g_s3_ke_heap_msg;    s32i a5, a4, 8
    movi    a5, 8192;                s16i a5, a4, 12
    movi    a5, g_s3_ke_heap_nonret; s32i a5, a4, 16
    movi    a5, 2048;                s16i a5, a4, 20
    movi    a5, 0;                   s32i a5, a4, 24
    s32i    a5, a4, 28
    movi    a5, g_s3_vhci_env;       s32i a5, a4, 36
    movi    a5, ROM_BTDM_ENV_P;      s32i a4, a5, 0
    movi    a4, g_s3_ble_diag_stage; movi a5, 4; s32i a5, a4, 0

    /* 6. Init LLD, LLM, BUF, EM MMU, HCI_TL environments */
    call8   s3_lld_env_init
    call8   s3_llm_env_init
    movi    a8, ROM_BLE_UTIL_BUF_ENV_INIT; callx8 a8
    call8   s3_emi_em_base_init
    call8   s3_hci_tl_env_init
    movi    a4, g_s3_ble_diag_stage; movi a5, 5; s32i a5, a4, 0

    /* 7. Boot RWIP + RW-BLE 5.0 Link Layer + Route & Enable IRQs */
    call8   s3_intc_init
    call8   s3_rwip_init
    movi    a4, g_s3_ble_diag_stage; movi a5, 6; s32i a5, a4, 0
    call8   s3_intc_enable

    movi    a4, g_s3_ble_running; movi a5, 1; s32i a5, a4, 0
    movi    a4, g_s3_ble_diag_stage; movi a5, 7; s32i a5, a4, 0
    call8   hal_millis
    movi    a4, g_s3_coex_phase;   movi a5, 1;   s32i a5, a4, 0
    movi    a4, g_s3_coex_last_us;               s32i a10, a4, 0
    movi    a4, g_s3_coex_bt_boost_ms; movi a5, 0; s32i a5, a4, 0
    movi    a2, 0
    retw.n
    .size s3_ble_ctrl_start, .-s3_ble_ctrl_start

    .section .text.s3_ble_ctrl_stop, "ax", @progbits
    .align 4
    .literal_position
    .type s3_ble_ctrl_stop, @function
s3_ble_ctrl_stop:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a5, a4, 0
    beqz    a5, 1f
    call8   s3_intc_disable
    call8   s3_rwble_hw_disable
    movi    a4, g_s3_ble_running;    movi a5, 0; s32i a5, a4, 0
    movi    a4, g_s3_ble_adv_active;             s32i a5, a4, 0
    movi    a4, g_s3_coex_phase;                 s32i a5, a4, 0
    /* Disable BT HW auto-frequency hopping so Wi-Fi I2C RFPLL reg writes take effect */
    movi    a4, 0x6000E0C4
    l32i    a5, a4, 0
    movi    a6, 0xBEFFFFFF          /* clear bit 24 (en) & bit 30 */
    and     a5, a5, a6
    movi    a6, 0x02000000          /* set bit 25 (disable) */
    or      a5, a5, a6
    s32i    a5, a4, 0
    /* RF-6: Clear BT PTI & BT coex enable (bit 0), release arbiter overrides & restore Wi-Fi route */
    movi    a4, 0x6003115C; movi a5, 0; s32i a5, a4, 0
    movi    a4, 0x60031160;             s32i a5, a4, 0
    movi    a4, 0x600350A8
    l32i    a5, a4, 0; movi a6, 0x20FFFFFF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600350B0
    l32i    a5, a4, 0; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60035100
    l32i    a5, a4, 0; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60035084
    l32i    a5, a4, 0; movi a6, -2; and a5, a5, a6; movi a6, 2; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6002600C
    l32i    a5, a4, 0; movi a6, 2; or a5, a5, a6; s32i a5, a4, 0
    memw
    /* If Wi-Fi STA was active before BLE, immediately re-tune RFPLL & wake WMAC! */
    movi    a4, g_s3_wifi_up
    beqz    a4, 1f
    l32i    a5, a4, 0
    beqz    a5, 1f
    movi    a8, hal_wifi_rf_wake
    beqz    a8, 1f
    movi    a4, g_s3_wifi_ch
    l32i    a10, a4, 0
    bnez    a10, 2f
    movi    a10, 1
2:  callx8  a8
    movi    a8, s3_wifi_flush_pending_tx
    beqz    a8, 1f
    callx8  a8
1:  retw.n
    .size s3_ble_ctrl_stop, .-s3_ble_ctrl_stop

    .section .text.s3_ble_ctrl_poll, "ax", @progbits
    .align 4
    .literal_position
    .type s3_ble_ctrl_poll, @function
s3_ble_ctrl_poll:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a5, a4, 0
    beqz    a5, 2f

    /* Non-Harmonic 2-Phase TDM Coexistence Scheduler (69ms period = 37ms BT / 32ms Wi-Fi):
     *   - Wi-Fi OFF (g_s3_wifi_up == 0): hold Phase 1 (100% pristine BLE RF).
     *   - Wi-Fi ON  (g_s3_wifi_up != 0):
     *     * Steady-state: 37ms BLE / 32ms Wi-Fi (69ms period: non-harmonic with 30/45ms BLE
     *       conn intervals & 102.4ms Wi-Fi beacons; never drops 2 consecutive BLE conn events
     *       and keeps Wi-Fi/MQTT TCP RTT & TLS handshakes responsive).
     *     * GATT discovery boost (up to 3.5s on LE Connection Complete, cleared early on CCCD):
     *       160ms BLE / 25ms Wi-Fi (86% BLE for fast MTU+GATT while keeping Wi-Fi/MQTT alive!).
     *     * Phase 1 (BLE): 0x60035084&=~2, 0x6003115C/60=-1, 0x60031150&=~3, 0x6002600C&=~2,
     *       0x600350B0/100|=0xDF000000.
     *     * Phase 0 (Wi-Fi): mute BLE TX (0x6003115C/60=0, 0x60031150|=3), release B0/100,
     *       enable 0x60035084|=2 + 0x6002600C|=2 (HW auto-hop snaps RFPLL to 5*wifi_ch+7). */
    movi    a4, g_s3_wifi_up
    beqz    a4, .Ltdm_bt_only
    l32i    a5, a4, 0
    beqz    a5, .Ltdm_bt_only

    call8   hal_millis                      /* a10 = exact 1ms SYSTIMER tick */
    mov     a5, a10                         /* a5 = now_ms */
    movi    a6, g_s3_coex_phase
    l32i    a7, a6, 0                       /* a7 = cur_phase (0=Wi-Fi, 1=BT) */
    movi    a8, g_s3_coex_last_us
    l32i    a9, a8, 0
    sub     a9, a5, a9                      /* a9 = elapsed_ms */

    /* Check if BLE GATT discovery boost is active -> a13 = 1 (160ms BT / 25ms Wi-Fi) else 0 */
    movi    a13, 0
    movi    a10, g_s3_coex_bt_boost_ms
    l32i    a11, a10, 0
    beqz    a11, .Ltdm_chk_phase
    sub     a12, a5, a11
    bgez    a12, .Ltdm_boost_exp
    movi    a13, 1
    j       .Ltdm_chk_phase
.Ltdm_boost_exp:
    movi    a12, 0
    s32i    a12, a10, 0

.Ltdm_chk_phase:
    bnez    a7, .Ltdm_in_bt

    /* Currently in Phase 0 (Wi-Fi): 32ms steady-state, 25ms during GATT boost
     * (defer up to +8ms grace if TXQ0 busy, then abort stuck TXQ0 so BLE never freezes!) */
    movi    a10, 32
    beqz    a13, 1f
    movi    a10, 25
1:  bltu    a9, a10, .Ltdm_p0_service
    movi    a11, 0x60033D08                 /* S3_WMAC_TXQ0_PLCP0: check Wi-Fi TX in-flight */
    memw
    l32i    a12, a11, 0
    movi    a14, 0xC0000000
    bnone   a12, a14, .Ltdm_enter_bt
    addi    a14, a10, 8                     /* RF-3: max +8ms grace past Phase 0 end */
    bltu    a9, a14, .Ltdm_done
    /* Past +8ms grace: abort stuck TXQ0 bits so Phase 1 (BLE) is never starved */
    movi    a14, 0x3FFFFFFF
    and     a12, a12, a14
    s32i    a12, a11, 0
    movi    a11, 0x60033CA4
    movi    a12, 0x00FF07FF
    s32i    a12, a11, 0
    memw

.Ltdm_enter_bt:
    /* Enter Phase 1 (Pristine BLE window — clear 0x60035084 bit 1 so Wi-Fi never steals T_IFS!) */
    s32i    a5, a8, 0
    movi    a7, 1
    s32i    a7, a6, 0
    movi    a4, 0x60035084
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6003115C; movi a9, -1; s32i a9, a4, 0
    movi    a4, 0x60031160;              s32i a9, a4, 0
    movi    a4, 0x60031150
    l32i    a9, a4, 0; movi a10, -4; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6002600C
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x600350B0
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x60035100
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    memw
    j       .Ltdm_done

.Ltdm_in_bt:
    /* Currently in Phase 1 (BLE): 47ms steady-state (79ms prime period), 160ms during GATT boost */
    movi    a10, 47
    beqz    a13, 1f
    movi    a10, 160
1:  bltu    a9, a10, .Ltdm_done
    /* Enter Phase 0 (Pristine Wi-Fi window — mute BLE TX via PTI=0 + WLCOEX=1!) */
    s32i    a5, a8, 0
    movi    a7, 0
    s32i    a7, a6, 0
    movi    a4, 0x6003115C; movi a9, 0; s32i a9, a4, 0
    movi    a4, 0x60031160;             s32i a9, a4, 0
    movi    a4, 0x60031150
    l32i    a9, a4, 0; movi a10, 3; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x600350B0
    l32i    a9, a4, 0; movi a10, 0x20FFFFFF; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x60035100
    l32i    a9, a4, 0;                       and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x60035084
    l32i    a9, a4, 0; movi a10, 2; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6002600C
    l32i    a9, a4, 0; movi a10, 2; or a9, a9, a10; s32i a9, a4, 0
    memw

.Ltdm_p0_service:
    /* RF-2 + RF-3: Inside Phase 0 (BLE muted, Wi-Fi owns RF), apply any deferred
     * Wi-Fi channel switch FIRST, then flush any deferred Wi-Fi TX frame! */
    movi    a4, g_s3_wifi_ch_pend
    beqz    a4, 3f
    l32i    a5, a4, 0
    beqz    a5, 3f
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a8, hal_wifi_set_channel
    beqz    a8, 3f
    movi    a10, 1
    movi    a4, g_s3_wifi_ch
    beqz    a4, 4f
    l32i    a5, a4, 0
    beqz    a5, 4f
    mov     a10, a5
4:  callx8  a8
3:  movi    a8, s3_wifi_flush_pending_tx
    beqz    a8, .Ltdm_done
    callx8  a8
    j       .Ltdm_done

.Ltdm_bt_only:
    movi    a6, g_s3_coex_phase
    l32i    a7, a6, 0
    bnez    a7, .Ltdm_done
    movi    a7, 1
    s32i    a7, a6, 0
    movi    a4, 0x60035084
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6003115C; movi a9, -1; s32i a9, a4, 0
    movi    a4, 0x60031160;              s32i a9, a4, 0
    movi    a4, 0x60031150
    l32i    a9, a4, 0; movi a10, -4; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6002600C
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x600350B0
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x60035100
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    memw

.Ltdm_done:
    /* Run up to 8 cooperative Mask ROM RWIP schedule iterations */
    movi    a6, 8
1:  movi    a4, g_s3_ble_sched_pend
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a8, ROM_RWIP_SCHEDULE
    callx8  a8
    movi    a4, g_s3_ble_sched_pend
    l32i    a5, a4, 0
    beqz    a5, 2f
    addi    a6, a6, -1
    bnez    a6, 1b
2:  retw.n
    .size s3_ble_ctrl_poll, .-s3_ble_ctrl_poll

    .section .text.s3_ble_ctrl_send_hci, "ax", @progbits
    .align 4
    .literal_position
    .type s3_ble_ctrl_send_hci, @function
s3_ble_ctrl_send_hci:
    /* a2 = const u8 *pkt ([type, ...]), a3 = u32 len -> 0=ok */
    entry   sp, 32
    mov     a10, a2
    extui   a11, a3, 0, 16
    movi    a8, ROM_HCI_TL_SAVE_PKT
    callx8  a8
    movi    a8, ROM_HCI_TL_PKT_HANDLER
    callx8  a8
    movi    a4, g_s3_ble_sched_pend
    movi    a5, 1
    s32i    a5, a4, 0
    movi    a2, 0
    retw.n
    .size s3_ble_ctrl_send_hci, .-s3_ble_ctrl_send_hci

    .section .text.s3_ble_ctrl_start_adv, "ax", @progbits
    .align 4
    .literal_position
    .type s3_ble_ctrl_start_adv, @function
s3_ble_ctrl_start_adv:
    /* a2 = adv_data, a3 = adv_len, a4 = scan_rsp, a5 = scan_rsp_len -> 0=ok
     * Uses Mask ROM r_lld_adv_start(act_id=0, &params) directly & wires
     * p_llm_env->act_info[0/1] so ROM lld_adv_end_ind_handler auto-accepts
     * CONNECT_IND -> r_llc_start(link_id=1)! */
    entry   sp, 96
    mov     a6, a2                  /* adv_data */
    mov     a7, a3                  /* adv_len */
    s32i    a4, sp, 48              /* scan_rsp */
    s32i    a5, sp, 52              /* scan_rsp_len */

    /* Stop any existing advertising first */
    movi    a4, g_s3_ble_adv_active
    l32i    a5, a4, 0
    beqz    a5, 1f
    movi    a10, 0
    movi    a8, ROM_LLD_ADV_STOP; callx8 a8
    movi    a4, g_s3_ble_adv_active; movi a5, 0; s32i a5, a4, 0
    call8   s3_ble_ctrl_poll
    movi    a8, hal_delay_ms
    beqz    a8, 12f
    movi    a10, 5
    callx8  a8
12: call8   s3_ble_ctrl_poll
1:
    /* The stop/poll above may deliver a connection before we re-arm.
     * Never rewrite the live link's ROM activity slots in that case. */
    movi    a4, g_s3_hci_conn_valid
    l32i    a5, a4, 0
    beqz    a5, 13f
    movi    a2, 0x0C
    retw.n
13:
    /* Allocate (once) & copy ADV data into Exchange Memory (reuse across reconnects to avoid 10-buf pool leak!) */
    movi    a5, g_s3_ble_adv_em_buf
    l32i    a4, a5, 0
    bnez    a4, 10f
    movi    a10, 32
    movi    a8, ROM_BLE_UTIL_BUF_ADV_ALLOC; callx8 a8
    mov     a4, a10                 /* adv EM offset */
    s32i    a4, a5, 0
10: mov     a10, a4
    movi    a8, ROM_EMI_GET_ADDR_BY_OFF; callx8 a8
    movi    a8, 0
2:  bgeu    a8, a7, 3f
    add     a9, a6, a8;  l8ui a9, a9, 0
    add     a11, a10, a8; s8i a9, a11, 0
    addi    a8, a8, 1
    j       2b
3:
    /* Allocate (once) & copy SCAN_RSP data into Exchange Memory */
    movi    a8, g_s3_ble_srsp_em_buf
    l32i    a5, a8, 0
    bnez    a5, 11f
    movi    a10, 32
    movi    a8, ROM_BLE_UTIL_BUF_ADV_ALLOC; callx8 a8
    mov     a5, a10                 /* srsp EM offset */
    movi    a8, g_s3_ble_srsp_em_buf
    s32i    a5, a8, 0
11: mov     a10, a5
    movi    a8, ROM_EMI_GET_ADDR_BY_OFF; callx8 a8
    l32i    a6, sp, 48              /* scan_rsp */
    l32i    a9, sp, 52              /* scan_rsp_len */
    movi    a8, 0
4:  bgeu    a8, a9, 5f
    add     a11, a6, a8; l8ui a11, a11, 0
    add     a12, a10, a8; s8i a11, a12, 0
    addi    a8, a8, 1
    j       4b
5:
    /* Zero 44-byte lld_adv_params at sp+0..sp+43 */
    movi    a8, 0
    movi    a9, 0
    movi    a11, 44
6:  add     a10, sp, a8; s32i a9, a10, 0
    addi    a8, a8, 4
    bltu    a8, a11, 6b

    /* Fill lld_adv_params (exact layout verified from llm_adv.o): */
    movi    a8, g_s3_ble_bdaddr
    l32i    a9, a8, 0; s32i a9, sp, 0       /* +0..3  own_addr */
    l16ui   a9, a8, 4; s16i a9, sp, 4       /* +4..5  own_addr */
    movi    a9, 160;   s32i a9, sp, 12      /* +12    prim_adv_intv = 160 (proven RWBLE timing) */
    s16i    a4, sp, 16                      /* +16    init_adv_data_buf */
    s16i    a5, sp, 18                      /* +18    init_scan_rsp_data_buf */
    s16i    a7, sp, 20                      /* +20    init_adv_data_len */
    l32i    a9, sp, 52
    s16i    a9, sp, 22                      /* +22    init_scan_rsp_data_len */
    movi    a9, 0x0013; s16i a9, sp, 24     /* +24    ADV_IND (LEGACY|CONN|SCAN) */
    movi    a9, 0x07;   s8i  a9, sp, 29     /* +29    ch_map = ch 37|38|39 */
    movi    a9, 0;      s8i  a9, sp, 30     /* +30    own_addr_type = Public */
    movi    a9, 0;      s8i  a9, sp, 32     /* +32    filter_policy = Allow All */
    movi    a9, 9;      s8i  a9, sp, 33     /* +33    tx_pwr = +9 dBm */
    movi    a9, 1;      s8i  a9, sp, 34     /* +34    prim_adv_phy = 1M */
    movi    a9, 1;      s8i  a9, sp, 36     /* +36    sec_adv_phy = 1M */

    /* Prepare p_llm_env->act_info[0] (ADV) & act_info[1] (CON slot) for ROM CONNECT_IND */
    movi    a8, g_s3_llm_act_cfg0
    movi    a9, 0x0013; s16i a9, a8, 2      /* adv_evt_properties = ADV_IND */
    movi    a9, 0;      s8i  a9, a8, 11     /* own_addr_type = Public */
    movi    a9, ROM_P_LLM_ENV; l32i a9, a9, 0
    l32i    a9, a9, 8                       /* a9 = act_info[0] (stride 68B) */
    s32i    a8, a9, 0                       /* act_info[0].info = &g_s3_llm_act_cfg0 */
    s16i    a4, a9, 40                      /* act_info[0].adv_data_buf */
    s16i    a7, a9, 42                      /* act_info[0].adv_data_len */
    s16i    a5, a9, 50                      /* act_info[0].scan_rsp_buf */
    l32i    a8, sp, 52
    s16i    a8, a9, 52                      /* act_info[0].scan_rsp_len */
    movi    a8, 1; s8i a8, a9, 62           /* act_info[0].con_act_id = 1 */
    movi    a8, 2; s8i a8, a9, 64           /* act_info[0].state = LLM_ADV_EN (2) */
    addi    a9, a9, 68                      /* act_info[1] */
    movi    a8, 4; s8i a8, a9, 64           /* act_info[1].state = LLM_CON_RSVD (4) */

    /* Call silicon Mask ROM r_lld_adv_start(0, &params)! */
    movi    a10, 0
    mov     a11, sp
    movi    a8, ROM_LLD_ADV_START
    callx8  a8
    mov     a2, a10
    bnez    a2, 7f
    movi    a8, g_s3_ble_adv_active
    movi    a9, 1
    s32i    a9, a8, 0
    movi    a8, g_s3_ble_diag_stage
    movi    a9, 8
    s32i    a9, a8, 0
7:  retw.n
    .size s3_ble_ctrl_start_adv, .-s3_ble_ctrl_start_adv

    .section .text.s3_ble_ctrl_stop_adv, "ax", @progbits
    .align 4
    .literal_position
    .type s3_ble_ctrl_stop_adv, @function
s3_ble_ctrl_stop_adv:
    entry   sp, 32
    movi    a4, g_s3_ble_adv_active
    l32i    a5, a4, 0
    beqz    a5, 1f
    movi    a10, 0
    movi    a8, ROM_LLD_ADV_STOP
    callx8  a8
    movi    a4, g_s3_ble_adv_active
    movi    a5, 0
    s32i    a5, a4, 0
1:  retw.n
    .size s3_ble_ctrl_stop_adv, .-s3_ble_ctrl_stop_adv
