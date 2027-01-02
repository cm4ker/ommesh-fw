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
    .weak g_s3_conn_intv_ms
    .weak mc_wifi_rt_is_awake
    .weak hal_cpu_boost_enter
    .weak hal_cpu_boost_exit
    .weak hal_s3_cpu_drop_xtal40
    .weak g_s3_phy_up
    .weak g_s3_phy_funs
    .weak g_esp_sim_flash_ptr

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
g_s3_osi_rand_ccount:   .space 4
g_s3_ble_sched_pend:    .space 4            /* cooperative r_rwip_schedule pending flag */
g_s3_ble_adv_em_buf:    .space 4            /* EM offset of current ADV data buffer */
g_s3_ble_srsp_em_buf:   .space 4            /* EM offset of current SCAN_RSP buffer */
g_s3_ble_adv_active:    .space 4
g_s3_ble_bdaddr:        .space 8            /* 6-byte LE public BD_ADDR from eFuse */
g_s3_ble_diag_stage:    .space 4            /* boot progress diagnostic word */
g_s3_coex_last_us:      .space 4            /* last TDM phase switch (ms) */
    .globl g_s3_coex_phase
g_s3_coex_phase:        .space 4            /* 0 = Wi-Fi, 1 = BT */
g_s3_coex_bt_boost_ms:  .space 4            /* hold BT phase until this ms (3.5s conn setup) */
g_s3_llcp_txq_wait_ms:  .space 4            /* start ms of bounded 2ms TXQ0 wait on LLCP hold */
g_s3_coex_et_wait_ms:   .space 4            /* start ms of bounded ET active grace across TDM edge */
    .globl g_s3_coex_tx_aborts
g_s3_coex_tx_aborts:    .space 4            /* TXQ0 preemptions since boot */
g_s3_coex_et_forced:    .space 4            /* count of idle/stale ET overrides after 250ms */
g_s3_coex_sw_irq:       .space 4            /* g_xt_irq_rwble snapshot at last live TDM switch */
g_s3_coex_sw_ms:        .space 4            /* now_ms of last TDM switch while RWBLE IRQs live */
g_s3_coex_sw_info:      .space 4            /* [new_phase | (et_skips & 0xFF)<<8 | total_forced<<16] */
    .globl g_s3_coex_et_skips
g_s3_coex_et_skips:     .space 4            /* P1->P0 edges deferred past the 8ms ET grace (not forced) */
g_s3_coex_skip_pend:    .space 4            /* P1: ET skip counted. P0: bit0 forced READY, bit1 short TX spent */
g_s3_tdm_irq_seen:      .space 4            /* last g_xt_irq_rwble value seen by the TDM */
g_s3_tdm_sample_ms:     .space 4            /* previous IRQ counter sample, not the last edge */
g_s3_tdm_irq_ms:        .space 4            /* earliest possible BLE IRQ for window sizing */
g_s3_tdm_observed_ms:   .space 4            /* latest observation for fallback timeouts */
    .globl g_s3_tdm_p0_len
g_s3_tdm_p0_len:        .space 4            /* committed Wi-Fi grant in ms, fixed until release */
g_s3_tdm_sleep_ms:      .space 4            /* start of a Wi-Fi-asleep Phase 1 hold (0 = none) */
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
    .byte 11                        /* +30 txpwr_dft = +9 dBm (ESP_PWR_LVL_P9) */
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
    .byte 0x05                      /* +49 hw_recorrect_en = BT_CTRL_AGC_RECORRECT_EN | NEW */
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
    .word s3_ble_dyn_prio_get       /* +176 coex_core_ble_conn_dyn_prio_get */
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

    /* S3 rev0 ROM 0x40039370 writes one byte to each output. No SDK
     * coex_env is installed here. Fixed PTI disables both dynamic flags. */
    .pushsection .text.s3_ble_dyn_prio_get, "ax", @progbits
    .align 4
    .type s3_ble_dyn_prio_get, @function
s3_ble_dyn_prio_get:
    entry   sp, 16
    movi    a4, 0
    beqz    a2, 1f
    s8i     a4, a2, 0
1:  beqz    a3, 2f
    s8i     a4, a3, 0
    beqz    a2, 2f
    movi    a2, 0
    retw.n
2:  movi    a2, 0x102
    retw.n
    .size s3_ble_dyn_prio_get, .-s3_ble_dyn_prio_get
    .popsection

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
    .globl s3_osi_int_disable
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
    .globl s3_osi_int_restore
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
    entry   sp, 32
    /* The controller takes session key and IV parts from here: enforce ESP-IDF
     * APB_CYCLE_WAIT_NUM (1778 APB cycles, ~22.2 us @ 80 MHz APB) spacing via
     * CCOUNT + XOR accumulation so consecutive calls never drain WDEV_RND_REG. */
    movi    a8, 0x40001A40          /* ets_get_cpu_frequency() -> MHz */
    callx8  a8
    movi    a6, 3556                /* default: 160 MHz CPU / 80 MHz APB */
    beqz    a10, 1f
    movi    a9, 80
    bltu    a9, a10, 2f
    movi    a6, 1778                /* <= 80 MHz CPU */
    j       1f
2:  movi    a9, 160
    bgeu    a9, a10, 1f
    movi    a6, 5334                /* > 160 MHz CPU */
1:  movi    a4, 0x6003507C          /* WDEV_RND_REG */
    movi    a7, g_s3_osi_rand_ccount
    l32i    a8, a7, 0               /* last_ccount */
    movi    a5, 0                   /* result = 0 */
3:  rsr     a9, ccount
    memw
    l32i    a10, a4, 0
    xor     a5, a5, a10
    sub     a11, a9, a8
    bltu    a11, a6, 3b
    s32i    a9, a7, 0               /* last_ccount = ccount */
    memw
    l32i    a10, a4, 0
    xor     a5, a5, a10
    movi    a4, g_s3_prng_state
    l32i    a2, a4, 0
    xor     a2, a2, a5
    bnez    a2, 4f
    movi    a2, 0x5A3C9617
4:  slli    a5, a2, 13; xor a2, a2, a5
    srli    a5, a2, 17; xor a2, a2, a5
    slli    a5, a2, 5;  xor a2, a2, a5
    s32i    a2, a4, 0
    slli    a2, a2, 1
    srli    a2, a2, 1
    retw.n

    .align 4
s3_osi_get_time_us:
    /* Returns true 64-bit microseconds in (a2=lo, a3=hi) from 16 MHz SYSTIMER UNIT0 (ticks >> 4) */
    entry   sp, 16
    movi    a4, 0x60023000          /* SYSTIMER_BASE */
    movi    a5, 0x40000000          /* TIMER_UNIT0_UPDATE */
    s32i    a5, a4, 0x04
    memw
    movi    a6, 1000
1:  l32i    a5, a4, 0x04
    bbsi    a5, 29, 2f
    addi    a6, a6, -1
    bnez    a6, 1b
2:  l32i    a3, a4, 0x40            /* hi (bits 51:32) */
    l32i    a2, a4, 0x44            /* lo (bits 31:0) */
    srli    a2, a2, 4               /* lo >> 4 */
    slli    a5, a3, 28              /* (hi & 0xF) << 28 */
    or      a2, a2, a5              /* a2 = us_lo */
    srli    a3, a3, 4               /* a3 = us_hi */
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
    /* a2 = u8 opcode -> return ROM LLCP handler table[opcode].handler.
     * Hold TDM Phase 1 (BLE) across timing-critical LLCP instant/enc procedures
     * (0x00 CONN_UPD_IND, 0x01 CH_MAP_IND, 0x03 ENC_REQ, 0x05 START_ENC_REQ,
     *  0x0A PAUSE_ENC_REQ, 0x0F CONN_PARAM_REQ, 0x18 PHY_UPD_IND -> mask 0x0100842B)
     * so Wi-Fi Phase 0 never mutes the RX transmitWindow at `instant` (prevents 0x08). */
    entry   sp, 32
    extui   a4, a2, 0, 8
    movi    a5, 25
    bgeu    a4, a5, .Lllcp_lookup
    movi    a5, 0x0100842B
    ssr     a4
    srl     a5, a5
    bbci    a5, 0, .Lllcp_lookup
    /* LL_CHANNEL_MAP_IND (0x01) is one-way (already LL-ACKed on RX, no anchor shift).
     * When event-sync TDM is active (conn_intv_ms >= 25), every BLE event already lands
     * in Phase 1, so skip the 650ms Wi-Fi blackout that caused ~25% Wi-Fi ping loss. */
    bnei    a4, 1, 1f
    movi    a5, g_s3_conn_intv_ms
    beqz    a5, 1f
    l32i    a5, a5, 0
    movi    a6, 25
    bgeu    a5, a6, .Lllcp_lookup
1:  movi    a10, 650
    call8   _s3_llcp_hold_arm
.Lllcp_lookup:
    movi    a8, ROM_LLC_LLCP_TAB_GET
    callx8  a8
    addx2   a5, a4, a4              /* opcode * 3 */
    addx4   a5, a5, a10             /* + opcode * 12 */
    l32i    a2, a5, 0
    retw.n

/* Wrappers around Mask ROM LLD instant procedures (param/ch_map/phys update + instant_proc_end):
 * Hold TDM Phase 1 (100% BLE, no Wi-Fi Phase 0 RF mute) from the exact moment LLD arms an
 * instant procedure until r_lld_instant_proc_end completes (scaled to 8*conn_intv_ms, capped 2500ms). */
    .align 4
_s3_llcp_hold_arm:
    /* a2 = min_dur_ms -> arms g_s3_coex_llcp_hold_ms under nesting-safe IRQ mask using hal_millis() */
    entry   sp, 32
    mov     a6, a2                  /* min_dur_ms (survives call8) */
    movi    a4, g_s3_conn_intv_ms
    beqz    a4, 1f
    l32i    a5, a4, 0
    slli    a5, a5, 3               /* 8 * conn_intv_ms */
    bltu    a5, a6, 1f
    mov     a6, a5
1:  movi    a5, 2500
    bgeu    a5, a6, 2f
    mov     a6, a5                  /* safety cap 2500ms */
2:  call8   s3_osi_int_disable
    call8   hal_millis              /* a10 = live ms */
    add     a4, a10, a6             /* new deadline */
    bnez    a4, 3f
    movi    a4, 1                   /* reserve 0 for inactive */
3:  movi    a5, g_s3_coex_llcp_hold_ms
    l32i    a8, a5, 0
    beqz    a8, 4f
    sub     a9, a8, a4
    bgez    a9, 5f                  /* never shorten an existing longer hold */
4:  s32i    a4, a5, 0
5:  movi    a5, g_s3_coex_llcp_holds
    l32i    a8, a5, 0
    addi    a8, a8, 1
    s32i    a8, a5, 0
    call8   s3_osi_int_restore
    retw.n

    .align 4
s3_lld_con_param_update_wrap:
    /* Forward all 6 reg args (a2..a7) + up to 4 stack args ([sp+48..60] -> [sp+0..12]);
     * frame=48 keeps [sp+16..31] (overflow8 extra save) & [sp+32..47] (base save) intact! */
    entry   sp, 48
    movi    a10, 800
    call8   _s3_llcp_hold_arm
    l32i    a8, sp, 48; s32i a8, sp, 0
    l32i    a8, sp, 52; s32i a8, sp, 4
    l32i    a8, sp, 56; s32i a8, sp, 8
    l32i    a8, sp, 60; s32i a8, sp, 12
    mov     a10, a2; mov a11, a3; mov a12, a4; mov a13, a5; mov a14, a6; mov a15, a7
    movi    a8, 0x4000429C          /* r_lld_con_param_update */
    callx8  a8
    mov     a2, a10
    retw.n

    .align 4
s3_lld_con_ch_map_update_wrap:
    entry   sp, 48
    movi    a8, g_s3_conn_intv_ms
    beqz    a8, 1f
    l32i    a8, a8, 0
    movi    a9, 25
    bgeu    a8, a9, 2f
1:  movi    a10, 800
    call8   _s3_llcp_hold_arm
2:  l32i    a8, sp, 48; s32i a8, sp, 0
    l32i    a8, sp, 52; s32i a8, sp, 4
    mov     a10, a2; mov a11, a3; mov a12, a4; mov a13, a5; mov a14, a6; mov a15, a7
    movi    a8, 0x40004194          /* r_lld_con_ch_map_update */
    callx8  a8
    mov     a2, a10
    retw.n

    .align 4
s3_lld_con_phys_update_wrap:
    entry   sp, 48
    movi    a10, 800
    call8   _s3_llcp_hold_arm
    l32i    a8, sp, 48; s32i a8, sp, 0
    l32i    a8, sp, 52; s32i a8, sp, 4
    mov     a10, a2; mov a11, a3; mov a12, a4; mov a13, a5; mov a14, a6; mov a15, a7
    movi    a8, 0x400042A8          /* r_lld_con_phys_update */
    callx8  a8
    mov     a2, a10
    retw.n

    .align 4
s3_lld_instant_proc_end_wrap:
    entry   sp, 48
    call8   s3_osi_int_disable
    movi    a8, g_s3_coex_llcp_hold_ms
    movi    a9, 0
    s32i    a9, a8, 0
    movi    a8, g_s3_coex_et_wait_ms
    s32i    a9, a8, 0
    /* Keep at least a 10ms post-instant Phase-1 tail (39 - 29 = 10ms) without shortening
     * a fresh Phase-1 window, so Phase 0 never slams on top of the instant event's reply. */
    movi    a8, g_s3_coex_phase
    l32i    a9, a8, 0
    beqz    a9, 1f
    call8   hal_millis
    movi    a8, g_s3_coex_last_us
    l32i    a9, a8, 0
    sub     a11, a10, a9
    movi    a12, 29
    bltu    a11, a12, 1f
    addi    a10, a10, -29
    s32i    a10, a8, 0
1:  call8   s3_osi_int_restore
    l32i    a8, sp, 48; s32i a8, sp, 0
    l32i    a8, sp, 52; s32i a8, sp, 4
    mov     a10, a2; mov a11, a3; mov a12, a4; mov a13, a5; mov a14, a6; mov a15, a7
    movi    a8, 0x400044E8          /* r_lld_instant_proc_end */
    callx8  a8
    mov     a2, a10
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
     * a2 = u8 *data, a3 = u16 len.
     * Boost CPU to 160 MHz for ACL L2CAP packets (ATT GATT, SMP f4/f5/f6/ECDH, NUS). */
    entry   sp, 32
    movi    a4, 0
    extui   a5, a3, 0, 16
    beqz    a5, 1f
    l8ui    a6, a2, 0
    bnei    a6, 0x02, 1f
    movi    a8, hal_cpu_boost_enter
    beqz    a8, 1f
    callx8  a8
    movi    a4, 1
1:  mov     a10, a2
    extui   a11, a3, 0, 16
    call8   s3_hci_on_rx_from_ctrl
    beqz    a4, 2f
    movi    a8, hal_cpu_boost_exit
    beqz    a8, 2f
    callx8  a8
2:  movi    a2, 0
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
    movi    a4, g_s3_tdm_sample_ms;              s32i a10, a4, 0
    movi    a4, g_s3_coex_bt_boost_ms; movi a5, 0; s32i a5, a4, 0
    movi    a4, g_s3_coex_llcp_hold_ms;            s32i a5, a4, 0
    movi    a4, g_s3_llcp_txq_wait_ms;             s32i a5, a4, 0
    movi    a4, g_s3_coex_et_wait_ms;              s32i a5, a4, 0
    movi    a4, g_s3_coex_et_forced;               s32i a5, a4, 0
    movi    a4, g_s3_coex_sw_irq;                  s32i a5, a4, 0
    movi    a4, g_s3_coex_sw_ms;                   s32i a5, a4, 0
    movi    a4, g_s3_coex_sw_info;                 s32i a5, a4, 0
    movi    a4, g_s3_coex_et_skips;                s32i a5, a4, 0
    movi    a4, g_s3_coex_skip_pend;               s32i a5, a4, 0
    movi    a4, g_s3_tdm_irq_seen;                 s32i a5, a4, 0
    movi    a4, g_s3_tdm_irq_ms;                   s32i a5, a4, 0
    movi    a4, g_s3_tdm_observed_ms;              s32i a5, a4, 0
    movi    a4, g_s3_tdm_cadence;                  s32i a5, a4, 0
    movi    a4, g_s3_tdm_p0_len;                   s32i a5, a4, 0
    movi    a4, g_s3_coex_shared;                  s32i a5, a4, 0
    movi    a4, g_s3_tdm_sleep_ms;                 s32i a5, a4, 0
    movi    a4, g_s3_flash_nest;                   s32i a5, a4, 0
    movi    a4, g_s3_flash_paused_adv;             s32i a5, a4, 0
    /* If Wi-Fi was already up before BLE started (e.g. watchdog BLE restart),
     * schedule a channel/AGC re-arm on the very first Phase 0 Wi-Fi window
     * because s3_bt_power_clocks_init touched shared 0x6001Cxxx BB registers. */
    movi    a4, g_s3_wifi_up
    beqz    a4, 2f
    l32i    a5, a4, 0
    beqz    a5, 2f
    movi    a4, g_s3_wifi_ch_pend
    beqz    a4, 2f
    movi    a5, 1
    s32i    a5, a4, 0
2:  movi    a2, 0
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
    /* Retire or abort any pinned Wi-Fi transmission before disabling BLE or retuning the Wi-Fi path. */
    movi    a4, g_s3_coex_phase
    l32i    a5, a4, 0
    bnez    a5, 3f
    call8   s3_coex_force_bt
3:  call8   s3_intc_disable
    call8   s3_rwble_hw_disable
    movi    a4, g_s3_ble_running;    movi a5, 0; s32i a5, a4, 0
    call8   _s3_coex_drop_rx
    movi    a4, g_s3_ble_adv_active;             s32i a5, a4, 0
    movi    a4, g_s3_coex_phase;                 s32i a5, a4, 0
    movi    a4, g_s3_coex_llcp_hold_ms;          s32i a5, a4, 0
    movi    a4, g_s3_llcp_txq_wait_ms;           s32i a5, a4, 0
    movi    a4, g_s3_coex_et_wait_ms;            s32i a5, a4, 0
    movi    a4, g_s3_flash_nest;                 s32i a5, a4, 0
    movi    a4, g_s3_flash_paused_adv;           s32i a5, a4, 0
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
    /* If Wi-Fi STA was active before BLE, immediately re-tune RFPLL & wake WMAC!
     * Otherwise (g_s3_wifi_up == 0), power down BT digital domain, shared 2.4 GHz
     * RF/PHY analog rails, Wi-Fi/BT modem clocks (preserving RNG/I2C/USB), clear
     * g_s3_phy_up, and drop CPU base clock back to 40 MHz XTAL (B20). */
    movi    a4, g_s3_wifi_up
    beqz    a4, .Ls3stp_pd
    l32i    a5, a4, 0
    beqz    a5, .Ls3stp_pd
    movi    a8, hal_wifi_rf_wake
    beqz    a8, 1f
    movi    a4, g_s3_wifi_ch
    l32i    a10, a4, 0
    bnez    a10, 2f
    movi    a10, 1
2:  callx8  a8
    /* Do NOT arm Wi-Fi TXQ0 here via s3_wifi_flush_pending_tx: watchdog recovery
     * immediately follows stop->start, and normal Wi-Fi polls flush pending TX. */
    j       1f

.Ls3stp_pd:
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Ls3stp_hw_pd
    l32i    a5, a4, 0
    bnez    a5, .Ls3stp_pd_state
.Ls3stp_hw_pd:
    /* 1. Disconnect PHY front-end route & force PBUS OFF cleanly (mirrors hal_wifi_rf_sleep) */
    movi    a4, 0x6002600C
    l32i    a5, a4, 0; movi a6, -4; and a5, a5, a6; s32i a5, a4, 0; memw
    movi    a7, 0
    movi    a4, g_s3_phy_funs
    beqz    a4, .Ls3stp_nopb
    l32i    a7, a4, 0
    beqz    a7, .Ls3stp_nopb
    l32i    a8, a7, 0x1B0; beqz a8, 4f; callx8 a8          /* rom_pbus_debugmode */
4:  l32i    a8, a7, 0x1A8; beqz a8, 5f                     /* rom_pbus_force_test(1,1,0) */
    movi    a10, 1; movi a11, 1; movi a12, 0; callx8 a8
5:  l32i    a8, a7, 0x1B4; beqz a8, .Ls3stp_nopb; callx8 a8/* rom_pbus_workmode */
.Ls3stp_nopb:
    /* 2. Power down RF analog rails & XPD while preserving SAR_I2C_PU(22) & POR(19) */
    movi    a4, 0x60008034                  /* RTC_CNTL_ANA_CONF */
    l32i    a5, a4, 0; movi a6, 0x27FFFFFF; and a5, a5, a6; s32i a5, a4, 0; memw
    movi    a4, 0x600061C0                  /* FE/RF XPD power-down = 0x5555 */
    l32i    a5, a4, 0; movi a6, 0xFFFF0000; and a5, a5, a6
    movi    a6, 0x5555; or a5, a5, a6; s32i a5, a4, 0; memw

    /* 3. ram_phy_close_rf tail: bias_reg_set(0), BBTOP clk off (103[2]=6), g_phyFuns[0x240](1) */
    movi    a6, 0x40005CDC                  /* ROM_S3_I2C_WRITE_REG */
    beqz    a7, .Ls3stp_i2c
    l32i    a8, a7, 0x190
    beqz    a8, .Ls3stp_i2c
    mov     a6, a8
.Ls3stp_i2c:
    movi    a10, 106; movi a11, 0; movi a12, 0; movi a13, 119; callx8 a6
    movi    a10, 106; movi a11, 0; movi a12, 1; movi a13, 119; callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 2; movi a13, 6;   callx8 a6
    beqz    a7, .Ls3stp_n240
    l32i    a8, a7, 0x240
    beqz    a8, .Ls3stp_n240
    movi    a10, 1
    callx8  a8
.Ls3stp_n240:
    movi    a10, 2
    movi    a8, 0x40000600                  /* ets_delay_us(2) */
    callx8  a8

    /* 4. Isolate then power down BOTH BT (DIG_ISO[22]=1/[23]=0, DIG_PWC[11]=1/[12]=0)
     *    AND Wi-Fi (DIG_ISO[28]=1/[29]=0, DIG_PWC[17]=1/[18]=0) digital domains since
     *    both radios are now stopped (g_s3_wifi_up == 0, g_s3_ble_running == 0). */
    movi    a4, 0x60008094                  /* RTC_CNTL_DIG_ISO */
    l32i    a5, a4, 0
    movi    a6, ~((1 << 29) | (1 << 23))    /* clear WIFI_FORCE_NOISO | BT_FORCE_NOISO */
    and     a5, a5, a6
    movi    a6, ((1 << 28) | (1 << 22))     /* set WIFI_FORCE_ISO | BT_FORCE_ISO */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    movi    a4, 0x60008090                  /* RTC_CNTL_DIG_PWC */
    l32i    a5, a4, 0
    movi    a6, ~((1 << 18) | (1 << 12))    /* clear WIFI_FORCE_PU | BT_FORCE_PU */
    and     a5, a5, a6
    movi    a6, ((1 << 17) | (1 << 11))     /* set WIFI_FORCE_PD | BT_FORCE_PD */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw

    /* 5. Gate ONLY verified ESP-IDF Wi-Fi/BT/common modem clocks (0x0078078F common |
     *    0x00030800 BT BIT(11)|BIT(16)|BIT(17) | BIT(6) Wi-Fi = 0x007B0FCF), strictly
     *    preserving POR-1 BIT(18) (I2C_ANA_MST!), BIT(14) (EMAC), BIT(23), BIT(15)
     *    (RNG), BIT(13) (SDIO), BIT(5) (I2C_CLK_EN), and BIT(4). */
    movi    a4, 0x60026014                  /* APB_CTRL_WIFI_CLK_EN */
    l32i    a5, a4, 0
    movi    a6, ~0x007B0FCF
    and     a5, a5, a6
    s32i    a5, a4, 0
    memw

.Ls3stp_pd_state:
    movi    a4, g_s3_phy_up
    beqz    a4, 6f
    movi    a5, 0
    s32i    a5, a4, 0
6:  movi    a8, hal_s3_cpu_drop_xtal40
    beqz    a8, 1f
    callx8  a8
1:  retw.n
    .size s3_ble_ctrl_stop, .-s3_ble_ctrl_stop

/* u32 _s3_et_is_active(void) -> 1 if:
 *   - HW RFPLL auto-hop sequencer is busy (0x6000E168[31]), OR
 *   - RWBLE FINETGTINT is cleared while connected/adv (0x6003100C[11] == 0), OR
 *   - any non-virgin RWBLE Exchange Table slot [0..15] has status < 3
 *     (0=READY, 1=STARTED, 2=UNDER_PROCESS; 3..7=terminated/skipped;
 *     truly virgin 16B zeroed slots at boot are ignored), else 0. */
    .section .text._s3_et_is_active, "ax", @progbits
    .align 4
    .literal_position
    .globl _s3_et_is_active
    .type _s3_et_is_active, @function
_s3_et_is_active:
    entry   sp, 16
    movi    a4, 0x6000E168
    memw
    l32i    a6, a4, 0
    bltz    a6, 2f                  /* HW RFPLL auto-hop busy -> active */
    movi    a4, g_s3_hci_conn_valid
    beqz    a4, 4f
    l32i    a6, a4, 0
    bnez    a6, 5f
    movi    a4, g_s3_ble_adv_active
    beqz    a4, 4f
    l32i    a6, a4, 0
    beqz    a6, 4f
5:  movi    a4, 0x6003100C
    memw
    l32i    a6, a4, 0
    bbci    a6, 11, 2f              /* FINETGTINT==0 -> ET slot pushed/active in HW */
4:  movi    a4, g_s3_em_et
    movi    a5, 16
1:  memw
    l32i    a6, a4, 0
    l32i    a7, a4, 4
    l32i    a8, a4, 8
    l32i    a9, a4, 12
    or      a7, a7, a8
    or      a7, a7, a9
    or      a7, a7, a6
    beqz    a7, 3f                  /* truly virgin 16B zeroed slot at boot -> inactive */
    extui   a6, a6, 3, 3            /* EM_ET_STATUS: 0=READY, 1=STARTED, 2=UNDER_PROCESS */
    bltui   a6, 3, 2f
3:  addi    a4, a4, 16
    addi    a5, a5, -1
    bnez    a5, 1b
    movi    a2, 0
    retw.n
2:  movi    a2, 1
    retw.n
    .size _s3_et_is_active, .-_s3_et_is_active

/* ESP32-S3 only. The three MASK ROM leaf functions below use the hardware
 * timer bank directly (esp32s3.rom.ld, IDF v5.5). The higher-level ROM
 * coex_core_* entry points require SDK-owned dispatch and state tables.
 * Timer 0 is our bounded Wi-Fi request. Slots 1 and 11 belong to BLE. */
#include "wifi_consts.inc"
    .equ ROM_S3_COEX_TIMER_DISABLE, 0x40005BEC
    .equ ROM_S3_COEX_TIMER_ENABLE,  0x40005BF8
    .equ ROM_S3_COEX_TIMER_SET,     0x40005C04
    .weak g_xt_irq_rwble_us
    .weak s3_wifi_short_pending
    .weak s3_wifi_short_done
    .weak mc_wifi_rt_short_defer
    .weak mc_wifi_rt_coex_hint
    .weak g_s3_wifi_queue_stats
    .weak g_s3_tx_cw
    .weak _s3_txq0_abort

    .section .bss.s3_coex, "aw", @nobits
    .align 4
    .globl g_s3_coex_grants
g_s3_coex_grants:       .space 16   /* granted, elevated, beacon, sticky HW failure */
    .globl g_s3_short_us
g_s3_short_us:          .space 4    /* actual TIMER0 duration for a one-tick grant */
    .globl g_s3_tdm_p0_grace
g_s3_tdm_p0_grace:      .space 4    /* 0 = drain within grant, else extra wait in ms */
    .globl g_s3_flash_nest
g_s3_flash_nest:        .space 4    /* nesting depth for s3_coex_prepare/release_flash */
    .globl g_s3_flash_paused_adv
g_s3_flash_paused_adv:  .space 4    /* 1 = prepare_flash paused active BLE advertising */

/* PTI for a candidate Wi-Fi grant. Called with IRQs enabled, only in BLE
 * phase and outside LLCP/GATT priority. Never call the network stack under
 * the handover mask. A single queued frame is normal for short BLE links. */
    .section .text._s3_coex_request, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_request, @function
_s3_coex_request:
    entry   sp, 32
    movi    a4, g_s3_coex_grants
    l32i    a4, a4, 12
    bnez    a4, .Lreq_basic
    movi    a8, mc_wifi_rt_coex_hint
    beqz    a8, .Lreq_basic
    mov     a10, a2
    movi    a11, 20
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, 1f
    movi    a11, 32
1:  callx8  a8
    mov     a2, a10
    bgeui   a2, WIFI_PTI_QUEUE, 2f
    movi    a4, g_s3_wifi_queue_stats
    beqz    a4, 2f
    l32i    a4, a4, 0
    bltui   a4, 2, 2f
    movi    a2, WIFI_PTI_QUEUE
2:  retw.n
.Lreq_basic:
    movi    a2, WIFI_PTI_DATA
    retw.n
    .size _s3_coex_request, .-_s3_coex_request

/* _s3_coex_grant(duration_ms, pti), called with BLE IRQs masked.
 * Match the software deadline, without FORCE. set() preserves bits 29:28.
 * Check the static fields before enable, then check enable separately.
 * A mismatch disables timer use and accelerated scheduling until reboot. */
    .section .text._s3_coex_grant, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_grant, @function
_s3_coex_grant:
    entry   sp, 32
    movi    a4, g_s3_coex_grants
    l32i    a5, a4, 12
    bnez    a5, .Lgrant_done
    movi    a8, ROM_S3_COEX_TIMER_DISABLE
    movi    a10, 0
    callx8  a8
    movi    a5, 0x600350A8
    l32i    a6, a5, 0
    movi    a7, 0x20000000
    and     a6, a6, a7
    s32i    a6, a5, 0
    memw
    movi    a6, 1000
    mull    a6, a2, a6
    bnei    a2, 1, 3f
    movi    a6, g_s3_short_us
    l32i    a6, a6, 0
3:  movi    a8, ROM_S3_COEX_TIMER_SET
    movi    a10, 0                         /* timer */
    movi    a11, 1                         /* Wi-Fi */
    mov     a12, a3                        /* PTI */
    movi    a13, 0                         /* latency in us */
    mov     a14, a6                        /* duration in us */
    callx8  a8
    memw
    l32i    a7, a5, 0
    movi    a8, 0xDFFFFFFF
    and     a7, a7, a8
    slli    a8, a3, 24
    or      a6, a6, a8
    bne     a7, a6, .Lgrant_fail
    /* The IRQ may precede the poll tick by almost 1ms and START0
     * may lag the grant tick by another 1ms. Trim an accelerated
     * request before enabling it. Never convert a 2ms grant into
     * an unchecked 1ms launch. Preserve the ROM's reserved bit. */
    movi    a7, g_s3_tdm_p0_grace
    l32i    a7, a7, 0
    bnez    a7, 1f
    movi    a7, 0x600350AC
    l32i    a10, a7, 0
    bnei    a2, 1, 2f
    call8   _s3_short_on_time
    beqz    a10, .Lgrant_done
    /* The plan used the full idle time. Subtract the actual setup
     * delay from TIMER0 before enabling. Never round up or extend.
     * The FIFO checks the rate again with this smaller allowance. */
    extui   a7, a6, 0, 16
    beq     a10, a7, 1f
    sub     a7, a7, a10
    sub     a6, a6, a7
    l32i    a8, a5, 0
    sub     a8, a8, a7
    s32i    a8, a5, 0
    memw
    l32i    a7, a5, 0
    movi    a8, 0xDFFFFFFF
    and     a7, a7, a8
    bne     a7, a6, .Lgrant_fail
    movi    a7, g_s3_short_us
    s32i    a10, a7, 0
    j       1f
2:  call8   _s3_coex_left_us
    extui   a7, a6, 0, 16               /* duration <= 36000us */
    bgeu    a10, a7, 1f
    bltui   a2, 3, .Lgrant_done
    addi    a7, a7, -1000
    bltu    a10, a7, .Lgrant_done
    l32i    a7, a5, 0
    addi    a7, a7, -1000
    s32i    a7, a5, 0
    memw
    l32i    a7, a5, 0
    movi    a8, 0xDFFFFFFF
    and     a7, a7, a8
    addi    a6, a6, -1000
    bne     a7, a6, .Lgrant_fail
    movi    a7, g_s3_tdm_p0_len
    addi    a2, a2, -1
    s32i    a2, a7, 0
1:  movi    a8, ROM_S3_COEX_TIMER_ENABLE
    movi    a10, 0
    callx8  a8
    memw
    l32i    a7, a5, 0
    bgez    a7, .Lgrant_fail
    movi    a8, 0x5FFFFFFF
    and     a7, a7, a8
    bne     a7, a6, .Lgrant_fail
    l32i    a6, a4, 0
    addi    a6, a6, 1
    s32i    a6, a4, 0
    beqi    a3, WIFI_PTI_DATA, .Lgrant_done
    l32i    a6, a4, 4
    addi    a6, a6, 1
    s32i    a6, a4, 4
    movi    a7, WIFI_PTI_BEACON
    bne     a3, a7, .Lgrant_done
    l32i    a6, a4, 8
    addi    a6, a6, 1
    s32i    a6, a4, 8
.Lgrant_done:
    retw.n
.Lgrant_fail:
    movi    a8, ROM_S3_COEX_TIMER_DISABLE
    movi    a10, 0
    callx8  a8
    l32i    a6, a5, 0
    movi    a7, 0x20000000
    and     a6, a6, a7
    s32i    a6, a5, 0
    memw
    movi    a6, 1
    s32i    a6, a4, 12
    retw.n
    .size _s3_coex_grant, .-_s3_coex_grant

/* Absolute COEX time left before the next possible event, less 5ms.
 * Unsigned subtraction tolerates one clock wrap. */
    .section .text._s3_coex_left_us, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_left_us, @function
_s3_coex_left_us:
    entry   sp, 16
    movi    a4, g_xt_irq_rwble_us
    beqz    a4, 2f
    l32i    a4, a4, 0
    sub     a4, a2, a4
    movi    a5, g_s3_conn_intv_ms
    l32i    a5, a5, 0
    bltui   a5, 7, 2f
    /* Recover exact 1.25ms HCI units from floor(5*h/4). Valid
     * residues modulo five are 0..3, each worth another 250 us.
     * floor(ms/5) = (ms*52429)>>18 for 7..4000. */
    movi    a6, 52429
    mull    a6, a5, a6
    srli    a6, a6, 18
    addx4   a6, a6, a6
    sub     a6, a5, a6
    movi    a7, 250
    addx4   a6, a5, a6
    mull    a6, a6, a7
    bltu    a4, a6, 1f
    /* Only a matched END permits prediction. Never treat a missing
     * interrupt as more airtime inside the current grant. */
    movi    a7, g_xt_irq_event
    l32i    a7, a7, 0
    add     a7, a7, a5
    bnez    a7, 2f
    movi    a7, 8
3:  addi    a7, a7, -1
    beqz    a7, 2f
    sub     a4, a4, a6
    bgeu    a4, a6, 3b
    /* A skipped candidate does not have an END. Give a pending
     * FINETGT two milliseconds to arrive before checking ET/PLL. */
    movi    a7, 2000
    bltu    a4, a7, 2f
1:  sub     a6, a6, a4
    movi    a7, 5000
    bltu    a6, a7, 2f
    sub     a2, a6, a7
    retw.n
2:  movi    a2, 0
    retw.n
    .size _s3_coex_left_us, .-_s3_coex_left_us

/* Select a one-tick grant from the IRQ clock. Keep the existing 250us
 * cushion for 1ms. Only the exact 7.5ms period can use the late path.
 * Charge the actual ROM lag. The last PLCP0 check charges setup time. */
    .section .text._s3_short_plan, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_short_plan, @function
_s3_short_plan:
    entry   sp, 32
    movi    a4, 0x60035000
    memw
    l32i    a10, a4, 0
    movi    a4, g_xt_irq_rwble_us
    beqz    a4, 2f
    l32i    a4, a4, 0
    beq     a10, a4, 2f
    call8   _s3_coex_left_us
    movi    a2, 1000
    movi    a4, 1250
    bgeu    a10, a4, 1f
    movi    a4, g_s3_conn_intv_ms
    l32i    a4, a4, 0
    bnei    a4, 7, 2f
    movi    a4, 354
    bltu    a10, a4, 2f
    movi    a4, 992
    min     a2, a10, a4
1:  retw.n                                  /* tentative until ET and IRQ checks pass */
2:  movi    a2, 0
    retw.n
    .size _s3_short_plan, .-_s3_short_plan

    .section .text._s3_short_on_time, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_short_on_time, @function
_s3_short_on_time:
    entry   sp, 32
    movi    a4, g_xt_irq_rwble_us
    beqz    a4, 2f
    l32i    a4, a4, 0
    beq     a2, a4, 2f
    mov     a10, a2
    call8   _s3_coex_left_us
    movi    a4, g_s3_short_us
    l32i    a4, a4, 0
    movi    a5, 1000
    bne     a4, a5, 1f
    movi    a4, 1250
    bltu    a10, a4, 2f
    mov     a2, a5
    retw.n
1:  movi    a5, 354
    bltu    a10, a5, 2f
    min     a2, a10, a4
    retw.n
2:  movi    a2, 0
    retw.n
    .size _s3_short_on_time, .-_s3_short_on_time

/* Return unsigned age or UINT_MAX if the timer is invalid or expired.
 * Both launch and drain use the same sub-ms boundary, even across wrap. */
    .section .text._s3_short_age, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_short_age, @function
_s3_short_age:
    entry   sp, 16
    movi    a4, 0x600350A8
    memw
    l32i    a5, a4, 0
    bgez    a5, 1f
    bbsi    a5, 28, 1f
    slli    a5, a5, 8
    srli    a5, a5, 8
    movi    a6, g_s3_short_us
    l32i    a6, a6, 0
    bne     a5, a6, 1f
    l32i    a4, a4, 4
    movi    a6, 0x60035000
    memw
    l32i    a2, a6, 0
    sub     a2, a2, a4
    bltu    a2, a5, 2f
1:  movi    a2, -1
2:  retw.n
    .size _s3_short_age, .-_s3_short_age

/* The WMAC and BLE PTI fields are independent. Keep both beacon
 * priorities below BLE 15. Passive RX is safe only outside a live ET.
 * Call with IRQs masked, before TX or while TX is forbidden in phase 1. */
    .weak mc_wifi_rt_coex_rx
    .weak g_s3_wifi_rx_quiesced
    .weak g_s3_rf_asleep
    .section .bss.s3_coex, "aw", @nobits
    .align 4
    .globl g_s3_coex_shared
g_s3_coex_shared: .space 4    /* bit 8 valid, three saved RX PTI nibbles */

/* Return only the RX fields we borrowed. A channel reset or the MAC
 * may have changed unrelated bits since the first passive request. */
    .section .text._s3_coex_drop_rx, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_drop_rx, @function
_s3_coex_drop_rx:
    entry   sp, 16
    movi    a4, g_s3_coex_shared
    l32i    a5, a4, 0
    beqz    a5, 1f
    movi    a6, 0x60035094
    l32i    a7, a6, 0
    movi    a8, 0xffff0fff
    and     a7, a7, a8
    movi    a8, 0xf000
    and     a8, a8, a5
    or      a7, a7, a8
    s32i    a7, a6, 0
    movi    a8, -16
    movi    a6, 0x60035090
    l32i    a7, a6, 0
    and     a7, a7, a8
    extui   a9, a5, 0, 4
    or      a7, a7, a9
    s32i    a7, a6, 0
    movi    a6, 0x600332AC
    l32i    a7, a6, 0
    and     a7, a7, a8
    extui   a9, a5, 4, 4
    or      a7, a7, a9
    s32i    a7, a6, 0
    movi    a5, 0
    s32i    a5, a4, 0
    memw
1:  retw.n
    .size _s3_coex_drop_rx, .-_s3_coex_drop_rx

    .section .text._s3_coex_link_rx, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_link_rx, @function
_s3_coex_link_rx:
    entry   sp, 16
    movi    a2, g_s3_coex_shared
    l32i    a3, a2, 0
    bnez    a3, .Lrx_enable
    movi    a4, 0x60035094
    l32i    a3, a4, 0
    movi    a5, 0xf000
    and     a3, a3, a5
    movi    a4, 0x60035090
    l32i    a5, a4, 0
    extui   a5, a5, 0, 4
    or      a3, a3, a5
    movi    a4, 0x600332AC
    l32i    a5, a4, 0
    extui   a5, a5, 0, 4
    slli    a5, a5, 4
    or      a3, a3, a5
    movi    a5, 0x100
    or      a3, a3, a5
    s32i    a3, a2, 0
    movi    a4, 0x6003115C
    movi    a5, -1
    s32i    a5, a4, 0
    s32i    a5, a4, 4
    movi    a4, 0x60031150
    l32i    a5, a4, 0
    movi    a6, -3
    and     a5, a5, a6
    movi    a6, 0xf1
    or      a5, a5, a6
    s32i    a5, a4, 0
    /* hal_set_rx_beacon_pti uses [15:12] and [3:0] respectively.
     * Keep the existing default RX and ACK fields intact. */
    movi    a4, 0x60035094
    l32i    a5, a4, 0
    movi    a6, 0xffff0fff
    and     a5, a5, a6
    movi    a6, (WIFI_PTI_BEACON << 12)
    or      a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, 0x60035090
    l32i    a5, a4, 0
    movi    a6, -16
    and     a5, a5, a6
    movi    a7, WIFI_PTI_BEACON
    or      a5, a5, a7
    s32i    a5, a4, 0
    movi    a4, 0x600332AC
    l32i    a5, a4, 0
    and     a5, a5, a6
    movi    a7, WIFI_PTI_DATA
    or      a5, a5, a7
    s32i    a5, a4, 0
    movi    a4, 0x60035084
    l32i    a5, a4, 0
    movi    a6, 3
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    /* Remove the forced BLE reservations only after both clients
     * have priorities. No FORCE bit, no TX permission on this path. */
    movi    a4, 0x600350B0
    movi    a6, 0x20ffffff
    l32i    a5, a4, 0
    and     a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, 0x60035100
    l32i    a5, a4, 0
    and     a5, a5, a6
    s32i    a5, a4, 0
    memw
.Lrx_enable:
    /* Resume RX after END, including the TX guard. Do not disturb
     * an ongoing AP frame at the end of each transmit reservation. */
    movi    a4, 0x6002600C
    l32i    a5, a4, 0
    bbsi    a5, 1, 1f
    movi    a6, 2
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
1:  retw.n
    .size _s3_coex_link_rx, .-_s3_coex_link_rx

/* FINETGT parks RX in IRQ13. Resume only after the hardware event. */
    .section .text._s3_coex_idle_rx, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_idle_rx, @function
_s3_coex_idle_rx:
    entry   sp, 32
    movi    a4, g_s3_coex_shared
    l32i    a5, a4, 0
    beqz    a5, .Lrx_check
    movi    a4, 0x6002600C
    l32i    a5, a4, 0
    bbci    a5, 1, .Lrx_check
    /* Guard against an ET transition before delivery of the IRQ. */
    call8   _s3_et_stuck
    beqz    a10, .Lrx_ret
    call8   s3_osi_int_disable
    call8   _s3_rx_park
    j       .Lrx_unlock
.Lrx_check:
    movi    a5, g_s3_wifi_up
    beqz    a5, .Lrx_ret
    l32i    a5, a5, 0
    beqz    a5, .Lrx_ret
    movi    a5, g_s3_hci_conn_valid
    l32i    a5, a5, 0
    bnez    a5, 2f
    movi    a5, g_s3_ble_adv_active
    l32i    a5, a5, 0
    beqz    a5, .Lrx_ret
2:  movi    a8, mc_wifi_rt_coex_rx
    beqz    a8, .Lrx_ret
    callx8  a8
    beqz    a10, .Lrx_ret
    call8   s3_osi_int_disable
    .irp state, g_s3_coex_llcp_hold_ms, g_s3_coex_bt_boost_ms, g_s3_wifi_ch_pend, g_s3_wifi_rx_quiesced, g_s3_rf_asleep
    movi    a5, \state
    beqz    a5, 1f
    l32i    a5, a5, 0
    bnez    a5, .Lrx_unlock
1:
    .endr
    movi    a5, g_xt_irq_rwble
    l32i    a5, a5, 0
    movi    a6, g_s3_tdm_irq_seen
    l32i    a6, a6, 0
    bne     a5, a6, .Lrx_unlock
    movi    a5, 0x60033D08
    memw
    l32i    a5, a5, 0
    movi    a6, 0xc0000000
    bany    a5, a6, .Lrx_unlock
    movi    a5, g_xt_irq_event
    l32i    a5, a5, 0
    bgei    a5, 2, .Lrx_unlock
    call8   _s3_et_is_active
    bnez    a10, .Lrx_unlock
    call8   _s3_coex_link_rx
.Lrx_unlock:
    call8   s3_osi_int_restore
.Lrx_ret:
    retw.n
    .size _s3_coex_idle_rx, .-_s3_coex_idle_rx

/* Exclusive shutdown or cache-off flash operation only. Caller holds
 * the interrupt mask. Normal handback never changes the radio route. */
    .section .text.s3_coex_route_bt, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_route_bt
    .type s3_coex_route_bt, @function
s3_coex_route_bt:
    entry   sp, 32
    movi    a4, g_s3_coex_grants
    l32i    a4, a4, 12
    bnez    a4, 1f
    movi    a8, ROM_S3_COEX_TIMER_DISABLE
    movi    a10, 0
    callx8  a8
    memw
1:
    call8   _s3_coex_drop_rx
    movi    a4, 0x60035084
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6002600C
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x600350B0
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x60035100
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6003115C; movi a9, -1; s32i a9, a4, 0
    movi    a4, 0x60031160;              s32i a9, a4, 0
    movi    a4, 0x60031150
    l32i    a9, a4, 0; movi a10, -4; and a9, a9, a10; s32i a9, a4, 0
    memw
    retw.n
    .size s3_coex_route_bt, .-s3_coex_route_bt

/* A timeout can bypass READY only. The controller may already have
 * pushed the next slot before its STARTED status reaches exchange RAM. */
    .macro S3_COEX_CHECK_LIVE fail
    movi    a8, 0x6003100C
    memw
    l32i    a9, a8, 0
    bbci    a9, 11, \fail
    call8   _s3_et_stuck
    bnez    a10, \fail
    .endm

/* Final validation, after copying a packet or immediately before RFPLL.
 * Returns zero on refusal, otherwise the unlock function. The caller must
 * release after arming TXQ0 or finishing the bounded LUT transaction. */
    .section .text.s3_coex_wifi_lock, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_wifi_lock
    .type s3_coex_wifi_lock, @function
s3_coex_wifi_lock:
    entry   sp, 32
    call8   s3_osi_int_disable
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, .Llock_ok
    call8   _s3_et_is_active
    beqz    a10, .Llock_budget
    movi    a4, g_s3_coex_skip_pend
    l32i    a4, a4, 0
    bbci    a4, 0, .Llock_no
    movi    a4, 0x6000E168
    memw
    l32i    a4, a4, 0
    bltz    a4, .Llock_no
    S3_COEX_CHECK_LIVE .Llock_no
.Llock_budget:
    mov     a10, a2
    call8   s3_coex_wifi_allowed
    beqz    a10, .Llock_no
    /* Debit the one short launch under the same mask as the commit.
     * TXQ0 may finish before the millisecond counter changes. */
    movi    a4, g_s3_tdm_p0_len
    l32i    a4, a4, 0
    bgeui   a4, 3, .Llock_ok
    movi    a4, g_s3_tdm_p0_grace
    l32i    a4, a4, 0
    bnez    a4, .Llock_ok
    movi    a4, g_s3_coex_skip_pend
    movi    a5, 2
    s32i    a5, a4, 0
.Llock_ok:
    movi    a2, s3_osi_int_restore
    retw.n
.Llock_no:
    call8   s3_osi_int_restore
    movi    a2, 0
    retw.n
    .size s3_coex_wifi_lock, .-s3_coex_wifi_lock

/* A cache-off flash operation may outlast a complete BLE interval.
 * Return RF before masking interrupts. Do not start a new TX here.
 * Wait for TXQ0 at most until its existing deadline, without recursively
 * invoking the scheduler or entering flash again.
 * Covers ALL active radio modes:
 *   - Solo awake Wi-Fi (BLE off): wait boundedly (15ms) for TXQ0 idle, else abort.
 *   - BLE advertising (not connected): pause advertising via hal_s3_ble_flash_quiet
 *     (re-entrant with outer comp_fl_quiet) AND drain/abort Phase 0 TXQ0 + force BT.
 *   - BLE connected: drain/abort Phase 0 TXQ0 + force BT (dropping shared passive RX). */
    .section .text.s3_coex_prepare_flash, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_prepare_flash
    .type s3_coex_prepare_flash, @function
s3_coex_prepare_flash:
    entry   sp, 32
    movi    a4, g_s3_flash_nest
    l32i    a5, a4, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0

    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    bnez    a4, .Lpf_ble

    /* BLE stopped: if solo Wi-Fi is awake and TXQ0 busy, wait up to 15ms then abort */
    movi    a4, g_s3_wifi_up
    beqz    a4, 9f
    l32i    a4, a4, 0
    beqz    a4, 9f
    movi    a4, g_s3_rf_asleep
    beqz    a4, .Lpf_solo_chk
    l32i    a4, a4, 0
    bnez    a4, 9f
.Lpf_solo_chk:
    movi    a8, 0x60033D08
    memw
    l32i    a9, a8, 0
    movi    a8, 0xC0000000
    bnone   a9, a8, 9f
    call8   hal_millis
    mov     a5, a10
    movi    a6, 32768
.Lpf_solo_lp:
    movi    a8, 0x60033D08
    memw
    l32i    a9, a8, 0
    movi    a8, 0xC0000000
    bnone   a9, a8, 9f
    call8   hal_millis
    sub     a10, a10, a5
    bgeui   a10, 16, .Lpf_solo_ab
    addi    a6, a6, -1
    bnez    a6, .Lpf_solo_lp
.Lpf_solo_ab:
    movi    a8, _s3_txq0_abort
    beqz    a8, 9f
    callx8  a8
    j       9f

.Lpf_ble:
    /* When BLE is running and not connected: pause active advertising before
     * cache-off flash so CONNECT_IND cannot arrive while IRQs are masked (0x3E).
     * Re-entrant with outer comp_fl_quiet -> hal_s3_ble_flash_quiet: only mark
     * g_s3_flash_paused_adv = 1 when advertising was active at entry here. */
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, .Lpf_coex
    movi    a4, g_s3_ble_adv_active
    l32i    a3, a4, 0                       /* a3 = was_adv (preserved across call8) */
    call8   hal_s3_ble_flash_quiet
    beqz    a3, .Lpf_coex
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, .Lpf_coex                   /* connection arrived during adv stop */
    movi    a4, g_s3_ble_adv_active
    l32i    a4, a4, 0
    bnez    a4, .Lpf_coex
    movi    a4, g_s3_flash_paused_adv
    movi    a5, 1
    s32i    a5, a4, 0

.Lpf_coex:
    movi    a4, g_s3_coex_phase
    l32i    a4, a4, 0
    bnez    a4, .Lpf_p1
    movi    a4, g_s3_tdm_p0_len
    l32i    a4, a4, 0
    movi    a5, g_s3_tdm_p0_grace
    l32i    a5, a5, 0
    add     a4, a4, a5
    movi    a5, g_s3_coex_last_us
    l32i    a5, a5, 0
    movi    a6, 32768
1:  movi    a8, 0x60033D08
    memw
    l32i    a9, a8, 0
    movi    a8, 0xC0000000
    bnone   a9, a8, 2f
    movi    a8, g_s3_coex_llcp_hold_ms
    l32i    a8, a8, 0
    bnez    a8, 2f
    movi    a8, g_xt_irq_rwble
    l32i    a8, a8, 0
    movi    a9, g_s3_coex_sw_irq
    l32i    a9, a9, 0
    bne     a8, a9, 2f
    bnei    a4, 1, 3f
    call8   _s3_short_age
    bltz    a10, 2f
3:  call8   hal_millis
    sub     a10, a10, a5
    bgeu    a10, a4, 2f
    addi    a6, a6, -1
    bnez    a6, 1b
    j       2f

.Lpf_p1:
    /* Already Phase 1: disarm any stray busy TXQ0 before forcing BT & dropping RX */
    movi    a4, g_s3_wifi_up
    beqz    a4, 2f
    l32i    a4, a4, 0
    beqz    a4, 2f
    movi    a4, g_s3_rf_asleep
    beqz    a4, 4f
    l32i    a4, a4, 0
    bnez    a4, 2f
4:  movi    a8, 0x60033D08
    memw
    l32i    a9, a8, 0
    movi    a8, 0xC0000000
    bnone   a9, a8, 2f
    movi    a8, _s3_txq0_abort
    beqz    a8, 2f
    callx8  a8
2:  call8   s3_coex_force_bt
9:  retw.n
    .size s3_coex_prepare_flash, .-s3_coex_prepare_flash

/* Pair with s3_coex_prepare_flash() on every exit path of flash erase/write.
 * Safe under nesting and alongside app_companion.c's comp_fl_quiet(). */
    .section .text.s3_coex_release_flash, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_release_flash
    .type s3_coex_release_flash, @function
s3_coex_release_flash:
    entry   sp, 32
    movi    a4, g_s3_flash_nest
    l32i    a5, a4, 0
    beqz    a5, 9f
    addi    a5, a5, -1
    s32i    a5, a4, 0
    bnez    a5, 9f
    movi    a4, g_s3_flash_paused_adv
    l32i    a5, a4, 0
    beqz    a5, 9f
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, 9f
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, 9f
    movi    a4, g_s3_ble_adv_active
    l32i    a4, a4, 0
    bnez    a4, 9f
    /* Refresh post-flash quiet deadline using current hal_millis() after
     * cache-off erase/write so consecutive ops stay paused without churn and
     * hal_ble_poll() resumes advertising cleanly 300ms after the final op. */
    call8   hal_s3_ble_flash_quiet
9:  retw.n
    .size s3_coex_release_flash, .-s3_coex_release_flash

/* TXQ0 still busy past the grant. a11 = PLCP0 address, a12 = value. */
    .macro S3_COEX_ABORT_TX
    /* A solo TX can still be active when BLE starts. Its aborted
     * status must never widen CW or be accepted as an ACK. */
    movi    a14, g_s3_tx_cw
    beqz    a14, 99f
    movi    a13, 0
    s8i     a13, a14, 1
99:
    movi    a14, 0x3FFFFFFF
    and     a12, a12, a14
    s32i    a12, a11, 0
    movi    a11, 0x60033CA4
    movi    a12, 0x00FF07FF
    s32i    a12, a11, 0
    memw
    movi    a11, g_s3_coex_tx_aborts
    l32i    a12, a11, 0
    addi    a12, a12, 1
    s32i    a12, a11, 0
    .endm

/* u32 s3_coex_wifi_allowed(u32 duration_ms). Wi-Fi supplies the requested
 * airtime or RFPLL tuning budget. Check the live deadline even if the BLE
 * poll has not yet run. Short grants admit only operations that
 * fit. A long 1M frame can use a full drain allowance (at least 3ms)
 * in the first two ticks of a regular grant, up to the abort
 * deadline. Check by subtraction so a large duration cannot wrap. */
    .section .text.s3_coex_wifi_allowed, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_wifi_allowed
    .type s3_coex_wifi_allowed, @function
s3_coex_wifi_allowed:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, .Ltx_allow
    call8   hal_millis
    movi    a4, g_s3_coex_phase
    l32i    a4, a4, 0
    bnez    a4, .Ltx_wait
    movi    a4, g_s3_coex_sw_irq
    l32i    a4, a4, 0
    movi    a5, g_xt_irq_rwble
    l32i    a5, a5, 0
    bne     a4, a5, .Ltx_wait               /* even before the next BLE poll */
    movi    a4, g_s3_coex_llcp_hold_ms
    l32i    a4, a4, 0
    bnez    a4, .Ltx_wait
    movi    a4, g_s3_coex_last_us
    l32i    a4, a4, 0
    sub     a4, a10, a4                     /* elapsed ms, including u32 wrap */
    movi    a5, g_s3_tdm_p0_len
    l32i    a5, a5, 0
    movi    a6, g_s3_tdm_p0_grace
    l32i    a6, a6, 0
    bnez    a6, .Ltx_external_drain
    /* The timer already excludes the entire reserve. A two-tick
     * window admits at most one launch, even within the same tick. */
    bnei    a5, 1, 1f
    mov     a7, a10
    call8   _s3_short_age
    bgeui   a10, 64, .Ltx_wait              /* recheck after copying */
    mov     a10, a7
1:  movi    a6, g_s3_tdm_cadence
    l32i    a6, a6, 0
    beqz    a6, .Ltx_wait
    movi    a6, g_s3_tdm_sample_ms
    l32i    a6, a6, 0
    sub     a6, a10, a6
    bgeui   a6, 2, .Ltx_wait
    movi    a6, g_s3_coex_skip_pend
    l32i    a6, a6, 0
    bbsi    a6, 1, .Ltx_wait
    beqi    a5, 1, .Ltx_check
    /* Recheck the end of the actual operation after the frame copy.
     * Its start may be later in the tick than the reservation was. */
    bgeu    a4, a5, .Ltx_wait
    sub     a5, a5, a4
    bltu    a5, a2, .Ltx_wait
    movi    a6, 0x60035000
    memw
    l32i    a10, a6, 0
    call8   _s3_coex_left_us
    movi    a6, 1000
    mull    a6, a2, a6
    bltu    a10, a6, .Ltx_wait
    j       .Ltx_allow
.Ltx_external_drain:
    blti    a5, 10, .Ltx_check
    bltui   a6, 3, .Ltx_check               /* borrowed time cannot be spent twice */
    bgeui   a4, 2, .Ltx_check
    add     a5, a5, a6
.Ltx_check:
    bgeu    a4, a5, .Ltx_wait
    sub     a5, a5, a4
    bltu    a5, a2, .Ltx_wait
.Ltx_allow:
    movi    a2, 1
    retw.n
.Ltx_wait:
    movi    a2, 0
    retw.n
    .size s3_coex_wifi_allowed, .-s3_coex_wifi_allowed

    .section .text.s3_ble_ctrl_poll, "ax", @progbits
    .align 4
    .literal_position
    .type s3_ble_ctrl_poll, @function
s3_ble_ctrl_poll:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a5, a4, 0
    beqz    a5, .Ltdm_return

    /* 1. Run up to 8 cooperative Mask ROM RWIP schedule iterations FIRST so any
     *    arriving LLCP instant/enc PDUs or GATT/CCCD updates arm/clear coex holds
     *    BEFORE TDM decides whether to switch between Phase 1 (BLE) and Phase 0 (Wi-Fi)! */
    movi    a6, 8
.Lrw_lp:
    movi    a4, g_s3_ble_sched_pend
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a8, ROM_RWIP_SCHEDULE
    callx8  a8
    movi    a4, g_s3_ble_sched_pend
    l32i    a5, a4, 0
    beqz    a5, .Lrw_done
    addi    a6, a6, -1
    bnez    a6, .Lrw_lp
.Lrw_done:
    movi    a4, g_s3_ble_running
    l32i    a5, a4, 0
    beqz    a5, .Ltdm_done

    /* 2. Two-phase coexistence scheduler:
     *   - Wi-Fi OFF (g_s3_wifi_up == 0): hold Phase 1 (100% pristine BLE RF).
     *   - Wi-Fi ON  (g_s3_wifi_up != 0):
     *     * Linked: allow 12ms after drain, or 6ms for a confirmed
     *       narrow/urgent slot. After four anchors split TX and RX
     *       deadlines, leaving >=6ms before the projected BLE event.
     *     * Advertising: priority-dependent dwell. Unsynced short link: 39/28ms.
     *     * GATT discovery boost (up to 3.5s on LE Connection Complete, cleared early on CCCD):
     *       160ms BLE / 25ms Wi-Fi.
     *     * LLCP instant/enc hold: hold Phase 1, with bounded 2ms TXQ0 busy wait if in Phase 0. */
    movi    a4, g_s3_wifi_up
    beqz    a4, .Ltdm_bt_only
    l32i    a5, a4, 0
    beqz    a5, .Ltdm_bt_only

    call8   hal_millis                      /* a10 = exact 1ms SYSTIMER tick */
    mov     a5, a10                         /* a5 = now_ms */
    movi    a6, g_s3_coex_phase
    l32i    a7, a6, 0                       /* a7 = cur_phase (0=Wi-Fi, 1=BT) */

    /* Check & expire timing-critical LLCP hold atomically under nesting-safe IRQ mask */
    call8   s3_osi_int_disable
    movi    a10, g_s3_coex_llcp_hold_ms
    l32i    a4, a10, 0
    beqz    a4, .Ltdm_llcp_unlock
    sub     a12, a5, a4
    bltz    a12, .Ltdm_llcp_unlock
    movi    a4, 0
    s32i    a4, a10, 0                      /* expired */
.Ltdm_llcp_unlock:
    call8   s3_osi_int_restore              /* a4=llcp_active, a5=now_ms, a6=&phase, a7=phase */
    movi    a8, g_s3_coex_last_us
    l32i    a9, a8, 0
    sub     a9, a5, a9                      /* a9 = elapsed_ms */
    /* A new IRQ may have arrived anywhere since the last sample. After a
     * slow poll (flash, display, etc.) don't invent a fresh BLE event at
     * now_ms. Charge the gap to the Wi-Fi window, allowing one tick of
     * quantisation for the normal 0..1ms poll cadence. */
    movi    a11, g_s3_tdm_sample_ms
    l32i    a14, a11, 0
    s32i    a5, a11, 0
    movi    a2, g_s3_tdm_cadence
    sub     a3, a5, a14
    bltui   a3, 2, 1f
    /* A foreground delay invalidates raw edge inference only.
     * Tagged END has a hardware timestamp and an absolute deadline.
     * Invalidate both on a stall longer than eight maximum periods. */
    movi    a10, g_xt_irq_event
    l32i    a10, a10, 0
    bgez    a10, 5f
    movi    a11, 32000
    bltu    a3, a11, 1f
5:  movi    a10, 0
    s32i    a10, a2, 0
1:  movi    a10, g_xt_irq_rwble
    l32i    a10, a10, 0
    movi    a11, g_s3_tdm_irq_seen
    l32i    a12, a11, 0
    beq     a10, a12, .Ltdm_irq_same
    /* Yield first. Keep an END observed during TX for the next poll,
     * including FINETGT and END coalesced between two polls. */
    beqz    a7, .Ltdm_revoke
    s32i    a10, a11, 0
    movi    a11, g_s3_tdm_observed_ms
    s32i    a5, a11, 0
    j       2f
.Ltdm_revoke:
    call8   s3_coex_yield_bt
    j       .Ltdm_return
2:  sub     a12, a10, a12
    bgeui   a3, 2, 3f
    mov     a14, a5
3:  movi    a11, g_s3_tdm_irq_ms
    l32i    a10, a11, 0
    s32i    a14, a11, 0
    sub     a10, a14, a10                   /* separation of successive samples */
    l32i    a11, a2, 0
    movi    a14, 0
    s32i    a14, a2, 0
    bnez    a4, .Ltdm_irq_same
    movi    a14, g_s3_hci_conn_valid
    l32i    a14, a14, 0
    beqz    a14, .Ltdm_irq_same
    movi    a14, g_xt_irq_event
    l32i    a14, a14, 0
    beqz    a14, .Ltdm_raw_irq
    /* A complete hardware event is stronger than adjacent raw IRQs.
     * The END may include RX and follow several IRQs in one poll.
     * Timestamp the original FINETGT, never the END. A skipped link
     * interval is NOT added to the budget. The ROM start and TX gates
     * also check this same timestamp in us, including the 7.5ms case. */
    movi    a12, g_s3_conn_intv_ms
    l32i    a12, a12, 0
    neg     a14, a14
    bne     a14, a12, .Ltdm_irq_same
    bgeu    a3, a12, .Ltdm_irq_same
    movi    a10, 0x60035000
    memw
    l32i    a10, a10, 0
    movi    a11, g_xt_irq_rwble_us
    l32i    a11, a11, 0
    sub     a10, a10, a11
    movi    a11, 1000
    mull    a14, a12, a11
    bgeu    a10, a14, .Ltdm_irq_same
    mov     a14, a5
6:  bltu    a10, a11, 7f
    sub     a10, a10, a11
    addi    a14, a14, -1
    j       6b
7:  movi    a11, g_s3_tdm_irq_ms
    s32i    a14, a11, 0
    movi    a11, 8192
    add     a12, a12, a11
    neg     a12, a12
    j       4f
.Ltdm_raw_irq:
    bgeui   a3, 2, .Ltdm_irq_same
    bnei    a12, 1, .Ltdm_irq_same
    movi    a12, g_s3_conn_intv_ms
    l32i    a12, a12, 0
    /* Negative magnitude holds period[11:0] and a saturating
     * count of extra anchors after the second. One reset clears both. */
    abs     a14, a11
    extui   a14, a14, 0, 12
    bne     a14, a12, 4f
    sub     a10, a10, a12
    bgeui   a10, 2, 4f                      /* allow floor/ceil of 1.25ms units */
    neg     a12, a12
    bgez    a11, 4f                         /* second matching event */
    movi    a10, 4096
    sub     a12, a12, a10                  /* third */
    neg     a11, a11
    bltu    a11, a10, 4f
    sub     a12, a12, a10                  /* fourth or later */
4:  s32i    a12, a2, 0
.Ltdm_irq_same:
    /* ET may advance before its interrupt. Stop even during the RX
     * tail. READY alone is not evidence that the slot has started. */
    bnez    a7, .Ltdm_check_hold
    movi    a8, g_s3_tdm_p0_grace
    l32i    a8, a8, 0
    bnez    a8, 2f
    l32i    a8, a2, 0
    beqz    a8, .Ltdm_revoke               /* slow poll or HCI update */
2:  movi    a8, g_s3_hci_conn_valid
    l32i    a8, a8, 0
    bnez    a8, 1f
    movi    a8, g_s3_ble_adv_active
    l32i    a8, a8, 0
    beqz    a8, .Ltdm_check_hold
1:  S3_COEX_CHECK_LIVE .Ltdm_revoke
    movi    a8, g_s3_coex_last_us
    l32i    a9, a8, 0
    sub     a9, a5, a9
.Ltdm_check_hold:
    /* TIMER0 may expire before the next millisecond, also while
     * draining for LLCP. Do this before loading PLCP0 into a11:a12. */
    bnez    a7, 1f
    movi    a10, g_s3_tdm_p0_len
    l32i    a10, a10, 0
    bnei    a10, 1, 1f
    movi    a10, g_s3_tdm_p0_grace
    l32i    a10, a10, 0
    bnez    a10, 1f
    mov     a3, a9
    call8   _s3_short_age
    mov     a9, a3
    bltz    a10, .Ltdm_short_expired
1:  beqz    a4, .Ltdm_llcp_none
    movi    a10, 0
    s32i    a10, a2, 0
    beqz    a7, .Ltdm_llcp_p0
    movi    a10, g_s3_coex_et_wait_ms
    movi    a12, 0
    s32i    a12, a10, 0
    j       .Ltdm_done
.Ltdm_llcp_p0:
    movi    a11, 0x60033D08                 /* S3_WMAC_TXQ0_PLCP0: check Wi-Fi TX in-flight */
    memw
    l32i    a12, a11, 0
    movi    a14, 0xC0000000
    bnone   a12, a14, .Ltdm_enter_bt
    /* LLCP cannot extend the current grant plus its original drain. */
    movi    a10, g_s3_tdm_p0_len
    l32i    a10, a10, 0
    movi    a13, g_s3_tdm_p0_grace
    l32i    a13, a13, 0
    add     a13, a13, a10
    bgeu    a9, a13, .Ltdm_p0_txq_ab
    /* Bounded 2ms TXQ0 busy wait so an in-flight Wi-Fi frame finishes cleanly */
    movi    a10, g_s3_llcp_txq_wait_ms
    l32i    a13, a10, 0
    bnez    a13, .Ltdm_llcp_txq_chk
    mov     a13, a5
    bnez    a13, 1f
    movi    a13, 1
1:  s32i    a13, a10, 0
    movi    a10, g_s3_coex_et_wait_ms
    movi    a12, 0
    s32i    a12, a10, 0
    j       .Ltdm_done
.Ltdm_llcp_txq_chk:
    sub     a14, a5, a13
    bgeui   a14, 2, .Ltdm_p0_txq_ab
    movi    a10, g_s3_coex_et_wait_ms
    movi    a12, 0
    s32i    a12, a10, 0
    j       .Ltdm_done
.Ltdm_llcp_none:
    movi    a10, g_s3_llcp_txq_wait_ms
    movi    a12, 0
    s32i    a12, a10, 0

.Ltdm_chk_boost:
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

    /* A boost expiring mid-grant must not extend the ROM timer's budget. */
    movi    a10, g_s3_tdm_p0_len
    l32i    a10, a10, 0
    bgeu    a9, a10, .Ltdm_p0_exp
    movi    a10, g_s3_coex_et_wait_ms
    movi    a12, 0
    s32i    a12, a10, 0
    j       .Ltdm_p0_service
.Ltdm_p0_exp:
    movi    a11, 0x60033D08                 /* S3_WMAC_TXQ0_PLCP0: check Wi-Fi TX in-flight */
    memw
    l32i    a12, a11, 0
    movi    a14, 0xC0000000
    bnone   a12, a14, .Ltdm_enter_bt
    movi    a14, g_s3_tdm_p0_grace
    l32i    a14, a14, 0
    /* The next millisecond tick can be just 1us after START0.
     * Drain an already armed short frame until the original timer
     * expires. No service, rearm or new TX here. A stalled microsecond
     * clock cannot keep the grant past a second millisecond tick. */
    bnez    a14, 1f
    bnei    a10, 1, 1f
    beqi    a9, 1, .Ltdm_done               /* TIMER0 checked above */
    j       .Ltdm_p0_txq_ab
1:
    add     a14, a14, a10
    bgeu    a9, a14, .Ltdm_p0_txq_ab
    movi    a10, g_s3_coex_et_wait_ms
    movi    a12, 0
    s32i    a12, a10, 0
    j       .Ltdm_done
.Ltdm_short_expired:
    movi    a11, 0x60033D08
    memw
    l32i    a12, a11, 0
    movi    a14, 0xC0000000
    bnone   a12, a14, .Ltdm_enter_bt
.Ltdm_p0_txq_ab:
    S3_COEX_ABORT_TX
    movi    a2, 1
    j       .Ltdm_release
.Ltdm_enter_bt:
    movi    a2, 0
.Ltdm_release:
    /* Returning the radio does not retune the PLL. Never extend the
     * Wi-Fi mute past the TX deadline just because BLE needs the RF. */
    call8   s3_osi_int_disable
    movi    a8, s3_wifi_short_done
    beqz    a8, 1f
    mov     a10, a2
    callx8  a8
1:  /* Drop TX permission before canceling the timer. */
    movi    a4, g_s3_llcp_txq_wait_ms
    movi    a9, 0
    s32i    a9, a4, 0
    movi    a4, g_s3_coex_et_wait_ms
    s32i    a9, a4, 0
    movi    a4, g_s3_coex_skip_pend
    s32i    a9, a4, 0
    movi    a8, g_s3_coex_last_us
    s32i    a5, a8, 0
    movi    a7, 1
    s32i    a7, a6, 0
    /* Latch last TDM switch timestamp/info while RWBLE IRQs are still advancing */
    movi    a8, g_xt_irq_rwble
    l32i    a9, a8, 0
    movi    a8, g_s3_coex_sw_irq
    l32i    a10, a8, 0
    beq     a9, a10, 6f
    s32i    a9, a8, 0
    movi    a8, g_s3_coex_sw_ms
    s32i    a5, a8, 0
    movi    a8, g_s3_coex_et_forced
    l32i    a9, a8, 0
    slli    a9, a9, 16
    movi    a8, g_s3_coex_et_skips
    l32i    a10, a8, 0
    extui   a10, a10, 0, 8
    slli    a10, a10, 8
    or      a9, a9, a10
    or      a9, a9, a7
    movi    a8, g_s3_coex_sw_info
    s32i    a9, a8, 0
6:
    call8   _s3_coex_cancel
    call8   s3_osi_int_restore
    j       .Ltdm_done

.Ltdm_in_bt:
    /* Currently in Phase 1 (BLE). Register map from here: a2 = candidate grant ms,
     * a3 = interval then TX grace ms, a4 = PTI, a5 = now_ms, a6 = &phase, a7 = phase, a9 = elapsed.
     * a8..a15 are clobbered by every call8/callx8. */
    bnez    a13, .Ltdm_bt_boost

    /* (1) Wi-Fi up but idle or asleep at the AP (PM=1): there is nothing to receive, so do
     * not deafen BLE. Let one Wi-Fi phase through every 300ms for deferred TX/beacons. */
    movi    a8, mc_wifi_rt_is_awake
    beqz    a8, .Ltdm_bt_awake
    callx8  a8
    bnez    a10, .Ltdm_bt_awake
    movi    a10, g_s3_wifi_ch_pend
    beqz    a10, 2f
    l32i    a10, a10, 0
    bnez    a10, .Ltdm_bt_awake             /* channel switch pending -> needs Phase 0 */
2:  movi    a10, g_s3_tdm_sleep_ms
    l32i    a11, a10, 0
    bnez    a11, 3f
    mov     a11, a5
    bnez    a11, 4f
    movi    a11, 1
4:  s32i    a11, a10, 0
    j       .Ltdm_bt_stay
3:  sub     a12, a5, a11
    movi    a11, 300
    bltu    a12, a11, .Ltdm_bt_stay
    movi    a11, 0
    s32i    a11, a10, 0
    j       .Ltdm_bt_decide
.Ltdm_bt_awake:
    movi    a10, g_s3_tdm_sleep_ms
    movi    a11, 0
    s32i    a11, a10, 0
.Ltdm_bt_decide:
    mov     a10, a5
    call8   _s3_coex_request
    mov     a4, a10
    movi    a8, g_s3_coex_last_us
    l32i    a8, a8, 0
    sub     a9, a5, a8                      /* a9 = elapsed (recomputed after the call) */

    /* (2) Schedule Wi-Fi after a BLE event. Muting the next connection
     * event can trigger repeated channel map changes and LLCP holds. */
    movi    a10, g_s3_hci_conn_valid
    l32i    a10, a10, 0
    beqz    a10, .Ltdm_bt_advertising
    movi    a10, g_s3_conn_intv_ms
    beqz    a10, .Ltdm_bt_fixed
    l32i    a3, a10, 0
    /* Shorter margins require a working ROM timer and consecutive
     * on-time IRQs. Fall back immediately on a missed poll or RF fault. */
    movi    a12, g_s3_tdm_cadence
    l32i    a12, a12, 0
    neg     a12, a12
    bltz    a12, .Ltdm_unlocked
    extui   a10, a12, 0, 12
    bne     a10, a3, .Ltdm_unlocked
    bltui   a3, 7, .Ltdm_unlocked
    movi    a10, g_s3_coex_grants
    l32i    a10, a10, 12
    bnez    a10, .Ltdm_unlocked
    srli    a12, a12, 12
    bgeui   a12, 2, .Ltdm_link
    bltui   a3, 10, .Ltdm_short_wait
    movi    a12, 1
    j       .Ltdm_link
.Ltdm_unlocked:
    bltui   a3, 7, .Ltdm_bt_fixed
    /* Long links must not use a raw FINETGT, RX or SKIP as END. */
    movi    a10, g_xt_irq_event
    l32i    a10, a10, 0
    bnez    a10, .Ltdm_bt_stay
    movi    a10, 25
    bgeu    a3, a10, .Ltdm_conservative
.Ltdm_short_wait:
    /* A live event-tagged controller may skip connection intervals.
     * Silence between them must not create a blind 28ms reservation. */
    movi    a10, g_xt_irq_event
    l32i    a10, a10, 0
    bnez    a10, .Ltdm_bt_stay
    /* A long BLE dwell does not make an unsynchronised link safe.
     * Measure the fallback timeout from its latest observed IRQ. */
    movi    a10, g_s3_tdm_irq_ms
    l32i    a10, a10, 0
    sub     a10, a5, a10
    add     a11, a3, a3
    addi    a11, a11, 8
    bltu    a10, a11, .Ltdm_bt_stay
    j       .Ltdm_bt_fixed
.Ltdm_conservative:
    movi    a12, 0
.Ltdm_link:
    bltui   a9, 2, .Ltdm_bt_stay
    movi    a10, g_s3_tdm_irq_ms
    l32i    a10, a10, 0
    sub     a2, a5, a10                     /* conservative IRQ age, modulo 2^32 */
    bgeu    a2, a3, .Ltdm_bt_sync_wait
    sub     a11, a3, a2                     /* room until the original anchor */
    bltu    a2, a9, .Ltdm_first_slot
    /* A 28/36ms cap need not waste the rest of a long link. Re-sample
     * BLE for at least 2ms and recheck the original (never shifted)
     * deadline and live table on each additional window. */
    bltui   a12, 2, .Ltdm_bt_sync_wait
    movi    a10, 30
    bltu    a2, a10, .Ltdm_bt_stay
    bltui   a11, 10, .Ltdm_bt_stay
.Ltdm_first_slot:
    bltui   a12, 2, .Ltdm_normal_slot
    /* Reserve 5ms for an early event and a tick for quantisation. */
    addi    a11, a11, -6
    bgez    a11, 3f
    /* The 7ms floor loses half a millisecond. At ages 2 or 3 only the
     * precise timestamp can distinguish a late slot from no room. */
    bnei    a3, 7, .Ltdm_bt_stay
    addi    a11, a11, 2
    bltz    a11, .Ltdm_bt_stay
    j       4f
3:  bgeui   a11, 2, 1f
4:  call8   _s3_short_plan
    beqz    a10, .Ltdm_bt_stay
    mov     a2, a10                          /* keep proposed us across call8 */
    movi    a11, 0                           /* planning only */
    movi    a8, s3_wifi_short_pending
    beqz    a8, .Ltdm_bt_stay
    callx8  a8
    beqz    a10, .Ltdm_bt_stay
    movi    a8, mc_wifi_rt_short_defer
    beqz    a8, 2f
    mov     a10, a5
    callx8  a8
    bnez    a10, .Ltdm_bt_stay
2:  movi    a3, 0
    j       .Ltdm_bt_check_slot
1:
.Ltdm_tagged_grant:
    movi    a3, 0
    mov     a2, a11
    movi    a12, 36
    bgeu    a12, a2, .Ltdm_bt_check_slot
    mov     a2, a12
    /* If the 2ms handback would obscure a predicted AP beacon,
     * move it eight ticks earlier. At least 43ms are available, so
     * the 28+2 split still allows a second grant before the guard. */
    movi    a8, mc_wifi_rt_coex_hint
    beqz    a8, .Ltdm_bt_check_slot
    addi    a10, a5, 36
    movi    a11, 5
    callx8  a8
    movi    a11, WIFI_PTI_BEACON
    bne     a10, a11, .Ltdm_bt_check_slot
    movi    a2, 28
    j       .Ltdm_bt_check_slot
.Ltdm_normal_slot:
    beqz    a12, .Ltdm_base_margin
    /* At a verified cadence, leave 6ms after a 1ms drain. Otherwise
     * reserve 12ms as before. Ordinary traffic can fit a full 1M frame
     * in 14ms. Give a predicted beacon, scan or queue a longer RX slot. */
    bnei    a4, WIFI_PTI_DATA, .Ltdm_sync_urgent
    movi    a12, 29
    bgeu    a11, a12, .Ltdm_base_margin
    movi    a12, 14
    j       .Ltdm_sync_budget
.Ltdm_sync_urgent:
    movi    a12, 36
.Ltdm_sync_budget:
    addi    a11, a11, -7
    blti    a11, 2, .Ltdm_bt_stay
    min     a2, a11, a12
    movi    a3, 1
    j       .Ltdm_bt_check_slot
.Ltdm_base_margin:
    addi    a11, a11, -15
    bltz    a11, .Ltdm_bt_stay
    movi    a12, 28
    beqi    a4, WIFI_PTI_DATA, 4f
    movi    a12, 36                         /* only after a recent IRQ */
4:  bge     a12, a11, 5f
    mov     a11, a12
5:  mov     a2, a11
    movi    a3, 3
    /* On a narrow link, reserve 1ms for final drain instead of 3ms.
     * Spend the difference on RX or a bounded operation. This also covers
     * an idle queue at TBTT. The total deadline is unchanged at >=12ms
     * before the next anchor. Never use drain again for early TX. */
    bgeui   a2, 10, .Ltdm_bt_check_slot
    addi    a2, a2, 2
    movi    a3, 1
.Ltdm_bt_check_slot:
    call8   s3_osi_int_disable
    call8   _s3_et_is_active
    bnez    a10, .Ltdm_et_defer             /* event still running: try again next poll */
    movi    a14, 0
    j       .Ltdm_enter_p0
.Ltdm_bt_sync_wait:
    /* There need not be an IRQ on each candidate (peripheral latency).
     * Use the real FINETGT modulo the exact period, never advance it
     * from a software tick. Do not enter the raw timeout fallback. */
    bltui   a12, 2, .Ltdm_bt_known_raw
    movi    a10, g_xt_irq_event
    l32i    a10, a10, 0
    bgez    a10, .Ltdm_bt_known_raw
    addi    a10, a3, 1
    slli    a10, a10, 3
    bgeu    a2, a10, .Ltdm_expire_tag
    movi    a10, 0x60035000
    memw
    l32i    a10, a10, 0
    call8   _s3_coex_left_us
    /* A whole-ms timer, revalidated against START0 before enable.
     * Saturate at the existing 36ms cap. No division in the poll. */
    movi    a11, 0
    movi    a12, 1000
    movi    a13, 37
1:  bltu    a10, a12, 2f
    sub     a10, a10, a12
    addi    a11, a11, 1
    bltu    a11, a13, 1b
2:  bltui   a11, 2, .Ltdm_bt_stay
    j       .Ltdm_tagged_grant
.Ltdm_expire_tag:
    movi    a10, g_s3_tdm_cadence
    movi    a11, 0
    s32i    a11, a10, 0
    j       .Ltdm_bt_stay
.Ltdm_bt_known_raw:
    /* An isolated missing IRQ must not make us mute the following event.
     * After a known IRQ wait two intervals plus 8ms before giving up sync.
     * With no IRQ history use the normal BLE dwell timeout. */
    bnez    a12, .Ltdm_bt_known_anchor      /* includes a wrapped IRQ counter */
    movi    a10, g_s3_tdm_irq_seen
    l32i    a10, a10, 0
    beqz    a10, .Ltdm_bt_no_anchor
.Ltdm_bt_known_anchor:
    add     a10, a3, a3
    addi    a10, a10, 8
    bltu    a2, a10, .Ltdm_bt_stay
    movi    a10, g_s3_tdm_cadence
    movi    a11, 0
    s32i    a11, a10, 0
    movi    a10, 25
    bltu    a3, a10, .Ltdm_short_wait
.Ltdm_bt_no_anchor:
    addi    a10, a3, 8
    movi    a11, 39
    bgeu    a10, a11, 6f
    mov     a10, a11
6:  bltu    a9, a10, .Ltdm_bt_stay
    addi    a11, a3, -15
    movi    a10, 28
    bgeu    a10, a11, 7f
    mov     a11, a10
7:  mov     a2, a11
    movi    a3, 3
    j       .Ltdm_bt_exp
.Ltdm_bt_advertising:
    /* No connection anchor. Reduce advertising dwell for a predicted
     * beacon or active Wi-Fi demand. Every path still checks ET and LLCP. */
    beqi    a4, WIFI_PTI_DATA, .Ltdm_bt_fixed
    movi    a10, 25
    movi    a11, WIFI_PTI_BEACON
    bne     a4, a11, .Ltdm_bt_dwell
    movi    a10, 15
    j       .Ltdm_bt_dwell
.Ltdm_bt_fixed:
    movi    a10, 39
.Ltdm_bt_dwell:
    bltu    a9, a10, .Ltdm_bt_stay
    movi    a2, 28
    movi    a3, 8
    j       .Ltdm_bt_exp
.Ltdm_bt_boost:
    /* GATT discovery boost: 160ms Phase 1 / 25ms Phase 0 */
    movi    a10, 160
    bltu    a9, a10, .Ltdm_bt_stay
    movi    a4, WIFI_PTI_DATA
    movi    a10, g_s3_hci_conn_valid
    l32i    a10, a10, 0
    beqz    a10, .Ltdm_boost_fixed
    movi    a10, g_s3_conn_intv_ms
    l32i    a10, a10, 0
    bltui   a10, 7, .Ltdm_boost_fixed
    movi    a11, g_xt_irq_event
    l32i    a11, a11, 0
    bnez    a11, .Ltdm_bt_decide
    /* GATT can delay a grant, but must not carry a fixed 25ms
     * request over an observed anchor. Keep the 6+1ms reserve. */
    movi    a11, g_s3_tdm_irq_ms
    l32i    a11, a11, 0
    sub     a11, a5, a11
    add     a12, a10, a10
    addi    a12, a12, 8
    bgeu    a11, a12, .Ltdm_boost_fixed
    bgeu    a11, a10, .Ltdm_bt_stay
    sub     a10, a10, a11
    addi    a10, a10, -7
    blti    a10, 2, .Ltdm_bt_stay
    movi    a2, 25
    min     a2, a2, a10
    movi    a3, 1
    j       .Ltdm_bt_check_slot
.Ltdm_boost_fixed:
    movi    a2, 25
    movi    a3, 8
    j       .Ltdm_bt_exp
.Ltdm_bt_stay:
    movi    a8, g_s3_coex_et_wait_ms
    movi    a9, 0
    s32i    a9, a8, 0
    j       .Ltdm_done
.Ltdm_bt_exp:
    /* A long poll gap limits the normal grant, but must never count
     * as evidence that BLE stopped. This applies to every unsynced
     * fallback, including discovery, and survives clock rollover. */
    movi    a10, g_s3_tdm_observed_ms
    l32i    a10, a10, 0
    movi    a11, g_s3_tdm_irq_ms
    l32i    a11, a11, 0
    beq     a10, a11, 4f
    movi    a11, g_s3_hci_conn_valid
    l32i    a11, a11, 0
    beqz    a11, 4f
    movi    a11, g_s3_conn_intv_ms
    beqz    a11, 4f
    l32i    a11, a11, 0
    bltui   a11, 7, 4f
    sub     a10, a5, a10
    add     a11, a11, a11
    addi    a11, a11, 8
    bltu    a10, a11, .Ltdm_bt_stay
4:
    /* Defer Phase 1 -> Phase 0 up to +8ms if an RWBLE ET slot is READY/STARTED/UNDER_PROCESS
     * or HW RFPLL auto-hop is busy using a dedicated wait timer (g_s3_coex_et_wait_ms), so even
     * after a long LLCP hold release/expiry (elapsed >> 39ms) we NEVER bypass _s3_et_is_active()! */
    call8   s3_osi_int_disable
    call8   _s3_et_is_active
    movi    a14, 0
    beqz    a10, .Ltdm_enter_p0
    movi    a8, g_s3_coex_et_wait_ms
    l32i    a9, a8, 0
    bnez    a9, .Ltdm_bt_et_chk
    mov     a9, a5
    bnez    a9, .Ltdm_bt_et_st
    movi    a9, 1
.Ltdm_bt_et_st:
    s32i    a9, a8, 0
.Ltdm_et_defer:
    call8   s3_osi_int_restore
    j       .Ltdm_done
.Ltdm_bt_et_chk:
    sub     a11, a5, a9
    blti    a11, 8, .Ltdm_et_defer
    /* Keep checking until idle. A stale READY slot can hold the Wi-Fi
     * window for at most 250ms, but a STARTED/UNDER_PROCESS slot belongs
     * to the controller until completion or _s3_wedge_check recovery. */
    movi    a12, 250
    bgeu    a11, a12, .Ltdm_bt_force
    movi    a8, g_s3_coex_skip_pend
    l32i    a9, a8, 0
    bnez    a9, .Ltdm_et_defer
    movi    a9, 1
    s32i    a9, a8, 0
    movi    a8, g_s3_coex_et_skips
    l32i    a9, a8, 0
    addi    a9, a9, 1
    s32i    a9, a8, 0
    j       .Ltdm_et_defer
.Ltdm_bt_force:
    movi    a8, g_s3_hci_conn_valid
    l32i    a9, a8, 0
    bnez    a9, 1f
    movi    a8, g_s3_ble_adv_active
    l32i    a9, a8, 0
    beqz    a9, 2f
1:  S3_COEX_CHECK_LIVE .Ltdm_et_defer
2:
    movi    a14, 1
.Ltdm_enter_p0:
    mov     a7, a14                           /* preserve forced READY flag across hal_millis */
    /* The IRQ mask was released after the initial LLCP snapshot. An ISR
     * could arm a hold or deliver another event before we took it again.
     * Revalidate under the same mask as the PTI/PHY writes. */
    movi    a8, g_s3_coex_llcp_hold_ms
    l32i    a9, a8, 0
    bnez    a9, .Ltdm_et_defer
    call8   hal_millis
    mov     a14, a7
    bne     a10, a5, .Ltdm_et_defer         /* poll stalled during network callback */
    movi    a8, g_xt_irq_rwble
    l32i    a9, a8, 0
    movi    a8, g_s3_tdm_irq_seen
    l32i    a10, a8, 0
    bne     a9, a10, .Ltdm_et_defer
    /* A stale READY slot may time out. An active frequency change cannot
     * be preempted, even after 250ms or with both BLE tasks inactive. */
    movi    a8, 0x6000E168
    memw
    l32i    a9, a8, 0
    bltz    a9, .Ltdm_et_defer
    beqz    a14, .Ltdm_commit_p0
    movi    a8, g_s3_coex_et_forced
    l32i    a9, a8, 0
    addi    a9, a9, 1
    s32i    a9, a8, 0
.Ltdm_commit_p0:
    /* Ordinary grants use 2..36 ms. Preserve the 354..1000 us request
     * for TIMER0 only after the hardware and IRQ checks. */
    bltui   a2, 64, 9f
    movi    a8, g_s3_short_us
    s32i    a2, a8, 0
    movi    a2, 1
9:  /* A failed tune remains pending. Retry only on a fresh grant. */
    movi    a8, g_s3_wifi_ch_pend
    beqz    a8, 1f
    l32i    a9, a8, 0
    bnei    a9, 2, 1f
    movi    a9, 1
    s32i    a9, a8, 0
1:  movi    a8, g_s3_tdm_p0_len
    s32i    a2, a8, 0
    movi    a8, g_s3_tdm_p0_grace
    s32i    a3, a8, 0
    mov     a3, a4                           /* keep PTI across routing writes */
    /* Publish the new reservation atomically. Keep BLE enabled on accelerated grants. */
    movi    a8, g_s3_coex_et_wait_ms
    movi    a9, 0
    s32i    a9, a8, 0
    movi    a8, g_s3_coex_skip_pend
    s32i    a14, a8, 0                      /* only a forced grant may ignore stale READY */
    movi    a8, g_s3_coex_last_us
    s32i    a5, a8, 0
    movi    a7, 0
    s32i    a7, a6, 0
    /* Latch last TDM switch timestamp/info while RWBLE IRQs are still advancing */
    movi    a8, g_xt_irq_rwble
    l32i    a9, a8, 0
    movi    a8, g_s3_coex_sw_irq
    l32i    a10, a8, 0
    beq     a9, a10, 7f
    s32i    a9, a8, 0
    movi    a8, g_s3_coex_sw_ms
    s32i    a5, a8, 0
    movi    a8, g_s3_coex_et_forced
    l32i    a9, a8, 0
    slli    a9, a9, 16
    movi    a8, g_s3_coex_et_skips
    l32i    a10, a8, 0
    extui   a10, a10, 0, 8
    slli    a10, a10, 8
    or      a9, a9, a10
    or      a9, a9, a7
    movi    a8, g_s3_coex_sw_info
    s32i    a9, a8, 0
7:
    /* First grant after start/flash establishes PTI even when the AP
     * is still being scanned. Later grants change TIMER0 only. */
    call8   _s3_coex_link_rx
    mov     a10, a2
    mov     a11, a3
    call8   _s3_coex_grant
    movi    a8, g_s3_tdm_p0_grace
    l32i    a8, a8, 0
    bnez    a8, 1f
    movi    a8, 0x600350A8
    memw
    l32i    a8, a8, 0
    bltz    a8, 1f
    call8   s3_osi_int_restore
    j       .Ltdm_revoke
1:  call8   s3_osi_int_restore
    /* Never service an accelerated grant whose timer failed to arm. */
    movi    a8, g_s3_tdm_p0_grace
    l32i    a8, a8, 0
    bnez    a8, .Ltdm_p0_service
    movi    a8, g_s3_coex_grants
    l32i    a8, a8, 12
    bnez    a8, .Ltdm_revoke

.Ltdm_p0_service:
    /* Observe completion before any channel change or W1C. A queued
     * reply that has a valid ACK can release DMA within a long grant.
     * Never add work to the time-critical first tick. */
    movi    a8, g_s3_coex_last_us
    l32i    a8, a8, 0
    beq     a5, a8, 5f
    movi    a8, s3_wifi_short_done
    beqz    a8, 5f
    call8   s3_osi_int_disable
    movi    a10, 2
    movi    a8, s3_wifi_short_done
    callx8  a8
    call8   s3_osi_int_restore
5:
    /* RF-2 + RF-3: Inside the Wi-Fi reservation, apply any deferred
     * Wi-Fi channel switch FIRST, then flush any deferred Wi-Fi TX frame! */
    movi    a4, g_s3_wifi_ch_pend
    beqz    a4, 3f
    l32i    a5, a4, 0
    beqz    a5, 3f
    movi    a8, hal_wifi_set_channel
    beqz    a8, 3f
    movi    a10, 1
    movi    a9, g_s3_wifi_ch
    beqz    a9, 4f
    l32i    a5, a9, 0
    beqz    a5, 4f
    mov     a10, a5
4:  callx8  a8
    l32i    a5, a4, 0
    bnez    a5, .Ltdm_done                   /* still waiting for RFPLL time or TXQ0 */
3:  movi    a8, s3_wifi_flush_pending_tx
    beqz    a8, .Ltdm_done
    callx8  a8
    j       .Ltdm_done

.Ltdm_bt_only:
    movi    a4, g_s3_tdm_cadence
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a6, g_s3_coex_phase
    l32i    a7, a6, 0
    bnez    a7, .Ltdm_done
    call8   s3_osi_int_disable
    movi    a4, g_s3_coex_et_wait_ms
    movi    a9, 0
    s32i    a9, a4, 0
    movi    a7, 1
    s32i    a7, a6, 0
    call8   s3_coex_route_bt
    call8   s3_osi_int_restore

.Ltdm_done:
    call8   _s3_coex_idle_rx
.Ltdm_return:
    retw.n
    .size s3_ble_ctrl_poll, .-s3_ble_ctrl_poll

/* Only a real stop or preparation for a flash operation requires FORCE. */
    .section .text.s3_coex_force_bt, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_force_bt
    .type s3_coex_force_bt, @function
s3_coex_force_bt:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, 9f
    movi    a3, 1
    j       .Lyield_mode
    .size s3_coex_force_bt, .-s3_coex_force_bt

    .align 4
    .globl s3_coex_yield_bt
    .type s3_coex_yield_bt, @function
s3_coex_yield_bt:
    entry   sp, 32
    movi    a3, 0
.Lyield_mode:
    movi    a4, g_s3_coex_phase
    l32i    a5, a4, 0
    beqz    a5, 3f
    beqz    a3, 9f
    movi    a4, g_s3_coex_shared
    l32i    a5, a4, 0
    beqz    a5, 9f
    call8   s3_osi_int_disable
    j       .Lyield_full
3:
    call8   s3_osi_int_disable
    call8   hal_millis
    mov     a5, a10
    movi    a11, 0x60033D08                 /* S3_WMAC_TXQ0_PLCP0 */
    memw
    l32i    a12, a11, 0
    movi    a14, 0xC0000000
    movi    a10, 0
    bnone   a12, a14, 1f
    S3_COEX_ABORT_TX
    movi    a10, 1
1:  movi    a8, s3_wifi_short_done
    beqz    a8, 2f
    callx8  a8
2:  movi    a4, g_s3_coex_last_us;     s32i a5, a4, 0
    movi    a6, 0
    movi    a4, g_s3_tdm_cadence;      s32i a6, a4, 0
    movi    a4, g_s3_coex_et_wait_ms;  s32i a6, a4, 0
    movi    a4, g_s3_llcp_txq_wait_ms; s32i a6, a4, 0
    movi    a4, g_s3_coex_skip_pend;   s32i a6, a4, 0
    movi    a4, g_s3_coex_phase
    movi    a6, 1
    s32i    a6, a4, 0
    beqz    a3, .Lyield_timer
.Lyield_full:
    call8   s3_coex_route_bt
    j       8f
.Lyield_timer:
    call8   _s3_coex_cancel
8:  call8   s3_osi_int_restore
9:  retw.n
    .size s3_coex_yield_bt, .-s3_coex_yield_bt

    .align 4
    .type _s3_coex_cancel, @function
_s3_coex_cancel:
    entry   sp, 32
    movi    a8, g_s3_coex_grants
    l32i    a8, a8, 12
    bnez    a8, 1f
    movi    a8, ROM_S3_COEX_TIMER_DISABLE
    movi    a10, 0
    callx8  a8
    memw
1:  call8   _s3_et_stuck
    beqz    a10, 2f
    call8   _s3_rx_park
2:  retw.n
    .size _s3_coex_cancel, .-_s3_coex_cancel

    .align 4
    .type _s3_rx_park, @function
_s3_rx_park:
    entry   sp, 16
    movi    a8, 0x6002600C
    l32i    a9, a8, 0
    bbci    a9, 1, 1f
    movi    a10, -3
    and     a9, a9, a10
    s32i    a9, a8, 0
    memw
1:  retw.n
    .size _s3_rx_park, .-_s3_rx_park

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
