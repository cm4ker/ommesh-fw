/* Exercise both ownership paths. The actual CCMP encoder is in test_wifi.
 * This standalone guest injects its output format and TX status registers. */
extern i32 s3_wifi_tx_pair(const u8 *, u32);
extern u32 g_s3_tx_pend_head, g_s3_tx_pend_len[24];
extern u32 s3_wifi_short_pending(u32, u32 *);
extern i32 hal_wifi_tx_wait_ack(u32);

static void test_pair_status(void) {
    static u8 pair[1616];
    s3_coex_force_bt();
    g_s3_ble_running=g_s3_wifi_up=g_s3_coex_phase=g_s3_hci_conn_valid=1;
    g_s3_conn_intv_ms=7;
    TXQ0=0;
    CHECK(!g_s3_tx_pend_cnt,"start pair tests idle");
    pair[0]=pair[752]=8;
    pair[1]=0x45;
    pair[753]=0x41;
    pair[774]=1;
    pair[743]=0xad;
    pair[1603]=0x72;
    hal_wifi_set_tx_rate(0);
    for(u32 step=0;step<4;step++) {
        g_s3_tx_pend_head=g_s3_tx_pend_tail=23;
        CHECK_EQ(s3_wifi_tx_pair(pair,1596),0,"pair crossing ring boundary");
        CHECK_EQ(g_s3_tx_pend_head,1,"reserve wrapped cell zero");
        CHECK_EQ(hal_wifi_tx_raw(frame,812),0,"single-cell successor");
        CHECK_EQ(g_s3_tx_pend_head,2,"one free FCS word");
        g_s3_coex_phase=0;
        g_s3_tdm_p0_len=step<2?1:20;
        g_s3_short_us=1000;
        /* Model the pinned DMA seen by stop after the final PLCP write. */
        g_s3_tx_pend_len[23]|=0xc0000000u;
        TXQ0=step&1?TX_BUSY:0;
        REG(0x60033CB0u)=1;
        s3_ble_ctrl_stop();
        CHECK(!(TXQ0&TX_BUSY) && !g_s3_ble_running,"stop disarms TX before retune");
        CHECK_EQ(g_s3_tx_pend_cnt,2,"pair still owns both cells");
        if(step&1) {
            s3_wifi_flush_pending_tx();
            CHECK_EQ(PLCP1&4095,748,"retry first part");
            CHECK_EQ(g_s3_tx_buf[743],0xad,"wrapped first payload");
            CHECK_EQ(g_s3_tx_buf[1],0x4d,"same part marked Retry");
            TXQ0=0;
            REG(0x60033CB0u)=1;
            s3_wifi_flush_pending_tx();
        }
        for(u32 n=0;n<6;n++) {
            s3_wifi_flush_pending_tx();
            CHECK_EQ(PLCP1&4095,856,"only send second after completion");
            CHECK_EQ(g_s3_tx_buf[851],0x72,"last byte of second");
            CHECK_EQ(g_s3_tx_buf[1],n?0x49:0x41,"second has independent retries");
            TXQ0=0;
            REG(0x60033CB0u)=n!=0;
            REG(0x60033CA8u)=n==1?1:n==2?65536:0;
            REG(0x60034320u)=n==3?5u<<12:n==4?15u<<12:0;
            s3_wifi_flush_pending_tx();
            CHECK_EQ(g_s3_tx_pend_cnt,n==5?1:2,"require explicit completion, no collision, timeout or PMD error");
        }
        CHECK_EQ(g_s3_tx_pend_tail,1,"pair retired together");
        s3_wifi_flush_pending_tx();
        CHECK_EQ(PLCP1&4095,816,"successor can run");
        CHECK(!g_s3_tx_pend_cnt,"drained at stop");
        TXQ0=0;
        g_s3_ble_running=g_s3_coex_phase=1;
    }
    t_pass("S3 paired DMA wrap, full-tick and ordinary stop, completion status and retries");

    /* Pre-existing ineligible MPDU at a link change must not pin all
     * later traffic forever. Include a wrapping COEX clock. */
    g_s3_tx_pend_head=g_s3_tx_pend_tail=23;
    CHECK_EQ(hal_wifi_tx_raw(frame,1556),0,"old MPDU");
    CHECK_EQ(hal_wifi_tx_raw(frame,64),0,"following MPDU");
    CLOCK=0xffff0000u;
    CHECK(!s3_wifi_short_pending(375,0),"no applicable data rate");
    CLOCK+=499999;
    CHECK(!s3_wifi_short_pending(375,0) && g_s3_tx_pend_cnt==2,"no early expiry");
    CLOCK++;
    CHECK(!s3_wifi_short_pending(375,0) && g_s3_tx_pend_cnt==1,"expire only the old head");
    CHECK_EQ(g_s3_tx_pend_tail,1,"release both cells on expiry");
    g_s3_ble_running=g_s3_coex_phase=0;
    s3_wifi_flush_pending_tx();
    CHECK_EQ(PLCP1&4095,68,"send after expiry");
    TXQ0=0;
    g_esp_sim_flash_ptr=0;
    for(u32 bits=0;bits<128;bits++) {
        REG(0x60033CB0u)=bits&1;
        REG(0x60033CA8u)=((bits>>1)&1)|((bits&4)<<14);
        REG(0x60034320u)=(bits>>3)<<12;
        CHECK_EQ(hal_wifi_tx_wait_ack(0),bits==1,"raw TX status truth table");
    }
    g_esp_sim_flash_ptr=1;
    t_pass("S3 unlaunchable head timeout, counter wrap and 128 WMAC outcomes");
}
