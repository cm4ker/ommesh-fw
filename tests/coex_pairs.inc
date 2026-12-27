/* Exercise both ownership paths. The actual CCMP encoder is in test_wifi.
 * This standalone guest injects its output format and TX status registers. */
extern i32 s3_wifi_tx_pair(const u8 *, u32);
extern u32 s3_wifi_pair_needed(void);
extern u32 g_s3_tx_pend_head, g_s3_tx_pend_len[28];
extern u32 s3_wifi_short_pending(u32, u32 *);
extern void s3_wifi_short_done(u32);
extern i32 hal_wifi_tx_wait_ack(u32);

static void test_pair_status(void) {
    static u8 pair[1664];
    s3_coex_force_bt();
    g_s3_ble_running=g_s3_wifi_up=g_s3_coex_phase=g_s3_hci_conn_valid=1;
    g_s3_conn_intv_ms=7;
    TXQ0=0;
    CHECK(!g_s3_tx_pend_cnt,"start pair tests idle");
    pair[0]=pair[800]=8;
    pair[1]=0x45;
    pair[801]=0x41;
    pair[822]=1;
    pair[743]=0xad;
    pair[798]=0xe8; pair[799]=2;
    pair[1651]=0x72;
    hal_wifi_set_tx_rate(0);
    for(u32 step=0;step<4;step++) {
        g_s3_tx_pend_head=g_s3_tx_pend_tail=27;
        CHECK_EQ(s3_wifi_tx_pair(pair,1596),0,"pair crossing ring boundary");
        CHECK_EQ(g_s3_tx_pend_head,1,"reserve wrapped cell zero");
        CHECK_EQ(hal_wifi_tx_raw(frame,812),0,"single-cell successor");
        CHECK_EQ(g_s3_tx_pend_head,2,"one free FCS word");
        g_s3_coex_phase=0;
        g_s3_tdm_p0_len=step<2?1:20;
        g_s3_short_us=1000;
        /* Model the pinned DMA seen by stop after the final PLCP write. */
        g_s3_tx_pend_len[27]|=0xc0000000u;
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
        CHECK_EQ(REG(0x60033D04u),0x820000ffu|((REG(0x6003507Cu)&15u)<<12),"Wi-Fi alone uses WDEV CWmin");
        CHECK(!g_s3_tx_pend_cnt,"drained at stop");
        TXQ0=0;
        g_s3_ble_running=g_s3_coex_phase=1;
    }
    t_pass("S3 paired DMA wrap, full-tick and ordinary stop, completion status and retries");

    /* A 48M first part can encounter >40 consecutive busy handbacks.
     * Pin each launch explicitly, leaving the firmware to account for
     * retries, advance to the suffix, and retire the two cells. */
    pair[798]=0x18; pair[799]=3; /* 792 + 804 */
    for(u32 step=0;step<5;step++) {
        u32 limit=step==0?42:step==1?56:40;
        g_s3_short_us=step==2?448:447;
        PLCP1=((step==3?12u:8u)<<12)|796;
        CHECK_EQ(s3_wifi_tx_pair(pair,1596),0,"48M pair");
        REG(0x60033CB0u)=step!=4;
        for(u32 i=1;i<=limit;i++) {
            g_s3_tx_pend_len[g_s3_tx_pend_tail]|=0x80000000u;
            s3_wifi_short_done(step!=4 && (step || i<limit));
            CHECK_EQ(g_s3_tx_pend_cnt,!step || i<limit,"first-part retry limit");
        }
        if(!step) {
            u32 *meta=&g_s3_tx_pend_len[g_s3_tx_pend_tail];
            CHECK_EQ(*meta&0x3f600fffu,0x400000u|804,"suffix starts with fresh retry count");
            *meta|=0x80000000u;
            s3_wifi_short_done(0);
            CHECK(!g_s3_tx_pend_cnt,"suffix completes after late first ACK");
        }
    }
    t_pass("S3 48M busy handback at 447/448us, WMAC errors and 54M control");

    /* A three-part entry uses the same two cells even across index 27.
     * Inject the private pre-encrypted format. The final length must be
     * checked against the tagged total before the first byte is copied. */
    g_s3_tx_pend_head=g_s3_tx_pend_tail=27;
    pair[656]=pair[1216]=8;
    pair[657]=0x45; pair[1217]=0x41;
    pair[678]=1; pair[1238]=2;
    pair[1214]=0xad; pair[1215]=1;
    CHECK(s3_wifi_tx_pair(pair,0x4000u|1628)<0,"mismatched suffix");
    CHECK(!g_s3_tx_pend_cnt && g_s3_tx_pend_head==27,"atomic rejection");
    pair[1214]=0xac;
    CHECK_EQ(s3_wifi_tx_pair(pair,0x4000u|1628),0,"admit wrapped triple");
    CHECK_EQ(g_s3_tx_pend_head,1,"two cells for three MPDUs");
    REG(0x60033CB0u)=1;
    for(u32 j=0;j<3;j++) {
        u32 *meta=&g_s3_tx_pend_len[27];
        CHECK_EQ(g_s3_tx_pend_cnt,1,"one logical packet until final ACK");
        CHECK_EQ(*meta&0x3fffu,j==0?648:j==1?552:428,"current MPDU length");
        CHECK_EQ((*meta>>21)&3u,j==0?1:j==1?3:2,"continuation and MF tags");
        *meta|=0x80000000u;
        s3_wifi_short_done(1);
        CHECK_EQ((*meta>>24)&63,1,"retry count local to each MPDU");
        *meta|=0x80000000u;
        s3_wifi_short_done(0);
    }
    CHECK(!g_s3_tx_pend_cnt && g_s3_tx_pend_tail==1,"only the last ACK releases cells");
    t_pass("S3 three-part DMA, wrap, malformed length and independent retries");

    g_s3_short_hint=375|(4u<<10);
    g_s3_tx_pend_cnt=6;
    for (u32 bytes=689; bytes<=690; ++bytes)
        for (u32 tag=0; tag<8; ++tag) {
            g_s3_tx_pend_len[1]=bytes|((tag&3u)<<21)|((tag&4u)<<12);
            CHECK_EQ(s3_wifi_pair_needed(),(tag==1 && bytes==690)?4:2,"balance behind long first half only");
        }
    g_s3_tx_pend_cnt=0;
    g_s3_tx_pend_head=g_s3_tx_pend_tail=27;
    pair[1150]=0xf3; pair[1151]=1;
    CHECK(s3_wifi_tx_pair(pair,0x6000u|1636)<0,"reject wrong balanced suffix");
    CHECK(s3_wifi_tx_pair(pair,0x2000u|1636)<0,"balance bit requires triple");
    CHECK(s3_wifi_tx_pair(pair,0xe000u|1636)<0,"reject external allocation bit");
    CHECK(!g_s3_tx_pend_cnt && g_s3_tx_pend_head==27,"no partial publication");
    pair[1150]=0xf4;
    CHECK_EQ(s3_wifi_tx_pair(pair,0x6000u|1636),0,"admit balanced triple");
    for(u32 j=0;j<3;j++) {
        u32 *meta=&g_s3_tx_pend_len[27];
        CHECK_EQ(*meta&0xe000u,0xe000u,"preserve layout flags");
        CHECK_EQ(*meta&0x1fffu,j==2?500:568,"current balanced MPDU length");
        *meta|=0x80000000u;
        s3_wifi_short_done(0);
    }
    CHECK(!g_s3_tx_pend_cnt && g_s3_tx_pend_tail==1,"balanced triple retires both cells");
    t_pass("S3 balanced triple threshold, flags, lengths and wrap");

    /* The ring wraps at 27. Make the live sample disagree with every
     * reserved nibble, stop BLE, and cross both fragment boundaries. */
    g_s3_tx_pend_head=g_s3_tx_pend_tail=27;
    for (u32 j=0; j<1664; j++) pair[j]=0;
    for (u32 j=0; j<3; j++) {
        pair[440*j]=8;
        pair[440*j+1]=j==2?0x41:0x45;
        pair[440*j+22]=(u8)j;
    }
    pair[878]=4; pair[879]=3; /* 772 bytes */
    for (u32 j=0; j<7; j++) pair[1656+j]=(u8)(0x10+0x22*j);
    pair[1663]=0xfd;
    CHECK(s3_wifi_tx_pair(pair,0x4800u|1636)<0,"reject incomplete CW prefix");
    pair[1663]=0xfe;
    CHECK(s3_wifi_tx_pair(pair,0x6800u|1636)<0,"reject inconsistent layout id");
    CHECK_EQ(s3_wifi_tx_pair(pair,0x4800u|1636),0,"admit planned triple");
    g_s3_ble_running=g_s3_coex_phase=0;
    REG(0x6003507Cu)=15;
    for (u32 j=0; j<16; j++) {
        u32 part=j<8?0:j<15?1:2;
        s3_wifi_flush_pending_tx();
        CHECK_EQ(TXQ0&TX_BUSY,TX_BUSY,"ordinary planned launch");
        CHECK_EQ(REG(0x60033D04u),0x820000ffu|((j<14?j:15u)<<12),"ordered CW then live WDEV");
        CHECK_EQ(g_s3_tx_buf[22],part,"immutable triple index after draw 14");
        CHECK_EQ(PLCP1&4095,part==2?776:436,"no plan bytes on air");
        CHECK_EQ(g_s3_tx_pend_buf[27*832+1663],0xf0u|(j<14?13-j:0u),"consume exactly once");
        s3_wifi_flush_pending_tx();
        CHECK_EQ(g_s3_tx_pend_buf[27*832+1663],0xf0u|(j<14?13-j:0u),"busy consumes no CW");
        TXQ0=0;
        REG(0x60033CB0u)=j==7||j>=14;
        s3_wifi_flush_pending_tx();
        CHECK_EQ(g_s3_tx_pend_cnt,j==15?0:1,"no overtaking after BLE stop");
    }
    CHECK_EQ(g_s3_tx_pend_tail,1,"planned triple frees both cells");
    g_s3_ble_running=g_s3_coex_phase=1;
    t_pass("S3 ordered CW prefix, retries, BLE stop and live fallback");

    /* Pre-existing ineligible MPDU at a link change must not pin all
     * later traffic forever. Include a wrapping COEX clock. */
    g_s3_tx_pend_head=g_s3_tx_pend_tail=27;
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
