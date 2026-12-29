/* Real local command / RX / storage paths, fake LEDs and nRF PWM register bank. */
#include "mc_comp.h"
#include "mc_alerts.h"
#include "test_harness.h"
#if defined(TARGET_BOARD_T096)
#define BID BOARD_T096
#define OTHER_BID BOARD_TECHO
#define BASE 0x9c000u
const McBoardDesc g_board_desc = {
    .board_id = BOARD_T096, .mcep_board_id = MCEP_BOARD_HELTEC_T096,
    .disp_type = DISP_TYPE_ST7735,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_FEM_LNA | HW_CAP_ADC_MULT | HW_CAP_ALERT_EXT_LED,
    .piezo_a_pin = 31u, .piezo_b_pin = 29u, .ext_led_pin = 45u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_T114)
#define BID BOARD_T114
#define OTHER_BID BOARD_TECHO
#define BASE 0x8f000u
const McBoardDesc g_board_desc = {
    .board_id = BOARD_T114, .mcep_board_id = MCEP_BOARD_HELTEC_T114,
    .disp_type = DISP_TYPE_ST7789,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_GPS | HW_CAP_ADC_MULT | HW_CAP_ALERT_EXT_LED,
    .piezo_a_pin = 31u, .piezo_b_pin = 29u, .ext_led_pin = 30u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_PROMICRO)
#define BID BOARD_PROMICRO
#define OTHER_BID BOARD_TECHO
#define BASE 0x8f000u
const McBoardDesc g_board_desc = {
    .board_id = BOARD_PROMICRO, .mcep_board_id = MCEP_BOARD_PROMICRO,
    .disp_type = DISP_TYPE_SSD1306,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_ADC_MULT | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456,
    .piezo_a_pin = 38u, .piezo_b_pin = 24u, .ext_led_pin = 39u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_T_ECHO)
#define BID BOARD_TECHO
#define OTHER_BID BOARD_T096
#define BASE 0x01010000u
const McBoardDesc g_board_desc = {
    .board_id = BOARD_TECHO, .mcep_board_id = MCEP_BOARD_T_ECHO,
    .disp_type = DISP_TYPE_SSD1681,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_GPS | HW_CAP_ADC_MULT | HW_CAP_QSPI | HW_CAP_OTA_ROLLBACK | HW_CAP_TOUCH | HW_CAP_ALERT_EXT_LED,
    .piezo_a_pin = 6u, .piezo_b_pin = 39u, .ext_led_pin = 38u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_MESH_POCKET)
#define BID BOARD_MESHPOCKET
#define OTHER_BID BOARD_TECHO
#define BASE 0x9c000u
const McBoardDesc g_board_desc = {
    .board_id = BOARD_MESHPOCKET, .mcep_board_id = MCEP_BOARD_HELTEC_MESH_POCKET,
    .disp_type = DISP_TYPE_SSD1680,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_ADC_MULT,
    .piezo_a_pin = 7u, .piezo_b_pin = 6u, .ext_led_pin = BDESC_PIN_NONE, .alert_outputs = 7u,
};
#else
#error "Unsupported ARM board in test_comp_alerts.c"
#endif
#define PIN_A (g_board_desc.piezo_a_pin)
#define PIN_B (g_board_desc.piezo_b_pin)
#define EXT_LED_PIN (g_board_desc.ext_led_pin)

volatile u32 mc_alert_test_regs[0x580u/4u];
#define REG(o) mc_alert_test_regs[(o)/4u]
static u64 pins, hiz_pins;
static u32 pin_cfgs, light;
void mc_alert_test_piezo_hiz(u32 pin) {
    CHECK(pin == PIN_A || pin == PIN_B, "only profile pins released to Hi-Z");
    hiz_pins |= 1ULL << pin;
}
#ifdef MC_ALERT_EXT_LED
volatile u32 mc_alert_test_ext_cnf=2u, mc_alert_test_ext_regs[0x580u/4u];
#define EXT_REG(o) mc_alert_test_ext_regs[(o)/4u]
/* Count one PWM2 program, not the hardware-generated rising edges. */
static u32 ext_rises,board_writes,master=1;
u32 mc_alert_board_light_allowed(void) { return master; }
#endif
void mc_alert_board_led(u32 on) {
    light = on;
#ifdef MC_ALERT_EXT_LED
    ++board_writes;
#endif
}
void mc_alert_test_gpio(u32 pin, u32 level) {
#ifdef MC_ALERT_EXT_LED
    if (pin == EXT_LED_PIN) {
        CHECK_EQ(level,0,"external PWM GPIO fallback is dark");
        ++ext_rises; mc_alert_test_ext_cnf=3u; return;
    }
#endif
    CHECK(pin == PIN_A || pin == PIN_B, "only profile pins");
    CHECK_EQ(level, 0, "safe GPIO idle preset");
    ++pin_cfgs; pins |= 1ULL << pin;
}
static NodeState n, peer;
u32 mc_alert_board_now(void) { return n.uptime_ms; }
static u32 dwell_steps, gaps[4], pitches[4], lamps[4];
static void dwell_delay(u32 ms) {
    CHECK(dwell_steps<4u,"bounded ACK-delay subdivision");
    gaps[dwell_steps]=ms; pitches[dwell_steps]=REG(0x500)?REG(0x508):0u; lamps[dwell_steps]=light;
    ++dwell_steps; n.uptime_ms+=ms;
}
static Packet pkt, ret;
static u8 resp[300], push[300], shared[32], scratch[4096];
static const u8 defaults[] = {0,0,0,255,255,255,255};
static u8 cmd[] = {0x70,6,1,1, 1,2,2,255,255,255,255,0};
static u32 frame(const u8 *payload, u32 len) {
    u8 f[256] = {COMP_FRAME_IN, 0, 0};
    wr_le16(f+1,(u16)len); memcpy(f+3,payload,len);
    return mc_companion_handle_frame(&n, f, len+3u, resp, sizeof(resp));
}
static u32 cli_send(const char *s) {
    u32 slen = 0u;
    while (s[slen]) slen++;
    u8 p[128];
    p[0] = CMD_RUN_CLI_COMMAND;
    memcpy(p + 1u, s, slen);
    u32 nlen = frame(p, slen + 1u);
    CHECK(nlen >= 4u && resp[3] == RESP_CODE_CLI_REPLY, "CLI reply frame");
    u32 rlen = nlen - 4u;
    resp[4u + rlen] = 0u;
    return rlen;
}
static u8 info_feat_ver(u32 flen, u8 fid) {
    if (flen < 14u || resp[3] != MCEP_OPCODE || resp[4] != MCEP_SUB_INFO) return 0u;
    u32 vlen = resp[3u + 9u];
    u32 foff = 3u + 10u + vlen;
    if (foff >= flen) return 0u;
    u32 fcnt = resp[foff];
    for (u32 i = 0u; i < fcnt && (foff + 1u + i * 2u + 1u) < flen; i++) {
        if (resp[foff + 1u + i * 2u] == fid) return resp[foff + 2u + i * 2u];
    }
    return 0u;
}
static void fmt_u2(char *b, u32 *p, u32 v) {
    b[(*p)++] = (char)('0' + (v / 10u));
    b[(*p)++] = (char)('0' + (v % 10u));
}
static void fmt_str(char *b, u32 *p, const char *s) {
    while (*s) b[(*p)++] = *s++;
}
static void fmt_cfg_args(char *b, u32 *p, const u8 *cfg, u32 with_quiet) {
    static const char *const leds[] = {"off", "stock", "ext"};
    static const char *const tones[] = {"off", "single", "bridge"};
    static const char *const pats[] = {"tiny", "two", "three"};
    fmt_str(b, p, cfg[0] <= 2u ? leds[cfg[0]] : "9");
    b[(*p)++] = ' ';
    fmt_str(b, p, cfg[1] <= 2u ? tones[cfg[1]] : "9");
    b[(*p)++] = ' ';
    fmt_str(b, p, cfg[2] <= 2u ? pats[cfg[2]] : "9");
    if (with_quiet) {
        u16 from = rd_le16(cfg + 3u), to = rd_le16(cfg + 5u);
        b[(*p)++] = ' ';
        if (from == 0xFFFFu && to == 0xFFFFu) {
            fmt_str(b, p, "off");
        } else {
            fmt_u2(b, p, from / 60u); b[(*p)++] = ':'; fmt_u2(b, p, from % 60u);
            b[(*p)++] = '-';
            fmt_u2(b, p, to / 60u); b[(*p)++] = ':'; fmt_u2(b, p, to % 60u);
        }
    }
}
static void sync_alert_resp(void) {
    /* Populate resp[8]=durable, resp[9..15]=mc_alert_config from live CLI get alert */
    u32 r = cli_send("get alert");
    CHECK(r > 20u && resp[4] == '>', "get alert reply");
    u8 saved = (resp[4u + r - 1u] == '1') ? 1u : 0u;
    resp[8] = saved;
    memcpy(resp + 9u, mc_alert_config, MC_ALERT_CFG_LEN);
}
static void op(u8 opcode, const u8 *cfg) {
    char line[96];
    u32 pos = 0u;
    if (opcode == 0u) {
        sync_alert_resp();
        return;
    }
    if (opcode == 1u) {
        fmt_str(line, &pos, "set alert ");
        fmt_cfg_args(line, &pos, cfg, 1u);
        line[pos] = 0;
        CHECK_EQ(cli_send(line), 2u, "CLI set alert OK");
        CHECK_MEM(resp + 4u, "OK", 2u, "CLI set alert text");
        sync_alert_resp();
        return;
    }
    if (opcode == 2u) {
        if (cfg[0] == 0u && cfg[1] == 0u) {
            CHECK_EQ(cli_send("alert stop"), 2u, "silent preview -> stop");
            return;
        }
        fmt_str(line, &pos, "alert test ");
        fmt_cfg_args(line, &pos, cfg, 0u);
        line[pos] = 0;
        CHECK_EQ(cli_send(line), 2u, "CLI alert test OK");
        CHECK_MEM(resp + 4u, "OK", 2u, "CLI alert test text");
        return;
    }
    CHECK_EQ(cli_send("alert stop"), 2u, "CLI alert stop OK");
    CHECK_MEM(resp + 4u, "OK", 2u, "CLI alert stop text");
}
static void protocol(void) {
    n.board_id=BID; n.role=MC_ADV_TYPE_CHAT;
    u8 info[]={MCEP_OPCODE,MCEP_SUB_INFO};
    u32 ilen = frame(info,2);
    CHECK(ilen >= 16u && resp[5] == MCEP_VERSION, "MCEP v4 INFO");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERTS), 1u, "advertise alerts feature v1");
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_EXT_LED), 1u, "board advertises ext LED");
#else
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_EXT_LED), 0u, "no ext LED feature");
#endif
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_PIEZO), 1u, "board advertises piezo");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_FOCUS), 1u, "board advertises focus");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_REMINDER), 1u, "board advertises offline repeat");
#ifndef MC_ALERT_EXT_LED
    cli_send("set alert.led ext");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "ext LED rejected without HW");
#endif
    n.role=MC_ADV_TYPE_REPEATER;
    ilen = frame(info,2); CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERTS), 0u, "no repeater alerts feature");
    n.role=MC_ADV_TYPE_CHAT; n.board_id=OTHER_BID;
    ilen = frame(info,2); CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERTS), 0u, "no other-board alerts feature");
    n.board_id=BID;
    /* Legacy 0x70 06 / 0x08 / 0x09 / USB focus rejected as unsupported */
    const u8 old6[]={MCEP_OPCODE,0x06u,1u,0u};
    const u8 usb_focus[]={MCEP_OPCODE,MCEP_SUB_ALERT_FOCUS};
    const u8 old8[]={MCEP_OPCODE,0x08u,1u,0u};
    const u8 mailbox[]={MCEP_OPCODE,0x09u,1u,0u};
    CHECK_EQ(frame(old6,sizeof(old6)),5u,"legacy 0x70 06 unsupported");
    CHECK_EQ(resp[4],1u,"0x06 unsupported");
    CHECK_EQ(frame(usb_focus,sizeof(usb_focus)),5u,"USB cannot acquire BLE focus");
    CHECK_EQ(resp[4],1u,"focus unsupported on USB");
    CHECK_EQ(frame(old8,sizeof(old8)),5u,"legacy 0x70 08 unsupported");
    CHECK_EQ(resp[4],1u,"0x08 unsupported");
    CHECK_EQ(frame(mailbox,sizeof(mailbox)),5u,"no experimental mailbox opcode");
    CHECK_EQ(resp[4],1u,"mailbox unsupported");
    op(0,0); CHECK_EQ(resp[8],0,"fresh unconfirmed");
    CHECK_MEM(resp+9,defaults,7,"default all silent");
    CHECK_EQ(pin_cfgs|light|mc_alert_wait(0),0,"no pin claim/deadline on boot");
    cli_send("set alert stock bogus tiny off");
    CHECK(memcmp(resp+4u,"Error:",6u)==0,"invalid tone rejected");
    cli_send("set alert stock single bogus off");
    CHECK(memcmp(resp+4u,"Error:",6u)==0,"invalid pattern rejected");
    cli_send("set alert stock single tiny 10:00-10:00");
    CHECK(memcmp(resp+4u,"Error:",6u)==0,"equal quiet times rejected");
    op(0,0);CHECK_MEM(resp+9,defaults,7,"bad drafts change nothing");
    CHECK_EQ(pin_cfgs,0,"invalid never drive");
    t_pass("wire validation, capability/role, default off and inactive deadlines");
}
static void preview(void) {
    const u8 draft[]={1,2,2,255,255,255,255}, single[]={0,1,0,255,255,255,255};
    n.uptime_ms=0xffffffd0u;
    op(2,draft);
    CHECK_MEM(resp+9,defaults,7,"preview does not save/apply");
    CHECK_EQ(light,1,"preview light"); CHECK_EQ(REG(0x500),1,"PWM enabled");
    CHECK_EQ(REG(0x560),PIN_A,"A");CHECK_EQ(REG(0x564),PIN_B,"B");
    CHECK(pins==((1ULL<<PIN_A)|(1ULL<<PIN_B)),"only A/B claimed");
    CHECK_EQ(REG(0x568),0x80000000u,"unused disconnected");
    CHECK_EQ(REG(0x56c),0x80000000u,"unused disconnected");
    CHECK_EQ(REG(0x508),500,"2kHz top"); CHECK_EQ(REG(0x50c),4,"1MHz tick");
    CHECK_EQ(REG(0x510),2,"individual");
    CHECK_EQ(REG(0x200),1,"hardware SEQEND0->STOP");
    CHECK_EQ(REG(0x524),8,"two sets of 4 individual samples");
    CHECK_EQ(REG(0x528),199,"repeat first 2kHz period 200 times");
    const u16 *sample=(const u16 *)(uintptr_t)REG(0x520);
    CHECK_EQ((uintptr_t)sample & 3u,0,"DMA aligned");CHECK_EQ(sample[0],250,"50 percent");
    CHECK_EQ(sample[0]^sample[1],0x8000u,"opposite polarity, same compare");
    CHECK_EQ(sample[4]&sample[5],0x8000u,"both outputs low before STOP");
    CHECK_EQ(mc_alert_wait(n.uptime_ms+49u),51,"deadline wraps without extending");
    mc_alert_set_tx_led(1);mc_alert_tick(n.uptime_ms+100u);
    CHECK_EQ(light,1,"TX stays lit during alert gap");CHECK_EQ(REG(0x500),0,"PWM off gap");
    mc_alert_set_tx_led(0);CHECK_EQ(light,0,"gap after TX");
    mc_alert_tick(n.uptime_ms+240u); CHECK_EQ(REG(0x528),119,"late edge cropped");
    mc_alert_set_tx_led(1); mc_alert_tick(n.uptime_ms+550u);
    CHECK_EQ(mc_alert_wait(5u),0,"no repeats/deadline after finite pattern");CHECK_EQ(light,1,"finishing alert leaves TX");
    mc_alert_set_tx_led(0); pins=0; hiz_pins=0; op(2,single);
    CHECK(pins==(1ULL<<PIN_A),"single drive does not claim B");
    CHECK_EQ(REG(0x564),0x80000000u,"single disconnects B");
    op(3,0);CHECK_EQ(REG(0x500)|mc_alert_wait(0),0,"silence stops");
    CHECK_EQ(REG(0x200)|REG(0x514),0,"SHORTS and LOOP cleared on stop");
    CHECK(hiz_pins==(1ULL<<PIN_A),"draft single preview releases A to Hi-Z when tone is off");
    hiz_pins=0; op(2,draft); op(3,0);
    CHECK(hiz_pins==((1ULL<<PIN_A)|(1ULL<<PIN_B)),"draft bridge preview releases A and B to Hi-Z when tone is off");
    /* Saved tone keeps active piezo pin(s) clamped LOW after stop to shunt crosstalk;
     * lowering bridge->single or alert off releases unused pin(s) back to Hi-Z. */
    hiz_pins=0; op(1,single); op(2,single); op(3,0);
    CHECK_EQ(hiz_pins,0,"saved single keeps A clamped LOW after stop");
    op(2,draft); op(3,0);
    CHECK(hiz_pins==(1ULL<<PIN_B),"bridge draft under saved single releases only B to Hi-Z");
    hiz_pins=0; op(1,draft); op(2,draft); op(3,0);
    CHECK_EQ(hiz_pins,0,"saved bridge keeps A and B clamped LOW after stop");
    op(1,single);
    CHECK(hiz_pins==(1ULL<<PIN_B),"bridge->single immediately releases B to Hi-Z");
    hiz_pins=0; op(1,defaults);
    CHECK(hiz_pins==(1ULL<<PIN_A),"tone off immediately releases A to Hi-Z");
    t_pass("real PWM register program (mock MMIO), bridge/single, idle, wrap, LED/TX and silence");
}
static void quiet(void) {
    u8 cfg[]={1,2,0,0,0,0,0};wr_le16(cfg+3,22u*60u);wr_le16(cfg+5,7u*60u);op(1,cfg);
    n.rtc_sec=12u*3600u;n.tz_quarter_hrs=0;
    mc_timesync_note_set(&n,TIME_CLOCK_UNKNOWN);mc_alert_dm(&n);
    CHECK_EQ(REG(0x500),0,"unknown clock quiet");CHECK_EQ(light,1,"quiet keeps LED");op(3,0);
    mc_timesync_note_set(&n,TIME_CLOCK_APPROX);n.rtc_sec=20u*3600u;n.tz_quarter_hrs=8;
    mc_alert_dm(&n); CHECK_EQ(REG(0x500),0,"quiet start inclusive");op(3,0);
    n.tz_quarter_hrs=-28;n.rtc_sec=3u*3600u;
    mc_alert_dm(&n);CHECK_EQ(REG(0x500),1,"negative offset crosses UTC midnight");op(3,0);
    n.tz_quarter_hrs=32;n.rtc_sec=23u*3600u;
    mc_timesync_note_set(&n,TIME_CLOCK_TRUSTED);mc_alert_dm(&n);CHECK_EQ(REG(0x500),1,"quiet end exclusive next day");op(3,0);
    n.tz_quarter_hrs=0;n.rtc_sec=4u*3600u;mc_alert_dm(&n);CHECK_EQ(REG(0x500),0,"quiet across midnight");op(3,0);
    op(2,cfg);CHECK_EQ(REG(0x500),1,"explicit preview allowed in quiet window");op(3,0);
    t_pass("UTC offsets, wraparound quiet, unknown clock and explicit preview");
}
static u32 rx(u8 type, u8 kind) {
    u8 plain[24]={111,3,1,0,0,'h','i',0,0,'X',0};plain[4]=(u8)(kind<<2);
    static u16 seq; wr_le16(plain,++seq);   /* the same message again would be a repeat, not a new one */
    u32 len=11;
    if(type==MC_PT_REQ) {const u8 remote[]={0x70,6,1,3};memcpy(plain+4,remote,4);len=8;}
    memset(&pkt,0,sizeof(pkt));pkt.header=(type<<2)|MC_ROUTE_DIRECT;
    pkt.payload[0]=n.pub_key[0];pkt.payload[1]=peer.pub_key[0];
    pkt.payload_len=(u16)(2u+mc_encrypt_then_mac(shared,pkt.payload+2,plain,len));
    return mc_companion_rx_packet(&n,&pkt,push,&ret);
}
static void admission(void) {
    const u8 cfg[]={1,2,0,255,255,255,255};op(1,cfg);
    u8 seed[32]={3}, contact[148]={CMD_ADD_UPDATE_CONTACT};
    mc_ed25519_from_seed(seed,n.prv_key,n.pub_key); seed[0]=21;
    mc_ed25519_from_seed(seed,peer.prv_key,peer.pub_key);
    memcpy(contact+1,peer.pub_key,32u);contact[33]=MC_ADV_TYPE_CHAT;contact[35]=OUT_PATH_UNKNOWN;
    CHECK_EQ(frame(contact,sizeof(contact)),4,"add known peer");
    CHECK(mc_ed25519_key_exchange(peer.prv_key,n.pub_key,shared),"shared key");
    mc_companion_init_channels();
    const u8 grp[]={111,3,1,0,0,'h','i'};
    pkt.header=(MC_PT_GRP_TXT<<2)|MC_ROUTE_FLOOD;pkt.payload[0]=g_comp_channels[0].hash;
    pkt.payload_len=(u16)(1u+mc_encrypt_then_mac(g_comp_channels[0].secret,pkt.payload+1,grp,sizeof(grp)));
    CHECK_EQ(mc_companion_rx_packet(&n,&pkt,push,&ret),4,"group queued unchanged");
    CHECK_EQ(REG(0x500)|light,0,"group silent");
    const u8 fetch[]={CMD_SYNC_NEXT_MESSAGE};CHECK(frame(fetch,1)>4,"drain group");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_CLI_DATA),4,"CLI_DATA queued unchanged");
    CHECK_EQ(REG(0x500)|light,0,"CLI data silent");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4,"plain admitted");CHECK_EQ(REG(0x500),1,"plain alerts");
    CHECK_EQ(push[3],PUSH_CODE_MSG_WAITING,"standard wire unchanged");
    u32 cfgs=pin_cfgs;
    CHECK_EQ(rx(MC_PT_REQ,0),0,"remote settings not implemented");CHECK_EQ(REG(0x500),1,"no RF silence");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4,"second still queued");CHECK_EQ(cfgs,pin_cfgs,"active burst coalesced");
    op(3,0);CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_SIGNED_PLAIN),4,"signed admitted");
    CHECK_EQ(REG(0x500),0,"signed room post without mention silent");
    CHECK(frame(fetch,1)>4,"client sync unchanged");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4,"new private text admitted");
    CHECK_EQ(REG(0x500),1,"silence did not disable next DM");
    CHECK(ret.payload_len>0u,"encrypted DM requested radio ACK");u32 t0=n.uptime_ms;dwell_steps=0;
    mc_alert_rx_dwell(200u,dwell_delay);CHECK_EQ(n.uptime_ms-t0,200,"admitted DM retains original hold");
    CHECK_EQ(dwell_steps,3,"ACK hold services onboard LED and final cleanup only");
    CHECK_EQ(gaps[0],100,"onboard LED duration");
    CHECK_EQ(gaps[1],75,"cleanup after autonomous Tiny");
    CHECK_EQ(gaps[2],25,"rest of original hold");
    CHECK_EQ(REG(0x500),0,"admitted sound de-claimed after hold");
    dwell_steps=0;
    const u8 sync[]={CMD_SYNC_NEXT_MESSAGE};op(3,0); CHECK(frame(sync,1)>4,"client sync unchanged");CHECK_EQ(REG(0x500),0,"queue fetch no new sound");
    for (u32 i=g_msgq_count;i<COMP_MSGQ_SLOTS;++i) {
        CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4,"fill admitted");
    }
    op(3,0);CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_SIGNED_PLAIN),0,"inbox refusal");CHECK_EQ(REG(0x500)|light,0,"refused DM no alert");CHECK_EQ(ret.payload_len,0,"refused no ack");
    t_pass("encrypted plain/signed admission, CLI exclusion, full inbox, no re-alert on fetch, RF cannot silence");
}
static u8 flash[1024u*1024u];
static u32 erases, fail_write, restrict_to_prefs;
extern u32 mc_storage_save_pair_safe(const FlashOps *,u32,u32,const u8 *,u32);
static u32 map_fl(u32 a) { return (a >= 0x01000000u) ? (a - 0x01000000u) : a; }
static i32 rd(void *ctx,u32 a,u8 *b,u32 len) {
    (void)ctx; u32 o = map_fl(a);
    if (o>sizeof(flash)||len>sizeof(flash)-o) return MC_FL_ERR;
    memcpy(b,flash+o,len);return MC_FL_OK;
}
static i32 wr(void *ctx,u32 a,const u8 *b,u32 len) {
    (void)ctx; u32 o = map_fl(a);
    if(o>sizeof(flash)||len>sizeof(flash)-o||fail_write)return MC_FL_ERR;
    if(restrict_to_prefs) CHECK(a>=BASE+0x2000u && a+len<=BASE+0x4000u,"write within prefs only");
    for(u32 i=0;i<len;i++)flash[o+i]&=b[i];return MC_FL_OK;
}
static i32 er(void *ctx,u32 a,u32 len) {
    (void)ctx; u32 o = map_fl(a);
    if(o>sizeof(flash)||len>sizeof(flash)-o)return MC_FL_ERR;
    if(restrict_to_prefs) CHECK(a==BASE+0x2000u||a==BASE+0x3000u,"erase within prefs only");
    erases++;memset(flash+o,255,len);return MC_FL_OK;
}
static FlashOps ops={rd,wr,er,0};
static void storage(void) {
    const u8 cfg[]={1,1,1,255,255,255,255};
    memset(flash,255,sizeof(flash));op(1,cfg);mc_alert_store_poll(&n,&ops,BASE,scratch);
    CHECK_EQ(erases,0,"unknown layout never writes");op(0,0);CHECK_EQ(resp[8],0,"unknown layout volatile");
    u8 id[96]={1};const u8 pref[]="name=Test\r\nunknown_future_option=keep\n";
    CHECK(mc_storage_save_pair_safe(&ops,BASE,BASE+0x1000u,id,sizeof(id)),"fixture id");
    CHECK(mc_storage_save_pair_safe(&ops,BASE+0x2000u,BASE+0x3000u,pref,sizeof(pref)-1u),"fixture prefs");
    flash[map_fl(BASE)+0x3001u]=0x55;
    CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"native identity + partly occupied sibling");
    CHECK_EQ(mc_alert_store_enabled(),0,"foreign sibling protected");
    op(1,cfg);u32 old=erases;mc_alert_store_poll(&n,&ops,BASE,scratch);CHECK_EQ(erases,old,"no erasure");
    flash[map_fl(BASE)+0x3001u]=255;CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"native fixture");
    CHECK(mc_alert_store_enabled(),"existing native pair allowed");restrict_to_prefs=1;
    op(1,cfg);CHECK_EQ(resp[8],0,"not saved on SET");
    fail_write=1;mc_alert_store_poll(&n,&ops,BASE,scratch);fail_write=0;
    op(0,0);CHECK_EQ(resp[8],0,"failed commit stays unconfirmed");
    op(1,cfg);mc_alert_store_poll(&n,&ops,BASE,scratch);
    op(0,0);CHECK_EQ(resp[8],1,"after verified commit");CHECK_MEM(resp+9,cfg,7,"saved current");
    i32 count=mc_storage_load_pair_safe(&ops,BASE+0x2000u,BASE+0x3000u,scratch,3584);
    CHECK(count>(i32)sizeof(pref),"appended line");CHECK_MEM(scratch,pref,sizeof(pref)-1u,"unknown prefs unchanged");
    old=erases;op(1,cfg);mc_alert_store_poll(&n,&ops,BASE,scratch);op(2,defaults);op(3,0);mc_alert_dm(&n);op(3,0);
    mc_alert_store_poll(&n,&ops,BASE,scratch);CHECK_EQ(erases,old,"unchanged SET, TEST, SILENCE, RX no flash wear");
    memcpy(mc_alert_config,defaults,7);mc_alert_store_native(0);
    CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"reload saved prefs");op(0,0);
    CHECK_MEM(resp+9,cfg,7,"reload previous config");CHECK_EQ(resp[8],1,"reload durable");
    mc_alert_store_load("01");mc_alert_store_load("010109FFFFFFFF");mc_alert_store_load("010101FFFFFFFF00");
    op(0,0);CHECK_MEM(resp+9,cfg,7,"malformed stored settings ignored");
    t_pass("native-only A/B merge, unknown sibling, failure, readback, preserved foreign prefs, reload and wear");
}
#ifdef MC_ALERT_EXT_LED
static void blank_native_prefs(void) {
    const u8 cfg[]={2,2,0,255,255,255,255};
    u8 id[96]={1};
    restrict_to_prefs=0u;
    memset(flash,255,sizeof(flash));
    CHECK(mc_storage_save_pair_safe(&ops,BASE,BASE+0x1000u,id,sizeof(id)),"native identity pre-exists");
    CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"load with blank native preference pair");
    CHECK(mc_alert_store_enabled(),"blank native pair allowed after identity validation");
    restrict_to_prefs=1u;
    cmd[2]=2u;op(1,cfg);mc_alert_store_poll(&n,&ops,BASE,scratch);
    op(0,0);CHECK_EQ(resp[8],1,"first profile durable");
    i32 count=mc_storage_load_pair_safe(&ops,BASE+0x2000u,BASE+0x3000u,scratch,3584u);
    CHECK(count>0 && !memcmp(scratch,"name=",5u),"first settings use native serializer");
    CHECK(t_strfind((const char*)scratch,(u32)count,"alert_v2=020200FFFFFFFF")>=0,"native flash contains profile");
    CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"first settings reload");
    op(0,0);CHECK_MEM(resp+9,cfg,7,"first configured profile survives restart");
    t_pass("virgin prefs initialized by native serializer only after identity and erased-pair checks");
}
static void ext_led_v2(void) {
    const u8 ext[]={2,0,1,255,255,255,255};
    const u8 onboard[]={1,0,0,255,255,255,255};
    CHECK_EQ(mc_alert_test_ext_cnf,2,"high impedance before any ext LED command");
    CHECK_EQ(ext_rises,0,"stock-only session never touches external pin");
    op(1,ext);CHECK_EQ(mc_alert_test_ext_cnf,2,"SET alone never claims external");
    u32 old=board_writes;op(2,ext);
    CHECK_EQ(ext_rises,1,"TEST explicitly drives external");
    CHECK_EQ(board_writes,old,"external preview leaves onboard LED alone");
    mc_alert_set_tx_led(1u);CHECK_EQ(light,1,"TX still active");
    n.uptime_ms+=500u;mc_alert_tick(n.uptime_ms);
    CHECK_EQ(EXT_REG(0x500),1,"hardware continues through gap");CHECK_EQ(light,1,"TX unchanged in gap");
    CHECK_EQ(ext_rises,1,"no software retrigger during PWM playback");
    op(3,0);CHECK_EQ(mc_alert_test_ext_cnf,2,"SILENCE releases pin");
    CHECK_EQ(EXT_REG(0x500),0,"SILENCE disables PWM2");
    mc_alert_set_tx_led(0);CHECK_EQ(light,0,"normal TX release");
    mc_alert_dm(&n);CHECK_EQ(mc_alert_test_ext_cnf,3,"saved ext profile used for admitted DM");
    master=0;mc_alert_tick(n.uptime_ms);CHECK_EQ(mc_alert_test_ext_cnf,2,"master change releases pin");
    op(3,0);op(2,ext);CHECK_EQ(mc_alert_test_ext_cnf,2,"LED master also gates ext TEST");
    op(3,0);master=1;
    op(1,ext);mc_alert_store_poll(&n,&ops,BASE,scratch);op(0,0);CHECK_EQ(resp[8],1,"ext durable");
    i32 count=mc_storage_load_pair_safe(&ops,BASE+0x2000u,BASE+0x3000u,scratch,3584);
    CHECK(count>0 && t_strfind((const char*)scratch,(u32)count,"alert_v2=020001FFFFFFFF")>=0,"ext uses alert_v2 row");
    CHECK(t_strfind((const char*)scratch,(u32)count,"alert_v1=")<0,"rollback sees no stale v1 row");
    CHECK(t_strfind((const char*)scratch,(u32)count,"unknown_future_option=keep")>=0,"foreign rows intact");
    memcpy(mc_alert_config,defaults,7);mc_alert_store_native(0);
    CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"ext boot");op(0,0);CHECK_MEM(resp+9,ext,7,"ext reload");CHECK_EQ(mc_alert_test_ext_cnf,2,"reload never drives");
    count=mc_storage_load_pair_safe(&ops,BASE+0x2000u,BASE+0x3000u,scratch,3584);
    const char legacy[]="alert_v1=010000FFFFFFFF\n";
    memcpy(scratch+count,legacy,sizeof(legacy)-1u);
    CHECK(mc_storage_save_pair_safe(&ops,BASE+0x2000u,BASE+0x3000u,scratch,(u32)count+sizeof(legacy)-1u),"simulate v1 edit after rollback");
    memcpy(mc_alert_config,defaults,7);mc_alert_store_native(0);
    CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"upgrade after v1 edit");op(0,0);
    CHECK_MEM(resp+9,onboard,7,"later valid legacy edit wins over old ext row");
    op(1,defaults);mc_alert_store_poll(&n,&ops,BASE,scratch);
    count=mc_storage_load_pair_safe(&ops,BASE+0x2000u,BASE+0x3000u,scratch,3584);
    CHECK(count>0 && t_strfind((const char*)scratch,(u32)count,"alert_v2=")<0,"explicit off removes stale v2");
    mc_alert_store_load("020001FFFFFFFF");op(0,0);CHECK_EQ(resp[9],0,"invalid v1 stored ext cannot activate");
    t_pass("External LED high-Z, TX coexistence, unknown rows and upgrade/rollback");
}
#endif
/* Pattern 0 is intentionally different only on bit20-capable firmware. */
static void base_sound(void) {
    u8 base[]={1,2,0,255,255,255,255};
    cmd[2]=1; n.uptime_ms=0xffffffc0u;
    op(2,base);
    CHECK_EQ(REG(0x500),1,"starts with active tone");CHECK_EQ(light,1,"board LED starts");
    CHECK_EQ(REG(0x50c),0,"16 MHz base");
    CHECK_EQ(REG(0x510),3,"WaveForm decoder");
    CHECK_EQ(REG(0x514),1,"hardware chains both sequences once");
    CHECK_EQ(REG(0x200),16,"loop end generates hardware STOP");
    CHECK_EQ(REG(0x524),8,"first sequence note and silent slot");
    CHECK_EQ(REG(0x544),8,"second sequence note and safe terminal slot");
    CHECK_EQ(REG(0x528),164,"165 periods of lower note and gap");
    CHECK_EQ(REG(0x548),251,"252 periods of upper note");
    const u16 *s0=(const u16 *)(uintptr_t)REG(0x520);
    const u16 *s1=(const u16 *)(uintptr_t)REG(0x540);
    CHECK_EQ(s0[3],5333,"3000 Hz lower note programmed up front");
    CHECK_EQ(s0[7],4364,"45 ms silence at first refresh rate");
    CHECK_EQ(s1[3],4752,"3367 Hz upper note programmed up front");
    CHECK_EQ(s0[0]^s0[1],0x8000,"lower bridge complement");
    CHECK_EQ(s1[0]^s1[1],0x8000,"upper bridge complement");
    CHECK_EQ((s0[4]&s0[5]&s1[4]&s1[5]),0x8000u,"gap and terminal falling-edge with zero duty");
    CHECK_EQ(mc_alert_wait(n.uptime_ms),100,"only the onboard LED edge needs CPU service");
    /* Simulate foreground starvation: servicing at 174ms cannot skip a note,
     * because the peripheral was given both sequences before the stall. */
    mc_alert_tick(n.uptime_ms+174u);
    CHECK_EQ(REG(0x540),(u32)(uintptr_t)s1,"foreground does not reprogram upper note");
    CHECK_EQ(light,0,"overdue LED released");
    mc_alert_tick(n.uptime_ms+175u);CHECK_EQ(REG(0x500)|mc_alert_wait(3u),0,"cleanup after hardware motif");
    base[0]=1;base[1]=0;op(2,base);CHECK_EQ(mc_alert_wait(n.uptime_ms),100,"LED-only");
    mc_alert_tick(n.uptime_ms+100u);CHECK_EQ(light|mc_alert_wait(n.uptime_ms+100u),0,"LED-only cleans up");
    dwell_steps=0;base[1]=2;op(1,base);mc_alert_dm(&n);u32 begin=n.uptime_ms;
    mc_alert_rx_dwell(200u,dwell_delay);CHECK_EQ(n.uptime_ms-begin,200,"original ACK budget exactly");
    CHECK_EQ(dwell_steps,3,"onboard LED, cleanup, idle");
    CHECK_EQ(gaps[0],100,"LED pulse");CHECK_EQ(gaps[1],75,"cleanup");CHECK_EQ(gaps[2],25,"rest of original wait");
    CHECK_EQ(lamps[0],1,"LED active initially");CHECK_EQ(lamps[1]|lamps[2],0,"LED not lengthened to 175ms");
    dwell_steps=0;mc_alert_rx_dwell(50u,dwell_delay);CHECK_EQ(dwell_steps,1,"inactive RX path unsplit");CHECK_EQ(gaps[0],50,"unchanged idle dwell");
    t_pass("Tiny's two notes and gap armed in hardware independent of ACK/CPU timing");
}
static void notice_routing(void) {
    const u8 cfg[]={1,2,0,255,255,255,255};
    u8 peer1[32]={41}, peer2[32]={41}; peer2[31]=1;
    u8 req[34]={MCEP_OPCODE,MCEP_SUB_ALERT_FOCUS}, out[2];
    memcpy(req+2,peer1,32);
    op(1,cfg); op(3,0);
    n.uptime_ms=0xfffffff0u;
    CHECK_EQ(mc_alert_focus_command(&n,req,sizeof(req),out,sizeof(out)),2,"focus accepted");
    CHECK_EQ(out[1],MCEP_SUB_ALERT_FOCUS,"separate wire response");
    CHECK_EQ(mc_alert_focus_command(&n,req,33,out,sizeof(out)),2,"partial key refused");
    CHECK_EQ(out[0],RESP_CODE_ERR,"partial key err");
    mc_alert_for_peer(&n,peer1);
    CHECK_EQ(REG(0x500),0,"only buzzer suppressed for open DM"); CHECK_EQ(light,1,"DM LED kept");
    op(3,0);mc_alert_for_peer(&n,peer2);
    CHECK_EQ(REG(0x500),1,"same prefix different contact still rings");op(3,0);
    memcpy(n.node_name,"Test",5u);
    const u8 no[]="Sender: @[Test2]";
    const u8 fake[]="@[Test]: no tag";
    const u8 yes[]="#bot: hi @[Test] there";
    mc_alert_group(&n,no,sizeof(no)-1u,1);mc_alert_group(&n,fake,sizeof(fake)-1u,1);
    CHECK_EQ(REG(0x500)|light,0,"prefix and someone else ignored");
    mc_alert_group(&n,yes,sizeof(yes)-1u,1);
    CHECK_EQ(REG(0x500),1,"channel mention bypasses DM focus");op(3,0);
    const u8 other[]="#bot: no @Test2; a@Test.ogg";
    const u8 exact[]="#bot: Here, @Test.";
    mc_alert_group(&n,other,sizeof(other)-1u,1);
    CHECK_EQ(REG(0x500),0,"bare prefix and mail are not mentions");
    mc_alert_group(&n,exact,sizeof(exact)-1u,1);
    CHECK_EQ(REG(0x500),1,"bot's plain exact mention also triggers");op(3,0);
    /* Variation-selector tolerance (#90: Wan11_️_ with U+FE0F vs stripped/added VS16) */
    memcpy(n.node_name,"Wan11_\xef\xb8\x8f_",11u);
    const u8 vs_strip[]="Peer: @[Wan11__] hi";
    const u8 vs_bare[]="Peer: @Wan11__!";
    const u8 vs_short[]="Peer: @Wan11__";
    const u8 vs_react[]="Peer: @[Wan11__]\xf0\x9f\x91\x8d\n00000000";
    const u8 vs_wrong[]="Peer: @[Wan11__2] hi";
    CHECK_EQ(mc_alert_group(&n,vs_wrong,sizeof(vs_wrong)-1u,1),0,"VS16 matcher still rejects prefix");
    CHECK_EQ(mc_alert_group(&n,vs_react,sizeof(vs_react)-1u,1),0,"VS16 stripped reaction stays silent");
    CHECK_EQ(mc_alert_group(&n,vs_strip,sizeof(vs_strip)-1u,1),1,"VS16 stripped bracketed mention triggers");op(3,0);
    CHECK_EQ(mc_alert_group(&n,vs_bare,sizeof(vs_bare)-1u,1),1,"VS16 stripped bare mention triggers");op(3,0);
    CHECK_EQ(mc_alert_group(&n,vs_short,sizeof(vs_short)-1u,1),1,"VS16 stripped short tail mention triggers");op(3,0);
    memcpy(n.node_name,"Wan11_\xf0\x9f\x94\xa5_",12u);
    const u8 vs_added[]="Peer: @[Wan11_\xf0\x9f\x94\xa5\xef\xb8\x8f_] hi";
    CHECK_EQ(mc_alert_group(&n,vs_added,sizeof(vs_added)-1u,1),1,"VS16 added by sender client triggers");op(3,0);
    memcpy(n.node_name,"Test",5u);
    mc_companion_init_channels();
    const u8 fetch[]={CMD_SYNC_NEXT_MESSAGE};
    while(g_msgq_count) CHECK(frame(fetch,1)>4,"drain old fixture");
    u8 wire[5u+sizeof(yes)]={9,1,1,0,0};
    memcpy(wire+5u,yes,sizeof(yes));
    memset(&pkt,0,sizeof(pkt));
    pkt.header=(MC_PT_GRP_TXT<<2)|MC_ROUTE_FLOOD;pkt.payload[0]=g_comp_channels[0].hash;
    pkt.payload_len=(u16)(1u+mc_encrypt_then_mac(g_comp_channels[0].secret,pkt.payload+1,wire,sizeof(wire)));
    CHECK_EQ(mc_companion_rx_packet(&n,&pkt,push,&ret),4,"encrypted channel mention admitted");
    CHECK_EQ(REG(0x500),1,"real group packet starts buzzer");op(3,0);
    CHECK(frame(fetch,1)>4,"mention still delivered to Android");
    CHECK_EQ(REG(0x500),0,"reading group history did not ring again");
    n.uptime_ms += 11999u; mc_alert_for_peer(&n,peer1);
    CHECK_EQ(REG(0x500),0,"lease active before wrapped deadline");op(3,0);
    ++n.uptime_ms; mc_alert_for_peer(&n,peer1);
    CHECK_EQ(REG(0x500),1,"lease expires across wrap");op(3,0);
    CHECK_EQ(mc_alert_focus_command(&n,req,sizeof(req),out,sizeof(out)),2,"renew");
    mc_alert_clear_focus();mc_alert_for_peer(&n,peer1);
    CHECK_EQ(REG(0x500),1,"disconnect restores local behavior");op(3,0);
    t_pass("DM focus, identity isolation, timed expiry, channel self-mention and disconnect");
}
#ifdef MC_ALERT_EXT_LED
static void double_flash(void) {
    const u8 cfg[]={2,2,0,255,255,255,255};
    const u8 fetch[]={CMD_SYNC_NEXT_MESSAGE};
    while(g_msgq_count) CHECK(frame(fetch,1)>4,"drain old fixture");
    u8 seed[32]={4}, contact[148]={CMD_ADD_UPDATE_CONTACT};
    mc_ed25519_from_seed(seed,n.prv_key,n.pub_key); seed[0]=22;
    mc_ed25519_from_seed(seed,peer.prv_key,peer.pub_key);
    memcpy(contact+1,peer.pub_key,32u);contact[33]=MC_ADV_TYPE_CHAT;contact[35]=OUT_PATH_UNKNOWN;
    CHECK_EQ(frame(contact,sizeof(contact)),4,"add known peer for double-flash case");
    CHECK(mc_ed25519_key_exchange(peer.prv_key,n.pub_key,shared),"shared key for double-flash case");
    cmd[2]=2u; op(1,cfg); op(3,0);
    n.uptime_ms=0xffffffc0u;
    u32 start=n.uptime_ms, rises=ext_rises;
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4,"encrypted DM admitted");
    CHECK_EQ(mc_alert_test_ext_cnf,3,"D45 PWM pin is configured");
    CHECK_EQ(EXT_REG(0x500),1,"dedicated PWM2 is running");
    CHECK_EQ(EXT_REG(0x560),EXT_LED_PIN,"only ext LED pin is selected");
    CHECK_EQ(EXT_REG(0x564)&EXT_REG(0x568)&EXT_REG(0x56c),0x80000000u,"no other PWM2 outputs");
    CHECK_EQ(EXT_REG(0x510),0,"common decoder with automatic refresh");
    CHECK_EQ(EXT_REG(0x200),1,"sequence stops at final low sample");
    CHECK_EQ(EXT_REG(0x514),0,"no hidden PWM2 repeats");
    CHECK_EQ(EXT_REG(0x524),4,"two pulses plus separator and terminal low");
    CHECK_EQ(EXT_REG(0x508),125,"125 ticks per PWM period");
    CHECK_EQ(EXT_REG(0x50c),7,"125 kHz clock from 16 MHz / 128");
    CHECK_EQ(EXT_REG(0x528),499,"500 periods per sample = 500ms");
    const u16 *samples=(const u16 *)(uintptr_t)EXT_REG(0x520);
    CHECK_EQ(samples[0],0x807d,"first constant high");
    CHECK_EQ(samples[1],0x8000,"constant low separator");
    CHECK_EQ(samples[2],0x807d,"second constant high");
    CHECK_EQ(samples[3],0x8000,"terminal dark even if CPU delayed");
    CHECK_EQ(EXT_REG(0x008),1,"DMA starts in one task");
    dwell_steps=0;mc_alert_rx_dwell(200u,dwell_delay); /* ACK deadline remains 200ms. */
    CHECK_EQ(n.uptime_ms-start,200,"same ACK budget for normal DM");
    CHECK_EQ(ext_rises-rises,1,"ACK uses one independent hardware sequence");
    mc_alert_tick(start+1450u);
    CHECK_EQ(ext_rises-rises,1,"long main-loop delay cannot alias between LED edges");
    CHECK_EQ(EXT_REG(0x500),1,"cleanup waits for PWM hardware");
    EXT_REG(0x104)=1; /* Simulate the autonomous PWM STOPPED event. */
    mc_alert_tick(start+1502u);
    CHECK_EQ(mc_alert_test_ext_cnf,2,"D45 returns high-Z after hardware completion");
    CHECK_EQ(mc_alert_wait(start+1502u),0,"no extra wake after cleanup");

    u8 req[34]={MCEP_OPCODE,MCEP_SUB_ALERT_FOCUS}, out[2];
    memcpy(req+2,peer.pub_key,32);
    n.uptime_ms=start+1600u; rises=ext_rises;
    CHECK_EQ(mc_alert_focus_command(&n,req,sizeof(req),out,sizeof(out)),2,"open DM focus");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4,"encrypted focused DM admitted");
    CHECK_EQ(REG(0x500),0,"focused DM initially silent");
    start=n.uptime_ms;dwell_steps=0;
    mc_alert_rx_dwell(200u,dwell_delay);
    CHECK_EQ(n.uptime_ms-start,200,"same ACK budget for muted DM");
    CHECK_EQ(REG(0x500),0,"buzzer fully suppressed");
    CHECK_EQ(ext_rises-rises,1,"focused DM still programs the same double flash");
    CHECK_EQ(EXT_REG(0x520),(u32)(uintptr_t)samples,"identical sample data in open chat");
    CHECK_EQ(EXT_REG(0x104),0,"stale STOPPED event cleared before playback");
    /* An audible event near the end of the earlier muted DM's flash must
     * not be muted or restart that independent double flash. */
    n.uptime_ms=start+1450u;
    mc_alert_dm(&n);
    CHECK_EQ(REG(0x500),1,"new eligible Tiny during previous mute-only flash");
    CHECK_EQ(ext_rises-rises,1,"new sound did not retrigger D45");
    EXT_REG(0x104)=1; mc_alert_tick(start+1502u);
    CHECK_EQ(mc_alert_test_ext_cnf,2,"D45 finishes on its original schedule");
    CHECK_EQ(REG(0x500),1,"new Tiny gets its full time after LED completion");
    mc_alert_tick(start+1625u);
    CHECK_EQ(REG(0x500),0,"late Tiny eventually detached");
    n.uptime_ms=start+2100u;mc_alert_dm(&n);
    mc_alert_tick(n.uptime_ms+2000u);
    CHECK_EQ(mc_alert_test_ext_cnf,2,"missing STOPPED has a bounded dark fail-safe");
    mc_alert_clear_focus();
    t_pass("D45 autonomous 500/500/500ms, encrypted focused DM, unchanged ACK budget, high-Z cleanup");
}
#endif
static void group_text_reaction_does_not_sound(void) {
    const u8 pull[] = {CMD_SYNC_NEXT_MESSAGE};
    while(g_msgq_count) CHECK(frame(pull,1)>4,"drain reaction fixtures");
    u8 cfg[]={MC_ALERT_MAX_LAYOUT,2,0,255,255,255,255};cmd[2]=MC_ALERT_MAX_LAYOUT;op(1,cfg);op(3,0);
    memset(n.node_name,0,sizeof(n.node_name)); memcpy(n.node_name,"Auditor",7);
    mc_companion_init_channels();
    const u8 wire[] = "\x11\x02\x01\0\0Peer: @[Auditor]\xf0\x9f\x91\x8d\n00000000";
    memset(&pkt,0,sizeof(pkt));
    pkt.header=(MC_PT_GRP_TXT<<2)|MC_ROUTE_FLOOD;pkt.payload[0]=g_comp_channels[0].hash;
    pkt.payload_len=(u16)(1u+mc_encrypt_then_mac(g_comp_channels[0].secret,pkt.payload+1,wire,sizeof(wire)));
    CHECK_EQ(mc_companion_rx_packet(&n,&pkt,push,&ret),4,"actual encrypted text reaction admitted");
    CHECK_EQ(REG(0x500),0,"text reaction is silent");
    CHECK(frame(pull,1)>4,"ordinary client still reads the reaction");
    const u8 legacy[] = "Peer: \xf0\x9f\x91\x8d" "@[Auditor]\n00000000";
    const u8 flag[] = "Peer: @[Auditor]\xf0\x9f\x87\xb7\xf0\x9f\x87\xba\n00000000";
    const u8 zwj[] = "Peer: @[Auditor]\xf0\x9f\x91\xa9\xe2\x80\x8d\xf0\x9f\x92\xbb\n00000000";
    const u8 keycap[] = "Peer: @[Auditor]1\xef\xb8\x8f\xe2\x83\xa3\n00000000";
    const u8 genuine[] = "Peer: @[Auditor] hello\n00000000";
    const u8 invalid_hash[] = "Peer: @[Auditor]\xf0\x9f\x91\x8d\n0000000U";
    const u8 no_prefix[] = "@[Auditor]\xf0\x9f\x91\x8d\n00000000";
    CHECK_EQ(mc_alert_group(&n,legacy,sizeof(legacy)-1u,1),0,"legacy reaction form quiet");
    CHECK_EQ(mc_alert_group(&n,flag,sizeof(flag)-1u,1),0,"flag cluster reaction quiet");
    CHECK_EQ(mc_alert_group(&n,zwj,sizeof(zwj)-1u,1),0,"single ZWJ cluster quiet");
    CHECK_EQ(mc_alert_group(&n,keycap,sizeof(keycap)-1u,1),0,"keycap cluster reaction quiet");
    CHECK_EQ(mc_alert_group(&n,genuine,sizeof(genuine)-1u,1),1,"real tagged prose with a hash still alerts");op(3,0);
    CHECK_EQ(mc_alert_group(&n,invalid_hash,sizeof(invalid_hash)-1u,1),1,"invalid hash is not a reaction");op(3,0);
    CHECK_EQ(mc_alert_group(&n,no_prefix,sizeof(no_prefix)-1u,1),1,"no channel sender, application sees normal text");op(3,0);
    CHECK_EQ(mc_alert_group(&n,no_prefix,sizeof(no_prefix)-1u,0),1,"signed room delivery is still text");op(3,0);
    t_pass("channel text reactions preserve queue and stay silent without muting true mentions");
}


static void repeat_get(u32 minutes, u32 saved) {
    CHECK_EQ(mc_alert_repeat_minutes, minutes, "repeat value");
    sync_alert_resp();
    CHECK_EQ(resp[8], saved, "repeat committed");
}

static void repeat_set(u16 minutes, u32 saved) {
    char line[32];
    u32 pos = 0u;
    fmt_str(line, &pos, "set alert.reminder ");
    if (minutes == 0u) {
        line[pos++] = '0';
    } else {
        char d[6]; u32 dn = 0u; u32 v = minutes;
        while (v > 0u) { d[dn++] = (char)('0' + (v % 10u)); v /= 10u; }
        while (dn > 0u) line[pos++] = d[--dn];
    }
    line[pos] = 0;
    CHECK_EQ(cli_send(line), 2u, "CLI repeat SET OK");
    CHECK_MEM(resp + 4u, "OK", 2u, "CLI repeat SET text");
    sync_alert_resp();
    CHECK_EQ(resp[8], saved, "repeat SET durable status");
}

static void repeat_settings(void) {
    mc_alert_store_poll(&n,&ops,BASE,scratch);
    cli_send("set alert.reminder 1441");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "1441 is invalid");
    /* Previous test built a native preferences pair, including the default. */
    repeat_get(15u,1u);
    u32 old=erases;
    repeat_set(2u,0u);
    fail_write=1;mc_alert_store_poll(&n,&ops,BASE,scratch);fail_write=0;
    repeat_get(2u,0u);
    repeat_set(2u,0u);mc_alert_store_poll(&n,&ops,BASE,scratch);
    repeat_get(2u,1u);
    CHECK(erases>old,"retry performed a write");
    old=erases;
    repeat_set(2u,1u);mc_alert_store_poll(&n,&ops,BASE,scratch);
    CHECK_EQ(erases,old,"unchanged repeat setting avoids wear");
    mc_alert_store_native(0);
    repeat_get(15u,0u);
    CHECK(mc_companion_load_mcrs_flash(&n,&ops,scratch,0),"reload native preferences");
    repeat_get(2u,1u);
    mc_alert_load_repeat("a105");
    mc_alert_load_repeat("01");
    mc_alert_load_repeat("020000");
    repeat_get(2u,1u);
    t_pass("repeat capability, wire format, bounds, failed save and persistent interval");
}

static u32 accept_delivery, sent_code, sent_len, send_attempts;
static u32 mock_ble_notify(const u8 *body, u32 len) {
    ++send_attempts;sent_len=len;sent_code=body[0];
    return accept_delivery;
}

static void repeat_delivery(void) {
    const u8 pull[]={CMD_SYNC_NEXT_MESSAGE};
    const u8 cfg[]={MC_ALERT_MAX_LAYOUT,2,0,255,255,255,255};
    const u8 ordinary[]={RESP_CODE_CHANNEL_MSG_RX,0u};
    while(g_msgq_count) CHECK(frame(pull,1u)>4u,"drain old fixture");
    cmd[2]=MC_ALERT_MAX_LAYOUT;op(1,cfg);op(3,0);
    u8 seed[32]={5}, contact[148]={CMD_ADD_UPDATE_CONTACT};
    mc_ed25519_from_seed(seed,n.prv_key,n.pub_key); seed[0]=23;
    mc_ed25519_from_seed(seed,peer.prv_key,peer.pub_key);
    memcpy(contact+1,peer.pub_key,32u);contact[33]=MC_ADV_TYPE_CHAT;contact[35]=OUT_PATH_UNKNOWN;
    CHECK_EQ(frame(contact,sizeof(contact)),4,"add known peer after flash reload");
    CHECK(mc_ed25519_key_exchange(peer.prv_key,n.pub_key,shared),"shared key after flash reload");
    repeat_set(1u,0u);
    u32 start=0xffffff00u;n.uptime_ms=start;
    CHECK(mc_companion_push_msg(ordinary,sizeof(ordinary)),"unrelated channel message admitted");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4u,"encrypted DM admitted");
    CHECK(mc_alert_queue_waiting(),"eligible queue item marked");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4u,"second eligible item admitted");
    op(3,0);
#ifdef MC_ALERT_EXT_LED
    const u32 rises=ext_rises;
#endif
    mc_alert_repeat_tick(&n,0);
    n.uptime_ms=start+59999u;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),0u,"not before interval across wrap");
    ++n.uptime_ms;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),1u,"offline repeat at interval");
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(ext_rises,rises,"repeat does not restart ext LED");
#endif
    mc_alert_repeat_tick(&n,1);
    CHECK_EQ(REG(0x500),0u,"connection cancels running repeat only");
    CHECK(mc_alert_queue_waiting(),"connection alone does not clear pending");
    CHECK_EQ(mc_companion_ui_pending_messages(),2u,"both DMs still visible");
    accept_delivery=1;
    mc_alert_ble_sync_request(n.uptime_ms,mock_ble_notify);
    CHECK(!g_comp_ble_sync_pending,"ordinary channel transferred");
    CHECK_EQ(sent_code,RESP_CODE_CHANNEL_MSG_RX,"standard channel reply");
    CHECK_EQ(sent_len,sizeof(ordinary),"unmodified wire length");
    CHECK(mc_alert_queue_waiting(),"ordinary channel transfer does not clear DM");
    accept_delivery=0;
    mc_alert_ble_sync_request(n.uptime_ms,mock_ble_notify);
    CHECK(g_comp_ble_sync_pending,"BLE admission refused");
    CHECK(mc_alert_ble_sync_poll(n.uptime_ms+20u,mock_ble_notify),
          "failure holds this reply ahead of later requests");
    CHECK_EQ(g_msgq_count,2u,"refusal leaves both messages");
    CHECK_EQ(mc_companion_ui_pending_messages(),2u,"refusal preserves badge");
    CHECK(mc_alert_queue_waiting(),"refusal leaves pending");
    accept_delivery=1;
    CHECK(!mc_alert_ble_sync_poll(n.uptime_ms+40u,mock_ble_notify),"retry accepts first DM");
    CHECK_EQ(g_msgq_count,1u,"only first DM removed");
    CHECK_EQ(mc_companion_ui_pending_messages(),1u,"retry acceptance decrements badge exactly once");
    CHECK(mc_alert_queue_waiting(),"partial drain keeps second pending");
    start=n.uptime_ms;mc_alert_repeat_tick(&n,0);
    n.uptime_ms=start+60000u;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),1u,"disconnect resumes timer with pending items");
    accept_delivery=0;
    mc_alert_ble_sync_request(0xffffff00u,mock_ble_notify);
    CHECK(g_comp_ble_sync_pending,"second DM temporarily blocked");
    const u32 attempts=send_attempts;
    accept_delivery=1;
    CHECK(!mc_alert_ble_sync_poll(0xffffff00u+500u,mock_ble_notify),"retry bounded across millis wrap");
    CHECK_EQ(send_attempts,attempts,"an expired request cannot transfer anything");
    accept_delivery=0;
    mc_alert_ble_sync_request(n.uptime_ms,mock_ble_notify);
    CHECK(g_comp_ble_sync_pending,"central request waiting");
    g_comp_ble_sync_pending=0; /* same cancellation as BLE disconnect event */
    accept_delivery=1;
    CHECK(!mc_alert_ble_sync_poll(n.uptime_ms+20u,mock_ble_notify),"old request not retried on new link");
    CHECK_EQ(g_msgq_count,1u,"disconnect retains second DM");
    CHECK_EQ(mc_companion_ui_pending_messages(),1u,"expiry/reconnect preserves remaining badge");
    mc_alert_ble_sync_request(n.uptime_ms+40u,mock_ble_notify);
    CHECK(!g_comp_ble_sync_pending,"new central request transfers second DM");
    CHECK_EQ(g_msgq_count,0u,"all admitted items transferred");
    CHECK_EQ(mc_companion_ui_pending_messages(),0u,"success on fresh pull clears the last badge");
    CHECK(!mc_alert_queue_waiting(),"accepted last pending item clears its flag");
    mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),0u,"drained pending stops the repeat");
    n.uptime_ms+=60000u;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),0u,"after drain no re-alert");
    mc_alert_ble_sync_request(n.uptime_ms,mock_ble_notify);
    CHECK(!g_comp_ble_sync_pending,"empty queue reply");
    CHECK_EQ(sent_code,RESP_CODE_NO_MORE_MSGS,"standard no-more reply");
    t_pass("offline repeat, BLE backpressure, partial drain, wraparound and sound-only playback");
}

/* Real ARM glue, with only the SoftDevice supervisor call mocked. */
extern u32 g_ble_connected, ble_txq_count, ble_rxq_count, ble_rxq_head, ble_rxq_tail;
extern u16 ble_conn_handle, ble_tx_handle;
extern u32 sd_ble_try_notify(const u8 *,u32), sd_ble_alert_has_link(void);
extern void sd_ble_alert_reset_rx(void);
static u32 hvx_calls, hvx_status, hvx_short;
u32 mc_alert_test_hvx(u32 handle, const u8 *p) {
    CHECK_EQ(handle,0x12u,"connection handle from current link");
    CHECK_EQ(rd_le16(p),0x38u,"NUS TX handle");
    CHECK_EQ(p[2],1u,"notification type");
    CHECK_EQ(p[3]|rd_le16(p+4),0u,"no flags or offset");
    u16 *len=*(u16 *const *)(p+8);
    const u8 *body=*(const u8 *const *)(p+12);
    CHECK_EQ(*len,2u,"complete queue frame passed to SoftDevice");
    CHECK_EQ(body[0],RESP_CODE_CONTACT_MSG_RX,"standard payload only");
    ++hvx_calls;
    if(hvx_short) *len=1u;
    return hvx_status;
}
static void softdevice_notify_admission(void) {
    const u8 frame[]={RESP_CODE_CONTACT_MSG_RX,42u};
    ble_conn_handle=0xffffu;g_ble_connected=0u;
    CHECK(!sd_ble_alert_has_link(),"no link before connection");
    CHECK(!sd_ble_try_notify(frame,sizeof(frame)),"no notify while disconnected");
    ble_conn_handle=0x12u;ble_tx_handle=0x38u;
    CHECK(sd_ble_alert_has_link(),"physical connection before authentication");
    CHECK(!sd_ble_try_notify(frame,sizeof(frame)),"no notify while unauthenticated");
    g_ble_connected=1u;ble_txq_count=1u;
    CHECK(!sd_ble_try_notify(frame,sizeof(frame)),"earlier normal reply given priority");
    CHECK_EQ(hvx_calls,0u,"protected path never jumps past existing notification");
    ble_txq_count=0u;
    CHECK(mc_companion_push_msg(frame,sizeof(frame)),"hold standard RF inbox frame");
    mc_alert_queue_mark_latest();
    hvx_status=19u; /* NRF_ERROR_RESOURCES */
    mc_alert_ble_sync_request(10u,sd_ble_try_notify);
    CHECK(g_comp_ble_sync_pending && mc_alert_queue_waiting(),"SoftDevice backpressure retains exact queue entry");
    hvx_status=8u; /* NRF_ERROR_INVALID_STATE (e.g. unsubscribed CCCD) */
    CHECK(mc_alert_ble_sync_poll(30u,sd_ble_try_notify),"CCCD refusal cannot acknowledge");
    hvx_status=0u;hvx_short=1u;
    CHECK(mc_alert_ble_sync_poll(50u,sd_ble_try_notify),"short admission cannot acknowledge");
    CHECK_EQ(g_msgq_count,1u,"no complete BLE admission yet");
    hvx_short=0u;ble_rxq_count=2u;ble_rxq_head=4u;ble_rxq_tail=2u;
    sd_ble_alert_reset_rx();
    CHECK_EQ(g_comp_ble_sync_pending|ble_rxq_count|ble_rxq_head|ble_rxq_tail,0u,
             "disconnect clears only pending command and old link RX");
    CHECK_EQ(g_msgq_count,1u,"disconnect leaves exact message");
    CHECK(!mc_alert_ble_sync_poll(70u,sd_ble_try_notify),"no stale push on next link");
    mc_alert_ble_sync_request(80u,sd_ble_try_notify);
    CHECK_EQ(hvx_calls,4u,"new-request transfer makes fourth mock call");
    CHECK_EQ(g_comp_ble_sync_pending|g_msgq_count,0u,"complete accepted notification consumes exact slot");
    t_pass("ARM SoftDevice notification glue: ordering, busy, CCCD, length, disconnect and re-pull (mock SVC)");
}

static void repeat_eligible_rf(void) {
    const u8 pull[]={CMD_SYNC_NEXT_MESSAGE};
    const u8 cfg[]={MC_ALERT_MAX_LAYOUT,2,0,255,255,255,255};
    memset(n.node_name,0,sizeof(n.node_name));memcpy(n.node_name,"Auditor",7u);
    cmd[2]=MC_ALERT_MAX_LAYOUT;op(1,cfg);op(3,0);
    repeat_set(1u,0u);
    const u8 ambient[]="\x11\x02\x01\0\0Peer: ordinary";
    const u8 mention[]="\x11\x02\x01\0\0Peer: @[Auditor] hello";
    memset(&pkt,0,sizeof(pkt));
    pkt.header=(MC_PT_GRP_TXT<<2)|MC_ROUTE_FLOOD;pkt.payload[0]=g_comp_channels[0].hash;
    pkt.payload_len=(u16)(1u+mc_encrypt_then_mac(g_comp_channels[0].secret,pkt.payload+1,ambient,sizeof(ambient)));
    CHECK_EQ(mc_companion_rx_packet(&n,&pkt,push,&ret),4u,"encrypted ordinary channel text admitted");
    CHECK(!mc_alert_queue_waiting(),"ordinary channel text does not arm repeat");
    pkt.payload_len=(u16)(1u+mc_encrypt_then_mac(g_comp_channels[0].secret,pkt.payload+1,mention,sizeof(mention)));
    CHECK_EQ(mc_companion_rx_packet(&n,&pkt,push,&ret),4u,"encrypted exact mention admitted");
    CHECK(mc_alert_queue_waiting(),"exact channel mention arms repeat");
    op(3,0);
    mc_alert_repeat_tick(&n,0);
    n.uptime_ms+=60000u;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),1u,"eligible mention repeats");
#ifdef MC_ALERT_EXT_LED
    const u32 rises=ext_rises;
#endif
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4u,"DM during repeat admitted");
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(ext_rises,rises+1u,"new DM gets its normal flashes during repeat");
#endif
    op(3,0);
    while(g_msgq_count) CHECK(frame(pull,1u)>4u,"drain after mention");
    const u8 ordinary[]={RESP_CODE_CONTACT_MSG_RX,0u};
    for(u32 i=0u;i<COMP_MSGQ_SLOTS;++i)
        CHECK(mc_companion_push_msg(ordinary,sizeof(ordinary)),"fill only unflagged direct slots");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),0u,"full non-evictable queue refuses DM");
    CHECK(!mc_alert_queue_waiting(),"refused DM cannot mark another item");
    while(g_msgq_count) CHECK(frame(pull,1u)>4u,"drain refusal fixture");
    t_pass("only admitted genuine RF text arms repeat, and new flashes take priority");
}

static void repeat_quiet_and_eviction(void) {
    const u8 pull[]={CMD_SYNC_NEXT_MESSAGE};
    const u8 ordinary[]={RESP_CODE_CONTACT_MSG_RX,1u}, channel[]={RESP_CODE_CHANNEL_MSG_RX,1u};
    const u8 cfg[]={0,2,0,60,0,120,0}; /* 01:00 to 02:00 */
    cmd[2]=MC_ALERT_MAX_LAYOUT;op(1,cfg);op(3,0);mc_alert_clear_focus();
    n.tz_quarter_hrs=0;n.rtc_sec=3600u;mc_timesync_note_set(&n,TIME_CLOCK_TRUSTED);
    CHECK(mc_companion_push_msg(ordinary,sizeof(ordinary)),"ordinary head");
    CHECK(mc_companion_push_msg(channel,sizeof(channel)),"channel behind head");
    mc_alert_queue_mark_latest();
    CHECK(mc_companion_push_msg(ordinary,sizeof(ordinary)),"ordinary message after tracked channel");
    mc_alert_queue_mark_latest();
    for(u32 i=3u;i<COMP_MSGQ_SLOTS;++i) CHECK(mc_companion_push_msg(ordinary,sizeof(ordinary)),"fill wrapped queue");
    CHECK(mc_companion_push_msg(ordinary,sizeof(ordinary)),"evict oldest eligible channel slot, compact ring");
    CHECK(mc_alert_queue_waiting(),"later flagged slot survives compaction");
    CHECK(frame(pull,1u)>4u,"USB ordinary first");
    CHECK(mc_alert_queue_waiting(),"USB first preserves shifted tracked slot");
    u32 start=n.uptime_ms;mc_alert_repeat_tick(&n,1);
    mc_alert_repeat_tick(&n,0);
    n.uptime_ms=start+60000u;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),0u,"quiet hours block repeat");
    n.rtc_sec=7200u;n.uptime_ms+=1000u;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),1u,"repeat resumes after quiet without backlog");
    op(3,0);
    CHECK(frame(pull,1u)>4u,"USB legacy drains shifted tracked slot");
    CHECK(!mc_alert_queue_waiting(),"evicted flag and transferred flag both gone");
    while (g_msgq_count) CHECK(frame(pull,1u)>4u,"drain channel-eviction fixture");
    CHECK_EQ(rx(MC_PT_TXT_MSG,MC_TXT_TYPE_PLAIN),4u,"new eligible message");
    op(3,0);repeat_set(0u,0u);
    mc_alert_repeat_tick(&n,0);n.uptime_ms+=120000u;mc_alert_repeat_tick(&n,0);
    CHECK_EQ(REG(0x500),0u,"zero interval means no repeat, without deleting message");
    CHECK(mc_alert_queue_waiting(),"disabling timer does not acknowledge the message");
    accept_delivery=1;
    CHECK(mc_companion_send_next_msg(mock_ble_notify),"regular BLE pulls flagged head after disabling reminder");
    CHECK(sent_len>0u && sent_len<=COMP_MAX_FRAME_SIZE,"metadata masked on regular BLE pull");
    CHECK_EQ(mc_companion_ui_pending_messages(),0u,"regular BLE decrements badge after repeat is disabled");
    t_pass("quiet-hours resume, queue eviction and disabled reminders");
}

static void cli_control(void) {
    restrict_to_prefs = 0u;
    memset(flash, 255, sizeof(flash));
    u8 id[96] = {1};
    const u8 pref[] = "name=CliNode\n";
    CHECK(mc_storage_save_pair_safe(&ops, BASE, BASE + 0x1000u, id, sizeof(id)), "save id");
    CHECK(mc_storage_save_pair_safe(&ops, BASE + 0x2000u, BASE + 0x3000u, pref, sizeof(pref) - 1u), "save prefs");
    CHECK(mc_companion_load_mcrs_flash(&n, &ops, scratch, 0), "load native flash");
    CHECK_EQ(mc_alert_store_enabled(), 1u, "native store enabled");
    restrict_to_prefs = 1u;
    g_cli_prefs.prefs_dirty = 0u;
    g_comp_gps_dirty = 0u;
    g_comp_contacts_dirty = 0u;
    g_comp_channels_dirty = 0u;

    /* Reset alert state via CLI off */
    cli_send("alert off");
    mc_alert_store_poll(&n, &ops, BASE, scratch);
    CHECK_EQ(cli_send("get prefs.status"), 7u, "prefs.status starts clean");
    CHECK_MEM(resp + 4u, "> clean", 7u, "clean before alert change");

    u32 r = cli_send("alert help");
    CHECK(r > 10u && memcmp(resp + 4u, "> alert ", 8u) == 0, "alert help");

    r = cli_send("alert test");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "alert test rejected when off");

    CHECK_EQ(cli_send("set alert.led stock"), 2u, "set alert.led stock");
    CHECK_MEM(resp + 4u, "OK", 2u, "set alert.led OK");
    CHECK_EQ(g_cli_prefs.prefs_dirty, 0u, "set alert.* does not dirty full prefs");
    CHECK_EQ(cli_send("get prefs.status"), 9u, "prefs.status pending");
    CHECK_MEM(resp + 4u, "> pending", 9u, "alert pending visible in prefs.status");

    CHECK_EQ(cli_send("01|get alert.led"), 10u, "prefixed get alert.led");
    CHECK_MEM(resp + 4u, "01|> stock", 10u, "prefixed reply");

#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(cli_send("set alert.led ext"), 2u, "set alert.led ext");
    CHECK_MEM(resp + 4u, "OK", 2u, "ext LED accepted");
    CHECK_EQ(cli_send("get alert.led"), 5u, "get alert.led ext");
    CHECK_MEM(resp + 4u, "> ext", 5u, "ext LED readback");
#else
    r = cli_send("set alert.led ext");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "ext LED rejected without HW");
#endif
    r = cli_send("set alert.led bogus");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "invalid LED rejected");

    CHECK_EQ(cli_send("set alert.tone bridge"), 2u, "set alert.tone bridge");
    CHECK_MEM(resp + 4u, "OK", 2u, "bridge tone OK");
    CHECK_EQ(cli_send("get alert.buzzer"), 8u, "get alert.buzzer alias");
    CHECK_MEM(resp + 4u, "> bridge", 8u, "buzzer alias readback");
    CHECK_EQ(cli_send("set alert.buzzer single"), 2u, "set alert.buzzer alias");
    CHECK_MEM(resp + 4u, "OK", 2u, "single tone OK");
    r = cli_send("set alert.tone nope");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "invalid tone rejected");

    CHECK_EQ(cli_send("set alert.pattern two"), 2u, "set alert.pattern two");
    CHECK_MEM(resp + 4u, "OK", 2u, "pattern two OK");
    CHECK_EQ(cli_send("get alert.pattern"), 5u, "get alert.pattern");
    CHECK_MEM(resp + 4u, "> two", 5u, "pattern two readback");
    CHECK_EQ(cli_send("set alert.pattern tiny"), 2u, "set alert.pattern tiny");
    CHECK_MEM(resp + 4u, "OK", 2u, "pattern tiny OK");
    r = cli_send("set alert.pattern 9");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "invalid pattern rejected");

    CHECK_EQ(cli_send("set alert.quiet 22:00-07:00"), 2u, "set alert.quiet");
    CHECK_MEM(resp + 4u, "OK", 2u, "quiet hours OK");
    CHECK_EQ(cli_send("get alert.quiet"), 13u, "get alert.quiet");
    CHECK_MEM(resp + 4u, "> 22:00-07:00", 13u, "quiet hours readback");
    CHECK_EQ(cli_send("set alert.quiet 9:30 18:15"), 2u, "set alert.quiet space sep");
    CHECK_EQ(cli_send("get alert.quiet"), 13u, "get alert.quiet normalized");
    CHECK_MEM(resp + 4u, "> 09:30-18:15", 13u, "quiet normalized HH:MM");
    r = cli_send("set alert.quiet 10:00-10:00");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "equal quiet start/end rejected");
    r = cli_send("set alert.quiet 25:00-07:00");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "invalid hour rejected");

    CHECK_EQ(cli_send("set alert.reminder 25"), 2u, "set alert.reminder 25");
    CHECK_MEM(resp + 4u, "OK", 2u, "reminder 25 OK");
    CHECK_EQ(cli_send("get alert.reminder"), 8u, "get alert.reminder");
    CHECK_MEM(resp + 4u, "> 25 min", 8u, "reminder readback");
    r = cli_send("set alert.reminder 1441");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "reminder >1440 rejected");

    /* Preview and stop via CLI */
    n.uptime_ms = 5000u;
    CHECK_EQ(cli_send("alert test"), 2u, "alert test");
    CHECK_MEM(resp + 4u, "OK", 2u, "alert test OK");
    CHECK(mc_alert_wait(5000u) > 0u, "alert test active");
    CHECK_EQ(cli_send("alert stop"), 2u, "alert stop");
    CHECK_MEM(resp + 4u, "OK", 2u, "alert stop OK");
    CHECK_EQ(mc_alert_wait(5000u), 0u, "alert stop silenced");

    /* Persist via store poll and reload across reboot */
    mc_alert_store_poll(&n, &ops, BASE, scratch);
    CHECK_EQ(cli_send("get prefs.status"), 7u, "prefs.status clean after poll");
    CHECK_MEM(resp + 4u, "> clean", 7u, "prefs.status clean");
    r = cli_send("get alert");
    CHECK(r > 20u && memcmp(resp + 4u + r - 7u, "saved:1", 7u) == 0, "get alert shows saved:1");

    u8 saved_cfg[MC_ALERT_CFG_LEN];
    memcpy(saved_cfg, mc_alert_config, sizeof(saved_cfg));
    memset(mc_alert_config, 0, sizeof(mc_alert_config));
    mc_alert_repeat_minutes = 0u;
    CHECK(mc_companion_load_mcrs_flash(&n, &ops, scratch, 0), "reload flash");
    CHECK_MEM(mc_alert_config, saved_cfg, sizeof(saved_cfg), "CLI profile persisted across reboot");
    CHECK_EQ(mc_alert_repeat_minutes, 25u, "CLI reminder persisted across reboot");

    /* alert off disables LED & tone while preserving quiet hours */
    CHECK_EQ(cli_send("alert off"), 2u, "alert off");
    CHECK_EQ(mc_alert_config[0], 0u, "alert off clears LED");
    CHECK_EQ(mc_alert_config[1], 0u, "alert off clears tone");
    CHECK_EQ(cli_send("get alert.quiet"), 13u, "alert off preserves quiet hours");
    CHECK_EQ(cli_send("set alert.quiet off"), 2u, "set alert.quiet off");
    CHECK_EQ(cli_send("get alert.quiet"), 5u, "quiet off readback");
    CHECK_MEM(resp + 4u, "> off", 5u, "quiet off text");
    CHECK_EQ(cli_send("set alert.reminder off"), 2u, "set alert.reminder off");
    CHECK_EQ(cli_send("get alert.reminder"), 5u, "reminder off readback");
    CHECK_MEM(resp + 4u, "> off", 5u, "reminder off text");
    t_pass("CLI alert control, validation, preview/stop and flash persistence");
}

int test_main(void) {
    protocol();preview();quiet();admission();storage();
#ifdef MC_ALERT_EXT_LED
    ext_led_v2();
#endif
    base_sound();
    notice_routing();
#ifdef MC_ALERT_EXT_LED
    double_flash();
    blank_native_prefs();
#endif
    group_text_reaction_does_not_sound();
    repeat_settings();
    repeat_delivery();
    softdevice_notify_admission();
    repeat_eligible_rf();
    repeat_quiet_and_eviction();
    cli_control();
    return 0;
}
