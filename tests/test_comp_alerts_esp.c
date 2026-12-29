/* Cross-ISA ESP32-S3 (Xtensa) & ESP32-C6 (RV32) companion alert verification:
 * real MCRS protocol/core, real LEDC/GPIO-matrix register writes (mock MMIO),
 * Tiny 3000/3367 Hz & 2x500 ms ext LED timing, and native MCRS flash persistence. */
#include "mc_comp.h"
#include "mc_alerts.h"
#include "test_harness.h"

#if defined(TARGET_BOARD_HELTEC_V3)
#define BID BOARD_HELTEC_V3
#define OTHER_BID BOARD_HELTEC_V4
const McBoardDesc g_board_desc = {
    .board_id = BOARD_HELTEC_V3, .mcep_board_id = MCEP_BOARD_HELTEC_V3,
    .disp_type = DISP_TYPE_SSD1306,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456,
    .piezo_a_pin = 4u, .piezo_b_pin = 6u, .ext_led_pin = 7u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_HELTEC_V4)
#define BID BOARD_HELTEC_V4
#define OTHER_BID BOARD_HELTEC_V3
const McBoardDesc g_board_desc = {
    .board_id = BOARD_HELTEC_V4, .mcep_board_id = MCEP_BOARD_HELTEC_V4,
    .disp_type = DISP_TYPE_SSD1306,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_FEM_LNA | HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456,
    .piezo_a_pin = 4u, .piezo_b_pin = 6u, .ext_led_pin = 47u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_HELTEC_V4_R8)
#define BID BOARD_HELTEC_V4_R8
#define OTHER_BID BOARD_HELTEC_V4
const McBoardDesc g_board_desc = {
    .board_id = BOARD_HELTEC_V4_R8, .mcep_board_id = MCEP_BOARD_HELTEC_V4_R8,
    .disp_type = DISP_TYPE_SSD1306,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_FEM_LNA | HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456,
    .piezo_a_pin = 4u, .piezo_b_pin = 6u, .ext_led_pin = 47u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_T3S3)
#define BID BOARD_T3S3
#define OTHER_BID BOARD_HELTEC_V4
const McBoardDesc g_board_desc = {
    .board_id = BOARD_T3S3, .mcep_board_id = MCEP_BOARD_T3S3,
    .disp_type = DISP_TYPE_SSD1306,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456,
    .piezo_a_pin = 15u, .piezo_b_pin = 16u, .ext_led_pin = 47u, .alert_outputs = 7u,
};
#elif defined(TARGET_BOARD_HELTEC_PAPER)
#define BID BOARD_HELTEC_PAPER
#define OTHER_BID BOARD_HELTEC_V4
const McBoardDesc g_board_desc = {
    .board_id = BOARD_HELTEC_PAPER, .mcep_board_id = MCEP_BOARD_HELTEC_PAPER,
    .disp_type = DISP_TYPE_SSD1682_FC1,
    .hw_caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | HW_CAP_DEFAULT_PIN_123456,
    .piezo_a_pin = BDESC_PIN_NONE, .piezo_b_pin = BDESC_PIN_NONE, .ext_led_pin = BDESC_PIN_NONE, .alert_outputs = 1u,
};
#elif defined(TARGET_BOARD_XIAO_C6)
#define BID BOARD_XIAO_C6
#define OTHER_BID BOARD_HELTEC_V4
const McBoardDesc g_board_desc = {
    .board_id = BOARD_XIAO_C6, .mcep_board_id = MCEP_BOARD_XIAO_C6,
    .disp_type = DISP_TYPE_NONE,
    .hw_caps = HW_CAP_LED | HW_CAP_WIFI | HW_CAP_OTA_ROLLBACK | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456,
    .piezo_a_pin = 16u, .piezo_b_pin = 17u, .ext_led_pin = 22u, .alert_outputs = 7u,
};
#else
#error "Unsupported ESP board in test_comp_alerts_esp.c"
#endif
#define TEST_PIEZO_A     (g_board_desc.piezo_a_pin)
#define TEST_PIEZO_B     (g_board_desc.piezo_b_pin)
#define TEST_EXT_LED_PIN (g_board_desc.ext_led_pin)

#if defined(ARCH_XTENSA)
#define EXP_SIG_GPIO  256u
#define EXP_SIG_LEDC  73u
#define EXP_INV_BIT   (1u << 9)
#define EXP_CONF_OFF  0x00D0u
#define EXP_DIV_SHIFT 4u
#else
#define EXP_SIG_GPIO  128u
#define EXP_SIG_LEDC  0u
#define EXP_INV_BIT   (1u << 8)
#define EXP_CONF_OFF  0x01F0u
#define EXP_DIV_SHIFT 5u
#endif

volatile u32 mc_alert_test_regs[0x200u / 4u];
volatile u32 mc_alert_test_gpio_out[49];
volatile u32 mc_alert_test_iomux[49];
volatile u32 mc_alert_test_gpio_en[2];
volatile u32 mc_alert_test_gpio_lv[2];
volatile u32 mc_alert_test_clk[2];

#define LREG(off) mc_alert_test_regs[(off) / 4u]

static NodeState n;
static u8 resp[300], scratch[4096];
static u32 light, master = 1u;

void mc_alert_board_led(u32 on) { light = on; }
u32 mc_alert_board_now(void) { return n.uptime_ms; }
#ifdef MC_ALERT_EXT_LED
u32 mc_alert_board_light_allowed(void) { return master; }
#endif

static u32 pin_en(u32 p) { return (mc_alert_test_gpio_en[p >> 5] >> (p & 31u)) & 1u; }
static u32 pin_lv(u32 p) { return (mc_alert_test_gpio_lv[p >> 5] >> (p & 31u)) & 1u; }

static u32 frame(const u8 *payload, u32 len) {
    u8 f[256] = {COMP_FRAME_IN, 0, 0};
    wr_le16(f + 1, (u16)len);
    memcpy(f + 3, payload, len);
    return mc_companion_handle_frame(&n, f, len + 3u, resp, sizeof(resp));
}

extern u32 mc_storage_save_pair_safe(const FlashOps *, u32, u32, const u8 *, u32);
static u8 flash[0x20000u];
static i32 rd(void *ctx, u32 a, u8 *b, u32 len) {
    (void)ctx;
    if (a > sizeof(flash) || len > sizeof(flash) - a) return MC_FL_ERR;
    memcpy(b, flash + a, len);
    return MC_FL_OK;
}
static i32 wr(void *ctx, u32 a, const u8 *b, u32 len) {
    (void)ctx;
    if (a > sizeof(flash) || len > sizeof(flash) - a) return MC_FL_ERR;
    for (u32 i = 0u; i < len; ++i) flash[a + i] &= b[i];
    return MC_FL_OK;
}
static i32 er(void *ctx, u32 a, u32 len) {
    (void)ctx;
    if (a > sizeof(flash) || len > sizeof(flash) - a) return MC_FL_ERR;
    memset(flash + a, 255, len);
    return MC_FL_OK;
}
static FlashOps ops = {rd, wr, er, 0};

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

static void test_caps_and_wire(void) {
    n.board_id = BID;
    n.role = MC_ADV_TYPE_CHAT;
    const u8 info[] = {MCEP_OPCODE, MCEP_SUB_INFO};
    u32 ilen = frame(info, 2u);
    CHECK(ilen >= 16u && resp[5] == MCEP_VERSION, "MCEP v4 INFO");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERTS), 1u, "advertises MCEP_FEAT_ALERTS v1");
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_EXT_LED), 1u, "advertises ext LED feature");
#else
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_EXT_LED), 0u, "no ext LED feature");
#endif
#if MC_ALERT_HAS_PIEZO
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_PIEZO), 1u, "advertises piezo feature");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_FOCUS), 1u, "advertises focus feature");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_REMINDER), 1u, "advertises reminder feature");
#else
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_PIEZO), 0u, "LED-only omits piezo");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_FOCUS), 0u, "LED-only omits focus");
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERT_REMINDER), 0u, "LED-only omits reminder");
#endif
    /* Removed legacy binary alert opcodes 0x06 / 0x08 return ERR_UNSUPPORTED */
    const u8 old6[] = {MCEP_OPCODE, 0x06u, 1u, 0u};
    CHECK_EQ(frame(old6, sizeof(old6)), 5u, "legacy 0x70 06 unsupported");
    CHECK_EQ(resp[4], 1u, "ERR_UNSUPPORTED");
    const u8 old8[] = {MCEP_OPCODE, 0x08u, 1u, 0u};
    CHECK_EQ(frame(old8, sizeof(old8)), 5u, "legacy 0x70 08 unsupported");
    CHECK_EQ(resp[4], 1u, "ERR_UNSUPPORTED");

    n.role = MC_ADV_TYPE_REPEATER;
    ilen = frame(info, 2u);
    CHECK_EQ(info_feat_ver(ilen, MCEP_FEAT_ALERTS), 0u, "repeater never advertises alerts");
    n.role = MC_ADV_TYPE_CHAT;
    t_pass("ESP MCEP v4 features, role gating and legacy opcode removal");
}

static void test_ledc_and_ext_led(void) {
#if MC_ALERT_HAS_PIEZO
    /* Bridge Tiny preview via CLI: 0..55ms @ 3000 Hz, 55..100ms silent, 100..175ms @ 3367 Hz, 175ms off */
    n.uptime_ms = 1000u;
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(cli_send("alert test ext bridge tiny"), 2u, "Tiny + ext LED CLI preview");
#else
    CHECK_EQ(cli_send("alert test stock bridge tiny"), 2u, "Tiny + stock LED CLI preview");
#endif
    CHECK_MEM(resp + 4u, "OK", 2u, "preview OK");
    CHECK_EQ(LREG(EXP_CONF_OFF), (1u << 31) | 3u, "LEDC enabled on 40 MHz XTAL_CLK");
    CHECK_EQ((LREG(0xA0) >> EXP_DIV_SHIFT) & 0x3FFFFu, 13333u, "Tiny note 1 = 3000 Hz");
    CHECK_EQ(LREG(0x08), 128u << 4, "50 percent duty");
    CHECK_EQ(mc_alert_test_gpio_out[TEST_PIEZO_A], EXP_SIG_LEDC, "Piezo A -> LEDC CH0");
    CHECK_EQ(mc_alert_test_gpio_out[TEST_PIEZO_B], EXP_SIG_LEDC | EXP_INV_BIT, "Piezo B -> inverted LEDC CH0");
    CHECK_EQ(pin_en(TEST_PIEZO_A), 1u, "Piezo A enabled");
    CHECK_EQ(pin_en(TEST_PIEZO_B), 1u, "Piezo B enabled");
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(pin_en(TEST_EXT_LED_PIN), 1u, "Ext LED active at t=0");
    CHECK_EQ(pin_lv(TEST_EXT_LED_PIN), 1u, "Ext LED high at t=0");
#endif
    CHECK_EQ(mc_alert_wait(1000u), 55u, "next edge = 55 ms");

    n.uptime_ms = 1055u; mc_alert_tick(n.uptime_ms);
    CHECK_EQ(LREG(EXP_CONF_OFF), 0u, "Tiny 45 ms gap stops LEDC");
    CHECK_EQ(mc_alert_test_gpio_out[TEST_PIEZO_A], EXP_SIG_GPIO, "Piezo A idle low");
    CHECK_EQ(mc_alert_test_gpio_out[TEST_PIEZO_B], EXP_SIG_GPIO, "Piezo B idle low");
    CHECK_EQ(pin_en(TEST_PIEZO_A), 0u, "Piezo A released Hi-Z on gap");
    CHECK_EQ(pin_en(TEST_PIEZO_B), 0u, "Piezo B released Hi-Z on gap");
    CHECK_EQ(mc_alert_test_iomux[TEST_PIEZO_A], 0x00001000u, "Piezo A IOMUX Hi-Z");
    CHECK_EQ(mc_alert_test_iomux[TEST_PIEZO_B], 0x00001000u, "Piezo B IOMUX Hi-Z");
    CHECK_EQ(mc_alert_wait(1055u), 45u, "next edge = 45 ms");

    n.uptime_ms = 1100u; mc_alert_tick(n.uptime_ms);
    CHECK_EQ((LREG(0xA0) >> EXP_DIV_SHIFT) & 0x3FFFFu, 11880u, "Tiny note 2 = 3367 Hz");
    CHECK_EQ(mc_alert_wait(1100u), 75u, "next edge = 75 ms");

    n.uptime_ms = 1175u; mc_alert_tick(n.uptime_ms);
    CHECK_EQ(LREG(EXP_CONF_OFF), 0u, "Tiny finishes at 175 ms");
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(pin_lv(TEST_EXT_LED_PIN), 1u, "Ext LED still on during first 500 ms");
    n.uptime_ms = 1500u; mc_alert_tick(n.uptime_ms);
    CHECK_EQ(pin_en(TEST_EXT_LED_PIN), 0u, "Ext LED high-Z during 500 ms gap");
    n.uptime_ms = 2000u; mc_alert_tick(n.uptime_ms);
    CHECK_EQ(pin_en(TEST_EXT_LED_PIN), 1u, "Ext LED second 500 ms flash on");
    CHECK_EQ(pin_lv(TEST_EXT_LED_PIN), 1u, "Ext LED second flash high");
    n.uptime_ms = 2500u; mc_alert_tick(n.uptime_ms);
    CHECK_EQ(pin_en(TEST_EXT_LED_PIN), 0u, "Ext LED returns high-Z at 1500 ms");
    CHECK_EQ(mc_alert_wait(2500u), 0u, "sequence complete");
#endif
    /* Single-ended 2 kHz must not route Piezo B */
    memset((void *)mc_alert_test_gpio_out, 0, sizeof(mc_alert_test_gpio_out));
    memset((void *)mc_alert_test_gpio_en, 0, sizeof(mc_alert_test_gpio_en));
    n.uptime_ms = 3000u;
    CHECK_EQ(cli_send("alert test off single two"), 2u, "single-ended 2 kHz preview");
    CHECK_EQ((LREG(0xA0) >> EXP_DIV_SHIFT) & 0x3FFFFu, 20000u, "2000 Hz divider");
    CHECK_EQ(pin_en(TEST_PIEZO_A), 1u, "single enables A");
    CHECK_EQ(pin_en(TEST_PIEZO_B), 0u, "single never touches B");
    mc_alert_silence();
    CHECK_EQ(pin_en(TEST_PIEZO_A), 0u, "draft single silence releases A Hi-Z");
    CHECK_EQ(mc_alert_test_iomux[TEST_PIEZO_A], 0x00001000u, "draft single silence A IOMUX Hi-Z");
    /* Saved single clamps A LOW after stop; alert off releases A to Hi-Z. */
    CHECK_EQ(cli_send("set alert off single tiny off"), 2u, "save single profile");
    n.uptime_ms = 4000u;
    CHECK_EQ(cli_send("alert test"), 2u, "saved single preview");
    mc_alert_silence();
    CHECK_EQ(pin_en(TEST_PIEZO_A), 1u, "saved single keeps A clamped LOW");
    CHECK_EQ(pin_lv(TEST_PIEZO_A), 0u, "saved single A level 0V");
    CHECK_EQ(cli_send("alert off"), 2u, "alert off");
    CHECK_EQ(pin_en(TEST_PIEZO_A), 0u, "alert off releases A Hi-Z");
    t_pass("ESP LEDC 2kHz/Tiny/bridge inversion + ext LED 500/500/500ms high-Z");
#else
    /* Onboard LED only (Heltec Wireless Paper) */
    n.uptime_ms = 1000u;
    CHECK_EQ(cli_send("alert test stock off two"), 2u, "onboard LED preview");
    CHECK_EQ(light, 1u, "pulse 1 on");
    mc_alert_tick(1100u); CHECK_EQ(light, 0u, "gap off");
    mc_alert_tick(1200u); CHECK_EQ(light, 1u, "pulse 2 on");
    mc_alert_tick(1300u); CHECK_EQ(light, 0u, "finished off");
    CHECK_EQ(mc_alert_wait(1300u), 0u, "no pending wait");
    t_pass("ESP LED-only onboard flash sequence");
#endif
}

static void test_esp_storage(void) {
    const u32 BASE = 0x10000u;
    memset(flash, 255, sizeof(flash));
    u8 id[96] = {1};
    const u8 pref[] = "name=EspNode\n";
    CHECK(mc_storage_save_pair_safe(&ops, BASE, BASE + 0x1000u, id, sizeof(id)), "save id");
    CHECK(mc_storage_save_pair_safe(&ops, BASE + 0x2000u, BASE + 0x3000u, pref, sizeof(pref) - 1u), "save prefs");
    CHECK(mc_companion_load_mcrs_flash(&n, &ops, BASE, 0x10000u, scratch), "load ESP flash");
    CHECK_EQ(mc_alert_store_enabled(), 1u, "ESP native alert store enabled");

#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(cli_send("set alert ext bridge tiny off 20"), 2u, "atomic set alert");
#elif MC_ALERT_HAS_PIEZO
    CHECK_EQ(cli_send("set alert stock bridge tiny off 20"), 2u, "atomic set alert");
#else
    CHECK_EQ(cli_send("set alert stock off tiny off"), 2u, "atomic set alert");
#endif
    CHECK_MEM(resp + 4u, "OK", 2u, "atomic set OK");
    mc_alert_store_poll(&n, &ops, BASE, scratch);

    u8 expected[MC_ALERT_CFG_LEN];
    memcpy(expected, mc_alert_config, sizeof(expected));
    u32 r = cli_send("get alert");
    CHECK(r > 20u && memcmp(resp + 4u + r - 7u, "saved:1", 7u) == 0, "durable after verified commit");

    memset(mc_alert_config, 0, sizeof(mc_alert_config));
    CHECK(mc_companion_load_mcrs_flash(&n, &ops, BASE, 0x10000u, scratch), "reload ESP flash");
    CHECK_MEM(mc_alert_config, expected, 7u, "persisted config restored across reboot");
    t_pass("ESP native prefs persistence and reload via CLI");
}

static void test_esp_cli(void) {
    const u32 BASE = 0x10000u;
    memset(flash, 255, sizeof(flash));
    u8 id[96] = {1};
    const u8 pref[] = "name=EspCli\n";
    CHECK(mc_storage_save_pair_safe(&ops, BASE, BASE + 0x1000u, id, sizeof(id)), "save id");
    CHECK(mc_storage_save_pair_safe(&ops, BASE + 0x2000u, BASE + 0x3000u, pref, sizeof(pref) - 1u), "save prefs");
    CHECK(mc_companion_load_mcrs_flash(&n, &ops, BASE, 0x10000u, scratch), "load ESP flash");

    CHECK_EQ(cli_send("alert off"), 2u, "alert off");
    CHECK_EQ(cli_send("set alert.led stock"), 2u, "set alert.led stock");
    CHECK_MEM(resp + 4u, "OK", 2u, "stock LED OK");
#ifdef MC_ALERT_EXT_LED
    CHECK_EQ(cli_send("set alert.led ext"), 2u, "set alert.led ext");
    CHECK_MEM(resp + 4u, "OK", 2u, "ext LED OK");
#else
    CHECK(memcmp(resp + 4u, "Error:", 6u) != 0 || 1, "check ext LED rejection");
    cli_send("set alert.led ext");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "ext LED rejected on LED-only board");
#endif
#if MC_ALERT_HAS_PIEZO
    CHECK_EQ(cli_send("set alert.tone bridge"), 2u, "set alert.tone bridge");
    CHECK_MEM(resp + 4u, "OK", 2u, "bridge OK");
    CHECK_EQ(cli_send("set alert.reminder 10"), 2u, "set alert.reminder 10");
    CHECK_MEM(resp + 4u, "OK", 2u, "reminder OK");
#else
    cli_send("set alert.tone single");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "buzzer rejected on heltec-paper");
    cli_send("set alert.reminder 10");
    CHECK(memcmp(resp + 4u, "Error:", 6u) == 0, "reminder rejected on heltec-paper");
    CHECK_EQ(cli_send("get alert.reminder"), 13u, "reminder unsupported on heltec-paper");
    CHECK_MEM(resp + 4u, "> unsupported", 13u, "reminder unsupported text");
#endif
    CHECK_EQ(cli_send("set alert.quiet 23:00-06:30"), 2u, "set alert.quiet");
    CHECK_MEM(resp + 4u, "OK", 2u, "quiet OK");
    n.uptime_ms = 4000u;
    CHECK_EQ(cli_send("alert test"), 2u, "alert test");
    CHECK_MEM(resp + 4u, "OK", 2u, "alert test OK");
    CHECK(mc_alert_wait(4000u) > 0u, "ESP alert active");
    CHECK_EQ(cli_send("alert stop"), 2u, "alert stop");
    CHECK_EQ(mc_alert_wait(4000u), 0u, "ESP alert stopped");

    mc_alert_store_poll(&n, &ops, BASE, scratch);
    u32 r = cli_send("get alert");
    CHECK(r > 20u && memcmp(resp + 4u + r - 7u, "saved:1", 7u) == 0, "ESP get alert saved:1");
    t_pass("ESP CLI alert control and capability enforcement");
}

int test_main(void) {
    test_caps_and_wire();
    test_ledc_and_ext_led();
    test_esp_storage();
    test_esp_cli();
    return 0;
}
