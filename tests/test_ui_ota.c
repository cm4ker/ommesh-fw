/* ============================================================================
 * Unified Freestanding C Mock-Free UI + OTA Screens Test Suite (ARM/RV32/Xtensa)
 * Links directly against arch/<isa>/proto/sensors_gps_ui.S
 * ============================================================================ */
#include "test_harness.h"

/* UI global symbols expected by sensors_gps_ui.S */
u32 g_ui_msg_count;
ALIGN4 u8  g_ui_msg_ring[UI_MSG_RING_CAP * UI_MSG_STRIDE];
u8  g_ui_ota_state;
u8  g_ui_ota_decision;
u8  g_ui_ota_chk;
u8  g_ui_adv_feedback;
u32 g_ui_ota_done;
u32 g_ui_ota_total;
u32 g_ui_ota_err;
ALIGN4 u8  g_ui_ota_ver[32];
ALIGN4 u8  g_ui_ota_src[24];
u8  g_ui_gps_sats;
u8  g_ui_gps_valid;
i32 g_ui_noise_dbm;
i32 g_ui_last_rssi;
u32 g_ui_air_tx_permille;
u32 g_ui_air_rx_permille;
u32 g_ui_duty_pct;
u32 g_ui_sleep_pct;
ALIGN4 u8  g_comp_contacts[64 * 152];
u32 g_comp_contact_cnt;
u32 g_comp_ui_show_clock;
i32 g_comp_tz_sec;
ALIGN4 u8  g_ui_spool_info[24];
ALIGN4 u8  g_ui_catchup_info[32];
extern u32 g_ui_msg_seen __attribute__((weak));
extern u32 mc_ui_format_state(const void *node, u8 *out, u32 cap);

extern u32 mc_ui_btn_event(void *ctx, u32 pressed, u32 now_ms);
extern u32 mc_ui_on_button(void *ui, u32 intent, u32 role, u32 now_ms);
extern u32 mc_ui_render_surface(void *ui, void *node, u32 now_ms, u8 *buf, u32 mode);
extern u32 mc_ui_render_last_band(u32 mode, u32 y0, u32 y1, u8 *buf);
extern u32 mc_ui_handle_screen_bin(const void *node, const u8 *in, u32 n, u8 *out, u32 cap);
extern void mc_ui_apply_screen_mode(void *ui, u8 *applied_mode, u8 sm, u32 is_epd, u32 now_ms);
extern u32 mc_ui_is_screen_lit(const void *ui, u32 now_ms);
extern void mc_ui_apply_screen_prefs(void *ui, u16 timeout_s, u8 home_page, u32 now_ms);
extern void mc_ui_wake_to_home(void *ui, u32 now_ms);
extern void mc_ui_msg_next(void);
extern char *ui_fmt_msg_ts_ex(char *p, const void *node, u32 msg_ts, u32 compact);
extern char *ui_fmt_rx_err_pct(char *p, const void *node);
extern char *ui_fmt_airtime_val(char *p);

extern u32 mc_ui_render(void *ui, void *node, u32 now_ms, u8 *fb);
/* Canonical McUiState offsets: lit_until=+12, mode=+24, page_idx=+25, role=+27, manual_off=+32 */
static void ui_set_mode(u8 *ui, u32 mode)    { ui[24] = (u8)mode; }
static void ui_set_page(u8 *ui, u32 page)    { ui[25] = (u8)page; }
static u32  ui_get_page(const u8 *ui)        { return ui[25]; }
static void ui_set_lit_until(u8 *ui, u32 ms) { wr_le32(ui + 12, ms); }
static void ui_set_manual_off(u8 *ui, u32 v) { ui[32] = (u8)v; }
static void ui_set_role(u8 *ui, u8 *node, u32 role) { ui[27] = (u8)role; node[NODE_OFF_ROLE] = (u8)role; }
static u32  ui_call_render(u8 *ui, u8 *node, u32 ms, u8 *fb) { return mc_ui_render(ui, node, ms, fb); }
static u32  ui_call_btn(u8 *ui, u32 intent, u32 role, u32 ms) { return mc_ui_on_button(ui, intent, role, ms); }
static u32  ui_call_surface(u8 *ui, u8 *node, u32 ms, u8 *buf, u32 mode) { return mc_ui_render_surface(ui, node, ms, buf, mode); }

static ALIGN4 u8 t_node[NODE_STRUCT_SIZE];
static ALIGN4 u8 t_ui[64];
static ALIGN4 u8 t_fb1[1024];
static ALIGN4 u8 t_fb2[1024];
static ALIGN4 u8 t_surf[65536];

static void reset_all(void) {
    memset(t_node, 0, sizeof(t_node));
    memset(t_ui, 0, sizeof(t_ui));
    g_ui_msg_count = 0;
    memset(g_ui_msg_ring, 0, sizeof(g_ui_msg_ring));
    g_ui_ota_state = 0;
    g_ui_ota_decision = 0;
    g_ui_ota_chk = 0;
    g_ui_adv_feedback = 0;
    g_ui_ota_done = 0;
    g_ui_ota_total = 0;
    g_ui_ota_err = 0;
    memset(g_ui_ota_ver, 0, sizeof(g_ui_ota_ver));
    memset(g_ui_ota_src, 0, sizeof(g_ui_ota_src));
    g_ui_gps_valid = 0;
    g_ui_gps_sats = 0;
    g_comp_contact_cnt = 0;
    memset(g_ui_spool_info, 0, sizeof(g_ui_spool_info));
    memset(g_ui_catchup_info, 0, sizeof(g_ui_catchup_info));
}

int test_main(void) {
    /* 1. Button intents + OLED dual-color-safe y=13 divider & y=16 clean gap + Companion/Repeater split */
    reset_all();
    mc_ui_btn_event(t_ui, 1, 0);
    mc_ui_btn_event(t_ui, 0, 80);
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 400), 1, "btn_click_next");

    mc_ui_btn_event(t_ui, 1, 1000);
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 2005), 3, "btn_hold_act");
    /* Release long press + noisy break-bounce must not fabricate a click */
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 2100), 0, "btn_hold_rel");
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 2104), 0, "btn_hold_bounce_dn");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 2108), 0, "btn_hold_bounce_up");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 2500), 0, "btn_hold_bounce_none");

    /* Mechanical bounce filtering (B13): short glitch < 25ms ignored */
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 3000), 0, "btn_glitch_dn");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 3010), 0, "btn_glitch_up");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 3400), 0, "btn_glitch_none");

    /* Make-bounce + break-bounce on single click must emit NEXT (not BACK) */
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 4000), 0, "btn_make_b1");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 4003), 0, "btn_make_b2");
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 4006), 0, "btn_make_settle");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 4080), 0, "btn_rel");
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 4084), 0, "btn_brk_b1");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 4088), 0, "btn_brk_b2");
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 4094), 0, "btn_brk_b3");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 4098), 0, "btn_brk_b4");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 4400), 1, "btn_noisy_click_is_next");

    /* Real double-click (>=25ms each, >=25ms gap) emits BACK; trailing bounce ignored */
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 5000), 0, "btn_dc1_dn");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 5060), 0, "btn_dc1_up");
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 5140), 0, "btn_dc2_dn");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 5200), 2, "btn_dc2_back");
    CHECK_EQ(mc_ui_btn_event(t_ui, 1, 5205), 0, "btn_dc_trail_dn");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 5210), 0, "btn_dc_trail_up");
    CHECK_EQ(mc_ui_btn_event(t_ui, 0, 5600), 0, "btn_dc_trail_none");

    ui_set_mode(t_ui, 1); /* MANUAL lit */
    ui_set_page(t_ui, 0);
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_REPEATER);
    CHECK(ui_call_render(t_ui, t_node, 500, t_fb1) != 0, "rptr_home_render");

    /* OLED y=13 divider (page 1 bit 5 = 0x20) + y=16 clean gap (page 2 bit 0 = 0x01 == 0)
     * guarantees 100% pure Yellow header (y=0..15) / pure Blue body (y=17..63) on 2-color OLED! */
    u8 y13_mask = 0x20;
    u8 y16_or = 0x00;
    for (u32 x = 0; x < 128; x++) {
        y13_mask &= t_fb1[128 + x];
        y16_or   |= (u8)(t_fb1[256 + x] & 0x01u);
    }
    CHECK_EQ(y13_mask, 0x20, "oled_y13_divider_rule");
    CHECK_EQ(y16_or, 0x00, "oled_y16_dualcolor_clean_gap");

    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    CHECK(ui_call_render(t_ui, t_node, 500, t_fb2) != 0, "comp_home_render");
    CHECK(t_fnv1a(t_fb1, 128) != t_fnv1a(t_fb2, 128), "role_header_differs");
    t_pass("ui_btn_intents_y13_dualcolor_and_role_split");

    /* 2. Mock-Free Messages Screen (Empty vs 1 Cyrillic Msg vs 2 Cyrillic Msgs on EPD) */
    reset_all();
    ui_set_mode(t_ui, 1);
    ui_set_page(t_ui, 1); /* Messages */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    wr_le32(t_node + NODE_OFF_RTC_SEC, 1700076600u);

    CHECK(ui_call_render(t_ui, t_node, 0, t_fb1) != 0, "msg_empty_render");
    CHECK(t_popcount_buf(t_fb1, 1024) >= 120, "msg_empty_pixels");
    u32 h_empty = t_fnv1a(t_fb1, 1024);

    g_ui_msg_count = 1;
    wr_le32(g_ui_msg_ring + 0, 1700076480u);
    strcpy((char *)(g_ui_msg_ring + 4), "Иван");
    strcpy((char *)(g_ui_msg_ring + 36), "Привет из эфира MeshCore!");
    CHECK(ui_call_render(t_ui, t_node, 0, t_fb2) != 0, "msg_one_render");
    CHECK(t_fnv1a(t_fb2, 1024) != h_empty, "msg_one_differs_from_empty");

    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 3) != 0, "epd_200x200_1msg");
    u32 h_epd1 = t_fnv1a(t_surf, 5000);

    g_ui_msg_count = 2;
    wr_le32(g_ui_msg_ring + UI_MSG_STRIDE + 0, 1700076570u);
    strcpy((char *)(g_ui_msg_ring + UI_MSG_STRIDE + 4), "Ольга");
    strcpy((char *)(g_ui_msg_ring + UI_MSG_STRIDE + 36), "Сигнал отличный +12 дБ");
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 3) != 0, "epd_200x200_2msg");
    CHECK(t_fnv1a(t_surf, 5000) != h_epd1, "epd_200x200_2msg_differs");
    t_pass("ui_mock_free_messages_cyrillic_and_epd");

    /* 3. Zero-Mock GPS on OLED, T096 TFT 160x80 & Large TFT 240x135 (Search, Fix, Off + Hold) */
    ui_set_page(t_ui, 4); /* GPS */
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 100), 5u, "gps_hold_action_5");
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 2) != 0, "gps_searching_render");
    u32 h_gps0 = t_fnv1a(t_surf, 64800);
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 1) != 0, "gps_t096_search_render");
    u32 h_t096_0 = t_fnv1a(t_surf, 25600);

    wr_le32(t_node + NODE_OFF_LAT, 54987650u);
    wr_le32(t_node + NODE_OFF_LON, 73368800u);
    g_ui_gps_valid = 1;
    g_ui_gps_sats = 9;
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 2) != 0, "gps_fix_render");
    u32 h_gps1 = t_fnv1a(t_surf, 64800);
    CHECK(h_gps1 != h_gps0, "gps_fix_differs_from_search");

    g_ui_gps_valid = 0xFF;
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 2) != 0, "gps_off_render");
    u32 h_gps_off = t_fnv1a(t_surf, 64800);
    CHECK(h_gps_off != h_gps0 && h_gps_off != h_gps1, "gps_off_differs_from_search_and_fix");
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 1) != 0, "gps_t096_off_render");
    CHECK(t_fnv1a(t_surf, 25600) != h_t096_0, "gps_t096_off_differs_from_search");
    t_pass("ui_mock_free_gps_tft");

    /* 3b. Companion OTA Tab (page 5 of 7: idle status + hold action + all 5 surfaces) */
    reset_all();
    ui_set_mode(t_ui, 1); /* MANUAL lit */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, UI_PAGE_COMP_OTA);
    CHECK(ui_call_render(t_ui, t_node, 1000, t_fb1) != 0, "comp_ota_tab_oled");
    CHECK(t_popcount_buf(t_fb1, 1024) >= 160, "comp_ota_tab_pixels");
    u32 h_ota_tab = t_fnv1a(t_fb1, 1024);

    ui_set_page(t_ui, UI_PAGE_COMP_ADV);
    CHECK(ui_call_render(t_ui, t_node, 1000, t_fb2) != 0, "comp_adv_tab_oled");
    CHECK(t_fnv1a(t_fb2, 1024) != h_ota_tab, "comp_ota_differs_from_adv");

    ui_set_page(t_ui, UI_PAGE_COMP_OTA);
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 1100), UI_PAGE_COMP_OTA + 1, "comp_ota_hold_action");
    CHECK_EQ(ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 1200), 0, "comp_ota_next_to_adv");
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 1300), UI_PAGE_COMP_ADV + 1, "comp_adv_hold_action");
    CHECK_EQ(ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 1400), 0, "comp_adv_wraps_to_home");
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 1500), 1, "comp_home_hold_action");

    ui_set_page(t_ui, UI_PAGE_COMP_OTA);
    for (u32 m = 0; m < 5; m++) {
        CHECK(ui_call_surface(t_ui, t_node, 1600, t_surf, m) != 0, "comp_ota_tab_all_surfaces");
    }
    t_pass("ui_comp_ota_tab_carousel_and_surfaces");

    /* 4. OTA Request Prompt Modal (Auto-wake from UI_MODE_OFF + Hold=Accept + Click=Cancel) */
    reset_all();
    ui_set_mode(t_ui, 2); /* UI_MODE_OFF */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    CHECK_EQ(ui_call_render(t_ui, t_node, 5000, t_fb1), 0, "off_mode_stays_dark");

    g_ui_ota_state = OTA_UI_PROMPT;
    strcpy((char *)g_ui_ota_ver, "0.9.0-dev.28");
    strcpy((char *)g_ui_ota_src, "LoRa #A1B2");
    g_ui_ota_total = 49152;
    CHECK(ui_call_render(t_ui, t_node, 5000, t_fb1) != 0, "ota_prompt_autowake");
    CHECK(t_popcount_buf(t_fb1, 1024) >= 200, "ota_prompt_pixels");
    u32 h_prompt = t_fnv1a(t_fb1, 1024);

    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 5100), UI_ACTION_OTA_ACCEPT, "ota_hold_accept_ret");
    CHECK_EQ(g_ui_ota_decision, OTA_DECISION_ACCEPT, "ota_hold_accept_dec");
    CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "ota_hold_keeps_state");
    CHECK(ui_call_render(t_ui, t_node, 5100, t_fb2) != 0, "ota_hold_render_imm");
    CHECK(t_fnv1a(t_fb2, 1024) != h_prompt, "ota_hold_visual_feedback");

    g_ui_ota_decision = OTA_DECISION_NONE;
    CHECK_EQ(ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 5200), UI_ACTION_OTA_REJECT, "ota_click_reject_ret");
    CHECK_EQ(g_ui_ota_decision, OTA_DECISION_REJECT, "ota_click_reject_dec");
    CHECK_EQ(g_ui_ota_state, OTA_UI_IDLE, "ota_click_dismiss");
    t_pass("ui_ota_prompt_autowake_accept_reject");

    /* 5. OTA Live Progress (0% < 50% < 100%) + Error dismiss */
    g_ui_ota_state = OTA_UI_RECEIVING;
    g_ui_ota_done = 0;
    CHECK(ui_call_render(t_ui, t_node, 6000, t_fb1) != 0, "ota_rcv_0");
    u32 p0 = t_popcount_buf(t_fb1, 1024);

    g_ui_ota_done = 24576;
    CHECK(ui_call_render(t_ui, t_node, 6100, t_fb1) != 0, "ota_rcv_50");
    u32 p50 = t_popcount_buf(t_fb1, 1024);
    CHECK(p50 > p0, "ota_progress_50_gt_0");

    g_ui_ota_done = 49152;
    CHECK(ui_call_render(t_ui, t_node, 6200, t_fb1) != 0, "ota_rcv_100");
    u32 p100 = t_popcount_buf(t_fb1, 1024);
    CHECK(p100 > p50, "ota_progress_100_gt_50");

    g_ui_ota_state = OTA_UI_ERROR;
    g_ui_ota_err = 7;
    CHECK(ui_call_render(t_ui, t_node, 6300, t_fb2) != 0, "ota_err_render");
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 6400);
    CHECK_EQ(g_ui_ota_state, OTA_UI_IDLE, "ota_err_dismiss");
    t_pass("ui_ota_progress_monotonic_and_error_dismiss");

    /* 6. All 6 Display Surfaces (0..5, incl. native 320x240 banded) + 2-Band Parity on TFT 160x80 */
    g_ui_ota_state = OTA_UI_PROMPT;
    for (u32 m = 0; m < 5; m++) {
        CHECK(ui_call_surface(t_ui, t_node, 7000, t_surf, m) != 0, "all_5_surfaces");
    }
    /* Mode 5 (native M5Stack 320x240 RGB565): verify top & bottom 32-row bands render non-zero */
    {
        u32 mab_top = 5u | (0u << 8) | (32u << 20);
        u32 mab_bot = 5u | (208u << 8) | (32u << 20);
        CHECK(ui_call_surface(t_ui, t_node, 7000, t_surf, mab_top) != 0, "m5stack_320x240_top_band");
        u32 h_m5_top = t_fnv1a(t_surf, 32u * 640u);
        CHECK(ui_call_surface(t_ui, t_node, 7000, t_surf, mab_bot) != 0, "m5stack_320x240_bot_band");
        CHECK(t_fnv1a(t_surf, 32u * 640u) != h_m5_top, "m5stack_320x240_bands_distinct");
    }
    ui_call_render(t_ui, t_node, 7000, t_fb1);
    CHECK(ui_call_surface(t_ui, t_node, 7000, t_surf, 1) != 0, "tft_160x80_full");
    u32 h_full = t_fnv1a(t_surf, 25600);
    memset(t_surf, 0, 25600);
    mc_ui_render_last_band(1, 0, 40, t_surf);
    mc_ui_render_last_band(1, 40, 40, t_surf + 12800);
    CHECK_EQ(t_fnv1a(t_surf, 25600), h_full, "tft_160x80_band_parity");
    t_pass("ui_6_surfaces_and_band_streaming_parity");

#if defined(ARCH_XTENSA)
    /* MCRS screen META and native-band requests resolve the board ID / g_board_desc. */
    const u8 meta[] = { MCEP_OPCODE, MCEP_SUB_SCREEN, 0 };
    const u8 boards[] = { BOARD_HELTEC_V3, BOARD_HELTEC_V4, BOARD_T3S3, BOARD_HELTEC_PAPER, BOARD_M5STACK_E22 };
    for (u32 b = 0; b < sizeof(boards); b++) {
        u32 paper = boards[b] == BOARD_HELTEC_PAPER;
        u32 m5    = boards[b] == BOARD_M5STACK_E22;
        t_node[NODE_OFF_BOARD_ID] = boards[b];
        CHECK(mc_ui_handle_screen_bin(t_node, meta, sizeof(meta), t_fb2, sizeof(t_fb2)) >= 25u, "xt_screen_meta");
        CHECK_EQ(t_fb2[9], m5 ? 5u : (paper ? 4u : 0u), "xt_screen_mode");
        CHECK_EQ(rd_le16(t_fb2 + 10), m5 ? 320u : (paper ? 250u : 128u), "xt_screen_width");
        CHECK_EQ(rd_le16(t_fb2 + 12), m5 ? 240u : (paper ? 122u : 64u), "xt_screen_height");
    }
    t_node[NODE_OFF_BOARD_ID] = BOARD_M5STACK_E22;
    const u8 m5_row[] = { MCEP_OPCODE, MCEP_SUB_SCREEN, 1, 0xff, 239, 1, 0, 0, 200 };
    CHECK_EQ(mc_ui_handle_screen_bin(t_node, m5_row, sizeof(m5_row), t_fb2, sizeof(t_fb2)),
             8u + 200u, "m5stack_last_row_chunk");
    CHECK(t_fb2[3] == 5u && t_fb2[4] == 239u && t_fb2[5] == 1u &&
          t_fb2[6] == 200u && t_fb2[7] == 1u, "m5stack_last_row_header");
    t_node[NODE_OFF_BOARD_ID] = BOARD_HELTEC_PAPER;
    const u8 last_row[] = { MCEP_OPCODE, MCEP_SUB_SCREEN, 1, 0xff, 121, 1, 0, 0, 40 };
    CHECK_EQ(mc_ui_handle_screen_bin(t_node, last_row, sizeof(last_row), t_fb2, sizeof(t_fb2)),
             8u + 32u, "paper_last_row_stride");
    CHECK(t_fb2[3] == 4u && t_fb2[4] == 121u && t_fb2[5] == 1u &&
          t_fb2[6] == 32u && t_fb2[7] == 1u, "paper_last_row_header");
    t_pass("xtensa_native_screen_geometry");
#endif

    /* 7. Screen Auto 15s Timeout (#86) + Favorite Home Screen (#56) + Timed Manual Mode */
    reset_all();
    ui_set_mode(t_ui, 0); /* UI_MODE_AUTO */
    ui_set_page(t_ui, 0);
    ui_set_lit_until(t_ui, 15000);
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);

    CHECK(ui_call_render(t_ui, t_node, 0, t_fb1) != 0, "auto_lit_at_0");
    CHECK(ui_call_render(t_ui, t_node, 14999, t_fb1) != 0, "auto_lit_at_14999");
    CHECK_EQ(ui_call_render(t_ui, t_node, 15000, t_fb1), 0, "auto_dark_at_15000");

    /* First click on dark screen wakes for 15s WITHOUT advancing page_idx */
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 70000);
    CHECK_EQ(ui_get_page(t_ui), 0u, "auto_wake_keeps_page");
    CHECK(ui_call_render(t_ui, t_node, 70000, t_fb1) != 0, "auto_lit_after_wake");
    CHECK(ui_call_render(t_ui, t_node, 84999, t_fb1) != 0, "auto_lit_before_re_expire");
    CHECK_EQ(ui_call_render(t_ui, t_node, 85000, t_fb1), 0, "auto_dark_at_85000");

    /* Wake again, then click while lit -> advances page_idx to 1 */
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 140000);
    CHECK_EQ(ui_get_page(t_ui), 0u, "auto_wake2_keeps_page");
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 140500);
    CHECK_EQ(ui_get_page(t_ui), 1u, "auto_click_while_lit_advances");

    /* Custom timeout (10s) + favorite screen (#56: page 3 Radio) */
    mc_ui_apply_screen_prefs(t_ui, 10u, 3u, 140500);
    CHECK_EQ(ui_get_page(t_ui), 3u, "fav_home_applied_immediately");
    /* Navigate away to page 5 while lit, then let 10s timeout expire */
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 141000);
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 141500);
    CHECK_EQ(ui_get_page(t_ui), 5u, "fav_navigated_to_page5");
    CHECK(ui_call_render(t_ui, t_node, 151499, t_fb1) != 0, "custom_10s_lit_at_151499");
    CHECK_EQ(ui_call_render(t_ui, t_node, 151500, t_fb1), 0, "custom_10s_dark_at_151500");
    /* Waking dark screen via USER button jumps straight to favorite page 3! */
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 160000);
    CHECK_EQ(ui_get_page(t_ui), 3u, "fav_wake_jumps_to_favorite_page3");
    CHECK(ui_call_render(t_ui, t_node, 169999, t_fb1) != 0, "fav_custom_10s_re_lit");
    CHECK_EQ(ui_call_render(t_ui, t_node, 170000, t_fb1), 0, "fav_custom_10s_re_dark");
    /* Direct wake_to_home helper (used by app_poll_button) also opens favorite page 3 */
    ui_set_page(t_ui, 6u);
    mc_ui_wake_to_home(t_ui, 180000);
    CHECK_EQ(ui_get_page(t_ui), 3u, "fav_wake_to_home_page3");
    /* Idle return after 60s in indefinite MANUAL mode also returns to favorite page 3 */
    ui_set_mode(t_ui, 1);
    ui_set_lit_until(t_ui, 0);
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 180500);
    CHECK_EQ(ui_get_page(t_ui), 4u, "fav_manual_next_to_page4");
    CHECK(ui_call_render(t_ui, t_node, 240500, t_fb1) != 0, "fav_idle_return_renders");
    CHECK_EQ(ui_get_page(t_ui), 3u, "fav_idle_return_restores_favorite_page3");

    /* Timed MANUAL mode: initially dark (manual_off=1), wakes for 15s on click, then dark */
    reset_all();
    ui_set_mode(t_ui, 1); /* UI_MODE_MANUAL */
    ui_set_manual_off(t_ui, 1);
    ui_set_lit_until(t_ui, 0);
    ui_set_page(t_ui, 0);
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);

    CHECK_EQ(ui_call_render(t_ui, t_node, 1000, t_fb1), 0, "manual_starts_dark");
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 2000);
    CHECK_EQ(ui_get_page(t_ui), 0u, "manual_wake_keeps_page");
    CHECK(ui_call_render(t_ui, t_node, 2000, t_fb1) != 0, "manual_lit_at_2000");
    CHECK(ui_call_render(t_ui, t_node, 16999, t_fb1) != 0, "manual_lit_at_16999");
    CHECK_EQ(ui_call_render(t_ui, t_node, 17000, t_fb1), 0, "manual_dark_at_17000");
    t_pass("ui_auto_15s_timeout_favorite_home_and_manual_wake");

    u8 applied_mode = 0xffu;
    /* Mirror the runtime's dirty refresh, including preference-only changes. */
    reset_all();
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    mc_ui_apply_screen_prefs(t_ui, 10u, 0u, 100u);
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 0u, 0u, 100u);
    CHECK(mc_ui_is_screen_lit(t_ui, 100u), "mode_boot_auto_lit");
    CHECK_EQ(mc_ui_is_screen_lit(t_ui, 10100u), 0u, "mode_auto_expired");
    mc_ui_apply_screen_prefs(t_ui, 30u, 3u, 20000u);
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 0u, 0u, 20000u);
    CHECK_EQ(mc_ui_is_screen_lit(t_ui, 20001u), 0u, "prefs_do_not_wake_dark_auto");
    mc_ui_wake_to_home(t_ui, 30000u);
    CHECK_EQ(ui_get_page(t_ui), 3u, "prefs_home_applied");
    CHECK_EQ(rd_le32(t_ui + 12), 60000u, "prefs_next_wake_uses_timeout");
    mc_ui_apply_screen_prefs(t_ui, 30u, 3u, 40000u);
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 0u, 0u, 40000u);
    CHECK_EQ(rd_le32(t_ui + 12), 60000u, "dirty_refresh_preserves_deadline");
    mc_ui_apply_screen_prefs(t_ui, 5u, 3u, 41000u);
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 0u, 0u, 41000u);
    CHECK_EQ(rd_le32(t_ui + 12), 46000u, "lit_auto_accepts_new_timeout");
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 1u, 0u, 42000u);
    CHECK_EQ(mc_ui_is_screen_lit(t_ui, 42000u), 0u, "mode_switch_manual_starts_dark");
    ui_set_manual_off(t_ui, 0u);
    mc_ui_wake_to_home(t_ui, 43000u);
    mc_ui_apply_screen_prefs(t_ui, 5u, 2u, 44000u);
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 1u, 0u, 44000u);
    CHECK(mc_ui_is_screen_lit(t_ui, 44000u), "prefs_preserve_manual_wake");
    CHECK_EQ(rd_le32(t_ui + 12), 48000u, "manual_deadline_preserved");
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 2u, 0u, 45000u);
    CHECK_EQ(mc_ui_is_screen_lit(t_ui, 45000u), 0u, "mode_switch_off");
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 0u, 0u, 46000u);
    CHECK(mc_ui_is_screen_lit(t_ui, 46000u), "mode_switch_auto_wakes");
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 2u, 1u, 47000u);
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 0u, 1u, 48000u);
    CHECK(mc_ui_is_screen_lit(t_ui, 100000u), "epd_auto_stays_on");
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 1u, 1u, 100001u);
    CHECK_EQ(mc_ui_is_screen_lit(t_ui, 100002u), 0u, "epd_switch_to_manual");
    mc_ui_apply_screen_mode(t_ui, &applied_mode, 0u, 1u, 100003u);
    CHECK(mc_ui_is_screen_lit(t_ui, 100004u), "epd_switch_back_to_auto");
    t_pass("screen_dirty_refresh_and_mode_changes");

    /* 8. Companion OTA Check States (OTA_CHK_*) + Advert Feedback across all 5 Surfaces */
    reset_all();
    ui_set_mode(t_ui, 0);
    ui_set_lit_until(t_ui, 60000);
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, UI_PAGE_COMP_OTA);
    strcpy((char *)g_ui_ota_src, "R1-Omsk");
    strcpy((char *)g_ui_ota_ver, "0.9.0-ota28");

    u32 chk_hashes[10];
    for (u32 st = 0; st <= OTA_CHK_AVAILABLE; st++) {
        g_ui_ota_chk = (u8)st;
        CHECK(ui_call_render(t_ui, t_node, 1000 + st * 10, t_fb1) != 0, "ota_chk_oled_lit");
        CHECK(t_popcount_buf(t_fb1, 1024) >= 120, "ota_chk_oled_pixels");
        chk_hashes[st] = t_fnv1a(t_fb1, 1024);
        for (u32 m = 1; m < 5; m++) {
            memset(t_surf, 0, sizeof(t_surf));
            CHECK(ui_call_surface(t_ui, t_node, 1000 + st * 10, t_surf, m) != 0, "ota_chk_surf");
            u32 h_idle_or_cur = t_fnv1a(t_surf, sizeof(t_surf));
            if (st == OTA_CHK_CHECKING) {
                g_ui_ota_chk = OTA_CHK_IDLE;
                memset(t_surf, 0, sizeof(t_surf));
                ui_call_surface(t_ui, t_node, 1000, t_surf, m);
                CHECK(h_idle_or_cur != t_fnv1a(t_surf, sizeof(t_surf)), "ota_chk_surf_diff_from_idle");
                g_ui_ota_chk = (u8)st;
            }
        }
    }
    for (u32 st = 1; st <= OTA_CHK_AVAILABLE; st++) {
        CHECK(chk_hashes[st] != chk_hashes[OTA_CHK_IDLE], "ota_chk_distinct_from_idle");
        CHECK(chk_hashes[st] != chk_hashes[st - 1], "ota_chk_distinct_adj");
    }

    ui_set_page(t_ui, UI_PAGE_COMP_ADV);
    g_ui_adv_feedback = 0;
    ui_call_render(t_ui, t_node, 2000, t_fb1);
    u32 h_adv0 = t_fnv1a(t_fb1, 1024);
    g_ui_adv_feedback = 1;
    ui_call_render(t_ui, t_node, 2000, t_fb2);
    CHECK(t_fnv1a(t_fb2, 1024) != h_adv0, "adv_feedback_visual_change");
    t_pass("ui_comp_ota_check_states_and_adv_feedback");

    /* 9. Companion Home: larger clock at 0 unread + stacked 4-digit unread (1..9999 & clamp) */
    reset_all();
    ui_set_mode(t_ui, 1); /* MANUAL lit */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    wr_le32(t_node + NODE_OFF_RTC_SEC, 1750076480u); /* >= 2025-01-01 (RTC guard #3966) */
    g_comp_ui_show_clock = 1;
    if (&g_ui_msg_seen) g_ui_msg_seen = 0;

    static const u32 surf_bytes[5] = { 1024u, 25600u, 64800u, 5000u, 3904u };
    for (u32 m = 0; m < 5; m++) {
        u32 nb = surf_bytes[m];
        ui_set_page(t_ui, 0);
        g_ui_msg_count = 0;
        if (&g_ui_msg_seen) g_ui_msg_seen = 0;
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "home_0_render");
        u32 h0 = t_fnv1a(t_surf, nb);

        g_ui_msg_count = 2;
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "home_2_render");
        u32 h2 = t_fnv1a(t_surf, nb);
        CHECK(h2 != h0, "home_2_differs_from_big_clock_0");

        g_ui_msg_count = 1234;
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "home_1234_render");
        u32 h1234 = t_fnv1a(t_surf, nb);
        CHECK(h1234 != h2, "home_4digit_differs_from_1digit");

        g_ui_msg_count = 9999;
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "home_9999_render");
        u32 h9999 = t_fnv1a(t_surf, nb);
        CHECK(h9999 != h1234, "home_9999_differs_from_1234");

        g_ui_msg_count = 12345;
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "home_clamp_render");
        CHECK_EQ(t_fnv1a(t_surf, nb), h9999, "home_unread_clamps_at_9999");

        /* Visiting Messages tab marks all seen -> Home returns to larger clock */
        ui_set_page(t_ui, 1);
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "home_visit_msg");
        ui_set_page(t_ui, 0);
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "home_after_seen");
        CHECK_EQ(t_fnv1a(t_surf, nb), h0, "home_returns_to_big_clock_when_seen");
    }

    /* OLED with show_clock=0: centered 0..9999 + clamp */
    g_comp_ui_show_clock = 0;
    ui_set_page(t_ui, 0);
    g_ui_msg_count = 2;
    if (&g_ui_msg_seen) g_ui_msg_seen = 0;
    CHECK(ui_call_render(t_ui, t_node, 3000, t_fb1) != 0, "oled_noclk_2");
    u32 h_nc2 = t_fnv1a(t_fb1, 1024);
    g_ui_msg_count = 1234;
    CHECK(ui_call_render(t_ui, t_node, 3000, t_fb1) != 0, "oled_noclk_1234");
    u32 h_nc1234 = t_fnv1a(t_fb1, 1024);
    CHECK(h_nc1234 != h_nc2, "oled_noclk_4digit_differs");
    g_ui_msg_count = 9999;
    CHECK(ui_call_render(t_ui, t_node, 3000, t_fb1) != 0, "oled_noclk_9999");
    u32 h_nc9999 = t_fnv1a(t_fb1, 1024);
    g_ui_msg_count = 12345;
    CHECK(ui_call_render(t_ui, t_node, 3000, t_fb2) != 0, "oled_noclk_clamp");
    CHECK_EQ(t_fnv1a(t_fb2, 1024), h_nc9999, "oled_noclk_clamps_9999");

    /* v1.19 (#3966): RTC guard hides clock as "--:--" when rtc_sec < 2025-01-01 (1735689600) */
    g_comp_ui_show_clock = 1;
    g_ui_msg_count = 0;
    if (&g_ui_msg_seen) g_ui_msg_seen = 0;
    wr_le32(t_node + NODE_OFF_RTC_SEC, 0u);
    CHECK(ui_call_render(t_ui, t_node, 3000, t_fb1) != 0, "rtc_guard_0");
    u32 h_rtc0 = t_fnv1a(t_fb1, 1024);
    wr_le32(t_node + NODE_OFF_RTC_SEC, 1700076480u); /* Nov 2023 < 2025 -> still "--:--" */
    CHECK(ui_call_render(t_ui, t_node, 3000, t_fb2) != 0, "rtc_guard_2023");
    CHECK_EQ(t_fnv1a(t_fb2, 1024), h_rtc0, "rtc_guard_2023_matches_unsynced");
    wr_le32(t_node + NODE_OFF_RTC_SEC, 1750076480u); /* Jun 2025 >= 2025 -> shows HH:MM */
    CHECK(ui_call_render(t_ui, t_node, 3000, t_fb2) != 0, "rtc_guard_2025");
    CHECK(t_fnv1a(t_fb2, 1024) != h_rtc0, "rtc_guard_2025_shows_clock");

    t_pass("ui_comp_home_vertical_big_clock_and_4digit_unread");

    /* 8. Home Screen Long-Press Power-Off (Companion + Repeater + UI_PAGE_POWEROFF on all 5 surfaces) */
    reset_all();
    ui_set_mode(t_ui, 0); /* AUTO */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, 0);
    /* Holding while screen is dark (expired lit_until) must only wake, NOT power off */
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 70000), 0u, "home_hold_dark_wakes_only");
    /* Holding while screen is lit on Home returns action 1 (poweroff) */
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 70500), 1u, "comp_home_hold_poweroff_act1");

    reset_all();
    ui_set_mode(t_ui, 1); /* MANUAL lit */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_REPEATER);
    ui_set_page(t_ui, 0);
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_REPEATER, 1000), 1u, "rptr_home_hold_poweroff_act1");

    /* Setting NODE_FLAG_POWEROFF auto-wakes even from UI_MODE_OFF & renders distinct screen on all 5 surfaces */
    reset_all();
    ui_set_mode(t_ui, 2); /* UI_MODE_OFF */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, 0);
    CHECK_EQ(ui_call_render(t_ui, t_node, 5000, t_fb1), 0u, "poweroff_pre_mode_off_dark");
    wr_le16(t_node + NODE_OFF_FLAGS, NODE_FLAG_POWEROFF);
    CHECK(ui_call_render(t_ui, t_node, 5000, t_fb1) != 0u, "poweroff_autowake_oled");
    CHECK(t_popcount_buf(t_fb1, 1024) >= 120u, "poweroff_oled_pixels");
    for (u32 m = 0; m < 5u; m++) {
        CHECK(ui_call_surface(t_ui, t_node, 5000, t_surf, m) != 0u, "poweroff_all_5_surfaces");
    }
    wr_le16(t_node + NODE_OFF_FLAGS, 0u);
    CHECK_EQ(ui_call_render(t_ui, t_node, 5000, t_fb2), 0u, "poweroff_cleared_back_to_off");
    t_pass("ui_home_long_press_and_poweroff_screen");

    /* 9. Redesigned Messages UI: adaptive 2x->1x, #channel pill+sender, HH:MM/DD.MM, emoji VS16 cleanup & history cycling */
    reset_all();
    ui_set_mode(t_ui, 1); /* MANUAL lit */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, 1); /* Messages */
    g_comp_tz_sec = 6 * 3600;
    /* 2026-12-12 12:34:00 UTC -> 18:34 local (+6) */
    wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078840u);

    char tsbuf[32];
    ui_fmt_msg_ts_ex(tsbuf, t_node, 1797078840u, 0u);
    CHECK_MEM(tsbuf, "18:34", 6, "msg_ts_today_hhmm");
    ui_fmt_msg_ts_ex(tsbuf, t_node, 1797078840u - 86400u, 0u);
    CHECK_MEM(tsbuf, "11.12 18:34", 12, "msg_ts_yesterday_ddmm_hhmm");
    ui_fmt_msg_ts_ex(tsbuf, t_node, 1797078840u - 86400u, 1u);
    CHECK_MEM(tsbuf, "11.12", 6, "msg_ts_yesterday_compact");
    /* Unsynced RTC fallback (< 2025): explicit "23ч назад" / "-23ч" */
    wr_le32(t_node + NODE_OFF_RTC_SEC, 90000u);
    ui_fmt_msg_ts_ex(tsbuf, t_node, 90000u - 23u * 3600u, 0u);
    CHECK_MEM(tsbuf, "23\xD1\x87 \xD0\xBD\xD0\xB0\xD0\xB7\xD0\xB0\xD0\xB4", 15, "msg_ts_unsynced_ago");
    ui_fmt_msg_ts_ex(tsbuf, t_node, 90000u - 23u * 3600u, 1u);
    CHECK_MEM(tsbuf, "-23\xD1\x87", 6, "msg_ts_unsynced_compact");

    /* Emoji U+FE0F & ZWJ modifiers must be skipped (identical render to clean emoji) */
    wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078840u);
    g_ui_msg_count = 1;
    wr_le32(g_ui_msg_ring + 0, 1797078840u);
    strcpy((char *)(g_ui_msg_ring + 4), "#flood");
    strcpy((char *)(g_ui_msg_ring + 36), "AVA6 \xF0\x9F\x94\xA5: @[Wan_\xF0\x9F\x94\xA5] \xD0\x9F\xD1\x80\xD0\xB8\xD0\xB2\xD0\xB5\xD1\x82!");
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 4) != 0, "epd250_emoji_clean");
    u32 h_clean = t_fnv1a(t_surf, 3904);
    strcpy((char *)(g_ui_msg_ring + 36), "AVA6 \xF0\x9F\x94\xA5\xEF\xB8\x8F: @[Wan_\xF0\x9F\x94\xA5\xEF\xB8\x8F\xE2\x80\x8D] \xD0\x9F\xD1\x80\xD0\xB8\xD0\xB2\xD0\xB5\xD1\x82!");
    CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, 4) != 0, "epd250_emoji_vs16_zwj");
    CHECK_EQ(t_fnv1a(t_surf, 3904), h_clean, "emoji_vs16_zwj_stripped_cleanly");

    /* Long 150+ byte Cyrillic message fits beyond old 67-byte limit & switches to compact 1x */
    g_ui_msg_count = 2;
    wr_le32(g_ui_msg_ring + UI_MSG_STRIDE + 0, 1797078840u);
    strcpy((char *)(g_ui_msg_ring + UI_MSG_STRIDE + 4), "#omsk");
    strcpy((char *)(g_ui_msg_ring + UI_MSG_STRIDE + 36),
           "Sergey: \xD0\x9F\xD0\xBE\xD1\x81\xD1\x82\xD0\xB0\xD0\xB2\xD0\xB8\xD0\xBB \xD1\x80\xD0\xB5\xD0\xBF\xD0\xB8\xD1\x82\xD0\xB5\xD1\x80 \xD0\xBD\xD0\xB0 \xD0\xBA\xD1\x80\xD1\x8B\xD1\x88\xD0\xB5 16-\xD1\x8D\xD1\x82\xD0\xB0\xD0\xB6\xD0\xBA\xD0\xB8, \xD1\x82\xD0\xB5\xD1\x81\xD1\x82\xD0\xB8\xD1\x80\xD1\x83\xD0\xB5\xD0\xBC \xD0\xBF\xD0\xBE\xD0\xBA\xD1\x80\xD1\x8B\xD1\x82\xD0\xB8\xD0\xB5 \xD0\xB2 \xD1\x81\xD1\x82\xD0\xBE\xD1\x80\xD0\xBE\xD0\xBD\xD1\x83 \xD0\x9B\xD0\xB5\xD0\xB2\xD0\xBE\xD0\xB3\xD0\xBE \xD0\xB1\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB3\xD0\xB0!");
    for (u32 m = 0; m < 5u; m++) {
        CHECK(ui_call_surface(t_ui, t_node, 0, t_surf, m) != 0, "msg_long_all_5_surfaces");
    }
    u32 h_newest = t_fnv1a(t_surf, 3904);

    /* Long-press cycles history 1/2 -> 2/2 -> 1/2 */
    CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_CHAT, 100), 2u, "msg_hold_returns_act2");
    mc_ui_msg_next();
    CHECK(ui_call_surface(t_ui, t_node, 100, t_surf, 4) != 0, "epd250_msg_cycle_2of2");
    u32 h_older = t_fnv1a(t_surf, 3904);
    CHECK(h_older != h_newest, "msg_cycle_changes_view");
    mc_ui_msg_next();
    CHECK(ui_call_surface(t_ui, t_node, 100, t_surf, 4) != 0, "epd250_msg_cycle_wrap_1of2");
    CHECK_EQ(t_fnv1a(t_surf, 3904), h_newest, "msg_cycle_wraps_to_newest");
    t_pass("ui_messages_adaptive_layout_ts_emoji_and_history");

    /* 10. P2 Audit Regressions: show_clock on all surfaces, u32 timer wrap, immutable remote snap, long scroll, stale GPS */
    reset_all();
    ui_set_mode(t_ui, 1); /* MANUAL lit */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, 0);
    g_ui_msg_count = 2;
    if (&g_ui_msg_seen) g_ui_msg_seen = 0;

    /* 10a. show_clock=0 hides clock across ALL 5 surfaces (OLED, TFT160, TFT240, EPD200, EPD250) */
    g_comp_ui_show_clock = 0;
    for (u32 m = 0; m < 5u; m++) {
        u32 nb = surf_bytes[m];
        wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078840u);
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "noclk_t0");
        u32 h_t0 = t_fnv1a(t_surf, nb);
        wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078900u); /* +60s */
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "noclk_t1");
        CHECK_EQ(t_fnv1a(t_surf, nb), h_t0, "noclk_minute_change_invisible_all_surfaces");
    }
    g_comp_ui_show_clock = 1;
    for (u32 m = 0; m < 5u; m++) {
        u32 nb = surf_bytes[m];
        wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078840u);
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "clk_t0");
        u32 h_t0 = t_fnv1a(t_surf, nb);
        wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078900u); /* +60s */
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, m) != 0, "clk_t1");
        CHECK(t_fnv1a(t_surf, nb) != h_t0, "clk_minute_change_visible_all_surfaces");
    }
    t_pass("ui_show_clock_all_5_surfaces");

    /* 10b. 32-bit unsigned auto-dim timer wraparound (256 ms before 49.71-day wrap) */
    reset_all();
    ui_set_mode(t_ui, 0); /* AUTO */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, 2);
    /* Arm lit_until at 0xFFFFFF00 + 15000 = 14744 via button wake */
    ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 0xFFFFFF00u);
    CHECK(ui_call_render(t_ui, t_node, 0xFFFFFF00u, t_fb1) != 0, "wrap_lit_at_start");
    CHECK(ui_call_render(t_ui, t_node, 0xFFFFFFFFu, t_fb1) != 0, "wrap_lit_before_zero");
    CHECK(ui_call_render(t_ui, t_node, 0u, t_fb1) != 0, "wrap_lit_at_zero");
    CHECK(ui_call_render(t_ui, t_node, 14743u, t_fb1) != 0, "wrap_lit_1ms_before_expiry");
    CHECK_EQ(ui_call_render(t_ui, t_node, 14744u, t_fb1), 0u, "wrap_dark_at_exact_expiry");
    /* Indefinite MANUAL (E-Paper, lit_until=0) stays lit across wrap; idle home returns across wrap */
    ui_set_mode(t_ui, 1); /* MANUAL */
    ui_set_lit_until(t_ui, 0u);
    ui_set_page(t_ui, 2);
    CHECK(ui_call_render(t_ui, t_node, 59743u, t_fb1) != 0, "epd_indefinite_lit_before_home");
    CHECK_EQ(ui_get_page(t_ui), 2u, "home_timer_not_expired_at_59743");
    CHECK(ui_call_render(t_ui, t_node, 59744u, t_fb1) != 0, "epd_indefinite_lit_after_wrap");
    CHECK_EQ(ui_get_page(t_ui), 0u, "home_timer_returns_home_across_wrap");
    t_pass("ui_u32_wrap_timer_and_idle_home");

    /* 10c. Immutable remote screenshot (does NOT clear unread or mutate live page/mode) + invalid surface reject */
    reset_all();
    ui_set_mode(t_ui, 2); /* OFF */
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, 1); /* Messages */
    g_ui_msg_count = 3;
    if (&g_ui_msg_seen) g_ui_msg_seen = 0;
    wr_le32(g_ui_msg_ring + 2u * UI_MSG_STRIDE + 0, 1797078840u);
    strcpy((char *)(g_ui_msg_ring + 2u * UI_MSG_STRIDE + 4), "Alice");
    strcpy((char *)(g_ui_msg_ring + 2u * UI_MSG_STRIDE + 36), "Unread test message");
    /* Register live state pointer via normal render (returns 0 because OFF, does not mark seen) */
    CHECK_EQ(ui_call_render(t_ui, t_node, 5000, t_fb1), 0u, "local_off_returns_0");
    extern u32 mc_ui_remote_render_band(const void *node, u32 mode, u32 y0, u32 bh, u8 *buf);
    CHECK(mc_ui_remote_render_band(t_node, 0u, 0u, 64u, t_fb1) != 0u, "remote_snap_renders_while_off");
    CHECK_EQ(ui_get_page(t_ui), 1u, "remote_snap_preserves_page");
    if (&g_ui_msg_seen) CHECK_EQ(g_ui_msg_seen, 0u, "remote_snap_preserves_unread_seen");
    CHECK_EQ(mc_ui_remote_render_band(t_node, 99u, 0u, 64u, t_fb1), 0u, "remote_snap_rejects_bad_mode");
    t_pass("ui_remote_immutable_and_surface_validation");

    /* 10d. Long Cyrillic message continuation scroll on OLED + post-sync unsynced timestamp guard + stale GPS */
    reset_all();
    ui_set_mode(t_ui, 1);
    ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
    ui_set_page(t_ui, 1);
    wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078840u);
    g_ui_msg_count = 1;
    wr_le32(g_ui_msg_ring + 0, 1797078840u);
    strcpy((char *)(g_ui_msg_ring + 4), "Ivan");
    strcpy((char *)(g_ui_msg_ring + 36),
           "\xD0\x9E\xD1\x87\xD0\xB5\xD0\xBD\xD1\x8C \xD0\xB4\xD0\xBB\xD0\xB8\xD0\xBD\xD0\xBD\xD0\xBE\xD0\xB5 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBD\xD0\xB0 \xD0\xBA\xD0\xB8\xD1\x80\xD0\xB8\xD0\xBB\xD0\xBB\xD0\xB8\xD1\x86\xD0\xB5 \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xBF\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xBA\xD0\xB8 \xD0\xBF\xD1\x80\xD0\xBE\xD0\xBA\xD1\x80\xD1\x83\xD1\x82\xD0\xBA\xD0\xB8 \xD1\x81\xD1\x82\xD1\x80\xD0\xB0\xD0\xBD\xD0\xB8\xD1\x86 \xD0\xBD\xD0\xB0 OLED!");
    CHECK(ui_call_render(t_ui, t_node, 100, t_fb1) != 0, "long_cyr_page1");
    u32 h_p1 = t_fnv1a(t_fb1, 1024);
    mc_ui_msg_next();
    CHECK(ui_call_render(t_ui, t_node, 200, t_fb2) != 0, "long_cyr_page2");
    CHECK(t_fnv1a(t_fb2, 1024) != h_p1, "long_cyr_scrolls_to_continuation");
    /* Unsynced message ts (<2025) after clock sync (>=2025) must NOT produce multi-year age */
    ui_fmt_msg_ts_ex(tsbuf, t_node, 1700000000u, 1u);
    CHECK_EQ((u8)tsbuf[0], 0u, "unsynced_ts_after_sync_not_multiyear");
    /* Stale GPS coords (valid=0, lat/lon!=0) must NOT render as fresh 3D fix (valid=1) */
    ui_set_page(t_ui, 4);
    wr_le32(t_node + NODE_OFF_LAT, 54987650u);
    wr_le32(t_node + NODE_OFF_LON, 73368800u);
    g_ui_gps_valid = 1;
    CHECK(ui_call_render(t_ui, t_node, 300, t_fb1) != 0, "gps_fresh_fix");
    g_ui_gps_valid = 0;
    CHECK(ui_call_render(t_ui, t_node, 400, t_fb2) != 0, "gps_stale_coords");
    CHECK(t_fnv1a(t_fb1, 1024) != t_fnv1a(t_fb2, 1024), "gps_stale_differs_from_fresh_3d");
    t_pass("ui_long_scroll_ts_guard_and_stale_gps");

    /* 11. #88 (A1): Single source of truth for Companion OTA page pill & action */
    {
        extern u32 mc_ui_ota_page_action(void);
        extern u32 ui_ota_chk_info(const char **out_top, const char **out_left, const char **out_right);
        const char *top = NULL, *left = NULL, *right = NULL;
        reset_all();
        g_ui_ota_state = OTA_UI_IDLE;
        g_ui_ota_total = 0u;
        g_ui_ota_chk = 0u;
        CHECK_EQ(mc_ui_ota_page_action(), 1u, "ota_act_idle_is_check");
        CHECK_EQ(ui_ota_chk_info(&top, &left, &right), 1u, "ota_pill_idle_is_check");

        g_ui_ota_chk = OTA_CHK_CHECKING;
        CHECK_EQ(mc_ui_ota_page_action(), 0u, "ota_act_checking_disabled");
        CHECK_EQ(ui_ota_chk_info(&top, &left, &right), 0u, "ota_pill_checking_disabled");

        g_ui_ota_chk = 0u;
        g_ui_ota_state = OTA_UI_RECEIVING;
        CHECK_EQ(mc_ui_ota_page_action(), 0u, "ota_act_receiving_disabled");

        g_ui_ota_state = OTA_UI_READY;
        CHECK_EQ(mc_ui_ota_page_action(), 2u, "ota_act_ui_ready_is_install");
        CHECK_EQ(ui_ota_chk_info(&top, &left, &right), 2u, "ota_pill_ui_ready_is_install");
        t_pass("ui_ota_page_action_matches_pill");
    }

    /* 12. Unified Repeater+Spooler dynamic 6th tab (Archive) + needs_format + Companion CatchUp overlay */
    {
        u8 stbuf[160];
        reset_all();
        ui_set_mode(t_ui, 1); /* MANUAL lit */
        ui_set_role(t_ui, t_node, MC_ADV_TYPE_REPEATER);
        strcpy((char *)(t_node + NODE_OFF_NAME), "Omsk-RPT");
        wr_le16(t_node + NODE_OFF_BATT_MV, 3920u);

        /* 12a. Spooler OFF -> classic 5-page Repeater carousel (4 -> NEXT -> 0) */
        ui_set_page(t_ui, 0);
        CHECK(ui_call_render(t_ui, t_node, 1000, t_fb1) != 0, "rptr_home_spool_off");
        u32 h_home_off = t_fnv1a(t_fb1, 1024);
        ui_set_page(t_ui, 4);
        ui_call_btn(t_ui, 1, MC_ADV_TYPE_REPEATER, 1100);
        CHECK_EQ(ui_get_page(t_ui), 0u, "rptr_spool_off_wraps_at_5");

        /* 12b. Spooler ON -> dynamic 6th tab (Archive at page 5) + Home summary line */
        g_ui_spool_info[0] = 1u; /* enabled */
        g_ui_spool_info[1] = 0u; /* needs_format */
        g_ui_spool_info[2] = 1u; /* public_mode */
        g_ui_spool_info[3] = 1u; /* timesync_ok */
        wr_le16(g_ui_spool_info + 4, 38u);  /* dm_cnt */
        wr_le16(g_ui_spool_info + 6, 214u); /* grp_cnt */
        wr_le16(g_ui_spool_info + 8, 36u);  /* fill_pct */
        wr_le16(g_ui_spool_info + 10, 72u); /* ttl_hours */
        wr_le32(g_ui_spool_info + 12, 4u);  /* epoch_id */
        wr_le32(g_ui_spool_info + 16, 128u);/* served_cnt */

        ui_set_page(t_ui, 0);
        CHECK(ui_call_render(t_ui, t_node, 1200, t_fb2) != 0, "rptr_home_spool_on");
        CHECK(t_fnv1a(t_fb2, 1024) != h_home_off, "rptr_home_adds_archive_row");

        ui_set_page(t_ui, 4);
        ui_call_btn(t_ui, 1, MC_ADV_TYPE_REPEATER, 1300);
        CHECK_EQ(ui_get_page(t_ui), UI_PAGE_RPTR_ARCHIVE, "rptr_spool_on_reaches_page_5");
        u32 slen = mc_ui_format_state(t_node, stbuf, sizeof(stbuf));
        CHECK(t_strfind((const char *)stbuf, slen, "page=5/6") >= 0, "rptr_state_reports_5_of_6");
        for (u32 m = 0u; m < 5u; m++) {
            CHECK(ui_call_surface(t_ui, t_node, 1400, t_surf, m) != 0, "rptr_archive_all_5_surfaces");
        }
        CHECK(ui_call_render(t_ui, t_node, 1400, t_fb1) != 0, "rptr_archive_oled");
        CHECK(t_popcount_buf(t_fb1, 1024) >= 160u, "rptr_archive_oled_pixels");
        u32 h_arch_live = t_fnv1a(t_fb1, 1024);

        /* Wrap from page 5 -> 0 */
        ui_call_btn(t_ui, 1, MC_ADV_TYPE_REPEATER, 1500);
        CHECK_EQ(ui_get_page(t_ui), 0u, "rptr_spool_on_wraps_at_6");

        /* 12c. needs_format -> still exposes page 5 with format warning + hold action 6 */
        g_ui_spool_info[0] = 0u;
        g_ui_spool_info[1] = 1u; /* needs_format */
        ui_set_page(t_ui, UI_PAGE_RPTR_ARCHIVE);
        CHECK_EQ(ui_call_btn(t_ui, 3, MC_ADV_TYPE_REPEATER, 1600), 6u, "rptr_needs_fmt_hold_act_6");
        CHECK(ui_call_render(t_ui, t_node, 1700, t_fb2) != 0, "rptr_needs_fmt_oled");
        CHECK(t_fnv1a(t_fb2, 1024) != h_arch_live, "rptr_needs_fmt_differs_from_live");
        for (u32 m = 0u; m < 5u; m++) {
            CHECK(ui_call_surface(t_ui, t_node, 1700, t_surf, m) != 0, "rptr_needs_fmt_all_5_surfaces");
        }

        /* 12d. Companion CatchUp overlay (UI_PAGE_CATCHUP) + monotonic progress + press=Stop */
        reset_all();
        ui_set_mode(t_ui, 1); /* MANUAL lit */
        ui_set_role(t_ui, t_node, MC_ADV_TYPE_CHAT);
        wr_le16(t_node + NODE_OFF_BATT_MV, 4050u);
        g_ui_catchup_info[0] = 1u; /* active */
        g_ui_catchup_info[2] = 1u; /* history_gap */
        wr_le16(g_ui_catchup_info + 4, 4u);  /* page_seq */
        wr_le16(g_ui_catchup_info + 6, 4u);  /* rx_items */
        wr_le16(g_ui_catchup_info + 8, 26u); /* snap_rem */
        wr_le16(g_ui_catchup_info + 10, 30u);/* snap_total */
        strcpy((char *)(g_ui_catchup_info + 12), "Omsk-RPT");

        CHECK(ui_call_render(t_ui, t_node, 2000, t_fb1) != 0, "catchup_oled_4_of_30");
        u32 cp0 = t_popcount_buf(t_fb1, 1024);
        slen = mc_ui_format_state(t_node, stbuf, sizeof(stbuf));
        CHECK(t_strfind((const char *)stbuf, slen, "page=CATCHUP") >= 0, "catchup_state_reports_catchup");

        wr_le16(g_ui_catchup_info + 6, 26u);
        wr_le16(g_ui_catchup_info + 8, 4u);
        CHECK(ui_call_render(t_ui, t_node, 2100, t_fb2) != 0, "catchup_oled_26_of_30");
        CHECK(t_popcount_buf(t_fb2, 1024) > cp0, "catchup_progress_bar_grows");
        for (u32 m = 0u; m < 5u; m++) {
            CHECK(ui_call_surface(t_ui, t_node, 2200, t_surf, m) != 0, "catchup_all_5_surfaces");
        }
        /* OFF mode stays dark even while catchup runs */
        ui_set_mode(t_ui, 2);
        CHECK_EQ(ui_call_render(t_ui, t_node, 2300, t_fb1), 0u, "catchup_respects_mode_off");
        /* Button press stops catchup */
        ui_set_mode(t_ui, 1);
        CHECK_EQ(ui_call_btn(t_ui, 1, MC_ADV_TYPE_CHAT, 2400), UI_ACTION_CATCHUP_STOP, "catchup_btn_stop_ret");
        CHECK_EQ(g_ui_catchup_info[0], 0u, "catchup_btn_stop_clears_active");
        t_pass("ui_rptr_spooler_tab_and_comp_catchup_overlay");
    }

    /* 13. Neighbors screen: filter last_seen==0 stubs, sort newest-first, Paper 250x122 >5 overflow */
    {
        reset_all();
        ui_set_mode(t_ui, 1); /* MANUAL lit */
        ui_set_role(t_ui, t_node, MC_ADV_TYPE_REPEATER);
        ui_set_page(t_ui, 1); /* Соседи */
        wr_le32(t_node + NODE_OFF_RTC_SEC, 1797078840u);
        wr_le16(t_node + NODE_OFF_BATT_MV, 4330u);

        /* Baseline empty Соседи on OLED + Paper 250x122 */
        CHECK(ui_call_render(t_ui, t_node, 3000, t_fb1) != 0u, "nbr_empty_oled");
        u32 h_empty_oled = t_fnv1a(t_fb1, 1024);
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, 4u) != 0u, "nbr_empty_paper");
        u32 h_empty_paper = t_fnv1a(t_surf, 3904);

        /* Three zeroed last_seen==0 stubs in slots 0..2 MUST render identically to empty */
        u8 *nb = t_node + NODE_OFF_NEIGHBORS;
        for (u32 i = 0u; i < 3u; i++) {
            u8 *e = nb + i * NEIGHBOR_STRIDE;
            memset(e, 0, NEIGHBOR_STRIDE);
            e[0] = (u8)(0x81u + i);
            e[1] = (u8)(0x92u + i);
            e[39] = 3u; /* PERM_ACL_ADMIN */
        }
        wr_le32(t_node + NODE_OFF_NEIGHBOR_COUNT, 3u);
        CHECK(ui_call_render(t_ui, t_node, 3000, t_fb2) != 0u, "nbr_stubs_oled");
        CHECK_EQ(t_fnv1a(t_fb2, 1024), h_empty_oled, "nbr_stubs_ignored_oled");
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, 4u) != 0u, "nbr_stubs_paper");
        CHECK_EQ(t_fnv1a(t_surf, 3904), h_empty_paper, "nbr_stubs_ignored_paper");

        /* Real neighbors appended at slots 3..4 MUST appear even behind 3 stubs & sort newest-first */
        u8 *e3 = nb + 3u * NEIGHBOR_STRIDE;
        memset(e3, 0, NEIGHBOR_STRIDE);
        e3[0] = 0xAAu; e3[1] = 0x11u;
        wr_le32(e3 + 32u, 1797078500u); /* older */
        e3[36] = (u8)(i8)(-12);
        e3[37] = (u8)(i8)(-95);
        memcpy(e3 + 40u, "OldRPT", 7u);

        u8 *e4 = nb + 4u * NEIGHBOR_STRIDE;
        memset(e4, 0, NEIGHBOR_STRIDE);
        e4[0] = 0xBBu; e4[1] = 0x22u;
        wr_le32(e4 + 32u, 1797078800u); /* newer */
        e4[36] = 32;
        e4[37] = (u8)(i8)(-72);
        memcpy(e4 + 40u, "NewRPT", 7u);
        wr_le32(t_node + NODE_OFF_NEIGHBOR_COUNT, 5u);

        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, 4u) != 0u, "nbr_real_paper");
        u32 h_two_paper = t_fnv1a(t_surf, 3904);
        CHECK(h_two_paper != h_empty_paper, "nbr_real_visible_behind_stubs");

        /* Swapping order in array must produce identical Paper output (sorted by last_seen) */
        u8 tmp[NEIGHBOR_STRIDE];
        memcpy(tmp, e3, NEIGHBOR_STRIDE);
        memcpy(e3, e4, NEIGHBOR_STRIDE);
        memcpy(e4, tmp, NEIGHBOR_STRIDE);
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, 4u) != 0u, "nbr_swapped_paper");
        CHECK_EQ(t_fnv1a(t_surf, 3904), h_two_paper, "nbr_sorted_by_recency");

        /* 6 valid neighbors on Paper 250x122 render 4 + "+2" cleanly */
        for (u32 i = 0u; i < 6u; i++) {
            u8 *e = nb + i * NEIGHBOR_STRIDE;
            memset(e, 0, NEIGHBOR_STRIDE);
            e[0] = (u8)(0x10u + i);
            e[1] = (u8)(0xA0u + i);
            wr_le32(e + 32u, 1797078800u - i * 120u);
            e[36] = (u8)(i8)(28 - (i32)i * 6);
            e[37] = (u8)(i8)(-75 - (i32)i * 3);
        }
        wr_le32(t_node + NODE_OFF_NEIGHBOR_COUNT, 6u);
        CHECK(ui_call_surface(t_ui, t_node, 3000, t_surf, 4u) != 0u, "nbr_6_overflow_paper");
        CHECK(t_fnv1a(t_surf, 3904) != h_two_paper, "nbr_6_overflow_distinct");
        t_pass("ui_neighbors_filter_sort_and_paper250");
    }

    /* 14. Repeater Traffic page: ERR = CRC / (CRC + RX) * 100% & live TX/RX airtime permille */
    {
        reset_all();
        char fmt[32];

        /* 0/0 -> 0.0% */
        wr_le32(t_node + NODE_OFF_RX_COUNT, 0u);
        wr_le32(t_node + NODE_OFF_ERR_COUNT, 0u);
        ui_fmt_rx_err_pct(fmt, t_node);
        CHECK_EQ(strlen(fmt), 4u, "err_pct_zero_len");
        CHECK_MEM(fmt, "0.0%", 4u, "err_pct_zero");

        /* Issue #122 screenshot: RX=787, CRC=26 -> 26/813 = 3.198% -> 3.2% */
        wr_le32(t_node + NODE_OFF_RX_COUNT, 787u);
        wr_le32(t_node + NODE_OFF_ERR_COUNT, 26u);
        ui_fmt_rx_err_pct(fmt, t_node);
        CHECK_EQ(strlen(fmt), 4u, "err_pct_issue122_len");
        CHECK_MEM(fmt, "3.2%", 4u, "err_pct_issue122");

        /* Live repeater sample: RX=2159, CRC=251 -> 251/2410 = 10.415% -> 10.4% */
        wr_le32(t_node + NODE_OFF_RX_COUNT, 2159u);
        wr_le32(t_node + NODE_OFF_ERR_COUNT, 251u);
        ui_fmt_rx_err_pct(fmt, t_node);
        CHECK_EQ(strlen(fmt), 5u, "err_pct_10_4_len");
        CHECK_MEM(fmt, "10.4%", 5u, "err_pct_10_4");

        /* All errors, zero RX -> 100.0% */
        wr_le32(t_node + NODE_OFF_RX_COUNT, 0u);
        wr_le32(t_node + NODE_OFF_ERR_COUNT, 5u);
        ui_fmt_rx_err_pct(fmt, t_node);
        CHECK_EQ(strlen(fmt), 6u, "err_pct_100_len");
        CHECK_MEM(fmt, "100.0%", 6u, "err_pct_100");

        /* Large counts (> 2^32 sum) without 32-bit overflow -> 50.0% */
        wr_le32(t_node + NODE_OFF_RX_COUNT, 0xFFFFFF00u);
        wr_le32(t_node + NODE_OFF_ERR_COUNT, 0xFFFFFF00u);
        ui_fmt_rx_err_pct(fmt, t_node);
        CHECK_EQ(strlen(fmt), 5u, "err_pct_u64_len");
        CHECK_MEM(fmt, "50.0%", 5u, "err_pct_u64_no_overflow");

        /* Airtime formatter + clamp > 1000 */
        g_ui_air_tx_permille = 0u;
        g_ui_air_rx_permille = 0u;
        ui_fmt_airtime_val(fmt);
        CHECK_EQ(strlen(fmt), 11u, "air_fmt_zero_len");
        CHECK_MEM(fmt, "0.0% / 0.0%", 11u, "air_fmt_zero");

        g_ui_air_tx_permille = 29u;
        g_ui_air_rx_permille = 123u;
        ui_fmt_airtime_val(fmt);
        CHECK_EQ(strlen(fmt), 12u, "air_fmt_live_len");
        CHECK_MEM(fmt, "2.9% / 12.3%", 12u, "air_fmt_live");

        g_ui_air_tx_permille = 1500u;
        g_ui_air_rx_permille = 1000u;
        ui_fmt_airtime_val(fmt);
        CHECK_EQ(strlen(fmt), 15u, "air_fmt_clamp_len");
        CHECK_MEM(fmt, "100.0% / 100.0%", 15u, "air_fmt_clamp");

        /* Render Repeater Traffic across all 5 surfaces and verify ERR & airtime change pixels */
        ui_set_mode(t_ui, 1); /* MANUAL lit */
        ui_set_role(t_ui, t_node, MC_ADV_TYPE_REPEATER);
        ui_set_page(t_ui, 2); /* Трафик */
        wr_le16(t_node + NODE_OFF_BATT_MV, 4210u);
        wr_le32(t_node + NODE_OFF_RX_COUNT, 787u);
        wr_le32(t_node + NODE_OFF_TX_COUNT, 462u);
        wr_le32(t_node + NODE_OFF_FWD_COUNT, 52u);
        wr_le32(t_node + NODE_OFF_ERR_COUNT, 0u);
        g_ui_air_tx_permille = 0u;
        g_ui_air_rx_permille = 0u;
        CHECK(ui_call_surface(t_ui, t_node, 4000, t_surf, 4u) != 0u, "traffic_paper_zero");
        u32 h_zero = t_fnv1a(t_surf, 3904);

        wr_le32(t_node + NODE_OFF_ERR_COUNT, 26u);
        CHECK(ui_call_surface(t_ui, t_node, 4000, t_surf, 4u) != 0u, "traffic_paper_err");
        u32 h_err = t_fnv1a(t_surf, 3904);
        CHECK(h_err != h_zero, "traffic_paper_err_pct_updates_pixels");

        g_ui_air_tx_permille = 29u;
        g_ui_air_rx_permille = 123u;
        CHECK(ui_call_surface(t_ui, t_node, 4000, t_surf, 4u) != 0u, "traffic_paper_air");
        u32 h_air = t_fnv1a(t_surf, 3904);
        CHECK(h_air != h_err, "traffic_paper_airtime_updates_pixels");

        for (u32 m = 0u; m < 5u; m++) {
            CHECK(ui_call_surface(t_ui, t_node, 4000, t_surf, m) != 0u, "traffic_all_5_surfaces");
        }
        t_pass("ui_rptr_traffic_err_pct_and_airtime");
    }

    t_puts("=== ALL UI + OTA TESTS PASSED ===\n");
    return 0;
}
