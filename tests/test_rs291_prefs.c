#include "../src/include/mc_comp.h"
#include "../src/include/mc_rs_prefs.h"

extern u32 mc_repeater_save_acl(const FlashOps *, u32, u8 *);
extern i32 mc_storage_load_pair_safe(const FlashOps *, u32, u32, u8 *, u32);
extern u32 mc_storage_save_pair_safe(const FlashOps *, u32, u32, const u8 *, u32);
void t_pass(const char *);
void sys_exit(int);
#define REQ(x) do { if (!(x)) sys_exit(__LINE__); } while (0)
static u8 nor[0x220000], scratch[4096];
static u32 fa(u32 address) {
    return address >= 0x01000000u ? address - 0x01000000u + 0x100000u : address;
}
static NodeState node;
static i32 rd(void *ctx, u32 a, u8 *p, u32 n) {
    (void)ctx;
    a = fa(a);
    if (a+n > sizeof(nor)) return MC_FL_ERR;
    memcpy(p, nor+a, n);
    return MC_FL_OK;
}
static i32 wr(void *ctx, u32 a, const u8 *p, u32 n) {
    (void)ctx;
    a = fa(a);
    if (a+n > sizeof(nor)) return MC_FL_ERR;
    while (n--) nor[a++] &= *p++;
    return MC_FL_OK;
}
static i32 er(void *ctx, u32 a, u32 n) {
    (void)ctx;
    a = fa(a);
    if (a+n > sizeof(nor)) return MC_FL_ERR;
    memset(nor+a, 255, n);
    return MC_FL_OK;
}
static const FlashOps flash = {rd, wr, er, 0};

static void seed(u32 base, u32 board, const char *prefs, u32 len) {
    u8 id[96];
    memset(id, 0x24, 64);
    memset(id+64, 0x57, 32);
    memset(nor, 255, sizeof(nor));
    memset(&node, 0, sizeof(node));
    memset(&g_cli_prefs, 0, sizeof(g_cli_prefs));
    node.board_id = (u8)board;
    REQ(mc_storage_save_pair_safe(&flash, base, base+0x1000, id, sizeof(id)));
    REQ(mc_storage_save_pair_safe(&flash, base+0x2000, base+0x3000, (const u8 *)prefs, len));
}
static u32 load_comp(u32 base) {
#if defined(ARCH_ARM)
    (void)base;
    u32 lna = 0;
    return mc_companion_load_mcrs_flash(&node, &flash, scratch, &lna);
#else
    return mc_companion_load_mcrs_flash(&node, &flash, base, 0x33000, scratch);
#endif
}
/* Narrow boot-loader fixture: synthetic MCRS slots and the real parsers, not
 * board startup, RF communication, calibrated ADC readings or OTA writing. */
static void rs_board_profile(u32 board, bool companion, u32 base, u32 expected_adc, const char *label) {
    static const char prefs[] = "name=RS291\nf_txdelay=0.8\nd_txdelay=0.6\n"
        "int_thr=99\nagc_int=3\nmulti_ack=1\nrt_path=1\n"
        "adc_mult=4.307\nwifi_ssid=Lab\\\\mesh\n";
    seed(base, board, prefs, sizeof(prefs) - 1u);
    if (companion) {
        u8 chan[65] = {1u, 'R', 'S'};
        memset(chan+33, 0x22, 32);
        REQ(mc_storage_save_pair_safe(&flash, base+0x4000u, base+0x5000u, chan, sizeof(chan)));
        memset(&g_comp_channels[1], 0, sizeof(g_comp_channels[1]));
        REQ(load_comp(base) == 1u);
        REQ(g_comp_channels[1].used && !memcmp(g_comp_channels[1].name, "RS", 3u));
        REQ(!memcmp(g_comp_channels[1].secret, chan+33, 32u));
    } else {
        REQ(mc_repeater_load_mcrs_flash(&node, &flash, base, scratch) == 1u);
    }
    REQ(node.pub_key[0] == 0x57u && node.prv_key[0] == 0x24u);
    REQ(!memcmp(node.node_name, "RS291", 6u));
    REQ(g_cli_prefs.tx_delay_x1000 == 800u && g_cli_prefs.direct_tx_delay_x1000 == 600u);
    REQ(g_cli_prefs.int_thresh == 99u && g_cli_prefs.agc_reset_s == 12u);
    REQ(g_cli_prefs.multi_acks == 1u && node.adc_mult_x1000 == expected_adc);
    REQ(!memcmp(g_rptr_wifi_ssid, "Lab\\mesh", 9u));
    REQ(g_rptr_ble_en == (companion ? 1u : 0u));
    t_pass(label);
}

static void rs_each_board_role(void) {
#if defined(ARCH_ARM)
    rs_board_profile(BOARD_PROMICRO, false, 0xDA000, 4900, "rs291_promicro_repeater");
    rs_board_profile(BOARD_PROMICRO, true, 0x8F000, 4900, "rs291_promicro_companion");
    rs_board_profile(BOARD_T114, false, 0xDA000, 4900, "rs291_t114_repeater");
    rs_board_profile(BOARD_T114, true, 0x8F000, 4900, "rs291_t114_companion");
    rs_board_profile(BOARD_T096, true, 0x9C000, 4900, "rs291_t096_companion");
    rs_board_profile(BOARD_MESHPOCKET, true, 0x9C000, 4900, "rs291_mesh_pocket_companion");
    rs_board_profile(BOARD_TECHO, false, 0x01000000, 5880, "rs291_t_echo_repeater");
    rs_board_profile(BOARD_TECHO, true, 0x01010000, 0, "rs291_t_echo_companion");
#elif defined(ARCH_RV32)
    rs_board_profile(BOARD_XIAO_C6, false, 0x1000, 0, "rs291_xiao_c6_repeater");
    rs_board_profile(BOARD_XIAO_C6, true, 0x1000, 0, "rs291_xiao_c6_companion");
#else
    rs_board_profile(BOARD_HELTEC_V4, false, 0x1000, 3894, "rs291_heltec_v4_repeater");
    rs_board_profile(BOARD_HELTEC_V4, true, 0x1000, 3894, "rs291_heltec_v4_companion");
    rs_board_profile(BOARD_HELTEC_V3, false, 0x1000, 3894, "rs291_heltec_v3_repeater");
    rs_board_profile(BOARD_HELTEC_V3, true, 0x1000, 3894, "rs291_heltec_v3_companion");
    rs_board_profile(BOARD_HELTEC_PAPER, false, 0x1000, 4307, "rs291_heltec_paper_repeater");
    rs_board_profile(BOARD_HELTEC_PAPER, true, 0x1000, 4307, "rs291_heltec_paper_companion");
    rs_board_profile(BOARD_T3S3, false, 0x1000, 0, "rs291_t3s3_repeater");
    rs_board_profile(BOARD_T3S3, true, 0x1000, 0, "rs291_t3s3_companion");
#endif
}

void test_rs291_prefs(void) {
    static const char native[] = "name=FW\ntxdelay=0.8\ndirect_txdelay=0.6\nint_thresh=99\nagc_reset_interval=12\nadc_mult=4.307\ngps_interval=6\nwifi_ssid=Lab\\\\mesh\n";
    static const char rs[] = "name=RS291\nf_txdelay=0.8\nd_txdelay=0.6\nint_thr=99\nagc_int=3\nmulti_ack=1\nadc_mult=5.42\ngps_interval=60\nwifi_ssid=Lab\\\\mesh\n";
    static const char rs_comp[] = "name=RS291\nf_txdelay=0.8\nd_txdelay=0.6\nint_thr=99\nagc_int=3\nmulti_ack=1\nrt_path=1\nman_add=1\nauto_max=7\nauto_add=1\nadc_mult=4.307\nwifi_ssid=Lab\\\\mesh\n";

    REQ(mc_rs_adc_divider(BOARD_HELTEC_V4, 5420u, true, false) == 4900u);
    REQ(mc_rs_adc_divider(BOARD_T114, 4307u, true, false) == 4900u);
    REQ(mc_rs_adc_divider(BOARD_T096, 4900u, true, false) == 5575u);
    REQ(mc_rs_adc_divider(BOARD_T3S3, 2400u, true, false) == 0u);
    REQ(mc_rs_adc_divider(BOARD_HELTEC_V4, 5420u, false, false) == 5420u);
    REQ(mc_rs_adc_divider(BOARD_T096, 0u, true, false) == 0u);
    t_pass("rs291_adc_units_are_board_specific");
    for (u32 i = 1u; i <= 4u; ++i) {
        REQ(mc_rs_s3_bond_len(41u * i) == 0u);
        REQ(mc_rs_s3_bond_len(50u * i) == 50u * i);
    }
    t_pass("esp32s3_bonds_accept_only_native_stride");

    g_rptr_admin_cnt = 0u;
    memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
    seed(0x1000u, BOARD_HELTEC_V4, rs, sizeof(rs)-1u);
    static u8 acl[136u*26u+2u+4u*26u];
    memset(acl, 0, sizeof(acl));
    for (u32 i = 0; i < 26; ++i) {
        acl[136u*i] = (u8)(i+1u);
        acl[136u*i+32u] = 2;
    }
    acl[136u*26u] = 'T';
    acl[136u*26u+1u] = 'S';
    acl[136u*26u+2u] = 42u;
    REQ(mc_storage_save_pair_safe(&flash, 0x5000u, 0x6000u, acl, sizeof(acl)));
    REQ(mc_repeater_load_mcrs_flash(&node, &flash, 0x1000u, scratch) == 1u);
    REQ(g_cli_prefs.tx_delay_x1000 == 800 && g_cli_prefs.direct_tx_delay_x1000 == 600);
    REQ(g_cli_prefs.agc_reset_s == 12 && g_cli_prefs.int_thresh == 99 && g_cli_prefs.multi_acks == 1);
    REQ(g_cli_prefs.gps_interval_h == 1 && node.adc_mult_x1000 == 4900);
    REQ(!memcmp(g_rptr_wifi_ssid, "Lab\\mesh", 9));
    REQ(node.neighbor_count == 26u && g_rptr_admin_cnt == 16u);
    REQ(g_rptr_admin_acl[0].last_ts == 42u);
    REQ(mc_repeater_save_acl(&flash, 0x1000u, scratch) == 1u);
    REQ(mc_storage_load_pair_safe(&flash, 0x5000u, 0x6000u, scratch, sizeof(scratch)) == 16*140+2);
    REQ(scratch[16u*136u] == 'T' && scratch[16u*136u+1u] == 'S' && scratch[16u*136u+2u] == 42u);
    t_pass("rs291_repeater_prefs_and_large_acl_load");
    seed(0x1000u, BOARD_HELTEC_V4, native, sizeof(native)-1u);
    REQ(mc_repeater_load_mcrs_flash(&node, &flash, 0x1000u, scratch) == 1u);
    REQ(g_cli_prefs.gps_interval_h == 6 && node.adc_mult_x1000 == 4307);
    REQ(!memcmp(g_rptr_wifi_ssid, "Lab\\\\mesh", 10));
    t_pass("native_repeater_prefs_not_reinterpreted");

#if defined(ARCH_ARM)
    const u32 comp_base = 0x9C000u;
#else
    const u32 comp_base = 0x1000u;
#endif
    seed(comp_base, BOARD_T096, rs_comp, sizeof(rs_comp)-1u);
    REQ(load_comp(comp_base) == 1u);
    REQ(g_cli_prefs.tx_delay_x1000 == 800 && g_cli_prefs.direct_tx_delay_x1000 == 600);
    REQ(g_cli_prefs.agc_reset_s == 12 && g_cli_prefs.int_thresh == 99 && g_comp_multi_acks == 1);
    REQ(g_comp_manual_add == 1 && g_comp_autoadd_hops == 7 && g_comp_autoadd_cfg == 1);
    REQ(g_cli_prefs.rtpath == 1 && node.adc_mult_x1000 == 4900);
    REQ(!memcmp(g_rptr_wifi_ssid, "Lab\\mesh", 9));
    t_pass("rs291_companion_aliases_and_adc_load");
    rs_each_board_role();
}
