/* ============================================================================
 * Regression tests for the 2026-12-23 security audit (proto-parity suite).
 * Uses the real structs and the real handlers; flash is a RAM NOR model.
 * ============================================================================ */
#include "../src/include/mc_comp.h"
#include "../src/include/mc_ota.h"

void t_pass(const char *name);
void t_fail(const char *name, const char *detail, u32 got, u32 exp) __attribute__((noreturn));

#define SEC_CHECK(cond, name) do { if (!(cond)) t_fail((name), #cond, 0u, 1u); } while (0)
#define SEC_EQ(got, exp, name) do { \
    u32 _g = (u32)(got), _e = (u32)(exp); \
    if (_g != _e) t_fail((name), #got " == " #exp, _g, _e); \
} while (0)

/* ---- RAM NOR flash ---- */
static u8 sec_nor[0x12000];
static u8 sec_scratch[4096];

static i32 sec_rd(void *ctx, u32 a, u8 *p, u32 n) {
    (void)ctx;
    if (a + n > sizeof(sec_nor)) return MC_FL_ERR;
    memcpy(p, sec_nor + a, n);
    return MC_FL_OK;
}
static i32 sec_wr(void *ctx, u32 a, const u8 *p, u32 n) {
    (void)ctx;
    if (a + n > sizeof(sec_nor)) return MC_FL_ERR;
    while (n--) sec_nor[a++] &= *p++;
    return MC_FL_OK;
}
static i32 sec_er(void *ctx, u32 a, u32 n) {
    (void)ctx;
    if (a + n > sizeof(sec_nor)) return MC_FL_ERR;
    memset(sec_nor + a, 0xFF, n);
    return MC_FL_OK;
}
static const FlashOps sec_flash = { sec_rd, sec_wr, sec_er, 0 };
#define SEC_BASE 0x1000u

/* ---- Nodes & packets ---- */
static NodeState sec_node, sec_admin;
static Packet    sec_pkt, sec_reply, sec_ack;

static void sec_init_node(NodeState *n, u8 seed_byte, u8 role) {
    u8 seed[32];
    memset(n, 0, sizeof(*n));
    memset(seed, seed_byte, sizeof(seed));
    mc_ed25519_from_seed(seed, n->prv_key, n->pub_key);
    n->role    = role;
    n->rtc_sec = 1800000000u;
}

/* Encrypted peer datagram from -> to: payload = to_hash | from_hash | MAC+AES(plain) */
static void sec_build_dg(const NodeState *from, const NodeState *to, u8 ptype,
                         const u8 *plain, u32 len, Packet *out) {
    u8 secret[32];
    memset(out, 0, sizeof(*out));
    SEC_EQ(mc_ed25519_key_exchange(from->prv_key, to->pub_key, secret), 1u, "sec_ecdh");
    out->header      = (u8)((ptype << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    out->payload[0]  = to->pub_key[0];
    out->payload[1]  = from->pub_key[0];
    out->payload_len = (u16)(2u + mc_encrypt_then_mac(secret, out->payload + 2u, plain, len));
}

static void sec_build_cli(const NodeState *from, const NodeState *to, u32 ts,
                          const char *cmd, Packet *out) {
    u8 plain[128];
    u32 n = 0u;
    mc_wr_le32(plain, ts);
    plain[4] = (u8)(MC_TXT_TYPE_CLI_COMMAND << 2);
    while (cmd[n] != 0) { plain[5u + n] = (u8)cmd[n]; n++; }
    plain[5u + n] = 0u;
    sec_build_dg(from, to, MC_PT_TXT_MSG, plain, 6u + n, out);
}

/* H1: a recorded admin "reboot" must not run again after the reboot it caused. */
static void test_admin_replay_survives_reboot(void) {
    memset(sec_nor, 0xFF, sizeof(sec_nor));
    sec_init_node(&sec_node, 0x31u, MC_ADV_TYPE_REPEATER);
    sec_init_node(&sec_admin, 0x62u, MC_ADV_TYPE_CHAT);
    mc_cli_prefs_ensure_init();
    g_cli_prefs.acl_dirty = 0u;
    g_cli_prefs.acl_ts_dirty = 0u;
    memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
    g_rptr_admin_cnt = 0u;
    SEC_EQ(mc_repeater_save_identity(&sec_node, &sec_flash, SEC_BASE), 1u, "h1_save_id");

    /* Admin logged in long ago: that timestamp is what flash knows. */
    SEC_EQ(mc_repeater_acl_upsert(sec_admin.pub_key, PERM_ACL_ADMIN, 1000u), 1u, "h1_acl");
    g_cli_prefs.acl_dirty = 1u;
    (void)mc_repeater_flush_dirty(&sec_node, 0, &sec_flash, SEC_BASE, sec_scratch, 1000u, 0, 0);
    SEC_EQ(g_cli_prefs.acl_dirty, 0u, "h1_acl_saved");

    sec_node.uptime_ms = 5000u;
    sec_build_cli(&sec_admin, &sec_node, 2000u, "reboot", &sec_pkt);
    SEC_EQ(mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack), 1u, "h1_reboot_rx");
    SEC_CHECK((sec_node.flags & NODE_FLAG_REBOOT) != 0u, "h1_reboot_runs_once");
    SEC_EQ(g_cli_prefs.acl_ts_dirty, 1u, "h1_ts_marked");

    /* Idle traffic coalesces; the pre-reboot path does not wait. */
    mc_repeater_acl_ts_poll(5000u + RPTR_ACL_TS_SAVE_MS - 1u, 0u);
    SEC_EQ(g_cli_prefs.acl_dirty, 0u, "h1_coalesced");
    mc_repeater_acl_ts_poll(5000u + RPTR_ACL_TS_SAVE_MS, 0u);
    SEC_EQ(g_cli_prefs.acl_dirty, 1u, "h1_saved_after_window");
    g_cli_prefs.acl_dirty = 0u;
    g_cli_prefs.acl_ts_dirty = 1u;
    mc_repeater_acl_ts_poll(0u, 1u);
    SEC_EQ(g_cli_prefs.acl_dirty, 1u, "h1_forced_before_reboot");
    (void)mc_repeater_flush_dirty(&sec_node, 0, &sec_flash, SEC_BASE, sec_scratch, 20000u, 0, 0);

    /* Reboot: RAM is gone, flash stays. */
    memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
    g_rptr_admin_cnt = 0u;
    sec_node.flags = 0u;
    sec_node.neighbor_count = 0u;
    SEC_EQ(mc_repeater_load_mcrs_flash(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "h1_reload");
    SEC_EQ(g_rptr_admin_cnt, 1u, "h1_acl_reloaded");
    SEC_EQ(g_rptr_admin_acl[0].last_ts, 2000u, "h1_ts_reloaded");
    (void)mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack);
    SEC_EQ(sec_node.flags & NODE_FLAG_REBOOT, 0u, "h1_replay_ignored");

    /* A genuinely new command still works. */
    sec_build_cli(&sec_admin, &sec_node, 2001u, "reboot", &sec_pkt);
    SEC_EQ(mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack), 1u, "h1_new_rx");
    SEC_CHECK((sec_node.flags & NODE_FLAG_REBOOT) != 0u, "h1_new_reboot_runs");

    memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
    /* A bot that polls values must not wear out the flash */
    static const struct { const char *cmd; u32 ro; } k_cmd[] = {
        { "get name", 1u }, { "12|get name", 1u }, { "stats", 1u }, { "clock", 1u }, { " ver \r", 1u },
        { "clock sync", 0u }, { "statsx", 0u }, { "reboot", 0u }, { "12|set name x", 0u }, { "", 0u },
    };
    for (u32 i = 0u; i < sizeof(k_cmd) / sizeof(k_cmd[0]); i++) {
        u32 n = 0u;
        while (k_cmd[i].cmd[n] != 0) n++;
        SEC_EQ(mc_cli_is_read_only((const u8 *)k_cmd[i].cmd, n) ? 1u : 0u, k_cmd[i].ro, "h1_read_only");
    }
    g_rptr_admin_cnt = 0u;
    g_cli_prefs.acl_dirty = 0u;
    g_cli_prefs.acl_ts_dirty = 0u;
    t_pass("sec_h1_admin_replay_survives_reboot");
}

/* H2: a recorded remote CLI command must not run twice on a companion. */
static void test_companion_rcli_replay(void) {
    u8 pub[32];
    memset(sec_nor, 0xFF, sizeof(sec_nor));
    sec_init_node(&sec_node, 0x33u, MC_ADV_TYPE_CHAT);
    sec_init_node(&sec_admin, 0x64u, MC_ADV_TYPE_CHAT);
    mc_cli_prefs_ensure_init();
    memset(g_comp_rcli_seen, 0, sizeof(g_comp_rcli_seen));
    g_comp_rcli_floor  = 0u;
    g_comp_contact_cnt = 1u;
    memset(&g_comp_contacts[0], 0, sizeof(g_comp_contacts[0]));
    memcpy(g_comp_contacts[0].pub_key, sec_admin.pub_key, 32u);
    g_comp_contacts[0].type         = MC_ADV_TYPE_CHAT;
    g_comp_contacts[0].flags        = MC_CONTACT_FLAG_REMOTE_CLI;
    g_comp_contacts[0].out_path_len = OUT_PATH_UNKNOWN;

    g_cli_prefs.prefs_dirty = 0u;
    sec_build_cli(&sec_admin, &sec_node, 5000u, "42|get name", &sec_pkt);
    (void)mc_companion_rx_packet(&sec_node, &sec_pkt, 0, &sec_ack);
    SEC_CHECK(sec_ack.payload_len != 0u, "h2_get_runs");
    SEC_EQ(g_cli_prefs.prefs_dirty, 0u, "h2_get_does_not_write_flash");

    sec_build_cli(&sec_admin, &sec_node, 5001u, "reboot", &sec_pkt);
    sec_ack.payload_len = 0u;
    (void)mc_companion_rx_packet(&sec_node, &sec_pkt, 0, &sec_ack);
    SEC_CHECK((sec_node.flags & NODE_FLAG_REBOOT) != 0u, "h2_reboot_runs_once");
    SEC_CHECK(sec_ack.payload_len != 0u, "h2_reboot_reply");
    SEC_EQ(g_cli_prefs.prefs_dirty, 1u, "h2_ts_to_be_saved");

    sec_node.flags = 0u;
    sec_ack.payload_len = 0u;
    (void)mc_companion_rx_packet(&sec_node, &sec_pkt, 0, &sec_ack);
    SEC_EQ(sec_node.flags & NODE_FLAG_REBOOT, 0u, "h2_replay_same_session");
    SEC_EQ(sec_ack.payload_len, 0u, "h2_replay_no_reply");

    /* Same after a reboot: only flash survives. */
    SEC_EQ(mc_companion_save_prefs(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "h2_save");
    memset(g_comp_rcli_seen, 0, sizeof(g_comp_rcli_seen));
    SEC_EQ(mc_companion_load_prefs(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "h2_load");
    SEC_EQ(g_comp_rcli_seen[0].ts, 5001u, "h2_ts_reloaded");
    sec_node.flags = 0u;
    (void)mc_companion_rx_packet(&sec_node, &sec_pkt, 0, &sec_ack);
    SEC_EQ(sec_node.flags & NODE_FLAG_REBOOT, 0u, "h2_replay_after_reboot");

    /* Table overflow: evicting an admin must not re-open his old commands. */
    memset(g_comp_rcli_seen, 0, sizeof(g_comp_rcli_seen));
    g_comp_rcli_floor = 0u;
    memset(pub, 0, sizeof(pub));
    for (u32 i = 0u; i <= COMP_RCLI_ADMINS; i++) {
        pub[0] = (u8)(i + 1u);
        SEC_EQ(cmp_rcli_accept(pub, 100u + i), 1u, "h2_table_fill");
    }
    pub[0] = 1u; /* evicted by the last insert */
    SEC_EQ(cmp_rcli_accept(pub, 100u), 0u, "h2_evicted_replay_rejected");
    SEC_EQ(cmp_rcli_accept(pub, 200u), 1u, "h2_evicted_new_command_ok");

    memset(g_comp_rcli_seen, 0, sizeof(g_comp_rcli_seen));
    g_comp_rcli_floor  = 0u;
    g_comp_contact_cnt = 0u;
    g_cli_prefs.prefs_dirty = 0u;
    t_pass("sec_h2_companion_remote_cli_replay");
}

/* Test builds carry no root of their own; a pinned line ahead of the tested one stands for it. */
#define SEC_BUILTIN "ota_root=a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5a5\n"

/* H5/H6: who may flash this node is decided by the build or by the owner at the console. */
static u32 sec_load_root(const char *line) {
    u32 n = 0u;
    while (line[n] != 0) n++;
    memset(sec_nor, 0xFF, sizeof(sec_nor));
    SEC_EQ(mc_repeater_save_identity(&sec_node, &sec_flash, SEC_BASE), 1u, "h5_id");
    SEC_EQ(mc_storage_save_pair_safe(&sec_flash, SEC_BASE + 0x2000u, SEC_BASE + 0x3000u,
                                     (const u8 *)line, n), 1u, "h5_prefs");
    mc_cli_prefs_reset();
    mc_cli_prefs_ensure_init();
    SEC_EQ(mc_repeater_load_mcrs_flash(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "h5_load");
    return g_rptr_ota_policy.root_cnt;
}

static void test_root_pinning(void) {
    static const char set_root[] =
        "set fw.root 1111111111111111111111111111111111111111111111111111111111111111";
    static u8 out[256];
    u32 n;
    sec_init_node(&sec_node, 0x35u, MC_ADV_TYPE_REPEATER);

    SEC_EQ(sec_load_root(SEC_BUILTIN "ota_root=off\n"), 1u, "h5_legacy_off_keeps_root");
    SEC_EQ(g_rptr_ota_roots[0], 0xA5u, "h5_legacy_off_root_intact");
    SEC_EQ(sec_load_root(SEC_BUILTIN "ota_root=12zz\n"), 1u, "h5_damaged_list_keeps_root");
    SEC_EQ(g_rptr_ota_roots[0], 0xA5u, "h5_damaged_list_root_intact");
    SEC_EQ(sec_load_root(SEC_BUILTIN "ota_root=unpinned\n"), 0u, "h5_owner_choice_respected");
    SEC_EQ(g_cli_prefs.fw_root_off, 1u, "h5_owner_choice_kept_for_next_save");
    t_pass("sec_h5_stored_off_cannot_drop_builtin_root");

    /* H6: no root yet, remote admin tries to be the first to pin one. */
    g_rptr_cli_non_serial = 1u;
    n = mc_repeater_cli(&sec_node, (const u8 *)set_root, sizeof(set_root) - 1u, out, sizeof(out));
    SEC_CHECK(n > 5u && memcmp(out, "Error", 5u) == 0, "h6_remote_first_pin_denied");
    SEC_EQ(g_rptr_ota_policy.root_cnt, 0u, "h6_remote_first_pin_no_effect");
    g_rptr_cli_non_serial = 0u;
    n = mc_repeater_cli(&sec_node, (const u8 *)set_root, sizeof(set_root) - 1u, out, sizeof(out));
    SEC_CHECK(n > 2u && memcmp(out, "OK", 2u) == 0, "h6_serial_pin_ok");
    SEC_EQ(g_rptr_ota_policy.root_cnt, 1u, "h6_serial_pin_effect");
    n = mc_repeater_cli(&sec_node, (const u8 *)"set fw.root off", 15u, out, sizeof(out));
    SEC_EQ(g_rptr_ota_policy.root_cnt, 0u, "h6_serial_unpin");
    mc_cli_prefs_reset();
    t_pass("sec_h6_root_pinned_from_serial_only");
}

/* M9: after a rollback the node still refuses releases older than one it already ran. */
static void test_release_floor(void) {
    static u8 out[128];
    u32 n;
    (void)sec_load_root("ota_floor=50\n");
    SEC_EQ(g_rptr_ota_policy.min_build, 50u, "m9_floor_above_running_build");
    SEC_EQ(mc_repeater_save_prefs(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "m9_save");
    mc_cli_prefs_reset();
    mc_cli_prefs_ensure_init();
    SEC_EQ(mc_repeater_load_mcrs_flash(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "m9_reload");
    SEC_EQ(g_rptr_ota_policy.min_build, 50u, "m9_floor_persists");
    g_rptr_cli_non_serial = 1u;
    n = mc_repeater_cli(&sec_node, (const u8 *)"set fw.floor off", 16u, out, sizeof(out));
    SEC_CHECK(n > 5u && memcmp(out, "Error", 5u) == 0, "m9_remote_reset_denied");
    SEC_EQ(g_cli_prefs.ota_floor, 50u, "m9_remote_reset_no_effect");
    g_rptr_cli_non_serial = 0u;
    n = mc_repeater_cli(&sec_node, (const u8 *)"set fw.floor off", 16u, out, sizeof(out));
    SEC_CHECK(n > 2u && memcmp(out, "OK", 2u) == 0, "m9_serial_reset_ok");
    SEC_EQ(g_cli_prefs.ota_floor, 0u, "m9_serial_reset_effect");
    mc_cli_prefs_reset();
    t_pass("sec_m9_release_floor");
}

/* H11: the public default password must not admit strangers for the whole uptime. */
static u32 sec_login(u8 seed_byte, u32 ts, const char *pw) {
    static NodeState who;
    u8 secret[32], plain[20];
    sec_init_node(&who, seed_byte, MC_ADV_TYPE_CHAT);
    memset(plain, 0, sizeof(plain));
    mc_wr_le32(plain, ts);
    for (u32 i = 0u; pw[i] != 0; i++) plain[4u + i] = (u8)pw[i];
    memset(&sec_pkt, 0, sizeof(sec_pkt));
    SEC_EQ(mc_ed25519_key_exchange(who.prv_key, sec_node.pub_key, secret), 1u, "h11_ecdh");
    sec_pkt.header     = (u8)((MC_PT_ANON_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    sec_pkt.payload[0] = sec_node.pub_key[0];
    memcpy(sec_pkt.payload + 1u, who.pub_key, 32u);
    sec_pkt.payload_len = (u16)(33u + mc_encrypt_then_mac(secret, sec_pkt.payload + 33u, plain, sizeof(plain)));
    return mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack);
}

static void test_default_password_window(void) {
    u8 out[96];
    sec_init_node(&sec_node, 0x3Bu, MC_ADV_TYPE_REPEATER);
    memcpy(sec_node.admin_pass, RPTR_DEFAULT_ADMIN_PASS, sizeof(RPTR_DEFAULT_ADMIN_PASS));
    memcpy(sec_node.guest_pass, "guestpw", 8u);
    memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
    g_rptr_admin_cnt = 0u;

    g_rptr_default_pass_open = 1u;
    SEC_EQ(sec_login(0x51u, 100u, "password"), 1u, "h11_owner_logs_in_after_power_up");
    SEC_EQ(g_rptr_admin_acl[0].perm, PERM_ACL_ADMIN, "h11_owner_is_admin");
    g_rptr_default_pass_open = 0u;
    SEC_EQ(sec_login(0x52u, 100u, "password"), 0u, "h11_stranger_refused_later");
    SEC_EQ(g_rptr_admin_cnt, 1u, "h11_stranger_not_in_acl");
    SEC_EQ(sec_login(0x51u, 200u, "password"), 1u, "h11_known_admin_still_ok");

    u32 n = mc_repeater_cli(&sec_node, (const u8 *)"password password", 17u, out, sizeof(out));
    SEC_CHECK(n > 5u && memcmp(out, "Error", 5u) == 0, "h11_default_cannot_be_set");
    n = mc_repeater_cli(&sec_node, (const u8 *)"password myOwn1", 15u, out, sizeof(out));
    SEC_CHECK(n > 5u && memcmp(out, "password now", 12u) == 0, "h11_own_password_set");
    SEC_EQ(sec_login(0x52u, 300u, "myOwn1"), 1u, "h11_own_password_works_any_time");
    g_rptr_default_pass_open = 1u;
    memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
    g_rptr_admin_cnt = 0u;
    g_cli_prefs.acl_dirty = 0u;
    t_pass("sec_h11_default_password_only_after_power_up");
}

extern u32 mc_dutycycle_allow_x1000(void *d, u32 now_ms, u32 airtime_ms, u32 af_x1000);

/* M15: a slightly older time from the queue must not refill the whole airtime budget. */
static void test_airtime_budget_clock_back(void) {
    static u32 duty[8];
    memset(duty, 0, sizeof(duty));
    /* 10 % duty cycle: 360 s of airtime per hour; use up all but 1 s */
    SEC_EQ(mc_dutycycle_allow_x1000(duty, 100000u, 359000u, 9000u), 0u, "m15_spend");
    i32 left = (i32)duty[0];
    SEC_EQ(mc_dutycycle_allow_x1000(duty, 99950u, 0u, 9000u), 0u, "m15_older_time_ok");
    SEC_EQ((u32)(i32)duty[0], (u32)left, "m15_no_refill");
    SEC_EQ(duty[1], 100000u, "m15_mark_stays");
    /* The normal refill still works, over the wrap of the ms clock too */
    SEC_EQ(mc_dutycycle_allow_x1000(duty, 110000u, 0u, 9000u), 0u, "m15_later_ok");
    SEC_EQ((u32)((i32)duty[0] - left), 1000u, "m15_refill_10pct");
    duty[1] = 0xFFFFFF00u;
    left = (i32)duty[0];
    SEC_EQ(mc_dutycycle_allow_x1000(duty, 9744u, 0u, 9000u), 0u, "m15_wrap_ok");
    SEC_EQ((u32)((i32)duty[0] - left), 1000u, "m15_refill_over_wrap");
    t_pass("sec_m15_airtime_budget_clock_back");
}

static u32 sec_discover(u32 uptime_ms) {
    memset(&sec_pkt, 0, sizeof(sec_pkt));
    sec_pkt.header = (u8)((MC_PT_CONTROL << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    sec_pkt.payload[0] = CTL_TYPE_NODE_DISCOVER_REQ;
    sec_pkt.payload[1] = (u8)(1u << MC_ADV_TYPE_REPEATER);
    sec_pkt.payload_len = 10u;
    sec_node.uptime_ms = uptime_ms;
    return mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack);
}

/* M16: discovery requests need no key, so the answers are limited. */
static void test_discover_limit(void) {
    sec_init_node(&sec_node, 0x41u, MC_ADV_TYPE_REPEATER);
    u32 answers = 0u;
    for (u32 i = 0u; i < 50u; i++) answers += sec_discover(5000000u + i * 100u);
    SEC_EQ(answers, 4u, "m16_four_per_window");
    SEC_EQ(sec_discover(5000000u + 119999u), 0u, "m16_still_closed");
    SEC_EQ(sec_discover(5000000u + 120000u), 1u, "m16_next_window");
    t_pass("sec_m16_discover_limit");
}

static u32 sec_discover_resp(u32 tag, u8 key, u32 uptime_ms) {
    memset(&sec_pkt, 0, sizeof(sec_pkt));
    sec_pkt.header = (u8)((MC_PT_CONTROL << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    sec_pkt.payload[0] = (u8)(CTL_TYPE_NODE_DISCOVER_RESP | MC_ADV_TYPE_REPEATER);
    mc_wr_le32(&sec_pkt.payload[2], tag);
    memset(&sec_pkt.payload[6], key, 32u);
    sec_pkt.payload_len = 38u;
    sec_node.uptime_ms = uptime_ms;
    return mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack);
}

/* M17: unsigned discovery answers count only within a minute of our own question. */
static void test_discover_resp_solicited(void) {
    static Packet q;
    mc_cli_prefs_reset();
    mc_cli_prefs_ensure_init();
    sec_init_node(&sec_node, 0x42u, MC_ADV_TYPE_REPEATER);
    SEC_EQ(sec_discover_resp(0u, 0x51u, 1000u), 0u, "m17_unsolicited_zero_tag");
    SEC_EQ(sec_discover_resp(77u, 0x52u, 1000u), 0u, "m17_unsolicited");
    SEC_EQ(sec_node.neighbor_count, 0u, "m17_no_fake_neighbour");
    SEC_EQ(mc_cli_build_discover_pkt(&sec_node, 77u, &q), 1u, "m17_ask");
    SEC_EQ(sec_discover_resp(77u, 0x53u, 30000u), 1u, "m17_answer_taken");
    SEC_EQ(sec_node.neighbor_count, 1u, "m17_neighbour_added");
    SEC_EQ(sec_discover_resp(77u, 0x54u, 61000u), 0u, "m17_late_answer_ignored");
    SEC_EQ(sec_node.neighbor_count, 1u, "m17_late_not_added");
    mc_cli_prefs_reset();
    t_pass("sec_m17_discover_resp_solicited");
}

/* M18: ten wrong passwords close the door for strangers, not for the known admin. */
static void test_login_lockout_spares_admin(void) {
    sec_init_node(&sec_node, 0x43u, MC_ADV_TYPE_REPEATER);
    g_rptr_admin_cnt = 0u;
    memcpy(sec_node.admin_pass, "secret1", 8u);
    memcpy(sec_node.guest_pass, "guests", 7u);
    SEC_EQ(sec_login(0x71u, 1700000100u, "secret1"), 1u, "m18_admin_first_login");
    for (u32 i = 0u; i < 10u; i++) (void)sec_login(0x72u, 1700000200u + i, "wrong");
    SEC_EQ(sec_login(0x73u, 1700000300u, "secret1"), 0u, "m18_stranger_locked_out");
    SEC_EQ(sec_login(0x71u, 1700000400u, "secret1"), 1u, "m18_known_admin_gets_in");
    /* A saved read-only peer comes back without a password, but cannot guess the admin's */
    sec_init_node(&sec_admin, 0x74u, MC_ADV_TYPE_CHAT);
    SEC_EQ(mc_repeater_acl_upsert(sec_admin.pub_key, PERM_ACL_RO, 0u), 1u, "m18_ro_saved");
    SEC_EQ(sec_login(0x74u, 1700000500u, "secret1"), 0u, "m18_ro_cannot_guess_when_locked");
    SEC_EQ(sec_login(0x74u, 1700000501u, ""), 1u, "m18_ro_returns_without_password");
    g_rptr_admin_cnt = 0u;
    t_pass("sec_m18_login_lockout_spares_admin");
}

static u32 sec_req(const NodeState *who, u32 ts, u8 type) {
    u8 secret[32], plain[8];
    memset(plain, 0, sizeof(plain));
    mc_wr_le32(plain, ts);
    plain[4] = type;
    memset(&sec_pkt, 0, sizeof(sec_pkt));
    SEC_EQ(mc_ed25519_key_exchange(who->prv_key, sec_node.pub_key, secret), 1u, "m21_ecdh");
    sec_pkt.header     = (u8)((MC_PT_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    sec_pkt.payload[0] = sec_node.pub_key[0];
    sec_pkt.payload[1] = who->pub_key[0];
    sec_pkt.payload_len = (u16)(2u + mc_encrypt_then_mac(secret, sec_pkt.payload + 2u, plain, sizeof(plain)));
    (void)mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack);
    return sec_reply.payload_len != 0u ? 1u : 0u;
}

/* M21: a recorded admin request must not run again once the seen table forgot it. */
static void test_req_replay(void) {
    sec_init_node(&sec_node, 0x44u, MC_ADV_TYPE_REPEATER);
    sec_init_node(&sec_admin, 0x45u, MC_ADV_TYPE_CHAT);
    g_rptr_admin_cnt = 0u;
    g_cli_prefs.acl_ts_dirty = 0u;
    SEC_EQ(mc_repeater_acl_upsert(sec_admin.pub_key, PERM_ACL_ADMIN, 1700000000u), 1u, "m21_acl");
    SEC_EQ(sec_req(&sec_admin, 1700000010u, REQ_TYPE_GET_STATUS), 1u, "m21_first_ok");
    SEC_EQ(g_cli_prefs.acl_ts_dirty, 0u, "m21_read_needs_no_flash_write");
    SEC_EQ(sec_req(&sec_admin, 1700000010u, REQ_TYPE_GET_STATUS), 0u, "m21_replay_ignored");
    SEC_EQ(sec_req(&sec_admin, 1700000005u, REQ_TYPE_GET_STATUS), 0u, "m21_older_ignored");
    SEC_EQ(sec_req(&sec_admin, 1700000011u, REQ_TYPE_GET_STATUS), 1u, "m21_next_ok");
    (void)sec_req(&sec_admin, 1700000012u, REQ_TYPE_UNSUBSCRIBE);
    SEC_EQ(g_cli_prefs.acl_ts_dirty, 1u, "m21_change_is_remembered");
    g_cli_prefs.acl_ts_dirty = 0u;
    g_rptr_admin_cnt = 0u;
    t_pass("sec_m21_req_replay");
}

/* M22: the secret cache must follow the peer and a change of the node's own identity. */
static void test_peer_secret_cache(void) {
    static NodeState peer;
    u8 a[32], b[32];
    sec_init_node(&sec_node, 0x46u, MC_ADV_TYPE_REPEATER);
    for (u32 round = 0u; round < 2u; round++) {
        for (u32 i = 0u; i < 20u; i++) {            /* more peers than slots */
            sec_init_node(&peer, (u8)(0x80u + i), MC_ADV_TYPE_CHAT);
            for (u32 k = 0u; k < 2u; k++) {
                SEC_EQ(mc_rptr_peer_secret(&sec_node, peer.pub_key, a), 1u, "m22_secret");
                SEC_EQ(mc_ed25519_key_exchange(peer.prv_key, sec_node.pub_key, b), 1u, "m22_peer_side");
                SEC_CHECK(memcmp(a, b, 32u) == 0, "m22_secret_matches_peer");
            }
        }
        sec_init_node(&sec_node, 0x47u, MC_ADV_TYPE_REPEATER);  /* new identity */
    }
    t_pass("sec_m22_peer_secret_cache");
}

/* R2: when the hardware generator fails, output must come from the pool, not from the clock. */
static void test_rng_pool(void) {
    u8 a[48], b[48], c[48];
    mc_rng_pool_stir((const u8 *)"hardware bytes", 14u);
    mc_rng_pool_extract(a, sizeof(a), 12345u);
    mc_rng_pool_extract(b, sizeof(b), 12345u);          /* the same clock value */
    SEC_CHECK(memcmp(a, b, 16u) != 0, "r2_no_repeat_at_same_time");
    SEC_CHECK(memcmp(a, a + 16u, 16u) != 0 && memcmp(a, a + 32u, 16u) != 0, "r2_blocks_differ");
    mc_rng_pool_stir((const u8 *)"more", 4u);
    mc_rng_pool_extract(c, sizeof(c), 12345u);
    SEC_CHECK(memcmp(c, a, 16u) != 0 && memcmp(c, b, 16u) != 0, "r2_stir_changes_output");
    t_pass("sec_r2_rng_pool");
}

/* A '\r' in the owner info must not become a new settings line. */
static void test_owner_info_no_injection(void) {
    static u8 out[64];
    (void)sec_load_root("name=x\n");
    static const char cmd[] = "set owner.info hi\rguest_password=evil|second";
    (void)mc_repeater_cli(&sec_node, (const u8 *)cmd, sizeof(cmd) - 1u, out, sizeof(out));
    SEC_CHECK(memcmp(g_rptr_owner_info, "hi guest_password=evil\nsecond", 30u) == 0, "low_owner_cli_clean");
    g_rptr_owner_info[2] = '\r';                     /* as stored by an older version */
    SEC_EQ(mc_repeater_save_prefs(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "low_owner_save");
    sec_node.guest_pass[0] = 0u;
    SEC_EQ(mc_repeater_load_mcrs_flash(&sec_node, &sec_flash, SEC_BASE, sec_scratch), 1u, "low_owner_load");
    SEC_EQ(sec_node.guest_pass[0], 0u, "low_owner_no_injected_setting");
    mc_cli_prefs_reset();
    t_pass("sec_low_owner_info_no_injection");
}

/* A region must not become its own ancestor. */
static u32 sec_cli_ok(const char *cmd) {
    static u8 out[128];
    u32 n = 0u;
    while (cmd[n] != 0) n++;
    n = mc_repeater_cli(&sec_node, (const u8 *)cmd, n, out, sizeof(out));
    return (n >= 2u && (memcmp(out, "OK", 2u) == 0 || memcmp(out, " OK", 3u) == 0)) ? 1u : 0u;
}

static void test_region_no_cycle(void) {
    sec_init_node(&sec_node, 0x48u, MC_ADV_TYPE_REPEATER);
    SEC_EQ(sec_cli_ok("region put secA"), 1u, "low_region_a");
    SEC_EQ(sec_cli_ok("region put secB secA"), 1u, "low_region_b");
    SEC_EQ(sec_cli_ok("region put secA secA"), 0u, "low_region_self_parent");
    SEC_EQ(sec_cli_ok("region put secA secB"), 0u, "low_region_loop");
    SEC_EQ(sec_cli_ok("region remove secB"), 1u, "low_region_remove_b");
    SEC_EQ(sec_cli_ok("region remove secA"), 1u, "low_region_remove_a");
    t_pass("sec_low_region_no_cycle");
}

/* Only the role bits count, everywhere: 4 and 5 are not "more than admin", 0 is revoked. */
static void test_acl_roles(void) {
    sec_init_node(&sec_node, 0x49u, MC_ADV_TYPE_REPEATER);
    sec_init_node(&sec_admin, 0x4Au, MC_ADV_TYPE_CHAT);
    static const u8 perms[4] = { 3u, 4u, 5u, 0u };
    for (u32 i = 0u; i < 4u; i++) {
        g_rptr_admin_cnt = 0u;
        SEC_EQ(mc_repeater_acl_upsert(sec_admin.pub_key, perms[i], 1700001000u), 1u, "low_role_acl");
        u32 ts = 1700001010u + i * 10u;
        sec_build_cli(&sec_admin, &sec_node, ts, "ver", &sec_pkt);
        SEC_EQ(mc_repeater_rx_admin_pkt(&sec_node, &sec_pkt, &sec_reply, &sec_ack), perms[i] == 3u ? 1u : 0u,
               "low_role_cli_admin_only");
        SEC_EQ(sec_req(&sec_admin, ts + 1u, REQ_TYPE_GET_STATUS), (perms[i] & 3u) ? 1u : 0u, "low_role_status");
    }
    g_rptr_admin_cnt = 0u;
    t_pass("sec_low_acl_roles");
}

/* A forgotten `region load` must not swallow commands forever. */
static void test_region_load_timeout(void) {
    static u8 out[64];
    sec_init_node(&sec_node, 0x4Bu, MC_ADV_TYPE_REPEATER);
    sec_node.uptime_ms = 5000u;
    (void)mc_repeater_cli(&sec_node, (const u8 *)"region load", 11u, out, sizeof(out));
    sec_node.uptime_ms = 9000u;
    (void)mc_repeater_cli(&sec_node, (const u8 *)"lost", 4u, out, sizeof(out));
    SEC_CHECK(mc_cli_region_is_loading(), "low_load_active");
    sec_node.uptime_ms = 69000u;
    u32 n = mc_repeater_cli(&sec_node, (const u8 *)"ver", 3u, out, sizeof(out));
    SEC_CHECK(!mc_cli_region_is_loading(), "low_load_ended");
    SEC_CHECK(n > 5u && memcmp(out, "ommes", 5u) == 0, "low_load_command_runs");
    t_pass("sec_low_region_load_timeout");
}

/* 'clock sync' takes its time from the sender: bounded, and near a trusted clock. */
static void test_clock_sync_bounds(void) {
    static u8 out[64];
    sec_init_node(&sec_node, 0x4Cu, MC_ADV_TYPE_REPEATER);
    static const u32 ts[4]   = { 0xFFFFFFFFu, 4102444800u, 1765000000u + 86400u * 3u, 1765000000u + 60u };
    static const u8  ok[2][4] = { { 0u, 0u, 1u, 1u }, { 0u, 0u, 0u, 1u } };
    for (u32 trusted = 0u; trusted < 2u; trusted++) {
        for (u32 i = 0u; i < 4u; i++) {
            sec_node.rtc_sec = 1765000000u;
            mc_timesync_note_set(&sec_node, trusted ? TIME_CLOCK_TRUSTED : TIME_CLOCK_APPROX);
            g_rptr_cli_sender_ts = ts[i];
            (void)mc_repeater_cli(&sec_node, (const u8 *)"clock sync", 10u, out, sizeof(out));
            g_rptr_cli_sender_ts = 0u;
            SEC_EQ(sec_node.rtc_sec, ok[trusted][i] ? ts[i] + 1u : 1765000000u, "low_clock_sync");
        }
    }
    mc_timesync_note_set(&sec_node, TIME_CLOCK_TRUSTED);
    sec_node.rtc_sec = 1765000000u;
    g_rptr_cli_sender_ts = 1765000000u;
    (void)mc_repeater_cli(&sec_node, (const u8 *)"time 2100000000", 15u, out, sizeof(out));
    SEC_EQ(sec_node.rtc_sec, 1765000000u, "low_time_epoch_remote_bounded");
    g_rptr_cli_sender_ts = 0u;
    (void)mc_repeater_cli(&sec_node, (const u8 *)"time 2100000000", 15u, out, sizeof(out));
    SEC_EQ(sec_node.rtc_sec, 2100000000u, "low_time_epoch_serial_free");
    mc_timesync_note_set(&sec_node, TIME_CLOCK_UNKNOWN);
    t_pass("sec_low_clock_sync_bounds");
}

/* A phone dated years ahead must not shut its owner out until that date. */
static void test_future_sender_clock(void) {
    static u8 out[64];
    static char line[96];
    sec_init_node(&sec_node, 0x4Eu, MC_ADV_TYPE_REPEATER);
    sec_init_node(&sec_admin, 0x4Fu, MC_ADV_TYPE_CHAT);
    g_rptr_admin_cnt = 0u;
    sec_node.rtc_sec = 1790000000u;
    SEC_EQ(mc_repeater_acl_upsert(sec_admin.pub_key, PERM_ACL_ADMIN, 1780000000u), 1u, "fut_acl");
    mc_timesync_note_set(&sec_node, TIME_CLOCK_TRUSTED);
    SEC_EQ(sec_req(&sec_admin, 1850000000u, REQ_TYPE_GET_STATUS), 0u, "fut_req_refused");
    SEC_EQ(sec_req(&sec_admin, 1790000100u, REQ_TYPE_GET_STATUS), 1u, "fut_req_right_clock_ok");
    /* Our own clock unknown: nothing to compare with, but the serial console helps */
    mc_timesync_note_set(&sec_node, TIME_CLOCK_UNKNOWN);
    SEC_EQ(sec_req(&sec_admin, 1850000000u, REQ_TYPE_GET_STATUS), 1u, "fut_unsynced_accepts");
    SEC_EQ(sec_req(&sec_admin, 1790000200u, REQ_TYPE_GET_STATUS), 0u, "fut_locked");
    u32 n = 0u;
    memcpy(line, "setperm ", 8u); n = 8u;
    for (u32 i = 0u; i < 32u; i++) {
        line[n++] = "0123456789abcdef"[sec_admin.pub_key[i] >> 4];
        line[n++] = "0123456789abcdef"[sec_admin.pub_key[i] & 15u];
    }
    line[n++] = ' '; line[n++] = '3';
    g_rptr_cli_sender_ts = 1790000300u;     /* over the air: no reset */
    (void)mc_repeater_cli(&sec_node, (const u8 *)line, n, out, sizeof(out));
    g_rptr_cli_sender_ts = 0u;
    SEC_EQ(g_rptr_admin_acl[0].last_ts, 1850000000u, "fut_remote_setperm_keeps_ts");
    (void)mc_repeater_cli(&sec_node, (const u8 *)line, n, out, sizeof(out));
    SEC_EQ(sec_req(&sec_admin, 1790000400u, REQ_TYPE_GET_STATUS), 1u, "fut_serial_setperm_unlocks");
    g_rptr_admin_cnt = 0u;
    g_cli_prefs.acl_dirty = 0u;

    memset(g_comp_rcli_seen, 0, sizeof(g_comp_rcli_seen));
    SEC_EQ(cmp_rcli_accept(sec_admin.pub_key, 1850000000u), 1u, "fut_comp_far");
    g_comp_rcli_floor = 1850000000u;
    SEC_EQ(cmp_rcli_accept(sec_admin.pub_key, 1790000000u), 0u, "fut_comp_locked");
    cmp_rcli_forget(sec_admin.pub_key, 1790000000u);
    SEC_EQ(cmp_rcli_accept(sec_admin.pub_key, 1790000000u), 1u, "fut_comp_grant_unlocks");
    memset(g_comp_rcli_seen, 0, sizeof(g_comp_rcli_seen));
    g_comp_rcli_floor = 0u;
    g_cli_prefs.prefs_dirty = 0u;
    t_pass("sec_future_sender_clock");
}

/* Bonds of a repeater survive a reboot, leave the OTA trial mark next door alone and go with a
 * factory reset. */
static void test_repeater_bonds(void) {
    static u8 in[RPTR_BONDS_MAX_LEN], out[RPTR_BONDS_MAX_LEN];
    static const u8 mark[3] = { 1u, 2u, 3u };
    memset(sec_nor, 0xFF, sizeof(sec_nor));
    for (u32 i = 0u; i < sizeof(in); i++) in[i] = (u8)(i * 7u + 1u);
    SEC_EQ(mc_repeater_load_bonds(&sec_flash, SEC_BASE, out), 0u, "bond_blank");
    SEC_EQ(mc_storage_save_pair_safe(&sec_flash, SEC_BASE + 0x8000u, SEC_BASE + 0x9000u, mark, 3u), 1u, "bond_mark");
    SEC_EQ(mc_repeater_save_bonds(&sec_flash, SEC_BASE, in, 50u), 1u, "bond_save_1");
    SEC_EQ(mc_repeater_save_bonds(&sec_flash, SEC_BASE, in, 200u), 1u, "bond_save_4");
    SEC_EQ(mc_repeater_save_bonds(&sec_flash, SEC_BASE, in, 201u), 0u, "bond_too_long");
    SEC_EQ(mc_repeater_load_bonds(&sec_flash, SEC_BASE, out), 200u, "bond_load");
    SEC_CHECK(memcmp(in, out, sizeof(in)) == 0, "bond_content");
    SEC_EQ((u32)mc_storage_load_pair_safe(&sec_flash, SEC_BASE + 0x8000u, SEC_BASE + 0x9000u, out, 8u), 3u, "bond_mark_kept");
    SEC_EQ(mc_repeater_erase_bonds(&sec_flash, SEC_BASE), 1u, "bond_forget");
    SEC_EQ(mc_repeater_load_bonds(&sec_flash, SEC_BASE, out), 0u, "bond_gone");
    SEC_EQ(mc_repeater_save_bonds(&sec_flash, SEC_BASE, in, 50u), 1u, "bond_save_again");
    SEC_EQ(mc_repeater_erase_storage(&sec_flash, SEC_BASE), 1u, "bond_factory");
    SEC_EQ(mc_repeater_load_bonds(&sec_flash, SEC_BASE, out), 0u, "bond_gone_after_factory");
    t_pass("sec_repeater_bonds");
}

/* The app can bring back a clock that was set far ahead, but not turn it back a little. */
static u32 sec_set_time(u32 ts) {
    static u8 in[8], out[64];
    in[0] = COMP_FRAME_IN; in[1] = 5u; in[2] = 0u; in[3] = CMD_SET_DEVICE_TIME;
    mc_wr_le32(&in[4], ts);
    SEC_CHECK(mc_companion_handle_frame(&sec_node, in, 8u, out, sizeof(out)) >= 4u, "low_time_reply");
    return out[3] == RESP_CODE_OK ? 1u : 0u;
}

static void test_companion_time(void) {
    sec_init_node(&sec_node, 0x4Du, MC_ADV_TYPE_CHAT);
    sec_node.rtc_sec = 1790000000u;
    mc_timesync_note_set(&sec_node, TIME_CLOCK_APPROX);
    SEC_EQ(sec_set_time(0xFFFFFFF0u), 0u, "low_time_impossible");
    SEC_EQ(sec_set_time(1790000000u - 100u), 0u, "low_time_small_step_back");
    SEC_EQ(sec_set_time(1900000000u), 1u, "low_time_far_ahead");
    SEC_EQ(sec_set_time(1790000100u), 1u, "low_time_brought_back");
    SEC_EQ(sec_node.rtc_sec, 1790000100u, "low_time_value");
    sec_node.rtc_sec = 1900000000u;
    mc_timesync_note_set(&sec_node, TIME_CLOCK_TRUSTED);
    SEC_EQ(sec_set_time(1790000200u), 0u, "low_time_trusted_kept");
    mc_timesync_note_set(&sec_node, TIME_CLOCK_UNKNOWN);
    t_pass("sec_low_companion_time");
}

void test_security_fixes(void) {
    test_companion_time();
    test_future_sender_clock();
    test_repeater_bonds();
    test_clock_sync_bounds();
    test_region_load_timeout();
    test_acl_roles();
    test_region_no_cycle();
    test_owner_info_no_injection();
    test_rng_pool();
    test_peer_secret_cache();
    test_req_replay();
    test_login_lockout_spares_admin();
    test_discover_resp_solicited();
    test_discover_limit();
    test_airtime_budget_clock_back();
    test_default_password_window();
    test_root_pinning();
    test_release_floor();
    test_admin_replay_survives_reboot();
    test_companion_rcli_replay();
}
