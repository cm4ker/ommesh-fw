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
    g_rptr_admin_cnt = 0u;
    g_cli_prefs.acl_dirty = 0u;
    g_cli_prefs.acl_ts_dirty = 0u;
    t_pass("sec_h1_admin_replay_survives_reboot");
}

void test_security_fixes(void) {
    test_admin_replay_survives_reboot();
}
