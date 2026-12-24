/* ============================================================================
 * Unified Freestanding C MCSP v2.1 Spooler Test Suite (ARM / RV32 / Xtensa)
 * Covers full acceptance matrix T01..T09 + all 7 items from MCSP v2.0 review:
 *   T01: Normative wire codec, strict validation & RFC v2.1 hex test vectors
 *   T02: Long DM (132/148/164/180B), 2-part FRAG_DATA, drop/retry & reboot reset
 *   T03: Page loss/retry with new req_tag, snapshot isolation & late resp vs STATUS
 *   T04: Unified seq_id, 2-zone HISTORY_GAP (bit7), gap #2 & cursor isolation
 *   T05: 33rd DM (SeenTable vs DeliveredRing) & msgq[32] live priority/eviction
 *   T06: Power-fail NOR commit (torn write before magic) & cursor_flash drain
 *   T07: NO_KEY deferred recovery, read-only spooler_acl & strict 72h TTL
 *   T08: Pure archived ingest (no CLI/ACK/PATH), DM attempt dedup & 2x same text
 *   T09: Partition guard, CLI commands & exact Semtech SX1262 airtime parity
 * ============================================================================ */
#include "test_harness.h"
#include "mc_core.h"
#include "mc_comp.h"
#include "mc_spooler.h"
#include "mc_ui.h"

extern u32 mc_mcep_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);

extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern u32  mc_ed25519_key_exchange(const u8 *prv64, const u8 *pub32, u8 *secret32);
extern u32  mc_encrypt_then_mac(const u8 *secret32, u8 *dst, const u8 *src, u32 src_len);
extern i32  mc_mac_then_decrypt(const u8 *secret32, u8 *dst, const u8 *src, u32 src_len);
extern u32  mc_companion_rx_packet(NodeState *node, const Packet *pkt,
                                   u8 *out_push_frame, Packet *out_ack_pkt);
extern u32  mc_repeater_rx_admin_pkt(NodeState *node, const Packet *pkt,
                                     Packet *out_reply_pkt, Packet *out_ack_pkt);
extern u32  mc_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u32  mc_radio_airtime_ms(const RadioParams *cfg, u32 pkt_len);
extern u32  mc_companion_pop_msg(u8 *out_body);
extern void mc_companion_init_channels(void);
extern u32  mc_mesh_route_rx(NodeState *node, Packet *pkt);

/* ============================================================================
 * RAM-backed NOR Flash Mock with Power-Fail Fault Injection (64 KiB = 16x4K)
 * ============================================================================ */
#define MOCK_FLASH_BASE  0x100000u
#define MOCK_FLASH_SIZE  (16u * 4096u)

typedef struct {
    u8  mem[MOCK_FLASH_SIZE];
    u32 fail_write_countdown; /* >0: fail when hits 1 (simulates power loss) */
    u32 erase_count;
    u32 read_count;
} MockFlash;

static MockFlash g_mflash;

static u32 mf_read(void *ctx, u32 addr, u8 *out, u32 len) {
    MockFlash *mf = (MockFlash *)ctx;
    if (addr < MOCK_FLASH_BASE || addr + len > MOCK_FLASH_BASE + MOCK_FLASH_SIZE) return 0u;
    mf->read_count++;
    memcpy(out, mf->mem + (addr - MOCK_FLASH_BASE), len);
    return 1u;
}

static u32 mf_write(void *ctx, u32 addr, const u8 *data, u32 len) {
    MockFlash *mf = (MockFlash *)ctx;
    if (addr < MOCK_FLASH_BASE || addr + len > MOCK_FLASH_BASE + MOCK_FLASH_SIZE) return 0u;
    if (mf->fail_write_countdown > 0u) {
        mf->fail_write_countdown--;
        if (mf->fail_write_countdown == 0u) return 0u; /* torn write! */
    }
    u32 off = addr - MOCK_FLASH_BASE;
    /* NOR semantics: bits only clear 1 -> 0 */
    for (u32 i = 0u; i < len; i++) mf->mem[off + i] &= data[i];
    return 1u;
}

static u32 mf_erase(void *ctx, u32 addr) {
    MockFlash *mf = (MockFlash *)ctx;
    if (addr < MOCK_FLASH_BASE || addr + 4096u > MOCK_FLASH_BASE + MOCK_FLASH_SIZE) return 0u;
    if ((addr & 4095u) != 0u) return 0u;
    memset(mf->mem + (addr - MOCK_FLASH_BASE), 0xFF, 4096u);
    mf->erase_count++;
    return 1u;
}

static void mf_reset(void) {
    memset(g_mflash.mem, 0xFF, sizeof(g_mflash.mem));
    g_mflash.fail_write_countdown = 0u;
    g_mflash.erase_count = 0u;
    g_mflash.read_count = 0u;
}

static SpoolFlashOps mf_ops(void) {
    SpoolFlashOps ops = { mf_read, mf_write, mf_erase, &g_mflash };
    return ops;
}

/* ============================================================================
 * Test Identities & Helpers
 * ============================================================================ */
static NodeState g_alice, g_bob, g_spooler, g_comp;

static void make_node(NodeState *n, u8 seed_byte, u8 role) {
    memset(n, 0, sizeof(*n));
    u8 seed[32];
    for (u32 i = 0u; i < 32u; i++) seed[i] = (u8)(seed_byte + i * 7u);
    mc_ed25519_from_seed(seed, n->prv_key, n->pub_key);
    n->role = role;
    n->max_hops = 16u;
    n->rtc_sec = 1765584000u;
    n->uptime_ms = 50000u;
}

static void reset_companion_state(void) {
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    memset(g_msgq_slots, 0, sizeof(g_msgq_slots));
    memset(g_msgq_meta, 0, sizeof(g_msgq_meta));
    g_comp_contact_cnt = 0u;
    memset(g_comp_contacts, 0, sizeof(g_comp_contacts));
    g_comp_app_ver = 3u;
    g_comp_pending_login = 0u;
    g_comp_pending_status = 0u;
    g_comp_pending_telem = 0u;
    g_comp_ch_inited = 0u;
    mc_companion_init_channels();
    mc_mcsp_client_init(&g_mcsp_client);
}

static void add_contact(const NodeState *peer, const char *name) {
    CompContact *c = &g_comp_contacts[g_comp_contact_cnt++];
    memset(c, 0, sizeof(*c));
    memcpy(c->pub_key, peer->pub_key, 32u);
    u32 nlen = 0u;
    while (name[nlen] && nlen < 31u) { c->name[nlen] = (u8)name[nlen]; nlen++; }
    c->type = peer->role;
    c->out_path_len = OUT_PATH_UNKNOWN;
}

static void build_dm_pkt(const NodeState *sender, const NodeState *receiver,
                         u32 ts, u8 txt_type, u8 attempt,
                         const u8 *text, u32 text_len, Packet *out) {
    u8 secret[32], plain[184];
    mc_ed25519_key_exchange(sender->prv_key, receiver->pub_key, secret);
    mc_wr_le32(plain, ts);
    plain[4] = (u8)((txt_type << 2) | (attempt & 3u));
    memcpy(plain + 5u, text, text_len);
    memset(out, 0, sizeof(*out));
    out->header = (u8)((MC_PT_TXT_MSG << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    out->payload[0] = receiver->pub_key[0];
    out->payload[1] = sender->pub_key[0];
    u32 elen = mc_encrypt_then_mac(secret, out->payload + 2u, plain, 5u + text_len);
    out->payload_len = (u16)(elen + 2u);
}

static void build_grp_pkt(u32 ch_idx, u32 ts, const u8 *text, u32 text_len, Packet *out) {
    const CompChannel *ch = &g_comp_channels[ch_idx];
    u8 plain[184];
    mc_wr_le32(plain, ts);
    plain[4] = 0u;
    memcpy(plain + 5u, text, text_len);
    memset(out, 0, sizeof(*out));
    out->header = (u8)((MC_PT_GRP_TXT << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD);
    out->payload[0] = ch->hash;
    u32 elen = mc_encrypt_then_mac(ch->secret, out->payload + 1u, plain, 5u + text_len);
    out->payload_len = (u16)(elen + 1u);
}

static u32 mount_fresh_spooler(u32 epoch, u16 boot_gen) {
    mf_reset();
    mc_spool_server_init(&g_spool_server);
    SpoolFlashOps ops = mf_ops();
    u32 ok = mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE,
                                   30u, epoch, boot_gen);
    g_spool_server.enabled = 1u;
    mc_spool_acl_add(&g_spool_server, g_comp.pub_key);
    return ok;
}

/* ============================================================================
 * T01: Normative Codec, Strict Rejections & Exact RFC v2.1 Hex Test Vectors
 * ============================================================================ */
static void test_t01_codec_and_vectors(void) {
    /* Vector 1: MCSP_REQ_PAGE (26 B -> 32 B AES padded) */
    static const u8 exp_req[26] = {
        0xA1,0xB2,0xC3,0xD4, 0x0A,0x02,0x03,0x14, 0x42,0x00,0x01,0x00, 0x44,0x33,0x22,0x11,
        0x64,0x00,0x00,0x00, 0x01,0x02,0x00,0x00, 0x11,0x9C
    };
    McspReqPage req;
    memset(&req, 0, sizeof(req));
    req.req_tag   = 0xD4C3B2A1u;
    req.op        = REQ_TYPE_MCSP_PAGE;
    req.ver       = MCSP_PROTO_VER;
    req.flags     = MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP;
    req.max_items = 20u;
    req.sess_id   = 0x0042u;
    req.page_seq  = 1u;
    req.epoch_id  = 0x11223344u;
    req.after_seq = 100u;
    req.sub_ver   = 1u;
    req.ch_cnt    = 2u;
    req.ch_hashes[0] = 0x11u;
    req.ch_hashes[1] = 0x9Cu;

    u8 buf[64];
    memset(buf, 0, sizeof(buf));
    u32 n = mc_mcsp_encode_req(&req, buf, sizeof(buf));
    CHECK_EQ(n, 26u, "t01_req_len");
    CHECK_MEM(buf, exp_req, 26u, "t01_req_vec");

    McspReqPage dec;
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 1u, "t01_req_dec_padded");
    CHECK_EQ(dec.after_seq, 100u, "t01_req_after");
    CHECK_EQ(dec.ch_cnt, 2u, "t01_req_chcnt");

    /* Strict rejection checks */
    buf[30] = 0xFFu; /* non-zero byte in AES padding -> reject */
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 0u, "t01_reject_nonzero_pad");
    buf[30] = 0x00u;
    buf[5] = 3u; /* unknown version -> reject */
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 0u, "t01_reject_ver");
    buf[5] = 2u;
    buf[6] |= 0x20u; /* reserved flag bit5 -> reject */
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 0u, "t01_reject_rsv_flag");
    buf[6] = (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_INDEX_ONLY | MCSP_FLAG_FETCH_LIST);
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 0u, "t01_reject_idx_plus_fetch");
    buf[6] = (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_INDEX_ONLY | MCSP_FLAG_RESUME_FRAG);
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 0u, "t01_reject_idx_plus_resume");
    buf[6] = 0x03u;
    buf[7] = 0u; /* max_items == 0 -> reject */
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 0u, "t01_reject_zero_items");
    buf[7] = 20u;
    buf[21] = 17u; /* ch_cnt == 17 (>16) -> reject */
    CHECK_EQ(mc_mcsp_decode_req(buf, 48u, &dec), 0u, "t01_reject_17_ch");

    /* 0 channels and 16 channels both valid */
    memset(buf, 0, sizeof(buf));
    req.ch_cnt = 0u;
    CHECK_EQ(mc_mcsp_encode_req(&req, buf, sizeof(buf)), 24u, "t01_0ch_enc");
    CHECK_EQ(mc_mcsp_decode_req(buf, 32u, &dec), 1u, "t01_0ch_dec");
    memset(buf, 0, sizeof(buf));
    req.ch_cnt = 16u;
    CHECK_EQ(mc_mcsp_encode_req(&req, buf, sizeof(buf)), 40u, "t01_16ch_enc");
    CHECK_EQ(mc_mcsp_decode_req(buf, 48u, &dec), 1u, "t01_16ch_dec");

    /* Vector 2: MCSP_PAGE_ACK (16 B exact) */
    static const u8 exp_ack[16] = {
        0xE5,0xF6,0x07,0x18, 0x0C,0x02,0x01,0x00, 0x42,0x00,0x01,0x00, 0x68,0x00,0x00,0x00
    };
    McspPageAck ack = { 0x1807F6E5u, REQ_TYPE_MCSP_ACK, 2u, MCSP_ACK_FLAG_DONE, 0u, 0x0042u, 1u, 104u };
    CHECK_EQ(mc_mcsp_encode_ack(&ack, buf, sizeof(buf)), 16u, "t01_ack_len");
    CHECK_MEM(buf, exp_ack, 16u, "t01_ack_vec");

    /* Vector 3: Flash Record synthetic CRC-32 = 0xAECC1176 */
    static const u8 flash_vec[28] = {
        0x65,0x00,0x00,0x00, 0x80,0xAC,0x3C,0x69, 0x03,0x00,0x02,0x01,
        0x02,0x7E,0xA1,0x04, 0x01,0x02,0x03,0x04, 0x05,0x06,0x07,0x08,
        0x7E,0xA1,0x12,0x34
    };
    CHECK_EQ(mc_spool_crc32(flash_vec, 28u), 0xAECC1176u, "t01_flash_crc32");

    /* 67B channel payload aligns to 32 + 68 = 100 B */
    CHECK_EQ(mc_spool_record_aligned_size(67u), 100u, "t01_align_67b");
    CHECK_EQ(mc_spool_record_aligned_size(68u), 100u, "t01_align_68b");

    /* MCSP v2.2 INDEX_ONLY & FETCH_LIST strict codec checks */
    McspReqPage freq;
    memset(&freq, 0, sizeof(freq));
    freq.req_tag   = 0xAABBCCDDu;
    freq.op        = REQ_TYPE_MCSP_PAGE;
    freq.ver       = MCSP_PROTO_VER;
    freq.flags     = MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP | MCSP_FLAG_FETCH_LIST;
    freq.max_items = 6u;
    freq.sess_id   = 0x0042u;
    freq.page_seq  = 5u;
    freq.epoch_id  = 0x11223344u;
    freq.after_seq = 41u;
    freq.ch_cnt    = 1u;
    freq.ch_hashes[0] = 0x11u;
    freq.fetch_cnt = 3u;
    freq.fetch_seqs[0] = 42u;
    freq.fetch_seqs[1] = 87u;
    freq.fetch_seqs[2] = 500u; /* delta = 413 -> 2-byte varint */
    u8 fbuf[64];
    memset(fbuf, 0, sizeof(fbuf));
    u32 fn = mc_mcsp_encode_req(&freq, fbuf, sizeof(fbuf));
    CHECK_EQ(fn, 30u, "t01_fetch_len");
    CHECK_EQ(mc_mcsp_decode_req(fbuf, 32u, &dec), 1u, "t01_fetch_dec");
    CHECK_EQ(dec.fetch_cnt, 3u, "t01_fetch_cnt");
    CHECK_EQ(dec.fetch_seqs[0], 42u, "t01_fetch_s0");
    CHECK_EQ(dec.fetch_seqs[1], 87u, "t01_fetch_s1");
    CHECK_EQ(dec.fetch_seqs[2], 500u, "t01_fetch_s2");
    fbuf[25] = 0u; /* fetch_cnt == 0 -> reject */
    CHECK_EQ(mc_mcsp_decode_req(fbuf, 32u, &dec), 0u, "t01_fetch_reject_0cnt");
    fbuf[25] = 3u;
    fbuf[26] = 0u; /* zero delta -> reject */
    CHECK_EQ(mc_mcsp_decode_req(fbuf, 32u, &dec), 0u, "t01_fetch_reject_0delta");
    t_pass("T01_codec_strict_and_hex_vectors");
}

/* ============================================================================
 * T02: Long DM (132, 148, 164, 180B), 2-Part Fragmentation, Drop & Spooler Reboot
 * ============================================================================ */
static void test_t02_long_dm_fragmentation(void) {
    CHECK_EQ(mount_fresh_spooler(0x2000u, 1u), 1u, "t02_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    /* Build 4 DMs with raw_payload = 132 (120B), 148 (136B), 164 (140B), 180 (156B) */
    const u32 lens[4] = { 120u, 136u, 140u, 156u };
    const u32 exp_raw[4] = { 132u, 148u, 164u, 180u };
    u8 txt[160];
    for (u32 k = 0u; k < 4u; k++) {
        for (u32 i = 0u; i < lens[k]; i++) txt[i] = (u8)('A' + ((i + k) & 15u));
        Packet dm;
        build_dm_pkt(&g_alice, &g_comp, 1765584100u + k, MC_TXT_TYPE_PLAIN, 0u, txt, lens[k], &dm);
        CHECK_EQ((u32)dm.payload_len, exp_raw[k], "t02_dm_raw_len");
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm, 1765584100u + k, 2u), k + 1u, "t02_arch");
    }

    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key,
                                 MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0010u);

    u8 req_p[64], resp_p[MCSP_PLAIN_MAX];
    u32 tag = 0x1000u;

    /* Page 1: 132B unfragmented */
    u32 rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    u32 rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 1000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_OK_DATA, "t02_132_ok");
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 1000u);
    CHECK_EQ(g_msgq_count, 1u, "t02_q1");

    /* Page 2: 148B unfragmented (exact max unfragmented fit = 176B!) */
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 2000u, resp_p, sizeof(resp_p));
    CHECK_EQ(rs_len, 176u, "t02_148_exact_176");
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_OK_DATA, "t02_148_ok");
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 2000u);
    CHECK_EQ(g_msgq_count, 2u, "t02_q2");

    /* Page 3: 164B -> FRAG 1 (146B), NO entry in msgq yet! */
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 3000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_FRAG_DATA, "t02_164_frag1");
    CHECK_EQ(rs_len, 176u, "t02_frag1_176");
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 3000u);
    CHECK_EQ(g_msgq_count, 2u, "t02_no_partial_in_msgq");
    CHECK_EQ(g_mcsp_client.frag.valid, 1u, "t02_frag_active");

    /* Simulate DROP of FRAG 2, then RETRY with fresh req_tag -> succeeds! */
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    (void)mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 3500u, resp_p, sizeof(resp_p));
    /* Dropped! Retry with new req_tag */
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 1u, req_p, sizeof(req_p));
    rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 4000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_FRAG_DATA, "t02_164_frag2");
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 4000u);
    CHECK_EQ(g_msgq_count, 3u, "t02_164_delivered");
    CHECK_EQ(g_mcsp_client.frag.valid, 0u, "t02_frag_cleared");

    /* Page 4: 180B -> FRAG 1, then simulate Spooler REBOOT (clears sessions) -> explicit rejection! */
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 5000u, resp_p, sizeof(resp_p));
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 5000u);
    CHECK_EQ(g_mcsp_client.frag.valid, 1u, "t02_180_frag1_ok");

    /* Wipe server sessions (simulating reboot without session state) */
    memset(g_spool_server.sessions, 0, sizeof(g_spool_server.sessions));
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 6000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_STALE_EPOCH, "t02_reboot_rejects_resume");
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 6000u);
    CHECK_EQ(g_mcsp_client.frag.valid, 0u, "t02_client_resets_frag");

    /* Fresh fetch from confirmed cursor (#3) now delivers 180B in 2 clean fragments! */
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 6500u, resp_p, sizeof(resp_p));
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 6500u);
    rq_len = mc_mcsp_client_build_next_req(&g_mcsp_client, ++tag, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
    rs_len = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rq_len, 1765584200u, 2u, 7000u, resp_p, sizeof(resp_p));
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rs_len, 7000u);
    CHECK_EQ(g_msgq_count, 4u, "t02_180_delivered");
    t_pass("T02_long_dm_fragmentation_and_reboot");
}

/* ============================================================================
 * T03: Snapshot Isolation, Stale ACK & Late MCSP Response vs Phone STATUS
 * ============================================================================ */
static void test_t03_retry_snapshot_and_late_resp(void) {
    CHECK_EQ(mount_fresh_spooler(0x3000u, 1u), 1u, "t03_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    add_contact(&g_spooler, "Spooler");

    Packet dm;
    build_dm_pkt(&g_alice, &g_comp, 1765584300u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"msg1", 4u, &dm);
    mc_spool_archive_pkt(&g_spool_server, &dm, 1765584300u, 2u);

    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0077u);
    u8 req_a[64], req_b[64], resp_a[MCSP_PLAIN_MAX], resp_b[MCSP_PLAIN_MAX];

    /* Send A (delayed in flight), then archive msg2 AFTER snapshot started */
    u32 len_a = mc_mcsp_client_build_next_req(&g_mcsp_client, 0xAAAA0001u, 20u, 0u, req_a, sizeof(req_a));
    u32 rlen_a = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_a, len_a, 1765584310u, 2u, 1000u, resp_a, sizeof(resp_a));
    build_dm_pkt(&g_alice, &g_comp, 1765584320u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"msg2_post_snap", 14u, &dm);
    mc_spool_archive_pkt(&g_spool_server, &dm, 1765584320u, 2u);

    /* Retry B with fresh req_tag keeps exact snapshot_head = 1 (does NOT skip msg2!) */
    u32 len_b = mc_mcsp_client_build_next_req(&g_mcsp_client, 0xBBBB0002u, 20u, 1u, req_b, sizeof(req_b));
    u32 rlen_b = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_b, len_b, 1765584325u, 2u, 1500u, resp_b, sizeof(resp_b));
    McspRespHdr hb;
    CHECK_EQ(mc_mcsp_decode_resp_hdr(resp_b, rlen_b, &hb), 1u, "t03_dec_b");
    CHECK_EQ(hb.scan_end_seq, 1u, "t03_snapshot_preserved");
    CHECK_EQ(hb.snap_rem, 0u, "t03_snap_done");
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_b, rlen_b, 1500u);
    CHECK_EQ(g_mcsp_client.active, 0u, "t03_session_closed");

    /* Now phone sends STATUS to the SAME node (g_spooler) -> g_comp_pending_status set */
    g_comp_pending_status = mc_rd_le32(g_spooler.pub_key);

    /* Delayed response A arrives wrapped in encrypted MC_PT_RESPONSE! */
    u8 sec[32];
    mc_ed25519_key_exchange(g_spooler.prv_key, g_comp.pub_key, sec);
    Packet late_pkt;
    memset(&late_pkt, 0, sizeof(late_pkt));
    late_pkt.header = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    late_pkt.payload[0] = g_comp.pub_key[0];
    late_pkt.payload[1] = g_spooler.pub_key[0];
    u32 elen = mc_encrypt_then_mac(sec, late_pkt.payload + 2u, resp_a, rlen_a);
    late_pkt.payload_len = (u16)(elen + 2u);

    u8 push[200];
    Packet ack_out;
    u32 pushed = mc_companion_rx_packet(&g_comp, &late_pkt, push, &ack_out);
    CHECK_EQ(pushed, 0u, "t03_late_resp_not_pushed_as_status");
    CHECK_EQ(g_comp_pending_status, mc_rd_le32(g_spooler.pub_key), "t03_phone_status_preserved");

    /* New session fetches msg2 cleanly! */
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0078u);
    u32 len_c = mc_mcsp_client_build_next_req(&g_mcsp_client, 0xCCCC0003u, 20u, 0u, req_b, sizeof(req_b));
    u32 rlen_c = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_b, len_c, 1765584330u, 2u, 2000u, resp_b, sizeof(resp_b));
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_b, rlen_c, 2000u);
    CHECK_EQ(g_msgq_count, 2u, "t03_msg2_fetched");
    t_pass("T03_snapshot_retry_and_late_resp_vs_phone");
}

/* ============================================================================
 * T04: Unified seq_id, Independent 2-Zone HISTORY_GAP & Missing #2 Among 1,3,4
 * ============================================================================ */
static void test_t04_two_zone_history_gap_and_hole(void) {
    CHECK_EQ(mount_fresh_spooler(0x4000u, 1u), 1u, "t04_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    /* Archive 1 DM (seq=1), then flood GRP zone so GRP wraps and evicts older GRP records */
    Packet dm, grp;
    build_dm_pkt(&g_alice, &g_comp, 1765584400u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"dm_seq1", 7u, &dm);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm, 1765584400u, 2u), 1u, "t04_dm1");

    u8 ch_text[72];
    memset(ch_text, 'X', sizeof(ch_text));
    /* 11 GRP sectors * ~35 records/sector ~ 385 -> write 430 GRP msgs to force wrap! */
    for (u32 i = 0u; i < 430u; i++) {
        ch_text[0] = (u8)('A' + (i & 15u));
        build_grp_pkt(0u, 1765584401u + i, ch_text, 64u, &grp);
        mc_spool_archive_pkt(&g_spool_server, &grp, 1765584401u + i, 2u);
    }
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq, 0u, "t04_dm_not_evicted");
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_GRP].max_evicted_seq > 0u, 1u, "t04_grp_evicted");

    /* Query BOTH zones with after_seq=0 & non-matching channel -> EMPTY + HISTORY_GAP (0x81)! */
    u8 req_p[64], resp_p[MCSP_PLAIN_MAX];
    McspReqPage rq;
    memset(&rq, 0, sizeof(rq));
    rq.req_tag = 0x55551111u; rq.op = REQ_TYPE_MCSP_PAGE; rq.ver = 2u;
    rq.flags = MCSP_FLAG_ZONE_GRP; rq.max_items = 10u; rq.sess_id = 9u; rq.page_seq = 1u;
    rq.epoch_id = 0x4000u; rq.after_seq = 0u; rq.ch_cnt = 1u; rq.ch_hashes[0] = 0xFEu;
    u32 rql = mc_mcsp_encode_req(&rq, req_p, sizeof(req_p));
    u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 1765585000u, 2u, 1000u, resp_p, sizeof(resp_p));
    CHECK_EQ(rsl, 22u, "t04_empty_gap_len");
    CHECK_EQ(resp_p[6], (u8)(MCSP_STATUS_EMPTY | MCSP_STATUS_HISTORY_GAP), "t04_empty_has_gap_bit");

    /* Query DM-only zone -> NO HISTORY_GAP because DM zone was NOT evicted! */
    rq.flags = MCSP_FLAG_ZONE_DM; rq.ch_cnt = 0u; rq.sess_id = 10u;
    rql = mc_mcsp_encode_req(&rq, req_p, sizeof(req_p));
    rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 1765585000u, 2u, 2000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6], MCSP_STATUS_OK_DATA, "t04_dm_clean_no_gap");

    /* Missing #2 when client heard #1, #3, #4 live: cursor starts at 0 -> #2 is delivered! */
    CHECK_EQ(mount_fresh_spooler(0x4100u, 1u), 1u, "t04_mount2");
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    Packet dms[4];
    for (u32 k = 0u; k < 4u; k++) {
        u8 msg[6] = { 'h','o','l','e',(u8)('1' + k), 0 };
        build_dm_pkt(&g_alice, &g_comp, 1765585100u + k, MC_TXT_TYPE_PLAIN, 0u, msg, 5u, &dms[k]);
        mc_spool_archive_pkt(&g_spool_server, &dms[k], 1765585100u + k, 2u);
        if (k != 1u) { /* client heard #1, #3, #4 live, missed #2! */
            u8 push[64]; Packet ack;
            mc_companion_rx_packet(&g_comp, &dms[k], push, &ack);
        }
    }
    CHECK_EQ(g_msgq_count, 3u, "t04_live_134");
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0011u);
    for (u32 step = 0u; step < 3u && g_mcsp_client.active; step++) {
        rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x4400u + step, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
        rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 1765585200u, 2u, 3000u + step, resp_p, sizeof(resp_p));
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rsl, 3000u + step);
    }
    /* Exactly 1 new message (#2) added; #1,#3,#4 deduplicated via DeliveredRing! */
    CHECK_EQ(g_msgq_count, 4u, "t04_hole2_recovered_no_dups");
    t_pass("T04_two_zone_history_gap_and_hole2");
}

/* ============================================================================
 * T05: The 33rd DM Bug Fix & Live Priority Over Archived Slots in msgq[32]
 * ============================================================================ */
static void test_t05_33rd_dm_and_live_priority(void) {
    CHECK_EQ(mount_fresh_spooler(0x5000u, 1u), 1u, "t05_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    /* Verify MCSP wire cap stays <= 26 even when COMP_MSGQ_SLOTS > 32 (compat with older repeaters) */
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x004Fu);
    u8 probe_req[64];
    u32 probe_len = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x54FFu, mc_companion_msgq_free_slots(), 0u, probe_req, sizeof(probe_req));
    CHECK_EQ(probe_len, 24u, "t05_wire_cap_len");
    CHECK_EQ(probe_req[7], 26u, "t05_wire_cap_26");
    mc_mcsp_client_init(&g_mcsp_client);

    /* Pre-fill (COMP_MSGQ_SLOTS - 32) non-evictable live DMs so the 32+1 archived DMs
     * exercise exact full-queue rejection within SPOOL_DELIV_DM_CAP=32. */
    const u32 pre = COMP_MSGQ_SLOTS - 32u;
    const u8 dummy_dm[16] = { RESP_CODE_CONTACT_MSG_V3, 0, 0, 0, 1, 2, 3, 4, 5, 6, 0xFF, 0, 1, 0, 0, 0 };
    for (u32 i = 0u; i < pre; i++) {
        CHECK_EQ(mc_companion_push_msg(dummy_dm, sizeof(dummy_dm)), 1u, "t05_prefill_dm");
    }

    /* Part A: (COMP_MSGQ_SLOTS + 1)th DM bug (Review Item 1) */
    for (u32 i = 0u; i < 33u; i++) {
        u32 rem = 0u, tens = mc_udivmod32(i, 10u, &rem);
        u8 msg[8] = { 'd','m','_',(u8)('0' + tens),(u8)('0' + rem), 0 };
        Packet dm;
        build_dm_pkt(&g_alice, &g_comp, 1765586000u + i, MC_TXT_TYPE_PLAIN, 0u, msg, 5u, &dm);
        mc_spool_archive_pkt(&g_spool_server, &dm, 1765586000u + i, 2u);
        /* Router adds hash to SeenTable BEFORE companion RX! */
        mc_mesh_route_rx(&g_comp, &dm);
        u8 push[64]; Packet ack;
        u32 ok = mc_companion_rx_packet(&g_comp, &dm, push, &ack);
        if (i < 32u) CHECK_EQ(ok > 0u, 1u, "t05_dm_1_32_ok");
        else         CHECK_EQ(ok, 0u, "t05_dm_33_rejected_full");
    }
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS, "t05_q_full");

    /* Phone drains 8 slots -> now 8 free (> LIVE_RESERVE=6), catch-up delivers #33 ONCE! */
    u8 pop_buf[COMP_MAX_FRAME_SIZE];
    for (u32 i = 0u; i < 8u; i++) CHECK_EQ(mc_companion_pop_msg(pop_buf) > 0u, 1u, "t05_drain8");
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS - 8u, "t05_q_minus8");

    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0050u);
    u8 req_p[64], resp_p[MCSP_PLAIN_MAX];
    for (u32 step = 0u; step < 25u && g_mcsp_client.active; step++) {
        u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x5500u + step, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
        if (rql == 0u) break;
        u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 1765586100u, 2u, 1000u + step, resp_p, sizeof(resp_p));
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rsl, 1000u + step);
    }
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS - 7u, "t05_dm33_delivered_once");

    /* Part B: Live channel + 6 live DM after filling up to LIVE_RESERVE -> evicts ARCHIVE, NOT live channel! */
    CHECK_EQ(mount_fresh_spooler(0x5100u, 1u), 1u, "t05b_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    for (u32 i = 0u; i < pre; i++) {
        CHECK_EQ(mc_companion_push_msg(dummy_dm, sizeof(dummy_dm)), 1u, "t05b_prefill_dm");
    }
    for (u32 i = 0u; i < 30u; i++) {
        u32 rem = 0u, tens = mc_udivmod32(i, 10u, &rem);
        u8 msg[8] = { 'a','r','c',(u8)('0' + tens),(u8)('0' + rem), 0 };
        Packet dm;
        build_dm_pkt(&g_alice, &g_comp, 1765587000u + i, MC_TXT_TYPE_PLAIN, 0u, msg, 5u, &dm);
        mc_spool_archive_pkt(&g_spool_server, &dm, 1765587000u + i, 2u);
    }
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0051u);
    for (u32 step = 0u; step < 20u && g_mcsp_client.active; step++) {
        u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x5600u + step, mc_companion_msgq_free_slots(), 0u, req_p, sizeof(req_p));
        if (rql == 0u) break;
        u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 1765587100u, 2u, 2000u + step, resp_p, sizeof(resp_p));
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rsl, 2000u + step);
    }
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS - MCSP_LIVE_RESERVE, "t05b_stopped_at_reserve");
    CHECK_EQ(g_mcsp_client.paused_queue, 1u, "t05b_paused_queue");

    /* Now 1 live channel + 6 live DM arrive (33rd total -> must evict archive slot #26, NOT live channel!) */
    Packet lgrp;
    build_grp_pkt(0u, 1765587200u, (const u8 *)"LIVE_CH", 7u, &lgrp);
    u8 push[64]; Packet ack;
    CHECK_EQ(mc_companion_rx_packet(&g_comp, &lgrp, push, &ack) > 0u, 1u, "t05b_live_ch_in");
    for (u32 i = 0u; i < 6u; i++) {
        u8 msg[8] = { 'L','I','V','E',(u8)('0' + i), 0 };
        Packet ldm;
        build_dm_pkt(&g_alice, &g_comp, 1765587210u + i, MC_TXT_TYPE_PLAIN, 0u, msg, 5u, &ldm);
        CHECK_EQ(mc_companion_rx_packet(&g_comp, &ldm, push, &ack) > 0u, 1u, "t05b_live_dm_in");
    }
    /* Verify live channel is STILL in msgq, and cursor_ram rolled back from 26 -> 25! */
    u32 found_live_ch = 0u;
    for (u32 i = 0u; i < g_msgq_count; i++) {
        u32 s = (g_msgq_head + i) & (COMP_MSGQ_SLOTS - 1u);
        if (g_msgq_meta[s].is_archive == 0u && g_msgq_slots[s].data[0] == RESP_CODE_CHANNEL_MSG_V3) {
            found_live_ch = 1u;
        }
    }
    CHECK_EQ(found_live_ch, 1u, "t05b_live_ch_survived");
    McspCursorSlot *cs = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key, 0x5100u, MCSP_FLAG_ZONE_DM, 0u, 0u);
    CHECK_EQ(cs != NULL && cs->cursor_ram == 25u, 1u, "t05b_cursor_rolled_back_to_25");
    t_pass("T05_33rd_dm_and_msgq_live_priority");
}

/* ============================================================================
 * T06: Power-Fail Torn Write & Persistent Cursor Commit on Drain
 * ============================================================================ */
static void test_t06_power_fail_and_cursor_commit(void) {
    CHECK_EQ(mount_fresh_spooler(0x6000u, 1u), 1u, "t06_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    Packet dm1, dm2;
    build_dm_pkt(&g_alice, &g_comp, 1765588000u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"safe1", 5u, &dm1);
    build_dm_pkt(&g_alice, &g_comp, 1765588001u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"torn2", 5u, &dm2);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm1, 1765588000u, 2u), 1u, "t06_write1");

    /* Fault inject on the 3rd flash write (magic commit of dm2!) */
    g_mflash.fail_write_countdown = 3u;
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm2, 1765588001u, 2u), 0u, "t06_torn_write_fails");

    /* Remount from Flash -> dm1 intact, torn dm2 completely ignored! */
    SpoolServer remount;
    mc_spool_server_init(&remount);
    SpoolFlashOps ops = mf_ops();
    CHECK_EQ(mc_spool_server_mount(&remount, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u, 0x6000u, 2u), 1u, "t06_remount");
    CHECK_EQ(remount.zones[SPOOL_ZONE_DM].live_count, 1u, "t06_only_safe1_survived");
    CHECK_EQ(remount.next_seq, 2u, "t06_next_seq_2");

    /* Verify cursor_flash stays 0 until phone drains archived msg via mc_companion_pop_msg */
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0060u);
    u8 req_p[64], resp_p[MCSP_PLAIN_MAX];
    u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x6601u, 20u, 0u, req_p, sizeof(req_p));
    u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 1765588050u, 2u, 1000u, resp_p, sizeof(resp_p));
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rsl, 1000u);
    McspCursorSlot *cs = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key, 0x6000u, MCSP_FLAG_ZONE_DM, 0u, 0u);
    CHECK_EQ(cs->cursor_ram, 1u, "t06_ram_cursor_1");
    CHECK_EQ(cs->cursor_flash, 0u, "t06_flash_cursor_still_0");
    u8 pop_buf[COMP_MAX_FRAME_SIZE];
    CHECK_EQ(mc_companion_pop_msg(pop_buf) > 0u, 1u, "t06_phone_drain");
    CHECK_EQ(cs->cursor_flash, 1u, "t06_flash_cursor_committed_1");
    t_pass("T06_power_fail_commit_and_drain_cursor");
}

/* ============================================================================
 * T07: NO_KEY Deferred Recovery, Read-Only spooler_acl & Strict 72h TTL
 * ============================================================================ */
static void test_t07_deferred_acl_and_ttl(void) {
    CHECK_EQ(mount_fresh_spooler(0x7000u, 1u), 1u, "t07_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    /* Notice: Bob is NOT in contacts yet! */

    Packet dm_bob, dm_alice;
    build_dm_pkt(&g_bob,   &g_comp, 1765589000u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"from_bob", 8u, &dm_bob);
    build_dm_pkt(&g_alice, &g_comp, 1765589001u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"from_alice", 10u, &dm_alice);
    mc_spool_archive_pkt(&g_spool_server, &dm_bob,   1765589000u, 2u);
    mc_spool_archive_pkt(&g_spool_server, &dm_alice, 1765589001u, 2u);

    /* Pull page: Bob (#1) deferred as NO_KEY, Alice (#2) delivered immediately */
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0070u);
    u8 req_p[64], resp_p[MCSP_PLAIN_MAX];
    u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x7701u, 20u, 0u, req_p, sizeof(req_p));
    u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 1765589100u, 2u, 1000u, resp_p, sizeof(resp_p));
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rsl, 1000u);
    CHECK_EQ(g_msgq_count, 1u, "t07_alice_only_before_bob_added");
    CHECK_EQ(g_mcsp_client.deferred[0].used, 1u, "t07_bob_deferred");

    /* Now user adds Bob to contacts -> retry_deferred delivers Bob! */
    add_contact(&g_bob, "Bob");
    CHECK_EQ(mc_mcsp_client_retry_deferred(&g_mcsp_client, &g_comp), 1u, "t07_bob_recovered");
    CHECK_EQ(g_msgq_count, 2u, "t07_both_in_msgq");

    /* Verify read-only spooler_acl via mc_repeater_rx_admin_pkt:
     * g_comp is in spooler_acl (NOT admin ACL) -> MCSP succeeds, GET_ACCESS_LIST denied! */
    u8 sec[32];
    mc_ed25519_key_exchange(g_comp.prv_key, g_spooler.pub_key, sec);
    Packet wire_req, wire_rep, wire_ack;
    memset(&wire_req, 0, sizeof(wire_req));
    wire_req.header = (u8)((MC_PT_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    wire_req.payload[0] = g_spooler.pub_key[0];
    wire_req.payload[1] = g_comp.pub_key[0];
    u32 elen = mc_encrypt_then_mac(sec, wire_req.payload + 2u, req_p, rql);
    wire_req.payload_len = (u16)(elen + 2u);
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &wire_req, &wire_rep, &wire_ack), 1u, "t07_spooler_acl_allows_mcsp");
    CHECK_EQ(wire_rep.header, (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT), "t07_direct_1hop_resp");

    u8 admin_req[7] = { 1,2,3,4, REQ_TYPE_GET_ACCESS_LIST, 0, 0 };
    elen = mc_encrypt_then_mac(sec, wire_req.payload + 2u, admin_req, 7u);
    wire_req.payload_len = (u16)(elen + 2u);
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &wire_req, &wire_rep, &wire_ack), 0u, "t07_spooler_acl_blocks_admin");

    /* Strict TTL 72h: 1h visible, 73h expired; unverified clock after reboot -> BUSY (not fresh!) */
    u32 t_1h  = 1765589000u + 3600u;
    u32 t_73h = 1765589000u + 73u * 3600u;
    McspReqPage trq;
    memset(&trq, 0, sizeof(trq));
    trq.req_tag = 0x7710u; trq.op = REQ_TYPE_MCSP_PAGE; trq.ver = 2u;
    trq.flags = MCSP_FLAG_ZONE_DM; trq.max_items = 5u; trq.sess_id = 0x71u; trq.page_seq = 1u;
    trq.epoch_id = 0x7000u; trq.after_seq = 0u;
    rql = mc_mcsp_encode_req(&trq, req_p, sizeof(req_p));
    mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, t_1h, 2u, 2000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_OK_DATA, "t07_ttl_1h_visible");
    trq.sess_id = 0x72u; rql = mc_mcsp_encode_req(&trq, req_p, sizeof(req_p));
    mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, t_73h, 2u, 3000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_EMPTY, "t07_ttl_73h_expired");
    /* Simulate clock reset (now_clock_qual = 0) with strict_ttl = 1 -> BUSY (never treated as fresh!) */
    trq.sess_id = 0x73u; rql = mc_mcsp_encode_req(&trq, req_p, sizeof(req_p));
    mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, 100u, 0u, 4000u, resp_p, sizeof(resp_p));
    CHECK_EQ(resp_p[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_BUSY, "t07_strict_ttl_unsynced_busy");
    t_pass("T07_deferred_nokey_acl_and_strict_ttl");
}

/* ============================================================================
 * T08: Pure Ingest (No CLI/ACK/PATH), DM Repeat attempt Dedup & 2x Same Text
 * ============================================================================ */
static void test_t08_ingest_isolation_and_dm_repeat(void) {
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    /* 1. CLI command inside archived TXT_MSG must be IGNORED */
    Packet cli_dm;
    build_dm_pkt(&g_alice, &g_comp, 1765590000u, MC_TXT_TYPE_CLI_COMMAND, 0u, (const u8 *)"reboot", 6u, &cli_dm);
    CHECK_EQ(mc_companion_ingest_archived(&g_comp, 1u, MC_PT_TXT_MSG, cli_dm.payload, cli_dm.payload_len),
             MCSP_INGEST_IGNORED, "t08_ignore_cli");
    CHECK_EQ(g_msgq_count, 0u, "t08_cli_not_queued");

    /* 2. Live DM attempt=0, then archived retry attempt=2 (different pkt_hash8!) -> DUP! */
    Packet dm_a0, dm_a2, dm_second;
    build_dm_pkt(&g_alice, &g_comp, 1765590010u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"ok", 2u, &dm_a0);
    build_dm_pkt(&g_alice, &g_comp, 1765590010u, MC_TXT_TYPE_PLAIN, 2u, (const u8 *)"ok", 2u, &dm_a2);
    build_dm_pkt(&g_alice, &g_comp, 1765590011u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"ok", 2u, &dm_second);

    u8 push[64]; Packet ack;
    CHECK_EQ(mc_companion_rx_packet(&g_comp, &dm_a0, push, &ack) > 0u, 1u, "t08_live_a0_ok");
    CHECK_EQ(mc_companion_ingest_archived(&g_comp, 2u, MC_PT_TXT_MSG, dm_a2.payload, dm_a2.payload_len),
             MCSP_INGEST_DUP, "t08_retry_a2_deduped");
    /* 3. Intentional second "ok" at ts+1 -> ACCEPTED! */
    CHECK_EQ(mc_companion_ingest_archived(&g_comp, 3u, MC_PT_TXT_MSG, dm_second.payload, dm_second.payload_len),
             MCSP_INGEST_ACCEPTED, "t08_second_same_text_accepted");
    CHECK_EQ(g_msgq_count, 2u, "t08_two_messages_total");

    /* 4. Own outgoing channel message must NEVER echo back as incoming (even with empty DeliveredRing) */
    memcpy(g_comp.node_name, "PKIO", 5u);
    u8 ch_key[16];
    memset(ch_key, 0x5Au, sizeof(ch_key));
    u8 ch_hash = 0u;
    {
        u8 d[32];
        mc_sha256(ch_key, 16u, d);
        ch_hash = d[0];
    }
    memset(&g_comp_channels[0], 0, sizeof(g_comp_channels[0]));
    g_comp_channels[0].used = 1u;
    g_comp_channels[0].hash = ch_hash;
    memcpy(g_comp_channels[0].secret, ch_key, 16u);
    Packet own_grp, peer_grp;
    build_grp_pkt(0u, 1765590020u, (const u8 *)"PKIO: my own msg", 16u, &own_grp);
    build_grp_pkt(0u, 1765590021u, (const u8 *)"Wan11: peer msg", 15u, &peer_grp);
    CHECK_EQ(mc_companion_ingest_archived(&g_comp, 4u, MC_PT_GRP_TXT, own_grp.payload, own_grp.payload_len),
             MCSP_INGEST_DUP, "t08_own_grp_msg_filtered");
    CHECK_EQ(mc_companion_ingest_archived(&g_comp, 5u, MC_PT_GRP_TXT, peer_grp.payload, peer_grp.payload_len),
             MCSP_INGEST_ACCEPTED, "t08_peer_grp_msg_accepted");
    g_comp.node_name[0] = 0u;
    t_pass("T08_ingest_isolation_and_dm_repeat");
}

/* ============================================================================
 * T09: Partition Guard, CLI Commands & Exact Semtech SX1262 Airtime Parity
 * ============================================================================ */
static void test_t09_cli_partition_guard_and_airtime(void) {
    mc_spool_server_init(&g_spool_server); /* partition_valid == 0 */
    u8 resp[128];
    u32 n = mc_cli_ext(&g_spooler, (const u8 *)"set spooler on", 14u, resp, sizeof(resp));
    CHECK_EQ(n > 0u && resp[0] == 'E', 1u, "t09_refuse_unmounted");
    CHECK_EQ(g_spool_server.enabled, 0u, "t09_still_disabled");

    SpoolFlashOps ops = mf_ops();
    mf_reset();
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u, 1u, 1u), 1u, "t09_mount");
    n = mc_cli_ext(&g_spooler, (const u8 *)"set spooler on", 14u, resp, sizeof(resp));
    CHECK_MEM(resp, "OK", 2u, "t09_cli_enable_ok");
    CHECK_EQ(g_spool_server.enabled, 1u, "t09_enabled");

    n = mc_cli_ext(&g_spooler, (const u8 *)"spooler ttl 48", 14u, resp, sizeof(resp));
    CHECK_MEM(resp, "OK", 2u, "t09_cli_ttl_ok");
    CHECK_EQ(g_spool_server.ttl_secs, 48u * 3600u, "t09_ttl_48h");

    /* Exact Semtech SX1262 airtime parity against audit model (SF8/BW62.5k/CR5/pre32) */
    RadioParams rcfg;
    memset(&rcfg, 0, sizeof(rcfg));
    rcfg.freq_hz = 869618000u; rcfg.bw_hz = 62500u; rcfg.sf = 8u; rcfg.cr = 5u; rcfg.preamble_len = 32u;
    CHECK_EQ(mc_radio_airtime_ms(&rcfg, 22u),  304u,  "t09_air_22b");
    CHECK_EQ(mc_radio_airtime_ms(&rcfg, 38u),  386u,  "t09_air_38b");
    CHECK_EQ(mc_radio_airtime_ms(&rcfg, 54u),  467u,  "t09_air_54b");
    CHECK_EQ(mc_radio_airtime_ms(&rcfg, 118u), 795u,  "t09_air_118b");
    CHECK_EQ(mc_radio_airtime_ms(&rcfg, 150u), 959u,  "t09_air_150b");
    CHECK_EQ(mc_radio_airtime_ms(&rcfg, 166u), 1041u, "t09_air_166b");
    CHECK_EQ(mc_radio_airtime_ms(&rcfg, 182u), 1123u, "t09_air_182b");

    /* ESP32 safe partition overlap guard + foreign data protection + deferred RX flush */
    /* 1. Overlap with ota_1 MUST be rejected */
    SpoolServer sp_ov;
    mc_spool_server_init(&sp_ov);
    CHECK_EQ(mc_spool_esp_mount_safe(&sp_ov, &ops,
                                     0x700000u, 0x100000u, /* companion 1 MiB */
                                     0x010000u, 0x370000u, /* ota_0 */
                                     0x390000u, 0x400000u, /* ota_1 overlaps 0x780000! */
                                     0x380000u, 0x010000u, 1u, 1u), 0u, "t09_reject_ota_overlap");
    /* 2. Foreign data in mock flash is wiped cleanly by spooler format, then deferred RX + E2E catchup */
    mf_reset();
    g_mflash.mem[0] = 'M'; g_mflash.mem[1] = 'C'; g_mflash.mem[2] = 'R'; g_mflash.mem[3] = 'S';
    mc_spool_server_init(&g_spool_server);
    g_spool_server.fl = ops;
    g_spool_server.pending_base = MOCK_FLASH_BASE;
    g_spool_server.pending_size = MOCK_FLASH_SIZE;
    g_spool_server.pending_dm_pct = 30u;
    g_spool_server.needs_format = 1u;
    n = mc_cli_ext(&g_spooler, (const u8 *)"set spooler on", 14u, resp, sizeof(resp));
    CHECK_EQ(n > 0u && resp[0] == 'E', 1u, "t09_needs_format_blocks_enable");
    n = mc_cli_ext(&g_spooler, (const u8 *)"spooler format", 14u, resp, sizeof(resp));
    CHECK_MEM(resp, "OK", 2u, "t09_cli_format_ok");
    g_spool_server.enabled = 1u;
    g_spooler.rtc_sec = 1765591005u;
    Packet dm_def;
    build_dm_pkt(&g_alice, &g_comp, 1765591000u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"deferred", 8u, &dm_def);
    CHECK_EQ(mc_spool_enqueue_rx(&g_spool_server, &dm_def, 1765591000u, 2u), 1u, "t09_enqueue_rx");
    CHECK_EQ(mc_spool_enqueue_rx(&g_spool_server, &dm_def, 1765591000u, 2u), 0u, "t09_enqueue_dedup");
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_DM].live_count, 0u, "t09_zero_flash_io_in_rx");
    CHECK_EQ(mc_spool_poll_flush(&g_spool_server) > 0u, 1u, "t09_main_loop_flush");
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_DM].live_count, 1u, "t09_archived_after_flush");

    /* End-to-end Companion CLI 'catchup' -> poll_tx -> repeater -> comp_rx -> MSG_WAITING -> final ACK */
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    add_contact(&g_spooler, "Spooler");
    mc_spool_acl_add(&g_spool_server, g_comp.pub_key);
    n = mc_mcsp_client_cli(&g_comp, (const u8 *)"catchup", 7u, resp, sizeof(resp));
    CHECK_EQ(n > 0u && resp[0] == '>', 1u, "t09_comp_catchup_cli");
    Packet tx_req, rx_rep, rx_ack;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 1000u, &tx_req), 1u, "t09_poll_tx_req");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_rep, &rx_ack), 1u, "t09_rptr_serves_req");
    u8 push_f[32];
    u32 push_len = mc_companion_rx_packet(&g_comp, &rx_rep, push_f, &rx_ack);
    CHECK_EQ(push_len, 4u, "t09_comp_emits_msg_waiting");
    CHECK_EQ(push_f[3], PUSH_CODE_MSG_WAITING, "t09_push_code_msg_waiting");
    CHECK_EQ(g_msgq_count, 1u, "t09_e2e_msg_in_msgq");
    /* Next poll_tx emits final MCSP_PAGE_ACK (DONE) */
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 1200u, &tx_req), 1u, "t09_poll_tx_final_ack");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_rep, &rx_ack), 1u, "t09_rptr_accepts_ack");
    CHECK_EQ(g_mcsp_client.tx_state, MCSP_TX_IDLE, "t09_client_idle_done");

    /* Verify dup-only tail advances cursor_flash once inbox has 0 pending archive slots */
    u8 pop_tmp[COMP_MAX_FRAME_SIZE];
    CHECK_EQ(mc_companion_pop_msg(pop_tmp) > 0u, 1u, "t09_pop_first_msg");
    Packet dm_dup;
    build_dm_pkt(&g_alice, &g_comp, 1765591005u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"already_live", 12u, &dm_dup);
    /* Companion receives dm_dup live first, then drains inbox, while Spooler also archives dm_dup */
    CHECK_EQ(mc_companion_rx_packet(&g_comp, &dm_dup, push_f, &rx_ack) > 0u, 1u, "t09_live_rx_dup");
    CHECK_EQ(mc_companion_pop_msg(pop_tmp) > 0u, 1u, "t09_pop_live_dup");
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm_dup, 1765591005u, 2u), 2u, "t09_archive_dup");
    n = mc_mcsp_client_cli(&g_comp, (const u8 *)"catchup", 7u, resp, sizeof(resp));
    CHECK_EQ(n > 0u && resp[0] == '>', 1u, "t09_catchup_dup_tail");
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 2000u, &tx_req), 1u, "t09_poll_dup_req");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_rep, &rx_ack), 1u, "t09_rptr_dup_resp");
    mc_companion_rx_packet(&g_comp, &rx_rep, push_f, &rx_ack);
    CHECK_EQ(g_msgq_count, 0u, "t09_dup_not_enqueued");
    McspCursorSlot *c9 = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key,
                                                   g_spool_server.epoch_id,
                                                   (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP), 0u, 0u);
    CHECK_EQ(c9 != NULL && c9->cursor_ram == 2u && c9->cursor_flash == 2u, 1u, "t09_dup_tail_commits_flash_cursor");
    t_pass("T09_cli_partition_guard_and_semtech_airtime");
}

/* ============================================================================
 * T10: Public ANON_REQ Mode (No ACL), Rate-Limit & ACL-Only Restriction
 * ============================================================================ */
static void test_t10_public_anon_and_acl_mode(void) {
    CHECK_EQ(mount_fresh_spooler(0xA000u, 1u), 1u, "t10_mount");
    /* Notice: clear ACL completely; default mode is PUBLIC (public_mode == 1) */
    memset(g_spool_server.acl, 0, sizeof(g_spool_server.acl));
    CHECK_EQ(g_spool_server.public_mode, 1u, "t10_default_public_mode");
    g_spooler.uptime_ms = 5000u;
    g_spooler.rtc_sec   = 1765592000u;

    /* Archive a DM for g_bob (who is NOT in spooler_acl and NOT in admin_acl!) */
    Packet dm_for_bob;
    build_dm_pkt(&g_alice, &g_bob, 1765592000u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"public_ok", 9u, &dm_for_bob);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm_for_bob, 1765592000u, 2u), 1u, "t10_archive_bob_dm");

    /* g_bob has g_alice in contacts, but does NOT even have g_spooler in contacts! */
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    char cmd_buf[80];
    static const char hx[] = "0123456789abcdef";
    memcpy(cmd_buf, "catchup ", 8u);
    for (u32 i = 0u; i < 32u; i++) {
        cmd_buf[8u + i * 2u]      = hx[g_spooler.pub_key[i] >> 4];
        cmd_buf[8u + i * 2u + 1u] = hx[g_spooler.pub_key[i] & 0x0Fu];
    }
    u8 resp[128];
    u32 n = mc_mcsp_client_cli(&g_bob, (const u8 *)cmd_buf, 72u, resp, sizeof(resp));
    CHECK_EQ(n > 0u && resp[0] == '>', 1u, "t10_bob_catchup_hex64_cli");

    /* Page 0 goes out as MC_PT_ANON_REQ (0x1F), works with ZERO ACL! */
    Packet tx_req, rx_rep, rx_ack;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_bob, 5000u, &tx_req), 1u, "t10_poll_tx_anon");
    CHECK_EQ((tx_req.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK, MC_PT_ANON_REQ, "t10_is_anon_req");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_rep, &rx_ack), 1u, "t10_public_spooler_accepts_anon");

    /* Rate-limit check: immediate burst within 50ms from non-ACL peer is rejected */
    u32 rej_before = g_spool_server.stat_rejected;
    g_spooler.uptime_ms = 5050u;
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_ack, &rx_ack), 0u, "t10_public_rate_limited");
    CHECK_EQ(g_spool_server.stat_rejected > rej_before, 1u, "t10_rate_reject_counted");

    /* g_bob decrypts MC_PT_RESPONSE even without g_spooler in contacts -> gets message! */
    u8 push_f[32];
    u32 plen = mc_companion_rx_packet(&g_bob, &rx_rep, push_f, &rx_ack);
    CHECK_EQ(plen, 4u, "t10_bob_got_msg_waiting");
    CHECK_EQ(g_msgq_count, 1u, "t10_bob_msg_in_inbox");

    /* Final ACK goes out as compact MC_PT_REQ and is matched via ephemeral session */
    g_spooler.uptime_ms = 6000u;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_bob, 6000u, &tx_req), 1u, "t10_poll_final_ack");
    CHECK_EQ((tx_req.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK, MC_PT_REQ, "t10_ack_is_compact_req");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_rep, &rx_ack), 1u, "t10_ephemeral_session_accepts_ack");

    /* Ephemeral public session must STILL block admin REQ_TYPE_GET_ACCESS_LIST! */
    u8 sec[32];
    mc_ed25519_key_exchange(g_bob.prv_key, g_spooler.pub_key, sec);
    Packet adm_pkt;
    memset(&adm_pkt, 0, sizeof(adm_pkt));
    adm_pkt.header = (u8)((MC_PT_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    adm_pkt.payload[0] = g_spooler.pub_key[0];
    adm_pkt.payload[1] = g_bob.pub_key[0];
    u8 adm_p[7] = { 1,2,3,4, REQ_TYPE_GET_ACCESS_LIST, 0, 0 };
    u32 elen = mc_encrypt_then_mac(sec, adm_pkt.payload + 2u, adm_p, 7u);
    adm_pkt.payload_len = (u16)(elen + 2u);
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &adm_pkt, &rx_rep, &rx_ack), 0u, "t10_public_blocks_admin");

    /* Switch to ACL-only mode -> g_bob rejected, g_comp (in ACL) allowed */
    n = mc_cli_ext(&g_spooler, (const u8 *)"set spooler mode acl", 20u, resp, sizeof(resp));
    CHECK_MEM(resp, "OK", 2u, "t10_cli_mode_acl");
    CHECK_EQ(g_spool_server.public_mode, 0u, "t10_public_mode_0");
    g_spooler.uptime_ms = 8000u;
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0A02u);
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_bob, 8000u, &tx_req), 1u, "t10_bob_req_in_acl_mode");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_rep, &rx_ack), 0u, "t10_acl_mode_rejects_bob");

    mc_spool_acl_add(&g_spool_server, g_comp.pub_key);
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0A03u);
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 9000u, &tx_req), 1u, "t10_comp_req_in_acl_mode");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx_req, &rx_rep, &rx_ack), 1u, "t10_acl_mode_allows_comp");
    t_pass("T10_public_anon_req_rate_limit_and_acl_mode");
}

/* ============================================================================
 * T11: Multi-Hop Catch-Up Through Standard Intermediate Repeaters (R1 -> R2)
 * ============================================================================ */
static void test_t11_multihop_standard_repeaters(void) {
    CHECK_EQ(mount_fresh_spooler(0xB000u, 1u), 1u, "t11_mount");
    memset(g_spool_server.acl, 0, sizeof(g_spool_server.acl)); /* public mode! */
    g_spooler.uptime_ms = 10000u;
    g_spooler.rtc_sec   = 1765593010u;

    /* Two standard unmodified repeaters R1 and R2 (2-byte path hash mode) */
    NodeState r1, r2;
    make_node(&r1, 0x31u, MC_ADV_TYPE_REPEATER);
    make_node(&r2, 0x32u, MC_ADV_TYPE_REPEATER);
    r1.flags |= 1u; /* repeat=on */
    r2.flags |= 1u;

    /* Archive 3 long DMs so catchup spans >= 2 pages */
    for (u32 i = 0u; i < 3u; i++) {
        u8 txt[90];
        memset(txt, (int)('A' + i), sizeof(txt));
        Packet dm;
        build_dm_pkt(&g_alice, &g_comp, 1765593000u + i, MC_TXT_TYPE_PLAIN, 0u, txt, sizeof(txt), &dm);
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm, 1765593000u + i, 2u), i + 1u, "t11_arch_dm");
    }

    reset_companion_state();
    add_contact(&g_alice, "Alice");
    add_contact(&g_spooler, "Spooler");
    g_comp_contacts[1].out_path_len = 0xFFu; /* unknown path -> forces multi-hop FLOOD discovery */

    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x0B01u);

    /* Page 0: Companion -> FLOOD ANON_REQ -> R1 -> R2 -> Spooler */
    Packet pkt, rep, dummy_ack;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 10000u, &pkt), 1u, "t11_p0_tx");
    CHECK_EQ(pkt.header & MC_PH_ROUTE_MASK, MC_ROUTE_FLOOD, "t11_p0_is_flood");
    pkt.path_len = 0x40u; /* 2-byte hash mode, 0 hops */
    CHECK_EQ(mc_mesh_route_rx(&r1, &pkt), ROUTE_FORWARD_FLOOD, "t11_p0_r1_fwd");
    CHECK_EQ(mc_mesh_route_rx(&r2, &pkt), ROUTE_FORWARD_FLOOD, "t11_p0_r2_fwd");
    CHECK_EQ(pkt.path_len, 0x42u, "t11_p0_2hops_stamped");

    /* Spooler handles FLOOD ANON_REQ -> learns [R2, R1] and replies FLOOD once */
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &pkt, &rep, &dummy_ack), 1u, "t11_p0_spooler_rx");
    CHECK_EQ(rep.header & MC_PH_ROUTE_MASK, MC_ROUTE_FLOOD, "t11_p0_rep_flood");
    rep.path_len = 0x40u;
    CHECK_EQ(mc_mesh_route_rx(&r2, &rep), ROUTE_FORWARD_FLOOD, "t11_p0_rep_r2_fwd");
    CHECK_EQ(mc_mesh_route_rx(&r1, &rep), ROUTE_FORWARD_FLOOD, "t11_p0_rep_r1_fwd");

    /* Companion receives FLOOD response -> learns forward path [R1, R2]! */
    u8 push_f[32];
    CHECK_EQ(mc_companion_rx_packet(&g_comp, &rep, push_f, &dummy_ack), 4u, "t11_p0_comp_rx");
    CHECK_EQ(g_mcsp_client.peer_path_valid, 1u, "t11_comp_learned_path");
    CHECK_EQ(g_mcsp_client.peer_path_len, 0x42u, "t11_comp_path_2hops");
    CHECK_MEM(g_mcsp_client.peer_path, r1.pub_key, 2u, "t11_comp_hop0_r1");
    CHECK_MEM(g_mcsp_client.peer_path + 2u, r2.pub_key, 2u, "t11_comp_hop1_r2");

    /* Page 1: Companion -> DIRECT MC_PT_REQ [R1, R2] -> R1 -> R2 -> Spooler -> DIRECT [R2, R1] -> R2 -> R1 -> Companion! */
    g_spooler.uptime_ms = 11000u;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 11000u, &pkt), 1u, "t11_p1_tx");
    CHECK_EQ(pkt.header, (u8)((MC_PT_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT), "t11_p1_direct_req");
    CHECK_EQ(pkt.path_len, 0x42u, "t11_p1_direct_2hops");
    CHECK_EQ(mc_mesh_route_rx(&r1, &pkt), ROUTE_FORWARD_DIRECT, "t11_p1_r1_direct_fwd");
    CHECK_EQ(mc_mesh_route_rx(&r2, &pkt), ROUTE_FORWARD_DIRECT, "t11_p1_r2_direct_fwd");
    CHECK_EQ(pkt.path_len, 0x40u, "t11_p1_arrived_0hops");

    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &pkt, &rep, &dummy_ack), 1u, "t11_p1_spooler_rx");
    CHECK_EQ(rep.header, (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT), "t11_p1_rep_direct");
    CHECK_EQ(rep.path_len, 0x42u, "t11_p1_rep_2hops");
    CHECK_EQ(mc_mesh_route_rx(&r2, &rep), ROUTE_FORWARD_DIRECT, "t11_p1_rep_r2_direct_fwd");
    CHECK_EQ(mc_mesh_route_rx(&r1, &rep), ROUTE_FORWARD_DIRECT, "t11_p1_rep_r1_direct_fwd");
    CHECK_EQ(rep.path_len, 0x40u, "t11_p1_rep_arrived_0hops");

    CHECK_EQ(mc_companion_rx_packet(&g_comp, &rep, push_f, &dummy_ack), 4u, "t11_p1_comp_rx");
    CHECK_EQ(g_msgq_count >= 2u, 1u, "t11_msgs_delivered_multihop");

    /* Simulate single packet loss -> 1st retry keeps established DIRECT MC_PT_REQ! */
    g_mcsp_client.tx_state = MCSP_TX_WAIT_RESP;
    g_mcsp_client.tx_deadline_ms = 12000u;
    g_mcsp_client.retry_cnt = 0u;
    g_mcsp_client.active = 1u;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 20000u, &pkt), 1u, "t11_retry1_direct_tx");
    CHECK_EQ(pkt.header, (u8)((MC_PT_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT), "t11_retry1_keeps_direct");

    /* Simulate broken link (2nd timeout) -> self-heal falls back to FLOOD ANON_REQ! */
    g_mcsp_client.tx_deadline_ms = 21000u;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, 30000u, &pkt), 1u, "t11_retry_fallback_tx");
    CHECK_EQ(pkt.header, (u8)((MC_PT_ANON_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD), "t11_retry_is_flood_anon");
    t_pass("T11_multihop_standard_repeaters_and_self_heal");
}

static u32 t12_foreign_read(void *ctx, u32 addr, u8 *out, u32 len) {
    (void)ctx;
    if (addr == 0x780000u && len >= 4u) {
        out[0] = 'M'; out[1] = 'C'; out[2] = 'R'; out[3] = 'S';
        return 1u;
    }
    memset(out, 0xFF, len);
    return 1u;
}

/* ============================================================================
 * T12: Spooler Prefs Persistence (enabled, mode, ttl, acl) Across Reboot
 * ============================================================================ */
static void test_t12_prefs_persistence(void) {
    CHECK_EQ(mount_fresh_spooler(0xC000u, 1u), 1u, "t12_mount");
    u8 resp[128];
    CHECK_EQ(mc_cli_ext(&g_spooler, (const u8 *)"set spooler on", 14u, resp, sizeof(resp)) > 0u, 1u, "t12_en_on");
    CHECK_EQ(mc_cli_ext(&g_spooler, (const u8 *)"set spooler mode acl", 20u, resp, sizeof(resp)) > 0u, 1u, "t12_mode_acl");
    CHECK_EQ(mc_cli_ext(&g_spooler, (const u8 *)"spooler ttl 48", 14u, resp, sizeof(resp)) > 0u, 1u, "t12_ttl_48");
    memset(g_spool_server.acl, 0, sizeof(g_spool_server.acl));
    CHECK_EQ(mc_spool_acl_add(&g_spool_server, g_comp.pub_key), 1u, "t12_add_comp");
    CHECK_EQ(mc_spool_acl_add(&g_spool_server, g_bob.pub_key), 1u, "t12_add_bob");
    u32 n = mc_cli_ext(&g_spooler, (const u8 *)"spooler acl list", 16u, resp, sizeof(resp));
    CHECK_EQ(n > 6u && memcmp(resp, "> acl=2", 7u) == 0, 1u, "t12_acl_list_cli");

    u8 kv_buf[512];
    u32 kv_pos = 0u;
    mc_spool_prefs_save_kv(kv_buf, sizeof(kv_buf), &kv_pos);
    CHECK_EQ(kv_pos > 150u && kv_pos < sizeof(kv_buf), 1u, "t12_save_kv_len");
    kv_buf[kv_pos] = 0u;

    /* Simulate reboot: fresh init -> load KV lines -> safe mount on formatted flash */
    mc_spool_server_init(&g_spool_server);
    u32 p = 0u;
    while (p < kv_pos) {
        u32 start = p;
        while (p < kv_pos && kv_buf[p] != '\n') p++;
        kv_buf[p] = 0u;
        mc_spool_prefs_load_kv(kv_buf + start);
        p++;
    }
    CHECK_EQ(g_spool_server.enabled, 1u, "t12_reloaded_enabled");
    CHECK_EQ(g_spool_server.public_mode, 0u, "t12_reloaded_mode_acl");
    CHECK_EQ(g_spool_server.ttl_secs, 48u * 3600u, "t12_reloaded_ttl");
    CHECK_EQ(g_spool_server.epoch_id, 0xC000u, "t12_reloaded_epoch");
    CHECK_EQ(mc_spool_acl_find(&g_spool_server, g_comp.pub_key[0], 0u) < MCSP_ACL_MAX, 1u, "t12_reloaded_acl_comp");
    CHECK_EQ(mc_spool_acl_find(&g_spool_server, g_bob.pub_key[0], 0u) < MCSP_ACL_MAX, 1u, "t12_reloaded_acl_bob");

    /* Mount formatted flash with reloaded epoch, then verify spooler clear bumps epoch & marks prefs dirty */
    SpoolFlashOps mf_ops = { mf_read, mf_write, mf_erase, &g_mflash };
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &mf_ops, 0u, sizeof(g_mflash.mem), 30u,
                                   g_spool_server.epoch_id ? g_spool_server.epoch_id : 1u, 1u),
             1u, "t12_remount_with_epoch");
    CHECK_EQ(g_spool_server.epoch_id, 0xC000u, "t12_remount_kept_epoch");
    g_cli_prefs.prefs_dirty = 0u;
    CHECK_EQ(mc_cli_ext(&g_spooler, (const u8 *)"spooler clear", 13u, resp, sizeof(resp)) > 0u, 1u, "t12_clear_cli");
    CHECK_EQ(g_spool_server.epoch_id, 0xC001u, "t12_clear_bumps_epoch");
    CHECK_EQ(g_cli_prefs.prefs_dirty, 1u, "t12_clear_marks_prefs_dirty");

    /* Foreign data on flash MUST still force enabled=0 on safe mount */
    SpoolFlashOps fops = { t12_foreign_read, mf_write, mf_erase, &g_mflash };
    CHECK_EQ(mc_spool_esp_mount_safe(&g_spool_server, &fops,
                                     0x700000u, 0x100000u,
                                     0x10000u, 0x370000u, 0x390000u, 0x370000u,
                                     0x380000u, 0x10000u, 1u, 1u), 0u, "t12_foreign_blocks_mount");
    CHECK_EQ(g_spool_server.needs_format, 1u, "t12_foreign_needs_format");
    CHECK_EQ(g_spool_server.enabled, 0u, "t12_foreign_forces_disabled");
    t_pass("T12_spooler_prefs_persistence_and_foreign_guard");
}

/* ============================================================================
 * T13: B1 Audit — Auto boot_gen, Same-Boot UTC Anchor & Skewed Clock Guard
 * ============================================================================ */
static void test_t13_b1_ttl_boot_gen_and_clock_anchor(void) {
    CHECK_EQ(mount_fresh_spooler(0xD000u, 0u), 1u, "t13_mount_bootgen0");
    CHECK_EQ(g_spool_server.boot_gen, 1u, "t13_auto_bootgen_1");
    g_spool_server.ttl_secs = 300u;
    g_spool_server.strict_ttl = 1u;

    /* 1) Archive a pre-sync DM (cq=0, rx_ts=100s uptime, boot_gen=1) */
    Packet dm_pre;
    build_dm_pkt(&g_alice, &g_comp, 1770000100u, MC_TXT_TYPE_PLAIN, 0u,
                 (const u8 *)"PreSync", 7u, &dm_pre);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm_pre, 100u, 0u), 1u, "t13_arch_presync");

    /* Establish trusted UTC anchor at uptime=200s -> UTC=1770000200s (dm_pre -> UTC 1770000100s) */
    u8 cq = 99u;
    g_spooler.rtc_sec = 1770000200u;
    mc_timesync_note_set(&g_spooler, TIME_CLOCK_UNKNOWN);
    CHECK_EQ(mc_spool_clock_sample(&g_spool_server, &g_spooler, 150000u, &cq), 150u, "t13_unsynced_uptime");
    CHECK_EQ(cq, 0u, "t13_unsynced_cq0");
    CHECK_EQ(g_spool_server.sync_anchored, 0u, "t13_unsynced_no_anchor");
    mc_timesync_note_set(&g_spooler, TIME_CLOCK_TRUSTED);
    u32 sample_ts = mc_spool_clock_sample(&g_spool_server, &g_spooler, 200000u, &cq);
    CHECK_EQ(cq, 2u, "t13_anchor_cq2");
    CHECK_EQ(sample_ts, 1770000200u, "t13_anchor_ts");
    CHECK_EQ(g_spool_server.sync_anchored, 1u, "t13_sync_anchored");

    /* At UTC=1770000300 (age 200s <= 300s): pre-sync record MUST be visible! */
    McspReqPage req;
    memset(&req, 0, sizeof(req));
    req.req_tag = 0x1301u; req.op = REQ_TYPE_MCSP_PAGE; req.ver = MCSP_PROTO_VER;
    req.flags = MCSP_FLAG_ZONE_DM; req.max_items = 4u; req.sess_id = 0x13u;
    req.page_seq = 1u; req.epoch_id = 0xD000u; req.after_seq = 0u;
    u8 req_plain[64], resp_plain[256];
    u32 rlen = mc_mcsp_encode_req(&req, req_plain, sizeof(req_plain));
    u32 olen = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_plain, rlen,
                                         1770000300u, 2u, 300000u, resp_plain, sizeof(resp_plain));
    McspRespHdr rh;
    CHECK_EQ(mc_mcsp_decode_resp_hdr(resp_plain, olen, &rh), 1u, "t13_vis_dec");
    CHECK_EQ(rh.status & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_OK_DATA, "t13_vis_ok_data");
    CHECK_EQ(rh.item_cnt, 1u, "t13_presync_visible_via_anchor");

    /* At UTC=1770000450 (age 350s > 300s): pre-sync record MUST expire cleanly! */
    req.req_tag = 0x1302u; req.sess_id = 0x14u;
    rlen = mc_mcsp_encode_req(&req, req_plain, sizeof(req_plain));
    olen = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_plain, rlen,
                                     1770000450u, 2u, 450000u, resp_plain, sizeof(resp_plain));
    CHECK_EQ(mc_mcsp_decode_resp_hdr(resp_plain, olen, &rh), 1u, "t13_exp_dec");
    CHECK_EQ(rh.status & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_EMPTY, "t13_exp_empty");
    CHECK_EQ(rh.item_cnt, 0u, "t13_presync_expired_via_anchor");

    /* 2) Lagging/skewed clock (now_ts < h.rx_ts) under strict_ttl -> BUSY, no cursor skip */
    Packet dm_future;
    build_dm_pkt(&g_alice, &g_comp, 1770005000u, MC_TXT_TYPE_PLAIN, 0u,
                 (const u8 *)"FutureTs", 8u, &dm_future);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm_future, 1770005000u, 2u), 2u, "t13_arch_future");

    req.req_tag = 0x1303u; req.sess_id = 0x15u; req.after_seq = 1u;
    rlen = mc_mcsp_encode_req(&req, req_plain, sizeof(req_plain));
    olen = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_plain, rlen,
                                     1770004000u, 2u, 500000u, resp_plain, sizeof(resp_plain));
    CHECK_EQ(mc_mcsp_decode_resp_hdr(resp_plain, olen, &rh), 1u, "t13_skew_dec");
    CHECK_EQ(rh.status & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_BUSY, "t13_skew_returns_busy");
    CHECK_EQ(rh.scan_end_seq, 1u, "t13_skew_keeps_cursor");

    /* Once clock catches up (now_ts >= h.rx_ts), record is delivered */
    req.req_tag = 0x1304u; req.sess_id = 0x16u; req.after_seq = 1u;
    rlen = mc_mcsp_encode_req(&req, req_plain, sizeof(req_plain));
    olen = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_plain, rlen,
                                     1770005010u, 2u, 510000u, resp_plain, sizeof(resp_plain));
    CHECK_EQ(mc_mcsp_decode_resp_hdr(resp_plain, olen, &rh), 1u, "t13_catchup_dec");
    CHECK_EQ(rh.status & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_OK_DATA, "t13_catchup_ok");
    CHECK_EQ(rh.item_cnt, 1u, "t13_catchup_delivers");

    /* 3) Reboot remount with boot_gen=0 MUST auto-increment to boot_gen=2 and reset anchor */
    SpoolFlashOps fops = mf_ops();
    mc_spool_server_init(&g_spool_server);
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &fops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE,
                                   30u, 0xD000u, 0u), 1u, "t13_remount_bootgen0");
    CHECK_EQ(g_spool_server.boot_gen, 2u, "t13_auto_bootgen_2");
    CHECK_EQ(g_spool_server.sync_anchored, 0u, "t13_anchor_reset_on_reboot");
    t_pass("T13_b1_auto_bootgen_utc_anchor_and_skew_guard");
}

static u8 mcep_find_feat_ver(const u8 *info, u32 ilen, u8 feat_id) {
    if (ilen < 12u || info[0] != MCEP_OPCODE || info[1] != MCEP_SUB_INFO) return 0u;
    u32 vlen = info[9];
    u32 foff = 10u + vlen;
    if (foff >= ilen) return 0u;
    u32 fcnt = info[foff];
    for (u32 i = 0u; i < fcnt && (foff + 1u + i * 2u + 1u) < ilen; i++) {
        if (info[foff + 1u + i * 2u] == feat_id) return info[foff + 2u + i * 2u];
    }
    return 0u;
}

static void test_t14_mcep_features_and_ui_getters(void) {
    u8 req[2] = { MCEP_OPCODE, MCEP_SUB_INFO };
    u8 out[128];
    u8 resp[160];

    /* 1. Companion advertises MCEP_FEAT_SPOOLER_CLIENT:1 */
    u32 n = mc_mcep_handle_cmd(&g_comp, req, 2u, out, sizeof(out));
    CHECK(n >= 16u, "t14_comp_mcep_info");
    CHECK_EQ(mcep_find_feat_ver(out, n, MCEP_FEAT_SPOOLER_CLIENT), 1u, "t14_comp_has_spooler_client");
    CHECK_EQ(mcep_find_feat_ver(out, n, MCEP_FEAT_SPOOLER), 0u, "t14_comp_no_server_feat");

    /* 2. Repeater with spooler OFF omits MCEP_FEAT_SPOOLER */
    mount_fresh_spooler(1u, 1u);
    g_spool_server.enabled = 0u;
    n = mc_mcep_handle_cmd(&g_spooler, req, 2u, out, sizeof(out));
    CHECK(n >= 16u, "t14_rptr_mcep_info_off");
    CHECK_EQ(mcep_find_feat_ver(out, n, MCEP_FEAT_SPOOLER), 0u, "t14_rptr_off_omits_spooler");
    UiSpoolInfo si;
    CHECK_EQ(mc_spool_ui_get_server_info(&g_spooler, &si), 0u, "t14_ui_info_hidden_when_off");

    /* 3. Repeater with spooler ON advertises MCEP_FEAT_SPOOLER:1 & fills UiSpoolInfo */
    g_spool_server.enabled = 1u;
    Packet dm;
    build_dm_pkt(&g_alice, &g_comp, 1770006000u, MC_TXT_TYPE_PLAIN, 0u,
                 (const u8 *)"HelloArchive", 12u, &dm);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm, 1770006000u, 2u), 1u, "t14_arch_dm1");
    n = mc_mcep_handle_cmd(&g_spooler, req, 2u, out, sizeof(out));
    CHECK_EQ(mcep_find_feat_ver(out, n, MCEP_FEAT_SPOOLER), 1u, "t14_rptr_on_has_spooler");
    CHECK_EQ(mc_spool_ui_get_server_info(&g_spooler, &si), 1u, "t14_ui_info_visible_when_on");
    CHECK_EQ(si.enabled, 1u, "t14_ui_enabled");
    CHECK_EQ(si.dm_cnt, 1u, "t14_ui_dm_cnt");
    CHECK(si.fill_pct >= 1u && si.fill_pct <= 100u, "t14_ui_fill_pct");
    CHECK_EQ(si.ttl_hours, 72u, "t14_ui_ttl_72h");

    u32 sn = mc_spooler_cli(&g_spooler, (const u8 *)"spooler stats", 13u, resp, sizeof(resp));
    CHECK(t_strfind((const char *)resp, sn, "ttl=72") >= 0, "t14_stats_has_ttl");
    CHECK(t_strfind((const char *)resp, sn, "nf=0") >= 0, "t14_stats_has_nf0");

    /* 4. Unformatted partition (needs_format=1) exposes UI warning & omits MCEP_FEAT_SPOOLER */
    g_spool_server.enabled = 0u;
    g_spool_server.partition_valid = 0u;
    g_spool_server.needs_format = 1u;
    n = mc_mcep_handle_cmd(&g_spooler, req, 2u, out, sizeof(out));
    CHECK_EQ(mcep_find_feat_ver(out, n, MCEP_FEAT_SPOOLER), 0u, "t14_nf_omits_spooler_feat");
    CHECK_EQ(mc_spool_ui_get_server_info(&g_spooler, &si), 1u, "t14_ui_info_visible_when_nf");
    CHECK_EQ(si.needs_format, 1u, "t14_ui_nf_flag");
    sn = mc_spooler_cli(&g_spooler, (const u8 *)"get spooler", 11u, resp, sizeof(resp));
    CHECK(t_strfind((const char *)resp, sn, "needs_format") >= 0, "t14_get_spooler_nf");

    /* 5. Companion Catch-Up UI getter & stop helper */
    mc_mcsp_client_init(&g_mcsp_client);
    UiCatchupInfo ci;
    CHECK_EQ(mc_spool_ui_get_catchup_info(&g_comp, &ci), 0u, "t14_cu_idle_hidden");
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x1401u);
    g_mcsp_client.page_seq = 3u;
    g_mcsp_client.stat_rx_items = 7u;
    g_mcsp_client.last_snap_rem = 5u;
    g_mcsp_client.snap_total = 12u;
    CHECK_EQ(mc_spool_ui_get_catchup_info(&g_comp, &ci), 1u, "t14_cu_active_visible");
    CHECK_EQ(ci.page_seq, 3u, "t14_cu_page_3");
    CHECK_EQ(ci.rx_items, 7u, "t14_cu_rx_7");
    CHECK_EQ(ci.snap_rem, 5u, "t14_cu_rem_5");
    CHECK(ci.peer_name[0] != '\0', "t14_cu_resolved_peer_name");
    /* Unknown peer pubkey falls back to "#XXXX" */
    g_mcsp_client.peer_pub32[0] = 0xAAu;
    g_mcsp_client.peer_pub32[1] = 0x55u;
    g_mcsp_client.peer_pub32[2] = 0xEEu;
    CHECK_EQ(mc_spool_ui_get_catchup_info(&g_comp, &ci), 1u, "t14_cu_unknown_peer");
    CHECK_MEM(ci.peer_name, "#AA55", 6u, "t14_cu_fallback_hex_name");
    mc_spool_ui_stop_catchup();
    CHECK_EQ(g_mcsp_client.active, 0u, "t14_cu_stopped");
    CHECK_EQ(g_mcsp_client.tx_state, MCSP_TX_SEND_FINAL_ACK, "t14_cu_sends_abort_ack");
    CHECK_EQ(g_mcsp_client.final_ack_reason, 3u, "t14_cu_abort_reason");
    t_pass("T14_mcep_features_and_ui_getters");
}

/* ============================================================================
 * T15: Fast RAM-Index Lookup, Single-Pass Header Cold Scan & 6-Item Packing
 * ============================================================================ */
static void test_t15_fast_index_cold_scan_and_6item_page(void) {
    CHECK_EQ(mount_fresh_spooler(0xE000u, 1u), 1u, "t15_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    /* Archive 36 noise DMs for Bob interleaved with 6 short DMs for Comp */
    for (u32 i = 0u; i < 36u; i++) {
        Packet noise;
        build_dm_pkt(&g_alice, &g_bob, 1770010000u + i, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"noise", 5u, &noise);
        CHECK(mc_spool_archive_pkt(&g_spool_server, &noise, 1770010000u + i, 2u) > 0u, "t15_arch_noise");
    }
    for (u32 i = 0u; i < 6u; i++) {
        u8 msg[4] = { 'h', 'i', (u8)('0' + i), '!' };
        Packet dm;
        build_dm_pkt(&g_alice, &g_comp, 1770010100u + i, MC_TXT_TYPE_PLAIN, 0u, msg, 4u, &dm);
        CHECK(mc_spool_archive_pkt(&g_spool_server, &dm, 1770010100u + i, 2u) > 0u, "t15_arch_comp");
    }

    McspReqPage rq;
    memset(&rq, 0, sizeof(rq));
    rq.req_tag = 0x1501u; rq.op = REQ_TYPE_MCSP_PAGE; rq.ver = MCSP_PROTO_VER;
    rq.flags = MCSP_FLAG_ZONE_DM; rq.max_items = 10u; rq.sess_id = 0x15u;
    rq.page_seq = 1u; rq.epoch_id = 0xE000u; rq.after_seq = 0u;
    u8 rqp[64], rsp[256];
    u32 rql = mc_mcsp_encode_req(&rq, rqp, sizeof(rqp));

    /* 1. RAM-index fast path: packs >= 5 short items in ONE page with <= 24 flash reads (0 noise reads!) */
    g_mflash.read_count = 0u;
    u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql,
                                        1770010200u, 2u, 200000u, rsp, sizeof(rsp));
    u32 fast_reads = g_mflash.read_count;
    McspRespHdr rh;
    CHECK_EQ(mc_mcsp_decode_resp_hdr(rsp, rsl, &rh), 1u, "t15_fast_dec");
    CHECK_EQ(rh.status & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_OK_DATA, "t15_fast_ok");
    CHECK(rh.item_cnt >= 5u, "t15_fast_packs_5plus_items");
    CHECK(fast_reads <= 24u, "t15_fast_skips_noise_flash_reads");

    /* 2. Cold single-pass header scan (force idx_floor_seq above after_seq): identical output, 1 pass! */
    g_spool_server.idx_floor_seq = 9999u;
    rq.req_tag = 0x1502u; rq.sess_id = 0x16u;
    rql = mc_mcsp_encode_req(&rq, rqp, sizeof(rqp));
    g_mflash.read_count = 0u;
    u32 rsl2 = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql,
                                         1770010200u, 2u, 201000u, rsp, sizeof(rsp));
    u32 cold_reads = g_mflash.read_count;
    McspRespHdr rh2;
    CHECK_EQ(mc_mcsp_decode_resp_hdr(rsp, rsl2, &rh2), 1u, "t15_cold_dec");
    CHECK_EQ(rh2.item_cnt, rh.item_cnt, "t15_cold_matches_fast_cnt");
    CHECK_EQ(rh2.scan_end_seq, rh.scan_end_seq, "t15_cold_matches_fast_seq");
    /* 1-pass header scan reads ~42 headers + empty sector markers + ~10 verify reads (~65 total vs >500 before!) */
    CHECK(cold_reads < 100u, "t15_cold_single_pass_reads_low");
    t_pass("T15_fast_index_cold_scan_and_6item_page");
}

/* ============================================================================
 * T16: undecryptable records and undatable pre-sync records never block catch-up
 * ============================================================================ */
static u32 t16_pull_all(u16 sess_id, u32 now_ts, u32 max_pages) {
    u8 req_p[64], resp_p[MCSP_PLAIN_MAX];
    u32 pages = 0u;
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, sess_id);
    while (g_mcsp_client.active && g_mcsp_client.tx_state == MCSP_TX_SEND_REQ && pages < max_pages) {
        u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x16000u + sess_id * 64u + pages, 100u, 0u,
                                                req_p, sizeof(req_p));
        u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, req_p, rql, now_ts, 2u,
                                            1000u + pages, resp_p, sizeof(resp_p));
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, resp_p, rsl, 1000u + pages);
        pages++;
    }
    return pages;
}

static void test_t16_catchup_never_stalls(void) {
    CHECK_EQ(mount_fresh_spooler(0x1600u, 1u), 1u, "t16_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    Packet p;
    /* Ten records of a stranger with our tag, then one we can read */
    for (u32 i = 0u; i < 10u; i++) {
        build_dm_pkt(&g_bob, &g_comp, 1765600000u + i, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"noise", 5u, &p);
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765600000u + i, 2u), i + 1u, "t16_arch_noise");
    }
    build_dm_pkt(&g_alice, &g_comp, 1765600100u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"readable", 8u, &p);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765600100u, 2u), 11u, "t16_arch_readable");

    CHECK(t16_pull_all(0x161u, 1765600200u, 12u) < 12u, "t16_session_finishes");
    CHECK_EQ(g_msgq_count, 1u, "t16_readable_delivered");
    CHECK_EQ(g_mcsp_client.final_ack_flags, MCSP_ACK_FLAG_DONE, "t16_done_not_paused");
    CHECK_EQ(g_mcsp_client.history_gap_seen, 1u, "t16_dropped_noise_reported");
    /* The newest undecryptable records are the ones kept for a later key */
    for (u32 i = 0u; i < SPOOL_DEFERRED_MAX; i++) {
        CHECK(g_mcsp_client.deferred[i].used && g_mcsp_client.deferred[i].rec_seq > 10u - SPOOL_DEFERRED_MAX,
              "t16_newest_deferred_kept");
    }
    t_pass("T16a_undecryptable_records_do_not_stall_catchup");

    /* One DM before the clock was synced, then a reboot, then normal traffic */
    CHECK_EQ(mount_fresh_spooler(0x1601u, 0u), 1u, "t16_mount2");
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    build_dm_pkt(&g_alice, &g_comp, 1765700000u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"presync", 7u, &p);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 40u, 0u), 1u, "t16_arch_presync");
    SpoolFlashOps ops = mf_ops();
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u,
                                   0x1601u, 0u), 1u, "t16_reboot");
    build_dm_pkt(&g_alice, &g_comp, 1765700100u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"after", 5u, &p);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765700100u, 2u), 2u, "t16_arch_after");
    t16_pull_all(0x162u, 1765700200u, 6u);
    CHECK_EQ(g_msgq_count, 1u, "t16_newer_record_delivered");
    CHECK_EQ(g_mcsp_client.final_ack_flags, MCSP_ACK_FLAG_DONE, "t16_presync_done");
    CHECK_EQ(g_mcsp_client.history_gap_seen, 1u, "t16_presync_reported_as_gap");
    t_pass("T16b_presync_records_do_not_hide_newer_ones");
}

/* M23: replaying one recorded packet must not push the archive out. */
static void test_m23_replay_does_not_fill_archive(void) {
    CHECK_EQ(mount_fresh_spooler(0x2300u, 1u), 1u, "m23_mount");
    Packet p, q;
    build_dm_pkt(&g_alice, &g_comp, 1765800000u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"first", 5u, &p);
    build_dm_pkt(&g_alice, &g_comp, 1765800001u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"other", 5u, &q);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765800000u, 2u), 1u, "m23_first");
    for (u32 i = 0u; i < 100u; i++) {
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765800010u + i, 2u), 0u, "m23_replay_skipped");
    }
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_DM].live_count, 1u, "m23_one_record");
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &q, 1765800200u, 2u), 2u, "m23_other_same_size_kept");
    SpoolFlashOps ops = mf_ops();
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u,
                                   0x2300u, 2u), 1u, "m23_remount");
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765800300u, 2u), 0u, "m23_replay_after_reboot");
    t_pass("M23_replay_does_not_fill_archive");
}

/* M24: a record cut off by a power loss must not damage the ones written after it. */
static void test_m24_write_after_torn_record(void) {
    CHECK_EQ(mount_fresh_spooler(0x2400u, 1u), 1u, "m24_mount");
    Packet p;
    build_dm_pkt(&g_alice, &g_comp, 1765900000u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"rec-0", 5u, &p);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765900000u, 2u), 1u, "m24_rec0");
    build_dm_pkt(&g_alice, &g_comp, 1765900001u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"torn!", 5u, &p);
    g_mflash.fail_write_countdown = 3u;     /* header and payload written, magic lost */
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765900001u, 2u), 0u, "m24_torn");
    SpoolFlashOps ops = mf_ops();
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u,
                                   0x2400u, 2u), 1u, "m24_power_back");
    for (u32 i = 0u; i < 5u; i++) {
        u8 txt[5] = { 'n', 'e', 'w', '-', (u8)('0' + i) };
        build_dm_pkt(&g_alice, &g_comp, 1765900010u + i, MC_TXT_TYPE_PLAIN, 0u, txt, 5u, &p);
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &p, 1765900010u + i, 2u), 2u + i, "m24_new");
    }
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u,
                                   0x2400u, 3u), 1u, "m24_remount");
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_DM].live_count, 6u, "m24_all_good_records_live");
    CHECK_EQ(g_spool_server.next_seq, 7u, "m24_next_seq");
    t_pass("M24_write_after_torn_record");
}

/* Evictions must still be reported as a gap after the repeater was rebooted. */
static void test_low_gap_survives_reboot(void) {
    CHECK_EQ(mount_fresh_spooler(0x2700u, 1u), 1u, "gap_mount");
    Packet p;
    SpoolFlashOps ops = mf_ops();
    u32 n = 0u;
    for (; n < 5u; n++) {
        build_dm_pkt(&g_alice, &g_comp, 1766000000u + n, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"gap", 3u, &p);
        CHECK(mc_spool_archive_pkt(&g_spool_server, &p, 1766000000u + n, 2u) != 0u, "gap_few");
    }
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u, 0x2700u, 2u), 1u, "gap_re1");
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq, 0u, "gap_none_before_wrap");
    while (g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq == 0u && n < 4000u) {
        build_dm_pkt(&g_alice, &g_comp, 1766000000u + n, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"gap", 3u, &p);
        CHECK(mc_spool_archive_pkt(&g_spool_server, &p, 1766000000u + n, 2u) != 0u, "gap_fill");
        n++;
    }
    u32 evicted = g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq;
    CHECK(evicted != 0u, "gap_evicted");
    CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u, 0x2700u, 3u), 1u, "gap_re2");
    CHECK_EQ(g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq, evicted, "gap_kept_after_reboot");
    /* Power lost after the next sector was erased and before its first record was written */
    {
        const SpoolZone *z = &g_spool_server.zones[SPOOL_ZONE_DM];
        u32 nxt = z->wr_sector + 1u;
        CHECK(nxt + 1u < z->sector_count, "gap_erase_inside_zone");
        CHECK_EQ(ops.erase_sector(ops.ctx, z->base_addr + nxt * 4096u), 1u, "gap_erase_next");
        CHECK_EQ(mc_spool_server_mount(&g_spool_server, &ops, MOCK_FLASH_BASE, MOCK_FLASH_SIZE, 30u, 0x2700u, 4u), 1u, "gap_re3");
        CHECK(g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq > evicted, "gap_seen_behind_erased_sector");
    }
    t_pass("LOW_gap_survives_reboot");
}

/* M25: a stranger cannot walk through all key bytes to list everybody's messages. */
static void test_m25_public_clients_limited(void) {
    static NodeState st;
    CHECK_EQ(mount_fresh_spooler(0x2500u, 1u), 1u, "m25_mount");
    memset(g_spool_server.acl, 0, sizeof(g_spool_server.acl));
    g_spool_server.public_mode = 1u;
    u32 served = 0u, first_ok = 0u;
    Packet tx, rep, ack;
    for (u32 i = 0u; i < 40u; i++) {
        make_node(&st, (u8)(0x90u + i), MC_ADV_TYPE_CHAT);
        reset_companion_state();
        mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, (u16)(0x2500u + i));
        g_spooler.uptime_ms = 9000000u + i * 1000u;
        CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &st, g_spooler.uptime_ms, &tx), 1u, "m25_req");
        u32 ok = mc_repeater_rx_admin_pkt(&g_spooler, &tx, &rep, &ack);
        served += ok;
        if (i == 0u) first_ok = ok;
    }
    CHECK_EQ(first_ok, 1u, "m25_first_client_served");
    CHECK_EQ(served, 16u, "m25_sixteen_new_clients_per_window");
    /* One of the sixteen comes back after its session has ended */
    memset(g_spool_server.sessions, 0, sizeof(g_spool_server.sessions));
    {
        static NodeState again;
        Packet tx2;
        make_node(&again, 0x93u, MC_ADV_TYPE_CHAT);
        reset_companion_state();
        mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x2601u);
        g_spooler.uptime_ms += 1000u;
        CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &again, g_spooler.uptime_ms, &tx2), 1u, "m25_again_req");
        CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx2, &rep, &ack), 1u, "m25_returning_client_served");
    }
    /* After the window the door opens again */
    g_spooler.uptime_ms = 9000000u + 600000u;
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx, &rep, &ack), 1u, "m25_next_window");
    /* A client in the ACL is never limited */
    g_spool_server.public_new_cnt = 1000u;
    g_spool_server.public_new_since_ms = g_spooler.uptime_ms;
    mc_spool_acl_add(&g_spool_server, g_comp.pub_key);
    reset_companion_state();
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x25FFu);
    g_spooler.uptime_ms += 1000u;
    CHECK_EQ(mc_mcsp_client_poll_tx(&g_mcsp_client, &g_comp, g_spooler.uptime_ms, &tx), 1u, "m25_acl_req");
    CHECK_EQ(mc_repeater_rx_admin_pkt(&g_spooler, &tx, &rep, &ack), 1u, "m25_acl_client_served");
    t_pass("M25_public_clients_limited");
}

/* ============================================================================
 * T16: Full-Day Simulation (100 Msgs, 98 Live, 2 Missed -> 5 Pages, 0 Cascade!)
 * ============================================================================ */
static void test_t16_fullday_index_fetch_no_cascade(void) {
    CHECK_EQ(mount_fresh_spooler(0x1600u, 1u), 1u, "t16_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    u8 pop_buf[COMP_MAX_FRAME_SIZE];
    u8 push_f[32];
    Packet ack;
    u8 ch_hash = g_comp_channels[0].hash;

    /* 100 messages over the day: 90 GRP_TXT + 10 DM (typical ~40B text).
     * Companion receives 98 live and drains them to phone; misses ONLY #42 (GRP) and #87 (DM). */
    for (u32 i = 1u; i <= 100u; i++) {
        Packet pkt;
        u8 txt[44];
        for (u32 k = 0u; k < 36u; k++) txt[k] = (u8)('a' + ((k + i) & 15u));
        u32 d_ones = 0u, d_tens_all = mc_udivmod32(i, 10u, &d_ones);
        u32 d_tens = 0u, d_hunds = mc_udivmod32(d_tens_all, 10u, &d_tens);
        txt[0] = 'M';
        txt[1] = (u8)('0' + d_hunds);
        txt[2] = (u8)('0' + d_tens);
        txt[3] = (u8)('0' + d_ones);
        txt[4] = ':';
        txt[5] = ' ';
        u32 is_dm = (i == 87u || d_ones == 0u) ? 1u : 0u;
        if (is_dm) {
            build_dm_pkt(&g_alice, &g_comp, 1770100000u + i, MC_TXT_TYPE_PLAIN, 0u, txt, 36u, &pkt);
        } else {
            build_grp_pkt(0u, 1770100000u + i, txt, 36u, &pkt);
        }
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &pkt, 1770100000u + i, 2u), i, "t16_arch");
        if (i != 42u && i != 87u) {
            CHECK(mc_companion_rx_packet(&g_comp, &pkt, push_f, &ack) > 0u, "t16_live_rx");
            CHECK(mc_companion_pop_msg(pop_buf) > 0u, "t16_live_pop");
        }
    }
    CHECK_EQ(g_msgq_count, 0u, "t16_q_empty_before_catchup");
    CHECK_EQ(g_mcsp_client.live_pkt_cnt, 98u, "t16_live_ring_98");

    /* Evening catch-up: must scan 4 INDEX pages (25 each) + 1 batched FETCH_LIST for [#42, #87] = 5 pages! */
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key,
                                 (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP),
                                 0u, &ch_hash, 1u, 0x1601u);
    CHECK_EQ(g_mcsp_client.use_index, 1u, "t16_starts_in_index_mode");

    u8 rqp[128], rsp[MCSP_PLAIN_MAX];
    u32 pages = 0u, idx_pages = 0u, fetch_pages = 0u;
    for (u32 step = 0u; step < 12u && g_mcsp_client.active; step++) {
        u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x1610u + step,
                                                mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
        CHECK(rql > 0u, "t16_build_req");
        if (rqp[6] & MCSP_FLAG_INDEX_ONLY) idx_pages++;
        if (rqp[6] & MCSP_FLAG_FETCH_LIST) fetch_pages++;
        u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql,
                                            1770100500u, 2u, 10000u + step * 1000u, rsp, sizeof(rsp));
        CHECK(rsl >= 22u, "t16_srv_resp");
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, rsp, rsl, 10000u + step * 1000u);
        pages++;
    }
    CHECK_EQ(g_mcsp_client.active, 0u, "t16_session_done");
    CHECK_EQ(idx_pages, 4u, "t16_4_index_pages");
    CHECK_EQ(fetch_pages, 1u, "t16_1_batched_fetch_page");
    CHECK_EQ(pages, 5u, "t16_total_5_pages_not_50");
    CHECK_EQ(g_msgq_count, 2u, "t16_only_2_missed_in_msgq");
    CHECK_EQ(g_mcsp_client.stat_rx_items, 2u, "t16_stat_rx_2");
    CHECK_EQ(g_spool_server.stat_served, 2u, "t16_srv_served_only_2");

    /* Drain the 2 missed messages -> cursor_flash commits to 100! */
    CHECK(mc_companion_pop_msg(pop_buf) > 0u, "t16_pop_42");
    CHECK(mc_companion_pop_msg(pop_buf) > 0u, "t16_pop_87");
    CHECK_EQ(g_msgq_count, 0u, "t16_q_drained");
    McspCursorSlot *cs = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key,
                                                   0x1600u, (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP), 0u, 0u);
    CHECK(cs != NULL && cs->cursor_ram == 100u && cs->cursor_flash == 100u, "t16_cursor_committed_100");
    t_pass("T16_fullday_100msgs_2missed_5pages_no_cascade");
}

/* ============================================================================
 * T17: Long (>148B) DM FRAG_DATA + RESUME_FRAG inside FETCH_LIST
 * ============================================================================ */
static void test_t17_fetch_list_with_long_dm_frag(void) {
    CHECK_EQ(mount_fresh_spooler(0x1700u, 1u), 1u, "t17_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    u8 pop_buf[COMP_MAX_FRAME_SIZE], push_f[32];
    Packet ack;
    u8 long_txt[144];
    for (u32 i = 0u; i < 140u; i++) long_txt[i] = (u8)('A' + (i & 15u));

    /* 12 DMs: #1..#12; client misses #5 (164B long DM!) and #10 (short DM) */
    for (u32 i = 1u; i <= 12u; i++) {
        Packet dm;
        if (i == 5u) {
            build_dm_pkt(&g_alice, &g_comp, 1770200000u + i, MC_TXT_TYPE_PLAIN, 0u, long_txt, 140u, &dm);
            CHECK_EQ(dm.payload_len, 164u, "t17_long_164");
        } else {
            u32 r = 0u, t = mc_udivmod32(i, 10u, &r);
            u8 msg[8] = { 's','h','r','t',(u8)('0' + t),(u8)('0' + r), 0, 0 };
            build_dm_pkt(&g_alice, &g_comp, 1770200000u + i, MC_TXT_TYPE_PLAIN, 0u, msg, 6u, &dm);
        }
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm, 1770200000u + i, 2u), i, "t17_arch");
        if (i != 5u && i != 10u) {
            CHECK(mc_companion_rx_packet(&g_comp, &dm, push_f, &ack) > 0u, "t17_live");
            CHECK(mc_companion_pop_msg(pop_buf) > 0u, "t17_pop");
        }
    }

    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x1701u);
    u8 rqp[128], rsp[MCSP_PLAIN_MAX];
    u32 saw_frag = 0u, saw_resume = 0u;
    for (u32 step = 0u; step < 8u && g_mcsp_client.active; step++) {
        u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x1710u + step,
                                                mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
        if (rqp[6] & MCSP_FLAG_RESUME_FRAG) saw_resume++;
        u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql,
                                            1770200100u, 2u, 20000u + step * 1000u, rsp, sizeof(rsp));
        if ((rsp[6] & MCSP_STATUS_TYPE_MASK) == MCSP_STATUS_FRAG_DATA) saw_frag++;
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, rsp, rsl, 20000u + step * 1000u);
    }
    CHECK_EQ(g_mcsp_client.active, 0u, "t17_done");
    CHECK_EQ(saw_frag, 2u, "t17_2_frags");
    CHECK_EQ(saw_resume, 1u, "t17_1_resume");
    CHECK_EQ(g_msgq_count, 2u, "t17_both_5_and_10_delivered");
    McspCursorSlot *cs = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key, 0x1700u, MCSP_FLAG_ZONE_DM, 0u, 0u);
    CHECK(cs != NULL && cs->cursor_ram == 12u, "t17_cursor_12");
    t_pass("T17_fetch_list_long_dm_frag_and_resume");
}

/* ============================================================================
 * T18: v2.1 Backward-Compat Fallback on BAD_REQ & Offline Adaptive Switch
 * ============================================================================ */
static void test_t18_compat_fallback_and_adaptive_switch(void) {
    /* Part A: Simulated old v2.1 Spooler returns BAD_REQ to INDEX_ONLY -> client falls back cleanly */
    CHECK_EQ(mount_fresh_spooler(0x1800u, 1u), 1u, "t18_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    u8 pop_buf[COMP_MAX_FRAME_SIZE], push_f[32];
    Packet ack;
    for (u32 i = 1u; i <= 4u; i++) {
        u8 msg[6] = { 'o','l','d',(u8)('0' + i), 0, 0 };
        Packet dm;
        build_dm_pkt(&g_alice, &g_comp, 1770300000u + i, MC_TXT_TYPE_PLAIN, 0u, msg, 4u, &dm);
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm, 1770300000u + i, 2u), i, "t18_arch");
        if (i == 1u) {
            CHECK(mc_companion_rx_packet(&g_comp, &dm, push_f, &ack) > 0u, "t18_live1");
            CHECK(mc_companion_pop_msg(pop_buf) > 0u, "t18_pop1");
        }
    }

    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x1801u);
    u8 rqp[128], rsp[MCSP_PLAIN_MAX];
    u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x1810u, mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
    CHECK((rqp[6] & MCSP_FLAG_INDEX_ONLY) != 0u, "t18_req1_is_index");

    /* Simulate legacy v2.1 server rejecting 0x08 flag with MCSP_STATUS_BAD_REQ */
    memset(rsp, 0, 22u);
    mc_wr_le32(rsp + 0u, 0x1810u);
    rsp[4] = RESP_MCSP_PAGE; rsp[5] = MCSP_PROTO_VER; rsp[6] = MCSP_STATUS_BAD_REQ;
    mc_wr_le16(rsp + 8u, 0x1801u); mc_wr_le16(rsp + 10u, 1u);
    mc_wr_le32(rsp + 12u, 0x1800u);
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, rsp, 22u, 30000u);
    CHECK_EQ(g_mcsp_client.active, 1u, "t18_still_active_after_fallback");
    CHECK_EQ(g_mcsp_client.use_index, 0u, "t18_switched_to_v21_data");
    CHECK_EQ(g_mcsp_client.idx_fallback_done, 1u, "t18_fallback_flag_set");

    /* Subsequent pages succeed via classic v2.1 OK_DATA */
    for (u32 step = 0u; step < 4u && g_mcsp_client.active; step++) {
        rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x1820u + step, mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
        CHECK_EQ((rqp[6] & MCSP_FLAG_INDEX_ONLY), 0u, "t18_req_plain_v21");
        u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql,
                                            1770300100u, 2u, 31000u + step * 1000u, rsp, sizeof(rsp));
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, rsp, rsl, 31000u + step * 1000u);
    }
    CHECK_EQ(g_mcsp_client.active, 0u, "t18_v21_fallback_done");
    CHECK_EQ(g_msgq_count, 3u, "t18_3_missed_delivered");

    /* Part B: Adaptive switch when 1st full index page has >=90% misses (offline burst) */
    CHECK_EQ(mount_fresh_spooler(0x1850u, 1u), 1u, "t18b_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");
    /* Put 1 unrelated live hash so client starts in INDEX mode, then miss 25/25 new DMs */
    u8 dummy_h[8] = { 1,2,3,4,5,6,7,8 };
    mc_mcsp_client_note_delivered_pkt(&g_mcsp_client, dummy_h, 0u);
    for (u32 i = 1u; i <= 25u; i++) {
        u32 r = 0u, t = mc_udivmod32(i, 10u, &r);
        u8 msg[8] = { 'o','f','f',(u8)('0' + t),(u8)('0' + r), 0, 0, 0 };
        Packet dm;
        build_dm_pkt(&g_alice, &g_comp, 1770350000u + i, MC_TXT_TYPE_PLAIN, 0u, msg, 5u, &dm);
        CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &dm, 1770350000u + i, 2u), i, "t18b_arch");
    }
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x1851u);
    rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x1860u, mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
    CHECK((rqp[6] & MCSP_FLAG_INDEX_ONLY) != 0u, "t18b_starts_index");
    u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql, 1770350100u, 2u, 40000u, rsp, sizeof(rsp));
    CHECK_EQ(rsp[6] & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_INDEX_DATA, "t18b_idx_resp");
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, rsp, rsl, 40000u);
    /* >=90% misses -> automatically switched to direct OK_DATA! */
    CHECK_EQ(g_mcsp_client.use_index, 0u, "t18b_auto_switched_to_data");
    for (u32 step = 0u; step < 12u && g_mcsp_client.active; step++) {
        rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x1870u + step, mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
        rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql, 1770350100u, 2u, 41000u + step, rsp, sizeof(rsp));
        mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, rsp, rsl, 41000u + step);
    }
    CHECK_EQ(g_mcsp_client.active, 0u, "t18b_done");
    CHECK_EQ(g_msgq_count, 25u, "t18b_all_25_delivered");
    t_pass("T18_v21_compat_fallback_and_adaptive_switch");
}

/* ============================================================================
 * T19: FETCH_LIST Security (No Foreign DM Leak), Eviction Gap & Drop Safety
 * ============================================================================ */
static void test_t19_fetch_security_gap_and_drop_safety(void) {
    CHECK_EQ(mount_fresh_spooler(0x1900u, 1u), 1u, "t19_mount");
    reset_companion_state();
    add_contact(&g_alice, "Alice");

    /* Seq 1: Bob's secret DM; Seq 2: Comp's DM; Seq 3: Bob's secret DM */
    Packet bob1, comp2, bob3;
    build_dm_pkt(&g_alice, &g_bob,  1770400001u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"bob_secret1", 11u, &bob1);
    build_dm_pkt(&g_alice, &g_comp, 1770400002u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"for_comp_2",  10u, &comp2);
    build_dm_pkt(&g_alice, &g_bob,  1770400003u, MC_TXT_TYPE_PLAIN, 0u, (const u8 *)"bob_secret3", 11u, &bob3);
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &bob1,  1770400001u, 2u), 1u, "t19_a1");
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &comp2, 1770400002u, 2u), 2u, "t19_a2");
    CHECK_EQ(mc_spool_archive_pkt(&g_spool_server, &bob3,  1770400003u, 2u), 3u, "t19_a3");

    /* Comp tries to FETCH_LIST [1, 2, 3]: server MUST only return seq 2, skipping Bob's 1 and 3! */
    McspReqPage rq;
    memset(&rq, 0, sizeof(rq));
    rq.req_tag = 0x1901u; rq.op = REQ_TYPE_MCSP_PAGE; rq.ver = MCSP_PROTO_VER;
    rq.flags = MCSP_FLAG_ZONE_DM | MCSP_FLAG_FETCH_LIST;
    rq.max_items = 6u; rq.sess_id = 0x19u; rq.page_seq = 1u;
    rq.epoch_id = 0x1900u; rq.after_seq = 0u;
    rq.fetch_cnt = 3u;
    rq.fetch_seqs[0] = 1u; rq.fetch_seqs[1] = 2u; rq.fetch_seqs[2] = 3u;
    u8 rqp[128], rsp[MCSP_PLAIN_MAX];
    u32 rql = mc_mcsp_encode_req(&rq, rqp, sizeof(rqp));
    u32 rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql,
                                        1770400100u, 2u, 50000u, rsp, sizeof(rsp));
    McspRespHdr rh;
    CHECK_EQ(mc_mcsp_decode_resp_hdr(rsp, rsl, &rh), 1u, "t19_sec_dec");
    CHECK_EQ(rh.status & MCSP_STATUS_TYPE_MASK, MCSP_STATUS_OK_DATA, "t19_sec_ok");
    CHECK_EQ(rh.item_cnt, 1u, "t19_sec_only_1_item");
    CHECK_EQ(mc_rd_le32(rsp + 22u), 2u, "t19_sec_item_is_seq2_only");
    CHECK_EQ(rh.scan_end_seq, 3u, "t19_sec_scanned_past_3");

    /* Simulated eviction between INDEX and FETCH -> sets HISTORY_GAP & returns EMPTY without stalling */
    g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq = 1u;
    rq.req_tag = 0x1902u; rq.page_seq = 2u;
    rq.fetch_cnt = 1u; rq.fetch_seqs[0] = 1u;
    rql = mc_mcsp_encode_req(&rq, rqp, sizeof(rqp));
    rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql,
                                    1770400100u, 2u, 51000u, rsp, sizeof(rsp));
    CHECK_EQ(rsp[6], (u8)(MCSP_STATUS_EMPTY | MCSP_STATUS_HISTORY_GAP), "t19_evicted_gap_empty");

    /* Mid-fetch drop safety: cursor_ram MUST stay before unfetched miss #2! */
    g_spool_server.zones[SPOOL_ZONE_DM].max_evicted_seq = 0u;
    u8 dummy_h[8] = { 9,9,9,9,9,9,9,9 };
    mc_mcsp_client_note_delivered_pkt(&g_mcsp_client, dummy_h, 0u);
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key, MCSP_FLAG_ZONE_DM, 0u, NULL, 0u, 0x1905u);
    rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x1910u, mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
    rsl = mc_spool_handle_req_plain(&g_spool_server, g_comp.pub_key, rqp, rql, 1770400100u, 2u, 52000u, rsp, sizeof(rsp));
    mc_mcsp_client_handle_resp(&g_mcsp_client, &g_comp, g_spooler.pub_key, rsp, rsl, 52000u);
    /* Index spotted missing seq 2 and queued FETCH_LIST; simulate RF drop BEFORE fetch completes! */
    CHECK_EQ(g_mcsp_client.in_fetch, 1u, "t19_in_fetch_pending");
    McspCursorSlot *cs = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key, 0x1900u, MCSP_FLAG_ZONE_DM, 0u, 0u);
    CHECK(cs != NULL && cs->cursor_ram < 2u, "t19_cursor_held_before_unfetched_2");
    t_pass("T19_fetch_security_eviction_gap_and_drop_safety");
}

/* ============================================================================
 * T20: Companion Flash Cursor Persistence Across Reboot (KV Save / Load)
 * ============================================================================ */
static void test_t20_companion_cursor_flash_persistence(void) {
    CHECK_EQ(mount_fresh_spooler(0x2000u, 1u), 1u, "t20_mount");
    reset_companion_state();

    McspCursorSlot *c = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key,
                                                  0x2000u, (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP), 0u, 1u);
    CHECK(c != NULL, "t20_alloc_cur");
    c->cursor_ram   = 100u;
    c->cursor_flash = 100u;
    c->cursor_saved = 0u;
    CHECK_EQ(mc_mcsp_client_has_unsaved_cursor(), 1u, "t20_unsaved_true");

    u8 kv_buf[512];
    u32 kv_pos = 0u;
    mc_mcsp_client_prefs_save_kv(kv_buf, sizeof(kv_buf), &kv_pos);
    CHECK(kv_pos > 70u && kv_pos < sizeof(kv_buf), "t20_kv_written");
    kv_buf[kv_pos] = 0u;
    mc_mcsp_client_prefs_committed();
    CHECK_EQ(mc_mcsp_client_has_unsaved_cursor(), 0u, "t20_unsaved_cleared");

    /* Simulate full Companion reboot (zero RAM) and reload prefs KV line */
    mc_mcsp_client_init(&g_mcsp_client);
    u8 *p = kv_buf;
    while (*p) {
        u8 *e = p;
        while (*e && *e != '\n') e++;
        u8 *next = *e ? (e + 1u) : e;
        *e = 0u;
        mc_mcsp_client_prefs_load_kv(p);
        p = next;
    }

    McspCursorSlot *r = mc_mcsp_client_get_cursor(&g_mcsp_client, g_spooler.pub_key,
                                                  0x2000u, (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP), 0u, 0u);
    CHECK(r != NULL, "t20_reloaded_slot");
    CHECK_EQ(r->cursor_ram, 100u, "t20_reloaded_ram_100");
    CHECK_EQ(r->cursor_flash, 100u, "t20_reloaded_fl_100");
    CHECK_EQ(r->cursor_saved, 100u, "t20_reloaded_saved_100");
    CHECK_EQ(mc_mcsp_client_has_unsaved_cursor(), 0u, "t20_reloaded_clean");

    /* Next catchup session starts at after_seq=100 (NOT 0!) */
    mc_mcsp_client_start_session(&g_mcsp_client, g_spooler.pub_key,
                                 (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP), 0u, NULL, 0u, 0x2001u);
    u8 rqp[128];
    u32 rql = mc_mcsp_client_build_next_req(&g_mcsp_client, 0x2010u, mc_companion_msgq_free_slots(), 0u, rqp, sizeof(rqp));
    CHECK(rql >= 24u, "t20_req_ok");
    CHECK_EQ(mc_rd_le32(rqp + 12u), 0x2000u, "t20_req_epoch_preserved");
    CHECK_EQ(mc_rd_le32(rqp + 16u), 100u, "t20_req_after_seq_100");
    t_pass("T20_companion_cursor_flash_persistence");
}

int test_main(void) {
    t_puts("=== MCSP v2.2 Spooler Acceptance Suite (T01..T20) ===\n");
    make_node(&g_alice,   0x11u, MC_ADV_TYPE_CHAT);
    make_node(&g_bob,     0x44u, MC_ADV_TYPE_CHAT);
    make_node(&g_spooler, 0x77u, MC_ADV_TYPE_REPEATER);
    mc_timesync_note_set(&g_spooler, TIME_CLOCK_TRUSTED);
    make_node(&g_comp,    0xA5u, MC_ADV_TYPE_CHAT);

    test_t01_codec_and_vectors();
    test_t02_long_dm_fragmentation();
    test_t03_retry_snapshot_and_late_resp();
    test_t04_two_zone_history_gap_and_hole();
    test_t05_33rd_dm_and_live_priority();
    test_t06_power_fail_and_cursor_commit();
    test_t07_deferred_acl_and_ttl();
    test_t08_ingest_isolation_and_dm_repeat();
    test_t09_cli_partition_guard_and_airtime();
    test_t10_public_anon_and_acl_mode();
    test_t11_multihop_standard_repeaters();
    test_t12_prefs_persistence();
    test_t13_b1_ttl_boot_gen_and_clock_anchor();
    test_t14_mcep_features_and_ui_getters();
    test_t15_fast_index_cold_scan_and_6item_page();
    test_t16_catchup_never_stalls();
    test_m23_replay_does_not_fill_archive();
    test_m24_write_after_torn_record();
    test_m25_public_clients_limited();
    test_low_gap_survives_reboot();
    test_t16_fullday_index_fetch_no_cascade();
    test_t17_fetch_list_with_long_dm_frag();
    test_t18_compat_fallback_and_adaptive_switch();
    test_t19_fetch_security_gap_and_drop_safety();
    test_t20_companion_cursor_flash_persistence();

    t_puts("=== ALL MCSP v2.2 SPOOLER TESTS PASSED ===\n");
    return 0;
}
