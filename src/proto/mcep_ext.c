/* ============================================================================
 * MeshCore Shared Freestanding C — MCEP v4 Extension Protocol & Core Guards
 * Replaces arch/{arm,rv32,xtensa}/proto/mcrs_ext.S
 * ============================================================================ */

#include "mc_types.h"
#include "mc_core.h"
#include "mc_board.h"
#include "mc_alerts.h"
#include "mc_spooler.h"

extern u32 mc_mcsp_proxy_handle_mcep(McspProxy *p, NodeState *node,
                                     const u8 *in, u32 in_len, u8 *out, u32 out_cap) __attribute__((weak));
extern McspProxy g_mcsp_proxy __attribute__((weak));
extern u32 mc_companion_handle_frame(NodeState *, const u8 *, u32, u8 *, u32) __attribute__((weak));
extern u32 mc_ack_table_match_ex(void *, u32, u32 *, u8 *) __attribute__((weak));

#define MCEP_ERR_UNSUPPORTED    1u
#define MCEP_ERR_NOT_FOUND      2u
#define MCEP_ERR_ILLEGAL_ARG    6u
#define ACL_MAX_SLOTS           32u
#define ACL_MAX_PER_PAGE        21u
#define DUTY_MIN_CREDIT_MS      100u

/* Weak links to optional companion modules */
#if !defined(ROLE_REPEATER)
__attribute__((weak)) extern u32    g_comp_contact_cnt;
__attribute__((weak)) extern u8     g_comp_contacts[];
__attribute__((weak)) extern Packet g_comp_tx_pkt;
__attribute__((weak)) extern McCompTxQueue g_comp_txq;
__attribute__((weak)) void mc_companion_apply_flood_scope(Packet *pkt);
#endif
__attribute__((weak)) void mc_stats_note_err_event(void);
__attribute__((weak)) void mc_packet_hash(const Packet *pkt, u8 *out8);
__attribute__((weak)) u32  mc_seen_check_add(SeenTable *tbl, const u8 *hash8);
__attribute__((weak)) u32  mc_spool_mcep_server_active(void);
__attribute__((weak)) u32  mc_spool_mcep_client_ready(void);
#if MC_HAS_DISPLAY
__attribute__((weak)) u32  mc_ui_handle_screen_bin(const NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
#endif

/* ============================================================================
 * 1. 32-Slot Expected ACK Table (8 primary + 24 overflow)
 * ============================================================================ */

typedef struct {
    u32 ack;
    u32 sent_ms;
    u8  prefix6[6];
    u8  used;
    u8  _pad;
} AckEntrySmall;

typedef struct {
    u32 primary_head;
    u32 extra_head;
    AckEntrySmall entries[COMP_ACK_SLOTS];
} AckTableSmall;

_Static_assert(sizeof(AckTableSmall) == 520, "AckTableSmall must be 520 bytes");
AckTableSmall g_mcep_ack_table;

void mc_ack_table_init(void *tbl_ptr) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcep_ack_table;
    memset(t, 0, sizeof(*t));
}

void mc_ack_table_add(void *tbl_ptr, u32 ack, u32 now_ms, const u8 *peer_prefix6) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcep_ack_table;
    u32 pidx = t->primary_head & (ACK_PRIMARY_SLOTS - 1u);
    AckEntrySmall *slot = &t->entries[pidx];

    if (slot->used) {
        u32 oidx = t->extra_head;
        if (oidx >= ACK_OVERFLOW_SLOTS) oidx = 0;
        t->entries[ACK_PRIMARY_SLOTS + oidx] = *slot;
        oidx++;
        if (oidx >= ACK_OVERFLOW_SLOTS) oidx = 0;
        t->extra_head = oidx;
    }

    slot->ack = ack;
    slot->sent_ms = now_ms;
    memset(slot->prefix6, 0, 6);
    if (peer_prefix6) memcpy(slot->prefix6, peer_prefix6, 6);
    slot->used = 1;
    slot->_pad = 0;
    t->primary_head = (pidx + 1u) & (ACK_PRIMARY_SLOTS - 1u);
}

u32 mc_ack_table_touch(void *tbl_ptr, u32 ack, u32 now_ms) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcep_ack_table;
    if (ack == 0u) return 0u;
    for (u32 i = 0; i < COMP_ACK_SLOTS; i++) {
        AckEntrySmall *e = &t->entries[i];
        if (e->used && e->ack == ack) {
            e->sent_ms = now_ms;
            return 1u;
        }
    }
    return 0u;
}

u32 mc_ack_table_match(void *tbl_ptr, u32 ack, u32 *out_ms, u8 *out_pfx6) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcep_ack_table;
    if (ack == 0u) return 0u;
    for (u32 i = 0; i < COMP_ACK_SLOTS; i++) {
        AckEntrySmall *e = &t->entries[i];
        if (e->used && e->ack == ack) {
            if (out_ms) *out_ms = e->sent_ms;
            if (out_pfx6) memcpy(out_pfx6, e->prefix6, 6u);
            e->ack = 0u;
            e->used = 0u;
            return 1u;
        }
    }
    return 0u;
}

u32 mc_ack_table_match_ex(void *tbl_ptr, u32 ack, u32 *out_ms, u8 *out_pfx6) {
    return mc_ack_table_match(tbl_ptr, ack, out_ms, out_pfx6);
}

/* ============================================================================
 * 2. Peer-Data Offline Queue & ACL Table
 * ============================================================================ */

typedef struct {
    u32 len;
    u8  frame[COMP_MAX_FRAME_SIZE];
} PdqSlot;

static u32     g_pdq_head;
static u32     g_pdq_count;
static PdqSlot g_pdq_slots[PDQ_SLOTS];

void mc_mcep_queue_reset(void) {
    g_pdq_head = 0;
    g_pdq_count = 0;
}

static u32 pdq_enqueue(const u8 *frame, u32 len) {
    if (!frame || len == 0 || len > COMP_MAX_FRAME_SIZE) return 0;
    if (g_pdq_count >= PDQ_SLOTS) {
        g_pdq_head = (g_pdq_head + 1u) & (PDQ_SLOTS - 1u);
        g_pdq_count = PDQ_SLOTS - 1u;
    }
    u32 tail = (g_pdq_head + g_pdq_count) & (PDQ_SLOTS - 1u);
    g_pdq_slots[tail].len = len;
    memcpy(g_pdq_slots[tail].frame, frame, len);
    g_pdq_count++;
    return 1;
}

u32 mc_mcep_push_peer_data(const u8 *frame, u32 len) {
    return pdq_enqueue(frame, len);
}

u32 mc_mcep_queue_peer_data(const u8 *frame, u32 len) {
    return pdq_enqueue(frame, len);
}

typedef struct {
    u8 pub6[6];
    u8 perm;
    u8 _pad;
} McepAclEntry;

u32 g_mcep_acl_count;
static McepAclEntry g_mcep_acl_entries[ACL_MAX_SLOTS];

void mc_acl_clear(void) {
    g_mcep_acl_count = 0u;
}

u32 mc_acl_add(const u8 *pub6, u8 perm) {
    if (!pub6 || g_mcep_acl_count >= ACL_MAX_SLOTS) return 0u;
    McepAclEntry *e = &g_mcep_acl_entries[g_mcep_acl_count++];
    memcpy(e->pub6, pub6, 6u);
    e->perm = perm;
    e->_pad = 0u;
    return 1u;
}

/* Exported last encrypted datagram buffer */
u32 g_mcep_last_dgram_len;
u8  g_mcep_last_dgram[192];
#define LAST_DGRAM_BUF g_mcep_last_dgram
#define LAST_DGRAM_LEN g_mcep_last_dgram_len

/* ============================================================================
 * 3. MCEP v4 Command Dispatcher (0x70)
 * ============================================================================ */

static const char k_mcep_ver[] = OMMESH_FW_VER;

static u8 mcep_resolve_board(const NodeState *node) {
    const McBoardDesc *bd = mc_board_desc();
    u8 bid = node ? node->board_id : 0u;
    if (bd && (bid == 0u || bid == bd->board_id)) {
        return bd->mcep_board_id;
    }
    static const u8 k_bid_to_mcep[13] = {
        0u,
        MCEP_BOARD_PROMICRO,            /* 1  BOARD_PROMICRO */
        MCEP_BOARD_T_ECHO,              /* 2  BOARD_TECHO */
        MCEP_BOARD_HELTEC_T114,         /* 3  BOARD_T114 */
        MCEP_BOARD_HELTEC_T096,         /* 4  BOARD_T096 */
        MCEP_BOARD_HELTEC_MESH_POCKET,  /* 5  BOARD_MESHPOCKET */
        MCEP_BOARD_XIAO_C6,             /* 6  BOARD_XIAO_C6 */
        MCEP_BOARD_HELTEC_V4,           /* 7  BOARD_HELTEC_V4 */
        MCEP_BOARD_HELTEC_V3,           /* 8  BOARD_HELTEC_V3 */
        MCEP_BOARD_HELTEC_PAPER,        /* 9  BOARD_HELTEC_PAPER */
        MCEP_BOARD_T3S3,                /* 10 BOARD_T3S3 */
        MCEP_BOARD_M5STACK_E22,         /* 11 BOARD_M5STACK_E22 */
        MCEP_BOARD_HELTEC_V4_R8,        /* 12 BOARD_HELTEC_V4_R8 */
    };
    if (bid >= 1u && bid <= 12u) return k_bid_to_mcep[bid];
#if defined(ARCH_RV32)
    return MCEP_BOARD_XIAO_C6;
#elif defined(ARCH_XTENSA)
    return MCEP_BOARD_HELTEC_V4;
#else
    return MCEP_BOARD_PROMICRO;
#endif
}

static u32 mcep_push_feat(u8 *dst, u32 cnt, u32 max_cnt, u8 id, u8 ver) {
    if (cnt >= max_cnt) return cnt;
    dst[cnt * 2u]      = id;
    dst[cnt * 2u + 1u] = ver;
    return cnt + 1u;
}

static u32 mcep_build_features(const NodeState *node, u8 wire_board, u8 wire_role,
                               u8 *dst, u32 max_cnt) {
    const McBoardDesc *bd = mc_board_desc();
    u32 caps;
    if (bd) {
        caps = bd->hw_caps;
    } else {
        /* Fallback for unit tests that do not link a board.S descriptor */
#if defined(ARCH_RV32)
        caps = HW_CAP_LED | HW_CAP_WIFI;
#elif defined(ARCH_XTENSA)
        caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_ADC_MULT;
#else
        caps = HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_ADC_MULT;
        if (wire_board == MCEP_BOARD_T_ECHO || wire_board == MCEP_BOARD_HELTEC_T114) {
            caps |= HW_CAP_GPS;
        }
#endif
        if (wire_board == MCEP_BOARD_HELTEC_V4 || wire_board == MCEP_BOARD_HELTEC_V4_R8 ||
            wire_board == MCEP_BOARD_HELTEC_T096) {
            caps |= HW_CAP_FEM_LNA;
        }
    }

    u32 n = 0u;
    if (caps & HW_CAP_SCREEN)   n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_SCREEN, 1u);
    if (caps & HW_CAP_LED)      n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_LED, 1u);
    if (caps & HW_CAP_WIFI)     n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_WIFI, 1u);
    if (caps & HW_CAP_GPS)      n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_GPS, 1u);
    if (bd ? mc_board_has_fem_lna()
           : ((caps & HW_CAP_FEM_LNA) != 0u &&
              (wire_board != MCEP_BOARD_HELTEC_V4 || mc_heltec_v4_has_kct8103l()))) {
        n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_FEM_LNA, 1u);
    }
    if (caps & HW_CAP_ADC_MULT) n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ADC_MULT, 1u);
    n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_OTA, 1u);
    n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ROLLBACK, 1u);
    n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_TIMESYNC, 1u);
    n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_SENSORS, 1u);
    n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_POWERSAVE, 1u);
    if (wire_role == MCEP_ROLE_COMPANION) {
        n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_PEER_DATA, 1u);
#ifndef ROLE_REPEATER
        n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_TX_QUEUE, 1u);
        {
            u32 (*sc_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_spool_mcep_client_ready);
            u32 sc_ver = sc_fn ? sc_fn() : 0u;
            if (sc_ver != 0u) {
                n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_SPOOLER_CLIENT, (u8)sc_ver);
            }
        }
#endif
#ifdef MC_ALERT_FEATURE
        u8 alert_wb = mc_alert_wire_board();
        if (wire_board == alert_wb) {
            u32 has_piezo = bd ? ((bd->alert_outputs & 0x06u) != 0u) : (u32)MC_ALERT_HAS_PIEZO;
            u32 has_ext   = bd ? ((caps & HW_CAP_ALERT_EXT_LED) != 0u) :
#ifdef MC_ALERT_EXT_LED
                                 1u;
#else
                                 0u;
#endif
            n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ALERTS, 1u);
            if (has_piezo) n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ALERT_PIEZO, 1u);
            if (has_ext)   n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ALERT_EXT_LED, 1u);
            if (has_piezo) {
                n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ALERT_FOCUS, 1u);
                n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ALERT_REMINDER, 1u);
            }
        }
#else
        (void)wire_board;
#endif
    } else {
        (void)wire_board;
#ifndef ROLE_COMPANION
        if (node && ((node->flags & 0x0004u) || node->role == MC_ADV_TYPE_ROOM)) {
            n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ROOM, 1u);
        }
        n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_BLE_OTA, 1u);
        if (caps & HW_CAP_WIFI) {
            n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_WIFI_OTA, 1u);
            n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_MQTT, 1u);
        }
        n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_ACL_PAGES, 1u);
        {
            u32 (*sp_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_spool_mcep_server_active);
            u32 sp_ver = sp_fn ? sp_fn() : 0u;
            if (sp_ver != 0u) {
                n = mcep_push_feat(dst, n, max_cnt, MCEP_FEAT_SPOOLER, (u8)sp_ver);
            }
        }
#endif
    }
    return n;
}

u32 mc_mcep_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    if (!in || !out || out_cap < 2u) return 0;
    if (in_len < 2u) {
        out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_ILLEGAL_ARG;
        return 2;
    }
    if (in[0] != MCEP_OPCODE) {
        out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_UNSUPPORTED;
        return 2;
    }

    u8 sub = in[1];

    /* --- 0x70 0x00 SUB_INFO (MCEP v4: versioned feature list, no legacy u32 caps) --- */
    if (sub == MCEP_SUB_INFO) {
        u32 vlen = (u32)(sizeof(k_mcep_ver) - 1u);
        if (vlen > MCFW_VERSION_MAX) vlen = MCFW_VERSION_MAX;
        u32 base = 10u + vlen + 1u; /* hdr(10) + ver(L) + feat_count(1) */
        if (out_cap < base) {
            return 0;
        }
        u8 wb = mcep_resolve_board(node);
        u8 wr = (node && node->role == MC_ADV_TYPE_CHAT) ? MCEP_ROLE_COMPANION : MCEP_ROLE_REPEATER;
        u32 max_feats = (out_cap - base) >> 1;
        if (max_feats > 64u) max_feats = 64u;
        u32 fcnt = mcep_build_features(node, wb, wr, out + base, max_feats);

        out[0] = MCEP_OPCODE;
        out[1] = MCEP_SUB_INFO;
        out[2] = MCEP_VERSION;
        out[3] = wb;
        out[4] = wr;
#ifndef MCFW_COUNTER
#define MCFW_COUNTER 0u
#endif
        mc_wr_le32(out + 5, (u32)(MCFW_COUNTER));
        out[9] = (u8)vlen;
        memcpy(out + 10, k_mcep_ver, vlen);
        out[10u + vlen] = (u8)fcnt;
        return base + fcnt * 2u;
    }

    /* --- 0x70 0x09/0x0A TX queue status & tracked text admission --- */
#if !defined(ROLE_REPEATER)
    /* The older four-byte mailbox probe also used 0x09. Only the complete
     * eight-byte status request belongs to this extension. */
    if (sub == MCEP_SUB_TX_QUEUE && in_len == 8u && node && node->role == MC_ADV_TYPE_CHAT) {
        McCompTxQueue *txq = (McCompTxQueue *)mc_weak_ptr((void *)&g_comp_txq);
        if (!txq || in[2] != 1u || in[3] != 0u ||
            mc_rd_le32(in + 4u) == 0u) {
            out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_ILLEGAL_ARG; return 2u;
        }
        if (out_cap < 9u) return 0u;
        memcpy(out, in, 8u);
        out[8] = mc_comp_txq_status(txq, mc_rd_le32(in + 4u));
        return 9u;
    }
    if (sub == MCEP_SUB_TX_QUEUE_SEND && node && node->role == MC_ADV_TYPE_CHAT) {
        McCompTxQueue *txq = (McCompTxQueue *)mc_weak_ptr((void *)&g_comp_txq);
        Packet *txp = (Packet *)mc_weak_ptr((void *)&g_comp_tx_pkt);
        u32 (*handle_fn)(NodeState *, const u8 *, u32, u8 *, u32) =
            (u32 (*)(NodeState *, const u8 *, u32, u8 *, u32))
            mc_weak_ptr((void *)mc_companion_handle_frame);
        /* Both CMD_SEND_TXT_MSG and CMD_SEND_CHANNEL_TXT_MSG put txt_type at byte +1 (in[7]). */
        if (!txq || !txp || !handle_fn || in_len < 8u || in_len > MC_COMP_FRAME_IN_MAX ||
            (in[6] != CMD_SEND_CHANNEL_TXT_MSG && in[6] != CMD_SEND_TXT_MSG) || in[7] != 0u) {
            goto queue_bad;
        }
        u32 token = mc_rd_le32(in + 2u);
        if (!token || mc_comp_txq_status(txq, token) != MC_COMP_TX_UNKNOWN) goto queue_bad;
        /* Drain any previously staged frame before staging this tracked send. */
        if ((node->flags & NODE_FLAG_TX_PENDING) != 0u) {
            if (!mc_comp_txq_capture_pending(txq, node, txp)) {
                out[0] = RESP_CODE_ERR; out[1] = ERR_CODE_TABLE_FULL; return 2u;
            }
        }
        u8 frame[COMP_MAX_FRAME_SIZE + 3u], resp[16u];
        u32 len = in_len - 6u;
        frame[0] = COMP_FRAME_IN;
        mc_wr_le16(frame + 1u, (u16)len);
        memcpy(frame + 3u, in + 6u, len);
        /* Do not enqueue if this caller cannot receive a response. */
        if (out_cap < 10u) return 0u;
        u32 n = handle_fn(node, frame, len + 3u, resp, sizeof(resp));
        if (n < 4u) goto queue_bad;
        if ((node->flags & NODE_FLAG_TX_PENDING) != 0u) {
            u32 staged_ack = txq->staged_ack;
            txq->staged_kind = MC_COMP_TX_KIND_TEXT;
            txq->staged_token = token;
            if (!mc_comp_txq_capture_pending(txq, node, txp)) {
                if (staged_ack) {
                    u32 (*match_fn)(void *, u32, u32 *, u8 *) =
                        (u32 (*)(void *, u32, u32 *, u8 *))mc_weak_ptr((void *)mc_ack_table_match_ex);
                    if (match_fn) (void)match_fn(0, staged_ack, 0, 0);
                }
                out[0] = RESP_CODE_ERR; out[1] = ERR_CODE_TABLE_FULL; return 2u;
            }
        }
        if (resp[3] == RESP_CODE_SENT && n == 13u) {
            /* The tracked client starts this ACK budget at actual TX. */
            mc_wr_le32(resp + 9u, mc_radio_est_timeout_ms(&node->radio, txp));
        }
        memcpy(out, resp + 3u, n - 3u);
        return n - 3u;
queue_bad:
        out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_ILLEGAL_ARG; return 2u;
    }
#endif

    /* --- 0x70 0x01 SUB_SEND_PEER_DATA --- */
    if (sub == MCEP_SUB_SEND_PEER_DATA) {
        if (in_len < 15u) {
            out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_ILLEGAL_ARG;
            return 2;
        }
        if (out_cap < 11u) return 0;
        u32 pay_len = in_len - 15u;
        if (pay_len > MCEP_MAX_PEER_DATA_LEN) {
            out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_ILLEGAL_ARG;
            return 2;
        }
        if ((in[13] | in[14]) == 0) {
            out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_ILLEGAL_ARG;
            return 2;
        }
        if (!node) {
            out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_NOT_FOUND;
            return 2;
        }

        const u8 *dst6 = in + 7;
        u8 secret32[32];
        const u8 *contact_slot = NULL;
        u8 out_path_len = 0xFF;
        u32 found = 0;
        const u8 *peer_pub = NULL;

#if !defined(ROLE_REPEATER)
        /* 1. Search companion contacts first */
        u32 *ccnt_p = (u32 *)mc_weak_ptr((void *)&g_comp_contact_cnt);
        u8  *carr_p = (u8 *)mc_weak_ptr((void *)g_comp_contacts);
        if (ccnt_p && carr_p) {
            u32 ccnt = *ccnt_p;
            if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;
            for (u32 i = 0; i < ccnt; i++) {
                const u8 *c = carr_p + i * 152u;
                if (memcmp(c, dst6, 6) == 0) {
                    contact_slot = c;
                    out_path_len = c[66];
                    peer_pub = c;
                    found = mc_ed25519_key_exchange(node->prv_key, c, secret32);
                    break;
                }
            }
        }
#endif
        /* 2. Fallback to node->neighbors */
        if (!found) {
            u32 ncnt = node->neighbor_count;
            if (ncnt > NEIGHBOR_MAX) ncnt = NEIGHBOR_MAX;
            for (u32 i = 0; i < ncnt; i++) {
                const u8 *np = node->neighbors[i].pub_key;
                if (memcmp(np, dst6, 6) == 0) {
                    peer_pub = np;
                    found = mc_ed25519_key_exchange(node->prv_key, np, secret32);
                    break;
                }
            }
        }
        if (!found) {
            out[0] = RESP_CODE_ERR; out[1] = MCEP_ERR_NOT_FOUND;
            return 2;
        }
#if !defined(ROLE_REPEATER)
        McCompTxQueue *txq = (McCompTxQueue *)mc_weak_ptr((void *)&g_comp_txq);
        if (txq && mc_comp_txq_non_ack_full(txq)) {
            void (*err_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_stats_note_err_event);
            if (err_fn) err_fn();
            out[0] = RESP_CODE_ERR; out[1] = ERR_CODE_TABLE_FULL;
            return 2;
        }
#endif

        u8 temp[200];
        u8 digest[32];
        u8 attempt = in[2];
        memcpy(temp + 0, in + 3, 4);
        temp[4] = (u8)((MC_TXT_TYPE_PEER_DATA << 2) | (attempt & 3u));
        temp[5] = in[13];
        temp[6] = in[14];
        temp[7] = (u8)pay_len;
        if (pay_len) memcpy(temp + 8, in + 15, pay_len);

        u32 base_len = 8u + pay_len;
        temp[base_len] = (attempt > 3u) ? attempt : 0u;
        memcpy(temp + base_len + 1u, node->pub_key, MC_PUB_KEY_SIZE);
        mc_sha256(temp, base_len + 1u + MC_PUB_KEY_SIZE, digest);

        u32 enc_src_len = base_len + ((attempt > 3u) ? 1u : 0u);
        LAST_DGRAM_BUF[0] = dst6[0];
        LAST_DGRAM_BUF[1] = node->pub_key[0];
        u32 clen = mc_encrypt_then_mac(secret32, LAST_DGRAM_BUF + 2, temp, enc_src_len);
        LAST_DGRAM_LEN = clen + 2u;

        u32 ack_u32 = mc_rd_le32(digest);
        (void)peer_pub;
        mc_ack_table_add(NULL, ack_u32, node->uptime_ms, dst6);
        u32 timeout_ms = 4000u;

        u8 sent_flag = 1u; /* default FLOOD */
#if !defined(ROLE_REPEATER)
        Packet *txp = (Packet *)mc_weak_ptr((void *)&g_comp_tx_pkt);
        if (txp) {
            memset(txp, 0, 12);
            txp->payload[0] = dst6[0];
            txp->payload[1] = node->pub_key[0];
            u32 clen2 = mc_encrypt_then_mac(secret32, txp->payload + 2, temp, enc_src_len);
            txp->payload_len = (u16)(clen2 + 2u);

            u32 use_direct = 0;
            u32 pbytes = 0;
            if (contact_slot && out_path_len != 0xFF) {
                u32 hmode = (u32)(out_path_len >> 6);
                if (hmode < 3u) {
                    pbytes = (u32)(out_path_len & 0x3Fu) * (hmode + 1u);
                    if (pbytes <= MC_MAX_PATH_SIZE) use_direct = 1;
                }
            }
            if (use_direct) {
                txp->header = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
                txp->path_len = out_path_len;
                if (pbytes) memcpy(txp->path, contact_slot + 68, pbytes);
                sent_flag = 0u;
            } else {
                txp->header = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD);
                txp->path_len = 0;
                void (*scope_fn)(Packet *) =
                    (void (*)(Packet *))mc_weak_ptr((void *)mc_companion_apply_flood_scope);
                if (scope_fn) scope_fn(txp);
                sent_flag = 1u;
            }

            void (*hash_fn)(const Packet *, u8 *) =
                (void (*)(const Packet *, u8 *))mc_weak_ptr((void *)mc_packet_hash);
            u32 (*seen_fn)(SeenTable *, const u8 *) =
                (u32 (*)(SeenTable *, const u8 *))mc_weak_ptr((void *)mc_seen_check_add);
            if (hash_fn && seen_fn) {
                u8 ph[16];
                hash_fn(txp, ph);
                seen_fn(&node->seen, ph);
            }
            if (txq) txq->staged_ack = ack_u32;
            timeout_ms = mc_comp_txq_est_timeout_ms(txq, node, txp);
            node->flags |= NODE_FLAG_TX_PENDING;
        }
#else
        (void)contact_slot;
        (void)out_path_len;
#endif

        out[0] = MCEP_OPCODE;
        out[1] = MCEP_SUB_SEND_PEER_DATA;
        out[2] = sent_flag;
        memcpy(out + 3, digest, 4);
        mc_wr_le32(out + 7, timeout_ms);
        return 11u;
    }

    /* --- 0x70 0x02 SUB_SYNC_PEER_DATA --- */
    if (sub == MCEP_SUB_SYNC_PEER_DATA) {
        if (g_pdq_count == 0) {
            out[0] = MCEP_OPCODE;
            out[1] = MCEP_SUB_SYNC_PEER_DATA;
            return 2u;
        }
        PdqSlot *s = &g_pdq_slots[g_pdq_head];
        if (s->len > out_cap) {
            return 0;
        }
        u32 n = s->len;
        memcpy(out, s->frame, n);
        g_pdq_head = (g_pdq_head + 1u) & (PDQ_SLOTS - 1u);
        g_pdq_count--;
        return n;
    }

    /* --- 0x70 0x04 SUB_ACL_PAGE (#31) --- */
    if (sub == MCEP_SUB_ACL_PAGE) {
        if (out_cap < 4u) {
            return 0;
        }
        u32 offset = (in_len >= 3u) ? (u32)in[2] : 0u;
        u32 cap_rows = mc_udiv32(out_cap - 4u, 7u);
        if (cap_rows > ACL_MAX_PER_PAGE) cap_rows = ACL_MAX_PER_PAGE;
        u32 total = g_mcep_acl_count;
        out[0] = MCEP_OPCODE;
        out[1] = MCEP_SUB_ACL_PAGE;
        out[2] = (u8)total;
        if (offset >= total) {
            out[3] = 0;
            return 4u;
        }
        u32 ret = total - offset;
        if (ret > cap_rows) ret = cap_rows;
        out[3] = (u8)ret;
        for (u32 i = 0; i < ret; i++) {
            const McepAclEntry *e = &g_mcep_acl_entries[offset + i];
            memcpy(out + 4u + i * 7u, e->pub6, 6);
            out[4u + i * 7u + 6u] = e->perm;
        }
        return 4u + ret * 7u;
    }

    /* --- 0x70 0x05 SUB_SCREEN (remote UI state & live framebuffer dump) --- */
    if (sub == MCEP_SUB_SCREEN) {
#if MC_HAS_DISPLAY
        u32 (*scr_fn)(const NodeState *, const u8 *, u32, u8 *, u32) =
            (u32 (*)(const NodeState *, const u8 *, u32, u8 *, u32))mc_weak_ptr((void *)mc_ui_handle_screen_bin);
        if (scr_fn) {
            u32 n = scr_fn(node, in, in_len, out, out_cap);
            if (n > 0u) return n;
        }
#endif
        out[0] = RESP_CODE_ERR;
        out[1] = MCEP_ERR_UNSUPPORTED;
        return 2u;
    }

    /* --- 0x70 0x0B SUB_MCSP (Companion Direct-to-App MCSP proxy) --- */
#if !defined(ROLE_REPEATER)
    if (sub == MCEP_SUB_MCSP && node && node->role == MC_ADV_TYPE_CHAT) {
        u32 (*mfn)(McspProxy *, NodeState *, const u8 *, u32, u8 *, u32) =
            (u32 (*)(McspProxy *, NodeState *, const u8 *, u32, u8 *, u32))
                mc_weak_ptr((void *)mc_mcsp_proxy_handle_mcep);
        McspProxy *px = (McspProxy *)mc_weak_ptr((void *)&g_mcsp_proxy);
        if (mfn && px) {
            return mfn(px, node, in, in_len, out, out_cap);
        }
    }
#endif

    out[0] = RESP_CODE_ERR;
    out[1] = MCEP_ERR_UNSUPPORTED;
    return 2u;
}

/* ============================================================================
 * 4. Flood Guard (32-pkt PEER_DATA dedup + 20s PATH+ACK + <=2h/180s)
 * ============================================================================ */

typedef struct {
    u8  sender[6];
    u16 app_id;
    u32 ts;
    u8  hash8[8];
} FgDedupEntry;

typedef struct {
    u8  prefix[6];
    u8  cur_hops;
    u8  valid;
    u32 last_flood_ms;
    u32 confirmed_ms;
} FgPeerEntry;

typedef struct {
    u32          dedup_head;
    u32          dedup_count;
    FgDedupEntry dedup[COMP_FLOOD_GUARD_DEDUP];
    u32          peer_count;
    FgPeerEntry  peers[FG_PEER_MAX];
    u32          _pad;
} FloodGuard;

_Static_assert(sizeof(FloodGuard) == 912, "FloodGuard must be 912 bytes");

void mc_flood_guard_init(void *fg_ptr) {
    if (fg_ptr) memset(fg_ptr, 0, sizeof(FloodGuard));
}

static FgPeerEntry *fg_find(FloodGuard *fg, const u8 *pfx6, u32 create) {
    u32 cnt = fg->peer_count;
    if (cnt > FG_PEER_MAX) cnt = FG_PEER_MAX;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(fg->peers[i].prefix, pfx6, 6) == 0) return &fg->peers[i];
    }
    if (!create) return NULL;
    FgPeerEntry *slot;
    if (cnt < FG_PEER_MAX) {
        slot = &fg->peers[cnt];
        fg->peer_count = cnt + 1u;
    } else {
        slot = &fg->peers[0];
    }
    memset(slot, 0, sizeof(*slot));
    memcpy(slot->prefix, pfx6, 6);
    slot->valid = 1;
    return slot;
}

u32 mc_flood_guard_check(void *fg_ptr, u32 mode, u32 now_ms, const u8 *arg1, u32 arg2) {
    FloodGuard *fg = (FloodGuard *)fg_ptr;
    if (!fg) return 0;

    if (mode == 0u) {
        if (arg2 < 12u || !arg1) return 0;
        u8 digest[32];
        FgDedupEntry cand;
        mc_sha256(arg1 + 12, arg2 - 12u, digest);
        memcpy(cand.sender, arg1, 6);
        cand.app_id = mc_rd_le16(arg1 + 10);
        cand.ts = mc_rd_le32(arg1 + 6);
        memcpy(cand.hash8, digest, 8);

        u32 cnt = fg->dedup_count;
        if (cnt > COMP_FLOOD_GUARD_DEDUP) cnt = COMP_FLOOD_GUARD_DEDUP;
        for (u32 i = 0; i < cnt; i++) {
            if (memcmp(&fg->dedup[i], &cand, sizeof(cand)) == 0) return 1;
        }
        u32 head = fg->dedup_head & (COMP_FLOOD_GUARD_DEDUP - 1u);
        fg->dedup[head] = cand;
        fg->dedup_head = (head + 1u) & (COMP_FLOOD_GUARD_DEDUP - 1u);
        if (cnt < COMP_FLOOD_GUARD_DEDUP) fg->dedup_count = cnt + 1u;
        return 0;
    }
    if (mode == 1u) {
        FgPeerEntry *p = fg_find(fg, arg1, 1);
        if (!p) return 0;
        if (now_ms == 0) now_ms = 1u;
        if (p->last_flood_ms != 0 && (now_ms - p->last_flood_ms) < COMP_FLOOD_GUARD_WINDOW_MS) {
            return 1;
        }
        p->last_flood_ms = now_ms;
        return 0;
    }
    if (mode == 2u) {
        FgPeerEntry *p = fg_find(fg, arg1, 1);
        if (!p) return 0;
        if (now_ms == 0) now_ms = 1u;
        p->cur_hops = (u8)arg2;
        p->confirmed_ms = now_ms;
        return 0;
    }
    if (mode == 3u) {
        FgPeerEntry *p = fg_find(fg, arg1, 0);
        if (!p || p->confirmed_ms == 0) return 0;
        if ((now_ms - p->confirmed_ms) > COMP_SHORT_ROUTE_GUARD_MS) return 0;
        if (p->cur_hops > 2u) return 0;
        if (arg2 <= (u32)p->cur_hops + 1u) return 0;
        return 1;
    }
    return 0;
}

u32 mc_flood_guard_peer_is_seen(void *fg_ptr, const u8 *sender6, u32 ts, u32 app_id,
                                const u8 *payload, u32 pay_len) {
    FloodGuard *fg = (FloodGuard *)fg_ptr;
    if (!fg || !sender6 || pay_len > MCEP_MAX_PEER_DATA_LEN) return 0u;
    u8 digest[32];
    FgDedupEntry cand;
    mc_sha256(payload, pay_len, digest);
    memcpy(cand.sender, sender6, 6);
    cand.app_id = (u16)app_id;
    cand.ts = ts;
    memcpy(cand.hash8, digest, 8);

    u32 cnt = fg->dedup_count;
    if (cnt > COMP_FLOOD_GUARD_DEDUP) cnt = COMP_FLOOD_GUARD_DEDUP;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(&fg->dedup[i], &cand, sizeof(cand)) == 0) return 1u;
    }
    return 0u;
}

void mc_flood_guard_peer_mark_seen(void *fg_ptr, const u8 *sender6, u32 ts, u32 app_id,
                                   const u8 *payload, u32 pay_len) {
    FloodGuard *fg = (FloodGuard *)fg_ptr;
    if (!fg || !sender6 || pay_len > MCEP_MAX_PEER_DATA_LEN) return;
    u8 digest[32];
    FgDedupEntry cand;
    mc_sha256(payload, pay_len, digest);
    memcpy(cand.sender, sender6, 6);
    cand.app_id = (u16)app_id;
    cand.ts = ts;
    memcpy(cand.hash8, digest, 8);

    u32 cnt = fg->dedup_count;
    if (cnt > COMP_FLOOD_GUARD_DEDUP) cnt = COMP_FLOOD_GUARD_DEDUP;
    u32 head = fg->dedup_head & (COMP_FLOOD_GUARD_DEDUP - 1u);
    fg->dedup[head] = cand;
    fg->dedup_head = (head + 1u) & (COMP_FLOOD_GUARD_DEDUP - 1u);
    if (cnt < COMP_FLOOD_GUARD_DEDUP) fg->dedup_count = cnt + 1u;
}

u32 mc_flood_guard_peer_data(void *fg, const u8 *sender6, u32 ts, u32 app_id,
                             const u8 *payload, u32 pay_len) {
    u8 tmp[168];
    if (pay_len > MCEP_MAX_PEER_DATA_LEN) return 0;
    memcpy(tmp + 0, sender6, 6);
    mc_wr_le32(tmp + 6, ts);
    mc_wr_le16(tmp + 10, (u16)app_id);
    if (pay_len) memcpy(tmp + 12, payload, pay_len);
    return mc_flood_guard_check(fg, 0u, 0u, tmp, pay_len + 12u);
}

/* ============================================================================
 * 5. Monotonic Password Brute-Force Throttle & Shared Duty-Cycle Budget
 * ============================================================================ */

u32 mc_pass_throttle_check(NodeState *n, u32 now_ms, u32 failed) {
    u8 *base = (u8 *)n;
    u32 fails = (u32)mc_rd_le16(base + NODE_OFF_PASS_FAILS);
    u32 win_ms = mc_rd_le32(base + NODE_OFF_PASS_WIN_MS);

    if (fails > 0u) {
        if ((now_ms - win_ms) >= RPTR_PASS_LOCKOUT_MS) {
            fails = 0u;
            mc_wr_le16(base + NODE_OFF_PASS_FAILS, 0u);
        } else if (fails >= RPTR_PASS_MAX_FAILS) {
            return 0u;
        }
    }
    if (failed) {
        if (fails == 0u) {
            mc_wr_le32(base + NODE_OFF_PASS_WIN_MS, now_ms);
        }
        mc_wr_le16(base + NODE_OFF_PASS_FAILS, (u16)(fails + 1u));
    }
    return 1u;
}

typedef struct {
    i32 balance_ms;
    u32 updated_at_ms;
    u32 divisor;                 /* 1000 + af_x1000; zero means uninitialized */
    u32 remainder;               /* refill numerator modulo divisor */
} DutyState;

#define DUTY_CLOCK_BACK_MS 60000u

/* Also copied by the companion wait estimator; not an on-flash structure. */
_Static_assert(sizeof(DutyState) == 4u * sizeof(u32), "duty state size");

u32 mc_dutycycle_allow_x1000(void *d_ptr, u32 now_ms, u32 airtime_ms, u32 af_x1000) {
    DutyState *d = (DutyState *)d_ptr;
    u32 div = 1000u + (af_x1000 > 99000u ? 99000u : af_x1000);
    u32 cap = mc_udiv32(DUTY_WINDOW_MS * 1000u, div);

    if (d->divisor == 0u) {
        d->balance_ms = (i32)cap;
        d->remainder = 0u;
    } else {
        /* Refill at the OLD rate, preserving sub-ms credit across polls.
         * Divide before scaling so even UINT32_MAX elapsed cannot overflow. */
        u32 elapsed = now_ms - d->updated_at_ms;
        /* A direct send reads the clock after the main loop did, so the queue may come with
         * a slightly older time. That is no refill, and the mark must not move back. */
        if (elapsed > 0u - DUTY_CLOCK_BACK_MS) {
            elapsed = 0u;
            now_ms = d->updated_at_ms;
        }
        u32 rem;
        u32 whole = mc_udivmod32(elapsed, d->divisor, &rem);
        u32 refill = whole * 1000u +
            mc_udivmod32(rem * 1000u + d->remainder, d->divisor, &d->remainder);
        u32 old_cap = div == d->divisor ? cap : mc_udiv32(DUTY_WINDOW_MS * 1000u, d->divisor);
        i64 bal = (i64)d->balance_ms + refill;
        if (bal >= (i32)old_cap) {
            bal = (i32)old_cap;
            d->remainder = 0u;  /* don't bank extra credit while full */
        }
        if (div != d->divisor) {
            if (bal > (i32)cap) bal = (i32)cap;
            d->remainder = 0u;  /* an old-divisor fraction is no longer valid */
        }
        d->balance_ms = (i32)bal;
    }
    d->updated_at_ms = now_ms;
    d->divisor = div;

    u32 min_credit = DUTY_MIN_CREDIT_MS < cap ? DUTY_MIN_CREDIT_MS : cap;
    if (d->balance_ms < (i32)min_credit) {
        u32 missing = (u32)((i64)min_credit - d->balance_ms);
        u64 num = mc_u64_mul(missing, div) - d->remainder + 999u;
        /* All queue deadlines use signed wraparound comparisons. */
        if (num >= (u64)0x7fffffffu * 1000u) return 0x7fffffffu;
        return mc_udiv64_32((u32)(num >> 32), (u32)num, 1000u);
    }
    if (airtime_ms > 0x7fffffffu) return 0x7fffffffu;
    d->balance_ms -= (i32)airtime_ms;
    return 0u;
}
