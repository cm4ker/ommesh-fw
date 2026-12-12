/* ============================================================================
 * MeshCore Shared Freestanding C — MCRS v3 Extension Protocol & Core Guards
 * Replaces arch/{arm,rv32,xtensa}/proto/mcrs_ext.S
 * ============================================================================ */

#include "mc_types.h"
#include "mc_core.h"
#include "mc_alerts.h"
extern u32 mc_companion_handle_frame(NodeState *, const u8 *, u32, u8 *, u32);

#define MCRS_ERR_UNSUPPORTED    1u
#define MCRS_ERR_NOT_FOUND      2u
#define MCRS_ERR_ILLEGAL_ARG    6u
#define ACL_MAX_SLOTS           32u
#define ACL_MAX_PER_PAGE        21u
#define DUTY_MIN_CREDIT_MS      100u

/* Weak links to optional companion / board modules */
#if defined(ARCH_ARM)
__attribute__((weak)) extern const u8 board_config[];
#elif defined(ARCH_XTENSA)
__attribute__((weak)) extern const u8 g_board_cfg[];
#endif
__attribute__((weak)) extern u32    g_comp_contact_cnt;
__attribute__((weak)) extern u8     g_comp_contacts[];
__attribute__((weak)) extern Packet g_comp_tx_pkt;
__attribute__((weak)) extern McCompTxQueue g_comp_txq;
__attribute__((weak)) void mc_stats_note_err_event(void);
__attribute__((weak)) void mc_companion_apply_flood_scope(Packet *pkt);
__attribute__((weak)) void mc_packet_hash(const Packet *pkt, u8 *out8);
__attribute__((weak)) u32  mc_seen_check_add(SeenTable *tbl, const u8 *hash8);
__attribute__((weak)) u32  mc_ui_handle_screen_bin(const NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);

/* ============================================================================
 * 1. 32-Slot Expected ACK Table (8 primary + 24 overflow)
 * ============================================================================ */

#if defined(ARCH_RV32)
typedef struct {
    u32 ack;
    u32 sent_ms;
    u8  valid;
    u8  _pad[3];
    u8  pub32[32];
} AckEntryRv32;

typedef struct {
    u32 primary_next;
    u32 overflow_next;
    AckEntryRv32 entries[COMP_ACK_SLOTS];
} AckTableRv32;

_Static_assert(sizeof(AckTableRv32) == 8 + 32 * 44, "AckTableRv32 size");
AckTableRv32 g_rv32_default_ack_table;

void mc_ack_table_init(void *tbl_ptr) {
    AckTableRv32 *t = tbl_ptr ? (AckTableRv32 *)tbl_ptr : &g_rv32_default_ack_table;
    memset(t, 0, sizeof(*t));
}

void mc_ack_table_add(void *tbl_ptr, u32 ack, u32 now_ms, const u8 *pub32) {
    AckTableRv32 *t = tbl_ptr ? (AckTableRv32 *)tbl_ptr : &g_rv32_default_ack_table;
    u32 pidx = t->primary_next & (ACK_PRIMARY_SLOTS - 1u);
    AckEntryRv32 *slot = &t->entries[pidx];

    if (slot->valid) {
        u32 oidx = t->overflow_next;
        if (oidx >= ACK_OVERFLOW_SLOTS) oidx = 0;
        t->entries[ACK_PRIMARY_SLOTS + oidx] = *slot;
        oidx++;
        if (oidx >= ACK_OVERFLOW_SLOTS) oidx = 0;
        t->overflow_next = oidx;
    }

    slot->ack = ack;
    slot->sent_ms = now_ms;
    slot->valid = 1;
    if (pub32) memcpy(slot->pub32, pub32, 32);
    else       memset(slot->pub32, 0, 32);

    t->primary_next = (pidx + 1u) & (ACK_PRIMARY_SLOTS - 1u);
}

u32 mc_ack_table_touch(void *tbl_ptr, u32 ack, u32 now_ms) {
    AckTableRv32 *t = tbl_ptr ? (AckTableRv32 *)tbl_ptr : &g_rv32_default_ack_table;
    if (ack == 0u) return 0u;
    for (u32 i = 0; i < COMP_ACK_SLOTS; i++) {
        AckEntryRv32 *e = &t->entries[i];
        if (e->valid && e->ack == ack) {
            e->sent_ms = now_ms;
            return 1u;
        }
    }
    return 0u;
}

u32 mc_ack_table_match(void *tbl_ptr, u32 ack, u32 *out_ms, u8 *out_pub32) {
    AckTableRv32 *t = tbl_ptr ? (AckTableRv32 *)tbl_ptr : &g_rv32_default_ack_table;
    for (u32 i = 0; i < COMP_ACK_SLOTS; i++) {
        AckEntryRv32 *e = &t->entries[i];
        if (e->valid && e->ack == ack) {
            e->valid = 0;
            if (out_ms) *out_ms = e->sent_ms;
            if (out_pub32) memcpy(out_pub32, e->pub32, 32);
            return 1;
        }
    }
    return 0;
}

u32 mc_ack_table_match_ex(void *tbl_ptr, u32 ack, u32 *out_ms, u8 *out_pfx6) {
    u8 pub32[32];
    if (mc_ack_table_match(tbl_ptr, ack, out_ms, pub32) != 1u) return 0u;
    if (out_pfx6) memcpy(out_pfx6, pub32, 6u);
    return 1u;
}
#else /* ARM & Xtensa: 16B entries, 520B table */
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
AckTableSmall g_mcrs_ack_table;

void mc_ack_table_init(void *tbl_ptr) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcrs_ack_table;
    memset(t, 0, sizeof(*t));
}

void mc_ack_table_add(void *tbl_ptr, u32 ack, u32 now_ms, const u8 *peer_prefix6) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcrs_ack_table;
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
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcrs_ack_table;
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

#if defined(ARCH_ARM)
u32 mc_ack_table_match(void *tbl_ptr, u32 ack, u32 *out_ms, u8 *out_pfx6) {
    (void)out_pfx6;
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcrs_ack_table;
    for (u32 i = 0; i < COMP_ACK_SLOTS; i++) {
        AckEntrySmall *e = &t->entries[i];
        if (e->used && e->ack == ack) {
            e->used = 0;
            if (out_ms) *out_ms = e->sent_ms;
            return 1;
        }
    }
    return 0;
}
#else /* ARCH_XTENSA */
u32 mc_ack_table_match(void *tbl_ptr, u32 ack, u32 *out_ms, u8 *out_pfx6) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcrs_ack_table;
    if (ack == 0) return 0;
    for (u32 i = 0; i < COMP_ACK_SLOTS; i++) {
        AckEntrySmall *e = &t->entries[i];
        if (e->used && e->ack == ack) {
            if (out_ms) *out_ms = e->sent_ms;
            if (out_pfx6) memcpy(out_pfx6, e->prefix6, 6);
            e->ack = 0;
            e->used = 0;
            return 1;
        }
    }
    return 0;
}
#endif

u32 mc_ack_table_match_ex(void *tbl_ptr, u32 ack, u32 *out_ms, u8 *out_pfx6) {
    AckTableSmall *t = tbl_ptr ? (AckTableSmall *)tbl_ptr : &g_mcrs_ack_table;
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
#endif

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

void mc_mcrs_queue_reset(void) {
    g_pdq_head = 0;
    g_pdq_count = 0;
}

static u32 pdq_enqueue(const u8 *frame, u32 len) {
    if (!frame || len == 0 || len > COMP_MAX_FRAME_SIZE) return 0;
#if defined(ARCH_XTENSA)
    if (frame[0] != MCRS_OPCODE) return 0;
#endif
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

u32 mc_mcrs_push_peer_data(const u8 *frame, u32 len) {
    return pdq_enqueue(frame, len);
}

u32 mc_mcrs_queue_peer_data(const u8 *frame, u32 len) {
    return pdq_enqueue(frame, len);
}

#if defined(ARCH_ARM) || defined(ARCH_XTENSA)
typedef struct {
    u8 pub6[6];
    u8 perm;
    u8 _pad;
} McrsAclEntry;

u32 g_mcrs_acl_count;
static McrsAclEntry g_mcrs_acl_entries[ACL_MAX_SLOTS];

static void acl_clear_impl(void) {
    g_mcrs_acl_count = 0;
}

static u32 acl_add_impl(const u8 *pub6, u8 perm) {
    if (g_mcrs_acl_count >= ACL_MAX_SLOTS) return 0;
    McrsAclEntry *e = &g_mcrs_acl_entries[g_mcrs_acl_count++];
    memcpy(e->pub6, pub6, 6);
    e->perm = perm;
    e->_pad = 0;
    return 1;
}

#if defined(ARCH_ARM)
void mc_acl_clear(void) { acl_clear_impl(); }
u32  mc_acl_add(const u8 *pub6, u8 perm) { return acl_add_impl(pub6, perm); }
#else
void mc_mcrs_acl_clear(void) { acl_clear_impl(); }
u32  mc_mcrs_acl_add(const u8 *pub6, u8 perm) { return acl_add_impl(pub6, perm); }
u32  mc_acl_add(const u8 *pub6, u8 perm) { return acl_add_impl(pub6, perm); }
#endif
#endif

/* Exported last encrypted datagram buffers */
#if defined(ARCH_ARM)
u32 g_mcrs_last_tx_len;
u8  g_mcrs_last_tx_buf[192];
#define LAST_DGRAM_BUF g_mcrs_last_tx_buf
#define LAST_DGRAM_LEN g_mcrs_last_tx_len
#elif defined(ARCH_RV32)
u32 mc_mcrs_last_dgram_len;
u8  mc_mcrs_last_dgram[192];
#define LAST_DGRAM_BUF mc_mcrs_last_dgram
#define LAST_DGRAM_LEN mc_mcrs_last_dgram_len
#else
u32 g_mcrs_last_dgram_len;
u8  g_mcrs_last_dgram[192];
#define LAST_DGRAM_BUF g_mcrs_last_dgram
#define LAST_DGRAM_LEN g_mcrs_last_dgram_len
#endif

/* ============================================================================
 * 3. MCRS v3 Command Dispatcher (0x70)
 * ============================================================================ */

static const char k_mcrs_ver[] = OMMESH_FW_VER;

static u8 mcrs_resolve_board(const NodeState *node) {
    u8 bid = node ? node->board_id : 0u;
#if defined(ARCH_ARM)
    if (bid == 0) {
        const u8 *bc = (const u8 *)mc_weak_ptr((void *)board_config);
        if (bc) bid = bc[0];
    }
    switch (bid) {
        case BOARD_TECHO:      return MCRS_BOARD_T_ECHO;
        case BOARD_T114:       return MCRS_BOARD_HELTEC_T114;
        case BOARD_T096:       return MCRS_BOARD_HELTEC_T096;
        case BOARD_MESHPOCKET: return MCRS_BOARD_HELTEC_MESH_POCKET;
        case BOARD_PROMICRO:
        default:               return MCRS_BOARD_PROMICRO;
    }
#elif defined(ARCH_RV32)
    if (bid == 0 || bid == BOARD_XIAO_C6) return MCRS_BOARD_XIAO_C6;
    return bid;
#else /* ARCH_XTENSA */
    if (bid == 0) {
        const u8 *bc = (const u8 *)mc_weak_ptr((void *)g_board_cfg);
        if (bc) bid = bc[0];
    }
    switch (bid) {
        case 0:
        case BOARD_HELTEC_V4:    return MCRS_BOARD_HELTEC_V4;
        case BOARD_HELTEC_V3:    return MCRS_BOARD_HELTEC_V3;
        case BOARD_HELTEC_PAPER: return MCRS_BOARD_HELTEC_PAPER;
        case BOARD_T3S3:         return MCRS_BOARD_T3S3;
        default:                 return bid;
    }
#endif
}

#ifdef MC_ALERT_FEATURE
static u32 mcrs_alert_caps(u8 wire_board) {
    if (wire_board != MC_ALERT_WIRE_BOARD) return 0u;
    u32 c = MCRS_CAP_ALERTS;
#ifdef MC_ALERT_EXT_LED
    c |= MCRS_CAP_ALERTS_EXT_LED;
#endif
#if MC_ALERT_HAS_PIEZO
    c |= MCRS_CAP_ALERT_TINY | MCRS_CAP_ALERT_FOCUS | MCRS_CAP_ALERT_REMINDER;
#endif
    return c;
}
#endif

static u32 mcrs_compute_caps(const NodeState *node, u8 wire_board, u8 wire_role) {
#if defined(ARCH_ARM)
    u32 caps = MCRS_CAP_SCREEN | MCRS_CAP_LED | MCRS_CAP_ADC_MULT | MCRS_CAP_SENSORS |
               MCRS_CAP_TIMESYNC | MCRS_CAP_OTA | MCRS_CAP_ROLLBACK | MCRS_CAP_POWERSAVING;
    if (wire_board == MCRS_BOARD_T_ECHO || wire_board == MCRS_BOARD_HELTEC_T114) {
        caps |= MCRS_CAP_GPS;
    }
    if (wire_board == MCRS_BOARD_HELTEC_T096) {
        caps |= MCRS_CAP_FEM_LNA;
    }
    if (wire_role == MCRS_ROLE_COMPANION) {
        caps |= MCRS_CAP_PEER_DATA;
#ifdef MC_ALERT_FEATURE
        caps |= mcrs_alert_caps(wire_board);
#endif
    } else {
        caps |= MCRS_CAP_ACL_PAGES | MCRS_CAP_BLE_OTA;
        if (node && ((node->flags & 0x0004u) || node->role == MC_ADV_TYPE_ROOM)) {
            caps |= MCRS_CAP_ROOM;
        }
    }
    return caps;
#elif defined(ARCH_RV32)
    if (wire_role == MCRS_ROLE_COMPANION) {
        u32 caps = MCRS_CAP_LED | MCRS_CAP_WIFI | MCRS_CAP_OTA | MCRS_CAP_ROLLBACK |
                   MCRS_CAP_TIMESYNC | MCRS_CAP_SENSORS | MCRS_CAP_POWERSAVING | MCRS_CAP_PEER_DATA;
#ifdef MC_ALERT_FEATURE
        caps |= mcrs_alert_caps(wire_board);
#else
        (void)wire_board;
#endif
        return caps;
    }
    (void)wire_board;
    u32 caps = MCRS_CAP_LED | MCRS_CAP_WIFI | MCRS_CAP_OTA | MCRS_CAP_ROLLBACK |
               MCRS_CAP_TIMESYNC | MCRS_CAP_SENSORS | MCRS_CAP_BLE_OTA | MCRS_CAP_WIFI_OTA |
               MCRS_CAP_POWERSAVING | MCRS_CAP_MQTT | MCRS_CAP_ACL_PAGES;
    if (node && ((node->flags & 0x0004u) || node->role == MC_ADV_TYPE_ROOM)) {
        caps |= MCRS_CAP_ROOM;
    }
    return caps;
#else /* ARCH_XTENSA */
    u32 caps = MCRS_CAP_SCREEN | MCRS_CAP_LED | MCRS_CAP_WIFI | MCRS_CAP_ADC_MULT |
               MCRS_CAP_SENSORS | MCRS_CAP_OTA | MCRS_CAP_ROLLBACK | MCRS_CAP_TIMESYNC |
               MCRS_CAP_POWERSAVING;
    if (wire_board == MCRS_BOARD_HELTEC_V4) {
        caps |= MCRS_CAP_FEM_LNA;
    }
    if (wire_role == MCRS_ROLE_COMPANION) {
        caps |= MCRS_CAP_PEER_DATA;
#ifdef MC_ALERT_FEATURE
        caps |= mcrs_alert_caps(wire_board);
#endif
    } else {
        caps |= MCRS_CAP_ACL_PAGES | MCRS_CAP_MQTT | MCRS_CAP_WIFI_OTA | MCRS_CAP_BLE_OTA;
        if (node && ((node->flags & 0x0004u) || node->role == MC_ADV_TYPE_ROOM)) {
            caps |= MCRS_CAP_ROOM;
        }
    }
    return caps;
#endif
}

u32 mc_mcrs_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    if (!in || !out || out_cap < 2u) return 0;
    if (in_len < 2u) {
        out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
        return 2;
    }
    if (in[0] != MCRS_OPCODE) {
#if defined(ARCH_RV32)
        return 0;
#elif defined(ARCH_XTENSA)
        out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
        return 2;
#else
        out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_UNSUPPORTED;
        return 2;
#endif
    }

    u8 sub = in[1];

    /* --- 0x70 0x00 SUB_INFO (25B) --- */
    if (sub == MCRS_SUB_INFO) {
        if (out_cap < 25u) {
#if defined(ARCH_RV32)
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
            return 2;
#else
            return 0;
#endif
        }
        u8 wb = mcrs_resolve_board(node);
        u8 wr = (node && node->role == MC_ADV_TYPE_CHAT) ? MCRS_ROLE_COMPANION : MCRS_ROLE_REPEATER;
        u32 caps = mcrs_compute_caps(node, wb, wr);
#ifndef ROLE_REPEATER
        if (wr == MCRS_ROLE_COMPANION) caps |= MCRS_CAP_TX_QUEUE;
#endif

        out[0] = MCRS_OPCODE;
        out[1] = MCRS_SUB_INFO;
        out[2] = MCRS_VERSION;
        out[3] = wb;
        out[4] = wr;
#ifndef MCFW_COUNTER
#define MCFW_COUNTER 0u
#endif
        mc_wr_le32(out + 5, (u32)(MCFW_COUNTER));
        mc_wr_le32(out + 9, caps);
        out[13] = 11u;
        memcpy(out + 14, k_mcrs_ver, 11u);
        return 25u;
    }

#ifdef MC_ALERT_FEATURE
    if (sub == MCRS_SUB_ALERTS && node && node->role == MC_ADV_TYPE_CHAT &&
        mcrs_resolve_board(node) == MC_ALERT_WIRE_BOARD)
        return mc_alert_command(node, in, in_len, out, out_cap);
#if MC_ALERT_HAS_PIEZO
    if (sub == MCRS_SUB_ALERT_REMINDER && node && node->role == MC_ADV_TYPE_CHAT &&
        mcrs_resolve_board(node) == MC_ALERT_WIRE_BOARD)
        return mc_alert_repeat_command(in, in_len, out, out_cap);
#endif
#endif

#ifndef ROLE_REPEATER
    if (sub == MCRS_SUB_TX_QUEUE && node && node->role == MC_ADV_TYPE_CHAT) {
        if (in_len != 8u || in[2] != 1u || in[3] != 0u || mc_rd_le32(in + 4u) == 0u)
            goto queue_bad;
        if (out_cap < 9u) return 0u;
        memcpy(out, in, 8u);
        out[8] = mc_comp_txq_status(&g_comp_txq, mc_rd_le32(in + 4u));
        return 9u;
    }
    if (sub == MCRS_SUB_TX_QUEUE_SEND && node && node->role == MC_ADV_TYPE_CHAT) {
        if (in_len < 8u || in_len > MC_COMP_FRAME_IN_MAX ||
            (in[6] != CMD_SEND_CHANNEL_TXT_MSG && in[6] != CMD_SEND_TXT_MSG) || in[7] != 0u ||
            (node->flags & NODE_FLAG_TX_PENDING) != 0u) goto queue_bad;
        u32 token = mc_rd_le32(in + 2u);
        if (!token || mc_comp_txq_status(&g_comp_txq, token) != MC_COMP_TX_UNKNOWN) goto queue_bad;
        u8 frame[COMP_MAX_FRAME_SIZE + 3u], resp[16u];
        u32 len = in_len - 6u;
        frame[0] = COMP_FRAME_IN;
        mc_wr_le16(frame + 1u, (u16)len);
        memcpy(frame + 3u, in + 6u, len);
        /* Do not enqueue if this caller cannot receive a response. */
        if (out_cap < 10u) return 0u;
        u32 n = mc_companion_handle_frame(node, frame, len + 3u, resp, sizeof(resp));
        if (n < 4u) goto queue_bad;
        if ((node->flags & NODE_FLAG_TX_PENDING) != 0u) {
            g_comp_txq.staged_token = token;
            if (!mc_comp_txq_capture_pending(&g_comp_txq, node, &g_comp_tx_pkt)) {
                out[0] = RESP_CODE_ERR; out[1] = ERR_CODE_TABLE_FULL; return 2u;
            }
        }
        if (resp[3] == RESP_CODE_SENT && n == 13u) {
            /* The tracked client starts this ACK budget at actual TX. */
            mc_wr_le32(resp + 9u, mc_radio_est_timeout_ms(&node->radio, &g_comp_tx_pkt));
        }
        memcpy(out, resp + 3u, n - 3u);
        return n - 3u;
queue_bad:
        out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG; return 2u;
    }
#endif

    /* --- 0x70 0x01 SUB_SEND_PEER_DATA --- */
    if (sub == MCRS_SUB_SEND_PEER_DATA) {
        if (in_len < 15u) {
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
            return 2;
        }
        if (out_cap < 11u) return 0;
        u32 pay_len = in_len - 15u;
        if (pay_len > MCRS_MAX_PEER_DATA_LEN) {
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
            return 2;
        }
        if ((in[13] | in[14]) == 0) {
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
            return 2;
        }
        if (!node) {
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_NOT_FOUND;
            return 2;
        }

        const u8 *dst6 = in + 7;
        u8 secret32[32];
        const u8 *contact_slot = NULL;
        u8 out_path_len = 0xFF;
        u32 found = 0;
        const u8 *peer_pub = NULL;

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
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_NOT_FOUND;
            return 2;
        }
        McCompTxQueue *txq = (McCompTxQueue *)mc_weak_ptr((void *)&g_comp_txq);
        if (txq && mc_comp_txq_non_ack_full(txq)) {
            void (*err_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_stats_note_err_event);
            if (err_fn) err_fn();
            out[0] = RESP_CODE_ERR; out[1] = ERR_CODE_TABLE_FULL;
            return 2;
        }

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
#if defined(ARCH_RV32)
        mc_ack_table_add(NULL, ack_u32, node->uptime_ms, peer_pub);
#else
        (void)peer_pub;
        mc_ack_table_add(NULL, ack_u32, node->uptime_ms, dst6);
#endif

        u8 sent_flag = 1u; /* default FLOOD */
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
            node->flags |= NODE_FLAG_TX_PENDING;
        }

        out[0] = MCRS_OPCODE;
        out[1] = MCRS_SUB_SEND_PEER_DATA;
        out[2] = sent_flag;
        memcpy(out + 3, digest, 4);
        mc_wr_le32(out + 7, 4000u);
        return 11u;
    }

    /* --- 0x70 0x02 SUB_SYNC_PEER_DATA --- */
    if (sub == MCRS_SUB_SYNC_PEER_DATA) {
        if (g_pdq_count == 0) {
            out[0] = MCRS_OPCODE;
            out[1] = MCRS_SUB_SYNC_PEER_DATA;
            return 2u;
        }
        PdqSlot *s = &g_pdq_slots[g_pdq_head];
        if (s->len > out_cap) {
#if defined(ARCH_RV32)
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
            return 2u;
#else
            return 0;
#endif
        }
        u32 n = s->len;
        memcpy(out, s->frame, n);
        g_pdq_head = (g_pdq_head + 1u) & (PDQ_SLOTS - 1u);
        g_pdq_count--;
        return n;
    }

    /* --- 0x70 0x04 SUB_ACL_PAGE (#31) --- */
    if (sub == MCRS_SUB_ACL_PAGE) {
        if (out_cap < 4u) {
#if defined(ARCH_RV32)
            out[0] = RESP_CODE_ERR; out[1] = MCRS_ERR_ILLEGAL_ARG;
            return 2u;
#else
            return 0;
#endif
        }
        u32 offset = (in_len >= 3u) ? (u32)in[2] : 0u;
        u32 cap_rows = mc_udiv32(out_cap - 4u, 7u);
#if defined(ARCH_RV32)
        if (cap_rows > 20u) cap_rows = 20u;
        u32 ncnt = node ? node->neighbor_count : 0u;
        if (ncnt > NEIGHBOR_MAX) ncnt = NEIGHBOR_MAX;
        u32 total = 0, ret = 0;
        u8 *cur = out + 4;
        for (u32 i = 0; i < ncnt; i++) {
            const u8 *nbr = (const u8 *)&node->neighbors[i];
            u8 perm = nbr[39];
            if (perm == 0) continue;
            if (total >= offset && ret < cap_rows) {
                memcpy(cur, nbr, 6);
                cur[6] = perm;
                cur += 7;
                ret++;
            }
            total++;
        }
        out[0] = MCRS_OPCODE;
        out[1] = MCRS_SUB_ACL_PAGE;
        out[2] = (u8)total;
        out[3] = (u8)ret;
        return 4u + ret * 7u;
#else
        if (cap_rows > ACL_MAX_PER_PAGE) cap_rows = ACL_MAX_PER_PAGE;
        u32 total = g_mcrs_acl_count;
        out[0] = MCRS_OPCODE;
        out[1] = MCRS_SUB_ACL_PAGE;
        out[2] = (u8)total;
        if (offset >= total) {
            out[3] = 0;
            return 4u;
        }
        u32 ret = total - offset;
        if (ret > cap_rows) ret = cap_rows;
        out[3] = (u8)ret;
        for (u32 i = 0; i < ret; i++) {
            const McrsAclEntry *e = &g_mcrs_acl_entries[offset + i];
            memcpy(out + 4u + i * 7u, e->pub6, 6);
            out[4u + i * 7u + 6u] = e->perm;
        }
        return 4u + ret * 7u;
#endif
    }

    /* --- 0x70 0x05 SUB_SCREEN (remote UI state & live framebuffer dump) --- */
    if (sub == MCRS_SUB_SCREEN) {
        u32 (*scr_fn)(const NodeState *, const u8 *, u32, u8 *, u32) =
            (u32 (*)(const NodeState *, const u8 *, u32, u8 *, u32))mc_weak_ptr((void *)mc_ui_handle_screen_bin);
        if (scr_fn) {
            u32 n = scr_fn(node, in, in_len, out, out_cap);
            if (n > 0u) return n;
        }
        out[0] = RESP_CODE_ERR;
        out[1] = MCRS_ERR_UNSUPPORTED;
        return 2u;
    }

    out[0] = RESP_CODE_ERR;
    out[1] = MCRS_ERR_UNSUPPORTED;
    return 2u;
}

/* ============================================================================
 * 4. Flood Guard (32-pkt PEER_DATA dedup + 20s PATH+ACK + <=2h/180s)
 * ============================================================================ */

#if defined(ARCH_ARM)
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
} FloodGuardArm;

_Static_assert(sizeof(FloodGuardArm) == 912, "FloodGuardArm must be 912 bytes");

static FgPeerEntry *fg_arm_find(FloodGuardArm *fg, const u8 *pfx6, u32 create) {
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
    FloodGuardArm *fg = (FloodGuardArm *)fg_ptr;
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
        FgPeerEntry *p = fg_arm_find(fg, arg1, 1);
        if (!p) return 0;
        if (now_ms == 0) now_ms = 1u;
        if (p->last_flood_ms != 0 && (now_ms - p->last_flood_ms) < COMP_FLOOD_GUARD_WINDOW_MS) {
            return 1;
        }
        p->last_flood_ms = now_ms;
        return 0;
    }
    if (mode == 2u) {
        FgPeerEntry *p = fg_arm_find(fg, arg1, 1);
        if (!p) return 0;
        if (now_ms == 0) now_ms = 1u;
        p->cur_hops = (u8)arg2;
        p->confirmed_ms = now_ms;
        return 0;
    }
    if (mode == 3u) {
        FgPeerEntry *p = fg_arm_find(fg, arg1, 0);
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
    FloodGuardArm *fg = (FloodGuardArm *)fg_ptr;
    if (!fg || !sender6 || pay_len > MCRS_MAX_PEER_DATA_LEN) return 0u;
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
    FloodGuardArm *fg = (FloodGuardArm *)fg_ptr;
    if (!fg || !sender6 || pay_len > MCRS_MAX_PEER_DATA_LEN) return;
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
    if (pay_len > MCRS_MAX_PEER_DATA_LEN) return 0;
    memcpy(tmp + 0, sender6, 6);
    mc_wr_le32(tmp + 6, ts);
    mc_wr_le16(tmp + 10, (u16)app_id);
    if (pay_len) memcpy(tmp + 12, payload, pay_len);
    return mc_flood_guard_check(fg, 0u, 0u, tmp, pay_len + 12u);
}

#elif defined(ARCH_RV32)
typedef struct {
    u8  sender[6];
    u16 app_id;
    u32 ts;
    u8  hash8[8];
} FgDedupRv32;

typedef struct {
    u8  key6[6];
    u8  has_flood;
    u8  has_conf;
    u32 flood_ms;
    u32 conf_ms;
} FgPeerRv32;

typedef struct {
    u32         dup_head;
    u32         dup_count;
    FgDedupRv32 dedup[COMP_FLOOD_GUARD_DEDUP];
    u32         peer_next;
    u32         peer_count;
    FgPeerRv32  peers[FG_PEER_MAX];
} FloodGuardRv32;

_Static_assert(sizeof(FloodGuardRv32) == 912, "FloodGuardRv32 must be 912 bytes");

void mc_flood_guard_init(void *fg_ptr) {
    if (fg_ptr) memset(fg_ptr, 0, sizeof(FloodGuardRv32));
}

static FgPeerRv32 *fg_rv32_find(FloodGuardRv32 *fg, const u8 *peer6, u32 create) {
    u32 cnt = fg->peer_count;
    if (cnt > FG_PEER_MAX) cnt = FG_PEER_MAX;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(fg->peers[i].key6, peer6, 6) == 0) return &fg->peers[i];
    }
    if (!create) return NULL;
    u32 idx;
    if (cnt < FG_PEER_MAX) {
        idx = cnt;
        fg->peer_count = cnt + 1u;
    } else {
        idx = fg->peer_next & (FG_PEER_MAX - 1u);
        fg->peer_next = (idx + 1u) & (FG_PEER_MAX - 1u);
    }
    FgPeerRv32 *slot = &fg->peers[idx];
    memset(slot, 0, sizeof(*slot));
    memcpy(slot->key6, peer6, 6);
    return slot;
}

u32 mc_flood_guard_peer_is_seen(void *fg_ptr, const u8 *sender6, u32 ts,
                                u32 app_id, const u8 *pay, u32 pay_len) {
    FloodGuardRv32 *fg = (FloodGuardRv32 *)fg_ptr;
    u8 digest[32];
    if (!fg || !sender6) return 0u;
    mc_sha256(pay, pay_len, digest);

    u32 cnt = fg->dup_count;
    if (cnt > COMP_FLOOD_GUARD_DEDUP) cnt = COMP_FLOOD_GUARD_DEDUP;
    for (u32 i = 0; i < cnt; i++) {
        const FgDedupRv32 *e = &fg->dedup[i];
        if (e->app_id == (u16)app_id && e->ts == ts &&
            memcmp(e->sender, sender6, 6) == 0 &&
            memcmp(e->hash8, digest, 8) == 0) {
            return 1u;
        }
    }
    return 0u;
}

void mc_flood_guard_peer_mark_seen(void *fg_ptr, const u8 *sender6, u32 ts,
                                   u32 app_id, const u8 *pay, u32 pay_len) {
    FloodGuardRv32 *fg = (FloodGuardRv32 *)fg_ptr;
    u8 digest[32];
    if (!fg || !sender6) return;
    mc_sha256(pay, pay_len, digest);

    u32 cnt = fg->dup_count;
    if (cnt > COMP_FLOOD_GUARD_DEDUP) cnt = COMP_FLOOD_GUARD_DEDUP;
    u32 head = fg->dup_head & (COMP_FLOOD_GUARD_DEDUP - 1u);
    FgDedupRv32 *dst = &fg->dedup[head];
    memcpy(dst->sender, sender6, 6);
    dst->app_id = (u16)app_id;
    dst->ts = ts;
    memcpy(dst->hash8, digest, 8);
    fg->dup_head = (head + 1u) & (COMP_FLOOD_GUARD_DEDUP - 1u);
    if (cnt < COMP_FLOOD_GUARD_DEDUP) fg->dup_count = cnt + 1u;
}

u32 mc_flood_guard_peer_dup(void *fg_ptr, const u8 *sender6, u32 ts,
                            u32 app_id, const u8 *pay, u32 pay_len) {
    if (mc_flood_guard_peer_is_seen(fg_ptr, sender6, ts, app_id, pay, pay_len)) return 1u;
    mc_flood_guard_peer_mark_seen(fg_ptr, sender6, ts, app_id, pay, pay_len);
    return 0u;
}

u32 mc_flood_guard_path_allow(void *fg_ptr, const u8 *peer6, u32 now_ms) {
    FloodGuardRv32 *fg = (FloodGuardRv32 *)fg_ptr;
    if (!fg || !peer6) return 1;
    FgPeerRv32 *p = fg_rv32_find(fg, peer6, 1);
    if (!p) return 1;
    if (p->has_flood && (now_ms - p->flood_ms) < COMP_FLOOD_GUARD_WINDOW_MS) return 0;
    p->has_flood = 1;
    p->flood_ms = now_ms;
    return 1;
}

void mc_flood_guard_note_confirmed(void *fg_ptr, const u8 *peer6, u32 now_ms) {
    FloodGuardRv32 *fg = (FloodGuardRv32 *)fg_ptr;
    if (!fg || !peer6) return;
    FgPeerRv32 *p = fg_rv32_find(fg, peer6, 1);
    if (!p) return;
    p->has_conf = 1;
    p->conf_ms = now_ms;
}

u32 mc_flood_guard_keep_short(void *fg_ptr, const u8 *peer6,
                              u32 old_hops, u32 new_hops, u32 now_ms) {
    FloodGuardRv32 *fg = (FloodGuardRv32 *)fg_ptr;
    if (!fg || !peer6 || old_hops > 2u || new_hops <= old_hops + 1u) return 0;
    FgPeerRv32 *p = fg_rv32_find(fg, peer6, 0);
    if (!p || !p->has_conf) return 0;
    if ((now_ms - p->conf_ms) > COMP_SHORT_ROUTE_GUARD_MS) return 0;
    return 1;
}

u32 mc_flood_guard_check(void *fg, u32 op, const u8 *peer6, u32 a3, u32 a4, u32 a5) {
    if (op == 0u) {
        return mc_flood_guard_peer_dup(fg, peer6, a3, a4 >> 16, (const u8 *)(uintptr_t)a5, a4 & 0xFFFFu);
    }
    if (op == 1u) return mc_flood_guard_path_allow(fg, peer6, a3);
    if (op == 2u) { mc_flood_guard_note_confirmed(fg, peer6, a3); return 1; }
    if (op == 3u) return mc_flood_guard_keep_short(fg, peer6, a3, a4, a5);
    return 0;
}

#else /* ARCH_XTENSA */
typedef struct {
    u8  sender[6];
    u16 app_id;
    u32 ts;
    u32 hash4;
} FgDedupXt;

typedef struct {
    u8  prefix[6];
    u8  old_hops;
    u8  valid;
    u32 last_flood_ms;
    u32 confirmed_ms;
} FgPeerXt;

typedef struct {
    u32       dnext;
    u32       dcount;
    FgDedupXt dedup[COMP_FLOOD_GUARD_DEDUP];
    u32       pnext;
    u32       pcount;
    FgPeerXt  peers[FG_PEER_MAX];
} FloodGuardXt;

static FgPeerXt *fg_xt_find_or_alloc(FloodGuardXt *fg, const u8 *peer6) {
    u32 cnt = fg->pcount;
    if (cnt > FG_PEER_MAX) cnt = FG_PEER_MAX;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(fg->peers[i].prefix, peer6, 6) == 0) return &fg->peers[i];
    }
    u32 idx;
    if (cnt < FG_PEER_MAX) {
        idx = cnt;
        fg->pcount = cnt + 1u;
    } else {
        idx = fg->pnext & (FG_PEER_MAX - 1u);
        fg->pnext = (idx + 1u) & (FG_PEER_MAX - 1u);
    }
    FgPeerXt *p = &fg->peers[idx];
    memset(p, 0, sizeof(*p));
    memcpy(p->prefix, peer6, 6);
    p->valid = 1;
    return p;
}

u32 mc_flood_guard_peer_is_seen(void *fg_ptr, const u8 *sender6, u32 ts,
                                u32 app_id, const u8 *pay, u32 pay_len) {
    FloodGuardXt *fg = (FloodGuardXt *)fg_ptr;
    if (!fg || !sender6) return 0u;
    u8 digest[32];
    mc_sha256(pay, pay_len, digest);
    u32 h4 = mc_rd_le32(digest);

    u32 cnt = fg->dcount;
    if (cnt > COMP_FLOOD_GUARD_DEDUP) cnt = COMP_FLOOD_GUARD_DEDUP;
    for (u32 i = 0; i < cnt; i++) {
        const FgDedupXt *e = &fg->dedup[i];
        if (e->ts == ts && e->hash4 == h4 &&
            e->app_id == (u16)app_id && memcmp(e->sender, sender6, 6) == 0) {
            return 1u;
        }
    }
    return 0u;
}

void mc_flood_guard_peer_mark_seen(void *fg_ptr, const u8 *sender6, u32 ts,
                                   u32 app_id, const u8 *pay, u32 pay_len) {
    FloodGuardXt *fg = (FloodGuardXt *)fg_ptr;
    if (!fg || !sender6) return;
    u8 digest[32];
    mc_sha256(pay, pay_len, digest);
    u32 h4 = mc_rd_le32(digest);

    u32 cnt = fg->dcount;
    if (cnt > COMP_FLOOD_GUARD_DEDUP) cnt = COMP_FLOOD_GUARD_DEDUP;
    u32 idx = fg->dnext & (COMP_FLOOD_GUARD_DEDUP - 1u);
    FgDedupXt *dst = &fg->dedup[idx];
    memcpy(dst->sender, sender6, 6);
    dst->app_id = (u16)app_id;
    dst->ts = ts;
    dst->hash4 = h4;
    fg->dnext = (idx + 1u) & (COMP_FLOOD_GUARD_DEDUP - 1u);
    if (cnt < COMP_FLOOD_GUARD_DEDUP) fg->dcount = cnt + 1u;
}

u32 mc_flood_guard_check(void *fg_ptr, u32 op, const u8 *peer6,
                         u32 now_ms_or_ts, u32 arg1, u32 arg2) {
    FloodGuardXt *fg = (FloodGuardXt *)fg_ptr;
    if (!fg) return 0;

    if (op == 0u) {
        u32 plen = arg2 & 0xFFFFu;
        u32 app_id = arg2 >> 16;
        const u8 *pay = (const u8 *)(uintptr_t)arg1;
        if (mc_flood_guard_peer_is_seen(fg_ptr, peer6, now_ms_or_ts, app_id, pay, plen)) return 1u;
        mc_flood_guard_peer_mark_seen(fg_ptr, peer6, now_ms_or_ts, app_id, pay, plen);
        return 0u;
    }
    if (op == 1u) {
        FgPeerXt *p = fg_xt_find_or_alloc(fg, peer6);
        if (p->last_flood_ms != 0) {
            if (now_ms_or_ts < p->last_flood_ms ||
                (now_ms_or_ts - p->last_flood_ms) < COMP_FLOOD_GUARD_WINDOW_MS) {
                return 0;
            }
        }
        p->last_flood_ms = now_ms_or_ts ? now_ms_or_ts : 1u;
        return 1;
    }
    if (op == 2u) {
        FgPeerXt *p = fg_xt_find_or_alloc(fg, peer6);
        p->old_hops = (u8)(arg1 & 0x3Fu);
        p->confirmed_ms = now_ms_or_ts ? now_ms_or_ts : 1u;
        return 1;
    }
    if (op == 3u) {
        FgPeerXt *p = fg_xt_find_or_alloc(fg, peer6);
        if (p->confirmed_ms == 0 || now_ms_or_ts < p->confirmed_ms) return 0;
        if ((now_ms_or_ts - p->confirmed_ms) > COMP_SHORT_ROUTE_GUARD_MS) return 0;
        if (p->old_hops > 2u) return 0;
        u32 new_hops = arg1 & 0x3Fu;
        if (new_hops <= (u32)p->old_hops + 1u) return 0;
        return 1;
    }
    return 0;
}
#endif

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
    u32 airtime_factor;
    u32 initialized;
} DutyState;

u32 mc_dutycycle_allow(void *d_ptr, u32 now_ms, u32 airtime_ms, u32 factor) {
    DutyState *d = (DutyState *)d_ptr;
    if (factor > 99u) factor = 99u;
    u32 new_div = factor + 1u;
    u32 new_cap = mc_udiv32(DUTY_WINDOW_MS, new_div);

    if (!d->initialized) {
        d->balance_ms = (i32)new_cap;
        d->updated_at_ms = now_ms;
        d->airtime_factor = factor;
        d->initialized = 1;
    } else {
        u32 old_div = d->airtime_factor + 1u;
        u32 elapsed = now_ms - d->updated_at_ms;
        u32 refill = mc_udiv32(elapsed, old_div);
        if (refill > 0) {
            d->updated_at_ms += refill * old_div;
            i32 old_cap = (i32)mc_udiv32(DUTY_WINDOW_MS, old_div);
            i32 bal = d->balance_ms + (i32)refill;
            if (bal > old_cap) bal = old_cap;
            d->balance_ms = bal;
        }
        if (d->airtime_factor != factor) {
            d->airtime_factor = factor;
            if (d->balance_ms > (i32)new_cap) d->balance_ms = (i32)new_cap;
        }
    }

    u32 min_credit = (DUTY_MIN_CREDIT_MS < new_cap) ? DUTY_MIN_CREDIT_MS : new_cap;
    if (d->balance_ms < (i32)min_credit) {
        return (u32)((i32)min_credit - d->balance_ms) * new_div;
    }
    d->balance_ms -= (i32)airtime_ms;
    return 0;
}

#if defined(ARCH_ARM)
u32 mc_mcrs_format_cli(NodeState *node, u8 *out, u32 cap) {
    static const char hex[] = "0123456789abcdef";
    u8 cmd[2] = { MCRS_OPCODE, MCRS_SUB_INFO };
    u8 info[40];
    if (!out || cap < 16u) return 0;
    u32 n = mc_mcrs_handle_cmd(node, cmd, 2u, info, sizeof(info));
    if (n < 14u) return 0;

    u32 pos = 0;
    const char *pfx = "> MCRS v3 (";
    while (*pfx && pos < cap) out[pos++] = (u8)*pfx++;

    u32 vlen = info[13];
    if (vlen > 24u) vlen = 24u;
    for (u32 i = 0; i < vlen && pos < cap; i++) out[pos++] = info[14u + i];

    const char *sep = ", ";
    while (*sep && pos < cap) out[pos++] = (u8)*sep++;

    const char *bname = "promicro";
    switch (info[3]) {
        case MCRS_BOARD_T_ECHO:             bname = "t-echo"; break;
        case MCRS_BOARD_HELTEC_T114:        bname = "t114"; break;
        case MCRS_BOARD_HELTEC_T096:        bname = "t096"; break;
        case MCRS_BOARD_HELTEC_MESH_POCKET: bname = "mesh-pocket"; break;
        default: break;
    }
    while (*bname && pos < cap) out[pos++] = (u8)*bname++;

    const char *rname = (info[4] == MCRS_ROLE_COMPANION) ? "/companion" : "/repeater";
    while (*rname && pos < cap) out[pos++] = (u8)*rname++;

    const char *cs = ", caps 0x";
    while (*cs && pos < cap) out[pos++] = (u8)*cs++;

    u32 caps = mc_rd_le32(info + 9);
    u32 started = 0;
    for (i32 sh = 28; sh >= 0; sh -= 4) {
        u32 nib = (caps >> sh) & 0xFu;
        if (started || nib || sh == 0) {
            started = 1;
            if (pos < cap) out[pos++] = (u8)hex[nib];
        }
    }
    if (pos < cap) out[pos++] = ')';
    return pos;
}
#endif
