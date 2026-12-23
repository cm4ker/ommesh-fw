/* ============================================================================
 * Interactive Pure-ASM Companion Firmware Emulator (ARM, RV32, Xtensa)
 *
 * Links the ACTUAL pure-assembly crypto/, core/, proto/, ota/, ble/ modules
 * and drives the exact Companion binary framing ('<'/'>'), MCRS v2/v3 (0x70/0xE0),
 * OTA (0xF0..0xF6), BLE ATT/SMP (0xB0/0xB1), and Virtual LoRa TX/RX bus.
 * ============================================================================ */
#include "emu_hal.h"

/* Assembly Companion & BLE prototypes */
extern u32  mc_companion_handle_frame(void *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern u32  mc_companion_rx_packet(void *node, const void *pkt, u8 *push_out, void *reply_pkt);
extern u32  mc_companion_poll_iter_frame(u8 *out_frame);
extern void mc_companion_init_channels(void);
extern u32  mc_companion_ota_check_poll(void *node);
extern void mc_ble_init(void *host, const u8 *pub32, u32 passkey);
extern u32  mc_ble_handle_att(void *host, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern u32  mc_ble_handle_smp(void *host, u32 now_ms, const u8 *in, u32 in_len, u8 *out, u32 out_cap);

extern u8   g_comp_tx_pkt[];
extern u8   g_comp_txq[];
extern void mc_comp_txq_init(void *);
extern u32  mc_comp_txq_poll(void *, void *, u32, void *, const void *, const void *);

typedef struct {
    u32 (*duty)(void *, u32, u32, u32);
    u32 (*cad)(void);
    u32 (*tx)(const u8 *, u32);
    void (*rx)(void);
    void (*led)(u32);
    void (*log)(const u8 *, u32);
} EmuCompTxOps;

static ALIGN4 u8 g_node[NODE_STRUCT_SIZE];
static ALIGN4 u8 g_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_ack_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_ota_sess[4096];
static ALIGN4 u8 g_ble_host[1024];

/* Serial '<' frame parser state */
static u8  g_frm_in[300];
static u8  g_frm_out[300];
static u32 g_frm_state = 0;
static u32 g_frm_need  = 0;
static u32 g_frm_pos   = 0;

static const u8 DEFAULT_SEED[32] = {
    0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1A,0x1B,0x1C,0x1D,0x1E,0x1F,0x20,
    0x21,0x22,0x23,0x24,0x25,0x26,0x27,0x28,0x29,0x2A,0x2B,0x2C,0x2D,0x2E,0x2F,0x30
};

static void comp_tx_packet(const u8 *pkt) {
    u8 raw[260];
    i32 n = mc_packet_encode(pkt, raw);
    if (n > 0) {
        emu_send_radio_tx(g_node, raw, (u32)n);
    }
}

static u32 emu_queue_tx(const u8 *buf, u32 len) {
    emu_send_radio_tx(g_node, buf, len);
    return 0u;
}

static void comp_flush_pending_tx(void) {
    static const EmuCompTxOps ops = { .tx = emu_queue_tx };
    (void)mc_comp_txq_poll(g_comp_txq, g_node, emu_now_ms, 0, &ops, 0);
    u16 fl = rd_le16(g_node + NODE_OFF_FLAGS);
    if (fl & NODE_FLAG_TX_PENDING) {
        fl &= (u16)~NODE_FLAG_TX_PENDING;
        wr_le16(g_node + NODE_OFF_FLAGS, fl);
        comp_tx_packet(g_comp_tx_pkt);
    }
    if (fl & NODE_FLAG_ADVERT) {
        fl &= (u16)~NODE_FLAG_ADVERT;
        wr_le16(g_node + NODE_OFF_FLAGS, fl);
        if (mc_advert_build_packet(g_node, g_pkt)) {
            u8 h8[8];
            mc_packet_hash(g_pkt, h8);
            mc_seen_check_add(g_node + NODE_OFF_SEEN, h8);
            comp_tx_packet(g_pkt);
        }
    }
}

static void comp_dispatch_frame(void) {
    u32 plen = g_frm_need;
    u8  cmd  = g_frm_in[3];

    /* Flush any prior pending outbound packet before dispatching new command */
    comp_flush_pending_tx();

    if (cmd >= REQ_TYPE_OTA_BEGIN && cmd <= REQ_TYPE_OTA_MANIFEST) {
        g_frm_out[3] = cmd;
        u32 n = mc_ota_handle_req(g_ota_sess, cmd, g_frm_in + 4, plen - 1u, g_frm_out + 4, 255u);
        if (n > 0) {
            u32 tot = n + 1u;
            g_frm_out[0] = COMP_FRAME_OUT;
            g_frm_out[1] = (u8)(tot & 0xFFu);
            g_frm_out[2] = (u8)((tot >> 8) & 0xFFu);
            emu_send_serial(g_frm_out, tot + 3u);
        }
    } else if (cmd == 0xB0u) {
        u32 n = mc_ble_handle_att(g_ble_host, g_frm_in + 4, plen - 1u, g_frm_out + 3, 251u);
        if (n > 0) {
            g_frm_out[0] = COMP_FRAME_OUT;
            g_frm_out[1] = (u8)(n & 0xFFu);
            g_frm_out[2] = (u8)((n >> 8) & 0xFFu);
            emu_send_serial(g_frm_out, n + 3u);
        }
    } else if (cmd == 0xB1u) {
        u32 n = mc_ble_handle_smp(g_ble_host, emu_now_ms, g_frm_in + 4, plen - 1u, g_frm_out + 3, 128u);
        if (n > 0 && ((u8 *)g_ble_host)[BLE_OFF_LTK_FRESH]) ((u8 *)g_ble_host)[BLE_OFF_AUTH] = 1; /* no LL here */
        if (n > 0) {
            g_frm_out[0] = COMP_FRAME_OUT;
            g_frm_out[1] = (u8)(n & 0xFFu);
            g_frm_out[2] = (u8)((n >> 8) & 0xFFu);
            emu_send_serial(g_frm_out, n + 3u);
        }
    } else {
        u32 out_len = mc_companion_handle_frame(g_node, g_frm_in, plen + 3u, g_frm_out, sizeof(g_frm_out));
        if (out_len > 0) {
            emu_send_serial(g_frm_out, out_len);
        }
        /* Stream any contact iterator frames queued by CMD_GET_CONTACTS */
        for (u32 iter = 0; iter < 128u; iter++) {
            u32 ilen = mc_companion_poll_iter_frame(g_frm_out);
            if (ilen == 0) break;
            emu_send_serial(g_frm_out, ilen);
        }
    }

    /* Immediately transmit any LoRa packet queued by the command */
    comp_flush_pending_tx();
}

static void comp_feed_serial(const u8 *data, u32 len) {
    for (u32 i = 0; i < len; i++) {
        u8 b = data[i];
        if (g_frm_state == 0) {
            if (b == COMP_FRAME_IN) {
                g_frm_in[0] = b;
                g_frm_state = 1;
            }
        } else if (g_frm_state == 1) {
            g_frm_in[1] = b;
            g_frm_need = b;
            g_frm_state = 2;
        } else if (g_frm_state == 2) {
            g_frm_in[2] = b;
            g_frm_need |= ((u32)b << 8);
            if (g_frm_need == 0 || g_frm_need > 180u /* companion tracked send wrapper */) {
                /* Emit RESP_ERR(ERR_ILLEGAL_ARG) on malformed frame length?
                 * Mirror real firmware: reset framing state silently. */
                g_frm_state = 0;
            } else {
                g_frm_pos = 3;
                g_frm_state = 3;
            }
        } else {
            g_frm_in[g_frm_pos++] = b;
            if (g_frm_pos >= g_frm_need + 3u) {
                g_frm_state = 0;
                comp_dispatch_frame();
            }
        }
    }
}

static void comp_handle_radio_rx(const u8 *buf, u32 len) {
    /* [rssi_i8][snr_x4_i8][pkt_len][raw_pkt...] */
    if (len < 3u) return;
    i8 rssi_dbm = (i8)buf[0];
    i8 snr_x4   = (i8)buf[1];
    u32 pkt_len = buf[2];
    if (pkt_len == 0 || 3u + pkt_len > len) return;
    const u8 *raw = buf + 3u;

    /* 1. Emit PUSH_CODE_LOG_RX_DATA (0x88) before SeenTable filter, matching real firmware */
    if (pkt_len <= 173u) {
        u32 flen = pkt_len + 3u;
        g_frm_out[0] = COMP_FRAME_OUT;
        g_frm_out[1] = (u8)(flen & 0xFFu);
        g_frm_out[2] = (u8)((flen >> 8) & 0xFFu);
        g_frm_out[3] = PUSH_CODE_LOG_RX_DATA;
        g_frm_out[4] = (u8)snr_x4;
        g_frm_out[5] = (u8)rssi_dbm;
        memcpy(g_frm_out + 6, raw, pkt_len);
        emu_send_serial(g_frm_out, flen + 3u);
    }

    /* 2. Parse LoRa wire packet */
    if (!mc_packet_parse(raw, pkt_len, g_pkt)) return;
    g_pkt[PKT_OFF_SNR]  = (u8)snr_x4;
    g_pkt[PKT_OFF_RSSI] = (u8)(-(int)rssi_dbm);

    /* 3. Route check & dedup */
    u8 orig_plen = g_pkt[PKT_OFF_PATH_LEN];
    u32 route = mc_mesh_route_rx(g_node, g_pkt);
    if (route == ROUTE_DROP) return;
    u8 fwd_plen = g_pkt[PKT_OFF_PATH_LEN];
    g_pkt[PKT_OFF_PATH_LEN] = orig_plen;

    /* 4. Companion RX decrypt/queue/push/auto-ACK */
    memset(g_ack_pkt, 0, PKT_STRUCT_SIZE);
    u32 push_len = mc_companion_rx_packet(g_node, g_pkt, g_frm_out, g_ack_pkt);
    if (push_len > 0) {
        emu_send_serial(g_frm_out, push_len);
    }

    /* 5. Transmit auto-ACK if generated */
    if (rd_le16(g_ack_pkt + PKT_OFF_PAYLOAD_LEN) > 0) {
        comp_tx_packet(g_ack_pkt);
    }

    /* 6. Client-repeat forwarding if enabled */
    if (route >= ROUTE_FORWARD_FLOOD) {
        g_pkt[PKT_OFF_PATH_LEN] = fwd_plen;
        comp_tx_packet(g_pkt);
    }
}

int emu_main(void) {
    emu_node_init_defaults(g_node, DEFAULT_SEED, "EmuCompanion", MC_ADV_TYPE_CHAT);
    mc_comp_txq_init(g_comp_txq);
    mc_companion_init_channels();
    emu_ota_init(g_ota_sess);
    mc_ble_init(g_ble_host, g_node + NODE_OFF_PUB_KEY, 123456u);

    emu_send_ready(g_node, MC_ADV_TYPE_CHAT, emu_board_id);

    static u8 msg_buf[EMU_MAX_PAYLOAD];
    u8 mtype = 0;
    u32 mlen = 0;
    while (emu_bus_recv(&mtype, msg_buf, sizeof(msg_buf), &mlen) == 0) {
        switch (mtype) {
        case EMU_MSG_SER_IN:
            comp_feed_serial(msg_buf, mlen);
            break;
        case EMU_MSG_RADIO_RX:
            comp_handle_radio_rx(msg_buf, mlen);
            break;
        case EMU_MSG_TICK:
            if (mlen >= 8u) {
                emu_now_ms = rd_le32(msg_buf + 0);
                wr_le32(g_node + NODE_OFF_UPTIME_MS, emu_now_ms);
                wr_le32(g_node + NODE_OFF_RTC_SEC, rd_le32(msg_buf + 4));
            }
            mc_companion_ota_check_poll(g_node);
            comp_flush_pending_tx();
            emu_send_pong(emu_now_ms, rd_le32(g_node + NODE_OFF_RTC_SEC));
            break;
        case EMU_MSG_CONFIG:
            emu_apply_config(g_node, MC_ADV_TYPE_CHAT, msg_buf, mlen);
            mc_comp_txq_init(g_comp_txq);
            mc_companion_init_channels();
            mc_ble_init(g_ble_host, g_node + NODE_OFF_PUB_KEY, 123456u);
            g_frm_state = 0;
            emu_send_ready(g_node, MC_ADV_TYPE_CHAT, emu_board_id);
            break;
        case EMU_MSG_QUIT:
            return 0;
        default:
            break;
        }
    }
    return 0;
}
