/* ============================================================================
 * MeshCore Shared Freestanding C — Minimal 4-Socket TCP Client/Server Engine
 * Portable across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */
#include "mc_net.h"

#if defined(ARCH_XTENSA)
/* USB WRXD words 6..12. Count events only, never packet contents. */
enum { RX_DATA, RX_UNMATCHED, RX_BAD_SEQ, RX_DELIVERED, RX_FIN, RX_RST, RX_ACK };
static u32 g_tcp_comp_rx[7];
void mc_tcp_comp_rx_diag(u32 out[7]) {
    memcpy(out, g_tcp_comp_rx, sizeof(g_tcp_comp_rx));
}
#define COMP_RX_COUNT(i) do { if (dport == TCP_PORT_COMPANION) ++g_tcp_comp_rx[i]; } while (0)
#else
#define COMP_RX_COUNT(i) ((void)0)
#endif

static u32 tcp_build_seg(NetState *net, TcpSock *sk, u8 flags,
                         const u8 *data, u32 data_len, u8 *eth_out) {
    _nip_fill_eth_ip(net, 0, sk->rip, (u32)IP_PROTO_TCP, data_len + (u32)TCP_HDR_LEN, eth_out);
    u8 *th = eth_out + 34u;
    mc_wr_be16(th + 0u, sk->lport);
    mc_wr_be16(th + 2u, sk->rport);
    mc_wr_be32(th + 4u, sk->snd_nxt);
    mc_wr_be32(th + 8u, sk->rcv_nxt);
    th[12] = 0x50u;
    th[13] = flags;
    th[14] = 0x10u; th[15] = 0u; /* window = 4096 */
    th[16] = 0u;    th[17] = 0u;
    th[18] = 0u;    th[19] = 0u;
    if (data_len != 0u) memcpy(eth_out + 54u, data, data_len);

    u32 cs = mc_ip_l4_checksum(net->ip, sk->rip, (u32)IP_PROTO_TCP, th, data_len + (u32)TCP_HDR_LEN);
    mc_wr_be16(th + 16u, (u16)cs);

    sk->snd_nxt += data_len + ((flags & (TCP_FLG_SYN | TCP_FLG_FIN)) ? 1u : 0u);
    return data_len + 54u;
}

i32 mc_tcp_listen(NetState *net, u32 local_port, u32 role) {
    for (u32 i = 0; i < (u32)TCPSOCK_MAX; i++) {
        if (net->socks[i].state == (u8)TCP_ST_CLOSED) {
            memset(&net->socks[i], 0, sizeof(TcpSock));
            net->socks[i].state = (u8)TCP_ST_LISTEN;
            net->socks[i].role  = (u8)role;
            net->socks[i].lport = (u16)local_port;
            return (i32)i;
        }
    }
    return -1;
}

i32 mc_tcp_connect(NetState *net, u32 dst_ip_nbo, u32 dst_port, u32 role,
                   u8 *tx_out, u32 *tx_len_out) {
    *tx_len_out = 0u;
    for (u32 i = 0; i < (u32)TCPSOCK_MAX; i++) {
        if (net->socks[i].state == (u8)TCP_ST_CLOSED) {
            TcpSock *sk = &net->socks[i];
            memset(sk, 0, sizeof(*sk));
            sk->state = (u8)TCP_ST_SYN_SENT;
            sk->role  = (u8)role;
            sk->lport = (u16)((((u32)net->ip_id + net->sntp_epoch + i) & 0x3FFFu) | 0xC000u);
            sk->rport = (u16)dst_port;
            sk->rip   = dst_ip_nbo;
            u32 isn   = 0x10001000u + net->sntp_epoch + ((u32)net->ip_id << 12) + i;
            sk->snd_nxt = isn;
            sk->snd_una = isn;
            *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_SYN, 0, 0u, tx_out);
            return (i32)i;
        }
    }
    return -1;
}

u32 mc_tcp_send(NetState *net, u32 sock_idx, const u8 *data, u32 len, u8 *tx_out) {
    if (sock_idx >= (u32)TCPSOCK_MAX) return 0u;
    TcpSock *sk = &net->socks[sock_idx];
    if (sk->state != (u8)TCP_ST_ESTABLISHED) return 0u;
    return tcp_build_seg(net, sk, (u8)(TCP_FLG_PSH | TCP_FLG_ACK), data, len, tx_out);
}

u32 mc_tcp_companion_resend(NetState *net, u32 sock_idx, u32 seq,
                            const u8 *data, u32 len, u8 *tx_out) {
    if (sock_idx >= (u32)TCPSOCK_MAX) return 0u;
    TcpSock retransmit = net->socks[sock_idx];
    if (retransmit.state != (u8)TCP_ST_ESTABLISHED ||
        retransmit.role != TCP_ROLE_COMPANION || !len) return 0u;
    retransmit.snd_nxt = seq;
    return tcp_build_seg(net, &retransmit, (u8)(TCP_FLG_PSH | TCP_FLG_ACK), data, len, tx_out);
}

/* TCP keepalive: empty ACK one byte below the current send sequence. */
u32 mc_tcp_companion_probe(NetState *net, u32 sock_idx, u8 *tx_out) {
    if (sock_idx >= (u32)TCPSOCK_MAX) return 0u;
    TcpSock probe = net->socks[sock_idx];
    if (probe.state != (u8)TCP_ST_ESTABLISHED || probe.role != TCP_ROLE_COMPANION) return 0u;
    probe.snd_nxt = probe.snd_una - 1u;
    return tcp_build_seg(net, &probe, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
}

u32 mc_tcp_close(NetState *net, u32 sock_idx, u8 *tx_out) {
    if (sock_idx >= (u32)TCPSOCK_MAX) return 0u;
    TcpSock *sk = &net->socks[sock_idx];
    if (sk->state == (u8)TCP_ST_CLOSED) return 0u;
    sk->state = (u8)TCP_ST_FIN_WAIT1;
    return tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
}

i32 mc_tcp_rx_ip(NetState *net, const u8 *eth, u32 eth_len, u32 now_ms,
                 u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out) {
    if (eth_len < 54u) return 0;

    /* Validate IPv4 header version, IHL, non-fragmented, and total length within eth_len */
    if ((eth[14] >> 4) != 4u) return 0;
    u32 ip_ihl = ((u32)(eth[14] & 0x0Fu)) << 2;
    if (ip_ihl < 20u || 14u + ip_ihl + 20u > eth_len) return 0;
    if ((mc_rd_be16(eth + 20u) & 0x3FFFu) != 0u) return 0; /* drop IP fragments */
    u32 ip_tot = (u32)mc_rd_be16(eth + 16u);
    if (ip_tot < ip_ihl + 20u || 14u + ip_tot > eth_len) return 0;

    u32 tcp_off = 14u + ip_ihl;
    u32 th_len  = ((u32)(eth[tcp_off + 12u] >> 4)) << 2;
    if (th_len < 20u || ip_ihl + th_len > ip_tot || tcp_off + th_len > eth_len) return 0;
    u32 pay_len = ip_tot - ip_ihl - th_len;
    if (pay_len > 1460u) return 0;

    u32 src_ip = mc_rd_le32(eth + 26u);
    u16 sport  = mc_rd_be16(eth + tcp_off + 0u);
    u16 dport  = mc_rd_be16(eth + tcp_off + 2u);
    u8  rflags = eth[tcp_off + 13u];

    i32 match = -1;
    for (u32 i = 0; i < (u32)TCPSOCK_MAX; i++) {
        TcpSock *sk = &net->socks[i];
        if (sk->state == (u8)TCP_ST_CLOSED || sk->lport != dport) continue;
        if (sk->state == (u8)TCP_ST_LISTEN) {
            match = (i32)i;
            continue;
        }
        if (sk->rport == sport && sk->rip == src_ip) {
            match = (i32)i;
            break;
        }
        if (((sk->role == (u8)TCP_ROLE_COMPANION && !(sk->user_state & WIFI_APP_RS_SOCKET)) ||
             (sk->role == (u8)TCP_ROLE_HTTP_OTA && sk->state == (u8)TCP_ST_FIN_WAIT1)) &&
            (rflags & (TCP_FLG_SYN | TCP_FLG_ACK)) == (u8)TCP_FLG_SYN) {
            sk->state = (u8)TCP_ST_LISTEN;
            match = (i32)i;
            break;
        }
    }
    if (pay_len) {
        COMP_RX_COUNT(RX_DATA);
        if (match < 0 || net->socks[match].state == TCP_ST_LISTEN)
            COMP_RX_COUNT(RX_UNMATCHED);
    }
    if (match < 0) return 0;
    if (app_sock_out) *app_sock_out = (u32)match;

    TcpSock *sk = &net->socks[match];
    u32 rx_seq  = mc_rd_be32(eth + tcp_off + 4u);
    u32 rx_ack  = mc_rd_be32(eth + tcp_off + 8u);
    const u8 *pay = eth + tcp_off + th_len;

    if (rflags & (u8)TCP_FLG_RST) {
        if (sk->state == (u8)TCP_ST_LISTEN) return 0;
        if (sk->state == (u8)TCP_ST_SYN_SENT) {
            if (!(rflags & (u8)TCP_FLG_ACK) || rx_ack != sk->snd_nxt) return 0;
        } else if (rx_seq != sk->rcv_nxt) {
            return 0;
        }
        COMP_RX_COUNT(RX_RST);
        sk->state = (u8)TCP_ST_CLOSED;
        return 2;
    }

    if (sk->state == (u8)TCP_ST_LISTEN) {
        if (!(rflags & (u8)TCP_FLG_SYN)) return 0;
        sk->rport   = sport;
        sk->rip     = src_ip;
        sk->user_state = 0u; /* per-connection application state */
        sk->rcv_nxt = rx_seq + 1u;
        u32 isn     = 0x20002000u ^ now_ms ^ (net->sntp_epoch << 7) ^ ((u32)net->ip_id << 16) ^ rx_seq;
        sk->snd_nxt = isn;
        sk->snd_una = isn;
        sk->app_last_rx_ms = now_ms;
        sk->app_probe_ms = now_ms;
        sk->state   = (u8)TCP_ST_SYN_RCVD;
        *tx_len_out = tcp_build_seg(net, sk, (u8)(TCP_FLG_SYN | TCP_FLG_ACK), 0, 0u, tx_out);
        return 0;
    }

    if (sk->state == (u8)TCP_ST_SYN_SENT) {
        if ((rflags & (TCP_FLG_SYN | TCP_FLG_ACK)) != (u8)(TCP_FLG_SYN | TCP_FLG_ACK)) return 0;
        if (rx_ack != sk->snd_nxt) return 0;
        sk->snd_una = rx_ack;
        sk->rcv_nxt = rx_seq + 1u;
        sk->state   = (u8)TCP_ST_ESTABLISHED;
        *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
        return 3;
    }

    if (sk->state == (u8)TCP_ST_SYN_RCVD) {
        /* A client repeats its SYN if our first SYN-ACK was lost. Resend the
         * same SYN-ACK without consuming another sequence number. */
        if ((rflags & (TCP_FLG_SYN | TCP_FLG_ACK | TCP_FLG_FIN)) == (u8)TCP_FLG_SYN &&
            pay_len == 0u && rx_seq + 1u == sk->rcv_nxt) {
            TcpSock retransmit = *sk;
            retransmit.snd_nxt = sk->snd_una;
            *tx_len_out = tcp_build_seg(net, &retransmit, (u8)(TCP_FLG_SYN | TCP_FLG_ACK),
                                       0, 0u, tx_out);
            return 0;
        }
        if (!(rflags & (u8)TCP_FLG_ACK)) return 0;
        if (rx_ack != sk->snd_nxt) return 0;
        sk->snd_una = rx_ack;
        sk->state   = (u8)TCP_ST_ESTABLISHED;
        sk->app_last_rx_ms = now_ms;
        sk->app_probe_ms = now_ms;
        if (pay_len == 0u) return 3;
        goto deliver_data;
    }

    if (sk->state == (u8)TCP_ST_ESTABLISHED) {
        if (sk->role == TCP_ROLE_COMPANION && (rflags & TCP_FLG_ACK) &&
            (i32)(rx_ack - sk->snd_una) >= 0 && (i32)(sk->snd_nxt - rx_ack) >= 0) {
            if (rx_seq == sk->rcv_nxt) {
                COMP_RX_COUNT(RX_ACK);
                sk->app_last_rx_ms = now_ms;
                sk->app_probe_ms = now_ms;
            } else if (rx_seq + 1u == sk->rcv_nxt && rflags == TCP_FLG_ACK && pay_len == 0u) {
#if defined(ARCH_XTENSA)
                /* The peer's keepalive is also proof of life. It does not
                 * advance either sequence number or acknowledge our data. */
                if (sk->user_state & WIFI_APP_RS_SOCKET) {
                    sk->app_last_rx_ms = now_ms;
                    sk->app_probe_ms = now_ms;
                }
#endif
                *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
                return 0;
            }
        }
        if (sk->role != TCP_ROLE_COMPANION ||
            ((rflags & TCP_FLG_ACK) && rx_seq == sk->rcv_nxt &&
             (i32)(rx_ack - sk->snd_una) >= 0 && (i32)(sk->snd_nxt - rx_ack) >= 0)) {
            sk->snd_una = rx_ack;
        }
        if (pay_len != 0u) goto deliver_data;
        if (rflags & (u8)TCP_FLG_FIN) {
            if (rx_seq != sk->rcv_nxt) return 0;
            COMP_RX_COUNT(RX_FIN);
            sk->rcv_nxt++;
            *tx_len_out = tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
            sk->state = (u8)TCP_ST_CLOSED;
            return 2;
        }
        return 0;
    }

    if (sk->state == (u8)TCP_ST_FIN_WAIT1) {
        if (!(rflags & (u8)TCP_FLG_FIN)) return 0;
        if (rx_seq != sk->rcv_nxt) return 0;
        sk->rcv_nxt++;
        *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
        sk->state = (u8)TCP_ST_CLOSED;
        return 2;
    }
    return 0;

deliver_data:
    if (rx_seq != sk->rcv_nxt) {
        COMP_RX_COUNT(RX_BAD_SEQ);
        *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
        return 0;
    }
    COMP_RX_COUNT(RX_DELIVERED);
    memcpy(app_out, pay, pay_len);
    *app_len_out = pay_len;
    sk->rcv_nxt += pay_len;
    if (rflags & (u8)TCP_FLG_FIN) {
        COMP_RX_COUNT(RX_FIN);
        sk->rcv_nxt++;
        sk->state = (u8)TCP_ST_CLOSED;
    }
    *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
    return 1;
}
