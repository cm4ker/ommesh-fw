/* ============================================================================
 * MeshCore Shared Freestanding C — Minimal 4-Socket TCP Client/Server Engine
 * Portable across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */
#include "mc_net.h"

#define TCP_LOCAL_MSS 1200u
#define TCP_HTTP_IDLE_MS     60000u
#define TCP_TAKEOVER_IDLE_MS 15000u  /* another host may take a :5000 session silent this long */

static u32 tcp_build_seg(NetState *net, TcpSock *sk, u8 flags,
                         const u8 *data, u32 data_len, u8 *eth_out) {
    u32 opt_len = (flags & (u8)TCP_FLG_SYN) ? 4u : 0u;
    u32 hdr_len = (u32)TCP_HDR_LEN + opt_len;
    _nip_fill_eth_ip(net, 0, sk->rip, (u32)IP_PROTO_TCP, data_len + hdr_len, eth_out);
    u8 *th = eth_out + 34u;
    mc_wr_be16(th + 0u, sk->lport);
    mc_wr_be16(th + 2u, sk->rport);
    mc_wr_be32(th + 4u, sk->snd_nxt);
    mc_wr_be32(th + 8u, sk->rcv_nxt);
    th[12] = (u8)((hdr_len >> 2) << 4);
    th[13] = flags;
    u16 wnd = (sk->rcv_wnd != 0u) ? sk->rcv_wnd : 4096u;
    if (sk->lport == TCP_PORT_COMPANION && sk->role == TCP_ROLE_COMPANION)
        wnd = sk->rcv_wnd;
    mc_wr_be16(th + 14u, wnd);
    th[16] = 0u;    th[17] = 0u;
    th[18] = 0u;    th[19] = 0u;
    if (opt_len != 0u) {
        th[20] = 0x02u; /* TCP option: MSS */
        th[21] = 0x04u;
        th[22] = (u8)(TCP_LOCAL_MSS >> 8);
        th[23] = (u8)(TCP_LOCAL_MSS & 0xFFu);
    }
    if (data_len != 0u) memcpy(eth_out + 34u + hdr_len, data, data_len);

    u32 cs = mc_ip_l4_checksum(net->ip, sk->rip, (u32)IP_PROTO_TCP, th, data_len + hdr_len);
    mc_wr_be16(th + 16u, (u16)cs);

    sk->snd_nxt += data_len + ((flags & (TCP_FLG_SYN | TCP_FLG_FIN)) ? 1u : 0u);
    return data_len + 34u + hdr_len;
}

i32 mc_tcp_listen(NetState *net, u32 local_port, u32 role) {
    for (u32 i = 0; i < (u32)TCPSOCK_MAX; i++) {
        if (net->socks[i].state == (u8)TCP_ST_CLOSED) {
            memset(&net->socks[i], 0, sizeof(TcpSock));
            net->socks[i].state = (u8)TCP_ST_LISTEN;
            net->socks[i].role  = (u8)role;
            net->socks[i].flags = 0x02u; /* listener socket */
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
            u16 lport = (u16)((mc_net_rand32() & 0x3FFFu) | 0xC000u);
            for (u32 tries = 0u; tries < (u32)TCPSOCK_MAX; tries++) {
                u32 dup = 0u;
                for (u32 j = 0u; j < (u32)TCPSOCK_MAX; j++) {
                    if (j != i && net->socks[j].state != (u8)TCP_ST_CLOSED &&
                        net->socks[j].lport == lport) {
                        dup = 1u;
                        break;
                    }
                }
                if (!dup) break;
                lport = (u16)((((u32)lport + 1u) & 0x3FFFu) | 0xC000u);
            }
            sk->lport = lport;
            sk->rport = (u16)dst_port;
            sk->rip   = dst_ip_nbo;
            u32 isn   = mc_net_rand32();   /* unpredictable: no blind segment injection */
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
    if (sk->state != (u8)TCP_ST_ESTABLISHED && sk->state != (u8)TCP_ST_CLOSE_WAIT) return 0u;
    return tcp_build_seg(net, sk, (u8)(TCP_FLG_PSH | TCP_FLG_ACK), data, len, tx_out);
}

u32 mc_tcp_close(NetState *net, u32 sock_idx, u8 *tx_out) {
    if (sock_idx >= (u32)TCPSOCK_MAX) return 0u;
    TcpSock *sk = &net->socks[sock_idx];
    if (sk->state == (u8)TCP_ST_CLOSED) return 0u;
    if (sk->state == (u8)TCP_ST_CLOSE_WAIT) {
        u32 n = tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
        sk->state = (u8)TCP_ST_CLOSED;
        return n;
    }
    sk->state    = (u8)TCP_ST_FIN_WAIT1;
    sk->timer_ms = 0u;
    return tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
}

static void tcp_reap_sock(TcpSock *sk) {
    if (sk->flags & 0x02u) {
        sk->state    = (u8)TCP_ST_LISTEN;
        sk->rport    = 0u;
        sk->rip      = 0u;
        sk->flags    = 0x02u;
        sk->timer_ms = 0u;
    } else {
        sk->state    = (u8)TCP_ST_CLOSED;
        sk->flags    = 0u;
        sk->timer_ms = 0u;
    }
}

static u32 tcp_build_rst(NetState *net, u32 rip, u16 lport, u16 rport,
                         u32 seq, u32 ack, u8 *eth_out) {
    _nip_fill_eth_ip(net, 0, rip, (u32)IP_PROTO_TCP, (u32)TCP_HDR_LEN, eth_out);
    u8 *th = eth_out + 34u;
    mc_wr_be16(th + 0u, lport);
    mc_wr_be16(th + 2u, rport);
    mc_wr_be32(th + 4u, seq);
    mc_wr_be32(th + 8u, ack);
    th[12] = (u8)((TCP_HDR_LEN >> 2) << 4);
    th[13] = (u8)(TCP_FLG_RST | TCP_FLG_ACK);
    mc_wr_be16(th + 14u, 0u);
    th[16] = 0u; th[17] = 0u;
    th[18] = 0u; th[19] = 0u;
    u32 cs = mc_ip_l4_checksum(net->ip, rip, (u32)IP_PROTO_TCP, th, (u32)TCP_HDR_LEN);
    mc_wr_be16(th + 16u, (u16)cs);
    return 34u + (u32)TCP_HDR_LEN;
}

u32 mc_tcp_take_rst(NetState *net, u8 *tx_out) {
    if (!net || !tx_out || net->_pad[0] == 0u) return 0u;
    net->_pad[0] = 0u;
    u32 rip   = mc_rd_le32(net->_pad + 4u);
    u16 lport = mc_rd_be16(net->_pad + 8u);
    u16 rport = mc_rd_be16(net->_pad + 10u);
    u32 seq   = mc_rd_be32(net->_pad + 12u);
    u32 ack   = mc_rd_be32(net->_pad + 16u);
    return tcp_build_rst(net, rip, lport, rport, seq, ack, tx_out);
}

u32 mc_tcp_tick(NetState *net, u32 now_ms, u32 comp_idle_ms, u8 *tx_out) {
    u32 tx_len = mc_tcp_take_rst(net, tx_out);
    u32 ts = now_ms ? now_ms : 1u;
    for (u32 i = 0u; i < (u32)TCPSOCK_MAX; i++) {
        TcpSock *sk = &net->socks[i];
        u8 st = sk->state;
        if (st == (u8)TCP_ST_CLOSED || st == (u8)TCP_ST_LISTEN) continue;
        if (st == (u8)TCP_ST_SYN_RCVD || st == (u8)TCP_ST_FIN_WAIT1) {
            if (sk->timer_ms == 0u) {
                sk->timer_ms = ts;
            } else if ((u32)(now_ms - sk->timer_ms) >= 5000u) {
                tcp_reap_sock(sk);
            }
        } else if (st == (u8)TCP_ST_SYN_SENT) {
            if (sk->timer_ms == 0u) {
                sk->timer_ms = ts;
            } else if ((u32)(now_ms - sk->timer_ms) >= 15000u) {
                tcp_reap_sock(sk);
            }
        } else if (st == (u8)TCP_ST_CLOSE_WAIT) {
            if (sk->timer_ms == 0u) {
                sk->timer_ms = ts;
            } else if ((u32)(now_ms - sk->timer_ms) >= 10000u) {
                if (tx_out && tx_len == 0u) {
                    tx_len = tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
                }
                tcp_reap_sock(sk);
            }
        } else if (st == (u8)TCP_ST_ESTABLISHED && (sk->flags & 0x02u) &&
                   ((sk->role == (u8)TCP_ROLE_COMPANION && comp_idle_ms > 0u) ||
                    sk->role == (u8)TCP_ROLE_HTTP_OTA)) {
            /* A client that vanished without FIN must not hold the port until Wi-Fi restarts */
            u32 idle_ms = (sk->role == (u8)TCP_ROLE_HTTP_OTA) ? TCP_HTTP_IDLE_MS : comp_idle_ms;
            if (sk->timer_ms == 0u) {
                sk->timer_ms = ts;
            } else if ((u32)(now_ms - sk->timer_ms) >= idle_ms) {
                if (tx_out && tx_len == 0u) {
                    tx_len = tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
                }
                tcp_reap_sock(sk);
            }
        }
    }
    return tx_len;
}

u32 mc_tcp_resend_syn(NetState *net, u32 sock_idx, u8 *tx_out) {
    if (sock_idx >= (u32)TCPSOCK_MAX) return 0u;
    TcpSock *sk = &net->socks[sock_idx];
    if (sk->state != (u8)TCP_ST_SYN_SENT) return 0u;
    sk->snd_nxt = sk->snd_una;
    return tcp_build_seg(net, sk, (u8)TCP_FLG_SYN, 0, 0u, tx_out);
}

u32 mc_tcp_send_ack(NetState *net, u32 sock_idx, u8 *tx_out) {
    if (sock_idx >= (u32)TCPSOCK_MAX) return 0u;
    TcpSock *sk = &net->socks[sock_idx];
    if (sk->state != (u8)TCP_ST_ESTABLISHED && sk->state != (u8)TCP_ST_CLOSE_WAIT) return 0u;
    return tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
}

i32 mc_tcp_rx_ip(NetState *net, const u8 *eth, u32 eth_len, u32 now_ms,
                 u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out) {
    (void)now_ms;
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
        if (((sk->role == (u8)TCP_ROLE_COMPANION &&
              /* The same host reconnects at once; another one must not cut a live session */
              (sk->rip == src_ip || sk->state != (u8)TCP_ST_ESTABLISHED ||
               (u32)(now_ms - sk->timer_ms) >= TCP_TAKEOVER_IDLE_MS)) ||
             (sk->role == (u8)TCP_ROLE_HTTP_OTA &&
              (sk->state == (u8)TCP_ST_SYN_RCVD ||
               sk->state == (u8)TCP_ST_FIN_WAIT1 ||
               sk->state == (u8)TCP_ST_CLOSE_WAIT))) &&
            (rflags & (TCP_FLG_SYN | TCP_FLG_ACK)) == (u8)TCP_FLG_SYN) {
            if (sk->state == (u8)TCP_ST_ESTABLISHED && sk->rip != 0u) {
                /* Stash evicted peer for RST|ACK transmission before SYN|ACK takeover */
                net->_pad[0] = 1u;
                mc_wr_le32(net->_pad + 4u,  sk->rip);
                mc_wr_be16(net->_pad + 8u,  sk->lport);
                mc_wr_be16(net->_pad + 10u, sk->rport);
                mc_wr_be32(net->_pad + 12u, sk->snd_nxt);
                mc_wr_be32(net->_pad + 16u, sk->rcv_nxt);
            }
            sk->state = (u8)TCP_ST_LISTEN;
            match = (i32)i;
            break;
        }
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
        } else if ((u32)(rx_seq - sk->rcv_nxt) > 4096u) {
            return 0;
        }
        sk->state = (u8)TCP_ST_CLOSED;
        return 2;
    }

    if (sk->state == (u8)TCP_ST_LISTEN) {
        if (!(rflags & (u8)TCP_FLG_SYN)) return 0;
        sk->rport    = sport;
        if (dport == TCP_PORT_COMPANION && sk->role == TCP_ROLE_COMPANION)
            sk->rcv_wnd = MC_TCP_COMP_WINDOW;
        sk->rip      = src_ip;
        sk->rcv_nxt  = rx_seq + 1u;
        u32 isn      = mc_net_rand32();
        sk->snd_nxt  = isn;
        sk->snd_una  = isn;
        sk->flags   &= 0x02u;
        sk->timer_ms = now_ms ? now_ms : 1u;
        sk->state    = (u8)TCP_ST_SYN_RCVD;
        *tx_len_out  = tcp_build_seg(net, sk, (u8)(TCP_FLG_SYN | TCP_FLG_ACK), 0, 0u, tx_out);
        return 0;
    }

    if (sk->state == (u8)TCP_ST_SYN_SENT) {
        if ((rflags & (TCP_FLG_SYN | TCP_FLG_ACK)) != (u8)(TCP_FLG_SYN | TCP_FLG_ACK)) return 0;
        if (rx_ack != sk->snd_nxt) return 0;
        sk->snd_una  = rx_ack;
        sk->rcv_nxt  = rx_seq + 1u;
        sk->timer_ms = now_ms ? now_ms : 1u;
        sk->state    = (u8)TCP_ST_ESTABLISHED;
        *tx_len_out  = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
        return 3;
    }

    if (sk->state == (u8)TCP_ST_SYN_RCVD) {
        if ((rflags & (u8)(TCP_FLG_SYN | TCP_FLG_ACK)) == (u8)TCP_FLG_SYN) {
            /* Duplicate SYN from same peer (our SYN+ACK was lost on Wi-Fi): retransmit SYN+ACK */
            sk->rcv_nxt = rx_seq + 1u;
            sk->snd_nxt = sk->snd_una;
            *tx_len_out = tcp_build_seg(net, sk, (u8)(TCP_FLG_SYN | TCP_FLG_ACK), 0, 0u, tx_out);
            return 0;
        }
        if (!(rflags & (u8)TCP_FLG_ACK)) return 0;
        if (rx_ack != sk->snd_nxt) return 0;
        sk->snd_una  = rx_ack;
        sk->timer_ms = now_ms ? now_ms : 1u;
        sk->state    = (u8)TCP_ST_ESTABLISHED;
        if (pay_len == 0u) return 3;
        sk->flags  |= 0x01u; /* notify runtime of newly established conn with piggybacked data */
        goto deliver_data;
    }

    if (sk->state == (u8)TCP_ST_ESTABLISHED) {
        sk->timer_ms = now_ms ? now_ms : 1u;
        if ((rflags & (u8)TCP_FLG_ACK) &&
            (i32)(rx_ack - sk->snd_una) > 0 && (i32)(sk->snd_nxt - rx_ack) >= 0) {
            sk->snd_una = rx_ack;
        }
        if (pay_len != 0u) goto deliver_data;
        if (rflags & (u8)TCP_FLG_FIN) {
            if (rx_seq != sk->rcv_nxt) {
                *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
                return 0;
            }
            sk->rcv_nxt++;
            *tx_len_out = tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
            sk->state = (u8)TCP_ST_CLOSED;
            return 2;
        }
        return 0;
    }

    if (sk->state == (u8)TCP_ST_CLOSE_WAIT) {
        if ((rflags & (u8)TCP_FLG_ACK) &&
            (i32)(rx_ack - sk->snd_una) > 0 && (i32)(sk->snd_nxt - rx_ack) >= 0) {
            sk->snd_una = rx_ack;
        }
        if (pay_len != 0u || (rflags & (u8)TCP_FLG_FIN)) {
            *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
        }
        return 0;
    }

    if (sk->state == (u8)TCP_ST_FIN_WAIT1) {
        if (!(rflags & (u8)TCP_FLG_FIN)) return 0;
        if (rx_seq != sk->rcv_nxt) {
            *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
            return 0;
        }
        sk->rcv_nxt++;
        *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
        sk->state = (u8)TCP_ST_CLOSED;
        return 2;
    }
    return 0;

deliver_data:
    if (rx_seq != sk->rcv_nxt) {
        i32 overlap = (i32)(sk->rcv_nxt - rx_seq);
        if (overlap > 0 && (u32)overlap < pay_len) {
            /* Overlapping / coalesced retransmit: trim already-received prefix */
            pay     += (u32)overlap;
            pay_len -= (u32)overlap;
        } else if (overlap > 0 && (u32)overlap == pay_len && (rflags & (u8)TCP_FLG_FIN)) {
            /* Retransmitted payload whose FIN now lands exactly at rcv_nxt */
            sk->rcv_nxt++;
            *tx_len_out = tcp_build_seg(net, sk, (u8)(TCP_FLG_FIN | TCP_FLG_ACK), 0, 0u, tx_out);
            sk->state = (u8)TCP_ST_CLOSED;
            return 2;
        } else {
            *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
            return 0;
        }
    }
    if (dport == TCP_PORT_COMPANION && sk->role == TCP_ROLE_COMPANION) {
        if (pay_len > sk->rcv_wnd) {
            *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
            return 0;
        }
        sk->rcv_wnd -= (u16)pay_len;
    }
    memcpy(app_out, pay, pay_len);
    *app_len_out = pay_len;
    sk->rcv_nxt += pay_len;
    if (rflags & (u8)TCP_FLG_FIN) {
        sk->rcv_nxt++;
        sk->state    = (u8)TCP_ST_CLOSE_WAIT;
        sk->timer_ms = now_ms ? now_ms : 1u;
    }
    *tx_len_out = tcp_build_seg(net, sk, (u8)TCP_FLG_ACK, 0, 0u, tx_out);
    return 1;
}
