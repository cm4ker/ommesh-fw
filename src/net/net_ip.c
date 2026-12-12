/* ============================================================================
 * MeshCore Shared Freestanding C — Minimal IPv4 / ARP / ICMP / UDP / DHCP / DNS / SNTP
 * Portable across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */
#include "mc_net.h"

__attribute__((weak))
extern i32 mc_tcp_rx_ip(NetState *net, const u8 *eth, u32 eth_len, u32 now_ms,
                        u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out);

static const u8 k_eth_bcast[6]   = { 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
static const u8 k_dhcp_magic[4]  = { 0x63u, 0x82u, 0x53u, 0x63u };

u32 mc_ip_checksum(const u8 *buf, u32 len) {
    u32 sum = 0u;
    while (len >= 2u) {
        sum += ((u32)buf[0] << 8) | buf[1];
        buf += 2u;
        len -= 2u;
    }
    if (len != 0u) sum += (u32)buf[0] << 8;
    while (sum >> 16) sum = (sum & 0xFFFFu) + (sum >> 16);
    return (~sum) & 0xFFFFu;
}

static inline u32 bswap32(u32 x) {
    return ((x & 0xFFu) << 24) | ((x & 0xFF00u) << 8) |
           ((x >> 8) & 0xFF00u) | (x >> 24);
}

u32 mc_ip_l4_checksum(u32 src_ip_nbo, u32 dst_ip_nbo, u32 proto, const u8 *seg, u32 seg_len) {
    u32 s = bswap32(src_ip_nbo);
    u32 d = bswap32(dst_ip_nbo);
    u32 sum = (s >> 16) + (s & 0xFFFFu) + (d >> 16) + (d & 0xFFFFu) + proto + seg_len;
    while (seg_len >= 2u) {
        sum += ((u32)seg[0] << 8) | seg[1];
        seg += 2u;
        seg_len -= 2u;
    }
    if (seg_len != 0u) sum += (u32)seg[0] << 8;
    while (sum >> 16) sum = (sum & 0xFFFFu) + (sum >> 16);
    return (~sum) & 0xFFFFu;
}

void mc_net_init(NetState *net, const u8 *mac6, u32 is_ap) {
    memset(net, 0, sizeof(*net));
    memcpy(net->mac, mac6, 6u);
    net->is_ap    = (u8)is_ap;
    net->dhcp_xid = mc_rd_le32(mac6 + 2u) ^ 0x4D430001u;
    if (is_ap) {
        net->ip           = 0x0104A8C0u; /* 192.168.4.1 */
        net->gw           = 0x0104A8C0u;
        net->dns          = 0x0104A8C0u;
        net->mask         = 0x00FFFFFFu;
        net->ap_next_host = 2u;
        net->dhcp_state   = (u8)DHCP_ST_BOUND;
    } else {
        net->dhcp_state   = (u8)DHCP_ST_DISCOVER;
    }
}

void mc_net_restart_dhcp(NetState *net, u32 entropy) {
    if (net->is_ap) return;
    net->dhcp_xid += (entropy | 1u);
    net->dhcp_state = (u8)DHCP_ST_DISCOVER;
    net->dhcp_offer = net->dhcp_srv = net->ip = net->mask = net->gw = net->dns = 0u;
    net->dns_result = 0u;
    memset(net->arp, 0, sizeof(net->arp));
}

#if defined(ARCH_XTENSA)
/* A local Companion probe needs the phone's MAC. Falling back to the
 * gateway after an unrelated ARP broadcast can silently lose the probe. */
static u32 arp_live_companion(const NetState *net, u32 ip) {
    if (net->is_ap || net->dhcp_state != DHCP_ST_BOUND || !net->ip || !net->mask ||
        !ip || ip == net->ip || (ip & net->mask) != (net->ip & net->mask) ||
        !(ip & ~net->mask) || (ip & ~net->mask) == ~net->mask) return 0u;
    for (u32 i = 0u; i < TCPSOCK_MAX; ++i) {
        const TcpSock *sk = &net->socks[i];
        if (sk->role == TCP_ROLE_COMPANION && sk->lport == TCP_PORT_COMPANION &&
            sk->rip == ip && (sk->user_state & WIFI_APP_BITS) &&
            (sk->state == TCP_ST_SYN_RCVD || sk->state == TCP_ST_ESTABLISHED)) return 1u;
    }
    return 0u;
}

/* Find a spare away from slot zero. Prefer unused space before eviction. */
static u32 arp_spare_slot(const NetState *net) {
    u32 victim = ARP_TBL_MAX;
    for (u32 i = 1u; i < ARP_TBL_MAX; ++i) {
        const ArpEntry *e = &net->arp[i];
        if (!e->valid) return i;
        if (e->ip != net->gw && !arp_live_companion(net, e->ip)) victim = i;
    }
    return victim;
}
#endif

void mc_net_arp_update(NetState *net, u32 ip_nbo, const u8 *mac6) {
    /* Pin default gateway in slot 0 */
    if (net->gw != 0u && ip_nbo == net->gw) {
#if defined(ARCH_XTENSA)
        /* A SYN can arrive before the first reply to our gateway ARP. */
        if (net->arp[0].valid && net->arp[0].ip != ip_nbo &&
            arp_live_companion(net, net->arp[0].ip)) {
            u32 dst = arp_spare_slot(net);
            if (dst < ARP_TBL_MAX) net->arp[dst] = net->arp[0];
        }
#endif
        net->arp[0].ip    = ip_nbo;
        net->arp[0].valid = 1u;
        memcpy(net->arp[0].mac, mac6, 6u);
        return;
    }
    i32 free_slot = -1;
    for (u32 i = 0; i < (u32)ARP_TBL_MAX; i++) {
        if (!net->arp[i].valid) {
            if (free_slot < 0) free_slot = (i32)i;
        } else if (net->arp[i].ip == ip_nbo) {
            memcpy(net->arp[i].mac, mac6, 6u);
            return;
        }
    }
    u32 idx = (free_slot >= 0) ? (u32)free_slot : ((net->gw != 0u && net->arp[0].ip == net->gw) ? 3u : 0u);
#if defined(ARCH_XTENSA)
    if (free_slot < 0 && arp_live_companion(net, net->arp[idx].ip)) {
        idx = arp_spare_slot(net);
        if (idx == ARP_TBL_MAX) return;
    }
#endif
    net->arp[idx].ip    = ip_nbo;
    net->arp[idx].valid = 1u;
    memcpy(net->arp[idx].mac, mac6, 6u);
}

const u8 *mc_net_arp_lookup(NetState *net, u32 ip_nbo) {
    for (u32 i = 0; i < (u32)ARP_TBL_MAX; i++) {
        if (net->arp[i].valid && net->arp[i].ip == ip_nbo) return net->arp[i].mac;
    }
    return 0;
}

u32 mc_net_build_arp_req(NetState *net, u32 target_ip_nbo, u8 *eth_out) {
    memcpy(eth_out + 0u, k_eth_bcast, 6u);
    memcpy(eth_out + 6u, net->mac,    6u);
    mc_wr_be16(eth_out + 12u, (u16)ETHERTYPE_ARP);
    mc_wr_be16(eth_out + 14u, 1u);
    mc_wr_be16(eth_out + 16u, 0x0800u);
    eth_out[18] = 6u; eth_out[19] = 4u;
    mc_wr_be16(eth_out + 20u, (u16)ARP_OP_REQUEST);
    memcpy(eth_out + 22u, net->mac, 6u);
    mc_wr_le32(eth_out + 28u, net->ip);
    memset(eth_out + 32u, 0, 6u);
    mc_wr_le32(eth_out + 38u, target_ip_nbo);
    return 42u;
}

void _nip_fill_eth_ip(NetState *net, const u8 *dst_mac, u32 dst_ip, u32 proto, u32 l4_len, u8 *eth_out) {
    if (!dst_mac) {
        if (dst_ip != 0xFFFFFFFFu) {
            dst_mac = mc_net_arp_lookup(net, dst_ip);
            if (!dst_mac) dst_mac = mc_net_arp_lookup(net, net->gw);
        }
        if (!dst_mac) dst_mac = k_eth_bcast;
    }
    memcpy(eth_out + 0u, dst_mac,  6u);
    memcpy(eth_out + 6u, net->mac, 6u);
    mc_wr_be16(eth_out + 12u, (u16)ETHERTYPE_IPV4);

    u8 *ip = eth_out + 14u;
    ip[0] = 0x45u; ip[1] = 0u;
    mc_wr_be16(ip + 2u, (u16)(l4_len + (u32)IP_HDR_LEN));
    net->ip_id++;
    mc_wr_be16(ip + 4u, net->ip_id);
    ip[6] = 0u; ip[7] = 0u;
    ip[8] = 64u;
    ip[9] = (u8)proto;
    ip[10] = 0u; ip[11] = 0u;
    mc_wr_le32(ip + 12u, net->ip);
    mc_wr_le32(ip + 16u, dst_ip);
    u32 cs = mc_ip_checksum(ip, (u32)IP_HDR_LEN);
    mc_wr_be16(ip + 10u, (u16)cs);
}

u32 mc_net_build_udp(NetState *net, const u8 *dst_mac, u32 dst_ip,
                     u32 sport, u32 dport, const u8 *pay, u32 plen, u8 *eth_out) {
    _nip_fill_eth_ip(net, dst_mac, dst_ip, (u32)IP_PROTO_UDP, plen + (u32)UDP_HDR_LEN, eth_out);
    u8 *uh = eth_out + 34u;
    mc_wr_be16(uh + 0u, (u16)sport);
    mc_wr_be16(uh + 2u, (u16)dport);
    mc_wr_be16(uh + 4u, (u16)(plen + (u32)UDP_HDR_LEN));
    uh[6] = 0u; uh[7] = 0u;
    memcpy(eth_out + 42u, pay, plen);
    u32 cs = mc_ip_l4_checksum(net->ip, dst_ip, (u32)IP_PROTO_UDP, uh, plen + (u32)UDP_HDR_LEN);
    if (cs == 0u) cs = 0xFFFFu;
    mc_wr_be16(uh + 6u, (u16)cs);
    return plen + 42u;
}

u32 mc_net_build_dhcp(NetState *net, u32 msg_type, u8 *eth_out) {
    u8 dhcp[300];
    memset(dhcp, 0, sizeof(dhcp));
    dhcp[0] = 1u; dhcp[1] = 1u; dhcp[2] = 6u;
    mc_wr_le32(dhcp + 4u, net->dhcp_xid);
    /* RFC 2131 section 4.1. The request itself remains a broadcast.
     * Our DHCP input accepts a reply to yiaddr before the lease binds. */
    dhcp[10] = net->dhcp_unicast_reply ? 0u : 0x80u;
    memcpy(dhcp + 28u, net->mac, 6u);
    memcpy(dhcp + 236u, k_dhcp_magic, 4u);
    dhcp[240] = 53u; dhcp[241] = 1u; dhcp[242] = (u8)msg_type;
    u8 *p = dhcp + 243u;
    if (msg_type == (u32)DHCP_MSG_REQUEST) {
        p[0] = 50u; p[1] = 4u; mc_wr_le32(p + 2u, net->dhcp_offer); p += 6u;
        p[0] = 54u; p[1] = 4u; mc_wr_le32(p + 2u, net->dhcp_srv);   p += 6u;
    }
    p[0] = 55u; p[1] = 3u; p[2] = 1u; p[3] = 3u; p[4] = 6u; p[5] = 255u;
    return mc_net_build_udp(net, k_eth_bcast, 0xFFFFFFFFu,
                            (u32)UDP_PORT_DHCP_CLI, (u32)UDP_PORT_DHCP_SRV,
                            dhcp, sizeof(dhcp), eth_out);
}

u32 mc_net_build_dns_to(NetState *net, u32 dns_ip_nbo, const u8 *host, u32 host_len, u8 *eth_out) {
    u8 dns[128];
    memset(dns, 0, sizeof(dns));
    net->dns_xid++;
    mc_wr_be16(dns + 0u, net->dns_xid);
    dns[2] = 1u; dns[5] = 1u;

    u8 *lptr = dns + 12u;
    u8 *wptr = dns + 13u;
    u8 llen = 0u;
    for (u32 i = 0; i < host_len && (u32)(wptr - dns) < 120u; i++) {
        if (host[i] == '.') {
            *lptr = llen;
            lptr = wptr++;
            llen = 0u;
        } else {
            *wptr++ = host[i];
            llen++;
        }
    }
    *lptr = llen;
    *wptr++ = 0u;
    *wptr++ = 0u; *wptr++ = 1u; /* QTYPE = A */
    *wptr++ = 0u; *wptr++ = 1u; /* QCLASS = IN */

    u32 dst_dns = dns_ip_nbo;
    if (dst_dns == 0u) dst_dns = net->dns;
    if (dst_dns == 0u) dst_dns = net->gw;
    if (dst_dns == 0u) dst_dns = 0x08080808u;

    net->dns_status = 1u;
    return mc_net_build_udp(net, 0, dst_dns, 53001u, (u32)UDP_PORT_DNS,
                            dns, (u32)(wptr - dns), eth_out);
}

u32 mc_net_build_dns(NetState *net, const u8 *host, u32 host_len, u8 *eth_out) {
    return mc_net_build_dns_to(net, net->dns, host, host_len, eth_out);
}

u32 mc_net_build_sntp(NetState *net, u32 server_ip_nbo, u8 *eth_out) {
    u8 ntp[48];
    memset(ntp, 0, sizeof(ntp));
    ntp[0] = 0x23u;
    return mc_net_build_udp(net, 0, server_ip_nbo, 12301u, (u32)UDP_PORT_SNTP,
                            ntp, sizeof(ntp), eth_out);
}

i32 mc_net_rx_eth(NetState *net, const u8 *eth, u32 len, u32 now_ms,
                  u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out) {
    *tx_len_out  = 0u;
    *app_len_out = 0u;
    if (len < (u32)ETH_HDR_LEN) return 0;

    u16 etype = mc_rd_be16(eth + 12u);
    if (etype == (u16)ETHERTYPE_ARP) {
        if (len < (u32)(ETH_HDR_LEN + ARP_PKT_LEN)) return 0;
        mc_net_arp_update(net, mc_rd_le32(eth + 28u), eth + 22u);
        if (mc_rd_be16(eth + 20u) != (u16)ARP_OP_REQUEST) return 0;
        if (net->ip == 0u || mc_rd_le32(eth + 38u) != net->ip) return 0;

        memcpy(tx_out + 0u,  eth + 6u,  6u);
        memcpy(tx_out + 6u,  net->mac,  6u);
        mc_wr_be16(tx_out + 12u, (u16)ETHERTYPE_ARP);
        memcpy(tx_out + 14u, eth + 14u, 6u);
        mc_wr_be16(tx_out + 20u, (u16)ARP_OP_REPLY);
        memcpy(tx_out + 22u, net->mac,  6u);
        mc_wr_le32(tx_out + 28u, net->ip);
        memcpy(tx_out + 32u, eth + 22u, 6u);
        memcpy(tx_out + 38u, eth + 28u, 4u);
        *tx_len_out = 42u;
        return 0;
    }

    if (etype != (u16)ETHERTYPE_IPV4 || len < (u32)(ETH_HDR_LEN + IP_HDR_LEN)) return 0;

    u32 src_ip = mc_rd_le32(eth + 26u);
    u32 dst_ip = mc_rd_le32(eth + 30u);
    if (src_ip != 0u &&
        (src_ip == net->gw || src_ip == net->dns || (net->ip != 0u && dst_ip == net->ip))) {
        mc_net_arp_update(net, src_ip, eth + 6u);
    }

    u8 proto = eth[23];
    if (proto == (u8)IP_PROTO_ICMP) {
        if (len < 42u || eth[34] != (u8)ICMP_ECHO_REQUEST || dst_ip != net->ip) return 0;
        memcpy(tx_out, eth, len);
        memcpy(tx_out + 0u,  eth + 6u,  6u);
        memcpy(tx_out + 6u,  net->mac,  6u);
        memcpy(tx_out + 26u, eth + 30u, 4u);
        memcpy(tx_out + 30u, eth + 26u, 4u);
        tx_out[24] = 0u; tx_out[25] = 0u;
        mc_wr_be16(tx_out + 24u, (u16)mc_ip_checksum(tx_out + 14u, 20u));
        tx_out[34] = 0u; tx_out[36] = 0u; tx_out[37] = 0u;
        mc_wr_be16(tx_out + 36u, (u16)mc_ip_checksum(tx_out + 34u, len - 34u));
        *tx_len_out = len;
        return 0;
    }

    if (proto == (u8)IP_PROTO_UDP) {
        if (len < 42u) return 0;
        u16 sport = mc_rd_be16(eth + 34u);
        u16 dport = mc_rd_be16(eth + 36u);

        if (dport == (u16)UDP_PORT_DHCP_CLI) {
            if (len < 42u + 244u || mc_rd_le32(eth + 46u) != net->dhcp_xid ||
                net->is_ap || net->dhcp_state == DHCP_ST_BOUND) return 0;
            /* Parse options into a candidate. A delayed OFFER, a second
             * server or a mismatched ACK must not overwrite live settings. */
            u32 mask = net->mask, gw = net->gw, dns = net->dns, server = 0u;
            u8 msg_type = 0u;
            const u8 *p = eth + 282u, *end = eth + len;
            while (p < end) {
                u8 opt = *p;
                if (opt == 255u) break;
                if (opt == 0u) { p++; continue; }
                if ((u32)(end - p) < 2u) return 0;
                u8 olen = p[1];
                if ((u32)(end - p) < 2u + olen) return 0;
                if (opt == 53u && olen >= 1u)      msg_type = p[2];
                else if (opt == 1u && olen >= 4u)  mask   = mc_rd_le32(p + 2u);
                else if (opt == 3u && olen >= 4u)  gw     = mc_rd_le32(p + 2u);
                else if (opt == 6u && olen >= 4u)  dns    = mc_rd_le32(p + 2u);
                else if (opt == 54u && olen >= 4u) server = mc_rd_le32(p + 2u);
                p += 2u + olen;
            }
            if (net->dhcp_state == DHCP_ST_REQUEST) {
                u32 wrong_server = server && net->dhcp_srv && server != net->dhcp_srv;
                if (msg_type == DHCP_MSG_ACK &&
                    (wrong_server || !net->dhcp_offer || mc_rd_le32(eth + 58u) != net->dhcp_offer)) {
                    ++net->dhcp_ack_rejected;
                    return 0;
                }
                if (wrong_server) return 0;
            }
            /* A NAK rejects the pending offer, not an already bound lease.
             * Ignore unrelated or obsolete transactions (XID checked above). */
            if (msg_type == 6u && net->dhcp_state == DHCP_ST_REQUEST) {
                mc_net_restart_dhcp(net, now_ms);
                net->dhcp_ms = now_ms;
                *tx_len_out = mc_net_build_dhcp(net, (u32)DHCP_MSG_DISCOVER, tx_out);
                return 3;
            }
            if (msg_type == (u8)DHCP_MSG_OFFER && net->dhcp_state == DHCP_ST_DISCOVER) {
                if (!mc_rd_le32(eth + 58u) || !server) return 0;
                net->dhcp_srv = server;
                net->mask = mask;
                net->gw = gw;
                net->dns = dns;
                net->dhcp_offer = mc_rd_le32(eth + 58u);
                net->dhcp_state = (u8)DHCP_ST_REQUEST;
                *tx_len_out = mc_net_build_dhcp(net, (u32)DHCP_MSG_REQUEST, tx_out);
                return 3;
            }
            if (msg_type == (u8)DHCP_MSG_ACK && net->dhcp_state == DHCP_ST_REQUEST) {
                net->mask = mask;
                net->gw = gw;
                net->dns = dns;
                net->ip         = mc_rd_le32(eth + 58u);
                net->dhcp_state = (u8)DHCP_ST_BOUND;
                return 3;
            }
            return 0;
        }

        if (dport == (u16)UDP_PORT_DHCP_SRV) {
            if (!net->is_ap || len < 42u + 244u) return 0;
            u8 msg_type = 0u;
            const u8 *p = eth + 282u, *end = eth + len;
            while (p < end) {
                u8 opt = *p;
                if (opt == 255u) break;
                if (opt == 0u) { p++; continue; }
                if (p + 2u > end) break;
                u8 olen = p[1];
                if (opt == 53u && p + 3u <= end) { msg_type = p[2]; break; }
                p += 2u + olen;
            }
            u8 rsp_type;
            if (msg_type == (u8)DHCP_MSG_DISCOVER)     rsp_type = (u8)DHCP_MSG_OFFER;
            else if (msg_type == (u8)DHCP_MSG_REQUEST) rsp_type = (u8)DHCP_MSG_ACK;
            else return 0;

            u32 yiaddr = 0x0004A8C0u | ((u32)net->ap_next_host << 24);
            u8 rsp[276];
            memset(rsp, 0, sizeof(rsp));
            rsp[0] = 2u; rsp[1] = 1u; rsp[2] = 6u;
            memcpy(rsp + 4u,  eth + 46u, 4u);
            rsp[10] = eth[52]; rsp[11] = eth[53];
            memcpy(rsp + 28u, eth + 70u, 6u);
            mc_wr_le32(rsp + 16u, yiaddr);
            mc_wr_le32(rsp + 20u, net->ip);
            memcpy(rsp + 236u, k_dhcp_magic, 4u);
            rsp[240] = 53u; rsp[241] = 1u; rsp[242] = rsp_type;
            rsp[243] = 54u; rsp[244] = 4u; mc_wr_le32(rsp + 245u, net->ip);
            rsp[249] = 51u; rsp[250] = 4u; rsp[253] = 0x0Eu; rsp[254] = 0x10u;
            rsp[255] = 1u;  rsp[256] = 4u; mc_wr_le32(rsp + 257u, net->mask);
            rsp[261] = 3u;  rsp[262] = 4u; mc_wr_le32(rsp + 263u, net->ip);
            rsp[267] = 6u;  rsp[268] = 4u; mc_wr_le32(rsp + 269u, net->ip);
            rsp[273] = 255u;

            mc_net_arp_update(net, yiaddr, eth + 6u);
            u32 dst_ip = (eth[52] & 0x80u) ? 0xFFFFFFFFu : yiaddr;
            *tx_len_out = mc_net_build_udp(net, eth + 6u, dst_ip,
                                           (u32)UDP_PORT_DHCP_SRV, (u32)UDP_PORT_DHCP_CLI,
                                           rsp, sizeof(rsp), tx_out);
            return 3;
        }

        if (sport == (u16)UDP_PORT_DNS) {
            if (len < 42u + 28u || mc_rd_be16(eth + 42u) != net->dns_xid) return 0;
            if (mc_rd_be16(eth + 48u) == 0u) return 0;
            const u8 *p = eth + 54u, *end = eth + len;
            while (p < end && *p != 0u) {
                if ((*p & 0xC0u) == 0xC0u) { p += 2u; goto dns_q_done; }
                p += 1u + *p;
            }
            if (p >= end) return 0;
            p++;
        dns_q_done:
            p += 4u; /* QTYPE + QCLASS */
            while (p + 12u <= end) {
                /* Skip RR NAME: compressed pointer (0xC0xx) or uncompressed label chain */
                while (p < end) {
                    if ((*p & 0xC0u) == 0xC0u) {
                        if (p + 2u > end) return 0;
                        p += 2u;
                        break;
                    }
                    if (*p == 0u) {
                        p++;
                        break;
                    }
                    u32 lab = (u32)*p + 1u;
                    if (p + lab > end) return 0;
                    p += lab;
                }
                if (p + 10u > end) return 0;
                u16 rtype = mc_rd_be16(p + 0u);
                u16 rlen  = mc_rd_be16(p + 8u);
                if (rtype == 1u && rlen == 4u && p + 14u <= end) {
                    net->dns_result = mc_rd_le32(p + 10u);
                    net->dns_status = 2u;
                    return 3;
                }
                if (p + 10u + rlen > end) return 0;
                p += 10u + rlen;
            }
            return 0;
        }

        if (sport == (u16)UDP_PORT_SNTP) {
            if (len < 42u + 48u) return 0;
            u32 ntp_sec = mc_rd_be32(eth + 82u);
            if (ntp_sec <= (u32)SNTP_EPOCH_OFFSET) return 0;
            net->sntp_epoch  = ntp_sec - (u32)SNTP_EPOCH_OFFSET;
            net->sntp_status = 1u;
            return 3;
        }
        return 0;
    }

    if (proto == (u8)IP_PROTO_TCP) {
        if (mc_weak_ptr(mc_tcp_rx_ip)) {
            return mc_tcp_rx_ip(net, eth, len, now_ms, tx_out, tx_len_out,
                                app_out, app_len_out, app_sock_out);
        }
    }
    return 0;
}
