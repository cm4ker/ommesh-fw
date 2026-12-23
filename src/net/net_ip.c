/* ============================================================================
 * MeshCore Shared Freestanding C — Minimal IPv4 / ARP / ICMP / UDP / DHCP / DNS / SNTP
 * Portable across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */
#include "mc_net.h"

__attribute__((weak))
extern i32 mc_tcp_rx_ip(NetState *net, const u8 *eth, u32 eth_len, u32 now_ms,
                        u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out);

extern void hal_rng_fill(u8 *out, u32 len) __attribute__((weak));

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

/* Unpredictable identifiers for request/response protocols without authentication.
 * The counter mix is only for unit tests that link no RNG. */
u32 mc_net_rand32(void) {
    void (*rng)(u8 *, u32) = (void (*)(u8 *, u32))mc_weak_ptr(hal_rng_fill);
    static u32 s_ctr;
    u32 r = 0u;
    if (rng) {
        rng((u8 *)&r, sizeof(r));
        return r;
    }
    s_ctr += 0x9E3779B9u;
    r = s_ctr ^ (s_ctr >> 15);
    return r ^ (r << 7);
}

static u16 nip_ephemeral_port(void) {
    return (u16)(0xC000u | (mc_net_rand32() & 0x3FFFu));
}

/* DNS question section: servers may change letter case but nothing else. */
static u32 nip_dns_qhash(const u8 *q, u32 len) {
    u32 h = 2166136261u;
    for (u32 i = 0u; i < len; i++) {
        u8 c = q[i];
        if (c >= (u8)'A' && c <= (u8)'Z') c = (u8)(c + 32u);
        h = (h ^ c) * 16777619u;
    }
    return h;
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
    net->dhcp_xid = mc_net_rand32();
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

void mc_net_arp_update(NetState *net, u32 ip_nbo, const u8 *mac6) {
    /* Pin default gateway in slot 0 */
    if (net->gw != 0u && ip_nbo == net->gw) {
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
    u32 is_renew = (msg_type == (u32)DHCP_MSG_REQUEST &&
                    net->dhcp_state == (u8)DHCP_ST_BOUND && net->ip != 0u) ? 1u : 0u;
    if (is_renew) {
        mc_wr_le32(dhcp + 12u, net->ip); /* ciaddr */
        dhcp[10] = (net->dhcp_renewing == 1u && net->dhcp_srv != 0u) ? 0x00u : 0x80u;
    } else {
        /* Unicast OFFER/ACK by default (reliable 802.11 ACK, immune to broadcast/GTK drops);
         * wifi_runtime flips dhcp_bcast_flag=1 as fallback if unicast gets no reply. */
        dhcp[10] = net->dhcp_bcast_flag ? 0x80u : 0x00u;
    }
    memcpy(dhcp + 28u, net->mac, 6u);
    memcpy(dhcp + 236u, k_dhcp_magic, 4u);
    dhcp[240] = 53u; dhcp[241] = 1u; dhcp[242] = (u8)msg_type;
    u8 *p = dhcp + 243u;
    if (msg_type == (u32)DHCP_MSG_REQUEST && !is_renew) {
        p[0] = 50u; p[1] = 4u; mc_wr_le32(p + 2u, net->dhcp_offer); p += 6u;
        p[0] = 54u; p[1] = 4u; mc_wr_le32(p + 2u, net->dhcp_srv);   p += 6u;
    }
    p[0] = 55u; p[1] = 4u; p[2] = 1u; p[3] = 3u; p[4] = 6u; p[5] = 51u; p[6] = 255u;
    const u8 *dmac = (is_renew && net->dhcp_renewing == 1u && net->dhcp_srv != 0u) ? 0 : k_eth_bcast;
    u32       dip  = (is_renew && net->dhcp_renewing == 1u && net->dhcp_srv != 0u) ? net->dhcp_srv : 0xFFFFFFFFu;
    return mc_net_build_udp(net, dmac, dip,
                            (u32)UDP_PORT_DHCP_CLI, (u32)UDP_PORT_DHCP_SRV,
                            dhcp, sizeof(dhcp), eth_out);
}

u32 mc_net_build_dns_to(NetState *net, u32 dns_ip_nbo, const u8 *host, u32 host_len, u8 *eth_out) {
    u8 dns[128];
    memset(dns, 0, sizeof(dns));
    net->dns_xid = (u16)mc_net_rand32();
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
    net->dns_sport  = nip_ephemeral_port();
    net->dns_srv    = dst_dns;
    net->dns_qhash  = nip_dns_qhash(dns + 12u, (u32)(wptr - dns) - 12u);
    return mc_net_build_udp(net, 0, dst_dns, net->dns_sport, (u32)UDP_PORT_DNS,
                            dns, (u32)(wptr - dns), eth_out);
}

u32 mc_net_build_dns(NetState *net, const u8 *host, u32 host_len, u8 *eth_out) {
    return mc_net_build_dns_to(net, net->dns, host, host_len, eth_out);
}

u32 mc_net_build_sntp(NetState *net, u32 server_ip_nbo, u8 *eth_out) {
    u8 ntp[48];
    memset(ntp, 0, sizeof(ntp));
    ntp[0] = 0x23u;
    /* RFC 4330: the server copies our transmit timestamp into "originate". We do not need
     * it as a time, so send a random cookie there. */
    net->sntp_cookie[0] = mc_net_rand32();
    net->sntp_cookie[1] = mc_net_rand32();
    memcpy(ntp + 40u, net->sntp_cookie, 8u);
    net->sntp_srv   = server_ip_nbo;
    net->sntp_sport = nip_ephemeral_port();
    return mc_net_build_udp(net, 0, server_ip_nbo, net->sntp_sport, (u32)UDP_PORT_SNTP,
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
        u32 arp_sip = mc_rd_le32(eth + 28u);
        /* Learn only from ARP addressed to us, not from anybody's broadcast announcements */
        if (arp_sip != 0u && net->ip != 0u && mc_rd_le32(eth + 38u) == net->ip) {
            mc_net_arp_update(net, arp_sip, eth + 22u);
        } else if (arp_sip != 0u && arp_sip != net->gw) {
            /* A known host announces another address (new network card, failover): do not believe
             * it, but forget the old entry, so that the next connection asks again. */
            for (u32 i = 0u; i < (u32)ARP_TBL_MAX; i++) {
                if (net->arp[i].valid && net->arp[i].ip == arp_sip &&
                    memcmp(net->arp[i].mac, eth + 22u, 6u) != 0) net->arp[i].valid = 0u;
            }
        }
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
    if (src_ip != 0u) {
        /* Only learn ARP for gateway or same-subnet LAN peers (never pollute table with remote Internet IPs) */
        u32 on_subnet = (net->mask == 0u || net->ip == 0u ||
                         (src_ip & net->mask) == (net->ip & net->mask)) ? 1u : 0u;
        /* Data packets fill gaps in the table; only an ARP answer may change a known address */
        if ((src_ip == net->gw ||
             (on_subnet && (src_ip == net->dns || (net->ip != 0u && dst_ip == net->ip)))) &&
            !mc_net_arp_lookup(net, src_ip)) {
            mc_net_arp_update(net, src_ip, eth + 6u);
        }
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
            if (len < 42u + 244u || mc_rd_le32(eth + 46u) != net->dhcp_xid) return 0;
            u8  msg_type = 0u;
            u32 opt_mask = 0u, opt_gw = 0u, opt_dns = 0u, opt_srv = 0u, opt_lease = 0u;
            u8  has_mask = 0u, has_gw = 0u, has_dns = 0u, has_srv = 0u, has_lease = 0u;
            const u8 *p = eth + 282u, *end = eth + len;
            while (p < end) {
                u8 opt = *p;
                if (opt == 255u) break;
                if (opt == 0u) { p++; continue; }
                if (p + 2u > end) break;
                u8 olen = p[1];
                if (p + 2u + olen > end) break;
                if (opt == 53u && olen >= 1u)      msg_type = p[2];
                else if (opt == 1u  && olen >= 4u) { opt_mask  = mc_rd_le32(p + 2u); has_mask  = 1u; }
                else if (opt == 3u  && olen >= 4u) { opt_gw    = mc_rd_le32(p + 2u); has_gw    = 1u; }
                else if (opt == 6u  && olen >= 4u) { opt_dns   = mc_rd_le32(p + 2u); has_dns   = 1u; }
                else if (opt == 51u && olen >= 4u) { opt_lease = mc_rd_be32(p + 2u); has_lease = 1u; }
                else if (opt == 54u && olen >= 4u) { opt_srv   = mc_rd_le32(p + 2u); has_srv   = 1u; }
                p += 2u + olen;
            }
            if (msg_type == (u8)DHCP_MSG_OFFER) {
                if (net->dhcp_state != (u8)DHCP_ST_DISCOVER) return 0;
                if (has_mask) net->mask     = opt_mask;
                if (has_gw)   net->gw       = opt_gw;
                if (has_dns)  net->dns      = opt_dns;
                if (has_srv)       net->dhcp_srv = opt_srv;
                else if (src_ip)   net->dhcp_srv = src_ip;
                net->dhcp_offer = mc_rd_le32(eth + 58u);
                net->dhcp_state = (u8)DHCP_ST_REQUEST;
                *tx_len_out = mc_net_build_dhcp(net, (u32)DHCP_MSG_REQUEST, tx_out);
                return 3;
            }
            if (msg_type == (u8)DHCP_MSG_ACK) {
                if (net->dhcp_state != (u8)DHCP_ST_REQUEST &&
                    !(net->dhcp_state == (u8)DHCP_ST_BOUND && net->dhcp_renewing != 0u)) {
                    return 0;
                }
                if (has_mask)  net->mask           = opt_mask;
                if (has_gw)    net->gw             = opt_gw;
                if (has_dns)   net->dns            = opt_dns;
                if (has_srv)   net->dhcp_srv       = opt_srv;
                if (has_lease) net->dhcp_lease_sec = opt_lease;
                net->ip            = mc_rd_le32(eth + 58u);
                net->dhcp_state    = (u8)DHCP_ST_BOUND;
                net->dhcp_bound_ms = now_ms ? now_ms : 1u;
                net->dhcp_renewing = 0u;
                return 3;
            }
            if (msg_type == 6u /* DHCP_MSG_NAK */) {
                if (net->dhcp_state != (u8)DHCP_ST_REQUEST &&
                    !(net->dhcp_state == (u8)DHCP_ST_BOUND && net->dhcp_renewing != 0u)) {
                    return 0;
                }
                net->ip             = 0u;
                net->dhcp_state     = (u8)DHCP_ST_DISCOVER;
                net->dhcp_renewing  = 0u;
                net->dhcp_lease_sec = 0u;
                net->dhcp_bound_ms  = 0u;
                net->dhcp_xid++;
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
            if (len < 42u + 12u || mc_rd_be16(eth + 42u) != net->dns_xid) return 0;
            /* Only the answer to the one pending query, from the server it was sent to */
            if (net->dns_status != 1u || src_ip != net->dns_srv || dport != net->dns_sport ||
                (eth[44] & 0x80u) == 0u) return 0;
            u16 qdcnt = mc_rd_be16(eth + 46u);
            if (qdcnt == 1u) {
                u32 qend = 54u;
                while (qend < len && eth[qend] != 0u) qend += 1u + (u32)eth[qend];
                qend += 5u; /* root label + QTYPE + QCLASS */
                if (qend > len || nip_dns_qhash(eth + 54u, qend - 54u) != net->dns_qhash) return 0;
            } else if (qdcnt != 0u || (eth[45] & 0x0Fu) == 0u) {
                return 0; /* only an error reply may omit the question */
            }
            if ((eth[45] & 0x0Fu) != 0u) {
                /* DNS error RCODE (NXDOMAIN/SERVFAIL/REFUSED) -> fast-fail */
                net->dns_status = 3u;
                return 3;
            }
            if (len < 42u + 28u || mc_rd_be16(eth + 48u) == 0u) return 0;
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
            /* Mode 4 (server), a real stratum, and an echo of our request's cookie */
            if (net->sntp_srv == 0u || src_ip != net->sntp_srv || dport != net->sntp_sport ||
                (eth[42] & 0x07u) != 4u || eth[43] == 0u || eth[43] > 15u ||
                memcmp(eth + 66u, net->sntp_cookie, 8u) != 0) return 0;
            u32 ntp_sec = mc_rd_be32(eth + 82u);
            if (ntp_sec < (u32)SNTP_EPOCH_OFFSET + SNTP_MIN_UNIX_SEC) return 0;
            net->sntp_srv    = 0u;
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
