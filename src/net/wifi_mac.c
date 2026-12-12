/* ============================================================================
 * MeshCore Shared Freestanding C — 802.11 MAC + WPA2-PSK (STA/AP) + ESP-NOW
 * Portable across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */
#include "mc_net.h"

extern void hal_rng_fill(u8 *out, u32 len) __attribute__((weak));

#define WIFI_FLG_AP_M2_OK 0x40u

static u32 wmac_ct_eq16(const u8 *a, const u8 *b) {
    u32 diff = 0u;
    for (u32 i = 0; i < 16u; i++) diff |= (u32)(a[i] ^ b[i]);
    return diff == 0u;
}

static u32 wmac_pn_gt(const u8 *pn6, const u8 *last6) {
    for (i32 i = 5; i >= 0; i--) {
        if (pn6[i] != last6[i]) return (pn6[i] > last6[i]) ? 1u : 0u;
    }
    return 0u;
}

static const u8 k_rsn_ie[22] = {
    0x30u, 0x14u, 0x01u, 0x00u,
    0x00u, 0x0Fu, 0xACu, 0x04u,
    0x01u, 0x00u, 0x00u, 0x0Fu, 0xACu, 0x04u,
    0x01u, 0x00u, 0x00u, 0x0Fu, 0xACu, 0x02u,
    0x00u, 0x00u
};
static const u8 k_rates_ie[10] = {
    0x01u, 0x08u, 0x82u, 0x84u, 0x8Bu, 0x96u, 0x0Cu, 0x12u, 0x18u, 0x24u
};
static const u8 k_llc_hdr[6]     = { 0xAAu, 0xAAu, 0x03u, 0x00u, 0x00u, 0x00u };
static const u8 k_bcast[6]       = { 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
static const u8 k_gtk_kde_hdr[8] = { 0xDDu, 0x16u, 0x00u, 0x0Fu, 0xACu, 0x01u, 0x01u, 0x00u };

static void wmac_next_seq(WifiMacState *st, u8 *hdr24) {
    u16 s = st->seq;
    u16 sc = (u16)(s << 4);
    hdr24[22] = (u8)(sc & 0xFFu);
    hdr24[23] = (u8)(sc >> 8);
    st->seq = (u16)((s + 1u) & 0x0FFFu);
}

static void wmac_start_session(WifiMacState *st, u32 mode) {
    void (*rng)(u8 *, u32) = (void (*)(u8 *, u32))mc_weak_ptr(hal_rng_fill);
    if (rng) {
        rng(st->anonce, 32u);
        rng(st->snonce, 32u);
        rng(st->gtk, 16u);
    } else {
        u8 m5 = st->mac[5];
        for (u32 i = 0; i < 32u; i++) {
            u8 v = (u8)((i + 0x37u) ^ m5);
            st->anonce[i] = v;
            v ^= 0x5Au;
            st->snonce[i] = v;
            if (i < 16u) st->gtk[i] = (u8)(v ^ 0xA3u);
        }
    }
    st->gtk_idx = 1u;

    if (mode == (u32)WIFI_MODE_STA) {
        st->state   = (u8)WIFI_ST_SCAN;
        st->channel = 1u;
        st->scan_ch = 1u;
    } else if (mode == (u32)WIFI_MODE_AP) {
        st->state   = (u8)WIFI_ST_AP_READY;
        st->channel = 6u;
        memcpy(st->bssid, st->mac, 6u);
    } else {
        st->channel = 1u;
    }
}

void mc_wifi_init(WifiMacState *st, const u8 *mac6, u32 mode,
                  const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len) {
    memset(st, 0, sizeof(*st));
    st->mode = (u8)mode;
    memcpy(st->mac, mac6, 6u);

    if (ssid_len > 32u) ssid_len = 32u;
    st->ssid_len = (u8)ssid_len;
    if (ssid_len != 0u) memcpy(st->ssid, ssid, ssid_len);

    if (pwd_len > 63u) pwd_len = 63u;
    st->pwd_len = (u8)pwd_len;
    if (pwd_len != 0u) {
        memcpy(st->pwd, pwd, pwd_len);
        if (pwd_len >= 8u) {
            st->flags = (u8)WIFI_FLG_WPA2;
            mc_pbkdf2_sha1(st->pwd, pwd_len, st->ssid, ssid_len, 4096u, st->pmk);
        }
    }

    wmac_start_session(st, mode);
}

#if defined(ARCH_XTENSA)
/* Called only for an already-initialized, matching WPA2 station. Keep
 * MAC and the exact credential block, but no association, pairwise/group
 * keys, nonces, packet numbers, replay counters, or timers. */
void mc_wifi_rejoin_sta(WifiMacState *st) {
    memset(st, 0, offsetof(WifiMacState, mac));
    memset((u8 *)st + offsetof(WifiMacState, bssid), 0,
           offsetof(WifiMacState, ssid_len) - offsetof(WifiMacState, bssid));
    memset((u8 *)st + offsetof(WifiMacState, anonce), 0,
           sizeof(*st) - offsetof(WifiMacState, anonce));
    st->mode = WIFI_MODE_STA;
    st->flags = WIFI_FLG_WPA2;
    wmac_start_session(st, WIFI_MODE_STA);
}
#endif

static void wmac_derive_ptk_into(const WifiMacState *st, const u8 *anonce,
                                 const u8 *snonce, u8 *out_ptk48) {
    const u8 *m1 = st->bssid;
    const u8 *m2 = (st->mode == (u8)WIFI_MODE_AP) ? st->peer_mac : st->mac;
    if (memcmp(m1, m2, 6u) > 0) { const u8 *t = m1; m1 = m2; m2 = t; }

    const u8 *n1 = anonce;
    const u8 *n2 = snonce;
    if (memcmp(n1, n2, 32u) > 0) { const u8 *t = n1; n1 = n2; n2 = t; }

    u8 data[76];
    memcpy(data + 0u,  m1, 6u);
    memcpy(data + 6u,  m2, 6u);
    memcpy(data + 12u, n1, 32u);
    memcpy(data + 44u, n2, 32u);
    mc_wpa2_prf512(st->pmk, data, 76u, out_ptk48, 48u);
}

void mc_wifi_derive_ptk(WifiMacState *st) {
    wmac_derive_ptk_into(st, st->anonce, st->snonce, st->ptk);
}

u32 mc_wifi_wrap_espnow(const u8 *dst6, const u8 *src6, const u8 *payload, u32 len, u8 *out80211) {
    if (len > (u32)WLAN_ESPNOW_MAX_PAYLOAD) len = (u32)WLAN_ESPNOW_MAX_PAYLOAD;
    out80211[0] = (u8)WLAN_SUB_ACTION;
    out80211[1] = 0u; out80211[2] = 0u; out80211[3] = 0u;
    memcpy(out80211 + 4u,  dst6,    6u);
    memcpy(out80211 + 10u, src6,    6u);
    memcpy(out80211 + 16u, k_bcast, 6u);
    out80211[22] = 0u; out80211[23] = 0u;

    out80211[24] = (u8)WLAN_ESPNOW_CAT;
    out80211[25] = (u8)WLAN_ESPNOW_OUI0;
    out80211[26] = (u8)WLAN_ESPNOW_OUI1;
    out80211[27] = (u8)WLAN_ESPNOW_OUI2;
    out80211[28] = 0x4Du; out80211[29] = 0x43u;
    out80211[30] = (u8)len; out80211[31] = 0x01u;
    out80211[32] = 0xDDu;
    out80211[33] = (u8)(len + 5u);
    out80211[34] = (u8)WLAN_ESPNOW_OUI0;
    out80211[35] = (u8)WLAN_ESPNOW_OUI1;
    out80211[36] = (u8)WLAN_ESPNOW_OUI2;
    out80211[37] = (u8)WLAN_ESPNOW_TYPE;
    out80211[38] = 0x01u;
    memcpy(out80211 + 39u, payload, len);
    return len + 39u;
}

i32 mc_wifi_unwrap_espnow(const u8 *f, u32 len, u8 *out_src6, u8 *out_pay, u32 cap) {
    if (len < 39u) return -1;
    if (f[0] != (u8)WLAN_SUB_ACTION || f[24] != (u8)WLAN_ESPNOW_CAT ||
        f[25] != (u8)WLAN_ESPNOW_OUI0 || f[26] != (u8)WLAN_ESPNOW_OUI1 || f[27] != (u8)WLAN_ESPNOW_OUI2 ||
        f[32] != 0xDDu ||
        f[34] != (u8)WLAN_ESPNOW_OUI0 || f[35] != (u8)WLAN_ESPNOW_OUI1 || f[36] != (u8)WLAN_ESPNOW_OUI2 ||
        f[37] != (u8)WLAN_ESPNOW_TYPE) {
        return -1;
    }
    if (f[33] < 5u) return -1;
    u32 plen = (u32)f[33] - 5u;
    if (plen + 39u > len || plen > cap) return -1;
    if (out_src6) memcpy(out_src6, f + 10u, 6u);
    memcpy(out_pay, f + 39u, plen);
    return (i32)plen;
}

u32 mc_wifi_wrap_data(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out80211, u32 cap) {
    if (eth_len < (u32)ETH_HDR_LEN) return 0u;
    u32 pay_len = eth_len - (u32)ETH_HDR_LEN;
    if (pay_len > 1520u) return 0u;

    out80211[0] = (u8)WLAN_FC_TYPE_DATA;
    out80211[2] = 0u; out80211[3] = 0u;
    if (st->mode == (u8)WIFI_MODE_AP) {
        out80211[1] = (u8)WLAN_FC1_FROMDS;
        memcpy(out80211 + 4u,  eth,       6u);
        memcpy(out80211 + 10u, st->mac,   6u);
        memcpy(out80211 + 16u, eth + 6u,  6u);
    } else {
        out80211[1] = (u8)WLAN_FC1_TODS;
        memcpy(out80211 + 4u,  st->bssid, 6u);
        memcpy(out80211 + 10u, st->mac,   6u);
        memcpy(out80211 + 16u, eth,       6u);
    }
    wmac_next_seq(st, out80211);

    u16 etype = mc_rd_be16(eth + 12u);
    if ((st->flags & WIFI_FLG_PTK_VALID) != 0u && etype != (u16)ETHERTYPE_EAPOL) {
        if (cap < pay_len + 48u) return 0u;
        out80211[1] |= (u8)WLAN_FC1_PROTECTED;
        u8 llc_pt[1536];
        memcpy(llc_pt, k_llc_hdr, 6u);
        llc_pt[6] = eth[12]; llc_pt[7] = eth[13];
        memcpy(llc_pt + 8u, eth + ETH_HDR_LEN, pay_len);

        u32 lo = mc_rd_le32(st->tx_pn) + 1u;
        mc_wr_le32(st->tx_pn, lo);
        if (lo == 0u) mc_wr_le32(st->tx_pn + 4u, mc_rd_le32(st->tx_pn + 4u) + 1u);

        return 24u + mc_ccmp_encrypt(st->ptk + 32u, out80211, st->tx_pn, llc_pt, pay_len + 8u, out80211 + 24u);
    }

    if (cap < pay_len + 32u) return 0u;
    memcpy(out80211 + 24u, k_llc_hdr, 6u);
    out80211[30] = eth[12]; out80211[31] = eth[13];
    memcpy(out80211 + 32u, eth + ETH_HDR_LEN, pay_len);
    return pay_len + 32u;
}

i32 mc_wifi_unwrap_data(WifiMacState *st, const u8 *frame, u32 len, u8 *out_eth, u32 cap) {
    if (len < 32u || (frame[0] & 0x0Cu) != (u8)WLAN_FC_TYPE_DATA) return -1;
    u32 hlen = (frame[0] & 0x80u) ? 26u : 24u;
    if (len < hlen) return -1;
    u32 blen = len - hlen;

    /* Enforce DS direction and BSSID / peer MAC matching */
    u8 ds = (u8)(frame[1] & (WLAN_FC1_TODS | WLAN_FC1_FROMDS));
    if (st->mode == (u8)WIFI_MODE_AP) {
        if (ds != (u8)WLAN_FC1_TODS) return -1;
        if (memcmp(frame + 4u, st->mac, 6u) != 0) return -1;
        if (memcmp(frame + 10u, st->peer_mac, 6u) != 0) return -1;
        if ((st->flags & WIFI_FLG_WPA2) != 0u && !(st->flags & WIFI_FLG_AP_CLI_ASSOC)) return -1;
        memcpy(out_eth,      frame + 16u, 6u);
        memcpy(out_eth + 6u, frame + 10u, 6u);
    } else {
        if (ds != (u8)WLAN_FC1_FROMDS) return -1;
        if (memcmp(frame + 10u, st->bssid, 6u) != 0) return -1;
        if (!(frame[4] & 1u) && memcmp(frame + 4u, st->mac, 6u) != 0) return -1;
        memcpy(out_eth,      frame + 4u,  6u);
        memcpy(out_eth + 6u, frame + 16u, 6u);
    }

    u8 dec_buf[1540];
    const u8 *llc = frame + hlen;
    u8 is_protected = (u8)(frame[1] & (u8)WLAN_FC1_PROTECTED);
    if (is_protected) {
        const u8 *key;
        u8 is_mcast = (u8)(frame[4] & 1u);
        u8 pn6[6];
        if (is_mcast) {
            if (!(st->flags & WIFI_FLG_GTK_VALID)) return -1;
            key = st->gtk;
        } else {
            if (!(st->flags & WIFI_FLG_PTK_VALID)) return -1;
            if (blen < 16u) return -1;
            pn6[0] = frame[hlen + 0u]; pn6[1] = frame[hlen + 1u];
            pn6[2] = frame[hlen + 4u]; pn6[3] = frame[hlen + 5u];
            pn6[4] = frame[hlen + 6u]; pn6[5] = frame[hlen + 7u];
            if (!wmac_pn_gt(pn6, st->rx_pn)) return -1; /* CCMP replay check */
            key = st->ptk + 32u;
        }
        if (blen > sizeof(dec_buf)) return -1;
        i32 d = mc_ccmp_decrypt(key, frame, frame + hlen, blen, dec_buf);
        if (d < 0) return -1;
        if (!is_mcast) memcpy(st->rx_pn, pn6, 6u);
        blen = (u32)d;
        llc  = dec_buf;
    }

    if (blen < 8u || memcmp(llc, k_llc_hdr, 6u) != 0) return -1;
    u16 etype = (u16)(((u16)llc[6] << 8) | llc[7]);
    /* C2a: Never accept plaintext non-EAPOL data frames when WPA2 or PTK is active */
    if (!is_protected && etype != (u16)ETHERTYPE_EAPOL) {
        if ((st->flags & (WIFI_FLG_WPA2 | WIFI_FLG_PTK_VALID)) != 0u) return -1;
    }
    if (st->mode == (u8)WIFI_MODE_AP && (st->flags & WIFI_FLG_WPA2) != 0u &&
        etype != (u16)ETHERTYPE_EAPOL && !(st->flags & WIFI_FLG_AP_CLI_AUTH)) {
        return -1;
    }

    u32 plen = blen - 8u;
    if (cap < plen + (u32)ETH_HDR_LEN) return -1;
    out_eth[12] = llc[6]; out_eth[13] = llc[7];
    memcpy(out_eth + ETH_HDR_LEN, llc + 8u, plen);
    return (i32)(plen + (u32)ETH_HDR_LEN);
}

u32 mc_wifi_build_mgmt(WifiMacState *st, u32 subtype, u8 *out) {
    out[0] = (u8)subtype;
    out[1] = 0u; out[2] = 0u; out[3] = 0u;
    memcpy(out + 10u, st->mac, 6u);

    if (subtype == (u32)WLAN_SUB_PROBE_REQ) {
        memcpy(out + 4u,  k_bcast, 6u);
        memcpy(out + 16u, k_bcast, 6u);
    } else if (subtype == (u32)WLAN_SUB_BEACON) {
        memcpy(out + 4u,  k_bcast, 6u);
        memcpy(out + 16u, st->mac, 6u);
    } else if (st->mode == (u8)WIFI_MODE_AP) {
        memcpy(out + 4u,  st->peer_mac, 6u);
        memcpy(out + 16u, st->mac,      6u);
    } else {
        memcpy(out + 4u,  st->bssid, 6u);
        memcpy(out + 16u, st->bssid, 6u);
    }
    wmac_next_seq(st, out);
    u8 *p = out + 24u;

    if (subtype == (u32)WLAN_SUB_AUTH) {
        p[0] = 0u; p[1] = 0u;
        p[2] = (st->mode == (u8)WIFI_MODE_AP) ? 2u : 1u; p[3] = 0u;
        p[4] = 0u; p[5] = 0u;
        return 30u;
    }
    if (subtype == (u32)WLAN_SUB_ASSOC_RESP) {
        p[0] = 0x11u; p[1] = 0x04u;
        p[2] = 0u; p[3] = 0u;
        p[4] = 0x01u; p[5] = 0xC0u;
        memcpy(p + 6u, k_rates_ie, 10u);
        return 40u;
    }
    if (subtype == (u32)WLAN_SUB_PROBE_REQ) {
        *p++ = 0u; *p++ = st->ssid_len;
        memcpy(p, st->ssid, st->ssid_len); p += st->ssid_len;
        memcpy(p, k_rates_ie, 10u); p += 10u;
        return (u32)(p - out);
    }

    if (subtype == (u32)WLAN_SUB_ASSOC_REQ) {
        p[0] = (st->flags & WIFI_FLG_WPA2) ? 0x11u : 0x01u;
        p[1] = 0x04u; p[2] = 10u; p[3] = 0u;
        p += 4u;
    } else {
        /* BEACON / PROBE_RESP */
        memset(p, 0, 8u);
        p[8]  = 100u; p[9] = 0u;
        p[10] = (st->flags & WIFI_FLG_WPA2) ? 0x11u : 0x01u;
        p[11] = 0u;
        p += 12u;
    }

    *p++ = 0u; *p++ = st->ssid_len;
    memcpy(p, st->ssid, st->ssid_len); p += st->ssid_len;
    memcpy(p, k_rates_ie, 10u); p += 10u;
    if (subtype == (u32)WLAN_SUB_BEACON || subtype == (u32)WLAN_SUB_PROBE_RESP) {
        *p++ = 3u; *p++ = 1u; *p++ = st->channel;
    }
    if (st->flags & WIFI_FLG_WPA2) {
        memcpy(p, k_rsn_ie, 22u); p += 22u;
    }
    return (u32)(p - out);
}

u32 mc_wifi_build_eapol(WifiMacState *st, u32 msg_num, u8 *out80211) {
    u8 eth[200];
    memset(eth, 0, sizeof(eth));
    memcpy(eth + 0u, (st->mode == (u8)WIFI_MODE_AP) ? st->peer_mac : st->bssid, 6u);
    memcpy(eth + 6u, st->mac, 6u);
    eth[12] = 0x88u; eth[13] = 0x8Eu;

    u8 *ep = eth + 14u;
    ep[0] = (u8)EAPOL_VER_2;
    ep[1] = (u8)EAPOL_TYPE_KEY;
    ep[4] = (u8)EAPOL_KEY_DESC_RSN;
    ep[8] = (msg_num == 2u || msg_num == 4u || msg_num == 5u) ? 0u : 16u;
    memcpy(ep + 9u, st->replay_cnt, 8u);

    u32 kd_len = 0u;
    if (msg_num == 1u) {
        mc_wr_be16(ep + 5u, (u16)WPA2_M1_INFO);
        memcpy(ep + 17u, st->anonce, 32u);
    } else if (msg_num == 2u) {
        mc_wr_be16(ep + 5u, (u16)WPA2_M2_INFO);
        memcpy(ep + 17u, st->snonce, 32u);
        memcpy(ep + 99u, k_rsn_ie, 22u);
        kd_len = 22u;
    } else if (msg_num == 3u) {
        mc_wr_be16(ep + 5u, (u16)WPA2_M3_INFO);
        memcpy(ep + 17u, st->anonce, 32u);
        u8 kd_plain[48];
        memcpy(kd_plain + 0u,  k_rsn_ie,      22u);
        memcpy(kd_plain + 22u, k_gtk_kde_hdr, 8u);
        memcpy(kd_plain + 30u, st->gtk,       16u);
        kd_plain[46] = 0xDDu; kd_plain[47] = 0u;
        kd_len = mc_aes_key_wrap(st->ptk + 16u, kd_plain, 6u, ep + 99u);
    } else if (msg_num == 5u) {
        mc_wr_be16(ep + 5u, (u16)WPA2_GM2_INFO);
    } else {
        mc_wr_be16(ep + 5u, (u16)WPA2_M4_INFO);
    }

    mc_wr_be16(ep + 2u,  (u16)(kd_len + 95u));
    mc_wr_be16(ep + 97u, (u16)kd_len);

    if (msg_num != 1u) {
        u8 mic[20];
        mc_hmac_sha1(st->ptk, 16u, ep, kd_len + 99u, mic);
        memcpy(ep + 81u, mic, 16u);
    }
    return mc_wifi_wrap_data(st, eth, kd_len + 99u + 14u, out80211, 256u);
}

i32 mc_wifi_handle_rx(WifiMacState *st, const u8 *frame, u32 len,
                      u8 *tx_out, u32 *tx_len_out, u8 *eth_out, u32 *eth_len_out) {
    *tx_len_out  = 0u;
    *eth_len_out = 0u;
    if (len < 24u) return 0;
    st->rx_count++;

    u8 fc0 = frame[0];
    if (fc0 == (u8)WLAN_SUB_ACTION) {
        i32 n = mc_wifi_unwrap_espnow(frame, len, eth_out, eth_out + 6u, (u32)WLAN_ESPNOW_MAX_PAYLOAD);
        if (n < 0) return 0;
        *eth_len_out = (u32)n + 6u;
        return 2;
    }

    u8 ftype = fc0 & 0x0Cu;
    if (ftype == (u8)WLAN_FC_TYPE_MGMT) {
        if (st->mode == (u8)WIFI_MODE_AP) {
            if (fc0 == (u8)WLAN_SUB_PROBE_REQ) {
                /* Reply to probe without clobbering an authenticated peer_mac */
                u8 saved_peer[6];
                memcpy(saved_peer, st->peer_mac, 6u);
                memcpy(st->peer_mac, frame + 10u, 6u);
                *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_PROBE_RESP, tx_out);
                if (st->flags & WIFI_FLG_AP_CLI_ASSOC) memcpy(st->peer_mac, saved_peer, 6u);
                return 3;
            }
            if (fc0 == (u8)WLAN_SUB_AUTH) {
                if ((st->flags & WIFI_FLG_AP_CLI_AUTH) && memcmp(frame + 10u, st->peer_mac, 6u) != 0) {
                    return 0;
                }
                memcpy(st->peer_mac, frame + 10u, 6u);
                *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
                return 3;
            }
            if (fc0 == (u8)WLAN_SUB_ASSOC_REQ) {
                if ((st->flags & WIFI_FLG_AP_CLI_AUTH) && memcmp(frame + 10u, st->peer_mac, 6u) != 0) {
                    return 0;
                }
                memcpy(st->peer_mac, frame + 10u, 6u);
                st->flags = (u8)((st->flags | WIFI_FLG_AP_CLI_ASSOC) &
                                 ~(WIFI_FLG_PTK_VALID | WIFI_FLG_AP_CLI_AUTH | WIFI_FLG_AP_M2_OK));
                memset(st->ptk, 0, sizeof(st->ptk));
                memset(st->tx_pn, 0, sizeof(st->tx_pn));
                memset(st->rx_pn, 0, sizeof(st->rx_pn));
                memset(st->replay_cnt, 0, 8u);
                st->replay_cnt[7] = 1u;
                *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_ASSOC_RESP, tx_out);
                return 3;
            }
            return 0;
        }

        /* STA mode management */
        if (st->state == (u8)WIFI_ST_SCAN) {
            if (fc0 != (u8)WLAN_SUB_BEACON && fc0 != (u8)WLAN_SUB_PROBE_RESP) return 0;
            if (len < 38u || frame[36] != 0u || frame[37] != st->ssid_len) return 0;
            if (38u + st->ssid_len > len || memcmp(frame + 38u, st->ssid, st->ssid_len) != 0) return 0;
            memcpy(st->bssid, frame + 16u, 6u);
            u32 off = 36u;
            while (off + 2u <= len) {
                u8 id = frame[off], ilen = frame[off + 1u];
                if (off + 2u + ilen > len) break;
                if (id == 3u && ilen == 1u && frame[off + 2u] >= 1u && frame[off + 2u] <= 13u) {
                    st->channel = frame[off + 2u];
                    break;
                }
                off += 2u + ilen;
            }
            st->state = (u8)WIFI_ST_AUTH;
            *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
            return 3;
        }

        if (fc0 == (u8)WLAN_SUB_DEAUTH || fc0 == (u8)WLAN_SUB_DISASSOC) {
            if (len < 26u || memcmp(frame + 4u, st->mac, 6u) != 0 ||
                memcmp(frame + 16u, st->bssid, 6u) != 0) return 0;
            st->flags &= (u8)~(WIFI_FLG_PTK_VALID | WIFI_FLG_GTK_VALID);
            memset(st->ptk, 0, sizeof(st->ptk));
            memset(st->tx_pn, 0, sizeof(st->tx_pn));
            memset(st->rx_pn, 0, sizeof(st->rx_pn));
            st->state  = (u8)WIFI_ST_AUTH;
            *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
            return 3;
        }

        if (st->state == (u8)WIFI_ST_AUTH) {
            if (fc0 != (u8)WLAN_SUB_AUTH || len < 30u) return 0;
            if (memcmp(frame + 4u, st->mac, 6u) != 0 || mc_rd_le16(frame + 28u) != 0u) return 0;
            st->state = (u8)WIFI_ST_ASSOC;
            *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_ASSOC_REQ, tx_out);
            return 3;
        }

        if (st->state == (u8)WIFI_ST_ASSOC) {
            if (fc0 != (u8)WLAN_SUB_ASSOC_RESP || len < 30u) return 0;
            if (memcmp(frame + 4u, st->mac, 6u) != 0 || mc_rd_le16(frame + 26u) != 0u) return 0;
            st->aid   = mc_rd_le16(frame + 28u) & 0x3FFFu;
            st->state = (st->flags & WIFI_FLG_WPA2) ? (u8)WIFI_ST_EAPOL_M1 : (u8)WIFI_ST_CONNECTED;
            return 3;
        }
        return 0;
    }

    if (ftype != (u8)WLAN_FC_TYPE_DATA) return 0;

    i32 elen = mc_wifi_unwrap_data(st, frame, len, eth_out, 1520u);
    if (elen < 0) return 0;
    u16 etype = mc_rd_be16(eth_out + 12u);
    if (etype != (u16)ETHERTYPE_EAPOL) {
        *eth_len_out = (u32)elen;
        return 1;
    }

    if (!(st->flags & WIFI_FLG_WPA2)) return 0;
    if ((u32)elen < 14u + 99u || memcmp(eth_out, st->mac, 6u) != 0) return 0;
    u8 *ep = eth_out + 14u;
    u32 eplen = (u32)elen - 14u;
    u16 kinfo = mc_rd_be16(ep + 5u);

    if (st->mode == (u8)WIFI_MODE_AP) {
        if (!(st->flags & WIFI_FLG_AP_CLI_ASSOC) || memcmp(eth_out + 6u, st->peer_mac, 6u) != 0) {
            return 0;
        }
        if (!(kinfo & WPA2_KEY_INFO_MIC)) return 0;
        u8 saved_mic[16], calc[20];
        if (!(kinfo & WPA2_KEY_INFO_SECURE)) {
            /* AP M2: derive candidate PTK and verify MIC BEFORE mutating state */
            if (memcmp(ep + 9u, st->replay_cnt, 8u) != 0) return 0;
            u8 cand_ptk[48];
            wmac_derive_ptk_into(st, st->anonce, ep + 17u, cand_ptk);
            memcpy(saved_mic, ep + 81u, 16u);
            memset(ep + 81u, 0, 16u);
            mc_hmac_sha1(cand_ptk, 16u, ep, eplen, calc);
            if (!wmac_ct_eq16(calc, saved_mic)) return 0;
            memcpy(st->snonce, ep + 17u, 32u);
            memcpy(st->ptk, cand_ptk, 48u);
            st->flags |= (u8)WIFI_FLG_AP_M2_OK;
            st->replay_cnt[7]++;
            *tx_len_out = mc_wifi_build_eapol(st, 3u, tx_out);
            return 3;
        }
        /* AP M4: C2 fix — require prior verified M2 and matching replay counter */
        if (!(st->flags & WIFI_FLG_AP_M2_OK)) return 0;
        if (memcmp(ep + 9u, st->replay_cnt, 8u) != 0) return 0;
        memcpy(saved_mic, ep + 81u, 16u);
        memset(ep + 81u, 0, 16u);
        mc_hmac_sha1(st->ptk, 16u, ep, eplen, calc);
        if (!wmac_ct_eq16(calc, saved_mic)) return 0;
        memset(st->tx_pn, 0, sizeof(st->tx_pn));
        memset(st->rx_pn, 0, sizeof(st->rx_pn));
        st->flags |= (u8)(WIFI_FLG_PTK_VALID | WIFI_FLG_GTK_VALID | WIFI_FLG_AP_CLI_AUTH);
        return 3;
    }

    /* STA EAPOL */
    if (memcmp(eth_out + 6u, st->bssid, 6u) != 0) return 0;
    if (!(kinfo & WPA2_KEY_INFO_MIC)) {
        /* M1 */
        if (st->flags & WIFI_FLG_PTK_VALID) {
            /* Ignore unencrypted M1 once PTK is active (prevents DoS/downgrade) */
            if (!(frame[1] & (u8)WLAN_FC1_PROTECTED)) return 0;
            st->flags &= (u8)~WIFI_FLG_PTK_VALID;
            memset(st->ptk, 0, sizeof(st->ptk));
            st->state  = (u8)WIFI_ST_AUTH;
            *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
            return 3;
        }
        if (st->state != (u8)WIFI_ST_EAPOL_M1 && st->state != (u8)WIFI_ST_EAPOL_M3) return 0;
        memcpy(st->replay_cnt, ep + 9u, 8u);
        memcpy(st->anonce, ep + 17u, 32u);
        mc_wifi_derive_ptk(st);
        st->state   = (u8)WIFI_ST_EAPOL_M3;
        *tx_len_out = mc_wifi_build_eapol(st, 2u, tx_out);
        return 3;
    }

    /* STA M3 or Group Key M1: C2 fix — enforce FSM state so zero PTK is never accepted */
    if (kinfo & WPA2_KEY_INFO_PAIRWISE) {
        if (st->state != (u8)WIFI_ST_EAPOL_M3) return 0;
    } else {
        if (st->state != (u8)WIFI_ST_CONNECTED || !(st->flags & WIFI_FLG_PTK_VALID)) return 0;
    }

    u8 saved_mic[16], calc[20], gtk_kd[128];
    memcpy(saved_mic, ep + 81u, 16u);
    memset(ep + 81u, 0, 16u);
    mc_hmac_sha1(st->ptk, 16u, ep, eplen, calc);
    if (!wmac_ct_eq16(calc, saved_mic)) return 0;
    memcpy(st->replay_cnt, ep + 9u, 8u);

    u16 kdlen = mc_rd_be16(ep + 97u);
    if (kdlen >= 16u && kdlen <= 136u && (u32)kdlen <= eplen - 99u &&
        (((u32)kdlen - 8u) & 7u) == 0u &&
        mc_aes_key_unwrap(st->ptk + 16u, ep + 99u, ((u32)kdlen - 8u) >> 3, gtk_kd)) {
        u32 kd_plain_len = (u32)kdlen - 8u;
        u32 pos = 0u;
        while (pos + 2u <= kd_plain_len) {
            u8 tag = gtk_kd[pos], tlen = gtk_kd[pos + 1u];
            if (pos + 2u + (u32)tlen > kd_plain_len) break;
            if (tag == 0xDDu && tlen >= 22u && pos + 24u <= kd_plain_len &&
                gtk_kd[pos + 2u] == 0x00u && gtk_kd[pos + 3u] == 0x0Fu &&
                gtk_kd[pos + 4u] == 0xACu && gtk_kd[pos + 5u] == 0x01u) {
                memcpy(st->gtk, gtk_kd + pos + 8u, 16u);
                st->flags |= (u8)WIFI_FLG_GTK_VALID;
                break;
            }
            pos += 2u + (u32)tlen;
        }
    }

    u32 rsp_msg = (kinfo & WPA2_KEY_INFO_PAIRWISE) ? 4u : 5u;
    *tx_len_out = mc_wifi_build_eapol(st, rsp_msg, tx_out);
    if (kinfo & WPA2_KEY_INFO_PAIRWISE) {
        memset(st->tx_pn, 0, sizeof(st->tx_pn));
        memset(st->rx_pn, 0, sizeof(st->rx_pn));
    }
    st->flags  |= (u8)WIFI_FLG_PTK_VALID;
    st->state   = (u8)WIFI_ST_CONNECTED;
    return 3;
}
