/* ============================================================================
 * MeshCore Shared Freestanding C — 802.11 MAC + WPA1/WPA2/WPA3-SAE + ESP-NOW
 * Portable across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * Supports:
 *   - Open, WPA1-PSK (CCMP), WPA/WPA2 Mixed (TKIP GTK + CCMP PTK),
 *     WPA2-PSK (CCMP), WPA2-PSK-SHA256 + 802.11w PMF, WPA3-Personal SAE (HnP+H2E)
 *   - Full 802.11b/g/n rates (Extended Supported Rates Tag 50: 24..54 Mbps),
 *     OFDM-only BSS (g/n/ax only), and HT Capabilities IE (Tag 45) for n-only
 * ============================================================================ */
#include "mc_net.h"

extern void hal_rng_fill(u8 *out, u32 len) __attribute__((weak));

#define WIFI_FLG_AP_M2_OK 0x40u

/* In-place STA PTK rekey staging, previous-TK RX grace & GTK M1 retry tracking (ABI-neutral) */
static const WifiMacState *g_wmac_rekey_owner;
static u8                  g_wmac_rekey_pend;
static u8                  g_wmac_rekey_ptk[48];
static const WifiMacState *g_wmac_prev_tk_owner;
static u8                  g_wmac_prev_tk_valid;
static u8                  g_wmac_prev_tk[16];
static u8                  g_wmac_prev_tx_pn[8];
static u8                  g_wmac_prev_rx_pn_tid[8][6];
static const WifiMacState *g_wmac_gtk_owner;
static u8                  g_wmac_gtk_cnt_set;
static u8                  g_wmac_gtk_cnt[8];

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
static const u8 k_std_rates[12] = {
    0x02u, 0x04u, 0x0Bu, 0x16u, /* 1, 2, 5.5, 11 Mbps (802.11b) */
    0x0Cu, 0x12u, 0x18u, 0x24u, /* 6, 9, 12, 18 Mbps (802.11g OFDM) */
    0x30u, 0x48u, 0x60u, 0x6Cu  /* 24, 36, 48, 54 Mbps (802.11g Ext OFDM) */
};
static const u8 k_rates_ie[10] = {
    0x01u, 0x08u, 0x82u, 0x84u, 0x8Bu, 0x96u, 0x0Cu, 0x12u, 0x18u, 0x24u
};
static const u8 k_ext_rates_ie[6] = {
    0x32u, 0x04u, 0x30u, 0x48u, 0x60u, 0x6Cu
};
static const u8 k_ofdm_rates_ie[10] = {
    0x01u, 0x08u, 0x8Cu, 0x12u, 0x98u, 0x24u, 0xB0u, 0x48u, 0x60u, 0x6Cu
};
/* Minimal 20 MHz 802.11n MCS0-7 HT Capabilities IE (emitted only if AP sets require_ht) */
static const u8 k_ht_cap_ie[28] = {
    0x2Du, 0x1Au,
    0x00u, 0x00u, /* HT Cap Info: 20 MHz only, no 40 MHz, no SGI, no Greenfield */
    0x00u,        /* A-MPDU Params: min */
    0xFFu, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, /* MCS 0..7 */
    0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
    0x00u, 0x00u, /* HT Ext Cap */
    0x00u, 0x00u, 0x00u, 0x00u, /* TxBF */
    0x00u         /* ASEL */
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

static void wmac_fill_rand(const WifiMacState *st, u8 *out, u32 len, u8 salt) {
    void (*rng)(u8 *, u32) = (void (*)(u8 *, u32))mc_weak_ptr(hal_rng_fill);
    if (rng) {
        rng(out, len);
    } else {
        u8 m5 = (u8)(st->mac[5] ^ salt ^ (u8)st->seq);
        for (u32 i = 0u; i < len; i++) {
            out[i] = (u8)((i * 29u + 0x37u) ^ m5);
            m5 = (u8)(m5 + 13u);
        }
    }
}

static u32 wmac_prepare_sae(WifiMacState *st) {
    u8 rand32[32], mask32[32];
    wmac_fill_rand(st, rand32, 32u, 0xA1u);
    wmac_fill_rand(st, mask32, 32u, 0x5Eu);
    u32 use_h2e = (st->ap_caps & WIFI_APCAP_SAE_H2E) ? 1u : 0u;
    return mc_sae_prepare_commit(&st->sae, st->mac, st->bssid,
                                 st->ssid, st->ssid_len,
                                 st->pwd, st->pwd_len,
                                 use_h2e, rand32, mask32);
}

void mc_wifi_init(WifiMacState *st, const u8 *mac6, u32 mode,
                  const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len) {
    memset(st, 0, sizeof(*st));
    if (g_wmac_rekey_owner == st) {
        g_wmac_rekey_owner = 0;
        g_wmac_rekey_pend  = 0u;
        memset(g_wmac_rekey_ptk, 0, sizeof(g_wmac_rekey_ptk));
    }
    if (g_wmac_prev_tk_owner == st) {
        g_wmac_prev_tk_owner = 0;
        g_wmac_prev_tk_valid = 0u;
        memset(g_wmac_prev_tk, 0, sizeof(g_wmac_prev_tk));
        memset(g_wmac_prev_tx_pn, 0, sizeof(g_wmac_prev_tx_pn));
    }
    if (g_wmac_gtk_owner == st) {
        g_wmac_gtk_owner   = 0;
        g_wmac_gtk_cnt_set = 0u;
    }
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
            st->pmk_ready       = 1u;
            st->ap_group_cipher = (u8)WIFI_CIPHER_CCMP;
            st->ap_akm          = (u8)WIFI_AKM_WPA2_PSK;
            st->key_desc_ver    = (u8)WPA2_KEY_INFO_VER_AES;
            memcpy(st->rsn_ie, k_rsn_ie, sizeof(k_rsn_ie));
            st->rsn_ie_len      = (u8)sizeof(k_rsn_ie);
        }
    }

    wmac_fill_rand(st, st->anonce, 32u, 0x11u);
    wmac_fill_rand(st, st->snonce, 32u, 0x22u);
    wmac_fill_rand(st, st->gtk,    16u, 0x33u);
    st->gtk_idx = 1u;
    st->tx_rate = (u8)WIFI_TX_RATE_1M;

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

    if (st->mode == (u8)WIFI_MODE_STA &&
        (st->ap_akm == (u8)WIFI_AKM_WPA2_SHA256 || st->ap_akm == (u8)WIFI_AKM_WPA3_SAE)) {
        mc_wpa2_kdf_sha256(st->pmk, 32u, "Pairwise key expansion", data, 76u, out_ptk48, 48u);
    } else {
        mc_wpa2_prf512(st->pmk, data, 76u, out_ptk48, 48u);
    }
}

static void wmac_eapol_mic(const WifiMacState *st, const u8 *kck16,
                           const u8 *ep, u32 mic_len, u8 out16[16]) {
    if (st->mode == (u8)WIFI_MODE_STA &&
        (st->key_desc_ver == (u8)WPA2_KEY_INFO_VER_CMAC ||
         st->ap_akm == (u8)WIFI_AKM_WPA2_SHA256 ||
         st->ap_akm == (u8)WIFI_AKM_WPA3_SAE)) {
        mc_aes128_cmac(kck16, ep, mic_len, out16);
    } else {
        u8 tmp[20];
        mc_hmac_sha1(kck16, 16u, ep, mic_len, tmp);
        memcpy(out16, tmp, 16u);
    }
}

void mc_wifi_reset_sta_keys(WifiMacState *st) {
    if (g_wmac_rekey_owner == st) {
        g_wmac_rekey_owner = 0;
        g_wmac_rekey_pend  = 0u;
        memset(g_wmac_rekey_ptk, 0, sizeof(g_wmac_rekey_ptk));
    }
    if (g_wmac_prev_tk_owner == st) {
        g_wmac_prev_tk_owner = 0;
        g_wmac_prev_tk_valid = 0u;
        memset(g_wmac_prev_tk, 0, sizeof(g_wmac_prev_tk));
        memset(g_wmac_prev_tx_pn, 0, sizeof(g_wmac_prev_tx_pn));
    }
    if (g_wmac_gtk_owner == st) {
        g_wmac_gtk_owner   = 0;
        g_wmac_gtk_cnt_set = 0u;
    }
    st->flags &= (u8)~(WIFI_FLG_PTK_VALID | WIFI_FLG_GTK_VALID);
    memset(st->ptk, 0, sizeof(st->ptk));
    memset(st->tx_pn, 0, sizeof(st->tx_pn));
    memset(st->rx_pn, 0, sizeof(st->rx_pn));
    memset(st->rx_pn_tid, 0, sizeof(st->rx_pn_tid));
    memset(st->mgmt_rx_pn, 0, sizeof(st->mgmt_rx_pn));
    st->mgmt_rx_pn_set = 0u;
    st->gtk_pn_set     = 0u;
    st->eapol_cnt_set  = 0u;
    st->igtk_id        = 0u;
    st->sae_state      = (st->ap_akm == (u8)WIFI_AKM_WPA3_SAE) ? 1u : 0u;
    memset(&st->sae, 0, sizeof(st->sae));
    wmac_fill_rand(st, st->snonce, 32u, (u8)(st->snonce[0] + 1u));
}

void mc_wifi_derive_ptk(WifiMacState *st) {
    wmac_derive_ptk_into(st, st->anonce, st->snonce, st->ptk);
}

/* ============================================================================
 * Beacon / ProbeResp Full IE Parser & Dynamic AP Security/Rate Selection
 * ============================================================================ */
/* The packet number starts over only with a new key: installing the same one again would let
 * recorded group frames in. */
static void wmac_install_gtk(WifiMacState *st, const u8 *gtk16) {
    if (!(st->flags & WIFI_FLG_GTK_VALID) || memcmp(st->gtk, gtk16, 16u) != 0) st->gtk_pn_set = 0u;
    memcpy(st->gtk, gtk16, 16u);
}

static u32 wmac_match_ssid(const u8 *frame, u32 len, const u8 *ssid, u32 ssid_len) {
    if (len < 38u || ssid_len == 0u) return 0u;
    /* Fast path: Tag 0 is first IE per 802.11 */
    if (frame[36] == 0u) {
        if (frame[37] != ssid_len || 38u + ssid_len > len) return 0u;
        return memcmp(frame + 38u, ssid, ssid_len) == 0;
    }
    u32 off = 36u;
    while (off + 2u <= len) {
        u8 id = frame[off], ilen = frame[off + 1u];
        if (off + 2u + ilen > len) break;
        if (id == 0u) {
            return (ilen == ssid_len && memcmp(frame + off + 2u, ssid, ssid_len) == 0);
        }
        off += 2u + ilen;
    }
    return 0u;
}

static void wmac_parse_rates_ie(const u8 *ie, u32 ilen, u16 *basic_io, u16 *supp_io, u8 *caps_io) {
    for (u32 i = 0u; i < ilen; i++) {
        u8 r = ie[i];
        if (r == 0xFFu) {
            *caps_io |= (u8)WIFI_APCAP_REQ_HT; /* BSS Membership Selector 127 = HT-only */
            continue;
        }
        u8 rate = (u8)(r & 0x7Fu);
        for (u32 k = 0u; k < 12u; k++) {
            if (k_std_rates[k] == rate) {
                *supp_io |= (u16)(1u << k);
                if (r & 0x80u) *basic_io |= (u16)(1u << k);
                break;
            }
        }
    }
}

u32 mc_wifi_parse_beacon_ies(const u8 *frame, u32 len, u8 *out_ch, u8 *out_group,
                             u8 *out_akm, u8 *out_caps, u16 *out_basic_rates,
                             u16 *out_supp_rates) {
    if (len < 38u) return 0u;
    u8  ch = 0u, ht_ch = 0u;
    u8  caps = (frame[34] & 0x10u) ? (u8)WIFI_APCAP_PRIVACY : 0u;
    u16 basic_rates = 0u, supp_rates = 0u;

    u8  has_rsn = 0u, rsn_grp = (u8)WIFI_CIPHER_CCMP, rsn_akm_mask = 0u;
    u8  has_wpa1 = 0u, wpa1_grp = (u8)WIFI_CIPHER_TKIP, wpa1_ccmp_pw = 0u;

    u32 off = 36u;
    while (off + 2u <= len) {
        u8 id = frame[off], ilen = frame[off + 1u];
        if (off + 2u + (u32)ilen > len) break;
        const u8 *d = frame + off + 2u;

        if (id == 3u && ilen == 1u && d[0] >= 1u && d[0] <= 13u) {
            ch = d[0];
        } else if (id == 61u && ilen >= 1u && d[0] >= 1u && d[0] <= 13u) {
            ht_ch = d[0];
        } else if (id == 1u || id == 50u) {
            wmac_parse_rates_ie(d, ilen, &basic_rates, &supp_rates, &caps);
        } else if (id == 48u /* RSN IE */ && ilen >= 8u && mc_rd_le16(d) == 1u) {
            has_rsn = 1u;
            if (d[2] == 0x00u && d[3] == 0x0Fu && d[4] == 0xACu) {
                rsn_grp = d[5];
            }
            u32 pos = 6u;
            if (pos + 2u <= ilen) {
                u16 pw_cnt = mc_rd_le16(d + pos);
                pos += 2u + (u32)pw_cnt * 4u;
            }
            if (pos + 2u <= ilen) {
                u16 akm_cnt = mc_rd_le16(d + pos);
                pos += 2u;
                for (u32 a = 0u; a < akm_cnt && pos + 4u <= ilen; a++, pos += 4u) {
                    if (d[pos] == 0x00u && d[pos + 1u] == 0x0Fu && d[pos + 2u] == 0xACu) {
                        u8 t = d[pos + 3u];
                        if (t == 2u)      rsn_akm_mask |= 0x01u; /* WPA2-PSK */
                        else if (t == 6u) rsn_akm_mask |= 0x02u; /* WPA2-PSK-SHA256 */
                        else if (t == 8u) rsn_akm_mask |= 0x04u; /* WPA3-SAE */
                    }
                }
            }
            if (pos + 2u <= ilen) {
                u16 rcaps = mc_rd_le16(d + pos);
                if (rcaps & 0x0080u) caps |= (u8)WIFI_APCAP_PMF_CAP;
                if (rcaps & 0x0040u) caps |= (u8)WIFI_APCAP_PMF_REQ;
            }
        } else if (id == 244u /* RSNXE */ && ilen >= 1u) {
            if (d[0] & 0x20u) caps |= (u8)WIFI_APCAP_SAE_H2E;
        } else if (id == 221u /* Vendor IE */ && ilen >= 12u &&
                   d[0] == 0x00u && d[1] == 0x50u && d[2] == 0xF2u && d[3] == 0x01u &&
                   mc_rd_le16(d + 4u) == 1u) {
            has_wpa1 = 1u;
            if (d[6] == 0x00u && d[7] == 0x50u && d[8] == 0xF2u) wpa1_grp = d[9];
            u32 pos = 10u;
            if (pos + 2u <= ilen) {
                u16 pw_cnt = mc_rd_le16(d + pos);
                pos += 2u;
                for (u32 k = 0u; k < pw_cnt && pos + 4u <= ilen; k++, pos += 4u) {
                    if (d[pos] == 0x00u && d[pos + 1u] == 0x50u &&
                        d[pos + 2u] == 0xF2u && d[pos + 3u] == 0x04u) {
                        wpa1_ccmp_pw = 1u;
                    }
                }
            }
        }
        off += 2u + (u32)ilen;
    }

    if (ch == 0u) ch = ht_ch;
    /* OFDM-only detection: AP has OFDM rates AND zero 11b rates (or zero 11b basic rates) */
    if ((supp_rates & 0x0FF0u) != 0u &&
        (((supp_rates & 0x000Fu) == 0u) ||
         (basic_rates != 0u && (basic_rates & 0x000Fu) == 0u))) {
        caps |= (u8)WIFI_APCAP_OFDM;
    }

    u8 grp = (u8)WIFI_CIPHER_CCMP;
    u8 akm = (u8)WIFI_AKM_OPEN;
    if (has_rsn) {
        grp = (rsn_grp == (u8)WIFI_CIPHER_TKIP) ? (u8)WIFI_CIPHER_TKIP : (u8)WIFI_CIPHER_CCMP;
        if ((rsn_akm_mask & 0x01u) && !(caps & WIFI_APCAP_PMF_REQ)) {
            akm = (u8)WIFI_AKM_WPA2_PSK;
        } else if (rsn_akm_mask & 0x02u) {
            akm = (u8)WIFI_AKM_WPA2_SHA256;
        } else if (rsn_akm_mask & 0x04u) {
            akm = (u8)WIFI_AKM_WPA3_SAE;
        } else if (rsn_akm_mask & 0x01u) {
            akm = (u8)WIFI_AKM_WPA2_PSK;
        } else {
            akm = (u8)WIFI_AKM_WPA2_PSK;
        }
    } else if (has_wpa1 && wpa1_ccmp_pw) {
        grp   = (wpa1_grp == (u8)WIFI_CIPHER_TKIP) ? (u8)WIFI_CIPHER_TKIP : (u8)WIFI_CIPHER_CCMP;
        akm   = (u8)WIFI_AKM_WPA1_PSK;
        caps |= (u8)WIFI_APCAP_WPA1;
    } else if (caps & WIFI_APCAP_PRIVACY) {
        akm = (u8)WIFI_AKM_WPA2_PSK;
    }

    if (out_ch)          *out_ch          = ch;
    if (out_group)       *out_group       = grp;
    if (out_akm)         *out_akm         = akm;
    if (out_caps)        *out_caps        = caps;
    if (out_basic_rates) *out_basic_rates = basic_rates;
    if (out_supp_rates)  *out_supp_rates  = supp_rates;
    return 1u;
}

/* With a password configured an open network of the same name is not ours: joining it
 * would hand all traffic to whoever put it up. */
u32 mc_wifi_akm_allowed(const WifiMacState *st, u8 akm) {
    return (st->pwd_len == 0u || akm != (u8)WIFI_AKM_OPEN) ? 1u : 0u;
}

void mc_wifi_select_ap(WifiMacState *st, const u8 *bssid6, u8 ch, u8 group_cipher,
                       u8 akm, u8 caps, u16 basic_rates, u16 supp_rates, i32 rssi) {
    memcpy(st->bssid, bssid6, 6u);
    if (ch >= 1u && ch <= 13u) st->channel = ch;
    st->rssi             = rssi;
    st->ap_basic_rates   = basic_rates;
    st->ap_supp_rates_lo = (u8)(supp_rates & 0xFFu);
    st->ap_supp_rates_hi = (u8)(supp_rates >> 8);
    st->ap_caps          = caps;
    st->last_status      = 0u;
    /* Keep management/auth/handshake on the lowest basic rate (1M on mixed b/g/n APs,
     * 6M on OFDM-only APs); data TX upgrades to 6M OFDM once WIFI_ST_CONNECTED. */
    st->tx_rate          = (caps & WIFI_APCAP_OFDM) ? (u8)WIFI_TX_RATE_6M : (u8)WIFI_TX_RATE_1M;
    st->ap_rsnxe_len     = 0u;

    if (st->pwd_len < 8u || akm == (u8)WIFI_AKM_OPEN) {
        st->flags           &= (u8)~WIFI_FLG_WPA2;
        st->ap_akm           = (u8)WIFI_AKM_OPEN;
        st->ap_group_cipher  = (u8)WIFI_CIPHER_NONE;
        st->key_desc_ver     = 0u;
        st->rsn_ie_len       = 0u;
    } else {
        st->flags           |= (u8)WIFI_FLG_WPA2;
        st->ap_akm           = akm;
        st->ap_group_cipher  = (group_cipher == (u8)WIFI_CIPHER_TKIP)
                               ? (u8)WIFI_CIPHER_TKIP : (u8)WIFI_CIPHER_CCMP;

        if (akm == (u8)WIFI_AKM_WPA1_PSK) {
            /* Legacy WPA1 Vendor IE (24B): Group=TKIP/CCMP, Pairwise=CCMP, AKM=PSK */
            static const u8 k_wpa1[24] = {
                0xDDu, 0x16u, 0x00u, 0x50u, 0xF2u, 0x01u, 0x01u, 0x00u,
                0x00u, 0x50u, 0xF2u, 0x02u,
                0x01u, 0x00u, 0x00u, 0x50u, 0xF2u, 0x04u,
                0x01u, 0x00u, 0x00u, 0x50u, 0xF2u, 0x02u
            };
            memcpy(st->rsn_ie, k_wpa1, 24u);
            st->rsn_ie[11]   = st->ap_group_cipher;
            st->rsn_ie_len   = 24u;
            st->key_desc_ver = (u8)WPA2_KEY_INFO_VER_AES;
        } else {
            memcpy(st->rsn_ie, k_rsn_ie, 22u);
            st->rsn_ie[7]  = st->ap_group_cipher;
            st->rsn_ie[19] = (akm == (u8)WIFI_AKM_WPA3_SAE) ? 0x08u
                           : ((akm == (u8)WIFI_AKM_WPA2_SHA256) ? 0x06u : 0x02u);
            u16 rcaps = 0u;
            if (akm == (u8)WIFI_AKM_WPA3_SAE) {
                rcaps = (caps & WIFI_APCAP_PMF_REQ) ? 0x00C0u : 0x0080u;
                st->ap_caps     |= (u8)WIFI_APCAP_PMF_ON;
                st->key_desc_ver = (u8)WPA2_KEY_INFO_VER_AKM;
                if (caps & WIFI_APCAP_SAE_H2E) st->ap_rsnxe_len = 3u;
            } else if (akm == (u8)WIFI_AKM_WPA2_SHA256) {
                rcaps = 0x0080u; /* MFPC=1 */
                st->ap_caps     |= (u8)WIFI_APCAP_PMF_ON;
                st->key_desc_ver = (u8)WPA2_KEY_INFO_VER_CMAC;
            } else {
                if (caps & WIFI_APCAP_PMF_REQ) {
                    rcaps = 0x0080u;
                    st->ap_caps |= (u8)WIFI_APCAP_PMF_ON;
                }
                st->key_desc_ver = (u8)WPA2_KEY_INFO_VER_AES;
            }
            st->rsn_ie[20] = (u8)(rcaps & 0xFFu);
            st->rsn_ie[21] = (u8)(rcaps >> 8);
            st->rsn_ie_len = 22u;
        }

        if (akm != (u8)WIFI_AKM_WPA3_SAE && !st->pmk_ready) {
            mc_pbkdf2_sha1(st->pwd, st->pwd_len, st->ssid, st->ssid_len, 4096u, st->pmk);
            st->pmk_ready = 1u;
        }
    }

    mc_wifi_reset_sta_keys(st);
    st->state = (u8)WIFI_ST_AUTH;
}

/* ============================================================================
 * ESP-NOW Wrap / Unwrap & 802.11 Data Wrap / Unwrap (CCMP + TKIP GTK RX)
 * ============================================================================ */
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

/* CCMP transmits only the low 48 bits. Refuse exhaustion before writing
 * anything, including when a declined pair falls back to one MPDU. */
static u32 wmac_next_pn(u8 *out, const u8 *prev) {
    u32 lo = mc_rd_le32(prev) + 1u;
    u32 hi = mc_rd_le16(prev + 4u) + (lo == 0u);
    if (hi > 0xFFFFu) return 0u;
    mc_wr_le32(out, lo);
    mc_wr_le16(out + 4u, (u16)hi);
    return 1u;
}

static void wmac_data_header(WifiMacState *st, const u8 *eth, u8 *out80211) {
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
}

u32 mc_wifi_wrap_pair(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out, u32 cap) {
    return mc_wifi_wrap_fragments(st, eth, eth_len, out, cap, 2u);
}

u32 mc_wifi_wrap_fragments(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out, u32 cap, u32 parts) {
    static const u8 zero[6] = {0};
    /* A single protected MPDU would be eth_len - 14 + 8 + 24 + 16.
     * Check the range before doing arithmetic on untrusted lengths. */
    if (!st || !eth || !out || cap < MC_WIFI_PAIR_BUF || eth_len < 690u - 34u || eth_len > 1556u - 34u ||
        st->mode != WIFI_MODE_STA || st->state != WIFI_ST_CONNECTED ||
        !(st->flags & WIFI_FLG_PTK_VALID) || ((st->bssid[0] | eth[0]) & 1u) ||
        !memcmp(st->bssid, zero, 6u) || !memcmp(eth, zero, 6u) ||
        mc_rd_be16(eth + 12u) == ETHERTYPE_EAPOL) return 0u;

    u32 count = parts & 3u;
    if (parts & MC_WIFI_PLAN) {
        if (!mc_wifi_slow_ack48(st) || (eth_len > 768u-34u && eth_len <= 1480u-34u))
            return 0u;
        u8 tag = out[eth_len <= 768u-34u ? 831u : MC_WIFI_PAIR_BUF-1u];
        if ((tag & 15u) != 14u || (count != 3u && tag != 14u) ||
            ((tag >> 4) == 1u) != !!(parts & MC_WIFI_BALANCED)) return 0u;
    }
    if (count == 1u) {
        if (parts != (MC_WIFI_PLAN | 1u) || eth_len > 768u-34u) return 0u;
    } else if ((parts & ~MC_WIFI_PLAN) != 2u &&
               ((parts & ~(MC_WIFI_PLAN | MC_WIFI_BALANCED)) != 3u ||
                eth_len <= 1480u - 34u || !mc_wifi_slow_ack48(st))) return 0u;
    /* Check space for the whole sequence before writing any header.
     * This synchronous encoder owns the PN until all MPDUs are ready.
     * Advance it in wire order without staging PNs on the stack. */
    if (mc_rd_le16(st->tx_pn + 4u) == 0xffffu &&
        mc_rd_le32(st->tx_pn) > 0xffffffffu - count) return 0u;
    u32 bytes = eth_len - 6u;
    u32 first = bytes, middle = 0u, offset = 0u;
    if (count == 3u) {
        const u16 *layout = mc_wifi_triple_lengths(out, parts);
        first = layout[0] - 40u;
        middle = layout[1] - 40u;
        offset = first + 48u;
        mc_wr_le16(out + offset + middle + 46u, (u16)(bytes - first - middle + 40u));
    } else if (count == 2u) {
        first = (bytes + 1u) >> 1;
        u32 limit = mc_wifi_pair_cap(st, bytes + 80u) - 40u;
        if (first > limit) first = limit;
        middle = bytes - first;
        offset = mc_wifi_pair_offset(bytes + 80u);
        mc_wr_le16(out + offset - 2u, (u16)(first + 40u));
    }
    wmac_data_header(st, eth, out);
    out[1] |= (u8)WLAN_FC1_PROTECTED;
    if (count > 1u) mc_wr_le16(out + 2u, 60u);
    /* Authenticate and encrypt in place. The forward CTR pass is
     * safe when plaintext and ciphertext have the same address. */
    u8 *pt = out + 32u;
    memcpy(pt, k_llc_hdr, 6u);
    memcpy(pt + 6u, eth + 12u, first - 6u);
    if (count > 1u) out[1] |= 4u;
    wmac_next_pn(st->tx_pn, st->tx_pn);
    mc_ccmp_encrypt(st->ptk + 32u, out, st->tx_pn, pt, first, out + 24u);
    if (count == 1u) return (bytes + 40u) | MC_WIFI_SINGLE | MC_WIFI_PLAN;
    u8 *second = out + offset;
    for (u32 i = 0; i < 24u; ++i) second[i] = out[i];
    second[22] |= 1u;
    if (count == 2u) second[1] &= (u8)~4u;
    wmac_next_pn(st->tx_pn, st->tx_pn);
    mc_ccmp_encrypt(st->ptk + 32u, second, st->tx_pn, eth + first + 6u, middle, second + 24u);
    if (count == 2u) return (bytes + 80u) | (parts & MC_WIFI_PLAN);
    u8 *last = second + middle + 48u;
    for (u32 i = 0; i < 24u; ++i) last[i] = out[i];
    last[22] |= 2u;
    last[1] &= (u8)~4u;
    wmac_next_pn(st->tx_pn, st->tx_pn);
    mc_ccmp_encrypt(st->ptk + 32u, last, st->tx_pn, eth + first + middle + 6u,
                    bytes - first - middle, last + 24u);
    return (bytes + 120u) | MC_WIFI_TRIPLE | (parts & ~3u);
}

u32 mc_wifi_wrap_data(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out80211, u32 cap) {
    if (eth_len < (u32)ETH_HDR_LEN) return 0u;
    u32 pay_len = eth_len - (u32)ETH_HDR_LEN;
    if (pay_len > 1520u || cap < pay_len + 32u) return 0u;
    if ((st->flags & WIFI_FLG_PTK_VALID) &&
        (cap < pay_len + 48u || !wmac_next_pn(st->tx_pn, st->tx_pn))) return 0u;
    wmac_data_header(st, eth, out80211);

    /* IEEE 802.11i: once PTK is installed, encrypt ALL unicast data frames including
     * Group Key M2 (EAPOL); 4-way M1..M4 run before WIFI_FLG_PTK_VALID is set. */
    if ((st->flags & WIFI_FLG_PTK_VALID) != 0u) {
        out80211[1] |= (u8)WLAN_FC1_PROTECTED;
        u8 llc_pt[1536];
        memcpy(llc_pt, k_llc_hdr, 6u);
        llc_pt[6] = eth[12]; llc_pt[7] = eth[13];
        memcpy(llc_pt + 8u, eth + ETH_HDR_LEN, pay_len);

        return 24u + mc_ccmp_encrypt(st->ptk + 32u, out80211, st->tx_pn, llc_pt, pay_len + 8u, out80211 + 24u);
    }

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
        u8 is_mcast = (u8)(frame[4] & 1u);
        u32 tid = (frame[0] & 0x80u) ? (u32)(frame[24] & 0x07u) : 0u;
        u8 pn6[6];
        i32 d;
        if (blen > sizeof(dec_buf)) return -1;

        if (is_mcast) {
            if (!(st->flags & WIFI_FLG_GTK_VALID)) return -1;
            if (blen < 8u) return -1;
            const u8 *iv = frame + hlen;
            u32 tkip = (st->mode == (u8)WIFI_MODE_STA && st->ap_group_cipher == (u8)WIFI_CIPHER_TKIP) ? 1u : 0u;
            pn6[0] = tkip ? iv[2] : iv[0];      /* TKIP: TSC1, seed, TSC0; CCMP: PN0, PN1 */
            pn6[1] = tkip ? iv[0] : iv[1];
            memcpy(pn6 + 2u, iv + 4u, 4u);
            if (st->gtk_pn_set && !wmac_pn_gt(pn6, st->rx_pn_gtk)) return -1; /* group replay */
            if (tkip) {
                d = mc_tkip_decrypt(st->gtk, st->gtk_mic, frame, frame + hlen, blen, dec_buf);
            } else {
                d = mc_ccmp_decrypt(st->gtk, frame, frame + hlen, blen, dec_buf);
            }
        } else {
            if (!(st->flags & WIFI_FLG_PTK_VALID)) return -1;
            if (blen < 16u) return -1;
            pn6[0] = frame[hlen + 0u]; pn6[1] = frame[hlen + 1u];
            pn6[2] = frame[hlen + 4u]; pn6[3] = frame[hlen + 5u];
            pn6[4] = frame[hlen + 6u]; pn6[5] = frame[hlen + 7u];
            d = -1;
            u32 used_prev_tk = 0u;
            if (wmac_pn_gt(pn6, st->rx_pn_tid[tid])) {
                d = mc_ccmp_decrypt(st->ptk + 32u, frame, frame + hlen, blen, dec_buf);
                if (d >= 0 && g_wmac_prev_tk_owner == st) {
                    /* First frame decrypted with new PTK retires the old TK grace slot */
                    g_wmac_prev_tk_valid = 0u;
                    memset(g_wmac_prev_tk, 0, sizeof(g_wmac_prev_tk));
                    memset(g_wmac_prev_tx_pn, 0, sizeof(g_wmac_prev_tx_pn));
                }
            }
            if (d < 0 && g_wmac_prev_tk_valid != 0u && g_wmac_prev_tk_owner == st &&
                wmac_pn_gt(pn6, g_wmac_prev_rx_pn_tid[tid])) {
                d = mc_ccmp_decrypt(g_wmac_prev_tk, frame, frame + hlen, blen, dec_buf);
                if (d >= 0) used_prev_tk = 1u;
            }
            if (d < 0) return -1;
            if (used_prev_tk) {
                memcpy(g_wmac_prev_rx_pn_tid[tid], pn6, 6u);
            } else {
                memcpy(st->rx_pn_tid[tid], pn6, 6u);
                if (tid == 0u) memcpy(st->rx_pn, pn6, 6u);
            }
            blen = (u32)d;
            llc  = dec_buf;
            goto ccmp_done;
        }
        if (d < 0) return -1;
        if (is_mcast) {
            memcpy(st->rx_pn_gtk, pn6, 6u);
            st->gtk_pn_set = 1u;
        }
        blen = (u32)d;
        llc  = dec_buf;
ccmp_done:;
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

/* ============================================================================
 * 802.11 Management & EAPOL Frame Builders
 * ============================================================================ */
static u8 *wmac_write_rates(const WifiMacState *st, u8 *p, u32 is_assoc_req) {
    if (is_assoc_req && st->mode == (u8)WIFI_MODE_STA) {
        u16 br = st->ap_basic_rates;
        if (st->ap_caps & WIFI_APCAP_OFDM) {
            /* OFDM-only AP (g/n/ax): 8 OFDM rates in Tag 1 mirroring AP basic flags */
            if ((br & 0x0FF0u) == 0u) br = 0x0150u; /* 6, 12, 24 Mbps basic */
            *p++ = 0x01u; *p++ = 8u;
            for (u32 k = 4u; k < 12u; k++) {
                u8 v = k_std_rates[k];
                if (br & (1u << k)) v |= 0x80u;
                *p++ = v;
            }
            return p;
        }
        /* Standard b/g/n AP: 8 rates in Tag 1 + 4 rates (24..54 Mbps) in Tag 50 */
        if (br == 0u) br = 0x000Fu;
        *p++ = 0x01u; *p++ = 8u;
        for (u32 k = 0u; k < 8u; k++) {
            u8 v = k_std_rates[k];
            if (br & (1u << k)) v |= 0x80u;
            *p++ = v;
        }
        *p++ = 0x32u; *p++ = 4u;
        for (u32 k = 8u; k < 12u; k++) {
            u8 v = k_std_rates[k];
            if (br & (1u << k)) v |= 0x80u;
            *p++ = v;
        }
        return p;
    }

    if (st->mode == (u8)WIFI_MODE_STA && st->tx_rate == (u8)WIFI_TX_RATE_6M) {
        memcpy(p, k_ofdm_rates_ie, sizeof(k_ofdm_rates_ie));
        return p + sizeof(k_ofdm_rates_ie);
    }
    memcpy(p, k_rates_ie, sizeof(k_rates_ie));
    p += sizeof(k_rates_ie);
    memcpy(p, k_ext_rates_ie, sizeof(k_ext_rates_ie));
    return p + sizeof(k_ext_rates_ie);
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
        if (st->mode == (u8)WIFI_MODE_STA && st->ap_akm == (u8)WIFI_AKM_WPA3_SAE) {
            /* WPA3-SAE Auth: algo=3, seq=1 (Commit) or seq=2 (Confirm) */
            p[0] = 3u; p[1] = 0u;
            if (st->sae_state <= 1u) {
                if (!(st->sae.flags & 0x02u)) {
                    if (!wmac_prepare_sae(st)) return 0u;
                }
                st->sae_state = 1u;
                p[2] = 1u; p[3] = 0u;
                u16 stc = (st->sae.flags & 0x08u) ? 126u : 0u;
                mc_wr_le16(p + 4u, stc);
                u32 bl = mc_sae_build_commit_body(&st->sae, p + 6u, 200u);
                return bl ? (30u + bl) : 0u;
            }
            p[2] = 2u; p[3] = 0u;
            p[4] = 0u; p[5] = 0u;
            u32 bl = mc_sae_build_confirm_body(&st->sae, p + 6u, 64u);
            return bl ? (30u + bl) : 0u;
        }
        /* Open System Auth (algo=0) */
        p[0] = 0u; p[1] = 0u;
        p[2] = (st->mode == (u8)WIFI_MODE_AP) ? 2u : 1u; p[3] = 0u;
        p[4] = 0u; p[5] = 0u;
        return 30u;
    }
    if (subtype == (u32)WLAN_SUB_ASSOC_RESP || subtype == 0x30u /* REASSOC_RESP */) {
        p[0] = 0x11u; p[1] = 0x04u;
        p[2] = 0u; p[3] = 0u;
        p[4] = 0x01u; p[5] = 0xC0u;
        p = wmac_write_rates(st, p + 6u, 0u);
        return (u32)(p - out);
    }
    if (subtype == (u32)WLAN_SUB_PROBE_REQ) {
        *p++ = 0u; *p++ = st->ssid_len;
        memcpy(p, st->ssid, st->ssid_len); p += st->ssid_len;
        p = wmac_write_rates(st, p, 0u);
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
    p = wmac_write_rates(st, p, (subtype == (u32)WLAN_SUB_ASSOC_REQ) ? 1u : 0u);
    if (subtype == (u32)WLAN_SUB_BEACON || subtype == (u32)WLAN_SUB_PROBE_RESP) {
        *p++ = 3u; *p++ = 1u; *p++ = st->channel;
    }
    if (subtype == (u32)WLAN_SUB_ASSOC_REQ && (st->ap_caps & WIFI_APCAP_REQ_HT)) {
        memcpy(p, k_ht_cap_ie, sizeof(k_ht_cap_ie));
        p += sizeof(k_ht_cap_ie);
    }
    if (st->flags & WIFI_FLG_WPA2) {
        if (st->mode == (u8)WIFI_MODE_STA && st->rsn_ie_len >= 8u && st->rsn_ie_len <= sizeof(st->rsn_ie)) {
            memcpy(p, st->rsn_ie, st->rsn_ie_len);
            p += st->rsn_ie_len;
            if (subtype == (u32)WLAN_SUB_ASSOC_REQ && st->ap_rsnxe_len == 3u) {
                *p++ = 0xF4u; *p++ = 0x01u; *p++ = 0x20u; /* RSNXE: SAE H2E */
            }
        } else {
            memcpy(p, k_rsn_ie, sizeof(k_rsn_ie));
            p += sizeof(k_rsn_ie);
        }
    }
    return (u32)(p - out);
}

u32 mc_wifi_build_eapol(WifiMacState *st, u32 msg_num, u8 *out80211) {
    u8 eth[224];
    memset(eth, 0, sizeof(eth));
    memcpy(eth + 0u, (st->mode == (u8)WIFI_MODE_AP) ? st->peer_mac : st->bssid, 6u);
    memcpy(eth + 6u, st->mac, 6u);
    eth[12] = 0x88u; eth[13] = 0x8Eu;

    u8 *ep = eth + 14u;
    ep[0] = (u8)EAPOL_VER_2;
    ep[1] = (u8)EAPOL_TYPE_KEY;
    ep[4] = (st->mode == (u8)WIFI_MODE_STA && (st->ap_caps & WIFI_APCAP_WPA1))
            ? (u8)EAPOL_KEY_DESC_WPA1 : (u8)EAPOL_KEY_DESC_RSN;
    ep[8] = (msg_num == 2u || msg_num == 4u || msg_num == 5u) ? 0u : 16u;
    memcpy(ep + 9u, st->replay_cnt, 8u);

    u16 ver = (st->mode == (u8)WIFI_MODE_STA)
              ? (u16)(st->key_desc_ver & WPA2_KEY_INFO_VER_MASK)
              : (u16)WPA2_KEY_INFO_VER_AES;
    u32 kd_len = 0u;
    if (msg_num == 1u) {
        mc_wr_be16(ep + 5u, (u16)WPA2_M1_INFO);
        memcpy(ep + 17u, st->anonce, 32u);
    } else if (msg_num == 2u) {
        u16 kinfo2 = (u16)(WPA2_KEY_INFO_MIC | WPA2_KEY_INFO_PAIRWISE | ver);
        mc_wr_be16(ep + 5u, kinfo2);
        memcpy(ep + 17u, st->snonce, 32u);
        if (st->mode == (u8)WIFI_MODE_STA && st->rsn_ie_len >= 8u && st->rsn_ie_len <= sizeof(st->rsn_ie)) {
            memcpy(ep + 99u, st->rsn_ie, st->rsn_ie_len);
            kd_len = st->rsn_ie_len;
            if (st->ap_rsnxe_len == 3u) {
                ep[99u + kd_len + 0u] = 0xF4u;
                ep[99u + kd_len + 1u] = 0x01u;
                ep[99u + kd_len + 2u] = 0x20u;
                kd_len += 3u;
            }
        } else {
            memcpy(ep + 99u, k_rsn_ie, 22u);
            kd_len = 22u;
        }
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
        u16 kinfo5 = (u16)(WPA2_KEY_INFO_MIC | WPA2_KEY_INFO_SECURE | ver);
        mc_wr_be16(ep + 5u, kinfo5);
    } else {
        u16 sec4 = (st->mode == (u8)WIFI_MODE_STA && (st->ap_caps & WIFI_APCAP_WPA1))
                   ? 0u : (u16)WPA2_KEY_INFO_SECURE;
        u16 kinfo4 = (u16)(WPA2_KEY_INFO_MIC | sec4 | WPA2_KEY_INFO_PAIRWISE | ver);
        mc_wr_be16(ep + 5u, kinfo4);
    }

    mc_wr_be16(ep + 2u,  (u16)(kd_len + 95u));
    mc_wr_be16(ep + 97u, (u16)kd_len);

    if (msg_num != 1u) {
        u8 mic[16];
        const u8 *mic_kck = (st == g_wmac_rekey_owner && g_wmac_rekey_pend &&
                             (msg_num == 2u || msg_num == 4u))
                            ? g_wmac_rekey_ptk : st->ptk;
        wmac_eapol_mic(st, mic_kck, ep, kd_len + 99u, mic);
        memcpy(ep + 81u, mic, 16u);
    }
    return mc_wifi_wrap_data(st, eth, kd_len + 99u + 14u, out80211, 288u);
}

/* ============================================================================
 * Main 802.11 RX Dispatcher (Management + SAE + EAPOL + Data + ESP-NOW)
 * ============================================================================ */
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
            if (fc0 == (u8)WLAN_SUB_ASSOC_REQ || fc0 == 0x20u /* REASSOC_REQ */) {
                if ((st->flags & WIFI_FLG_AP_CLI_AUTH) && memcmp(frame + 10u, st->peer_mac, 6u) != 0) {
                    return 0;
                }
                memcpy(st->peer_mac, frame + 10u, 6u);
                st->flags = (u8)((st->flags | WIFI_FLG_AP_CLI_ASSOC) &
                                 ~(WIFI_FLG_PTK_VALID | WIFI_FLG_AP_CLI_AUTH | WIFI_FLG_AP_M2_OK));
                memset(st->ptk, 0, sizeof(st->ptk));
                memset(st->tx_pn, 0, sizeof(st->tx_pn));
                memset(st->rx_pn, 0, sizeof(st->rx_pn));
                memset(st->rx_pn_tid, 0, sizeof(st->rx_pn_tid));
                memset(st->replay_cnt, 0, 8u);
                st->replay_cnt[7] = 1u;
                u32 rsp_sub = (fc0 == 0x20u) ? 0x30u : (u32)WLAN_SUB_ASSOC_RESP;
                *tx_len_out = mc_wifi_build_mgmt(st, rsp_sub, tx_out);
                return 3;
            }
            if (fc0 == (u8)WLAN_SUB_DEAUTH || fc0 == (u8)WLAN_SUB_DISASSOC) {
                if (len >= 24u && memcmp(frame + 4u, st->mac, 6u) == 0 &&
                    memcmp(frame + 10u, st->peer_mac, 6u) == 0) {
                    st->flags &= (u8)~(WIFI_FLG_AP_CLI_ASSOC | WIFI_FLG_AP_CLI_AUTH |
                                       WIFI_FLG_PTK_VALID | WIFI_FLG_AP_M2_OK);
                    memset(st->peer_mac, 0, sizeof(st->peer_mac));
                    memset(st->ptk, 0, sizeof(st->ptk));
                    memset(st->tx_pn, 0, sizeof(st->tx_pn));
                    memset(st->rx_pn, 0, sizeof(st->rx_pn));
                    memset(st->rx_pn_tid, 0, sizeof(st->rx_pn_tid));
                }
                return 0;
            }
            return 0;
        }

        /* STA mode management */
        if (st->state == (u8)WIFI_ST_SCAN) {
            if (fc0 != (u8)WLAN_SUB_BEACON && fc0 != (u8)WLAN_SUB_PROBE_RESP) return 0;
            if (!wmac_match_ssid(frame, len, st->ssid, st->ssid_len)) return 0;
            u8 ch = 0u, grp = (u8)WIFI_CIPHER_CCMP, akm = (u8)WIFI_AKM_WPA2_PSK, caps = 0u;
            u16 br = 0u, sr = 0u;
            mc_wifi_parse_beacon_ies(frame, len, &ch, &grp, &akm, &caps, &br, &sr);
            if (!mc_wifi_akm_allowed(st, akm)) return 0;
            mc_wifi_select_ap(st, frame + 16u, ch, grp, akm, caps, br, sr, st->rssi);
            *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
            return 3;
        }

        if (fc0 == (u8)WLAN_SUB_DEAUTH || fc0 == (u8)WLAN_SUB_DISASSOC) {
            u32 da_me    = (len >= 26u && memcmp(frame + 4u, st->mac, 6u) == 0) ? 1u : 0u;
            u32 da_bcast = (!da_me && len >= 26u && memcmp(frame + 4u, k_bcast, 6u) == 0 &&
                            memcmp(frame + 10u, st->bssid, 6u) == 0) ? 1u : 0u;
            if ((!da_me && !da_bcast) || memcmp(frame + 16u, st->bssid, 6u) != 0) return 0;
            u16 reason = 0u;
            if (da_me && (frame[1] & (u8)WLAN_FC1_PROTECTED)) {
                /* 802.11w PMF unicast CCMP-protected Deauth/Disassoc */
                if (!(st->flags & WIFI_FLG_PTK_VALID) || len < 42u) return 0;
                u8 pn6[6], dec[32];
                pn6[0] = frame[24]; pn6[1] = frame[25];
                pn6[2] = frame[28]; pn6[3] = frame[29];
                pn6[4] = frame[30]; pn6[5] = frame[31];
                if (st->mgmt_rx_pn_set && !wmac_pn_gt(pn6, st->mgmt_rx_pn)) return 0;
                u32 blen = len - 24u;
                if (blen > sizeof(dec) + 16u) return 0;
                i32 d = mc_ccmp_decrypt(st->ptk + 32u, frame, frame + 24u, blen, dec);
                if (d < 2) return 0;
                memcpy(st->mgmt_rx_pn, pn6, 6u);
                st->mgmt_rx_pn_set = 1u;
                reason = mc_rd_le16(dec);
            } else {
                /* Ignore forged plaintext Deauth/Disassoc when 802.11w PMF is active */
                if ((st->ap_caps & WIFI_APCAP_PMF_ON) && (st->flags & WIFI_FLG_PTK_VALID)) {
                    return 0;
                }
                /* A forged Deauth during SAE would restart the slow key computation again and
                 * again. A real refusal comes as an authentication status, or the timer retries. */
                if (st->state == (u8)WIFI_ST_AUTH && st->ap_akm == (u8)WIFI_AKM_WPA3_SAE) return 0;
                reason = mc_rd_le16(frame + 24u);
            }
            st->last_status = (u16)(0x8000u | reason);
            mc_wifi_reset_sta_keys(st);
            st->state  = (u8)WIFI_ST_AUTH;
            *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
            return 3;
        }

        if (st->state == (u8)WIFI_ST_AUTH) {
            if (fc0 != (u8)WLAN_SUB_AUTH || len < 30u) return 0;
            if (memcmp(frame + 4u, st->mac, 6u) != 0) return 0;
            u16 algo   = mc_rd_le16(frame + 24u);
            u16 aseq   = mc_rd_le16(frame + 26u);
            u16 status = mc_rd_le16(frame + 28u);

            if (st->ap_akm == (u8)WIFI_AKM_WPA3_SAE) {
                if (algo != 3u) {
                    if (status != 0u) st->last_status = status;
                    return 0;
                }
                if (aseq == 1u && status == 76u /* ANTI_CLOGGING_TOKEN_REQ */) {
                    if (len >= 34u && mc_rd_le16(frame + 30u) == 19u) {
                        const u8 *tp = frame + 32u;
                        u32 tl = len - 32u;
                        if (tl >= 3u && tp[0] == 255u && tp[2] == 93u && (u32)tp[1] >= 1u &&
                            2u + (u32)tp[1] <= tl) {
                            tl = (u32)tp[1] - 1u;
                            tp += 3u;
                        }
                        if (tl > sizeof(st->sae.token)) tl = sizeof(st->sae.token);
                        memcpy(st->sae.token, tp, tl);
                        st->sae.token_len = (u8)tl;
                        *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
                        return 3;
                    }
                    return 0;
                }
                if (aseq == 1u && (status == 0u || status == 126u) && st->sae_state == 1u) {
                    if (mc_sae_process_commit(&st->sae, frame + 30u, len - 30u,
                                              st->pmk, st->pmkid) != 0) {
                        return 0;
                    }
                    st->pmk_ready = 0u; /* PMK is now per-session SAE PMK */
                    st->sae_state = 2u;
                    *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_AUTH, tx_out);
                    return 3;
                }
                if (aseq == 2u && status == 0u && st->sae_state == 2u) {
                    if (!mc_sae_verify_confirm(&st->sae, frame + 30u, len - 30u)) return 0;
                    st->sae_state = 3u;
                    st->state     = (u8)WIFI_ST_ASSOC;
                    *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_ASSOC_REQ, tx_out);
                    return 3;
                }
                if (status != 0u) st->last_status = status;
                return 0;
            }

            if (status != 0u) {
                st->last_status = status;
                return 0;
            }
            st->state = (u8)WIFI_ST_ASSOC;
            *tx_len_out = mc_wifi_build_mgmt(st, (u32)WLAN_SUB_ASSOC_REQ, tx_out);
            return 3;
        }

        if (st->state == (u8)WIFI_ST_ASSOC) {
            if (fc0 != (u8)WLAN_SUB_ASSOC_RESP || len < 30u) return 0;
            if (memcmp(frame + 4u, st->mac, 6u) != 0) return 0;
            u16 status = mc_rd_le16(frame + 26u);
            if (status != 0u) {
                st->last_status = status;
                return 0;
            }
            st->aid   = mc_rd_le16(frame + 28u) & 0x3FFFu;
            st->state = (st->flags & WIFI_FLG_WPA2) ? (u8)WIFI_ST_EAPOL_M1 : (u8)WIFI_ST_CONNECTED;
            if (st->state == (u8)WIFI_ST_CONNECTED) {
                u32 sr = (u32)st->ap_supp_rates_lo | ((u32)st->ap_supp_rates_hi << 8);
                if ((st->ap_caps & WIFI_APCAP_OFDM) || (sr & 0x0FF0u) != 0u) {
                    st->tx_rate = (u8)WIFI_TX_RATE_6M;
                }
            }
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
    u32 eapol_body = (u32)mc_rd_be16(ep + 2u);
    u32 mic_len = 4u + eapol_body;
    if (mic_len < 99u || mic_len > eplen) mic_len = eplen;
    u16 kinfo = mc_rd_be16(ep + 5u);

    if (st->mode == (u8)WIFI_MODE_AP) {
        if (!(st->flags & WIFI_FLG_AP_CLI_ASSOC) || memcmp(eth_out + 6u, st->peer_mac, 6u) != 0) {
            return 0;
        }
        if (!(kinfo & WPA2_KEY_INFO_MIC)) return 0;
        /* The handshake is over: a repeated M2 or M4 must not touch the installed key or reset
         * its packet numbers (key stream reuse). A client starts anew with an association. */
        if (st->flags & WIFI_FLG_PTK_VALID) return 0;
        u8 saved_mic[16], calc[16];
        if (!(kinfo & WPA2_KEY_INFO_SECURE)) {
            /* AP M2: derive candidate PTK and verify MIC BEFORE mutating state */
            if (memcmp(ep + 9u, st->replay_cnt, 8u) != 0) return 0;
            u8 cand_ptk[48];
            wmac_derive_ptk_into(st, st->anonce, ep + 17u, cand_ptk);
            memcpy(saved_mic, ep + 81u, 16u);
            memset(ep + 81u, 0, 16u);
            wmac_eapol_mic(st, cand_ptk, ep, mic_len, calc);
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
        wmac_eapol_mic(st, st->ptk, ep, mic_len, calc);
        if (!wmac_ct_eq16(calc, saved_mic)) return 0;
        memset(st->tx_pn, 0, sizeof(st->tx_pn));
        memset(st->rx_pn, 0, sizeof(st->rx_pn));
        memset(st->rx_pn_tid, 0, sizeof(st->rx_pn_tid));
        st->flags |= (u8)(WIFI_FLG_PTK_VALID | WIFI_FLG_GTK_VALID | WIFI_FLG_AP_CLI_AUTH);
        st->flags &= (u8)~WIFI_FLG_AP_M2_OK;
        return 3;
    }

    /* STA EAPOL (Addr2 == st->bssid already verified in mc_wifi_unwrap_data;
     * do not reject bridged/CAPsMAN APs where Addr3/SA differs from BSSID). */
    if (!(kinfo & WPA2_KEY_INFO_MIC)) {
        /* M1 */
        if (st->flags & WIFI_FLG_PTK_VALID) {
            /* Ignore unencrypted M1 once PTK is active (prevents DoS/downgrade).
             * Encrypted M1 starts an in-place PTK rekey without dropping IP/TCP/MQTT! */
            if (!(frame[1] & (u8)WLAN_FC1_PROTECTED)) return 0;
            if (st->state != (u8)WIFI_ST_CONNECTED) return 0;
            if (st->eapol_cnt_set) {
                i32 m1_cmp = memcmp(ep + 9u, st->eapol_rx_cnt, 8u);
                if (m1_cmp < 0 ||
                    (m1_cmp == 0 && !(g_wmac_rekey_owner == st && g_wmac_rekey_pend != 0u))) {
                    return 0;
                }
            }
            st->key_desc_ver = (u8)(kinfo & WPA2_KEY_INFO_VER_MASK);
            memcpy(st->replay_cnt, ep + 9u, 8u);
            /* On AP M1 retry with the same ANonce while rekey is pending, keep our SNonce
             * so an in-flight M3 derived from M2 #1 still passes MIC verification. */
            if (!(g_wmac_rekey_owner == st && g_wmac_rekey_pend != 0u &&
                  memcmp(st->anonce, ep + 17u, 32u) == 0)) {
                memcpy(st->anonce, ep + 17u, 32u);
                wmac_fill_rand(st, st->snonce, 32u, (u8)(st->snonce[0] ^ ep[16] ^ 0x41u));
            }
            wmac_derive_ptk_into(st, st->anonce, st->snonce, g_wmac_rekey_ptk);
            g_wmac_rekey_owner = st;
            g_wmac_rekey_pend  = 1u;
            *tx_len_out = mc_wifi_build_eapol(st, 2u, tx_out);
            return 3;
        }
        if (st->state != (u8)WIFI_ST_EAPOL_M1 && st->state != (u8)WIFI_ST_EAPOL_M3) return 0;
        /* Mirror AP's EAPOL key descriptor version (0=SAE, 2=WPA2, 3=SHA256) */
        st->key_desc_ver = (u8)(kinfo & WPA2_KEY_INFO_VER_MASK);
        memcpy(st->replay_cnt, ep + 9u, 8u);
        memcpy(st->anonce, ep + 17u, 32u);
        mc_wifi_derive_ptk(st);
        st->state   = (u8)WIFI_ST_EAPOL_M3;
        *tx_len_out = mc_wifi_build_eapol(st, 2u, tx_out);
        return 3;
    }

    /* STA M3 (including retransmitted M3 or in-place PTK rekey M3) or Group Key M1 */
    u32 is_pairwise   = (kinfo & WPA2_KEY_INFO_PAIRWISE) ? 1u : 0u;
    u32 was_connected = (st->state == (u8)WIFI_ST_CONNECTED && (st->flags & WIFI_FLG_PTK_VALID)) ? 1u : 0u;
    u32 is_ptk_rekey  = (is_pairwise && was_connected &&
                         g_wmac_rekey_owner == st && g_wmac_rekey_pend != 0u) ? 1u : 0u;
    if (is_pairwise) {
        if (st->state != (u8)WIFI_ST_EAPOL_M3 && !was_connected) return 0;
    } else {
        if (!was_connected) return 0;
    }

    const u8 *eap_ptk = is_ptk_rekey ? g_wmac_rekey_ptk : st->ptk;
    u8 saved_mic[16], calc[16], gtk_kd[256];
    memcpy(saved_mic, ep + 81u, 16u);
    memset(ep + 81u, 0, 16u);
    wmac_eapol_mic(st, eap_ptk, ep, mic_len, calc);
    if (!wmac_ct_eq16(calc, saved_mic)) return 0;
    if (st->eapol_cnt_set) {
        /* Reject older counters; allow same-counter M3 retry AND same-counter Group M1 retry
         * when our prior Group M2 was lost (e.g. BLE Phase-1 TXQ0 abort). */
        i32 cmp = memcmp(ep + 9u, st->eapol_rx_cnt, 8u);
        u32 same_gtk_retry = (!is_pairwise && cmp == 0 && g_wmac_gtk_owner == st &&
                              g_wmac_gtk_cnt_set != 0u &&
                              memcmp(ep + 9u, g_wmac_gtk_cnt, 8u) == 0) ? 1u : 0u;
        if (cmp < 0 || (cmp == 0 && !is_pairwise && !same_gtk_retry)) return 0;
    }
    u16 kdlen = mc_rd_be16(ep + 97u);
    u32 need_unwrap = (kdlen >= 16u && (!is_pairwise || !(st->ap_caps & WIFI_APCAP_WPA1))) ? 1u : 0u;
    if (!is_pairwise && kdlen < 16u) return 0;
    if (need_unwrap &&
        (kdlen > 264u || (u32)kdlen > mic_len - 99u || (((u32)kdlen - 8u) & 7u) != 0u ||
         !mc_aes_key_unwrap(eap_ptk + 16u, ep + 99u, ((u32)kdlen - 8u) >> 3, gtk_kd))) {
        return 0;
    }
    memcpy(st->eapol_rx_cnt, ep + 9u, 8u);
    st->eapol_cnt_set = 1u;
    memcpy(st->replay_cnt, ep + 9u, 8u);
    if (!is_pairwise) {
        g_wmac_gtk_owner   = st;
        g_wmac_gtk_cnt_set = 1u;
        memcpy(g_wmac_gtk_cnt, ep + 9u, 8u);
    }

    if (need_unwrap) {
        u32 kd_plain_len = (u32)kdlen - 8u;
        if (st->ap_caps & WIFI_APCAP_WPA1) {
            /* WPA1 Group Key M1 carries raw GTK directly (16B CCMP or 32B TKIP) */
            if (!is_pairwise && kd_plain_len >= 16u) {
                wmac_install_gtk(st, gtk_kd);
                if (kd_plain_len >= 32u && st->ap_group_cipher == (u8)WIFI_CIPHER_TKIP) {
                    memcpy(st->gtk_mic, gtk_kd + 16u, 16u);
                }
                st->flags |= (u8)WIFI_FLG_GTK_VALID;
            }
        } else {
            u32 pos = 0u;
            while (pos + 2u <= kd_plain_len) {
                u8 tag = gtk_kd[pos], tlen = gtk_kd[pos + 1u];
                if (pos + 2u + (u32)tlen > kd_plain_len) break;
                if (tag == 0xDDu && tlen >= 22u && pos + 24u <= kd_plain_len &&
                    gtk_kd[pos + 2u] == 0x00u && gtk_kd[pos + 3u] == 0x0Fu &&
                    gtk_kd[pos + 4u] == 0xACu && gtk_kd[pos + 5u] == 0x01u) {
                    wmac_install_gtk(st, gtk_kd + pos + 8u);
                    if (tlen >= 38u && pos + 40u <= kd_plain_len) {
                        /* 32-byte TKIP GTK: bytes 16..31 = Auth TX/RX Michael MIC keys */
                        memcpy(st->gtk_mic, gtk_kd + pos + 24u, 16u);
                    }
                    st->flags |= (u8)WIFI_FLG_GTK_VALID;
                } else if (tag == 0xDDu && tlen >= 28u && pos + 30u <= kd_plain_len &&
                           gtk_kd[pos + 2u] == 0x00u && gtk_kd[pos + 3u] == 0x0Fu &&
                           gtk_kd[pos + 4u] == 0xACu && gtk_kd[pos + 5u] == 0x09u) {
                    /* 802.11w IGTK KDE: KeyID(2) || IPN(6) || IGTK(16) */
                    st->igtk_id = gtk_kd[pos + 6u];
                    memcpy(st->igtk, gtk_kd + pos + 14u, 16u);
                }
                pos += 2u + (u32)tlen;
            }
        }
    }

    if (is_ptk_rekey) {
        /* Build M4 encrypted with old TK first, keep old TK for in-flight RX / M3 retries
         * until the first new-TK frame arrives, then install new PTK & reset PNs in-place. */
        *tx_len_out = mc_wifi_build_eapol(st, 4u, tx_out);
        memcpy(g_wmac_prev_tk, st->ptk + 32u, 16u);
        memcpy(g_wmac_prev_tx_pn, st->tx_pn, sizeof(g_wmac_prev_tx_pn));
        memcpy(g_wmac_prev_rx_pn_tid, st->rx_pn_tid, sizeof(g_wmac_prev_rx_pn_tid));
        g_wmac_prev_tk_owner = st;
        g_wmac_prev_tk_valid = 1u;
        memcpy(st->ptk, g_wmac_rekey_ptk, 48u);
        memset(g_wmac_rekey_ptk, 0, sizeof(g_wmac_rekey_ptk));
        g_wmac_rekey_owner = 0;
        g_wmac_rekey_pend  = 0u;
        memset(st->tx_pn, 0, sizeof(st->tx_pn));
        memset(st->rx_pn, 0, sizeof(st->rx_pn));
        memset(st->rx_pn_tid, 0, sizeof(st->rx_pn_tid));
        st->flags |= (u8)WIFI_FLG_PTK_VALID;
        st->state  = (u8)WIFI_ST_CONNECTED;
        return 3;
    }

    if (is_pairwise && was_connected) {
        /* AP missed our M4 and retransmitted M3: reply encrypted (never plaintext!) if M3
         * arrived protected (PTK rekey retry), or plaintext only for initial 4-way retry. */
        if (frame[1] & (u8)WLAN_FC1_PROTECTED) {
            if (g_wmac_prev_tk_valid != 0u && g_wmac_prev_tk_owner == st) {
                u8 saved_new_tk[16];
                u8 saved_new_pn[8];
                memcpy(saved_new_tk, st->ptk + 32u, 16u);
                memcpy(saved_new_pn, st->tx_pn, sizeof(saved_new_pn));
                memcpy(st->ptk + 32u, g_wmac_prev_tk, 16u);
                memcpy(st->tx_pn, g_wmac_prev_tx_pn, sizeof(st->tx_pn));
                *tx_len_out = mc_wifi_build_eapol(st, 4u, tx_out);
                memcpy(g_wmac_prev_tx_pn, st->tx_pn, sizeof(g_wmac_prev_tx_pn));
                memcpy(st->ptk + 32u, saved_new_tk, 16u);
                memcpy(st->tx_pn, saved_new_pn, sizeof(st->tx_pn));
                memset(saved_new_tk, 0, sizeof(saved_new_tk));
            } else {
                *tx_len_out = mc_wifi_build_eapol(st, 4u, tx_out);
            }
            return 3;
        }
        u8 saved_flg = st->flags;
        st->flags &= (u8)~WIFI_FLG_PTK_VALID;
        *tx_len_out = mc_wifi_build_eapol(st, 4u, tx_out);
        st->flags = saved_flg;
        return 3;
    }

    u32 rsp_msg = is_pairwise ? 4u : 5u;
    *tx_len_out = mc_wifi_build_eapol(st, rsp_msg, tx_out);
    if (is_pairwise) {
        memset(st->tx_pn, 0, sizeof(st->tx_pn));
        memset(st->rx_pn, 0, sizeof(st->rx_pn));
        memset(st->rx_pn_tid, 0, sizeof(st->rx_pn_tid));
    }
    st->flags  |= (u8)WIFI_FLG_PTK_VALID;
    st->state   = (u8)WIFI_ST_CONNECTED;
    if (is_pairwise) {
        u32 sr = (u32)st->ap_supp_rates_lo | ((u32)st->ap_supp_rates_hi << 8);
        if ((st->ap_caps & WIFI_APCAP_OFDM) || (sr & 0x0FF0u) != 0u) {
            st->tx_rate = (u8)WIFI_TX_RATE_6M;
        }
    }
    return 3;
}
