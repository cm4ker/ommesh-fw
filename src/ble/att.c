/* ============================================================================
 * MeshCore Shared Freestanding C — BLE ATT / GATT Server (Nordic UART Service)
 * Handles 1..12: GAP (0x1800), GATT (0x1801), NUS (6E400001..3, RX=9, TX=11, CCCD=12).
 * ============================================================================ */
#include "mc_ble.h"

#define ATT_HANDLE_RX   9u
#define ATT_HANDLE_TX   11u
#define ATT_HANDLE_CCCD 12u
#define ATT_HANDLE_LAST 12u

static const u8 k_uuid_nus_svc[16] = {
    0x9Eu,0xCAu,0xDCu,0x24u,0x0Eu,0xE5u,0xA9u,0xE0u,
    0x93u,0xF3u,0xA3u,0xB5u,0x01u,0x00u,0x40u,0x6Eu
};
static const u8 k_uuid_nus_rx[16] = {
    0x9Eu,0xCAu,0xDCu,0x24u,0x0Eu,0xE5u,0xA9u,0xE0u,
    0x93u,0xF3u,0xA3u,0xB5u,0x02u,0x00u,0x40u,0x6Eu
};
static const u8 k_uuid_nus_tx[16] = {
    0x9Eu,0xCAu,0xDCu,0x24u,0x0Eu,0xE5u,0xA9u,0xE0u,
    0x93u,0xF3u,0xA3u,0xB5u,0x03u,0x00u,0x40u,0x6Eu
};

/* Shared internal utilities */
u32 ble_ct_memeq(const u8 *a, const u8 *b, u32 len) {
    u32 diff = 0;
    for (u32 i = 0; i < len; i++) diff |= (u32)(a[i] ^ b[i]);
    return (diff == 0u) ? 1u : 0u;
}

void ble_flip_copy(u8 *dst, const u8 *src, u32 len) {
    for (u32 i = 0; i < len; i++) dst[i] = src[len - 1u - i];
}

/* Chokepoint for LESC secrets: use the hardware TRNG wherever it is linked (all
 * ISAs + the emulator harness). The weak reference keeps unit-test links that do
 * not provide hal_rng_fill (tests/test_ble.c) working deterministically. */
extern void hal_rng_fill(u8 *dst, u32 len) __attribute__((weak));

void ble_prng_bytes(BleHost *h, u8 *dst, u32 len) {
    void (*rng_fn)(u8 *, u32) = (void (*)(u8 *, u32))mc_weak_ptr((void *)hal_rng_fill);
    if (rng_fn) {
        rng_fn(dst, len);
        return;
    }
    u32 x = h->prng_state;
    if (x == 0u) x = 0x6D2B79F5u;
    for (u32 i = 0; i < len; i++) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        dst[i] = (u8)(x & 0xFFu);
    }
    h->prng_state = x;
}

void mc_ble_init(BleHost *h, const u8 *addr6, u32 passkey) {
    memset(h, 0, sizeof(*h));
    if (addr6) memcpy(h->local_addr, addr6, 6u);
    h->local_addr_type   = 1u;
    h->mtu               = (u16)ATT_MTU_DEFAULT;
    h->passkey           = passkey;
    memcpy(h->device_name, "ommesh-fw", 10u);
    h->name_len          = 9u;
    h->smp_last_bond_idx = 0xFFu;
    u32 seed = 0xA5A55A5Au ^ passkey;
    for (u32 i = 0; i < 6u; i++) seed = (seed * 33u) ^ h->local_addr[i];
    if (seed == 0u) seed = 0x13579BDFu;
    h->prng_state = seed;
    h->prng_hi    = seed ^ 0x9E3779B9u;
    ble_prng_bytes(h, h->local_irk, 16u);
}

static u32 att_write_err(u8 *rsp, u32 rsp_cap, u8 req_op, u16 handle, u8 err_code) {
    if (rsp_cap < 5u) return 0u;
    rsp[0] = (u8)ATT_OP_ERROR_RSP;
    rsp[1] = req_op;
    mc_wr_le16(rsp + 2u, handle);
    rsp[4] = err_code;
    return 5u;
}

static u32 att_attr_uuid(u16 handle, u8 out16[16]) {
    switch (handle) {
        case 1: case 6: case 7:  mc_wr_le16(out16, 0x2800u); return 2u;
        case 2: case 4: case 8: case 10: mc_wr_le16(out16, 0x2803u); return 2u;
        case 3:  mc_wr_le16(out16, 0x2A00u); return 2u;
        case 5:  mc_wr_le16(out16, 0x2A01u); return 2u;
        case 9:  memcpy(out16, k_uuid_nus_rx, 16u); return 16u;
        case 11: memcpy(out16, k_uuid_nus_tx, 16u); return 16u;
        case 12: mc_wr_le16(out16, 0x2902u); return 2u;
        default: return 0u;
    }
}

static u16 att_group_end(u16 handle) {
    if (handle == 1u) return 5u;
    if (handle == 7u) return 0xFFFFu;
    return handle;
}

static i32 att_read_attr(const BleHost *h, u16 handle, u8 buf[24], u8 *out_err) {
    switch (handle) {
        case 1: mc_wr_le16(buf, 0x1800u); return 2;
        case 2: buf[0] = 0x02u; mc_wr_le16(buf + 1u, 3u); mc_wr_le16(buf + 3u, 0x2A00u); return 5;
        case 3: {
            u32 n = 0;
            while (n < 22u && h->device_name[n] != 0u) { buf[n] = h->device_name[n]; n++; }
            return (i32)n;
        }
        case 4: buf[0] = 0x02u; mc_wr_le16(buf + 1u, 5u); mc_wr_le16(buf + 3u, 0x2A01u); return 5;
        case 5: buf[0] = 0u; buf[1] = 0u; return 2;
        case 6: mc_wr_le16(buf, 0x1801u); return 2;
        case 7: memcpy(buf, k_uuid_nus_svc, 16u); return 16;
        case 8: buf[0] = 0x0Cu; mc_wr_le16(buf + 1u, 9u); memcpy(buf + 3u, k_uuid_nus_rx, 16u); return 19;
        case 9: *out_err = (u8)ATT_ERR_READ_NOT_PERM; return -1;
        case 10: buf[0] = 0x12u; mc_wr_le16(buf + 1u, 11u); memcpy(buf + 3u, k_uuid_nus_tx, 16u); return 19;
        case 11:
            if (!h->authenticated) {
                *out_err = h->keyed ? (u8)ATT_ERR_INSUFF_ENC : (u8)ATT_ERR_INSUFF_AUTH;
                return -1;
            }
            return 0;
        case 12: mc_wr_le16(buf, h->cccd); return 2;
        default: *out_err = (u8)ATT_ERR_INVALID_HANDLE; return -1;
    }
}

u32 mc_ble_handle_att(BleHost *h, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap) {
    if (req_len == 0u) return 0u;
    u32 eff_mtu = h->mtu;
    if (eff_mtu > rsp_cap) eff_mtu = rsp_cap;

    u8 op = req[0];
    u8 uuid_buf[16], val_buf[24];
    u8 err_code = 0;

    /* A peer can also act as a GATT server during discovery. Its indication
     * must be confirmed even when we do not use the attribute. An ATT Error
     * here can interfere with a simultaneous client request (e.g. MTU). */
    if (op == 0x1Du) { /* Handle Value Indication */
        if (req_len < 3u || !rsp_cap) return 0u;
        rsp[0] = 0x1Eu; /* Handle Value Confirmation */
        return 1u;
    }
    if (op == 0x1Bu || op == 0x23u) return 0u; /* Single/multiple notifications */

    /* Android can use a queued write for APP_START even after a local
     * MTU response. Only one sequential NUS RX frame can be outstanding
     * on our single ATT bearer. The HAL consumes rx_len after each PDU. */
    if (!h->authenticated) h->prepared_len = 0u;
    if (op == 0x16u || op == 0x18u) {
        u32 staged = h->prepared_len;
        h->prepared_len = 0u;
        h->rx_len = 0u;
        if (op == 0x18u) { /* Execute Write */
            if (req_len != 2u || req[1] > 1u)
                return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
            if (!rsp_cap) return 0u;
            if (req[1]) {
                if (!h->authenticated)
                    return att_write_err(rsp, rsp_cap, op, ATT_HANDLE_RX,
                                         h->keyed ? (u8)ATT_ERR_INSUFF_ENC : (u8)ATT_ERR_INSUFF_AUTH);
                h->rx_len = staged;
            }
            rsp[0] = 0x19u;
            return 1u;
        }
        /* Any rejected fragment invalidates the entire staged message. */
        if (req_len < 5u || req_len > eff_mtu)
            return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        u16 handle = mc_rd_le16(req + 1u);
        if (handle != ATT_HANDLE_RX)
            return att_write_err(rsp, rsp_cap, op, handle, (!handle || handle > ATT_HANDLE_LAST)
                                 ? (u8)ATT_ERR_INVALID_HANDLE : (u8)ATT_ERR_WRITE_NOT_PERM);
        if (!h->authenticated)
            return att_write_err(rsp, rsp_cap, op, handle,
                                 h->keyed ? (u8)ATT_ERR_INSUFF_ENC : (u8)ATT_ERR_INSUFF_AUTH);
        u32 offset = mc_rd_le16(req + 3u);
        if (offset != staged)
            return att_write_err(rsp, rsp_cap, op, handle, (u8)ATT_ERR_INVALID_OFFSET);
        u32 n = req_len - 5u;
        u32 rx_limit = (u32)COMP_MAX_FRAME_SIZE;
        {
            u8 h0 = 0u, h1 = 0u;
            u32 have = 0u;
            if (offset == 0u) {
                if (n >= 1u) h0 = req[5];
                if (n >= 2u) h1 = req[6];
                have = n;
            } else {
                if (staged >= 1u) h0 = h->rx_buf[0];
                if (staged >= 2u) h1 = h->rx_buf[1];
                else if (staged == 1u && n >= 1u) h1 = req[5];
                have = staged + n;
            }
            if (have >= 2u && h0 == MCEP_OPCODE && h1 == MCEP_SUB_TX_QUEUE_SEND) {
                rx_limit = (u32)MC_COMP_FRAME_IN_MAX;
            }
        }
        if (!n || offset + n > rx_limit)
            return att_write_err(rsp, rsp_cap, op, handle, (u8)ATT_ERR_INVALID_LEN);
        memcpy(h->rx_buf + offset, req + 5u, n);
        h->prepared_len = offset + n;
        memcpy(rsp + 1u, req + 1u, req_len - 1u);
        rsp[0] = 0x17u;
        return req_len;
    }

    if (op == (u8)ATT_OP_EXCHANGE_MTU_REQ) {
        if (req_len != 3u) return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        u16 m = mc_rd_le16(req + 1u);
        if (m < (u16)ATT_MTU_DEFAULT) m = (u16)ATT_MTU_DEFAULT;
        if (m > (u16)ATT_MTU_MAX)     m = (u16)ATT_MTU_MAX;
        h->mtu = m;
        if (rsp_cap < 3u) return 0u;
        rsp[0] = (u8)ATT_OP_EXCHANGE_MTU_RSP;
        mc_wr_le16(rsp + 1u, (u16)ATT_MTU_MAX);
        return 3u;
    }

    /* Response to an Exchange MTU Request sent by this device (the S3 HAL asks
     * once per link when the client never did, so replies longer than 20 bytes
     * are not silently dropped). A response never gets a reply. */
    if (op == (u8)ATT_OP_EXCHANGE_MTU_RSP) {
        if (req_len == 3u) {
            u16 m = mc_rd_le16(req + 1u);
            if (m < (u16)ATT_MTU_DEFAULT) m = (u16)ATT_MTU_DEFAULT;
            if (m > (u16)ATT_MTU_MAX)     m = (u16)ATT_MTU_MAX;
            h->mtu = m;
        }
        return 0u;
    }

    if (op == (u8)ATT_OP_FIND_INFO_REQ) {
        if (req_len != 5u) return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        u16 start = mc_rd_le16(req + 1u), end = mc_rd_le16(req + 3u);
        if (start == 0u || start > end) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_INVALID_HANDLE);
        if (end > ATT_HANDLE_LAST) end = ATT_HANDLE_LAST;

        u32 first_ulen = 0, out_len = 2u;
        for (u16 cur = start; cur <= end; cur++) {
            u32 ulen = att_attr_uuid(cur, uuid_buf);
            if (ulen == 0u) break;
            if (first_ulen == 0u) {
                if (4u + ulen > eff_mtu) break;
                first_ulen = ulen;
            } else if (ulen != first_ulen) {
                break;
            }
            if (out_len + 2u + ulen > eff_mtu) break;
            mc_wr_le16(rsp + out_len, cur);
            memcpy(rsp + out_len + 2u, uuid_buf, ulen);
            out_len += 2u + ulen;
        }
        if (first_ulen == 0u) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_ATTR_NOT_FOUND);
        rsp[0] = (u8)ATT_OP_FIND_INFO_RSP;
        rsp[1] = (first_ulen == 2u) ? 1u : 2u;
        return out_len;
    }

    if (op == (u8)ATT_OP_FIND_BY_TYPE_REQ) {
        if (req_len < 5u) return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        u16 start = mc_rd_le16(req + 1u), end = mc_rd_le16(req + 3u);
        if (start == 0u || start > end) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_INVALID_HANDLE);
        if (req_len < 7u) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_INVALID_PDU);
        if (end > ATT_HANDLE_LAST) end = ATT_HANDLE_LAST;

        rsp[0] = (u8)ATT_OP_FIND_BY_TYPE_RSP;
        u32 out_len = 1u;
        u32 exp_vlen = req_len - 7u;
        for (u16 cur = start; cur <= end; cur++) {
            if (att_attr_uuid(cur, uuid_buf) != 2u) continue;
            if (uuid_buf[0] != req[5] || uuid_buf[1] != req[6]) continue;
            i32 vlen = att_read_attr(h, cur, val_buf, &err_code);
            if (vlen < 0 || (u32)vlen != exp_vlen) continue;
            if (!ble_ct_memeq(val_buf, req + 7u, exp_vlen)) continue;
            if (out_len + 4u > eff_mtu) continue;
            mc_wr_le16(rsp + out_len, cur);
            mc_wr_le16(rsp + out_len + 2u, att_group_end(cur));
            out_len += 4u;
        }
        if (out_len == 1u) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_ATTR_NOT_FOUND);
        return out_len;
    }

    if (op == (u8)ATT_OP_READ_BY_TYPE_REQ) {
        if (req_len < 5u) return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        u16 start = mc_rd_le16(req + 1u), end = mc_rd_le16(req + 3u);
        if (start == 0u || start > end) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_INVALID_HANDLE);
        u32 req_ulen = req_len - 5u;
        if (req_ulen != 2u && req_ulen != 16u) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_INVALID_PDU);
        if (end > ATT_HANDLE_LAST) end = ATT_HANDLE_LAST;

        i32 first_vlen = -1;
        u32 out_len = 2u;
        for (u16 cur = start; cur <= end; cur++) {
            u32 ulen = att_attr_uuid(cur, uuid_buf);
            if (ulen != req_ulen || !ble_ct_memeq(uuid_buf, req + 5u, ulen)) continue;
            i32 vlen = att_read_attr(h, cur, val_buf, &err_code);
            if (vlen < 0) {
                if (first_vlen < 0) return att_write_err(rsp, rsp_cap, op, cur, err_code);
                break;
            }
            if (first_vlen < 0) {
                if (eff_mtu < 4u) return 0u;
                u32 kept = (u32)vlen;
                if (kept > eff_mtu - 4u) kept = eff_mtu - 4u;
                if (kept > 253u) kept = 253u;
                first_vlen = vlen;
                rsp[0] = (u8)ATT_OP_READ_BY_TYPE_RSP;
                rsp[1] = (u8)(kept + 2u);
                mc_wr_le16(rsp + 2u, cur);
                memcpy(rsp + 4u, val_buf, kept);
                out_len = kept + 4u;
            } else {
                if (vlen != first_vlen || out_len + 2u + (u32)vlen > eff_mtu) break;
                mc_wr_le16(rsp + out_len, cur);
                memcpy(rsp + out_len + 2u, val_buf, (u32)vlen);
                out_len += 2u + (u32)vlen;
            }
        }
        if (first_vlen < 0) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_ATTR_NOT_FOUND);
        return out_len;
    }

    if (op == (u8)ATT_OP_READ_REQ || op == (u8)ATT_OP_READ_BLOB_REQ) {
        u16 offset = 0;
        if (op == (u8)ATT_OP_READ_REQ) {
            if (req_len != 3u) return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        } else {
            if (req_len != 5u) return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
            offset = mc_rd_le16(req + 3u);
        }
        u16 handle = mc_rd_le16(req + 1u);
        i32 vlen = att_read_attr(h, handle, val_buf, &err_code);
        if (vlen < 0) return att_write_err(rsp, rsp_cap, op, handle, err_code);
        if (offset > (u16)vlen) return att_write_err(rsp, rsp_cap, op, handle, (u8)ATT_ERR_INVALID_OFFSET);
        if (eff_mtu == 0u) return 0u;
        u32 rem = (u32)vlen - offset;
        if (rem > eff_mtu - 1u) rem = eff_mtu - 1u;
        rsp[0] = (u8)(op + 1u);
        memcpy(rsp + 1u, val_buf + offset, rem);
        return rem + 1u;
    }

    if (op == (u8)ATT_OP_READ_BY_GROUP_REQ) {
        if (req_len < 5u) return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        u16 start = mc_rd_le16(req + 1u), end = mc_rd_le16(req + 3u);
        if (start == 0u || start > end) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_INVALID_HANDLE);
        u32 req_ulen = req_len - 5u;
        if (req_ulen != 2u && req_ulen != 16u) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_INVALID_PDU);
        if (req_ulen != 2u || mc_rd_le16(req + 5u) != 0x2800u) {
            return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_UNSUPP_GROUP);
        }
        static const u16 k_svcs[3] = { 1u, 6u, 7u };
        u32 first_vlen = 0, out_len = 2u;
        for (u32 i = 0; i < 3u; i++) {
            u16 cur = k_svcs[i];
            if (cur < start || cur > end) continue;
            i32 vlen = att_read_attr(h, cur, val_buf, &err_code);
            if (vlen <= 0) continue;
            if (first_vlen == 0u) {
                if ((u32)vlen + 6u > eff_mtu) break;
                first_vlen = (u32)vlen;
                rsp[0] = (u8)ATT_OP_READ_BY_GROUP_RSP;
                rsp[1] = (u8)(vlen + 4);
            } else if ((u32)vlen != first_vlen) {
                break;
            }
            if (out_len + 4u + (u32)vlen > eff_mtu) break;
            mc_wr_le16(rsp + out_len, cur);
            mc_wr_le16(rsp + out_len + 2u, att_group_end(cur));
            memcpy(rsp + out_len + 4u, val_buf, (u32)vlen);
            out_len += 4u + (u32)vlen;
        }
        if (first_vlen == 0u) return att_write_err(rsp, rsp_cap, op, start, (u8)ATT_ERR_ATTR_NOT_FOUND);
        return out_len;
    }

    if (op == (u8)ATT_OP_WRITE_REQ || op == (u8)ATT_OP_WRITE_CMD) {
        u32 is_cmd = (op & 0x40u) ? 1u : 0u;
        if (req_len < 3u) return is_cmd ? 0u : att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_INVALID_PDU);
        u16 handle = mc_rd_le16(req + 1u);
        u32 vlen = req_len - 3u;
        u8 werr = 0;

        if (handle == ATT_HANDLE_RX) {
            h->prepared_len = 0u;
            if (!h->authenticated) {
                werr = h->keyed ? (u8)ATT_ERR_INSUFF_ENC : (u8)ATT_ERR_INSUFF_AUTH;
            } else if (vlen > (u32)COMP_MAX_FRAME_SIZE &&
                       (vlen > MC_COMP_FRAME_IN_MAX ||
                        req[3] != MCEP_OPCODE || req[4] != MCEP_SUB_TX_QUEUE_SEND)) {
                werr = (u8)ATT_ERR_INVALID_LEN;
            } else {
                h->rx_len = vlen;
                memcpy(h->rx_buf, req + 3u, vlen);
            }
        } else if (handle == ATT_HANDLE_CCCD) {
            if (!h->authenticated) {
                werr = h->keyed ? (u8)ATT_ERR_INSUFF_ENC : (u8)ATT_ERR_INSUFF_AUTH;
            } else if (vlen != 2u) {
                werr = (u8)ATT_ERR_INVALID_LEN;
            } else {
                h->cccd = mc_rd_le16(req + 3u);
            }
        } else if (handle >= 1u && handle <= ATT_HANDLE_LAST) {
            werr = (u8)ATT_ERR_WRITE_NOT_PERM;
        } else {
            werr = (u8)ATT_ERR_INVALID_HANDLE;
        }

        if (is_cmd) return 0u;
        if (werr != 0u) return att_write_err(rsp, rsp_cap, op, handle, werr);
        if (rsp_cap == 0u) return 0u;
        rsp[0] = (u8)ATT_OP_WRITE_RSP;
        return 1u;
    }

    if ((op & 0x40u) != 0u) return 0u;
    if (op == 0x1Eu || (op <= 0x19u && (op & 1u) != 0u)) return 0u;
    return att_write_err(rsp, rsp_cap, op, 0u, (u8)ATT_ERR_REQ_NOT_SUPP);
}

u32 mc_ble_build_notify(const BleHost *h, const u8 *data, u32 len, u8 *out, u32 out_cap) {
    if (!h->authenticated || (h->cccd & 1u) == 0u) return 0u;
    u32 cap = h->mtu;
    if (cap > out_cap) cap = out_cap;
    if (cap < 3u) return 0u;
    u32 n = len;
    if (n > cap - 3u) n = cap - 3u;
    out[0] = (u8)ATT_OP_HANDLE_VALUE_NTF;
    mc_wr_le16(out + 1u, (u16)ATT_HANDLE_TX);
    memcpy(out + 3u, data, n);
    return n + 3u;
}
