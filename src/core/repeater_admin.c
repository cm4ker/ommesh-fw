/* ============================================================================
 * MeshCore Core — Repeater Over-the-Air Admin Login, ACL & Request Dispatch
 * ============================================================================ */
#include "mc_core.h"

extern u32  mc_pass_throttle_check(NodeState *node, u32 now_ms, u32 record_fail) __attribute__((weak));
extern u32  mc_acl_add(const u8 *pub6, u8 perm) __attribute__((weak));
extern u32  mc_mcep_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 cap) __attribute__((weak));
extern u8   g_ota_req_src __attribute__((weak));
extern u32  mc_ota_dispatch_active(u8 req_type, const u8 *data, u32 len, u8 *reply, u32 cap) __attribute__((weak));
extern u32  mc_timeserve_handle_req(NodeState *node, const Packet *pkt, const u8 *secret32,
                                    const u8 *plain, u32 plain_len, Packet *out_reply_pkt) __attribute__((weak));
extern u32  mc_spooler_rx_anon_req(NodeState *node, const Packet *pkt, const u8 secret32[32],
                                   const u8 *plain, u32 dec_len, Packet *out_reply_pkt) __attribute__((weak));
extern u32  mc_fwshare_answer(u8 kind, const u8 *data, u32 data_len, u32 now_sec,
                              u8 *reply_out, u32 reply_cap) __attribute__((weak));
extern u32  hal_sensors_poll_lpp(u8 *buf, u32 cap, u32 cur_len) __attribute__((weak));

typedef struct {
    u8 pub32[MC_PUB_KEY_SIZE];
    u8 out_path_len; /* OUT_PATH_UNKNOWN (0xFF) = unknown */
    u8 out_path[MC_MAX_PATH_SIZE];
} AdminClientPath;

static AdminClientPath g_rptr_client_paths[16];

static bool path_len_to_bytes(u8 path_len, u32 *out_bytes) {
    if (path_len == OUT_PATH_UNKNOWN) return false;
    u32 hsz_m1 = (u32)(path_len >> 6);
    if (hsz_m1 >= 3u) return false;
    u32 bytes = (hsz_m1 + 1u) * (u32)(path_len & MC_PATH_HASH_COUNT_MASK);
    if (bytes > MC_MAX_PATH_SIZE) return false;
    *out_bytes = bytes;
    return true;
}

static AdminClientPath *client_path_slot(const AdminAclEntry *acl) {
    if (!acl) return NULL;
    uintptr_t base = (uintptr_t)&g_rptr_admin_acl[0];
    uintptr_t cur  = (uintptr_t)acl;
    if (cur < base) return NULL;
    u32 idx = (u32)(acl - &g_rptr_admin_acl[0]);
    if (idx >= 16u) return NULL;
    return &g_rptr_client_paths[idx];
}

static void client_path_clear(const AdminAclEntry *acl) {
    AdminClientPath *cp = client_path_slot(acl);
    if (!cp) return;
    memset(cp->pub32, 0, MC_PUB_KEY_SIZE);
    cp->out_path_len = OUT_PATH_UNKNOWN;
}

static const AdminClientPath *client_path_get(const AdminAclEntry *acl) {
    AdminClientPath *cp = client_path_slot(acl);
    if (!cp || cp->out_path_len == OUT_PATH_UNKNOWN) return NULL;
    /* Zero-initialized BSS has all-zero pub32; require exact pub32 match. */
    if (memcmp(cp->pub32, acl->pub32, MC_PUB_KEY_SIZE) != 0) return NULL;
    return cp;
}

static bool client_path_set(const AdminAclEntry *acl, u8 path_len, const u8 *path) {
    AdminClientPath *cp = client_path_slot(acl);
    u32 pbytes = 0u;
    if (!cp || !path_len_to_bytes(path_len, &pbytes)) return false;
    u8 nz = 0u;
    for (u32 i = 0u; i < MC_PUB_KEY_SIZE; i++) nz |= acl->pub32[i];
    if (nz == 0u) return false;
    memcpy(cp->pub32, acl->pub32, MC_PUB_KEY_SIZE);
    cp->out_path_len = path_len;
    if (pbytes > 0u && path) {
        memcpy(cp->out_path, path, pbytes);
    }
    return true;
}

static AdminAclEntry *find_acl_slot(const u8 *pub32) {
    u32 cnt = g_rptr_admin_cnt;
    if (cnt > 16u) cnt = 16u;
    for (u32 i = 0u; i < cnt; i++) {
        if (memcmp(g_rptr_admin_acl[i].pub32, pub32, MC_PUB_KEY_SIZE) == 0) {
            return &g_rptr_admin_acl[i];
        }
    }
    return NULL;
}

u32 mc_repeater_acl_upsert(const u8 *pub32, u8 perm, u32 last_ts) {
    return mc_repeater_acl_upsert_ex(pub32, perm, last_ts, 0u);
}

u32 mc_repeater_acl_upsert_ex(const u8 *pub32, u8 perm, u32 last_ts, u32 shared_login) {
    if (!pub32) return 0u;

    u32 cnt = g_rptr_admin_cnt;
    if (cnt > 16u) cnt = 16u;

    for (u32 i = 0u; i < cnt; i++) {
        AdminAclEntry *e = &g_rptr_admin_acl[i];
        if (memcmp(e->pub32, pub32, MC_PUB_KEY_SIZE) == 0) {
            /* #4014: shared login must not downgrade/overwrite saved entry;
             * H5: never lower last_ts on re-login/upsert (prevents replay window). */
            if (shared_login && e->perm != 0u && e->shared_login == 0u) {
                if (last_ts > e->last_ts) e->last_ts = last_ts;
                return 1u;
            }
            e->perm         = perm;
            e->shared_login = (u8)shared_login;
            if (last_ts > e->last_ts) e->last_ts = last_ts;
            return 1u;
        }
    }

    AdminAclEntry *slot = NULL;
    if (cnt < 16u) {
        slot = &g_rptr_admin_acl[cnt];
        g_rptr_admin_cnt = cnt + 1u;
    } else {
        /* #3950, #4014: evict oldest unsaved first; shared logins never evict saved; never evict admins */
        AdminAclEntry *oldest_unsaved = NULL;
        u32 oldest_unsaved_ts = 0xFFFFFFFFu;
        AdminAclEntry *oldest_non_admin = NULL;
        u32 oldest_non_admin_ts = 0xFFFFFFFFu;

        for (u32 i = 0u; i < 16u; i++) {
            AdminAclEntry *e = &g_rptr_admin_acl[i];
            if ((e->perm & PERM_ACL_ROLE_MASK) == PERM_ACL_ADMIN) {
                continue;
            }
            if (e->perm == 0u || e->shared_login != 0u) {
                if (!oldest_unsaved || e->last_ts < oldest_unsaved_ts) {
                    oldest_unsaved    = e;
                    oldest_unsaved_ts = e->last_ts;
                }
            }
            if (!oldest_non_admin || e->last_ts < oldest_non_admin_ts) {
                oldest_non_admin    = e;
                oldest_non_admin_ts = e->last_ts;
            }
        }

        if (oldest_unsaved) {
            slot = oldest_unsaved;
        } else if (!shared_login && oldest_non_admin) {
            slot = oldest_non_admin;
        } else {
            return 0u;
        }
    }

    memcpy(slot->pub32, pub32, MC_PUB_KEY_SIZE);
    slot->perm         = perm;
    slot->shared_login = (u8)shared_login;
    slot->last_ts      = last_ts;
    client_path_clear(slot);
    return 1u;
}

/* Shared secrets of known peers. Every packet whose one-byte address matches a peer needs the
 * secret before its MAC can be checked, and the key exchange is by far the slowest step: with
 * the cache a flood of forged packets costs only the MAC. */
typedef struct {
    u8 peer[MC_PUB_KEY_SIZE];
    u8 secret[32];
    u8 valid;
} PeerSecret;

static PeerSecret s_peer_secret[16];
static u8         s_peer_secret_own[MC_PUB_KEY_SIZE];   /* own key the cache was built with */
static u8         s_peer_secret_next;

u32 mc_rptr_peer_secret(const NodeState *node, const u8 *peer_pub32, u8 *secret32) {
    if (memcmp(s_peer_secret_own, node->pub_key, MC_PUB_KEY_SIZE) != 0) {
        memset(s_peer_secret, 0, sizeof(s_peer_secret));
        memcpy(s_peer_secret_own, node->pub_key, MC_PUB_KEY_SIZE);
    }
    for (u32 i = 0u; i < 16u; i++) {
        PeerSecret *ps = &s_peer_secret[i];
        if (ps->valid && memcmp(ps->peer, peer_pub32, MC_PUB_KEY_SIZE) == 0) {
            memcpy(secret32, ps->secret, 32u);
            return 1u;
        }
    }
    if (!mc_ed25519_key_exchange(node->prv_key, peer_pub32, secret32)) return 0u;
    PeerSecret *ps = &s_peer_secret[s_peer_secret_next++ & 15u];
    memcpy(ps->peer, peer_pub32, MC_PUB_KEY_SIZE);
    memcpy(ps->secret, secret32, 32u);
    ps->valid = 1u;
    return 1u;
}

static bool pass_eq16(const u8 *a, const u8 *b) {
    for (u32 i = 0u; i < 16u; i++) {
        if (a[i] != b[i]) return false;
        if (a[i] == 0u)   return true;
    }
    return true;
}

static u8 node_flood_path_len(const NodeState *node) {
    u32 hm = ((u32)node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u;
    if (hm > 2u) hm = MC_DEFAULT_PATH_HASH_MODE;
    return (u8)(hm << 6);
}

static void send_encrypted_pkt(const NodeState *node, const u8 *secret32, u8 dest_hash,
                               u8 hdr, const u8 *plain, u32 plain_len, Packet *out_pkt) {
    memset(out_pkt, 0, PKT_OFF_PATH);
    u32 enc_len = mc_encrypt_then_mac(secret32, &out_pkt->payload[2], plain, plain_len);
    if (enc_len == 0u) return;
    out_pkt->header      = hdr;
    out_pkt->payload_len = (u16)(enc_len + 2u);
    out_pkt->payload[0]  = dest_hash;
    out_pkt->payload[1]  = node->pub_key[0];
}

/* Upstream MeshCore parity (simple_repeater/MyMesh.cpp):
 * Never guess 0-hop direct from incoming hash_count == 0 (every routed DIRECT
 * packet arrives at its final destination with hash_count == 0 after intermediate
 * repeaters strip their hashes). Route DIRECT only via a learned client out_path
 * (from MC_PT_PATH), otherwise fall back to FLOOD. */
static void apply_client_reply_route(const NodeState *node, const Packet *in_pkt,
                                     const AdminAclEntry *acl, u32 force_flood,
                                     Packet *out_pkt) {
    u8 in_route = in_pkt ? (u8)(in_pkt->header & MC_PH_ROUTE_MASK) : MC_ROUTE_FLOOD;
    const AdminClientPath *cp = (!force_flood && in_route >= MC_ROUTE_DIRECT)
                                ? client_path_get(acl) : NULL;
    u32 pbytes = 0u;
    if (cp && path_len_to_bytes(cp->out_path_len, &pbytes)) {
        out_pkt->header   = (u8)((out_pkt->header & (u8)~MC_PH_ROUTE_MASK) | MC_ROUTE_DIRECT);
        out_pkt->path_len = cp->out_path_len;
        if (pbytes > 0u) {
            memcpy(out_pkt->path, cp->out_path, pbytes);
        }
    } else {
        out_pkt->header   = (u8)((out_pkt->header & (u8)~MC_PH_ROUTE_MASK) | MC_ROUTE_FLOOD);
        out_pkt->path_len = node_flood_path_len(node);
    }
}

static bool send_path_return(const NodeState *node, const Packet *in_pkt,
                             const u8 *secret32, u8 dest_hash,
                             u8 extra_type, const u8 *extra, u32 extra_len,
                             Packet *out_pkt) {
    u8 pl = in_pkt->path_len;
    u32 pbytes = 0u;
    if (!path_len_to_bytes(pl, &pbytes)) return false;
    if (pbytes + extra_len + 2u > 158u) return false;
    u8 path_plain[160];
    path_plain[0] = pl;
    if (pbytes > 0u) memcpy(&path_plain[1], in_pkt->path, pbytes);
    path_plain[1u + pbytes] = extra_type;
    if (extra_len > 0u) memcpy(&path_plain[2u + pbytes], extra, extra_len);
    send_encrypted_pkt(node, secret32, dest_hash,
                       (u8)((MC_PT_PATH << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD),
                       path_plain, 2u + pbytes + extra_len, out_pkt);
    out_pkt->path_len = node_flood_path_len(node);
    return true;
}

static u32 handle_anon_req(NodeState *node, const Packet *pkt, Packet *out_reply_pkt) {
    u32 plen = pkt->payload_len;
    if (plen < 51u || plen > MC_MAX_PACKET_PAYLOAD || pkt->payload[0] != node->pub_key[0]) {
        return 0u;
    }
    /* Wrong passwords of strangers must not lock out peers that already have access. The key
     * exchange below proves that the sender owns this public key. */
    const AdminAclEntry *known = find_acl_slot(&pkt->payload[1]);
    u32 no_password = 0u;   /* locked out: a saved non-admin may return, but not try passwords */
    if ((!known || known->shared_login != 0u ||
         (known->perm & PERM_ACL_ROLE_MASK) != PERM_ACL_ADMIN) &&
        mc_pass_throttle_check && !mc_pass_throttle_check(node, node->uptime_ms, 0u)) {
        if (!known || known->perm == 0u || known->shared_login != 0u) return 0u;
        no_password = 1u;
    }

    u8 secret[32];
    if (!mc_ed25519_key_exchange(node->prv_key, &pkt->payload[1], secret)) {
        return 0u;
    }

    u8 plain[MC_MAX_PACKET_PAYLOAD + 1u];
    i32 dec_len = mc_mac_then_decrypt(secret, plain, &pkt->payload[33], plen - 33u);
    if (dec_len < 5) {
        return 0u;
    }
    plain[dec_len] = 0u;

    u8 kind = plain[4];
    /* Typed ANON_REQ (1..0x1F) */
    if (kind != 0u && kind < ' ') {
        if (kind == ANON_REQ_TYPE_TIME) {
            u32 (*ts_fn)(NodeState *, const Packet *, const u8 *, const u8 *, u32, Packet *) =
                (u32 (*)(NodeState *, const Packet *, const u8 *, const u8 *, u32, Packet *))
                mc_weak_ptr((void *)mc_timeserve_handle_req);
            if (!ts_fn) return 0u;
            return ts_fn(node, pkt, secret, plain, (u32)dec_len, out_reply_pkt) ? 1u : 0u;
        }
        if (kind == ANON_REQ_TYPE_MCSP) {
            if (!mc_spooler_rx_anon_req || !out_reply_pkt) return 0u;
            return mc_spooler_rx_anon_req(node, pkt, secret, plain, (u32)dec_len, out_reply_pkt) ? 1u : 0u;
        }
        u32 is_fw = (kind == ANON_REQ_TYPE_FW_QUERY || kind == ANON_REQ_TYPE_FW_GET) ? 1u : 0u;
        if (!is_fw && (kind < ANON_REQ_TYPE_REGIONS || kind > ANON_REQ_TYPE_BASIC)) {
            return 0u;
        }
        if (is_fw && (!g_cli_prefs.fw_serve || !mc_fwshare_answer)) {
            return 0u;
        }
        /* Direct packets only */
        if ((pkt->header & MC_PH_ROUTE_MASK) < MC_ROUTE_DIRECT || dec_len < 6) {
            return 0u;
        }
        u8 rpath_len = plain[5];
        u32 hsz = (u32)(rpath_len >> 6) + 1u;
        if (hsz > 3u) return 0u;
        u32 rpath_bytes = hsz * (u32)(rpath_len & MC_PATH_HASH_COUNT_MASK);
        if (rpath_bytes > MC_MAX_PATH_SIZE || 6u + rpath_bytes > (u32)dec_len) {
            return 0u;
        }
        if (!out_reply_pkt) return 1u;

        u8 reply[172];
        memcpy(&reply[0], &plain[0], 4u);
        u32 rlen;
        if (is_fw) {
            u32 now_sec = mc_udiv32(node->uptime_ms, 1000u);
            u32 alen = mc_fwshare_answer(kind, &plain[6u + rpath_bytes],
                                         (u32)dec_len - (6u + rpath_bytes),
                                         now_sec, &reply[4], sizeof(reply) - 4u);
            if (alen == 0u) return 0u;
            rlen = 4u + alen;
        } else {
            mc_wr_le32(&reply[4], node->rtc_sec);
            if (kind == ANON_REQ_TYPE_REGIONS) {
                reply[8] = '*';
                rlen = 9u;
            } else if (kind == ANON_REQ_TYPE_OWNER) {
                rlen = 8u;
                mc_buf_puts(reply, 150u, &rlen, (const char *)node->node_name);
                mc_buf_putc(reply, 150u, &rlen, '\n');
                mc_buf_puts(reply, 150u, &rlen, (const char *)g_rptr_owner_info);
            } else {
                reply[8] = (node->flags & 1u) ? 0x00u : 0x80u;
                rlen = 9u;
            }
        }

        send_encrypted_pkt(node, secret, pkt->payload[1],
                           (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT),
                           reply, rlen, out_reply_pkt);
        out_reply_pkt->path_len = rpath_len;
        if (rpath_bytes > 0u) {
            memcpy(out_reply_pkt->path, &plain[6], rpath_bytes);
        }
        return 1u;
    }

    /* Password login: saved ACL blank re-login -> admin -> ro (#4014) -> guest
     * (upstream MeshCore / meshcore-rs parity: empty guest_pass allows blank guest login). */
    if (no_password != 0u && plain[4] != 0u) return 0u;
    u32 login_ts = mc_rd_le32(&plain[0]);
    AdminAclEntry *existing = NULL;
    {
        u32 acnt = g_rptr_admin_cnt;
        if (acnt > 16u) acnt = 16u;
        for (u32 i = 0u; i < acnt; i++) {
            if (memcmp(g_rptr_admin_acl[i].pub32, &pkt->payload[1], MC_PUB_KEY_SIZE) == 0) {
                existing = &g_rptr_admin_acl[i];
                break;
            }
        }
    }

    u8 perm = 0u;
    u32 shared_login = 0u;
    if (plain[4] == 0u && existing && existing->perm != 0u && existing->shared_login == 0u) {
        perm = existing->perm;
        shared_login = 1u;
    } else if (node->admin_pass[0] != 0u && pass_eq16(&plain[4], node->admin_pass)) {
        static const u8 k_def[16] = RPTR_DEFAULT_ADMIN_PASS;
        u32 known_admin = (existing && existing->shared_login == 0u &&
                           (existing->perm & PERM_ACL_ROLE_MASK) == PERM_ACL_ADMIN) ? 1u : 0u;
        if (!g_rptr_default_pass_open && !known_admin && pass_eq16(node->admin_pass, k_def)) return 0u;
        perm = PERM_ACL_ADMIN;
        shared_login = 0u;
    } else if (g_rptr_ro_pass[0] != 0u && pass_eq16(&plain[4], g_rptr_ro_pass)) {
        perm = PERM_ACL_RO;
        shared_login = 1u;
    } else if (pass_eq16(&plain[4], node->guest_pass)) {
        perm = PERM_ACL_GUEST;
        shared_login = 1u;
    } else {
        /* V-B-012: an empty/all-zero password is no guess and is not counted. */
        if (plain[4] != 0u && mc_pass_throttle_check) {
            mc_pass_throttle_check(node, node->uptime_ms, 1u);
        }
        return 0u;
    }

    /* H5: reject replayed login packets (non-increasing timestamp for existing peer) */
    if (existing && existing->last_ts != 0u && login_ts <= existing->last_ts) {
        return 0u;
    }
    if (!mc_cli_ts_plausible(node, login_ts)) return 0u;
    bool acl_changed = !shared_login;
    if (existing && existing->perm == perm && existing->shared_login == 0u) {
        acl_changed = false;
    }

    if (!mc_repeater_acl_upsert_ex(&pkt->payload[1], perm, login_ts, shared_login)) {
        return 0u;
    }
    if (!shared_login && mc_acl_add) {
        mc_acl_add(&pkt->payload[1], perm);
    }
    if (acl_changed) {
        g_cli_prefs.acl_dirty = 1u;
    }

    AdminAclEntry *acl_slot = find_acl_slot(&pkt->payload[1]);
    u8 in_route = pkt->header & MC_PH_ROUTE_MASK;
    if (in_route <= 1u && acl_slot) {
        /* Upstream MyMesh::handleLoginReq: flood login invalidates cached out_path. */
        client_path_clear(acl_slot);
    }

    u8 resp_perm = (existing && existing->shared_login == 0u && existing->perm != 0u)
                   ? existing->perm : perm;
    if (out_reply_pkt) {
        u8 reply[13];
        memset(reply, 0, sizeof(reply));
        mc_wr_le32(&reply[0], node->rtc_sec);
        reply[6]  = ((resp_perm & PERM_ACL_ROLE_MASK) == PERM_ACL_ADMIN) ? 1u : 0u;
        reply[7]  = resp_perm;
        reply[12] = 11u;
        if (in_route <= 1u &&
            send_path_return(node, pkt, secret, pkt->payload[1],
                             MC_PT_RESPONSE, reply, sizeof(reply), out_reply_pkt)) {
            return 1u;
        }
        send_encrypted_pkt(node, secret, pkt->payload[1],
                           (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD),
                           reply, sizeof(reply), out_reply_pkt);
        apply_client_reply_route(node, pkt, acl_slot, 0u, out_reply_pkt);
    }
    return 1u;
}

u8 g_rptr_default_pass_open = 1u;

static u32 handle_txt_msg(NodeState *node, const Packet *pkt,
                          Packet *out_reply_pkt, Packet *out_ack_pkt) {
    u32 plen = pkt->payload_len;
    if (plen < 20u || plen > MC_MAX_PACKET_PAYLOAD || pkt->payload[0] != node->pub_key[0]) {
        return 0u;
    }

    u8 src_hash = pkt->payload[1];
    u32 cnt = g_rptr_admin_cnt;
    if (cnt > 16u) cnt = 16u;

    u8 secret[32];
    u8 plain[MC_MAX_PACKET_PAYLOAD];
    AdminAclEntry *acl = NULL;
    i32 dec_len = -1;

    for (u32 i = 0u; i < cnt; i++) {
        AdminAclEntry *e = &g_rptr_admin_acl[i];
        if ((e->perm & PERM_ACL_ROLE_MASK) != PERM_ACL_ADMIN || e->pub32[0] != src_hash) continue;
        if (!mc_rptr_peer_secret(node, e->pub32, secret)) continue;
        dec_len = mc_mac_then_decrypt(secret, plain, &pkt->payload[2], plen - 2u);
        if (dec_len >= 6) {
            acl = e;
            break;
        }
    }
    if (!acl) return 0u;

    u8  txt_type      = (u8)(plain[4] >> 2);
    u32 attempt_retry = ((plain[4] & 3u) != 0u) ? 1u : 0u;
    if (txt_type > MC_TXT_TYPE_CLI_COMMAND || txt_type == MC_TXT_TYPE_SIGNED_PLAIN) {
        return 0u;
    }

    u32 sender_ts = mc_rd_le32(&plain[0]);
    if (sender_ts == 0u || sender_ts < acl->last_ts || !mc_cli_ts_plausible(node, sender_ts)) {
        return 1u; /* replay -> ignore */
    }
    /* A retried frame (same timestamp) must still be ACKed, but its command must not be
     * executed twice: meshcore-rs row 1625-1656 (F-DAQ-001). */
    u32 is_retry        = (sender_ts == acl->last_ts) ? 1u : 0u;
    acl->last_ts        = sender_ts;
    node->last_admin_ts = sender_ts;
    u32 text_len = 0u;
    u32 max_t = (u32)dec_len - 5u;
    while (text_len < max_t && plain[5u + text_len] != 0u) {
        text_len++;
    }
    /* A replayed command must stay a replay after a reboot, "reboot" itself included. */
    if (is_retry == 0u && g_cli_prefs.acl_ts_dirty == 0u &&
        !mc_cli_is_read_only(&plain[5], text_len)) {
        g_cli_prefs.acl_ts_dirty    = 1u;
        g_cli_prefs.acl_ts_since_ms = node->uptime_ms;
    }

    if (txt_type == MC_TXT_TYPE_PLAIN && out_ack_pkt) {
        u8 sha_ctx[108];
        u8 digest[32];
        mc_sha256_init(sha_ctx);
        mc_sha256_update(sha_ctx, plain, 5u + text_len);
        mc_sha256_update(sha_ctx, acl->pub32, 32u);
        mc_sha256_final(sha_ctx, digest);

        memset(out_ack_pkt, 0, PKT_OFF_PATH);
        out_ack_pkt->header      = (u8)((MC_PT_ACK << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD);
        out_ack_pkt->payload_len = 4u;
        memcpy(out_ack_pkt->payload, digest, 4u);
        /* PR #3260: flood ACK on retried DM (attempt > 0) to survive broken reverse paths */
        apply_client_reply_route(node, pkt, acl, attempt_retry, out_ack_pkt);
    }

    if (is_retry == 0u) {
        u8 reply[160];
        g_rptr_cli_non_serial = 1u;
        g_rptr_cli_sender_ts  = sender_ts;
        u32 rlen = mc_repeater_cli(node, &plain[5], text_len, &reply[5], 135u);
        g_rptr_cli_sender_ts  = 0u;
        g_rptr_cli_non_serial = 0u;

        if (rlen > 0u && out_reply_pkt) {
            u32 rts = node->rtc_sec;
            if (rts == sender_ts) rts++;
            mc_wr_le32(&reply[0], rts);
            reply[4] = (u8)(MC_TXT_TYPE_CLI_DATA << 2);
            send_encrypted_pkt(node, secret, acl->pub32[0],
                               (u8)((MC_PT_TXT_MSG << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD),
                               reply, 5u + rlen, out_reply_pkt);
            apply_client_reply_route(node, pkt, acl, 0u, out_reply_pkt);
        }
    }
    return 1u;
}

/* Same limit as upstream simple_repeater: 4 discovery answers per 2 minutes. The request
 * needs no key, so anyone could otherwise keep the node transmitting. */
#define DISCOVER_RESP_MAX    4u
#define DISCOVER_RESP_WIN_MS 120000u

static bool discover_resp_allowed(u32 now_ms) {
    static u32 s_win_start_ms;
    static u8  s_count;
    if (s_count == 0u || (now_ms - s_win_start_ms) >= DISCOVER_RESP_WIN_MS) {
        s_win_start_ms = now_ms;
        s_count = 0u;
    }
    if (s_count >= DISCOVER_RESP_MAX) return false;
    s_count++;
    return true;
}

#define DISCOVER_WAIT_MS 60000u

static u32 handle_control(NodeState *node, const Packet *pkt, Packet *out_reply_pkt) {
    if (pkt->payload_len < 6u) return 0u;
    /* Node discovery request/response are strictly zero-hop */
    if ((pkt->path_len & MC_PATH_HASH_COUNT_MASK) != 0u) return 0u;
    u8 p0 = pkt->payload[0];
    u8 ctype = (u8)(p0 & 0xF0u);

    if (ctype == CTL_TYPE_NODE_DISCOVER_REQ) {
        if (!out_reply_pkt) return 0u;
        if ((pkt->payload[1] & (1u << MC_ADV_TYPE_REPEATER)) == 0u) return 0u;
        if (!discover_resp_allowed(node->uptime_ms)) return 0u;

        u32 klen = (p0 & 1u) ? 8u : 32u;
        memset(out_reply_pkt, 0, PKT_OFF_PATH);
        out_reply_pkt->header      = (u8)((MC_PT_CONTROL << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
        out_reply_pkt->payload_len = (u16)(6u + klen);
        out_reply_pkt->payload[0]  = (u8)(CTL_TYPE_NODE_DISCOVER_RESP | MC_ADV_TYPE_REPEATER);
        out_reply_pkt->payload[1]  = (u8)pkt->snr;
        memcpy(&out_reply_pkt->payload[2], &pkt->payload[2], 4u);
        memcpy(&out_reply_pkt->payload[6], node->pub_key, klen);
        return 1u;
    }

    if (ctype == CTL_TYPE_NODE_DISCOVER_RESP) {
        u8 adv_type = (u8)(p0 & 0x0Fu);
        if (adv_type != MC_ADV_TYPE_REPEATER) return 0u;
        if (pkt->payload_len < 6u + MC_PUB_KEY_SIZE) return 0u;
        u32 resp_tag = mc_rd_le32(&pkt->payload[2]);
        /* The answer is not signed: take it only for our own recent question */
        if (g_cli_prefs.discover_tag == 0u || resp_tag != g_cli_prefs.discover_tag ||
            (node->uptime_ms - g_cli_prefs.discover_ms) >= DISCOVER_WAIT_MS) {
            return 0u;
        }
        mc_mesh_upsert_neighbor(node, &pkt->payload[6], pkt->snr, pkt->rssi, adv_type);
        if (out_reply_pkt) out_reply_pkt->payload_len = 0u;
        return 1u;
    }

    return 0u;
}

extern u32 mc_spooler_rx_req(NodeState *node, const Packet *pkt, Packet *out_reply_pkt) __attribute__((weak));

static u32 handle_req(NodeState *node, const Packet *pkt, Packet *out_reply_pkt) {
    u32 plen = pkt->payload_len;
    if (!out_reply_pkt || plen < 20u || plen > MC_MAX_PACKET_PAYLOAD ||
        pkt->payload[0] != node->pub_key[0]) {
        return 0u;
    }

    /* MCSP v2.1 read-only spooler_acl hook: runs BEFORE admin ACL, accepts ONLY
     * REQ_TYPE_MCSP_PAGE (0x0A) & REQ_TYPE_MCSP_ACK (0x0C), never grants admin. */
    if (mc_spooler_rx_req && mc_spooler_rx_req(node, pkt, out_reply_pkt)) {
        return 1u;
    }

    u8 src_hash = pkt->payload[1];
    u32 admin_cnt = g_rptr_admin_cnt;
    if (admin_cnt > 16u) admin_cnt = 16u;
    u32 nbr_cnt = node->neighbor_count;
    if (nbr_cnt > NEIGHBOR_MAX) nbr_cnt = NEIGHBOR_MAX;

    u8 secret[32];
    u8 plain[MC_MAX_PACKET_PAYLOAD];
    AdminAclEntry *acl_slot = NULL;
    i32 dec_len = -1;

    /* V-B-006/F-REPCLI-001: admin REQ candidates are ACL entries only (mirrors
     * meshcore-rs search_peers_by_hash); neighbour keys never reach the dispatch below. */
    for (u32 i = 0u; i < admin_cnt; i++) {
        const u8 *cand = g_rptr_admin_acl[i].pub32;
        if (cand[0] != src_hash) continue;
        if ((g_rptr_admin_acl[i].perm & PERM_ACL_ROLE_MASK) == 0u) continue;    /* revoked */
        if (!mc_rptr_peer_secret(node, cand, secret)) continue;
        dec_len = mc_mac_then_decrypt(secret, plain, &pkt->payload[2], plen - 2u);
        if (dec_len >= 5) { acl_slot = &g_rptr_admin_acl[i]; break; }
    }
    if (!acl_slot) return 0u;

    /* Replay guard, as upstream: the time in a request must grow. OTA_DATA may repeat it, a
     * chunk that was already written is ignored. */
    u32 req_ts = mc_rd_le32(plain);
    if (req_ts < acl_slot->last_ts || !mc_cli_ts_plausible(node, req_ts) ||
        (req_ts == acl_slot->last_ts && plain[4] != REQ_TYPE_OTA_DATA)) {
        out_reply_pkt->payload_len = 0u;
        return 1u;
    }
    acl_slot->last_ts = req_ts;
    /* Requests that change something must stay replays after a reboot; plain reads need no
     * flash write for that. */
    if (acl_slot->shared_login == 0u && g_cli_prefs.acl_ts_dirty == 0u &&
        (plain[4] == REQ_TYPE_SUBSCRIBE || plain[4] == REQ_TYPE_UNSUBSCRIBE || plain[4] == MCEP_OPCODE ||
         (plain[4] >= REQ_TYPE_OTA_BEGIN && plain[4] <= REQ_TYPE_OTA_MANIFEST &&
          plain[4] != REQ_TYPE_OTA_DATA && plain[4] != REQ_TYPE_OTA_INFO &&
          plain[4] != REQ_TYPE_OTA_STATUS))) {
        g_cli_prefs.acl_ts_dirty    = 1u;
        g_cli_prefs.acl_ts_since_ms = node->uptime_ms;
    }

    u8 reply[160];
    memset(reply, 0, 64u);
    memcpy(reply, plain, 4u); /* echo sender_ts */
    u32 rlen = 0u;
    u8 req_type = plain[4];

    if (req_type == REQ_TYPE_GET_STATUS) {
        u32 sent_flood  = g_node_stats.sent_flood;
        u32 sent_direct = g_node_stats.sent_direct;
        if (sent_flood == 0u && sent_direct == 0u && node->tx_count != 0u) {
            sent_flood = node->tx_count;
        }
        u32 recv_flood  = g_node_stats.recv_flood;
        u32 recv_direct = g_node_stats.recv_direct;
        if (recv_flood == 0u && recv_direct == 0u && node->rx_count != 0u) {
            recv_flood = node->rx_count;
        }
        u32 direct_dups = g_node_stats.direct_dups;
        u32 flood_dups  = g_node_stats.flood_dups;
        if (direct_dups == 0u && flood_dups == 0u && node->dup_drop_count != 0u) {
            flood_dups = node->dup_drop_count;
        }
        if (direct_dups > 0xFFFFu) direct_dups = 0xFFFFu;
        if (flood_dups  > 0xFFFFu) flood_dups  = 0xFFFFu;

        mc_wr_le16(&reply[4],  node->batt_mv);
        mc_wr_le16(&reply[6],  0u);                                    /* curr_tx_queue_len */
        mc_wr_le16(&reply[8],  (u16)mc_stats_measured_noise_floor());       /* noise_floor (i16) */
        mc_wr_le16(&reply[10], (u16)g_node_stats.last_rssi);           /* last_rssi (i16) */
        mc_wr_le32(&reply[12], node->rx_count);                        /* n_packets_recv */
        mc_wr_le32(&reply[16], node->tx_count);                        /* n_packets_sent */
        mc_wr_le32(&reply[20], g_node_stats.tx_air_secs);              /* total_air_time_secs */
        mc_wr_le32(&reply[24], mc_udiv32(node->uptime_ms, 1000u));     /* total_up_time_secs */
        mc_wr_le32(&reply[28], sent_flood);                            /* n_sent_flood */
        mc_wr_le32(&reply[32], sent_direct);                           /* n_sent_direct */
        mc_wr_le32(&reply[36], recv_flood);                            /* n_recv_flood */
        mc_wr_le32(&reply[40], recv_direct);                           /* n_recv_direct */
        mc_wr_le16(&reply[44], g_node_stats.err_events);               /* err_events */
        mc_wr_le16(&reply[46], (u16)g_node_stats.last_snr_x4);         /* last_snr (i16, x4) */
        mc_wr_le16(&reply[48], (u16)direct_dups);                      /* n_direct_dups */
        mc_wr_le16(&reply[50], (u16)flood_dups);                       /* n_flood_dups */
        mc_wr_le32(&reply[52], g_node_stats.rx_air_secs);              /* total_rx_air_time_secs */
        mc_wr_le32(&reply[56], node->err_count);                       /* n_recv_errors */
        rlen = 60u;
    } else if (req_type == REQ_TYPE_GET_TELEMETRY) {
        rlen = 4u + mc_node_telem_lpp(node, reply + 4u, 140u);
        if (hal_sensors_poll_lpp) {
            rlen = 4u + hal_sensors_poll_lpp(&reply[4], 140u, rlen - 4u);
        }
    } else if (req_type == REQ_TYPE_GET_ACCESS_LIST) {
        if (!acl_slot || (acl_slot->perm & PERM_ACL_ROLE_MASK) != PERM_ACL_ADMIN ||
            dec_len < 7 || plain[5] != 0u || plain[6] != 0u) {
            return 0u;
        }
        rlen = 4u;
        for (u32 i = 0u; i < admin_cnt; i++) {
            if (g_rptr_admin_acl[i].perm == 0u) continue;
            if (rlen + 7u > 144u) break;
            memcpy(&reply[rlen], g_rptr_admin_acl[i].pub32, 6u);
            reply[rlen + 6u] = g_rptr_admin_acl[i].perm;
            rlen += 7u;
        }
    } else if (req_type == REQ_TYPE_GET_NEIGHBOURS) {
        if (dec_len < 11 || plain[5] != 0u) return 0u;
        u8 req_count  = plain[6];
        u16 offset    = mc_rd_le16(&plain[7]);
        u8 order_by   = plain[9];
        u8 prefix_len = plain[10];
        if (prefix_len > 32u) prefix_len = 32u;

        u8 idx[NEIGHBOR_MAX];
        u32 total = 0u;
        for (u32 i = 0u; i < nbr_cnt; i++) {
            if (node->neighbors[i].last_seen != 0u) {
                idx[total++] = (u8)i;
            }
        }
        for (u32 i = 0u; i + 1u < total; i++) {
            for (u32 j = 0u; j + 1u + i < total; j++) {
                const Neighbor *a = &node->neighbors[idx[j]];
                const Neighbor *b = &node->neighbors[idx[j + 1u]];
                bool swap = false;
                if (order_by == 0u)      swap = (a->last_seen < b->last_seen);
                else if (order_by == 1u) swap = (a->last_seen > b->last_seen);
                else if (order_by == 2u) swap = (a->snr < b->snr);
                else if (order_by == 3u) swap = (a->snr > b->snr);
                if (swap) {
                    u8 t = idx[j];
                    idx[j] = idx[j + 1u];
                    idx[j + 1u] = t;
                }
            }
        }
        mc_wr_le16(&reply[4], (u16)total);
        rlen = 8u;
        u16 results = 0u;
        for (u32 k = offset; k < total && results < req_count; k++) {
            if (rlen + prefix_len + 5u > 138u) break;
            const Neighbor *nb = &node->neighbors[idx[k]];
            if (prefix_len > 0u) {
                memcpy(&reply[rlen], nb->pub_key, prefix_len);
                rlen += prefix_len;
            }
            mc_wr_le32(&reply[rlen], node->rtc_sec - nb->last_seen);
            rlen += 4u;
            reply[rlen++] = (u8)nb->snr;
            results++;
        }
        mc_wr_le16(&reply[6], results);
    } else if (req_type == REQ_TYPE_GET_OWNER_INFO) {
        rlen = 4u;
        mc_buf_puts(reply, 150u, &rlen, OMMESH_FW_VER "\n");
        mc_buf_puts(reply, 150u, &rlen, (const char *)node->node_name);
        mc_buf_putc(reply, 150u, &rlen, '\n');
        mc_buf_puts(reply, 150u, &rlen, (const char *)g_rptr_owner_info);
    } else if (req_type == REQ_TYPE_SUBSCRIBE) {
        u32 n = mc_telem_handle_sub(node, (const u8 *)acl_slot, &plain[5], (u32)dec_len - 5u, &reply[4]);
        if (n == 0u) return 0u;
        rlen = 4u + n;
    } else if (req_type == REQ_TYPE_UNSUBSCRIBE) {
        u32 n = mc_telem_handle_unsub(node, (const u8 *)acl_slot, &reply[4]);
        if (n == 0u) return 0u;
        rlen = 4u + n;
    } else if (req_type == MCEP_OPCODE) {
        if (dec_len < 6) return 0u;
        u8 subcmd = plain[5];
        if (subcmd == MCEP_SUB_INFO) {
            if (!mc_mcep_handle_cmd) return 0u;
            u32 n = mc_mcep_handle_cmd(node, &plain[4], 2u, &reply[4], 120u);
            if (n < 2u || reply[4] != MCEP_OPCODE) return 0u;
            /* Strip leading 0x70 */
            memmove(&reply[4], &reply[5], n - 1u);
            rlen = 4u + (n - 1u);
        } else if (subcmd == MCEP_SUB_ACL_PAGE) {
            if (!acl_slot || (acl_slot->perm & PERM_ACL_ROLE_MASK) != PERM_ACL_ADMIN) {
                return 0u;
            }
            u8 off = (dec_len >= 7) ? plain[6] : 0u;
            u8 total = 0u;
            for (u32 i = 0u; i < admin_cnt; i++) {
                if (g_rptr_admin_acl[i].perm != 0u) total++;
            }
            reply[4] = MCEP_SUB_ACL_PAGE;
            reply[5] = total;
            rlen = 7u;
            u8 returned = 0u;
            u8 active_seen = 0u;
            for (u32 i = 0u; i < admin_cnt; i++) {
                if (g_rptr_admin_acl[i].perm == 0u) continue;
                if (active_seen >= off) {
                    if (rlen + 7u > 144u) break;
                    memcpy(&reply[rlen], g_rptr_admin_acl[i].pub32, 6u);
                    reply[rlen + 6u] = g_rptr_admin_acl[i].perm;
                    rlen += 7u;
                    returned++;
                }
                active_seen++;
            }
            reply[6] = returned;
        } else {
            return 0u;
        }
    } else if (req_type >= REQ_TYPE_OTA_BEGIN && req_type <= REQ_TYPE_OTA_MANIFEST) {
        if (!acl_slot || (acl_slot->perm & PERM_ACL_ROLE_MASK) != PERM_ACL_ADMIN ||
            !mc_ota_dispatch_active) {
            return 0u;
        }
        /* H1/H2: Over LoRa, unsigned OTA is never allowed ("none over LoRa");
         * require a pinned root key before opening or committing an OTA session. */
        if ((req_type == REQ_TYPE_OTA_BEGIN || req_type == REQ_TYPE_OTA_COMMIT) &&
            g_rptr_ota_policy.root_cnt == 0u) {
            reply[4] = (u8)OTA_ERR_UNSIGNED;
            rlen = 5u;
        } else {
            const u8 *ota_in = &plain[5];
            u32 ota_in_len = (u32)dec_len - 5u;
            u8 safe_commit = 0u;
            if (req_type == REQ_TYPE_OTA_COMMIT) {
                /* H1: remote LoRa peers cannot request OTA_COMMIT_ALLOW_NO_ROLLBACK */
                safe_commit = (ota_in_len > 0u) ? (u8)(ota_in[0] & (u8)~OTA_COMMIT_ALLOW_NO_ROLLBACK) : 0u;
                ota_in = &safe_commit;
                ota_in_len = (ota_in_len > 0u) ? 1u : 0u;
            }
            u8 *src_p = (u8 *)mc_weak_ptr((void *)&g_ota_req_src);
            if (src_p) *src_p = (u8)OTA_SRC_LORA;
            u32 n = mc_ota_dispatch_active(req_type, ota_in, ota_in_len, &reply[4], 140u);
            if (n == 0u) {
                out_reply_pkt->payload_len = 0u;
                return 1u;
            }
            rlen = 4u + n;
        }
    } else {
        return 0u;
    }

    /* If incoming REQ was flood, return MC_PT_PATH + embedded MC_PT_RESPONSE */
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    if (route <= 1u &&
        send_path_return(node, pkt, secret, acl_slot->pub32[0],
                         MC_PT_RESPONSE, reply, rlen, out_reply_pkt)) {
        return 1u;
    }

    send_encrypted_pkt(node, secret, acl_slot->pub32[0],
                       (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD),
                       reply, rlen, out_reply_pkt);
    apply_client_reply_route(node, pkt, acl_slot, 0u, out_reply_pkt);
    return 1u;
}

static u32 handle_path(NodeState *node, const Packet *pkt, Packet *out_reply_pkt) {
    u32 plen = pkt->payload_len;
    if (plen < 20u || plen > MC_MAX_PACKET_PAYLOAD || pkt->payload[0] != node->pub_key[0]) {
        return 0u;
    }

    u8 src_hash = pkt->payload[1];
    u32 cnt = g_rptr_admin_cnt;
    if (cnt > 16u) cnt = 16u;

    u8 secret[32];
    u8 plain[MC_MAX_PACKET_PAYLOAD];
    AdminAclEntry *acl = NULL;
    i32 dec_len = -1;

    for (u32 i = 0u; i < cnt; i++) {
        AdminAclEntry *e = &g_rptr_admin_acl[i];
        if (e->perm == 0u || e->pub32[0] != src_hash) continue;
        if (!mc_rptr_peer_secret(node, e->pub32, secret)) continue;
        dec_len = mc_mac_then_decrypt(secret, plain, &pkt->payload[2], plen - 2u);
        if (dec_len >= 2) {
            acl = e;
            break;
        }
    }
    if (!acl) return 0u;

    u8 out_plen = plain[0];
    u32 pbytes = 0u;
    if (!path_len_to_bytes(out_plen, &pbytes)) return 0u;
    if (1u + pbytes >= (u32)dec_len) return 0u;

    client_path_set(acl, out_plen, (pbytes > 0u) ? &plain[1] : NULL);
    if (out_reply_pkt) out_reply_pkt->payload_len = 0u;
    return 1u;
}

u32 mc_repeater_rx_admin_pkt(NodeState *node, const Packet *pkt,
                             Packet *out_reply_pkt, Packet *out_ack_pkt) {
    if (!node || !pkt) return 0u;
    if (out_reply_pkt) out_reply_pkt->payload_len = 0u;
    if (out_ack_pkt)   out_ack_pkt->payload_len   = 0u;

    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    switch (ptype) {
        case MC_PT_ANON_REQ: return handle_anon_req(node, pkt, out_reply_pkt);
        case MC_PT_TXT_MSG:  return handle_txt_msg(node, pkt, out_reply_pkt, out_ack_pkt);
        case MC_PT_REQ:      return handle_req(node, pkt, out_reply_pkt);
        case MC_PT_PATH:     return handle_path(node, pkt, out_reply_pkt);
        case MC_PT_CONTROL:  return handle_control(node, pkt, out_reply_pkt);
        default:             return 0u;
    }
}
