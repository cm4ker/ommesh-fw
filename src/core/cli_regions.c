/* ============================================================================
 * MeshCore Core — Region Management CLI (CommonCLI::handleRegionCmd)
 * Full upstream & meshcore-rs parity:
 *   region, region put, region get, region allowf, region denyf, region home,
 *   region default, region remove, region list allowed|denied, region def,
 *   region save, region load (multi-line interactive).
 * ============================================================================ */
#include "mc_core.h"

#define RMAP_MAX         32u
#define RMAP_NAME_MAX    31u
#define RMAP_DENY_FLOOD  0x01u

typedef struct {
    u16  id;
    u16  parent;
    u8   flags;
    u8   used;
    char name[RMAP_NAME_MAX + 1u];
} RegionSlot;

typedef struct {
    u8         inited;
    u16        next_id;
    u16        home_id;
    u16        default_id;
    RegionSlot slots[RMAP_MAX];
} RegionMapState;

static RegionMapState g_rmap;
static RegionMapState g_rmap_tmp;
static u8             g_rmap_loading;
static u32            g_rmap_loading_ms;   /* uptime of the last loaded line */
static u16            g_rmap_stack[8];
static u8             g_rmap_stack_valid[8];

static void rmap_init_state(RegionMapState *m) {
    memset(m, 0, sizeof(*m));
    m->inited          = 1u;
    m->next_id         = 1u;
    m->slots[0].id     = 0u;
    m->slots[0].parent = 0u;
    m->slots[0].flags  = 0u; /* wildcard '*' defaults to flood allowed */
    m->slots[0].used   = 1u;
    m->slots[0].name[0] = '*';
    m->slots[0].name[1] = '\0';
}

static void rmap_ensure(void) {
    if (!g_rmap.inited) rmap_init_state(&g_rmap);
}

static u32 cstr_len(const char *s) {
    u32 n = 0u;
    while (s[n] != '\0') n++;
    return n;
}

static bool is_region_name_char(u8 c) {
    return (c > 0x20u && c < 0x7Fu && c != '|' && c != ',');
}

static RegionSlot *rmap_find_id(RegionMapState *m, u16 id) {
    for (u32 i = 0u; i < RMAP_MAX; i++) {
        if (m->slots[i].used && m->slots[i].id == id) return &m->slots[i];
    }
    return NULL;
}

static RegionSlot *rmap_find_exact(RegionMapState *m, const u8 *name, u32 nlen) {
    for (u32 i = 0u; i < RMAP_MAX; i++) {
        if (!m->slots[i].used) continue;
        u32 sl = cstr_len(m->slots[i].name);
        if (sl == nlen && memcmp(m->slots[i].name, name, nlen) == 0) {
            return &m->slots[i];
        }
    }
    return NULL;
}

static RegionSlot *rmap_find_prefix(RegionMapState *m, const u8 *name, u32 nlen) {
    RegionSlot *exact = rmap_find_exact(m, name, nlen);
    if (exact) return exact;
    if (nlen == 0u) return NULL;
    for (u32 i = 0u; i < RMAP_MAX; i++) {
        if (!m->slots[i].used) continue;
        u32 sl = cstr_len(m->slots[i].name);
        if (sl >= nlen && memcmp(m->slots[i].name, name, nlen) == 0) {
            return &m->slots[i];
        }
    }
    return NULL;
}

/* Is `id` the region `anc` itself or somewhere below it? */
static bool rmap_is_under(const RegionMapState *m, u16 id, u16 anc) {
    for (u32 depth = 0u; depth <= RMAP_MAX && id != 0u; depth++) {
        if (id == anc) return true;
        u16 up = 0u;
        for (u32 i = 1u; i < RMAP_MAX; i++) {
            if (m->slots[i].used && m->slots[i].id == id) { up = m->slots[i].parent; break; }
        }
        id = up;
    }
    return id != 0u;    /* a loop that is already there */
}

static RegionSlot *rmap_put(RegionMapState *m, const u8 *name, u32 nlen, u16 parent_id, u16 force_id) {
    if (nlen == 0u || nlen > RMAP_NAME_MAX) return NULL;
    RegionSlot *ex = rmap_find_exact(m, name, nlen);
    if (ex) {
        /* A region below itself could never be listed or removed again */
        if (ex->id != 0u && rmap_is_under(m, parent_id, ex->id)) return NULL;
        if (ex->id != 0u) ex->parent = parent_id;
        return ex;
    }
    for (u32 i = 1u; i < RMAP_MAX; i++) {
        if (!m->slots[i].used) {
            RegionSlot *s = &m->slots[i];
            memset(s, 0, sizeof(*s));
            s->used   = 1u;
            s->id     = force_id ? force_id : m->next_id++;
            if (s->id >= m->next_id) m->next_id = (u16)(s->id + 1u);
            s->parent = (parent_id == s->id) ? 0u : parent_id;  /* stored by an older version */
            s->flags  = 0u;
            memcpy(s->name, name, nlen);
            s->name[nlen] = '\0';
            return s;
        }
    }
    return NULL;
}

static bool rmap_has_children(const RegionMapState *m, u16 id) {
    for (u32 i = 1u; i < RMAP_MAX; i++) {
        if (m->slots[i].used && m->slots[i].parent == id) return true;
    }
    return false;
}

static bool rmap_remove(RegionMapState *m, RegionSlot *s) {
    if (!s || s->id == 0u) return false;
    if (rmap_has_children(m, s->id)) return false;
    if (m->home_id == s->id) m->home_id = 0u;
    if (m->default_id == s->id) m->default_id = 0u;
    s->used = 0u;
    return true;
}

static u32 rmap_count(const RegionMapState *m) {
    u32 c = 0u;
    for (u32 i = 1u; i < RMAP_MAX; i++) {
        if (m->slots[i].used) c++;
    }
    return c;
}

static void rmap_export_branch(const RegionMapState *m, u16 parent_id, u32 depth,
                               u8 *out, u32 cap, u32 *pos) {
    if (depth >= 8u) return;
    for (u32 i = 1u; i < RMAP_MAX; i++) {
        const RegionSlot *s = &m->slots[i];
        if (!s->used || s->parent != parent_id) continue;
        mc_buf_putc(out, cap, pos, '\n');
        for (u32 k = 0u; k < depth; k++) mc_buf_putc(out, cap, pos, ' ');
        mc_buf_puts(out, cap, pos, s->name);
        if ((s->flags & RMAP_DENY_FLOOD) == 0u) mc_buf_puts(out, cap, pos, " F");
        rmap_export_branch(m, s->id, depth + 1u, out, cap, pos);
    }
}

static u32 rmap_export_tree(const RegionMapState *m, u8 *out, u32 cap) {
    u32 pos = 0u;
    mc_buf_putc(out, cap, &pos, '*');
    if ((m->slots[0].flags & RMAP_DENY_FLOOD) == 0u) {
        mc_buf_puts(out, cap, &pos, " F");
    }
    rmap_export_branch(m, 0u, 1u, out, cap, &pos);
    return pos;
}

/* ============================================================================
 * Interactive `region load`
 * ============================================================================ */
bool mc_cli_region_is_loading(void) {
    return g_rmap_loading != 0u;
}

/* `region load` swallows every following command. Without the closing blank line it ends by
 * itself after a minute; the regions stay as they were. Call it before each command. */
#define RMAP_LOAD_IDLE_MS 60000u
void mc_cli_region_load_tick(u32 now_ms) {
    if (g_rmap_loading == 0u) return;
    if (g_rmap_loading == 1u) {
        g_rmap_loading = 2u;                /* first command after `region load` */
    } else if ((now_ms - g_rmap_loading_ms) >= RMAP_LOAD_IDLE_MS) {
        g_rmap_loading = 0u;
        return;
    }
    g_rmap_loading_ms = now_ms;
}

u32 mc_cli_region_load_line(const u8 *line, u32 len, u8 *resp, u32 cap) {
    rmap_ensure();
    while (len > 0u && (line[len - 1u] == '\r' || line[len - 1u] == '\n')) len--;

    /* Check blank line -> commit */
    bool blank = true;
    for (u32 i = 0u; i < len; i++) {
        if (line[i] != ' ' && line[i] != '\t') { blank = false; break; }
    }
    if (blank) {
        g_rmap         = g_rmap_tmp;
        g_rmap_loading = 0u;
        g_cli_prefs.regions_dirty = 1u;
        u32 pos = 0u;
        mc_buf_puts(resp, cap, &pos, "OK - loaded ");
        mc_buf_put_u32(resp, cap, &pos, rmap_count(&g_rmap));
        mc_buf_puts(resp, cap, &pos, " regions");
        return pos;
    }

    u32 indent = 0u;
    while (indent < len && line[indent] == ' ') indent++;
    u32 name_end = indent;
    while (name_end < len && is_region_name_char(line[name_end])) name_end++;
    u32 nlen = name_end - indent;

    bool has_f = false;
    for (u32 i = name_end; i < len; i++) {
        if (line[i] == 'F') { has_f = true; break; }
    }

    if (indent >= 1u && indent < 8u && nlen > 0u && g_rmap_stack_valid[indent - 1u]) {
        RegionSlot *old = rmap_find_exact(&g_rmap, line + indent, nlen);
        RegionSlot *nw  = rmap_put(&g_rmap_tmp, line + indent, nlen,
                                   g_rmap_stack[indent - 1u], old ? old->id : 0u);
        if (nw) {
            nw->flags = old ? old->flags : (has_f ? 0u : RMAP_DENY_FLOOD);
            g_rmap_stack[indent]       = nw->id;
            g_rmap_stack_valid[indent] = 1u;
        }
    }
    return 0u;
}

/* ============================================================================
 * `region ...` Dispatcher
 * ============================================================================ */
static u32 split_ws(const u8 *s, u32 len, const u8 **parts, u32 *plens, u32 max_p) {
    u32 cnt = 0u, i = 0u;
    while (i < len && cnt < max_p) {
        while (i < len && s[i] == ' ') i++;
        if (i >= len) break;
        u32 st = i;
        while (i < len && s[i] != ' ') i++;
        parts[cnt] = s + st;
        plens[cnt] = i - st;
        cnt++;
    }
    return cnt;
}

u32 mc_cli_region_cmd(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    (void)node;
    rmap_ensure();
    if (!mc_str_eq(cmd, len, "region") && mc_str_starts(cmd, len, "region ") == 0u) {
        return 0u;
    }

    u32 pos = 0u;

    /* `region def <tok1> <tok2|jump> ...` */
    if (mc_str_eq(cmd, len, "region def") || mc_str_starts(cmd, len, "region def ") != 0u) {
        u32 off = (len > 10u) ? 10u : len;
        while (off < len && cmd[off] == ' ') off++;
        if (off >= len) {
            mc_buf_puts(resp, cap, &pos, "Err - empty def");
            return pos;
        }
        u16 cursor = 0u;
        u32 i = off;
        while (i < len) {
            while (i < len && cmd[i] == ' ') i++;
            if (i >= len) break;
            u32 st = i;
            while (i < len && cmd[i] != ' ') i++;
            const u8 *tok = cmd + st;
            u32 tlen = i - st;

            /* Split on '|' or ',' */
            u32 sep = tlen;
            for (u32 k = 0u; k < tlen; k++) {
                if (tok[k] == '|' || tok[k] == ',') { sep = k; break; }
            }
            const u8 *nm = tok;
            u32 nlen = sep;
            if (nlen == 0u) {
                mc_buf_puts(resp, cap, &pos, "Err - empty name");
                return pos;
            }
            bool has_jump = (sep < tlen);
            const u8 *jmp = has_jump ? (tok + sep + 1u) : NULL;
            u32 jlen = has_jump ? (tlen - sep - 1u) : 0u;
            if (has_jump && jlen == 0u) {
                mc_buf_puts(resp, cap, &pos, "Err - empty jump");
                return pos;
            }
            RegionSlot *r = rmap_put(&g_rmap, nm, nlen, cursor, 0u);
            if (!r) {
                mc_buf_puts(resp, cap, &pos, "Err - put failed: ");
                for (u32 k = 0u; k < nlen; k++) mc_buf_putc(resp, cap, &pos, nm[k]);
                return pos;
            }
            r->flags = 0u;
            if (has_jump) {
                RegionSlot *j = rmap_find_prefix(&g_rmap, jmp, jlen);
                if (!j) {
                    mc_buf_puts(resp, cap, &pos, "Err - unknown jump: ");
                    for (u32 k = 0u; k < jlen; k++) mc_buf_putc(resp, cap, &pos, jmp[k]);
                    return pos;
                }
                cursor = j->id;
            } else {
                cursor = r->id;
            }
        }
        return rmap_export_tree(&g_rmap, resp, cap);
    }

    const u8 *p[4];
    u32 pl[4];
    u32 n = split_ws(cmd, len, p, pl, 4u);

    if (n == 0u) return 0u;
    if (n == 1u) {
        return rmap_export_tree(&g_rmap, resp, cap);
    }

    if (mc_str_eq(p[1], pl[1], "load")) {
        rmap_init_state(&g_rmap_tmp);
        /* F-REPCLI-009: mirror meshcore-rs RegionMap::cleared() — keep the id counter and
         * the default/home settings; only the region list is rebuilt by the load lines. */
        g_rmap_tmp.slots[0].flags = g_rmap.slots[0].flags;
        g_rmap_tmp.next_id        = g_rmap.next_id;
        g_rmap_tmp.home_id        = g_rmap.home_id;
        g_rmap_tmp.default_id     = g_rmap.default_id;
        memset(g_rmap_stack, 0, sizeof(g_rmap_stack));
        memset(g_rmap_stack_valid, 0, sizeof(g_rmap_stack_valid));
        g_rmap_stack[0]       = 0u;
        g_rmap_stack_valid[0] = 1u;
        g_rmap_loading        = 1u;
        return 0u;
    }

    if (mc_str_eq(p[1], pl[1], "save")) {
        g_cli_prefs.regions_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    if (n >= 3u && (mc_str_eq(p[1], pl[1], "allowf") || mc_str_eq(p[1], pl[1], "denyf"))) {
        RegionSlot *r = rmap_find_prefix(&g_rmap, p[2], pl[2]);
        if (!r) {
            mc_buf_puts(resp, cap, &pos, "Err - unknown region");
            return pos;
        }
        if (p[1][0] == 'a') r->flags &= (u8)~RMAP_DENY_FLOOD;
        else                r->flags |= RMAP_DENY_FLOOD;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    if (n >= 3u && mc_str_eq(p[1], pl[1], "get")) {
        RegionSlot *r = rmap_find_prefix(&g_rmap, p[2], pl[2]);
        if (!r) {
            mc_buf_puts(resp, cap, &pos, "Err - unknown region");
            return pos;
        }
        RegionSlot *par = rmap_find_id(&g_rmap, r->parent);
        mc_buf_putc(resp, cap, &pos, ' ');
        mc_buf_puts(resp, cap, &pos, r->name);
        if (par && par->id != 0u) {
            mc_buf_puts(resp, cap, &pos, " (");
            mc_buf_puts(resp, cap, &pos, par->name);
            mc_buf_putc(resp, cap, &pos, ')');
        }
        mc_buf_putc(resp, cap, &pos, ' ');
        if ((r->flags & RMAP_DENY_FLOOD) == 0u) mc_buf_putc(resp, cap, &pos, 'F');
        return pos;
    }

    if (mc_str_eq(p[1], pl[1], "home")) {
        if (n >= 3u) {
            RegionSlot *h = rmap_find_prefix(&g_rmap, p[2], pl[2]);
            if (!h) {
                mc_buf_puts(resp, cap, &pos, "Err - unknown region");
                return pos;
            }
            g_rmap.home_id = h->id;
            mc_buf_puts(resp, cap, &pos, " home is now ");
            mc_buf_puts(resp, cap, &pos, h->name);
            return pos;
        }
        RegionSlot *h = rmap_find_id(&g_rmap, g_rmap.home_id);
        mc_buf_puts(resp, cap, &pos, " home is ");
        mc_buf_puts(resp, cap, &pos, h ? h->name : "*");
        return pos;
    }

    if (mc_str_eq(p[1], pl[1], "default")) {
        if (n >= 3u) {
            if (mc_str_eq(p[2], pl[2], "<null>")) {
                g_rmap.default_id = 0u;
                g_cli_prefs.regions_dirty = 1u;
                mc_buf_puts(resp, cap, &pos, " default scope is now <null>");
                return pos;
            }
            RegionSlot *d = rmap_find_prefix(&g_rmap, p[2], pl[2]);
            if (!d) d = rmap_put(&g_rmap, p[2], pl[2], 0u, 0u);
            if (!d) {
                mc_buf_puts(resp, cap, &pos, "Err - region table full");
                return pos;
            }
            d->flags          = 0u;
            g_rmap.default_id = d->id;
            g_cli_prefs.regions_dirty = 1u;
            mc_buf_puts(resp, cap, &pos, " default scope is now ");
            mc_buf_puts(resp, cap, &pos, d->name);
            return pos;
        }
        RegionSlot *d = (g_rmap.default_id != 0u) ? rmap_find_id(&g_rmap, g_rmap.default_id) : NULL;
        mc_buf_puts(resp, cap, &pos, " default scope is ");
        mc_buf_puts(resp, cap, &pos, d ? d->name : "<null>");
        return pos;
    }

    if (n >= 3u && mc_str_eq(p[1], pl[1], "put")) {
        RegionSlot *par = (n >= 4u) ? rmap_find_prefix(&g_rmap, p[3], pl[3]) : &g_rmap.slots[0];
        if (!par) {
            mc_buf_puts(resp, cap, &pos, "Err - unknown parent");
            return pos;
        }
        RegionSlot *r = rmap_put(&g_rmap, p[2], pl[2], par->id, 0u);
        if (!r) {
            mc_buf_puts(resp, cap, &pos, "Err - unable to put");
            return pos;
        }
        r->flags = 0u;
        mc_buf_puts(resp, cap, &pos, "OK - (flood allowed)");
        return pos;
    }

    if (n >= 3u && mc_str_eq(p[1], pl[1], "remove")) {
        RegionSlot *r = rmap_find_exact(&g_rmap, p[2], pl[2]);
        if (!r) {
            mc_buf_puts(resp, cap, &pos, "Err - not found");
            return pos;
        }
        if (!rmap_remove(&g_rmap, r)) {
            mc_buf_puts(resp, cap, &pos, "Err - not empty");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    if (n >= 3u && mc_str_eq(p[1], pl[1], "list")) {
        bool want_denied;
        if (mc_str_eq(p[2], pl[2], "allowed"))      want_denied = false;
        else if (mc_str_eq(p[2], pl[2], "denied"))  want_denied = true;
        else {
            mc_buf_puts(resp, cap, &pos, "Err - use 'allowed' or 'denied'");
            return pos;
        }
        u32 emitted = 0u;
        for (u32 i = 0u; i < RMAP_MAX; i++) {
            const RegionSlot *s = &g_rmap.slots[i];
            if (!s->used) continue;
            bool is_denied = (s->flags & RMAP_DENY_FLOOD) != 0u;
            if (is_denied != want_denied) continue;
            if (emitted > 0u) mc_buf_putc(resp, cap, &pos, ',');
            mc_buf_puts(resp, cap, &pos, s->name);
            emitted++;
        }
        if (emitted == 0u) mc_buf_puts(resp, cap, &pos, "-none-");
        return pos;
    }

    mc_buf_puts(resp, cap, &pos, "Err - ??");
    return pos;
}

/* ============================================================================
 * Region Persistence (meshcore-rs Blob::Regions compatible text format)
 * & Live Flood Filter (mc_mesh_route_rx)
 * ============================================================================ */
void mc_cli_region_reset(void) {
    rmap_init_state(&g_rmap);
    g_rmap_loading = 0u;
}

u32 mc_cli_region_serialize(u8 *out, u32 cap) {
    rmap_ensure();
    u32 pos = 0u;
    mc_buf_put_u32(out, cap, &pos, g_rmap.default_id);
    mc_buf_putc(out, cap, &pos, ',');
    mc_buf_put_u32(out, cap, &pos, g_rmap.home_id);
    mc_buf_putc(out, cap, &pos, ',');
    mc_buf_put_u32(out, cap, &pos, g_rmap.slots[0].flags);
    mc_buf_putc(out, cap, &pos, ',');
    mc_buf_put_u32(out, cap, &pos, g_rmap.next_id);
    mc_buf_putc(out, cap, &pos, '\n');

    for (u32 i = 1u; i < RMAP_MAX; i++) {
        const RegionSlot *s = &g_rmap.slots[i];
        if (!s->used) continue;
        mc_buf_put_u32(out, cap, &pos, s->id);
        mc_buf_putc(out, cap, &pos, ',');
        mc_buf_put_u32(out, cap, &pos, s->parent);
        mc_buf_putc(out, cap, &pos, ',');
        mc_buf_put_u32(out, cap, &pos, s->flags);
        mc_buf_putc(out, cap, &pos, ',');
        mc_buf_puts(out, cap, &pos, s->name);
        mc_buf_putc(out, cap, &pos, '\n');
    }
    return pos;
}

static u32 parse_u32_field(const u8 **pp, const u8 *end, bool expect_comma) {
    const u8 *p = *pp;
    u32 val = 0u;
    while (p < end && *p >= '0' && *p <= '9') {
        val = val * 10u + (u32)(*p - '0');
        p++;
    }
    if (expect_comma && p < end && *p == ',') p++;
    *pp = p;
    return val;
}

u32 mc_cli_region_deserialize(const u8 *in, u32 len) {
    rmap_init_state(&g_rmap);
    if (!in || len == 0u) return 0u;

    const u8 *cur = in;
    const u8 *all_end = in + len;
    u32 line_no = 0u;
    u32 loaded = 0u;

    while (cur < all_end) {
        const u8 *le = cur;
        while (le < all_end && *le != '\n' && *le != '\r') le++;
        const u8 *next = le;
        while (next < all_end && (*next == '\n' || *next == '\r')) next++;

        if (le > cur) {
            const u8 *p = cur;
            if (line_no == 0u) {
                u32 def_id  = parse_u32_field(&p, le, true);
                u32 home_id = parse_u32_field(&p, le, true);
                u32 wflags  = parse_u32_field(&p, le, true);
                u32 next_id = parse_u32_field(&p, le, false);
                g_rmap.default_id     = (u16)def_id;
                g_rmap.home_id        = (u16)home_id;
                g_rmap.slots[0].flags = (u8)wflags;
                g_rmap.next_id        = (next_id >= 1u) ? (u16)next_id : 1u;
            } else {
                u32 id     = parse_u32_field(&p, le, true);
                u32 parent = parse_u32_field(&p, le, true);
                u32 flags  = parse_u32_field(&p, le, true);
                u32 nlen   = (u32)(le - p);
                if (id != 0u && nlen > 0u) {
                    if (nlen > RMAP_NAME_MAX) nlen = RMAP_NAME_MAX;
                    RegionSlot *s = rmap_put(&g_rmap, p, nlen, (u16)parent, (u16)id);
                    if (s) {
                        s->flags = (u8)flags;
                        loaded++;
                    }
                }
            }
            line_no++;
        }
        cur = next;
    }
    return loaded;
}

static u16 rmap_slot_pkt_code(const RegionSlot *s, const Packet *pkt) {
    /* Private regions ('$...') have no public hashtag key */
    if (s->name[0] == '$') return 0u;

    u8 nbuf[34];
    u32 npos = 0u;
    if (s->name[0] != '#') nbuf[npos++] = '#';
    for (u32 i = 0u; s->name[i] != '\0' && npos < 32u; i++) {
        nbuf[npos++] = (u8)s->name[i];
    }
    u8 key32[32];
    mc_sha256(nbuf, npos, key32);

    u32 plen = pkt->payload_len;
    if (plen > MC_MAX_PACKET_PAYLOAD) plen = MC_MAX_PACKET_PAYLOAD;
    u8 msg[1u + MC_MAX_PACKET_PAYLOAD];
    msg[0] = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (plen > 0u) memcpy(msg + 1u, pkt->payload, plen);
    u8 mac[2];
    mc_hmac_sha256(key32, 16u, msg, plen + 1u, mac, 2u);
    u16 code = mc_rd_le16(mac);
    if (code == 0u) code = 1u;
    else if (code == 0xFFFFu) code = 0xFFFEu;
    return code;
}

u32 mc_cli_region_allows_flood(const Packet *pkt) {
    if (!pkt) return 0u;
    if (!g_rmap.inited) return 1u;

    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    bool wc_allow = (g_rmap.slots[0].flags & RMAP_DENY_FLOOD) == 0u;

    if (route == MC_ROUTE_FLOOD) {
        return wc_allow ? 1u : 0u;
    }
    if (route == MC_ROUTE_TRANSPORT_FLOOD) {
        if (pkt->tc0 == 0u) {
            return wc_allow ? 1u : 0u;
        }
        /* Unconfigured default map (no regions, wildcard open): pass through */
        if (rmap_count(&g_rmap) == 0u && wc_allow) {
            return 1u;
        }
        for (u32 i = 1u; i < RMAP_MAX; i++) {
            const RegionSlot *s = &g_rmap.slots[i];
            if (!s->used || (s->flags & RMAP_DENY_FLOOD) != 0u) continue;
            if (rmap_slot_pkt_code(s, pkt) == pkt->tc0) {
                return 1u;
            }
        }
        return 0u;
    }
    return 1u;
}
