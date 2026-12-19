/* ============================================================================
 * MeshCore Shared Freestanding C — Power-Fail-Safe NOR Storage, LittleFS v1
 * Upstream Migrator, Crash Log (E01..E08) & Noise Floor Tracker
 * Replaces arch/{arm,rv32,xtensa}/proto/storage_fs.S
 * ============================================================================ */

#include "mc_types.h"
#include "mc_core.h"

extern void mc_ed25519_derive_pub(const u8 *prv64, u8 *out_pub32);

#define SFS_SECTOR      4096u
#define SFS_HEADER      16u
#define SFS_BLOB_MAGIC  0x5352434Du /* "MCRS" LE */
#define SFS_LOG_MAGIC   0x474C434Du /* "MCLG" LE */

/* ============================================================================
 * Canonical FlashOps Helpers (0=ok, non-zero=err across all 3 ISAs)
 * ============================================================================ */

typedef FlashOps SfsFlashOps;

static inline u32 fl_ok(i32 rc) {
    return rc == MC_FL_OK;
}

static inline u32 fl_read(const SfsFlashOps *fl, u32 addr, u8 *out, u32 len) {
    return fl_ok(fl->read(fl->ctx, addr, out, len));
}

static inline u32 fl_write(const SfsFlashOps *fl, u32 addr, const u8 *data, u32 len) {
    return fl_ok(fl->write(fl->ctx, addr, data, len));
}

static inline u32 fl_erase_sector(const SfsFlashOps *fl, u32 addr) {
    return fl_ok(fl->erase(fl->ctx, addr, SFS_SECTOR));
}

static inline u32 ceil_sec(u32 addr) {
    return (addr + (SFS_SECTOR - 1u)) & ~(SFS_SECTOR - 1u);
}

/* ============================================================================
 * Local CRC-32 & Chunked Flash Helpers
 * ============================================================================ */

static u32 sfs_crc32_update(u32 crc, const u8 *buf, u32 len) {
    for (u32 i = 0; i < len; i++) {
        crc ^= buf[i];
        for (u32 b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }
    return crc;
}

static u32 sfs_crc32(const u8 *buf, u32 len) {
    return ~sfs_crc32_update(0xFFFFFFFFu, buf, len);
}

static u32 sfs_flash_crc32(const SfsFlashOps *fl, u32 addr, u32 len, u32 *out_crc) {
    __attribute__((aligned(4))) u8 chunk[64];
    u32 crc = 0xFFFFFFFFu;
    while (len > 0) {
        u32 n = (len > 64u) ? 64u : len;
        u32 rlen = (n + 3u) & ~3u;
        if (!fl_read(fl, addr, chunk, rlen)) return 0;
        crc = sfs_crc32_update(crc, chunk, n);
        addr += n;
        len -= n;
    }
    *out_crc = ~crc;
    return 1;
}

static u32 sfs_write_chunked(const SfsFlashOps *fl, u32 addr, const u8 *data, u32 len) {
    __attribute__((aligned(4))) u8 buf[64];
    while (len > 0) {
        u32 n = (len > 64u) ? 64u : len;
        u32 alen = (n + 3u) & ~3u;
        memcpy(buf, data, n);
        for (u32 i = n; i < alen; i++) buf[i] = 0xFF;
        if (!fl_write(fl, addr, buf, alen)) return 0;
        addr += n;
        data += n;
        len -= n;
    }
    return 1;
}

typedef void (*SfsStreamFn)(void *sctx, u32 offset, u8 *dst, u32 len);

static u32 sfs_stream_crc32(u32 len, SfsStreamFn fn, void *sctx) {
    u8 buf[64];
    u32 crc = 0xFFFFFFFFu;
    u32 off = 0u;
    while (off < len) {
        u32 n = len - off;
        if (n > 64u) n = 64u;
        fn(sctx, off, buf, n);
        crc = sfs_crc32_update(crc, buf, n);
        off += n;
    }
    return ~crc;
}

static u32 sfs_write_stream(const SfsFlashOps *fl, u32 addr, u32 len,
                            SfsStreamFn fn, void *sctx) {
    __attribute__((aligned(4))) u8 buf[64];
    u32 off = 0u;
    while (off < len) {
        u32 n = len - off;
        if (n > 64u) n = 64u;
        u32 alen = (n + 3u) & ~3u;
        fn(sctx, off, buf, n);
        for (u32 i = n; i < alen; i++) buf[i] = 0xFFu;
        if (!fl_write(fl, addr + off, buf, alen)) return 0u;
        off += n;
    }
    return 1u;
}

static void sfs_mem_stream_fn(void *sctx, u32 offset, u8 *dst, u32 len) {
    memcpy(dst, (const u8 *)sctx + offset, len);
}

/* ============================================================================
 * 1. Power-Fail-Safe Ring Log (#54/#55/#51/#26/#33)
 * ============================================================================ */

typedef struct {
    u32 start;
    u32 end;
    u32 head;
    u32 seq;
    u32 latest_s;
    u32 latest_e;
    u32 commit_s;
    u32 commit_e;
} LogCore;

static u32 log_core_scan(const SfsFlashOps *fl, LogCore *lc) {
    u32 hdr[4];
    u32 addr = lc->start;
    u32 end = lc->end;
    u32 region_size = end - lc->start;
    u32 best_valid_seq = 0, best_valid_s = 0, best_valid_e = 0;
    u32 best_head_seq = 0, best_head_e = lc->start;

    while (addr + SFS_HEADER <= end) {
        if (!fl_read(fl, addr, (u8 *)hdr, SFS_HEADER)) return 0;
        if (hdr[0] != SFS_LOG_MAGIC) {
            addr = (addr & ~(SFS_SECTOR - 1u)) + SFS_SECTOR;
            continue;
        }
        u32 dlen = hdr[2];
        if (dlen >= region_size) {
            addr = (addr & ~(SFS_SECTOR - 1u)) + SFS_SECTOR;
            continue;
        }
        u32 total = (SFS_HEADER + dlen + 3u) & ~3u;
        if (addr + total > end) {
            addr = (addr & ~(SFS_SECTOR - 1u)) + SFS_SECTOR;
            continue;
        }
        u32 rec_end = addr + total;
        u32 seq = hdr[1];
        if (seq > best_head_seq) {
            best_head_seq = seq;
            best_head_e = rec_end;
        }
        u32 calc_crc = 0;
        if (!sfs_flash_crc32(fl, addr + SFS_HEADER, dlen, &calc_crc)) return 0;
        if (calc_crc == hdr[3] && seq > best_valid_seq) {
            best_valid_seq = seq;
            best_valid_s = addr;
            best_valid_e = rec_end;
        }
        addr = rec_end;
    }

    lc->head = best_head_e;
    lc->seq = best_head_seq + 1u;
    lc->latest_s = best_valid_s;
    lc->latest_e = best_valid_e;
    return 1;
}

static u32 log_addr_safe(u32 at, u32 total, u32 latest_s, u32 latest_e, u32 end) {
    if (at + total > end) return 0;
    if (latest_s == latest_e) return 1;
    if (at >= latest_e) return 1;
    if (ceil_sec(at + total) <= latest_s) return 1;
    return 0;
}

static u32 log_core_append_stream(const SfsFlashOps *fl, LogCore *lc, u32 need_scan,
                                  u32 len, SfsStreamFn read_fn, void *sctx) {
    u32 hdr[4];

    /* 1. Resolve any pending ambiguous commit (#51) */
    if (lc->commit_s != 0) {
        u32 magic = 0;
        if (!fl_read(fl, lc->commit_s, (u8 *)&magic, 4)) return 0;
        if (magic == SFS_LOG_MAGIC) {
            lc->latest_s = lc->commit_s;
            lc->latest_e = lc->commit_e;
        }
        lc->commit_s = 0;
        lc->commit_e = 0;
    }

    if (need_scan) {
        if (!log_core_scan(fl, lc)) return 0;
    }

    u32 start = lc->start;
    u32 end = lc->end;
    u32 size = end - start;
    u32 total = (SFS_HEADER + len + 3u) & ~3u;
    if (total > (size >> 1)) return 0;

    u32 addr = lc->head;
    u32 seq = lc->seq ? lc->seq : 1u;

    if (total > mc_udiv32(size, 3u)) {
        addr = ceil_sec(addr);
    }
    if (addr + total > end) {
        addr = start;
    }

    /* #26/#33: If mid-sector, verify header words are all 0xFF */
    if ((addr & (SFS_SECTOR - 1u)) != 0) {
        u8 probe[SFS_HEADER];
        if (!fl_read(fl, addr, probe, SFS_HEADER)) return 0;
        u32 erased = 1;
        for (u32 i = 0; i < SFS_HEADER; i++) {
            if (probe[i] != 0xFF) { erased = 0; break; }
        }
        if (!erased) {
            addr = ceil_sec(addr);
            if (addr + total > end) addr = start;
        }
    }

    /* #55: Never overwrite or erase any sector holding latest complete snapshot */
    if (!log_addr_safe(addr, total, lc->latest_s, lc->latest_e, end)) {
        u32 cand1 = ceil_sec(lc->latest_e);
        if (log_addr_safe(cand1, total, lc->latest_s, lc->latest_e, end)) {
            addr = cand1;
        } else if (log_addr_safe(start, total, lc->latest_s, lc->latest_e, end)) {
            addr = start;
        } else {
            return 0;
        }
    }

    /* Erase every sector entered by [addr, addr+total) from its start */
    u32 er = ((addr & (SFS_SECTOR - 1u)) != 0) ? ceil_sec(addr) : addr;
    while (er < addr + total) {
        if (!fl_erase_sector(fl, er)) return 0;
        er += SFS_SECTOR;
    }

    hdr[0] = SFS_LOG_MAGIC;
    hdr[1] = seq;
    hdr[2] = len;
    hdr[3] = sfs_stream_crc32(len, read_fn, sctx);

    /* Write hdr[4..15] FIRST, body SECOND, LOG_MAGIC LAST (#54) */
    if (!sfs_write_chunked(fl, addr + 4u, (const u8 *)&hdr[1], 12u) ||
        !sfs_write_stream(fl, addr + SFS_HEADER, len, read_fn, sctx)) {
        lc->head = ceil_sec(addr + total);
        lc->seq = seq + 1u;
        return 0;
    }

    if (!sfs_write_chunked(fl, addr, (const u8 *)&hdr[0], 4u)) {
        lc->commit_s = addr;
        lc->commit_e = addr + total;
        lc->head = ceil_sec(addr + total);
        lc->seq = seq + 1u;
        return 0;
    }

    lc->latest_s = addr;
    lc->latest_e = addr + total;
    lc->head = addr + total;
    lc->seq = seq + 1u;
    return 1;
}

static u32 log_core_append(const SfsFlashOps *fl, LogCore *lc, u32 need_scan,
                           const u8 *data, u32 len) {
    return log_core_append_stream(fl, lc, need_scan, len, sfs_mem_stream_fn, (void *)(uintptr_t)data);
}

u32 mc_storage_log_append_stream(const FlashOps *fl, u32 start, u32 end,
                                 u32 len,
                                 void (*read_fn)(void *sctx, u32 offset, u8 *dst, u32 len),
                                 void *sctx) {
    if (!fl || end <= start || (len > 0u && !read_fn)) return 0u;
    LogCore lc = { start, end, 0, 0, 0, 0, 0, 0 };
    return log_core_append_stream(fl, &lc, 1u, len, read_fn, sctx);
}

/* Power-fail-safe legacy->ring migration (#87): writes a new snapshot strictly
 * inside [new_start, old_start) with seq > any record in [new_start, end), so
 * no sector of the still-active legacy [old_start, end) log is ever erased
 * before the new ring tag is committed and verified. */
u32 mc_storage_log_migrate_stream(const FlashOps *fl, u32 new_start, u32 old_start, u32 end,
                                  u32 len,
                                  void (*read_fn)(void *sctx, u32 offset, u8 *dst, u32 len),
                                  void *sctx) {
    u32 hdr[4];
    if (!fl || new_start >= old_start || old_start > end || (len > 0u && !read_fn)) return 0u;
    if ((new_start & (SFS_SECTOR - 1u)) != 0u || (old_start & (SFS_SECTOR - 1u)) != 0u) return 0u;

    u32 total = (SFS_HEADER + len + 3u) & ~3u;
    if (total > ((end - new_start) >> 1)) return 0u;
    if (ceil_sec(total) > (old_start - new_start)) return 0u;

    LogCore lc = { new_start, end, 0, 0, 0, 0, 0, 0 };
    if (!log_core_scan(fl, &lc)) return 0u;
    u32 seq = lc.seq ? lc.seq : 1u;

    u32 addr = new_start;
    u32 er = addr;
    while (er < addr + total) {
        if (!fl_erase_sector(fl, er)) return 0u;
        er += SFS_SECTOR;
    }

    hdr[0] = SFS_LOG_MAGIC;
    hdr[1] = seq;
    hdr[2] = len;
    hdr[3] = sfs_stream_crc32(len, read_fn, sctx);

    if (!sfs_write_chunked(fl, addr + 4u, (const u8 *)&hdr[1], 12u) ||
        !sfs_write_stream(fl, addr + SFS_HEADER, len, read_fn, sctx) ||
        !sfs_write_chunked(fl, addr, (const u8 *)&hdr[0], 4u)) {
        return 0u;
    }
    return 1u;
}

i32 mc_storage_log_find_latest(const FlashOps *fl, u32 start, u32 end, u32 *out_data_addr) {
    u32 hdr[4];
    if (!fl || !out_data_addr || end <= start) return -2;
    LogCore lc = { start, end, 0, 0, 0, 0, 0, 0 };
    if (!log_core_scan(fl, &lc)) return -2;
    if (lc.latest_s == lc.latest_e) return -1;
    if (!fl_read(fl, lc.latest_s, (u8 *)hdr, SFS_HEADER)) return -2;
    *out_data_addr = lc.latest_s + SFS_HEADER;
    return (i32)hdr[2];
}

static i32 log_core_read_latest(const SfsFlashOps *fl, LogCore *lc, u8 *out, u32 cap) {
    u32 hdr[4];
    if (!log_core_scan(fl, lc)) return -1;
    if (lc->latest_s == lc->latest_e) return -1;
    if (!fl_read(fl, lc->latest_s, (u8 *)hdr, SFS_HEADER)) return -1;
    u32 dlen = hdr[2];
    if (dlen > cap) return -1;
    if (dlen > 0 && !fl_read(fl, lc->latest_s + SFS_HEADER, out, dlen)) return -1;
    return (i32)dlen;
}

u32 mc_log_append_safe(const FlashOps *fl, McLogState *st, const u8 *data, u32 len) {
    if (!fl || !st) return 0;
    LogCore lc = {
        st->start_addr, st->end_addr, st->head_addr, st->next_seq,
        st->latest_start, st->latest_end, st->commit_addr, st->commit_end
    };
    u32 ok = log_core_append(fl, &lc, st->head_addr == 0, data, len);
    st->head_addr    = lc.head;
    st->next_seq     = lc.seq;
    st->latest_start = lc.latest_s;
    st->latest_end   = lc.latest_e;
    st->commit_addr  = lc.commit_s;
    st->commit_end   = lc.commit_e;
    return ok;
}

i32 mc_log_read_latest(const FlashOps *fl, u32 start_addr, u32 end_addr, u8 *out, u32 out_cap) {
    if (!fl || !out || end_addr <= start_addr) return -1;
    LogCore lc = { start_addr, end_addr, 0, 0, 0, 0, 0, 0 };
    return log_core_read_latest(fl, &lc, out, out_cap);
}

i32 mc_log_find_latest_addr(const FlashOps *fl, u32 start_addr, u32 end_addr, u32 *out_data_addr) {
    u32 hdr[4];
    if (!fl || !out_data_addr || end_addr <= start_addr) return -1;
    LogCore lc = { start_addr, end_addr, 0, 0, 0, 0, 0, 0 };
    if (!log_core_scan(fl, &lc)) return -1;
    if (lc.latest_s == lc.latest_e) return -1;
    if (!fl_read(fl, lc.latest_s, (u8 *)hdr, SFS_HEADER)) return -1;
    *out_data_addr = lc.latest_s + SFS_HEADER;
    return (i32)hdr[2];
}

/* ============================================================================
 * 2. Power-Fail-Safe Double-Sector Blob Storage (#59) & Rescue Retire (#61/#62)
 * ============================================================================ */

/* Returns: 2 = valid, 1 = empty/corrupt, 0 = I/O read error (#59!) */
static u32 pair_read_slot(const SfsFlashOps *fl, u32 addr, u32 *out_seq, u32 *out_len) {
    u32 hdr[4];
    if (!fl_read(fl, addr, (u8 *)hdr, SFS_HEADER)) return 0;
    if (hdr[0] != SFS_BLOB_MAGIC) return 1;
    u32 dlen = hdr[2];
    if (dlen > (SFS_SECTOR - SFS_HEADER)) return 1;
    u32 calc = 0;
    if (!sfs_flash_crc32(fl, addr + SFS_HEADER, dlen, &calc)) return 0;
    if (calc != hdr[3]) return 1;
    if (out_seq) *out_seq = hdr[1];
    if (out_len) *out_len = dlen;
    return 2;
}

u32 mc_storage_save_pair_safe(const FlashOps *fl, u32 addr0, u32 addr1,
                              const u8 *data, u32 len) {
    u32 seq0 = 0, seq1 = 0;
    u32 hdr[4];

    if (!fl || len > (SFS_SECTOR - SFS_HEADER)) return 0;

    u32 st0 = pair_read_slot(fl, addr0, &seq0, NULL);
    if (st0 == 0) return 0; /* #59: read error -> NEVER erase peer! */
    u32 st1 = pair_read_slot(fl, addr1, &seq1, NULL);
    if (st1 == 0) return 0;

    u32 target, next_seq;
    if (st0 == 2 && st1 == 2) {
        if ((i32)(seq1 - seq0) > 0) {
            target = addr0; next_seq = seq1 + 1u;
        } else {
            target = addr1; next_seq = seq0 + 1u;
        }
    } else if (st0 == 2) {
        target = addr1; next_seq = seq0 + 1u;
    } else if (st1 == 2) {
        target = addr0; next_seq = seq1 + 1u;
    } else {
        target = addr0; next_seq = 1u;
    }

    if (!fl_erase_sector(fl, target)) return 0;

    hdr[0] = SFS_BLOB_MAGIC;
    hdr[1] = next_seq;
    hdr[2] = len;
    hdr[3] = sfs_crc32(data, len);

    /* Data first (+16), metadata second (+4), MAGIC last (+0) */
    if (!sfs_write_chunked(fl, target + SFS_HEADER, data, len)) return 0;
    if (!sfs_write_chunked(fl, target + 4u, (const u8 *)&hdr[1], 12u)) return 0;
    if (!sfs_write_chunked(fl, target, (const u8 *)&hdr[0], 4u)) return 0;
    return 1;
}

/* Returns: >=0 = loaded payload length,
 *          -1  = absent / empty / corrupt (no flash I/O error),
 *          -2  = flash I/O read error,
 *          -3  = valid payload exceeds out_cap. */
i32 mc_storage_load_pair_safe(const FlashOps *fl, u32 addr0, u32 addr1,
                              u8 *out, u32 out_cap) {
    u32 seq0 = 0, seq1 = 0, len0 = 0, len1 = 0;

    if (!fl || !out) return -2;
    u32 st0 = pair_read_slot(fl, addr0, &seq0, &len0);
    u32 st1 = pair_read_slot(fl, addr1, &seq1, &len1);

    u32 chosen_addr, chosen_len;
    if (st0 == 2 && st1 == 2) {
        if ((i32)(seq1 - seq0) > 0) { chosen_addr = addr1; chosen_len = len1; }
        else                        { chosen_addr = addr0; chosen_len = len0; }
    } else if (st0 == 2) {
        chosen_addr = addr0; chosen_len = len0;
    } else if (st1 == 2) {
        chosen_addr = addr1; chosen_len = len1;
    } else {
        return (st0 == 0 || st1 == 0) ? -2 : -1;
    }

    if (chosen_len > out_cap) return -3;
    if (chosen_len > 0 && !fl_read(fl, chosen_addr + SFS_HEADER, out, chosen_len)) return -2;
    return (i32)chosen_len;
}

#if !defined(ROLE_REPEATER)
/* Clock slots have a CRC-protected checkpoint, then 509 independent
 * (epoch, ~epoch) entries. Keep using the selected, CRC-valid sector for
 * the tail too. A higher sequence in an incomplete peer is not sufficient. */
typedef struct {
    u32 epoch;
    u32 sequence;
    u32 append;
} ClockJournal;

static u32 clock_scan(const FlashOps *fl, u32 a, u8 *scratch, ClockJournal *j) {
    u32 seq0 = 0u, seq1 = 0u, len0 = 0u, len1 = 0u;
    u32 s0 = pair_read_slot(fl, a, &seq0, &len0);
    u32 s1 = pair_read_slot(fl, a + SFS_SECTOR, &seq1, &len1);
    /* A readable peer can still supply boot time on I/O failure. Never
     * append or rotate until both slots can be inspected. */
    u32 writable = s0 != 0u && s1 != 0u;
    if (s0 != 2u && s1 != 2u) return writable;
    u32 second = s1 == 2u && (s0 != 2u || (i32)(seq1 - seq0) > 0);
    u32 addr = second ? a + SFS_SECTOR : a;
    u32 len = second ? len1 : len0;
    j->sequence = second ? seq1 : seq0;
    if (len != 4u && len != 8u) return 0u;
    if (!fl_read(fl, addr + SFS_HEADER, scratch, len)) return 0u;
    j->epoch = mc_rd_le32(scratch);
    if (len == 4u) return writable; /* migrate via the other slot on next save */
    /* Stop at the first free pair instead of reading 4 KiB on every save. */
    for (u32 off = 24u; off < SFS_SECTOR; ) {
        u32 n = SFS_SECTOR - off;
        if (n > 256u) n = 256u;
        if (!fl_read(fl, addr + off, scratch, n)) return 0u;
        for (u32 i = 0u; i < n; i += 8u) {
            u32 t = mc_rd_le32(scratch + i);
            u32 inv = mc_rd_le32(scratch + i + 4u);
            if (t == 0xFFFFFFFFu && inv == 0xFFFFFFFFu) {
                j->append = addr + off + i;
                return writable;
            }
            if (inv == ~t) j->epoch = t; /* skip torn entries, never overwrite them */
        }
        off += n;
    }
    return writable;
}

u32 mc_storage_load_clock(const FlashOps *fl, u32 addr, u8 *scratch) {
    ClockJournal j = {0};
    if (!fl || !fl->read || !scratch) return 0u;
    (void)clock_scan(fl, addr, scratch, &j);
    return j.epoch;
}

u32 mc_storage_save_clock(const FlashOps *fl, u32 addr, u8 *scratch, u32 epoch) {
    ClockJournal j = {0};
    if (!fl || !fl->read || !fl->write || !fl->erase || !scratch || !epoch) return 0u;
    if (!clock_scan(fl, addr, scratch, &j)) return 0u;
    if (j.epoch == epoch) return 1u;
    u32 record[2] = { epoch, ~epoch };
    if (j.append) {
        if (!fl_write(fl, j.append, (const u8 *)record, sizeof(record))) return 0u;
        return fl_read(fl, j.append, scratch, sizeof(record)) &&
               memcmp(record, scratch, sizeof(record)) == 0;
    }
    /* Empty, legacy or full. Commit the new checkpoint magic last, leaving
     * the previous generation intact until the next rotation. */
    record[1] = ~(j.sequence + 1u);
    if (!mc_storage_save_pair_safe(fl, addr, addr + SFS_SECTOR,
                                   (const u8 *)record, sizeof(record))) return 0u;
    return mc_storage_load_clock(fl, addr, scratch) == epoch;
}
#endif

static u32 rescue_retire_core(const SfsFlashOps *fl, u32 rescue_addr) {
    static const u8 zero8[8] = { 0,0,0,0,0,0,0,0 };
    u8 rb[8];
    if (!fl) return 0;
    if (fl_write(fl, rescue_addr, zero8, 8u)) return 1;
    if (!fl_read(fl, rescue_addr, rb, 8u)) return 0;
    return memcmp(rb, "MCRS-LNT", 8u) != 0 ? 1u : 0u;
}

u32 mc_storage_retire_rescue_safe(const FlashOps *fl, u32 rescue_addr) {
    return rescue_retire_core(fl, rescue_addr);
}
extern u32 mc_storage_rescue_invalidate(const FlashOps *ops, u32 rescue_addr)
    __attribute__((alias("mc_storage_retire_rescue_safe")));
extern u32 mc_storage_rescue_retire(const FlashOps *ops, u32 rescue_addr)
    __attribute__((alias("mc_storage_retire_rescue_safe")));

/* ============================================================================
 * 3. Read-Only LittleFS v1 Upstream Key Migrator (upstream_lfs.rs)
 * ============================================================================ */

typedef struct {
    const u8 *block_ptr;
    u32 raw_size;
    u32 tail0;
    u32 tail1;
} LfsDirInfo;

static u32 lfs_fetch_dir(const u8 *flash, u32 block_size, u32 block_count,
                         u32 blk0, u32 blk1, LfsDirInfo *info) {
    u32 blks[2] = { blk0, blk1 };
    u32 best_rev = 0;
    u32 found = 0;

    for (u32 i = 0; i < 2; i++) {
        u32 idx = blks[i];
        if (idx >= block_count) continue;
        const u8 *ptr = flash + idx * block_size;
        u32 raw_size = mc_rd_le32(ptr + 4);
        u32 sz = raw_size & 0x7FFFFFFFu;
        if (sz < 20u || sz > block_size) continue;
        if (sfs_crc32_update(0xFFFFFFFFu, ptr, sz) != 0) continue;
        u32 rev = mc_rd_le32(ptr);
        if (!found || (i32)(rev - best_rev) >= 0) {
            best_rev = rev;
            found = 1;
            info->block_ptr = ptr;
            info->raw_size = raw_size;
            info->tail0 = mc_rd_le32(ptr + 8);
            info->tail1 = mc_rd_le32(ptr + 12);
        }
    }
    return found;
}

static u32 popcount32(u32 x) {
    u32 c = 0;
    while (x) { x &= (x - 1u); c++; }
    return c;
}

static u32 ctz32(u32 x) {
    u32 c = 0;
    while ((x & 1u) == 0u) { x >>= 1; c++; }
    return c;
}

static i32 lfs_read_file(const u8 *flash, u32 flash_len, const u8 *name,
                     u32 name_len, u8 *out, u32 out_cap, u32 *recognized) {
    LfsDirInfo info;
    u32 ctz_blocks[16];

    if (!flash || !name || !out || flash_len < 512u) return -1;

    u32 block_size = 128u;
    u32 block_count = flash_len >> 7;
    if (!lfs_fetch_dir(flash, block_size, block_count, 0, 1, &info)) return -1;
    if ((info.raw_size & 0x7FFFFFFFu) < (16u + 32u + 4u)) return -1;

    const u8 *sb = info.block_ptr + 16;
    if ((sb[0] & 0x7Fu) != LFS_TYPE_SUPERBLOCK) return -1;
    if (memcmp(sb + 24, "littlefs", 8) != 0) return -1;
    if ((mc_rd_le32(sb + 20) >> 16) != 1u) return -1;

    block_size = mc_rd_le32(sb + 12);
    if (block_size < 64u || block_size > 4096u || (block_size & (block_size - 1u)) != 0)
        return -1;
    block_count = mc_rd_le32(sb + 16);
    if (block_count < 4u || block_count > mc_udiv32(flash_len, block_size)) return -1;

    if (recognized) *recognized = 1u;
    u32 pair0 = mc_rd_le32(sb + 4);
    u32 pair1 = mc_rd_le32(sb + 8);

    u32 found_head = 0, found_size = 0, found = 0;
    for (u32 step = 0; step < block_count; step++) {
        if (!lfs_fetch_dir(flash, block_size, block_count, pair0, pair1, &info)) return -1;
        const u8 *dir = info.block_ptr;
        u32 limit = (info.raw_size & 0x7FFFFFFFu) - 4u;
        u32 off = 16u;
        while (off + 12u <= limit) {
            u8 etype = dir[off];
            u32 elen = dir[off + 1];
            u32 alen = dir[off + 2];
            u32 nlen = dir[off + 3];
            u32 esize = 4u + elen + alen + nlen;
            if (esize < 12u || off + esize > limit) break;
            if ((etype & 0x7Fu) == LFS_TYPE_REG && nlen == name_len &&
                memcmp(dir + off + esize - nlen, name, name_len) == 0) {
                found_head = mc_rd_le32(dir + off + 4u);
                found_size = mc_rd_le32(dir + off + 8u);
                found = 1;
                break;
            }
            off += esize;
        }
        if (found) break;
        if (!(info.raw_size & 0x80000000u)) {
            if (recognized && off == limit) *recognized = 0u; /* clean end, name absent */
            return -1;
        }
        pair0 = info.tail0;
        pair1 = info.tail1;
    }
    if (!found) return -1;

    u32 to_read = (found_size < out_cap) ? found_size : out_cap;
    if (to_read == 0) return 0;

    u32 b = block_size - 8u;
    u32 last_off = found_size - 1u;
    u32 idx = mc_udiv32(last_off, b);
    if (idx != 0) {
        u32 skip_total = 4u * (popcount32(idx - 1u) + 2u);
        idx = mc_udiv32(last_off - skip_total, b);
    }
    if (idx >= 16u || idx >= block_count) return -1;

    u32 cur = found_head;
    for (i32 k = (i32)idx; k >= 0; k--) {
        if (cur >= block_count) return -1;
        ctz_blocks[k] = cur;
        if (k > 0) {
            cur = mc_rd_le32(flash + cur * block_size);
        }
    }

    u32 copied = 0;
    for (u32 k = 0; k <= idx && copied < to_read; k++) {
        u32 skip = (k == 0) ? 0u : (4u * (ctz32(k) + 1u));
        if (skip >= block_size) return -1;
        u32 avail = block_size - skip;
        u32 take = to_read - copied;
        if (avail < take) take = avail;
        memcpy(out + copied, flash + ctz_blocks[k] * block_size + skip, take);
        copied += take;
    }
    return (i32)copied;
}
i32 mc_lfs_read_file(const u8 *flash, u32 flash_len, const u8 *name,
                     u32 name_len, u8 *out, u32 out_cap) {
    return lfs_read_file(flash, flash_len, name, name_len, out, out_cap, NULL);
}

u32 mc_identity_read_lfs(const u8 *flash, u32 len, u8 *out) {
    u32 recognized = 0u;
    i32 n = lfs_read_file(flash, len, (const u8 *)"_main.id", 8u, out, 97u, &recognized);
    if (n < 0) return recognized ? MC_ID_HOLD : MC_ID_EMPTY;
    return n == 96 ? MC_ID_OK : MC_ID_HOLD;
}

u32 mc_lfs_read_upstream_key(const u8 *flash, u32 flash_len, u8 *out_pub32, u8 *out_prv64) {
    u8 key96[96];
    u8 derived[32];
    i32 n = mc_lfs_read_file(flash, flash_len, (const u8 *)"_main.id", 8u, key96, 96u);
    if (n < 96) return 0;
    mc_ed25519_derive_pub(key96 + 32, derived);
    if (memcmp(key96, derived, MC_PUB_KEY_SIZE) != 0) return 0;
    if (out_pub32) memcpy(out_pub32, key96, MC_PUB_KEY_SIZE);
    if (out_prv64) memcpy(out_prv64, key96 + 32, MC_PRV_KEY_SIZE);
    return 1;
}

/* Verify before mutating outputs. The expected order is bound to the named writer,
 * never guessed from arbitrary flash. Only a derived public value is published. */
u32 mc_identity_decode(const u8 *record, u32 public_first, u8 *private_out, u8 *public_out) {
    const u8 *prv = record + (public_first ? 32u : 0u);
    const u8 *pub = record + (public_first ? 0u : 64u);
    u8 derived[32];
    mc_ed25519_derive_pub(prv, derived);
    if (memcmp(derived, pub, sizeof(derived)) != 0) return MC_ID_HOLD;
    if (private_out) memcpy(private_out, prv, 64u);
    if (public_out) memcpy(public_out, derived, 32u);
    return MC_ID_OK;
}

/* Unlike generic preference reads, an unresolved identity is not permission to
 * write. A prior application's bytes in its historical slot aren't an identity. */
u32 mc_identity_read_pair(const FlashOps *ops, u32 base, u8 *out, u32 historical) {
    const SfsFlashOps *fl = (const SfsFlashOps *)ops;
    u32 seq[2] = {0, 0}, valid = 0, recognized = 0, unreadable = 0;
    if (!fl || !fl->read || !out) return MC_ID_HOLD;
    for (u32 i = 0; i < 2; i++) {
        u32 addr = base + i * SFS_SECTOR, magic, n;
        if (!fl_read(fl, addr, (u8 *)&magic, sizeof(magic))) { unreadable = 1; continue; }
        if (magic != SFS_BLOB_MAGIC) {
            if (historical && magic == 0xFFFFFFFFu) {
                u32 meta[3];
                if (!fl_read(fl, addr + 4u, (u8 *)meta, sizeof(meta))) return MC_ID_HOLD;
                if (meta[0] != 0xFFFFFFFFu && meta[1] == 96u) recognized = 1u;
            }
            continue;
        }
        recognized = 1;
        u32 state = pair_read_slot(fl, addr, &seq[i], &n);
        if (state == 0u) unreadable = 1;
        if (state == 2u) {
            if (n != 96u) return MC_ID_HOLD;
            valid |= 1u << i;
        }
    }
    /* Both known on-chip slots must be readable before making a decision. */
    if (unreadable) return MC_ID_HOLD;
    if (!valid) {
        if (recognized) return MC_ID_HOLD;
        if (!historical) {
            /* Check the writable home is truly blank, not torn data lacking a
             * committed header. This scan does not run on normal boots. */
            u32 buf[16];
            for (u32 off = 0; off < 2u * SFS_SECTOR; off += sizeof(buf)) {
                if (!fl_read(fl, base + off, (u8 *)buf, sizeof(buf))) return MC_ID_HOLD;
                for (u32 k = 0; k < sizeof(buf)/sizeof(buf[0]); k++)
                    if (buf[k] != ~0u) return MC_ID_HOLD;
            }
        }
        return MC_ID_EMPTY;
    }
    if (valid == 3u && (seq[0] == seq[1] || seq[1] - seq[0] == 0x80000000u)) return MC_ID_HOLD;
    u32 i = (valid == 2u || (valid == 3u && (i32)(seq[1] - seq[0]) > 0)) ? 1u : 0u;
    return fl_read(fl, base + i * SFS_SECTOR + SFS_HEADER, out, 96u) ? MC_ID_OK : MC_ID_HOLD;
}

u32 mc_identity_proven_blank(const FlashOps *ops, u32 start, u32 len) {
    u32 buf[16];
    const SfsFlashOps *fl = (const SfsFlashOps *)ops;
    while (len != 0u) {
        u32 n = len < sizeof(buf) ? len : sizeof(buf);
        if (!fl_read(fl, start, (u8 *)buf, n)) return 0u;
        for (u32 i = 0u; i < n; i++) if (((const u8 *)buf)[i] != 0xFFu) return 0u;
        start += n;
        len -= n;
    }
    return 1u;
}

/* ============================================================================
 * 4. Crash Log Record & Format (E01..E08)
 * ============================================================================ */

static const char k_cr_hex[] = "0123456789abcdef";

typedef struct {
    u8 *out;
    u32 pos;
    u32 cap;
} CrFmt;

static void cr_putc(CrFmt *f, u8 c) {
    if (f->pos < f->cap) f->out[f->pos++] = c;
}
static void cr_puts(CrFmt *f, const char *s) {
    while (*s) cr_putc(f, (u8)*s++);
}
static void cr_put_hex8(CrFmt *f, u32 v) {
    for (i32 sh = 28; sh >= 0; sh -= 4) {
        cr_putc(f, (u8)k_cr_hex[(v >> sh) & 0xFu]);
    }
}
static void cr_put_hex_min(CrFmt *f, u32 v) {
    if (v == 0) { cr_putc(f, '0'); return; }
    u32 started = 0;
    for (i32 sh = 28; sh >= 0; sh -= 4) {
        u32 nib = (v >> sh) & 0xFu;
        if (started || nib) {
            started = 1;
            cr_putc(f, (u8)k_cr_hex[nib]);
        }
    }
}
static void cr_put_u32(CrFmt *f, u32 v) {
    u8 tmp[12];
    u32 n = 0;
    if (v == 0) { cr_putc(f, '0'); return; }
    while (v) {
        u32 rem = 0;
        v = mc_udivmod32(v, 10u, &rem);
        tmp[n++] = (u8)('0' + rem);
    }
    while (n > 0) cr_putc(f, tmp[--n]);
}

McCrashRecord g_crash_record;

void mc_crash_record(McCrashRecord *rec_ptr, u32 code, u32 pc, u32 lr,
                     u32 cfsr, u32 extra, u32 release) {
    McCrashRecord *rec = rec_ptr ? rec_ptr : &g_crash_record;
    rec->magic = CRASH_MAGIC;
    rec->code = code;
    rec->pc = pc;
    rec->lr = lr;
    rec->cfsr = cfsr;
    rec->extra = extra;
    rec->release = release;
}

u32 mc_crash_format(const McCrashRecord *rec_ptr, u8 *out, u32 out_cap) {
    const McCrashRecord *rec = rec_ptr ? rec_ptr : &g_crash_record;
    if (!out || rec->magic != CRASH_MAGIC || rec->code < 1u || rec->code > 8u) return 0;

    CrFmt f = { out, 0, out_cap };
    cr_putc(&f, 'E'); cr_putc(&f, '0'); cr_putc(&f, (u8)('0' + rec->code));

    if (rec->code == 8u) {
        cr_puts(&f, " sd=0x"); cr_put_hex_min(&f, rec->cfsr);
        cr_puts(&f, " pc=");   cr_put_hex8(&f, rec->pc);
        cr_puts(&f, " info=0x"); cr_put_hex_min(&f, rec->extra);
    } else {
        if (rec->code == 2u) {
            cr_puts(&f, " oom="); cr_put_u32(&f, rec->extra);
        }
        cr_puts(&f, " pc="); cr_put_hex8(&f, rec->pc);
        cr_puts(&f, " lr="); cr_put_hex8(&f, rec->lr);
        if (rec->code == 3u) {
            if (rec->cfsr & 0x80u) { cr_puts(&f, " mm="); cr_put_hex8(&f, rec->extra); }
            else                   { cr_puts(&f, " cf="); cr_put_hex8(&f, rec->cfsr); }
        } else if (rec->code == 4u) {
            if (rec->cfsr & 0x8000u) { cr_puts(&f, " bf="); cr_put_hex8(&f, rec->extra); }
            else                     { cr_puts(&f, " cf="); cr_put_hex8(&f, rec->cfsr); }
        } else if (rec->code == 6u) {
            cr_puts(&f, " cf="); cr_put_hex8(&f, rec->cfsr);
        } else if (rec->code == 7u) {
            cr_puts(&f, " hf="); cr_put_hex8(&f, rec->extra);
        }
    }
    if (rec->release) {
        cr_puts(&f, " r"); cr_put_u32(&f, rec->release);
    }
    if (f.pos < f.cap) out[f.pos] = 0;
    return f.pos;
}

/* ============================================================================
 * 5. Noise Floor Tracker (noise.rs)
 * ============================================================================ */

__attribute__((weak)) extern i16 g_ui_noise_dbm;
__attribute__((weak)) extern void mc_stats_set_noise_floor(i16 nf_dbm);

static void nf_publish_ui(i32 floor_dbm) {
    if (floor_dbm < 0 && floor_dbm >= -140) {
        i16 *np = (i16 *)mc_weak_ptr((void *)&g_ui_noise_dbm);
        if (np) *np = (i16)floor_dbm;
        void (*sfn)(i16) = (void (*)(i16))mc_weak_ptr((void *)mc_stats_set_noise_floor);
        if (sfn) sfn((i16)floor_dbm);
    }
}

u32 mc_noise_floor_update(McNoiseFloor *nf, i16 rssi_dbm) {
    if (!nf) return 0;
    i32 rssi = (i32)rssi_dbm;
    if (nf->state == 1u && rssi >= (i32)nf->floor + 14) {
        nf->rejected++;
        if (nf->rejected >= 64u) {
            nf->state = 2u;
            nf->samples = 0;
            nf->sum = 0;
            nf->rejected = 0;
        }
        return 0;
    }
    nf->sum += rssi;
    nf->samples++;
    if (nf->state == 0u && nf->floor == 0 && rssi < 0) {
        nf_publish_ui(rssi < -120 ? -120 : rssi);
    }
    if (nf->samples < 64u) return 0;

    i32 sum = nf->sum;
    nf->samples = 0;
    nf->sum = 0;
    nf->rejected = 0;
    if (sum == 0) return 0;

    i32 avg = (sum < 0) ? ((sum + 63) >> 6) : (sum >> 6);
    if (avg < -120) avg = -120;
    nf->floor = (i16)avg;
    nf->state = 1u;
    nf_publish_ui(avg);
    return 1;
}
