/* ============================================================================
 * MeshCore Shared Freestanding C — Software Entropy Pool behind hal_rng_fill
 * Everything the hardware generator delivered is stirred in. If the hardware cannot deliver
 * (SoftDevice pool empty for too long), output comes from here instead of from the clock.
 * ============================================================================ */
#include "mc_core.h"

static u8  s_pool[32];
static u32 s_pool_ctr;

static void pool_hash(u8 tag, const u8 *data, u32 len, u8 out32[32]) {
    u8 ctx[108] __attribute__((aligned(4)));
    mc_sha256_init(ctx);
    mc_sha256_update(ctx, &tag, 1u);
    mc_sha256_update(ctx, s_pool, sizeof(s_pool));
    if (len != 0u) mc_sha256_update(ctx, data, len);
    mc_sha256_final(ctx, out32);
}

void mc_rng_pool_stir(const u8 *data, u32 len) {
    u8 next[32];
    pool_hash(1u, data, len, next);
    memcpy(s_pool, next, sizeof(s_pool));
}

/* `extra` is any changing value (the clock); it adds to the pool, it does not replace it */
void mc_rng_pool_extract(u8 *dst, u32 len, u32 extra) {
    while (len > 0u) {
        u8 in[8], out[32];
        u32 n = (len < 32u) ? len : 32u;
        mc_wr_le32(in, ++s_pool_ctr);
        mc_wr_le32(in + 4u, extra);
        pool_hash(2u, in, sizeof(in), out);
        memcpy(dst, out, n);
        dst += n;
        len -= n;
        mc_rng_pool_stir(in, sizeof(in));   /* the state behind this output is gone now */
    }
}
