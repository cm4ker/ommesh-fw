/* ============================================================================
 * ESP32-S3 Automatic 160 MHz On-Demand CPU Boost Unit Test (QEMU Xtensa)
 *
 * Links the REAL arch/xtensa/hal/wdt_clk.S, ed25519.S, p256.S, wpa2_crypto.c,
 * and inflate.c under QEMU (g_esp_sim_flash_ptr != 0) to verify:
 *   - Base clock tracking (40 / 80 MHz) & deferred transitions while boosted
 *   - Nested hal_cpu_boost_enter() / hal_cpu_boost_exit() refcounting & guard
 *   - hal_cpu_set_xtal10() blocked while boosted
 *   - Balanced boost entry/exit across Ed25519, X25519 (miss vs cache hit),
 *     P-256 keygen/ECDH, PBKDF2-SHA1, and DEFLATE inflate
 *   - hal_cpu_diag() readback
 * ============================================================================ */
#include "test_harness.h"
#include "mc_hal.h"
#include "mc_net.h"
#include "mc_ota.h"

/* Required by wdt_clk.S under QEMU simulation */
u32 g_esp_sim_flash_ptr = 1u;

/* Weak/extern symbols from wdt_clk.S */
extern void hal_cpu_power_init(void);
extern void hal_cpu_set_xtal40(void);
extern void hal_cpu_set_pll80(void);
extern void hal_cpu_set_pll160(void);
extern void hal_cpu_set_xtal10(void);
extern void hal_cpu_restore_clock(void);
extern u32  g_s3_base_mhz;
extern u32  g_s3_boost_depth;
extern u32  g_s3_boost_count;

/* Crypto entry points under test */
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern void mc_ed25519_sign(const u8 *prv64, const u8 *pub32,
                            const u8 *msg, u32 len, u8 *sig64);
extern u32  mc_ed25519_verify(const u8 *pub32, const u8 *msg, u32 len, const u8 *sig64);
extern u32  mc_ed25519_key_exchange(const u8 *prv64, const u8 *other_pub32, u8 *shared32);
extern u32  mc_p256_pubkey(const u8 *priv32_be, u8 *pub64_be);
extern u32  mc_p256_ecdh(const u8 *priv32_be, const u8 *peer_pub64_be, u8 *dhkey32_be);

/* Minimal HAL stubs referenced by wdt_clk.S (never hit under sim, needed to link) */
void hal_led_set(u32 on) { (void)on; }
void hal_gpio_write(u32 pin, u32 lvl) { (void)pin; (void)lvl; }
u32  hal_gpio_read(u32 pin) { (void)pin; return 1u; }
u32  hal_usb_host_active(void) { return 0u; }

int test_main(void) {
    /* 1. Boot init -> 40 MHz base, depth=0, boosts=0 */
    hal_cpu_power_init();
    CHECK_EQ(hal_cpu_freq_mhz(), 40u, "boot freq == 40");
    CHECK_EQ(g_s3_base_mhz, 40u, "boot base == 40");
    CHECK_EQ(g_s3_boost_depth, 0u, "boot depth == 0");
    CHECK_EQ(g_s3_boost_count, 0u, "boot count == 0");
    t_pass("s3_boost_init");

    /* 2. Single + nested boost, deferred base change 40 -> 80 while boosted */
    hal_cpu_boost_enter();
    CHECK_EQ(hal_cpu_freq_mhz(), 160u, "boost1 freq == 160");
    CHECK_EQ(g_s3_boost_depth, 1u, "boost1 depth == 1");
    CHECK_EQ(g_s3_boost_count, 1u, "boost1 count == 1");

    hal_cpu_boost_enter();
    CHECK_EQ(hal_cpu_freq_mhz(), 160u, "boost2 freq == 160");
    CHECK_EQ(g_s3_boost_depth, 2u, "boost2 depth == 2");
    CHECK_EQ(g_s3_boost_count, 1u, "nested enter does not increment count");

    /* Base change while boosted updates base_mhz without dropping 160 MHz */
    hal_cpu_set_pll80();
    CHECK_EQ(g_s3_base_mhz, 80u, "deferred base == 80");
    CHECK_EQ(hal_cpu_freq_mhz(), 160u, "still 160 while boosted");

    /* xtal10 is blocked while boosted */
    hal_cpu_set_xtal10();
    CHECK_EQ(hal_cpu_freq_mhz(), 160u, "xtal10 blocked while boosted");

    hal_cpu_boost_exit();
    CHECK_EQ(g_s3_boost_depth, 1u, "exit1 depth == 1");
    CHECK_EQ(hal_cpu_freq_mhz(), 160u, "exit1 still 160");

    hal_cpu_boost_exit();
    CHECK_EQ(g_s3_boost_depth, 0u, "exit2 depth == 0");
    CHECK_EQ(hal_cpu_freq_mhz(), 80u, "exit2 restores deferred 80 MHz");

    /* Underflow guard on extra exit */
    hal_cpu_boost_exit();
    CHECK_EQ(g_s3_boost_depth, 0u, "underflow guard depth == 0");
    CHECK_EQ(hal_cpu_freq_mhz(), 80u, "underflow guard keeps 80 MHz");

    /* Base change 80 -> 160 -> 40 while unboosted (steady 160 MHz Wi-Fi awake mode) */
    hal_cpu_set_pll160();
    CHECK_EQ(hal_cpu_freq_mhz(), 160u, "set_pll160 -> 160 MHz");
    hal_cpu_boost_enter();
    hal_cpu_boost_exit();
    CHECK_EQ(hal_cpu_freq_mhz(), 160u, "boost exit keeps steady 160 MHz base");
    hal_cpu_set_xtal40();
    CHECK_EQ(hal_cpu_freq_mhz(), 40u, "set_xtal40 -> 40 MHz");
    t_pass("s3_boost_nesting_and_defer");

    /* 3. Crypto & OTA hooks: verify boost triggers AND exits cleanly on every path */
    u8 seed1[32], seed2[32], prv1[64], pub1[32], prv2[64], pub2[32];
    u8 sig[64], sh1[32], sh2[32];
    for (u32 i = 0; i < 32u; i++) {
        seed1[i] = (u8)(0x10u + i);
        seed2[i] = (u8)(0x50u + i);
    }

    u32 c0 = g_s3_boost_count;
    mc_ed25519_from_seed(seed1, prv1, pub1);
    mc_ed25519_from_seed(seed2, prv2, pub2);
    CHECK_EQ(g_s3_boost_depth, 0u, "ed25519_from_seed balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 2u, "ed25519_from_seed boosted twice");

    const u8 msg[] = "ommesh-160mhz-boost-test";
    c0 = g_s3_boost_count;
    mc_ed25519_sign(prv1, pub1, msg, (u32)(sizeof(msg) - 1u), sig);
    CHECK_EQ(g_s3_boost_depth, 0u, "ed25519_sign balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 1u, "ed25519_sign boosted");

    c0 = g_s3_boost_count;
    CHECK_EQ(mc_ed25519_verify(pub1, msg, (u32)(sizeof(msg) - 1u), sig), 1u, "ed25519_verify ok");
    CHECK_EQ(g_s3_boost_depth, 0u, "ed25519_verify ok balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 1u, "ed25519_verify ok boosted");

    sig[0] ^= 0x01u;
    c0 = g_s3_boost_count;
    CHECK_EQ(mc_ed25519_verify(pub1, msg, (u32)(sizeof(msg) - 1u), sig), 0u, "ed25519_verify fail");
    CHECK_EQ(g_s3_boost_depth, 0u, "ed25519_verify fail balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 1u, "ed25519_verify fail boosted");

    /* X25519 cache miss boosts; cache hit skips boost */
    c0 = g_s3_boost_count;
    CHECK_EQ(mc_ed25519_key_exchange(prv1, pub2, sh1), 1u, "x25519 miss ok");
    CHECK_EQ(g_s3_boost_depth, 0u, "x25519 miss balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 1u, "x25519 miss boosted");

    c0 = g_s3_boost_count;
    CHECK_EQ(mc_ed25519_key_exchange(prv1, pub2, sh2), 1u, "x25519 cache hit ok");
    CHECK_EQ(g_s3_boost_depth, 0u, "x25519 hit balanced");
    CHECK_EQ(g_s3_boost_count, c0, "x25519 cache hit skips boost");
    CHECK_EQ(memcmp(sh1, sh2, 32u), 0, "x25519 cache matches");
    t_pass("s3_boost_ed25519_x25519");

    /* P-256 keygen + nested ECDH (calls mc_p256_pubkey internally) */
    u8 d1[32], d2[32], p1[64], p2[64], dh[32];
    memset(d1, 0, sizeof(d1)); d1[31] = 7u;
    memset(d2, 0, sizeof(d2)); d2[31] = 11u;
    c0 = g_s3_boost_count;
    CHECK_EQ(mc_p256_pubkey(d1, p1), 1u, "p256_pubkey d1 ok");
    CHECK_EQ(mc_p256_pubkey(d2, p2), 1u, "p256_pubkey d2 ok");
    CHECK_EQ(g_s3_boost_depth, 0u, "p256_pubkey balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 2u, "p256_pubkey boosted twice");

    c0 = g_s3_boost_count;
    CHECK_EQ(mc_p256_ecdh(d1, p2, dh), 1u, "p256_ecdh ok");
    CHECK_EQ(g_s3_boost_depth, 0u, "p256_ecdh nested balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 1u, "p256_ecdh counts as 1 outer boost");

    /* Invalid scalar rejects before boosting */
    u8 zero[32];
    memset(zero, 0, sizeof(zero));
    c0 = g_s3_boost_count;
    CHECK_EQ(mc_p256_pubkey(zero, p1), 0u, "p256_pubkey zero fails");
    CHECK_EQ(g_s3_boost_depth, 0u, "p256_pubkey zero balanced");
    CHECK_EQ(g_s3_boost_count, c0, "p256_pubkey zero skips boost");
    t_pass("s3_boost_p256");

    /* PBKDF2-SHA1 (short iter count in QEMU) + inflate */
    u8 pmk[32];
    c0 = g_s3_boost_count;
    mc_pbkdf2_sha1((const u8 *)"password", 8u, (const u8 *)"salt", 4u, 4u, pmk);
    CHECK_EQ(g_s3_boost_depth, 0u, "pbkdf2 balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 1u, "pbkdf2 boosted");

    /* Stored raw DEFLATE block: "ABC" (bfinal=1, btype=0, len=3, nlen=~3) */
    const u8 raw_def[] = { 0x01u, 0x03u, 0x00u, 0xFCu, 0xFFu, 'A', 'B', 'C' };
    u8 out[16];
    c0 = g_s3_boost_count;
    CHECK_EQ(mc_inflate_raw(raw_def, sizeof(raw_def), out, sizeof(out)), 3, "inflate_raw ok");
    CHECK_EQ(g_s3_boost_depth, 0u, "inflate_raw balanced");
    CHECK_EQ(g_s3_boost_count, c0 + 1u, "inflate_raw boosted");
    t_pass("s3_boost_wifi_ota");

    /* 4. hal_cpu_diag readback */
    u32 diag[4] = { 0u, 0u, 0u, 0u };
    hal_cpu_diag(diag);
    CHECK_EQ(diag[0], 40u, "diag[0] cur == 40");
    CHECK_EQ(diag[1], 40u, "diag[1] base == 40, depth == 0");
    CHECK_EQ(diag[2], g_s3_boost_count, "diag[2] == boost_count");
    CHECK(diag[2] >= 10u, "total boosts >= 10");
    t_pass("s3_boost_diag");

    return 0;
}
