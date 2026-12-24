/* Companion time persistence through the real command, 1 Hz tick and boot loader. */
#include "test_harness.h"
#include "../src/include/mc_comp.h"
#include "../src/app/app_runtime.h"

#define BASE 0x9C000u
#define CLOCK_A (BASE + 0x6000u)
#define CLOCK_B (BASE + 0x7000u)
#define NOW 1780000000u

static ALIGN4 u8 nor[0x42000], scratch[4096];
static u32 base = BASE, size = 0x38000u, sim, ota, connected, rx;
static u32 writes, erases, reads, bytes_written, fail_read, torn, fail_commit, fail_erase;
OtaSession g_ota_sess;
NodeState g_node_state;
u8 g_batt_low_streak, g_low_batt_sleep_req;

static u8 *ptr(u32 a, u32 n) {
    CHECK(a >= 0x92000u && a + n <= BASE + 0x38000u, "flash bounds");
    return nor + (a - 0x92000u);
}
static i32 rd(void *ctx, u32 a, u8 *p, u32 n) {
    (void)ctx;
    reads++;
    if (a == fail_read) return MC_FL_ERR;
    memcpy(p, ptr(a,n), n);
    return MC_FL_OK;
}
static i32 wr(void *ctx, u32 a, const u8 *p, u32 n) {
    (void)ctx;
    writes++;
    if (fail_commit && n == 4u && (a == CLOCK_A || a == CLOCK_B)) return MC_FL_ERR;
    if (torn && n == 8u) n = 4u; /* report success after only one word */
    bytes_written += n;
    u8 *dst = ptr(a,n);
    for (u32 i = 0; i < n; i++) dst[i] &= p[i];
    return MC_FL_OK;
}
static i32 er(void *ctx, u32 a, u32 n) {
    (void)ctx;
    erases++;
    if (fail_erase) return MC_FL_ERR;
    memset(ptr(a,n), 0xff, n);
    return MC_FL_OK;
}
static const FlashOps flash = { rd, wr, er, 0 };
const AppPlatEnv g_app_plat = {
    .flash_ops = &flash, .scratch_4k = scratch, .sim_ptr = &sim,
    .ota_pend_ptr = &ota, .comp_base_ptr = &base, .comp_size_ptr = &size,
    .ble_blocks_flash = 1u
};

u32 g_app_ble_active;
void hal_ble_poll(u32 ms) { (void)ms; }
/* Linking the command dispatcher also pulls in reset/restart callbacks.
 * A background clock checkpoint must never interrupt the active BLE link. */
#if defined(ARCH_XTENSA)
void hal_ble_stop(void) { CHECK(0, "clock stopped BLE"); }
void app_plat_ble_pre_start(void) { CHECK(0, "clock restarted BLE"); }
u32 hal_ble_start(const u8 *name, u32 pin, const u8 *data, u32 len, u32 ota_mode) {
    (void)name; (void)pin; (void)data; (void)len; (void)ota_mode;
    CHECK(0, "clock started BLE");
    return 0u;
}
void app_rt_strlcpy(u8 *dst, const char *src, u32 cap) {
    (void)dst; (void)src; (void)cap;
    CHECK(0, "unexpected UI operation");
}
void app_rt_serial_log_cb(const u8 *buf, u32 len) { (void)buf; (void)len; }
#endif
void hal_wdt_feed(void) {}
u32 hal_ble_is_connected(void) { return connected; }
u32 mc_radio_is_receiving(u32 ms) { (void)ms; return rx; }
void app_rt_gps_1hz_tick(u32 ms) { (void)ms; }
void app_rt_refresh_ui(u32 ms) { (void)ms; }

#if !MC_HAS_WIFI
static u32 s_ble_ota_calls, s_ble_ota_no_pin, s_ble_ota_ms, s_ble_ota_on_screen;
u32 app_start_ble_ota(u32 no_pin, u32 now_ms) {
    s_ble_ota_calls++;
    s_ble_ota_no_pin = no_pin;
    s_ble_ota_ms     = now_ms;
    return s_ble_ota_on_screen;
}
#endif

static void boot(void) {
    memset(&g_node_state, 0, sizeof(g_node_state));
    g_node_state.board_id = BOARD_T096;
    g_node_state.rtc_sec = app_plat_default_rtc_sec();
    mc_timesync_note_set(&g_node_state, TIME_CLOCK_UNKNOWN);
#if defined(ARCH_ARM)
    u32 lna = 0;
    CHECK(mc_companion_load_mcrs_flash(&g_node_state, &flash, scratch, &lna), "ARM boot");
#else
    CHECK(mc_companion_load_mcrs_flash(&g_node_state, &flash, base, size, scratch), "ESP boot");
#endif
    writes = erases = reads = bytes_written = 0u;
}

static void set_time(u32 utc) {
    u8 in[8] = { '<', 5u, 0u, CMD_SET_DEVICE_TIME }, out[260];
    wr_le32(in + 4, utc);
    CHECK(mc_companion_handle_frame(&g_node_state, in, sizeof(in), out, sizeof(out)) == 4u &&
          out[3] == RESP_CODE_OK, "phone time");
    CHECK_EQ(mc_timesync_get_clock_state(), TIME_CLOCK_APPROX, "phone clock state");
}

static void tick(u32 ms, u32 utc) {
    g_node_state.rtc_sec = utc;
    role_tick_1hz(ms);
}

int test_main(void) {
    u8 id[96] = {1u}, old[4];
    memset(nor, 0xff, sizeof(nor));
    wr_le32(old, NOW - 5u * 86400u);
    CHECK(mc_storage_save_pair_safe(&flash, BASE, BASE + 4096u, id, sizeof(id)), "identity");
    CHECK(mc_storage_save_pair_safe(&flash, CLOCK_A, CLOCK_B, old, sizeof(old)), "old clock");
    boot();
    CHECK_EQ(g_node_state.rtc_sec, NOW - 5u * 86400u + 1u, "legacy clock");
    set_time(NOW);
    role_tick_1hz(1000u);
    CHECK_EQ(erases, 1u, "rotate legacy slot once");
    CHECK_EQ(rd_le32(ptr(CLOCK_B + 20u, 4u)), ~2u, "generation complement");
    boot();
    CHECK_EQ(g_node_state.rtc_sec, NOW + 1u, "restored fresh time after power loss");
    t_pass("companion clock checkpoint after phone sync");
    CHECK_EQ(mc_timesync_get_clock_state(), TIME_CLOCK_UNKNOWN, "no invented trust");
    for (u32 i = 0; i < 32u; ++i) {
        set_time(NOW + 1u + i);
        role_tick_1hz(1000u);
        CHECK_EQ(reads + writes + erases, 0u, "no flash churn after a short reboot");
        boot();
        CHECK_EQ(g_node_state.rtc_sec, NOW + 1u, "repeated boot keeps checkpoint");
    }
    t_pass("frequent power cycling with repeated phone time updates");
    tick(1000u, NOW + 7200u);
    CHECK_EQ(reads + writes + erases, 0u, "no checkpoint from unsynced RTC");
    boot();
    set_time(NOW + 2u);
    for (u32 s = 2u; s < 900u; ++s) tick(s * 1000u, NOW + s);
    CHECK_EQ(reads + writes + erases, 0u, "no flash polling during interval");
    rx = 1u;
    tick(900000u, NOW + 900u);
    rx = 0u;
    g_comp_txq.count = 1u;
    role_tick_1hz(901000u);
    g_comp_txq.count = 0u;
    ota = 1u;
    role_tick_1hz(902000u);
    ota = 0u;
    g_ota_sess.state = 1u;
    role_tick_1hz(903000u);
    g_ota_sess.state = 0u;
    g_cli_prefs.erase_req = 1u;
    role_tick_1hz(904000u);
    g_cli_prefs.erase_req = 0u;
    g_batt_low_streak = 1u;
    role_tick_1hz(905000u);
    g_batt_low_streak = 0u;
    g_low_batt_sleep_req = 1u;
    role_tick_1hz(906000u);
    g_low_batt_sleep_req = 0u;
#if MC_HAS_WIFI
    connected = 1u;
    role_tick_1hz(906000u);
    connected = 0u;
    size = 0x7000u;
    role_tick_1hz(907000u);
    size = 0x38000u;
#else
    g_comp_mcrs_lent = 1u;
    role_tick_1hz(906000u);
    g_comp_mcrs_lent = 0u;
    g_comp_mcrs_size = 0x7000u;
    role_tick_1hz(907000u);
    g_comp_mcrs_size = size;
#endif
    CHECK_EQ(reads + writes + erases, 0u, "defer without touching flash");
    role_tick_1hz(908000u);
    CHECK_EQ(bytes_written, 8u, "append after safe window");
    CHECK_EQ(erases, 0u, "no sector erase");
    boot();
    CHECK_EQ(g_node_state.rtc_sec, NOW + 901u, "resume from latest journal entry");
    t_pass("unknown time, storage and radio gates, one small append");

    mc_timesync_note_set(&g_node_state, TIME_CLOCK_TRUSTED);
    fail_read = CLOCK_A;
    tick(0xfffff000u, NOW + 1800u);
    CHECK_EQ(writes + erases, 0u, "unreadable peer blocks writes");
    fail_read = 0u;
    u32 before = reads;
    role_tick_1hz(0xfffff000u + 59999u);
    CHECK_EQ(reads, before, "retry backoff across uptime wrap");
    torn = 1u;
    role_tick_1hz(0xfffff000u + 60000u);
    torn = 0u;
    CHECK_EQ(writes, 1u, "attempt torn append");
    CHECK_EQ(mc_storage_load_clock(&flash, CLOCK_A, scratch), NOW + 900u, "ignore half record");
    role_tick_1hz(0xfffff000u + 120000u);
    CHECK_EQ(writes, 2u, "retry after short write");
    CHECK_EQ(rd_le32(ptr(CLOCK_B + 40u, 4u)), NOW + 1800u, "skip torn slot");
    boot();
    CHECK_EQ(g_node_state.rtc_sec, NOW + 1801u, "intact record after torn append");
    t_pass("I/O retry, wraparound and torn record recovery");

    /* 509 appends per sector. Count real NOR calls across a full cycle. */
    memset(ptr(CLOCK_A, 8192u), 0xff, 8192u);
    boot();
    set_time(NOW);
    role_tick_1hz(0u);
    CHECK_EQ(erases, 1u, "one fresh checkpoint");
    writes = erases = bytes_written = 0u;
    for (u32 s = 1u; s <= 86400u; ++s) tick(s * 1000u, NOW + s);
    CHECK_EQ(writes, 96u, "24 hours at 1 Hz");
    CHECK_EQ(bytes_written, 768u, "24 hours programmed bytes");
    CHECK_EQ(erases, 0u, "no erase on first day after initialization");
    for (u32 i = 97u; i <= 509u; ++i) tick(i * 900000u, NOW + i * 900u);
    CHECK_EQ(writes, 509u, "use last slot");
    CHECK_EQ(erases, 0u, "no early rotation");
    t_pass("96 eight-byte writes per day and 509 appends per sector");

    const u32 full = NOW + 509u * 900u;
    fail_erase = 1u;
    tick(510u * 900000u, full + 900u);
    fail_erase = 0u;
    CHECK_EQ(mc_storage_load_clock(&flash, CLOCK_A, scratch), full, "failed erase preserves prior time");
    fail_commit = 1u;
    role_tick_1hz(510u * 900000u + 60000u);
    fail_commit = 0u;
    boot();
    CHECK_EQ(g_node_state.rtc_sec, full + 1u, "power loss before magic commit");
    set_time(full + 900u);
    role_tick_1hz(1000u);
    CHECK_EQ(erases, 1u, "rotate into other sector");
    boot();
    CHECK_EQ(g_node_state.rtc_sec, full + 901u, "new generation");
    ptr(CLOCK_B + 12u, 1u)[0] ^= 1u; /* corrupt higher-sequence CRC */
    wr_le32(ptr(CLOCK_B + 24u, 4u), full + 1800u);
    wr_le32(ptr(CLOCK_B + 28u, 4u), ~(full + 1800u));
    boot();
    CHECK_EQ(g_node_state.rtc_sec, full + 1u, "discard tail of invalid generation");
    t_pass("power loss during rotation and CRC-valid slot selection");

    /* A fresh trusted correction can repair an excessively fast saved clock. */
    mc_timesync_note_set(&g_node_state, TIME_CLOCK_TRUSTED);
    tick(1000u, NOW);
    CHECK_EQ(mc_storage_load_clock(&flash, CLOCK_A, scratch), NOW, "trusted correction");
    u32 w = writes;
    tick(2000u, NOW + 3600u);
    CHECK_EQ(writes, w, "time jumps cannot trigger immediate repeated writes");
    boot();
    CHECK_EQ(g_node_state.rtc_sec, NOW + 1u, "trusted correction survives reboot");
    t_pass("bound corrections using monotonic time");

#if !MC_HAS_WIFI
    {
        extern u32 mc_repeater_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap);
        NodeState rn;
        Packet adv;
        u8 resp[64];
        memset(&rn, 0, sizeof(rn));
        rn.role = MC_ADV_TYPE_REPEATER;
        memcpy(rn.node_name, "NoWiFi", 7u);
        rn.rtc_sec = NOW;

        u32 rl = mc_repeater_cli(&rn, (const u8 *)"set time.serve on", 17u, resp, sizeof(resp));
        CHECK_EQ(rl, 21u, "no-wifi set time.serve on len");
        CHECK_MEM(resp, "Error: Wi-Fi required", 21u, "no-wifi set time.serve on err");

        rl = mc_repeater_cli(&rn, (const u8 *)"get time.serve", 14u, resp, sizeof(resp));
        CHECK_EQ(rl, 16u, "no-wifi get time.serve len");
        CHECK_MEM(resp, "> off (no Wi-Fi)", 16u, "no-wifi get time.serve text");

        rl = mc_repeater_cli(&rn, (const u8 *)"set time.serve off", 18u, resp, sizeof(resp));
        CHECK_EQ(rl, 21u, "no-wifi set time.serve off len");
        CHECK_MEM(resp, "OK - time gateway off", 21u, "no-wifi set time.serve off ok");

        rl = mc_repeater_cli(&rn, (const u8 *)"time beacon", 11u, resp, sizeof(resp));
        CHECK_EQ(rl, 21u, "no-wifi time beacon err len");
        CHECK_MEM(resp, "Error: Wi-Fi required", 21u, "no-wifi time beacon err");

        memset(&adv, 0, sizeof(adv));
        CHECK_EQ(mc_advert_build_packet(&rn, &adv), 1u, "no-wifi advert built");
        CHECK_EQ((u32)(adv.payload[100] & MC_ADV_FEAT1_MASK), 0u, "no-wifi advert omits FEAT1_TIME_SERVER");
        t_pass("non-Wi-Fi TimeServe CLI guard and no FEAT1_TIME_SERVER advert");

        /* Non-Wi-Fi repeater BLE default is OFF; bare `start ota` opens 15m BLE OTA,
         * while explicit `start ota wifi` / `fw wifi` still report no Wi-Fi. */
        memset(nor, 0xFF, sizeof(nor));
        g_rptr_ble_en = 1u;
        (void)mc_repeater_load_mcrs_flash(&rn, &flash, BASE, scratch);
        CHECK_EQ(g_rptr_ble_en, 0u, "no-wifi repeater default ble_enabled == 0");

        rl = mc_repeater_cli(&rn, (const u8 *)"get ble.enabled", 15u, resp, sizeof(resp));
        CHECK_EQ(rl, 5u, "no-wifi get ble.enabled default len");
        CHECK_MEM(resp, "> off", 5u, "no-wifi get ble.enabled default off");

        s_ble_ota_calls = 0u; s_ble_ota_no_pin = 1u; s_ble_ota_ms = 0u;
        rn.uptime_ms = 43210u;
        rl = mc_repeater_cli(&rn, (const u8 *)"start ota", 9u, resp, sizeof(resp));
        CHECK_EQ(s_ble_ota_calls, 1u, "no-wifi start ota triggers BLE OTA");
        CHECK_EQ(s_ble_ota_no_pin, 0u, "no-wifi start ota requires a PIN");
        CHECK_EQ(s_ble_ota_ms, 43210u, "no-wifi start ota passes uptime_ms");
        CHECK_EQ(rl, 42u, "no-wifi start ota reply len");
        CHECK_MEM(resp, "OK - BLE OTA open 15m: 'NoWiFi' PIN 123456", 42u, "no-wifi start ota reply");
        s_ble_ota_on_screen = 1u;
        rl = mc_repeater_cli(&rn, (const u8 *)"start ota", 9u, resp, sizeof(resp));
        CHECK_MEM(resp, "OK - BLE OTA open 15m: 'NoWiFi' PIN on screen", rl, "no-wifi start ota random PIN reply");
        s_ble_ota_on_screen = 0u; s_ble_ota_calls = 1u;

        rl = mc_repeater_cli(&rn, (const u8 *)"start ota wifi", 14u, resp, sizeof(resp));
        CHECK_EQ(s_ble_ota_calls, 1u, "no-wifi start ota wifi does not start BLE");
        CHECK_MEM(resp, "Error: no Wi-Fi on this board", 29u, "no-wifi start ota wifi err");

        rl = mc_repeater_cli(&rn, (const u8 *)"fw wifi", 7u, resp, sizeof(resp));
        CHECK_EQ(s_ble_ota_calls, 1u, "no-wifi fw wifi does not start BLE");
        CHECK_MEM(resp, "Error: no Wi-Fi on this board", 29u, "no-wifi fw wifi err");

        rl = mc_repeater_cli(&rn, (const u8 *)"set ble.enabled on", 18u, resp, sizeof(resp));
        CHECK_MEM(resp, "OK - ble enabled", 16u, "no-wifi set ble.enabled on");
        CHECK_EQ(g_rptr_ble_en, 1u, "no-wifi ble_enabled set to 1");
        CHECK_EQ(g_cli_prefs.ble_apply_req, 1u, "no-wifi ble_apply_req start");
        CHECK_EQ(mc_repeater_save_prefs(&rn, &flash, BASE, scratch), 1u, "save ble_enabled=1");
        g_rptr_ble_en = 0u;
        (void)mc_repeater_load_mcrs_flash(&rn, &flash, BASE, scratch);
        CHECK_EQ(g_rptr_ble_en, 1u, "reload persisted ble_enabled=1");

        rl = mc_repeater_cli(&rn, (const u8 *)"set ble.enabled off", 19u, resp, sizeof(resp));
        CHECK_MEM(resp, "OK - ble disabled", 17u, "no-wifi set ble.enabled off");
        CHECK_EQ(g_rptr_ble_en, 0u, "no-wifi ble_enabled set to 0");
        CHECK_EQ(g_cli_prefs.ble_apply_req, 2u, "no-wifi ble_apply_req stop");
        CHECK_EQ(mc_repeater_save_prefs(&rn, &flash, BASE, scratch), 1u, "save ble_enabled=0");
        g_rptr_ble_en = 1u;
        (void)mc_repeater_load_mcrs_flash(&rn, &flash, BASE, scratch);
        CHECK_EQ(g_rptr_ble_en, 0u, "reload persisted ble_enabled=0");
        t_pass("non-Wi-Fi repeater BLE default off, persistence, and bare start ota BLE OTA");
    }
#endif
    return 0;
}
