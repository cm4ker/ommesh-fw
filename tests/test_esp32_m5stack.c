/* ============================================================================
 * Live QEMU Verification Suite — M5Stack Core Basic + E22-900M30S (Classic ESP32)
 * Links & executes real:
 *   - boards/m5stack-e22/board.S          (80B McBoardDesc pinout & flags)
 *   - arch/xtensa/hal_esp32/rng_flash.S   (RAM-sim flash, 4MB PT, otadata, 3-boot rollback)
 *   - src/radio/sx1262.c                  (E22 no_dio2_rf_sw flag + FEM TX/RX switching)
 *   - src/proto/mcep_ext.c                (MCEP board ID 11)
 *   - src/core/cli_ext.c                  (`board` CLI -> "m5stack-e22")
 *   - src/ota/fwshare.c                   (mc_fwshare_board_name(11))
 *   - src/proto/ui_remote.c               (ILI9342 -> mode 2 240x135 RGB565)
 * ============================================================================ */
#include "test_harness.h"
#include "mc_board.h"
#include "mc_core.h"
#include "mc_ota.h"
#include "mc_radio.h"
#include "mc_ui.h"

extern u32 g_esp_sim_flash_ptr;
extern u32 g_esp_sim_flash_size;
extern u32 g_esp_run_base;
extern u32 g_esp_run_size;
extern u32 g_esp_tgt_base;
extern u32 g_esp_tgt_size;
extern u32 g_esp_mc_base;
extern u32 g_esp_comp_base;
extern u32 g_esp_comp_size;
extern u32 g_esp_booted_slot;
extern u32 g_esp_ota_reboot_req;
extern const FlashOps        g_esp_flash_ops;
extern const OtaTargetVtable g_esp_ota_vt;

extern u32  hal_esp_ota_init(void);
extern u32  hal_esp_ota_select_slot(u32 slot, u32 state);
extern u32  hal_esp_ota_boot_trial(void);
extern u32  hal_esp_ota_confirm(void);
extern void hal_rng_fill(u8 *dst, u32 len);
extern u32  hal_flash_read(u32 addr, u8 *dst, u32 len);
extern u32  hal_flash_write(u32 addr, const u8 *src, u32 len);
extern u32  hal_flash_erase_sector(u32 addr);
extern u32  mc_mcep_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 cap);
extern u32  mc_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern const char *mc_fwshare_board_name(u8 board);
extern u32  mc_ui_handle_screen_bin(const NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 cap);

/* Minimal stubs for board_init references (not invoked in QEMU) + SX1262 mock SPI */
void _esp32_rtcio_digital_all(void) {}
void hal_gpio_set_input(u32 pin, u32 pu) { (void)pin; (void)pu; }
void hal_serial_init(void) {}
void hal_i2c_init(void) {}
void esp32_ip5306_init(void) {}
void hal_spi_init(void) {}
void hal_radio_fem_init(void) {}
void hal_display_init(void) {}
void hal_delay_ms(u32 ms) { (void)ms; }
void hal_radio_reset(u32 level) { (void)level; }
u32  hal_radio_busy(void) { return 0u; }

static u32 s_fem_last = 0xFFu;
static u32 s_fem_rx_cnt = 0u;
static u32 s_fem_tx_cnt = 0u;
static u32 s_dio2_seen = 0u;
static u8  s_dio2_val = 0xFFu;
static u8  s_chip_mode = 2u;

void hal_radio_fem_mode(u32 mode) {
    s_fem_last = mode;
    if (mode == 1u) s_fem_rx_cnt++;
    if (mode == 2u) s_fem_tx_cnt++;
}

void hal_spi_xfer(const u8 *tx, u8 *rx, u32 len) {
    if (rx) memset(rx, 0, len);
    if (!tx || len == 0u) return;
    u8 op = tx[0];
    if (op == SX1262_CMD_READ_REGISTER && len >= 6u && rx) {
        u16 addr = (u16)(((u16)tx[1] << 8) | tx[2]);
        if (addr == SX1262_REG_SYNC_WORD) {
            rx[4] = 0x14u;
            rx[5] = 0x24u;
        }
    } else if (op == SX1262_CMD_SET_STANDBY) {
        s_chip_mode = 2u;
    } else if (op == SX1262_CMD_SET_RX) {
        s_chip_mode = 5u;
    } else if (op == SX1262_CMD_SET_TX) {
        s_chip_mode = 6u;
    } else if (op == 0xC0u && len >= 2u && rx) {
        rx[1] = (u8)((s_chip_mode << 4) | 0x02u);
    } else if (op == SX1262_CMD_SET_DIO2_RF_SWITCH && len >= 2u) {
        s_dio2_seen++;
        s_dio2_val = tx[1];
    } else if (op == SX1262_CMD_GET_IRQ_STATUS && len >= 4u && rx) {
        rx[1] = (u8)((s_chip_mode << 4) | 0x02u);
        rx[2] = 0x00u;
        rx[3] = 0x01u; /* TX_DONE */
    }
}

/* 128 KiB RAM-backed simulated ESP32 flash for partition + otadata + trial rollback */
static u8 s_sim_flash[0x20000] __attribute__((aligned(4)));

static void put_pt_entry(u8 *pt, u32 idx, u8 type, u8 sub, u32 off, u32 sz, const char *name) {
    u8 *e = pt + idx * 32u;
    memset(e, 0, 32u);
    e[0] = 0xAAu;
    e[1] = 0x50u;
    e[2] = type;
    e[3] = sub;
    mc_wr_le32(e + 4u, off);
    mc_wr_le32(e + 8u, sz);
    for (u32 i = 0; i < 15u && name[i]; i++) e[12u + i] = (u8)name[i];
}

int test_main(void) {
    /* 1. Verify M5Stack E22 80-byte board descriptor */
    const McBoardDesc *bd = mc_board_desc();
    CHECK(bd != 0, "m5stack_desc_present");
    CHECK_EQ(bd->board_id, BOARD_M5STACK_E22, "m5stack_board_id");
    CHECK_EQ(bd->mcep_board_id, MCEP_BOARD_M5STACK_E22, "m5stack_mcep_id");
    CHECK_EQ(bd->radio_chip, RADIO_CHIP_SX1262, "m5stack_radio_chip");
    CHECK_EQ(bd->radio_flags, 0x1Bu, "m5stack_radio_flags");
    CHECK_EQ(bd->default_tx_dbm, 22, "m5stack_default_tx");
    CHECK_EQ(bd->disp_type, DISP_TYPE_ILI9342, "m5stack_disp_type");
    CHECK_EQ(mc_board_is_epd(), 0u, "m5stack_not_epd");
    CHECK_EQ(bd->serial_type, SERIAL_TYPE_UART0, "m5stack_uart0");
    CHECK_EQ(bd->radio_sck, 18u, "m5stack_sck");
    CHECK_EQ(bd->radio_mosi, 23u, "m5stack_mosi");
    CHECK_EQ(bd->radio_miso, 19u, "m5stack_miso");
    CHECK_EQ(bd->radio_nss, 26u, "m5stack_nss");
    CHECK_EQ(bd->radio_rst, 25u, "m5stack_rst");
    CHECK_EQ(bd->radio_dio_irq, 36u, "m5stack_dio1");
    CHECK_EQ(bd->radio_busy, 35u, "m5stack_busy");
    CHECK_EQ(bd->radio_rxen, 2u, "m5stack_rxen");
    CHECK_EQ(bd->fem_ctx, 5u, "m5stack_txen");
    CHECK_EQ(bd->btn_pin, 38u, "m5stack_btnb");
    CHECK_EQ(bd->i2c_sda, 21u, "m5stack_sda");
    CHECK_EQ(bd->i2c_scl, 22u, "m5stack_scl");
    CHECK_EQ(bd->disp_cs, 14u, "m5stack_tft_cs");
    CHECK_EQ(bd->disp_dc, 27u, "m5stack_tft_dc");
    CHECK_EQ(bd->disp_rst, 33u, "m5stack_tft_rst");
    CHECK_EQ(bd->disp_bl, 32u, "m5stack_tft_bl");
    CHECK_EQ(bd->uart_rx, 16u, "m5stack_gps_rx");
    CHECK_EQ(bd->uart_tx, 17u, "m5stack_gps_tx");
    t_pass("m5stack_board_desc");

    /* 2. Verify SX1262 E22 no_dio2_rf_sw flag disables DIO2 switch & toggles FEM */
    RadioParams rp;
    memset(&rp, 0, sizeof(rp));
    rp.freq_hz  = 869050000u;
    rp.bw_hz    = 62500u;
    rp.sf       = 7u;
    rp.cr       = 7u;
    rp.tx_power = 22;
    rp.flags    = bd->radio_flags; /* 0x1B: no_dio2_rf_sw=1 */
    s_dio2_seen = 0u; s_dio2_val = 0xFFu; s_fem_rx_cnt = 0u; s_fem_tx_cnt = 0u;
    CHECK_EQ(sx1262_init(&rp), 0u, "sx1262_init_e22");
    CHECK(s_dio2_seen >= 1u && s_dio2_val == 0u, "sx1262_dio2_off_for_e22");
    CHECK(s_fem_rx_cnt >= 1u && s_fem_last == 1u, "sx1262_fem_rx_after_init");
    u8 pkt[4] = { 1u, 2u, 3u, 4u };
    CHECK_EQ(sx1262_tx(pkt, 4u), 0u, "sx1262_tx_e22");
    CHECK(s_fem_tx_cnt >= 1u && s_fem_last == 1u, "sx1262_fem_tx_then_rx");
    /* Standard board (bit 4 == 0) must still enable DIO2 RF switch */
    rp.flags = 0x03u;
    s_dio2_seen = 0u; s_dio2_val = 0xFFu;
    CHECK_EQ(sx1262_init(&rp), 0u, "sx1262_init_std");
    CHECK(s_dio2_seen >= 1u && s_dio2_val == 1u, "sx1262_dio2_on_for_std");
    t_pass("sx1262_e22_dio2_and_fem");

    /* 3. Verify CLI, MCEP, fwshare, and remote UI surface for board ID 11 */
    NodeState node;
    memset(&node, 0, sizeof(node));
    node.board_id = BOARD_M5STACK_E22;
    node.role     = MC_ADV_TYPE_REPEATER;
    u8 resp[128];
    u32 rlen = mc_cli_ext(&node, (const u8 *)"board", 5u, resp, sizeof(resp));
    CHECK(rlen == 11u && memcmp(resp, "m5stack-e22", 11u) == 0, "cli_board_name");
    const char *fw_nm = mc_fwshare_board_name(MCEP_BOARD_M5STACK_E22);
    CHECK(memcmp(fw_nm, "m5stack-e22", 12u) == 0, "fwshare_board_name");
    u8 mcep_req[2] = { MCEP_OPCODE, MCEP_SUB_INFO };
    u32 mlen = mc_mcep_handle_cmd(&node, mcep_req, 2u, resp, sizeof(resp));
    CHECK(mlen >= 11u && resp[0] == MCEP_OPCODE && resp[1] == MCEP_SUB_INFO && resp[3] == MCEP_BOARD_M5STACK_E22, "mcep_sub_info_board");
    u8 scr_req[3] = { MCEP_OPCODE, MCEP_SUB_SCREEN, 0x00u };
    u32 slen = mc_ui_handle_screen_bin(&node, scr_req, 3u, resp, sizeof(resp));
    CHECK(slen >= 25u && resp[9] == 5u && mc_rd_le16(resp + 10u) == 320u && mc_rd_le16(resp + 12u) == 240u, "ui_remote_ili9342_mode5");
    t_pass("m5stack_cli_mcep_fwshare_ui");

    /* 4. Execute classic ESP32 rng_flash.S in QEMU against RAM-backed flash */
    memset(s_sim_flash, 0xFF, sizeof(s_sim_flash));
    g_esp_sim_flash_ptr  = (u32)(uintptr_t)s_sim_flash;
    g_esp_sim_flash_size = sizeof(s_sim_flash);

    /* Write compact partition table at 0x8000 fitting inside 128 KiB sim flash */
    u8 *pt = s_sim_flash + 0x8000u;
    put_pt_entry(pt, 0u, 1u, 0x00u, 0x00E000u, 0x002000u, "otadata");
    put_pt_entry(pt, 1u, 0u, 0x10u, 0x010000u, 0x004000u, "ota_0");
    put_pt_entry(pt, 2u, 0u, 0x11u, 0x014000u, 0x004000u, "ota_1");
    put_pt_entry(pt, 3u, 1u, 0x06u, 0x010000u, 0x00C000u, "meshcore"); /* trial @ +0x8000 -> 0x18000 */
    put_pt_entry(pt, 4u, 1u, 0x06u, 0x01C000u, 0x004000u, "companion");

    CHECK_EQ(g_esp_ota_vt.chip_id, (u32)OTA_ESP_CHIP_ESP32, "esp32_ota_chip_id");
    CHECK_EQ(hal_esp_ota_init(), 0u, "esp32_ota_init_slot0");
    CHECK_EQ(g_esp_run_base, 0x010000u, "esp32_run_base");
    CHECK_EQ(g_esp_tgt_base, 0x014000u, "esp32_tgt_base");
    CHECK_EQ(g_esp_comp_base, 0x01C000u, "esp32_comp_base");

    /* RNG produces non-zero entropy */
    u8 rnd[16];
    memset(rnd, 0, sizeof(rnd));
    hal_rng_fill(rnd, sizeof(rnd));
    u32 acc = 0u;
    for (u32 i = 0u; i < sizeof(rnd); i++) acc |= rnd[i];
    CHECK(acc != 0u, "esp32_rng_nonzero");

    /* Stage OTA write/read/activate -> switches otadata to slot 1 */
    u8 pat[8] = { 0xE9u, 0x05u, 0x02u, 0x20u, 0x14u, 0x05u, 0x08u, 0x40u };
    u8 rd[8];
    CHECK_EQ(g_esp_ota_vt.erase(0, 0u, 4096u), 1u, "esp32_vt_erase");
    CHECK_EQ(g_esp_ota_vt.write(0, 0u, pat, 8u), 1u, "esp32_vt_write");
    CHECK_EQ(g_esp_ota_vt.read(0, 0u, rd, 8u), 1u, "esp32_vt_read");
    CHECK(memcmp(pat, rd, 8u) == 0, "esp32_vt_roundtrip");
    CHECK_EQ(g_esp_ota_vt.activate_with(0, 4096u, 0u), OTA_ERR_OK, "esp32_vt_activate");
    CHECK_EQ(g_esp_ota_reboot_req, 1u, "esp32_reboot_req");

    /* Simulated reboot into slot 1 -> trial boot 1 -> confirm */
    CHECK_EQ(hal_esp_ota_init(), 1u, "esp32_ota_init_slot1");
    CHECK_EQ(hal_esp_ota_boot_trial(), 1u, "esp32_trial_boot1");
    CHECK_EQ(hal_esp_ota_confirm(), 1u, "esp32_trial_confirm");
    CHECK_EQ(hal_esp_ota_boot_trial(), 0u, "esp32_confirmed_normal");
    t_pass("esp32_rng_flash_and_ota_trial");

    return 0;
}
