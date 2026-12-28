#ifndef MC_ALERTS_H
#define MC_ALERTS_H
#include "mc_core.h"
#include "mc_board.h"

/* Companion sound & light alerts across all 10 boards (ARM, Xtensa, RV32).
 * Omitted completely from repeaters and generic unit builds without ROLE_COMPANION.
 * All board pin numbers, output bitmasks, and wire board IDs come from g_board_desc
 * (mc_board.h); only compile-time pruning guards remain for Heltec Paper & MeshPocket. */
#if defined(ROLE_COMPANION)
#define MC_ALERT_FEATURE        1
#if !defined(TARGET_BOARD_MESH_POCKET) && !defined(TARGET_BOARD_HELTEC_PAPER) && !defined(TARGET_BOARD_M5STACK_E22)
#define MC_ALERT_EXT_LED        1
#endif
#if defined(TARGET_BOARD_HELTEC_PAPER) || defined(TARGET_BOARD_M5STACK_E22)
#define MC_ALERT_HAS_PIEZO      0
#else
#define MC_ALERT_HAS_PIEZO      1
#endif
#endif /* ROLE_COMPANION */

#ifdef MC_ALERT_FEATURE
#define MC_ALERT_CFG_LEN 7u
static inline u8 mc_alert_wire_board(void) {
    const McBoardDesc *bd = mc_board_desc();
    return bd ? bd->mcep_board_id : 0u;
}
static inline u8 mc_alert_outputs(void) {
    const McBoardDesc *bd = mc_board_desc();
    return bd ? bd->alert_outputs : (MC_ALERT_HAS_PIEZO ? 7u : 1u);
}
static inline u8 mc_alert_piezo_a_pin(void) {
    const McBoardDesc *bd = mc_board_desc();
    return bd ? bd->piezo_a_pin : (u8)BDESC_PIN_NONE;
}
static inline u8 mc_alert_piezo_b_pin(void) {
    const McBoardDesc *bd = mc_board_desc();
    return bd ? bd->piezo_b_pin : (u8)BDESC_PIN_NONE;
}
static inline u8 mc_alert_ext_led_pin(void) {
    const McBoardDesc *bd = mc_board_desc();
    return bd ? bd->ext_led_pin : (u8)BDESC_PIN_NONE;
}
#if defined(ARCH_ARM)
#define MC_ALERT_HW_SEQ 1 /* nRF52840 PWM1/PWM2 EasyDMA autonomous sequencer */
#else
#define MC_ALERT_HW_SEQ 0 /* ESP32-S3 / ESP32-C6 LEDC hardware PWM + tick sequencer */
#endif
#ifdef MC_ALERT_EXT_LED
#define MC_ALERT_MAX_LAYOUT 2u
void mc_alert_store_load_v2(const char *hex);
u32 mc_alert_board_light_allowed(void);
void mc_alert_board_ext_led(u8 on);
u32 mc_alert_board_ext_stopped(void);
#else
#define MC_ALERT_MAX_LAYOUT 1u
#endif
void mc_alert_board_tiny_start(u8 mode);
void mc_alert_board_freq(u8 mode, u32 freq_hz);
u32 mc_alert_board_now(void);
void mc_alert_rx_dwell(u32 budget_ms, void (*delay_ms)(u32));
extern u8 mc_alert_config[MC_ALERT_CFG_LEN];
void mc_alert_store_native(u8 yes);
u32 mc_alert_store_is_pending(void);
u32 mc_alert_store_take_pending(void);
void mc_alert_store_poll(NodeState *node, const FlashOps *fl, u32 base, u8 *scratch);
void mc_alert_store_load(const char *hex);
u32 mc_alert_store_enabled(void);
void mc_alert_store_committed(void);
u32 mc_alert_cli_cmd(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap);
void mc_alert_dm(const NodeState *node);
u32 mc_alert_for_peer(const NodeState *node, const u8 *key);
u32 mc_alert_group(const NodeState *node, const u8 *body, u32 len, u32 channel);
void mc_alert_clear_focus(void);
#define MC_ALERT_REPEAT_MAX_MINUTES 1440u
extern u16 mc_alert_repeat_minutes;
void mc_alert_load_repeat(const char *hex);
void mc_alert_repeat_tick(const NodeState *node, u32 connected);
void mc_alert_queue_mark_latest(void);
u32 mc_alert_queue_waiting(void);
extern u8 g_comp_ble_sync_pending; /* cleared by BLE glue on disconnect */
void mc_alert_ble_sync_request(u32 now, u32 (*send)(const u8 *, u32));
u32 mc_alert_ble_sync_poll(u32 now, u32 (*send)(const u8 *, u32));
u32 mc_alert_focus_command(const NodeState *node, const u8 *in, u32 len, u8 *out, u32 cap);
void mc_alert_silence(void);
void mc_alert_tick(u32 now);
u32 mc_alert_wait(u32 now);  /* zero: inactive; otherwise next edge, milliseconds */
void mc_alert_set_tx_led(u32 on);
void mc_alert_board_led(u32 on);
void mc_alert_board_tone(u8 mode, u32 duration_ms);
#endif
#endif
