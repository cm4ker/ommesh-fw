/* ============================================================================
 * MeshCore Shared Freestanding C — Role-Split Russian UI Engine & Screens
 * Replaces arch/{arm,rv32,xtensa}/proto/ui_engine.S, ui/{ui_state,ui_render}.inc
 * and ui/screens/scr_*.inc
 * ============================================================================ */

#include "mc_ui.h"
extern u32 g_app_ble_active __attribute__((weak));
extern u32 g_rptr_ble_en    __attribute__((weak));

static u32 ui_ble_icon_visible(void) {
    const u32 *act = (const u32 *)mc_weak_ptr((void *)&g_app_ble_active);
    if (act) return (*act != 0u) ? 1u : 0u;
    const u32 *en = (const u32 *)mc_weak_ptr((void *)&g_rptr_ble_en);
    if (en) return (*en != 0u) ? 1u : 0u;
    return 1u;
}
#if defined(ARCH_ARM) && defined(ROLE_COMPANION) && defined(TARGET_BOARD_T096)
#define MC_COMP_T096_BADGE 1
extern u32 mc_companion_ui_pending_messages(void);
extern void mc_companion_ui_mark_seen(void);
#endif

/* Compile only the non-OLED display layouts needed by the target board; OLED (mode 0)
 * stays enabled everywhere for fast remote screen capture (`screen_grab.py`) and
 * T096/T114 TFT dirty-frame hashing. QEMU / unit-test builds (no TARGET_BOARD_*)
 * keep all 3 layouts compiled. */
#define UI_HAS_OLED 1
#if defined(TARGET_BOARD_PROMICRO) || defined(TARGET_BOARD_HELTEC_V3) || \
    defined(TARGET_BOARD_HELTEC_V4) || defined(TARGET_BOARD_T3S3) || \
    defined(TARGET_BOARD_XIAO_C6)
#  define UI_HAS_TFT160    0
#  define UI_HAS_LARGE     0
#  define UI_HAS_COLOR_TFT 0
#elif defined(TARGET_BOARD_T096)
#  define UI_HAS_TFT160    1
#  define UI_HAS_LARGE     0
#  define UI_HAS_COLOR_TFT 1
#elif defined(TARGET_BOARD_T114)
#  define UI_HAS_TFT160    0
#  define UI_HAS_LARGE     1
#  define UI_HAS_COLOR_TFT 1
#elif defined(TARGET_BOARD_T_ECHO) || defined(TARGET_BOARD_MESH_POCKET) || \
      defined(TARGET_BOARD_HELTEC_PAPER)
#  define UI_HAS_TFT160    0
#  define UI_HAS_LARGE     1
#  define UI_HAS_COLOR_TFT 0
#else
#  define UI_HAS_TFT160    1
#  define UI_HAS_LARGE     1
#  define UI_HAS_COLOR_TFT 1
#endif

/* ============================================================================
 * 1. Per-ISA UiState / UiBtnState Accessors & Button/Intent State Machine
 * ============================================================================ */

static void *g_ui_last_st;
static const NodeState *g_ui_last_node;
static u32 g_ui_last_ms;
static u32 g_ui_ota_err_since_ms;
static u32 g_ui_msg_idx;
static u32 g_ui_msg_last_cnt;
static u32 g_ui_msg_scroll_off;
static u32 g_ui_msg_next_off;
static u8  s_ui_render_ro;

static inline u32 ui_arm_deadline(u32 now_ms, u32 timeout) {
    u32 dl = now_ms + timeout;
    return (dl == 0u) ? 1u : dl;
}
static inline u32 ui_auto_expired(u32 now_ms, u32 lit_until) {
    return (lit_until == 0u || (i32)(now_ms - lit_until) >= 0) ? 1u : 0u;
}
static inline u32 ui_manual_expired(u32 now_ms, u32 lit_until) {
    return (lit_until != 0u && (i32)(now_ms - lit_until) >= 0) ? 1u : 0u;
}
#if defined(ARCH_RV32)
static u32 g_rv_last_press_ms;
#endif
#if !defined(ROLE_REPEATER)
__attribute__((weak)) u32 g_ui_msg_seen;
#endif
i16 g_ui_noise_dbm;
i16 g_ui_last_rssi;
__attribute__((weak)) extern void app_ui_mark_dirty(void);

#if defined(ARCH_ARM)
typedef struct {
    u32 down_at;
    u32 last_up;
    u8  is_down;
    u8  long_sent;
    u8  clicks;
    u8  _pad;
} UiBtnStateArm;

typedef struct {
    u8  mode;
    u8  page_idx;
    u8  waking;
    u8  unread;
    u32 timeout_ms;
    u32 lit_until;
    u32 last_press;
    u8  manual_off;
    u8  alert_code;
    u16 _pad;
    u32 alert_until;
} UiStateArm;

static inline u8  ui_get_mode(const void *u) { return ((const UiStateArm *)u)->mode; }
static inline u8  ui_get_page(const void *u) { return ((const UiStateArm *)u)->page_idx; }
static inline void ui_set_page(void *u, u8 p) { ((UiStateArm *)u)->page_idx = p; }
static inline u8  ui_get_waking(const void *u) { return ((const UiStateArm *)u)->waking; }
static inline void ui_set_waking(void *u, u8 v) { ((UiStateArm *)u)->waking = v; }
static inline u8  ui_get_unread(const void *u) { return ((const UiStateArm *)u)->unread; }
#if !defined(ROLE_REPEATER)
static inline void ui_set_unread(void *u, u8 v) { ((UiStateArm *)u)->unread = v; }
#endif
static inline u32 ui_get_timeout(const void *u) { u32 t = ((const UiStateArm *)u)->timeout_ms; return t ? t : UI_DEFAULT_TIMEOUT_MS; }
static inline u32 ui_get_lit(const void *u) { return ((const UiStateArm *)u)->lit_until; }
static inline void ui_set_lit(void *u, u32 v) { ((UiStateArm *)u)->lit_until = v; }
static inline u32 ui_get_last_press(const void *u) { return ((const UiStateArm *)u)->last_press; }
static inline void ui_set_last_press(void *u, u32 v) { ((UiStateArm *)u)->last_press = v; }
static inline u8  ui_get_manoff(const void *u) { return ((const UiStateArm *)u)->manual_off; }
static inline void ui_set_manoff(void *u, u8 v) { ((UiStateArm *)u)->manual_off = v; }
static inline u8  ui_get_alert(const void *u) { return ((const UiStateArm *)u)->alert_code; }

u32 mc_ui_btn_event(void *b_ptr, u32 down, u32 now_ms) {
    UiBtnStateArm *b = (UiBtnStateArm *)b_ptr;
    if (!b) return UI_INTENT_NONE;
    if (down) {
        if (!b->is_down) {
            b->is_down = 1;
            b->down_at = now_ms;
            return UI_INTENT_NONE;
        }
        if (!b->long_sent && (now_ms - b->down_at) >= UI_LONG_PRESS_MS) {
            b->long_sent = 1;
            b->clicks = 0;
            return UI_INTENT_ACT;
        }
        return UI_INTENT_NONE;
    }
    if (b->is_down) {
        b->is_down = 0;
        if (b->long_sent) {
            b->long_sent = 0;
            return UI_INTENT_NONE;
        }
        b->clicks++;
        b->last_up = now_ms;
        if (b->clicks >= 2u) {
            b->clicks = 0;
            return UI_INTENT_BACK;
        }
        return UI_INTENT_NONE;
    }
    if (b->clicks == 1u && (now_ms - b->last_up) > UI_MULTI_CLICK_MS) {
        b->clicks = 0;
        return UI_INTENT_NEXT;
    }
    return UI_INTENT_NONE;
}

#elif defined(ARCH_RV32)
typedef struct {
    u32 down_at;
    u32 last_up;
    u32 lit_until;
    u32 timeout_ms;
    u8  is_down;
    u8  long_sent;
    u8  clicks;
    u8  waking;
    u8  screen_mode;
    u8  page_idx;
    u8  page_count;
    u8  role;
    u32 last_now;
    u8  alert_code;
    u8  unread;
    u8  manual_off;
    u8  _pad;
} UiStateRv32;

static inline u8  ui_get_mode(const void *u) { return ((const UiStateRv32 *)u)->screen_mode; }
static inline u8  ui_get_page(const void *u) { return ((const UiStateRv32 *)u)->page_idx; }
static inline void ui_set_page(void *u, u8 p) { ((UiStateRv32 *)u)->page_idx = p; }
static inline u8  ui_get_waking(const void *u) { return ((const UiStateRv32 *)u)->waking; }
static inline void ui_set_waking(void *u, u8 v) { ((UiStateRv32 *)u)->waking = v; }
static inline u8  ui_get_unread(const void *u) { return ((const UiStateRv32 *)u)->unread; }
#if !defined(ROLE_REPEATER)
static inline void ui_set_unread(void *u, u8 v) { ((UiStateRv32 *)u)->unread = v; }
#endif
static inline u32 ui_get_timeout(const void *u) { u32 t = ((const UiStateRv32 *)u)->timeout_ms; return t ? t : UI_DEFAULT_TIMEOUT_MS; }
static inline u32 ui_get_lit(const void *u) { return ((const UiStateRv32 *)u)->lit_until; }
static inline void ui_set_lit(void *u, u32 v) { ((UiStateRv32 *)u)->lit_until = v; }
static inline u32 ui_get_last_press(const void *u) { (void)u; return g_rv_last_press_ms; }
static inline void ui_set_last_press(void *u, u32 v) { (void)u; g_rv_last_press_ms = v; }
static inline u8  ui_get_manoff(const void *u) { return ((const UiStateRv32 *)u)->manual_off; }
static inline void ui_set_manoff(void *u, u8 v) { ((UiStateRv32 *)u)->manual_off = v; }
static inline u8  ui_get_alert(const void *u) { return ((const UiStateRv32 *)u)->alert_code; }

u32 mc_ui_btn_event(void *u_ptr, u32 down, u32 now_ms) {
    UiStateRv32 *ui = (UiStateRv32 *)u_ptr;
    if (!ui) return UI_INTENT_NONE;
    ui->last_now = now_ms;
    u32 timeout = ui->timeout_ms ? ui->timeout_ms : UI_DEFAULT_TIMEOUT_MS;
    u32 pcnt = ui->page_count ? ui->page_count :
               ((ui->role == MC_ADV_TYPE_REPEATER) ? UI_RPTR_PAGES : UI_COMP_PAGES);
    u32 intent = UI_INTENT_NONE;

    if (down) {
        if (!ui->is_down) {
            ui->is_down = 1;
            ui->down_at = now_ms;
            u8 *os = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
            if (os && *os) {
                ui->lit_until = now_ms + timeout;
                return UI_INTENT_NONE;
            }
            if (ui->screen_mode == UI_MODE_OFF) return UI_INTENT_NONE;
            if (ui->screen_mode == UI_MODE_AUTO) {
                if (ui->lit_until != 0 && ui_auto_expired(now_ms, ui->lit_until)) ui->waking = 1;
                ui->lit_until = ui_arm_deadline(now_ms, timeout);
                return UI_INTENT_NONE;
            }
            if ((ui->manual_off | ui->lit_until) == 0) return UI_INTENT_NONE;
            u8 was_off = ui->manual_off;
            ui->manual_off = 0;
            if (was_off || ui_manual_expired(now_ms, ui->lit_until)) ui->waking = 1;
            ui->lit_until = ui_arm_deadline(now_ms, timeout);
            return UI_INTENT_NONE;
        }
        if (!ui->long_sent && (now_ms - ui->down_at) >= UI_LONG_PRESS_MS) {
            ui->long_sent = 1;
            ui->clicks = 0;
            ui->lit_until = ui_arm_deadline(now_ms, timeout);
            intent = UI_INTENT_ACT;
        }
    } else if (ui->is_down) {
        ui->is_down = 0;
        if (ui->long_sent) {
            ui->long_sent = 0;
            return UI_INTENT_NONE;
        }
        ui->clicks++;
        ui->last_up = now_ms;
        if (ui->clicks >= 2u) {
            ui->clicks = 0;
            ui->lit_until = ui_arm_deadline(now_ms, timeout);
            intent = UI_INTENT_BACK;
        }
    } else if (ui->clicks == 1u && (now_ms - ui->last_up) > UI_MULTI_CLICK_MS) {
        ui->clicks = 0;
        ui->lit_until = ui_arm_deadline(now_ms, timeout);
        intent = UI_INTENT_NEXT;
    }
    if (intent == UI_INTENT_NONE) return UI_INTENT_NONE;

    g_rv_last_press_ms = now_ms;
    u8 *os = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
    if (os && *os) {
        ui->waking = 0;
        if (*os == OTA_UI_PROMPT) {
            u8 *dec = (u8 *)mc_weak_ptr((void *)&g_ui_ota_decision);
            if (intent == UI_INTENT_ACT) {
                if (dec) *dec = OTA_DECISION_ACCEPT;
                return UI_ACTION_OTA_ACCEPT;
            }
            if (dec) *dec = OTA_DECISION_REJECT;
            *os = OTA_UI_IDLE;
            return UI_ACTION_OTA_REJECT;
        }
        if (*os == OTA_UI_ERROR) {
            *os = OTA_UI_IDLE;
            return 1;
        }
        return UI_INTENT_NONE;
    }
    if (ui->waking) {
        ui->waking = 0;
        return UI_INTENT_NONE;
    }
    if (intent == UI_INTENT_NEXT) {
        u32 p = ui->page_idx + 1u;
        ui->page_idx = (u8)((p >= pcnt) ? 0u : p);
    } else if (intent == UI_INTENT_BACK) {
        ui->page_idx = (u8)((ui->page_idx == 0) ? (pcnt - 1u) : (ui->page_idx - 1u));
    }
    return intent;
}

#else /* ARCH_XTENSA */
typedef struct {
    u32 down_at;
    u8  is_down;
    u8  long_sent;
    u8  clicks;
    u8  waking;
    u32 last_up;
    u32 page_idx;
    u32 page_count;
    u32 screen_mode;
    u32 lit_until;
    u32 last_press;
    u32 role;
    u8  alert_code;
    u8  unread;
    u8  manual_off;
    u8  _pad;
    u32 batt_mv;
    u32 last_action;
} UiStateXt;

static inline u8  ui_get_mode(const void *u) { return (u8)((const UiStateXt *)u)->screen_mode; }
static inline u8  ui_get_page(const void *u) { return (u8)((const UiStateXt *)u)->page_idx; }
static inline void ui_set_page(void *u, u8 p) { ((UiStateXt *)u)->page_idx = p; }
static inline u8  ui_get_waking(const void *u) { return ((const UiStateXt *)u)->waking; }
static inline void ui_set_waking(void *u, u8 v) { ((UiStateXt *)u)->waking = v; }
static inline u8  ui_get_unread(const void *u) { return ((const UiStateXt *)u)->unread; }
#if !defined(ROLE_REPEATER)
static inline void ui_set_unread(void *u, u8 v) { ((UiStateXt *)u)->unread = v; }
#endif
static inline u32 ui_get_timeout(const void *u) { (void)u; return UI_DEFAULT_TIMEOUT_MS; }
static inline u32 ui_get_lit(const void *u) { return ((const UiStateXt *)u)->lit_until; }
static inline void ui_set_lit(void *u, u32 v) { ((UiStateXt *)u)->lit_until = v; }
static inline u32 ui_get_last_press(const void *u) { return ((const UiStateXt *)u)->last_press; }
static inline void ui_set_last_press(void *u, u32 v) { ((UiStateXt *)u)->last_press = v; }
static inline u8  ui_get_manoff(const void *u) { return ((const UiStateXt *)u)->manual_off; }
static inline void ui_set_manoff(void *u, u8 v) { ((UiStateXt *)u)->manual_off = v; }
static inline u8  ui_get_alert(const void *u) { return ((const UiStateXt *)u)->alert_code; }

u32 mc_ui_btn_event(void *u_ptr, u32 down, u32 now_ms) {
    UiStateXt *ui = (UiStateXt *)u_ptr;
    if (!ui) return UI_INTENT_NONE;
    if (ui->page_count == 0) {
        ui->page_count = (ui->role == MC_ADV_TYPE_REPEATER) ? UI_RPTR_PAGES : UI_COMP_PAGES;
    }
    u32 pcnt = ui->page_count;
    u32 intent = UI_INTENT_NONE;

    if (down) {
        if (!ui->is_down) {
            ui->is_down = 1;
            ui->down_at = now_ms;
            u8 *os = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
            if (os && *os) {
                ui->lit_until = ui_arm_deadline(now_ms, UI_DEFAULT_TIMEOUT_MS);
                return UI_INTENT_NONE;
            }
            if (ui->screen_mode == UI_MODE_OFF) return UI_INTENT_NONE;
            if (ui->screen_mode == UI_MODE_AUTO) {
                if (ui->lit_until != 0 && ui_auto_expired(now_ms, ui->lit_until)) ui->waking = 1;
                ui->lit_until = ui_arm_deadline(now_ms, UI_DEFAULT_TIMEOUT_MS);
                return UI_INTENT_NONE;
            }
            if ((ui->manual_off | ui->lit_until) == 0) return UI_INTENT_NONE;
            u8 was_off = ui->manual_off;
            ui->manual_off = 0;
            if (was_off || ui_manual_expired(now_ms, ui->lit_until)) ui->waking = 1;
            ui->lit_until = ui_arm_deadline(now_ms, UI_DEFAULT_TIMEOUT_MS);
            return UI_INTENT_NONE;
        }
        if (!ui->long_sent && (now_ms - ui->down_at) >= UI_LONG_PRESS_MS) {
            ui->long_sent = 1;
            ui->clicks = 0;
            intent = UI_INTENT_ACT;
        }
    } else if (ui->is_down) {
        ui->is_down = 0;
        if (ui->long_sent) {
            ui->long_sent = 0;
            return UI_INTENT_NONE;
        }
        ui->clicks++;
        ui->last_up = now_ms;
        if (ui->clicks >= 2u) {
            ui->clicks = 0;
            intent = UI_INTENT_BACK;
        }
    } else if (ui->clicks == 1u && (now_ms - ui->last_up) > UI_MULTI_CLICK_MS) {
        ui->clicks = 0;
        intent = UI_INTENT_NEXT;
    }
    if (intent == UI_INTENT_NONE) return UI_INTENT_NONE;

    ui->last_press = now_ms;
    if (ui->screen_mode == UI_MODE_AUTO) {
        ui->lit_until = ui_arm_deadline(now_ms, UI_DEFAULT_TIMEOUT_MS);
    } else if (ui->screen_mode == UI_MODE_MANUAL && (ui->manual_off | ui->lit_until) != 0) {
        ui->manual_off = 0;
        ui->lit_until = ui_arm_deadline(now_ms, UI_DEFAULT_TIMEOUT_MS);
    }

    u8 *os = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
    if (os && *os) {
        ui->waking = 0;
        if (*os == OTA_UI_PROMPT) {
            u8 *dec = (u8 *)mc_weak_ptr((void *)&g_ui_ota_decision);
            if (intent == UI_INTENT_ACT) {
                if (dec) *dec = OTA_DECISION_ACCEPT;
                return UI_ACTION_OTA_ACCEPT;
            }
            if (dec) *dec = OTA_DECISION_REJECT;
            *os = OTA_UI_IDLE;
            return UI_ACTION_OTA_REJECT;
        }
        if (*os == OTA_UI_ERROR) {
            *os = OTA_UI_IDLE;
            return 1;
        }
        return UI_INTENT_NONE;
    }
    if (ui->waking) {
        ui->waking = 0;
        return UI_INTENT_NONE;
    }
    if (intent == UI_INTENT_NEXT) {
        u32 p = ui->page_idx + 1u;
        ui->page_idx = (p >= pcnt) ? 0u : p;
    } else if (intent == UI_INTENT_BACK) {
        ui->page_idx = (ui->page_idx == 0) ? (pcnt - 1u) : (ui->page_idx - 1u);
    } else {
        ui->last_action = (ui->role << 4) | (ui->page_idx + 1u);
    }
    return intent;
}
#endif

u32 mc_ui_on_button(void *ui, u32 intent, u32 role, u32 now_ms) {
    if (!ui || intent == UI_INTENT_NONE) return 0;
#if defined(ARCH_RV32)
    ((UiStateRv32 *)ui)->last_now = now_ms;
#endif
    u32 timeout = ui_get_timeout(ui);

    u8 *os = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
    if (os && *os != OTA_UI_IDLE) {
        ui_set_last_press(ui, now_ms);
        ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
        ui_set_waking(ui, 0);
        if (*os == OTA_UI_PROMPT) {
            u8 *dec = (u8 *)mc_weak_ptr((void *)&g_ui_ota_decision);
            if (intent == UI_INTENT_ACT) {
                if (dec) *dec = OTA_DECISION_ACCEPT;
                return UI_ACTION_OTA_ACCEPT;
            }
            if (dec) *dec = OTA_DECISION_REJECT;
            *os = OTA_UI_IDLE;
            return UI_ACTION_OTA_REJECT;
        }
        if (*os == OTA_UI_ERROR) {
            *os = OTA_UI_IDLE;
        }
        return 0;
    }

    u32 pcnt = (role == MC_ADV_TYPE_CHAT) ? UI_COMP_PAGES : UI_RPTR_PAGES;
    u8 mode = ui_get_mode(ui);
    if (mode == UI_MODE_OFF) return 0;
    ui_set_last_press(ui, now_ms);

    if (mode == UI_MODE_AUTO) {
        u32 prev_lit = ui_get_lit(ui);
        ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
        if (ui_get_waking(ui)) {
            ui_set_waking(ui, 0);
            return 0;
        }
        if (ui_auto_expired(now_ms, prev_lit)) return 0;
    } else {
        u8 manoff = ui_get_manoff(ui);
        u32 prev_lit = ui_get_lit(ui);
        if ((manoff | prev_lit) != 0) {
            ui_set_manoff(ui, 0);
            ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
            if (manoff || ui_get_waking(ui) || ui_manual_expired(now_ms, prev_lit)) {
                ui_set_waking(ui, 0);
                return 0;
            }
        }
    }

    u32 page = ui_get_page(ui);
    if (intent == UI_INTENT_NEXT) {
        page++;
        if (page >= pcnt) page = 0;
        ui_set_page(ui, (u8)page);
        return 0;
    }
    if (intent == UI_INTENT_BACK) {
        page = (page == 0) ? (pcnt - 1u) : (page - 1u);
        ui_set_page(ui, (u8)page);
        return 0;
    }
    if (intent == UI_INTENT_ACT) {
        return page + 1u;
    }
    return 0;
}

u32 mc_ui_handle_intent(void *ui, u32 intent, u32 role, u32 now_ms)
    __attribute__((alias("mc_ui_on_button")));

/* ============================================================================
 * 2. Screen Renderers (OLED 128x64, TFT 160x80, Large 240x135 / EPD)
 * ============================================================================ */

#if UI_HAS_OLED
static const char *ui_strip_fw_prefix(const char *s) {
    static const char k_pfx[] = "ommesh-fw ";
    if (!s) return "";
    for (u32 i = 0; i < 10u; i++) {
        if (s[i] != k_pfx[i]) return s;
    }
    return s[10] ? (s + 10) : s;
}

static void ui_fmt_ota_transition(char *dst, u32 cap, const char *ver) {
    const char *cur = MCFW_VERSION_STR;
    const char *sep = " -> ";
    const char *tgt = ui_strip_fw_prefix(ver);
    u32 pos = 0;
    while (*cur && pos + 1u < cap) dst[pos++] = *cur++;
    while (*sep && pos + 1u < cap) dst[pos++] = *sep++;
    while (*tgt && pos + 1u < cap) dst[pos++] = *tgt++;
    dst[pos] = '\0';
}

static u32 ui_msg_sync_idx(void) {
    const u32 *mcp = (const u32 *)mc_weak_ptr((void *)&g_ui_msg_count);
    u32 cnt = mcp ? *mcp : 0u;
    if (cnt != g_ui_msg_last_cnt) {
        g_ui_msg_last_cnt = cnt;
        g_ui_msg_idx = 0u;
        g_ui_msg_scroll_off = 0u;
        g_ui_msg_next_off = 0u;
    }
    return cnt;
}

void mc_ui_msg_next(void) {
    ui_msg_sync_idx();
    if (g_ui_msg_next_off != 0u) {
        g_ui_msg_scroll_off = g_ui_msg_next_off;
        g_ui_msg_next_off = 0u;
        return;
    }
    g_ui_msg_scroll_off = 0u;
    g_ui_msg_next_off = 0u;
    const char *f = NULL, *t = NULL;
    u32 ts = 0u;
    u32 avail = ui_get_msg(0u, &f, &t, &ts);
    if (avail > 1u) {
        g_ui_msg_idx++;
        if (g_ui_msg_idx >= avail) g_ui_msg_idx = 0u;
    } else {
        g_ui_msg_idx = 0u;
    }
}

#if !defined(ROLE_REPEATER)
static const char *ui_msg_slice_body(const char *body) {
    if (!body) return "";
    u32 off = g_ui_msg_scroll_off;
    if (off == 0u) return body;
    u32 n = 0u;
    while (body[n] != '\0' && n < off) n++;
    return (n == off && body[n] != '\0') ? (body + off) : body;
}

static u32 ui_cur_msg(const char **out_from, const char **out_text,
                      u32 *out_ts, u32 *out_idx) {
    ui_msg_sync_idx();
    u32 avail = ui_get_msg(g_ui_msg_idx, out_from, out_text, out_ts);
    if (avail == 0u && g_ui_msg_idx != 0u) {
        g_ui_msg_idx = 0u;
        avail = ui_get_msg(0u, out_from, out_text, out_ts);
    }
    if (out_idx) *out_idx = g_ui_msg_idx;
    return avail;
}

static const char *ui_split_channel_sender(const char *from, const char *text,
                                           char *sender_out, u32 sender_cap) {
    sender_out[0] = '\0';
    if (!from || from[0] != '#' || !text) return text ? text : "";
    for (u32 i = 0u; i < 36u && text[i] != '\0'; i++) {
        if (text[i] == ':' && text[i + 1u] == ' ' && i > 0u) {
            u32 n = (i < sender_cap - 1u) ? i : (sender_cap - 1u);
            memcpy(sender_out, text, n);
            sender_out[n] = '\0';
            return text + i + 2u;
        }
        if (text[i] == '\n') break;
    }
    return text;
}

static void ui_draw_msg_meta(CvCtx *ctx, const NodeState *node,
                             i32 x0, i32 x1, i32 y, i32 pill_h,
                             u32 compact, u32 show_idx, u32 idx, u32 avail,
                             const char *m_from, const char *sender, u32 m_ts) {
    char rbuf[32];
    char *p = ui_fmt_msg_ts_ex(rbuf, node, m_ts, compact);
    if (show_idx && avail >= 2u) {
        if (p != rbuf) p = ui_fmt_cstr(p, " \xC2\xB7 ");
        p = ui_fmt_u32(p, idx + 1u);
        p = ui_fmt_chr(p, '/');
        ui_fmt_u32(p, avail);
    }
    i32 meta_max = x1;
    if (rbuf[0] != '\0') {
        u32 rw = ui_cv_utf8_width(rbuf, 1u);
        ui_cv_right_col(ctx, x1, y, rbuf, ctx->dim);
        meta_max = x1 - (i32)rw - 5;
        if (meta_max < x0) meta_max = x0;
    }

    if (m_from && m_from[0] == '#') {
        i32 pad = (pill_h >= 11) ? 4 : 2;
        i32 pw = (i32)ui_cv_utf8_width(m_from, 1u) + pad * 2;
        if (x0 + pw > meta_max) pw = meta_max - x0;
        if (pw >= 8) {
            i32 py = y - ((pill_h - 7) >> 1);
            ui_cv_round_fill(ctx, x0, py, pw, pill_h, ctx->acc);
            u32 pfg = (ctx->mode == 1u || ctx->mode == 2u) ? COL_TFT_DARKTXT : ctx->bg;
            ctx->xmax = (u16)(x0 + pw - (pad >> 1));
            ui_cv_text_col(ctx, x0 + pad, y, m_from, pfg);
            i32 sx = x0 + pw + ((pill_h >= 11) ? 5 : 3);
            if (sender && sender[0] != '\0' && sx + 12 < meta_max) {
                ctx->xmax = (u16)meta_max;
                ui_cv_text_fg(ctx, sx, y, sender);
            }
        }
    } else if (m_from) {
        ctx->xmax = (u16)meta_max;
        ui_cv_text_col(ctx, x0, y, m_from, ctx->acc);
    }
    ctx->xmax = ctx->w;
}
#endif /* !ROLE_REPEATER */

static void draw_oled_body(CvCtx *ctx, const NodeState *node, u32 is_comp,
                           u32 page, u32 ota_state, u32 unread) {
    char b1[48], b2[48];

    /* --- Modal screens --- */
    if (page == UI_PAGE_POWEROFF) {
        ui_cv_center_col(ctx, 64, 24, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.", 1);
        ui_cv_center_col(ctx, 64, 40, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.", 1);
        return;
    }
    if (page == UI_PAGE_OTA_PROMPT) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        ui_ota_info(ota_state, &done, &total, &ver);
        ui_fmt_ota_transition(b1, sizeof(b1), ver);
        ctx->xmax = 96;
        ui_cv_text_fg(ctx, 1, 15, b1);
        ctx->xmax = 128;
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) ui_cv_right_col(ctx, 127, 15, (const char *)sp, 1);

        ui_cv_text_fg(ctx, 1, 28, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0");
        if (total != 0) {
            char *p = ui_fmt_u32(b2, total >> 10);
            ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
            ui_cv_right_col(ctx, 127, 28, b2, 1);
        }
        ui_cv_hold_pill(ctx, 12, 44, 14, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C");
        return;
    }
    if (page == UI_PAGE_BLE_PIN) {
        ui_cv_icon_ble(ctx, 6, 18, 1);
        ui_cv_text_fg(ctx, 26, 17, "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F");
        ui_fmt_ble_pin6(b1);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, 26, 32, b1);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_STATUS) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        const char *st = ui_ota_info(ota_state, &done, &total, &ver);
        ui_fmt_ota_right(b2, ota_state, done, total);
        ui_cv_right_col(ctx, 127, 14, b2, 1);
        ctx->xmax = 96;
        ui_cv_text_fg(ctx, 1, 14, st);
        ctx->xmax = 128;
        ui_cv_progress(ctx, 0, 25, 128, 10, done, total);
        char *p = ui_fmt_u32(b1, done >> 10);
        p = ui_fmt_cstr(p, " / ");
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        ui_cv_kv_row(ctx, 1, 127, 39, b1, ver);
        ui_cv_kv_row(ctx, 1, 127, 51, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        return;
    }

    /* --- Shared Nodes/Neighbors page --- */
#if defined(ROLE_COMPANION)
    if (page == 2u) {
#elif defined(ROLE_REPEATER)
    if (page == 1u) {
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
#endif
        u32 cnt = node->neighbor_count;
        if (cnt == 0) {
            ui_cv_center_col(ctx, 64, 31, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", 1);
            return;
        }
        if (cnt > 3u) cnt = 3u;
        for (u32 i = 0; i < cnt; i++) {
            ui_fmt_nbr_entry(node, i, b1, b2, 0);
            ui_cv_kv_row(ctx, 2, 126, (i32)(16u + i * 12u), b1, b2);
        }
        return;
    }

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u) { /* Home */
            const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
            if (sc && *sc) {
                ui_fmt_home_clock(b1, node);
                if (unread == 0) {
                    ctx->scale = 4;
                    ui_cv_center_col(ctx, 64, 24, b1, 1);
                    ctx->scale = 1;
                } else {
                    ctx->scale = 2;
                    ui_cv_center_col(ctx, 64, 19, b1, 1);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 2) + 26;
                    i32 x0 = (128 - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, 41, 20, 14, unread);
                    ctx->scale = 2;
                    ui_cv_text_fg(ctx, x0 + 26, 41, b2);
                    ctx->scale = 1;
                }
            } else {
                ui_fmt_u32(b1, unread);
                i32 tw = (i32)ui_cv_utf8_width(b1, 2) + 32;
                i32 x0 = (128 - tw) >> 1;
                ui_cv_icon_env(ctx, x0, 27, 24, 16, unread);
                ctx->scale = 2;
                ui_cv_text_fg(ctx, x0 + 32, 28, b1);
                ctx->scale = 1;
            }
            return;
        }
        if (page == 1u) { /* Messages */
            const char *m_from = NULL, *m_text = NULL;
            u32 m_ts = 0u, m_idx = 0u;
            u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);
            if (avail == 0u) {
                ui_cv_icon_env(ctx, 55, 18, 18, 12, 0);
                ui_cv_center_col(ctx, 64, 37, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9", 1);
                return;
            }
            const char *body = ui_split_channel_sender(m_from, m_text, b1, sizeof(b1));
            const char *slice = ui_msg_slice_body(body);
            const char *next_p = NULL;
            ui_draw_msg_meta(ctx, node, 1, 127, 14, 9, 1u, 0u, m_idx, avail, m_from, b1, m_ts);
            u32 lines = ui_cv_draw_wrapped_page(ctx, 5, 26, 122, 11, 3, slice, 1u, &next_p);
            if (!s_ui_render_ro) {
                g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
            }
            if (lines == 0u) lines = 1u;
            ui_cv_fill_rect(ctx, 1, 26, 2, (i32)(lines * 11u - 3u), 1);
            return;
        }
        if (page == 3u) { /* Radio */
            char *p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_kv_row(ctx, 1, 127, 15, b1, b2);

            p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
            p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
            p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
            ui_cv_text_fg(ctx, 1, 27, b1);

            ui_fmt_rssi_lbl(b1, node, 0);
            p = ui_fmt_u32(b2, node->rx_count); p = ui_fmt_chr(p, '/'); ui_fmt_u32(p, node->tx_count);
            ui_cv_kv_row(ctx, 1, 127, 39, b1, b2);
            return;
        }
        if (page == 4u) { /* GPS */
            ui_cv_sat(ctx, 1, 15, 10);
            u32 st = ui_gps_info(node, b2);
            ui_cv_text_fg(ctx, 15, 17, b2);
            if (st == 1u || st == 3u) {
                char *p = ui_fmt_udeg(b1, node->lat_udeg);
                p = ui_fmt_chr(p, ','); p = ui_fmt_chr(p, ' ');
                ui_fmt_udeg(p, node->lon_udeg);
                ui_cv_text_fg(ctx, 1, 31, b1);
                ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            } else if (st == 2u) {
                ui_cv_text_fg(ctx, 1, 31, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB.");
                ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x92\xD0\xBA\xD0\xBB GPS");
            } else {
                ui_cv_text_fg(ctx, 1, 31, "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA");
                ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            }
            return;
        }
        if (page == UI_PAGE_COMP_OTA) {
            const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
            if (ota_state != OTA_UI_IDLE || (tp && *tp != 0)) {
                draw_oled_body(ctx, node, is_comp, UI_PAGE_OTA_STATUS, ota_state, unread);
                return;
            }
            const char *top = NULL, *left = NULL, *right = NULL;
            u32 show = ui_ota_chk_info(&top, &left, &right);
            ui_cv_text_fg(ctx, 1, 15, top);
            if (left) {
                ui_cv_kv_row(ctx, 1, 127, 26, left, right);
                ui_cv_kv_row(ctx, 1, 127, 37, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            } else {
                ui_cv_kv_row(ctx, 1, 127, 30, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            }
            if (show) ui_cv_hold_pill(ctx, 0, 49, 13,
                                      (show == 2u) ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
                                                   : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C");
            return;
        }
        /* Advert (page 6) */
        ui_cv_icon_beacon(ctx, 16, 25, 10, 0);
        ui_cv_text_fg(ctx, 34, 17, "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9");
        ui_cv_text_fg(ctx, 34, 29, ui_adv_comp_sub());
        ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C");
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* --- Repeater pages --- */
    if (page == 0u) {
        char *p = ui_fmt_cstr(b2, "#"); ui_fmt_hex(p, node->pub_key, 2);
        ui_cv_kv_row(ctx, 1, 127, 16, "ID \xD1\x83\xD0\xB7\xD0\xBB\xD0\xB0", b2);
        ui_fmt_uptime(b2, node->uptime_ms);
        ui_cv_kv_row(ctx, 1, 127, 29, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
        ui_cv_kv_row(ctx, 1, 127, 42, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
    } else if (page == 2u) {
        ui_fmt_u32(b2, node->rx_count);  ui_cv_kv_row(ctx, 1, 127, 15, "RX", b2);
        ui_fmt_u32(b2, node->tx_count);  ui_cv_kv_row(ctx, 1, 127, 26, "TX", b2);
        ui_fmt_u32(b2, node->fwd_count); ui_cv_kv_row(ctx, 1, 127, 37, "FWD", b2);
        ui_fmt_u32(b2, node->err_count); ui_cv_kv_row(ctx, 1, 127, 48, "CRC", b2);
    } else if (page == 3u) {
        ui_fmt_freq_mhz(b1, node->radio.freq_hz);
        ctx->scale = 2;
        i32 ex = ui_cv_text_fg(ctx, 1, 15, b1);
        ctx->scale = 1;
        ui_cv_text_fg(ctx, ex + 3, 21, "\xD0\x9C\xD0\x93\xD1\x86");
        char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
        p = ui_fmt_cstr(p, " \xC2\xB7 CR"); p = ui_fmt_u32(p, node->radio.cr);
        p = ui_fmt_cstr(p, " \xC2\xB7 BW "); ui_fmt_bw_khz(p, node->radio.bw_hz);
        ui_cv_text_fg(ctx, 1, 33, b1);
        p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
        ui_fmt_noise(b2, 1);
        ui_cv_kv_row(ctx, 1, 127, 45, b1, b2);
    } else {
        ui_fmt_powersave_val(b2, node);
        ui_cv_kv_row(ctx, 1, 127, 16, "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.", b2);
        ui_fmt_duty_val(b2);
        ui_cv_kv_row(ctx, 1, 127, 30, "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0", b2);
        ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
    }
#endif
}
#endif /* UI_HAS_OLED */

#if UI_HAS_TFT160
static void draw_tft160_body(CvCtx *ctx, const NodeState *node, u32 is_comp,
                             u32 page, u32 ota_state, u32 unread) {
    char b1[48], b2[48];

    if (page == UI_PAGE_POWEROFF) {
        ui_cv_center_col(ctx, 80, 31, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.", ctx->acc);
        ui_cv_center_col(ctx, 80, 49, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.", ctx->dim);
        return;
    }
    if (page == UI_PAGE_OTA_PROMPT) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        ui_ota_info(ota_state, &done, &total, &ver);
        char *p = b2; *p = '\0';
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) {
            p = ui_fmt_cstr(p, (const char *)sp);
            if (total != 0) p = ui_fmt_cstr(p, " \xC2\xB7 ");
        }
        if (total != 0) {
            p = ui_fmt_u32(p, total >> 10);
            ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        }
        ui_cv_right_col(ctx, 150, 20, b2, ctx->fg);
        ctx->xmax = 88;
        ui_cv_text_col(ctx, 10, 20, ver, ctx->acc);
        ctx->xmax = 160;
        ui_cv_kv_row(ctx, 10, 150, 33, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        ui_cv_text_col(ctx, 10, 45, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0", ctx->dim);
        ui_cv_hold_pill(ctx, 10, 59, 13, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C");
        return;
    }
    if (page == UI_PAGE_BLE_PIN) {
        ui_cv_icon_ble(ctx, 14, 35, 1);
        ui_cv_text_col(ctx, 36, 25, "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F", ctx->dim);
        ui_fmt_ble_pin6(b1);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 36, 40, b1, ctx->acc);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_STATUS) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        const char *st = ui_ota_info(ota_state, &done, &total, &ver);
        ui_fmt_ota_right(b2, ota_state, done, total);
        ui_cv_right_col(ctx, 150, 20, b2, ctx->fg);
        ctx->xmax = 114;
        ui_cv_text_col(ctx, 10, 20, st, ctx->acc);
        ctx->xmax = 160;
        ui_cv_progress(ctx, 10, 32, 140, 11, done, total);
        char *p = ui_fmt_u32(b1, done >> 10);
        p = ui_fmt_cstr(p, " / ");
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        ui_cv_kv_row(ctx, 10, 150, 48, b1, ver);
        ui_cv_kv_row(ctx, 10, 150, 61, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        return;
    }

#if defined(ROLE_COMPANION)
    if (page == 2u) {
#elif defined(ROLE_REPEATER)
    if (page == 1u) {
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
#endif
        u32 cnt = node->neighbor_count;
        if (cnt == 0) {
            ui_cv_center_col(ctx, 80, 40, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", ctx->dim);
            return;
        }
        if (cnt > 3u) cnt = 3u;
        for (u32 i = 0; i < cnt; i++) {
            ui_fmt_nbr_entry(node, i, b1, b2, 1);
            ui_cv_kv_row(ctx, 10, 150, (i32)(23u + i * 15u), b1, b2);
        }
        return;
    }

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u) {
            const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
            if (sc && *sc) {
                ui_fmt_home_clock(b1, node);
                if (unread == 0) {
                    ctx->scale = 5;
                    ui_cv_center_col(ctx, 80, 30, b1, ctx->fg);
                    ctx->scale = 1;
                } else {
                    ctx->scale = 3;
                    ui_cv_center_col(ctx, 80, 24, b1, ctx->fg);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 2) + 29;
                    i32 x0 = (160 - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, 54, 22, 15, unread);
                    ctx->scale = 2;
                    ui_cv_text_col(ctx, x0 + 29, 55, b2, ctx->acc);
                    ctx->scale = 1;
                }
            } else {
                ui_fmt_u32(b1, unread);
                i32 tw = (i32)ui_cv_utf8_width(b1, 2) + 34;
                i32 x0 = (160 - tw) >> 1;
                ui_cv_icon_env(ctx, x0, 37, 26, 18, unread);
                ctx->scale = 2;
                ui_cv_text_col(ctx, x0 + 34, 39, b1, unread ? ctx->acc : ctx->fg);
                ctx->scale = 1;
            }
            return;
        }
        if (page == 1u) {
            const char *m_from = NULL, *m_text = NULL;
            u32 m_ts = 0u, m_idx = 0u;
            u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);
            if (avail == 0u) {
                ui_cv_icon_env(ctx, 69, 26, 22, 14, 0);
                ui_cv_center_col(ctx, 80, 48, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9", ctx->dim);
                return;
            }
            const char *body = ui_split_channel_sender(m_from, m_text, b1, sizeof(b1));
            const char *slice = ui_msg_slice_body(body);
            const char *next_p = NULL;
            ui_draw_msg_meta(ctx, node, 5, 155, 19, 9, 1u, 1u, m_idx, avail, m_from, b1, m_ts);
            ui_cv_hline(ctx, 5, 155, 29, ctx->cardbd);
            u32 lines = ui_cv_draw_wrapped_page(ctx, 10, 33, 145, 11, 4, slice, 1u, &next_p);
            if (!s_ui_render_ro) {
                g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
            }
            if (lines == 0u) lines = 1u;
            ui_cv_fill_rect(ctx, 5, 33, 2, (i32)(lines * 11u - 3u), ctx->acc);
            return;
        }
        if (page == 3u) {
            char *p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_text_col(ctx, 10, 23, b1, ctx->acc);
            ui_cv_right_col(ctx, 150, 23, b2, ctx->fg);
            p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
            p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
            p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
            ui_cv_text_fg(ctx, 10, 38, b1);
            ui_fmt_rssi_lbl(b1, node, 1);
            p = ui_fmt_u32(b2, node->rx_count); p = ui_fmt_chr(p, '/'); ui_fmt_u32(p, node->tx_count);
            ui_cv_kv_row(ctx, 10, 150, 53, b1, b2);
            return;
        }
        if (page == 4u) {
            ui_cv_sat(ctx, 10, 23, 11);
            u32 st = ui_gps_info(node, b2);
            ui_cv_text_col(ctx, 26, 25, b2, ctx->acc);
            if (st == 1u || st == 3u) {
                char *p = ui_fmt_udeg(b1, node->lat_udeg);
                p = ui_fmt_chr(p, ' '); ui_fmt_udeg(p, node->lon_udeg);
                ui_cv_text_fg(ctx, 10, 38, b1);
                ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            } else if (st == 2u) {
                ui_cv_text_col(ctx, 10, 38, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB.", ctx->dim);
                ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x92\xD0\xBA\xD0\xBB GPS");
            } else {
                ui_cv_text_col(ctx, 10, 38, "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA", ctx->dim);
                ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            }
            return;
        }
        if (page == UI_PAGE_COMP_OTA) {
            const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
            if (ota_state != OTA_UI_IDLE || (tp && *tp != 0)) {
                draw_tft160_body(ctx, node, is_comp, UI_PAGE_OTA_STATUS, ota_state, unread);
                return;
            }
            const char *top = NULL, *left = NULL, *right = NULL;
            u32 show = ui_ota_chk_info(&top, &left, &right);
            ui_cv_text_col(ctx, 10, 21, top, ctx->acc);
            if (left) {
                ui_cv_kv_row(ctx, 10, 150, 33, left, right);
                ui_cv_kv_row(ctx, 10, 150, 45, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            } else {
                ui_cv_kv_row(ctx, 10, 150, 38, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            }
            if (show) ui_cv_hold_pill(ctx, 10, 59, 13,
                                      (show == 2u) ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
                                                   : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C");
            return;
        }
        ui_cv_icon_beacon(ctx, 26, 33, 11, 0);
        ui_cv_text_fg(ctx, 48, 24, "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9");
        ui_cv_text_col(ctx, 48, 36, ui_adv_comp_sub(), ctx->dim);
        ui_cv_hold_pill(ctx, 48, 51, 13, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C");
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* Repeater TFT160 */
    if (page == 0u) {
        ui_cv_text_col(ctx, 10, 23, "ID \xD1\x83\xD0\xB7\xD0\xBB\xD0\xB0", ctx->dim);
        char *p = ui_fmt_cstr(b2, "#"); ui_fmt_hex(p, node->pub_key, 2);
        ui_cv_right_col(ctx, 150, 23, b2, ctx->acc);
        ui_fmt_uptime(b2, node->uptime_ms);
        ui_cv_kv_row(ctx, 10, 150, 38, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
        ui_cv_kv_row(ctx, 10, 150, 53, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
    } else if (page == 2u) {
        ui_fmt_u32(b2, node->rx_count);  ui_cv_kv_row(ctx, 10, 76, 23, "RX", b2);
        ui_fmt_u32(b2, node->tx_count);  ui_cv_kv_row(ctx, 84, 150, 23, "TX", b2);
        ui_fmt_u32(b2, node->fwd_count); ui_cv_kv_row(ctx, 10, 76, 38, "FWD", b2);
        ui_fmt_u32(b2, node->err_count); ui_cv_kv_row(ctx, 84, 150, 38, "CRC", b2);
        ui_fmt_airtime_val(b2);
        ui_cv_kv_row(ctx, 10, 150, 53, "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80", b2);
    } else if (page == 3u) {
        ui_fmt_freq_mhz(b1, node->radio.freq_hz);
        ctx->scale = 2;
        i32 ex = ui_cv_text_col(ctx, 10, 22, b1, ctx->acc);
        ctx->scale = 1;
        ui_cv_text_fg(ctx, ex + 4, 28, "\xD0\x9C\xD0\x93\xD1\x86");
        char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
        p = ui_fmt_cstr(p, " \xC2\xB7 CR"); p = ui_fmt_u32(p, node->radio.cr);
        p = ui_fmt_cstr(p, " \xC2\xB7 BW "); ui_fmt_bw_khz(p, node->radio.bw_hz);
        ui_cv_text_fg(ctx, 10, 40, b1);
        p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
        ui_fmt_noise(b2, 1);
        ui_cv_kv_row(ctx, 10, 150, 54, b1, b2);
    } else {
        ui_fmt_powersave_val(b2, node);
        ui_cv_kv_row(ctx, 10, 150, 23, "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.", b2);
        ui_fmt_duty_val(b2);
        ui_cv_kv_row(ctx, 10, 150, 37, "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0", b2);
        ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
    }
#endif
}
#endif /* UI_HAS_TFT160 */

#if UI_HAS_LARGE
static void draw_large_body(CvCtx *ctx, const NodeState *node, u32 is_comp,
                            u32 page, u32 ota_state, u32 unread) {
    char b1[48], b2[48];
    i32 W = (i32)ctx->w;
    i32 H = (i32)ctx->h;
    u32 sq = (H >= 170);

    if (page == UI_PAGE_POWEROFF) {
        ctx->scale = 2;
        ui_cv_center_col(ctx, W >> 1, sq ? 84 : 56, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.", ctx->acc);
        ctx->scale = 1;
        ui_cv_center_col(ctx, W >> 1, sq ? 116 : 84, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.", ctx->dim);
        return;
    }
    if (page == UI_PAGE_OTA_PROMPT) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        ui_ota_info(ota_state, &done, &total, &ver);
        char *p = b2; *p = '\0';
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) {
            p = ui_fmt_cstr(p, (const char *)sp);
            if (total != 0) p = ui_fmt_cstr(p, " \xC2\xB7 ");
        }
        if (total != 0) {
            p = ui_fmt_u32(p, total >> 10);
            ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        }
        ui_cv_right_col(ctx, W - 14, sq ? 44 : 36, b2, ctx->fg);
        ctx->xmax = (u16)(W - 78);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 14, sq ? 40 : 32, ver, ctx->acc);
        ctx->scale = 1;
        ctx->xmax = (u16)W;
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 68 : 52, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        if (H >= 130) {
            ui_cv_text_fg(ctx, 14, sq ? 90 : 66, "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C \xD0\xBE\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\x9F\xD0\x9E?");
            ui_cv_text_col(ctx, 14, sq ? 110 : 80, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0", ctx->dim);
        } else {
            ui_cv_text_col(ctx, 14, 67, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0", ctx->dim);
        }
        ui_cv_hold_pill(ctx, 14, H - 36, 16, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C");
        return;
    }
    if (page == UI_PAGE_BLE_PIN) {
        ui_cv_icon_ble(ctx, 16, 42, 1);
        ui_cv_text_col(ctx, 38, 45, "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F", ctx->dim);
        ui_fmt_ble_pin6(b1);
        ctx->scale = 3;
        ui_cv_text_col(ctx, 24, 68, b1, ctx->acc);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_STATUS) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        const char *st = ui_ota_info(ota_state, &done, &total, &ver);
        if (ota_state == OTA_UI_READY && W < 220) {
            st = "\xD0\x9F\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB7\xD0\xB0\xD0\xBF\xD1\x83\xD1\x81\xD0\xBA";
        }
        ui_fmt_ota_right(b2, ota_state, done, total);
        ctx->scale = 2;
        ui_cv_right_col(ctx, W - 14, sq ? 42 : 34, b2, ctx->fg);
        ctx->xmax = (u16)(W - 64);
        ui_cv_text_col(ctx, 14, sq ? 42 : 34, st, ctx->acc);
        ctx->scale = 1;
        ctx->xmax = (u16)W;
        ui_cv_progress(ctx, 14, sq ? 68 : 56, W - 28, sq ? 16 : 15, done, total);
        char *p = ui_fmt_u32(b1, done >> 10);
        p = ui_fmt_cstr(p, " / ");
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 96 : 80, b1, ver);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 116 : 96, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        if (sq) {
            const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
            if (sp && sp[0]) ui_cv_kv_row(ctx, 14, W - 14, 136, "\xD0\x9A\xD0\xB0\xD0\xBD\xD0\xB0\xD0\xBB", (const char *)sp);
        }
        return;
    }

#if defined(ROLE_COMPANION)
    if (page == 2u) {
#elif defined(ROLE_REPEATER)
    if (page == 1u) {
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
#endif
        u32 cnt = node->neighbor_count;
        if (cnt == 0) {
            ctx->scale = 2;
            ui_cv_center_col(ctx, W >> 1, (H + 12) >> 1, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", ctx->dim);
            ctx->scale = 1;
            return;
        }
        u32 max_r = sq ? 4u : 3u;
        if (cnt > max_r) cnt = max_r;
        for (u32 i = 0; i < cnt; i++) {
            ui_fmt_nbr_entry(node, i, b1, b2, 1);
            ui_cv_kv_row(ctx, 14, W - 14, (i32)(40u + i * (sq ? 24u : 20u)), b1, b2);
        }
        return;
    }

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u) {
            const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
            if (sc && *sc) {
                ui_fmt_home_clock(b1, node);
                if (unread == 0) {
                    ctx->scale = 6;
                    ui_cv_center_col(ctx, W >> 1, (H - 16) >> 1, b1, ctx->fg);
                    ctx->scale = 1;
                } else if (!sq) {
                    i32 y_clk = (H - 40) >> 1;
                    ctx->scale = 4;
                    ui_cv_center_col(ctx, W >> 1, y_clk, b1, ctx->fg);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 3) + 42;
                    i32 x0 = (W - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, y_clk + 44, 32, 22, unread);
                    ctx->scale = 3;
                    ui_cv_text_col(ctx, x0 + 42, y_clk + 45, b2, ctx->acc);
                    ctx->scale = 1;
                } else {
                    ctx->scale = 4;
                    ui_cv_center_col(ctx, 100, 75, b1, ctx->fg);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 3) + 46;
                    i32 x0 = (200 - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, 127, 36, 24, unread);
                    ctx->scale = 3;
                    ui_cv_text_col(ctx, x0 + 46, 129, b2, ctx->acc);
                    ctx->scale = 1;
                }
            } else {
                ui_fmt_u32(b1, unread);
                i32 tw = (i32)ui_cv_utf8_width(b1, 3) + 46;
                i32 x0 = (W - tw) >> 1;
                i32 y0 = (H - 10) >> 1;
                ui_cv_icon_env(ctx, x0, y0, 36, 24, unread);
                ctx->scale = 3;
                ui_cv_text_col(ctx, x0 + 46, y0 + 2, b1, unread ? ctx->acc : ctx->fg);
                ctx->scale = 1;
            }
            return;
        }
        if (page == 1u) {
            const char *m_from = NULL, *m_text = NULL;
            u32 m_ts = 0u, m_idx = 0u;
            u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);
            if (avail == 0u) {
                i32 cy = (H + 26) >> 1;
                ui_cv_icon_env(ctx, (W - 36) >> 1, cy - 24, 36, 24, 0);
                ctx->scale = 2;
                ui_cv_center_col(ctx, W >> 1, cy + 6, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9", ctx->dim);
                ctx->scale = 1;
                return;
            }
            const char *body = ui_split_channel_sender(m_from, m_text, b1, sizeof(b1));
            i32 pad_x = 8;
            i32 meta_y = 30;
            ui_draw_msg_meta(ctx, node, pad_x, W - pad_x, meta_y, 11, 0u, 1u,
                             m_idx, avail, m_from, b1, m_ts);
            i32 sep_y = meta_y + 11;
            if (ctx->mode >= 3u) {
                for (i32 dx = pad_x; dx < W - pad_x; dx += 3) ui_cv_pset(ctx, dx, sep_y, ctx->fg);
            } else {
                ui_cv_hline(ctx, pad_x, W - pad_x, sep_y, ctx->cardbd);
            }

            i32 body_y = sep_y + 4;
            i32 avail_h = H - body_y - 3;
            i32 bx = pad_x + 6;
            i32 bw = W - pad_x - bx;
            u32 max_l2 = mc_udiv32((u32)(avail_h + 4), 18u);
            u32 max_l1 = mc_udiv32((u32)(avail_h + 3), 10u);
            if (max_l2 == 0u) max_l2 = 1u;
            if (max_l1 == 0u) max_l1 = 1u;

            u32 lines;
            i32 bar_h;
            const char *slice = ui_msg_slice_body(body);
            const char *next_p = NULL;
            if (g_ui_msg_scroll_off == 0u && ui_cv_fits_wrapped(slice, bw, 2u, max_l2)) {
                ctx->scale = 2;
                lines = ui_cv_draw_wrapped_page(ctx, bx, body_y, bw, 18u, max_l2, slice, 0u, &next_p);
                ctx->scale = 1;
                if (lines == 0u) lines = 1u;
                bar_h = (i32)(lines * 18u - 4u);
            } else {
                lines = ui_cv_draw_wrapped_page(ctx, bx, body_y, bw, 10u, max_l1, slice, 1u, &next_p);
                if (lines == 0u) lines = 1u;
                bar_h = (i32)(lines * 10u - 3u);
            }
            if (!s_ui_render_ro) {
                g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
            }
            if (bar_h > avail_h) bar_h = avail_h;
            ui_cv_fill_rect(ctx, pad_x, body_y, 2, bar_h, ctx->acc);
            return;
        }
        if (page == 3u) {
            char *p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            ctx->scale = 2;
            ui_cv_text_col(ctx, 14, 38, b1, ctx->acc);
            ctx->scale = 1;
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_right_col(ctx, W - 14, 43, b2, ctx->fg);
            p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
            p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
            p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
            ui_fmt_noise(b2, 0);
            ui_cv_kv_row(ctx, 14, W - 14, 64, b1, b2);
            ui_fmt_rssi_lbl(b1, node, 1);
            p = ui_fmt_u32(b2, node->rx_count);
            p = ui_fmt_cstr(p, " / ");
            ui_fmt_u32(p, node->tx_count);
            ui_cv_kv_row(ctx, 14, W - 14, 82, b1, b2);
            return;
        }
        if (page == 4u) {
            u32 st = ui_gps_info(node, b2);
            if (st == 1u || st == 3u) {
                ui_fmt_udeg(b1, node->lat_udeg);
                ctx->scale = 2;
                ui_cv_text_fg(ctx, 14, 38, b1);
                ui_fmt_udeg(b1, node->lon_udeg);
                ui_cv_text_fg(ctx, 14, 58, b1);
                ctx->scale = 1;
                ui_cv_sat(ctx, 14, 80, 14);
                ui_cv_text_col(ctx, 34, 84, b2, (st == 1u) ? ctx->acc : ctx->dim);
                ui_cv_hold_pill(ctx, W - 96, H - 38, 17, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            } else {
                ctx->scale = 2;
                ui_cv_text_fg(ctx, 14, 38, b2);
                ui_cv_text_col(ctx, 14, 58,
                               (st == 2u) ? "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB."
                                          : "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA",
                               ctx->dim);
                ctx->scale = 1;
                ui_cv_sat(ctx, 14, 82, 14);
                ui_cv_hold_pill(ctx, W - 96, H - 38, 17,
                                (st == 2u) ? "\xD0\x92\xD0\xBA\xD0\xBB GPS" : "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            }
            return;
        }
        if (page == UI_PAGE_COMP_OTA) {
            const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
            if (ota_state != OTA_UI_IDLE || (tp && *tp != 0)) {
                draw_large_body(ctx, node, is_comp, UI_PAGE_OTA_STATUS, ota_state, unread);
                return;
            }
            const char *top = NULL, *left = NULL, *right = NULL;
            u32 show = ui_ota_chk_info(&top, &left, &right);
            ctx->scale = 2;
            ui_cv_text_col(ctx, 14, sq ? 42 : 34, top, ctx->acc);
            ctx->scale = 1;
            if (left) {
                ui_cv_kv_row(ctx, 14, W - 14, sq ? 70 : 54, left, right);
                ui_cv_kv_row(ctx, 14, W - 14, sq ? 92 : 69, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            } else {
                ui_cv_kv_row(ctx, 14, W - 14, sq ? 74 : 60, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            }
            if (show) ui_cv_hold_pill(ctx, 14, H - 36, 16,
                                      (show == 2u) ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
                                                   : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C");
            return;
        }
        /* Advert (page 6) */
        ui_cv_icon_beacon(ctx, 34, 56, 16, 0);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, 66, 40, "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9");
        ui_cv_text_col(ctx, 66, 60, ui_adv_comp_sub(), ctx->dim);
        ctx->scale = 1;
        ui_cv_hold_pill(ctx, 66, H - 38, 17, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C");
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* Repeater Large */
    if (page == 0u) {
        char *p = ui_fmt_cstr(b1, "ID #"); ui_fmt_hex(p, node->pub_key, 2);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 14, sq ? 44 : 38, b1, ctx->acc);
        ctx->scale = 1;
        ui_cv_hline(ctx, 14, W - 14, sq ? 70 : 58, ctx->cardbd);
        ui_fmt_uptime(b2, node->uptime_ms);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 86 : 66, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 112 : 84, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
    } else if (page == 2u) {
        ui_fmt_u32(b2, node->rx_count);  ui_cv_kv_row(ctx, 14, (W >> 1) - 8, 40, "RX", b2);
        ui_fmt_u32(b2, node->tx_count);  ui_cv_kv_row(ctx, (W >> 1) + 6, W - 14, 40, "TX", b2);
        ui_fmt_u32(b2, node->fwd_count); ui_cv_kv_row(ctx, 14, (W >> 1) - 8, 62, "FWD", b2);
        ui_fmt_u32(b2, node->err_count); ui_cv_kv_row(ctx, (W >> 1) + 6, W - 14, 62, "CRC", b2);
        ui_fmt_airtime_val(b2);
        ui_cv_kv_row(ctx, 14, W - 14, 84, "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80", b2);
    } else if (page == 3u) {
        ui_fmt_freq_mhz(b1, node->radio.freq_hz);
        ctx->scale = 3;
        i32 ex = ui_cv_text_col(ctx, 14, sq ? 44 : 38, b1, ctx->acc);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, ex + 6, sq ? 51 : 45, "\xD0\x9C\xD0\x93\xD1\x86");
        ctx->scale = 1;
        char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
        p = ui_fmt_cstr(p, " \xC2\xB7 CR"); p = ui_fmt_u32(p, node->radio.cr);
        p = ui_fmt_cstr(p, " \xC2\xB7 BW "); ui_fmt_bw_khz(p, node->radio.bw_hz);
        ui_cv_text_fg(ctx, 14, sq ? 80 : 68, b1);
        p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
        ui_fmt_noise(b2, 1);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 104 : 86, b1, b2);
    } else {
        ui_fmt_powersave_val(b2, node);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 46 : 40, "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.", b2);
        ui_fmt_duty_val(b2);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 70 : 60, "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0", b2);
        ui_cv_hold_pill(ctx, 14, H - 36, 16, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
    }
#endif
}
#endif /* UI_HAS_LARGE */

/* ============================================================================
 * 3. Public Render Entrypoints
 * ============================================================================ */

static u32 ui_surface_supported(u8 mode) {
    if (mode == 0u) return UI_HAS_OLED ? 1u : 0u;
    if (mode == 1u) return UI_HAS_TFT160 ? 1u : 0u;
    if (mode >= 2u && mode <= 4u) return UI_HAS_LARGE ? 1u : 0u;
    return 0u;
}

static u32 ui_render_surface_impl(void *ui, const NodeState *node, u32 now_ms,
                                  u8 *buf, u32 mode_and_band, u32 read_only) {
    if (!ui || !node || !buf) return 0;

    u8 mode = (u8)(mode_and_band & 0xFFu);
    if (!ui_surface_supported(mode)) return 0;

    u8 *os_p = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
    u32 ota_state = os_p ? (u32)(*os_p) : 0u;
    /* Auto-clear transient OTA_UI_ERROR overlay after 15 s so screen never stays stuck */
    if (!read_only) {
        if (ota_state == OTA_UI_ERROR) {
            if (g_ui_ota_err_since_ms == 0u) {
                g_ui_ota_err_since_ms = now_ms ? now_ms : 1u;
            } else if (now_ms != 0u && (u32)(now_ms - g_ui_ota_err_since_ms) >= 15000u) {
                u32 *os32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_state);
                u32 *er32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
                if (os32) *os32 = OTA_UI_IDLE;
                if (er32) *er32 = 0u;
                g_ui_ota_err_since_ms = 0u;
                ota_state = OTA_UI_IDLE;
            }
        } else {
            g_ui_ota_err_since_ms = 0u;
        }
    }
    if (ota_state == OTA_UI_PROMPT) {
        u8 *dec_p = (u8 *)mc_weak_ptr((void *)&g_ui_ota_decision);
        if (dec_p && *dec_p == OTA_DECISION_ACCEPT) ota_state = OTA_UI_RECEIVING;
    }

    CvCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.buf = buf;
    ctx.mode = mode;
    ctx.scale = 1;

    switch (mode) {
        case 1: ctx.w = 160; ctx.h = 80;  ctx.stride = 320; break;
        case 2: ctx.w = 240; ctx.h = 135; ctx.stride = 480; break;
        case 3: ctx.w = 200; ctx.h = 200; ctx.stride = 25;  break;
        case 4: ctx.w = 250; ctx.h = 122; ctx.stride = 32;  break;
        default: ctx.w = 128; ctx.h = 64; ctx.stride = 0;   break;
    }
    ctx.xmax = ctx.w;

    u32 by0 = (mode_and_band >> 8) & 0xFFFu;
    u32 bh  = (mode_and_band >> 20) & 0xFFFu;
    if (bh == 0) bh = ctx.h;
    u32 by1 = by0 + bh;
    if (by1 > ctx.h) by1 = ctx.h;
    ctx.by0 = (u16)by0;
    ctx.by1 = (u16)by1;
    u32 band_rows = (by1 > by0) ? (by1 - by0) : 0u;

    /* Clear buffer */
    if (mode == 0u) {
        memset(buf, 0, 1024);
    } else if (mode < 3u) {
        memset(buf, 0, band_rows * ctx.stride);
    } else {
        memset(buf, 0xFF, band_rows * ctx.stride);
    }

    /* Check screen lit state (Power-Off, BLE PIN or OTA auto-wakes; read_only bypasses sleep) */
    u32 pwroff = (node->flags & NODE_FLAG_POWEROFF) ? 1u : 0u;
    const u32 *pin_act_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ble_pin_active);
    u32 pin_act = pin_act_p ? *pin_act_p : 0u;
    if (!read_only && !pwroff && !pin_act && ota_state == OTA_UI_IDLE) {
        u8 smode = ui_get_mode(ui);
        if (smode == UI_MODE_OFF) return 0;
        if (smode == UI_MODE_MANUAL) {
            if (ui_get_manoff(ui)) return 0;
            u32 lit = ui_get_lit(ui);
            if (ui_manual_expired(now_ms, lit)) {
                ui_set_manoff(ui, 1);
                return 0;
            }
        } else {
            if (ui_auto_expired(now_ms, ui_get_lit(ui))) return 0;
        }
    }

    /* Idle return to home after 60s (unsigned wrap-safe; skipped for read-only snapshot) */
    u32 page = ui_get_page(ui);
    if (!read_only && ota_state == OTA_UI_IDLE && ui_get_alert(ui) != 0xFEu && page != 0u) {
        u32 lp = ui_get_last_press(ui);
        u32 elapsed = now_ms - lp;
        if (elapsed >= UI_HOME_AFTER_MS && elapsed < 0x80000000u) {
            page = 0;
            ui_set_page(ui, 0);
        }
    }

#if defined(ROLE_COMPANION)
    u32 is_comp = 1u;
#elif defined(ROLE_REPEATER)
    u32 is_comp = 0u;
#else
    u32 is_comp = (node->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
#endif
    u32 pcnt = is_comp ? UI_COMP_PAGES : UI_RPTR_PAGES;

    if (pwroff) {
        page = UI_PAGE_POWEROFF;
    } else if (pin_act) {
        page = UI_PAGE_BLE_PIN;
    } else if (ota_state == OTA_UI_PROMPT) {
        page = UI_PAGE_OTA_PROMPT;
    } else if (ota_state != OTA_UI_IDLE || ui_get_alert(ui) == 0xFEu) {
        page = UI_PAGE_OTA_STATUS;
    } else if (page >= pcnt) {
        page = 0;
    }

    if (!read_only && (!is_comp || page != 1u)) {
        g_ui_msg_idx = 0u;
        g_ui_msg_scroll_off = 0u;
        g_ui_msg_next_off = 0u;
    }

    /* On T096 the badge reflects pending transfers, not local history size. */
    u32 unread = ui_get_unread(ui);
#if !defined(ROLE_REPEATER)
    if (is_comp) {
#ifdef MC_COMP_T096_BADGE
        if (!read_only && page == 1u) mc_companion_ui_mark_seen();
        unread = mc_companion_ui_pending_messages();
        if (!read_only) ui_set_unread(ui, (u8)unread); /* Bounded by COMP_MSGQ_SLOTS. */
#else
        const u32 *mcp = (const u32 *)mc_weak_ptr((void *)&g_ui_msg_count);
        if (mcp) {
            u32 total_m = *mcp;
            u32 seen = g_ui_msg_seen;
            if (seen > total_m) seen = 0;
            if (!read_only) {
                if (page == 1u) seen = total_m;
                g_ui_msg_seen = seen;
            }
            unread = total_m - seen;
            if (unread > 9999u) unread = 9999u;
            if (!read_only) ui_set_unread(ui, (u8)(unread > 255u ? 255u : unread));
        }
#endif
    }
#endif
    s_ui_render_ro = (u8)(read_only ? 1u : 0u);

    /* Setup palette */
#if UI_HAS_COLOR_TFT
    if (mode == 1u || mode == 2u) {
        ctx.fg = COL_TFT_FG;
        ctx.bg = COL_TFT_BG;
        ctx.dim = COL_TFT_DIM;
        ctx.cardbg = COL_TFT_CARDBG;
        ctx.cardbd = COL_TFT_CARDBD;
        ctx.acc = is_comp ? COL_TFT_COMP : COL_TFT_RPTR;
        if (page == UI_PAGE_OTA_STATUS || page == UI_PAGE_OTA_PROMPT) {
            ctx.acc = (ota_state == OTA_UI_ERROR) ? COL_TFT_RED : COL_TFT_AMBER;
        } else if (page == UI_PAGE_POWEROFF) {
            ctx.acc = COL_TFT_RED;
        }
        ui_cv_fill_rect(&ctx, 0, 0, ctx.w, ctx.h, COL_TFT_BG);
    } else
#endif
    {
        ctx.fg = 1; ctx.bg = 0; ctx.acc = 1; ctx.dim = 1; ctx.cardbg = 0; ctx.cardbd = 1;
    }

    char vbuf[24];
    u16 batt = node->batt_mv;

    if (mode == 0u) {
#if UI_HAS_OLED
        /* OLED 128x64 header */
        if (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) {
            ui_cv_icon_ble(&ctx, batt ? 90 : 120, 0, 0);
        }
        if (batt) {
            ui_fmt_volts(vbuf, batt, 0);
            ui_cv_right_col(&ctx, 127, 2, vbuf, 1);
        }
        const char *title = ui_resolve_title(node, is_comp, page);
        u16 txmax = (is_comp && page < UI_PAGE_OTA_STATUS) ? 88u : 96u;
        if (!batt) txmax += 28u;
        ctx.xmax = txmax;
        ui_cv_text_fg(&ctx, 1, 2, title);
        ctx.xmax = 128;

        ui_cv_hline(&ctx, 0, 128, 10, 1);
        if (page < UI_PAGE_OTA_STATUS) {
            i32 x0 = (i32)mc_udiv32(page << 7, pcnt);
            i32 x1 = (i32)mc_udiv32((page + 1u) << 7, pcnt);
            ui_cv_hline(&ctx, x0, x1, 11, 1);
        }
        draw_oled_body(&ctx, node, is_comp, page, ota_state, unread);
#endif
    } else if (mode == 1u) {
#if UI_HAS_TFT160
        /* TFT 160x80 header */
        ui_cv_fill_rect(&ctx, 0, 0, 160, 14, COL_TFT_HDR);
        ui_cv_hline(&ctx, 0, 160, 14, COL_TFT_CARDBD);
        i32 bx0 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32(page * 160u, pcnt) : 0;
        i32 bx1 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32((page + 1u) * 160u, pcnt) : 160;
        ui_cv_hline(&ctx, bx0, bx1, 14, ctx.acc);
        ui_cv_hline(&ctx, bx0, bx1, 15, ctx.acc);

        if (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) {
            ui_cv_icon_ble(&ctx, batt ? 118 : 149, 2, 0);
        }
        if (batt) {
            ui_fmt_volts(vbuf, batt, 0);
            ui_cv_right_col(&ctx, 156, 3, vbuf, ctx.fg);
        }
        const char *title = ui_resolve_title(node, is_comp, page);
        u16 txmax = (is_comp && page < UI_PAGE_OTA_STATUS) ? 115u : 124u;
        if (!batt) txmax += 28u;
        ctx.xmax = txmax;
        ui_cv_text_fg(&ctx, 4, 3, title);
        ctx.xmax = 160;

        draw_tft160_body(&ctx, node, is_comp, page, ota_state, unread);
#endif
    } else {
#if UI_HAS_LARGE
        /* Large surfaces (240x135 TFT, 200x200 / 250x122 EPD) header */
        i32 W = (i32)ctx.w;
        if (mode == 2u) ui_cv_fill_rect(&ctx, 0, 0, W, 22, COL_TFT_HDR);
        u32 dcol = (mode == 2u) ? COL_TFT_CARDBD : ctx.fg;
        ui_cv_hline(&ctx, 0, W, 22, dcol);
        ui_cv_hline(&ctx, 0, W, 23, dcol);

        i32 bx0 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32(page * (u32)W, pcnt) : 0;
        i32 bx1 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32((page + 1u) * (u32)W, pcnt) : W;
        ui_cv_hline(&ctx, bx0, bx1, 24, ctx.acc);
        ui_cv_hline(&ctx, bx0, bx1, 25, ctx.acc);

        if (batt) {
            ui_fmt_volts(vbuf, batt, 0);
            ctx.scale = 2;
            ui_cv_right_col(&ctx, W - 6, 4, vbuf, ctx.fg);
            ctx.scale = 1;
        }
        if (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) {
            ui_cv_icon_ble(&ctx, batt ? (W - 78) : (W - 20), 3, 1);
        }
        const char *title = ui_resolve_title(node, is_comp, page);
        i32 txmax = (is_comp && page < UI_PAGE_OTA_STATUS) ? (W - 82) : (W - 64);
        if (!batt) txmax += 58;
        ctx.xmax = (u16)txmax;
        ctx.scale = 2;
        ui_cv_text_fg(&ctx, 6, 4, title);
        ctx.scale = 1;
        ctx.xmax = (u16)W;

        draw_large_body(&ctx, node, is_comp, page, ota_state, unread);
#endif
    }

    s_ui_render_ro = 0u;
    return 1;
}

u32 mc_ui_render_surface(void *ui, const NodeState *node, u32 now_ms,
                         u8 *buf, u32 mode_and_band) {
    return ui_render_surface_impl(ui, node, now_ms, buf, mode_and_band, 0u);
}

u32 mc_ui_render_last_band(u32 mode, u32 band_y0, u32 band_h, u8 *buf) {
    u32 mab = (mode & 0xFFu) | ((band_y0 & 0xFFFu) << 8) | ((band_h & 0xFFFu) << 20);
    return mc_ui_render_surface(g_ui_last_st, g_ui_last_node, g_ui_last_ms, buf, mab);
}

void mc_ui_get_snapshot(const NodeState *node, UiScreenSnapshot *out) {
    memset(out, 0, sizeof(*out));
    const NodeState *nd = node ? node : g_ui_last_node;
    void *ui = g_ui_last_st;
    u32 now_ms = nd ? nd->uptime_ms : g_ui_last_ms;
    if (now_ms == 0u) now_ms = g_ui_last_ms;
    out->now_ms = now_ms;

    u32 is_comp = (nd && nd->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
    u32 pcnt = is_comp ? UI_COMP_PAGES : UI_RPTR_PAGES;
    out->is_comp  = (u8)is_comp;
    out->page_cnt = (u8)pcnt;

    const u8  *os_p  = (const u8  *)mc_weak_ptr((void *)&g_ui_ota_state);
    const u32 *er_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
    const u32 *dn_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_done);
    const u32 *tt_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
#if !defined(ROLE_REPEATER)
    const u8  *ck_p  = (const u8  *)mc_weak_ptr((void *)&g_ui_ota_chk);
#endif
    const u32 *pa_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ble_pin_active);
    u32 ota_st = os_p ? (u32)(*os_p) : 0u;
    u32 pin_act = (pa_p && *pa_p != 0u) ? 1u : 0u;

    out->ota_state = (u8)ota_st;
    out->ota_err   = er_p ? (u8)(*er_p) : 0u;
#if !defined(ROLE_REPEATER)
    out->ota_chk   = ck_p ? *ck_p : 0u;
#endif
    out->ota_done  = dn_p ? *dn_p : 0u;
    out->ota_total = tt_p ? *tt_p : 0u;
    out->pin_act   = (u8)pin_act;

    u32 page = 0u;
    u32 on = 1u;
    u32 pwroff = (nd && (nd->flags & NODE_FLAG_POWEROFF)) ? 1u : 0u;
    if (ui) {
        out->has_st  = 1u;
        out->ui_mode = ui_get_mode(ui);
        out->unread  = ui_get_unread(ui);
#ifdef MC_COMP_T096_BADGE
        if (is_comp) out->unread = (u8)mc_companion_ui_pending_messages();
#endif
        page         = ui_get_page(ui);
        if (!pwroff && !pin_act && ota_st == OTA_UI_IDLE) {
            if (out->ui_mode == UI_MODE_OFF) {
                on = 0u;
            } else if (out->ui_mode == UI_MODE_MANUAL) {
                u32 lit = ui_get_lit(ui);
                if (ui_get_manoff(ui) || ui_manual_expired(now_ms, lit)) on = 0u;
            } else {
                if (ui_auto_expired(now_ms, ui_get_lit(ui))) on = 0u;
            }
        }
    }
    if (pwroff) page = UI_PAGE_POWEROFF;
    else if (pin_act) page = UI_PAGE_BLE_PIN;
    else if (ota_st == OTA_UI_PROMPT) page = UI_PAGE_OTA_PROMPT;
    else if (ota_st != OTA_UI_IDLE || (ui && ui_get_alert(ui) == 0xFEu)) page = UI_PAGE_OTA_STATUS;
    else if (page >= pcnt) page = 0u;

    out->page      = (u8)page;
    out->screen_on = (u8)on;
}

u32 mc_ui_remote_render_band(const NodeState *node, u32 mode, u32 band_y0, u32 band_h, u8 *buf) {
    const NodeState *nd = node ? node : g_ui_last_node;
    if (!nd || !buf) return 0u;
    if (!ui_surface_supported((u8)mode)) return 0u;

    /* Copy live UiState onto stack and render read-only so remote snapshots
     * NEVER mutate page, sleep timer, history index, or unread/seen counters. */
#if defined(ARCH_ARM)
    UiStateArm snap_st;
#elif defined(ARCH_RV32)
    UiStateRv32 snap_st;
#else
    UiStateXt snap_st;
#endif
    if (g_ui_last_st) {
        memcpy(&snap_st, g_ui_last_st, sizeof(snap_st));
    } else {
        memset(&snap_st, 0, sizeof(snap_st));
    }
    u32 now_ms = nd->uptime_ms ? nd->uptime_ms : g_ui_last_ms;
    u32 mab = (mode & 0xFFu) | ((band_y0 & 0xFFFu) << 8) | ((band_h & 0xFFFu) << 20);
    return ui_render_surface_impl(&snap_st, nd, now_ms, buf, mab, 1u);
}

void mc_ui_remote_ctl_action(const NodeState *node, u32 action, u32 arg) {
    void *ui = g_ui_last_st;
    const NodeState *nd = node ? node : g_ui_last_node;
    u32 now_ms = nd ? nd->uptime_ms : g_ui_last_ms;
    u32 is_comp = (nd && nd->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
    u32 pcnt = is_comp ? UI_COMP_PAGES : UI_RPTR_PAGES;

    if (action == 3u) { /* clear OTA error/overlay */
        u32 *os32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_state);
        u32 *er32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
        u32 *dc32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_decision);
        if (os32) *os32 = OTA_UI_IDLE;
        if (er32) *er32 = 0u;
        if (dc32) *dc32 = 0u;
        g_ui_ota_err_since_ms = 0u;
    }
    if (ui) {
        u32 timeout = ui_get_timeout(ui);
        if (action == 1u) { /* next page */
            u8 p = (u8)(ui_get_page(ui) + 1u);
            if (p >= pcnt) p = 0u;
            ui_set_page(ui, p);
        } else if (action == 2u) { /* prev page */
            u8 cur = ui_get_page(ui);
            u8 p = (u8)((cur == 0u) ? (pcnt - 1u) : (cur - 1u));
            ui_set_page(ui, p);
        } else if (action == 4u && arg < pcnt) { /* set page */
            ui_set_page(ui, (u8)arg);
        }
        /* Wake display so physical screen reflects remote action */
        ui_set_manoff(ui, 0u);
        ui_set_waking(ui, 0u);
        ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
        ui_set_last_press(ui, now_ms);
    }
    void (*dirty_fn)(void) = (void (*)(void))mc_weak_ptr((void *)app_ui_mark_dirty);
    if (dirty_fn) dirty_fn();
}

#if defined(ARCH_RV32)
u32 mc_ui_render(void *ui, const NodeState *node, u8 *fb) {
    u32 now_ms = ui ? ((const UiStateRv32 *)ui)->last_now : 0u;
    g_ui_last_st = ui;
    g_ui_last_node = node;
    g_ui_last_ms = now_ms;
    return mc_ui_render_surface(ui, node, now_ms, fb, 0u);
}
#else
u32 mc_ui_render(void *ui, const NodeState *node, u32 now_ms, u8 *fb) {
    g_ui_last_st = ui;
    g_ui_last_node = node;
    g_ui_last_ms = now_ms;
    return mc_ui_render_surface(ui, node, now_ms, fb, 0u);
}
#endif
