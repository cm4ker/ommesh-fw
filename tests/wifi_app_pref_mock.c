/* Model only the companion preferences for the standalone Wi-Fi runtime suite. */
#include "mc_core.h"

CliPrefs g_cli_prefs;
u8 g_rptr_wifi_ssid[36] = "test-sta";
u8 g_rptr_wifi_pwd[68];
u32 g_rptr_wifi_en = 1u;

void test_set_wifi_app_rs(u32 enabled) {
    g_cli_prefs.wifi_app_rs = enabled ? 1u : 0u;
}
