#ifndef MC_CPU_FREQ_H
#define MC_CPU_FREQ_H

#include "mc_types.h"

#if defined(ARCH_XTENSA) && (defined(ROLE_REPEATER) || defined(MC_CPU_FREQ_TEST))
#define MC_HAS_CPU_FREQ 1

/* Preserve the entire token. In particular, never truncate a large integer to u8. */
static inline int mc_cpu_freq_parse(const u8 *arg, u32 len) {
    if (mc_str_eq(arg, len, "auto")) return 0;
    if (mc_str_eq(arg, len, "80"))   return 80;
    if (mc_str_eq(arg, len, "160"))  return 160;
    if (mc_str_eq(arg, len, "240"))  return 240;
    return -1;
}

u32  hal_cpu_freq_get(void);
u32  mc_cpu_freq_mode(void);
bool mc_cpu_freq_apply(u32 mhz, i32 temp_dc);
bool mc_cpu_freq_guard(i32 temp_dc);
void hal_cpu_wifi_clock(u32 awake);
void mc_cpu_freq_prepare_reboot(void);
void mc_cpu_freq_boot(i32 temp_dc);
#else
#define MC_HAS_CPU_FREQ 0
static inline u32 mc_cpu_freq_mode(void) { return 0u; }
#endif

#endif
