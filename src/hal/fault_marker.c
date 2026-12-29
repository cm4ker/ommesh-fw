/* One retained record, best effort across soft reset. Not durable storage. */
#include "mc_fault_marker.h"

extern void hal_serial_write(const u8 *buf, u32 len);
volatile u32 g_fault_marker[4] __attribute__((section(".noinit"), aligned(4)));
#define FAULT_MAGIC 0x46554c54u
#if defined(ARCH_ARM)
# define FIRST "[BOOT] last fault pc="
# define SECOND " lr="
# define THIRD " exc_return="
#elif defined(ARCH_RV32)
# define FIRST "[BOOT] last fault mepc="
# define SECOND " mcause="
# define THIRD " mtval="
#elif defined(ARCH_XTENSA)
# define FIRST "[BOOT] last fault epc1="
# define SECOND " exccause="
# define THIRD " excvaddr="
#else
#error "Unsupported fault marker architecture"
#endif
#define HEX8 "00000000"

static void put_hex8(u8 *out, u32 value) {
    for (u32 n = 0; n < 8; n++) {
        u32 v = (value >> (28u - 4u * n)) & 15u;
        out[n] = (u8)(v < 10u ? '0' + v : 'a' + v - 10u);
    }
}

static void report_record(void) {
    /* Template determines both the array extent and each fixed-width field. */
    u8 line[] = FIRST HEX8 SECOND HEX8 THIRD HEX8 "\r\n";
    put_hex8(line + sizeof(FIRST) - 1, g_fault_marker[1]);
    put_hex8(line + sizeof(FIRST HEX8 SECOND) - 1, g_fault_marker[2]);
    put_hex8(line + sizeof(FIRST HEX8 SECOND HEX8 THIRD) - 1, g_fault_marker[3]);
    hal_serial_write(line, sizeof(line) - 1);
    /* A void serial write does not prove a USB host was connected. Do not consume it. */
}

void mc_fault_marker_report(void) {
    if (g_fault_marker[0] == FAULT_MAGIC) report_record();
}

bool mc_fault_marker_local_command(const u8 *line, u32 len) {
    if (mc_str_eq(line, len, "$OMMESH,FAULT")) {
#if defined(ARCH_XTENSA) && (defined(TARGET_BOARD_HELTEC_V4) || defined(TARGET_BOARD_HELTEC_V4_R8) || \
                             defined(TARGET_BOARD_HELTEC_V3) || defined(TARGET_BOARD_HELTEC_PAPER) || \
                             defined(TARGET_BOARD_T3S3))
        /* S3 RTC_CNTL_RESET_STATE_REG, RESET_CAUSE_PROCPU[5:0]. */
        u8 why[] = "[RESET] " HEX8 "\r\n";
        put_hex8(why + 8, *(volatile const u32 *)0x60008038u & 0x3fu);
        hal_serial_write(why, sizeof(why) - 1);
#endif
        if (g_fault_marker[0] == FAULT_MAGIC) report_record();
        else {
            static const u8 none[] = "[BOOT] no retained fault\r\n";
            hal_serial_write(none, sizeof(none) - 1);
        }
        return true;
    }
    if (mc_str_eq(line, len, "$OMMESH,CLEARFAULT")) {
        g_fault_marker[0] = 0;
        static const u8 cleared[] = "[BOOT] fault record cleared\r\n";
        hal_serial_write(cleared, sizeof(cleared) - 1);
        return true;
    }
    return false;
}
