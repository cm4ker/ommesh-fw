/* ============================================================================
 * nRF52840 in-place updater (arch/arm/hal/ota_sram.S): full copy and resume after a
 * power loss at any point of the copy (QEMU, no hardware).
 * ============================================================================ */
#include "test_harness.h"

#define APP   0x30026000u
#define STAGE 0x30060000u
#define PAGES 5u
#define LEN   (PAGES * 4096u - 100u)     /* the last page is only partly used */

extern void ota_test_apply(u32 len, u32 stage);
extern void ota_test_call(u32 entry);
u32 ota_test_stop;

static u32 map_at(u32 addr, u32 len) {
    register u32 r0 __asm__("r0") = addr;
    register u32 r1 __asm__("r1") = len;
    register u32 r2 __asm__("r2") = 7u;     /* PROT_READ | PROT_WRITE | PROT_EXEC */
    register u32 r3 __asm__("r3") = 0x32u;  /* MAP_PRIVATE | MAP_FIXED | MAP_ANONYMOUS */
    register u32 r4 __asm__("r4") = 0xFFFFFFFFu;
    register u32 r5 __asm__("r5") = 0u;
    register u32 r7 __asm__("r7") = 192u;   /* __NR_mmap2 */
    __asm__ volatile("svc #0" : "+r"(r0) : "r"(r1), "r"(r2), "r"(r3), "r"(r4), "r"(r5), "r"(r7) : "memory");
    return r0;
}

static u32 w(u32 addr) { return *(volatile u32 *)(uintptr_t)addr; }

static void check_installed(const char *what) {
    CHECK(memcmp((const void *)(uintptr_t)APP, (const void *)(uintptr_t)STAGE, PAGES * 4096u) == 0, what);
}

int test_main(void) {
    CHECK_EQ(map_at(0x30000000u, 0x100000u), 0x30000000u, "map_flash");
    CHECK_EQ(map_at(0x20030000u, 0x10000u), 0x20030000u, "map_ram");
    CHECK_EQ(map_at(0x40010000u, 0x10000u), 0x40010000u, "map_periph");
    *(volatile u32 *)(uintptr_t)0x4001E400u = 1u;   /* NVMC READY */

    u8 *app = (u8 *)(uintptr_t)APP, *stage = (u8 *)(uintptr_t)STAGE;
    for (u32 i = 0; i < PAGES * 4096u; i++) stage[i] = (u8)(i * 7u + (i >> 8));
    wr_le32(stage, 0x20020000u);
    memset(app, 0x11, 0x20000u);

    ota_test_apply(LEN, STAGE);
    check_installed("ota_sram_full_copy");
    CHECK_EQ(app[PAGES * 4096u], 0x11u, "ota_sram_next_page_untouched");
    CHECK_EQ(w(0x4001E504u), 0u, "ota_sram_nvmc_read_only");
    CHECK_EQ(w(0x4001E508u), APP, "ota_sram_page0_erased_last");
    t_pass("ota_sram_full_copy");

    /* Power is lost right after the updater replaced page 0 with its resume stub */
    static u8 stub[4096];
    memset(app, 0xFF, 4096u);
    ota_test_stop = 1u;
    ota_test_apply(LEN, STAGE);
    ota_test_stop = 0u;
    memcpy(stub, app, sizeof(stub));
    CHECK(memcmp(stub, stage, 4096u) != 0, "ota_sram_page0_is_stub");
    for (u32 done = 1u; done <= PAGES; done++) {
        /* Power was lost after (done - 1) whole pages plus half a page were copied */
        memcpy(app, stub, sizeof(stub));
        memset(app + 4096u, 0xFF, (PAGES - 1u) * 4096u);
        memcpy(app + 4096u, stage + 4096u, (done - 1u) * 4096u);
        if (done < PAGES) memcpy(app + done * 4096u, stage + done * 4096u, 2048u);
        memset((void *)(uintptr_t)0x20030000u, 0xA5, 0x1000u);
        /* The bootloader loads SP and jumps to the reset vector */
        CHECK_EQ(w(APP), 0x20040000u, "ota_sram_stub_sp");
        ota_test_call(w(APP + 4u));
        check_installed("ota_sram_resumed");
        CHECK_EQ(app[PAGES * 4096u], 0x11u, "ota_sram_resume_next_page_untouched");
    }
    t_pass("ota_sram_resume_after_power_loss");
    return 0;
}
