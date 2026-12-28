"""Run real companion alert protocol/core, hardware PWM/LEDC MMIO, and mock flash
across ALL 10 supported boards (ARM nRF52840, Xtensa ESP32-S3, RV32 ESP32-C6) in QEMU."""
from pathlib import Path
import toolchain

root = Path(__file__).resolve().parents[1]

ARM_BOARDS = ("t096", "t114", "promicro", "t-echo", "mesh-pocket")
XTENSA_BOARDS = ("heltec-v3", "heltec-v4", "heltec-v4-r8", "t3s3", "heltec-paper")
RV32_BOARDS = ("xiao-c6",)


def run_board(arch: str, board: str) -> None:
    def modules(sub):
        return toolchain.list_arch_sources(arch, sub)

    radio = "lr2021" if arch == "rv32" else "sx1262"
    src = [
        *modules("crypto"), *modules("core"), *modules("proto"),
        *modules("ota"), *modules("runtime"),
        toolchain.resolve_module_source(arch, "radio", radio),
        "src/hal/alert_pwm.c", "tests/mock_hal.c",
        f"tests/crt0_{arch}.S", "tests/test_runtime.c",
    ]
    if arch == "arm":
        src += ["tests/mock_softdevice_alert_notify.S", "tests/test_comp_alerts.c"]
    else:
        src += ["tests/test_comp_alerts_esp.c"]

    macro = f"TARGET_BOARD_{board.upper().replace('-', '_')}=1"
    elf = root / "build" / "comp-alerts" / board / "suite.elf"
    toolchain.build_qemu_elf(
        arch, src, elf,
        defines=["ROLE_COMPANION=1", macro, *toolchain.board_cap_defines(board), "MC_ALERT_TEST_REGS=1"],
    )
    result = toolchain.run_qemu_capture(arch, elf)
    print(f"{board} ({arch}):\n{result.stdout}{result.stderr}", end="", flush=True)
    if result.returncode:
        raise SystemExit(result.returncode)


for b in ARM_BOARDS:
    run_board("arm", b)
for b in XTENSA_BOARDS:
    run_board("xtensa", b)
for b in RV32_BOARDS:
    run_board("rv32", b)
print("ALL 11 BOARDS COMP-ALERTS QEMU TESTS PASSED!")
