"""Exercise the T096 inbox and real display renderer under ARM QEMU."""
from pathlib import Path
import toolchain

root = Path(__file__).resolve().parents[1]
sources = []
for group in ("crypto", "core", "proto", "ota", "runtime"):
    sources.extend(toolchain.list_arch_sources("arm", group))
sources.extend([
    toolchain.resolve_module_source("arm", "radio", "sx1262"),
    "src/hal/alert_pwm.c", "tests/mock_hal.c", "tests/crt0_arm.S", "tests/test_runtime.c",
    "tests/test_t096_inbox_badge.c",
])
elf = root / "build" / "t096-inbox-test" / "suite.elf"
toolchain.build_qemu_elf("arm", sources, elf,
                         defines=["ROLE_COMPANION=1", "TARGET_BOARD_T096=1", *toolchain.board_cap_defines("t096"), "MC_ALERT_TEST_REGS=1"])
result = toolchain.run_qemu_capture("arm", elf)
print(result.stdout + result.stderr, end="")
raise SystemExit(result.returncode)
