"""Build and run the serial branch of src/main.c against both MDI APIs."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
MODUS = ROOT / "modus/src"


class UartShellTests(unittest.TestCase):
    def run_host(self, *options):
        with tempfile.TemporaryDirectory(prefix="uart_shell_") as tmp:
            work = Path(tmp)
            (work / "peripheral.h").write_text("void peripheral_Init(void);\n")
            (work / "perf_counter.h").write_text(
                "typedef int fsm_rt_t;\n#define perfc_init(x) ((void)(x))\n"
            )
            exe = work / "uart_shell.exe"
            includes = [work, ROOT, MODUS, MODUS / "mdebug", MODUS / "arch",
                        MODUS / "utilities", ROOT / "modus/lib/plooc"]
            subprocess.run([
                os.environ.get("HOST_CC", "gcc"), "-std=c11", "-Wall", "-Wextra",
                "-Werror", "-DMODUS_ENABLE=1", "-DUSERCONFIG_MSHELL_ON_SERIAL=1",
                "-DMSHELL_USE_RTT_DEFAULT=0", *(f"-I{p}" for p in includes),
                *options, Path(__file__).with_name("uart_shell_host.c"),
                MODUS / "mdebug/mshell.c", MODUS / "mdebug/mshell_parse.c",
                MODUS / "utilities/mringbuf.c", "-o", exe,
            ], cwd=ROOT, check=True)
            subprocess.run([exe], cwd=work, check=True, timeout=10)

    def test_static_uart(self):
        self.run_host("-DMDI_MAIN_STREAM_RESOURCE=board_stream",
                      "-Iperipheral/template", "peripheral/template/mdi/state.c")

    def test_legacy_uart(self):
        self.run_host("-Iperipheral/ch592")


if __name__ == "__main__":
    unittest.main()
