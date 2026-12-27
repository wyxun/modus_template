"""Exercise the checked-out AT32F407 stream against the vendor register types."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]


class F407DmaTests(unittest.TestCase):
    def test_rx(self):
        board = ROOT / "peripheral/at32f407"
        lib = ROOT / "vendor/cortex-m/AT32F403A_407_Firmware_Library"
        src = ROOT / "modus/src"
        init = (board / "port_sys.c").read_text(encoding="utf-8")
        self.assertIn("nvic_irq_enable(USART2_IRQn, 8, 0)", init)
        with tempfile.TemporaryDirectory(prefix="f407_dma_") as tmp:
            work = Path(tmp)
            (work / "at32f403a_407.h").write_text(
                "#pragma once\n#include <stdint.h>\n#define __IO volatile\n"
                "typedef enum { FALSE, TRUE } confirm_state;\n"
                "typedef enum { RESET, SET } flag_status;\n"
            )
            it = (ROOT / "target/at32f407/at32f407_it.c").read_text(encoding="utf-8")
            uart = it.index("void USART2_IRQHandler(void)")
            boot = init.index("static void halusart2_Init(void)")
            (work / "rx_irq.inc").write_text(
                it[it.index("void DMA1_Channel3_IRQHandler(void)"):
                   it.index("void DMA1_Channel4_IRQHandler(void)")]
                + it[uart:it.index("}", uart) + 1] + "\n"
                + init[boot:init.index("\n}", boot) + 2] + "\n", encoding="utf-8"
            )
            exe = work / "f407_dma.exe"
            includes = (work, board, lib / "libraries/drivers/inc", src, src / "utilities")
            subprocess.run([
                os.environ.get("HOST_CC", "gcc"), "-std=c11", "-Os", "-Wall",
                "-Wextra", "-Werror", "-Wno-pointer-to-int-cast",
                *(f"-I{p}" for p in includes), Path(__file__).with_name("f407_dma_host.c"),
                src / "utilities/mringbuf.c", "-o", exe,
            ], cwd=ROOT, check=True)
            subprocess.run([exe], cwd=work, check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
