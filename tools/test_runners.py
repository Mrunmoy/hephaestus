#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Unit tests for Hephaestus emulation and hardware runner utilities."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import run_emulation
import run_pynq_hw
import run_stm32_hw


class RunnerUtilitiesTest(unittest.TestCase):
    def test_parse_msos_output_renode_pass(self) -> None:
        sample = (
            "[17:33:58] [INFO] usart1: MSOS_CASE:stm32f207:usart1-console:PASS\n"
            "[17:33:58] [INFO] usart1: MSOS_METRIC:stm32f207:tim2_nvic_irqs=5:irqs\n"
            "[17:33:58] [INFO] usart1: MSOS_CASE:stm32f207:tim2-nvic-irq:PASS\n"
            "[17:33:58] [INFO] usart1: MSOS_SUMMARY:stm32f207:pass=2:total=2:result=PASS\n"
        )
        res = run_emulation.parse_msos_output(sample, engine="renode", target="stm32f207")
        self.assertTrue(res.effective_pass)
        self.assertEqual(res.reported_pass, 2)
        self.assertEqual(res.metrics["tim2_nvic_irqs"], ("5", "irqs"))

    def test_parse_msos_output_qemu_modeled_subset_and_unexpected_fail(self) -> None:
        sample_ok = (
            "MSOS_CASE:zynq-emu:uart0-console:PASS\n"
            "MSOS_CASE:zynq-emu:gpio-mio:FAIL\n"
            "MSOS_SUMMARY:zynq-emu:pass=1:total=2:result=FAIL\n"
        )
        res_ok = run_emulation.parse_msos_output(
            sample_ok,
            engine="qemu",
            target="zynq7000",
            allowed_unmodeled_failures={"gpio-mio"},
        )
        self.assertTrue(res_ok.effective_pass)

        sample_bad = (
            "MSOS_CASE:zynq-emu:uart0-console:FAIL\n"
            "MSOS_CASE:zynq-emu:gpio-mio:FAIL\n"
            "MSOS_SUMMARY:zynq-emu:pass=0:total=2:result=FAIL\n"
        )
        res_bad = run_emulation.parse_msos_output(
            sample_bad,
            engine="qemu",
            target="zynq7000",
            allowed_unmodeled_failures={"gpio-mio"},
        )
        self.assertFalse(res_bad.effective_pass)

    def test_find_pynq_uart_port_selects_ft2232_channel_b_only(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            # Digilent FT232H (0403:6014 if00) should NOT be selected.
            dev2 = root / "usb1/1-1"
            (dev2 / "1-1:1.0/tty/ttyUSB2").mkdir(parents=True)
            (dev2 / "idVendor").write_text("0403\n", encoding="utf-8")
            (dev2 / "idProduct").write_text("6014\n", encoding="utf-8")
            (dev2 / "1-1:1.0/bInterfaceNumber").write_text("00\n", encoding="utf-8")

            # TUL PYNQ-Z2 FT2232HQ Channel B (0403:6010 if01) MUST be selected.
            dev1 = root / "usb1/1-2"
            (dev1 / "1-2:1.1/tty/ttyUSB1").mkdir(parents=True)
            (dev1 / "idVendor").write_text("0403\n", encoding="utf-8")
            (dev1 / "idProduct").write_text("6010\n", encoding="utf-8")
            (dev1 / "1-2:1.1/bInterfaceNumber").write_text("01\n", encoding="utf-8")

            sys_tty = root / "class_tty"
            sys_tty.mkdir()
            (sys_tty / "ttyUSB2").symlink_to(dev2 / "1-1:1.0/tty/ttyUSB2")
            (sys_tty / "ttyUSB1").symlink_to(dev1 / "1-2:1.1/tty/ttyUSB1")

            found = run_pynq_hw.find_pynq_uart_port(str(sys_tty / "ttyUSB*"))
            self.assertEqual(found, "/dev/ttyUSB1")

    def test_detect_stm32_probe_usb(self) -> None:
        no_stm = "Bus 001 Device 012: ID 0403:6010 Future Technology Devices\n"
        self.assertEqual(run_stm32_hw.detect_stm32_probe_usb(no_stm), [])

        with_st = "Bus 001 Device 019: ID 0483:3748 STMicroelectronics ST-LINK/V2\n"
        self.assertEqual(run_stm32_hw.detect_stm32_probe_usb(with_st), ["stlink-v2"])


if __name__ == "__main__":
    unittest.main()
