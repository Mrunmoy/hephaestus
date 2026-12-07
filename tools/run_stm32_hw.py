#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Reusable STM32 hardware flash + UART validation runner (Pending-HW when detached)."""

from __future__ import annotations

import argparse
import glob
import json
import os
import select
import shutil
import subprocess
import sys
import time
from pathlib import Path

from run_pynq_hw import configure_raw_serial, find_openocd, parse_hw_output, SUMMARY_RE


STM32_TARGETS = {
    "stm32f207": (
        "stm32f207zgt6",
        "build/hw-stm32f207zgt6/hw_tests/hephaestus_stm32f207_hw_suite.elf",
        "target/stm32f2x.cfg",
    ),
    "stm32f407": (
        "stm32f407zgt6",
        "build/hw-stm32f407zgt6/hw_tests/hephaestus_stm32f407_hw_suite.elf",
        "target/stm32f4x.cfg",
    ),
    "stm32h743": (
        "stm32h743iit6",
        "build/hw-stm32h743iit6/hw_tests/hephaestus_stm32h743_hw_suite.elf",
        "target/stm32h7x.cfg",
    ),
}


def detect_stm32_probe_usb(lsusb_output: str | None = None) -> list[str]:
    """Return list of attached STM32-compatible debug/DFU USB VID:PID signatures."""
    if lsusb_output is None:
        if not shutil.which("lsusb"):
            return []
        proc = subprocess.run(["lsusb"], capture_output=True, text=True)
        lsusb_output = proc.stdout or ""

    known = {
        "0483:3748": "stlink-v2",
        "0483:374b": "stlink-v2-1",
        "0483:374e": "stlink-v3",
        "0483:374f": "stlink-v3",
        "0483:df11": "stm32-dfu",
        "1366:": "jlink",
        "0d28:0204": "daplink",
    }
    detected: list[str] = []
    for line in lsusb_output.lower().splitlines():
        for sig, name in known.items():
            if sig in line:
                detected.append(name)
    return detected


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description="Flash & verify STM32 bare-metal validation suites when hardware is attached."
    )
    parser.add_argument(
        "--target",
        required=True,
        choices=sorted(STM32_TARGETS.keys()),
        help="Target STM32 SoC.",
    )
    parser.add_argument(
        "--probe",
        choices=["stlink", "jlink", "cmsis-dap", "dfu"],
        default="stlink",
        help="Debug/programming interface.",
    )
    parser.add_argument("--uart", default=None, help="Host UART device connected to USART1.")
    parser.add_argument(
        "--elf",
        default=None,
        help="ELF path relative to the repository root. Defaults to the target suite.",
    )
    parser.add_argument("--timeout", type=float, default=15.0, help="UART capture timeout (s).")
    parser.add_argument(
        "--allow-missing",
        action="store_true",
        help="Return 0 with Pending-HW report when no STM32 probe is attached.",
    )
    parser.add_argument("--out-dir", default="build/hw-reports")
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parent.parent
    _, elf_rel, target_cfg = STM32_TARGETS[args.target]
    elf_path = root / (args.elf if args.elf else elf_rel)
    out_dir = root / args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    probes = detect_stm32_probe_usb()
    if not probes:
        report = {
            "target": args.target,
            "status": "Pending-HW",
            "reason": "No STM32 probe (ST-Link/J-Link/DAPLink/STM32-DFU) detected on USB.",
        }
        (out_dir / f"{args.target}_hw_report.json").write_text(
            json.dumps(report, indent=2) + "\n", encoding="utf-8"
        )
        print(f"[{args.target}] Pending-HW: {report['reason']}")
        return 0 if args.allow_missing else 2

    if not elf_path.exists():
        print(f"Missing ELF: {elf_path}", file=sys.stderr)
        return 2

    if args.probe == "dfu":
        bin_path = elf_path.with_suffix(".bin")
        dfu_bin = shutil.which("dfu-util")
        if not dfu_bin:
            print("Error: dfu-util not found on PATH.", file=sys.stderr)
            return 2
        subprocess.run(
            [dfu_bin, "-a", "0", "-s", "0x08000000:leave", "-D", str(bin_path)], check=True
        )
    else:
        openocd_bin = find_openocd()
        if not openocd_bin:
            print("Error: openocd not found.", file=sys.stderr)
            return 2
        iface_map = {
            "stlink": "interface/stlink.cfg",
            "jlink": "interface/jlink.cfg",
            "cmsis-dap": "interface/cmsis-dap.cfg",
        }
        subprocess.run(
            [
                openocd_bin,
                "-f",
                iface_map[args.probe],
                "-f",
                target_cfg,
                "-c",
                f"program {elf_path} verify reset exit",
            ],
            check=True,
        )

    uart_dev = args.uart
    if not uart_dev:
        cands = sorted(glob.glob("/dev/ttyACM*"))
        uart_dev = cands[0] if cands else None
    if not uart_dev:
        print(f"[{args.target}] Flashed successfully; pass --uart <dev> to capture MSOS output.")
        return 0

    fd = os.open(uart_dev, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    buf = bytearray()
    t0 = time.monotonic()
    try:
        configure_raw_serial(fd)
        deadline = t0 + args.timeout
        while time.monotonic() < deadline:
            rlist, _, _ = select.select([fd], [], [], 0.25)
            if rlist:
                chunk = os.read(fd, 4096)
                if chunk:
                    buf.extend(chunk)
                    if SUMMARY_RE.search(buf.decode("utf-8", errors="replace")):
                        break
    finally:
        os.close(fd)

    res = parse_hw_output(
        buf.decode("utf-8", errors="replace"), 1, uart_dev, time.monotonic() - t0
    )
    print(f"[{args.target}] {res.reported_pass}/{res.reported_total} ({res.reported_result})")
    return 0 if res.reported_result == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
