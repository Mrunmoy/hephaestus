#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Supervise a NUCLEO-F746ZG watchdog reset image (hw_tests/stm32f746_watchdog.cpp).

1. RAM-load the image (checks of run_stm32f746_hw.py: probe serial, free VCP, DEV_ID).
2. Wait for WDG_STOP_FEEDING, then for the reset: any new console output after that line is the
   flash firmware booting, which only a reset can produce (the RAM image prints nothing more).
3. Read RCC_CSR over SWD. Connecting under NRST adds PINRSTF but never clears the watchdog flags,
   which only RMVF or a power-on reset clear. The expected flag must be set and the other
   watchdog flag clear (the image cleared both before arming).
4. Bounded: if no reset is seen within --reset-timeout, the host resets the target itself.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import select
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_stm32f746_hw as hw  # noqa: E402

CSR_FLAGS = {
    "iwdg": 1 << 29,
    "wwdg": 1 << 30,
}


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--elf", required=True)
    parser.add_argument("--expect", choices=sorted(CSR_FLAGS), required=True)
    parser.add_argument("--probe-serial", default=hw.DEFAULT_PROBE_SERIAL)
    parser.add_argument("--reset-timeout", type=float, default=5.0)
    parser.add_argument("--out-dir", default="build/hw-reports")
    parser.add_argument("--label", default=None)
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parent.parent
    elf = Path(args.elf) if Path(args.elf).is_absolute() else root / args.elf
    out_dir = root / args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    label = args.label or elf.stem
    report: dict = {"elf": str(elf), "label": label, "expect": args.expect,
                    "started": time.strftime("%Y-%m-%dT%H:%M:%S%z")}

    def finish(status: str, code: int, **extra) -> int:
        report.update(extra)
        report["status"] = status
        (out_dir / f"{label}.json").write_text(json.dumps(report, indent=2) + "\n")
        print(f"[{label}] {status}")
        return code

    openocd = hw.find_st_openocd()
    if openocd is None or not hw.probe_present(args.probe_serial):
        return finish("BLOCKED", 2, reason="ST OpenOCD or the ST-LINK is missing")
    vcp = hw.vcp_path(args.probe_serial)
    if vcp is None or hw.device_busy(vcp):
        return finish("BLOCKED", 2, reason="VCP missing or busy")
    vector = hw.elf_section_addr(elf, ".isr_vector")

    fd = os.open(vcp, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    buf = bytearray()
    try:
        hw.configure_raw(fd)
        ok, reason = hw.load_and_start(openocd, args.probe_serial, elf, vector, report)
        if not ok:
            status, code = hw.load_failure_status(reason)
            return finish(status, code, reason=reason)
        deadline = time.monotonic() + 30.0
        stop_at = None
        while time.monotonic() < deadline and stop_at is None:
            if select.select([fd], [], [], 0.05)[0]:
                buf.extend(os.read(fd, 4096))
                idx = buf.find(b"WDG_STOP_FEEDING\r\n")
                if idx >= 0:
                    stop_at = time.monotonic()
                    tail = buf[idx + len(b"WDG_STOP_FEEDING\r\n"):]
                    pre = bytes(buf[:idx + len(b"WDG_STOP_FEEDING\r\n")])
        if stop_at is None:
            hw.run_openocd(openocd, args.probe_serial, ["reset run"])
            (out_dir / f"{label}.log").write_text(buf.decode("utf-8", "replace"))
            return finish("FAIL", 1, reason="image never stopped feeding",
                          **hw.parse(buf.decode("utf-8", "replace")))
        after = bytearray(tail)
        reset_seen_at = stop_at if after else None
        while time.monotonic() < stop_at + args.reset_timeout:
            if select.select([fd], [], [], 0.02)[0]:
                chunk = os.read(fd, 4096)
                if chunk and reset_seen_at is None:
                    reset_seen_at = time.monotonic()
                after.extend(chunk)
            if reset_seen_at is not None and time.monotonic() - reset_seen_at > 1.0:
                break
    finally:
        os.close(fd)

    text = pre.decode("utf-8", "replace")
    (out_dir / f"{label}.log").write_text(text + "\n--- after WDG_STOP_FEEDING ---\n" +
                                          after.decode("utf-8", "replace"))
    report.update(hw.parse(text))
    report["reset_observed_on_console"] = reset_seen_at is not None
    if reset_seen_at is not None:
        report["stop_to_first_boot_byte_ms"] = round((reset_seen_at - stop_at) * 1000.0, 1)
    report["post_reset_console_head"] = after.decode("utf-8", "replace")[:200]

    # Read RCC_CSR with the core halted, then let the flash firmware run again.
    rc, log = hw.run_openocd(openocd, args.probe_serial, [
        "reset halt",
        "echo \"HEPH_CSR [format 0x%08x [read_memory 0x40023874 32 1]]\"",
        "reset run",
    ])
    m = re.search(r"HEPH_CSR (0x[0-9a-f]+)", log)
    csr = int(m.group(1), 16) if m else None
    report["rcc_csr_after"] = None if csr is None else f"{csr:#010x}"
    report["restored_flash_firmware"] = rc == 0
    if not report["reset_observed_on_console"]:
        hw.run_openocd(openocd, args.probe_serial, ["reset run"])

    other = [k for k in CSR_FLAGS if k != args.expect][0]
    checks = {
        "target-pre-reset-cases": (report.get("summary") or {}).get("result") == "PASS",
        "host-reset-observed-on-console": report["reset_observed_on_console"],
        f"host-rcc-csr-{args.expect}rstf-set": csr is not None and (csr & CSR_FLAGS[args.expect]) != 0,
        f"host-rcc-csr-{other}rstf-clear": csr is not None and (csr & CSR_FLAGS[other]) == 0,
    }
    report["host_checks"] = checks
    for name, passed in checks.items():
        print(f"  {name}: {'PASS' if passed else 'FAIL'}")
    print(f"  stop->boot {report.get('stop_to_first_boot_byte_ms')} ms, RCC_CSR {report['rcc_csr_after']}")
    all_pass = all(checks.values())
    return finish("PASS" if all_pass else "FAIL", 0 if all_pass else 1)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
