#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Automated live PYNQ-Z2 (Zynq-7000) hardware flash, UART capture, and verification runner."""

from __future__ import annotations

import argparse
import dataclasses
import fcntl
import glob
import json
import os
import re
import select
import shutil
import subprocess
import sys
import termios
import time
from pathlib import Path
from typing import Iterable


CASE_RE = re.compile(r"MSOS_CASE:([^:\s]+):([^:\s]+):(PASS|FAIL|SKIP)(?:\s*\(([^)]*)\))?")
METRIC_RE = re.compile(r"MSOS_METRIC:([^:\s]+):([^:\s=]+)=([^:\s]+):([^\s]+)")
SUMMARY_RE = re.compile(
    r"MSOS_SUMMARY:([^:\s]+):pass=(\d+):total=(\d+):result=(PASS|FAIL)"
)


@dataclasses.dataclass
class HwRunResult:
    """Captured UART result from one live hardware run."""

    iteration: int
    port: str
    cases: dict[str, str]
    metrics: dict[str, tuple[str, str]]
    reported_pass: int
    reported_total: int
    reported_result: str
    elapsed_sec: float
    raw_log: str


def find_openocd(explicit: str | None = None) -> str | None:
    """Locate standard OpenOCD binary (0.12.0 with Zynq scripts)."""
    if explicit:
        return explicit if os.access(explicit, os.X_OK) else None
    found = shutil.which("openocd")
    if found:
        return found
    candidates = [
        c
        for c in glob.glob("/nix/store/*-openocd-[0-9]*/bin/openocd")
        if os.access(c, os.X_OK) and "rp2040" not in c and "esp32" not in c
    ]
    candidates.sort()
    return candidates[-1] if candidates else None


def find_pynq_uart_port(sysfs_tty_glob: str = "/sys/class/tty/ttyUSB*") -> str | None:
    """Detect PYNQ-Z2 FT2232HQ Channel B (0403:6010 bInterfaceNumber==01) UART device."""
    matches: list[str] = []
    for tty_sys in sorted(glob.glob(sysfs_tty_glob)):
        dev_path = Path(tty_sys).resolve()
        iface_dir = None
        for parent in [dev_path, *dev_path.parents]:
            if (parent / "bInterfaceNumber").is_file():
                iface_dir = parent
                break
        if iface_dir is None:
            continue
        usb_dev_dir = iface_dir.parent
        vid_file = usb_dev_dir / "idVendor"
        pid_file = usb_dev_dir / "idProduct"
        ifnum_file = iface_dir / "bInterfaceNumber"
        if not (vid_file.is_file() and pid_file.is_file() and ifnum_file.is_file()):
            continue
        vid = vid_file.read_text(encoding="utf-8", errors="ignore").strip().lower()
        pid = pid_file.read_text(encoding="utf-8", errors="ignore").strip().lower()
        ifnum = ifnum_file.read_text(encoding="utf-8", errors="ignore").strip().lower()
        if vid == "0403" and pid == "6010" and ifnum == "01":
            matches.append(f"/dev/{Path(tty_sys).name}")
    if matches:
        return matches[0]
    by_id = sorted(glob.glob("/dev/serial/by-id/*TUL*if01*"))
    if by_id:
        return str(Path(by_id[0]).resolve())
    return None


def configure_raw_serial(fd: int, baud: int = termios.B115200) -> list[object]:
    """Configure an open serial FD to 115200 8N1 raw mode with non-blocking reads."""
    attrs = termios.tcgetattr(fd)
    # Input flags: disable break, CR->NL, parity check, strip, XON/XOFF.
    attrs[0] &= ~(
        termios.IGNBRK
        | termios.BRKINT
        | termios.PARMRK
        | termios.ISTRIP
        | termios.INLCR
        | termios.IGNCR
        | termios.ICRNL
        | termios.IXON
        | termios.IXOFF
        | termios.IXANY
    )
    # Output flags: raw.
    attrs[1] &= ~termios.OPOST
    # Control flags: 8N1, local, receiver enabled.
    attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
    # Local flags: non-canonical raw, no echo, no signals.
    attrs[3] &= ~(
        termios.ECHO
        | termios.ECHONL
        | termios.ICANON
        | termios.ISIG
        | termios.IEXTEN
    )
    attrs[4] = baud
    attrs[5] = baud
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    flags = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)
    return attrs


def parse_hw_output(text: str, iteration: int, port: str, elapsed: float) -> HwRunResult:
    """Parse MSOS_CASE, MSOS_METRIC, and MSOS_SUMMARY from captured UART bytes."""
    cases: dict[str, str] = {}
    metrics: dict[str, tuple[str, str]] = {}
    rep_pass = 0
    rep_total = 0
    rep_result = "MISSING"

    for line in text.splitlines():
        m_case = CASE_RE.search(line)
        if m_case:
            cases[m_case.group(2)] = m_case.group(3)
            continue
        m_metric = METRIC_RE.search(line)
        if m_metric:
            metrics[m_metric.group(2)] = (m_metric.group(3), m_metric.group(4))
            continue
        m_sum = SUMMARY_RE.search(line)
        if m_sum:
            rep_pass = int(m_sum.group(2))
            rep_total = int(m_sum.group(3))
            rep_result = m_sum.group(4)

    return HwRunResult(
        iteration=iteration,
        port=port,
        cases=cases,
        metrics=metrics,
        reported_pass=rep_pass,
        reported_total=rep_total,
        reported_result=rep_result,
        elapsed_sec=elapsed,
        raw_log=text,
    )


def ensure_pynq_build(root: Path, endurance_seconds: int = 0) -> Path:
    """Configure and build hephaestus_zynq_hw_suite.elf."""
    bdir = root / "build/hw-zynq7000"
    toolchain = root / "cmake/toolchains/arm-none-eabi-gcc.cmake"
    subprocess.run(
        [
            "cmake",
            "-S",
            str(root),
            "-B",
            str(bdir),
            "-G",
            "Ninja",
            f"-DCMAKE_TOOLCHAIN_FILE={toolchain}",
            "-DCMAKE_BUILD_TYPE=MinSizeRel",
            "-DHEPHAESTUS_BUILD_TESTS=OFF",
            "-DHEPHAESTUS_BUILD_HW_TESTS=ON",
            "-DHEPHAESTUS_SOC=zynq7000",
            f"-DHEPHAESTUS_ENDURANCE_SECONDS={endurance_seconds}",
        ],
        check=True,
    )
    target = "hephaestus_zynq_endurance" if endurance_seconds > 0 else "hephaestus_zynq_hw_suite"
    subprocess.run(
        ["cmake", "--build", str(bdir), "--target", target, "-j"],
        check=True,
    )
    return bdir / "hw_tests" / f"{target}.elf"


def flash_and_capture_pynq(
    openocd_bin: str,
    cfg_path: Path,
    elf_path: Path,
    uart_port: str,
    iteration: int,
    capture_timeout_sec: float = 20.0,
) -> HwRunResult:
    """Open UART, reset/clean CPU0+GIC+caches via OpenOCD, load ELF, resume CPU0, and capture."""
    fd = os.open(uart_port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    captured = bytearray()
    start_ts = time.monotonic()

    openocd_cmds = [
        "init",
        "catch { targets zynq.cpu1; halt }",
        "targets zynq.cpu0",
        "halt",
        "set _sctlr [arm mrc 15 0 1 0 0]; arm mcr 15 0 1 0 0 [expr {$_sctlr & ~0x1807}]",
        "reg cpsr 0x000001d3",
        "mww 0xF8005008 0x1999",
        "mww 0xF8005000 0x00ABC040",
        "mww 0xF8F02100 0",
        "mww 0xF8F01180 0xFFFFFFFF; mww 0xF8F01184 0xFFFFFFFF; mww 0xF8F01188 0xFFFFFFFF",
        "mww 0xF8F01280 0xFFFFFFFF; mww 0xF8F01284 0xFFFFFFFF; mww 0xF8F01288 0xFFFFFFFF",
        "for {set _i 0} {$_i < 16} {incr _i} { set _iar [read_memory 0xF8F0010C 32 1]; if {($_iar & 0x3FF) >= 1020} { break }; mww 0xF8F00110 $_iar }",
        f"load_image {elf_path}",
        "resume 0x00100000",
        "shutdown",
    ]
    try:
        configure_raw_serial(fd)
        cmd = [openocd_bin, "-f", str(cfg_path)]
        for c in openocd_cmds:
            cmd.extend(["-c", c])

        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        if proc.returncode != 0:
            raise RuntimeError(
                f"OpenOCD failed (rc={proc.returncode}):\n{proc.stdout}\n{proc.stderr}"
            )

        deadline = time.monotonic() + capture_timeout_sec
        while time.monotonic() < deadline:
            rlist, _, _ = select.select([fd], [], [], 0.25)
            if rlist:
                try:
                    chunk = os.read(fd, 4096)
                except BlockingIOError:
                    chunk = b""
                if chunk:
                    captured.extend(chunk)
                    text_now = captured.decode("utf-8", errors="replace")
                    if b"ms-os kernel starting" in captured and b"MSOS_SUMMARY" not in captured:
                        break
                    if SUMMARY_RE.search(text_now):
                        # Drain trailing newline cleanly.
                        time.sleep(0.05)
                        while True:
                            r2, _, _ = select.select([fd], [], [], 0.02)
                            if not r2:
                                break
                            more = os.read(fd, 4096)
                            if not more:
                                break
                            captured.extend(more)
                        break
    finally:
        os.close(fd)

    elapsed = time.monotonic() - start_ts
    log_text = captured.decode("utf-8", errors="replace")
    return parse_hw_output(log_text, iteration, uart_port, elapsed)


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Live PYNQ-Z2 flash + UART validation runner.")
    parser.add_argument("--iterations", type=int, default=1, help="Number of back-to-back runs.")
    parser.add_argument("--build", action="store_true", help="Rebuild PYNQ-Z2 ELF before flashing.")
    parser.add_argument("--port", default=None, help="Explicit UART device (auto-detected by default).")
    parser.add_argument("--elf", default="build/hw-zynq7000/hw_tests/hephaestus_zynq_hw_suite.elf")
    parser.add_argument("--openocd", default=None, help="Explicit path to OpenOCD binary.")
    parser.add_argument("--timeout", type=float, default=40.0, help="UART capture timeout (s).")
    parser.add_argument(
        "--endurance-seconds",
        type=int,
        default=0,
        help="Build and run the mixed-peripheral endurance image for this many seconds.",
    )
    parser.add_argument("--out-dir", default="build/hw-reports", help="Report output directory.")
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parent.parent
    if args.endurance_seconds > 0:
        args.build = True
        args.timeout = max(args.timeout, float(args.endurance_seconds) + 90.0)
    elf_path = (
        ensure_pynq_build(root, args.endurance_seconds) if args.build else (root / args.elf)
    )
    if not elf_path.exists():
        print(f"Missing PYNQ-Z2 ELF: {elf_path} (pass --build to compile)", file=sys.stderr)
        return 2

    openocd_bin = find_openocd(args.openocd)
    if not openocd_bin:
        print("Error: standard OpenOCD binary not found.", file=sys.stderr)
        return 2

    uart_port = args.port or find_pynq_uart_port()
    if not uart_port:
        print("Error: PYNQ-Z2 FT2232HQ Channel B (0403:6010 if01) UART not detected.", file=sys.stderr)
        return 2

    cfg_path = root / "hw_tests/openocd/pynq_z2.cfg"
    runs: list[HwRunResult] = []
    for i in range(1, args.iterations + 1):
        res = flash_and_capture_pynq(
            openocd_bin, cfg_path, elf_path, uart_port, i, capture_timeout_sec=args.timeout
        )
        runs.append(res)
        print(
            f"[pynq-z2 run {i}/{args.iterations}] port={res.port} "
            f"summary={res.reported_pass}/{res.reported_total} ({res.reported_result}) "
            f"elapsed={res.elapsed_sec:.2f}s"
        )

    out_dir = root / args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    txt_lines = [f"PYNQ-Z2 Hardware Validation ({len(runs)} iteration(s))", ""]
    for r in runs:
        txt_lines.append(
            f"--- Run {r.iteration}: {r.reported_pass}/{r.reported_total} {r.reported_result} ---"
        )
        txt_lines.append(r.raw_log.strip())
        txt_lines.append("")
    (out_dir / "pynq_z2_report.txt").write_text("\n".join(txt_lines), encoding="utf-8")

    payload = [dataclasses.asdict(r) for r in runs]
    for item in payload:
        item.pop("raw_log", None)
    (out_dir / "pynq_z2_report.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )

    expect_total = 1 if args.endurance_seconds > 0 else 18
    all_pass = all(
        r.reported_result == "PASS" and r.reported_total == expect_total and r.reported_pass == expect_total
        for r in runs
    )
    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
