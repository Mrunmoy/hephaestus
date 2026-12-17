#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""NUCLEO-F746ZG RAM-load qualification runner.

The image is loaded into SRAM through SWD and started from its own vector table. Flash,
option bytes, and the backup domain are never written by this runner. Afterwards the target is
reset so the firmware already in flash runs again.

Safety checks before the target is touched:
  * the ST-LINK with the requested USB serial is present (no other probe is opened),
  * no other process holds the probe's VCP,
  * DBGMCU_IDCODE.DEV_ID reads 0x449 (STM32F74x/F75x) before anything is loaded.
Every OpenOCD call and the console capture have bounded timeouts.
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import re
import select
import struct
import subprocess
import sys
import termios
import time
from pathlib import Path

DEFAULT_PROBE_SERIAL = "0670FF505453707867236025"
EXPECTED_DEV_ID = 0x449
ST_OPENOCD_GLOB = (
    "/opt/st/stm32cubeide_*/plugins/"
    "com.st.stm32cube.ide.mcu.externaltools.openocd.linux64_*/tools/bin/openocd"
)
ST_SCRIPTS_GLOB = (
    "/opt/st/stm32cubeide_*/plugins/"
    "com.st.stm32cube.ide.mcu.debug.openocd_*/resources/openocd/st_scripts"
)
SUMMARY_RE = re.compile(r"MSOS_SUMMARY:([^:]+):pass=(\d+):total=(\d+):result=(PASS|FAIL)")
CASE_RE = re.compile(r"MSOS_CASE:([^:]+):([^:]+):(PASS|FAIL|SKIP[^\r\n]*)")
METRIC_RE = re.compile(r"MSOS_METRIC:([^:]+):([^=]+)=(-?\d+):([^\r\n]*)")


def find_st_openocd() -> tuple[str, str] | None:
    """Return (binary, scripts dir) of ST's OpenOCD, which knows the F7 dapdirect transport."""
    bins = sorted(glob.glob(ST_OPENOCD_GLOB))
    scripts = sorted(glob.glob(ST_SCRIPTS_GLOB))
    if not bins or not scripts:
        return None
    return bins[-1], scripts[-1]


def probe_present(serial: str) -> bool:
    for dev in glob.glob("/sys/bus/usb/devices/*"):
        try:
            vid = Path(dev, "idVendor").read_text().strip()
            ser = Path(dev, "serial").read_text().strip()
        except OSError:
            continue
        if vid == "0483" and ser == serial:
            return True
    return False


def vcp_path(serial: str) -> str | None:
    matches = glob.glob(f"/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_{serial}-if0*")
    return matches[0] if matches else None


def device_busy(path: str) -> bool:
    real = os.path.realpath(path)
    proc = subprocess.run(["fuser", real], capture_output=True, text=True)
    return proc.returncode == 0 and proc.stdout.strip() != ""


def elf_section_addr(elf: Path, name: str) -> int:
    """Address of an ELF32 section (enough for the vector table without binutils)."""
    data = elf.read_bytes()
    if data[:4] != b"\x7fELF" or data[4] != 1:
        raise ValueError(f"{elf}: not an ELF32 file")
    e_shoff, = struct.unpack_from("<I", data, 0x20)
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", data, 0x2E)
    shdrs = [struct.unpack_from("<IIIIIIIIII", data, e_shoff + i * e_shentsize)
             for i in range(e_shnum)]
    strtab_off = shdrs[e_shstrndx][4]
    for sh in shdrs:
        end = data.index(b"\0", strtab_off + sh[0])
        if data[strtab_off + sh[0]:end].decode() == name:
            return sh[3]
    raise ValueError(f"{elf}: no {name} section")


def openocd_cmd(openocd: tuple[str, str], serial: str, commands: list[str]) -> list[str]:
    binary, scripts = openocd
    cmd = [
        binary, "-s", scripts,
        "-f", "interface/stlink-dap.cfg",
        "-c", f"adapter serial {serial}",
        "-c", "transport select dapdirect_swd",
        "-c", "set CLOCK_FREQ 4000",
        "-f", "target/stm32f7x.cfg",
        # Connect under reset: the running flash firmware may sit in WFI/STOP with debug in
        # low-power modes disabled, which makes a hot attach unreliable.
        "-c", "reset_config srst_only srst_nogate connect_assert_srst",
        "-c", "gdb_port disabled; telnet_port disabled; tcl_port disabled",
        "-c", "init",
    ]
    for c in commands:
        cmd += ["-c", c]
    cmd += ["-c", "shutdown"]
    return cmd


def run_openocd(openocd, serial, commands, timeout=60.0) -> tuple[int, str]:
    proc = subprocess.run(openocd_cmd(openocd, serial, commands), capture_output=True,
                          text=True, timeout=timeout)
    return proc.returncode, proc.stdout + proc.stderr


def configure_raw(fd: int, baud: int = termios.B115200) -> None:
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = baud
    attrs[5] = baud
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)


def parse(text: str) -> dict:
    cases = [{"suite": m[0], "case": m[1], "result": m[2]} for m in CASE_RE.findall(text)]
    metrics = [{"suite": m[0], "name": m[1], "value": int(m[2]), "unit": m[3]}
               for m in METRIC_RE.findall(text)]
    summary = SUMMARY_RE.search(text)
    return {
        "cases": cases,
        "metrics": metrics,
        "summary": None if summary is None else {
            "suite": summary.group(1), "pass": int(summary.group(2)),
            "total": int(summary.group(3)), "result": summary.group(4)},
    }


SRAM_BEGIN = 0x20000000
SRAM_END = 0x20050000  # DTCM 64 KiB + SRAM1 240 KiB + SRAM2 16 KiB (RM0385 §2.2.2)


def load_failure_status(reason: str) -> tuple[str, int]:
    """Map a load_and_start() failure to the report status and exit code.

    A wrong chip or a non-RAM image never touched the target's flash: BLOCKED (2). A failed
    load or verify on the right chip is a real FAIL (1)."""
    return ("BLOCKED", 2) if ("IDCODE" in reason or "not in SRAM" in reason) else ("FAIL", 1)


def load_and_start(openocd, serial: str, elf: Path, vector: int, report: dict) -> tuple[bool, str]:
    """Check the image is RAM-only, reset-halt, check DEV_ID, load and verify the RAM image,
    and start it at its vectors.

    Every runner goes through here, so none can load an image whose vectors are in flash. On a
    load failure the target is reset back into its flash firmware. On a DEV_ID mismatch the
    target is not touched again (its identity is uncertain) and stays halted."""
    if not SRAM_BEGIN <= vector < SRAM_END:
        return False, (f"vector table at {vector:#x} is not in SRAM; "
                       "only RAM images may be loaded")
    load = [
        "reset halt",
        "set id [read_memory 0xE0042000 32 1]",
        f"if {{($id & 0xFFF) != {EXPECTED_DEV_ID:#x}}} "
        "{ echo \"HEPH_IDCODE_MISMATCH $id\"; shutdown error }",
        "echo \"HEPH_IDCODE [format 0x%08x $id]\"",
        f"load_image {elf}",
        f"verify_image {elf}",
        f"set sp [read_memory {vector:#x} 32 1]",
        f"set pc [read_memory {vector + 4:#x} 32 1]",
        "reg msp $sp",
        "reg pc $pc",
        "reg xpsr 0x01000000",
        "resume",
    ]
    # One bounded retry for a failed SWD examination; anything else stops the run.
    rc, log = 1, ""
    for _attempt in range(2):
        rc, log = run_openocd(openocd, serial, load)
        if "xamination failed" not in log:
            break
        report.setdefault("probe_retries", []).append(log.splitlines()[-6:])
        time.sleep(1.0)
    report["openocd_load_log"] = log.splitlines()[-25:]
    idm = re.search(r"HEPH_IDCODE (0x[0-9a-f]+)", log)
    report["idcode"] = idm.group(1) if idm else None
    if "HEPH_IDCODE_MISMATCH" in log:
        return False, "DBGMCU_IDCODE is not an STM32F74x"
    if rc != 0 or "verified" not in log:
        rrc, _ = run_openocd(openocd, serial, ["reset run"])
        report["restored_flash_firmware"] = rrc == 0
        return False, "RAM load or verify failed"
    return True, ""


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--elf", required=True, help="RAM-linked image (linker_ram.ld).")
    parser.add_argument("--probe-serial", default=DEFAULT_PROBE_SERIAL)
    parser.add_argument("--timeout", type=float, default=30.0, help="Console capture limit (s).")
    parser.add_argument("--settle", type=float, default=0.0,
                        help="Keep capturing this long after the summary line (s).")
    parser.add_argument("--no-restore", action="store_true",
                        help="Leave the RAM image running instead of resetting into flash.")
    parser.add_argument("--out-dir", default="build/hw-reports")
    parser.add_argument("--label", default=None, help="Report file stem.")
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parent.parent
    elf = Path(args.elf)
    if not elf.is_absolute():
        elf = root / elf
    out_dir = root / args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    label = args.label or elf.stem
    report: dict = {"elf": str(elf), "probe_serial": args.probe_serial, "label": label,
                    "started": time.strftime("%Y-%m-%dT%H:%M:%S%z")}

    def finish(status: str, code: int, **extra) -> int:
        report.update(extra)
        report["status"] = status
        (out_dir / f"{label}.json").write_text(json.dumps(report, indent=2) + "\n")
        print(f"[{label}] {status}")
        return code

    openocd = find_st_openocd()
    if openocd is None:
        return finish("BLOCKED", 2, reason="ST OpenOCD (STM32CubeIDE) not found")
    if not probe_present(args.probe_serial):
        return finish("BLOCKED", 2, reason=f"ST-LINK {args.probe_serial} not attached")
    vcp = vcp_path(args.probe_serial)
    if vcp is None:
        return finish("BLOCKED", 2, reason="ST-LINK VCP not found")
    if device_busy(vcp):
        return finish("BLOCKED", 2, reason=f"{vcp} is held by another process")
    vector = elf_section_addr(elf, ".isr_vector")

    fd = os.open(vcp, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    buf = bytearray()
    try:
        configure_raw(fd)
        ok, reason = load_and_start(openocd, args.probe_serial, elf, vector, report)
        if not ok:
            status, code = load_failure_status(reason)
            return finish(status, code, reason=reason)

        t0 = time.monotonic()
        deadline = t0 + args.timeout
        summary_at = None
        while time.monotonic() < deadline:
            rlist, _, _ = select.select([fd], [], [], 0.2)
            if rlist:
                chunk = os.read(fd, 4096)
                buf.extend(chunk)
            if summary_at is None and SUMMARY_RE.search(buf.decode("utf-8", "replace")):
                summary_at = time.monotonic()
            if summary_at is not None and time.monotonic() - summary_at >= args.settle:
                break
        report["capture_s"] = round(time.monotonic() - t0, 3)
    finally:
        os.close(fd)

    text = buf.decode("utf-8", "replace")
    (out_dir / f"{label}.log").write_text(text)
    report.update(parse(text))

    if not args.no_restore:
        rc, log = run_openocd(openocd, args.probe_serial, ["reset run"])
        report["restored_flash_firmware"] = rc == 0
    summary = report.get("summary")
    if summary is None:
        return finish("FAIL", 1, reason="no MSOS_SUMMARY line before the timeout")
    print(f"[{label}] {summary['pass']}/{summary['total']} ({summary['result']})")
    return finish(summary["result"], 0 if summary["result"] == "PASS" else 1)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
