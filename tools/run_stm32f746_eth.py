#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""NUCLEO-F746ZG Ethernet qualification: RAM-load hw_tests/stm32f746_eth.cpp and drive it.

The host is the independent observer: ARP resolution in the kernel neighbour table, ICMP echo
through ping(8), and UDP echo through ordinary sockets with content checks. Traffic is unicast
to the board's address only and leaves through the named interface's subnet; nothing else on
the LAN is probed. Needs no root.
"""

from __future__ import annotations

import argparse
import json
import os
import random
import re
import select
import socket
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_stm32f746_hw as hw  # noqa: E402

BOARD_IP = "192.168.8.112"
BOARD_MAC = "02:43:48:46:07:46"


def read_until(fd: int, buf: bytearray, pattern: re.Pattern, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rlist, _, _ = select.select([fd], [], [], 0.2)
        if rlist:
            buf.extend(os.read(fd, 4096))
            if pattern.search(buf.decode("utf-8", "replace")):
                return True
    return False


def ping(iface: str, count: int, size: int, interval: float) -> dict:
    cmd = ["ping", "-n", "-q", "-I", iface, "-c", str(count), "-i", str(interval), "-W", "1",
           "-s", str(size), "-M", "do", BOARD_IP]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=count * interval + 30)
    out = proc.stdout
    m = re.search(r"(\d+) packets transmitted, (\d+) received", out)
    rtt = re.search(r"= ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms", out)
    return {
        "size": size, "count": count,
        "sent": int(m.group(1)) if m else 0,
        "received": int(m.group(2)) if m else 0,
        "rtt_ms": None if rtt is None else
        {"min": float(rtt.group(1)), "avg": float(rtt.group(2)), "max": float(rtt.group(3))},
    }


def udp_echo(count: int, max_size: int, seed: int) -> dict:
    rng = random.Random(seed)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.5)
    ok = mismatched = lost = 0
    sizes = []
    for i in range(count):
        size = 1 + (i * 37) % max_size if i else max_size
        payload = bytes(rng.getrandbits(8) for _ in range(size))
        sock.sendto(payload, (BOARD_IP, 7))
        try:
            data, addr = sock.recvfrom(4096)
        except socket.timeout:
            lost += 1
            continue
        if data == payload and addr[0] == BOARD_IP and addr[1] == 7:
            ok += 1
            sizes.append(size)
        else:
            mismatched += 1
    sock.close()
    return {"count": count, "echoed_ok": ok, "mismatched": mismatched, "lost": lost,
            "max_size_ok": max(sizes) if sizes else 0}


def udp_burst(count: int, size: int) -> dict:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    sock.setblocking(False)
    payload = bytes(range(256)) * (size // 256) + bytes(size % 256)
    received = 0
    t0 = time.monotonic()
    for _ in range(count):
        while True:
            try:
                sock.sendto(payload, (BOARD_IP, 7))
                break
            except BlockingIOError:
                time.sleep(0.0005)
        try:
            while True:
                sock.recvfrom(4096)
                received += 1
        except BlockingIOError:
            pass
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        r, _, _ = select.select([sock], [], [], 0.1)
        if r:
            try:
                sock.recvfrom(4096)
                received += 1
            except BlockingIOError:
                pass
    elapsed = time.monotonic() - t0
    sock.close()
    return {"count": count, "size": size, "echoed": received, "elapsed_s": round(elapsed, 3),
            "echo_goodput_mbit_s": round(received * size * 8 / elapsed / 1e6, 2)}


def neighbour_mac(iface: str) -> str | None:
    out = subprocess.run(["ip", "neigh", "show", BOARD_IP, "dev", iface],
                         capture_output=True, text=True).stdout
    m = re.search(r"lladdr ([0-9a-f:]{17})", out)
    return m.group(1) if m else None


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--elf", required=True)
    parser.add_argument("--iface", default="enp0s31f6")
    parser.add_argument("--probe-serial", default=hw.DEFAULT_PROBE_SERIAL)
    parser.add_argument("--out-dir", default="build/hw-reports")
    parser.add_argument("--label", default=None)
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parent.parent
    elf = Path(args.elf) if Path(args.elf).is_absolute() else root / args.elf
    out_dir = root / args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    label = args.label or elf.stem
    report: dict = {"elf": str(elf), "label": label, "iface": args.iface,
                    "board_ip": BOARD_IP, "started": time.strftime("%Y-%m-%dT%H:%M:%S%z")}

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
    host: dict = {}
    try:
        hw.configure_raw(fd)
        ok, reason = hw.load_and_start(openocd, args.probe_serial, elf, vector, report)
        if not ok:
            status, code = hw.load_failure_status(reason)
            return finish(status, code, reason=reason)
        if not read_until(fd, buf, re.compile(r"ETH_READY"), 25.0):
            hw.run_openocd(openocd, args.probe_serial, ["reset run"])
            (out_dir / f"{label}.log").write_text(buf.decode("utf-8", "replace"))
            return finish("FAIL", 1, reason="image never reported ETH_READY",
                          **hw.parse(buf.decode("utf-8", "replace")))
        time.sleep(1.0)
        host["ping_small"] = ping(args.iface, 100, 56, 0.2)
        host["ping_max_frame"] = ping(args.iface, 20, 1472, 0.2)  # 1514-byte frames, DF set
        host["udp_echo"] = udp_echo(400, 1472, 0x746)
        host["udp_burst"] = udp_burst(2000, 1024)
        host["neighbour_mac"] = neighbour_mac(args.iface)
        os.write(fd, b"q")
        read_until(fd, buf, hw.SUMMARY_RE, 20.0)
    finally:
        os.close(fd)

    text = buf.decode("utf-8", "replace")
    (out_dir / f"{label}.log").write_text(text)
    report.update(hw.parse(text))
    report["host"] = host
    rc, _ = hw.run_openocd(openocd, args.probe_serial, ["reset run"])
    report["restored_flash_firmware"] = rc == 0

    checks = {
        "host-arp-resolves-board-mac": host.get("neighbour_mac") == BOARD_MAC,
        "host-ping-56-100": host["ping_small"]["received"] == 100,
        "host-ping-1472-df-20": host["ping_max_frame"]["received"] == 20,
        "host-udp-echo-400-content": host["udp_echo"]["echoed_ok"] == 400,
        "host-udp-echo-max-1472": host["udp_echo"]["max_size_ok"] == 1472,
    }
    report["host_checks"] = checks
    summary = report.get("summary")
    target_pass = summary is not None and summary["result"] == "PASS"
    all_pass = target_pass and all(checks.values())
    for name, passed in checks.items():
        print(f"  {name}: {'PASS' if passed else 'FAIL'}")
    if summary:
        print(f"  target: {summary['pass']}/{summary['total']} {summary['result']}")
    print(f"  burst: {host['udp_burst']}")
    return finish("PASS" if all_pass else "FAIL", 0 if all_pass else 1)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
