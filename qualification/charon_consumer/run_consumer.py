#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Charon v0.2.0 on Hephaestus (NUCLEO-F746ZG): RAM-load the consumer image and drive it.

The host is the independent observer: ARP in the kernel neighbour table, ICMP echo through
ping(8), UDP echo and TCP echo through ordinary sockets with exact content checks. Traffic is
unicast to the board's address only. Needs no root. Flash is never written; the target is reset
back into its flash firmware at the end.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import random
import re
import select
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import run_stm32f746_hw as hw  # noqa: E402

BOARD_IP = "192.168.8.112"
BOARD_MAC = "02:43:48:46:07:46"
ECHO_PORT = 7
SUITE = "charon-v0.2.0-on-hephaestus"


def read_until(fd: int, buf: bytearray, pattern: re.Pattern, timeout: float) -> bool:
    """Read the console until `pattern` appears in what arrives from now on.

    Only the new bytes (plus a short overlap for a match split across reads) are decoded, so a
    long log does not make each read slower."""
    deadline = time.monotonic() + timeout
    scan_from = len(buf)
    while time.monotonic() < deadline:
        rlist, _, _ = select.select([fd], [], [], 0.2)
        if rlist:
            buf.extend(os.read(fd, 4096))
            start = max(0, scan_from - 256)
            if pattern.search(buf[start:].decode("utf-8", "replace")):
                return True
            scan_from = len(buf)
    return False


def drain_console(fd: int, buf: bytearray) -> None:
    while True:
        rlist, _, _ = select.select([fd], [], [], 0)
        if not rlist:
            return
        chunk = os.read(fd, 4096)
        if not chunk:
            return
        buf.extend(chunk)


def ping(iface: str, count: int, size: int, interval: float) -> dict:
    cmd = ["ping", "-n", "-q", "-I", iface, "-c", str(count), "-i", str(interval), "-W", "1",
           "-s", str(size), "-M", "do", BOARD_IP]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=count * interval + 30)
    out = proc.stdout
    m = re.search(r"(\d+) packets transmitted, (\d+) received", out)
    rtt = re.search(r"= ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms", out)
    return {
        "size": size, "count": count, "df": True,
        "sent": int(m.group(1)) if m else 0,
        "received": int(m.group(2)) if m else 0,
        "rtt_ms": None if rtt is None else
        {"min": float(rtt.group(1)), "avg": float(rtt.group(2)), "max": float(rtt.group(3))},
    }


def drain_late_datagrams(sock: socket.socket) -> int:
    """Discard echoes that arrived after their datagram timed out; return how many."""
    late = 0
    sock.setblocking(False)
    try:
        while True:
            sock.recvfrom(4096)
            late += 1
    except BlockingIOError:
        pass
    finally:
        sock.settimeout(0.5)
    return late


def udp_echo(count: int, max_size: int, seed: int) -> dict:
    rng = random.Random(seed)
    ok = mismatched = lost = late = 0
    sizes = []
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(0.5)
        for i in range(count):
            size = max_size if i == 0 else 1 + (i * 37) % max_size
            payload = rng.randbytes(size)
            # A late echo of an earlier datagram must not be compared with this one.
            late += drain_late_datagrams(sock)
            sock.sendto(payload, (BOARD_IP, ECHO_PORT))
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                lost += 1
                continue
            if data == payload and addr[0] == BOARD_IP and addr[1] == ECHO_PORT:
                ok += 1
                sizes.append(size)
            else:
                mismatched += 1
        late += drain_late_datagrams(sock)
    return {"count": count, "echoed_ok": ok, "mismatched": mismatched, "lost": lost,
            "late": late, "max_size_ok": max(sizes) if sizes else 0}


def tcp_echo_once(index: int, size: int, seed: int, timeout: float) -> dict:
    """Send `size` deterministic pseudo-random bytes, half-close, read the echo to EOF."""
    data = random.Random(seed + index).randbytes(size)
    result: dict = {"index": index, "size": size, "seed": seed + index}
    t_connect = time.monotonic()
    try:
        sock = socket.create_connection((BOARD_IP, ECHO_PORT), timeout=5.0)
    except OSError as exc:
        result.update(ok=False, error=f"connect: {exc}")
        return result
    result["connect_ms"] = round((time.monotonic() - t_connect) * 1000.0, 2)
    sock.setblocking(False)
    sent = 0
    rx = bytearray()
    eof = False
    shut = False
    error = None
    t0 = time.monotonic()
    deadline = t0 + timeout
    try:
        while time.monotonic() < deadline and not eof:
            wlist = [sock] if sent < size else []
            r, w, _ = select.select([sock], wlist, [], 0.5)
            if w:
                try:
                    sent += sock.send(data[sent:sent + 16384])
                except BlockingIOError:
                    pass
            if sent == size and not shut:
                sock.shutdown(socket.SHUT_WR)
                shut = True
            if r:
                try:
                    chunk = sock.recv(65536)
                except BlockingIOError:
                    continue
                if not chunk:
                    eof = True
                else:
                    rx.extend(chunk)
    except OSError as exc:
        error = str(exc)
    elapsed = time.monotonic() - t0
    sock.close()
    exact = bytes(rx) == data
    first_bad = None
    if not exact:
        first_bad = next((i for i, (a, b) in enumerate(zip(rx, data)) if a != b),
                         min(len(rx), len(data)))
    result.update(
        ok=exact and eof and error is None,
        sent=sent, received=len(rx), eof=eof, exact=exact, first_mismatch=first_bad,
        error=error, elapsed_s=round(elapsed, 4),
        echo_mbit_s=round(len(rx) * 8 / elapsed / 1e6, 3) if elapsed > 0 else None,
    )
    return result


def tcp_echo(connections: int, size: int, seed: int) -> dict:
    runs = []
    for i in range(connections):
        runs.append(tcp_echo_once(i, size, seed, timeout=60.0))
        time.sleep(0.3)
    rates = [r["echo_mbit_s"] for r in runs if r.get("echo_mbit_s")]
    return {"connections": connections, "bytes_per_connection": size, "runs": runs,
            "all_exact": all(r.get("ok") for r in runs),
            "min_mbit_s": min(rates) if rates else None,
            "max_mbit_s": max(rates) if rates else None}


def neighbour_mac(iface: str) -> str | None:
    out = subprocess.run(["ip", "neigh", "show", BOARD_IP, "dev", iface],
                         capture_output=True, text=True).stdout
    m = re.search(r"lladdr ([0-9a-f:]{17})", out)
    return m.group(1) if m else None


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--elf", required=True, help="charon_consumer.elf (RAM image)")
    parser.add_argument("--iface", default="enp0s31f6")
    parser.add_argument("--probe-serial", default=hw.DEFAULT_PROBE_SERIAL)
    parser.add_argument("--out-dir", default=str(ROOT / "build" / "hw-reports"))
    parser.add_argument("--label", default="charon_consumer")
    parser.add_argument("--tcp-connections", type=int, default=5)
    parser.add_argument("--tcp-bytes", type=int, default=64 * 1024)
    parser.add_argument("--summary-timeout", type=float, default=30.0,
                        help="seconds to wait for MSOS_SUMMARY after sending 'q'")
    args = parser.parse_args(argv)

    elf = Path(args.elf).resolve()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    label = args.label
    report: dict = {"elf": str(elf), "label": label, "suite": SUITE, "iface": args.iface,
                    "board_ip": BOARD_IP, "started": time.strftime("%Y-%m-%dT%H:%M:%S%z")}

    def finish(status: str, code: int, **extra) -> int:
        report.update(extra)
        report["status"] = status
        report["finished"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        (out_dir / f"{label}.json").write_text(json.dumps(report, indent=2) + "\n")
        print(f"[{label}] {status} -> {out_dir / (label + '.json')}")
        return code

    # Nothing touches the target until the image is known to be a readable RAM image.
    try:
        report["elf_sha256"] = hashlib.sha256(elf.read_bytes()).hexdigest()
        vector = hw.elf_section_addr(elf, ".isr_vector")
    except (OSError, ValueError, IndexError, struct.error) as exc:
        return finish("BLOCKED", 2, reason=f"cannot read the image: {exc}")
    if not 0x20010000 <= vector < 0x2004C000:
        return finish("BLOCKED", 2, reason=f".isr_vector {vector:#x} is not in SRAM1 (RAM image)")
    openocd = hw.find_st_openocd()
    if openocd is None or not hw.probe_present(args.probe_serial):
        return finish("BLOCKED", 2, reason="ST OpenOCD or the ST-LINK is missing")
    vcp = hw.vcp_path(args.probe_serial)
    if vcp is None or hw.device_busy(vcp):
        return finish("BLOCKED", 2, reason="VCP missing or busy")

    fd = os.open(vcp, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    buf = bytearray()
    host: dict = {}
    host_error = None
    try:
        hw.configure_raw(fd)
        ok, reason = hw.load_and_start(openocd, args.probe_serial, elf, vector, report)
        if not ok:
            # load_and_start already restored the flash firmware where it was safe to.
            status, code = hw.load_failure_status(reason)
            return finish(status, code, reason=reason)
        if not read_until(fd, buf, re.compile(r"ETH_READY"), 30.0):
            rc, _ = hw.run_openocd(openocd, args.probe_serial, ["reset run"])
            report["restored_flash_firmware"] = rc == 0
            (out_dir / f"{label}.log").write_text(buf.decode("utf-8", "replace"))
            return finish("FAIL", 1, reason="image never reported ETH_READY",
                          **hw.parse(buf.decode("utf-8", "replace")))
        time.sleep(1.0)
        t_host = time.monotonic()
        try:
            host["ping_small"] = ping(args.iface, 50, 56, 0.2)
            drain_console(fd, buf)
            host["ping_max_frame"] = ping(args.iface, 10, 1472, 0.2)  # 1514-byte frames, DF
            drain_console(fd, buf)
            host["udp_echo"] = udp_echo(200, 1472, 0x746)
            drain_console(fd, buf)
            host["tcp_echo"] = tcp_echo(args.tcp_connections, args.tcp_bytes, 0xC4A2)
            drain_console(fd, buf)
            host["neighbour_mac"] = neighbour_mac(args.iface)
        except Exception as exc:  # noqa: BLE001 - any host failure still restores the target
            host_error = f"{type(exc).__name__}: {exc}"
        host["host_phase_s"] = round(time.monotonic() - t_host, 2)
        time.sleep(0.5)  # Let the last FIN/ACK exchange finish before stopping the loop.
        os.write(fd, b"q")
        read_until(fd, buf, hw.SUMMARY_RE, args.summary_timeout)
    finally:
        os.close(fd)

    text = buf.decode("utf-8", "replace")
    (out_dir / f"{label}.log").write_text(text)
    report.update(hw.parse(text))
    report["host"] = host
    report["device_owned_reported"] = "ETH_DEVICE_OWNED" in text
    rc, _ = hw.run_openocd(openocd, args.probe_serial, ["reset run"])
    report["restored_flash_firmware"] = rc == 0
    if host_error is not None:
        report["host_error"] = host_error
        return finish("FAIL", 1, reason=f"host phase failed: {host_error}")

    tcp = host["tcp_echo"]
    metrics = {m["name"]: m["value"] for m in report.get("metrics", [])}
    checks = {
        # A cached neighbour entry alone would pass the MAC check: also require that the board
        # itself answered an ARP request during this run.
        "host-arp-resolves-board-mac": host.get("neighbour_mac") == BOARD_MAC,
        "target-answered-arp": metrics.get("arp_tx_replies", 0) >= 1,
        "host-ping-56-50": host["ping_small"]["received"] == 50,
        "host-ping-1472-df-10": host["ping_max_frame"]["received"] == 10,
        "host-udp-echo-200-content": host["udp_echo"]["echoed_ok"] == 200,
        "host-udp-echo-max-1472": host["udp_echo"]["max_size_ok"] == 1472,
        f"host-tcp-echo-{args.tcp_connections}x{args.tcp_bytes}-exact":
            tcp["all_exact"] and len(tcp["runs"]) == args.tcp_connections,
        # k_device_owned must never be hidden: the driver reporting it fails the run.
        "target-no-device-owned": not report["device_owned_reported"],
        "flash-firmware-restored": report["restored_flash_firmware"],
    }
    report["host_checks"] = checks
    summary = report.get("summary")
    target_pass = summary is not None and summary["result"] == "PASS"
    all_pass = target_pass and all(checks.values())
    for name, passed in checks.items():
        print(f"  {name}: {'PASS' if passed else 'FAIL'}")
    for run in tcp["runs"]:
        print(f"  tcp[{run['index']}]: ok={run.get('ok')} {run.get('received')}/{run['size']} B "
              f"{run.get('echo_mbit_s')} Mbit/s")
    if summary:
        print(f"  target: {summary['pass']}/{summary['total']} {summary['result']}")
    else:
        print("  target: no MSOS_SUMMARY")
    return finish("PASS" if all_pass else "FAIL", 0 if all_pass else 1)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
