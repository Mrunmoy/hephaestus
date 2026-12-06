#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Automated QEMU and Renode bare-metal emulation runner for Hephaestus."""

from __future__ import annotations

import argparse
import dataclasses
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Iterable


CASE_RE = re.compile(r"MSOS_CASE:([^:\s]+):([^:\s]+):(PASS|FAIL|SKIP)(?:\s*\(([^)]*)\))?")
METRIC_RE = re.compile(r"MSOS_METRIC:([^:\s]+):([^:\s=]+)=([^:\s]+):([^\s]+)")
SUMMARY_RE = re.compile(
    r"MSOS_SUMMARY:([^:\s]+):pass=(\d+):total=(\d+):result=(PASS|FAIL)"
)


@dataclasses.dataclass
class SuiteResult:
    """Parsed MSOS_* suite execution output."""

    engine: str
    target: str
    suite: str
    cases: dict[str, str]
    case_notes: dict[str, str]
    metrics: dict[str, tuple[str, str]]
    reported_pass: int
    reported_total: int
    reported_result: str
    effective_pass: bool
    attribution: str
    raw_log: str


def find_tool(binary_name: str, nix_glob_patterns: Iterable[str]) -> str | None:
    """Locate a binary on PATH or in standard Nix store paths."""
    found = shutil.which(binary_name)
    if found:
        return found
    candidates: list[str] = []
    for pattern in nix_glob_patterns:
        candidates.extend(glob.glob(pattern))
    candidates = [c for c in candidates if os.access(c, os.X_OK)]
    candidates.sort()
    return candidates[-1] if candidates else None


def parse_msos_output(
    text: str,
    engine: str,
    target: str,
    allowed_unmodeled_failures: set[str] | None = None,
    allowed_skips: set[str] | None = None,
    attribution: str = "",
) -> SuiteResult:
    """Parse MSOS_CASE, MSOS_METRIC, and MSOS_SUMMARY lines from captured log text."""
    cases: dict[str, str] = {}
    case_notes: dict[str, str] = {}
    metrics: dict[str, tuple[str, str]] = {}
    suite = target
    rep_pass = 0
    rep_total = 0
    rep_result = "MISSING"

    for line in text.splitlines():
        m_case = CASE_RE.search(line)
        if m_case:
            suite = m_case.group(1)
            case_name = m_case.group(2)
            status = m_case.group(3)
            cases[case_name] = status
            if m_case.group(4):
                case_notes[case_name] = m_case.group(4).strip()
            continue

        m_metric = METRIC_RE.search(line)
        if m_metric:
            suite = m_metric.group(1)
            metrics[m_metric.group(2)] = (m_metric.group(3), m_metric.group(4))
            continue

        m_sum = SUMMARY_RE.search(line)
        if m_sum:
            suite = m_sum.group(1)
            rep_pass = int(m_sum.group(2))
            rep_total = int(m_sum.group(3))
            rep_result = m_sum.group(4)

    unmodeled = allowed_unmodeled_failures or set()
    skips_ok = allowed_skips or set()

    if rep_result == "MISSING" or not cases:
        effective = False
    else:
        effective = True
        for name, status in cases.items():
            if status == "PASS":
                continue
            if status == "SKIP" and name in skips_ok:
                continue
            if status == "FAIL" and name in unmodeled:
                continue
            effective = False
            break

    return SuiteResult(
        engine=engine,
        target=target,
        suite=suite,
        cases=cases,
        case_notes=case_notes,
        metrics=metrics,
        reported_pass=rep_pass,
        reported_total=rep_total,
        reported_result=rep_result,
        effective_pass=effective,
        attribution=attribution,
        raw_log=text,
    )


def ensure_hw_builds(root: Path, targets: list[str]) -> None:
    """Configure and build bare-metal hw_tests suites for requested targets."""
    soc_map = {
        "stm32f207": ("stm32f207zgt6", "hw-stm32f207zgt6"),
        "stm32f407": ("stm32f407zgt6", "hw-stm32f407zgt6"),
        "stm32h743": ("stm32h743iit6", "hw-stm32h743iit6"),
        "zynq7000": ("zynq7000", "hw-zynq7000"),
    }
    toolchain = root / "cmake/toolchains/arm-none-eabi-gcc.cmake"
    for tgt in targets:
        soc, bdir_name = soc_map[tgt]
        bdir = root / "build" / bdir_name
        cmd_cfg = [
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
            f"-DHEPHAESTUS_SOC={soc}",
        ]
        subprocess.run(cmd_cfg, check=True)
        subprocess.run(["cmake", "--build", str(bdir), "-j"], check=True)


def run_renode_target(renode_bin: str, root: Path, target: str) -> SuiteResult:
    """Execute one Renode validation script and parse its UART output."""
    resc = root / "tests/emulation/renode" / f"{target}.resc"
    if not resc.exists():
        raise FileNotFoundError(f"Missing Renode script: {resc}")

    sleep_sec = 3 if target == "zynq7000" else 2
    with tempfile.TemporaryDirectory(prefix=f"hephaestus_renode_{target}_") as td:
        log_path = Path(td) / f"{target}.log"
        cmd_script = (
            f"logFile @{log_path}\n"
            f"i @{resc}\n"
            "start\n"
            f"sleep {sleep_sec}\n"
            "quit\n"
        )
        proc = subprocess.run(
            [renode_bin, "--disable-gui", "--plain", "-P", "-1", "-e", cmd_script],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=30,
            cwd=str(root),
        )
        log_text = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
        if not log_text:
            log_text = (proc.stdout or "") + "\n" + (proc.stderr or "")
    return parse_msos_output(
        log_text,
        engine="renode",
        target=target,
        attribution="Full peripheral model in Renode",
    )


def run_qemu_target(qemu_bin: str, root: Path, target: str) -> SuiteResult | None:
    """Execute one QEMU validation suite where QEMU provides a machine model."""
    configs: dict[str, tuple[list[str], Path, set[str], set[str], str, int]] = {
        "zynq7000": (
            ["-M", "xilinx-zynq-a9", "-m", "256M"],
            root / "build/hw-zynq7000/hw_tests/hephaestus_zynq_emu_suite.elf",
            {"gpio-mio"},
            set(),
            "QEMU xilinx-zynq-a9 omits xlnx,ps7-gpio (0xE000A000)",
            4,
        ),
        "stm32f207": (
            ["-M", "netduino2"],
            root / "build/hw-stm32f207zgt6/hw_tests/hephaestus_stm32f207_hw_suite.elf",
            {"crc-mpeg2-golden", "gpio-bsrr-readback", "tim2-nvic-irq"},
            {"rng-read"},
            "QEMU netduino2 leaves CRC/GPIO/RNG/TIM7 unimplemented and compresses TIM5 vs TIM2 timebase",
            6,
        ),
        "stm32f407": (
            ["-M", "netduinoplus2"],
            root / "build/hw-stm32f407zgt6/hw_tests/hephaestus_stm32f407_hw_suite.elf",
            {"crc-mpeg2-golden", "gpio-bsrr-readback", "tim2-nvic-irq"},
            {"rng-read"},
            "QEMU netduinoplus2 leaves CRC/GPIO/RNG/TIM7 unimplemented and compresses TIM5 vs TIM2 timebase",
            6,
        ),
    }
    if target not in configs:
        return None

    mach_args, elf_path, allowed_fails, allowed_skips, attr, timeout_sec = configs[target]
    if not elf_path.exists():
        raise FileNotFoundError(f"Missing ELF for QEMU target {target}: {elf_path}")

    cmd = [
        qemu_bin,
        *mach_args,
        "-nographic",
        "-serial",
        "stdio",
        "-monitor",
        "none",
        "-kernel",
        str(elf_path),
    ]
    out_text = ""
    try:
        proc = subprocess.run(
            cmd,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout_sec,
            cwd=str(root),
        )
        out_text = (proc.stdout or "") + "\n" + (proc.stderr or "")
    except subprocess.TimeoutExpired as exc:
        stdout_b = exc.stdout or b""
        stderr_b = exc.stderr or b""
        if isinstance(stdout_b, bytes):
            out_text = stdout_b.decode("utf-8", errors="replace") + "\n" + stderr_b.decode(
                "utf-8", errors="replace"
            )
        else:
            out_text = str(stdout_b) + "\n" + str(stderr_b)

    return parse_msos_output(
        out_text,
        engine="qemu",
        target=target,
        allowed_unmodeled_failures=allowed_fails,
        allowed_skips=allowed_skips,
        attribution=attr,
    )


def format_report(results: list[SuiteResult]) -> str:
    """Format a concise text/Markdown summary of emulation results."""
    lines = [
        "=== Hephaestus Emulation Validation Report ===",
        "",
        "| Engine | Target | Raw Summary | Modeled Gate | Attribution |",
        "|---|---|---:|---:|---|",
    ]
    for r in results:
        raw = f"{r.reported_pass}/{r.reported_total} ({r.reported_result})"
        gate = "PASS" if r.effective_pass else "FAIL"
        lines.append(f"| {r.engine} | {r.target} | {raw} | {gate} | {r.attribution} |")
    lines.append("")
    for r in results:
        lines.append(f"[{r.engine}:{r.target}] cases={r.cases}")
        if r.metrics:
            lines.append(f"[{r.engine}:{r.target}] metrics={r.metrics}")
    return "\n".join(lines) + "\n"


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Run Hephaestus QEMU and Renode validation suites.")
    parser.add_argument(
        "--target",
        choices=["all", "zynq7000", "stm32f207", "stm32f407", "stm32h743"],
        default="all",
    )
    parser.add_argument("--engine", choices=["all", "renode", "qemu"], default="all")
    parser.add_argument("--build", action="store_true", help="Rebuild hw_tests ELFs before running.")
    parser.add_argument("--out-dir", default="build/emu-reports", help="Report output directory.")
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parent.parent
    targets = (
        ["zynq7000", "stm32f207", "stm32f407", "stm32h743"]
        if args.target == "all"
        else [args.target]
    )

    if args.build:
        ensure_hw_builds(root, targets)

    renode_bin = find_tool("renode", ["/nix/store/*renode*/bin/renode"])
    qemu_bin = find_tool("qemu-system-arm", ["/nix/store/*qemu*/bin/qemu-system-arm"])

    results: list[SuiteResult] = []
    if args.engine in ("all", "renode"):
        if not renode_bin:
            print("Error: renode binary not found.", file=sys.stderr)
            return 2
        for tgt in targets:
            results.append(run_renode_target(renode_bin, root, tgt))

    if args.engine in ("all", "qemu"):
        if not qemu_bin:
            print("Error: qemu-system-arm binary not found.", file=sys.stderr)
            return 2
        for tgt in targets:
            res = run_qemu_target(qemu_bin, root, tgt)
            if res is not None:
                results.append(res)

    out_dir = root / args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    text_report = format_report(results)
    (out_dir / "emulation_report.txt").write_text(text_report, encoding="utf-8")

    json_payload = [dataclasses.asdict(r) for r in results]
    for item in json_payload:
        item.pop("raw_log", None)
    (out_dir / "emulation_report.json").write_text(
        json.dumps(json_payload, indent=2) + "\n", encoding="utf-8"
    )

    print(text_report, end="")
    all_ok = all(r.effective_pass for r in results) and len(results) > 0
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
