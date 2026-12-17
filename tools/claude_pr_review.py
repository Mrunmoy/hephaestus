#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Automated PR reviewer: local `claude` CLI plus the GitHub inline review API."""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Any


HUNK_RE = re.compile(r"^@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@")
MAX_DIFF_CHARS = 300_000  # per Claude call, about 75k tokens
MAX_BATCHES = 6
MAX_INLINE_COMMENTS = 30


def run_cmd(cmd: list[str], stdin_text: str | None = None) -> str:
    proc = subprocess.run(
        cmd,
        input=stdin_text,
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"Command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"stdout: {proc.stdout}\nstderr: {proc.stderr}"
        )
    return proc.stdout


# Review order: public interfaces and driver code first, then tests and tooling, docs last.
REVIEW_PRIORITY = ("include/", "src/", "tests/", "hw_tests/", "examples/", "tools/", "cmake/")
# Captured hardware logs and machine-readable results are evidence, not code to review.
SKIPPED_PREFIXES = ("docs/evidence/",)


def fetch_pr_diff(repo: str, pr: int) -> str:
    """Return the PR diff; GitHub refuses diffs over 20000 lines, so fall back to local git."""
    try:
        return run_cmd(["gh", "pr", "diff", str(pr), "--repo", repo])
    except RuntimeError as exc:
        if "too_large" not in str(exc) and "406" not in str(exc):
            raise
    info = json.loads(
        run_cmd(["gh", "pr", "view", str(pr), "--repo", repo, "--json", "baseRefName,headRefOid"])
    )
    base_ref = f"refs/remotes/origin/{info['baseRefName']}"
    run_cmd(["git", "fetch", "--no-tags", "origin",
             f"+refs/heads/{info['baseRefName']}:{base_ref}", info["headRefOid"]])
    return run_cmd(["git", "diff", "--no-color", f"{base_ref}...{info['headRefOid']}"])


def split_file_diffs(diff_text: str) -> list[tuple[str, str]]:
    """Split a unified diff into (path, text) per file, keeping each file's text intact."""
    files: list[tuple[str, str]] = []
    current: list[str] = []
    path = ""
    for line in diff_text.splitlines(keepends=True):
        if line.startswith("diff --git ") and current:
            files.append((path, "".join(current)))
            current = []
        if line.startswith("diff --git "):
            path = line.rsplit(" b/", 1)[-1].strip()
        current.append(line)
    if current:
        files.append((path, "".join(current)))
    return files


def batch_for_review(diff_text: str, limit: int) -> tuple[list[str], list[str]]:
    """Pack whole files, in priority order, into batches of at most `limit` annotated chars.

    Returns the batches and the paths left out: captured evidence, files bigger than one
    batch, and files beyond MAX_BATCHES.
    """
    def rank(item: tuple[str, str]) -> int:
        for index, prefix in enumerate(REVIEW_PRIORITY):
            if item[0].startswith(prefix):
                return index
        return len(REVIEW_PRIORITY)

    batches: list[list[str]] = [[]]
    used = 0
    omitted: list[str] = []
    for path, text in sorted(split_file_diffs(diff_text), key=rank):
        # Annotation adds roughly 10 chars per line; budget against the annotated size.
        cost = len(text) + 10 * text.count("\n")
        if path.startswith(SKIPPED_PREFIXES) or cost > limit:
            omitted.append(path)
            continue
        if used + cost > limit:
            if len(batches) == MAX_BATCHES:
                omitted.append(path)
                continue
            batches.append([])
            used = 0
        batches[-1].append(text)
        used += cost
    return ["".join(batch) for batch in batches if batch], omitted


def parse_diff_with_line_numbers(diff_text: str) -> tuple[str, dict[str, set[int]]]:
    """Annotate added/context lines with right-side line numbers and collect valid lines."""
    valid_lines: dict[str, set[int]] = {}
    annotated: list[str] = []
    current_file: str | None = None
    right_line = 0

    for raw_line in diff_text.splitlines():
        if raw_line.startswith("diff --git "):
            current_file = None
            annotated.append(raw_line)
            continue
        if raw_line.startswith("+++ b/"):
            current_file = raw_line[6:].strip()
            valid_lines.setdefault(current_file, set())
            annotated.append(raw_line)
            continue
        if raw_line.startswith("--- "):
            annotated.append(raw_line)
            continue

        m = HUNK_RE.match(raw_line)
        if m:
            right_line = int(m.group(1))
            annotated.append(raw_line)
            continue

        if current_file is None:
            annotated.append(raw_line)
            continue

        if raw_line.startswith("+") and not raw_line.startswith("+++"):
            valid_lines[current_file].add(right_line)
            annotated.append(f"[L{right_line}] {raw_line}")
            right_line += 1
        elif raw_line.startswith(" "):
            valid_lines[current_file].add(right_line)
            annotated.append(f"[L{right_line}] {raw_line}")
            right_line += 1
        elif raw_line.startswith("-"):
            annotated.append(f"[DEL] {raw_line}")
        else:
            annotated.append(raw_line)

    return "\n".join(annotated), valid_lines


def extract_json_object(raw: str) -> dict[str, Any]:
    """Extract the review JSON object from Claude's response."""
    text = raw.strip()
    if text.startswith("```"):
        lines = text.splitlines()
        if lines and lines[0].startswith("```"):
            lines = lines[1:]
        if lines and lines[-1].strip() == "```":
            lines = lines[:-1]
        text = "\n".join(lines).strip()

    try:
        parsed = json.loads(text)
        if isinstance(parsed, dict) and "result" in parsed and isinstance(parsed["result"], str):
            return extract_json_object(parsed["result"])
        if isinstance(parsed, dict):
            return parsed
    except json.JSONDecodeError:
        pass

    start = text.find("{")
    end = text.rfind("}")
    if start != -1 and end != -1 and end > start:
        return json.loads(text[start : end + 1])

    raise RuntimeError(f"Could not parse JSON from Claude output:\n{raw[:1000]}")


def build_prompt(coding_standard: str, annotated_diff: str) -> str:
    return f"""You are reviewing a pull request for `hephaestus`, a freestanding C++20 MCU/SoC
driver and HAL library (STM32, Zynq, RP2040 ports).

Review strictly against the project coding standard and embedded safety rules below:
- Zero dynamic memory allocation in `include/` and `src/` (no malloc/new/std::vector/std::string/std::function).
- Compiles with -fno-exceptions and -fno-rtti; no mandatory OS dependency in driver cores.
- No `#ifdef <SoC>` branching inside `.cpp` files; SoC differences live in descriptors and `src/<soc>/`.
- Registers only through the injected `mmio_bus`; privileged instructions only in platform bindings.
- `[[nodiscard]]` on status APIs. NEVER silence errors with `(void)` or `[[maybe_unused]]`.
  A failed stop/release/DMA abort must return `k_device_owned`; never hide it.
- Every hardware poll loop is bounded by a deadline or iteration ceiling and returns a timeout status.
- Overflow-safe bounds checks before address/length arithmetic.
- DMA handoffs need correct barriers and whole-cache-line clean/invalidate.
- Naming & formatting: snake_case types/functions, m_ members, k_ constants, Allman braces,
  100 columns, no `..` relative includes, Doxygen in headers, register sequences cite manual sections.
- Unimplemented paths return `k_no_sys`/unsupported, never ok.
- No vendor PDFs or restricted third-party documents committed.
- No AI attribution anywhere (commit trailers, PR text, code, docs).

--- CODING STANDARD ---
{coding_standard}

--- ANNOTATED PR DIFF ---
Each added or context line is prefixed with `[L<number>]` giving the exact right-side line number in that file.
{annotated_diff}

--- OUTPUT FORMAT ---
Respond with ONLY a single valid JSON object (no markdown fences, no extra prose) matching:
{{
  "summary": "Concise markdown summary of the review (2-5 bullets).",
  "event": "COMMENT",
  "comments": [
    {{
      "path": "relative/path/from/repo/root",
      "line": 42,
      "body": "Specific, actionable inline review comment."
    }}
  ]
}}

Rules for JSON output:
- Use `"event": "REQUEST_CHANGES"` ONLY for real bugs, safety violations, ignored errors, or hard constraint violations; otherwise use `"event": "COMMENT"`.
- Only attach inline comments to `[L<number>]` lines present in the diff.
- Keep comments high-signal and concise (max 15 inline comments). If everything looks solid, return an empty `comments` list and a brief positive summary.
"""


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Claude inline PR review.")
    parser.add_argument("--repo", required=True, help="owner/repo")
    parser.add_argument("--pr", required=True, type=int, help="Pull request number")
    parser.add_argument("--commit", required=True, help="Head commit SHA")
    args = parser.parse_args()

    batches, omitted = batch_for_review(fetch_pr_diff(args.repo, args.pr), MAX_DIFF_CHARS)
    if not batches:
        print("Empty diff; skipping review.")
        return 0

    std_path = Path("docs/CODING_STANDARD.md")
    coding_standard = std_path.read_text(encoding="utf-8") if std_path.exists() else ""

    valid_lines: dict[str, set[int]] = {}
    summaries: list[str] = []
    raw_comments: list[Any] = []
    event = "COMMENT"
    for index, batch in enumerate(batches, start=1):
        annotated_diff, batch_lines = parse_diff_with_line_numbers(batch)
        valid_lines.update(batch_lines)
        review = extract_json_object(
            run_cmd(
                # The diff is untrusted PR content and this runs on a self-hosted runner: give
                # the model no built-in tools and no MCP servers, so text alone comes back.
                ["claude", "-p", "--output-format", "text", "--tools", "",
                 "--strict-mcp-config", "--mcp-config", '{"mcpServers":{}}'],
                stdin_text=build_prompt(coding_standard, annotated_diff),
            )
        )
        part = str(review.get("summary", "")).strip()
        if part:
            summaries.append(part if len(batches) == 1 else f"**Part {index}/{len(batches)}**\n{part}")
        raw_comments.extend(review.get("comments", []))
        if str(review.get("event", "")).upper() == "REQUEST_CHANGES":
            event = "REQUEST_CHANGES"
        print(f"Reviewed batch {index}/{len(batches)} ({len(batch_lines)} files).")

    summary = "\n\n".join(summaries) or "Automated review complete."
    if omitted:
        listed = "\n".join(f"- `{path}`" for path in omitted[:60])
        more = f"\n- ... and {len(omitted) - 60} more" if len(omitted) > 60 else ""
        summary += (
            f"\n\n### Not reviewed ({len(omitted)} files)\n"
            "Captured evidence, or beyond the review size limit:\n" + listed + more
        )

    inline_comments: list[dict[str, Any]] = []
    fallback_notes: list[str] = []

    for count, item in enumerate(raw_comments):
        path = str(item.get("path", "")).strip()
        body = str(item.get("body", "")).strip()
        try:
            line = int(item.get("line", 0))
        except (TypeError, ValueError):
            line = 0

        if not path or not body:
            continue

        # Past the inline cap a finding still reaches the PR, as a note in the review body.
        if count < MAX_INLINE_COMMENTS and path in valid_lines and line in valid_lines[path]:
            inline_comments.append(
                {
                    "path": path,
                    "line": line,
                    "side": "RIGHT",
                    "body": body,
                }
            )
        else:
            fallback_notes.append(f"- `{path}:{line}` — {body}")

    if fallback_notes:
        summary += "\n\n### Additional Notes\n" + "\n".join(fallback_notes)

    payload: dict[str, Any] = {
        "commit_id": args.commit,
        "body": summary,
        "event": event,
        "comments": inline_comments,
    }

    # Note: GitHub forbids REQUEST_CHANGES on your own PR when using the PR author's token;
    # fall back to COMMENT if needed.
    try:
        run_cmd(
            [
                "gh",
                "api",
                "-X",
                "POST",
                f"repos/{args.repo}/pulls/{args.pr}/reviews",
                "--input",
                "-",
            ],
            stdin_text=json.dumps(payload),
        )
    except RuntimeError as exc:
        if event != "COMMENT" and "422" in str(exc):
            payload["event"] = "COMMENT"
            run_cmd(
                [
                    "gh",
                    "api",
                    "-X",
                    "POST",
                    f"repos/{args.repo}/pulls/{args.pr}/reviews",
                    "--input",
                    "-",
                ],
                stdin_text=json.dumps(payload),
            )
        else:
            raise

    print(
        f"Posted PR #{args.pr} review ({payload['event']}) with {len(inline_comments)} inline comment(s)."
    )
    return 0


if __name__ == "__main__":
    # Ensure gh uses GITHUB_TOKEN from Actions environment cleanly.
    if "GITHUB_TOKEN" in os.environ and "GH_TOKEN" not in os.environ:
        os.environ["GH_TOKEN"] = os.environ["GITHUB_TOKEN"]
    raise SystemExit(main())
