# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

"""Local checks for the release helper. These tests must not publish."""

from __future__ import annotations

import subprocess
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RELEASE = ROOT / "tools" / "release.sh"
sys.path.insert(0, str(ROOT / "tools"))
import release_gate  # noqa: E402


class ReleaseLocalCheckTest(unittest.TestCase):
    def test_next_version_is_initial_independent_release(self) -> None:
        proc = subprocess.run(
            [str(RELEASE), "next-version"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
        )
        tag = proc.stdout.strip()
        self.assertRegex(tag, r"^v[0-9]+\.[0-9]+\.[0-9]+$")
        self.assertNotIn(tag, {"v0.4.0", "v0.16.0"})
        for name, sha in (
            ("v0.4.0", "182d95af35ed937349e7abebeb7993a755a15c62"),
            ("v0.16.0", "f2e0293832e1c52fe70cc0241ce1dfe2efea6a57"),
        ):
            pinned = subprocess.run(
                ["git", "rev-parse", f"{name}^{{}}"],
                cwd=ROOT,
                check=True,
                capture_output=True,
                text=True,
            )
            self.assertEqual(pinned.stdout.strip(), sha)
        refused = subprocess.run(
            [str(RELEASE), "resolve-tag", "v0.16.0"],
            cwd=ROOT,
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(refused.returncode, 0)
        self.assertIn("predecessor", refused.stderr)
        listed = subprocess.run(
            ["git", "tag", "--list", "v[0-9]*.[0-9]*.[0-9]*"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
        )
        independent = [
            name
            for name in listed.stdout.split()
            if name not in {"v0.4.0", "v0.16.0"}
        ]
        if not independent:
            self.assertEqual(tag, "v0.1.0")

    def test_check_does_not_publish(self) -> None:
        proc = subprocess.run(
            [str(RELEASE), "check"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
        )
        self.assertIn("Nothing was tagged or published", proc.stdout)
        self.assertNotIn("gh release create", proc.stdout)
        notes = ROOT / "dist" / "RELEASE_NOTES.local.md"
        self.assertTrue(notes.is_file())
        text = notes.read_text(encoding="utf-8")
        version = subprocess.run(
            [str(RELEASE), "next-version"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
        ).stdout.strip()
        for soc in ("stm32f207zgt6", "stm32f407zgt6", "stm32h743iit6", "zynq7000"):
            self.assertIn(f"hephaestus-{version}-{soc}.tar.gz", text)
        self.assertIn("SHA256SUMS.txt", text)
        self.assertNotIn("v0.16.0", text)
        self.assertNotIn("v0.4.0", text)

    def test_trigger_refuses_without_approval(self) -> None:
        proc = subprocess.run(
            [str(RELEASE), "trigger", "v0.0.0-local"],
            cwd=ROOT,
            capture_output=True,
            text=True,
        )
        self.assertEqual(proc.returncode, 2)
        self.assertIn("Refusing to dispatch", proc.stderr)
        self.assertNotIn("release create", proc.stdout + proc.stderr)


class ReleaseGateTest(unittest.TestCase):
    SHA = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"

    def test_manual_dispatch_requires_successful_main_ci(self) -> None:
        allowed, reason = release_gate.decide(
            "workflow_dispatch",
            self.SHA,
            runs=[
                {
                    "name": "CI",
                    "path": ".github/workflows/ci.yml",
                    "head_sha": self.SHA,
                    "head_branch": "main",
                    "event": "push",
                    "conclusion": "success",
                }
            ],
        )
        self.assertTrue(allowed)
        self.assertIn("selected commit", reason)

        refused, _ = release_gate.decide(
            "workflow_dispatch",
            self.SHA,
            runs=[
                {
                    "name": "CI",
                    "head_sha": self.SHA,
                    "head_branch": "main",
                    "event": "push",
                    "conclusion": "failure",
                }
            ],
        )
        self.assertFalse(refused)

        other, _ = release_gate.decide(
            "workflow_dispatch",
            self.SHA,
            runs=[
                {
                    "name": "CI",
                    "head_sha": "b" * 40,
                    "head_branch": "main",
                    "event": "push",
                    "conclusion": "success",
                }
            ],
        )
        self.assertFalse(other)

    def test_automatic_release_requires_merge_into_main(self) -> None:
        allowed, _ = release_gate.decide(
            "workflow_run",
            self.SHA,
            ci_conclusion="success",
            ci_event="push",
            ci_head_branch="main",
            ci_repository="Mrunmoy/hephaestus",
            repository="Mrunmoy/hephaestus",
            pulls=[
                {
                    "merged_at": "2026-12-08T00:00:00Z",
                    "merge_commit_sha": self.SHA,
                    "base": {"ref": "main"},
                }
            ],
        )
        self.assertTrue(allowed)

        other_base, _ = release_gate.decide(
            "workflow_run",
            self.SHA,
            ci_conclusion="success",
            ci_event="push",
            ci_head_branch="main",
            pulls=[
                {
                    "merged_at": "2026-12-08T00:00:00Z",
                    "merge_commit_sha": self.SHA,
                    "base": {"ref": "develop"},
                }
            ],
        )
        self.assertFalse(other_base)

        direct_push, _ = release_gate.decide(
            "workflow_run",
            self.SHA,
            ci_conclusion="success",
            ci_event="push",
            ci_head_branch="main",
            pulls=[],
        )
        self.assertFalse(direct_push)

        pull_request_ci, _ = release_gate.decide(
            "workflow_run",
            self.SHA,
            ci_conclusion="success",
            ci_event="pull_request",
            ci_head_branch="main",
            pulls=[
                {
                    "merged_at": "2026-12-08T00:00:00Z",
                    "merge_commit_sha": self.SHA,
                    "base": {"ref": "main"},
                }
            ],
        )
        self.assertFalse(pull_request_ci)


if __name__ == "__main__":
    unittest.main()
