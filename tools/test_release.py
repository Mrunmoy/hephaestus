# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

"""Local checks for the release helper. These tests must not publish."""

from __future__ import annotations

import subprocess
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RELEASE = ROOT / "tools" / "release.sh"


class ReleaseLocalCheckTest(unittest.TestCase):
    def test_next_version_is_semver(self) -> None:
        proc = subprocess.run(
            [str(RELEASE), "next-version"],
            cwd=ROOT,
            check=True,
            capture_output=True,
            text=True,
        )
        tag = proc.stdout.strip()
        self.assertRegex(tag, r"^v[0-9]+\.[0-9]+\.[0-9]+$")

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
        self.assertIn("hephaestus-", text)
        self.assertIn("SHA256SUMS.txt", text)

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


if __name__ == "__main__":
    unittest.main()
