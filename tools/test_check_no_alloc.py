#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Unit tests for tools/check_no_alloc.py (including ILP32 ARM symbol detection)."""

from __future__ import annotations

import unittest

import check_no_alloc


class CheckNoAllocTest(unittest.TestCase):
    def test_detects_ilp32_arm_sized_delete_and_aligned_new(self) -> None:
        sample_nm = (
            "pl330_dma.cpp.obj:\n"
            "         U _ZdlPvj\n"
            "         U _ZnwjSt11align_val_t\n"
            "         U __cxa_end_cleanup\n"
            "         U memcpy\n"
        )
        violations = check_no_alloc.parse_nm_output("libhephaestus_hal.a", sample_nm)
        self.assertEqual(len(violations), 3)
        self.assertIn("_ZdlPvj", violations[0])
        self.assertIn("_ZnwjSt11align_val_t", violations[1])
        self.assertIn("__cxa_end_cleanup", violations[2])

    def test_detects_c_allocator_with_version_suffix(self) -> None:
        sample_nm = "gem.cpp.obj:\n         U malloc@GLIBC_2.2.5\n"
        violations = check_no_alloc.parse_nm_output("libhephaestus_hal.a", sample_nm)
        self.assertEqual(len(violations), 1)
        self.assertIn("malloc@GLIBC_2.2.5", violations[0])

    def test_accepts_clean_embedded_symbols(self) -> None:
        sample_nm = "uart.cpp.obj:\n         U memcpy\n         U memset\n"
        self.assertEqual(check_no_alloc.parse_nm_output("libhephaestus_hal.a", sample_nm), [])


if __name__ == "__main__":
    unittest.main()
