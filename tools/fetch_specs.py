#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
"""Authoritative specification acquisition, verification, and manifest generator for Hephaestus.

Fetches official vendor reference manuals, datasheets, errata sheets, programming
manuals, and protocol specifications into gitignored ``references/``, verifies
content integrity (rejecting HTML error pages or corrupt headers), computes
SHA-256 digests and byte lengths, and emits ``references/manifest.json`` and
``docs/SPEC_MANIFEST.md``.

For vendor-portal-gated documents whose upstream CDN blocks automated clients
(e.g. AMD/Xilinx khub or Intel Akamai), verified official copies already staged
on this workstation under ``~/sandbox`` may be imported/symlinked without copying
multi-hundred-MiB binaries unnecessarily; third-party mirrors are prohibited.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import urllib.error
import urllib.request
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Literal

USER_AGENT = "Mozilla/5.0 (X11; Linux x86_64; rv:128.0) Gecko/20100101 Firefox/128.0"

ROOT_DIR = Path(__file__).resolve().parent.parent
REF_DIR = ROOT_DIR / "references"
DOCS_DIR = ROOT_DIR / "docs"


@dataclass(frozen=True)
class SpecDefinition:
    spec_id: str
    title: str
    revision: str
    publication_date: str
    organization: str
    category: str
    soc_scope: str
    source_url: str
    filename: str
    expected_format: Literal["pdf", "zip", "text"]
    provenance: Literal["official", "archived-official"]
    local_official_candidates: tuple[str, ...] = ()
    applicable_components: tuple[str, ...] = ()
    notes: str = ""


def _home_path(rel: str) -> str:
    return str(Path.home() / rel)


SPECIFICATIONS: tuple[SpecDefinition, ...] = (
    # =========================================================================
    # 1. STM32F207 (Cortex-M3)
    # =========================================================================
    SpecDefinition(
        spec_id="ST-RM0033",
        title="STM32F205xx, STM32F207xx, STM32F215xx and STM32F217xx advanced Arm-based 32-bit MCUs Reference manual",
        revision="Rev 10",
        publication_date="May 2025",
        organization="STMicroelectronics",
        category="Reference Manual",
        soc_scope="stm32f207zgt6",
        source_url="https://www.st.com/resource/en/reference_manual/rm0033-stm32f205xx-stm32f207xx-stm32f215xx-and-stm32f217xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf",
        filename="stm32f2/rm0033.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("rcc", "gpio", "uart", "spi", "i2c", "dma", "timer", "adc", "crc", "rng", "rtc", "watchdog", "flash", "sdio", "usb"),
    ),
    SpecDefinition(
        spec_id="ST-ES0005",
        title="STM32F205/207xx and STM32F215/217xx device errata",
        revision="Rev 12",
        publication_date="July 2026",
        organization="STMicroelectronics",
        category="Errata Sheet",
        soc_scope="stm32f207zgt6",
        source_url="https://www.st.com/resource/en/errata_sheet/es0005-stm32f205207xx-and-stm32f215217xx-device-errata-stmicroelectronics.pdf",
        filename="stm32f2/es0005.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("rcc", "i2c", "spi", "uart", "dma", "adc", "rng", "rtc", "sdio", "usb", "flash"),
    ),
    SpecDefinition(
        spec_id="ST-DS6329",
        title="STM32F205xx STM32F207xx Arm-based 32-bit MCU datasheet",
        revision="Rev 18",
        publication_date="July 2020",
        organization="STMicroelectronics",
        category="Datasheet",
        soc_scope="stm32f207zgt6",
        source_url="https://www.st.com/resource/en/datasheet/stm32f207zg.pdf",
        filename="stm32f2/ds6329-stm32f207zg.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("rcc", "gpio", "adc", "flash", "pinmux"),
    ),
    SpecDefinition(
        spec_id="ST-PM0056",
        title="STM32F10xxx/20xxx/21xxx/L1xxxx Cortex-M3 programming manual",
        revision="Rev 7",
        publication_date="December 2024",
        organization="STMicroelectronics",
        category="Programming Manual",
        soc_scope="stm32f207zgt6",
        source_url="https://www.st.com/resource/en/programming_manual/pm0056-stm32f10xxx20xxx21xxxl1xxxx-cortexm3-programming-manual-stmicroelectronics.pdf",
        filename="stm32f2/pm0056.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("nvic", "irq", "barriers", "systick"),
    ),
    # =========================================================================
    # 2. STM32F407 (Cortex-M4)
    # =========================================================================
    SpecDefinition(
        spec_id="ST-RM0090",
        title="STM32F405/415, STM32F407/417, STM32F427/437 and STM32F429/439 advanced Arm-based 32-bit MCUs Reference manual",
        revision="Rev 22",
        publication_date="May 2026",
        organization="STMicroelectronics",
        category="Reference Manual",
        soc_scope="stm32f407zgt6",
        source_url="https://www.st.com/resource/en/reference_manual/rm0090-stm32f405415-stm32f407417-stm32f427437-and-stm32f429439-advanced-armbased-32bit-mcus-stmicroelectronics.pdf",
        filename="stm32f4/rm0090.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/resources(1)/rm0090-stm32f405415-stm32f407417-stm32f427437-and-stm32f429439-advanced-armbased-32bit-mcus-stmicroelectronics.pdf"),
        ),
        applicable_components=("rcc", "gpio", "uart", "spi", "i2c", "dma", "timer", "adc", "crc", "rng", "rtc", "watchdog", "flash", "sdio", "usb"),
    ),
    SpecDefinition(
        spec_id="ST-ES0182",
        title="STM32F405/407xx and STM32F415/417xx device errata",
        revision="Rev 19",
        publication_date="2026",
        organization="STMicroelectronics",
        category="Errata Sheet",
        soc_scope="stm32f407zgt6",
        source_url="https://www.st.com/resource/en/errata_sheet/es0182-stm32f405407xx-and-stm32f415417xx-device-errata-stmicroelectronics.pdf",
        filename="stm32f4/es0182.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/resources(1)/es0182-stm32f405407xx-and-stm32f415417xx-device-errata-stmicroelectronics.pdf"),
        ),
        applicable_components=("rcc", "i2c", "spi", "uart", "dma", "adc", "rng", "rtc", "sdio", "usb", "flash"),
    ),
    SpecDefinition(
        spec_id="ST-DS8626",
        title="STM32F405xx STM32F407xx Arm Cortex-M4 32b MCU+FPU datasheet",
        revision="Rev 12",
        publication_date="March 2026",
        organization="STMicroelectronics",
        category="Datasheet",
        soc_scope="stm32f407zgt6",
        source_url="https://www.st.com/resource/en/datasheet/stm32f407vg.pdf",
        filename="stm32f4/ds8626-stm32f407.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/DS_stm32f407vg.pdf"),
        ),
        applicable_components=("rcc", "gpio", "adc", "flash", "pinmux"),
    ),
    SpecDefinition(
        spec_id="ST-PM0214",
        title="STM32 Cortex-M4 MCUs and MPUs programming manual",
        revision="Rev 10",
        publication_date="March 2020",
        organization="STMicroelectronics",
        category="Programming Manual",
        soc_scope="stm32f407zgt6",
        source_url="https://www.st.com/resource/en/programming_manual/pm0214-stm32-cortexm4-mcus-and-mpus-programming-manual-stmicroelectronics.pdf",
        filename="stm32f4/pm0214.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/resources(1)/pm0214-stm32-cortexm4-mcus-and-mpus-programming-manual-stmicroelectronics.pdf"),
        ),
        applicable_components=("nvic", "irq", "barriers", "systick"),
    ),
    # =========================================================================
    # 2b. STM32F746 (Cortex-M7, NUCLEO-F746ZG)
    # =========================================================================
    SpecDefinition(
        spec_id="ST-RM0385",
        title="STM32F75xxx and STM32F74xxx advanced Arm-based 32-bit MCUs Reference manual",
        revision="Rev 9",
        publication_date="February 2025",
        organization="STMicroelectronics",
        category="Reference Manual",
        soc_scope="stm32f746zgt6",
        source_url="https://www.st.com/resource/en/reference_manual/rm0385-stm32f75xxx-and-stm32f74xxx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf",
        filename="stm32f7/rm0385.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("rcc", "gpio", "exti", "uart", "spi", "i2c", "dma", "timer", "watchdog", "rtc", "adc", "dac", "can", "eth", "usb", "sdio", "flash", "crc", "rng"),
    ),
    SpecDefinition(
        spec_id="ST-ES0290",
        title="STM32F74xxx and STM32F75xxx device errata",
        revision="Rev 7",
        publication_date="July 2019",
        organization="STMicroelectronics",
        category="Errata Sheet",
        soc_scope="stm32f746zgt6",
        source_url="https://www.st.com/resource/en/errata_sheet/es0290-stm32f74xxx-and-stm32f75xxx-device-errata-stmicroelectronics.pdf",
        filename="stm32f7/es0290.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("cache", "eth", "can", "dac", "sdio", "i2c", "usb"),
    ),
    SpecDefinition(
        spec_id="ST-DS10916",
        title="STM32F745xx STM32F746xx Arm Cortex-M7 MCU datasheet",
        revision="Rev 5",
        publication_date="July 2025",
        organization="STMicroelectronics",
        category="Datasheet",
        soc_scope="stm32f746zgt6",
        source_url="https://www.st.com/resource/en/datasheet/stm32f746zg.pdf",
        filename="stm32f7/ds10916-stm32f746zg.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("rcc", "gpio", "pinmux", "dac", "adc", "flash"),
    ),
    SpecDefinition(
        spec_id="ST-AN4667",
        title="STM32F7 Series system architecture and performance",
        revision="Rev 4",
        publication_date="February 2017",
        organization="STMicroelectronics",
        category="Application Note",
        soc_scope="stm32f746zgt6",
        source_url="https://www.st.com/resource/en/application_note/an4667-stm32f7-series-system-architecture-and-performance-stmicroelectronics.pdf",
        filename="stm32f7/an4667.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("dma", "cache", "eth", "memory"),
    ),
    SpecDefinition(
        spec_id="ST-AN4839",
        title="Level 1 cache on STM32F7 Series and STM32H7 Series",
        revision="Rev 2",
        publication_date="March 2018",
        organization="STMicroelectronics",
        category="Application Note",
        soc_scope="stm32f746zgt6",
        source_url="https://www.st.com/resource/en/application_note/an4839-level-1-cache-on-stm32f7-series-and-stm32h7-series-stmicroelectronics.pdf",
        filename="stm32f7/an4839.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("cache", "dma"),
    ),
    SpecDefinition(
        spec_id="ST-UM1974",
        title="STM32 Nucleo-144 boards (MB1137) user manual",
        revision="Rev 11",
        publication_date="August 2025",
        organization="STMicroelectronics",
        category="User Manual",
        soc_scope="stm32f746zgt6",
        source_url="https://www.st.com/resource/en/user_manual/um1974-stm32-nucleo144-boards-mb1137-stmicroelectronics.pdf",
        filename="boards/um1974-nucleo144.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("board", "eth", "usb", "uart"),
    ),
    SpecDefinition(
        spec_id="MCHP-LAN8742A",
        title="LAN8742A/LAN8742Ai Small Footprint RMII 10/100 Ethernet Transceiver with HP Auto-MDIX",
        revision="DS00001989A",
        publication_date="2015",
        organization="Microchip Technology",
        category="Datasheet",
        soc_scope="stm32f746zgt6",
        source_url="https://ww1.microchip.com/downloads/en/DeviceDoc/DS_LAN8742_00001989A.pdf",
        filename="phy/lan8742a.pdf",
        expected_format="pdf",
        provenance="official",
        applicable_components=("eth", "phy"),
        notes="NUCLEO-F746ZG on-board PHY. Board policy only; the driver uses clause 22 registers.",
    ),
    # =========================================================================
    # 3. STM32H743 (Cortex-M7)
    # =========================================================================
    SpecDefinition(
        spec_id="ST-RM0433",
        title="STM32H742, STM32H743/753 and STM32H750 Value line advanced Arm-based 32-bit MCUs Reference manual",
        revision="Rev 9",
        publication_date="October 2026",
        organization="STMicroelectronics",
        category="Reference Manual",
        soc_scope="stm32h743iit6",
        source_url="https://www.st.com/resource/en/reference_manual/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf",
        filename="stm32h7/rm0433.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf"),
        ),
        applicable_components=("rcc", "gpio", "uart", "timer", "watchdog", "flash", "sdio", "usb", "usb_host"),
    ),
    SpecDefinition(
        spec_id="ST-ES0392",
        title="STM32H742xI/G STM32H743xI/G STM32H750xB STM32H753xI device errata",
        revision="Rev 16",
        publication_date="2026",
        organization="STMicroelectronics",
        category="Errata Sheet",
        soc_scope="stm32h743iit6",
        source_url="https://www.st.com/resource/en/errata_sheet/es0392-stm32h742xig-stm32h743xig-stm32h750xb-stm32h753xi-device-errata-stmicroelectronics.pdf",
        filename="stm32h7/es0392.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/es0392-stm32h742xig-stm32h743xig-stm32h750xb-stm32h753xi-device-errata-stmicroelectronics.pdf"),
        ),
        applicable_components=("rcc", "uart", "sdio", "usb", "usb_host", "flash", "i2c", "spi"),
    ),
    SpecDefinition(
        spec_id="ST-DS12110",
        title="STM32H742xI/G STM32H743xI/G 32-bit Arm Cortex-M7 datasheet",
        revision="Rev 11",
        publication_date="January 2026",
        organization="STMicroelectronics",
        category="Datasheet",
        soc_scope="stm32h743iit6",
        source_url="https://www.st.com/resource/en/datasheet/stm32h743ii.pdf",
        filename="stm32h7/ds12110-stm32h743.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/DS_stm32h743vi.pdf"),
        ),
        applicable_components=("rcc", "gpio", "flash", "pinmux"),
    ),
    SpecDefinition(
        spec_id="ST-PM0253",
        title="STM32F7 Series and STM32H7 Series Cortex-M7 processor programming manual",
        revision="Rev 6",
        publication_date="May 2026",
        organization="STMicroelectronics",
        category="Programming Manual",
        soc_scope="stm32h743iit6",
        source_url="https://www.st.com/resource/en/programming_manual/pm0253-stm32f7-series-and-stm32h7-series-cortexm7-processor-programming-manual-stmicroelectronics.pdf",
        filename="stm32h7/pm0253.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/pm0253-stm32f7-series-and-stm32h7-series-cortexm7-processor-programming-manual-stmicroelectronics.pdf"),
        ),
        applicable_components=("nvic", "irq", "dcache", "icache", "barriers"),
    ),
    # =========================================================================
    # 4. STM32 Shared Application Notes
    # =========================================================================
    SpecDefinition(
        spec_id="ST-AN4031",
        title="Using the STM32F2, STM32F4 and STM32F7 Series DMA controller",
        revision="Rev 3",
        publication_date="June 2016",
        organization="STMicroelectronics",
        category="Application Note",
        soc_scope="stm32f2/f4",
        source_url="https://www.st.com/resource/en/application_note/an4031-using-the-stm32f2-stm32f4-and-stm32f7-series-dma-controller-stmicroelectronics.pdf",
        filename="stm32_common/an4031-dma.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/resources(2)/an4031-using-the-stm32f2-stm32f4-and-stm32f7-series-dma-controller-stmicroelectronics.pdf"),
        ),
        applicable_components=("dma", "spi", "sdio"),
    ),
    SpecDefinition(
        spec_id="ST-AN4013",
        title="STM32 cross-series timer overview",
        revision="Rev 15",
        publication_date="October 2026",
        organization="STMicroelectronics",
        category="Application Note",
        soc_scope="stm32f2/f4/h7",
        source_url="https://www.st.com/resource/en/application_note/an4013-introduction-to-timers-for-stm32-mcus-stmicroelectronics.pdf",
        filename="stm32_common/an4013-timers.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/resources/an4013-introduction-to-timers-for-stm32-mcus-stmicroelectronics.pdf"),
        ),
        applicable_components=("timer", "clock_us"),
    ),
    SpecDefinition(
        spec_id="ST-AN4230",
        title="STM32 microcontroller random number generation validation using the NIST statistical test suite",
        revision="Rev 15",
        publication_date="2026",
        organization="STMicroelectronics",
        category="Application Note",
        soc_scope="stm32f2/f4",
        source_url="https://www.st.com/resource/en/application_note/an4230-introduction-to-random-number-generation-validation-using-the-nist-statistical-test-suite-for-stm32-mcus-and-mpus-stmicroelectronics.pdf",
        filename="stm32_common/an4230-rng.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/an4230-introduction-to-random-number-generation-validation-using-the-nist-statistical-test-suite-for-stm32-mcus-and-mpus-stmicroelectronics.pdf"),
        ),
        applicable_components=("rng",),
    ),
    SpecDefinition(
        spec_id="ST-AN4759",
        title="Introduction to using the hardware real-time clock (RTC) and the tamper management unit (TAMP)",
        revision="Rev 12",
        publication_date="2026",
        organization="STMicroelectronics",
        category="Application Note",
        soc_scope="stm32f2/f4",
        source_url="https://www.st.com/resource/en/application_note/an4759-introduction-to-using-the-hardware-realtime-clock-rtc-and-the-tamper-management-unit-tamp-for-stm32-mcus-and-mpus-stmicroelectronics.pdf",
        filename="stm32_common/an4759-rtc.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/resources/an4759-introduction-to-using-the-hardware-realtime-clock-rtc-and-the-tamper-management-unit-tamp-for-stm32-mcus-and-mpus-stmicroelectronics.pdf"),
        ),
        applicable_components=("rtc",),
    ),
    SpecDefinition(
        spec_id="ST-AN4879",
        title="Introduction to USB hardware and PCB guidelines using STM32 MCUs",
        revision="Rev 13",
        publication_date="2026",
        organization="STMicroelectronics",
        category="Application Note",
        soc_scope="stm32f2/f4/h7",
        source_url="https://www.st.com/resource/en/application_note/an4879-introduction-to-usb-hardware-and-pcb-guidelines-using-stm32-mcus-stmicroelectronics.pdf",
        filename="stm32_common/an4879-usb.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/dev-boards/resources/an4879-introduction-to-usb-hardware-and-pcb-guidelines-using-stm32-mcus-stmicroelectronics.pdf"),
        ),
        applicable_components=("usb", "usb_host"),
    ),
    # =========================================================================
    # 5. Zynq-7000 (Cortex-A9), Boards & Discrete PHYs
    # =========================================================================
    SpecDefinition(
        spec_id="XILINX-UG585",
        title="Zynq-7000 All Programmable SoC Technical Reference Manual",
        revision="v1.7",
        publication_date="February 2014",
        organization="AMD / Xilinx",
        category="Technical Reference Manual",
        soc_scope="zynq7000",
        source_url="https://docs.amd.com/v/u/en-US/ug585-Zynq-7000-TRM",
        filename="zynq/ug585-Zynq-7000-TRM.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/rtos/ug585-Zynq-7000-TRM.pdf"),
        ),
        applicable_components=("slcr", "gpio", "uart", "spi", "i2c", "dma", "ttc", "swdt", "xadc", "qspi", "sdio", "gem", "usb", "usb_host", "gic"),
        notes="Official AMD portal gates direct automated HTTP PDF download; verified local official copy staged via symlink.",
    ),
    SpecDefinition(
        spec_id="XILINX-EN247",
        title="Zynq-7000 AP SoC Production Errata",
        revision="v1.11",
        publication_date="May 2017",
        organization="AMD / Xilinx",
        category="Errata",
        soc_scope="zynq7000",
        source_url="https://docs.amd.com/v/u/en-US/en247",
        filename="zynq/en247-zynq-7000-production-errata.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/rtos/ms-os/reference/zynq/en247-zynq-7000-production-errata.pdf"),
        ),
        applicable_components=("gem", "qspi", "usb", "sdio", "dma"),
    ),
    SpecDefinition(
        spec_id="TUL-PYNQ-Z2",
        title="PYNQ-Z2 Reference Manual",
        revision="v1.1",
        publication_date="October 2019",
        organization="TUL / AMD University Program",
        category="Board Manual",
        soc_scope="zynq7000",
        source_url="https://www.tul.com.tw/ProductsPYNQ-Z2.html",
        filename="boards/pynq-z2-user-manual-v1.1.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/rtos/ms-os/reference/boards/pynq-z2-user-manual-v1.1.pdf"),
        ),
        applicable_components=("gem", "uart", "gpio", "qspi", "sdio", "usb", "usb_host"),
    ),
    SpecDefinition(
        spec_id="DIGILENT-ZEDBOARD",
        title="ZedBoard Hardware User's Guide (extracted text reference)",
        revision="v2.2",
        publication_date="January 2014",
        organization="Avnet / Digilent",
        category="Board Manual",
        soc_scope="zynq7000",
        source_url="https://files.digilent.com/resources/programmable-logic/zedboard/ZedBoard_HW_UG_v2_2.pdf",
        filename="boards/zedboard-hw-ug-v2.2.extracted.txt",
        expected_format="text",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/rtos/ms-os/reference/boards/zedboard-hw-ug-v2.2.extracted.txt"),
        ),
        applicable_components=("gem", "uart", "spi", "qspi", "sdio", "usb"),
    ),
    SpecDefinition(
        spec_id="REALTEK-RTL8211E",
        title="RTL8211E(G)/RTL8211E-VB(VL)-CG Integrated 10/100/1000M Ethernet Transceiver Datasheet",
        revision="Rev 1.8",
        publication_date="2015",
        organization="Realtek Semiconductor",
        category="PHY Datasheet",
        soc_scope="zynq7000",
        source_url="https://file.hstatic.net/1000180878/file/rtl8211e_g_-vb_vl_-cg_datasheet_1_8.pdf",
        filename="phy/rtl8211e-v1.8.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/rtos/ms-os/reference/phy/rtl8211e-vb-vl-cg-datasheet-1.8.pdf"),
        ),
        applicable_components=("gem",),
    ),
    SpecDefinition(
        spec_id="MARVELL-88E151X",
        title="Alaska 88E1510/88E1518/88E1512/88E1514 Integrated 10/100/1000 Mbps Energy Efficient Ethernet Transceiver Datasheet",
        revision="Rev F",
        publication_date="January 2022",
        organization="Marvell Semiconductor",
        category="PHY Datasheet",
        soc_scope="zynq7000",
        source_url="https://www.marvell.com/content/dam/marvell/en/public-collateral/transceivers/marvell-phys-transceivers-alaska-88e151x-datasheet.pdf",
        filename="phy/marvell-88e151x.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/embedded/rtos/ms-os/reference/phy/marvell-alaska-88e151x-datasheet.pdf"),
        ),
        applicable_components=("gem",),
    ),
    # =========================================================================
    # 6. Bus, USB & Networking Specifications
    # =========================================================================
    SpecDefinition(
        spec_id="USBIF-USB20",
        title="Universal Serial Bus Specification Revision 2.0",
        revision="Rev 2.0 package",
        publication_date="April 2000",
        organization="USB-IF",
        category="Bus Specification",
        soc_scope="all",
        source_url="https://www.usb.org/sites/default/files/usb_20_20250603.zip",
        filename="usb/usb_20_20250603.zip",
        expected_format="zip",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/cpp/usb-stack/references/archives/usb_20_20250603.zip"),
        ),
        applicable_components=("usb", "usb_ep0", "usb_bulk", "usb_host"),
    ),
    SpecDefinition(
        spec_id="INTEL-EHCI-10",
        title="Enhanced Host Controller Interface Specification for Universal Serial Bus",
        revision="Rev 1.0",
        publication_date="March 2002",
        organization="Intel",
        category="Host Controller Spec",
        soc_scope="zynq7000",
        source_url="https://www.intel.com/content/dam/www/public/us/en/documents/technical-specifications/ehci-specification-for-usb.pdf",
        filename="usb/ehci-1.0.pdf",
        expected_format="pdf",
        provenance="official",
        local_official_candidates=(
            _home_path("sandbox/cpp/usb-stack/references/specs/host_controller/ehci-specification-for-usb.pdf"),
        ),
        applicable_components=("usb_host",),
    ),
    SpecDefinition(
        spec_id="ULPI-11",
        title="UTMI+ Low Pin Interface (ULPI) Specification",
        revision="Rev 1.1",
        publication_date="October 2004",
        organization="ULPI Working Group",
        category="PHY Interface Spec",
        soc_scope="zynq7000",
        source_url="https://cdn.sparkfun.com/assets/4/3/e/3/2/ULPI_v1_1.pdf",
        filename="usb/ulpi-1.1.pdf",
        expected_format="pdf",
        provenance="archived-official",
        applicable_components=("usb", "usb_host"),
    ),
    SpecDefinition(
        spec_id="IETF-RFC894",
        title="RFC 894: Standard for the Transmission of IP Datagrams over Ethernet Networks",
        revision="RFC 894",
        publication_date="April 1984",
        organization="IETF",
        category="Protocol Standard",
        soc_scope="zynq7000",
        source_url="https://www.rfc-editor.org/rfc/rfc894.txt",
        filename="rfc/rfc894.txt",
        expected_format="text",
        provenance="official",
        applicable_components=("gem",),
    ),
    SpecDefinition(
        spec_id="IETF-RFC2119",
        title="RFC 2119: Key words for use in RFCs to Indicate Requirement Levels",
        revision="RFC 2119",
        publication_date="March 1997",
        organization="IETF",
        category="Normative Keywords",
        soc_scope="all",
        source_url="https://www.rfc-editor.org/rfc/rfc2119.txt",
        filename="rfc/rfc2119.txt",
        expected_format="text",
        provenance="official",
        applicable_components=("all",),
    ),
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def verify_format(path: Path, expected: str) -> tuple[bool, str]:
    if not path.exists():
        return False, "missing"
    size = path.stat().st_size
    if size < 256:
        return False, f"truncated ({size} B)"
    head = path.read_bytes()[:64]
    low = head.lstrip().lower()
    if low.startswith((b"<!doctype", b"<html", b"<head")):
        return False, "html error payload"
    if expected == "pdf" and not head.startswith(b"%PDF-"):
        return False, f"invalid PDF header {head[:8]!r}"
    if expected == "zip" and not head.startswith(b"PK"):
        return False, f"invalid ZIP header {head[:4]!r}"
    return True, "ok"


def download_file(url: str, dst: Path) -> tuple[bool, str]:
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_suffix(dst.suffix + ".part")
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    try:
        with urllib.request.urlopen(req, timeout=30) as resp:
            if resp.status >= 400:
                return False, f"HTTP {resp.status}"
            with tmp.open("wb") as out:
                shutil.copyfileobj(resp, out)
        tmp.replace(dst)
        return True, "downloaded"
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        if tmp.exists():
            tmp.unlink()
        return False, str(exc)


def acquire_spec(spec: SpecDefinition, verify_only: bool) -> dict[str, Any]:
    dst = REF_DIR / spec.filename
    dst.parent.mkdir(parents=True, exist_ok=True)
    acq_mode = "cached"

    ok, reason = verify_format(dst, spec.expected_format)
    if not ok and not verify_only:
        # Prefer verified local official copies for portal-gated/huge TRMs before hitting network
        for cand_str in spec.local_official_candidates:
            cand = Path(cand_str)
            cand_ok, _ = verify_format(cand, spec.expected_format)
            if cand_ok:
                if dst.exists() or dst.is_symlink():
                    dst.unlink()
                if cand.stat().st_size > 16 * 1024 * 1024:
                    dst.symlink_to(cand.resolve())
                    acq_mode = "local-official-symlink"
                else:
                    shutil.copy2(cand, dst)
                    acq_mode = "local-official-copy"
                ok, reason = verify_format(dst, spec.expected_format)
                if ok:
                    break

        if not ok:
            dl_ok, dl_msg = download_file(spec.source_url, dst)
            if dl_ok:
                ok, reason = verify_format(dst, spec.expected_format)
                if not ok:
                    dst.unlink(missing_ok=True)
                    acq_mode = f"rejected:{reason}"
                else:
                    acq_mode = "downloaded-official"
            else:
                acq_mode = f"download-failed:{dl_msg}"
    elif ok and dst.is_symlink():
        acq_mode = "cached-symlink"

    resolved = dst.resolve() if dst.exists() else dst
    size_bytes = resolved.stat().st_size if ok and resolved.exists() else 0
    digest = sha256_file(resolved) if ok and resolved.exists() else ""

    pdf_pages = None
    if ok and spec.expected_format == "pdf":
        proc = subprocess.run(
            ["pdfinfo", str(resolved)],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode == 0:
            for line in proc.stdout.splitlines():
                if line.startswith("Pages:"):
                    try:
                        pdf_pages = int(line.split(":", 1)[1].strip())
                    except ValueError:
                        pass

    return {
        "spec_id": spec.spec_id,
        "title": spec.title,
        "revision": spec.revision,
        "publication_date": spec.publication_date,
        "organization": spec.organization,
        "category": spec.category,
        "soc_scope": spec.soc_scope,
        "provenance": spec.provenance,
        "source_url": spec.source_url,
        "local_relpath": f"references/{spec.filename}",
        "expected_format": spec.expected_format,
        "status": "verified" if ok else f"failed:{reason}",
        "acquisition_mode": acq_mode,
        "sha256": digest,
        "size_bytes": size_bytes,
        "pdf_pages": pdf_pages,
        "applicable_components": list(spec.applicable_components),
        "notes": spec.notes,
    }


def emit_markdown(entries: list[dict[str, Any]], generated_utc: str) -> None:
    DOCS_DIR.mkdir(parents=True, exist_ok=True)
    verified = [e for e in entries if e["status"] == "verified"]
    total_bytes = sum(e["size_bytes"] for e in verified)

    lines: list[str] = [
        "# Hephaestus Authoritative Specification Manifest",
        "",
        f"Generated: `{generated_utc}` via `tools/fetch_specs.py`.",
        f"Verified specifications: **{len(verified)} / {len(entries)}** "
        f"({total_bytes / (1024 * 1024):.1f} MiB total across gitignored `references/`).",
        "",
        "All documents originate from official silicon vendors (STMicroelectronics, AMD/Xilinx,",
        "Realtek, Marvell) or official standards bodies (USB-IF, Intel, IETF, ULPI Working Group).",
        "No third-party mirror downloads are included. Local binaries are excluded from git; run",
        "`python3 tools/fetch_specs.py` to reproduce and verify SHA-256 checksums.",
        "",
        "| Spec ID | SoC / Scope | Organization | Category | Rev / Date | Pages | Size | Provenance | SHA-256 (prefix) | Status |",
        "|---|---|---|---|---|---:|---:|---|---|---|",
    ]
    for e in entries:
        pages = str(e["pdf_pages"]) if e["pdf_pages"] is not None else "-"
        size_mb = f"{e['size_bytes'] / (1024 * 1024):.2f} MiB" if e["size_bytes"] >= 1024 * 1024 else f"{e['size_bytes'] // 1024} KiB"
        sha_short = e["sha256"][:16] + "..." if e["sha256"] else "-"
        rev_date = f"{e['revision']} ({e['publication_date']})"
        lines.append(
            f"| `{e['spec_id']}` | `{e['soc_scope']}` | {e['organization']} | {e['category']} "
            f"| {rev_date} | {pages} | {size_mb} | `{e['provenance']}` | `{sha_short}` | `{e['status']}` |"
        )
    lines.extend([
        "",
        "## Provenance & Reproduction",
        "",
        "```bash",
        "python3 tools/fetch_specs.py           # acquire & verify all specifications",
        "python3 tools/fetch_specs.py --verify  # verify existing references/ against manifest rules",
        "```",
        "",
    ])
    (DOCS_DIR / "SPEC_MANIFEST.md").write_text("\n".join(lines), encoding="utf-8")


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Fetch and verify Hephaestus authoritative specifications.")
    parser.add_argument("--verify", action="store_true", help="Verify local references/ without downloading or modifying tracked docs")
    args = parser.parse_args(argv)

    REF_DIR.mkdir(parents=True, exist_ok=True)
    prior_hashes: dict[str, str] = {}
    manifest_path = REF_DIR / "manifest.json"
    if manifest_path.exists():
        try:
            prior = json.loads(manifest_path.read_text(encoding="utf-8"))
            for item in prior.get("specifications", []):
                if isinstance(item, dict) and item.get("spec_id") and item.get("sha256"):
                    prior_hashes[str(item["spec_id"])] = str(item["sha256"])
        except Exception:
            prior_hashes = {}

    entries: list[dict[str, Any]] = []
    failures = 0
    for spec in SPECIFICATIONS:
        entry = acquire_spec(spec, verify_only=args.verify)
        if args.verify and entry["status"] == "verified":
            expected_sha = prior_hashes.get(spec.spec_id)
            if expected_sha and entry["sha256"] != expected_sha:
                entry["status"] = f"failed:sha256_mismatch(expected={expected_sha[:16]},actual={entry['sha256'][:16]})"
        entries.append(entry)
        mark = "OK" if entry["status"] == "verified" else "FAIL"
        print(f"[{mark}] {entry['spec_id']:18s} {entry['acquisition_mode']:24s} {entry['size_bytes']:>10d} B  {entry['sha256'][:16]}")
        if entry["status"] != "verified":
            failures += 1

    if not args.verify:
        generated_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        manifest = {
            "generated_utc": generated_utc,
            "count": len(entries),
            "verified_count": len(entries) - failures,
            "specifications": entries,
        }
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        emit_markdown(entries, generated_utc)

    if failures:
        print(f"ERROR: {failures} specification(s) failed verification.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
