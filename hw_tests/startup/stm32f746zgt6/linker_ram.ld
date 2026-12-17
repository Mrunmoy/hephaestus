# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

# NUCLEO-F746ZG RAM image for debugger loading: nothing is written to flash, so the board's
# persistent firmware is untouched. Vector table, code, and data run from SRAM1 (AXIM);
# system_init points VTOR here. A reset returns to whatever is in flash.


ENTRY(reset_handler)

/* Override with -Wl,--defsym=_stack_size=<bytes>. */
_stack_size = DEFINED(_stack_size) ? _stack_size : 8K;

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    DTCM  (rw)  : ORIGIN = 0x20000000, LENGTH = 64K
    SRAM1 (rwx) : ORIGIN = 0x20010000, LENGTH = 240K
    SRAM2 (rwx) : ORIGIN = 0x2004C000, LENGTH = 16K
}

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > SRAM1

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.glue_7)
        *(.glue_7t)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } > SRAM1

    .rodata :
    {
        . = ALIGN(4);
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
    } > SRAM1

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > SRAM1

    .ARM :
    {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } > SRAM1

    .preinit_array :
    {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > SRAM1

    .init_array :
    {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > SRAM1

    .fini_array :
    {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > SRAM1

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > SRAM1 AT> SRAM1

    .bss :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = _sbss;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = _ebss;
        PROVIDE(end = .);
    } > SRAM1

    /* The stack is first in DTCM and grows down toward 0x20000000, so an overflow leaves DTCM
       instead of overwriting the DMA descriptors placed after it. Below 0x20000000 is not RAM.
       Whether a write there faults was not shown: an SWD read returns 0xFFFFFFFF without error. */
    ._stack (NOLOAD) :
    {
        _sstack = .;
        . = . + _stack_size;
        . = ALIGN(8);
        _estack = .;
    } > DTCM

    /* DMA buffers and descriptors: DTCM is reachable by every DMA master through AHBS and is
       never cached (RM0385 §2.1.6, AN4667 §1.3), so no MPU region is needed. */
    .dma_buffers (NOLOAD) :
    {
        . = ALIGN(32);
        *(.dma_buffers)
        *(.dma_buffers*)
        . = ALIGN(32);
    } > DTCM
}
