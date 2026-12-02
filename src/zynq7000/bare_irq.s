@ SPDX-License-Identifier: MIT
@ Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
@
@ Weak Cortex-A9 IRQ/SVC entry for kernel-free HAL apps.
@ Strong definitions in kernel/src/arch/cortex-a9/context_switch.s override
@ these when elysium::kernel is linked (whole-archive).
@
@ GIC distributor/CPU bring-up remains in HAL gic_ensure_ready() (UG585 GIC).

    .syntax unified
    .cpu cortex-a9
    .arm

    .equ GIC_CPU_BASE,   0xF8F00100
    .equ ICCIAR_OFFSET,  0x0C
    .equ ICCEOIR_OFFSET, 0x10

    .section .text.bare_irq, "ax", %progbits
    .weak irq_handler
    .global irq_handler
    .type irq_handler, %function
irq_handler:
    sub     lr, lr, #4
    srsdb   sp!, #0x1F              /* save LR_irq + SPSR onto SYS stack */
    cps     #0x1F
    push    {r0-r3, r12, lr}

    ldr     r0, =GIC_CPU_BASE
    ldr     r1, [r0, #ICCIAR_OFFSET]
    push    {r1}

    /* IHI0048: EOIR write must match the IAR value for a valid ID.
       Spurious IDs 1020-1023 need no EOI (write ignored if performed). */
    ubfx    r0, r1, #0, #10         /* IRQ ID */
    cmp     r0, #1020
    bhs     .lbare_spurious

    bl      hephaestus_hal_irq_dispatch

    pop     {r1}
    ldr     r0, =GIC_CPU_BASE
    str     r1, [r0, #ICCEOIR_OFFSET]
    b       .lbare_return

.lbare_spurious:
    pop     {r1}                    /* discard IAR; no EOI */

.lbare_return:
    pop     {r0-r3, r12, lr}
    rfeia   sp!

    .size irq_handler, .-irq_handler

    .weak svc_handler
    .global svc_handler
    .type svc_handler, %function
svc_handler:
    /* Standalone HAL apps do not use SVC; ignore. */
    movs    pc, lr
    .size svc_handler, .-svc_handler
