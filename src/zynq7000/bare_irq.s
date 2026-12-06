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
    .fpu vfpv3-d16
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
    srsdb   sp!, #0x1F              /* save LR_irq + SPSR onto SYS stack (8B) */
    cps     #0x1F
    push    {r0-r3, r12, lr}        /* save AAPCS caller-saved + LR (24B) */

    /* Enforce 8-byte stack alignment per AAPCS before calling C++. */
    and     r2, sp, #4
    sub     sp, sp, r2
    push    {r2, r4}                /* save alignment pad + r4 (8B) */

    /* Preserve VFP caller-saved state if CP10/11 and FPEXC.EN are active. */
    mov     r0, #0
    mov     r4, #0
    mrc     p15, 0, r1, c1, c0, 2   /* CPACR */
    ubfx    r1, r1, #20, #4
    cmp     r1, #0xF
    bne     .lvfp_tag
    vmrs    r1, fpexc
    tst     r1, #0x40000000
    beq     .lvfp_tag
    vpush   {d0-d7}                 /* 64B (SP remains 8B aligned) */
    vmrs    r0, fpscr
    mov     r4, #1

.lvfp_tag:
    push    {r0, r4}                /* 8B: [sp]=fpscr, [sp+4]=saved_vfp_flag */

    ldr     r0, =GIC_CPU_BASE
    ldr     r1, [r0, #ICCIAR_OFFSET]
    sub     sp, sp, #8
    str     r1, [sp]                /* 8B aligned push of IAR */

    /* IHI0048: EOIR write must match the IAR value for a valid ID.
       Spurious IDs 1020-1023 need no EOI (write ignored if performed). */
    ubfx    r0, r1, #0, #10         /* IRQ ID */
    cmp     r0, #1020
    bhs     .lbare_spurious

    bl      hephaestus_hal_irq_dispatch

    ldr     r1, [sp]
    add     sp, sp, #8
    ldr     r0, =GIC_CPU_BASE
    str     r1, [r0, #ICCEOIR_OFFSET]
    b       .lbare_vfp_restore

.lbare_spurious:
    add     sp, sp, #8              /* discard IAR; no EOI */

.lbare_vfp_restore:
    pop     {r0, r4}                /* r0=fpscr, r4=saved_vfp_flag */
    cmp     r4, #0
    beq     .lbare_return
    vmsr    fpscr, r0
    vpop    {d0-d7}

.lbare_return:
    pop     {r2, r4}
    add     sp, sp, r2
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
