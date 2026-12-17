// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F746 vector table: 16 core entries and 98 IRQs (RM0385 Table 46).

    .syntax unified
    .cpu cortex-m7
    .thumb

    .word _sidata
    .word _sdata
    .word _edata
    .word _sbss
    .word _ebss

    .section .isr_vector, "a", %progbits
    .global g_vector_table
    .type g_vector_table, %object
g_vector_table:
    .word _estack
    .word reset_handler
    .word nmi_handler
    .word hard_fault_handler
    .word mem_manage_handler
    .word bus_fault_handler
    .word usage_fault_handler
    .word 0
    .word 0
    .word 0
    .word 0
    .word svc_handler
    .word debug_mon_handler
    .word 0
    .word pend_sv_handler
    .word sys_tick_handler
    .word wwdg_irq_handler  /* IRQ 0 */
    .word pvd_irq_handler  /* IRQ 1 */
    .word tamp_stamp_irq_handler  /* IRQ 2 */
    .word rtc_wkup_irq_handler  /* IRQ 3 */
    .word flash_irq_handler  /* IRQ 4 */
    .word rcc_irq_handler  /* IRQ 5 */
    .word exti0_irq_handler  /* IRQ 6 */
    .word exti1_irq_handler  /* IRQ 7 */
    .word exti2_irq_handler  /* IRQ 8 */
    .word exti3_irq_handler  /* IRQ 9 */
    .word exti4_irq_handler  /* IRQ 10 */
    .word dma1_stream0_irq_handler  /* IRQ 11 */
    .word dma1_stream1_irq_handler  /* IRQ 12 */
    .word dma1_stream2_irq_handler  /* IRQ 13 */
    .word dma1_stream3_irq_handler  /* IRQ 14 */
    .word dma1_stream4_irq_handler  /* IRQ 15 */
    .word dma1_stream5_irq_handler  /* IRQ 16 */
    .word dma1_stream6_irq_handler  /* IRQ 17 */
    .word adc_irq_handler  /* IRQ 18 */
    .word can1_tx_irq_handler  /* IRQ 19 */
    .word can1_rx0_irq_handler  /* IRQ 20 */
    .word can1_rx1_irq_handler  /* IRQ 21 */
    .word can1_sce_irq_handler  /* IRQ 22 */
    .word exti9_5_irq_handler  /* IRQ 23 */
    .word tim1_brk_tim9_irq_handler  /* IRQ 24 */
    .word tim1_up_tim10_irq_handler  /* IRQ 25 */
    .word tim1_trg_com_tim11_irq_handler  /* IRQ 26 */
    .word tim1_cc_irq_handler  /* IRQ 27 */
    .word tim2_irq_handler  /* IRQ 28 */
    .word tim3_irq_handler  /* IRQ 29 */
    .word tim4_irq_handler  /* IRQ 30 */
    .word i2c1_ev_irq_handler  /* IRQ 31 */
    .word i2c1_er_irq_handler  /* IRQ 32 */
    .word i2c2_ev_irq_handler  /* IRQ 33 */
    .word i2c2_er_irq_handler  /* IRQ 34 */
    .word spi1_irq_handler  /* IRQ 35 */
    .word spi2_irq_handler  /* IRQ 36 */
    .word usart1_irq_handler  /* IRQ 37 */
    .word usart2_irq_handler  /* IRQ 38 */
    .word usart3_irq_handler  /* IRQ 39 */
    .word exti15_10_irq_handler  /* IRQ 40 */
    .word rtc_alarm_irq_handler  /* IRQ 41 */
    .word otg_fs_wkup_irq_handler  /* IRQ 42 */
    .word tim8_brk_tim12_irq_handler  /* IRQ 43 */
    .word tim8_up_tim13_irq_handler  /* IRQ 44 */
    .word tim8_trg_com_tim14_irq_handler  /* IRQ 45 */
    .word tim8_cc_irq_handler  /* IRQ 46 */
    .word dma1_stream7_irq_handler  /* IRQ 47 */
    .word fmc_irq_handler  /* IRQ 48 */
    .word sdmmc1_irq_handler  /* IRQ 49 */
    .word tim5_irq_handler  /* IRQ 50 */
    .word spi3_irq_handler  /* IRQ 51 */
    .word uart4_irq_handler  /* IRQ 52 */
    .word uart5_irq_handler  /* IRQ 53 */
    .word tim6_dac_irq_handler  /* IRQ 54 */
    .word tim7_irq_handler  /* IRQ 55 */
    .word dma2_stream0_irq_handler  /* IRQ 56 */
    .word dma2_stream1_irq_handler  /* IRQ 57 */
    .word dma2_stream2_irq_handler  /* IRQ 58 */
    .word dma2_stream3_irq_handler  /* IRQ 59 */
    .word dma2_stream4_irq_handler  /* IRQ 60 */
    .word eth_irq_handler  /* IRQ 61 */
    .word eth_wkup_irq_handler  /* IRQ 62 */
    .word can2_tx_irq_handler  /* IRQ 63 */
    .word can2_rx0_irq_handler  /* IRQ 64 */
    .word can2_rx1_irq_handler  /* IRQ 65 */
    .word can2_sce_irq_handler  /* IRQ 66 */
    .word otg_fs_irq_handler  /* IRQ 67 */
    .word dma2_stream5_irq_handler  /* IRQ 68 */
    .word dma2_stream6_irq_handler  /* IRQ 69 */
    .word dma2_stream7_irq_handler  /* IRQ 70 */
    .word usart6_irq_handler  /* IRQ 71 */
    .word i2c3_ev_irq_handler  /* IRQ 72 */
    .word i2c3_er_irq_handler  /* IRQ 73 */
    .word otg_hs_ep1_out_irq_handler  /* IRQ 74 */
    .word otg_hs_ep1_in_irq_handler  /* IRQ 75 */
    .word otg_hs_wkup_irq_handler  /* IRQ 76 */
    .word otg_hs_irq_handler  /* IRQ 77 */
    .word dcmi_irq_handler  /* IRQ 78 */
    .word cryp_irq_handler  /* IRQ 79 */
    .word hash_rng_irq_handler  /* IRQ 80 */
    .word fpu_irq_handler  /* IRQ 81 */
    .word uart7_irq_handler  /* IRQ 82 */
    .word uart8_irq_handler  /* IRQ 83 */
    .word spi4_irq_handler  /* IRQ 84 */
    .word spi5_irq_handler  /* IRQ 85 */
    .word spi6_irq_handler  /* IRQ 86 */
    .word sai1_irq_handler  /* IRQ 87 */
    .word ltdc_irq_handler  /* IRQ 88 */
    .word ltdc_er_irq_handler  /* IRQ 89 */
    .word dma2d_irq_handler  /* IRQ 90 */
    .word sai2_irq_handler  /* IRQ 91 */
    .word quadspi_irq_handler  /* IRQ 92 */
    .word lptim1_irq_handler  /* IRQ 93 */
    .word cec_irq_handler  /* IRQ 94 */
    .word i2c4_ev_irq_handler  /* IRQ 95 */
    .word i2c4_er_irq_handler  /* IRQ 96 */
    .word spdif_rx_irq_handler  /* IRQ 97 */
    .size g_vector_table, .-g_vector_table

    .section .text._init, "ax", %progbits
    .global _init
    .type _init, %function
_init:
    bx lr
    .size _init, .-_init

    .section .text._fini, "ax", %progbits
    .global _fini
    .type _fini, %function
_fini:
    bx lr
    .size _fini, .-_fini

    .section .text.reset_handler
    .weak reset_handler
    .type reset_handler, %function
reset_handler:
    /* This port is hard-float (FPv5-SP). Enable CP10/CP11 (CPACR, PM0253 4.6.1) before any
       compiled code runs: static constructors in __libc_init_array and system_init itself may
       use VFP instructions, which UsageFault (NOCP) while the FPU is off. */
    ldr r0, =0xE000ED88
    ldr r1, [r0]
    orr r1, r1, #0x00F00000
    str r1, [r0]
    dsb
    isb

    ldr r0, =_sdata
    ldr r1, =_edata
    ldr r2, =_sidata
    movs r3, #0
    b .l_copy_data_check
.l_copy_data_loop:
    ldr r4, [r2, r3]
    str r4, [r0, r3]
    adds r3, r3, #4
.l_copy_data_check:
    adds r4, r0, r3
    cmp r4, r1
    bcc .l_copy_data_loop

    ldr r2, =_sbss
    ldr r4, =_ebss
    movs r3, #0
    b .l_zero_bss_check
.l_zero_bss_loop:
    str r3, [r2]
    adds r2, r2, #4
.l_zero_bss_check:
    cmp r2, r4
    bcc .l_zero_bss_loop

    bl __libc_init_array
    bl system_init
    bl main
.l_halt:
    wfe
    b .l_halt
    .size reset_handler, .-reset_handler

    .section .text.default_handler, "ax", %progbits
default_handler:
infinite_loop:
    b infinite_loop
    .size default_handler, .-default_handler

    .weak nmi_handler
    .thumb_set nmi_handler, default_handler
    .weak hard_fault_handler
    .thumb_set hard_fault_handler, default_handler
    .weak mem_manage_handler
    .thumb_set mem_manage_handler, default_handler
    .weak bus_fault_handler
    .thumb_set bus_fault_handler, default_handler
    .weak usage_fault_handler
    .thumb_set usage_fault_handler, default_handler
    .weak svc_handler
    .thumb_set svc_handler, default_handler
    .weak debug_mon_handler
    .thumb_set debug_mon_handler, default_handler
    .weak pend_sv_handler
    .thumb_set pend_sv_handler, default_handler
    .weak sys_tick_handler
    .thumb_set sys_tick_handler, default_handler
    .weak wwdg_irq_handler
    .thumb_set wwdg_irq_handler, default_handler
    .weak pvd_irq_handler
    .thumb_set pvd_irq_handler, default_handler
    .weak tamp_stamp_irq_handler
    .thumb_set tamp_stamp_irq_handler, default_handler
    .weak rtc_wkup_irq_handler
    .thumb_set rtc_wkup_irq_handler, default_handler
    .weak flash_irq_handler
    .thumb_set flash_irq_handler, default_handler
    .weak rcc_irq_handler
    .thumb_set rcc_irq_handler, default_handler
    .weak exti0_irq_handler
    .thumb_set exti0_irq_handler, default_handler
    .weak exti1_irq_handler
    .thumb_set exti1_irq_handler, default_handler
    .weak exti2_irq_handler
    .thumb_set exti2_irq_handler, default_handler
    .weak exti3_irq_handler
    .thumb_set exti3_irq_handler, default_handler
    .weak exti4_irq_handler
    .thumb_set exti4_irq_handler, default_handler
    .weak dma1_stream0_irq_handler
    .thumb_set dma1_stream0_irq_handler, default_handler
    .weak dma1_stream1_irq_handler
    .thumb_set dma1_stream1_irq_handler, default_handler
    .weak dma1_stream2_irq_handler
    .thumb_set dma1_stream2_irq_handler, default_handler
    .weak dma1_stream3_irq_handler
    .thumb_set dma1_stream3_irq_handler, default_handler
    .weak dma1_stream4_irq_handler
    .thumb_set dma1_stream4_irq_handler, default_handler
    .weak dma1_stream5_irq_handler
    .thumb_set dma1_stream5_irq_handler, default_handler
    .weak dma1_stream6_irq_handler
    .thumb_set dma1_stream6_irq_handler, default_handler
    .weak adc_irq_handler
    .thumb_set adc_irq_handler, default_handler
    .weak can1_tx_irq_handler
    .thumb_set can1_tx_irq_handler, default_handler
    .weak can1_rx0_irq_handler
    .thumb_set can1_rx0_irq_handler, default_handler
    .weak can1_rx1_irq_handler
    .thumb_set can1_rx1_irq_handler, default_handler
    .weak can1_sce_irq_handler
    .thumb_set can1_sce_irq_handler, default_handler
    .weak exti9_5_irq_handler
    .thumb_set exti9_5_irq_handler, default_handler
    .weak tim1_brk_tim9_irq_handler
    .thumb_set tim1_brk_tim9_irq_handler, default_handler
    .weak tim1_up_tim10_irq_handler
    .thumb_set tim1_up_tim10_irq_handler, default_handler
    .weak tim1_trg_com_tim11_irq_handler
    .thumb_set tim1_trg_com_tim11_irq_handler, default_handler
    .weak tim1_cc_irq_handler
    .thumb_set tim1_cc_irq_handler, default_handler
    .weak tim2_irq_handler
    .thumb_set tim2_irq_handler, default_handler
    .weak tim3_irq_handler
    .thumb_set tim3_irq_handler, default_handler
    .weak tim4_irq_handler
    .thumb_set tim4_irq_handler, default_handler
    .weak i2c1_ev_irq_handler
    .thumb_set i2c1_ev_irq_handler, default_handler
    .weak i2c1_er_irq_handler
    .thumb_set i2c1_er_irq_handler, default_handler
    .weak i2c2_ev_irq_handler
    .thumb_set i2c2_ev_irq_handler, default_handler
    .weak i2c2_er_irq_handler
    .thumb_set i2c2_er_irq_handler, default_handler
    .weak spi1_irq_handler
    .thumb_set spi1_irq_handler, default_handler
    .weak spi2_irq_handler
    .thumb_set spi2_irq_handler, default_handler
    .weak usart1_irq_handler
    .thumb_set usart1_irq_handler, default_handler
    .weak usart2_irq_handler
    .thumb_set usart2_irq_handler, default_handler
    .weak usart3_irq_handler
    .thumb_set usart3_irq_handler, default_handler
    .weak exti15_10_irq_handler
    .thumb_set exti15_10_irq_handler, default_handler
    .weak rtc_alarm_irq_handler
    .thumb_set rtc_alarm_irq_handler, default_handler
    .weak otg_fs_wkup_irq_handler
    .thumb_set otg_fs_wkup_irq_handler, default_handler
    .weak tim8_brk_tim12_irq_handler
    .thumb_set tim8_brk_tim12_irq_handler, default_handler
    .weak tim8_up_tim13_irq_handler
    .thumb_set tim8_up_tim13_irq_handler, default_handler
    .weak tim8_trg_com_tim14_irq_handler
    .thumb_set tim8_trg_com_tim14_irq_handler, default_handler
    .weak tim8_cc_irq_handler
    .thumb_set tim8_cc_irq_handler, default_handler
    .weak dma1_stream7_irq_handler
    .thumb_set dma1_stream7_irq_handler, default_handler
    .weak fmc_irq_handler
    .thumb_set fmc_irq_handler, default_handler
    .weak sdmmc1_irq_handler
    .thumb_set sdmmc1_irq_handler, default_handler
    .weak tim5_irq_handler
    .thumb_set tim5_irq_handler, default_handler
    .weak spi3_irq_handler
    .thumb_set spi3_irq_handler, default_handler
    .weak uart4_irq_handler
    .thumb_set uart4_irq_handler, default_handler
    .weak uart5_irq_handler
    .thumb_set uart5_irq_handler, default_handler
    .weak tim6_dac_irq_handler
    .thumb_set tim6_dac_irq_handler, default_handler
    .weak tim7_irq_handler
    .thumb_set tim7_irq_handler, default_handler
    .weak dma2_stream0_irq_handler
    .thumb_set dma2_stream0_irq_handler, default_handler
    .weak dma2_stream1_irq_handler
    .thumb_set dma2_stream1_irq_handler, default_handler
    .weak dma2_stream2_irq_handler
    .thumb_set dma2_stream2_irq_handler, default_handler
    .weak dma2_stream3_irq_handler
    .thumb_set dma2_stream3_irq_handler, default_handler
    .weak dma2_stream4_irq_handler
    .thumb_set dma2_stream4_irq_handler, default_handler
    .weak eth_irq_handler
    .thumb_set eth_irq_handler, default_handler
    .weak eth_wkup_irq_handler
    .thumb_set eth_wkup_irq_handler, default_handler
    .weak can2_tx_irq_handler
    .thumb_set can2_tx_irq_handler, default_handler
    .weak can2_rx0_irq_handler
    .thumb_set can2_rx0_irq_handler, default_handler
    .weak can2_rx1_irq_handler
    .thumb_set can2_rx1_irq_handler, default_handler
    .weak can2_sce_irq_handler
    .thumb_set can2_sce_irq_handler, default_handler
    .weak otg_fs_irq_handler
    .thumb_set otg_fs_irq_handler, default_handler
    .weak dma2_stream5_irq_handler
    .thumb_set dma2_stream5_irq_handler, default_handler
    .weak dma2_stream6_irq_handler
    .thumb_set dma2_stream6_irq_handler, default_handler
    .weak dma2_stream7_irq_handler
    .thumb_set dma2_stream7_irq_handler, default_handler
    .weak usart6_irq_handler
    .thumb_set usart6_irq_handler, default_handler
    .weak i2c3_ev_irq_handler
    .thumb_set i2c3_ev_irq_handler, default_handler
    .weak i2c3_er_irq_handler
    .thumb_set i2c3_er_irq_handler, default_handler
    .weak otg_hs_ep1_out_irq_handler
    .thumb_set otg_hs_ep1_out_irq_handler, default_handler
    .weak otg_hs_ep1_in_irq_handler
    .thumb_set otg_hs_ep1_in_irq_handler, default_handler
    .weak otg_hs_wkup_irq_handler
    .thumb_set otg_hs_wkup_irq_handler, default_handler
    .weak otg_hs_irq_handler
    .thumb_set otg_hs_irq_handler, default_handler
    .weak dcmi_irq_handler
    .thumb_set dcmi_irq_handler, default_handler
    .weak cryp_irq_handler
    .thumb_set cryp_irq_handler, default_handler
    .weak hash_rng_irq_handler
    .thumb_set hash_rng_irq_handler, default_handler
    .weak fpu_irq_handler
    .thumb_set fpu_irq_handler, default_handler
    .weak uart7_irq_handler
    .thumb_set uart7_irq_handler, default_handler
    .weak uart8_irq_handler
    .thumb_set uart8_irq_handler, default_handler
    .weak spi4_irq_handler
    .thumb_set spi4_irq_handler, default_handler
    .weak spi5_irq_handler
    .thumb_set spi5_irq_handler, default_handler
    .weak spi6_irq_handler
    .thumb_set spi6_irq_handler, default_handler
    .weak sai1_irq_handler
    .thumb_set sai1_irq_handler, default_handler
    .weak ltdc_irq_handler
    .thumb_set ltdc_irq_handler, default_handler
    .weak ltdc_er_irq_handler
    .thumb_set ltdc_er_irq_handler, default_handler
    .weak dma2d_irq_handler
    .thumb_set dma2d_irq_handler, default_handler
    .weak sai2_irq_handler
    .thumb_set sai2_irq_handler, default_handler
    .weak quadspi_irq_handler
    .thumb_set quadspi_irq_handler, default_handler
    .weak lptim1_irq_handler
    .thumb_set lptim1_irq_handler, default_handler
    .weak cec_irq_handler
    .thumb_set cec_irq_handler, default_handler
    .weak i2c4_ev_irq_handler
    .thumb_set i2c4_ev_irq_handler, default_handler
    .weak i2c4_er_irq_handler
    .thumb_set i2c4_er_irq_handler, default_handler
    .weak spdif_rx_irq_handler
    .thumb_set spdif_rx_irq_handler, default_handler
