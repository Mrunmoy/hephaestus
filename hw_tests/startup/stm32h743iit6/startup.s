// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

    .syntax unified
    .cpu cortex-m7
    .thumb

    .word _sidata
    .word _sdata
    .word _edata
    .word _sbss
    .word _ebss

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

    .section .isr_vector, "a", %progbits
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
    .word wwdg_irq_handler
    .word pvd_avd_irq_handler
    .word tamp_stamp_irq_handler
    .word rtc_wkup_irq_handler
    .word flash_irq_handler
    .word rcc_irq_handler
    .word exti0_irq_handler
    .word exti1_irq_handler
    .word exti2_irq_handler
    .word exti3_irq_handler
    .word exti4_irq_handler
    .word dma1_stream0_irq_handler
    .word dma1_stream1_irq_handler
    .word dma1_stream2_irq_handler
    .word dma1_stream3_irq_handler
    .word dma1_stream4_irq_handler
    .word dma1_stream5_irq_handler
    .word dma1_stream6_irq_handler
    .word adc_irq_handler
    .word fdcan1_it0_irq_handler
    .word fdcan2_it0_irq_handler
    .word fdcan1_it1_irq_handler
    .word fdcan2_it1_irq_handler
    .word exti9_5_irq_handler
    .word tim1_brk_irq_handler
    .word tim1_up_irq_handler
    .word tim1_trg_com_irq_handler
    .word tim1_cc_irq_handler
    .word tim2_irq_handler
    .word tim3_irq_handler
    .word tim4_irq_handler
    .word i2_c1_ev_irq_handler
    .word i2_c1_er_irq_handler
    .word i2_c2_ev_irq_handler
    .word i2_c2_er_irq_handler
    .word spi1_irq_handler
    .word spi2_irq_handler
    .word usart1_irq_handler
    .word usart2_irq_handler
    .word usart3_irq_handler
    .word exti15_10_irq_handler
    .word rtc_alarm_irq_handler
    .word 0
    .word tim8_brk_tim12_irq_handler
    .word tim8_up_tim13_irq_handler
    .word tim8_trg_com_tim14_irq_handler
    .word tim8_cc_irq_handler
    .word dma1_stream7_irq_handler
    .word fmc_irq_handler
    .word sdmmc1_irq_handler
    .word tim5_irq_handler
    .word spi3_irq_handler
    .word uart4_irq_handler
    .word uart5_irq_handler
    .word tim6_dac_irq_handler
    .word tim7_irq_handler
    .word dma2_stream0_irq_handler
    .word dma2_stream1_irq_handler
    .word dma2_stream2_irq_handler
    .word dma2_stream3_irq_handler
    .word dma2_stream4_irq_handler
    .word eth_irq_handler
    .word eth_wkup_irq_handler
    .word fdcan_cal_irq_handler
    .word 0
    .word 0
    .word 0
    .word 0
    .word dma2_stream5_irq_handler
    .word dma2_stream6_irq_handler
    .word dma2_stream7_irq_handler
    .word usart6_irq_handler
    .word i2_c3_ev_irq_handler
    .word i2_c3_er_irq_handler
    .word otg_hs_ep1_out_irq_handler
    .word otg_hs_ep1_in_irq_handler
    .word otg_hs_wkup_irq_handler
    .word otg_hs_irq_handler
    .word dcmi_irq_handler
    .word 0
    .word rng_irq_handler
    .word fpu_irq_handler
    .word uart7_irq_handler
    .word uart8_irq_handler
    .word spi4_irq_handler
    .word spi5_irq_handler
    .word spi6_irq_handler
    .word sai1_irq_handler
    .word ltdc_irq_handler
    .word ltdc_er_irq_handler
    .word dma2_d_irq_handler
    .word sai2_irq_handler
    .word quadspi_irq_handler
    .word lptim1_irq_handler
    .word cec_irq_handler
    .word i2_c4_ev_irq_handler
    .word i2_c4_er_irq_handler
    .word spdif_rx_irq_handler
    .word otg_fs_ep1_out_irq_handler
    .word otg_fs_ep1_in_irq_handler
    .word otg_fs_wkup_irq_handler
    .word otg_fs_irq_handler
    .word dmamux1_ovr_irq_handler
    .word hrtim1_master_irq_handler
    .word hrtim1_tima_irq_handler
    .word hrtim1_timb_irq_handler
    .word hrtim1_timc_irq_handler
    .word hrtim1_timd_irq_handler
    .word hrtim1_time_irq_handler
    .word hrtim1_flt_irq_handler
    .word dfsdm1_flt0_irq_handler
    .word dfsdm1_flt1_irq_handler
    .word dfsdm1_flt2_irq_handler
    .word dfsdm1_flt3_irq_handler
    .word sai3_irq_handler
    .word swpmi1_irq_handler
    .word tim15_irq_handler
    .word tim16_irq_handler
    .word tim17_irq_handler
    .word mdios_wkup_irq_handler
    .word mdios_irq_handler
    .word jpeg_irq_handler
    .word mdma_irq_handler
    .word 0
    .word sdmmc2_irq_handler
    .word hsem1_irq_handler
    .word 0
    .word adc3_irq_handler
    .word dmamux2_ovr_irq_handler
    .word bdma_channel0_irq_handler
    .word bdma_channel1_irq_handler
    .word bdma_channel2_irq_handler
    .word bdma_channel3_irq_handler
    .word bdma_channel4_irq_handler
    .word bdma_channel5_irq_handler
    .word bdma_channel6_irq_handler
    .word bdma_channel7_irq_handler
    .word comp1_irq_handler
    .word lptim2_irq_handler
    .word lptim3_irq_handler
    .word lptim4_irq_handler
    .word lptim5_irq_handler
    .word lpuart1_irq_handler
    .word 0
    .word crs_irq_handler
    .word ecc_irq_handler
    .word sai4_irq_handler
    .word 0
    .word 0
    .word wakeup_pin_irq_handler
    .size g_vector_table, .-g_vector_table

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
    .weak pvd_avd_irq_handler
    .thumb_set pvd_avd_irq_handler, default_handler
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
    .weak fdcan1_it0_irq_handler
    .thumb_set fdcan1_it0_irq_handler, default_handler
    .weak fdcan2_it0_irq_handler
    .thumb_set fdcan2_it0_irq_handler, default_handler
    .weak fdcan1_it1_irq_handler
    .thumb_set fdcan1_it1_irq_handler, default_handler
    .weak fdcan2_it1_irq_handler
    .thumb_set fdcan2_it1_irq_handler, default_handler
    .weak exti9_5_irq_handler
    .thumb_set exti9_5_irq_handler, default_handler
    .weak tim1_brk_irq_handler
    .thumb_set tim1_brk_irq_handler, default_handler
    .weak tim1_up_irq_handler
    .thumb_set tim1_up_irq_handler, default_handler
    .weak tim1_trg_com_irq_handler
    .thumb_set tim1_trg_com_irq_handler, default_handler
    .weak tim1_cc_irq_handler
    .thumb_set tim1_cc_irq_handler, default_handler
    .weak tim2_irq_handler
    .thumb_set tim2_irq_handler, default_handler
    .weak tim3_irq_handler
    .thumb_set tim3_irq_handler, default_handler
    .weak tim4_irq_handler
    .thumb_set tim4_irq_handler, default_handler
    .weak i2_c1_ev_irq_handler
    .thumb_set i2_c1_ev_irq_handler, default_handler
    .weak i2_c1_er_irq_handler
    .thumb_set i2_c1_er_irq_handler, default_handler
    .weak i2_c2_ev_irq_handler
    .thumb_set i2_c2_ev_irq_handler, default_handler
    .weak i2_c2_er_irq_handler
    .thumb_set i2_c2_er_irq_handler, default_handler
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
    .weak fdcan_cal_irq_handler
    .thumb_set fdcan_cal_irq_handler, default_handler
    .weak dma2_stream5_irq_handler
    .thumb_set dma2_stream5_irq_handler, default_handler
    .weak dma2_stream6_irq_handler
    .thumb_set dma2_stream6_irq_handler, default_handler
    .weak dma2_stream7_irq_handler
    .thumb_set dma2_stream7_irq_handler, default_handler
    .weak usart6_irq_handler
    .thumb_set usart6_irq_handler, default_handler
    .weak i2_c3_ev_irq_handler
    .thumb_set i2_c3_ev_irq_handler, default_handler
    .weak i2_c3_er_irq_handler
    .thumb_set i2_c3_er_irq_handler, default_handler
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
    .weak rng_irq_handler
    .thumb_set rng_irq_handler, default_handler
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
    .weak dma2_d_irq_handler
    .thumb_set dma2_d_irq_handler, default_handler
    .weak sai2_irq_handler
    .thumb_set sai2_irq_handler, default_handler
    .weak quadspi_irq_handler
    .thumb_set quadspi_irq_handler, default_handler
    .weak lptim1_irq_handler
    .thumb_set lptim1_irq_handler, default_handler
    .weak cec_irq_handler
    .thumb_set cec_irq_handler, default_handler
    .weak i2_c4_ev_irq_handler
    .thumb_set i2_c4_ev_irq_handler, default_handler
    .weak i2_c4_er_irq_handler
    .thumb_set i2_c4_er_irq_handler, default_handler
    .weak spdif_rx_irq_handler
    .thumb_set spdif_rx_irq_handler, default_handler
    .weak otg_fs_ep1_out_irq_handler
    .thumb_set otg_fs_ep1_out_irq_handler, default_handler
    .weak otg_fs_ep1_in_irq_handler
    .thumb_set otg_fs_ep1_in_irq_handler, default_handler
    .weak otg_fs_wkup_irq_handler
    .thumb_set otg_fs_wkup_irq_handler, default_handler
    .weak otg_fs_irq_handler
    .thumb_set otg_fs_irq_handler, default_handler
    .weak dmamux1_ovr_irq_handler
    .thumb_set dmamux1_ovr_irq_handler, default_handler
    .weak hrtim1_master_irq_handler
    .thumb_set hrtim1_master_irq_handler, default_handler
    .weak hrtim1_tima_irq_handler
    .thumb_set hrtim1_tima_irq_handler, default_handler
    .weak hrtim1_timb_irq_handler
    .thumb_set hrtim1_timb_irq_handler, default_handler
    .weak hrtim1_timc_irq_handler
    .thumb_set hrtim1_timc_irq_handler, default_handler
    .weak hrtim1_timd_irq_handler
    .thumb_set hrtim1_timd_irq_handler, default_handler
    .weak hrtim1_time_irq_handler
    .thumb_set hrtim1_time_irq_handler, default_handler
    .weak hrtim1_flt_irq_handler
    .thumb_set hrtim1_flt_irq_handler, default_handler
    .weak dfsdm1_flt0_irq_handler
    .thumb_set dfsdm1_flt0_irq_handler, default_handler
    .weak dfsdm1_flt1_irq_handler
    .thumb_set dfsdm1_flt1_irq_handler, default_handler
    .weak dfsdm1_flt2_irq_handler
    .thumb_set dfsdm1_flt2_irq_handler, default_handler
    .weak dfsdm1_flt3_irq_handler
    .thumb_set dfsdm1_flt3_irq_handler, default_handler
    .weak sai3_irq_handler
    .thumb_set sai3_irq_handler, default_handler
    .weak swpmi1_irq_handler
    .thumb_set swpmi1_irq_handler, default_handler
    .weak tim15_irq_handler
    .thumb_set tim15_irq_handler, default_handler
    .weak tim16_irq_handler
    .thumb_set tim16_irq_handler, default_handler
    .weak tim17_irq_handler
    .thumb_set tim17_irq_handler, default_handler
    .weak mdios_wkup_irq_handler
    .thumb_set mdios_wkup_irq_handler, default_handler
    .weak mdios_irq_handler
    .thumb_set mdios_irq_handler, default_handler
    .weak jpeg_irq_handler
    .thumb_set jpeg_irq_handler, default_handler
    .weak mdma_irq_handler
    .thumb_set mdma_irq_handler, default_handler
    .weak sdmmc2_irq_handler
    .thumb_set sdmmc2_irq_handler, default_handler
    .weak hsem1_irq_handler
    .thumb_set hsem1_irq_handler, default_handler
    .weak adc3_irq_handler
    .thumb_set adc3_irq_handler, default_handler
    .weak dmamux2_ovr_irq_handler
    .thumb_set dmamux2_ovr_irq_handler, default_handler
    .weak bdma_channel0_irq_handler
    .thumb_set bdma_channel0_irq_handler, default_handler
    .weak bdma_channel1_irq_handler
    .thumb_set bdma_channel1_irq_handler, default_handler
    .weak bdma_channel2_irq_handler
    .thumb_set bdma_channel2_irq_handler, default_handler
    .weak bdma_channel3_irq_handler
    .thumb_set bdma_channel3_irq_handler, default_handler
    .weak bdma_channel4_irq_handler
    .thumb_set bdma_channel4_irq_handler, default_handler
    .weak bdma_channel5_irq_handler
    .thumb_set bdma_channel5_irq_handler, default_handler
    .weak bdma_channel6_irq_handler
    .thumb_set bdma_channel6_irq_handler, default_handler
    .weak bdma_channel7_irq_handler
    .thumb_set bdma_channel7_irq_handler, default_handler
    .weak comp1_irq_handler
    .thumb_set comp1_irq_handler, default_handler
    .weak lptim2_irq_handler
    .thumb_set lptim2_irq_handler, default_handler
    .weak lptim3_irq_handler
    .thumb_set lptim3_irq_handler, default_handler
    .weak lptim4_irq_handler
    .thumb_set lptim4_irq_handler, default_handler
    .weak lptim5_irq_handler
    .thumb_set lptim5_irq_handler, default_handler
    .weak lpuart1_irq_handler
    .thumb_set lpuart1_irq_handler, default_handler
    .weak crs_irq_handler
    .thumb_set crs_irq_handler, default_handler
    .weak ecc_irq_handler
    .thumb_set ecc_irq_handler, default_handler
    .weak sai4_irq_handler
    .thumb_set sai4_irq_handler, default_handler
    .weak wakeup_pin_irq_handler
    .thumb_set wakeup_pin_irq_handler, default_handler
