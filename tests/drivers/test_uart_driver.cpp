// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/uart_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <thread>
#include <vector>

namespace
{

TEST(UartDriverTest, Stm32V1InitValidatesArgsAndConfiguresFraming)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_uart_desc;
    sim.bus.add_window(desc.ports[0].base, 0x40U, "USART1");
    sim.bus.add_window(desc.ports[1].base, 0x40U, "USART2");

    hephaestus::core::ownership_table<6U> owners(sim.irq_guard);
    hephaestus::drivers::stm32_uart uart(desc, env, &owners, 1U);

    // DRV-03: uart0 does not exist on STM32; reject cleanly instead of aliasing USART1!
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::uart0;
    EXPECT_EQ(uart.init(cfg, 84000000U), hephaestus::hal::error::k_invalid);

    // Zero baud and zero pclk must not divide by zero.
    cfg.id = hephaestus::hal::uart_id::usart1;
    cfg.baud_rate = 0U;
    EXPECT_EQ(uart.init(cfg, 84000000U), hephaestus::hal::error::k_invalid);
    cfg.baud_rate = 115200U;
    sim.clocks.set_default_clock_hz(0U);
    EXPECT_EQ(uart.init(cfg, 0U), hephaestus::hal::error::k_invalid);

    // Unsupported word length / stop bits rejected.
    cfg.word_length = 7U; // STM32 v1 has no 7-bit mode
    EXPECT_EQ(uart.init(cfg, 84000000U), hephaestus::hal::error::k_invalid);
    cfg.word_length = 8U;
    cfg.stop_bits = 3U;
    EXPECT_EQ(uart.init(cfg, 84000000U), hephaestus::hal::error::k_invalid);

    // 9N2 with parity enabled (M=1, PCE=1, STOP=10).
    cfg.word_length = 9U;
    cfg.stop_bits = 2U;
    cfg.parity_enable = true;
    EXPECT_EQ(uart.init(cfg, 84000000U), hephaestus::hal::error::k_ok);

    const std::uintptr_t base1 = desc.ports[0].base;
    const std::uint32_t cr1 = sim.bus.peek32(base1, 0x0CU);
    const std::uint32_t cr2 = sim.bus.peek32(base1, 0x10U);
    const std::uint32_t brr = sim.bus.peek32(base1, 0x08U);
    EXPECT_NE(cr1 & (1U << 13U), 0U);     // UE
    EXPECT_NE(cr1 & (1U << 12U), 0U);     // M (9-bit)
    EXPECT_NE(cr1 & (1U << 10U), 0U);     // PCE
    EXPECT_EQ((cr2 >> 12U) & 0x3U, 0x2U); // 2 stop bits
    EXPECT_EQ(brr, ((45U << 4U) | 9U));   // 84MHz / 115200 = 729.17 -> 45.5625 (mant=45, frac=9)

    // Ownership conflict check from another owner.
    hephaestus::drivers::stm32_uart other(desc, env, &owners, 2U);
    EXPECT_EQ(other.init(cfg, 84000000U), hephaestus::hal::error::k_busy);
    EXPECT_EQ(uart.deinit(hephaestus::hal::uart_id::usart1), hephaestus::hal::error::k_ok);
    EXPECT_EQ(other.init(cfg, 84000000U), hephaestus::hal::error::k_ok);
}

TEST(UartDriverTest, Stm32WriteWaitsForTxeWithInterruptsEnabled)
{
    // A watchdog or control loop fed from an IRQ must not wait behind a whole console line:
    // write() may mask interrupts only for the TXE recheck and the data-register store.
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f207_uart_desc;
    const std::uintptr_t base = desc.ports[1].base;
    sim.bus.add_window(base, 0x40U, "USART2");

    constexpr std::uint32_t k_txe = 1U << 7U;
    std::uint32_t busy_reads_left = 0U;
    std::size_t locked_status_reads = 0U;
    std::size_t unlocked_status_reads = 0U;
    std::size_t unlocked_data_writes = 0U;
    std::vector<std::uint8_t> tx_captured;
    sim.bus.set_read_hook(base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off != 0x00U)
                              {
                                  return stored;
                              }
                              if (sim.irq_guard.held())
                              {
                                  ++locked_status_reads;
                                  return k_txe;
                              }
                              ++unlocked_status_reads;
                              if (busy_reads_left > 0U)
                              {
                                  --busy_reads_left;
                                  return 0U;
                              }
                              return k_txe;
                          });
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U)
                               {
                                   unlocked_data_writes += sim.irq_guard.held() ? 0U : 1U;
                                   tx_captured.push_back(static_cast<std::uint8_t>(val & 0xFFU));
                                   busy_reads_left = 3U; // the shift register is busy again
                               }
                           });

    hephaestus::drivers::stm32_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::usart2;
    cfg.baud_rate = 115200U;
    ASSERT_EQ(uart.init(cfg, 30000000U), hephaestus::hal::error::k_ok);

    const std::size_t locks_before = sim.irq_guard.lock_count();
    ASSERT_EQ(uart.write_string(cfg.id, "line\r\n", 1000U, 50U), hephaestus::hal::error::k_ok);

    ASSERT_EQ(tx_captured.size(), 6U);
    EXPECT_EQ(tx_captured[0], 'l');
    EXPECT_EQ(tx_captured[5], '\n');
    EXPECT_EQ(unlocked_data_writes, 0U);
    EXPECT_EQ(locked_status_reads, 6U);        // one recheck per character
    EXPECT_GE(unlocked_status_reads, 5U * 4U); // busy polls ran with interrupts enabled
    EXPECT_EQ(sim.irq_guard.lock_count() - locks_before, 6U);
    EXPECT_EQ(sim.irq_guard.imbalanced_count(), 0U);
}

TEST(UartDriverTest, Stm32WriteRetriesWhenAnotherWriterTakesTxe)
{
    // TXE seen with interrupts enabled can be consumed by an IRQ that prints before the lock is
    // taken. The locked recheck must then wait again instead of overwriting the data register.
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f207_uart_desc;
    const std::uintptr_t base = desc.ports[1].base;
    sim.bus.add_window(base, 0x40U, "USART2");

    constexpr std::uint32_t k_txe = 1U << 7U;
    std::uint32_t lost_races_left = 2U;
    std::vector<std::uint8_t> tx_captured;
    sim.bus.set_read_hook(base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x00U && sim.irq_guard.held() && lost_races_left > 0U)
                              {
                                  --lost_races_left;
                                  return 0U;
                              }
                              return off == 0x00U ? k_txe : stored;
                          });
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U)
                               {
                                   tx_captured.push_back(static_cast<std::uint8_t>(val & 0xFFU));
                               }
                           });

    hephaestus::drivers::stm32_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::usart2;
    cfg.baud_rate = 115200U;
    ASSERT_EQ(uart.init(cfg, 30000000U), hephaestus::hal::error::k_ok);

    ASSERT_EQ(uart.put_char(cfg.id, 'A', 1000U, 50U), hephaestus::hal::error::k_ok);
    ASSERT_EQ(tx_captured.size(), 1U);
    EXPECT_EQ(tx_captured[0], 'A');
    EXPECT_EQ(lost_races_left, 0U);

    // A recheck that never succeeds stays bounded by max_polls.
    lost_races_left = 1000U;
    EXPECT_EQ(uart.put_char(cfg.id, 'B', 0U, 5U), hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(tx_captured.size(), 1U);
    EXPECT_EQ(sim.irq_guard.imbalanced_count(), 0U);
}

TEST(UartDriverTest, Stm32V1TxRxBoundedTimeoutAndInterruptTelemetry)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f207_uart_desc;
    const std::uintptr_t base2 = desc.ports[1].base;
    sim.bus.add_window(base2, 0x40U, "USART2");

    std::vector<std::uint8_t> tx_captured;
    sim.bus.set_write_hook(base2,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U) // DR write
                               {
                                   tx_captured.push_back(static_cast<std::uint8_t>(val & 0xFFU));
                               }
                           });

    hephaestus::drivers::stm32_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::usart2;
    cfg.baud_rate = 115200U;
    ASSERT_EQ(uart.init(cfg, 30000000U), hephaestus::hal::error::k_ok);

    // TXE=0 causes bounded timeout (no infinite spin).
    sim.bus.poke32(base2, 0x00U, 0U);
    EXPECT_EQ(uart.put_char(cfg.id, 'X', 10U, 5U), hephaestus::hal::error::k_timed_out);
    EXPECT_TRUE(tx_captured.empty());

    // TXE=1 succeeds for write_string.
    sim.bus.poke32(base2, 0x00U, 1U << 7U);
    EXPECT_EQ(uart.write_string(cfg.id, "OK!", 1000U, 50U), hephaestus::hal::error::k_ok);
    ASSERT_EQ(tx_captured.size(), 3U);
    EXPECT_EQ(tx_captured[0], 'O');
    EXPECT_EQ(tx_captured[1], 'K');
    EXPECT_EQ(tx_captured[2], '!');
    EXPECT_EQ(uart.write(cfg.id, nullptr, 4U), hephaestus::hal::error::k_invalid);

    // RX IRQ ring buffering, overflow drop telemetry, and ORE counter.
    std::uint32_t notify_count = 0U;
    auto notify = [](void* arg) { ++(*static_cast<std::uint32_t*>(arg)); };
    ASSERT_EQ(uart.rx_interrupt_enable(cfg.id, notify, &notify_count),
              hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(desc.ports[1].irqn));

    // Push 70 bytes into 64-slot ring (capacity 64 -> 64 accepted, 6 dropped).
    for (std::uint32_t i = 0U; i < 70U; ++i)
    {
        std::uint32_t sr = (1U << 5U); // RXNE
        if (i == 3U)
        {
            sr |= (1U << 3U); // ORE
        }
        sim.bus.poke32(base2, 0x00U, sr);
        sim.bus.poke32(base2, 0x04U, static_cast<std::uint8_t>('A' + (i % 26U)));
        uart.handle_rx_irq(cfg.id);
    }

    EXPECT_EQ(uart.rx_buffer_count(cfg.id), 64U);
    EXPECT_EQ(uart.rx_dropped_count(cfg.id), 6U);
    EXPECT_EQ(uart.rx_overrun_count(cfg.id), 1U);
    EXPECT_EQ(notify_count, 64U);

    char ch = 0;
    EXPECT_TRUE(uart.try_get_char(cfg.id, &ch));
    EXPECT_EQ(ch, 'A');
    EXPECT_EQ(uart.rx_buffer_count(cfg.id), 63U);

    EXPECT_EQ(uart.rx_interrupt_disable(cfg.id), hephaestus::hal::error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(desc.ports[1].irqn));

    // Polled RX timeout check.
    sim.bus.poke32(base2, 0x00U, 0U);
    EXPECT_EQ(uart.get_char(cfg.id, ch, 10U, 4U), hephaestus::hal::error::k_timed_out);
}

TEST(UartDriverTest, Stm32H743V2RegistersAndSevenBitFrame)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_uart_desc;
    const std::uintptr_t base1 = desc.ports[0].base;
    sim.bus.add_window(base1, 0x40U, "H7_USART1");

    hephaestus::drivers::stm32_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::usart1;
    cfg.baud_rate = 115200U;
    cfg.word_length = 7U;
    cfg.stop_bits = 1U;
    cfg.parity_enable = false;
    ASSERT_EQ(uart.init(cfg, 100000000U), hephaestus::hal::error::k_ok);

    const std::uint32_t cr1 = sim.bus.peek32(base1, 0x00U);
    EXPECT_NE(cr1 & (1U << 28U), 0U); // M1 = 1
    EXPECT_EQ(cr1 & (1U << 12U), 0U); // M0 = 0 (7-bit)
    EXPECT_NE(cr1 & (1U << 0U), 0U);  // UE
    EXPECT_EQ(sim.bus.peek32(base1, 0x0CU), 868U);

    // Inject RX + ORE in ISR (0x1C), verify ICR (0x20) clears ORE.
    std::uint32_t icr_writes = 0U;
    sim.bus.set_write_hook(base1,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x20U && (val & (1U << 3U)) != 0U)
                               {
                                   ++icr_writes;
                               }
                           });
    ASSERT_EQ(uart.rx_interrupt_enable(cfg.id, nullptr, nullptr), hephaestus::hal::error::k_ok);
    sim.bus.poke32(base1, 0x1CU, (1U << 5U) | (1U << 3U));
    sim.bus.poke32(base1, 0x24U, 0x5AU);
    uart.handle_rx_irq(cfg.id);

    EXPECT_EQ(icr_writes, 1U);
    EXPECT_EQ(uart.rx_overrun_count(cfg.id), 1U);
    char c = 0;
    ASSERT_TRUE(uart.try_get_char(cfg.id, &c));
    EXPECT_EQ(static_cast<std::uint8_t>(c), 0x5AU);
}

// RS-485 driver enable (RM0385 §34.5.20): DEM/DEP in CR3 and DEAT/DEDT in CR1 are writable
// only with UE = 0, so the driver must disable, program, and re-enable the USART.
TEST(UartDriverTest, Stm32V2Rs485DriverEnableProgramsDeBitsWithUeCleared)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f746_uart_desc;
    const std::uintptr_t base3 = desc.ports[2].base;
    sim.bus.add_window(base3, 0x40U, "F7_USART3");
    hephaestus::drivers::stm32_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::usart3;

    hephaestus::drivers::stm32_uart_rs485_config de{};
    de.assertion_time = 8U;
    de.deassertion_time = 31U;
    de.active_low = true;
    EXPECT_EQ(uart.configure_rs485(cfg.id, de), hephaestus::hal::error::k_invalid); // not init
    ASSERT_EQ(uart.init(cfg, 54000000U), hephaestus::hal::error::k_ok);

    bool ue_clear_seen_with_dem = false;
    sim.bus.set_write_hook(base3,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x08U && (val & (1U << 14U)) != 0U)
                               {
                                   ue_clear_seen_with_dem =
                                       (sim.bus.peek32(base3, 0x00U) & 1U) == 0U;
                               }
                           });
    // A frame still shifting out (TC = 0) must not be cut by clearing UE.
    sim.bus.poke32(base3, 0x1CU, 0U);
    const std::uint32_t cr1_before = sim.bus.peek32(base3, 0x00U);
    EXPECT_EQ(uart.configure_rs485(cfg.id, de, 1000U, 100U), hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(sim.bus.peek32(base3, 0x00U), cr1_before);
    EXPECT_EQ(sim.bus.peek32(base3, 0x08U) & (1U << 14U), 0U);
    sim.bus.poke32(base3, 0x1CU, 1U << 6U); // TC
    ASSERT_EQ(uart.configure_rs485(cfg.id, de), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(ue_clear_seen_with_dem);
    const std::uint32_t cr1 = sim.bus.peek32(base3, 0x00U);
    const std::uint32_t cr3 = sim.bus.peek32(base3, 0x08U);
    EXPECT_EQ((cr1 >> 21U) & 0x1FU, 8U);  // DEAT
    EXPECT_EQ((cr1 >> 16U) & 0x1FU, 31U); // DEDT
    EXPECT_NE(cr1 & 1U, 0U);              // UE restored
    EXPECT_NE(cr1 & (1U << 3U), 0U);      // TE kept
    EXPECT_NE(cr3 & (1U << 14U), 0U);     // DEM
    EXPECT_NE(cr3 & (1U << 15U), 0U);     // DEP (active low)

    de.assertion_time = 32U;
    EXPECT_EQ(uart.configure_rs485(cfg.id, de), hephaestus::hal::error::k_invalid);

    sim.bus.poke32(base3, 0x1CU, 0U);
    EXPECT_EQ(uart.disable_rs485(cfg.id, 1000U, 100U), hephaestus::hal::error::k_timed_out);
    EXPECT_NE(sim.bus.peek32(base3, 0x08U) & (1U << 14U), 0U); // Still enabled
    sim.bus.poke32(base3, 0x1CU, 1U << 6U);
    ASSERT_EQ(uart.disable_rs485(cfg.id), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base3, 0x08U) & ((1U << 14U) | (1U << 15U)), 0U);
    EXPECT_EQ(sim.bus.peek32(base3, 0x00U) & (0x3FFU << 16U), 0U);
    EXPECT_NE(sim.bus.peek32(base3, 0x00U) & 1U, 0U);
}

TEST(UartDriverTest, Stm32V1HasNoRs485DriverEnable)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_uart_desc;
    sim.bus.add_window(desc.ports[0].base, 0x40U, "USART1");
    hephaestus::drivers::stm32_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::usart1;
    ASSERT_EQ(uart.init(cfg, 84000000U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(uart.configure_rs485(cfg.id, hephaestus::drivers::stm32_uart_rs485_config{}),
              hephaestus::hal::error::k_no_sys);
    EXPECT_EQ(uart.disable_rs485(cfg.id), hephaestus::hal::error::k_no_sys);
}

TEST(UartDriverTest, CadenceUartBaudSolveLoopbackTxRingAndIrq)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_uart_desc;
    const std::uintptr_t base0 = desc.ports[0].base;
    const std::uintptr_t base1 = desc.ports[1].base;
    sim.bus.add_window(base0, 0x40U, "PS_UART0");
    sim.bus.add_window(base1, 0x40U, "PS_UART1");

    hephaestus::drivers::cadence_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::uart0;
    cfg.baud_rate = 0U;
    EXPECT_EQ(uart.init(cfg, 100000000U), hephaestus::hal::error::k_invalid);

    cfg.baud_rate = 115200U;
    sim.clocks.set_default_clock_hz(0U);
    EXPECT_EQ(uart.init(cfg, 0U), hephaestus::hal::error::k_invalid);
    sim.clocks.set_default_clock_hz(100000000U);

    // 115200 @ 100 MHz with local loopback, 8N1.
    cfg.local_loopback = true;
    ASSERT_EQ(uart.init(cfg, 100000000U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base0, 0x34U), 4U);   // BDIV
    EXPECT_EQ(sim.bus.peek32(base0, 0x18U), 174U); // CD
    EXPECT_NE(sim.bus.peek32(base0, 0x04U) & (0x2U << 8U), 0U);

    // 300 baud @ 100 MHz adapts BDIV automatically so CD <= 65535.
    cfg.id = hephaestus::hal::uart_id::usart2; // maps to UART1
    cfg.baud_rate = 300U;
    cfg.local_loopback = false;
    cfg.word_length = 7U;
    cfg.stop_bits = 2U;
    cfg.parity_enable = true;
    ASSERT_EQ(uart.init(cfg, 100000000U), hephaestus::hal::error::k_ok);
    EXPECT_GE(sim.bus.peek32(base1, 0x34U), 5U);
    EXPECT_LE(sim.bus.peek32(base1, 0x18U), 65535U);

    // Simulate TX FIFO consuming bytes written to FIFO(0x30) + loopback RX FIFO.
    std::vector<std::uint8_t> fifo_out;
    sim.bus.poke32(base0, 0x2CU, (1U << 1U) | (1U << 3U)); // RXEMPTY=1, TXEMPTY=1, TXFULL=0
    sim.bus.set_write_hook(base0,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x30U)
                               {
                                   fifo_out.push_back(static_cast<std::uint8_t>(val & 0xFFU));
                               }
                           });

    EXPECT_EQ(uart.write_string(hephaestus::hal::uart_id::uart0, "ZYNQ", false, 1000U, 100U),
              hephaestus::hal::error::k_ok);
    ASSERT_EQ(fifo_out.size(), 4U);
    EXPECT_EQ(fifo_out[0], 'Z');
    EXPECT_EQ(fifo_out[3], 'Q');

    // TX FIFO permanently full times out instead of hanging.
    sim.bus.poke32(base0, 0x2CU, (1U << 4U) | (1U << 1U)); // TXFULL=1
    std::array<char, 300U> big{};
    big.fill('x');
    EXPECT_EQ(uart.write(hephaestus::hal::uart_id::uart0, big.data(), big.size(), true, 10U, 5U),
              hephaestus::hal::error::k_timed_out);

    // Bus fault propagation.
    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(uart.init(cfg, 100000000U), hephaestus::hal::error::k_io);
}

TEST(UartDriverTest, ConcurrentRxIrqAndConsumerThreadSafety)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_uart_desc;
    const std::uintptr_t base1 = desc.ports[0].base;
    sim.bus.add_window(base1, 0x40U, "USART1");

    hephaestus::drivers::stm32_uart uart(desc, env);
    hephaestus::hal::uart_config cfg{};
    cfg.id = hephaestus::hal::uart_id::usart1;
    cfg.baud_rate = 115200U;
    ASSERT_EQ(uart.init(cfg, 84000000U), hephaestus::hal::error::k_ok);
    ASSERT_EQ(uart.rx_interrupt_enable(cfg.id, nullptr, nullptr), hephaestus::hal::error::k_ok);

    constexpr std::size_t k_count = 512U;
    std::thread producer(
        [&]()
        {
            for (std::size_t i = 0U; i < k_count; ++i)
            {
                sim.bus.poke32(base1, 0x00U, 1U << 5U);
                sim.bus.poke32(base1, 0x04U, static_cast<std::uint8_t>(i & 0xFFU));
                uart.handle_rx_irq(cfg.id);
            }
        });

    std::size_t received = 0U;
    std::thread consumer(
        [&]()
        {
            char c = 0;
            for (std::size_t spin = 0U; spin < 200000U && received < k_count; ++spin)
            {
                if (uart.try_get_char(cfg.id, &c))
                {
                    ++received;
                }
            }
        });

    producer.join();
    consumer.join();
    EXPECT_EQ(received + uart.rx_buffer_count(cfg.id) + uart.rx_dropped_count(cfg.id), k_count);
}

} // namespace
