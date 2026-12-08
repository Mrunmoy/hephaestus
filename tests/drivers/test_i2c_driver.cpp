// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/drivers/i2c_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace
{

TEST(I2cDriverTest, Stm32InitRejectsInvalidFilterAndBadApb1Clock)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_i2c_desc;
    sim.bus.add_window(desc.instances[0].base, 0x30U, "I2C1");

    hephaestus::drivers::stm32_i2c_v1 i2c(desc, env);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;

    // DRV-04: F207/F407 lack I2C_FLTR; explicit digital filter or disabling analog filter must be
    // rejected.
    cfg.digital_filter_coeff = 3U;
    EXPECT_EQ(i2c.init(cfg, 42000000U), hephaestus::hal::error::k_no_sys);
    cfg.digital_filter_coeff = 0U;
    cfg.analog_filter = false;
    EXPECT_EQ(i2c.init(cfg, 42000000U), hephaestus::hal::error::k_no_sys);

    // APB1 below 2 MHz or above 42 MHz invalid.
    cfg.analog_filter = true;
    EXPECT_EQ(i2c.init(cfg, 1000000U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(i2c.init(cfg, 84000000U), hephaestus::hal::error::k_invalid);

    // Valid fast mode at 42 MHz.
    cfg.speed = hephaestus::hal::i2c_speed::fast;
    ASSERT_EQ(i2c.init(cfg, 42000000U), hephaestus::hal::error::k_ok);
    const std::uintptr_t base1 = desc.instances[0].base;
    EXPECT_EQ(sim.bus.peek32(base1, 0x04U), 42U);
    EXPECT_EQ(sim.bus.peek32(base1, 0x1CU), (1U << 15U) | 35U);
}

TEST(I2cDriverTest, Stm32TimeoutTriggersStopAndSwrstRecoveryAndAsyncArmsNvic)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_i2c_desc;
    const std::uintptr_t base1 = desc.instances[0].base;
    sim.bus.add_window(base1, 0x30U, "I2C1");

    hephaestus::drivers::stm32_i2c_v1 i2c(desc, env);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;
    ASSERT_EQ(i2c.init(cfg, 42000000U), hephaestus::hal::error::k_ok);

    // Stuck SB=0 triggers timeout + STOP/SWRST recovery when SR2.BUSY=1.
    sim.bus.poke32(base1, 0x18U, 1U << 1U); // SR2.BUSY = 1
    const std::uint8_t tx_byte = 0xAAU;
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, &tx_byte, 1U, 4U), hephaestus::hal::i2c_error::timeout);
    EXPECT_EQ(i2c.recovery_count(cfg.id), 1U);
    EXPECT_NE(sim.bus.peek32(base1, 0x00U) & (1U << 0U), 0U); // PE restored after SWRST

    // Invalid 7-bit address > 0x7F rejected.
    EXPECT_EQ(i2c.write(cfg.id, 0x80U, &tx_byte, 1U, 10U), hephaestus::hal::i2c_error::invalid);

    // DRV-04: write_async MUST enable EV & ER IRQs in NVIC and guard concurrent active state.
    hephaestus::hal::i2c_error async_err = hephaestus::hal::i2c_error::invalid;
    auto cb = [](void* arg, hephaestus::hal::i2c_error e)
    { *static_cast<hephaestus::hal::i2c_error*>(arg) = e; };
    const std::array<std::uint8_t, 2U> payload{0x12U, 0x34U};
    ASSERT_EQ(i2c.write_async(cfg.id, 0x50U, payload.data(), payload.size(), cb, &async_err),
              hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(desc.instances[0].ev_irqn));
    EXPECT_TRUE(sim.irqs.is_enabled(desc.instances[0].er_irqn));
    EXPECT_EQ(i2c.write_async(cfg.id, 0x50U, payload.data(), payload.size(), cb, &async_err),
              hephaestus::hal::error::k_busy);

    // Drive async state machine through SB -> ADDR -> TXE x2 -> BTF/STOP.
    sim.bus.poke32(base1, 0x14U, 1U << 0U); // SB
    i2c.handle_event_irq(0U);
    EXPECT_EQ(sim.bus.peek32(base1, 0x10U), 0xA0U);
    sim.bus.poke32(base1, 0x14U, 1U << 1U); // ADDR
    i2c.handle_event_irq(0U);
    sim.bus.poke32(base1, 0x14U, 1U << 7U); // TXE
    i2c.handle_event_irq(0U);
    i2c.handle_event_irq(0U);
    i2c.handle_event_irq(0U); // end of buffer triggers STOP + callback(ok)
    EXPECT_EQ(async_err, hephaestus::hal::i2c_error::ok);
    EXPECT_FALSE(i2c.is_async_active(cfg.id));

    // Error IRQ path (NACK) invokes callback(nack) and clears active state.
    ASSERT_EQ(i2c.write_async(cfg.id, 0x50U, payload.data(), payload.size(), cb, &async_err),
              hephaestus::hal::error::k_ok);
    sim.bus.poke32(base1, 0x14U, 1U << 10U); // AF
    i2c.handle_error_irq(0U);
    EXPECT_EQ(async_err, hephaestus::hal::i2c_error::nack);
    EXPECT_FALSE(i2c.is_async_active(cfg.id));
}

TEST(I2cDriverTest, CadenceI2cEn247DivisorsAndPreAddrTimeoutAbort)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_i2c_desc;
    const std::uintptr_t base0 = desc.instances[0].base;
    sim.bus.add_window(base0, 0x40U, "PS_I2C0");

    // Verify EN247 AR59366 / AR60693 / AR60694 SCL bounds across CPU_1x clocks (111, 133, 166 MHz).
    for (const std::uint32_t cpu_1x : {111000000U, 133333333U, 166666666U})
    {
        std::uint32_t da = 0U;
        std::uint32_t db = 0U;
        ASSERT_TRUE(hephaestus::drivers::cadence_i2c::compute_divisors(cpu_1x, 90000U, da, db));
        const std::uint32_t scl_std = cpu_1x / (22U * (da + 1U) * (db + 1U));
        EXPECT_LE(scl_std, 90000U);
        EXPECT_GT(scl_std, 70000U);

        ASSERT_TRUE(hephaestus::drivers::cadence_i2c::compute_divisors(cpu_1x, 384000U, da, db));
        const std::uint32_t scl_fast = cpu_1x / (22U * (da + 1U) * (db + 1U));
        EXPECT_LE(scl_fast, 384000U);
        EXPECT_GT(scl_fast, 300000U);
    }

    hephaestus::drivers::cadence_i2c i2c(desc, env);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;
    cfg.speed = hephaestus::hal::i2c_speed::standard;
    ASSERT_EQ(i2c.init(cfg, 111000000U), hephaestus::hal::error::k_ok);
    EXPECT_LE(i2c.programmed_scl_hz(cfg.id), 90000U);

    // DRV-05: If TXDV (bit 6) stays 1 (FIFO full), i2c.write MUST abort WITHOUT writing ADDR
    // (0x08)!
    sim.bus.poke32(base0, 0x04U, 1U << 6U); // TXDV=1
    sim.bus.clear_trace();
    const std::array<std::uint8_t, 2U> msg{0x01U, 0x02U};
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, msg.data(), msg.size(), 5U),
              hephaestus::hal::i2c_error::timeout);
    for (const auto& rec : sim.bus.trace())
    {
        EXPECT_FALSE(rec.is_write && rec.offset == 0x08U)
            << "Must not trigger I2C_ADDR after TX FIFO timeout";
    }

    // Length > 255 rejected instead of 8-bit Transfer_size truncation.
    std::array<std::uint8_t, 260U> too_long{};
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, too_long.data(), too_long.size(), 10U),
              hephaestus::hal::i2c_error::invalid);

    // Normal write & read paths succeed when ADDR write fires COMP / RXDV.
    sim.bus.poke32(base0, 0x04U, 0U); // TXDV=0
    sim.bus.set_write_hook(base0,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x08U)
                               {
                                   sim.bus.poke32(base0, 0x10U, 1U << 0U); // COMP=1
                               }
                           });
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, msg.data(), msg.size(), 50U),
              hephaestus::hal::i2c_error::ok);

    // NACK injection returns i2c_error::nack.
    sim.bus.set_write_hook(base0,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x08U)
                               {
                                   sim.bus.poke32(base0, 0x10U, 1U << 2U); // NACK=1
                               }
                           });
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, msg.data(), msg.size(), 50U),
              hephaestus::hal::i2c_error::nack);

    // Async and slave explicitly report k_no_sys while still firing async error callback.
    hephaestus::hal::i2c_error async_err = hephaestus::hal::i2c_error::ok;
    auto acb = [](void* arg, hephaestus::hal::i2c_error e)
    { *static_cast<hephaestus::hal::i2c_error*>(arg) = e; };
    EXPECT_EQ(i2c.write_async(cfg.id, 0x50U, msg.data(), msg.size(), acb, &async_err),
              hephaestus::hal::error::k_no_sys);
    EXPECT_EQ(async_err, hephaestus::hal::i2c_error::invalid);
    EXPECT_EQ(i2c.slave_init(cfg.id, 0x44U, nullptr, nullptr, nullptr),
              hephaestus::hal::error::k_no_sys);
}

TEST(I2cDriverTest, Stm32h7TimingFiltersAndPolledTransfer)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_i2c_desc;
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.add_window(base, 0x30U, "H7I2C1");

    hephaestus::drivers::stm32_i2c_v2 i2c(desc, env);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;
    cfg.digital_filter_coeff = 16U;
    EXPECT_EQ(i2c.init(cfg, 64000000U), hephaestus::hal::error::k_invalid);

    cfg.digital_filter_coeff = 3U;
    cfg.analog_filter = false;
    ASSERT_EQ(i2c.init(cfg, 64000000U), hephaestus::hal::error::k_ok);
    // 64 MHz / 100 kHz: PRESC=1, SCLL=SCLH=159, SCLDEL=4, SDADEL=2 (RM0433 §47.4.10).
    EXPECT_EQ(sim.bus.peek32(base, 0x10U),
              (1U << 28U) | (4U << 20U) | (2U << 16U) | (159U << 8U) | 159U);
    EXPECT_EQ(i2c.programmed_scl_hz(cfg.id), 100000U);
    EXPECT_NE(sim.bus.peek32(base, 0x00U) & (1U << 12U), 0U);
    EXPECT_EQ((sim.bus.peek32(base, 0x00U) >> 8U) & 0xFU, 3U);

    const std::array<std::uint8_t, 2U> msg{0xA5U, 0x5AU};
    std::size_t tx_bytes = 0U;
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U)
                               {
                                   sim.bus.poke32(base, 0x18U, 1U << 1U);
                               }
                               else if (off == 0x28U)
                               {
                                   ++tx_bytes;
                                   sim.bus.poke32(base, 0x18U,
                                                  tx_bytes >= msg.size() ? (1U << 5U) : (1U << 1U));
                               }
                           });

    EXPECT_EQ(i2c.write(cfg.id, 0x50U, msg.data(), msg.size(), 32U),
              hephaestus::hal::i2c_error::ok);
    EXPECT_EQ(tx_bytes, 2U);

    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U)
                               {
                                   sim.bus.poke32(base, 0x18U, 1U << 4U);
                               }
                           });
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, msg.data(), 1U, 4U), hephaestus::hal::i2c_error::nack);
    std::uint8_t probe = 0U;
    EXPECT_EQ(i2c.read(cfg.id, 0x50U, &probe, 0U, 4U), hephaestus::hal::i2c_error::ok);
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, nullptr, 1U, 4U), hephaestus::hal::i2c_error::invalid);

    hephaestus::hal::i2c_error async_err = hephaestus::hal::i2c_error::ok;
    auto acb = [](void* arg, hephaestus::hal::i2c_error e)
    { *static_cast<hephaestus::hal::i2c_error*>(arg) = e; };
    EXPECT_EQ(i2c.write_async(cfg.id, 0x50U, msg.data(), msg.size(), acb, &async_err),
              hephaestus::hal::error::k_ok);
    i2c.handle_irq(0U);
    EXPECT_EQ(async_err, hephaestus::hal::i2c_error::nack);
}

TEST(I2cDriverTest, Stm32h7AsyncSlaveAndI2c4)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_i2c_desc;
    const std::uintptr_t base = desc.instances[0].base;
    const std::uintptr_t i2c4 = desc.instances[3].base;
    sim.bus.add_window(base, 0x40U, "H7I2C1");
    sim.bus.add_window(i2c4, 0x40U, "H7I2C4");

    std::uint8_t wrote = 0U;
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U)
                               {
                                   sim.bus.poke32(base, 0x18U, 1U << 1U);
                               }
                               else if (off == 0x28U)
                               {
                                   ++wrote;
                                   sim.bus.poke32(base, 0x18U, 1U << 5U);
                               }
                           });

    hephaestus::drivers::stm32_i2c_v2 i2c(desc, env);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;
    ASSERT_EQ(i2c.init(cfg, 64000000U), hephaestus::hal::error::k_ok);

    const std::uint8_t byte = 0x44U;
    hephaestus::hal::i2c_error err = hephaestus::hal::i2c_error::invalid;
    ASSERT_EQ(i2c.write_async(
                  cfg.id, 0x22U, &byte, 1U,
                  [](void* arg, hephaestus::hal::i2c_error e)
                  { *static_cast<hephaestus::hal::i2c_error*>(arg) = e; },
                  &err),
              hephaestus::hal::error::k_ok);
    i2c.handle_irq(0U);
    i2c.handle_irq(0U);
    EXPECT_EQ(err, hephaestus::hal::i2c_error::ok);
    EXPECT_EQ(wrote, 1U);

    ASSERT_EQ(i2c.slave_init(cfg.id, 0x15U, nullptr, nullptr, nullptr),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base, 0x08U) & (1U << 15U), 1U << 15U);
    EXPECT_EQ((sim.bus.peek32(base, 0x08U) >> 1U) & 0x7FU, 0x15U);

    cfg.id = hephaestus::hal::i2c_id::i2c4;
    ASSERT_EQ(i2c.init(cfg, 64000000U), hephaestus::hal::error::k_ok);
    EXPECT_NE(sim.bus.peek32(i2c4, 0x10U), 0U);
}

TEST(I2cDriverTest, Stm32h7I2c4BdmaIsRefusedForOtherInstances)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_i2c_desc;
    const std::uintptr_t i2c1 = desc.instances[0].base;
    const std::uintptr_t i2c4 = desc.instances[3].base;
    sim.bus.add_window(i2c1, 0x40U, "H7I2C1");
    sim.bus.add_window(i2c4, 0x40U, "H7I2C4");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_base, 0x100U, "BDMA");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 0x40U, "DMAMUX2");
    sim.bus.set_write_hook(i2c4,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U)
                               {
                                   sim.bus.poke32(i2c4, 0x18U, 1U << 5U);
                               }
                           });
    sim.bus.set_write_hook(hephaestus::drivers::stm32h7_bdma::k_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x30U && (val & 1U) != 0U)
                               {
                                   sim.bus.poke32(hephaestus::drivers::stm32h7_bdma::k_base, 0U,
                                                  1U << 9U);
                               }
                           });

    hephaestus::drivers::stm32h7_bdma bdma(env);
    hephaestus::drivers::stm32_i2c_v2 i2c(desc, env, nullptr, hephaestus::core::k_kernel_owner,
                                          &bdma);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;
    cfg.speed = hephaestus::hal::i2c_speed::standard;
    ASSERT_EQ(i2c.init(cfg, 64000000U), hephaestus::hal::error::k_ok);
    auto* msg = reinterpret_cast<std::uint8_t*>(0x38000040U);
    EXPECT_EQ(i2c.transfer_bdma(cfg.id, 0x50U, msg, 2U, false, 8U),
              hephaestus::hal::error::k_no_sys);

    cfg.id = hephaestus::hal::i2c_id::i2c4;
    ASSERT_EQ(i2c.init(cfg, 64000000U), hephaestus::hal::error::k_ok);
    ASSERT_EQ(i2c.transfer_bdma(cfg.id, 0x50U, msg, 2U, false, 8U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 8U) & 0x7FU,
              hephaestus::drivers::k_bdma_req_i2c4_tx);
}

TEST(I2cDriverTest, Stm32h7ReloadDoesNotRepeatStart)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_i2c_desc;
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.add_window(base, 0x40U, "H7I2C1");
    std::array<std::uint32_t, 4U> cr2{};
    std::uint32_t cr2_writes = 0U;
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U && cr2_writes < cr2.size())
                               {
                                   cr2[cr2_writes++] = val;
                               }
                               sim.bus.poke32(base, 0x18U, (1U << 1U) | (1U << 5U) | (1U << 7U));
                           });

    hephaestus::drivers::stm32_i2c_v2 i2c(desc, env);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;
    ASSERT_EQ(i2c.init(cfg, 64000000U), hephaestus::hal::error::k_ok);
    cr2_writes = 0U;
    std::array<std::uint8_t, 256U> payload{};
    EXPECT_EQ(i2c.write(cfg.id, 0x50U, payload.data(), payload.size(), 32U),
              hephaestus::hal::i2c_error::ok);
    ASSERT_GE(cr2_writes, 2U);
    EXPECT_NE(cr2[0] & (1U << 13U), 0U);
    EXPECT_EQ(cr2[1] & (1U << 13U), 0U);
}

} // namespace
