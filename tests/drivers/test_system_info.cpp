// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/system_info.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace
{

using hephaestus::core::execution_domain;
using hephaestus::drivers::device_id;
using hephaestus::drivers::k_stm32f746_system_info_desc;
using hephaestus::drivers::reset_cause;
using hephaestus::drivers::stm32_system_info;
namespace error = hephaestus::hal::error;

constexpr std::uintptr_t k_rcc = 0x40023800U;
constexpr std::uint32_t k_csr = 0x74U;
constexpr std::uintptr_t k_idcode = 0xE0042000U;
constexpr std::uintptr_t k_signature = 0x1FF0F420U;
constexpr std::uint32_t k_rmvf = 1U << 24U;
constexpr std::uint32_t k_lsion = 1U << 0U;
constexpr std::uint32_t k_flags = 0xFE000000U;

class SystemInfoTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        sim.bus.add_window(k_rcc, 0x400U, "RCC");
        sim.bus.add_window(k_idcode, 0x10U, "DBGMCU");
        sim.bus.add_window(k_signature, 0x30U, "SIGNATURE");
        // RCC_CSR: flags read-only, RMVF clears them (RM0385 §5.3.21).
        sim.bus.set_write_hook(k_rcc,
                               [](std::uint32_t offset, std::uint32_t value, std::uint32_t& word)
                               {
                                   if (offset == k_csr && (value & k_rmvf) != 0U)
                                   {
                                       word &= ~k_flags;
                                   }
                               });
    }

    [[nodiscard]] std::size_t write_count() const
    {
        std::size_t n = 0U;
        for (const auto& rec : sim.bus.trace())
        {
            n += rec.is_write ? 1U : 0U;
        }
        return n;
    }

    hephaestus::sim::sim_environment sim;
};

TEST(SystemInfoDescriptorTest, F746ValuesMatchRm0385)
{
    const auto& d = k_stm32f746_system_info_desc;
    EXPECT_EQ(d.rcc_base, k_rcc);
    EXPECT_EQ(d.csr_offset, k_csr);
    EXPECT_EQ(d.lpwrrstf_mask, 1U << 31U);
    EXPECT_EQ(d.wwdgrstf_mask, 1U << 30U);
    EXPECT_EQ(d.iwdgrstf_mask, 1U << 29U);
    EXPECT_EQ(d.sftrstf_mask, 1U << 28U);
    EXPECT_EQ(d.porrstf_mask, 1U << 27U);
    EXPECT_EQ(d.pinrstf_mask, 1U << 26U);
    EXPECT_EQ(d.borrstf_mask, 1U << 25U);
    EXPECT_EQ(d.rmvf_mask, k_rmvf);
    EXPECT_EQ(d.idcode_addr, k_idcode);
    EXPECT_EQ(d.uid_base, 0x1FF0F420U);
    EXPECT_EQ(d.flash_size_addr, 0x1FF0F442U);
    EXPECT_EQ(d.expected_dev_id, 0x449U);
    EXPECT_EQ(d.revision_count, 2U);
}

TEST_F(SystemInfoTest, EveryResetFlagDecodesAlone)
{
    auto env = sim.as_env();
    stm32_system_info info(k_stm32f746_system_info_desc, env);
    struct flag_case
    {
        std::uint32_t mask;
        bool reset_cause::*field;
    };
    const std::array<flag_case, 7> cases{{
        {1U << 31U, &reset_cause::low_power},
        {1U << 30U, &reset_cause::window_watchdog},
        {1U << 29U, &reset_cause::independent_watchdog},
        {1U << 28U, &reset_cause::software},
        {1U << 27U, &reset_cause::power_on},
        {1U << 26U, &reset_cause::pin},
        {1U << 25U, &reset_cause::brownout},
    }};
    for (const auto& c : cases)
    {
        sim.bus.poke32(k_rcc, k_csr, c.mask | k_lsion);
        reset_cause cause{};
        ASSERT_EQ(info.read_reset_cause(cause), error::k_ok);
        EXPECT_EQ(cause.raw_csr, c.mask | k_lsion);
        for (const auto& other : cases)
        {
            EXPECT_EQ(cause.*(other.field), other.mask == c.mask) << std::hex << c.mask;
        }
    }

    sim.bus.poke32(k_rcc, k_csr, 0x0E000000U); // reset value: POR + PIN + BOR
    reset_cause cause{};
    ASSERT_EQ(info.read_reset_cause(cause), error::k_ok);
    EXPECT_TRUE(cause.power_on);
    EXPECT_TRUE(cause.pin);
    EXPECT_TRUE(cause.brownout);
    EXPECT_FALSE(cause.software);
}

TEST_F(SystemInfoTest, ReadingNeverClearsAndWorksInUserspace)
{
    auto env = sim.as_env(execution_domain::authorized_userspace);
    stm32_system_info info(k_stm32f746_system_info_desc, env);
    sim.bus.poke32(k_rcc, k_csr, (1U << 28U) | k_lsion);
    sim.bus.clear_trace();
    reset_cause cause{};
    ASSERT_EQ(info.read_reset_cause(cause), error::k_ok);
    ASSERT_EQ(info.read_reset_cause(cause), error::k_ok);
    EXPECT_TRUE(cause.software);
    EXPECT_EQ(write_count(), 0U);
    EXPECT_EQ(sim.bus.peek32(k_rcc, k_csr), (1U << 28U) | k_lsion);
}

TEST_F(SystemInfoTest, ClearWritesRmvfAndPreservesLsion)
{
    auto env = sim.as_env();
    stm32_system_info info(k_stm32f746_system_info_desc, env);
    sim.bus.poke32(k_rcc, k_csr, (1U << 29U) | (1U << 26U) | k_lsion);
    sim.bus.clear_trace();
    ASSERT_EQ(info.clear_reset_flags(), error::k_ok);
    bool saw_rmvf = false;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write)
        {
            EXPECT_EQ(rec.base, k_rcc);
            EXPECT_EQ(rec.offset, k_csr);
            EXPECT_EQ(rec.width, 32U);
            EXPECT_NE(rec.value & k_rmvf, 0U);
            EXPECT_NE(rec.value & k_lsion, 0U);
            saw_rmvf = true;
        }
    }
    EXPECT_TRUE(saw_rmvf);
    reset_cause cause{};
    ASSERT_EQ(info.read_reset_cause(cause), error::k_ok);
    EXPECT_FALSE(cause.independent_watchdog);
    EXPECT_FALSE(cause.pin);
}

TEST_F(SystemInfoTest, ClearRequiresPrivilege)
{
    auto env = sim.as_env(execution_domain::authorized_userspace);
    stm32_system_info info(k_stm32f746_system_info_desc, env);
    sim.bus.poke32(k_rcc, k_csr, 1U << 30U);
    sim.bus.clear_trace();
    EXPECT_EQ(info.clear_reset_flags(), error::k_perm);
    EXPECT_EQ(sim.bus.access_count(), 0U);
    EXPECT_EQ(sim.bus.peek32(k_rcc, k_csr), 1U << 30U);

    auto rtos = sim.as_env(execution_domain::rtos_kernel);
    stm32_system_info kernel(k_stm32f746_system_info_desc, rtos);
    EXPECT_EQ(kernel.clear_reset_flags(), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(k_rcc, k_csr) & k_flags, 0U);
}

TEST_F(SystemInfoTest, DeviceIdDecodingAndVerification)
{
    auto env = sim.as_env(execution_domain::authorized_userspace);
    stm32_system_info info(k_stm32f746_system_info_desc, env);

    sim.bus.poke32(k_idcode, 0U, 0x10016449U); // reserved bits 15:12 set must be masked
    device_id id{};
    ASSERT_EQ(info.read_device_id(id), error::k_ok);
    EXPECT_EQ(id.dev_id, 0x449U);
    EXPECT_EQ(id.rev_id, 0x1001U);
    EXPECT_EQ(id.revision, 'Z');
    EXPECT_EQ(id.raw, 0x10016449U);
    EXPECT_EQ(info.verify_device(), error::k_ok);

    sim.bus.poke32(k_idcode, 0U, 0x10000449U);
    ASSERT_EQ(info.read_device_id(id), error::k_ok);
    EXPECT_EQ(id.revision, 'A');

    sim.bus.poke32(k_idcode, 0U, 0x20000449U);
    ASSERT_EQ(info.read_device_id(id), error::k_ok);
    EXPECT_EQ(id.revision, '?');
    EXPECT_EQ(info.verify_device(), error::k_ok);

    sim.bus.poke32(k_idcode, 0U, 0x10070413U); // STM32F405/407
    ASSERT_EQ(info.read_device_id(id), error::k_ok);
    EXPECT_EQ(id.dev_id, 0x413U);
    EXPECT_EQ(info.verify_device(), error::k_no_entry);

    sim.bus.poke32(k_idcode, 0U, 0U);
    EXPECT_EQ(info.read_device_id(id), error::k_no_data);
    EXPECT_EQ(id.raw, 0U);
    EXPECT_EQ(info.verify_device(), error::k_no_entry);

    sim.bus.clear_trace();
    ASSERT_EQ(info.read_device_id(id), error::k_no_data);
    for (const auto& rec : sim.bus.trace())
    {
        EXPECT_EQ(rec.width, 32U);
    }
}

TEST_F(SystemInfoTest, UniqueIdAndFlashSize)
{
    auto env = sim.as_env(execution_domain::authorized_userspace);
    stm32_system_info info(k_stm32f746_system_info_desc, env);
    sim.bus.poke32(k_signature, 0x00U, 0x00470021U);
    sim.bus.poke32(k_signature, 0x04U, 0x34365106U);
    sim.bus.poke32(k_signature, 0x08U, 0x31373838U);
    sim.bus.poke32(k_signature, 0x20U, 0x04001234U); // F_SIZE in the upper half-word at 0x442

    std::array<std::uint32_t, 3> uid{};
    ASSERT_EQ(info.read_unique_id(uid), error::k_ok);
    EXPECT_EQ(uid[0], 0x00470021U);
    EXPECT_EQ(uid[1], 0x34365106U);
    EXPECT_EQ(uid[2], 0x31373838U);

    sim.bus.clear_trace();
    std::uint16_t kib = 0U;
    ASSERT_EQ(info.read_flash_size_kib(kib), error::k_ok);
    EXPECT_EQ(kib, 0x0400U);
    const auto trace = sim.bus.trace();
    ASSERT_EQ(trace.size(), 1U);
    EXPECT_EQ(trace[0].width, 16U);
    EXPECT_EQ(trace[0].base + trace[0].offset, 0x1FF0F442U);
}

TEST_F(SystemInfoTest, BusFaultsReturnIoAndZeroOutputs)
{
    auto env = sim.as_env();
    stm32_system_info info(k_stm32f746_system_info_desc, env);
    sim.bus.poke32(k_rcc, k_csr, 1U << 31U);
    sim.bus.poke32(k_idcode, 0U, 0x10016449U);
    sim.bus.poke32(k_signature, 0x00U, 0xAAAAAAAAU);
    sim.bus.poke32(k_signature, 0x20U, 0x04000000U);
    sim.bus.set_force_bus_fault(true);

    reset_cause cause{};
    cause.low_power = true;
    EXPECT_EQ(info.read_reset_cause(cause), error::k_io);
    EXPECT_FALSE(cause.low_power);
    EXPECT_EQ(info.clear_reset_flags(), error::k_io);
    device_id id{};
    EXPECT_EQ(info.read_device_id(id), error::k_io);
    EXPECT_EQ(id.raw, 0U);
    EXPECT_EQ(info.verify_device(), error::k_io);
    std::array<std::uint32_t, 3> uid{1U, 2U, 3U};
    EXPECT_EQ(info.read_unique_id(uid), error::k_io);
    EXPECT_EQ(uid[0], 0U);
    std::uint16_t kib = 7U;
    EXPECT_EQ(info.read_flash_size_kib(kib), error::k_io);
    EXPECT_EQ(kib, 0U);

    sim.bus.set_force_bus_fault(false);
    sim.bus.inject_bus_fault_after(1U); // second unique-ID word faults
    EXPECT_EQ(info.read_unique_id(uid), error::k_io);
    EXPECT_EQ(uid[0], 0U);
}

TEST_F(SystemInfoTest, IncompleteEnvironmentIsInvalid)
{
    hephaestus::core::environment empty{};
    stm32_system_info info(k_stm32f746_system_info_desc, empty);
    reset_cause cause{};
    EXPECT_EQ(info.read_reset_cause(cause), error::k_invalid);
    EXPECT_EQ(info.clear_reset_flags(), error::k_invalid);
    device_id id{};
    EXPECT_EQ(info.read_device_id(id), error::k_invalid);
    std::array<std::uint32_t, 3> uid{};
    EXPECT_EQ(info.read_unique_id(uid), error::k_invalid);
    std::uint16_t kib = 0U;
    EXPECT_EQ(info.read_flash_size_kib(kib), error::k_invalid);
    EXPECT_EQ(info.verify_device(), error::k_invalid);
}

} // namespace
