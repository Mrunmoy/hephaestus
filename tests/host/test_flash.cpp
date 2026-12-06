// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/flash.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class flash_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(flash_test, init_increments_call_count)
{
    EXPECT_EQ(hephaestus::hal::flash_init(), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::test::g_flash_init_count, 1u);
}

TEST_F(flash_test, init_returns_ok_by_default)
{
    EXPECT_EQ(hephaestus::hal::flash_init(), ::hephaestus::hal::error::k_ok);
}

TEST_F(flash_test, init_returns_injected_error)
{
    hephaestus::test::g_flash_init_return_code = ::hephaestus::hal::error::k_no_sys;
    EXPECT_EQ(hephaestus::hal::flash_init(), ::hephaestus::hal::error::k_no_sys);
}

TEST_F(flash_test, unlock_and_lock_record_calls)
{
    EXPECT_EQ(hephaestus::hal::flash_unlock(), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::flash_lock();
    EXPECT_EQ(hephaestus::test::g_flash_unlock_count, 1u);
    EXPECT_EQ(hephaestus::test::g_flash_lock_count, 1u);
}

TEST_F(flash_test, sector_count_uses_mock_value)
{
    hephaestus::test::g_flash_sector_count = 12;
    EXPECT_EQ(hephaestus::hal::flash_sector_count(), 12u);
}

TEST_F(flash_test, sector_info_returns_address_and_size)
{
    const hephaestus::hal::flash_sector s = hephaestus::hal::flash_sector_info(15);
    EXPECT_EQ(s.index, 15u);
    EXPECT_EQ(s.size, 0x20000u);
    EXPECT_EQ(s.address, 0x08000000u + 15u * 0x20000u);
}

TEST_F(flash_test, erase_sector_records_index)
{
    EXPECT_EQ(hephaestus::hal::flash_erase_sector(15), ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_flash_erase_sector_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_flash_erase_sector_calls[0], 15u);
}

TEST_F(flash_test, erase_range_covers_overlapping_sectors)
{
    // Sector 15: 0x081E0000 .. 0x081FFFFF
    EXPECT_EQ(hephaestus::hal::flash_erase_range(0x081E0100u, 64u), ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_flash_erase_sector_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_flash_erase_sector_calls[0], 15u);
}

TEST_F(flash_test, program_records_address_and_bytes)
{
    const std::uint8_t payload[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    EXPECT_EQ(hephaestus::hal::flash_program(0x081E0000u, payload, 4),
              ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_flash_program_addresses.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_flash_program_addresses[0], 0x081E0000u);
    ASSERT_EQ(hephaestus::test::g_flash_program_bytes.size(), 4u);
    EXPECT_EQ(hephaestus::test::g_flash_program_bytes[0], 0xDEu);
    EXPECT_EQ(hephaestus::test::g_flash_program_bytes[3], 0xEFu);
}

TEST_F(flash_test, program_rejects_null_or_zero)
{
    const std::uint8_t b = 0;
    EXPECT_EQ(hephaestus::hal::flash_program(0x081E0000u, nullptr, 4),
              ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(hephaestus::hal::flash_program(0x081E0000u, &b, 0),
              ::hephaestus::hal::error::k_invalid);
}

TEST_F(flash_test, get_boot_bank_returns_mock_value)
{
    hephaestus::test::g_flash_boot_bank = 2;
    std::uint32_t bank = 0;
    EXPECT_EQ(hephaestus::hal::flash_get_boot_bank(&bank), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(bank, 2u);
}

TEST_F(flash_test, get_boot_bank_rejects_null)
{
    EXPECT_EQ(hephaestus::hal::flash_get_boot_bank(nullptr), ::hephaestus::hal::error::k_invalid);
}

TEST_F(flash_test, set_program_bank_records_valid_banks)
{
    EXPECT_EQ(hephaestus::hal::flash_set_program_bank(1), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::flash_set_program_bank(2), ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_flash_set_program_bank_calls.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_flash_set_program_bank_calls[0], 1u);
    EXPECT_EQ(hephaestus::test::g_flash_set_program_bank_calls[1], 2u);
}

TEST_F(flash_test, set_program_bank_rejects_invalid)
{
    EXPECT_EQ(hephaestus::hal::flash_set_program_bank(0), ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(hephaestus::hal::flash_set_program_bank(3), ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_flash_set_program_bank_calls.empty());
}
