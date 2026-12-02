// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/rcc.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class rcc_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ---- SPI clock ----

// ── cases ────────────────────────────────────────────────────
TEST_F(rcc_test, enable_spi_clock_records_call)
{
    hephaestus::hal::rcc_enable_spi_clock(hephaestus::hal::spi_id::spi1);

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "spi");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::spi_id::spi1));
}

TEST_F(rcc_test, disable_spi_clock_records_call)
{
    hephaestus::hal::rcc_disable_spi_clock(hephaestus::hal::spi_id::spi2);

    ASSERT_EQ(hephaestus::test::g_rcc_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].peripheral, "spi");
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::spi_id::spi2));
}

// ---- I2C clock ----

TEST_F(rcc_test, enable_i2c_clock_records_call)
{
    hephaestus::hal::rcc_enable_i2c_clock(hephaestus::hal::i2c_id::i2c1);

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "i2c");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_id::i2c1));
}

TEST_F(rcc_test, disable_i2c_clock_records_call)
{
    hephaestus::hal::rcc_disable_i2c_clock(hephaestus::hal::i2c_id::i2c3);

    ASSERT_EQ(hephaestus::test::g_rcc_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].peripheral, "i2c");
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_id::i2c3));
}

// ---- DMA clock ----

TEST_F(rcc_test, enable_dma_clock_records_call)
{
    hephaestus::hal::rcc_enable_dma_clock(hephaestus::hal::dma_controller::dma1);

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "dma");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::dma_controller::dma1));
}

TEST_F(rcc_test, disable_dma_clock_records_call)
{
    hephaestus::hal::rcc_disable_dma_clock(hephaestus::hal::dma_controller::dma2);

    ASSERT_EQ(hephaestus::test::g_rcc_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].peripheral, "dma");
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::dma_controller::dma2));
}

// ---- ADC clock ----

TEST_F(rcc_test, enable_adc_clock_records_call)
{
    hephaestus::hal::rcc_enable_adc_clock(hephaestus::hal::adc_id::adc1);

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "adc");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::adc_id::adc1));
}

TEST_F(rcc_test, disable_adc_clock_records_call)
{
    hephaestus::hal::rcc_disable_adc_clock(hephaestus::hal::adc_id::adc3);

    ASSERT_EQ(hephaestus::test::g_rcc_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].peripheral, "adc");
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::adc_id::adc3));
}

// ---- USB clock ----

TEST_F(rcc_test, enable_usb_fs_clock_records_call)
{
    hephaestus::hal::rcc_enable_usb_fs_clock();

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "usbfs");
}

TEST_F(rcc_test, disable_usb_fs_clock_records_call)
{
    hephaestus::hal::rcc_disable_usb_fs_clock();

    ASSERT_EQ(hephaestus::test::g_rcc_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].peripheral, "usbfs");
}

// ---- Multiple calls ----

TEST_F(rcc_test, multiple_enables_record_in_order)
{
    hephaestus::hal::rcc_enable_spi_clock(hephaestus::hal::spi_id::spi1);
    hephaestus::hal::rcc_enable_i2c_clock(hephaestus::hal::i2c_id::i2c2);
    hephaestus::hal::rcc_enable_dma_clock(hephaestus::hal::dma_controller::dma1);
    hephaestus::hal::rcc_enable_adc_clock(hephaestus::hal::adc_id::adc2);
    hephaestus::hal::rcc_enable_usb_fs_clock();

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 5u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "spi");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[1].peripheral, "i2c");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[2].peripheral, "dma");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[3].peripheral, "adc");
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[4].peripheral, "usbfs");
}

TEST_F(rcc_test, mock_state_resets_cleanly)
{
    hephaestus::hal::rcc_enable_spi_clock(hephaestus::hal::spi_id::spi1);
    hephaestus::hal::rcc_disable_i2c_clock(hephaestus::hal::i2c_id::i2c1);
    hephaestus::hal::rcc_reset_peripheral(0x20, 17);

    hephaestus::test::reset_mock_state();

    EXPECT_TRUE(hephaestus::test::g_rcc_enable_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_rcc_disable_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_rcc_reset_calls.empty());
}

TEST_F(rcc_test, reset_peripheral_records_dedicated_reset_call)
{
    hephaestus::hal::rcc_reset_peripheral(0x24, 14);

    ASSERT_EQ(hephaestus::test::g_rcc_reset_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_reset_calls[0].rstr_offset, 0x24u);
    EXPECT_EQ(hephaestus::test::g_rcc_reset_calls[0].bit_pos, 14u);
    EXPECT_TRUE(hephaestus::test::g_rcc_enable_calls.empty());
}
