// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/adc.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class adc_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(adc_test, init_records_id_and_configuration)
{
    hephaestus::hal::adc_config config{};
    config.id = hephaestus::hal::adc_id::adc1;
    config.resolution = hephaestus::hal::adc_resolution::bits10;
    config.align = hephaestus::hal::adc_align::left;
    config.sample_time = hephaestus::hal::adc_sample_time::cycles144;

    hephaestus::hal::adc_init(config);

    ASSERT_EQ(hephaestus::test::g_adc_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_adc_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::adc_id::adc1));
    EXPECT_EQ(hephaestus::test::g_adc_init_calls[0].resolution,
              static_cast<std::uint8_t>(hephaestus::hal::adc_resolution::bits10));
    EXPECT_EQ(hephaestus::test::g_adc_init_calls[0].align,
              static_cast<std::uint8_t>(hephaestus::hal::adc_align::left));
    EXPECT_EQ(hephaestus::test::g_adc_init_calls[0].sample_time,
              static_cast<std::uint8_t>(hephaestus::hal::adc_sample_time::cycles144));
}

TEST_F(adc_test, init_invalid_id_ignored)
{
    hephaestus::hal::adc_config config{};
    config.id = static_cast<hephaestus::hal::adc_id>(99);

    hephaestus::hal::adc_init(config);

    EXPECT_TRUE(hephaestus::test::g_adc_init_calls.empty());
}

TEST_F(adc_test, read_records_channel_and_timeout)
{
    hephaestus::test::g_adc_read_value = 2710;
    hephaestus::test::g_adc_read_status = ::hephaestus::hal::error::k_ok;
    std::uint16_t value = 0;

    std::int32_t status =
        hephaestus::hal::adc_read(hephaestus::hal::adc_id::adc2, 6, &value, 10000);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(value, 2710u);
    ASSERT_EQ(hephaestus::test::g_adc_read_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_adc_read_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::adc_id::adc2));
    EXPECT_EQ(hephaestus::test::g_adc_read_calls[0].channel, 6u);
    EXPECT_EQ(hephaestus::test::g_adc_read_calls[0].timeout_loops, 10000u);
}

TEST_F(adc_test, read_invalid_id_returns_invalid)
{
    std::uint16_t value = 0;

    std::int32_t status =
        hephaestus::hal::adc_read(static_cast<hephaestus::hal::adc_id>(99), 0, &value, 10);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_adc_read_calls.empty());
}

TEST_F(adc_test, read_null_output_returns_invalid)
{
    std::int32_t status = hephaestus::hal::adc_read(hephaestus::hal::adc_id::adc1, 0, nullptr, 10);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_adc_read_calls.empty());
}

TEST_F(adc_test, read_out_of_range_channel_returns_invalid)
{
    std::uint16_t value = 0;

    std::int32_t status = hephaestus::hal::adc_read(hephaestus::hal::adc_id::adc1, 19, &value, 10);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_adc_read_calls.empty());
}

TEST_F(adc_test, read_zero_timeout_returns_invalid)
{
    std::uint16_t value = 0;

    std::int32_t status = hephaestus::hal::adc_read(hephaestus::hal::adc_id::adc1, 3, &value, 0);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_adc_read_calls.empty());
}

TEST_F(adc_test, read_returns_injected_timeout_status)
{
    hephaestus::test::g_adc_read_status = ::hephaestus::hal::error::k_timed_out;
    hephaestus::test::g_adc_read_value = 0;
    std::uint16_t value = 123;

    std::int32_t status =
        hephaestus::hal::adc_read(hephaestus::hal::adc_id::adc3, 16, &value, 2000);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(value, 0u);
}

TEST_F(adc_test, request_status_mapping_uses_global_codes)
{
    EXPECT_EQ(hephaestus::hal::adc_request_to_status(true), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::adc_request_to_status(false), ::hephaestus::hal::error::k_invalid);
}

TEST_F(adc_test, dma_init_records_trigger_and_channel)
{
    hephaestus::hal::adc_dma_config config{};
    config.id = hephaestus::hal::adc_id::adc1;
    config.channel = 17;
    config.trigger = hephaestus::hal::adc_ext_trigger::tim3_trgo;
    config.edge = hephaestus::hal::adc_trigger_edge::rising;

    hephaestus::hal::adc_dma_init(config);

    ASSERT_EQ(hephaestus::test::g_adc_dma_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_adc_dma_init_calls[0].channel, 17u);
    EXPECT_EQ(hephaestus::test::g_adc_dma_init_calls[0].trigger,
              static_cast<std::uint8_t>(hephaestus::hal::adc_ext_trigger::tim3_trgo));
}

TEST_F(adc_test, dma_start_stop_and_data_register)
{
    hephaestus::hal::adc_dma_start(hephaestus::hal::adc_id::adc1);
    hephaestus::hal::adc_dma_stop(hephaestus::hal::adc_id::adc1);
    EXPECT_EQ(hephaestus::test::g_adc_dma_start_count, 1u);
    EXPECT_EQ(hephaestus::test::g_adc_dma_stop_count, 1u);
    EXPECT_EQ(hephaestus::hal::adc_data_register(hephaestus::hal::adc_id::adc1), 0x4001204Cu);
}
