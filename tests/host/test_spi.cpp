// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/spi.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class spi_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ---- Init ----

// ── cases ────────────────────────────────────────────────────
TEST_F(spi_test, init_records_id_and_mode)
{
    hephaestus::hal::spi_config config{};
    config.id = hephaestus::hal::spi_id::spi1;
    config.mode = hephaestus::hal::spi_mode::mode0;

    hephaestus::hal::spi_init(config);

    ASSERT_EQ(hephaestus::test::g_spi_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::spi_id::spi1));
    EXPECT_EQ(hephaestus::test::g_spi_init_calls[0].mode,
              static_cast<std::uint8_t>(hephaestus::hal::spi_mode::mode0));
}

TEST_F(spi_test, init_records_prescaler_and_data_size)
{
    hephaestus::hal::spi_config config{};
    config.id = hephaestus::hal::spi_id::spi2;
    config.prescaler = hephaestus::hal::spi_baud_prescaler::div64;
    config.data_size = hephaestus::hal::spi_data_size::bits16;

    hephaestus::hal::spi_init(config);

    ASSERT_EQ(hephaestus::test::g_spi_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_init_calls[0].prescaler,
              static_cast<std::uint8_t>(hephaestus::hal::spi_baud_prescaler::div64));
    EXPECT_EQ(hephaestus::test::g_spi_init_calls[0].data_size,
              static_cast<std::uint8_t>(hephaestus::hal::spi_data_size::bits16));
}

TEST_F(spi_test, init_records_bit_order_and_master)
{
    hephaestus::hal::spi_config config{};
    config.id = hephaestus::hal::spi_id::spi3;
    config.bit_order = hephaestus::hal::spi_bit_order::lsb_first;
    config.master = false;
    config.software_nss = false;

    hephaestus::hal::spi_init(config);

    ASSERT_EQ(hephaestus::test::g_spi_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_init_calls[0].bit_order,
              static_cast<std::uint8_t>(hephaestus::hal::spi_bit_order::lsb_first));
    EXPECT_FALSE(hephaestus::test::g_spi_init_calls[0].master);
    EXPECT_FALSE(hephaestus::test::g_spi_init_calls[0].software_nss);
}

TEST_F(spi_test, init_mode3_records_cpol_cpha)
{
    hephaestus::hal::spi_config config{};
    config.id = hephaestus::hal::spi_id::spi1;
    config.mode = hephaestus::hal::spi_mode::mode3;

    hephaestus::hal::spi_init(config);

    ASSERT_EQ(hephaestus::test::g_spi_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_init_calls[0].mode,
              static_cast<std::uint8_t>(hephaestus::hal::spi_mode::mode3));
}

// ---- Polled Transfer ----

TEST_F(spi_test, transfer_records_call_with_tx_and_rx)
{
    std::uint8_t tx[] = {0xAA, 0xBB};
    std::uint8_t rx[2] = {};

    hephaestus::test::g_spi_rx_data = {0x11, 0x22};

    hephaestus::hal::spi_transfer(hephaestus::hal::spi_id::spi1, tx, rx, 2);

    ASSERT_EQ(hephaestus::test::g_spi_transfer_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_transfer_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::spi_id::spi1));
    EXPECT_EQ(hephaestus::test::g_spi_transfer_calls[0].length, 2u);
    EXPECT_TRUE(hephaestus::test::g_spi_transfer_calls[0].has_tx_data);
    EXPECT_TRUE(hephaestus::test::g_spi_transfer_calls[0].has_rx_data);
}

TEST_F(spi_test, transfer_fills_rx_from_injectable_buffer)
{
    std::uint8_t tx[] = {0x00, 0x00, 0x00};
    std::uint8_t rx[3] = {};

    hephaestus::test::g_spi_rx_data = {0xDE, 0xAD, 0xBE};

    hephaestus::hal::spi_transfer(hephaestus::hal::spi_id::spi1, tx, rx, 3);

    EXPECT_EQ(rx[0], 0xDE);
    EXPECT_EQ(rx[1], 0xAD);
    EXPECT_EQ(rx[2], 0xBE);
}

TEST_F(spi_test, transfer_with_null_tx)
{
    std::uint8_t rx[2] = {};
    hephaestus::test::g_spi_rx_data = {0x42, 0x43};

    hephaestus::hal::spi_transfer(hephaestus::hal::spi_id::spi1, nullptr, rx, 2);

    ASSERT_EQ(hephaestus::test::g_spi_transfer_calls.size(), 1u);
    EXPECT_FALSE(hephaestus::test::g_spi_transfer_calls[0].has_tx_data);
    EXPECT_EQ(rx[0], 0x42);
    EXPECT_EQ(rx[1], 0x43);
}

TEST_F(spi_test, transfer_with_null_rx)
{
    std::uint8_t tx[] = {0x01, 0x02};

    hephaestus::hal::spi_transfer(hephaestus::hal::spi_id::spi2, tx, nullptr, 2);

    ASSERT_EQ(hephaestus::test::g_spi_transfer_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_spi_transfer_calls[0].has_tx_data);
    EXPECT_FALSE(hephaestus::test::g_spi_transfer_calls[0].has_rx_data);
}

// ---- TransferByte ----

TEST_F(spi_test, transfer_byte_returns_rx_data)
{
    hephaestus::test::g_spi_rx_data = {0x55};

    std::uint8_t rx = hephaestus::hal::spi_transfer_byte(hephaestus::hal::spi_id::spi1, 0xAA);

    EXPECT_EQ(rx, 0x55);
    ASSERT_EQ(hephaestus::test::g_spi_transfer_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_transfer_calls[0].length, 1u);
}

TEST_F(spi_test, transfer_byte_returns_zero_when_no_rx_data)
{
    std::uint8_t rx = hephaestus::hal::spi_transfer_byte(hephaestus::hal::spi_id::spi1, 0xFF);
    EXPECT_EQ(rx, 0u);
}

// ---- Async Transfer ----

TEST_F(spi_test, async_transfer_records_call)
{
    std::uint8_t tx[] = {0x01};
    std::uint8_t rx[1] = {};

    auto dummy_cb = [](void*) {};

    hephaestus::hal::spi_transfer_async(hephaestus::hal::spi_id::spi1, tx, rx, 1, dummy_cb,
                                        nullptr);

    EXPECT_EQ(hephaestus::test::g_spi_async_count, 1u);
    ASSERT_EQ(hephaestus::test::g_spi_transfer_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_transfer_calls[0].length, 1u);
}

TEST_F(spi_test, async_transfer_invokes_callback)
{
    bool called = false;
    auto cb = [](void* arg) { *static_cast<bool*>(arg) = true; };

    std::uint8_t tx[] = {0x00};
    hephaestus::hal::spi_transfer_async(hephaestus::hal::spi_id::spi1, tx, nullptr, 1, cb, &called);

    EXPECT_TRUE(called);
}

static void dummy_spi_cb(void*) {}

TEST_F(spi_test, async_transfer_stores_callback_and_arg)
{
    int ctx = 0;

    hephaestus::hal::spi_transfer_async(hephaestus::hal::spi_id::spi1, nullptr, nullptr, 1,
                                        dummy_spi_cb, &ctx);

    EXPECT_EQ(hephaestus::test::g_spi_async_callback, reinterpret_cast<void*>(dummy_spi_cb));
    EXPECT_EQ(hephaestus::test::g_spi_async_arg, &ctx);
}

TEST_F(spi_test, async_transfer_zero_length_does_nothing)
{
    bool called = false;
    auto cb = [](void* arg) { *static_cast<bool*>(arg) = true; };

    std::uint8_t tx[] = {0x01};
    std::uint8_t rx[1] = {};
    hephaestus::hal::spi_transfer_async(hephaestus::hal::spi_id::spi1, tx, rx, 0, cb, &called);

    EXPECT_FALSE(called);
    EXPECT_EQ(hephaestus::test::g_spi_async_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_spi_transfer_calls.empty());
}

TEST_F(spi_test, async_transfer_invalid_id_invokes_callback)
{
    // Invalid ID must still invoke the callback so callers waiting on
    // completion (e.g. via semaphore) do not deadlock.
    bool called = false;
    auto cb = [](void* arg) { *static_cast<bool*>(arg) = true; };

    std::uint8_t tx[] = {0x01};
    std::uint8_t rx[1] = {};
    hephaestus::hal::spi_transfer_async(static_cast<hephaestus::hal::spi_id>(99), tx, rx, 1, cb,
                                        &called);

    EXPECT_TRUE(called);
    EXPECT_EQ(hephaestus::test::g_spi_async_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_spi_transfer_calls.empty());
}

TEST_F(spi_test, transfer_request_status_mapping_uses_global_codes)
{
    EXPECT_EQ(hephaestus::hal::spi_transfer_request_to_status(true),
              ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::spi_transfer_request_to_status(false),
              ::hephaestus::hal::error::k_invalid);
}

// ---- DMA Transfer ----

TEST_F(spi_test, dma_transfer_records_call)
{
    std::uint8_t tx[] = {0x10, 0x20, 0x30, 0x40};
    std::uint8_t rx[4] = {};
    hephaestus::test::g_spi_rx_data = {0xA1, 0xA2, 0xA3, 0xA4};
    hephaestus::test::g_spi_dma_status = ::hephaestus::hal::error::k_ok;

    std::int32_t st =
        hephaestus::hal::spi_transfer_dma(hephaestus::hal::spi_id::spi1, tx, rx, 4, 12345);

    EXPECT_EQ(st, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_spi_dma_transfer_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_dma_transfer_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::spi_id::spi1));
    EXPECT_EQ(hephaestus::test::g_spi_dma_transfer_calls[0].length, 4u);
    EXPECT_TRUE(hephaestus::test::g_spi_dma_transfer_calls[0].has_tx_data);
    EXPECT_TRUE(hephaestus::test::g_spi_dma_transfer_calls[0].has_rx_data);
    EXPECT_EQ(hephaestus::test::g_spi_dma_transfer_calls[0].timeout_loops, 12345u);
    EXPECT_EQ(rx[0], 0xA1);
    EXPECT_EQ(rx[3], 0xA4);
}

TEST_F(spi_test, dma_transfer_zero_length_returns_invalid)
{
    std::uint8_t tx[] = {0x10};
    std::uint8_t rx[1] = {};

    std::int32_t st =
        hephaestus::hal::spi_transfer_dma(hephaestus::hal::spi_id::spi1, tx, rx, 0, 123);

    EXPECT_EQ(st, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_spi_dma_transfer_calls.empty());
}

TEST_F(spi_test, dma_transfer_zero_timeout_returns_invalid)
{
    std::uint8_t tx[] = {0x10};
    std::uint8_t rx[1] = {};

    std::int32_t st =
        hephaestus::hal::spi_transfer_dma(hephaestus::hal::spi_id::spi1, tx, rx, 1, 0);

    EXPECT_EQ(st, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_spi_dma_transfer_calls.empty());
}

TEST_F(spi_test, dma_transfer_invalid_id_returns_invalid)
{
    std::uint8_t tx[] = {0x10};
    std::uint8_t rx[1] = {};

    std::int32_t st =
        hephaestus::hal::spi_transfer_dma(static_cast<hephaestus::hal::spi_id>(99), tx, rx, 1, 64);

    EXPECT_EQ(st, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_spi_dma_transfer_calls.empty());
}

// ---- Slave RX Interrupt ----

static void dummy_slave_rx_cb(void*, std::uint8_t) {}

TEST_F(spi_test, slave_rx_interrupt_enable_records_call)
{
    int ctx = 42;

    hephaestus::hal::spi_slave_rx_interrupt_enable(hephaestus::hal::spi_id::spi2, dummy_slave_rx_cb,
                                                   &ctx);

    ASSERT_EQ(hephaestus::test::g_spi_slave_rx_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_enable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::spi_id::spi2));
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_callback,
              reinterpret_cast<void*>(dummy_slave_rx_cb));
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_arg, &ctx);
    EXPECT_TRUE(hephaestus::test::g_spi_slave_rx_active);
}

TEST_F(spi_test, slave_rx_interrupt_disable_records_call)
{
    hephaestus::hal::spi_slave_rx_interrupt_enable(hephaestus::hal::spi_id::spi1, dummy_slave_rx_cb,
                                                   nullptr);

    hephaestus::hal::spi_slave_rx_interrupt_disable(hephaestus::hal::spi_id::spi1);

    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_disable_count, 1u);
    EXPECT_FALSE(hephaestus::test::g_spi_slave_rx_active);
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_callback, nullptr);
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_arg, nullptr);
}

TEST_F(spi_test, slave_set_tx_byte_records_call)
{
    hephaestus::hal::spi_slave_set_tx_byte(hephaestus::hal::spi_id::spi2, 0xA5);

    ASSERT_EQ(hephaestus::test::g_spi_slave_set_tx_bytes.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_spi_slave_set_tx_bytes[0], 0xA5);
}

TEST_F(spi_test, slave_rx_enable_then_disable_clears_state)
{
    hephaestus::hal::spi_slave_rx_interrupt_enable(hephaestus::hal::spi_id::spi1, dummy_slave_rx_cb,
                                                   nullptr);
    EXPECT_TRUE(hephaestus::test::g_spi_slave_rx_active);

    hephaestus::hal::spi_slave_rx_interrupt_disable(hephaestus::hal::spi_id::spi1);
    EXPECT_FALSE(hephaestus::test::g_spi_slave_rx_active);
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_callback, nullptr);
}

TEST_F(spi_test, slave_rx_callback_invoked_with_byte)
{
    std::uint8_t received = 0;
    auto cb = [](void* arg, std::uint8_t rx_byte) { *static_cast<std::uint8_t*>(arg) = rx_byte; };

    hephaestus::hal::spi_slave_rx_interrupt_enable(hephaestus::hal::spi_id::spi1, cb, &received);

    // Simulate ISR invoking the callback
    hephaestus::hal::spi_slave_rx_callback_fn fn =
        reinterpret_cast<hephaestus::hal::spi_slave_rx_callback_fn>(
            hephaestus::test::g_spi_slave_rx_callback);
    fn(hephaestus::test::g_spi_slave_rx_arg, 0x42);

    EXPECT_EQ(received, 0x42);
}

TEST_F(spi_test, slave_set_tx_byte_records_multiple_calls)
{
    hephaestus::hal::spi_slave_set_tx_byte(hephaestus::hal::spi_id::spi1, 0x11);
    hephaestus::hal::spi_slave_set_tx_byte(hephaestus::hal::spi_id::spi1, 0x22);
    hephaestus::hal::spi_slave_set_tx_byte(hephaestus::hal::spi_id::spi1, 0x33);

    ASSERT_EQ(hephaestus::test::g_spi_slave_set_tx_bytes.size(), 3u);
    EXPECT_EQ(hephaestus::test::g_spi_slave_set_tx_bytes[0], 0x11);
    EXPECT_EQ(hephaestus::test::g_spi_slave_set_tx_bytes[1], 0x22);
    EXPECT_EQ(hephaestus::test::g_spi_slave_set_tx_bytes[2], 0x33);
}

TEST_F(spi_test, slave_invalid_id_does_nothing)
{
    hephaestus::hal::spi_slave_rx_interrupt_enable(static_cast<hephaestus::hal::spi_id>(99),
                                                   dummy_slave_rx_cb, nullptr);
    hephaestus::hal::spi_slave_rx_interrupt_disable(static_cast<hephaestus::hal::spi_id>(99));
    hephaestus::hal::spi_slave_set_tx_byte(static_cast<hephaestus::hal::spi_id>(99), 0x55);

    EXPECT_TRUE(hephaestus::test::g_spi_slave_rx_enable_calls.empty());
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_disable_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_spi_slave_set_tx_bytes.empty());
}

TEST_F(spi_test, init_records_software_nss_for_slave)
{
    hephaestus::hal::spi_config config{};
    config.id = hephaestus::hal::spi_id::spi2;
    config.master = false;
    config.software_nss = true;

    hephaestus::hal::spi_init(config);

    ASSERT_EQ(hephaestus::test::g_spi_init_calls.size(), 1u);
    EXPECT_FALSE(hephaestus::test::g_spi_init_calls[0].master);
    EXPECT_TRUE(hephaestus::test::g_spi_init_calls[0].software_nss);
}

TEST_F(spi_test, init_records_master_software_nss)
{
    hephaestus::hal::spi_config config{};
    config.id = hephaestus::hal::spi_id::spi1;
    config.master = true;
    config.software_nss = true;

    hephaestus::hal::spi_init(config);

    ASSERT_EQ(hephaestus::test::g_spi_init_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_spi_init_calls[0].master);
    EXPECT_TRUE(hephaestus::test::g_spi_init_calls[0].software_nss);
}

// ---- Mock state reset ----

TEST_F(spi_test, mock_state_resets_cleanly)
{
    hephaestus::hal::spi_config config{};
    config.id = hephaestus::hal::spi_id::spi1;
    hephaestus::hal::spi_init(config);
    hephaestus::test::g_spi_rx_data = {0x01};
    hephaestus::test::g_spi_async_count = 5;
    hephaestus::hal::spi_slave_rx_interrupt_enable(hephaestus::hal::spi_id::spi1, dummy_slave_rx_cb,
                                                   nullptr);
    hephaestus::hal::spi_slave_set_tx_byte(hephaestus::hal::spi_id::spi1, 0xFF);

    hephaestus::test::reset_mock_state();

    EXPECT_TRUE(hephaestus::test::g_spi_init_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_spi_transfer_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_spi_rx_data.empty());
    EXPECT_EQ(hephaestus::test::g_spi_rx_read_pos, 0u);
    EXPECT_EQ(hephaestus::test::g_spi_async_count, 0u);
    EXPECT_EQ(hephaestus::test::g_spi_async_callback, nullptr);
    EXPECT_TRUE(hephaestus::test::g_spi_slave_rx_enable_calls.empty());
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_disable_count, 0u);
    EXPECT_EQ(hephaestus::test::g_spi_slave_rx_callback, nullptr);
    EXPECT_FALSE(hephaestus::test::g_spi_slave_rx_active);
    EXPECT_TRUE(hephaestus::test::g_spi_slave_set_tx_bytes.empty());
}
