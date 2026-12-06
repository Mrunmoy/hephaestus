// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb_host.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class usb_host_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(usb_host_test, init_records_success)
{
    EXPECT_EQ(hephaestus::hal::usb_host_init(), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::test::g_usb_host_init_count, 1u);
    EXPECT_TRUE(hephaestus::test::g_usb_host_initialized);
}

TEST_F(usb_host_test, init_propagates_error)
{
    hephaestus::test::g_usb_host_init_status = ::hephaestus::hal::error::k_timed_out;
    EXPECT_EQ(hephaestus::hal::usb_host_init(), ::hephaestus::hal::error::k_timed_out);
    EXPECT_FALSE(hephaestus::test::g_usb_host_initialized);
}

TEST_F(usb_host_test, wait_rejects_without_init)
{
    EXPECT_EQ(hephaestus::hal::usb_host_wait_device(1000), ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_host_test, wait_records_timeout_and_marks_present)
{
    ASSERT_EQ(hephaestus::hal::usb_host_init(), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::usb_host_wait_device(2500), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::test::g_usb_host_wait_timeout_ms, 2500u);
    EXPECT_TRUE(hephaestus::hal::usb_host_device_present());
}

TEST_F(usb_host_test, enumerate_rejects_null_info)
{
    ASSERT_EQ(hephaestus::hal::usb_host_init(), ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::hal::usb_host_wait_device(100), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::usb_host_enumerate_msc(nullptr),
              ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_host_test, enumerate_fills_msc_endpoints)
{
    ASSERT_EQ(hephaestus::hal::usb_host_init(), ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::hal::usb_host_wait_device(100), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::usb_host_msc_info info{};
    ASSERT_EQ(hephaestus::hal::usb_host_enumerate_msc(&info), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(info.address, 1u);
    EXPECT_EQ(info.bulk_out_ep, 1u);
    EXPECT_EQ(info.bulk_in_ep, 2u);
    EXPECT_EQ(info.bulk_out_max_packet, 64u);
}

TEST_F(usb_host_test, stop_clears_initialized)
{
    ASSERT_EQ(hephaestus::hal::usb_host_init(), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::usb_host_stop();
    EXPECT_EQ(hephaestus::test::g_usb_host_stop_count, 1u);
    EXPECT_FALSE(hephaestus::test::g_usb_host_initialized);
}
