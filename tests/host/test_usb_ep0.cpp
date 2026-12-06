// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "hephaestus/hal/usb_ep0.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class usb_ep0_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
        ASSERT_EQ(hephaestus::hal::usb_ep0_init(), ::hephaestus::hal::error::k_ok);
    }
};

// --- GET_DESCRIPTOR tests ---

// ── cases ────────────────────────────────────────────────────
TEST_F(usb_ep0_test, get_descriptor_device_returns_correct18_bytes)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_device << 8);
    setup.w_length = 64;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length,
              hephaestus::hal::usb::k_device_descriptor_len);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data.size(), 18u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 0x12); // bLength
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[1], 0x01); // bDescriptorType
}

TEST_F(usb_ep0_test, get_descriptor_config_returns_full_chain)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_config << 8);
    setup.w_length = 255;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length,
              hephaestus::hal::usb::k_config_descriptor_len);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data.size(), 32u);
}

TEST_F(usb_ep0_test, get_descriptor_string_manufacturer)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_string << 8) | 0x01;
    setup.w_index = hephaestus::hal::usb::k_lang_id_english_us;
    setup.w_length = 255;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    // "ms-os" = 5 chars * 2 bytes + 2 header = 12 bytes
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length, 12u);
    // Check UTF-16LE 'm'
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[2], 'm');
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[3], 0x00);
}

TEST_F(usb_ep0_test, get_descriptor_string_product)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_string << 8) | 0x02;
    setup.w_index = hephaestus::hal::usb::k_lang_id_english_us;
    setup.w_length = 255;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    // "Channel Ctrl+IPC" = 16 chars * 2 + 2 = 34 bytes
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length, 34u);
}

TEST_F(usb_ep0_test, get_descriptor_string_serial)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_string << 8) | 0x03;
    setup.w_index = hephaestus::hal::usb::k_lang_id_english_us;
    setup.w_length = 255;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length, 14u);
}

TEST_F(usb_ep0_test, get_descriptor_truncated_to_w_length)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_device << 8);
    setup.w_length = 10; // Shorter than 18-byte descriptor

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length, 10u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data.size(), 10u);
}

TEST_F(usb_ep0_test, get_descriptor_unknown_type_stalls)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (0xFF << 8); // Unknown descriptor type
    setup.w_length = 64;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
    EXPECT_EQ(hephaestus::test::g_usb_ep0_stall_count, 1u);
}

TEST_F(usb_ep0_test, get_descriptor_string_out_of_range_stalls)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value =
        (hephaestus::hal::usb::k_desc_type_string << 8) | 0x10; // Index 16, out of range
    setup.w_index = hephaestus::hal::usb::k_lang_id_english_us;
    setup.w_length = 64;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
}

TEST_F(usb_ep0_test, get_descriptor_string_zero_ignores_language)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_string << 8);
    setup.w_index = 0;
    setup.w_length = 255;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length,
              sizeof(hephaestus::hal::usb::k_string_desc_lang_id));
}

TEST_F(usb_ep0_test, get_descriptor_string_rejects_unsupported_language)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_string << 8) | 0x01;
    setup.w_index = 0x0407;
    setup.w_length = 255;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
    EXPECT_TRUE(hephaestus::test::g_usb_ep0_send_calls.empty());
}

// --- SET_ADDRESS tests ---

TEST_F(usb_ep0_test, set_address_arms_status_zlp_before_applying_address)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_address;
    setup.w_value = 5;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_ops.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_ops[0], hephaestus::test::ep0_op::send_zlp);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_ops[1], hephaestus::test::ep0_op::apply_address);
    EXPECT_GE(hephaestus::test::g_usb_ep0_zlp_count, 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 5u);
}

TEST_F(usb_ep0_test, set_address_flow_arms_zlp_then_applies_address)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_address;
    setup.w_value = 42;
    setup.w_length = 0;

    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 0u);

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_ops.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_ops[0], hephaestus::test::ep0_op::send_zlp);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_ops[1], hephaestus::test::ep0_op::apply_address);
    EXPECT_GE(hephaestus::test::g_usb_ep0_zlp_count, 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 42u);

    result = hephaestus::hal::usb_ep0_poll_in_complete();
    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 42u);

    hephaestus::test::g_usb_ep0_zlp_count = 0;
    hephaestus::test::g_usb_ep0_applied_address = 0;
    hephaestus::test::g_usb_ep0_ops.clear();
    setup.w_value = 7;
    result = hephaestus::hal::usb_ep0_handle_setup(setup);
    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_ops.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_ops[0], hephaestus::test::ep0_op::send_zlp);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_ops[1], hephaestus::test::ep0_op::apply_address);
    EXPECT_GE(hephaestus::test::g_usb_ep0_zlp_count, 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 7u);
}

TEST_F(usb_ep0_test, set_address_accepts_max_address)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_address;
    setup.w_value = 0x7F;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);
    EXPECT_EQ(hephaestus::hal::usb_ep0_poll_in_complete(), ::hephaestus::hal::error::k_ok);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 0x7F);
}

TEST_F(usb_ep0_test, set_address_rejects_out_of_range_address)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_address;
    setup.w_value = 0x80;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 0u);
}

TEST_F(usb_ep0_test, set_address_rejects_data_stage)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_address;
    setup.w_value = 5;
    setup.w_length = 1;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
    EXPECT_EQ(hephaestus::test::g_usb_ep0_applied_address, 0u);
}

// --- SET_CONFIGURATION tests ---

TEST_F(usb_ep0_test, set_configuration_activates_ep1)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_configuration;
    setup.w_value = 1;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    EXPECT_GE(hephaestus::test::g_usb_ep0_zlp_count, 1u);
    // EP1 bulk init should have been called
    ASSERT_EQ(hephaestus::test::g_usb_bulk_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_init_calls[0].ep_num, 1u);
}

TEST_F(usb_ep0_test, set_configuration_zero_deconfigures)
{
    // First configure
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_configuration;
    setup.w_value = 1;
    setup.w_length = 0;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(setup), ::hephaestus::hal::error::k_ok);

    // Now deconfigure
    setup.w_value = 0;
    hephaestus::test::g_usb_bulk_init_calls.clear();
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(setup), ::hephaestus::hal::error::k_ok);

    EXPECT_EQ(hephaestus::hal::usb_ep0_get_configuration(), 0u);
    EXPECT_TRUE(hephaestus::test::g_usb_bulk_init_calls.empty());
    ASSERT_EQ(hephaestus::test::g_usb_bulk_deinit_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_deinit_calls[0].ep_num, 1u);
}

TEST_F(usb_ep0_test, set_configuration_invalid_value_stalls)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_configuration;
    setup.w_value = 2; // Only 0 and 1 valid
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
}

TEST_F(usb_ep0_test, set_configuration_rejects_wrong_direction)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_set_configuration;
    setup.w_value = 1;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
    EXPECT_TRUE(hephaestus::test::g_usb_bulk_init_calls.empty());
}

// --- GET_CONFIGURATION tests ---

TEST_F(usb_ep0_test, get_configuration_returns_zero_before_set_config)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_configuration;
    setup.w_length = 1;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 0u);
}

TEST_F(usb_ep0_test, get_configuration_returns_one_after_set_config)
{
    // SET_CONFIGURATION(1)
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);

    hephaestus::test::g_usb_ep0_send_calls.clear();

    // GET_CONFIGURATION
    hephaestus::hal::setup_packet get_conf{};
    get_conf.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    get_conf.b_request = hephaestus::hal::usb::k_req_get_configuration;
    get_conf.w_length = 1;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(get_conf);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 1u);
}

TEST_F(usb_ep0_test, get_configuration_rejects_wrong_length)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_configuration;
    setup.w_length = 2;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
    EXPECT_TRUE(hephaestus::test::g_usb_ep0_send_calls.empty());
}

// --- GET_STATUS test ---

TEST_F(usb_ep0_test, get_status_returns_bus_powered)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_status;
    setup.w_length = 2;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 0x00);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[1], 0x00);
}

TEST_F(usb_ep0_test, get_status_interface_returns_zero_when_configured)
{
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);
    hephaestus::test::g_usb_ep0_send_calls.clear();

    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host | 0x01;
    setup.b_request = hephaestus::hal::usb::k_req_get_status;
    setup.w_length = 2;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 0x00);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[1], 0x00);
}

TEST_F(usb_ep0_test, get_status_endpoint_returns_zero_when_configured)
{
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);
    hephaestus::test::g_usb_ep0_send_calls.clear();

    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host | 0x02;
    setup.b_request = hephaestus::hal::usb::k_req_get_status;
    setup.w_index = 0x81;
    setup.w_length = 2;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 0x00);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[1], 0x00);
}

TEST_F(usb_ep0_test, get_status_endpoint_reports_halt_when_set)
{
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::usb_bulk_set_halt(1, true, true);
    hephaestus::test::g_usb_ep0_send_calls.clear();

    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host | 0x02;
    setup.b_request = hephaestus::hal::usb::k_req_get_status;
    setup.w_index = 0x81;
    setup.w_length = 2;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 0x01);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[1], 0x00);
}

// --- GET_INTERFACE test ---

TEST_F(usb_ep0_test, get_interface_returns_zero)
{
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);
    hephaestus::test::g_usb_ep0_send_calls.clear();

    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host | 0x01;
    setup.b_request = hephaestus::hal::usb::k_req_get_interface;
    setup.w_length = 1;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[0], 0u);
}

TEST_F(usb_ep0_test, get_interface_rejects_nonzero_interface)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host | 0x01;
    setup.b_request = hephaestus::hal::usb::k_req_get_interface;
    setup.w_index = 1;
    setup.w_length = 1;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
    EXPECT_TRUE(hephaestus::test::g_usb_ep0_send_calls.empty());
}

// --- SET_INTERFACE test ---

TEST_F(usb_ep0_test, set_interface_sends_zlp)
{
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);

    std::uint32_t zlp_before = hephaestus::test::g_usb_ep0_zlp_count;

    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x01; // host-to-device, interface
    setup.b_request = hephaestus::hal::usb::k_req_set_interface;
    setup.w_value = 0;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    EXPECT_GT(hephaestus::test::g_usb_ep0_zlp_count, zlp_before);
}

// --- STALL tests ---

TEST_F(usb_ep0_test, clear_feature_endpoint_halt_reinitializes_ep1)
{
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::usb_bulk_set_halt(1, true, true);
    hephaestus::test::g_usb_bulk_clear_halt_calls.clear();

    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x02;
    setup.b_request = hephaestus::hal::usb::k_req_clear_feature;
    setup.w_value = 0;
    setup.w_index = 0x81;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_bulk_clear_halt_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_clear_halt_calls[0].ep_num, 1u);
    EXPECT_FALSE(hephaestus::hal::usb_bulk_is_halted(1, true));
}

TEST_F(usb_ep0_test, set_feature_stalls)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_feature;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
}

TEST_F(usb_ep0_test, set_descriptor_stalls)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = hephaestus::hal::usb::k_req_set_descriptor;
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
}

TEST_F(usb_ep0_test, unknown_request_stalls)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = 0x00;
    setup.b_request = 0xFE; // Unknown
    setup.w_length = 0;

    std::int32_t result = hephaestus::hal::usb_ep0_handle_setup(setup);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::hal::usb_ep0_is_stalled());
}

// --- Reset test ---

TEST_F(usb_ep0_test, reset_clears_state)
{
    // Set some state
    hephaestus::hal::setup_packet set_conf{};
    set_conf.bm_request_type = 0x00;
    set_conf.b_request = hephaestus::hal::usb::k_req_set_configuration;
    set_conf.w_value = 1;
    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(set_conf), ::hephaestus::hal::error::k_ok);

    EXPECT_EQ(hephaestus::hal::usb_ep0_get_configuration(), 1u);

    hephaestus::hal::usb_ep0_reset();

    EXPECT_EQ(hephaestus::hal::usb_ep0_get_configuration(), 0u);
    EXPECT_FALSE(hephaestus::hal::usb_ep0_is_stalled());
}

// --- Descriptor content validation ---

TEST_F(usb_ep0_test, device_descriptor_has_correct_vid_pid)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_device << 8);
    setup.w_length = 18;

    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(setup), ::hephaestus::hal::error::k_ok);

    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    const std::vector<std::uint8_t>& data = hephaestus::test::g_usb_ep0_send_calls[0].data;
    // VID at offset 8-9 (LE): 0x0483
    std::uint16_t vid = static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[8]) |
                                                   (static_cast<std::uint16_t>(data[9]) << 8));
    EXPECT_EQ(vid, 0x0483u);
    // PID at offset 10-11 (LE): 0xA001
    std::uint16_t pid = static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[10]) |
                                                   (static_cast<std::uint16_t>(data[11]) << 8));
    EXPECT_EQ(pid, 0xA001u);
}

TEST_F(usb_ep0_test, device_descriptor_is_vendor_class)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_device << 8);
    setup.w_length = 18;

    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(setup), ::hephaestus::hal::error::k_ok);

    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[4], 0xFF); // bDeviceClass
}

TEST_F(usb_ep0_test, config_descriptor_has_two_endpoints)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_config << 8);
    setup.w_length = 32;

    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(setup), ::hephaestus::hal::error::k_ok);

    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    const std::vector<std::uint8_t>& data = hephaestus::test::g_usb_ep0_send_calls[0].data;
    // Interface descriptor starts at offset 9, bNumEndpoints at offset 9+4 = 13
    EXPECT_EQ(data[13], 0x02);
}

TEST_F(usb_ep0_test, config_descriptor_is_bus_powered)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_config << 8);
    setup.w_length = 32;

    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(setup), ::hephaestus::hal::error::k_ok);

    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    const std::vector<std::uint8_t>& data = hephaestus::test::g_usb_ep0_send_calls[0].data;
    EXPECT_EQ(data[7], 0x80);
}

TEST_F(usb_ep0_test, string_descriptor_lang_id_correct)
{
    hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = hephaestus::hal::usb::k_req_dir_device_to_host;
    setup.b_request = hephaestus::hal::usb::k_req_get_descriptor;
    setup.w_value = (hephaestus::hal::usb::k_desc_type_string << 8) | 0x00;
    setup.w_length = 255;

    EXPECT_EQ(hephaestus::hal::usb_ep0_handle_setup(setup), ::hephaestus::hal::error::k_ok);

    ASSERT_EQ(hephaestus::test::g_usb_ep0_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].length, 4u);
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[2], 0x09); // English
    EXPECT_EQ(hephaestus::test::g_usb_ep0_send_calls[0].data[3], 0x04); // US
}
