// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_descriptor.hpp
/// @brief USB device and configuration descriptors.

// USB descriptor constants and byte arrays for the ms-os vendor-class device.
//
// Device: VID 0x0483 (STMicroelectronics)
//   PID 0xA001 -- ms-os IPC / channel gadget (application)
//   PID 0xA002 -- ms-os Bootloader (Phase 41b updater)
// Class: Vendor-Specific (0xFF)
// Endpoints: EP1 IN (bulk) + EP1 OUT (bulk), 64-byte MPS

#include <cstdint>

namespace hephaestus
{
namespace hal
{
namespace usb
{
// ── types ────────────────────────────────────────────────────

/// @brief Desc type device.
static constexpr std::uint8_t k_desc_type_device = 0x01;
/// @brief Desc type config.
static constexpr std::uint8_t k_desc_type_config = 0x02;
/// @brief Desc type string.
static constexpr std::uint8_t k_desc_type_string = 0x03;

// ── requests ─────────────────────────────────────────────────

/// @brief Req get status.
static constexpr std::uint8_t k_req_get_status = 0x00;
/// @brief Req clear feature.
static constexpr std::uint8_t k_req_clear_feature = 0x01;
/// @brief Req set feature.
static constexpr std::uint8_t k_req_set_feature = 0x03;
/// @brief Req set address.
static constexpr std::uint8_t k_req_set_address = 0x05;
/// @brief Req get descriptor.
static constexpr std::uint8_t k_req_get_descriptor = 0x06;
/// @brief Req set descriptor.
static constexpr std::uint8_t k_req_set_descriptor = 0x07;
/// @brief Req get configuration.
static constexpr std::uint8_t k_req_get_configuration = 0x08;
/// @brief Req set configuration.
static constexpr std::uint8_t k_req_set_configuration = 0x09;
/// @brief Req get interface.
static constexpr std::uint8_t k_req_get_interface = 0x0A;
/// @brief Req set interface.
static constexpr std::uint8_t k_req_set_interface = 0x0B;

// ── direction ────────────────────────────────────────────────

/// @brief Req dir device to host.
static constexpr std::uint8_t k_req_dir_device_to_host = 0x80;

// ── packet ───────────────────────────────────────────────────

/// @brief Ep0 max packet.
static constexpr std::uint16_t k_ep0_max_packet = 64;

// ── bulk ─────────────────────────────────────────────────────

/// @brief Bulk max packet.
static constexpr std::uint16_t k_bulk_max_packet = 64;

// ── device ───────────────────────────────────────────────────

/// @brief Device descriptor.
static constexpr std::uint8_t k_device_descriptor[] = {
    /// @brief bLength (18).
    // bLength (18)
    0x12,       // bLength (18)
    0x01,       // bDescriptorType (DEVICE)
    0x00, 0x02, // bcdUSB (USB 2.0)
    0xFF,       // bDeviceClass (Vendor-Specific)
    0xFF,       // bDeviceSubClass
    0xFF,       // bDeviceProtocol
    0x40,       // bMaxPacketSize0 (64)
    0x83, 0x04, // idVendor (0x0483 STMicroelectronics)
    0x01, 0xA0, // idProduct (0xA001 ms-os IPC)
    0x00, 0x01, // bcdDevice (v1.0)
    0x01,       // iManufacturer (string 1)
    0x02,       // iProduct (string 2)
    0x03,       // iSerialNumber (string 3)
    0x01        // bNumConfigurations
};

/// @brief Device descriptor len.
static constexpr std::uint16_t k_device_descriptor_len = sizeof(k_device_descriptor);
/// @brief The device descriptor is the 18-byte USB standard size.
static_assert(sizeof(k_device_descriptor) == 18, "USB device descriptor must be exactly 18 bytes");

// ── bootloader ───────────────────────────────────────────────

/// @brief Bootloader device descriptor.
static constexpr std::uint8_t k_bootloader_device_descriptor[] = {
    /// @brief bLength (18).
    // bLength (18)
    0x12,       // bLength (18)
    0x01,       // bDescriptorType (DEVICE)
    0x00, 0x02, // bcdUSB (USB 2.0)
    0xFF,       // bDeviceClass (Vendor-Specific)
    0xFF,       // bDeviceSubClass
    0xFF,       // bDeviceProtocol
    0x40,       // bMaxPacketSize0 (64)
    0x83, 0x04, // idVendor (0x0483)
    0x02, 0xA0, // idProduct (0xA002 ms-os Bootloader)
    0x00, 0x01, // bcdDevice (v1.0)
    0x01,       // iManufacturer
    0x02,       // iProduct
    0x03,       // iSerialNumber
    0x01        // bNumConfigurations
};

/// @brief Bootloader device descriptor len.
static constexpr std::uint16_t k_bootloader_device_descriptor_len =
    sizeof(k_bootloader_device_descriptor);
/// @brief The bootloader device descriptor is the 18-byte USB standard size.
static_assert(sizeof(k_bootloader_device_descriptor) == 18,
              "bootloader device descriptor must be exactly 18 bytes");

// ── config ───────────────────────────────────────────────────

/// @brief Config descriptor.
static constexpr std::uint8_t k_config_descriptor[] = {
    // Configuration (9 bytes)
    // wTotalLength (32)
    // wTotalLength (32)
    0x09, 0x02, 0x20, 0x00, // wTotalLength (32)
    0x01,                   // bNumInterfaces
    0x01,                   // bConfigurationValue
    0x00,                   // iConfiguration
    0x80,                   // bmAttributes (bus-powered)
    0x32,                   // bMaxPower (100 mA)

    // Interface (9 bytes)
    0x09, 0x04,
    0x00,       // bInterfaceNumber
    0x00,       // bAlternateSetting
    0x02,       // bNumEndpoints (EP1 IN + EP1 OUT)
    0xFF,       // bInterfaceClass (Vendor)
    0xFF, 0xFF, // SubClass, Protocol
    0x00,       // iInterface

    // EP1 IN Bulk (7 bytes)
    0x07, 0x05,
    0x81,       // bEndpointAddress (IN, #1)
    0x02,       // bmAttributes (Bulk)
    0x40, 0x00, // wMaxPacketSize (64 FS)
    0x00,       // bInterval

    /// @brief EP1 OUT Bulk (7 bytes).
    0x07, 0x05,
    0x01,       // bEndpointAddress (OUT, #1)
    0x02,       // bmAttributes (Bulk)
    0x40, 0x00, // wMaxPacketSize (64 FS)
    0x00        // bInterval
};

/// @brief Config descriptor len.
static constexpr std::uint16_t k_config_descriptor_len = sizeof(k_config_descriptor);

// ── language ─────────────────────────────────────────────────

/// @brief String desc lang id.
static constexpr std::uint8_t k_string_desc_lang_id[] = {
    /// @brief bLength, bDescriptorType.
    // bLength, bDescriptorType
    0x04, 0x03, // bLength, bDescriptorType
    0x09, 0x04  // English (US)
};

/// @brief Lang id english us.
static constexpr std::uint16_t k_lang_id_english_us = 0x0409;

// ── manufacturer ─────────────────────────────────────────────

/// @brief String desc manufacturer.
static constexpr std::uint8_t k_string_desc_manufacturer[] = {
    /// @brief bLength (12), bDescriptorType.
    // bLength (12), bDescriptorType
    0x0C, 0x03, // bLength (12), bDescriptorType
    'm',  0x00, 's', 0x00, '-', 0x00, 'o', 0x00, 's', 0x00,
};

// ── product ──────────────────────────────────────────────────

/// @brief String desc product.
static constexpr std::uint8_t k_string_desc_product[] = {
    /// @brief bLength (34), bDescriptorType.
    // bLength (34), bDescriptorType
    0x22, 0x03, // bLength (34), bDescriptorType
    'C',  0x00, 'h', 0x00, 'a', 0x00, 'n', 0x00, 'n', 0x00, 'e', 0x00, 'l', 0x00, ' ', 0x00,
    'C',  0x00, 't', 0x00, 'r', 0x00, 'l', 0x00, '+', 0x00, 'I', 0x00, 'P', 0x00, 'C', 0x00,
};

// ── boot-product ─────────────────────────────────────────────

/// @brief String desc product bootloader.
static constexpr std::uint8_t k_string_desc_product_bootloader[] = {
    /// @brief bLength (34), bDescriptorType.
    // bLength (34), bDescriptorType
    0x22, 0x03, // bLength (34), bDescriptorType
    'm',  0x00, 's', 0x00, '-', 0x00, 'o', 0x00, 's', 0x00, ' ', 0x00, 'B', 0x00, 'o', 0x00,
    'o',  0x00, 't', 0x00, 'l', 0x00, 'o', 0x00, 'a', 0x00, 'd', 0x00, 'e', 0x00, 'r', 0x00,
};

// ── serial ───────────────────────────────────────────────────

/// @brief String desc serial.
static constexpr std::uint8_t k_string_desc_serial[] = {
    /// @brief bLength (14), bDescriptorType.
    // bLength (14), bDescriptorType
    0x0E, 0x03, // bLength (14), bDescriptorType
    '0',  0x00, '0', 0x00, '0', 0x00, '0', 0x00, '0', 0x00, '1', 0x00,
};

/// @brief String descriptor lookup by index (0 = langid, 1-3 = strings).
struct string_desc_entry
{
    const std::uint8_t* data;
    std::uint16_t length;
};

/// @brief String descriptors.
static constexpr string_desc_entry k_string_descriptors[] = {
    {k_string_desc_lang_id, sizeof(k_string_desc_lang_id)},
    {k_string_desc_manufacturer, sizeof(k_string_desc_manufacturer)},
    {k_string_desc_product, sizeof(k_string_desc_product)},
    {k_string_desc_serial, sizeof(k_string_desc_serial)},
};

/// @brief Bootloader string descriptors.
static constexpr string_desc_entry k_bootloader_string_descriptors[] = {
    {k_string_desc_lang_id, sizeof(k_string_desc_lang_id)},
    {k_string_desc_manufacturer, sizeof(k_string_desc_manufacturer)},
    {k_string_desc_product_bootloader, sizeof(k_string_desc_product_bootloader)},
    {k_string_desc_serial, sizeof(k_string_desc_serial)},
};

/// @brief String desc count.
static constexpr std::uint8_t k_string_desc_count =
    sizeof(k_string_descriptors) / sizeof(k_string_descriptors[0]);
/// @brief Bootloader string desc count.
static constexpr std::uint8_t k_bootloader_string_desc_count =
    sizeof(k_bootloader_string_descriptors) / sizeof(k_bootloader_string_descriptors[0]);

/// @brief The device descriptor fits in one endpoint 0 packet.
static_assert(k_device_descriptor_len <= k_ep0_max_packet,
              "device descriptor must fit in one EP0 packet");
static_assert(k_config_descriptor_len <= k_ep0_max_packet,
              "configuration descriptor must fit in one EP0 packet");
static_assert(sizeof(k_string_desc_lang_id) <= k_ep0_max_packet,
              "language string descriptor must fit in one EP0 packet");
static_assert(sizeof(k_string_desc_manufacturer) <= k_ep0_max_packet,
              "manufacturer string descriptor must fit in one EP0 packet");
static_assert(sizeof(k_string_desc_product) <= k_ep0_max_packet,
              "product string descriptor must fit in one EP0 packet");
static_assert(sizeof(k_string_desc_product_bootloader) <= k_ep0_max_packet,
              "bootloader product string must fit in one EP0 packet");
static_assert(sizeof(k_string_desc_serial) <= k_ep0_max_packet,
              "serial string descriptor must fit in one EP0 packet");
static_assert(k_string_desc_lang_id[0] == sizeof(k_string_desc_lang_id),
              "language string descriptor length mismatch");
static_assert(k_string_desc_manufacturer[0] == sizeof(k_string_desc_manufacturer),
              "manufacturer string descriptor length mismatch");
static_assert(k_string_desc_product[0] == sizeof(k_string_desc_product),
              "product string descriptor length mismatch");
static_assert(k_string_desc_product_bootloader[0] == sizeof(k_string_desc_product_bootloader),
              "bootloader product string length mismatch");
static_assert(k_string_desc_serial[0] == sizeof(k_string_desc_serial),
              "serial string descriptor length mismatch");
static_assert(k_bootloader_device_descriptor_len <= k_ep0_max_packet,
              "bootloader device descriptor must fit in one EP0 packet");
static_assert(k_string_desc_count == k_bootloader_string_desc_count,
              "app and bootloader string tables must match count");

} // namespace usb
} // namespace hal
} // namespace hephaestus
