// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file error.hpp
/// @brief Hephaestus driver status codes (independent of Elysium common).
/// @note Numeric values match historical elysium::error for ABI compatibility at
///       the Elysium integration boundary. Elysium keeps its own header.

#include <cstdint>
#include <type_traits>

namespace hephaestus::hal::error
{

// ── codes ────────────────────────────────────────────────────
/// @brief Operation succeeded.
inline constexpr std::int32_t k_ok = 0;
/// @brief Operation is not permitted. Matches EPERM.
inline constexpr std::int32_t k_perm = -1;
/// @brief Named object was not found. Matches ENOENT.
inline constexpr std::int32_t k_no_entry = -2;
/// @brief Thread does not exist. Matches ESRCH.
inline constexpr std::int32_t k_no_thread = -3;
/// @brief Operation was interrupted. Matches EINTR.
inline constexpr std::int32_t k_interrupted = -4;
/// @brief Device or transfer I/O failed. Matches EIO.
inline constexpr std::int32_t k_io = -5;
/// @brief Try again. Matches EAGAIN.
inline constexpr std::int32_t k_again = -11;
/// @brief No memory or free slot. Matches ENOMEM.
inline constexpr std::int32_t k_no_mem = -12;
/// @brief Resource is busy. Matches EBUSY.
inline constexpr std::int32_t k_busy = -16;
/// @brief Argument is invalid. Matches EINVAL.
inline constexpr std::int32_t k_invalid = -22;
/// @brief Operation is not implemented. Matches ENOSYS.
inline constexpr std::int32_t k_no_sys = -38;
/// @brief No data is waiting. Matches ENODATA.
inline constexpr std::int32_t k_no_data = -61;
/// @brief Operation timed out. Matches ETIMEDOUT.
inline constexpr std::int32_t k_timed_out = -110;
/// @brief I2C device did not acknowledge.
inline constexpr std::int32_t k_no_ack = -2001;
/// @brief The device may still read or write the caller's buffer.
/// k_io and k_timed_out mean the engine was observed idle before the error
/// was returned, so the caller may reuse that memory. k_device_owned means
/// the lease stays with the device until a later release call returns k_ok.
inline constexpr std::int32_t k_device_owned = -2002;

[[nodiscard]] constexpr bool device_retains_buffer(std::int32_t code)
{
    return code == k_device_owned;
}

// ── queries ──────────────────────────────────────────────────
[[nodiscard]] constexpr bool is_ok(std::int32_t code)
{
    return code == k_ok;
}

[[nodiscard]] constexpr bool is_error(std::int32_t code)
{
    return code < 0;
}

[[nodiscard]] constexpr bool is_canonical_status(std::int32_t code)
{
    return code == k_ok || code < 0;
}

[[nodiscard]] constexpr std::int32_t bool_to_status(bool ok, std::int32_t error_code)
{
    return ok ? k_ok : error_code;
}

template <typename T>
[[nodiscard]] constexpr std::int32_t handle_to_status(T handle, T invalid_handle,
                                                      std::int32_t error_code)
{
    static_assert(std::is_integral<T>::value || std::is_enum<T>::value,
                  "handle_to_status expects an integral or enum handle");
    return handle == invalid_handle ? error_code : k_ok;
}

} // namespace hephaestus::hal::error
