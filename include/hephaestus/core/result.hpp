// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file result.hpp
/// @brief Allocation-free, exception-free result value/error container.

#include "hephaestus/hal/error.hpp"

#include <cassert>
#include <cstdint>
#include <new>
#include <type_traits>
#include <utility>

namespace hephaestus::core
{

/// @brief Explicit error tag preventing ambiguity when result<ValueType> wraps integral types.
struct error_tag
{
    std::int32_t code;
};

/// @brief Construct an @ref error_tag for returning failures in @ref result.
[[nodiscard]] constexpr error_tag err(std::int32_t code) noexcept
{
    return error_tag{code};
}

/// @brief Discriminated storage holding either a @p ValueType or a canonical negative error code.
/// @tparam ValueType Value type stored on success. Must not be @ref error_tag or a reference.
template <typename ValueType>
class [[nodiscard]] result
{
public:
    using value_type = ValueType;

    static_assert(!std::is_same_v<std::remove_cv_t<ValueType>, error_tag>,
                  "result<error_tag> is ambiguous; return std::int32_t status directly");
    static_assert(!std::is_reference_v<ValueType>,
                  "result<ValueType> does not support reference types");

    // ── construction ─────────────────────────────────────────
    /// @brief Construct a successful result by copying @p value.
    constexpr result(const ValueType& value) noexcept(
        std::is_nothrow_copy_constructible_v<ValueType>)
        : m_error(::hephaestus::hal::error::k_ok)
        , m_has_value(true)
    {
        ::new (storage_ptr()) ValueType(value);
    }

    /// @brief Construct a successful result by moving @p value.
    constexpr result(ValueType&& value) noexcept(std::is_nothrow_move_constructible_v<ValueType>)
        : m_error(::hephaestus::hal::error::k_ok)
        , m_has_value(true)
    {
        ::new (storage_ptr()) ValueType(std::move(value));
    }

    /// @brief Construct a failed result from an explicit @ref error_tag.
    constexpr result(error_tag failure) noexcept
        : m_error(failure.code < 0 ? failure.code : ::hephaestus::hal::error::k_invalid)
        , m_has_value(false)
    {
        assert(failure.code < 0);
    }

    /// @brief Destroy contained value if present.
    ~result() noexcept(std::is_nothrow_destructible_v<ValueType>)
    {
        destroy();
    }

    result(const result& other) noexcept(std::is_nothrow_copy_constructible_v<ValueType>)
        requires std::is_copy_constructible_v<ValueType>
        : m_error(other.m_error)
        , m_has_value(other.m_has_value)
    {
        if (m_has_value)
        {
            ::new (storage_ptr()) ValueType(*other.value_ptr());
        }
    }

    result(result&& other) noexcept(std::is_nothrow_move_constructible_v<ValueType>)
        requires std::is_move_constructible_v<ValueType>
        : m_error(other.m_error)
        , m_has_value(other.m_has_value)
    {
        if (m_has_value)
        {
            ::new (storage_ptr()) ValueType(std::move(*other.value_ptr()));
        }
    }

    result& operator=(const result& other) noexcept(std::is_nothrow_copy_constructible_v<ValueType>)
        requires std::is_copy_constructible_v<ValueType>
    {
        if (this != &other)
        {
            destroy();
            m_error = other.m_error;
            m_has_value = other.m_has_value;
            if (m_has_value)
            {
                ::new (storage_ptr()) ValueType(*other.value_ptr());
            }
        }
        return *this;
    }

    result& operator=(result&& other) noexcept(std::is_nothrow_move_constructible_v<ValueType>)
        requires std::is_move_constructible_v<ValueType>
    {
        if (this != &other)
        {
            destroy();
            m_error = other.m_error;
            m_has_value = other.m_has_value;
            if (m_has_value)
            {
                ::new (storage_ptr()) ValueType(std::move(*other.value_ptr()));
            }
        }
        return *this;
    }

    // ── observers ────────────────────────────────────────────
    /// @brief Return true when a value is held.
    [[nodiscard]] constexpr bool has_value() const noexcept
    {
        return m_has_value;
    }

    /// @brief Contextual bool conversion equivalent to @ref has_value.
    [[nodiscard]] constexpr explicit operator bool() const noexcept
    {
        return m_has_value;
    }

    /// @brief Return canonical error code (`k_ok` on success, negative on error).
    [[nodiscard]] constexpr std::int32_t error_code() const noexcept
    {
        return m_error;
    }

    /// @brief Access held value (precondition: @ref has_value is true).
    [[nodiscard]] ValueType& value() & noexcept
    {
        assert(m_has_value);
        return *value_ptr();
    }

    /// @brief Access held value (precondition: @ref has_value is true).
    [[nodiscard]] const ValueType& value() const& noexcept
    {
        assert(m_has_value);
        return *value_ptr();
    }

    /// @brief Move held value out (precondition: @ref has_value is true).
    [[nodiscard]] ValueType&& value() && noexcept
    {
        assert(m_has_value);
        return std::move(*value_ptr());
    }

    /// @brief Return held value or @p fallback when holding an error.
    [[nodiscard]] ValueType
    value_or(ValueType fallback) const& noexcept(std::is_nothrow_copy_constructible_v<ValueType>)
    {
        return m_has_value ? *value_ptr() : std::move(fallback);
    }

private:
    [[nodiscard]] void* storage_ptr() noexcept
    {
        return static_cast<void*>(m_storage);
    }

    [[nodiscard]] const void* storage_ptr() const noexcept
    {
        return static_cast<const void*>(m_storage);
    }

    [[nodiscard]] ValueType* value_ptr() noexcept
    {
        return std::launder(reinterpret_cast<ValueType*>(m_storage));
    }

    [[nodiscard]] const ValueType* value_ptr() const noexcept
    {
        return std::launder(reinterpret_cast<const ValueType*>(m_storage));
    }

    void destroy() noexcept(std::is_nothrow_destructible_v<ValueType>)
    {
        if (m_has_value)
        {
            value_ptr()->~ValueType();
            m_has_value = false;
        }
    }

    alignas(ValueType) unsigned char m_storage[sizeof(ValueType)]{};
    std::int32_t m_error;
    bool m_has_value;
};

} // namespace hephaestus::core
