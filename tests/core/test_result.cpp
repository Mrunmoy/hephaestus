// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/result.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace
{

struct tracked_value
{
    static inline int s_live = 0;
    int val{0};

    explicit tracked_value(int v) noexcept
        : val(v)
    {
        ++s_live;
    }

    tracked_value(const tracked_value& other) noexcept
        : val(other.val)
    {
        ++s_live;
    }

    tracked_value(tracked_value&& other) noexcept
        : val(other.val)
    {
        other.val = -1;
        ++s_live;
    }

    tracked_value& operator=(const tracked_value& other) noexcept
    {
        val = other.val;
        return *this;
    }

    tracked_value& operator=(tracked_value&& other) noexcept
    {
        val = other.val;
        other.val = -1;
        return *this;
    }

    ~tracked_value() noexcept
    {
        --s_live;
    }
};

} // namespace

TEST(core_result, integral_value_and_error_unambiguous)
{
    const ::hephaestus::core::result<std::int32_t> ok_val(-5);
    EXPECT_TRUE(ok_val.has_value());
    EXPECT_TRUE(static_cast<bool>(ok_val));
    EXPECT_EQ(ok_val.error_code(), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(ok_val.value(), -5);

    const ::hephaestus::core::result<std::int32_t> err_val =
        ::hephaestus::core::err(::hephaestus::hal::error::k_timed_out);
    EXPECT_FALSE(err_val.has_value());
    EXPECT_FALSE(static_cast<bool>(err_val));
    EXPECT_EQ(err_val.error_code(), ::hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(err_val.value_or(42), 42);
}

TEST(core_result, lifetime_of_non_trivial_value_is_exact)
{
    tracked_value::s_live = 0;
    {
        ::hephaestus::core::result<tracked_value> r1(tracked_value(17));
        ASSERT_TRUE(r1.has_value());
        EXPECT_EQ(r1.value().val, 17);
        EXPECT_EQ(tracked_value::s_live, 1);

        ::hephaestus::core::result<tracked_value> r2(r1);
        EXPECT_EQ(tracked_value::s_live, 2);

        ::hephaestus::core::result<tracked_value> r3 =
            ::hephaestus::core::err(::hephaestus::hal::error::k_busy);
        r2 = std::move(r3);
        EXPECT_FALSE(r2.has_value());
        EXPECT_EQ(tracked_value::s_live, 1);
    }
    EXPECT_EQ(tracked_value::s_live, 0);
}
