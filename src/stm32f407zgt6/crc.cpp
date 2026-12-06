// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/crc.hpp"

#include "hephaestus/drivers/crc_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_crc_driver s_crc{hephaestus::drivers::k_stm32f407_crc_desc,
                                            hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_crc_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

std::int32_t crc_init()
{
    return s_crc.init();
}

void crc_reset()
{
    [[maybe_unused]] const std::int32_t rc = s_crc.reset();
}

std::uint32_t crc_accumulate(std::uint32_t data)
{
    return s_crc.accumulate(data).value_or(0U);
}

std::uint32_t crc_compute(const std::uint32_t* data, std::uint32_t length)
{
    return s_crc.compute(data, length).value_or(0U);
}

void crc_deinit()
{
    [[maybe_unused]] const std::int32_t rc = s_crc.deinit();
}

} // namespace hal
} // namespace hephaestus
