// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32h7_bdma s_bdma{hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32h7_bdma>);
} // namespace

namespace hephaestus::soc
{
drivers::stm32h7_bdma& bdma_driver() noexcept
{
    return s_bdma;
}
} // namespace hephaestus::soc
