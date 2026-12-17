// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/rng.hpp"

#include "hephaestus/drivers/rng_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_rng_driver s_rng{hephaestus::drivers::k_stm32f746_rng_desc,
                                            hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_rng_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

std::int32_t rng_init()
{
    const std::int32_t init_rc = s_rng.init();
    if (init_rc != error::k_ok)
    {
        return init_rc;
    }
    // Discard the first random word after RNGEN=1 (RM0385 §19.3.3, timing in §19.5).
    std::uint32_t discard = 0U;
    return s_rng.read(discard);
}

std::int32_t rng_read(std::uint32_t& value)
{
    return s_rng.read(value);
}

void rng_deinit()
{
    [[maybe_unused]] const std::int32_t rc = s_rng.deinit();
}

} // namespace hal
} // namespace hephaestus
