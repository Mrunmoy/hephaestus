// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "app_env.hpp"
#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/drivers/i2c_driver.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_i2c_clock(hephaestus::hal::i2c_id::i2c4);
    app_env platform;
    hephaestus::drivers::stm32h7_bdma bdma(platform.env);
    hephaestus::drivers::stm32_i2c_v2 i2c(hephaestus::drivers::k_stm32h743_i2c_desc, platform.env,
                                          nullptr, hephaestus::core::k_kernel_owner, &bdma);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c4;
    const std::int32_t init_rc = i2c.init(cfg, 100000000U);
    if (init_rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    alignas(32) std::uint8_t buf[4] = {0x00U, 0U, 0U, 0U};
    const std::int32_t rc = i2c.transfer_bdma(cfg.id, 0x50U, buf, 2U, true, 1000U);
    const std::int32_t stop = bdma.stop(0U);
    if (rc == hephaestus::hal::error::k_device_owned ||
        stop == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    if (rc == hephaestus::hal::error::k_ok || rc == hephaestus::hal::error::k_no_ack ||
        rc == hephaestus::hal::error::k_timed_out || rc == hephaestus::hal::error::k_no_sys)
    {
        return 0;
    }
    return 1;
}
