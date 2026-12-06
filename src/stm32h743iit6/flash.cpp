// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/flash.hpp"

#include "hephaestus/drivers/flash_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_flash_h7 s_flash{hephaestus::drivers::k_stm32h743_flash_desc,
                                            hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_flash_h7>);
} // namespace

namespace hephaestus::hal
{

std::int32_t flash_init()
{
    return s_flash.init();
}

std::int32_t flash_unlock()
{
    return s_flash.unlock();
}

void flash_lock()
{
    s_flash.lock();
}

std::uint32_t flash_sector_count()
{
    return s_flash.sector_count();
}

flash_sector flash_sector_info(std::uint32_t index)
{
    return s_flash.sector_info(index);
}

std::int32_t flash_erase_sector(std::uint32_t index)
{
    return s_flash.erase_sector(index);
}

std::int32_t flash_erase_range(std::uint32_t address, std::uint32_t length)
{
    return s_flash.erase_range(address, length);
}

std::int32_t flash_program(std::uint32_t address, const void* data, std::uint32_t length)
{
    return s_flash.program(address, data, length);
}

std::int32_t flash_set_program_bank(std::uint32_t bank)
{
    return s_flash.set_program_bank(bank);
}

std::int32_t flash_get_boot_bank(std::uint32_t* out_bank)
{
    return s_flash.get_boot_bank(out_bank);
}

} // namespace hephaestus::hal
