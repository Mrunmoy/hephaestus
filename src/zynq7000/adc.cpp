// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/adc.hpp"

#include "hephaestus/drivers/adc_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

class zynq_xadc_pl_hooks final : public hephaestus::drivers::zynq_xadc_board_hooks
{
public:
    [[nodiscard]] bool ensure_pl_ready(hephaestus::core::mmio_bus& bus,
                                       hephaestus::core::monotonic_clock& clock) noexcept override
    {
        constexpr std::uintptr_t k_devcfg_base = 0xF8007000U;
        constexpr std::uint32_t k_devcfg_ctrl = 0x00U;
        constexpr std::uint32_t k_devcfg_status = 0x14U;
        constexpr std::uint32_t k_devcfg_unlock = 0x34U;
        constexpr std::uint32_t k_devcfg_unlock_key = 0x757BDF0DU;
        constexpr std::uint32_t k_pl_prog_b = 1U << 30U;
        constexpr std::uint32_t k_pl_init = 1U << 4U;

        // UG585 Table 6-20 / §30.4: unlock DEVCFG before writing XADCIF CFG/MCTL.
        bus.write32(k_devcfg_base, k_devcfg_unlock, k_devcfg_unlock_key);
        if ((bus.read32(k_devcfg_base, k_devcfg_status) & k_pl_init) != 0U)
        {
            return true;
        }

        // Release PROG_B so PL initialization can complete (UG585 Table 6-22).
        bus.set_bits32(k_devcfg_base, k_devcfg_ctrl, k_pl_prog_b);
        for (std::uint32_t i = 0U; i < 2000000U; ++i)
        {
            if ((bus.read32(k_devcfg_base, k_devcfg_status) & k_pl_init) != 0U)
            {
                return true;
            }
        }

        bus.clear_bits32(k_devcfg_base, k_devcfg_ctrl, k_pl_prog_b);
        clock.delay_us(10U);
        bus.set_bits32(k_devcfg_base, k_devcfg_ctrl, k_pl_prog_b);
        for (std::uint32_t i = 0U; i < 2000000U; ++i)
        {
            if ((bus.read32(k_devcfg_base, k_devcfg_status) & k_pl_init) != 0U)
            {
                return true;
            }
        }
        return false;
    }
};

zynq_xadc_pl_hooks s_xadc_hooks{};
hephaestus::drivers::zynq_xadc s_xadc{hephaestus::drivers::k_zynq7000_xadc_desc,
                                      hephaestus::soc::env(), &s_xadc_hooks};

static_assert(std::is_trivially_destructible_v<zynq_xadc_pl_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::zynq_xadc>);

} // namespace

namespace hephaestus::hal
{

void adc_init(const adc_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_xadc.init(config);
}

void adc_dma_init(const adc_dma_config& /* config */) {}

void adc_dma_start(adc_id /* id */) {}

void adc_dma_stop(adc_id /* id */) {}

std::uint32_t adc_data_register(adc_id /* id */)
{
    return 0U;
}

std::int32_t adc_read(adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                      std::uint32_t timeout_loops)
{
    return s_xadc.read(id, channel, out_value, timeout_loops);
}

} // namespace hephaestus::hal
