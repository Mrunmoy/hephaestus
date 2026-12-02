// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 SD0 host controller (SDHCI-compatible) — IRQ-assisted waits.
//
// PYNQ-Z2 microSD on MIO 40–45 (+ CD MIO 47 / WP MIO 46 via SD0_WP_CD_SEL).
// Reference: UG585 Ch. 20; Path A design docs/design/phase-41-path-a-zynq-sdio.md.

#include "hephaestus/hal/sdio.hpp"

#include "hephaestus/hal/sd_host.hpp"


#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/periph_irq.hpp"
#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>

// Bring-up breadcrumb for on-target smoke (Path A); safe to leave.
std::uint32_t g_msos_sdio_debug_stage = 0;

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_sdio0_base = 0xE0100000u;
constexpr std::uint32_t k_slcr_base = 0xF8000000u;
constexpr std::uint32_t k_gpio_base = 0xE000A000u;

constexpr std::uint32_t k_slcr_unlock = 0x008u;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0Du;
constexpr std::uint32_t k_aper_clk_ctrl = 0x12Cu;
constexpr std::uint32_t k_sdio_clk_ctrl = 0x150u;
constexpr std::uint32_t k_sd0_rst_ctrl = 0x240u;
constexpr std::uint32_t k_mio_pin_base = 0x700u;
constexpr std::uint32_t k_sd0_wp_cd_sel = 0x830u;

constexpr std::uint32_t k_aper_sdio0_bit = 10u;
constexpr std::uint32_t k_sdio_clk_act0 = 1u << 0;
constexpr std::uint32_t k_sd0_rst_bit = 1u << 0;

// PYNQ-Z2 ps7_init.c (hw_export) — L3_SEL=4 SD0, IO_Type=1 (LVCMOS33), PULLUP.
// Prior 0x0680/0x1680 used IO_Type=3 and broke 3.3 V signaling (CMD timeout).
constexpr std::uint32_t k_mio_sd0 = 0x1280u;    // MIO 40-45
constexpr std::uint32_t k_mio_wp_pin = 0x1200u; // MIO 46 (GPIO + pull-up)
constexpr std::uint32_t k_mio_cd_pin = 0x1201u; // MIO 47 (TRI + pull-up)

constexpr std::uint32_t k_mio_cd = 47u;
constexpr std::uint32_t k_mio_wp = 46u;
// Exact SD0_WP_CD_SEL from PYNQ-Z2 ps7_init (CD_SEL=0x37, WP_SEL=0x2F).
constexpr std::uint32_t k_wp_cd_sel = 0x002F0037u;

// SDHCI registers (32-bit word view; packed halfwords where noted).
constexpr std::uint32_t k_blk_size_count = 0x04u;
constexpr std::uint32_t k_argument = 0x08u;
constexpr std::uint32_t k_xfer_mode_cmd = 0x0Cu;
constexpr std::uint32_t k_response0 = 0x10u;
constexpr std::uint32_t k_response1 = 0x14u;
constexpr std::uint32_t k_response2 = 0x18u;
constexpr std::uint32_t k_response3 = 0x1Cu;
constexpr std::uint32_t k_buffer = 0x20u;
constexpr std::uint32_t k_present_state = 0x24u;
constexpr std::uint32_t k_host_power = 0x28u;
constexpr std::uint32_t k_clock_timeout_reset = 0x2Cu;
constexpr std::uint32_t k_int_status = 0x30u;
constexpr std::uint32_t k_int_status_en = 0x34u;
constexpr std::uint32_t k_int_signal_en = 0x38u;
constexpr std::uint32_t k_capabilities = 0x40u;

constexpr std::uint32_t k_ps_cmd_inhibit = 1u << 0;
constexpr std::uint32_t k_ps_dat_inhibit = 1u << 1;
constexpr std::uint32_t k_ps_buf_write_ready = 1u << 10;
constexpr std::uint32_t k_ps_buf_read_ready = 1u << 11;
constexpr std::uint32_t k_ps_card_inserted = 1u << 16;
constexpr std::uint32_t k_ps_dat0_level = 1u << 20;

constexpr std::uint32_t k_host_ctrl4_bit = 1u << 1;
constexpr std::uint32_t k_host_cd_test_level = 1u << 6;
constexpr std::uint32_t k_host_cd_test_enable = 1u << 7;
constexpr std::uint32_t k_power_on330 = 0x0Fu; // POWER_330 | POWER_ON

constexpr std::uint32_t k_clk_int_en = 1u << 0;
constexpr std::uint32_t k_clk_int_stable = 1u << 1;
constexpr std::uint32_t k_clk_sd_en = 1u << 2;
constexpr std::uint32_t k_reset_all = 1u << 24;
constexpr std::uint32_t k_reset_cmd = 1u << 25;
constexpr std::uint32_t k_reset_dat = 1u << 26;

constexpr std::uint32_t k_int_cmd_complete = 1u << 0;
constexpr std::uint32_t k_int_xfer_complete = 1u << 1;
constexpr std::uint32_t k_int_buf_write_ready = 1u << 4;
constexpr std::uint32_t k_int_buf_read_ready = 1u << 5;
constexpr std::uint32_t k_int_error = 1u << 15;
constexpr std::uint32_t k_int_cmd_timeout = 1u << 16;
constexpr std::uint32_t k_int_cmd_crc = 1u << 17;
constexpr std::uint32_t k_int_cmd_end_bit = 1u << 18;
constexpr std::uint32_t k_int_cmd_index = 1u << 19;
constexpr std::uint32_t k_int_data_timeout = 1u << 20;
constexpr std::uint32_t k_int_data_crc = 1u << 21;
constexpr std::uint32_t k_int_data_end_bit = 1u << 22;

constexpr std::uint32_t k_int_status_enable_mask =
    k_int_cmd_complete | k_int_xfer_complete | k_int_buf_write_ready | k_int_buf_read_ready |
    k_int_error | k_int_cmd_timeout | k_int_cmd_crc | k_int_cmd_end_bit | k_int_cmd_index |
    k_int_data_timeout | k_int_data_crc | k_int_data_end_bit;

[[maybe_unused]] constexpr std::uint32_t k_trns_dma = 1u << 0;
constexpr std::uint32_t k_trns_blk_cnt_en = 1u << 1;
constexpr std::uint32_t k_trns_read = 1u << 4;
constexpr std::uint32_t k_trns_multi = 1u << 5;

constexpr std::uint32_t k_cmd_resp_none = 0x00u;
constexpr std::uint32_t k_cmd_resp_long = 0x01u;
constexpr std::uint32_t k_cmd_resp_short = 0x02u;
constexpr std::uint32_t k_cmd_resp_short_busy = 0x03u;
constexpr std::uint32_t k_cmd_crc = 0x08u;
constexpr std::uint32_t k_cmd_index = 0x10u;
constexpr std::uint32_t k_cmd_data = 0x20u;

constexpr std::uint32_t k_cap_base_clock_mask = 0x3F00u;
constexpr std::uint32_t k_cap_base_clock_shift = 8u;
[[maybe_unused]] constexpr std::uint32_t k_cap_timeout_clock_unit = 1u << 7;

constexpr std::uint32_t k_cmd55 = 55u;
constexpr std::uint32_t k_acmd6 = 6u;
constexpr std::uint32_t k_acmd41 = 41u;

constexpr std::uint32_t k_block_size = 512u;
constexpr std::uint32_t k_words_per_block = k_block_size / 4u;
constexpr std::uint32_t k_poll_timeout = 2000000u;
constexpr std::uint32_t k_timeout_ctrl = 0x0Eu;
constexpr std::uint32_t k_default_base_clock_mhz = 50u;
constexpr std::uint32_t k_ident_clock_hz = 400000u;
constexpr std::uint32_t k_data_clock_hz = 12500000u;

constexpr std::uint32_t k_gpio_data1_ro = 0x64u;
constexpr std::uint32_t k_gpio_dir1 = 0x244u;
constexpr std::uint32_t k_gpio_oen1 = 0x248u;

constexpr std::uint32_t k_sdio0_gic = 56u; // SPI 24

::hephaestus::hal::sdio_card_info g_card_info{};
bool g_card_present = false;
bool g_host_ready = false;
bool g_irq_on = false;
volatile std::uint32_t g_latched_int = 0;
std::uint32_t g_base_clock_hz = k_default_base_clock_mhz * 1000000u;
::hephaestus::hal::sdio_transfer_mode g_mode = ::hephaestus::hal::sdio_transfer_mode::poll;
std::uint32_t g_dma_fallback = 0;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

volatile std::uint32_t& sdio(std::uint32_t offset)
{
    return reg(k_sdio0_base + offset);
}

void arm_sdio_irq()
{
    g_irq_on = true;
    g_latched_int = 0;
    sdio(k_int_signal_en) = k_int_status_enable_mask;
    ::hephaestus::hal::irq_adapter_line_enable(k_sdio0_gic, 0xA0u);
}

std::uint32_t take_latched_or_live()
{
    std::uint32_t st = g_latched_int;
    st |= sdio(k_int_status);
    return st;
}

void consume_int_bits(std::uint32_t bits)
{
    g_latched_int &= ~bits;
    sdio(k_int_status) = bits;
}

void delay_ms(std::uint32_t ms)
{
    // Rough busy-wait from system_core_clock (~4 cycles/iter).
    const std::uint32_t iters_per_ms = system_core_clock / 4000u;
    for (std::uint32_t m = 0; m < ms; ++m)
    {
        for (volatile std::uint32_t i = 0; i < iters_per_ms;)
        {
            i = i + 1;
        }
    }
}

void slcr_unlock()
{
    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
}

void enable_host_clocks()
{
    slcr_unlock();
    reg(k_slcr_base + k_aper_clk_ctrl) |= (1u << k_aper_sdio0_bit);

    // Preserve existing SRCSEL/DIVISOR from FSBL/u-boot; force CLKACT0.
    std::uint32_t clk = reg(k_slcr_base + k_sdio_clk_ctrl);
    if ((clk & 0x3F00u) == 0u)
    {
        // DIVISOR0 empty — use BootROM-style /32 from IO PLL.
        clk = (32u << 8) | 0u;
    }
    clk |= k_sdio_clk_act0;
    reg(k_slcr_base + k_sdio_clk_ctrl) = clk;

    // Ensure SD0 is out of SLCR reset (do not pulse — a rising-edge reset
    // while the PHY is live has left CMD dead until a board power cycle).
    reg(k_slcr_base + k_sd0_rst_ctrl) &= ~k_sd0_rst_bit;
}

void configure_mio()
{
    slcr_unlock();

    for (std::uint32_t pin = 40u; pin <= 45u; ++pin)
    {
        reg(k_slcr_base + k_mio_pin_base + (pin * 4u)) = k_mio_sd0;
    }
    // WP/CD as GPIO inputs with pull-up; routed into SD0 via WP_CD_SEL.
    reg(k_slcr_base + k_mio_pin_base + (k_mio_wp * 4u)) = k_mio_wp_pin;
    reg(k_slcr_base + k_mio_pin_base + (k_mio_cd * 4u)) = k_mio_cd_pin;
    reg(k_slcr_base + k_sd0_wp_cd_sel) = k_wp_cd_sel;

    // Ensure MIO 46/47 are inputs (bank1 bits 14/15).
    reg(k_slcr_base + k_aper_clk_ctrl) |= (1u << 22); // GPIO AMBA clock
    const std::uint32_t mio_bits = (1u << (k_mio_wp - 32u)) | (1u << (k_mio_cd - 32u));
    reg(k_gpio_base + k_gpio_dir1) &= ~mio_bits;
    reg(k_gpio_base + k_gpio_oen1) &= ~mio_bits;
}

void ensure_cd_sample_path()
{
    slcr_unlock();
    reg(k_slcr_base + k_aper_clk_ctrl) |= (1u << 22); // GPIO AMBA clock
    reg(k_slcr_base + k_mio_pin_base + (k_mio_cd * 4u)) = k_mio_cd_pin;
    reg(k_slcr_base + k_mio_pin_base + (k_mio_wp * 4u)) = k_mio_wp_pin;
    reg(k_slcr_base + k_sd0_wp_cd_sel) = k_wp_cd_sel;
    const std::uint32_t mio_bits = (1u << (k_mio_wp - 32u)) | (1u << (k_mio_cd - 32u));
    reg(k_gpio_base + k_gpio_dir1) &= ~mio_bits;
    reg(k_gpio_base + k_gpio_oen1) &= ~mio_bits;
}

bool mio_cd_inserted()
{
    ensure_cd_sample_path();
    const std::uint32_t data = reg(k_gpio_base + k_gpio_data1_ro);
    return (data & (1u << (k_mio_cd - 32u))) == 0u; // active-low
}

bool present_state_card_inserted()
{
    return (sdio(k_present_state) & k_ps_card_inserted) != 0u;
}

bool hardware_card_inserted()
{
    if (g_host_ready && present_state_card_inserted())
    {
        return true;
    }
    return mio_cd_inserted();
}

void soft_reset_all()
{
    std::uint32_t v = sdio(k_clock_timeout_reset);
    v |= k_reset_all;
    sdio(k_clock_timeout_reset) = v;
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        if ((sdio(k_clock_timeout_reset) & k_reset_all) == 0u)
        {
            return;
        }
    }
}

void soft_reset_dat()
{
    std::uint32_t v = sdio(k_clock_timeout_reset);
    v |= k_reset_dat;
    sdio(k_clock_timeout_reset) = v;
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        if ((sdio(k_clock_timeout_reset) & k_reset_dat) == 0u)
        {
            return;
        }
    }
}

void soft_reset_cmd_dat()
{
    std::uint32_t v = sdio(k_clock_timeout_reset);
    v |= k_reset_cmd | k_reset_dat;
    sdio(k_clock_timeout_reset) = v;
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        if ((sdio(k_clock_timeout_reset) & (k_reset_cmd | k_reset_dat)) == 0u)
        {
            return;
        }
    }
}

void clear_interrupts()
{
    sdio(k_int_status) = 0xFFFFFFFFu;
    g_latched_int = 0;
}

std::uint32_t make_clock_reg(std::uint32_t divisor, bool sd_enable)
{
    std::uint32_t clk = k_clk_int_en | ((divisor & 0xFFu) << 8);
    if (sd_enable)
    {
        clk |= k_clk_sd_en;
    }
    return clk | (k_timeout_ctrl << 16);
}

bool set_sd_clock_hz(std::uint32_t target_hz)
{
    // Disable SD clock while changing divisor.
    sdio(k_clock_timeout_reset) = make_clock_reg(0, false);

    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        if ((sdio(k_clock_timeout_reset) & k_clk_int_stable) != 0u)
        {
            break;
        }
    }
    if ((sdio(k_clock_timeout_reset) & k_clk_int_stable) == 0u)
    {
        return false;
    }

    std::uint32_t divisor = 0;
    if (target_hz < g_base_clock_hz)
    {
        // SDHCI 2.0: SDCLK = base / (2 * divisor), divisor in 1..255.
        divisor = (g_base_clock_hz + (2u * target_hz) - 1u) / (2u * target_hz);
        if (divisor > 0xFFu)
        {
            divisor = 0xFFu;
        }
        if (divisor == 0u)
        {
            divisor = 1u;
        }
    }

    sdio(k_clock_timeout_reset) = make_clock_reg(divisor, false);
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        if ((sdio(k_clock_timeout_reset) & k_clk_int_stable) != 0u)
        {
            break;
        }
    }
    if ((sdio(k_clock_timeout_reset) & k_clk_int_stable) == 0u)
    {
        return false;
    }

    sdio(k_clock_timeout_reset) = make_clock_reg(divisor, true);
    delay_ms(2);
    return true;
}

bool bring_up_host()
{
    g_msos_sdio_debug_stage = 1;
    enable_host_clocks();
    g_msos_sdio_debug_stage = 2;
    configure_mio();
    g_msos_sdio_debug_stage = 3;
    // Prefer CMD/DAT reset over Reset-All so FSBL/u-boot clocking survives.
    soft_reset_cmd_dat();
    if ((sdio(k_clock_timeout_reset) & (k_reset_cmd | k_reset_dat | k_reset_all)) != 0u)
    {
        soft_reset_all();
    }

    // Base clock from Capabilities (MHz); fall back if the field is zero.
    const std::uint32_t caps = sdio(k_capabilities);
    std::uint32_t mhz = (caps & k_cap_base_clock_mask) >> k_cap_base_clock_shift;
    if (mhz == 0u)
    {
        mhz = k_default_base_clock_mhz;
    }
    g_base_clock_hz = mhz * 1000000u;
    g_msos_sdio_debug_stage = 4;

    // Power on 3.3 V; 1-bit bus. If MIO CD says present but Present State
    // does not, enable CD test mode so the host accepts commands.
    std::uint32_t host_ctrl = 0;
    if (mio_cd_inserted() && !present_state_card_inserted())
    {
        host_ctrl = k_host_cd_test_enable | k_host_cd_test_level;
    }
    sdio(k_host_power) = (k_power_on330 << 8) | host_ctrl;
    delay_ms(2);

    g_msos_sdio_debug_stage = 5;
    if (!set_sd_clock_hz(k_ident_clock_hz))
    {
        g_msos_sdio_debug_stage = 50;
        return false;
    }

    sdio(k_int_status_en) = k_int_status_enable_mask;
    clear_interrupts();
    arm_sdio_irq();

    // Clear sticky CMD/DAT state left by a prior failed attempt.
    soft_reset_cmd_dat();
    clear_interrupts();

    g_host_ready = true;
    g_msos_sdio_debug_stage = 6;
    return true;
}

::hephaestus::hal::sdio_error map_interrupt_errors(std::uint32_t status, bool is_write)
{
    if ((status & k_int_cmd_timeout) != 0u || (status & k_int_data_timeout) != 0u)
    {
        return ::hephaestus::hal::sdio_error::timeout;
    }
    if ((status & k_int_cmd_crc) != 0u || (status & k_int_data_crc) != 0u)
    {
        return is_write ? ::hephaestus::hal::sdio_error::write_error
                        : ::hephaestus::hal::sdio_error::crc_fail;
    }
    if ((status & k_int_data_end_bit) != 0u)
    {
        return is_write ? ::hephaestus::hal::sdio_error::write_error
                        : ::hephaestus::hal::sdio_error::read_error;
    }
    if ((status & k_int_cmd_end_bit) != 0u || (status & k_int_cmd_index) != 0u)
    {
        return ::hephaestus::hal::sdio_error::bus_error;
    }
    if ((status & k_int_error) != 0u)
    {
        return ::hephaestus::hal::sdio_error::bus_error;
    }
    return ::hephaestus::hal::sdio_error::ok;
}

bool wait_inhibit_clear(bool wait_dat)
{
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        const std::uint32_t ps = sdio(k_present_state);
        if ((ps & k_ps_cmd_inhibit) != 0u)
        {
            continue;
        }
        if (wait_dat && ((ps & k_ps_dat_inhibit) != 0u))
        {
            continue;
        }
        return true;
    }
    return false;
}

::hephaestus::hal::sdio_error send_command(std::uint32_t index, std::uint32_t arg,
                                        std::uint32_t cmd_flags, std::uint32_t xfer_mode,
                                        bool wait_dat)
{
    if (!wait_inhibit_clear(wait_dat))
    {
        return ::hephaestus::hal::sdio_error::bus_error;
    }

    clear_interrupts();
    sdio(k_argument) = arg;

    const std::uint32_t cmd = ((index & 0x3Fu) << 8) | (cmd_flags & 0xFFu);
    sdio(k_xfer_mode_cmd) = (cmd << 16) | (xfer_mode & 0xFFFFu);

    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        const std::uint32_t status = take_latched_or_live();
        if ((status & k_int_error) != 0u)
        {
            // R3 (OCR) has no CRC — tolerate command CRC on ACMD41.
            if (index == k_acmd41 && (status & k_int_cmd_crc) != 0u &&
                (status & (k_int_cmd_timeout | k_int_cmd_end_bit | k_int_cmd_index)) == 0u)
            {
                consume_int_bits(status);
                return ::hephaestus::hal::sdio_error::ok;
            }
            const ::hephaestus::hal::sdio_error err = map_interrupt_errors(status, false);
            consume_int_bits(status);
            return err;
        }
        if ((status & k_int_cmd_complete) != 0u)
        {
            consume_int_bits(k_int_cmd_complete);
            return ::hephaestus::hal::sdio_error::ok;
        }
    }
    return ::hephaestus::hal::sdio_error::timeout;
}

::hephaestus::hal::sdio_error send_app_command(std::uint32_t rca, std::uint32_t acmd_index,
                                            std::uint32_t arg, std::uint32_t cmd_flags)
{
    const std::uint32_t app_flags = k_cmd_resp_short | k_cmd_crc | k_cmd_index;
    ::hephaestus::hal::sdio_error err = send_command(k_cmd55, rca << 16, app_flags, 0, false);
    if (err != ::hephaestus::hal::sdio_error::ok)
    {
        return err;
    }
    return send_command(acmd_index, arg, cmd_flags, 0, false);
}


void read_long_response_as_csd(std::uint32_t csd[4])
{
    // SDHCI stores R2 as response[127:8] across RESP0..3; rebuild CSD[127:0].
    const std::uint32_t r0 = sdio(k_response0);
    const std::uint32_t r1 = sdio(k_response1);
    const std::uint32_t r2 = sdio(k_response2);
    const std::uint32_t r3 = sdio(k_response3);
    csd[0] = (r3 << 8) | (r2 >> 24);
    csd[1] = (r2 << 8) | (r1 >> 24);
    csd[2] = (r1 << 8) | (r0 >> 24);
    csd[3] = (r0 << 8);
}

::hephaestus::hal::sdio_error wait_dat0_ready()
{
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        if ((sdio(k_present_state) & k_ps_dat0_level) != 0u)
        {
            return ::hephaestus::hal::sdio_error::ok;
        }
    }
    return ::hephaestus::hal::sdio_error::timeout;
}

::hephaestus::hal::sdio_error wait_transfer_complete(bool is_write)
{
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        const std::uint32_t status = take_latched_or_live();
        if ((status & k_int_error) != 0u)
        {
            const ::hephaestus::hal::sdio_error err = map_interrupt_errors(status, is_write);
            clear_interrupts();
            g_latched_int = 0;
            soft_reset_dat();
            return err;
        }
        if ((status & k_int_xfer_complete) != 0u)
        {
            consume_int_bits(k_int_xfer_complete);
            return ::hephaestus::hal::sdio_error::ok;
        }
    }
    soft_reset_dat();
    return ::hephaestus::hal::sdio_error::timeout;
}

::hephaestus::hal::sdio_error read_buffer_block(std::uint8_t* buf)
{
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        const std::uint32_t status = sdio(k_int_status);
        if ((status & k_int_error) != 0u)
        {
            const ::hephaestus::hal::sdio_error err = map_interrupt_errors(status, false);
            clear_interrupts();
            soft_reset_dat();
            return err;
        }
        if ((status & k_int_buf_read_ready) != 0u ||
            (sdio(k_present_state) & k_ps_buf_read_ready) != 0u)
        {
            sdio(k_int_status) = k_int_buf_read_ready;
            break;
        }
        if (i + 1u == k_poll_timeout)
        {
            soft_reset_dat();
            return ::hephaestus::hal::sdio_error::timeout;
        }
    }

    for (std::uint32_t w = 0; w < k_words_per_block; ++w)
    {
        const std::uint32_t word = sdio(k_buffer);
        const std::uint32_t offset = w * 4u;
        buf[offset + 0] = static_cast<std::uint8_t>(word & 0xFFu);
        buf[offset + 1] = static_cast<std::uint8_t>((word >> 8) & 0xFFu);
        buf[offset + 2] = static_cast<std::uint8_t>((word >> 16) & 0xFFu);
        buf[offset + 3] = static_cast<std::uint8_t>((word >> 24) & 0xFFu);
    }
    return ::hephaestus::hal::sdio_error::ok;
}

::hephaestus::hal::sdio_error write_buffer_block(const std::uint8_t* buf)
{
    for (std::uint32_t i = 0; i < k_poll_timeout; ++i)
    {
        const std::uint32_t status = sdio(k_int_status);
        if ((status & k_int_error) != 0u)
        {
            const ::hephaestus::hal::sdio_error err = map_interrupt_errors(status, true);
            clear_interrupts();
            soft_reset_dat();
            return err;
        }
        if ((status & k_int_buf_write_ready) != 0u ||
            (sdio(k_present_state) & k_ps_buf_write_ready) != 0u)
        {
            sdio(k_int_status) = k_int_buf_write_ready;
            break;
        }
        if (i + 1u == k_poll_timeout)
        {
            soft_reset_dat();
            return ::hephaestus::hal::sdio_error::timeout;
        }
    }

    for (std::uint32_t w = 0; w < k_words_per_block; ++w)
    {
        const std::uint32_t offset = w * 4u;
        const std::uint32_t word = static_cast<std::uint32_t>(buf[offset + 0]) |
                                   (static_cast<std::uint32_t>(buf[offset + 1]) << 8) |
                                   (static_cast<std::uint32_t>(buf[offset + 2]) << 16) |
                                   (static_cast<std::uint32_t>(buf[offset + 3]) << 24);
        sdio(k_buffer) = word;
    }
    return ::hephaestus::hal::sdio_error::ok;
}


void set_block_params(std::uint32_t block_count)
{
    sdio(k_blk_size_count) = (block_count << 16) | k_block_size;
}

class zynq_sdio_host final : public ::hephaestus::hal::sd_host
{
public:
    [[nodiscard]] ::hephaestus::hal::sdio_error send_command(std::uint8_t index, std::uint32_t arg,
                                                    ::hephaestus::hal::sd_response_type resp) noexcept override
    {
        std::uint32_t flags = k_cmd_resp_none;
        bool wait_dat = false;
        if (resp == ::hephaestus::hal::sd_response_type::long_r)
        {
            flags = k_cmd_resp_long | k_cmd_crc;
        }
        else if (resp == ::hephaestus::hal::sd_response_type::r3)
        {
            flags = k_cmd_resp_short;
        }
        else if (resp != ::hephaestus::hal::sd_response_type::none)
        {
            flags = k_cmd_resp_short | k_cmd_crc | k_cmd_index;
            if (index == 7u || index == 12u)
            {
                flags = k_cmd_resp_short_busy | k_cmd_crc | k_cmd_index;
                wait_dat = true;
            }
        }

        std::uint32_t xfer = 0;
        if (m_data_armed && (index == 17u || index == 18u || index == 24u || index == 25u))
        {
            flags |= k_cmd_data;
            xfer = m_pending_xfer;
            wait_dat = true;
            m_data_armed = false;
        }

        const ::hephaestus::hal::sdio_error err = ::send_command(index, arg, flags, xfer, wait_dat);
        if (err != ::hephaestus::hal::sdio_error::ok)
        {
            return (err);
        }

        if (index == 3u)
        {
            m_rca = (sdio(k_response0) >> 16) & 0xFFFFu;
        }
        if (index == 7u)
        {
            m_rca = (arg >> 16) & 0xFFFFu;
            const ::hephaestus::hal::sdio_error w = wait_dat0_ready();
            if (w != ::hephaestus::hal::sdio_error::ok)
            {
                return (w);
            }
        }
        if (resp == ::hephaestus::hal::sd_response_type::long_r)
        {
            read_long_response_as_csd(m_long_resp);
            m_long_valid = true;
        }
        else
        {
            m_long_valid = false;
        }
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] std::uint32_t response(std::uint8_t word_index) const noexcept override
    {
        if (m_long_valid && word_index < 4u)
        {
            return m_long_resp[word_index];
        }
        if (word_index == 0u)
        {
            return sdio(k_response0);
        }
        return 0;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error set_data_clock() noexcept override
    {
        // Prefer 4-bit; fall back to 1-bit (prior card_init behaviour).
        const ::hephaestus::hal::sdio_error acmd =
            send_app_command(m_rca, k_acmd6, 2u, k_cmd_resp_short | k_cmd_crc | k_cmd_index);
        {
            std::uint32_t host_pwr = sdio(k_host_power);
            const std::uint32_t cd_bits =
                host_pwr & (k_host_cd_test_enable | k_host_cd_test_level);
            std::uint32_t host_ctrl = cd_bits;
            if (acmd == ::hephaestus::hal::sdio_error::ok)
            {
                host_ctrl |= k_host_ctrl4_bit;
            }
            sdio(k_host_power) = (k_power_on330 << 8) | host_ctrl;
        }
        if (!set_sd_clock_hz(k_data_clock_hz))
        {
            return ::hephaestus::hal::sdio_error::bus_error;
        }
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error begin_read_transfer(std::uint32_t byte_count) noexcept override
    {
        const std::uint32_t blocks = byte_count / k_block_size;
        set_block_params(blocks == 0u ? 1u : blocks);
        // Protocol owns CMD12; do not arm Auto CMD12 (matches F407/H743 seam).
        m_pending_xfer = k_trns_blk_cnt_en | k_trns_read;
        if (blocks > 1u)
        {
            m_pending_xfer |= k_trns_multi;
        }
        m_data_armed = true;
        m_is_write = false;
        m_block_count = blocks == 0u ? 1u : blocks;
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error complete_read_transfer(std::uint8_t* buf,
                                                              std::uint32_t block_count) noexcept override
    {
        for (std::uint32_t b = 0; b < block_count; ++b)
        {
            const ::hephaestus::hal::sdio_error err = read_buffer_block(buf + b * k_block_size);
            if (err != ::hephaestus::hal::sdio_error::ok)
            {
                soft_reset_dat();
                return (err);
            }
        }
        return (wait_transfer_complete(false));
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error begin_write_transfer(std::uint32_t byte_count) noexcept override
    {
        const std::uint32_t blocks = byte_count / k_block_size;
        set_block_params(blocks == 0u ? 1u : blocks);
        m_pending_xfer = k_trns_blk_cnt_en;
        if (blocks > 1u)
        {
            m_pending_xfer |= k_trns_multi;
        }
        m_data_armed = true;
        m_is_write = true;
        m_block_count = blocks == 0u ? 1u : blocks;
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error
    complete_write_transfer(const std::uint8_t* buf, std::uint32_t block_count) noexcept override
    {
        for (std::uint32_t b = 0; b < block_count; ++b)
        {
            const ::hephaestus::hal::sdio_error err = write_buffer_block(buf + b * k_block_size);
            if (err != ::hephaestus::hal::sdio_error::ok)
            {
                soft_reset_dat();
                return (err);
            }
        }
        return (wait_transfer_complete(true));
    }

    void finish_transfer() noexcept override
    {
        // Single-block reads previously settled DAT0 here (transfer_blocks path).
        if (!m_is_write)
        {
            (void)wait_dat0_ready();
        }
        m_data_armed = false;
        m_pending_xfer = 0;
    }

    void abort_transfer() noexcept override
    {
        soft_reset_dat();
        m_data_armed = false;
        m_pending_xfer = 0;
    }

private:
    std::uint32_t m_rca = 0;
    std::uint32_t m_pending_xfer = 0;
    std::uint32_t m_block_count = 0;
    std::uint32_t m_long_resp[4] = {};
    bool m_long_valid = false;
    bool m_data_armed = false;
    bool m_is_write = false;
};

zynq_sdio_host g_host{};

} // namespace

namespace hephaestus
{
namespace hal
{
sdio_error sdio_hw_bringup() noexcept
{
    g_msos_sdio_debug_stage = 0;
    g_card_present = false;
    g_card_info = {};
    g_host_ready = false;

    if (!bring_up_host())
    {
        return sdio_error::bus_error;
    }

    if (!hardware_card_inserted())
    {
        g_msos_sdio_debug_stage = 7;
        return sdio_error::no_card;
    }
    return sdio_error::ok;
}

sd_host& sdio_hw_host() noexcept
{
    return g_host;
}

void sdio_hw_set_card_info(const sdio_card_info& info, const bool present) noexcept
{
    g_card_info = info;
    g_card_present = present;
    if (present)
    {
        g_msos_sdio_debug_stage = 40;
    }
}

bool sdio_hw_card_inserted() noexcept
{
    return hardware_card_inserted();
}

// ── mode ─────────────────────────────────────────────────────
void sdio_set_transfer_mode(sdio_transfer_mode mode)
{
    // Remembered for a future DMA phase; Path A transfers always poll.
    g_mode = mode;
}

sdio_transfer_mode sdio_get_transfer_mode()
{
    return g_mode;
}

std::uint32_t sdio_dma_fallback_count()
{
    return g_dma_fallback;
}

void sdio_hw_note_dma_fallback() noexcept
{
    ++g_dma_fallback;
}

sdio_error sdio_hw_idma_read_block(std::uint32_t /*addr*/, std::uint8_t* /*buf*/) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_idma_write_block(std::uint32_t /*addr*/,
                                    const std::uint8_t* /*buf*/) noexcept
{
    return sdio_error::unsupported;
}

// ── isr ──────────────────────────────────────────────────────
bool sdio_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    if (!g_irq_on || gic_id != k_sdio0_gic)
    {
        return false;
    }
    const std::uint32_t st = sdio(k_int_status);
    if (st == 0u)
    {
        return false;
    }
    sdio(k_int_status) = st; // W1C
    g_latched_int |= st;
    return true;
}

} // namespace hal
} // namespace hephaestus
