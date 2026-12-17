// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// NUCLEO-F746ZG Ethernet qualification image (RAM-loaded). Brings up the on-board LAN8742A
// over RMII with drivers::stm32_eth and the clause 22 PHY helpers, then answers ARP, ICMP echo
// and UDP echo (port 7) for HEPH_ETH_SECONDS while the host drives traffic
// (tools/run_stm32f746_eth.py). The host's own sockets are the independent observation; this
// image reports its counters and driver statistics at the end.
//
// Identity: the board's existing lease identity (MAC 02:43:48:46:07:46, 192.168.8.112) is
// reused so no new station appears on the LAN. The flash firmware is halted while this runs.
//
// HEPH_ETH_ARENA_SRAM1=1 places descriptors and buffers in cached SRAM1 instead of DTCM, so the
// driver's clean/invalidate path carries the traffic.

#include "common/test_harness.hpp"
#include "hephaestus/drivers/eth_driver.hpp"
#include "hephaestus/drivers/eth_phy.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/uart.hpp"
#include "stm32f746zgt6/soc_env.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <utility>

#ifndef HEPH_ETH_SECONDS
#define HEPH_ETH_SECONDS 60
#endif
#ifndef HEPH_ETH_ARENA_SRAM1
#define HEPH_ETH_ARENA_SRAM1 0
#endif

#if HEPH_ETH_ARENA_SRAM1
#define HEPH_ETH_SECTION
#else
#define HEPH_ETH_SECTION __attribute__((section(".dma_buffers")))
#endif

namespace
{

using namespace hephaestus;
namespace drv = hephaestus::drivers;

constexpr hal::uart_id k_console = hal::uart_id::usart3;
constexpr std::uint8_t k_phy_addr = 0U;
constexpr std::uint32_t k_lan8742a_id = 0x0007C130U; // UM1974 U9; low nibble is the revision.
constexpr std::array<std::uint8_t, 6U> k_mac{0x02U, 0x43U, 0x48U, 0x46U, 0x07U, 0x46U};
constexpr std::array<std::uint8_t, 4U> k_ip{192U, 168U, 8U, 112U};

constexpr std::uint32_t k_tx_count = 4U;
constexpr std::uint32_t k_rx_count = 8U;
HEPH_ETH_SECTION drv::stm32_eth_dma_desc g_tx_descs[k_tx_count];
HEPH_ETH_SECTION drv::stm32_eth_dma_desc g_rx_descs[k_rx_count];
alignas(32) HEPH_ETH_SECTION std::uint8_t g_tx_bufs[k_tx_count][drv::k_stm32_eth_buffer_bytes];
alignas(32) HEPH_ETH_SECTION std::uint8_t g_rx_bufs[k_rx_count][drv::k_stm32_eth_buffer_bytes];

drv::stm32_eth* g_eth = nullptr;
volatile std::uint32_t g_rx_notifications = 0U;

struct counters
{
    std::uint32_t arp_replies{0U};
    std::uint32_t icmp_replies{0U};
    std::uint32_t udp_replies{0U};
    std::uint32_t ignored{0U};
    std::uint32_t send_again{0U};
    std::uint32_t send_errors{0U};
    std::uint32_t max_frame{0U};
};

void on_rx(void* /*arg*/) noexcept
{
    g_rx_notifications = g_rx_notifications + 1U;
}

void init_console() noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::D);
    for (std::uint8_t pin : {std::uint8_t{8U}, std::uint8_t{9U}})
    {
        hal::gpio_config cfg{};
        cfg.port = hal::gpio_port::D;
        cfg.pin = pin;
        cfg.mode = hal::pin_mode::alternate_function;
        cfg.speed = hal::output_speed::very_high;
        cfg.alternate_function = 7U;
        hal::gpio_init(cfg);
    }
    hal::rcc_enable_uart_clock(k_console);
    hal::uart_config cfg{};
    cfg.id = k_console;
    cfg.baud_rate = 115200U;
    hal::uart_init(cfg);
}

void init_rmii_pins() noexcept
{
    // UM1974 Table 11: PA1 REF_CLK, PA2 MDIO, PA7 CRS_DV, PC1 MDC, PC4/PC5 RXD0/1,
    // PG11 TX_EN, PG13 TXD0, PB13 TXD1; all AF11 (DS10916 Table 12).
    hal::rcc_enable_gpio_clock(hal::gpio_port::A);
    hal::rcc_enable_gpio_clock(hal::gpio_port::B);
    hal::rcc_enable_gpio_clock(hal::gpio_port::C);
    hal::rcc_enable_gpio_clock(hal::gpio_port::G);
    constexpr std::pair<hal::gpio_port, std::uint8_t> k_pins[] = {
        {hal::gpio_port::A, 1U},  {hal::gpio_port::A, 2U},  {hal::gpio_port::A, 7U},
        {hal::gpio_port::C, 1U},  {hal::gpio_port::C, 4U},  {hal::gpio_port::C, 5U},
        {hal::gpio_port::G, 11U}, {hal::gpio_port::G, 13U}, {hal::gpio_port::B, 13U},
    };
    for (const auto& [port, pin] : k_pins)
    {
        hal::gpio_config cfg{};
        cfg.port = port;
        cfg.pin = pin;
        cfg.mode = hal::pin_mode::alternate_function;
        cfg.speed = hal::output_speed::very_high;
        cfg.alternate_function = 11U;
        hal::gpio_init(cfg);
    }
}

std::uint16_t be16(const std::uint8_t* p) noexcept
{
    return static_cast<std::uint16_t>((p[0] << 8U) | p[1]);
}

void put16(std::uint8_t* p, std::uint16_t v) noexcept
{
    p[0] = static_cast<std::uint8_t>(v >> 8U);
    p[1] = static_cast<std::uint8_t>(v);
}

std::uint16_t inet_checksum(const std::uint8_t* data, std::size_t len,
                            std::uint32_t seed = 0U) noexcept
{
    std::uint32_t sum = seed;
    for (std::size_t i = 0U; i + 1U < len; i += 2U)
    {
        sum += be16(data + i);
    }
    if ((len & 1U) != 0U)
    {
        sum += static_cast<std::uint32_t>(data[len - 1U]) << 8U;
    }
    while ((sum >> 16U) != 0U)
    {
        sum = (sum & 0xFFFFU) + (sum >> 16U);
    }
    return static_cast<std::uint16_t>(~sum);
}

void swap_eth_header(std::uint8_t* f) noexcept
{
    std::memcpy(f, f + 6U, 6U);
    std::memcpy(f + 6U, k_mac.data(), 6U);
}

void transmit(drv::stm32_eth& eth, const std::uint8_t* frame, std::size_t len, counters& c) noexcept
{
    for (std::uint32_t attempt = 0U; attempt < 1000U; ++attempt)
    {
        const std::int32_t rc = eth.send(frame, len < 60U ? 60U : len);
        if (rc == hal::error::k_ok)
        {
            return;
        }
        if (rc != hal::error::k_again)
        {
            ++c.send_errors;
            return;
        }
        ++c.send_again;
    }
    ++c.send_errors;
}

/// Answer one frame in place. Returns the reply length, or 0 to drop it.
std::size_t respond(std::uint8_t* f, std::size_t len, counters& c) noexcept
{
    if (len < 42U)
    {
        return 0U;
    }
    const std::uint16_t type = be16(f + 12U);
    if (type == 0x0806U && be16(f + 20U) == 1U && std::memcmp(f + 38U, k_ip.data(), 4U) == 0)
    {
        // ARP request for our address (RFC 826): turn it into a reply.
        swap_eth_header(f);
        put16(f + 20U, 2U);
        std::memcpy(f + 32U, f + 22U, 10U); // target <- sender (MAC + IP)
        std::memcpy(f + 22U, k_mac.data(), 6U);
        std::memcpy(f + 28U, k_ip.data(), 4U);
        ++c.arp_replies;
        return 42U;
    }
    if (type != 0x0800U || std::memcmp(f, k_mac.data(), 6U) != 0)
    {
        return 0U;
    }
    std::uint8_t* ip = f + 14U;
    const std::size_t ihl = static_cast<std::size_t>(ip[0] & 0x0FU) * 4U;
    const std::size_t total = be16(ip + 2U);
    // Bound the header and the total length by the frame before any checksum reads them: a
    // short total would make total - ihl wrap and read past g_frame.
    if ((ip[0] >> 4U) != 4U || ihl < 20U || ihl > len - 14U || total < ihl || total > len - 14U ||
        std::memcmp(ip + 16U, k_ip.data(), 4U) != 0 || (be16(ip + 6U) & 0x3FFFU) != 0U ||
        inet_checksum(ip, ihl) != 0U)
    {
        return 0U;
    }
    std::uint8_t* l4 = ip + ihl;
    const std::size_t l4_len = total - ihl;
    if (ip[9] == 1U && l4_len >= 8U && l4[0] == 8U && inet_checksum(l4, l4_len) == 0U)
    {
        // ICMP echo request -> reply (RFC 792).
        l4[0] = 0U;
        put16(l4 + 2U, 0U);
        put16(l4 + 2U, inet_checksum(l4, l4_len));
        ++c.icmp_replies;
    }
    else if (ip[9] == 17U && l4_len >= 8U && be16(l4 + 2U) == 7U)
    {
        // UDP echo (RFC 862): swap ports, keep the payload, recompute the checksum.
        const std::uint16_t sport = be16(l4);
        put16(l4, 7U);
        put16(l4 + 2U, sport);
        put16(l4 + 6U, 0U);
        std::uint32_t pseudo = be16(ip + 12U) + be16(ip + 14U) + be16(ip + 16U) + be16(ip + 18U) +
                               17U + static_cast<std::uint32_t>(l4_len);
        std::uint8_t tmp[4];
        std::memcpy(tmp, ip + 12U, 4U);
        std::memcpy(ip + 12U, ip + 16U, 4U);
        std::memcpy(ip + 16U, tmp, 4U);
        std::uint16_t sum = inet_checksum(l4, l4_len, pseudo);
        put16(l4 + 6U, sum == 0U ? 0xFFFFU : sum);
        ++c.udp_replies;
        swap_eth_header(f);
        put16(ip + 10U, 0U);
        put16(ip + 10U, inet_checksum(ip, ihl));
        return 14U + total;
    }
    else
    {
        ++c.ignored;
        return 0U;
    }
    std::uint8_t tmp[4];
    std::memcpy(tmp, ip + 12U, 4U);
    std::memcpy(ip + 12U, ip + 16U, 4U);
    std::memcpy(ip + 16U, tmp, 4U);
    put16(ip + 10U, 0U);
    put16(ip + 10U, inet_checksum(ip, ihl));
    swap_eth_header(f);
    return 14U + total;
}

alignas(4) std::uint8_t g_frame[drv::k_stm32_eth_buffer_bytes];

} // namespace

extern "C" void eth_irq_handler()
{
    if (g_eth != nullptr)
    {
        [[maybe_unused]] const bool handled = g_eth->handle_irq();
    }
}

int main()
{
    hal::clock_us_init();
    init_console();
    hw_test::suite_runner runner{k_console, HEPH_ETH_ARENA_SRAM1 ? "stm32f746-eth-sram1"
                                                                 : "stm32f746-eth-dtcm"};
    runner.banner("Hephaestus STM32F746 Ethernet qualification");
    init_rmii_pins();

    const drv::stm32_eth_arena arena{g_tx_descs, g_rx_descs, g_tx_bufs,
                                     g_rx_bufs,  k_tx_count, k_rx_count};
    drv::stm32_eth eth{drv::k_stm32f746_eth_desc, soc::env(), arena};
    drv::stm32_eth_config cfg{};
    cfg.mac = k_mac;
    std::int32_t rc = eth.init(cfg);
    runner.metric_i32("eth_init_rc", rc, "rc");
    runner.record("eth-init-rmii", rc == hal::error::k_ok);
    if (rc != hal::error::k_ok)
    {
        [[maybe_unused]] const bool s = runner.summarize();
        for (;;)
        {
        }
    }

    std::uint32_t phy_id = 0U;
    rc = drv::phy_read_id(eth, k_phy_addr, phy_id);
    runner.metric_u32("phy_id", phy_id, "hex");
    runner.record("phy-lan8742a-id",
                  rc == hal::error::k_ok && (phy_id & 0xFFFFFFF0U) == k_lan8742a_id);
    rc = drv::phy_soft_reset(eth, k_phy_addr, *soc::env().clock, 500000U, 100000U);
    runner.record("phy-soft-reset", rc == hal::error::k_ok);
    rc = drv::phy_start_autoneg(eth, k_phy_addr);
    drv::phy_link_status status{};
    const std::uint32_t t_an = hal::clock_us();
    while (rc == hal::error::k_ok && !status.up && (hal::clock_us() - t_an) < 8000000U)
    {
        rc = drv::phy_read_link(eth, k_phy_addr, status);
        soc::env().clock->delay_us(10000U);
    }
    runner.metric_u32("autoneg_ms", (hal::clock_us() - t_an) / 1000U, "ms");
    runner.metric_u32("link_100", status.speed_100 ? 1U : 0U, "bool");
    runner.metric_u32("link_full_duplex", status.full_duplex ? 1U : 0U, "bool");
    runner.record("phy-autoneg-link-up", rc == hal::error::k_ok && status.up);

    rc = eth.set_link(drv::stm32_eth_link{status.speed_100, status.full_duplex});
    g_eth = &eth;
    eth.set_rx_callback(on_rx, nullptr);
    rc = (rc == hal::error::k_ok) ? eth.start() : rc;
    runner.record("eth-start", rc == hal::error::k_ok);
    hw_test::write_str(k_console, "ETH_READY\r\n");

    counters c{};
    const std::uint32_t t_run = hal::clock_us();
    while ((hal::clock_us() - t_run) < static_cast<std::uint32_t>(HEPH_ETH_SECONDS) * 1000000U)
    {
        std::size_t len = 0U;
        const std::int32_t r = eth.recv(g_frame, sizeof(g_frame), len);
        if (r == hal::error::k_ok)
        {
            c.max_frame = (len > c.max_frame) ? static_cast<std::uint32_t>(len) : c.max_frame;
            const std::size_t reply = respond(g_frame, len, c);
            if (reply != 0U)
            {
                transmit(eth, g_frame, reply, c);
            }
        }
        char ch = 0;
        if (hal::uart_try_get_char(k_console, &ch) && ch == 'q')
        {
            break; // Host finished early.
        }
    }

    const drv::stm32_eth_stats st = eth.stats();
    runner.metric_u32("arp_replies", c.arp_replies, "count");
    runner.metric_u32("icmp_replies", c.icmp_replies, "count");
    runner.metric_u32("udp_replies", c.udp_replies, "count");
    runner.metric_u32("ignored_frames", c.ignored, "count");
    runner.metric_u32("max_rx_frame", c.max_frame, "bytes");
    runner.metric_u32("send_again", c.send_again, "count");
    runner.metric_u32("send_errors", c.send_errors, "count");
    runner.metric_u32("rx_irq_notifications", g_rx_notifications, "count");
    runner.metric_u32("stat_tx_frames", st.tx_frames, "count");
    runner.metric_u32("stat_tx_errors", st.tx_errors, "count");
    runner.metric_u32("stat_rx_frames", st.rx_frames, "count");
    runner.metric_u32("stat_rx_errors", st.rx_errors, "count");
    runner.metric_u32("stat_rx_buffer_unavailable", st.rx_buffer_unavailable, "count");
    runner.metric_u32("stat_rx_overflow", st.rx_overflow, "count");
    runner.metric_u32("stat_tx_underflow", st.tx_underflow, "count");
    runner.metric_u32("stat_fatal_bus_errors", st.fatal_bus_errors, "count");
    runner.metric_u32("stat_irqs", st.irqs, "count");
    runner.record("eth-arp-answered", c.arp_replies > 0U);
    runner.record("eth-icmp-answered", c.icmp_replies > 0U);
    runner.record("eth-udp-answered", c.udp_replies > 0U);
    runner.record("eth-rx-irq-path", g_rx_notifications > 0U && st.irqs > 0U);
    runner.record("eth-no-fatal-or-tx-errors", st.fatal_bus_errors == 0U && st.tx_errors == 0U &&
                                                   st.tx_underflow == 0U && c.send_errors == 0U &&
                                                   !eth.is_faulted());

    rc = eth.stop();
    runner.metric_i32("eth_stop_rc", rc, "rc");
    g_eth = nullptr;
    const std::int32_t drc = eth.deinit();
    runner.record("eth-stop-deinit", rc == hal::error::k_ok && drc == hal::error::k_ok);
    [[maybe_unused]] const bool all = runner.summarize();
    for (;;)
    {
        __asm volatile("wfi");
    }
}
