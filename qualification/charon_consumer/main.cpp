// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Qualification consumer: the published Charon v0.2.0 ARM package (prebuilt static archives)
// running on a NUCLEO-F746ZG over the Hephaestus STM32F746 Ethernet driver, consumed only
// through the installed Hephaestus package. RAM image; the flash firmware is halted, not erased.
//
// Stack: Ethernet + ARP + IPv4 + ICMPv4 + UDP + TCP, static IPv4 192.168.8.112/24 (the board's
// existing lease identity, MAC 02:43:48:46:07:46). Services: ICMP echo (Charon), UDP echo :7,
// TCP echo :7 with receive-window backpressure. The host (run_consumer.py) drives the traffic and
// is the independent observer; this image reports Charon, adapter, and driver counters.

#include "charon/arp/arp_layer.hpp"
#include "charon/core/error.hpp"
#include "charon/core/event_bus.hpp"
#include "charon/core/packet_buffer.hpp"
#include "charon/eth/ethernet_layer.hpp"
#include "charon/icmp/icmp_layer.hpp"
#include "charon/ipv4/ipv4_layer.hpp"
#include "charon/netif/address.hpp"
#include "charon/netif/network_interface.hpp"
#include "charon/pal/entropy_source.hpp"
#include "charon/pal/monotonic_clock.hpp"
#include "charon/tcp/tcp_layer.hpp"
#include "charon/udp/udp_layer.hpp"
#include "common/test_harness.hpp"
#include "hephaestus/core/mmio_bus.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/eth_driver.hpp"
#include "hephaestus/drivers/eth_phy.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/rng.hpp"
#include "hephaestus/hal/uart.hpp"
#include "hephaestus_frame_driver.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <span>
#include <type_traits>
#include <utility>

#ifndef CONSUMER_SECONDS
#define CONSUMER_SECONDS 120
#endif

namespace
{

using namespace hephaestus;
namespace drv = hephaestus::drivers;
using charon_consumer::frame_driver_stats;
using charon_consumer::hephaestus_frame_driver;

constexpr const char* k_suite = "charon-v0.2.0-on-hephaestus";
constexpr hal::uart_id k_console = hal::uart_id::usart3;
constexpr std::uint8_t k_phy_addr = 0U;
constexpr std::uint32_t k_lan8742a_id = 0x0007C130U; // UM1974 U9; low nibble is the revision.
constexpr std::array<std::uint8_t, 6U> k_mac{0x02U, 0x43U, 0x48U, 0x46U, 0x07U, 0x46U};
constexpr std::uint16_t k_echo_port = 7U;
constexpr std::uint32_t k_phy_poll_ms = 250U;
constexpr std::uint32_t k_heartbeat_ms = 10000U;
constexpr std::uint32_t k_rx_budget = 8U;

// ── Ethernet arena (DTCM: reachable by the ETH DMA master, never cached) ─────
constexpr std::uint32_t k_tx_count = 8U;
constexpr std::uint32_t k_rx_count = 16U;
__attribute__((section(".dma_buffers"))) drv::stm32_eth_dma_desc g_tx_descs[k_tx_count];
__attribute__((section(".dma_buffers"))) drv::stm32_eth_dma_desc g_rx_descs[k_rx_count];
alignas(32) __attribute__((
    section(".dma_buffers"))) std::uint8_t g_tx_bufs[k_tx_count][drv::k_stm32_eth_buffer_bytes];
alignas(32) __attribute__((
    section(".dma_buffers"))) std::uint8_t g_rx_bufs[k_rx_count][drv::k_stm32_eth_buffer_bytes];

// ── Hephaestus environment from public headers only ──────────────────────────
// Mirrors src/stm32f746zgt6/soc_env.cpp, which is private to the HAL binding.

class primask_irq_guard final : public core::irq_guard_policy
{
public:
    [[nodiscard]] std::uint32_t lock() noexcept override
    {
        std::uint32_t primask = 0U;
        __asm volatile("mrs %0, primask" : "=r"(primask));
        __asm volatile("cpsid i" ::: "memory");
        return primask;
    }

    void unlock(std::uint32_t state) noexcept override
    {
        __asm volatile("msr primask, %0" ::"r"(state) : "memory");
    }
};

class nvic_irq_controller final : public core::irq_controller
{
public:
    void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept override
    {
        constexpr std::uintptr_t k_nvic_ipr = 0xE000E400U; // PM0253 §4.2.7
        if (priority != 0U)
        {
            volatile auto* const ipr = reinterpret_cast<volatile std::uint8_t*>(k_nvic_ipr);
            ipr[irq] = priority;
        }
        constexpr std::uintptr_t k_nvic_iser = 0xE000E100U;
        volatile auto* const reg =
            reinterpret_cast<volatile std::uint32_t*>(k_nvic_iser + (irq / 32U) * 4U);
        *reg = 1U << (irq % 32U);
    }

    void disable_line(std::uint32_t irq) noexcept override
    {
        constexpr std::uintptr_t k_nvic_icer = 0xE000E180U;
        volatile auto* const reg =
            reinterpret_cast<volatile std::uint32_t*>(k_nvic_icer + (irq / 32U) * 4U);
        *reg = 1U << (irq % 32U);
    }
};

/// TIM5 microsecond clock (hal::clock_us) for driver timeouts. delay_us waits on the timer
/// rather than spinning a cycle estimate, and waits one extra tick so the delay is a lower bound.
class tim5_us_clock final : public core::monotonic_clock
{
public:
    [[nodiscard]] std::uint64_t now_us() noexcept override
    {
        const std::uint32_t now = hal::clock_us();
        m_us += static_cast<std::uint32_t>(now - m_last);
        m_last = now;
        return m_us;
    }

    void delay_us(std::uint32_t us) noexcept override
    {
        const std::uint32_t start = hal::clock_us();
        while (static_cast<std::uint32_t>(hal::clock_us() - start) <= us)
        {
        }
    }

private:
    std::uint64_t m_us{0U};
    std::uint32_t m_last{0U};
};

core::direct_mmio_bus g_bus{};
primask_irq_guard g_irq_guard{};
nvic_irq_controller g_irqs{};
drv::cortex_m_barrier_cache_ops g_barriers{};
// PM0253 §4.8: by-address D-cache maintenance for any arena placed outside DTCM.
drv::cortex_m7_dcache_ops g_dcache{g_bus, g_barriers, core::execution_domain::bare_metal};
tim5_us_clock g_us_clock{};
drv::stm32_rcc_clock_gate g_rcc{drv::k_stm32f746_rcc_desc, g_bus,           g_irq_guard,
                                &::system_core_clock,      &::g_apb1_clock, &::g_apb2_clock};

static_assert(std::is_trivially_destructible_v<core::direct_mmio_bus>);
static_assert(std::is_trivially_destructible_v<drv::cortex_m7_dcache_ops>);
static_assert(std::is_trivially_destructible_v<drv::stm32_rcc_clock_gate>);

[[nodiscard]] core::environment make_env() noexcept
{
    return core::environment{&g_bus,
                             &g_irq_guard,
                             &g_irqs,
                             &g_rcc,
                             &g_dcache,
                             &g_us_clock,
                             core::execution_domain::bare_metal};
}

// ── Charon PAL adapters ──────────────────────────────────────────────────────

/// Real elapsed milliseconds from TIM5, with the sub-millisecond remainder carried so the
/// clock never runs fast (charon/pal/monotonic_clock.hpp contract). Polled far more often than
/// the 32-bit microsecond counter wraps (71 min).
class tim5_ms_clock final : public charon::pal::monotonic_clock
{
public:
    void start() noexcept
    {
        m_last_us = hal::clock_us();
    }

    [[nodiscard]] charon::core::timestamp_ms now_ms() const noexcept override
    {
        const std::uint32_t now = hal::clock_us();
        m_rem_us += static_cast<std::uint32_t>(now - m_last_us);
        m_last_us = now;
        m_ms += m_rem_us / 1000U;
        m_rem_us %= 1000U;
        return m_ms;
    }

private:
    mutable std::uint32_t m_last_us{0U};
    mutable std::uint32_t m_rem_us{0U};
    mutable charon::core::timestamp_ms m_ms{0U};
};

/// STM32F746 RNG through hal::rng. If the RNG fails (no 48 MHz clock, seed error), a xorshift
/// stream keeps ISNs and ephemeral ports varying, and the failure is counted and reported.
class rng_entropy final : public charon::pal::entropy_source
{
public:
    void start(bool hw_ok, std::uint32_t seed) noexcept
    {
        m_hw_ok = hw_ok;
        m_state = (seed != 0U) ? seed : 0xA5C39127U;
    }

    [[nodiscard]] charon::core::error fill_bytes(std::span<std::uint8_t> out) noexcept override
    {
        std::size_t i = 0U;
        while (i < out.size())
        {
            std::uint32_t word = 0U;
            if (!m_hw_ok || hal::rng_read(word) != hal::error::k_ok)
            {
                ++m_fallbacks;
                m_state ^= m_state << 13U;
                m_state ^= m_state >> 17U;
                m_state ^= m_state << 5U;
                word = m_state;
            }
            for (std::uint32_t b = 0U; b < 4U && i < out.size(); ++b, ++i)
            {
                out[i] = static_cast<std::uint8_t>(word >> (8U * b));
            }
        }
        return charon::core::error::ok;
    }

    [[nodiscard]] std::uint32_t fallbacks() const noexcept
    {
        return m_fallbacks;
    }

private:
    bool m_hw_ok{false};
    std::uint32_t m_state{0xA5C39127U};
    std::uint32_t m_fallbacks{0U};
};

/// Packet pool wrapper that records the low-water mark and exhaustion events.
class tracking_pool final : public charon::core::packet_allocator
{
public:
    static constexpr std::size_t k_buffer_bytes = 1600U;
    static constexpr std::size_t k_count = 24U;

    [[nodiscard]] charon::core::result<charon::core::packet_buffer*>
    acquire_raw(std::size_t headroom) noexcept override
    {
        charon::core::result<charon::core::packet_buffer*> res = m_pool.acquire_raw(headroom);
        if (!res)
        {
            ++m_exhausted;
            return res;
        }
        const std::size_t avail = m_pool.available();
        m_min_free = (avail < m_min_free) ? avail : m_min_free;
        return res;
    }

    void release_raw(charon::core::packet_buffer* buf) noexcept override
    {
        m_pool.release_raw(buf);
    }

    [[nodiscard]] std::size_t available() const noexcept override
    {
        return m_pool.available();
    }

    [[nodiscard]] std::size_t capacity() const noexcept override
    {
        return m_pool.capacity();
    }

    [[nodiscard]] std::size_t min_free() const noexcept
    {
        return m_min_free;
    }

    [[nodiscard]] std::uint32_t exhausted() const noexcept
    {
        return m_exhausted;
    }

private:
    charon::core::packet_pool<k_buffer_bytes, k_count, 32U> m_pool{};
    std::size_t m_min_free{k_count};
    std::uint32_t m_exhausted{0U};
};

// ── Services ─────────────────────────────────────────────────────────────────

/// RFC 862 UDP echo.
class udp_echo_service final : public charon::udp::datagram_observer
{
public:
    explicit udp_echo_service(charon::udp::udp_layer& udp) noexcept
        : m_udp(udp)
    {
    }

    void on_udp_datagram(const charon::udp::datagram_info& info,
                         std::span<const std::uint8_t> payload) noexcept override
    {
        charon::udp::send_params sp{};
        sp.src_port = info.dst_port;
        sp.dst_ip = info.src_ip;
        sp.dst_port = info.src_port;
        const charon::core::error err = m_udp.send(info.nif, sp, payload);
        if (err == charon::core::error::ok)
        {
            ++m_echoed;
        }
        else
        {
            ++m_errors;
        }
    }

    [[nodiscard]] std::uint32_t echoed() const noexcept
    {
        return m_echoed;
    }

    [[nodiscard]] std::uint32_t errors() const noexcept
    {
        return m_errors;
    }

private:
    charon::udp::udp_layer& m_udp;
    std::uint32_t m_echoed{0U};
    std::uint32_t m_errors{0U};
};

/// RFC 862 TCP echo with backpressure. Bytes go straight back into Charon's TX ring; whatever
/// does not fit is staged and the receive window is closed (set_recv_paused) until the stage
/// drains. Charon delivers no payload while paused and drops buffered out-of-order segments, so
/// the stage only ever has to hold the remainder of one segment.
class tcp_echo_service final : public charon::tcp::tcp_observer
{
public:
    static constexpr std::size_t k_slots = 4U;
    static constexpr std::size_t k_stage_bytes = 4096U;

    struct counters
    {
        std::uint32_t accepted{0U};
        std::uint32_t rejected{0U};
        std::uint32_t completed{0U};
        std::uint32_t aborted{0U};
        std::uint32_t mismatched{0U}; ///< Completed with echoed != received.
        std::uint32_t rx_bytes{0U};
        std::uint32_t tx_bytes{0U};
        std::uint32_t max_conn_bytes{0U};
        std::uint32_t stage_overflow_bytes{0U};
        std::uint32_t max_staged{0U};
        std::uint32_t pauses{0U};
        std::uint32_t resumes{0U};
        std::uint32_t resume_retries{0U};
        std::uint32_t send_errors{0U};
        std::uint32_t close_errors{0U};
        std::uint32_t fin_without_callback{0U};
        std::uint32_t orphan_bytes{0U};
    };

    tcp_echo_service(charon::tcp::tcp_layer& tcp, charon::netif::network_interface& nif) noexcept
        : m_tcp(tcp)
        , m_nif(nif)
    {
    }

    void on_tcp_connected(charon::tcp::connection_handle handle) noexcept override
    {
        slot* s = find(charon::tcp::connection_handle{});
        if (s == nullptr)
        {
            ++m_c.rejected;
            if (m_tcp.abort(m_nif, handle) != charon::core::error::ok)
            {
                ++m_c.close_errors;
            }
            return;
        }
        *s = slot{};
        s->handle = handle;
        ++m_c.accepted;
    }

    void on_tcp_data(charon::tcp::connection_handle handle,
                     std::span<const std::uint8_t> data) noexcept override
    {
        slot* s = find(handle);
        if (s == nullptr)
        {
            m_c.orphan_bytes += static_cast<std::uint32_t>(data.size());
            return;
        }
        s->rx_bytes += static_cast<std::uint32_t>(data.size());
        m_c.rx_bytes += static_cast<std::uint32_t>(data.size());
        std::size_t taken = 0U;
        if (s->staged == 0U)
        {
            taken = send_some(*s, data);
        }
        const std::span<const std::uint8_t> rest = data.subspan(taken);
        const std::size_t space = k_stage_bytes - s->staged;
        const std::size_t copy = (rest.size() < space) ? rest.size() : space;
        if (copy > 0U)
        {
            std::memcpy(s->stage.data() + s->staged, rest.data(), copy);
            s->staged += copy;
        }
        m_c.stage_overflow_bytes += static_cast<std::uint32_t>(rest.size() - copy);
        const auto staged = static_cast<std::uint32_t>(s->staged);
        m_c.max_staged = (staged > m_c.max_staged) ? staged : m_c.max_staged;
        if (s->staged > 0U && !s->paused)
        {
            if (m_tcp.set_recv_paused(m_nif, handle, true) == charon::core::error::ok)
            {
                s->paused = true;
                ++m_c.pauses;
            }
        }
    }

    void on_tcp_closed(charon::tcp::connection_handle handle,
                       charon::core::error reason) noexcept override
    {
        slot* s = find(handle);
        if (s == nullptr)
        {
            return;
        }
        if (reason == charon::core::error::ok)
        {
            s->peer_closed = true; // Flush the stage in service(), then close.
            return;
        }
        ++m_c.aborted;
        *s = slot{};
    }

    /// Drain stages, reopen windows, and close connections the peer has finished.
    void service() noexcept
    {
        for (slot& s : m_slots)
        {
            if (!s.handle.valid())
            {
                continue;
            }
            const charon::tcp::tcp_state state = m_tcp.state_of(s.handle);
            if (state == charon::tcp::tcp_state::closed)
            {
                ++m_c.aborted;
                s = slot{};
                continue;
            }
            if (!s.peer_closed && state == charon::tcp::tcp_state::close_wait)
            {
                // Charon v0.2.0 skips on_tcp_closed(ok) when the ACK for the FIN fails to send.
                ++m_c.fin_without_callback;
                s.peer_closed = true;
            }
            if (s.staged > 0U)
            {
                const std::size_t n =
                    send_some(s, std::span<const std::uint8_t>(s.stage.data(), s.staged));
                if (n > 0U && n < s.staged)
                {
                    std::memmove(s.stage.data(), s.stage.data() + n, s.staged - n);
                }
                s.staged -= n;
            }
            if (s.paused && s.staged == 0U)
            {
                if (m_tcp.set_recv_paused(m_nif, s.handle, false) == charon::core::error::ok)
                {
                    s.paused = false;
                    ++m_c.resumes;
                }
                else
                {
                    ++m_c.resume_retries;
                }
            }
            if (s.peer_closed && s.staged == 0U)
            {
                const charon::core::error err = m_tcp.close(m_nif, s.handle);
                if (err != charon::core::error::ok && err != charon::core::error::not_found)
                {
                    ++m_c.close_errors; // FIN is queued; Charon's RTO retries it.
                }
                ++m_c.completed;
                if (s.tx_bytes != s.rx_bytes)
                {
                    ++m_c.mismatched;
                }
                m_c.max_conn_bytes =
                    (s.rx_bytes > m_c.max_conn_bytes) ? s.rx_bytes : m_c.max_conn_bytes;
                s = slot{};
            }
        }
    }

    [[nodiscard]] const counters& stats() const noexcept
    {
        return m_c;
    }

private:
    struct slot
    {
        charon::tcp::connection_handle handle{};
        std::array<std::uint8_t, k_stage_bytes> stage{};
        std::size_t staged{0U};
        std::uint32_t rx_bytes{0U};
        std::uint32_t tx_bytes{0U};
        bool paused{false};
        bool peer_closed{false};
    };

    [[nodiscard]] slot* find(charon::tcp::connection_handle handle) noexcept
    {
        for (slot& s : m_slots)
        {
            if (s.handle == handle)
            {
                return &s;
            }
        }
        return nullptr;
    }

    [[nodiscard]] std::size_t send_some(slot& s, std::span<const std::uint8_t> data) noexcept
    {
        const charon::core::result<std::size_t> sent = m_tcp.send(m_nif, s.handle, data);
        if (!sent)
        {
            if (sent.err() != charon::core::error::would_block)
            {
                ++m_c.send_errors;
            }
            return 0U;
        }
        const std::size_t n = sent.value();
        s.tx_bytes += static_cast<std::uint32_t>(n);
        m_c.tx_bytes += static_cast<std::uint32_t>(n);
        return n;
    }

    charon::tcp::tcp_layer& m_tcp;
    charon::netif::network_interface& m_nif;
    std::array<slot, k_slots> m_slots{};
    counters m_c{};
};

/// Static storage constructed in place once: no heap, no atexit registration, no static-init
/// order dependency on system_init.
template <typename T>
class static_instance
{
public:
    template <typename... Args>
    T& emplace(Args&&... args) noexcept
    {
        return *::new (static_cast<void*>(m_storage)) T(std::forward<Args>(args)...);
    }

private:
    alignas(T) unsigned char m_storage[sizeof(T)];
};

// ── Board helpers ────────────────────────────────────────────────────────────

drv::stm32_eth* g_eth = nullptr;
volatile std::uint32_t g_rx_notifications = 0U;
volatile std::uint32_t g_unhandled_irqs = 0U;

void on_rx_ready(void* /*arg*/) noexcept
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

// ── Stack high-water mark (linker_ram.ld: _stack_size bytes below _estack, in DTCM) ──
extern "C" std::uint32_t _estack[];
extern "C" char _stack_size[];
constexpr std::uint32_t k_stack_paint = 0xC0FFEE11U;

[[nodiscard]] std::uint32_t* stack_floor() noexcept
{
    const auto size = reinterpret_cast<std::uintptr_t>(_stack_size);
    return reinterpret_cast<std::uint32_t*>(reinterpret_cast<std::uintptr_t>(_estack) - size);
}

__attribute__((noinline)) void paint_stack() noexcept
{
    std::uintptr_t sp = 0U;
    __asm volatile("mov %0, sp" : "=r"(sp));
    volatile std::uint32_t* p = stack_floor();
    // Leave 256 bytes below the live frame untouched.
    while (reinterpret_cast<std::uintptr_t>(p) + 256U < sp)
    {
        *p++ = k_stack_paint;
    }
}

[[nodiscard]] std::uint32_t stack_used_bytes() noexcept
{
    const volatile std::uint32_t* p = stack_floor();
    const volatile std::uint32_t* const top = _estack;
    while (p < top && *p == k_stack_paint)
    {
        ++p;
    }
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(top) -
                                      reinterpret_cast<std::uintptr_t>(p));
}

// ── Charon stack objects ─────────────────────────────────────────────────────

struct charon_stack
{
    tracking_pool pool{};
    charon::core::event_bus<4U, 16U> bus{};
    charon::netif::network_interface nif;
    charon::eth::ethernet_layer eth{};
    charon::arp::arp_layer arp;
    charon::ipv4::ipv4_layer ipv4;
    charon::icmp::icmp_layer icmp;
    charon::udp::udp_layer udp;
    charon::tcp::tcp_layer tcp;
    udp_echo_service udp_echo;
    tcp_echo_service tcp_echo;

    charon_stack(charon::pal::frame_driver& driver, charon::pal::monotonic_clock& clk,
                 charon::pal::entropy_source& rng, charon::tcp::tcp_config tcp_cfg) noexcept
        : nif(0U, {driver, pool, bus})
        , arp({eth, bus, clk})
        , ipv4({eth, arp})
        , icmp(ipv4)
        , udp({ipv4, &rng})
        , tcp({ipv4, clk, &rng}, tcp_cfg)
        , udp_echo(udp)
        , tcp_echo(tcp, nif)
    {
    }

    charon_stack(const charon_stack&) = delete;
    charon_stack& operator=(const charon_stack&) = delete;
    charon_stack(charon_stack&&) = delete;
    charon_stack& operator=(charon_stack&&) = delete;

    /// Register handlers, apply the static address, open the echo endpoints.
    [[nodiscard]] charon::core::error wire() noexcept
    {
        using charon::core::error;
        const charon::netif::ipv4_config cfg{
            charon::netif::ipv4_address::from_octets(192U, 168U, 8U, 112U),
            charon::netif::ipv4_address::from_octets(255U, 255U, 255U, 0U),
            charon::netif::ipv4_address::from_octets(192U, 168U, 8U, 1U),
        };
        const error steps[] = {
            nif.set_ipv4_config(cfg),
            eth.register_handler(charon::eth::ethertype::arp, arp),
            eth.register_handler(charon::eth::ethertype::ipv4, ipv4),
            ipv4.register_handler(charon::ipv4::protocol::icmp, icmp),
            ipv4.register_handler(charon::ipv4::protocol::udp, udp),
            ipv4.register_handler(charon::ipv4::protocol::tcp, tcp),
        };
        for (const error e : steps)
        {
            if (e != error::ok)
            {
                return e;
            }
        }
        const charon::core::result<std::uint16_t> bound =
            udp.bind({k_echo_port, charon::netif::ipv4_address::any(), udp_echo});
        if (!bound)
        {
            return bound.err();
        }
        const charon::core::result<charon::tcp::connection_handle> listener =
            tcp.listen({k_echo_port, tcp_echo});
        if (!listener)
        {
            return listener.err();
        }
        return error::ok;
    }
};

struct loop_counters
{
    std::uint32_t polls{0U};
    std::uint32_t rx_poll_errors{0U};   ///< poll_rx other than would_block (pool/driver).
    std::uint32_t stack_rx_rejects{0U}; ///< on_rx != ok (filtered, unsupported, malformed).
    std::uint32_t arp_service_errors{0U};
    std::uint32_t tcp_service_errors{0U};
    std::uint32_t link_poll_errors{0U};
    std::uint32_t phy_read_errors{0U};
    std::uint32_t link_changes{0U};
    std::uint32_t set_link_errors{0U};
};

tim5_ms_clock g_ms_clock{};
rng_entropy g_entropy{};

} // namespace

extern "C" void eth_irq_handler()
{
    if (g_eth != nullptr && !g_eth->handle_irq())
    {
        g_unhandled_irqs = g_unhandled_irqs + 1U;
    }
}

int main()
{
    paint_stack();
    hal::clock_us_init();
    init_console();
    hw_test::suite_runner runner{k_console, k_suite};
    runner.banner("Charon v0.2.0 (published ARM package) on Hephaestus stm32_eth, NUCLEO-F746ZG");
    runner.metric_u32("sysclk_hz", ::system_core_clock, "Hz");
    runner.metric_u32("consumer_seconds", static_cast<std::uint32_t>(CONSUMER_SECONDS), "s");

    // RNG for Charon ISNs and ephemeral ports.
    const std::int32_t rng_rc = hal::rng_init();
    runner.metric_i32("rng_init_rc", rng_rc, "rc");
    g_entropy.start(rng_rc == hal::error::k_ok, hal::clock_us() ^ 0x07460746U);

    init_rmii_pins();
    const drv::stm32_eth_arena arena{g_tx_descs, g_rx_descs, g_tx_bufs,
                                     g_rx_bufs,  k_tx_count, k_rx_count};
    static core::environment env = make_env();
    runner.record("heph-env-complete", env.is_complete());
    static drv::stm32_eth eth{drv::k_stm32f746_eth_desc, env, arena};
    drv::stm32_eth_config cfg{};
    cfg.mac = k_mac;
    cfg.rx_checksum_offload = false;
    cfg.tx_checksum_insertion = false;
    std::int32_t rc = eth.init(cfg);
    runner.metric_i32("eth_init_rc", rc, "rc");
    runner.record("eth-init-rmii", rc == hal::error::k_ok);
    if (rc != hal::error::k_ok)
    {
        [[maybe_unused]] const bool all = runner.summarize();
        for (;;)
        {
            __asm volatile("wfi");
        }
    }

    std::uint32_t phy_id = 0U;
    rc = drv::phy_read_id(eth, k_phy_addr, phy_id);
    runner.metric_u32("phy_id", phy_id, "hex");
    runner.record("phy-lan8742a-id",
                  rc == hal::error::k_ok && (phy_id & 0xFFFFFFF0U) == k_lan8742a_id);
    rc = drv::phy_soft_reset(eth, k_phy_addr, g_us_clock, 500000U, 100000U);
    runner.record("phy-soft-reset", rc == hal::error::k_ok);
    rc = drv::phy_start_autoneg(eth, k_phy_addr);
    drv::phy_link_status status{};
    const std::uint32_t t_an = hal::clock_us();
    while (rc == hal::error::k_ok && !status.up && (hal::clock_us() - t_an) < 8000000U)
    {
        rc = drv::phy_read_link(eth, k_phy_addr, status);
        g_us_clock.delay_us(10000U);
    }
    runner.metric_u32("autoneg_ms", (hal::clock_us() - t_an) / 1000U, "ms");
    runner.metric_u32("link_100", status.speed_100 ? 1U : 0U, "bool");
    runner.metric_u32("link_full_duplex", status.full_duplex ? 1U : 0U, "bool");
    runner.record("phy-autoneg-link-up", rc == hal::error::k_ok && status.up);

    rc = eth.set_link(drv::stm32_eth_link{status.speed_100, status.full_duplex});
    g_eth = &eth;
    eth.set_rx_callback(on_rx_ready, nullptr);
    rc = (rc == hal::error::k_ok) ? eth.start() : rc;
    runner.metric_i32("eth_start_rc", rc, "rc");
    runner.record("eth-start", rc == hal::error::k_ok);

    // ── Charon ──
    g_ms_clock.start();
    static static_instance<hephaestus_frame_driver> driver_storage;
    hephaestus_frame_driver& driver = driver_storage.emplace(eth);
    driver.set_link_up(status.up);
    charon::tcp::tcp_config tcp_cfg{};
    tcp_cfg.time_wait_ms = 2000U; // Same as Charon's own F746 harness; host closes first anyway.
    static static_instance<charon_stack> stack_storage;
    charon_stack& st = stack_storage.emplace(driver, g_ms_clock, g_entropy, tcp_cfg);
    const charon::core::error wire_err = st.wire();
    runner.metric_u32("charon_wire_err", static_cast<std::uint32_t>(wire_err), "charon::error");
    runner.record("charon-stack-wired", wire_err == charon::core::error::ok);
    const charon::core::result<bool> first_link = st.nif.poll_link();
    runner.record("charon-netif-link-up", first_link.has_value() && st.nif.link_up());
    runner.metric_u32("sizeof_charon_stack", sizeof(charon_stack), "bytes");
    runner.metric_u32("sizeof_tcp_layer", sizeof(charon::tcp::tcp_layer), "bytes");

    hw_test::write_str(k_console, "ETH_READY\r\n");

    loop_counters lc{};
    bool quit_by_host = false;
    const std::uint32_t t_run = hal::clock_us();
    charon::core::timestamp_ms last_service_ms = g_ms_clock.now_ms();
    charon::core::timestamp_ms last_phy_ms = last_service_ms;
    charon::core::timestamp_ms last_beat_ms = last_service_ms;
    while ((hal::clock_us() - t_run) < static_cast<std::uint32_t>(CONSUMER_SECONDS) * 1000000U)
    {
        ++lc.polls;
        bool rx_activity = false;
        for (std::uint32_t n = 0U; n < k_rx_budget; ++n)
        {
            charon::core::result<charon::core::packet_lease> rx = st.nif.poll_rx();
            if (!rx)
            {
                if (rx.err() != charon::core::error::would_block)
                {
                    ++lc.rx_poll_errors;
                }
                break;
            }
            rx_activity = true;
            if (st.eth.on_rx(st.nif, std::move(rx.value())) != charon::core::error::ok)
            {
                ++lc.stack_rx_rejects;
            }
        }

        const charon::core::timestamp_ms now = g_ms_clock.now_ms();
        if (rx_activity || now != last_service_ms)
        {
            last_service_ms = now;
            if (st.arp.service(st.nif) != charon::core::error::ok)
            {
                ++lc.arp_service_errors;
            }
            if (st.tcp.service(st.nif) != charon::core::error::ok)
            {
                ++lc.tcp_service_errors;
            }
        }
        st.tcp_echo.service();
        while (st.bus.dispatch() > 0U)
        {
        }

        if (now - last_phy_ms >= k_phy_poll_ms)
        {
            last_phy_ms = now;
            drv::phy_link_status ls{};
            if (drv::phy_read_link(eth, k_phy_addr, ls) != hal::error::k_ok)
            {
                ++lc.phy_read_errors;
            }
            else if (ls.up != driver.link_up() || ls.speed_100 != status.speed_100 ||
                     ls.full_duplex != status.full_duplex)
            {
                ++lc.link_changes;
                if (ls.up && eth.set_link(drv::stm32_eth_link{ls.speed_100, ls.full_duplex}) !=
                                 hal::error::k_ok)
                {
                    ++lc.set_link_errors;
                }
                status = ls;
                driver.set_link_up(ls.up);
                if (!st.nif.poll_link().has_value())
                {
                    ++lc.link_poll_errors;
                }
            }
        }

        if (now - last_beat_ms >= k_heartbeat_ms)
        {
            last_beat_ms = now;
            hw_test::write_str(k_console, "CONSUMER_BEAT rx=");
            hw_test::write_u32(k_console, st.nif.stats().rx_frames);
            hw_test::write_str(k_console, " tx=");
            hw_test::write_u32(k_console, st.nif.stats().tx_frames);
            hw_test::write_str(k_console, " tcp_acc=");
            hw_test::write_u32(k_console, st.tcp_echo.stats().accepted);
            hw_test::write_str(k_console, " tcp_echo_bytes=");
            hw_test::write_u32(k_console, st.tcp_echo.stats().tx_bytes);
            hw_test::write_str(k_console, "\r\n");
        }

        char ch = 0;
        if (hal::uart_try_get_char(k_console, &ch) && ch == 'q')
        {
            quit_by_host = true;
            break;
        }
    }
    runner.metric_u32("quit_by_host", quit_by_host ? 1U : 0U, "bool");
    runner.metric_u32("run_ms", (hal::clock_us() - t_run) / 1000U, "ms");

    // ── Counters ──
    const charon::netif::interface_stats& ns = st.nif.stats();
    const charon::eth::ethernet_stats& es = st.eth.stats();
    const charon::arp::arp_stats& as = st.arp.stats();
    const charon::ipv4::ipv4_stats& is = st.ipv4.stats();
    const charon::icmp::icmp_stats& ic = st.icmp.stats();
    const charon::udp::udp_stats& us = st.udp.stats();
    const charon::tcp::tcp_stats& ts = st.tcp.stats();
    const tcp_echo_service::counters& te = st.tcp_echo.stats();
    const frame_driver_stats& fs = driver.stats();
    const drv::stm32_eth_stats ds = eth.stats();

    runner.metric_u32("loop_polls", lc.polls, "count");
    runner.metric_u32("loop_rx_poll_errors", lc.rx_poll_errors, "count");
    runner.metric_u32("loop_stack_rx_rejects", lc.stack_rx_rejects, "count");
    runner.metric_u32("loop_arp_service_errors", lc.arp_service_errors, "count");
    runner.metric_u32("loop_tcp_service_errors", lc.tcp_service_errors, "count");
    runner.metric_u32("loop_phy_read_errors", lc.phy_read_errors, "count");
    runner.metric_u32("loop_link_changes", lc.link_changes, "count");
    runner.metric_u32("loop_set_link_errors", lc.set_link_errors, "count");
    runner.metric_u32("loop_link_poll_errors", lc.link_poll_errors, "count");

    runner.metric_u32("netif_rx_frames", ns.rx_frames, "count");
    runner.metric_u32("netif_tx_frames", ns.tx_frames, "count");
    runner.metric_u32("netif_rx_drops", ns.rx_drops, "count");
    runner.metric_u32("netif_tx_errors", ns.tx_errors, "count");
    runner.metric_u32("netif_link_changes", ns.link_changes, "count");
    runner.metric_u32("netif_event_publish_failures", ns.event_publish_failures, "count");
    runner.metric_u32("eth_rx_dispatched", es.rx_dispatched, "count");
    runner.metric_u32("eth_rx_filtered", es.rx_filtered, "count");
    runner.metric_u32("eth_rx_malformed", es.rx_malformed, "count");
    runner.metric_u32("eth_rx_unhandled", es.rx_unhandled, "count");
    runner.metric_u32("eth_tx_sent", es.tx_sent, "count");
    runner.metric_u32("eth_tx_errors", es.tx_errors, "count");
    runner.metric_u32("arp_rx_requests", as.rx_requests, "count");
    runner.metric_u32("arp_rx_replies", as.rx_replies, "count");
    runner.metric_u32("arp_tx_requests", as.tx_requests, "count");
    runner.metric_u32("arp_tx_replies", as.tx_replies, "count");
    runner.metric_u32("arp_pending_dropped", as.pending_dropped, "count");
    runner.metric_u32("ipv4_rx_dispatched", is.rx_dispatched, "count");
    runner.metric_u32("ipv4_rx_bad_checksum", is.rx_bad_checksum, "count");
    runner.metric_u32("ipv4_rx_filtered", is.rx_filtered, "count");
    runner.metric_u32("ipv4_rx_fragments_dropped", is.rx_fragments_dropped, "count");
    runner.metric_u32("ipv4_tx_sent", is.tx_sent, "count");
    runner.metric_u32("ipv4_tx_errors", is.tx_errors, "count");
    runner.metric_u32("icmp_rx_echo_requests", ic.rx_echo_requests, "count");
    runner.metric_u32("icmp_tx_echo_replies", ic.tx_echo_replies, "count");
    runner.metric_u32("icmp_rx_bad_checksum", ic.rx_bad_checksum, "count");
    runner.metric_u32("icmp_tx_errors", ic.tx_errors, "count");
    runner.metric_u32("udp_rx_delivered", us.rx_delivered, "count");
    runner.metric_u32("udp_rx_bad_checksum", us.rx_bad_checksum, "count");
    runner.metric_u32("udp_rx_no_port", us.rx_no_port, "count");
    runner.metric_u32("udp_tx_sent", us.tx_sent, "count");
    runner.metric_u32("udp_tx_errors", us.tx_errors, "count");
    runner.metric_u32("udp_echoed", st.udp_echo.echoed(), "count");
    runner.metric_u32("udp_echo_errors", st.udp_echo.errors(), "count");
    runner.metric_u32("tcp_rx_segments", ts.rx_segments, "count");
    runner.metric_u32("tcp_rx_bad_checksum", ts.rx_bad_checksum, "count");
    runner.metric_u32("tcp_rx_resets", ts.rx_resets, "count");
    runner.metric_u32("tcp_tx_segments", ts.tx_segments, "count");
    runner.metric_u32("tcp_tx_retransmits", ts.tx_retransmits, "count");
    runner.metric_u32("tcp_tx_persist_probes", ts.tx_persist_probes, "count");
    runner.metric_u32("tcp_tx_resets", ts.tx_resets, "count");
    runner.metric_u32("tcp_tx_errors", ts.tx_errors, "count");
    runner.metric_u32("tcp_active_at_end", static_cast<std::uint32_t>(st.tcp.active_count()),
                      "count");
    runner.metric_u32("echo_accepted", te.accepted, "count");
    runner.metric_u32("echo_rejected", te.rejected, "count");
    runner.metric_u32("echo_completed", te.completed, "count");
    runner.metric_u32("echo_aborted", te.aborted, "count");
    runner.metric_u32("echo_mismatched", te.mismatched, "count");
    runner.metric_u32("echo_rx_bytes", te.rx_bytes, "bytes");
    runner.metric_u32("echo_tx_bytes", te.tx_bytes, "bytes");
    runner.metric_u32("echo_max_conn_bytes", te.max_conn_bytes, "bytes");
    runner.metric_u32("echo_stage_overflow_bytes", te.stage_overflow_bytes, "bytes");
    runner.metric_u32("echo_max_staged", te.max_staged, "bytes");
    runner.metric_u32("echo_pauses", te.pauses, "count");
    runner.metric_u32("echo_resumes", te.resumes, "count");
    runner.metric_u32("echo_resume_retries", te.resume_retries, "count");
    runner.metric_u32("echo_send_errors", te.send_errors, "count");
    runner.metric_u32("echo_close_errors", te.close_errors, "count");
    runner.metric_u32("echo_fin_without_callback", te.fin_without_callback, "count");
    runner.metric_u32("echo_orphan_bytes", te.orphan_bytes, "bytes");
    runner.metric_u32("pool_capacity", static_cast<std::uint32_t>(st.pool.capacity()), "count");
    runner.metric_u32("pool_min_free", static_cast<std::uint32_t>(st.pool.min_free()), "count");
    runner.metric_u32("pool_exhausted", st.pool.exhausted(), "count");
    runner.metric_u32("pool_free_at_end", static_cast<std::uint32_t>(st.pool.available()), "count");
    runner.metric_u32("bus_dropped_events", st.bus.dropped_events(), "count");
    runner.metric_u32("entropy_fallbacks", g_entropy.fallbacks(), "count");

    runner.metric_u32("adapter_tx_frames", fs.tx_frames, "count");
    runner.metric_u32("adapter_tx_retries", fs.tx_retries, "count");
    runner.metric_u32("adapter_tx_would_block", fs.tx_would_block, "count");
    runner.metric_u32("adapter_tx_link_down", fs.tx_link_down, "count");
    runner.metric_u32("adapter_tx_io_errors", fs.tx_io_errors, "count");
    runner.metric_u32("adapter_rx_frames", fs.rx_frames, "count");
    runner.metric_u32("adapter_rx_too_large", fs.rx_too_large, "count");
    runner.metric_u32("adapter_rx_io_errors", fs.rx_io_errors, "count");
    runner.metric_u32("adapter_max_rx_frame", fs.max_rx_frame, "bytes");
    runner.metric_u32("adapter_max_tx_frame", fs.max_tx_frame, "bytes");

    runner.metric_u32("drv_tx_frames", ds.tx_frames, "count");
    runner.metric_u32("drv_tx_errors", ds.tx_errors, "count");
    runner.metric_u32("drv_tx_ring_full", ds.tx_ring_full, "count");
    runner.metric_u32("drv_rx_frames", ds.rx_frames, "count");
    runner.metric_u32("drv_rx_errors", ds.rx_errors, "count");
    runner.metric_u32("drv_rx_dropped_too_large", ds.rx_dropped_too_large, "count");
    runner.metric_u32("drv_rx_fragmented", ds.rx_fragmented, "count");
    runner.metric_u32("drv_rx_buffer_unavailable", ds.rx_buffer_unavailable, "count");
    runner.metric_u32("drv_rx_overflow", ds.rx_overflow, "count");
    runner.metric_u32("drv_tx_underflow", ds.tx_underflow, "count");
    runner.metric_u32("drv_fatal_bus_errors", ds.fatal_bus_errors, "count");
    runner.metric_u32("drv_clock_release_failures", ds.clock_release_failures, "count");
    runner.metric_u32("drv_irqs", ds.irqs, "count");
    runner.metric_u32("drv_rx_irq_notifications", g_rx_notifications, "count");
    runner.metric_u32("drv_unhandled_irqs", g_unhandled_irqs, "count");

    const std::uint32_t stack_used = stack_used_bytes();
    const auto stack_size =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(_stack_size));
    runner.metric_u32("stack_used_bytes", stack_used, "bytes");
    runner.metric_u32("stack_size_bytes", stack_size, "bytes");

    // ── Cases ──
    runner.record("link-up-at-end", driver.link_up() && st.nif.link_up());
    runner.record("frames-rx-tx-nonzero",
                  ns.rx_frames > 0U && ns.tx_frames > 0U && ds.rx_frames > 0U && ds.tx_frames > 0U);
    runner.record("driver-no-fatal-or-tx-errors",
                  ds.fatal_bus_errors == 0U && ds.tx_errors == 0U && ds.tx_underflow == 0U &&
                      !eth.is_faulted() && fs.tx_io_errors == 0U && fs.rx_io_errors == 0U);
    runner.record("adapter-no-tx-would-block", fs.tx_would_block == 0U);
    runner.record("icmp-echo-replied", ic.tx_echo_replies > 0U && ic.tx_errors == 0U);
    runner.record("udp-echo-replied", st.udp_echo.echoed() > 0U && st.udp_echo.errors() == 0U);
    runner.record("tcp-connections-accepted", te.accepted > 0U && te.rejected == 0U);
    runner.record("tcp-bytes-echoed", te.tx_bytes > 0U && te.completed > 0U);
    runner.record("tcp-echo-integrity", te.mismatched == 0U && te.stage_overflow_bytes == 0U &&
                                            te.send_errors == 0U && te.orphan_bytes == 0U);
    runner.record("tcp-echo-64k-per-connection", te.max_conn_bytes >= 65536U);
    runner.record("stack-headroom", stack_used + 1024U < stack_size);

    // ── Teardown: a stop that leaves the DMA owning the arena is reported, never hidden ──
    rc = eth.stop();
    runner.metric_i32("eth_stop_rc", rc, "rc");
    if (rc == hal::error::k_device_owned)
    {
        hw_test::write_str(k_console, "ETH_DEVICE_OWNED: stop left the DMA owning the arena\r\n");
    }
    const std::int32_t drc = eth.deinit();
    runner.metric_i32("eth_deinit_rc", drc, "rc");
    if (drc == hal::error::k_device_owned)
    {
        hw_test::write_str(k_console, "ETH_DEVICE_OWNED: deinit released nothing\r\n");
    }
    else
    {
        g_eth = nullptr;
    }
    runner.record("eth-stop-deinit", rc == hal::error::k_ok && drc == hal::error::k_ok);
    [[maybe_unused]] const bool all = runner.summarize();
    for (;;)
    {
        __asm volatile("wfi");
    }
}
