// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gem_link_ttc.hpp
/// @brief Env helper: Tim6 ~50 ms ticks calling gem_link_poll().
///
/// Not part of the GEM MAC driver. Apps that enable link callbacks must start
/// a poll source; this preserves the historical Tim6 cadence (phase-46b).

#include "hephaestus/hal/gem.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/timer.hpp"

namespace hephaestus
{
namespace hal
{
inline void gem_link_ttc_on_tick(void* /* arg */)
{
    gem_link_poll();
}

/// @brief Start Tim6 at ~50 ms, callback = gem_link_poll.
inline void gem_link_ttc_start()
{
    rcc_enable_timer_clock(timer_id::tim6);
    timer_config tc{};
    tc.id = timer_id::tim6;
    tc.prescaler = 999; // historical GEM link watch
    tc.period = 1666;
    tc.auto_reload = true;
    timer_init(tc);
    timer_start(timer_id::tim6, gem_link_ttc_on_tick, nullptr);
}

inline void gem_link_ttc_stop()
{
    timer_stop(timer_id::tim6);
}
} // namespace hal
} // namespace hephaestus
