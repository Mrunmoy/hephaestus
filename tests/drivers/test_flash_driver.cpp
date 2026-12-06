// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/flash_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace
{

class recording_qspi_hooks final : public hephaestus::drivers::zynq_qspi_board_hooks
{
public:
    void prepare_board_clocks_and_pins(hephaestus::core::mmio_bus& /* bus */) noexcept override
    {
        ++prepared_count;
    }

    std::uint32_t prepared_count{0U};
};

} // namespace

TEST(FlashDriverTest, Stm32V1UnlockEraseProgramOverflowAndPrivilege)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_flash_desc;
    sim.bus.add_window(desc.regs_base, 0x100U, "FLASH_REG");
    sim.bus.add_window(desc.flash_start, 16U * 1024U, "FLASH_MEM_S0");

    sim.bus.poke32(desc.regs_base, 0x10U, 1U << 31U); // CR.LOCK = 1
    sim.bus.set_write_hook(desc.regs_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U && val == 0xCDEF89ABU) // KEY2 clears CR.LOCK
                               {
                                   sim.bus.poke32(desc.regs_base, 0x10U, 0U);
                               }
                               if (off == 0x10U && (val & (1U << 16U)) != 0U) // STRT -> EOP
                               {
                                   sim.bus.poke32(desc.regs_base, 0x0CU, 1U << 0U);
                               }
                           });

    hephaestus::drivers::stm32_flash_v1 flash(desc, env);
    ASSERT_EQ(flash.init(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(flash.sector_count(), 12U);
    EXPECT_EQ(flash.sector_info(5U).size, 128U * 1024U);
    EXPECT_EQ(flash.sector_info(5U).address, 0x08020000U);

    // User-space execution must be rejected explicitly.
    env.domain = hephaestus::core::execution_domain::authorized_userspace;
    EXPECT_EQ(flash.unlock(), hephaestus::hal::error::k_perm);
    EXPECT_EQ(flash.erase_sector(0U), hephaestus::hal::error::k_perm);
    env.domain = hephaestus::core::execution_domain::bare_metal;

    ASSERT_EQ(flash.unlock(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.regs_base, 0x10U) & (1U << 31U), 0U);

    // DRV-10: overflow and out-of-range checks in erase_range.
    EXPECT_EQ(flash.erase_range(0x08000000U, 0U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(flash.erase_range(0xFFFFFFF0U, 0x20U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(flash.erase_range(0x08100000U, 16U), hephaestus::hal::error::k_invalid);

    // Erase sector 0 via range & verify CR cleanup.
    EXPECT_EQ(flash.erase_range(desc.flash_start, 64U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.regs_base, 0x10U) & (1U << 1U), 0U); // SER cleared

    // Program 8 bytes aligned & verify memory window contents + barriers.
    const std::array<std::uint8_t, 8U> payload{0x11U, 0x22U, 0x33U, 0x44U,
                                               0x55U, 0x66U, 0x77U, 0x88U};
    EXPECT_EQ(flash.program(desc.flash_start + 4U, payload.data(), 3U),
              hephaestus::hal::error::k_invalid);
    sim.cache.clear();
    ASSERT_EQ(flash.program(desc.flash_start, payload.data(), 8U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.flash_start, 0U), 0x44332211U);
    EXPECT_EQ(sim.bus.peek32(desc.flash_start, 4U), 0x88776655U);
    EXPECT_GE(sim.cache.ops().size(), 2U);

    // Dual-bank helpers return k_no_sys on F2/F4.
    std::uint32_t bank = 0U;
    EXPECT_EQ(flash.set_program_bank(2U), hephaestus::hal::error::k_no_sys);
    EXPECT_EQ(flash.get_boot_bank(&bank), hephaestus::hal::error::k_no_sys);
    EXPECT_EQ(bank, 1U);

    // Inject WRPERR (SR bit 4) -> must return k_io and clear PG.
    sim.bus.poke32(desc.regs_base, 0x0CU, 1U << 4U);
    EXPECT_EQ(flash.program(desc.flash_start, payload.data(), 4U), hephaestus::hal::error::k_io);
    EXPECT_EQ(sim.bus.peek32(desc.regs_base, 0x10U) & (1U << 0U), 0U);

    flash.lock();
    EXPECT_NE(sim.bus.peek32(desc.regs_base, 0x10U) & (1U << 31U), 0U);
}

TEST(FlashDriverTest, Stm32H7DualBankDcacheInvalidateAndBootBank)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_flash_desc;
    sim.bus.add_window(desc.regs_base, 0x200U, "H7_FLASH");
    sim.bus.add_window(0x081E0000U, 0x200U, "H7_B2_LAST");

    sim.bus.poke32(desc.regs_base, 0x0CU, 1U);        // CR1.LOCK
    sim.bus.poke32(desc.regs_base, 0x10CU, 1U);       // CR2.LOCK
    sim.bus.poke32(desc.regs_base, 0x1CU, 1U << 31U); // OPTSR_CUR.SWAP_BANK = 1 -> bank 2

    sim.bus.set_write_hook(desc.regs_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U && val == 0xCDEF89ABU)
                               {
                                   sim.bus.poke32(desc.regs_base, 0x0CU, 0U);
                               }
                               if (off == 0x104U && val == 0xCDEF89ABU)
                               {
                                   sim.bus.poke32(desc.regs_base, 0x10CU, 0U);
                               }
                               if (off == 0x10CU && (val & (1U << 7U)) != 0U)
                               {
                                   sim.bus.poke32(desc.regs_base, 0x110U, 1U << 16U); // SR2.EOP
                               }
                               if (off == 0x114U) // CCR2 clears SR2
                               {
                                   const std::uint32_t sr2 = sim.bus.peek32(desc.regs_base, 0x110U);
                                   sim.bus.poke32(desc.regs_base, 0x110U, sr2 & ~val);
                               }
                           });

    hephaestus::drivers::stm32_flash_h7 flash(desc, env);
    ASSERT_EQ(flash.unlock(), hephaestus::hal::error::k_ok);

    std::uint32_t boot_bank = 0U;
    ASSERT_EQ(flash.get_boot_bank(&boot_bank), hephaestus::hal::error::k_ok);
    EXPECT_EQ(boot_bank, 2U);
    EXPECT_EQ(flash.set_program_bank(3U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(flash.set_program_bank(2U), hephaestus::hal::error::k_ok);

    // Erase last sector of bank 2 (sector 15 @ 0x081E0000) & verify D-cache invalidation.
    sim.cache.clear();
    ASSERT_EQ(flash.erase_sector(15U), hephaestus::hal::error::k_ok);
    const auto erase_ops = sim.cache.ops();
    ASSERT_GE(erase_ops.size(), 3U);
    EXPECT_EQ(erase_ops[0U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate);
    EXPECT_EQ(erase_ops[0U].addr, 0x081E0000U);
    EXPECT_EQ(erase_ops[0U].size, desc.sector_bytes);

    // Program 32-byte flashword and verify D-cache invalidation + barriers + alignment guard.
    std::array<std::uint8_t, 32U> word256{};
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        word256[i] = static_cast<std::uint8_t>(0xA0U + i);
    }
    EXPECT_EQ(flash.program(0x081E0000U, word256.data(), 16U), hephaestus::hal::error::k_invalid);

    sim.cache.clear();
    ASSERT_EQ(flash.program(0x081E0000U, word256.data(), 32U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0x081E0000U, 0U), 0xA3A2A1A0U);
    EXPECT_EQ(sim.bus.peek32(0x081E0000U, 28U), 0xBFBEBDBCU);
    const auto prog_ops = sim.cache.ops();
    bool saw_invalidate = false;
    bool saw_dsb_after_invalidate = false;
    for (const auto& op : prog_ops)
    {
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
            op.addr == 0x081E0000U && op.size == 32U)
        {
            saw_invalidate = true;
        }
        else if (saw_invalidate &&
                 op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::dsb)
        {
            saw_dsb_after_invalidate = true;
        }
    }
    EXPECT_TRUE(saw_invalidate);
    EXPECT_TRUE(saw_dsb_after_invalidate);
}

TEST(FlashDriverTest, ZynqQspiInitReadEraseProgramAndBootGuard)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_qspi_desc;
    sim.bus.add_window(0xF8000000U, 0x1000U, "SLCR");
    sim.bus.add_window(desc.base, 0x100U, "QSPI");

    recording_qspi_hooks hooks;
    std::vector<std::uint32_t> rx_queue;
    std::uint8_t last_cmd = 0U;
    std::uint32_t tx_bytes_after_pp = 0U;

    sim.bus.set_read_hook(desc.base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x04U) // ISR: TX_OW (bit 2), RX_NE (bit 4)
                              {
                                  return (1U << 2U) | (rx_queue.empty() ? 0U : (1U << 4U));
                              }
                              if (off == 0x20U) // RXD
                              {
                                  if (!rx_queue.empty())
                                  {
                                      const std::uint32_t word = rx_queue.front();
                                      rx_queue.erase(rx_queue.begin());
                                      return word;
                                  }
                                  return 0U;
                              }
                              return stored;
                          });

    sim.bus.set_write_hook(desc.base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x1CU) // TXD0 (4 bytes)
                               {
                                   const std::uint8_t op = static_cast<std::uint8_t>(val & 0xFFU);
                                   if (op == 0x9FU && rx_queue.empty()) // RDID
                                   {
                                       // Spansion S25FL128S JEDEC ID: 0x01 0x20 0x18 in bytes
                                       // [1..3]
                                       rx_queue.push_back((0x18U << 24U) | (0x20U << 16U) |
                                                          (0x01U << 8U) | 0x00U);
                                   }
                                   else if (op == 0x05U) // RDSR -> WIP=0
                                   {
                                       rx_queue.push_back(0x00000000U);
                                   }
                                   else if (op == 0x03U) // READ cmd
                                   {
                                       last_cmd = 0x03U;
                                       rx_queue.push_back(0U);
                                   }
                                   else if (op == 0x02U) // PP cmd
                                   {
                                       last_cmd = 0x02U;
                                       tx_bytes_after_pp = 0U;
                                       rx_queue.push_back(0U);
                                   }
                                   else if (last_cmd == 0x03U)
                                   {
                                       rx_queue.push_back(0xDDCCBBAAU);
                                   }
                                   else
                                   {
                                       if (last_cmd == 0x02U)
                                       {
                                           tx_bytes_after_pp += 4U;
                                       }
                                       rx_queue.push_back(0U);
                                   }
                               }
                               else if (off == 0x80U || off == 0x84U || off == 0x88U) // TXD1/2/3
                               {
                                   // Left-aligned RX shift for 1-3 bytes.
                                   if (last_cmd == 0x03U && off == 0x84U) // 2 bytes -> top 16 bits
                                   {
                                       rx_queue.push_back(0xFE550000U);
                                   }
                                   else
                                   {
                                       rx_queue.push_back(0U);
                                   }
                               }
                           });

    hephaestus::drivers::zynq_qspi qspi(desc, env, &hooks);
    std::array<std::uint8_t, 3U> id{};
    EXPECT_EQ(qspi.read_id(id.data()), hephaestus::hal::error::k_invalid);

    ASSERT_EQ(qspi.init(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(hooks.prepared_count, 1U);
    EXPECT_TRUE(qspi.is_ready());

    ASSERT_EQ(qspi.read_id(id.data()), hephaestus::hal::error::k_ok);
    EXPECT_EQ(id[0U], 0x01U);
    EXPECT_EQ(id[1U], 0x20U);
    EXPECT_EQ(id[2U], 0x18U);

    // Read 6 bytes (4 via TXD0 + 2 via TXD2) + overflow guard.
    std::array<std::uint8_t, 6U> rbuf{};
    EXPECT_EQ(qspi.read(0xFFFFFFFEU, rbuf.data(), 4U), hephaestus::hal::error::k_invalid);
    ASSERT_EQ(qspi.read(0x00100000U, rbuf.data(), 6U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(rbuf[0U], 0xAAU);
    EXPECT_EQ(rbuf[3U], 0xDDU);
    EXPECT_EQ(rbuf[4U], 0x55U);
    EXPECT_EQ(rbuf[5U], 0xFEU);

    // Boot region < 1 MiB and crossing page boundary must be rejected.
    const std::array<std::uint8_t, 4U> wbuf{1U, 2U, 3U, 4U};
    EXPECT_EQ(qspi.erase_sector(0x00080000U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(qspi.program_page(0x00080000U, wbuf.data(), 4U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(qspi.program_page(0x001000FEU, wbuf.data(), 4U), hephaestus::hal::error::k_invalid);

    ASSERT_EQ(qspi.erase_sector(0x00100000U), hephaestus::hal::error::k_ok);
    ASSERT_EQ(qspi.program_page(0x00100000U, wbuf.data(), 4U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(tx_bytes_after_pp, 4U);

    qspi.deinit();
    EXPECT_FALSE(qspi.is_ready());
}
