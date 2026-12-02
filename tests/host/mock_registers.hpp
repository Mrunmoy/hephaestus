// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file mock_registers.hpp
/// @brief Recorded HAL calls for host tests.

// Mock register file for host-side HAL testing.
//
// The STM32F4 HAL implementation accesses registers via absolute addresses
// (e.g., 0x40020000 for GPIOA). On the host, these addresses are not mapped.
//
// This mock provides a flat byte array that can be mapped to those addresses
// for testing register read/write logic.
//
// Since the HAL uses reinterpret_cast to volatile pointers at compile-time
// constant addresses, true host-side register mocking requires either:
//   (a) a HAL abstraction with injectable register interface, or
//   (b) link-time substitution of HAL functions.
//
// For Phase 0, we test the public HAL API behaviors using approach (b):
// each test provides its own stub implementation of HAL functions that
// record calls and verify parameters.

#include <cstdint>
#include <string>
#include <vector>

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace test
{
/// @brief One recorded GPIO init.
struct gpio_init_call
{
    std::uint8_t port;
    std::uint8_t pin;
    std::uint8_t mode;
    std::uint8_t pull;
    std::uint8_t speed;
    std::uint8_t output_type;
    std::uint8_t alternate_function;
};

/// @brief One recorded GPIO pin read or write.
struct gpio_pin_action
{
    /// @brief Which call was recorded.
    enum class type
    {
        set,
        clear,
        toggle,
        reset
    };
    type type;
    std::uint8_t port;
    std::uint8_t pin;
};

/// @brief Watchdog mock state.
struct watchdog_init_call
{
    std::uint8_t prescaler;
    std::uint16_t reload_value;
};

// Global recording state (reset between tests)
inline std::vector<gpio_init_call> g_gpio_init_calls;
inline std::vector<gpio_pin_action> g_gpio_pin_actions;
inline bool g_gpio_read_value = false;

inline std::vector<watchdog_init_call> g_watchdog_init_calls;
inline std::uint32_t g_watchdog_feed_count = 0;

/// @brief UART mock state.
struct uart_init_call
{
    std::uint8_t id;
    std::uint32_t baud_rate;
    bool local_loopback = false;
};

/// @brief One recorded UART character write.
struct uart_put_char_call
{
    std::uint8_t id;
    char c;
};

/// @brief One recorded UART receive enable.
struct uart_rx_enable_call
{
    std::uint8_t id;
    void* notify_fn;
    void* notify_arg;
};

inline std::vector<uart_init_call> g_uart_init_calls;
inline std::vector<uart_put_char_call> g_uart_put_char_calls;
inline std::vector<uart_rx_enable_call> g_uart_rx_enable_calls;
inline bool g_uart_rx_interrupt_enabled = false;
inline std::uint32_t g_uart_rx_interrupt_disable_count = 0;

/// @brief One recorded shared-interrupt enable.
struct gic_spi_enable_call
{
    std::uint32_t irq;
    std::uint8_t priority;
};
/// @brief One recorded shared-interrupt disable.
struct gic_spi_disable_call
{
    std::uint32_t irq;
};
inline std::vector<gic_spi_enable_call> g_gic_spi_enable_calls;
inline std::vector<gic_spi_disable_call> g_gic_spi_disable_calls;
inline std::uint32_t g_gic_ensure_ready_count = 0;

inline bool g_claim_uart = false;
inline bool g_claim_gem = false;
inline bool g_claim_spi = false;
inline bool g_claim_i2c = false;
inline bool g_claim_dma = false;
inline bool g_claim_usb = false;
inline bool g_claim_sdio = false;
inline std::vector<const char*> g_periph_irq_order;

// Injectable RX data for uart_try_get_char / uart_get_char
inline std::vector<char> g_uart_rx_buffer;
inline std::size_t g_uart_rx_read_pos = 0;

/// @brief RCC mock state.
struct rcc_enable_call
{
    std::string peripheral;
    std::uint8_t id;
};

/// @brief One recorded peripheral reset.
struct rcc_reset_call
{
    std::uint32_t rstr_offset;
    std::uint8_t bit_pos;
};

inline std::vector<rcc_enable_call> g_rcc_enable_calls;
inline std::vector<rcc_enable_call> g_rcc_disable_calls;
inline std::vector<rcc_reset_call> g_rcc_reset_calls;

/// @brief DMA mock state.
struct dma_init_call
{
    std::uint8_t controller;
    std::uint8_t stream;
    std::uint8_t channel;
    std::uint8_t direction;
    std::uint8_t peripheral_size;
    std::uint8_t memory_size;
    bool peripheral_increment;
    bool memory_increment;
    std::uint8_t priority;
    bool circular;
    bool peripheral_flow;
    bool half_transfer_interrupt;
};

/// @brief One recorded DMA start.
struct dma_start_call
{
    std::uint8_t controller;
    std::uint8_t stream;
    std::uint32_t peripheral_addr;
    std::uint32_t memory_addr;
    std::uint16_t count;
    void* callback;
    void* arg;
};

/// @brief One recorded DMA flag clear.
struct dma_clear_flags_call
{
    std::uint8_t controller;
    std::uint8_t stream;
};

inline std::vector<dma_init_call> g_dma_init_calls;
inline std::vector<dma_start_call> g_dma_start_calls;
inline std::vector<dma_clear_flags_call> g_dma_clear_flags_calls;
inline std::uint32_t g_dma_stop_count = 0;
inline bool g_dma_busy = false;
inline std::uint16_t g_dma_remaining = 0;
inline std::uint32_t g_dma_interrupt_enable_count = 0;
inline std::uint32_t g_dma_interrupt_disable_count = 0;

/// @brief SPI mock state.
struct spi_init_call
{
    std::uint8_t id;
    std::uint8_t mode;
    std::uint8_t prescaler;
    std::uint8_t data_size;
    std::uint8_t bit_order;
    bool master;
    bool software_nss;
};

/// @brief One recorded SPI transfer.
struct spi_transfer_call
{
    std::uint8_t id;
    std::size_t length;
    bool has_tx_data;
    bool has_rx_data;
};

inline std::vector<spi_init_call> g_spi_init_calls;
inline std::vector<spi_transfer_call> g_spi_transfer_calls;
inline std::vector<std::uint8_t> g_spi_rx_data;
inline std::size_t g_spi_rx_read_pos = 0;
inline std::uint32_t g_spi_async_count = 0;
inline void* g_spi_async_callback = nullptr;
inline void* g_spi_async_arg = nullptr;
inline std::uint32_t g_spi_dma_count = 0;

/// @brief One recorded SPI DMA transfer.
struct spi_dma_transfer_call
{
    std::uint8_t id;
    std::size_t length;
    bool has_tx_data;
    bool has_rx_data;
    std::uint32_t timeout_loops;
};

inline std::vector<spi_dma_transfer_call> g_spi_dma_transfer_calls;
inline std::int32_t g_spi_dma_status = 0;

/// @brief SPI slave mock state.
struct spi_slave_rx_enable_call
{
    std::uint8_t id;
};

inline std::vector<spi_slave_rx_enable_call> g_spi_slave_rx_enable_calls;
inline std::uint32_t g_spi_slave_rx_disable_count = 0;
inline void* g_spi_slave_rx_callback = nullptr;
inline void* g_spi_slave_rx_arg = nullptr;
inline bool g_spi_slave_rx_active = false;
inline std::vector<std::uint8_t> g_spi_slave_set_tx_bytes;

/// @brief I2C mock state.
struct i2c_init_call
{
    std::uint8_t id;
    std::uint8_t speed;
    bool analog_filter;
    std::uint8_t digital_filter_coeff;
};

/// @brief One recorded I2C write.
struct i2c_write_call
{
    std::uint8_t id;
    std::uint8_t addr;
    std::size_t length;
};

/// @brief One recorded I2C read.
struct i2c_read_call
{
    std::uint8_t id;
    std::uint8_t addr;
    std::size_t length;
};

/// @brief One recorded I2C write-then-read.
struct i2c_write_read_call
{
    std::uint8_t id;
    std::uint8_t addr;
    std::size_t tx_length;
    std::size_t rx_length;
};

inline std::vector<i2c_init_call> g_i2c_init_calls;
inline std::vector<i2c_write_call> g_i2c_write_calls;
inline std::vector<i2c_read_call> g_i2c_read_calls;
inline std::vector<i2c_write_read_call> g_i2c_write_read_calls;
inline std::vector<std::uint8_t> g_i2c_rx_data;
inline std::size_t g_i2c_rx_read_pos = 0;
// I2cError::Ok
inline std::uint8_t g_i2c_return_error = 0;
inline std::uint32_t g_i2c_async_write_count = 0;
inline std::uint32_t g_i2c_async_read_count = 0;
inline void* g_i2c_async_callback = nullptr;
inline void* g_i2c_async_arg = nullptr;

/// @brief I2C slave mock state.
struct i2c_slave_init_call
{
    std::uint8_t id;
    std::uint8_t own_addr;
    void* rx_callback;
    void* tx_callback;
    void* arg;
};

inline std::vector<i2c_slave_init_call> g_i2c_slave_init_calls;
inline std::uint32_t g_i2c_slave_enable_count = 0;
inline std::uint32_t g_i2c_slave_disable_count = 0;
inline bool g_i2c_slave_active = false;
inline void* g_i2c_slave_rx_callback = nullptr;
inline void* g_i2c_slave_tx_callback = nullptr;
inline void* g_i2c_slave_arg = nullptr;

// ---- Timer mock state ----

/// @brief One recorded timer init.
struct timer_init_call
{
    std::uint8_t id;
    std::uint16_t prescaler;
    std::uint32_t period;
    bool auto_reload;
    bool one_pulse;
};

/// @brief One recorded timer start.
struct timer_start_call
{
    std::uint8_t id;
    bool has_callback;
};

/// @brief One recorded PWM init.
struct pwm_init_call
{
    std::uint8_t id;
    std::uint8_t channel;
    std::uint16_t prescaler;
    std::uint32_t period;
    std::uint32_t duty;
    bool active_high;
};

/// @brief One recorded PWM channel change.
struct pwm_channel_action
{
    std::uint8_t id;
    std::uint8_t channel;
    /// @brief true = start, false = stop.
    bool start;
};

/// @brief One recorded PWM duty update.
struct pwm_set_duty_call
{
    std::uint8_t id;
    std::uint8_t channel;
    std::uint32_t duty;
};

/// @brief One recorded timer clock enable.
struct timer_rcc_call
{
    std::uint8_t id;
    /// @brief true = enable, false = disable.
    bool enable;
};

inline std::vector<timer_init_call> g_timer_init_calls;
inline std::vector<timer_start_call> g_timer_start_calls;
inline std::uint32_t g_timer_stop_count = 0;
// mock counter value
inline std::uint32_t g_timer_count = 0;
inline std::uint32_t g_timer_set_count_val = 0;
inline std::uint32_t g_timer_set_period_val = 0;
inline std::uint16_t g_timer_set_prescaler_val = 0;
inline void* g_timer_callback = nullptr;
inline void* g_timer_callback_arg = nullptr;

inline std::vector<pwm_init_call> g_pwm_init_calls;
inline std::vector<pwm_channel_action> g_pwm_channel_actions;
inline std::vector<pwm_set_duty_call> g_pwm_set_duty_calls;

inline std::vector<timer_rcc_call> g_timer_rcc_calls;

inline std::uint32_t g_timer_delay_us_value = 0;

// RNG mock state
inline std::uint32_t g_rng_init_count = 0;
inline std::uint32_t g_rng_read_count = 0;
inline std::uint32_t g_rng_deinit_count = 0;
inline std::vector<std::uint32_t> g_rng_values;
inline std::size_t g_rng_read_pos = 0;
inline std::int32_t g_rng_read_return_code = 0;
inline std::int32_t g_rng_init_return_code = 0;

// ---- RTC mock state ----

/// @brief One recorded RTC init.
struct rtc_init_call
{
    std::uint8_t clock_source;
};

/// @brief One recorded RTC time update.
struct rtc_set_time_call
{
    std::uint8_t hours;
    std::uint8_t minutes;
    std::uint8_t seconds;
};

/// @brief One recorded RTC date update.
struct rtc_set_date_call
{
    std::uint8_t year;
    std::uint8_t month;
    std::uint8_t day;
    std::uint8_t weekday;
};

/// @brief One recorded RTC alarm update.
struct rtc_alarm_call
{
    std::uint8_t hours;
    std::uint8_t minutes;
    std::uint8_t seconds;
    bool mask_hours;
    bool mask_minutes;
    bool mask_seconds;
    bool mask_date;
    void* callback;
    void* arg;
};

inline std::vector<rtc_init_call> g_rtc_init_calls;
inline std::vector<rtc_set_time_call> g_rtc_set_time_calls;
inline std::vector<rtc_set_date_call> g_rtc_set_date_calls;
inline std::vector<rtc_alarm_call> g_rtc_alarm_calls;
inline std::uint32_t g_rtc_cancel_alarm_count = 0;
inline bool g_rtc_ready = true;

// Injectable time/date for rtc_get_time/rtc_get_date
inline std::uint8_t g_rtc_hours = 0;
inline std::uint8_t g_rtc_minutes = 0;
inline std::uint8_t g_rtc_seconds = 0;
inline std::uint8_t g_rtc_year = 0;
inline std::uint8_t g_rtc_month = 1;
inline std::uint8_t g_rtc_day = 1;
inline std::uint8_t g_rtc_weekday = 1;
// Call order of rtc_get_time ('T') / rtc_get_date ('D') for STM32 shadow-lock tests.
inline std::vector<char> g_rtc_get_order;

/// @brief ADC mock state.
struct adc_init_call
{
    std::uint8_t id;
    std::uint8_t resolution;
    std::uint8_t align;
    std::uint8_t sample_time;
};

/// @brief One recorded ADC read.
struct adc_read_call
{
    std::uint8_t id;
    std::uint8_t channel;
    std::uint32_t timeout_loops;
};

/// @brief One recorded ADC DMA configure.
struct adc_dma_init_call
{
    std::uint8_t id;
    std::uint8_t channel;
    std::uint8_t trigger;
    std::uint8_t edge;
};

inline std::vector<adc_init_call> g_adc_init_calls;
inline std::vector<adc_read_call> g_adc_read_calls;
inline std::vector<adc_dma_init_call> g_adc_dma_init_calls;
inline std::uint32_t g_adc_dma_start_count = 0;
inline std::uint32_t g_adc_dma_stop_count = 0;
inline std::uint16_t g_adc_read_value = 0;
inline std::int32_t g_adc_read_status = 0;

inline std::vector<std::uint8_t> g_timer_trgo_calls;

/// @brief USB mock state.
struct usb_init_call
{
    std::uint16_t rx_fifo_words;
    std::uint16_t ep0_tx_fifo_words;
    bool sof_interrupt;
    bool vbus_sensing;
};

inline std::vector<usb_init_call> g_usb_init_calls;
inline std::uint32_t g_usb_start_count = 0;
inline std::uint32_t g_usb_stop_count = 0;
inline std::uint32_t g_usb_process_rx_fifo_count = 0;
inline bool g_usb_enumerated = false;
inline bool g_usb_initialized = false;
inline bool g_usb_started = false;
inline std::int32_t g_usb_init_status = 0;
inline std::int32_t g_usb_start_status = 0;
inline std::vector<std::uint8_t> g_usb_events;
inline std::size_t g_usb_event_read_pos = 0;

/// @brief SDIO mock state.
struct sdio_read_block_call
{
    std::uint32_t block;
};

/// @brief One recorded SDIO block write.
struct sdio_write_block_call
{
    std::uint32_t block;
};

/// @brief One recorded SDIO multi-block read.
struct sdio_read_blocks_call
{
    std::uint32_t block;
    std::uint32_t count;
};

/// @brief One recorded SDIO multi-block write.
struct sdio_write_blocks_call
{
    std::uint32_t block;
    std::uint32_t count;
};

inline std::uint32_t g_sdio_init_count = 0;
// sdio_error::Ok
inline std::int32_t g_sdio_init_return_code = 0;
inline std::vector<sdio_read_block_call> g_sdio_read_block_calls;
inline std::vector<sdio_write_block_call> g_sdio_write_block_calls;
inline std::vector<sdio_read_blocks_call> g_sdio_read_blocks_calls;
inline std::vector<sdio_write_blocks_call> g_sdio_write_blocks_calls;
inline std::int32_t g_sdio_read_status = 0;
inline std::int32_t g_sdio_write_status = 0;
// injectable read data
inline std::vector<std::uint8_t> g_sdio_read_data;
inline bool g_sdio_card_present = true;
inline std::uint32_t g_sdio_get_card_info_count = 0;

// Injectable card info
inline std::uint32_t g_sdio_rca = 0x1234;
inline std::uint32_t g_sdio_block_count = 15523840;
inline std::uint32_t g_sdio_block_size = 512;
inline bool g_sdio_high_capacity = true;
inline std::uint8_t g_sdio_transfer_mode = 0;
inline std::uint32_t g_sdio_dma_fallback_count = 0;
inline bool g_sdio_dma_fail_once = false;

// SPI SD mock state (mirrors SDIO mock shape)
inline std::uint32_t g_sd_spi_init_count = 0;
inline std::int32_t g_sd_spi_init_return_code = 0;
inline std::vector<sdio_read_block_call> g_sd_spi_read_block_calls;
inline std::vector<sdio_write_block_call> g_sd_spi_write_block_calls;
inline std::vector<sdio_read_blocks_call> g_sd_spi_read_blocks_calls;
inline std::vector<sdio_write_blocks_call> g_sd_spi_write_blocks_calls;
inline std::int32_t g_sd_spi_read_status = 0;
inline std::int32_t g_sd_spi_write_status = 0;
inline std::vector<std::uint8_t> g_sd_spi_read_data;
inline bool g_sd_spi_card_present = true;
inline std::uint32_t g_sd_spi_rca = 0;
inline std::uint32_t g_sd_spi_block_count = 0;
inline std::uint32_t g_sd_spi_block_size = 512;
inline bool g_sd_spi_high_capacity = true;

/// @brief USB EP0 mock state.
struct ep0_setup_call
{
    std::uint8_t bm_request_type;
    std::uint8_t b_request;
    std::uint16_t w_value;
    std::uint16_t w_index;
    std::uint16_t w_length;
};

/// @brief One recorded endpoint 0 send.
struct ep0_send_call
{
    std::uint16_t length;
    std::vector<std::uint8_t> data;
};

/// @brief Endpoint 0 operation that was recorded.
enum class ep0_op : std::uint8_t
{
    apply_address,
    send_zlp,
};

inline std::uint32_t g_usb_ep0_init_count = 0;
inline std::vector<ep0_setup_call> g_usb_ep0_setup_calls;
inline std::vector<ep0_send_call> g_usb_ep0_send_calls;
inline std::vector<ep0_op> g_usb_ep0_ops;
inline std::uint32_t g_usb_ep0_zlp_count = 0;
inline std::uint32_t g_usb_ep0_in_complete_count = 0;
inline std::uint32_t g_usb_ep0_stall_count = 0;
inline std::uint8_t g_usb_ep0_applied_address = 0;

/// @brief USB Bulk mock state.
struct bulk_init_call
{
    std::uint8_t ep_num;
};

/// @brief One recorded bulk send.
struct bulk_send_call
{
    std::uint8_t ep_num;
    std::uint16_t length;
    std::vector<std::uint8_t> data;
};

inline std::vector<bulk_init_call> g_usb_bulk_init_calls;
inline std::vector<bulk_init_call> g_usb_bulk_deinit_calls;
inline std::vector<bulk_init_call> g_usb_bulk_rearm_out_calls;
inline std::vector<bulk_init_call> g_usb_bulk_clear_halt_calls;
inline std::uint32_t g_usb_bulk_reset_fifo_map_count = 0;
inline std::vector<bulk_send_call> g_usb_bulk_send_calls;
inline bool g_usb_bulk_ep_initialized[3] = {};
inline bool g_usb_bulk_ep_in_halted[3] = {};
inline bool g_usb_bulk_ep_out_halted[3] = {};
inline bool g_usb_bulk_tx_ready = true;
inline std::int32_t g_usb_bulk_send_status = 0;
inline std::vector<std::vector<std::uint8_t>> g_usb_bulk_rx_packets;
inline std::size_t g_usb_bulk_rx_read_pos = 0;

/// @brief One recorded host control transfer.
struct usb_host_control_call
{
    std::uint8_t bm_request_type;
    std::uint8_t b_request;
    std::uint16_t w_value;
    std::uint16_t w_index;
    std::uint16_t w_length;
};

/// @brief One recorded host bulk transfer.
struct usb_host_bulk_call
{
    std::uint8_t ep;
    std::uint32_t len;
    bool is_in;
};

inline std::uint32_t g_usb_host_init_count = 0;
inline std::uint32_t g_usb_host_stop_count = 0;
inline std::uint32_t g_usb_host_wait_count = 0;
inline std::uint32_t g_usb_host_wait_timeout_ms = 0;
inline std::int32_t g_usb_host_init_status = 0;
inline std::int32_t g_usb_host_wait_status = 0;
inline std::int32_t g_usb_host_enum_status = 0;
inline bool g_usb_host_initialized = false;
inline bool g_usb_host_device_present = false;
inline bool g_usb_host_msc_stick = false;
inline std::uint32_t g_usb_host_msc_sectors = 64;
inline std::vector<usb_host_control_call> g_usb_host_control_calls;
inline std::vector<usb_host_bulk_call> g_usb_host_bulk_calls;
inline std::vector<std::uint8_t> g_usb_host_msc_disk;

/// @brief Present a mock USB mass-storage stick.
/// @param sectors Number of sectors.
void enable_mock_usb_msc_stick(std::uint32_t sectors);

// CRC mock state
inline std::uint32_t g_crc_init_count = 0;
inline std::uint32_t g_crc_reset_count = 0;
inline std::uint32_t g_crc_deinit_count = 0;
inline std::vector<std::uint32_t> g_crc_accumulate_inputs;
inline std::uint32_t g_crc_accumulate_result = 0;
inline std::vector<std::uint32_t> g_crc_compute_inputs;
inline std::uint32_t g_crc_compute_length = 0;
inline std::uint32_t g_crc_compute_result = 0;
inline std::int32_t g_crc_init_return_code = 0;

// Flash mock state
inline std::uint32_t g_flash_init_count = 0;
inline std::uint32_t g_flash_unlock_count = 0;
inline std::uint32_t g_flash_lock_count = 0;
inline std::vector<std::uint32_t> g_flash_erase_sector_calls;
inline std::vector<std::uint32_t> g_flash_program_addresses;
inline std::vector<std::uint8_t> g_flash_program_bytes;
inline std::uint32_t g_flash_sector_count = 16;
inline std::int32_t g_flash_init_return_code = 0;
inline std::int32_t g_flash_unlock_return_code = 0;
inline std::int32_t g_flash_erase_return_code = 0;
inline std::int32_t g_flash_program_return_code = 0;
inline std::uint32_t g_flash_boot_bank = 1;
inline std::vector<std::uint32_t> g_flash_set_program_bank_calls;

/// @brief Clear recorded HAL calls.
inline void reset_mock_state()
{
    g_gpio_init_calls.clear();
    g_gpio_pin_actions.clear();
    g_gpio_read_value = false;

    g_watchdog_init_calls.clear();
    g_watchdog_feed_count = 0;

    g_uart_init_calls.clear();
    g_uart_put_char_calls.clear();
    g_uart_rx_enable_calls.clear();
    g_uart_rx_interrupt_enabled = false;
    g_uart_rx_interrupt_disable_count = 0;
    g_uart_rx_buffer.clear();
    g_uart_rx_read_pos = 0;

    g_gic_spi_enable_calls.clear();
    g_gic_spi_disable_calls.clear();
    g_gic_ensure_ready_count = 0;
    g_claim_uart = false;
    g_claim_gem = false;
    g_claim_spi = false;
    g_claim_i2c = false;
    g_claim_dma = false;
    g_claim_usb = false;
    g_claim_sdio = false;
    g_periph_irq_order.clear();

    g_rcc_enable_calls.clear();
    g_rcc_disable_calls.clear();
    g_rcc_reset_calls.clear();

    g_dma_init_calls.clear();
    g_dma_start_calls.clear();
    g_dma_clear_flags_calls.clear();
    g_dma_stop_count = 0;
    g_dma_busy = false;
    g_dma_remaining = 0;
    g_dma_interrupt_enable_count = 0;
    g_dma_interrupt_disable_count = 0;

    g_spi_init_calls.clear();
    g_spi_transfer_calls.clear();
    g_spi_rx_data.clear();
    g_spi_rx_read_pos = 0;
    g_spi_async_count = 0;
    g_spi_async_callback = nullptr;
    g_spi_async_arg = nullptr;
    g_spi_dma_count = 0;
    g_spi_dma_transfer_calls.clear();
    g_spi_dma_status = 0;

    g_spi_slave_rx_enable_calls.clear();
    g_spi_slave_rx_disable_count = 0;
    g_spi_slave_rx_callback = nullptr;
    g_spi_slave_rx_arg = nullptr;
    g_spi_slave_rx_active = false;
    g_spi_slave_set_tx_bytes.clear();

    g_i2c_init_calls.clear();
    g_i2c_write_calls.clear();
    g_i2c_read_calls.clear();
    g_i2c_write_read_calls.clear();
    g_i2c_rx_data.clear();
    g_i2c_rx_read_pos = 0;
    g_i2c_return_error = 0;
    g_i2c_async_write_count = 0;
    g_i2c_async_read_count = 0;
    g_i2c_async_callback = nullptr;
    g_i2c_async_arg = nullptr;

    g_i2c_slave_init_calls.clear();
    g_i2c_slave_enable_count = 0;
    g_i2c_slave_disable_count = 0;
    g_i2c_slave_active = false;
    g_i2c_slave_rx_callback = nullptr;
    g_i2c_slave_tx_callback = nullptr;
    g_i2c_slave_arg = nullptr;

    g_timer_init_calls.clear();
    g_timer_start_calls.clear();
    g_timer_stop_count = 0;
    g_timer_count = 0;
    g_timer_set_count_val = 0;
    g_timer_set_period_val = 0;
    g_timer_set_prescaler_val = 0;
    g_timer_callback = nullptr;
    g_timer_callback_arg = nullptr;

    g_pwm_init_calls.clear();
    g_pwm_channel_actions.clear();
    g_pwm_set_duty_calls.clear();

    g_timer_rcc_calls.clear();

    g_timer_delay_us_value = 0;

    g_rng_init_count = 0;
    g_rng_read_count = 0;
    g_rng_deinit_count = 0;
    g_rng_values.clear();
    g_rng_read_pos = 0;
    g_rng_read_return_code = 0;
    g_rng_init_return_code = 0;

    g_rtc_init_calls.clear();
    g_rtc_set_time_calls.clear();
    g_rtc_set_date_calls.clear();
    g_rtc_alarm_calls.clear();
    g_rtc_cancel_alarm_count = 0;
    g_rtc_ready = true;
    g_rtc_hours = 0;
    g_rtc_minutes = 0;
    g_rtc_seconds = 0;
    g_rtc_year = 0;
    g_rtc_month = 1;
    g_rtc_day = 1;
    g_rtc_weekday = 1;
    g_rtc_get_order.clear();

    g_adc_init_calls.clear();
    g_adc_read_calls.clear();
    g_adc_dma_init_calls.clear();
    g_adc_dma_start_count = 0;
    g_adc_dma_stop_count = 0;
    g_adc_read_value = 0;
    g_adc_read_status = 0;
    g_timer_trgo_calls.clear();

    g_usb_init_calls.clear();
    g_usb_start_count = 0;
    g_usb_stop_count = 0;
    g_usb_process_rx_fifo_count = 0;
    g_usb_enumerated = false;
    g_usb_initialized = false;
    g_usb_started = false;
    g_usb_init_status = 0;
    g_usb_start_status = 0;
    g_usb_events.clear();
    g_usb_event_read_pos = 0;

    g_usb_ep0_init_count = 0;
    g_usb_ep0_setup_calls.clear();
    g_usb_ep0_send_calls.clear();
    g_usb_ep0_ops.clear();
    g_usb_ep0_zlp_count = 0;
    g_usb_ep0_in_complete_count = 0;
    g_usb_ep0_stall_count = 0;
    g_usb_ep0_applied_address = 0;

    g_usb_bulk_init_calls.clear();
    g_usb_bulk_deinit_calls.clear();
    g_usb_bulk_rearm_out_calls.clear();
    g_usb_bulk_clear_halt_calls.clear();
    g_usb_bulk_reset_fifo_map_count = 0;
    g_usb_bulk_send_calls.clear();
    g_usb_bulk_ep_initialized[0] = false;
    g_usb_bulk_ep_initialized[1] = false;
    g_usb_bulk_ep_initialized[2] = false;
    g_usb_bulk_ep_in_halted[0] = false;
    g_usb_bulk_ep_in_halted[1] = false;
    g_usb_bulk_ep_in_halted[2] = false;
    g_usb_bulk_ep_out_halted[0] = false;
    g_usb_bulk_ep_out_halted[1] = false;
    g_usb_bulk_ep_out_halted[2] = false;
    g_usb_bulk_tx_ready = true;
    g_usb_bulk_send_status = 0;
    g_usb_bulk_rx_packets.clear();
    g_usb_bulk_rx_read_pos = 0;

    g_usb_host_init_count = 0;
    g_usb_host_stop_count = 0;
    g_usb_host_wait_count = 0;
    g_usb_host_wait_timeout_ms = 0;
    g_usb_host_init_status = 0;
    g_usb_host_wait_status = 0;
    g_usb_host_enum_status = 0;
    g_usb_host_initialized = false;
    g_usb_host_device_present = false;
    g_usb_host_msc_stick = false;
    g_usb_host_msc_sectors = 64;
    g_usb_host_control_calls.clear();
    g_usb_host_bulk_calls.clear();
    g_usb_host_msc_disk.clear();

    g_sdio_init_count = 0;
    g_sdio_init_return_code = 0;
    g_sdio_read_block_calls.clear();
    g_sdio_write_block_calls.clear();
    g_sdio_read_blocks_calls.clear();
    g_sdio_write_blocks_calls.clear();
    g_sdio_read_status = 0;
    g_sdio_write_status = 0;
    g_sdio_read_data.clear();
    g_sdio_card_present = true;
    g_sdio_get_card_info_count = 0;
    g_sdio_rca = 0x1234;
    g_sdio_block_count = 15523840;
    g_sdio_block_size = 512;
    g_sdio_high_capacity = true;
    g_sdio_transfer_mode = 0;
    g_sdio_dma_fallback_count = 0;
    g_sdio_dma_fail_once = false;

    g_sd_spi_init_count = 0;
    g_sd_spi_init_return_code = 0;
    g_sd_spi_read_block_calls.clear();
    g_sd_spi_write_block_calls.clear();
    g_sd_spi_read_blocks_calls.clear();
    g_sd_spi_write_blocks_calls.clear();
    g_sd_spi_read_status = 0;
    g_sd_spi_write_status = 0;
    g_sd_spi_read_data.clear();
    g_sd_spi_card_present = true;
    g_sd_spi_rca = 0;
    g_sd_spi_block_count = 0;
    g_sd_spi_block_size = 512;
    g_sd_spi_high_capacity = true;

    g_crc_init_count = 0;
    g_crc_reset_count = 0;
    g_crc_deinit_count = 0;
    g_crc_accumulate_inputs.clear();
    g_crc_accumulate_result = 0;
    g_crc_compute_inputs.clear();
    g_crc_compute_length = 0;
    g_crc_compute_result = 0;
    g_crc_init_return_code = 0;

    g_flash_init_count = 0;
    g_flash_unlock_count = 0;
    g_flash_lock_count = 0;
    g_flash_erase_sector_calls.clear();
    g_flash_program_addresses.clear();
    g_flash_program_bytes.clear();
    g_flash_sector_count = 16;
    g_flash_init_return_code = 0;
    g_flash_unlock_return_code = 0;
    g_flash_erase_return_code = 0;
    g_flash_program_return_code = 0;
    g_flash_boot_bank = 1;
    g_flash_set_program_bank_calls.clear();
}

} // namespace test
} // namespace hephaestus
