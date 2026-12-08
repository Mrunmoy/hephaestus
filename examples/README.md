# Examples

These are complete applications. They include `hephaestus/hal` or `hephaestus/drivers` and link the exported CMake targets. They do not use the host test framework.

```bash
./tools/build.sh examples
```

That configures the host DI example and the cross examples. It does not flash a board.

A returned status of `k_device_owned` (`2` from the DMA examples) means the buffer is still in use. Those examples do not read or reuse the buffer in that case.

Flash and storage examples do not erase or program. `flash_info` reads the sector count. `qspi_id` reads the JEDEC id. `sd_identify` calls `sdio_hw_bringup()` and accepts "no card".

`platform/freertos_hook.cpp` is built only when `-DFREERTOS_DIR=` points at a FreeRTOS tree. CI does not fetch FreeRTOS.

## Coverage

| Example | F207 | F407 | H743 | PYNQ-Z2 | ZedBoard | What it checks |
|---|---|---|---|---|---|---|
| `gpio_blink` | yes | yes | yes | no PS LED | no PS LED | GPIO output |
| `gpio_input` | yes | yes | yes | | | GPIO input, PA0 |
| `uart_hello` | USART1 | USART1 | USART1 | UART0 | UART0 | polled TX and non-blocking RX |
| `timer_tick` | yes | yes | yes | yes | yes | periodic timer and PWM |
| `spi_poll` | yes | yes | yes | yes | yes | polled transfer and `spi_transfer_dma` |
| `i2c_reg` | yes | yes | yes | yes | yes | `i2c_write_read`, NACK is handled |
| `adc_poll` | yes | yes | yes | yes | yes | single conversion |
| `adc_daq` | | | ADC3 VREFINT | | | `adc_transfer_dma` |
| `crc_hw` | yes | yes | yes | `k_no_sys` | `k_no_sys` | CRC unit |
| `rng_hw` | yes | yes | yes | `k_no_sys` | `k_no_sys` | RNG |
| `watchdog_feed` | yes | yes | yes | yes | yes | init and feed |
| `flash_info` | read-only | read-only | read-only | `k_no_sys` | `k_no_sys` | sector count |
| `sd_identify` | SDIO | SDIO | SDMMC | SDHCI | SDHCI | init, no write |
| `qspi_id` | | | | yes | yes | JEDEC id, no erase |
| `gem_link` | | | | yes | yes | GEM init and link read |
| `usb_device` | yes | yes | yes | yes | yes | device init then stop |
| `usb_host` | yes | yes | yes | yes | yes | `usb_host_init` only |
| `dma_lease` | DMA2 M2M | DMA2 M2M | DMA2 M2M | PL330 | PL330 | `release_*`, keep buffer on `k_device_owned` |
| `bdma_copy` | | | yes | | | BDMA M2M and `stop` |
| `i2c_bdma` | | | I2C4 | | | `transfer_bdma` |
| `irq_dispatch` | | | | yes | yes | `periph_irq_dispatch` |
| `gpio_only` | yes | yes | yes | yes | yes | one GPIO object file, `--gc-sections` |
| `custom_env` | host | host | host | host | host | injected null environment, no MMIO |

There is no public GPIO edge-interrupt API and no UART DMA API. Those examples are not invented here.

PYNQ-Z2 and ZedBoard share the Zynq-7000 startup files. The ZedBoard targets do not compile `hw_tests/startup/zynq7000/board_pynq_z2.cpp`.

## Boards

| Board | LED | Console |
|---|---|---|
| STM32F207ZGT6 | PC13 | USART1, 115200 |
| STM32F407ZGT6 | PC13 | USART1, 115200 |
| STM32H743IIT6 | PH7, active low | USART1, 115200 |
| PYNQ-Z2 | PS GPIO is not the user LED | UART0 |
| ZedBoard | PS GPIO is not the user LED | UART0 |

## Installed package

```bash
cmake --preset cross-stm32f407-release
cmake --build --preset cross-stm32f407-release
cmake --install build/cross-stm32f407-release --prefix /tmp/hephaestus
cmake -S examples -B build/examples-f407 \
    -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/arm-none-eabi-gcc.cmake \
    -DCMAKE_PREFIX_PATH=/tmp/hephaestus \
    -DHEPHAESTUS_SOC=stm32f407zgt6
cmake --build build/examples-f407
```

A release archive also ships `examples/` and `startup/` so the same CMake invocation works from the unpacked tree.
