# M10: H743 async/DMA/slave, MDMA, SDHCI multi-block, endurance

Spec-first notes for the work after M9 (`861bba5`). Register behavior is taken from
RM0433 Rev 9 and UG585. Unsupported operations return `k_no_sys` or `k_invalid`.
They are not folded into the F2/F4/Zynq generic enums as if those SoCs had the block.

## SPI (RM0433 §50.11)

- SPI4 `0x40013400`, SPI5 `0x40015000`, SPI6 `0x58001400` (§2.3). Same register map as SPI1-3.
- `SPI_CFG1` bit 15 `TXDMAEN`, bit 14 `RXDMAEN`. Both stay writable while `SPE=1`.
- `SPI_CFG2` bit 29 `SSOE` is the hardware NSS output in master mode. `SSM` (bit 26) stays set
  only for software NSS. Slave hardware NSS leaves `SSM` and `SSOE` clear.
- `SPI_IER` (`0x10`) enables line up with `SPI_SR`: `RXPIE` bit 0, `TXPIE` bit 1, `EOTIE` bit 3,
  `OVRIE` bit 6, `MODFIE` bit 9.
- DMAMUX1 requests (§17, Table 124): SPI4 RX/TX 83/84, SPI5 RX/TX 85/86. SPI1-3 IDs are unchanged.
- SPI6 and I2C4 requests are on DMAMUX2 (`0x58025800`) and are serviced by BDMA, not DMA1/2.
  DMA on those instances returns `k_no_sys`. Polled and interrupt transfers still run.
- IRQ lines from the vector table: SPI4 84, SPI5 85, SPI6 86.
- RCC: `SPI4EN` APB2ENR bit 13, `SPI5EN` APB2ENR bit 20, `SPI6EN` APB4ENR bit 5 (§8.7).

`hal::spi_id` gains `spi4`..`spi6`. F2/F4 `valid_id` stays `< 3` and Cadence `instance_of`
returns `-1`, so those platforms return `k_invalid` instead of pretending the instance exists.

## I2C (RM0433 §47.7, §47.9)

- I2C4 `0x58001C00` (APB4). Event IRQ 95. `I2C4EN` is APB4ENR bit 7.
- `I2C_CR1`: `TXIE` bit 1, `RXIE` bit 2, `ADDRIE` bit 3, `NACKIE` bit 4, `STOPIE` bit 5,
  `TCIE` bit 6, `ERRIE` bit 7. `TXDMAEN`/`RXDMAEN` are bits 14/15; I2C4 DMA is BDMA and
  returns `k_no_sys` from any DMA entry point. I2C1-3 async is interrupt-driven, not DMA.
- Target mode uses `OAR1` (`0x08`, `OA1EN` bit 15) and `ADDR`/`DIR`. A 32-byte static buffer
  holds one slave transaction. A longer write is NACKed (`CR2` NACK bit 15).

## ADC (RM0433 §25.4.27, §25.6.4)

- `ADC_CFGR` `DMNGT[1:0]` is bits 1:0 (`01` one-shot, `11` circular). `CONT` is bit 13.
- `ADC_CR` bit 4 `ADSTP` stops a continuous conversion.
- The generic `adc_dma_config` is the F4 timer-trigger struct. H743 `dma_init` keeps returning
  `k_no_sys` for that struct. Continuous and DMA use `stm32_adc_h7` methods and DMAMUX1
  requests 9/10/115.
- 6-bit resolution stays `k_no_sys`.

## MDMA (RM0433 §14.5)

Independent of DMA1/2. Base `0x52000000`. Channel x:

| Register | Offset |
| --- | --- |
| CxISR | `0x40 + 0x40*x` |
| CxCR | `0x4C + 0x40*x` (`EN` bit 0, `SWRQ` bit 16) |
| CxTCR | `0x50 + 0x40*x` (`SINC=10b` increments) |
| CxBNDTR | `0x54 + 0x40*x` (`BNDT[16:0]`) |
| CxSAR | `0x58 + 0x40*x` |
| CxDAR | `0x5C + 0x40*x` |

`CTCIF` is CxISR bit 1, `TEIF` bit 0, `TCIF` bit 4. Clock is `RCC_AHB3ENR` (`0xD4`) bit 0
`MDMAEN`, reset `RCC_AHB3RSTR` (`0x7C`) bit 0. The public operation is one software-triggered
memory-to-memory block with `LAR=0`. Linked-list and hardware-request modes are not offered.

## SDHCI multi-block (UG585 Ch. 13, SDHCI)

Single-block SDMA stays. Multi-block programs the block count, sets transfer-mode multi
(bit 5), and issues CMD18/CMD25. A DMA-boundary interrupt rewrites the SDMA system address
with the value the controller already holds, which resumes the paused channel. An error
issues CMD12 (R1b, argument 0) and `soft_reset_dat`. `soft_reset_all` is not used.
ADMA2 stays unsupported.

## USB

`control` / `bulk_in` / `bulk_out` are the controller API. `enumerate_device` addresses the
device and selects `bConfigurationValue` with no class parse. `enumerate_msc` remains as a
legacy helper and is the only caller of MSC BOT/SCSI parsing. No Iris link.

## Workloads

Smoke, regression, stress, and soak share one duration knob.

- Host default (ctest) stays a short smoke. `HEPHAESTUS_WORKLOAD_SECONDS` extends it.
- PYNQ regression stays the 18-case suite, including the 5 s `soak-long`.
- `HEPHAESTUS_ENDURANCE_SECONDS` builds the same suite source as an endurance image.
  Time is accumulated in 1-second chunks so a run can pass 71 minutes without a 32-bit
  microsecond wrap. Metrics: operations, throughput, latency histogram, maximum latency,
  errors, IRQ count, DMA restart recoveries, and a final timer release check.

Measured on PYNQ-Z2 for 600 s: 1943003 DMA ops, 7772162 KiB, 13264489 B/s, every
sample under 200 us, maximum 156 us, 599921 TTC IRQs, 0 transfer errors, 0 GEM
MDIO errors, 600 DMA restarts. A 180 s run on the same image passed with the
same 156 us maximum. The host knob at 60 s completed 27050549 polled SPI
operations with 0 errors. The maximum host sample includes scheduler delay.
