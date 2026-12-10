# M11: H743 timer ADC, BDMA, USB pipes, PYNQ endurance

Spec-first notes for the work after M10. Register behavior is taken from
RM0433 Rev 9 and UG585, not from the F407 numeric codes.

## H743 timer-triggered ADC DMA

RM0433 §25.6.4 (ADC_CFGR): DMNGT is bits 1:0, EXTSEL is bits 9:5, EXTEN is bits 11:10.
EXTEN `00` is software, `01` rising, `10` falling, `11` both. DMNGT `11` is circular DMA.
The regular trigger cannot be changed on the fly (§25.6.4 note).

Table 212 is not the F407 table. The shared `adc_ext_trigger` names map as:

| Shared name | F407 code | H743 EXTSEL |
| --- | --- | --- |
| `tim3_trgo` | `0x8` | `4` (`adc_ext_trg4`) |
| `tim4_cc4` | `0x9` | `5` (`adc_ext_trg5`, TIM4_OC4) |
| `tim2_trgo` | `0x6` | `11` (`adc_ext_trg11`) |
| `tim5_cc1` | `0xA` | not in Table 212; `k_no_sys` |

`adc_trigger_edge::none` is not a timer trigger and returns `k_invalid`. `dma_init`
programs EXTSEL, EXTEN, and circular DMNGT, plus a circular DMA2 stream with HTIE, and
does not set ADSTART. `dma_start` sets ADSTART so the timer edge starts conversions.
`dma_stop` sets ADSTP, clears EXTEN and DMNGT, and stops the stream. Half and full
notifications are the existing DMA flags `k_dma_flag_half` and `k_dma_flag_complete`.
ADC3 stays on DMA2 / DMAMUX1. The software `transfer_dma` path is unchanged.

## BDMA and DMAMUX2

RM0433 §16.6 and the memory map: BDMA `0x58025400`, DMAMUX2 `0x58025800`. This is not
a DMA1/2 stream and not an MDMA channel. RCC_AHB4ENR bit 21 clocks both. Channel
registers are the classic channel DMA: ISR `0x00`, IFCR `0x04`, then CCR/CNDTR/CPAR/CM0AR
at `0x08 + 0x14*n`. CCR: EN 0, TCIE 1, HTIE 2, TEIE 3, DIR 4, CIRC 5, PINC 6, MINC 7,
PSIZE 9:8, MSIZE 11:10, MEM2MEM 14. CIRC and MEM2MEM are mutually exclusive.

DMAMUX2 Table 128: SPI6_RX 11, SPI6_TX 12, I2C4_RX 13, I2C4_TX 14. SPI1–5 stay on
DMAMUX1. SPI6 `transfer_dma` uses BDMA when a controller is supplied and returns
`k_no_sys` when it is not. I2C1–3 have no BDMA path. I2C4 DMA is an explicit method
and returns `k_no_sys` for the other instances. A missing controller is `k_no_sys`,
not a silent polled fallback.

Silicon proof for the controller is a memory-to-memory copy (request 0, MEM2MEM)
with both buffers in SRAM4. RM0433 §16.1: BDMA masters only D3 SRAM and D3
peripherals. A buffer in AXI SRAM (0x24000000) raises TEIF. SPI6 and I2C4 live
in D3, which is why their DMA is this controller. Pin loopback is not wired, so
those peripheral DMA paths stay register-simulated.

## USB

`control`, `bulk_in`, and `bulk_out` are the controller primitives. Bulk packet size
comes from `configure_bulk_pipe`, not from a stored MSC class record. `enumerate_msc`
remains a legacy helper: it parses once, programs the pipe, and returns the info to
the caller. Iris can enumerate with `enumerate_device` or its own control transfers,
then `configure_bulk_pipe`, and never call `enumerate_msc`. No Iris link.

## PYNQ timer count

The endurance timer uses prescaler 127 and interval 846. `encode_clk_cntrl` selects
divide-by-128 exactly. UG585 interval mode resets the counter when it reaches the
interval, so the period is `(interval + 1)` prescaled clocks. Nominal CPU_1x on
PYNQ-Z2 is `650e6/6 = 108333333` Hz, so the rate is `108333333/128/847 = 999.237` Hz.
A naive `1000 * seconds` ignores that ratio. Counts taken before the timed loop also
include DMA and GEM setup. The reported count is compared with the elapsed
microsecond window times that rate, not with `1000 * seconds`.

## Endurance traffic and SDMA

Each endurance second keeps the PL330 copy, then sends a short GEM0 local-loopback
burst (UG585 net_ctrl bit 1) and one PHY ID read. Loopback is cleared at the end.
No link partner is required.

When a card is inserted, endurance does one read-only CMD18 of two blocks through
`read_blocks_sdma` after CMD0/CMD8/ACMD41/CMD2/CMD3/CMD7. No erase, no write, no
`soft_reset_all`. A missing card is recorded and is not a failure.

## Measured results

H743 silicon on the FT232 console: `bdma-m2m` returned 0 with destination byte
`0xA0` from SRAM4 `0x38000000`. `adc-tim3-dma` reported flags `5` and sample0
`485`. The common suite was `7/7` with RNG skipped.

The 120 s PYNQ image observed 119955 TTC IRQs against 119954 expected, 480 of
480 local-loopback frames, and a 2-block SDMA read with status 0. The eight-hour
runs are separate. The FAIL log is `docs/evidence/pynq-soak-579225c-8h/`. The
corrected pass is `docs/evidence/pynq-soak-ab7f75e-8h/`.
