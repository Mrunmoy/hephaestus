# PYNQ eight-hour soak on 579225c

The run below is the original result. It is a FAIL. Later firmware that
accumulates elapsed microseconds does not change this result, and this note
does not regrade it.

## Record

- Development commit recorded with this log: `579225c555e4bd7fa20e0554f25ad7e7749c4952`. That commit is not an ancestor of published `main`. The log files in this tree are the record.
- Image: the endurance ELF from that development checkout.
- Command: `python3 tools/run_pynq_hw.py --endurance-seconds 28800 --port /dev/ttyUSB1`
- Started: 2026-12-07T00:18:48.686Z
- Ended: 2026-12-07T08:19:03.576Z
- Wall time: 28814.28 s
- Exit code: 1
- UART: `[pynq-z2 run 1/1] port=/dev/ttyUSB1 summary=0/1 (FAIL) elapsed=28814.28s`
- Case line: `MSOS_CASE:pynq-z2:endurance:FAIL`
- Summary: `MSOS_SUMMARY:pynq-z2:pass=0:total=1:result=FAIL`

The runner logs stored with this note are
`docs/evidence/pynq-soak-579225c-8h/pynq_z2_report.txt` and
`pynq_z2_report.json`. SHA-256 of the text log is
`7e2038ba81c9ae6dc484c4ced1b54379e539e2ba9c7246ef59cdc24ec1907f55`.
SHA-256 of the JSON log is
`26cab75f7acd1cc16f729058a3d115a6936f4eef6968396ae0284f6ef4d2a44c`.

## What the payload shows

| Metric | Value |
|---|---:|
| SDMA status | 0, two blocks, first byte 250 |
| Ops | 93256359 |
| Bytes | 373032636 KiB |
| Throughput | 13263382 B/s |
| Max latency | 157 us, every sample in the <200 us bucket |
| Errors | 0 |
| GEM frames | 115200 (4 x 28800), frame errors 0 |
| DMA recoveries | 28800 |
| TTC IRQs | 28788838 |
| Printed IRQ expectation | 3038683 |

GEM, SDMA, latency, and the error counters completed. The case failed the IRQ
comparison.

## Why the expectation is wrong

`hal::clock_us()` is a `uint32_t`. It wraps after 2^32 microseconds, which is
4294967296 us, about 71.58 minutes. The suite did:

```text
elapsed_us = clock_us() - t_window          // uint32_t
expect     = elapsed_us * 846354 / (847 * 1000000)
```

Unsigned subtraction is correct for one wrap and wrong for an eight-hour
window, which wraps about 6.7 times. The stored difference is the low 32 bits
of the real elapsed time. The TTC program is prescaler 127 (`/128`) and
interval register 846, so the period is 847 clocks of the prescaled CPU_1x
clock (UG585 interval mode). Nominal CPU_1x is 108333333 Hz, so the tick is
846354 Hz. That is the `846354 / 847` term.

The printed expectation 3038683 is that wrapped product. It is not the
eight-hour count. The observed 28788838 IRQs is the count the counter
accumulated. This note does not replace 3038683 with a corrected expectation
inside the original log, and it does not mark the case PASS.

A 24-hour window has the same defect. The IRQ counter itself still fits in
`uint32_t` at 24 hours (the product is about 8.6e7). The overflow is the
elapsed-microsecond sample, not the IRQ total.

## Corrected comparison, for later images only

Sample `clock_us()` at least once per second and add each `uint32_t` delta
into a `uint64_t`. Each one-second sample spans at most one wrap, so the
unsigned delta is the real gap. Compare the IRQ total with

```text
elapsed_us * 846354 / (847 * 1000000)
```

using that 64-bit elapsed value, and keep the existing two-percent slack.
`include/hephaestus/hal/time_span.hpp` is that helper. Host tests cover a
32-bit wrap, the 2^32-1 and 2^32 microsecond boundary, eight hours, and
twenty-four hours. Those tests do not rewrite this run.

## Other counters in the same image

The production drivers that wait on a register use a poll bound. Their
microsecond deadline goes through `wait_register_bits`, which now uses the
same wrap-safe elapsed helper. A poll-counted timeout is not a microsecond
deadline and was left as a count.

`stm32_timer_driver::delay_us` chunks the delay at 65000 counts.
`zynq_ttc_driver::delay_us` multiplies in `uint64_t` and chunks the ticks.
`zynq_global_timer_driver::now_us` is already 64-bit. USB host waits are
poll-counted and capped. Zynq `busy_wait_clock::now_us()` returns 0, so those
waits do not use a wall-clock deadline.

The endurance payload counters (`ops`, the latency histogram, `kib`,
throughput) still fit in `uint32_t` at the observed rate for twenty-four
hours. They are not the defect that failed this run.
