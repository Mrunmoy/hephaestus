# STM32H743 SDMMC1 eight-hour IDMA qualification

`uart.txt` is the console record of the image built from `eb587d3`.
The production driver under that image is `ac3ecda`.

SHA-256 of `uart.txt`:

`02188f8344b23312d8a7878dc4a8123e4667bfd555a4dd5f3c86b067972853bf`

Final endurance line: `elapsed_s=28800`, `ops=1428828`, `idma_xfers=1428859`,
`fallbacks=0`, `injected_errs=47`, `recovered_errs=47`, `unexpected_errs=0`,
`integrity_violations=0`, `sentinel_violations=0`. Verdict PASS.

64-sector bench on the same boot: single-block write 0.35 MiB/s, IDMA write
4.00 MiB/s, single-block read 1.82 MiB/s, IDMA read 5.20 MiB/s.
