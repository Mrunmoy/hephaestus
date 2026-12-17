# NUCLEO-F746ZG hardware evidence

These are the final runs of the F746 qualification images. All but `storage` were built from commit `60ec18c` on `feature/stm32f746-support` and run on 2026-12-17 (UTC+11), after the review fixes. The `storage` run is from commit `3eb5b80` on 2026-12-16. It programs and erases a flash sector and needs a full-flash backup, and the review fixes do not touch the flash driver, so it was not repeated. Each `.txt` is the ST-LINK VCP console of one run with CR removed. Each `.json` is the runner report; it holds the host-side checks the target cannot fake, such as ping, UDP and TCP content checks, the reset seen on the console, and RCC_CSR read over SWD. Absolute paths in the reports were rewritten to repository-relative ones.

| Image | Runner | Target | Host | Status |
|---|---|---|---|---|
| `hephaestus_stm32f746_suite` | `tools/run_stm32f746_hw.py` | 28/28 | probe serial, IDCODE `0x10016449`, flash firmware back after `reset run` | PASS |
| `hephaestus_stm32f746_eth` (DTCM arena) | `tools/run_stm32f746_eth.py` | 11/11 | ping 100x56 and 20x1472 with DF; UDP echo 400/400; burst 2000x1024 | PASS |
| `hephaestus_stm32f746_eth_sram1` (SRAM1 arena) | `tools/run_stm32f746_eth.py` | 11/11 | same checks | PASS |
| `hephaestus_stm32f746_iwdg` | `tools/run_stm32f746_reset.py --expect iwdg` | 2/2 | reset seen on the console; IWDGRSTF set, WWDGRSTF clear | PASS |
| `hephaestus_stm32f746_wwdg` | `tools/run_stm32f746_reset.py --expect wwdg` | 6/6 | reset seen on the console; WWDGRSTF set, IWDGRSTF clear | PASS |
| `hephaestus_stm32f746_storage` (`3eb5b80`) | `tools/run_stm32f746_hw.py` | 6/6 | full-flash SHA-256 after the run equals the pre-work backup | PASS |
| `charon_consumer` (Charon v0.2.0 on the installed package) | `qualification/charon_consumer/run_consumer.py` | 20/20 | ARP MAC; ping 50x56 and 10x1472 with DF; UDP 200 content-checked plus 1472 B; TCP echo of 5x64 KiB, every byte checked | PASS |

On 2026-12-16 the full 1 MiB flash read over SWD before any work, after the first storage run, and after the `3eb5b80` runs all hashed to `2371c663399ce6f2475f09cc6542f67a7d9bfab53c694e38563b73c28c0e9a38`. The dumps stay out of git (they contain the Charon firmware image). The `60ec18c` runs load RAM images only and do not write flash; the flash was not hashed again after them.

## Found while re-verifying

Re-running the `e54ec34` images (the first round of review fixes) found two faults, both fixed in `60ec18c`:

- **ETH RX poll demand.** `recv()` issued a receive poll demand on every recycled descriptor. On silicon this made the RX DMA re-fetch a descriptor the CPU still owned and suspend once per frame: 1916 RBUS events and about 140 frames lost in the 2000-frame UDP burst, against 0 and 2000/2000 at `3eb5b80`. `handle_irq()` now latches RBUS and `recv()` polls only when RX was suspended. The burst is 2000/2000 with 0 RBUS on both arenas again.
- **WWDG early-wakeup reset.** `stm32_uart::write()` holds the IRQ lock for a whole string, about 4 ms for one console line. The WWDG image refreshes from the early-wakeup IRQ with one 606 us tick of margin, so a line printed across an EWI reset the board (RCC_CSR `0x44000000`, WWDGRSTF). Whether a run hit this depended only on code layout: the `3eb5b80` image passed, the `e54ec34` image failed 4 of 4. The test harness now prints one character per lock; the image passed 8 of 8 runs afterwards. The UART driver still holds the lock for a whole `write()`.

The first `eth_sram1` run after `eth_dtcm` failed `eth-arp-answered` because the host still had the board's MAC cached and sent no ARP request. The recorded runs wait about 95 s between images so the neighbour entry goes stale and the host ARPs again.

What these runs do not cover is listed in `docs/design/stm32f746-port.md`: USB, CAN on a bus, RS-485 traffic, SPI or I2C with a device, and SDMMC.

## SHA-256

```
e8d3adfb8131191f8bd2654699cdd783bee9b59e4f393c8391d1e7094c61922b  suite.txt
20bd0a68f7c3a01983a3e5231b069fa893a5aa7b9412930fc8a33404ac91fa94  eth_dtcm.txt
3ce30bb65af3b516820adc3cf36b5bcbadead864b8b486feb1c2a112ae8ebf5e  eth_sram1.txt
2ed5d1679a1821a99eabffb788029b2fb1c7c52f93518b5d1c98260362ba2b70  iwdg.txt
c56a3b20dfe0d5baa49933f28dc3a89a341275462265fe140f4f4403cf7d419c  wwdg.txt
846b2233b2e84cbcdf48d029750eec18709f101a4accaffe40c7d2d82d1cd80c  storage.txt
066b7462dcffbd670a52bca28611fd20215905517fab14bafc8dfbe33899d653  charon_consumer.txt
17a590a8ba6ce0fd4403c9bff0fd09cc9ae9280a096a5521b453f980f9e75748  suite.json
5770643bf02c59c05a9d4e7287bd9dff9bafd3f087623340a78e08e9b8a3f9d3  eth_dtcm.json
bd2b28b1b65e445e43cabf939153c52e9a8df1fc320da1ee0737ffb898de837d  eth_sram1.json
149c3eb272664a26bb6326ca5ee2efdef7f815221c091c20bf57cfab66516507  iwdg.json
b57ab3ab4cad3ced13f3ca8f9eb500affdcaa1ea43f8a3d7b5a414307feb810a  wwdg.json
5be08214e5ba70663a7dcd967bd4b5ed8e48cc09e0ccc96b62fc159befb19821  storage.json
1eaffbe383143d135ac63c35bcaa692feca50b8a06aabe8bb9fb0169b2bfabc5  charon_consumer.json
```
