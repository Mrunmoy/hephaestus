# NUCLEO-F746ZG hardware evidence

These are the final runs of the F746 qualification images. All but `storage` were built from commit `78b0b8f` on `feature/stm32f746-support` and run on 2026-12-17 (UTC+11), after the review fixes and the UART lock change. The `storage` run is from commit `3eb5b80` on 2026-12-16. It programs and erases a flash sector and needs a full-flash backup, and none of the later changes touch the flash driver, so it was not repeated. Each `.txt` is the ST-LINK VCP console of one run with CR removed. Each `.json` is the runner report; it holds the host-side checks the target cannot fake, such as ping, UDP and TCP content checks, the reset seen on the console, and RCC_CSR read over SWD. Absolute paths in the reports were rewritten to repository-relative ones.

| Image | Runner | Target | Host | Status |
|---|---|---|---|---|
| `hephaestus_stm32f746_suite` (SPI3 sampler change on top of `78b0b8f`) | `tools/run_stm32f746_hw.py` | 28/28 | probe serial, IDCODE `0x10016449`, flash firmware back after `reset run` | PASS |
| `hephaestus_stm32f746_eth` (DTCM arena) | `tools/run_stm32f746_eth.py` | 11/11 | ping 100x56 and 20x1472 with DF; UDP echo 400/400; burst 2000x1024 | PASS |
| `hephaestus_stm32f746_eth_sram1` (SRAM1 arena) | `tools/run_stm32f746_eth.py` | 11/11 | same checks | PASS |
| `hephaestus_stm32f746_iwdg` | `tools/run_stm32f746_reset.py --expect iwdg` | 2/2 | reset seen on the console; IWDGRSTF set, WWDGRSTF clear | PASS |
| `hephaestus_stm32f746_wwdg` | `tools/run_stm32f746_reset.py --expect wwdg` | 6/6 | reset seen on the console; WWDGRSTF set, IWDGRSTF clear | PASS |
| `hephaestus_stm32f746_storage` (`3eb5b80`) | `tools/run_stm32f746_hw.py` | 6/6 | full-flash SHA-256 after the run equals the pre-work backup | PASS |
| `charon_consumer` (Charon v0.2.0 on the installed package) | `qualification/charon_consumer/run_consumer.py` | 20/20 | ARP MAC; ping 50x56 and 10x1472 with DF; UDP 200 content-checked plus 1472 B; TCP echo of 5x64 KiB, every byte checked | PASS |

On 2026-12-16 the full 1 MiB flash read over SWD before any work, after the first storage run, and after the `3eb5b80` runs all hashed to `2371c663399ce6f2475f09cc6542f67a7d9bfab53c694e38563b73c28c0e9a38`. The dumps stay out of git (they contain the Charon firmware image). The later runs load RAM images only and do not write flash; the flash was not hashed again after them.

## Found while re-verifying

Re-running the `e54ec34` images (the first round of review fixes) found two faults, both fixed in `60ec18c`:

- **ETH RX poll demand.** `recv()` issued a receive poll demand on every recycled descriptor. On silicon this made the RX DMA re-fetch a descriptor the CPU still owned and suspend once per frame: 1916 RBUS events and about 140 frames lost in the 2000-frame UDP burst, against 0 and 2000/2000 at `3eb5b80`. `handle_irq()` now latches RBUS and `recv()` polls only when RX was suspended. The burst is 2000/2000 with 0 RBUS on both arenas again.
- **WWDG early-wakeup reset.** `stm32_uart::write()` held the IRQ lock for a whole string, about 4 ms for one console line. The WWDG image refreshes from the early-wakeup IRQ with one 606 us tick of margin, so a line printed across an EWI reset the board (RCC_CSR `0x44000000`, WWDGRSTF). Whether a run hit this depended only on code layout: the `3eb5b80` image passed, the `e54ec34` image failed 4 of 4. `60ec18c` worked around it in the test harness.

## UART lock change (`78b0b8f`)

`stm32_uart::put_char()` and `write()` now wait for TXE with interrupts enabled and mask them only to recheck TXE and store one character. The test harness went back to `uart_write_string()`, so the WWDG image prints whole lines through the driver again: 6 of 6 runs passed with the new driver before the ETH change below, and 3 of 3 on `78b0b8f`.

The changed code layout surfaced a second ETH RX fault. A suspended RX DMA is parked on the oldest descriptor, the first one `recv()` recycles; resuming it after that one recycle left it one descriptor ahead of the CPU, so it suspended on every frame for the rest of the burst: about 1920 RBUS and 1858/2000 echoed, twice in a row, while the `5ac20d7` image gave 0 and 2000/2000 on the same day. `recv()` now resumes the DMA once half the ring is back or the ring drains. On `78b0b8f` both arenas echo 2000/2000 with 0 RBUS. No suspension happened in those runs, so the new resume path is covered by the host tests only.

The suite's `spi3-mosi-sck-pad-decode` case sampled SCK in software with interrupts enabled while an IRQ-driven transfer ran, with 2.4 us per half clock. It missed one edge in some runs, depending on code layout rather than on the UART driver: 3 of 13 runs failed on `78b0b8f`, 4 of 10 on the same tree with the old UART driver, 0 of 6 on `5ac20d7`. The sampling loop now feeds SPI3 itself, one byte at a time with interrupts masked, so SCK runs only while the loop is watching; the interrupt-driven transfer still runs afterwards for the MISO pull-up case. The recorded suite run is from that image, which passed 15 of 15 runs.

The first `eth_sram1` run after `eth_dtcm` failed `eth-arp-answered` because the host still had the board's MAC cached and sent no ARP request. The recorded runs wait about 95 s between images so the neighbour entry goes stale and the host ARPs again.

What these runs do not cover is listed in `docs/design/stm32f746-port.md`: USB, CAN on a bus, RS-485 traffic, SPI or I2C with a device, and SDMMC.

## SHA-256

```
1ba932be544c88091c7b9e02a4b09a8f62fa83dda8aea0017048c5fc8f391883  suite.txt
98fe10fa4d8e5f22163989204845f94f585bf0025f3930aafcfb917066737295  eth_dtcm.txt
b046841f125b44eb17640d2be80cf0f1f4f7b815fd7734823beb3c4db4ddd488  eth_sram1.txt
6d4340c91cb6aa5acbbe1a48d3056da8ccc4b812a2e0d25d7229d6f94e009bee  iwdg.txt
c56a3b20dfe0d5baa49933f28dc3a89a341275462265fe140f4f4403cf7d419c  wwdg.txt
846b2233b2e84cbcdf48d029750eec18709f101a4accaffe40c7d2d82d1cd80c  storage.txt
75b8aa68cc71d8257802e567951e21f4e436a66247c52943647016fd406c5369  charon_consumer.txt
d9004d405d04428086e070f4b79c17f322668229e806c3e54c807036462171b4  suite.json
dd89eb2847d558af97b4ab930b9bac65b3ca6bf0f246bb34d401b45d1f422569  eth_dtcm.json
f6c769fd7393c9aca1af7bdf48f62f2b06a530d2cb87c9bb2035a58c4a217380  eth_sram1.json
f6b4479d3e5af4a632295db6f541bdb0ef0ba08b85708370bf7600a169e16a94  iwdg.json
7e40cb18b300a26b268367d974ac5aa5bca4c66a761173131744c973fc3ba599  wwdg.json
5be08214e5ba70663a7dcd967bd4b5ed8e48cc09e0ccc96b62fc159befb19821  storage.json
128c6d127c0f56427515d34d67c5d4f1c96201353f598d42345b612649cb400d  charon_consumer.json
```
