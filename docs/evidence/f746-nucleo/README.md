# NUCLEO-F746ZG hardware evidence

These are the final runs of every F746 qualification image, all built from commit `3eb5b80` on `feature/stm32f746-support` and run on 2026-12-16 (UTC+11). Each `.log` is the ST-LINK VCP console of one run with CR removed. Each `.json` is the runner report; it holds the host-side checks the target cannot fake, such as ping, UDP and TCP content checks, the reset seen on the console, and RCC_CSR read over SWD. Absolute paths in the reports were rewritten to repository-relative ones.

| Image | Runner | Target | Host | Status |
|---|---|---|---|---|
| `hephaestus_stm32f746_suite` | `tools/run_stm32f746_hw.py` | 28/28 | probe serial, IDCODE `0x10016449`, flash firmware back after `reset run` | PASS |
| `hephaestus_stm32f746_eth` (DTCM arena) | `tools/run_stm32f746_eth.py` | 11/11 | ping 100x56 and 20x1472 with DF; UDP echo 400/400; burst 2000x1024 | PASS |
| `hephaestus_stm32f746_eth_sram1` (SRAM1 arena) | `tools/run_stm32f746_eth.py` | 11/11 | same checks | PASS |
| `hephaestus_stm32f746_iwdg` | `tools/run_stm32f746_reset.py --expect iwdg` | 2/2 | reset seen on the console; IWDGRSTF set, WWDGRSTF clear | PASS |
| `hephaestus_stm32f746_wwdg` | `tools/run_stm32f746_reset.py --expect wwdg` | 6/6 | reset seen on the console; WWDGRSTF set, IWDGRSTF clear | PASS |
| `hephaestus_stm32f746_storage` | `tools/run_stm32f746_hw.py` | 6/6 | full-flash SHA-256 after the run equals the pre-work backup | PASS |
| `charon_consumer` (Charon v0.2.0 on the installed package) | `qualification/charon_consumer/run_consumer.py` | 20/20 | ARP MAC; ping 50x56 and 10x1472 with DF; UDP 200 content-checked plus 1472 B; TCP echo of 5x64 KiB, every byte checked | PASS |

The full 1 MiB flash read over SWD before any work, after the first storage run, and after the final runs all hash to `2371c663399ce6f2475f09cc6542f67a7d9bfab53c694e38563b73c28c0e9a38`. The dumps stay out of git (they contain the Charon firmware image).

What these runs do not cover is listed in `docs/design/stm32f746-port.md`: USB, CAN on a bus, RS-485 traffic, SPI or I2C with a device, and SDMMC.

## SHA-256

```
6485e1ba1fcfd28957ba01de61e3ba305cbcc310a526d4cc7ee7f7783ac5aab4  suite.log
710f597d8b2d908cb5f0fd71b3a99b3c0657b91033a7cae5668d4b984ccfe602  eth_dtcm.log
6893d15c1b0708489e968dac92608b4d39b6390d981ed3beab5f986c01821f73  eth_sram1.log
2ed5d1679a1821a99eabffb788029b2fb1c7c52f93518b5d1c98260362ba2b70  iwdg.log
be730b4ea48917b3a7f95aff665047a50375aa764c445fba5dd99950354f378e  wwdg.log
846b2233b2e84cbcdf48d029750eec18709f101a4accaffe40c7d2d82d1cd80c  storage.log
46d3e6842df84b2cd99ae64a9ae77d19f77243768e635be2e127fbdf43bd89d7  charon_consumer.log
8ca440f15af8a784fb5a2ac563745ed117fde70b58a4855ae92d465f9c7a00da  suite.json
d15c4959d4c31c8232acbfa4f486c778af8682b9e4e5f91c376fe0aa32e70f2c  eth_dtcm.json
01422fcb2ad2cca864cde6988c8515399b1d90c8dff3e895884ddec4eacd8389  eth_sram1.json
b0104b957cad65b1c5dba55081c22bc408886f1f58c3d2bb2fb7b92c59fd0f7f  iwdg.json
76311d1a15d607a3030da2378f9989114c2dbdb3d41826a2165c9da25da03c56  wwdg.json
5be08214e5ba70663a7dcd967bd4b5ed8e48cc09e0ccc96b62fc159befb19821  storage.json
0701cf66ebf268c785b1b2e97d4f2804218c9411ce4e729db9bb535ae2ed66b1  charon_consumer.json
```
