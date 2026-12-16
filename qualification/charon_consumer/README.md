# Charon v0.2.0 on Hephaestus: NUCLEO-F746ZG qualification consumer

This is a standalone CMake project. The Hephaestus root build does not include it. It runs the
**published** Charon v0.2.0 ARM package (prebuilt static archives, unmodified) on a
NUCLEO-F746ZG, using the Hephaestus STM32F746 Ethernet driver (`hephaestus::drivers::stm32_eth`).
Both libraries are consumed only through their installed CMake packages.

## What it shows

- The prebuilt Charon Cortex-M4F hard-float archives link into a Cortex-M7 image built with
  `-mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard`. The image has no heap allocator, no
  exception runtime and no RTTI. The build checks this with `nm` (`check_no_alloc.cmake`).
- `hephaestus_frame_driver.hpp`, a header-only `charon::pal::frame_driver` written against the
  public Hephaestus driver API, is enough to carry Charon's Ethernet, ARP, IPv4, ICMPv4, UDP and
  TCP traffic on real hardware. Checksum offload is off, so Charon computes every checksum.
- The two observers check each other. The host checks every reply byte for byte. The target
  reports Charon, adapter and driver counters. After `stop()` and `deinit()`, the target reports
  whether the DMA still owns memory (`k_device_owned`) and does not hide it.

## Target behaviour (`main.cpp`)

- Console: USART3 on PD8/PD9 (AF7), 115200 baud. Output uses the
  `hw_tests/common/test_harness.hpp` format (`MSOS_CASE` / `MSOS_METRIC` / `MSOS_SUMMARY`).
  Suite name: `charon-v0.2.0-on-hephaestus`.
- Identity: MAC `02:43:48:46:07:46` with static IPv4 `192.168.8.112/24` and gateway
  `192.168.8.1`. This is the board's existing DHCP-lease identity, so no new station appears on
  the LAN. There is no DHCP client.
- Services:
  - ICMP echo, answered by Charon's `icmp_layer`.
  - UDP echo on port 7.
  - TCP echo on port 7. It handles sequential connections, with up to 4 at a time. When
    Charon's 8 KiB TX ring is full, the server stages at most one segment and closes the
    receive window with `set_recv_paused` until the stage drains. This gives backpressure for
    streams of any length.
- Memory: all caller-owned and static.
  - Charon packet pool: 24 x 1600 B.
  - `tcp_layer` (8 TCBs with 8 KiB TX rings).
  - Ethernet arena: 8 TX + 16 RX descriptors and buffers in DTCM `.dma_buffers`.
  - Stack objects are constructed once with placement new into static storage. That avoids
    heap use, `atexit` and static-init guards.
- Clocks: TIM5 provides the microsecond clock (`hal::clock_us`). Charon gets real milliseconds
  with the sub-millisecond remainder carried over. The driver environment gets a `delay_us`
  driven by TIM5.
- Entropy comes from the STM32 RNG (`hal::rng`). If the RNG fails, a xorshift generator takes
  over, and its use is counted (`entropy_fallbacks`).
- Run sequence:
  1. Bring up the PHY: soft reset, then auto-negotiation for up to 8 s.
  2. `set_link`, then `start`, then print `ETH_READY`.
  3. Run the poll loop for `CONSUMER_SECONDS` (default 120), or until the console receives
     `q`. During the loop the PHY is polled every 250 ms and a `CONSUMER_BEAT` line is printed
     every 10 s.
  4. Print all counters.
  5. Record the cases.
  6. `stop()` and `deinit()`. Their return codes are printed as metrics, and `ETH_DEVICE_OWNED`
     is printed when either returns `k_device_owned`.
  7. Print `MSOS_SUMMARY`.
- Cases:
  - `heph-env-complete`, `eth-init-rmii`, `phy-lan8742a-id`, `phy-soft-reset`,
    `phy-autoneg-link-up`, `eth-start`
  - `charon-stack-wired`, `charon-netif-link-up`
  - `link-up-at-end`, `frames-rx-tx-nonzero`, `driver-no-fatal-or-tx-errors`,
    `adapter-no-tx-would-block`
  - `icmp-echo-replied`, `udp-echo-replied`
  - `tcp-connections-accepted`, `tcp-bytes-echoed`, `tcp-echo-integrity`,
    `tcp-echo-64k-per-connection`
  - `stack-headroom` (the stack is painted at boot)
  - `eth-stop-deinit`

## Provenance

| Item | Value |
|---|---|
| Charon release | tag `v0.2.0`, commit `626b06e6bbb665416a256ff3efa14cbf631ef4e1` |
| Charon package | `charon-v0.2.0-arm-cortex-m4.tar.gz`, sha256 `be6a9ec18021c005429eb3da413d334cb5fd9e96bbc3c1a33dd8848680fe1afa` (matches the release `SHA256SUMS.txt` / `PROVENANCE.json`) |
| Charon ABI | Cortex-M4F, `Tag_ABI_VFP_args: VFP registers`, `Tag_ABI_HardFP_use: SP only`, MinSizeRel |
| Hephaestus | branch `feature/stm32f746-support`, commit `fde55574ad6ef65ea0e851927cbde4bd2632ec93`, preset `cross-stm32f746-release`, installed to a scratch prefix |
| Toolchain | Arm GNU Toolchain 12.3.Rel1 (`arm-none-eabi-g++ 12.3.1`), from `nix develop` in the Hephaestus tree |

The only Charon code in the image is the published archives. The Ethernet driver in Charon's
own F746 harness (`hw_qual/stm32f746/stm32f7_eth_driver.*`) is **not** used.
`hephaestus_frame_driver` replaces it.

## Build (inside the Hephaestus `nix develop` shell)

```sh
H=/home/mrumoy/sandbox/cpp/hephaestus-f746
S=/tmp/claude-1000/s/803805754135/scratchpad          # any scratch directory
CHARON_PKG=$S/charon-release/pkg/charon-v0.2.0-arm-cortex-m4   # extracted, sha256-checked package

nix develop "$H" --command bash -c "
  cmake --preset cross-stm32f746-release -B $S/heph-f746-rel &&
  cmake --build $S/heph-f746-rel &&
  cmake --install $S/heph-f746-rel --prefix $S/heph-f746-install &&
  cmake -S $H/qualification/charon_consumer -B $S/charon-consumer-build -G Ninja \
        -DCMAKE_TOOLCHAIN_FILE=$H/cmake/toolchains/arm-none-eabi-gcc.cmake \
        -DHEPHAESTUS_SOC=stm32f746zgt6 \
        -DCMAKE_PREFIX_PATH='$S/heph-f746-install;$CHARON_PKG' &&
  cmake --build $S/charon-consumer-build"
```

Optional settings:

- `-DCONSUMER_SECONDS=<n>` sets the poll-loop length.
- `-DHEPHAESTUS_SOURCE_DIR=<tree>` sets the tree that supplies the reused startup files.

The post-build step prints `arm-none-eabi-size` and runs `check_no_alloc.cmake`. That script
fails the build if the ELF defines or references any of these:

- `malloc`, `free`, `calloc`, `realloc` and their `_r` variants
- `_sbrk`
- `operator new` / `operator delete`
- `__cxa_allocate_exception`, `__cxa_throw`, `__cxa_begin_catch`
- `__gxx_personality_v0`, `__cxa_atexit`, `__cxa_guard_acquire`, `__dynamic_cast`

Reused by path from the Hephaestus tree (RAM image only, never a flash image):

- `hw_tests/startup/stm32f746zgt6/startup.s`
- `hw_tests/startup/stm32f746zgt6/system_init.cpp`: clock tree to 216 MHz, I/D-cache on, VTOR
  pointed at SRAM1.
- `hw_tests/startup/stm32f746zgt6/linker_ram.ld`: vectors, code and data in SRAM1; DMA arena and
  the stack in DTCM. The stack is first in DTCM, so an overflow runs off the bottom of DTCM
  instead of into the DMA descriptors. That it faults there has not been shown. Its size is set with `CONSUMER_STACK_BYTES`, default 16 KiB.
- `hw_tests/common/test_harness.hpp`: header-only, uses only the public `hal/uart.hpp`.

### Build result (fde5557, `CONSUMER_SECONDS=120`)

| Section | Address | Size |
|---|---|---|
| `.isr_vector` | `0x20010000` (SRAM1) | 456 B |
| `.text` | `0x200101c8` | 42,092 B |
| `.rodata` | `0x2001a638` | 4,656 B |
| `.data` | `0x2001b888` | 148 B |
| `.bss` | `0x2001b920` | 126,552 B |
| `.dma_buffers` | `0x20000000` (DTCM) | 37,632 B |
| `._stack` | `0x20009300` (DTCM) | 8,192 B |

- `arm-none-eabi-size`: text 47,212, data 172, bss 172,376. The bss figure includes the DTCM
  NOLOAD sections.
- SRAM1 used: 173,944 of 245,760 B.
- No-alloc check: none of the forbidden symbols appear. The only libc in the image is
  `memcpy`, `memmove`, `memset`, `memcmp` (newlib-nano) and `__libc_init_array`.
- Charon archive members linked: `core` (checksum, packet_buffer), `netif`, `eth`, `arp`,
  `ipv4` (ipv4_layer, reassembly), `ipv6` (header only), `icmp`, `udp`, `tcp` (tcp_layer, rtt,
  congestion, header).

## Run (hardware: the parent/owner runs this, not the build)

```sh
python3 $H/qualification/charon_consumer/run_consumer.py \
    --elf $S/charon-consumer-build/charon_consumer.elf --iface enp0s31f6
```

`run_consumer.py` reuses the helpers in `tools/run_stm32f746_hw.py`: ST OpenOCD, ST-LINK serial
check, VCP busy check, `DBGMCU_IDCODE` = 0x449, RAM `load_image` + `verify_image`, then start at
the image's own vectors. It refuses an ELF whose `.isr_vector` is not in SRAM1. After
`ETH_READY` the host:

1. Pings 50 x 56 B, then 10 x 1472 B with DF (`-M do`). The large pings make 1514-byte frames.
2. Sends 200 UDP echo datagrams to port 7, each content-checked. Sizes range from 1 to 1472 B.
3. Opens 5 sequential TCP connections to `192.168.8.112:7`. Each sends 64 KiB of deterministic
   pseudo-random data (`random.Random(0xC4A2 + i)`) while reading concurrently, then
   half-closes, reads the echo to EOF and compares it byte for byte. Per-connection echo
   throughput is recorded.
4. Checks the kernel neighbour entry (MAC).
5. Sends `q`, waits for `MSOS_SUMMARY`, and runs `reset run` to bring the flash firmware back.

Output goes to `build/hw-reports/charon_consumer.json` (report) and
`build/hw-reports/charon_consumer.log` (raw console). Overall PASS needs the target summary to
be PASS and every host check to pass.

## Gaps found in the Hephaestus public API

1. **No public SoC environment.** `soc::env()` is in the private `src/stm32f746zgt6/soc_env.*`,
   so the consumer builds its own `core::environment`. The bus, D-cache ops, RCC gate,
   `k_stm32f746_rcc_desc` and the `system_core_clock` / `g_apb*_clock` globals are public. The
   pieces that are not public:
   - The Cortex-M `irq_guard_policy` (PRIMASK) and `irq_controller` (NVIC) are not exported, so
     `main.cpp` repeats about 40 lines of inline asm and NVIC register writes.
   - No `core::monotonic_clock` is exported for the F746, so the consumer wraps `hal::clock_us`
     itself.

   Minimal workaround: copy the `soc_env.cpp` pattern. Suggested fix: export
   `drivers::cortex_m_primask_guard` / `drivers::nvic_irq_controller`, or a
   `hal::platform_env()` accessor.
2. **Two RCC clock-gate instances.** The HAL keeps its own private `stm32_rcc_clock_gate`, and
   the consumer's environment adds a second one for `stm32_eth`. Both do read-modify-write under
   PRIMASK, so on this single core the writes are serialised and this is harmless. Some of those
   writes go to the same register: `AHB1ENR` holds both the GPIO and the ETHMAC clocks. The RCC
   still has two owners, and no single place records which peripherals are enabled.
3. **Startup, clock-tree init and the linker script are not installed.** An out-of-tree
   consumer cannot produce a bootable F746 image from the installed package alone. This project
   reuses `hw_tests/startup/stm32f746zgt6/*` by path. `system_init.cpp` itself needs only public
   headers.
4. **`test_harness.hpp` is not installed.** It is included by path. It uses only public HAL
   headers.
5. **Stack size and placement (fixed during qualification).** At first `linker_ram.ld` fixed
   `_stack_size = 8K` and put the stack above the DMA arena. The first run used all 8 KiB. The
   overflow then reached the ETH descriptors and caused an ETH DMA fatal bus error, after which
   the driver refused every send. The script now accepts `--defsym=_stack_size=...` and puts
   the stack at the base of DTCM. The consumer paints the stack at boot and reports
   `stack_used_bytes`, which the `stack-headroom` case checks.
6. **`hal::clock_us()` is 32-bit.** It wraps after about 71 minutes. Both clock adapters extend
   it, which is fine for polled use.
7. **The ETH IRQ binding is by symbol name.** `startup.s` points vector 61 at a weak
   `eth_irq_handler`, and the application must forward it to `stm32_eth::handle_irq()`. This
   matches `hw_tests/stm32f746_eth.cpp`. It is not a gap in itself, but no public header
   documents it.

## Charon v0.2.0 API notes and surprises

- **`CHARON_TCP_*` macros change the layout of `tcp_layer`.** The macros are
  `CHARON_TCP_MAX_CONNECTIONS`, `CHARON_TCP_TX_BUFFER_SIZE`, `CHARON_TCP_RX_WINDOW_SIZE` and
  `CHARON_TCP_OOO_SLOTS`. The prebuilt archive uses the defaults (8 connections, 8 KiB TX
  ring, 8 KiB RX window, 4 OOO slots). A consumer must **not** define these macros, or its view
  of the class would differ from the archive's (an ODR violation). As a result `tcp_layer` is
  about 67 KiB of static RAM whether or not it is used.
- **A peer FIN can arrive with no `on_tcp_closed(ok)` callback.** In `tcp_layer.cpp` at v0.2.0,
  `on_ipv4_payload` returns the flush/ACK error before the `notify_fin` callback. So when the
  ACK for a peer FIN fails to transmit, the observer is never told. The connection then sits in
  `close_wait`. The echo service also polls `state_of() == close_wait`, and counts these cases
  as `echo_fin_without_callback`.
- **Pausing drops buffered segments.** `set_recv_paused(true)` drops buffered out-of-order
  segments, and no payload is delivered while paused. The peer retransmits once the window
  reopens. This is why one segment of staging is enough.
- **`core::result::value()` uses `assert`.** The image must build with `NDEBUG` (the MinSizeRel
  default) or it pulls in newlib's `__assert_func` and `fprintf`.
- **Unaligned accesses.** The archives carry `Tag_CPU_unaligned_access: v6`, while the
  Hephaestus F746 flags use `-mno-unaligned-access`. Charon may perform unaligned accesses. That
  is fine on Cortex-M7 Normal memory (SRAM1, DTCM), because `system_init` does not set
  `CCR.UNALIGN_TRP`. Charon objects must not be placed in Device memory.
- **Imported configurations.** The package ships only the MinSizeRel configuration. The
  consumer maps the other configurations to it.

## Not verified here

This build was produced without touching hardware. The run, and every number it would produce
(throughput, stack use, pool low-water), still has to come from `run_consumer.py` on the board.
