# Phase: SDIO (SD Card Block I/O)

## Goal

Register-level HAL driver for the STM32F4 SDIO peripheral, providing SD card
initialization, single-block read/write, and multi-block read/write. Polled
FIFO mode first; DMA deferred. Zynq stub for cross-platform builds.

## Background

### STM32F407 SDIO Peripheral

The SDIO peripheral implements the SD/SDIO/MMC card host interface. It connects
to the AHB bus and provides a 32-word FIFO for data transfer. The clock is
derived from PLL48CLK (48 MHz).

### Hardware Connection (Board 2, ST-Link)

| Signal | STM32 Pin | AF | Notes |
|--------|-----------|-----|-------|
| SD_D0 | PC8 | AF12 | 10K pull-up on board |
| SD_D1 | PC9 | AF12 | 10K pull-up on board |
| SD_D2 | PC10 | AF12 | 10K pull-up on board |
| SD_D3 | PC11 | AF12 | 10K pull-up on board |
| SD_CMD | PD2 | AF12 | 10K pull-up on board |
| SD_CLK | PC12 | AF12 | No pull-up needed |

Board has 0.1uF decoupling on 3.3V rail. Card detect (CD) pin is N.C.

### Clock Configuration

SDIOCLK = PLL48CLK = 48 MHz (from main PLL Q divider).

```
SDIO_CK = SDIOCLK / (CLKDIV + 2)

Init phase (400 kHz max): CLKDIV = 118 -> 48M/120 = 400 kHz
Data phase (24 MHz):      CLKDIV = 0   -> 48M/2   = 24 MHz
```

PCLK2 requirement: PCLK2 >= (3/8) * SDIO_CK. With PCLK2 = 84 MHz (F407)
this is satisfied for all SDIO speeds.

### Register Map (RM0090 Section 29.9)

Base address: 0x40012C00

| Offset | Register | Description |
|--------|----------|-------------|
| 0x00 | POWER | Power control |
| 0x04 | CLKCR | Clock control |
| 0x08 | ARG | Command argument |
| 0x0C | CMD | Command register |
| 0x10 | RESPCMD | Response command (RO) |
| 0x14 | RESP1 | Response 1 (RO) |
| 0x18 | RESP2 | Response 2 (RO) |
| 0x1C | RESP3 | Response 3 (RO) |
| 0x20 | RESP4 | Response 4 (RO) |
| 0x24 | DTIMER | Data timeout timer |
| 0x28 | DLEN | Data length |
| 0x2C | DCTRL | Data control |
| 0x30 | DCOUNT | Data counter (RO) |
| 0x34 | STA | Status register (RO) |
| 0x38 | ICR | Interrupt clear |
| 0x3C | MASK | Interrupt mask |
| 0x48 | FIFOCNT | FIFO word count (RO) |
| 0x80 | FIFO | Data FIFO (32-bit read/write) |

### Key Register Bit Fields

#### SDIO_CLKCR (0x04)
- [7:0] CLKDIV: Clock divide factor
- [8] CLKEN: Clock enable
- [9] PWRSAV: Power saving (clock stops when bus idle)
- [10] BYPASS: Bypass divider (use 48 MHz directly)
- [12:11] WIDBUS: 00=1-bit, 01=4-bit, 10=8-bit
- [14] HWFC_EN: Hardware flow control enable

#### SDIO_CMD (0x0C)
- [5:0] CMDINDEX: Command index (0-63)
- [7:6] WAITRESP: 00=none, 01=short (48-bit), 11=long (136-bit)
- [10] CPSMEN: Command path state machine enable

#### SDIO_DCTRL (0x2C)
- [0] DTEN: Data transfer enable
- [1] DTDIR: 0=host-to-card, 1=card-to-host
- [2] DTMODE: 0=block, 1=stream
- [3] DMAEN: DMA enable
- [7:4] DBLOCKSIZE: 0x9 = 512 bytes

#### SDIO_STA (0x34) -- Status Flags
- [0] CCRCFAIL: Command CRC fail
- [1] DCRCFAIL: Data CRC fail
- [2] CTIMEOUT: Command timeout
- [3] DTIMEOUT: Data timeout
- [4] TXUNDERR: TX FIFO underrun
- [5] RXOVERR: RX FIFO overrun
- [6] CMDREND: Command response received (CRC OK)
- [7] CMDSENT: Command sent (no response expected)
- [8] DATAEND: Data transfer complete (counter zero)
- [10] DBCKEND: Data block CRC OK
- [14] TXFIFOHE: TX FIFO half empty (>= 8 words space)
- [15] RXFIFOHF: RX FIFO half full (>= 8 words available)
- [21] RXDAVL: Data available in RX FIFO

### SD Card Initialization Sequence (SD 2.0)

```
1. Power on: POWER = 0x03
2. Clock 400 kHz, 1-bit bus, CLKEN
3. CMD0 (GO_IDLE_STATE) -- no response
4. CMD8 (SEND_IF_COND) -- arg 0x1AA, expect R7 echo
5. Loop up to 1000 times:
   a. CMD55 (APP_CMD) -- arg RCA=0, expect R1
   b. ACMD41 (SD_SEND_OP_COND) -- arg 0x40300000 (HCS=1, 3.3V)
      Read R3: bit 31=ready, bit 30=CCS (capacity)
6. CMD2 (ALL_SEND_CID) -- long response R2
7. CMD3 (SEND_RELATIVE_ADDR) -- R6, upper 16 bits = RCA
8. CMD7 (SELECT_CARD) -- arg RCA<<16, R1b
9. CMD55 + ACMD6 (SET_BUS_WIDTH) -- arg 0x02 (4-bit)
10. Switch CLKCR to 4-bit, 24 MHz
```

### Response Types

| Type | Length | CRC | Used By |
|------|--------|-----|---------|
| R1 | Short (48-bit) | Yes | CMD7, CMD12, CMD13, CMD16, CMD17, CMD18, CMD24, CMD25 |
| R1b | Short + busy | Yes | CMD7 (select), CMD12 |
| R2 | Long (136-bit) | Yes | CMD2, CMD9 |
| R3 | Short, no CRC | No | ACMD41 |
| R6 | Short (RCA) | Yes | CMD3 |
| R7 | Short (echo) | Yes | CMD8 |

### Block Read (CMD17)

```
1. DTIMER = 0xFFFFFFFF
2. DLEN = 512
3. DCTRL = DTEN | DTDIR(card-to-host) | DBLOCKSIZE(9) = 0x0093
4. CMD17 with block address in ARG
5. Wait CMDREND
6. Poll RXFIFOHF, read 8 words at a time from FIFO
7. Wait DATAEND + DBCKEND
8. Clear ICR
```

### Block Write (CMD24)

```
1. CMD24 with block address in ARG
2. Wait CMDREND
3. DTIMER = 0xFFFFFFFF
4. DLEN = 512
5. DCTRL = DTEN | DTDIR(host-to-card) | DBLOCKSIZE(9) = 0x0091
6. Poll TXFIFOHE, write 8 words at a time to FIFO
7. Wait DATAEND + DBCKEND
8. Clear ICR
```

### RCC Requirements

- SDIO clock: RCC_APB2ENR bit 11
- GPIOC clock: RCC_AHB1ENR bit 2
- GPIOD clock: RCC_AHB1ENR bit 3

## Scope

### In Scope
1. SDIO init with card detection and SD 2.0 enumeration
2. Single-block read (CMD17) and write (CMD24) -- polled FIFO
3. Multi-block read (CMD18) and write (CMD25) with CMD12 stop
4. 1-bit bus mode at 12 MHz (4-bit mode has hardware defect on Board 2)
5. SDHC/SDXC support (block addressing)
6. Host tests with link-time mocks (24 tests)
7. Hardware test on STM32F407 (Board 2, ST-Link) -- 5/5 PASS
8. Zynq stub

### Out of Scope
- DMA transfers (deferred, trivial to add via DCTRL.DMAEN + DMA2)
- SDIO interrupt mode (deferred)
- MMC card support
- SD card hot-plug / card detect interrupt
- File system (separate phase)
- eMMC
- UHS-I / high-speed mode

## API Design

```cpp
namespace hal
{
    enum class SdioError : std::int32_t
    {
        Ok = 0,
        Timeout = -1,
        CrcFail = -2,
        NoCard = -3,
        Unsupported = -4,
        WriteError = -5,
        ReadError = -6,
        BusError = -7,
    };

    struct SdioCardInfo
    {
        std::uint32_t rca;             // Relative card address
        std::uint32_t blockCount;      // Total blocks (from CSD)
        std::uint32_t blockSize;       // Always 512
        bool highCapacity;             // SDHC/SDXC (block addressing)
    };

    SdioError sdioInit();
    SdioError sdioReadBlock(std::uint32_t block, std::uint8_t *buf);
    SdioError sdioWriteBlock(std::uint32_t block, const std::uint8_t *buf);
    SdioError sdioReadBlocks(std::uint32_t block, std::uint8_t *buf, std::uint32_t count);
    SdioError sdioWriteBlocks(std::uint32_t block, const std::uint8_t *buf, std::uint32_t count);
    SdioError sdioGetCardInfo(SdioCardInfo &info);
    bool sdioIsCardPresent();
}
```

## Implementation Details

### Init Sequence

```
sdioInit():
  1. Enable RCC clocks (GPIOC, GPIOD, SDIO)
  2. Configure GPIO pins (AF12, push-pull, no pull, very high speed)
  3. Power on (POWER = 0x03), wait 2ms
  4. Clock 400 kHz, 1-bit (CLKCR = 118 | CLKEN)
  5. CMD0 (reset)
  6. CMD8 (check SD 2.0)
  7. ACMD41 loop (wait for ready)
  8. CMD2 (get CID)
  9. CMD3 (get RCA)
  10. CMD7 (select card)
  11. Switch to 12 MHz, 1-bit (CLKCR = 2 | CLKEN)
  12. CMD16 (SET_BLOCKLEN = 512) for SDSC cards
  13. Store card info (RCA, capacity, high-capacity flag)
```

**Note:** 4-bit mode (ACMD6 + WIDBUS=01) was tested but produces DCRCFAIL on
reads of non-zero data blocks on Board 2. Tested with CubeMX-identical GPIO
config (NOPULL) and multiple clock speeds (6/12/24 MHz) -- same failure.
1-bit mode at 12 MHz works perfectly. The D1-D3 lines have a signal integrity
issue (likely hardware defect on this specific board).

### SDHC vs SDSC Addressing

- SDHC/SDXC (CCS=1 in ACMD41 response): Block address = block number
- SDSC (CCS=0): Byte address = block number * 512

The driver converts block numbers to the appropriate address format internally.

### FIFO Read Helper

```cpp
// Read 512 bytes from FIFO (128 words)
for (int i = 0; i < 128; i += 8)
{
    while (!(STA & RXFIFOHF)) {}  // Wait for 8+ words
    for (int j = 0; j < 8; ++j)
    {
        std::uint32_t word = FIFO;
        buf[(i+j)*4 + 0] = word & 0xFF;
        buf[(i+j)*4 + 1] = (word >> 8) & 0xFF;
        buf[(i+j)*4 + 2] = (word >> 16) & 0xFF;
        buf[(i+j)*4 + 3] = (word >> 24) & 0xFF;
    }
}
```

### Error Recovery (sdioCleanup)

On any error (CRC fail, timeout, overrun):
1. Disable data path (DCTRL = 0)
2. Clear all flags via ICR = 0x00C007FF
3. Drain any remaining data from RX FIFO (read FIFO while RXDAVL set)
4. Clear flags again
5. Return appropriate SdioError code

This full cleanup is critical. Simply clearing ICR flags without disabling
DCTRL and draining the FIFO leaves the data path active, causing all
subsequent operations to fail.

### Card Ready Wait (waitCardReady)

After writes, the card enters "programming" state (state 7). The driver
polls CMD13 (SEND_STATUS) until CURRENT_STATE bits [12:9] return to
state 4 (tran = transfer), confirming the card is ready for the next
command.

## File Layout

### New Files
- `hal/inc/hal/sdio.hpp` -- public API header
- `hal/src/stm32f407zgt6/sdio.cpp` -- STM32F4 register-level implementation
- `hal/src/zynq7000/sdio.cpp` -- Zynq stub
- `test/hal/mock_sdio.cpp` -- mock for host tests
- `test/hal/test_sdio.cpp` -- host unit tests
- `app/sdio-test/main.cpp` -- hardware test app
- `app/sdio-test/CMakeLists.txt`

### Modified Files
- `hal/CMakeLists.txt` -- add sdio.cpp
- `test/hal/CMakeLists.txt` -- add mock_sdio.cpp, test_sdio.cpp
- `test/hal/mock_registers.hpp` -- add SDIO mock state
- `CMakeLists.txt` -- add sdio-test subdirectory

## Hardware Test Plan

Single-board test on STM32F407 (Board 2, ST-Link, serial on /dev/ttyACM0):

1. **Init and detect**: sdioInit(), verify card present and info valid
2. **Read block 0**: Read MBR/boot sector, verify starts with valid data
3. **Write + readback**: Write known pattern to a high block, read back, verify
4. **Multi-block read**: Read 4 consecutive blocks, verify no errors
5. **Multi-block write + readback**: Write 4 blocks of pattern, read back, verify

Console: USART1 on PA9, machine-parseable MSOS_CASE/MSOS_SUMMARY output.
Write tests use blocks 16+ to avoid corrupting MBR/partition area.

## Hardware Test Results

**Board:** STM32F407 (Board 2, ST-Link), serial /dev/ttyACM0
**SD Card:** SDHC, high capacity, RCA=0x0001
**Mode:** 1-bit bus, 12 MHz (CLKDIV=2), polled FIFO

```
MSOS_CASE:sdio:init_detect:PASS
MSOS_CASE:sdio:read_block0:PASS
MSOS_CASE:sdio:write_readback:PASS      (block 16, 512 bytes verified)
MSOS_CASE:sdio:multi_read:PASS          (4 blocks from 0)
MSOS_CASE:sdio:multi_write_readback:PASS (4 blocks from 20, 2048 bytes verified)
MSOS_SUMMARY:sdio:5/5:PASS
```

### 4-Bit Mode Investigation

4-bit mode (ACMD6 + WIDBUS=01) was extensively tested and fails on this board:
- Reads of blocks containing non-zero data produce DCRCFAIL
- Reads of all-zero blocks work fine (D1-D3 carry zeros, masking the defect)
- Tested GPIO configs: pull-up (our initial), no-pull (CubeMX default)
- Tested clock speeds: 6/12/24 MHz -- all fail in 4-bit mode
- 1-bit mode works perfectly at all tested speeds
- Conclusion: D1/D2/D3 signal integrity issue (hardware defect on this board)
