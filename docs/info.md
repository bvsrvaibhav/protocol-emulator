## How it works

**Protocol Emulator v2** (`tt_um_bvsrvaibhav_protocol_emulator`) is a 4-engine,
PIO-style programmable protocol emulator built for the **Tiny Tapeout CMOS5L
8×4** shuttle (March 2027). Rather than hard-wiring UART, SPI, I2C, USB, or
Ethernet gates, the chip executes 16-bit micro-programs out of a shared
instruction memory alongside two protocol-agnostic hardware assist units.

### Architecture

- **4 independent state machines (`SM0..SM3`)** sharing a parameterized
  `128 × 16-bit` instruction memory (`IMEM_DEPTH = 128`) through a **single
  round-robin read port and per-SM 1-entry registered `IR` cache** (`ir`,
  `ir_pc`, `ir_valid`) — cuts 5× `128:1` muxes down to 1×, splits the fetch /
  decode timing path, hides fetches behind `delay_cnt` and `clkdiv`, and is
  directly ready for an IHP SRAM macro swap.
- **Per-SM resources:** 7-bit `pc`, 1-deep call/return stack (`ret_pc`),
  hardware loop wrapping (`wrap_bot..wrap_top`), 12.4 fractional clock divider,
  16-bit `osr`/`isr`/`x`/`y`, `4 × 8-bit` TX and RX FIFOs (auto-aligned for
  MSB-first or LSB-first shifting), configurable delay/sideset (`[12:8]`),
  per-group open-drain or push-pull output mode, and an 8-bit inter-engine
  `IRQ` sync bus.
- **2-flop input synchronizers** on all 16 inputs (`{uio_in[7:0], ui_in[7:0]}`)
  and a **per-pin ownership crossbar** (`pin_owner_lo/hi`) for race-free
  multi-engine concurrency.
- **2 shared Assist Units (`AUX0`, `AUX1`)** dynamically attachable to any SM:
  1. **Programmable 1–32-bit CRC engine** (arbitrary polynomial, reflected
     LSB-first or MSB-first, optional `init=1s` and `xor_inv`): covers USB
     CRC-5/CRC-16, Ethernet CRC-32, SMBus CRC-8, CAN CRC-15, and Modbus.
  2. **Programmable line coder & bit-stuff/unstuff engine:** NRZ, NRZI (USB
     toggle-on-0), and IEEE 802.3 Manchester, with configurable `stuff_len`
     (e.g., 6 ones for USB, 5 for HDLC/CAN) and sticky error reporting
     (`stuff_err` for bad unstuff bits or Manchester violations).
  3. **Oversampling edge detector / DPLL & differential `SE0` detector:**
     configurable `SAMPLES_PER_BIT` (e.g., 32× for 1.5 Mbit/s USB LS at 48 MHz)
     with auto-cleared `dpll_tick` handshaking.
- **Single-clock domain:** Zero CDC. Even the host config/debug SPI interface
  runs synchronously on `clk` through the 2-flop input synchronizers.

### Source modules (`src/`)

- `src/project.v` — Top module, 2-flop synchronizers, shared `IMEM`, IRQ bus,
  AUX arbitration, and per-pin ownership crossbar.
- `src/cfg_spi.v` — 32-bit synchronous SPI config/debug controller.
- `src/sm_engine.v` — Single PIO-style state machine with TX/RX FIFOs.
- `src/aux_unit.v` — Programmable CRC-32, line coder/bit-stuffer, and DPLL.

### 16-bit Instruction Set

Encoding: `[15:13] op | [12:8] delay/sideset (0..2 sideset bits) | [7:0] payload`

| `op` | Mnemonic | Description |
|---|---|---|
| `000` | `JMP cond, target` | Branch on `ALWAYS`, `!X`, `X--`, `!Y`, `Y--`, `X!=Y` (I2C 7-bit addr match!), `PIN`, or `AUX_COND` (`tx_hold`, `rx_valid`, `se0`, `!osr_full`). |
| `001` | `WAIT pol, src, idx` | Stall until `GPIO`, `PIN`, `IRQ` (optional clear), or `AUX` (`dpll_tick` auto-clears, `se0`, `stuff_pend`, `rx_valid`) matches polarity. |
| `010` | `IN src, cnt` | Shift `1..16` bits into `ISR` (MSB/LSB) from `PINS`/`X`/`Y`/`NULL`/`ISR`/`OSR`/`AUX_RX`/`AUX_CRC`; optional autopush & auto-CRC. |
| `011` | `OUT dst, cnt` | Shift `1..16` bits out of `OSR` (MSB/LSB) to `PINS`/`X`/`Y`/`NULL`/`PINDIRS`/`PC`/`AUX_TX`/`AUX_CRC`; optional autopull & auto-CRC. |
| `100` | `PUSH / PULL` | Explicit RX/TX FIFO transfer (blocking or non-blocking, optional `HI`/`LO` byte select, auto-aligned to active shift end). |
| `101` | `MOV dst, op, src` | Move/invert/bit-reverse/byte-swap between registers, `PINS`, `PINDIRS`, `CALL` (saves `ret_pc`), `PC`, `STATUS`, or `AUX`. |
| `110` | `IRQ / RET / AUX` | `IRQ SET/CLR/WAIT`, `RET`, or AUX commands (`CRC_RST`, `LC_RST`, `DPLL_RST`, `TX_NEXT`, `RX_SAMPLE`, `DRIVE`, `COND`, `RDSEL`, `CRC_LO/HI_*`). |
| `111` | `SET dst, imm5` | Set `PINS`, `PINDIRS`, `X`, `Y`, `X_SL5`/`Y_SL5` (build 16-bit constants without FIFO), or `AUX_SEL`. |

### Loading a program & host interface

Assert `ui_in[0]` (`cfg_en = 1`) to pause SM execution and communicate using
32-bit MSB-first frames on `ui_in[1]` (`cfg_sck`), `ui_in[2]` (`cfg_mosi`), and
`uo_out[7]` (`cfg_miso`): `[cmd:8][addr:8][wdata:16]` (reads return 16 bits
during bits `16..31`).

- `0x01/0x02`: Write/Read `IMEM[addr]` (full readback verification)
- `0x10/0x11`: Write/Read SM CSR (`addr[7:6]`=SM, `addr[3:0]`=reg)
- `0x20/0x21`: Push TX FIFO / Pop RX FIFO (`{rx_cnt, rx_byte}`)
- `0x30/0x31`: Write/Read AUX CSR (`addr[7]`=AUX, `addr[3:0]`=reg)
- `0x40/0x41`: Global CSRs (`SM_CTRL` run/reset/single-step, `IRQ`, `PIN_OWNER_LO/HI`, live pin reads)
- `0x50`: Chip ID / version / caps (`0x5045` "PE", `0x0280` v2.0 / 128 words, `0x4248` 4 SM / 2 AUX / FIFO=4 / 8b)

Drop `cfg_en = 0` to release all 23 other pins (`ui[7:1]`, `uo[7:0]`, `uio[7:0]`)
to protocol execution. Reference host loader: `tools/host_loader.py`.

### Clocking & CMOS5L 8×4 Sign-Off Numbers

- **`CLOCK_PERIOD = 25 ns` (40 MHz)** signed-off across all corners on IHP
  SG13CMOS5L (`ttihp27a`, `SYNTH_STRATEGY = "AREA 2"`, `GRT_ADJUSTMENT = 0.1`,
  `PL_TARGET_DENSITY_PCT = 54`). Post-RCX `Fmax` measured on run `51541555235`:
  - `nom_slow_1p08V_125C`: **42.55 MHz**
  - `nom_typ_1p20V_25C`: **68.12 MHz**
  - `nom_fast_1p32V_m40C`: **105.66 MHz**
  - Post-synth area: `516,776 µm²` (`42.8%` of `1,208,173 µm²` core; `52.9%`
    post-CTS/hold-repair), `0 / 0 / 0` GRT congestion, `0` DRT / TrDRC / Magic
    DRC / Illegal Overlap / Antenna / Netgen LVS / Hold violations.
- **40 MHz** gives exact integer **10BASE-T Ethernet (10 Mbit/s)** Manchester
  timing (`4` cycles/bit = `2` cycles/half-bit). Typical room-temp silicon
  (`68.12 MHz` typ) comfortably supports **48 MHz** for exact 32× oversampling
  of **Low-Speed USB (1.5 Mbit/s)**, exact **100/400 kHz I2C**, `0.04%` error on
  **115200 baud UART** (exact 9600), and exact integer **SPI** up to 24 MHz.

### Example programs (`examples/`) & toolchain (`tools/`)

- `tools/asm.py`: Two-pass `.pio`-style text assembler (labels, `.define`,
  `.org`, `.sideset`, delays, disassembler).
- `tools/sim_model.py`: Cycle-accurate Python golden simulator matching RTL.
- `examples/uart.py`: UART 8N1 TX & RX (multi-baud).
- `examples/spi.py`: SPI modes 0–3 controller (MSB/LSB) + mode-0 target.
- `examples/i2c.py`: Open-drain I2C 100/400 kHz master (with clock stretching)
  + **7-bit address-matching target** (ACK on match, NACK otherwise).
- `examples/ws2812.py`: WS2812B 800 kHz single-wire RGB LED driver.
- `examples/usb_ls.py`: Low-Speed USB (1.5 Mbit/s) TX/RX using NRZI, 6-one
  bit-stuffing/unstuffing, 32× DPLL clock recovery, `SE0` EOP, CRC-5 (`0x06`
  reflected residual) and CRC-16 (`0xB001` reflected residual).
- `examples/eth_10base_t.py`: 10BASE-T Ethernet (10 Mbit/s) IEEE 802.3
  Manchester TX/RX with hardware CRC-32 matching `zlib.crc32`.

## How to test

1. **Fast Python golden-model suite:** `pytest test/test_model.py`
   Tests all 6 protocols including concurrent 4-engine UART + I2C, SPI modes
   0–3, I2C address match/non-match, WS2812B pulse widths, USB LS RX/TX with
   bit-stuffing + CRC, and 10BASE-T Manchester + CRC-32.
2. **Cocotb RTL & gate-level suite:** `cd test && make` (and `GATES=yes make`
   for CMOS5L post-synthesis netlist)
   Runs `test/test.py` (ID/IMEM readback, UART loopback, SPI modes 0–3, I2C
   address match/NACK, WS2812B, concurrent UART+I2C, USB LS RX, 10BASE-T TX
   CRC-32) and `test/test_random.py` (differential cycle-accurate fuzzer
   comparing RTL against `tools/sim_model.py` across random programs and pin
   stimulus).

## External hardware

None required for digital simulation or loopback testing. For real-silicon
demos on the Tiny Tapeout ETR demo board (3.3 V I/O):
- **I2C:** external pull-up resistors (e.g., 4.7 kΩ to 3.3 V) on `uio[0]`/`uio[1]`.
- **Low-Speed USB:** 1.5 kΩ pull-up on `D−` to 3.3 V and series resistors on `D+`/`D−` Pmod.
- **10BASE-T Ethernet:** magnetics/line driver Pmod for differential Manchester output.

## AI tool usage disclosure

Per the competition FAQ, AI coding assistance (Antigravity / Gemini) was used
during the v2 upgrade to migrate the repository to the Tiny Tapeout CMOS5L
(`ttihp27a`) template, help design and author the modular Verilog-2005 RTL,
two-pass assembler, cycle-accurate Python golden model, protocol example
programs, differential randomized fuzzer, cocotb tests, and documentation.
All design choices, protocol specs, and test results are verified via automated
`pytest`, Icarus Verilog + cocotb simulation, differential fuzzing, and Tiny
Tapeout CMOS5L LibreLane GDS/precheck/gate-level CI runs.
