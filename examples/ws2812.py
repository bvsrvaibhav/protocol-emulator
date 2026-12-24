# SPDX-License-Identifier: Apache-2.0
"""WS2812B single-wire timed RGB LED protocol (unexpected protocol demo).

Demonstrates that the emulator handles non-UART/SPI/I2C timing-critical
pulse-width protocols with zero hardware changes.
At 48 MHz, clkdiv = 6.0 (0x0060) -> 8 MHz SM tick (0.125 us/tick):
  Bit period = 10 ticks (1.25 us = 800 kHz)
  '0' bit: HIGH 3 ticks (0.375 us), LOW 7 ticks (0.875 us)
  '1' bit: HIGH 7 ticks (0.875 us), LOW 3 ticks (0.375 us)
"""

from tools.asm import assemble, pack_pinctrl0, pack_pinctrl1, pack_shiftctrl

WS2812_SRC = """
.sideset 1
loop:
    PULL             side 0       ; idle low (reset latch when empty)
    SET  Y, 7        side 0
bit:
    OUT  X, 1        side 0       ; shift MSB of GRB byte into X
    JMP  !X, do_zero side 1 [2]   ; drive HIGH for 3 ticks (0.375 us)
    NOP              side 1 [3]   ; '1': stay HIGH 4 more ticks (0.875 us total)
    JMP  Y--, bit    side 0 [2]   ; LOW 3 ticks (0.375 us)
    JMP  loop        side 0
do_zero:
    NOP              side 0 [5]   ; '0': LOW 6 ticks + next OUT tick (0.875 us)
    JMP  Y--, bit    side 0
"""


def ws2812_config(out_pin: int = 3, clk_hz: int = 48_000_000, pg_base: int = 96):
    words, _, side_cnt = assemble(WS2812_SRC, pg_base=pg_base)
    clkdiv = max(0x0010, round((clk_hz / 8_000_000) * 16))
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": clkdiv,
        "pinctrl0": pack_pinctrl0(out_base=out_pin, out_cnt=1, set_base=out_pin, set_cnt=1),
        "pinctrl1": pack_pinctrl1(in_base=0, jmp_pin=0, side_base=out_pin, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(out_msb=1, in_msb=0, pull_thresh=8, push_thresh=8),
        "modectrl": 0,
        "init_out_val": 0,
    }
