# SPDX-License-Identifier: Apache-2.0
"""UART 8N1 TX and RX programs for Protocol Emulator v2.

Each bit lasts 8 SM ticks:
  clkdiv = round((clk_hz / baud) * 16 / 8)
  At 48 MHz:
    115200 baud -> clkdiv = 833 (actual 115246 baud, 0.04% error)
      9600 baud -> clkdiv = 10000 (exact)
"""

from tools.asm import assemble, pack_pinctrl0, pack_pinctrl1, pack_shiftctrl

UART_TX_SRC = """
loop:
    SET  PINS, 1                  ; idle high while waiting for TX byte
    PULL                          ; block until TX byte available
    SET  PINS, 0            [6]   ; start bit (low): 7 + 1 = 8 ticks
    SET  X, 7
bit:
    OUT  PINS, 1            [6]   ; shift 1 LSB-first data bit
    JMP  X--, bit                 ; 7 + 1 = 8 ticks per bit
    SET  PINS, 1            [7]   ; stop bit (high) for 8 ticks
"""

UART_RX_SRC = """
loop:
    WAIT 1, PIN, 0                ; ensure idle-high (avoids false start on wake/cfg exit)
    WAIT 0, PIN, 0                ; wait for start bit falling edge
    SET  X, 7               [10]  ; wait to middle of data bit 0 (1 + 10 + 1 = 12 ticks)
bit:
    IN   PINS, 1            [6]   ; sample data bit (LSB-first)
    JMP  X--, bit                 ; 7+1 = 8 ticks per bit
    PUSH                          ; push received byte to RX FIFO
"""


def uart_clkdiv(clk_hz: int, baud: int) -> int:
    return max(0x0010, round((clk_hz / baud) * 2))


def uart_tx_config(out_pin: int = 0, clk_hz: int = 48_000_000, baud: int = 115200, pg_base: int = 0):
    words, _, side_cnt = assemble(UART_TX_SRC, pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": uart_clkdiv(clk_hz, baud),
        "pinctrl0": pack_pinctrl0(out_base=out_pin, out_cnt=1, set_base=out_pin, set_cnt=1),
        "pinctrl1": pack_pinctrl1(in_base=0, jmp_pin=0, side_base=out_pin, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(out_msb=0, in_msb=0, pull_thresh=8, push_thresh=8),
        "modectrl": 0,
        "init_out_val": 1 << out_pin,
    }


def uart_rx_config(in_pin: int = 2, clk_hz: int = 48_000_000, baud: int = 115200, pg_base: int = 8):
    words, _, side_cnt = assemble(UART_RX_SRC, pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": uart_clkdiv(clk_hz, baud),
        "pinctrl0": pack_pinctrl0(out_base=0, out_cnt=0, set_base=0, set_cnt=0),
        "pinctrl1": pack_pinctrl1(in_base=in_pin, jmp_pin=in_pin, side_base=0, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(out_msb=0, in_msb=0, pull_thresh=8, push_thresh=8),
        "modectrl": 0,
        "init_out_val": 0,
    }
