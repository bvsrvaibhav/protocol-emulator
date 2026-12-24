# SPDX-License-Identifier: Apache-2.0
"""I2C open-drain master (100/400 kHz) and address-matching target for v2.

Pins on open-drain uio bus (unified indices 8..15):
  SCL = pin 8  (uio[0])
  SDA = pin 9  (uio[1])

With od_out=1, od_set=1, od_side=1: writing 1 releases the bus (high-Z),
writing 0 pulls low (uio_oe=1, uio_out=0).
Uses MSB-first hardware shifting (no reverse8() needed!) and X!=Y for real
7-bit address matching on the target.
"""

from tools.asm import (
    assemble, pack_modectrl, pack_pinctrl0, pack_pinctrl1, pack_shiftctrl,
)

SCL_PIN = 8   # uio[0]
SDA_PIN = 9   # uio[1]

# Master: pulls 1 address+RW byte from TX FIFO, sends START, 8 bits MSB-first,
# reads ACK (waiting for SCL high to support clock stretching!), pushes ACK byte
# (bit 0 = ACK/NACK) to RX FIFO, sends STOP.
# side_cnt=1 -> side_base=SCL_PIN; out_base=set_base=SDA_PIN; in_base=SDA_PIN.
I2C_MASTER_SRC = """
.sideset 1
loop:
    PULL             side 1       ; idle: SCL released
    SET  PINS, 1     side 1 [2]   ; idle: SDA released
    SET  PINS, 0     side 1 [2]   ; START: SDA falls while SCL high
    SET  X, 7        side 0 [2]   ; SCL low
bit:
    OUT  PINS, 1     side 0 [1]   ; drive data bit MSB-first while SCL low
    NOP              side 1 [1]   ; release SCL high
    WAIT 1, GPIO, 8  side 1       ; clock-stretch support: wait SCL actually high
    JMP  X--, bit    side 0 [1]   ; pull SCL low
    SET  PINS, 1     side 0 [1]   ; release SDA for target ACK
    NOP              side 1 [1]   ; release SCL high for ACK bit
    WAIT 1, GPIO, 8  side 1       ; wait SCL high
    IN   PINS, 1     side 1       ; sample ACK (0=ACK, 1=NACK)
    PUSH             side 0 [1]   ; push ACK byte; pull SCL low
    SET  PINS, 0     side 0 [2]   ; drive SDA low before STOP
    NOP              side 1 [2]   ; release SCL high
    SET  PINS, 1     side 1 [2]   ; STOP: release SDA while SCL high
"""

# Target: host preloads target (addr7 << 1 | rw) byte into Y register.
# Detects START (SDA falls while SCL high), clocks 8 bits MSB-first, compares
# X != Y: ACKs (pulls SDA low on 9th clock) and pushes byte ONLY on match!
I2C_TARGET_SRC = """
loop:
    SET  PINS, 1                  ; release SDA
wait_start:
    WAIT 1, GPIO, 9               ; ensure SDA starts high
    WAIT 0, GPIO, 9               ; SDA falls -> potential START
    JMP  PIN, is_start            ; confirm SCL (jmp_pin) is high
    JMP  wait_start
is_start:
    WAIT 0, GPIO, 8               ; sync to first SCL low
    MOV  ISR, NULL
    SET  X, 7
bit:
    WAIT 1, GPIO, 8               ; rising edge of SCL
    IN   PINS, 1                  ; sample SDA MSB-first
    WAIT 0, GPIO, 8               ; falling edge of SCL
    JMP  X--, bit
    MOV  X, ISR                   ; X = received 8-bit address+RW
    JMP  X!=Y, skip_ack           ; real 7-bit address (+RW) match!
    SET  PINS, 0                  ; ACK: drive SDA low
    PUSH                          ; deliver matched byte to RX FIFO
    WAIT 1, GPIO, 8               ; hold ACK through 9th SCL high
    WAIT 0, GPIO, 8               ; release after 9th SCL falls
    SET  PINS, 1
    JMP  loop
skip_ack:
    WAIT 1, GPIO, 8               ; non-match: stay released (NACK)
    WAIT 0, GPIO, 8
"""


def i2c_clkdiv(clk_hz: int, i2c_hz: int) -> int:
    # Each master bit takes ~6 SM ticks -> clkdiv = clk_hz * 16 / (i2c_hz * 6)
    return max(0x0010, round((clk_hz / (i2c_hz * 6)) * 16))


def i2c_master_config(
    scl_pin: int = SCL_PIN,
    sda_pin: int = SDA_PIN,
    clk_hz: int = 48_000_000,
    i2c_hz: int = 400_000,
    pg_base: int = 48,
):
    src = I2C_MASTER_SRC.replace("GPIO, 8", f"GPIO, {scl_pin}")
    words, _, side_cnt = assemble(src, pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": i2c_clkdiv(clk_hz, i2c_hz),
        "pinctrl0": pack_pinctrl0(out_base=sda_pin, out_cnt=1, set_base=sda_pin, set_cnt=1),
        "pinctrl1": pack_pinctrl1(in_base=sda_pin, jmp_pin=scl_pin, side_base=scl_pin, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(out_msb=1, in_msb=1, pull_thresh=8, push_thresh=8),
        "modectrl": pack_modectrl(od_out=1, od_set=1, od_side=1),
        "init_out_val": 0,
        "init_out_oe": 0,
    }


def i2c_target_config(
    match_byte: int = (0x53 << 1),
    scl_pin: int = SCL_PIN,
    sda_pin: int = SDA_PIN,
    pg_base: int = 72,
):
    src = (
        I2C_TARGET_SRC
        .replace("GPIO, 8", f"GPIO, {scl_pin}")
        .replace("GPIO, 9", f"GPIO, {sda_pin}")
    )
    words, _, side_cnt = assemble(src, pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": 0x0010,
        "pinctrl0": pack_pinctrl0(out_base=sda_pin, out_cnt=1, set_base=sda_pin, set_cnt=1),
        "pinctrl1": pack_pinctrl1(in_base=sda_pin, jmp_pin=scl_pin, side_base=scl_pin, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(out_msb=1, in_msb=1, pull_thresh=8, push_thresh=8),
        "modectrl": pack_modectrl(od_out=1, od_set=1, od_side=1),
        "init_y": match_byte & 0xFF,
        "init_out_val": 0,
        "init_out_oe": 0,
    }
