# SPDX-License-Identifier: Apache-2.0
"""Low-Speed USB (1.5 Mbit/s) TX & RX using AUX NRZI + bit-stuff + DPLL + CRC.

Nominal clock: 48 MHz -> exact 32x oversampling (DPLL div = 32).
USB CRC-5:  width=5,  poly_rev=0x14, init_ones=1, refin=1, xor_inv=1 (residual 0x0C)
USB CRC-16: width=16, poly_rev=0xA001, init_ones=1, refin=1, xor_inv=1 (residual 0x800D)

External Pmod note: 3.3 V differential D+/D- with 1.5 kOhm pull-up on D- for LS.
"""

from tools.asm import (
    assemble, pack_crc_cfg, pack_dpll_cfg, pack_lc_cfg,
    pack_modectrl, pack_pinctrl0, pack_pinctrl1, pack_shiftctrl,
)

# USB LS CRC constants (reflected LSB-first residuals; bit-reverse of MSB-first 0x0C / 0x800D)
USB_CRC5_POLY_REV = 0x14
USB_CRC5_RESIDUAL = 0x06
USB_CRC16_POLY_REV = 0xA001
USB_CRC16_RESIDUAL = 0xB001

# TX program: sends N bytes from TX FIFO (preloaded count-1 in Y) using AUX0
# NRZI + automatic 6-one bit-stuffing + automatic CRC feeding (when enabled),
# driving differential {D-, D+} on out_base and out_base+1, then SE0 EOP + J.
USB_LS_TX_SRC = """
start:
    AUX  LC_RST
    AUX  CRC_RST
    AUX  COND, TX_HOLD
byte_loop:
    PULL
    SET  X, 7
bit_loop:
    JMP  AUX, do_stuff
    OUT  AUX_TX, 1
    AUX  DRIVE              [2]   ; hold encoded differential bit
    JMP  X--, bit_loop
    JMP  Y--, byte_loop
    ; Flush trailing stuff bit if 6th consecutive 1 was last data bit
    JMP  AUX, tail_stuff
    JMP  eop
do_stuff:
    AUX  TX_NEXT
    AUX  DRIVE              [2]
    JMP  bit_loop
tail_stuff:
    AUX  TX_NEXT
    AUX  DRIVE              [2]
eop:
    SET  PINS, 0            [7]   ; SE0 (D+=0, D-=0) for 2 bit periods
    SET  PINS, 1                  ; return to LS J idle (D+=1, D-=0 or configured)
done:
    JMP  done
"""

# RX program: waits for DPLL sample ticks (32x oversampled edge recovery),
# detects SE0 EOP, runs NRZI decode + automatic bit-unstuffing in AUX1,
# shifts valid decoded bits LSB-first into ISR (with auto CRC feeding),
# and pushes bytes to RX FIFO.
USB_LS_RX_SRC = """
start:
    AUX  LC_RST
    AUX  CRC_RST
    AUX  DPLL_RST
    WAIT 1, AUX, DPLL             ; sync to first recovered bit center
bit_loop:
    AUX  COND, SE0
    JMP  AUX, eop
    AUX  RX_SAMPLE
    AUX  COND, RX_VALID
    JMP  AUX, take_bit
    WAIT 1, AUX, DPLL             ; stuffed bit stripped -> wait next bit
    JMP  bit_loop
take_bit:
    IN   AUX_RX, 1                ; auto-push byte & auto-feed CRC
    WAIT 1, AUX, DPLL
    JMP  bit_loop
eop:
    IRQ  SET, 0                   ; signal packet complete / EOP detected
hold:
    JMP  hold
"""


def usb_crc5(bits_lsb_first):
    """Reference USB CRC-5 (returns 5-bit wire-order value)."""
    crc = 0x1F
    for b in bits_lsb_first:
        fb = (b & 1) ^ (crc & 1)
        crc = (crc >> 1) ^ (USB_CRC5_POLY_REV if fb else 0)
    return (crc ^ 0x1F) & 0x1F


def usb_crc16(data_bytes: bytes) -> int:
    """Reference USB CRC-16 (returns 16-bit wire-order value)."""
    crc = 0xFFFF
    for byte in data_bytes:
        for i in range(8):
            fb = ((byte >> i) & 1) ^ (crc & 1)
            crc = (crc >> 1) ^ (USB_CRC16_POLY_REV if fb else 0)
    return (crc ^ 0xFFFF) & 0xFFFF


def usb_ls_tx_config(
    out_dp_pin: int = 0,
    aux_idx: int = 0,
    crc_width: int = 16,
    use_crc: bool = True,
    clkdiv: int = 0x0010,
    pg_base: int = 0,
):
    words, _, side_cnt = assemble(USB_LS_TX_SRC, pg_base=pg_base)
    poly = USB_CRC5_POLY_REV if crc_width == 5 else USB_CRC16_POLY_REV
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": clkdiv,
        "pinctrl0": pack_pinctrl0(out_base=out_dp_pin, out_cnt=2, set_base=out_dp_pin, set_cnt=2),
        "pinctrl1": pack_pinctrl1(in_base=0, jmp_pin=0, side_base=0, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(
            out_msb=0, in_msb=0, pull_thresh=8, push_thresh=8,
            aux_crc_auto_out=1 if use_crc else 0,
        ),
        "modectrl": pack_modectrl(aux_sel=aux_idx + 1, diff_en=1),
        "aux_idx": aux_idx,
        "aux_poly": poly,
        "aux_crc_cfg": pack_crc_cfg(width=crc_width, refin=1, xor_inv=1, init_ones=1),
        "aux_lc_cfg": pack_lc_cfg(mode=1, inv=0, idle=0, stuff_en=1, stuff_len=6, stuff_val=1),
        "aux_dpll_cfg": pack_dpll_cfg(div=32, pin_dp=0, pin_dm=1, diff_en=1, dpll_en=0),
    }


def usb_ls_rx_config(
    in_dp_pin: int = 2,
    in_dm_pin: int = 3,
    aux_idx: int = 1,
    crc_width: int = 16,
    use_crc: bool = True,
    dpll_div: int = 32,
    pg_base: int = 32,
):
    words, _, side_cnt = assemble(USB_LS_RX_SRC, pg_base=pg_base)
    poly = USB_CRC5_POLY_REV if crc_width == 5 else USB_CRC16_POLY_REV
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": 0x0010,
        "pinctrl0": pack_pinctrl0(out_base=0, out_cnt=0, set_base=0, set_cnt=0),
        "pinctrl1": pack_pinctrl1(in_base=in_dp_pin, jmp_pin=in_dp_pin, side_base=0, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(
            out_msb=0, in_msb=0, autopush=1, pull_thresh=8, push_thresh=8,
            aux_crc_auto_in=1 if use_crc else 0,
        ),
        "modectrl": pack_modectrl(aux_sel=aux_idx + 1),
        "aux_idx": aux_idx,
        "aux_poly": poly,
        "aux_crc_cfg": pack_crc_cfg(width=crc_width, refin=1, xor_inv=1, init_ones=1),
        "aux_lc_cfg": pack_lc_cfg(mode=1, inv=0, idle=0, stuff_en=1, stuff_len=6, stuff_val=1),
        "aux_dpll_cfg": pack_dpll_cfg(div=dpll_div, pin_dp=in_dp_pin, pin_dm=in_dm_pin, diff_en=1, dpll_en=1),
    }
