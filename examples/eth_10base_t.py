# SPDX-License-Identifier: Apache-2.0
"""10BASE-T Ethernet (10 Mbit/s Manchester + CRC-32) TX & RX programs for v2.

Clock: 40 MHz -> exact 4 cycles/bit (2 cycles per Manchester half-bit).
IEEE 802.3 Manchester (lc_mode=2, lc_inv=0):
  '0' bit -> 1 then 0 (high-to-low transition mid-bit)
  '1' bit -> 0 then 1 (low-to-high transition mid-bit)
CRC-32: width=32, poly_rev=0xEDB88320, init_ones=1, refin=1, xor_inv=1
Matches Python zlib.crc32(payload) & 0xFFFFFFFF exactly.
"""

from tools.asm import (
    assemble, pack_crc_cfg, pack_dpll_cfg, pack_lc_cfg,
    pack_modectrl, pack_pinctrl0, pack_pinctrl1, pack_shiftctrl,
)

ETH_CRC32_POLY_REV = 0xEDB88320
ETH_PREAMBLE = bytes([0x55] * 7 + [0xD5])  # 7-byte preamble + SFD

# TX: sends Y+1 bytes from TX FIFO as IEEE 802.3 Manchester on out_base
# (with optional differential complement on out_base+1 when diff_en=1),
# auto-feeding CRC-32 when aux_crc_auto_out=1.
ETH_TX_SRC = """
start:
    AUX  LC_RST
    AUX  CRC_RST
byte_loop:
    PULL
    SET  X, 7
bit_loop:
    OUT  AUX_TX, 1                ; 1st half-bit (also auto-feeds CRC-32)
    AUX  DRIVE
    AUX  TX_NEXT                  ; 2nd half-bit
    AUX  DRIVE
    JMP  X--, bit_loop
    JMP  Y--, byte_loop
    IRQ  SET, 1                   ; frame bytes done; host may read CRC-32
done:
    JMP  done
"""

# RX: decodes 2 half-bit Manchester samples per bit via AUX1, verifies
# mid-bit transition (flags stuff_err on Manchester violation!), shifts
# decoded LSB-first bits into ISR (auto-pushing bytes & feeding CRC-32).
ETH_RX_SRC = """
start:
    AUX  LC_RST
    AUX  CRC_RST
byte_loop:
    SET  X, 7
bit_loop:
    AUX  RX_SAMPLE                ; 1st half-bit
    AUX  RX_SAMPLE                ; 2nd half-bit -> rx_bit_out & transition check
    IN   AUX_RX, 1                ; auto-push byte & auto-feed CRC-32
    JMP  X--, bit_loop
    JMP  Y--, byte_loop
    IRQ  SET, 2
done:
    JMP  done
"""


def eth_tx_config(
    out_pin: int = 0,
    aux_idx: int = 0,
    use_crc: bool = True,
    diff_en: int = 1,
    pg_base: int = 64,
):
    words, _, side_cnt = assemble(ETH_TX_SRC, pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": 0x0010,
        "pinctrl0": pack_pinctrl0(out_base=out_pin, out_cnt=2 if diff_en else 1, set_base=out_pin, set_cnt=1),
        "pinctrl1": pack_pinctrl1(in_base=0, jmp_pin=0, side_base=0, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(
            out_msb=0, in_msb=0, pull_thresh=8, push_thresh=8,
            aux_crc_auto_out=1 if use_crc else 0,
        ),
        "modectrl": pack_modectrl(aux_sel=aux_idx + 1, diff_en=diff_en),
        "aux_idx": aux_idx,
        "aux_poly": ETH_CRC32_POLY_REV,
        "aux_crc_cfg": pack_crc_cfg(width=32, refin=1, xor_inv=1, init_ones=1),
        "aux_lc_cfg": pack_lc_cfg(mode=2, inv=0, idle=0, stuff_en=0),
        "aux_dpll_cfg": pack_dpll_cfg(div=4, pin_dp=0, pin_dm=1, diff_en=diff_en, dpll_en=0),
    }


def eth_rx_config(
    in_pin: int = 2,
    aux_idx: int = 1,
    use_crc: bool = True,
    pg_base: int = 84,
):
    words, _, side_cnt = assemble(ETH_RX_SRC, pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": 0x0010,
        "pinctrl0": pack_pinctrl0(out_base=0, out_cnt=0, set_base=0, set_cnt=0),
        "pinctrl1": pack_pinctrl1(in_base=in_pin, jmp_pin=in_pin, side_base=0, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(
            out_msb=0, in_msb=0, autopush=1, pull_thresh=8, push_thresh=8,
            aux_crc_auto_in=1 if use_crc else 0,
        ),
        "modectrl": pack_modectrl(aux_sel=aux_idx + 1),
        "aux_idx": aux_idx,
        "aux_poly": ETH_CRC32_POLY_REV,
        "aux_crc_cfg": pack_crc_cfg(width=32, refin=1, xor_inv=1, init_ones=1),
        "aux_lc_cfg": pack_lc_cfg(mode=2, inv=0, idle=0, stuff_en=0),
        "aux_dpll_cfg": pack_dpll_cfg(div=4, pin_dp=in_pin, pin_dm=in_pin + 1, diff_en=0, dpll_en=0),
    }
