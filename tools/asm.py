# SPDX-License-Identifier: Apache-2.0
"""Two-pass assembler for Protocol Emulator v2 (16-bit PIO-style ISA).

Instruction encoding:
  [15:13] op (3b) | [12:8] ds (5b: sideset/delay) | [7:0] payload (8b)

Supports:
  - Labels: `loop:`
  - Directives: `.define NAME VAL`, `.org ADDR`, `.sideset N` (N in 0..2)
  - Optional annotations on any instruction: `side V` and `[D]`
  - Comments starting with `;` or `#`
"""

from __future__ import annotations
import re
from typing import Dict, List, Tuple

IMEM_DEPTH = 128

# Opcodes (bits [15:13])
OP_JMP = 0
OP_WAIT = 1
OP_IN = 2
OP_OUT = 3
OP_PP = 4     # PUSH / PULL
OP_MOV = 5
OP_IRQA = 6   # IRQ / RET / AUX
OP_SET = 7

# JMP conditions
JMP_CONDS = {
    "ALWAYS": 0, "": 0,
    "!X": 1, "X==0": 1,
    "X--": 2,
    "!Y": 3, "Y==0": 3,
    "Y--": 4,
    "X!=Y": 5,
    "PIN": 6,
    "AUX": 7, "AUX_COND": 7,
}

# WAIT sources
WAIT_SRCS = {
    "GPIO": 0,
    "PIN": 1,
    "IRQ": 2,
    "AUX": 3,
}

WAIT_AUX_IDX = {
    "DPLL": 0, "DPLL_TICK": 0, "TICK": 0,
    "SE0": 1,
    "STUFF": 2, "STUFF_PEND": 2,
    "RX_VALID": 3, "VALID": 3,
}

# IN / OUT sources & destinations
IN_SRCS = {
    "PINS": 0, "X": 1, "Y": 2, "NULL": 3,
    "ISR": 4, "OSR": 5, "AUX_RX": 6, "AUX_CRC": 7, "AUX_CRC_LO": 7,
}

OUT_DSTS = {
    "PINS": 0, "X": 1, "Y": 2, "NULL": 3,
    "PINDIRS": 4, "PC": 5, "AUX_TX": 6, "AUX_CRC": 7,
}

# MOV dst / src / op
MOV_DSTS = {
    "PINS": 0, "X": 1, "Y": 2, "CALL": 3,
    "PC": 4, "ISR": 5, "OSR": 6, "PINDIRS": 7,
}

MOV_SRCS = {
    "PINS": 0, "X": 1, "Y": 2, "NULL": 3,
    "STATUS": 4, "ISR": 5, "OSR": 6, "AUX": 7, "AUX_REG": 7,
}

MOV_OPS = {"": 0, "NONE": 0, "!": 1, "~": 1, "INV": 1, "::": 2, "REV": 2, "SWAP": 3}

# SET dst
SET_DSTS = {
    "PINS": 0, "X": 1, "Y": 2, "PINDIRS": 4,
    "X_SL5": 5, "Y_SL5": 6, "AUX_SEL": 7,
}

# AUX sub-commands (mode 0)
AUX_CMDS = {
    "CRC_RST": 0,
    "LC_RST": 1,
    "DPLL_RST": 2,
    "DPLL_CLR": 3, "DPLL_CLR_TICK": 3,
    "LC_TX_NEXT": 4, "TX_NEXT": 4, "STUFF": 4,
    "LC_RX_SAMPLE": 5, "RX_SAMPLE": 5,
    "CRC_LO_ISR": 6,
    "CRC_HI_ISR": 7,
    "CRC_LO_OSR": 8,
    "CRC_HI_OSR": 9,
}

AUX_CONDS = {"TX_HOLD": 0, "STUFF": 0, "RX_VALID": 1, "SE0": 2, "OSR_NF": 3}
AUX_RD_SELS = {"CRC_LO": 0, "CRC_HI": 1, "STATUS": 2, "ZERO": 3}

# CSR addresses for convenience (used by examples, sim_model, host_loader, cocotb)
CMD_IMEM_WR = 0x01
CMD_IMEM_RD = 0x02
CMD_SM_WR = 0x10
CMD_SM_RD = 0x11
CMD_TX_PUSH = 0x20
CMD_RX_POP = 0x21
CMD_AUX_WR = 0x30
CMD_AUX_RD = 0x31
CMD_GLB_WR = 0x40
CMD_GLB_RD = 0x41
CMD_ID_RD = 0x50

GLB_SM_CTRL = 0x0
GLB_IRQ = 0x1
GLB_OWNER_LO = 0x2
GLB_OWNER_HI = 0x3
GLB_PIN_IN = 0x4
GLB_PIN_OUT = 0x5
GLB_PIN_OE = 0x6

SM_WRAP = 0x0
SM_PG_EXEC = 0x1
SM_CLKDIV = 0x2
SM_PINCTRL0 = 0x3
SM_PINCTRL1 = 0x4
SM_SHIFTCTRL = 0x5
SM_MODECTRL = 0x6
SM_STATUS = 0x7
SM_X = 0x8
SM_Y = 0x9
SM_OSR = 0xA
SM_ISR = 0xB
SM_OUT_VAL = 0xC
SM_OUT_OE = 0xD

AUX_POLY_LO = 0x0
AUX_POLY_HI = 0x1
AUX_STATE_LO = 0x2
AUX_STATE_HI = 0x3
AUX_CRC_CFG = 0x4
AUX_CRC_FINAL_LO = 0x5
AUX_CRC_FINAL_HI = 0x6
AUX_LC_CFG = 0x7
AUX_DPLL_CFG = 0x8
AUX_STATUS = 0x9
AUX_CMD = 0xA


def pack_ins(op: int, ds: int, pay: int) -> int:
    return ((op & 0x7) << 13) | ((ds & 0x1F) << 8) | (pay & 0xFF)


def pack_ds(delay: int = 0, side: int = 0, side_cnt: int = 0) -> int:
    if side_cnt == 0:
        if not (0 <= delay <= 31):
            raise ValueError(f"delay {delay} out of range 0..31")
        return delay
    if side_cnt == 1:
        if not (0 <= delay <= 15):
            raise ValueError(f"delay {delay} out of range 0..15 with side_cnt=1")
        if not (0 <= side <= 1):
            raise ValueError(f"side {side} out of range 0..1")
        return (side << 4) | delay
    if side_cnt == 2:
        if not (0 <= delay <= 7):
            raise ValueError(f"delay {delay} out of range 0..7 with side_cnt=2")
        if not (0 <= side <= 3):
            raise ValueError(f"side {side} out of range 0..3")
        return (side << 3) | delay
    raise ValueError(f"invalid side_cnt {side_cnt}")


def pack_pinctrl0(out_base=0, out_cnt=1, set_base=0, set_cnt=1) -> int:
    return (out_base & 0xF) | ((out_cnt & 0xF) << 4) | ((set_base & 0xF) << 8) | ((set_cnt & 0x7) << 12)


def pack_pinctrl1(in_base=0, jmp_pin=0, side_base=0, side_cnt=0) -> int:
    return (in_base & 0xF) | ((jmp_pin & 0xF) << 4) | ((side_base & 0xF) << 8) | ((side_cnt & 0x3) << 12)


def pack_shiftctrl(
    out_msb=0, in_msb=0, autopull=0, autopush=0,
    aux_crc_auto_in=0, pull_thresh=8, push_thresh=8, aux_crc_auto_out=0
) -> int:
    pt = 0 if pull_thresh == 16 else (pull_thresh & 0x1F)
    qt = 0 if push_thresh == 16 else (push_thresh & 0x1F)
    return (
        (out_msb & 1)
        | ((in_msb & 1) << 1)
        | ((autopull & 1) << 2)
        | ((autopush & 1) << 3)
        | ((aux_crc_auto_in & 1) << 4)
        | (pt << 5)
        | (qt << 10)
        | ((aux_crc_auto_out & 1) << 15)
    )


def pack_modectrl(
    od_out=0, od_set=0, od_side=0, aux_sel=0, aux_cond_sel=0, aux_rd_sel=0, diff_en=0
) -> int:
    return (
        (od_out & 1)
        | ((od_set & 1) << 1)
        | ((od_side & 1) << 2)
        | ((aux_sel & 3) << 3)
        | ((aux_cond_sel & 3) << 5)
        | ((aux_rd_sel & 3) << 7)
        | ((diff_en & 1) << 9)
    )


def pack_crc_cfg(width=32, refin=1, xor_inv=1, init_ones=1) -> int:
    w = 0 if width == 32 else (width & 0x1F)
    return w | ((refin & 1) << 5) | ((xor_inv & 1) << 6) | ((init_ones & 1) << 7)


def pack_lc_cfg(mode=0, inv=0, idle=0, stuff_en=0, stuff_len=6, stuff_val=1) -> int:
    return (
        (mode & 3)
        | ((inv & 1) << 2)
        | ((idle & 1) << 3)
        | ((stuff_en & 1) << 4)
        | ((stuff_len & 7) << 5)
        | ((stuff_val & 1) << 8)
    )


def pack_dpll_cfg(div=32, pin_dp=0, pin_dm=1, diff_en=0, dpll_en=0) -> int:
    return (
        (div & 0x3F)
        | ((pin_dp & 0xF) << 6)
        | ((pin_dm & 0xF) << 10)
        | ((diff_en & 1) << 14)
        | ((dpll_en & 1) << 15)
    )


def _parse_int(tok: str, defines: Dict[str, int]) -> int:
    if tok in defines:
        return defines[tok]
    return int(tok, 0)


def _strip_comment(line: str) -> str:
    for marker in (";", "#"):
        idx = line.find(marker)
        if idx != -1:
            line = line[:idx]
    return line.strip()


def assemble(src: str, pg_base: int = 0, mem_words: int = IMEM_DEPTH) -> Tuple[List[int], Dict[str, int], int]:
    """Assemble text source into (words_list, labels_dict, side_cnt).

    Returns only words emitted starting at pg_base (sparse gaps zero-filled),
    or full list covering max emitted address relative to pg_base.
    """
    defines: Dict[str, int] = {}
    labels: Dict[str, int] = {}
    items: List[Tuple[int, List[str], int, int]] = []  # (abs_addr, tokens, side, delay)
    side_cnt = 0
    pc = pg_base

    # Pass 1: collect directives, labels, and tokenized instructions
    for lineno, raw_line in enumerate(src.splitlines(), start=1):
        line = _strip_comment(raw_line)
        if not line:
            continue

        # Peel label prefix
        while ":" in line:
            before, after = line.split(":", 1)
            lbl = before.strip()
            if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", lbl):
                if lbl in labels:
                    raise ValueError(f"line {lineno}: duplicate label '{lbl}'")
                labels[lbl] = pc
                line = after.strip()
            else:
                break
        if not line:
            continue

        # Directives
        if line.startswith("."):
            parts = line.split()
            d = parts[0].lower()
            if d == ".define":
                defines[parts[1]] = _parse_int(parts[2], defines)
            elif d == ".org":
                pc = pg_base + _parse_int(parts[1], defines)
            elif d == ".sideset":
                side_cnt = _parse_int(parts[1], defines)
            else:
                raise ValueError(f"line {lineno}: unknown directive '{d}'")
            continue

        # Optional [delay]
        delay = 0
        m_del = re.search(r"\[\s*([^\]]+)\s*\]\s*$", line)
        if m_del:
            delay = _parse_int(m_del.group(1).strip(), defines)
            line = line[: m_del.start()].strip()

        # Optional side V
        side = 0
        m_side = re.search(r"\bside\s+([^\s,;]+)\s*$", line, flags=re.IGNORECASE)
        if m_side:
            side = _parse_int(m_side.group(1).strip(), defines)
            line = line[: m_side.start()].strip()

        tokens = [t.strip() for t in re.split(r"[\s,]+", line) if t.strip()]
        if not tokens:
            continue
        if not (0 <= pc < mem_words):
            raise ValueError(f"line {lineno}: pc={pc} out of range 0..{mem_words - 1}")
        items.append((pc, tokens, side, delay))
        pc += 1

    # Pass 2: encode
    emitted: Dict[int, int] = {}
    for addr, toks, side, delay in items:
        mnem = toks[0].upper()
        args = toks[1:]
        ds = pack_ds(delay=delay, side=side, side_cnt=side_cnt)

        def eval_lbl(t: str) -> int:
            if t in labels:
                rel = labels[t] - pg_base
                if not (0 <= rel <= 31):
                    raise ValueError(f"label '{t}' ({rel}) out of 5-bit JMP window from pg_base={pg_base}")
                return rel
            return _parse_int(t, defines)

        if mnem == "NOP":
            word = pack_ins(OP_MOV, ds, (2 << 5) | 2)  # MOV Y, Y
        elif mnem == "JMP":
            if len(args) == 1:
                cond, target = 0, eval_lbl(args[0])
            else:
                cond, target = JMP_CONDS[args[0].upper()], eval_lbl(args[1])
            word = pack_ins(OP_JMP, ds, (cond << 5) | (target & 0x1F))
        elif mnem == "WAIT":
            pol = _parse_int(args[0], defines) & 1
            src_name = args[1].upper()
            src_id = WAIT_SRCS[src_name]
            idx = 0
            if src_name == "AUX":
                idx = WAIT_AUX_IDX[args[2].upper()] if args[2].upper() in WAIT_AUX_IDX else _parse_int(args[2], defines)
            elif src_name == "IRQ":
                if len(args) >= 4 and args[3].upper() == "CLR":
                    idx = 0x10 | (_parse_int(args[2], defines) & 0x7)
                else:
                    idx = _parse_int(args[2], defines) & 0x7
            else:
                idx = _parse_int(args[2], defines) & 0xF
            word = pack_ins(OP_WAIT, ds, (pol << 7) | (src_id << 5) | (idx & 0x1F))
        elif mnem == "IN":
            s_id = IN_SRCS[args[0].upper()]
            cnt = _parse_int(args[1], defines)
            cnt_enc = 0 if cnt == 16 else (cnt & 0x1F)
            word = pack_ins(OP_IN, ds, (s_id << 5) | cnt_enc)
        elif mnem == "OUT":
            d_id = OUT_DSTS[args[0].upper()]
            cnt = _parse_int(args[1], defines)
            cnt_enc = 0 if cnt == 16 else (cnt & 0x1F)
            word = pack_ins(OP_OUT, ds, (d_id << 5) | cnt_enc)
        elif mnem == "PUSH":
            upper_args = [a.upper() for a in args]
            if_cond = 1 if ("IFFULL" in upper_args or "IF" in upper_args) else 0
            block = 0 if "NOBLOCK" in upper_args else 1
            opt = 0
            if "HI" in upper_args:
                opt = 0b11
            elif "LO" in upper_args:
                opt = 0b10
            word = pack_ins(OP_PP, ds, (if_cond << 6) | (block << 5) | opt)
        elif mnem == "PULL":
            upper_args = [a.upper() for a in args]
            if_cond = 1 if ("IFEMPTY" in upper_args or "IF" in upper_args) else 0
            block = 0 if "NOBLOCK" in upper_args else 1
            opt = 0
            if "HI" in upper_args:
                opt = 0b11
            elif "LO" in upper_args:
                opt = 0b10
            word = pack_ins(OP_PP, ds, (1 << 7) | (if_cond << 6) | (block << 5) | opt)
        elif mnem == "MOV":
            dst = MOV_DSTS[args[0].upper()]
            rhs = args[1]
            op_code = 0
            if rhs.startswith(("~", "!")):
                op_code, rhs = 1, rhs[1:]
            elif rhs.startswith("::"):
                op_code, rhs = 2, rhs[2:]
            elif len(args) >= 3:
                op_code = MOV_OPS[args[1].upper()]
                rhs = args[2]
            src_id = MOV_SRCS[rhs.upper()]
            word = pack_ins(OP_MOV, ds, (dst << 5) | (op_code << 3) | src_id)
        elif mnem == "IRQ":
            sub = args[0].upper()
            mode = {"SET": 0, "CLEAR": 1, "CLR": 1, "WAIT": 2}[sub]
            idx = _parse_int(args[1], defines) & 0x7
            word = pack_ins(OP_IRQA, ds, (mode << 5) | idx)
        elif mnem == "RET":
            word = pack_ins(OP_IRQA, ds, 0x10)
        elif mnem == "AUX":
            sub = args[0].upper()
            if sub == "COND":
                sel = AUX_CONDS[args[1].upper()] if args[1].upper() in AUX_CONDS else _parse_int(args[1], defines)
                word = pack_ins(OP_IRQA, ds, (1 << 7) | (1 << 5) | (sel & 0x3))
            elif sub == "DRIVE":
                word = pack_ins(OP_IRQA, ds, (1 << 7) | (2 << 5))
            elif sub == "RDSEL":
                sel = AUX_RD_SELS[args[1].upper()] if args[1].upper() in AUX_RD_SELS else _parse_int(args[1], defines)
                word = pack_ins(OP_IRQA, ds, (1 << 7) | (3 << 5) | (sel & 0x3))
            else:
                cid = AUX_CMDS[sub] if sub in AUX_CMDS else _parse_int(sub, defines)
                word = pack_ins(OP_IRQA, ds, (1 << 7) | (cid & 0x1F))
        elif mnem == "SET":
            dst = SET_DSTS[args[0].upper()]
            imm = _parse_int(args[1], defines) & 0x1F
            word = pack_ins(OP_SET, ds, (dst << 5) | imm)
        else:
            raise ValueError(f"unknown mnemonic '{mnem}' at addr {addr}")

        emitted[addr] = word

    if not emitted:
        return [], labels, side_cnt
    end = max(emitted) + 1
    words = [emitted.get(a, pack_ins(OP_MOV, 0, (2 << 5) | 2)) for a in range(pg_base, end)]
    return words, labels, side_cnt


def assemble_to_dict(src: str, pg_base: int = 0) -> Dict[int, int]:
    words, _, _ = assemble(src, pg_base=pg_base)
    return {pg_base + i: w for i, w in enumerate(words)}


def disasm(word: int, side_cnt: int = 0) -> str:
    """Compact human-readable disassembler for debugging and docs."""
    op = (word >> 13) & 0x7
    ds = (word >> 8) & 0x1F
    pay = word & 0xFF
    sub3 = (pay >> 5) & 0x7
    arg5 = pay & 0x1F

    if side_cnt == 0:
        side_s, del_s = "", f" [{ds}]" if ds else ""
    elif side_cnt == 1:
        side_s = f" side {ds >> 4}"
        del_s = f" [{ds & 0xF}]" if (ds & 0xF) else ""
    else:
        side_s = f" side {ds >> 3}"
        del_s = f" [{ds & 0x7}]" if (ds & 0x7) else ""

    if op == OP_JMP:
        conds = ["", "!X ", "X-- ", "!Y ", "Y-- ", "X!=Y ", "PIN ", "AUX "]
        body = f"JMP {conds[sub3]}{arg5}"
    elif op == OP_WAIT:
        srcs = ["GPIO", "PIN", "IRQ", "AUX"]
        body = f"WAIT {(pay >> 7) & 1} {srcs[(pay >> 5) & 3]} {arg5}"
    elif op == OP_IN:
        srcs = ["PINS", "X", "Y", "NULL", "ISR", "OSR", "AUX_RX", "AUX_CRC"]
        body = f"IN {srcs[sub3]}, {16 if arg5 == 0 else arg5}"
    elif op == OP_OUT:
        dsts = ["PINS", "X", "Y", "NULL", "PINDIRS", "PC", "AUX_TX", "AUX_CRC"]
        body = f"OUT {dsts[sub3]}, {16 if arg5 == 0 else arg5}"
    elif op == OP_PP:
        if (pay >> 7) & 1:
            body = "PULL" + (" IFEMPTY" if (pay >> 6) & 1 else "") + ("" if (pay >> 5) & 1 else " NOBLOCK")
        else:
            body = "PUSH" + (" IFFULL" if (pay >> 6) & 1 else "") + ("" if (pay >> 5) & 1 else " NOBLOCK")
    elif op == OP_MOV:
        dsts = ["PINS", "X", "Y", "CALL", "PC", "ISR", "OSR", "PINDIRS"]
        srcs = ["PINS", "X", "Y", "NULL", "STATUS", "ISR", "OSR", "AUX"]
        ops = ["", "~", "::", "SWAP "]
        body = f"MOV {dsts[sub3]}, {ops[(pay >> 3) & 3]}{srcs[pay & 7]}"
    elif op == OP_IRQA:
        if not ((pay >> 7) & 1):
            if arg5 & 0x10:
                body = "RET"
            else:
                modes = ["SET", "CLR", "WAIT", "WAIT"]
                body = f"IRQ {modes[(pay >> 5) & 3]} {arg5 & 7}"
        else:
            mode = (pay >> 5) & 3
            if mode == 0:
                names = {v: k for k, v in AUX_CMDS.items()}
                body = f"AUX {names.get(arg5 & 0xF, str(arg5 & 0xF))}"
            elif mode == 1:
                body = f"AUX COND {arg5 & 3}"
            elif mode == 2:
                body = "AUX DRIVE"
            else:
                body = f"AUX RDSEL {arg5 & 3}"
    else:
        dsts = ["PINS", "X", "Y", "RSV", "PINDIRS", "X_SL5", "Y_SL5", "AUX_SEL"]
        body = f"SET {dsts[sub3]}, {arg5}"

    return f"{body}{side_s}{del_s}"
