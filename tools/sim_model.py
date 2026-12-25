# SPDX-License-Identifier: Apache-2.0
"""Cycle-accurate Python golden model of tt_um_bvsrvaibhav_protocol_emulator v2.

Matches src/project.v, src/sm_engine.v, and src/aux_unit.v bit-for-bit and
cycle-for-cycle so protocol programs can be validated without compilation and
RTL can be differentially fuzzed against this golden model.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import List

IMEM_DEPTH = 128


def _bitrev16(v: int) -> int:
    r = 0
    for k in range(16):
        if (v >> (15 - k)) & 1:
            r |= 1 << k
    return r


@dataclass
class AuxUnit:
    crc_poly: int = 0xEDB88320
    crc_state: int = 0
    crc_cfg: int = 0xE0
    lc_cfg: int = 0
    dpll_cfg: int = 0x0020

    lc_prev: int = 0
    stuff_cnt: int = 0
    stuff_pend: int = 0
    stuff_err: int = 0
    tx_bit: int = 0
    rx_bit: int = 0
    rx_valid: int = 0
    tx_phase: int = 0
    rx_phase: int = 0
    rx_first: int = 0

    dpll_cnt: int = 0
    dpll_dp_prev: int = 0
    dpll_tick: int = 0

    def reset(self) -> None:
        self.__init__()

    @property
    def crc_mask(self) -> int:
        w = self.crc_cfg & 0x1F
        return 0xFFFFFFFF if w == 0 else ((1 << w) - 1)

    @property
    def crc_width(self) -> int:
        w = self.crc_cfg & 0x1F
        return 32 if w == 0 else w

    @property
    def crc_final(self) -> int:
        m = self.crc_mask
        return (self.crc_state ^ (m if (self.crc_cfg >> 6) & 1 else 0)) & m

    @property
    def lc_mode(self) -> int:
        return self.lc_cfg & 3

    @property
    def lc_inv(self) -> int:
        return (self.lc_cfg >> 2) & 1

    @property
    def lc_idle(self) -> int:
        return (self.lc_cfg >> 3) & 1

    @property
    def stuff_en(self) -> int:
        return (self.lc_cfg >> 4) & 1

    @property
    def stuff_len(self) -> int:
        return (self.lc_cfg >> 5) & 7

    @property
    def stuff_val(self) -> int:
        return (self.lc_cfg >> 8) & 1

    @property
    def tx_hold(self) -> int:
        return 1 if (self.stuff_pend or (self.lc_mode == 2 and self.tx_phase)) else 0

    def se0(self, in_bus: int) -> int:
        dp = (in_bus >> ((self.dpll_cfg >> 6) & 0xF)) & 1
        dm = (in_bus >> ((self.dpll_cfg >> 10) & 0xF)) & 1
        diff_en = (self.dpll_cfg >> 14) & 1
        return 1 if (diff_en and dp == 0 and dm == 0) else 0

    def status_word(self, in_bus: int) -> int:
        return (
            (self.rx_phase << 12)
            | (self.tx_phase << 11)
            | (self.stuff_cnt << 8)
            | (self.lc_prev << 7)
            | (self.rx_bit << 6)
            | (self.tx_bit << 5)
            | (self.dpll_tick << 4)
            | (self.stuff_err << 3)
            | (self.se0(in_bus) << 2)
            | (self.rx_valid << 1)
            | self.stuff_pend
        )

    def read_csr(self, addr: int, in_bus: int) -> int:
        a = addr & 0xF
        if a == 0:
            return self.crc_poly & 0xFFFF
        if a == 1:
            return (self.crc_poly >> 16) & 0xFFFF
        if a == 2:
            return self.crc_state & 0xFFFF
        if a == 3:
            return (self.crc_state >> 16) & 0xFFFF
        if a == 4:
            return self.crc_cfg & 0xFF
        if a == 5:
            return self.crc_final & 0xFFFF
        if a == 6:
            return (self.crc_final >> 16) & 0xFFFF
        if a == 7:
            return self.lc_cfg & 0x1FF
        if a == 8:
            return self.dpll_cfg & 0xFFFF
        if a == 9:
            return self.status_word(in_bus)
        return 0

    def step(
        self,
        in_bus: int,
        csr_we: bool = False,
        csr_addr: int = 0,
        csr_wdata: int = 0,
        sm_crc_rst: bool = False,
        sm_crc_feed_en: bool = False,
        sm_crc_feed_bit: int = 0,
        sm_lc_rst: bool = False,
        sm_lc_tx_en: bool = False,
        sm_lc_tx_next_en: bool = False,
        sm_lc_tx_bit: int = 0,
        sm_lc_rx_en: bool = False,
        sm_dpll_rst: bool = False,
        sm_dpll_clr_tick: bool = False,
    ) -> None:
        # Read pre-write config values just like RTL posedge flop updates
        crc_mask = self.crc_mask
        crc_width = self.crc_width
        crc_refin = (self.crc_cfg >> 5) & 1
        crc_init_one = (self.crc_cfg >> 7) & 1
        lc_mode = self.lc_mode
        lc_inv = self.lc_inv
        lc_idle = self.lc_idle
        stuff_en = self.stuff_en
        stuff_len = self.stuff_len
        stuff_val = self.stuff_val
        dpll_div = self.dpll_cfg & 0x3F
        raw_dp = (in_bus >> ((self.dpll_cfg >> 6) & 0xF)) & 1
        se0_w = self.se0(in_bus)
        dpll_en = (self.dpll_cfg >> 15) & 1
        dp_edge = bool(dpll_en and (raw_dp != self.dpll_dp_prev) and not se0_w)

        cmd_crc_rst = csr_we and (csr_addr & 0xF) == 0xA and bool(csr_wdata & 1)
        cmd_lc_rst = csr_we and (csr_addr & 0xF) == 0xA and bool(csr_wdata & 2)
        cmd_dpll_rst = csr_we and (csr_addr & 0xF) == 0xA and bool(csr_wdata & 4)
        cmd_clr_tick = csr_we and (csr_addr & 0xF) == 0xA and bool(csr_wdata & 8)
        cmd_clr_serr = csr_we and (csr_addr & 0xF) == 0xA and bool(csr_wdata & 16)

        # Compute next state from current registers
        new_poly = self.crc_poly
        new_state = self.crc_state
        new_cfg = self.crc_cfg
        new_lc_cfg = self.lc_cfg
        new_dpll_cfg = self.dpll_cfg

        if csr_we:
            a = csr_addr & 0xF
            if a == 0:
                new_poly = (new_poly & 0xFFFF0000) | (csr_wdata & 0xFFFF)
            elif a == 1:
                new_poly = (new_poly & 0x0000FFFF) | ((csr_wdata & 0xFFFF) << 16)
            elif a == 2:
                new_state = (new_state & 0xFFFF0000) | (csr_wdata & 0xFFFF)
            elif a == 3:
                new_state = (new_state & 0x0000FFFF) | ((csr_wdata & 0xFFFF) << 16)
            elif a == 4:
                new_cfg = csr_wdata & 0xFF
            elif a == 7:
                new_lc_cfg = csr_wdata & 0x1FF
            elif a == 8:
                new_dpll_cfg = csr_wdata & 0xFFFF

        if sm_crc_rst or cmd_crc_rst:
            new_state = crc_mask if crc_init_one else 0
        elif sm_crc_feed_en:
            b = sm_crc_feed_bit & 1
            if crc_refin:
                fb = b ^ (self.crc_state & 1)
                new_state = (self.crc_state >> 1) ^ (self.crc_poly if fb else 0)
            else:
                fb = b ^ ((self.crc_state >> (crc_width - 1)) & 1)
                new_state = ((self.crc_state << 1) ^ (self.crc_poly if fb else 0)) & crc_mask

        if cmd_clr_serr:
            self.stuff_err = 0

        if sm_lc_rst or cmd_lc_rst:
            self.lc_prev = lc_idle
            self.stuff_cnt = 0
            self.stuff_pend = 0
            self.stuff_err = 0
            self.tx_bit = lc_idle
            self.rx_bit = 0
            self.rx_valid = 0
            self.tx_phase = 0
            self.rx_phase = 0
            self.rx_first = 0
        elif sm_lc_tx_next_en:
            if self.stuff_pend:
                if lc_mode == 1:
                    if (stuff_val ^ 1) == lc_inv:
                        self.tx_bit = self.lc_prev ^ 1
                        self.lc_prev = self.lc_prev ^ 1
                    else:
                        self.tx_bit = self.lc_prev
                else:
                    self.tx_bit = stuff_val ^ 1
                    self.lc_prev = stuff_val ^ 1
                self.stuff_pend = 0
                self.stuff_cnt = 0
            elif lc_mode == 2 and self.tx_phase:
                self.tx_bit = self.lc_prev ^ lc_inv
                self.tx_phase = 0
        elif sm_lc_tx_en:
            b = sm_lc_tx_bit & 1
            if lc_mode == 0:
                self.tx_bit = b ^ lc_inv
                self.lc_prev = b ^ lc_inv
                if stuff_en:
                    if b == stuff_val:
                        if self.stuff_cnt + 1 >= stuff_len:
                            self.stuff_pend = 1
                            self.stuff_cnt = 0
                        else:
                            self.stuff_cnt += 1
                    else:
                        self.stuff_cnt = 0
            elif lc_mode == 1:
                if b == lc_inv:
                    self.tx_bit = self.lc_prev ^ 1
                    self.lc_prev = self.lc_prev ^ 1
                else:
                    self.tx_bit = self.lc_prev
                if stuff_en:
                    if b == stuff_val:
                        if self.stuff_cnt + 1 >= stuff_len:
                            self.stuff_pend = 1
                            self.stuff_cnt = 0
                        else:
                            self.stuff_cnt += 1
                    else:
                        self.stuff_cnt = 0
            else:
                self.tx_bit = (b ^ 1) ^ lc_inv
                self.lc_prev = b
                self.tx_phase = 1
        elif sm_lc_rx_en:
            if lc_mode == 0:
                self.lc_prev = raw_dp
                dec = raw_dp ^ lc_inv
                if stuff_en and self.stuff_pend:
                    if dec == stuff_val:
                        self.stuff_err = 1
                    self.stuff_pend = 0
                    self.stuff_cnt = 0
                    self.rx_valid = 0
                else:
                    self.rx_bit = dec
                    self.rx_valid = 1
                    if stuff_en:
                        if dec == stuff_val:
                            if self.stuff_cnt + 1 >= stuff_len:
                                self.stuff_pend = 1
                                self.stuff_cnt = 0
                            else:
                                self.stuff_cnt += 1
                        else:
                            self.stuff_cnt = 0
            elif lc_mode == 1:
                rx_nrzi = (lc_inv ^ 1) if (raw_dp == self.lc_prev) else lc_inv
                self.lc_prev = raw_dp
                if stuff_en and self.stuff_pend:
                    if rx_nrzi == stuff_val:
                        self.stuff_err = 1
                    self.stuff_pend = 0
                    self.stuff_cnt = 0
                    self.rx_valid = 0
                else:
                    self.rx_bit = rx_nrzi
                    self.rx_valid = 1
                    if stuff_en:
                        if rx_nrzi == stuff_val:
                            if self.stuff_cnt + 1 >= stuff_len:
                                self.stuff_pend = 1
                                self.stuff_cnt = 0
                            else:
                                self.stuff_cnt += 1
                        else:
                            self.stuff_cnt = 0
            else:
                if not self.rx_phase:
                    self.rx_first = raw_dp
                    self.rx_phase = 1
                    self.rx_valid = 0
                else:
                    if raw_dp == self.rx_first:
                        self.stuff_err = 1
                    self.rx_bit = raw_dp ^ lc_inv
                    self.rx_phase = 0
                    self.rx_valid = 1

        # DPLL update
        if sm_dpll_rst or cmd_dpll_rst:
            self.dpll_cnt = dpll_div >> 1
            self.dpll_dp_prev = raw_dp
            self.dpll_tick = 0
        elif dpll_en:
            self.dpll_dp_prev = raw_dp
            if dp_edge:
                self.dpll_cnt = (dpll_div >> 1) if dpll_div > 1 else 0
                if sm_dpll_clr_tick or cmd_clr_tick:
                    self.dpll_tick = 0
            elif self.dpll_cnt == 0:
                self.dpll_cnt = (dpll_div - 1) if dpll_div > 0 else 0
                self.dpll_tick = 1
            else:
                self.dpll_cnt -= 1
                if sm_dpll_clr_tick or cmd_clr_tick:
                    self.dpll_tick = 0
        elif sm_dpll_clr_tick or cmd_clr_tick:
            self.dpll_tick = 0

        self.crc_poly = new_poly
        self.crc_state = new_state
        self.crc_cfg = new_cfg
        self.lc_cfg = new_lc_cfg
        self.dpll_cfg = new_dpll_cfg


@dataclass
class SMEngine:
    wrap_bot: int = 0
    wrap_top: int = IMEM_DEPTH - 1
    pg_base: int = 0
    clkdiv: int = 0x0010
    pinctrl0: int = 0x1010
    pinctrl1: int = 0x0000
    shiftctrl: int = 0x2100
    modectrl: int = 0x000

    pc: int = 0
    ret_pc: int = 0
    osr: int = 0
    isr: int = 0
    x: int = 0
    y: int = 0
    osr_cnt: int = 0
    isr_cnt: int = 0
    delay_cnt: int = 0
    div_acc: int = 0
    stalled: int = 0

    out_val: int = 0
    out_oe: int = 0
    tx_fifo: List[int] = field(default_factory=list)
    rx_fifo: List[int] = field(default_factory=list)

    def reset(self) -> None:
        self.__init__()

    @property
    def aux_sel(self) -> int:
        return (self.modectrl >> 3) & 3

    def status_word(self, aux: AuxUnit | None, in_bus: int) -> int:
        se = aux.stuff_err if aux else 0
        s0 = aux.se0(in_bus) if aux else 0
        rv = aux.rx_valid if aux else 0
        sp = aux.stuff_pend if aux else 0
        tx_cnt = len(self.tx_fifo)
        rx_cnt = len(self.rx_fifo)
        return (
            (se << 15)
            | (s0 << 14)
            | (rv << 13)
            | (sp << 12)
            | (self.stalled << 11)
            | ((1 if rx_cnt == 0 else 0) << 10)
            | ((1 if tx_cnt == 0 else 0) << 9)
            | ((1 if rx_cnt == 4 else 0) << 8)
            | ((1 if tx_cnt == 4 else 0) << 7)
            | (rx_cnt << 4)
            | tx_cnt
        )

    def read_csr(self, addr: int, aux: AuxUnit | None, in_bus: int) -> int:
        a = addr & 0xF
        if a == 0:
            return ((self.wrap_top & 0x7F) << 8) | (self.wrap_bot & 0x7F)
        if a == 1:
            return ((self.pc & 0x7F) << 8) | (self.pg_base & 0x7F)
        if a == 2:
            return self.clkdiv
        if a == 3:
            return self.pinctrl0
        if a == 4:
            return self.pinctrl1
        if a == 5:
            return self.shiftctrl
        if a == 6:
            return self.modectrl
        if a == 7:
            return self.status_word(aux, in_bus)
        if a == 8:
            return self.x
        if a == 9:
            return self.y
        if a == 0xA:
            return self.osr
        if a == 0xB:
            return self.isr
        if a == 0xC:
            return self.out_val
        if a == 0xD:
            return self.out_oe
        return 0

    def write_csr(self, addr: int, wdata: int) -> None:
        a = addr & 0xF
        w = wdata & 0xFFFF
        if a == 0:
            self.wrap_bot = w & 0x7F
            self.wrap_top = (w >> 8) & 0x7F
        elif a == 1:
            self.pg_base = w & 0x7F
            if w & 0x8000:
                self.pc = (w >> 8) & 0x7F
                self.ret_pc = w & 0x7F
                self.delay_cnt = 0
                self.stalled = 0
        elif a == 2:
            self.clkdiv = w
        elif a == 3:
            self.pinctrl0 = w
        elif a == 4:
            self.pinctrl1 = w
        elif a == 5:
            self.shiftctrl = w
        elif a == 6:
            self.modectrl = w & 0x3FF
        elif a == 8:
            self.x = w
        elif a == 9:
            self.y = w
        elif a == 0xA:
            self.osr = w
            self.osr_cnt = 0
        elif a == 0xB:
            self.isr = w
            self.isr_cnt = 0
        elif a == 0xC:
            self.out_val = w
        elif a == 0xD:
            self.out_oe = w & 0xFF

    def eval_and_commit(
        self,
        instr: int,
        sm_en: bool,
        sm_step: bool,
        ir_ready: bool,
        in_bus: int,
        irq_in: int,
        aux: AuxUnit | None,
    ) -> dict:
        out = {
            "irq_set": 0, "irq_clr": 0,
            "sm_crc_rst": False, "sm_crc_feed_en": False, "sm_crc_feed_bit": 0,
            "sm_lc_rst": False, "sm_lc_tx_en": False, "sm_lc_tx_next_en": False,
            "sm_lc_tx_bit": 0, "sm_lc_rx_en": False, "sm_dpll_rst": False,
            "sm_dpll_clr_tick": False,
        }

        clkdiv_eff = 0x0010 if self.clkdiv < 0x0010 else self.clkdiv
        div_fire = (clkdiv_eff == 0x0010) or (self.div_acc < 0x0010)
        need_fetch = (self.delay_cnt == 0) and (not ir_ready)
        exec_tick = (sm_step or (sm_en and div_fire)) and (not need_fetch)

        if sm_en and not sm_step and not (div_fire and need_fetch):
            if clkdiv_eff == 0x0010:
                self.div_acc = 0
            elif self.div_acc < 0x0010:
                self.div_acc = (self.div_acc + clkdiv_eff - 0x0010) & 0xFFFF
            else:
                self.div_acc = (self.div_acc - 0x0010) & 0xFFFF

        if self.delay_cnt != 0:
            if sm_step or (sm_en and div_fire):
                self.delay_cnt -= 1
                self.stalled = 0
            return out
        if not exec_tick:
            return out

        op = (instr >> 13) & 7
        ds = (instr >> 8) & 0x1F
        pay = instr & 0xFF
        sub3 = (pay >> 5) & 7
        arg5 = pay & 0x1F
        cnt_eff = 16 if arg5 == 0 else arg5
        cnt_mask = 0xFFFF if arg5 == 0 else ((1 << arg5) - 1)

        out_base = self.pinctrl0 & 0xF
        out_cnt = (self.pinctrl0 >> 4) & 0xF
        set_base = (self.pinctrl0 >> 8) & 0xF
        set_cnt = (self.pinctrl0 >> 12) & 0x7
        in_base = self.pinctrl1 & 0xF
        jmp_pin = (self.pinctrl1 >> 4) & 0xF
        side_base = (self.pinctrl1 >> 8) & 0xF
        side_cnt = (self.pinctrl1 >> 12) & 0x3

        if side_cnt == 1:
            instr_side, instr_delay = ds >> 4, ds & 0xF
        elif side_cnt == 2:
            instr_side, instr_delay = ds >> 3, ds & 0x7
        else:
            instr_side, instr_delay = 0, ds

        out_msb = self.shiftctrl & 1
        in_msb = (self.shiftctrl >> 1) & 1
        autopull = (self.shiftctrl >> 2) & 1
        autopush = (self.shiftctrl >> 3) & 1
        aux_crc_auto_in = (self.shiftctrl >> 4) & 1
        pt_raw = (self.shiftctrl >> 5) & 0x1F
        qt_raw = (self.shiftctrl >> 10) & 0x1F
        aux_crc_auto_out = (self.shiftctrl >> 15) & 1
        pull_thresh = 16 if pt_raw == 0 else pt_raw
        push_thresh = 16 if qt_raw == 0 else qt_raw

        od_out = self.modectrl & 1
        od_set = (self.modectrl >> 1) & 1
        od_side = (self.modectrl >> 2) & 1
        aux_cond_sel = (self.modectrl >> 5) & 3
        aux_rd_sel = (self.modectrl >> 7) & 3
        diff_en = (self.modectrl >> 9) & 1

        in_bus_rot = (((in_bus << 16) | in_bus) >> in_base) & 0xFFFF
        pc_inc = self.wrap_bot if self.pc == self.wrap_top else ((self.pc + 1) & 0x7F)
        pg_target = (self.pg_base + arg5) & 0x7F

        will_stall = False
        next_pc = pc_inc
        next_ret = self.ret_pc
        next_osr, next_isr = self.osr, self.isr
        next_x, next_y = self.x, self.y
        next_osr_cnt, next_isr_cnt = self.osr_cnt, self.isr_cnt
        next_ov, next_oe = self.out_val, self.out_oe
        next_mc = self.modectrl

        def apply_pin(val_bits: int, base: int, count: int, od: int) -> None:
            nonlocal next_ov, next_oe
            for i in range(count):
                idx = (base + i) & 15
                b = (val_bits >> i) & 1
                if od and idx >= 8:
                    next_ov &= ~(1 << idx)
                    if b == 0:
                        next_oe |= 1 << (idx - 8)
                    else:
                        next_oe &= ~(1 << (idx - 8))
                else:
                    if b:
                        next_ov |= 1 << idx
                    else:
                        next_ov &= ~(1 << idx)

        def apply_dir(val_bits: int, base: int, count: int) -> None:
            nonlocal next_oe
            for i in range(count):
                idx = (base + i) & 15
                if idx >= 8:
                    if (val_bits >> i) & 1:
                        next_oe |= 1 << (idx - 8)
                    else:
                        next_oe &= ~(1 << (idx - 8))

        if op == 0:  # JMP
            if sub3 == 0:
                next_pc = pg_target
            elif sub3 == 1:
                if self.x == 0:
                    next_pc = pg_target
            elif sub3 == 2:
                if self.x != 0:
                    next_x = (self.x - 1) & 0xFFFF
                    next_pc = pg_target
            elif sub3 == 3:
                if self.y == 0:
                    next_pc = pg_target
            elif sub3 == 4:
                if self.y != 0:
                    next_y = (self.y - 1) & 0xFFFF
                    next_pc = pg_target
            elif sub3 == 5:
                if self.x != self.y:
                    next_pc = pg_target
            elif sub3 == 6:
                if (in_bus >> jmp_pin) & 1:
                    next_pc = pg_target
            else:
                if aux_cond_sel == 0:
                    cb = aux.tx_hold if aux else 0
                elif aux_cond_sel == 1:
                    cb = aux.rx_valid if aux else 0
                elif aux_cond_sel == 2:
                    cb = aux.se0(in_bus) if aux else 0
                else:
                    cb = 1 if self.osr_cnt < pull_thresh else 0
                if cb:
                    next_pc = pg_target

        elif op == 1:  # WAIT
            w_pol = (pay >> 7) & 1
            w_src = (pay >> 5) & 3
            if w_src == 0:
                ws = (in_bus >> (arg5 & 0xF)) & 1
            elif w_src == 1:
                ws = (in_bus >> ((in_base + (arg5 & 0xF)) & 0xF)) & 1
            elif w_src == 2:
                ws = (irq_in >> (arg5 & 7)) & 1
            else:
                sub_a = arg5 & 3
                if sub_a == 0:
                    ws = aux.dpll_tick if aux else 0
                elif sub_a == 1:
                    ws = aux.se0(in_bus) if aux else 0
                elif sub_a == 2:
                    ws = aux.stuff_pend if aux else 0
                else:
                    ws = aux.rx_valid if aux else 0
            if ws != w_pol:
                will_stall = True
                next_pc = self.pc
            else:
                if w_src == 2 and (arg5 & 0x10) and w_pol:
                    out["irq_clr"] |= 1 << (arg5 & 7)
                if w_src == 3 and (arg5 & 3) == 0 and w_pol:
                    out["sm_dpll_clr_tick"] = True

        elif op == 2:  # IN
            isr_cnt_next = min(16, self.isr_cnt + cnt_eff)
            if autopush and isr_cnt_next >= push_thresh and len(self.rx_fifo) == 4:
                will_stall = True
                next_pc = self.pc
            else:
                if sub3 == 0:
                    raw = in_bus_rot & cnt_mask
                elif sub3 == 1:
                    raw = self.x & cnt_mask
                elif sub3 == 2:
                    raw = self.y & cnt_mask
                elif sub3 == 3:
                    raw = 0
                elif sub3 == 4:
                    raw = self.isr & cnt_mask
                elif sub3 == 5:
                    raw = self.osr & cnt_mask
                elif sub3 == 6:
                    raw = (aux.rx_bit if aux else 0) & cnt_mask
                else:
                    raw = (aux.crc_final & 0xFFFF if aux else 0) & cnt_mask

                if in_msb:
                    next_isr = ((self.isr << cnt_eff) | raw) & 0xFFFF
                else:
                    next_isr = ((self.isr >> cnt_eff) | (raw << (16 - cnt_eff))) & 0xFFFF
                next_isr_cnt = isr_cnt_next
                if aux_crc_auto_in and cnt_eff == 1:
                    out["sm_crc_feed_en"] = True
                    out["sm_crc_feed_bit"] = raw & 1
                if autopush and isr_cnt_next >= push_thresh:
                    b = (next_isr & 0xFF) if in_msb else ((next_isr >> 8) & 0xFF)
                    self.rx_fifo.append(b)
                    next_isr = 0
                    next_isr_cnt = 0

        elif op == 3:  # OUT
            if autopull and self.osr_cnt >= pull_thresh and len(self.tx_fifo) == 0:
                will_stall = True
                next_pc = self.pc
            else:
                if out_msb:
                    val = (self.osr >> (16 - cnt_eff)) & cnt_mask
                    next_osr = (self.osr << cnt_eff) & 0xFFFF
                else:
                    val = self.osr & cnt_mask
                    next_osr = (self.osr >> cnt_eff) & 0xFFFF
                osr_cnt_next = min(16, self.osr_cnt + cnt_eff)
                next_osr_cnt = osr_cnt_next
                if aux_crc_auto_out and cnt_eff == 1:
                    out["sm_crc_feed_en"] = True
                    out["sm_crc_feed_bit"] = val & 1
                if sub3 == 0:
                    apply_pin(val, out_base, min(out_cnt, 8), od_out)
                elif sub3 == 1:
                    next_x = val
                elif sub3 == 2:
                    next_y = val
                elif sub3 == 3:
                    pass
                elif sub3 == 4:
                    apply_dir(val, out_base, min(out_cnt, 8))
                elif sub3 == 5:
                    next_pc = val & 0x7F
                elif sub3 == 6:
                    out["sm_lc_tx_en"] = True
                    out["sm_lc_tx_bit"] = val & 1
                else:
                    out["sm_crc_feed_en"] = True
                    out["sm_crc_feed_bit"] = val & 1
                if autopull and osr_cnt_next >= pull_thresh and len(self.tx_fifo) > 0:
                    tb = self.tx_fifo.pop(0)
                    next_osr = ((tb << 8) if out_msb else tb) & 0xFFFF
                    next_osr_cnt = 0

        elif op == 4:  # PUSH / PULL
            if not ((pay >> 7) & 1):  # PUSH
                if not ((pay >> 6) & 1) or self.isr_cnt >= push_thresh:
                    if len(self.rx_fifo) == 4:
                        if (pay >> 5) & 1:
                            will_stall = True
                            next_pc = self.pc
                    else:
                        if pay & 2:
                            b = (self.isr >> 8) & 0xFF if (pay & 1) else (self.isr & 0xFF)
                        else:
                            b = (self.isr & 0xFF) if in_msb else ((self.isr >> 8) & 0xFF)
                        self.rx_fifo.append(b)
                        next_isr = 0
                        next_isr_cnt = 0
            else:  # PULL
                if not ((pay >> 6) & 1) or self.osr_cnt >= pull_thresh:
                    if len(self.tx_fifo) == 0:
                        if (pay >> 5) & 1:
                            will_stall = True
                            next_pc = self.pc
                        else:
                            next_osr = self.x
                            next_osr_cnt = 0
                    else:
                        tb = self.tx_fifo.pop(0)
                        if pay & 2:
                            if pay & 1:
                                next_osr = ((tb << 8) | (self.osr & 0xFF)) & 0xFFFF
                            else:
                                next_osr = ((self.osr & 0xFF00) | tb) & 0xFFFF
                        else:
                            next_osr = ((tb << 8) if out_msb else tb) & 0xFFFF
                        next_osr_cnt = 0

        elif op == 5:  # MOV
            s_idx = pay & 7
            if s_idx == 0:
                sv = in_bus_rot
            elif s_idx == 1:
                sv = self.x
            elif s_idx == 2:
                sv = self.y
            elif s_idx == 3:
                sv = 0
            elif s_idx == 4:
                sv = self.status_word(aux, in_bus)
            elif s_idx == 5:
                sv = self.isr
            elif s_idx == 6:
                sv = self.osr
            else:
                if aux_rd_sel == 0:
                    sv = (aux.crc_final & 0xFFFF) if aux else 0
                elif aux_rd_sel == 1:
                    sv = ((aux.crc_final >> 16) & 0xFFFF) if aux else 0
                elif aux_rd_sel == 2:
                    sv = aux.status_word(in_bus) if aux else 0
                else:
                    sv = 0
            m_op = (pay >> 3) & 3
            if m_op == 0:
                mv = sv
            elif m_op == 1:
                mv = (~sv) & 0xFFFF
            elif m_op == 2:
                mv = _bitrev16(sv)
            else:
                mv = (((sv & 0xFF) << 8) | ((sv >> 8) & 0xFF)) & 0xFFFF
            if sub3 == 0:
                apply_pin(mv, out_base, min(out_cnt, 8), od_out)
            elif sub3 == 1:
                next_x = mv
            elif sub3 == 2:
                next_y = mv
            elif sub3 == 3:
                next_ret = pc_inc
                next_pc = mv & 0x7F
            elif sub3 == 4:
                next_pc = mv & 0x7F
            elif sub3 == 5:
                next_isr = mv
                next_isr_cnt = 0
            elif sub3 == 6:
                next_osr = mv
                next_osr_cnt = 0
            else:
                apply_dir(mv, out_base, min(out_cnt, 8))

        elif op == 6:  # IRQ / RET / AUX
            if not ((pay >> 7) & 1):
                if arg5 & 0x10:
                    next_pc = self.ret_pc
                else:
                    mode = (pay >> 5) & 3
                    if mode == 0:
                        out["irq_set"] |= 1 << (arg5 & 7)
                    elif mode == 1:
                        out["irq_clr"] |= 1 << (arg5 & 7)
                    else:
                        if (irq_in >> (arg5 & 7)) & 1:
                            will_stall = True
                            next_pc = self.pc
            else:
                mode = (pay >> 5) & 3
                if mode == 0:
                    c = arg5 & 0xF
                    if c == 0:
                        out["sm_crc_rst"] = True
                    elif c == 1:
                        out["sm_lc_rst"] = True
                    elif c == 2:
                        out["sm_dpll_rst"] = True
                    elif c == 3:
                        out["sm_dpll_clr_tick"] = True
                    elif c == 4:
                        out["sm_lc_tx_next_en"] = True
                    elif c == 5:
                        out["sm_lc_rx_en"] = True
                    elif c == 6:
                        next_isr = (aux.crc_final & 0xFFFF) if aux else 0
                        next_isr_cnt = 0
                    elif c == 7:
                        next_isr = ((aux.crc_final >> 16) & 0xFFFF) if aux else 0
                        next_isr_cnt = 0
                    elif c == 8:
                        next_osr = (aux.crc_final & 0xFFFF) if aux else 0
                        next_osr_cnt = 0
                    elif c == 9:
                        next_osr = ((aux.crc_final >> 16) & 0xFFFF) if aux else 0
                        next_osr_cnt = 0
                elif mode == 1:
                    next_mc = (next_mc & ~(3 << 5)) | ((arg5 & 3) << 5)
                elif mode == 2:
                    tb = aux.tx_bit if aux else 0
                    apply_pin(tb, out_base, 1, od_out)
                    if diff_en:
                        apply_pin(tb ^ 1, (out_base + 1) & 15, 1, od_out)
                else:
                    next_mc = (next_mc & ~(3 << 7)) | ((arg5 & 3) << 7)

        else:  # SET
            if sub3 == 0:
                apply_pin(arg5, set_base, min(set_cnt, 5), od_set)
            elif sub3 == 1:
                next_x = arg5
            elif sub3 == 2:
                next_y = arg5
            elif sub3 == 4:
                apply_dir(arg5, set_base, min(set_cnt, 5))
            elif sub3 == 5:
                next_x = ((self.x << 5) | arg5) & 0xFFFF
            elif sub3 == 6:
                next_y = ((self.y << 5) | arg5) & 0xFFFF
            elif sub3 == 7:
                next_mc = (next_mc & ~(3 << 3)) | ((arg5 & 3) << 3)

        if not will_stall and side_cnt != 0:
            apply_pin(instr_side, side_base, side_cnt, od_side)

        self.pc = next_pc
        self.ret_pc = next_ret
        self.osr = next_osr
        self.isr = next_isr
        self.x = next_x
        self.y = next_y
        self.osr_cnt = next_osr_cnt
        self.isr_cnt = next_isr_cnt
        self.out_val = next_ov
        self.out_oe = next_oe
        self.modectrl = next_mc
        self.stalled = 1 if will_stall else 0
        if not will_stall:
            self.delay_cnt = instr_delay
        return out


class ProtocolEmulatorModel:
    """Full chip cycle-accurate golden model."""

    def __init__(self, imem_depth: int = IMEM_DEPTH):
        self.imem_depth = imem_depth
        self.imem = [0] * imem_depth
        self.ir = [0] * 4
        self.ir_pc = [0] * 4
        self.ir_valid = [False] * 4
        self.imem_rr = 0
        self.sm = [SMEngine() for _ in range(4)]
        self.aux = [AuxUnit() for _ in range(2)]
        self.sm_en = 0
        self.irq = 0
        self.pin_owner_lo = 0
        self.pin_owner_hi = 0
        self.ui_q = 0
        self.ui_s = 0
        self.uio_q = 0
        self.uio_s = 0

    def reset(self) -> None:
        for s in self.sm:
            s.reset()
        for a in self.aux:
            a.reset()
        self.sm_en = 0
        self.irq = 0
        self.pin_owner_lo = 0
        self.pin_owner_hi = 0
        self.ui_q = self.ui_s = 0
        self.uio_q = self.uio_s = 0
        self.ir = [0] * 4
        self.ir_pc = [0] * 4
        self.ir_valid = [False] * 4
        self.imem_rr = 0

    @property
    def in_bus(self) -> int:
        return ((self.uio_s & 0xFF) << 8) | (self.ui_s & 0xFF)

    def outputs(self) -> tuple[int, int, int]:
        uo = 0
        uio_out = 0
        uio_oe = 0
        for p in range(8):
            ow = (self.pin_owner_lo >> (p * 2)) & 3
            if (self.sm[ow].out_val >> p) & 1:
                uo |= 1 << p
        for p in range(8):
            ow = (self.pin_owner_hi >> (p * 2)) & 3
            if (self.sm[ow].out_val >> (p + 8)) & 1:
                uio_out |= 1 << p
            if (self.sm[ow].out_oe >> p) & 1:
                uio_oe |= 1 << p
        return uo, uio_out, uio_oe

    def load_words(self, words: List[int], base: int = 0) -> None:
        for i, w in enumerate(words):
            self.imem[(base + i) % self.imem_depth] = w & 0xFFFF
        self.ir_valid = [False] * 4

    def tick(self, ui_in: int = 0, uio_in: int = 0, step_mask: int = 0) -> tuple[int, int, int]:
        in_bus = self.in_bus
        cfg_en = self.ui_s & 1

        # Single-port IMEM round-robin fetch arbitration (matches src/project.v)
        sm_ir_ready = [
            self.ir_valid[i] and (self.ir_pc[i] == self.sm[i].pc)
            for i in range(4)
        ]
        sm_need_ir = [
            bool((((self.sm_en | step_mask) >> i) & 1) and not sm_ir_ready[i])
            for i in range(4)
        ]
        grant_sm = None
        for k in range(4):
            cand = (self.imem_rr + k) & 3
            if sm_need_ir[cand]:
                grant_sm = cand
                break

        # Determine AUX ownership (priority SM0 > SM1 > SM2 > SM3)
        aux_owner = [None, None]
        for s_idx in range(4):
            asel = self.sm[s_idx].aux_sel
            if asel in (1, 2) and aux_owner[asel - 1] is None:
                aux_owner[asel - 1] = s_idx

        # Evaluate SMs against current in_bus, irq, aux, and registered IR
        sm_outs = []
        for s_idx in range(4):
            s = self.sm[s_idx]
            asel = s.aux_sel
            a_ref = self.aux[asel - 1] if asel in (1, 2) else None
            o = s.eval_and_commit(
                instr=self.ir[s_idx],
                sm_en=bool(((self.sm_en >> s_idx) & 1) and not cfg_en),
                sm_step=bool((step_mask >> s_idx) & 1),
                ir_ready=sm_ir_ready[s_idx],
                in_bus=in_bus,
                irq_in=self.irq,
                aux=a_ref,
            )
            sm_outs.append(o)

        # Commit single-port IMEM fetch into winning SM's 1-entry IR cache
        if not cfg_en and grant_sm is not None:
            fetch_addr = self.sm[grant_sm].pc
            self.ir[grant_sm] = self.imem[fetch_addr]
            self.ir_pc[grant_sm] = fetch_addr
            self.ir_valid[grant_sm] = True
            self.imem_rr = (grant_sm + 1) & 3

        # Step AUX units using winning SM commands
        for a_idx in range(2):
            ow = aux_owner[a_idx]
            if ow is not None:
                aux_kw = {k: v for k, v in sm_outs[ow].items() if k.startswith("sm_")}
                self.aux[a_idx].step(in_bus=in_bus, **aux_kw)
            else:
                self.aux[a_idx].step(in_bus=in_bus)

        # Update IRQ bus
        all_set = 0
        all_clr = 0
        for o in sm_outs:
            all_set |= o["irq_set"]
            all_clr |= o["irq_clr"]
        self.irq = ((self.irq & ~all_clr) | all_set) & 0xFF

        # 2-flop input syncs advance on posedge clk
        self.ui_s = self.ui_q
        self.ui_q = ui_in & 0xFF
        self.uio_s = self.uio_q
        self.uio_q = uio_in & 0xFF
        return self.outputs()
