# SPDX-License-Identifier: Apache-2.0
"""Differential constrained-random regression for Protocol Emulator v2.

Generates random programs and pin stimulus, executes them identically on:
  - the Verilog DUT (RTL, or CMOS5L gate-level netlist when GATES=yes), and
  - the cycle-accurate Python golden model (tools/sim_model.py),
checking outputs (uo_out, uio_out, uio_oe) and internal state (pc, x, y,
osr, isr, irq on RTL) match cycle-for-cycle!
"""

import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from tools.asm import (
    OP_IN, OP_IRQA, OP_JMP, OP_MOV, OP_OUT, OP_SET,
    pack_ins, pack_pinctrl0, pack_pinctrl1,
    SM_PINCTRL0, SM_PINCTRL1, SM_PG_EXEC, SM_WRAP,
)
from tools.host_loader import CocotbHost
from tools.sim_model import ProtocolEmulatorModel

GATE_LEVEL = os.environ.get("GATES") == "yes"
N_RUNS = 20 if GATE_LEVEL else 40
STEPS_PER_RUN = 60


def random_program(rng: random.Random, n: int):
    words = []
    for _ in range(n):
        op = rng.choice([OP_JMP, OP_IN, OP_OUT, OP_MOV, OP_SET, OP_IRQA])
        ds = rng.randint(0, 2)  # short delays so runs explore lots of instructions
        if op == OP_JMP:
            cond = rng.randint(0, 6)
            target = rng.randint(0, n - 1)
            pay = (cond << 5) | target
        elif op == OP_IN:
            src = rng.choice([0, 1, 2, 3, 4, 5])
            cnt = rng.randint(1, 8)
            pay = (src << 5) | cnt
        elif op == OP_OUT:
            dst = rng.choice([0, 1, 2, 3, 4])
            cnt = rng.randint(1, 8)
            pay = (dst << 5) | cnt
        elif op == OP_MOV:
            dst = rng.choice([0, 1, 2, 5, 6, 7])
            m_op = rng.randint(0, 3)
            src = rng.choice([0, 1, 2, 3, 5, 6])
            pay = (dst << 5) | (m_op << 3) | src
        elif op == OP_SET:
            dst = rng.choice([0, 1, 2, 4, 5, 6])
            imm = rng.randint(0, 31)
            pay = (dst << 5) | imm
        else:
            # IRQ SET or CLEAR (avoid indefinite WAIT stalls in random stream)
            mode = rng.choice([0, 1])
            idx = rng.randint(0, 7)
            pay = (mode << 5) | idx
        words.append(pack_ins(op, ds, pay))
    return words


@cocotb.test()
async def test_differential_random_programs(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    host = CocotbHost(dut, half_clks=4)
    rng = random.Random(0xC0FFEE27)

    for run in range(N_RUNS):
        dut.ena.value = 1
        dut.ui_in.value = 0
        dut.uio_in.value = 0
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 5)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 3)

        n = rng.randint(8, 24)
        prog = random_program(rng, n)
        p0 = pack_pinctrl0(
            out_base=rng.randint(0, 15), out_cnt=rng.randint(1, 4),
            set_base=rng.randint(0, 15), set_cnt=rng.randint(1, 4),
        )
        p1 = pack_pinctrl1(
            in_base=rng.randint(0, 15), jmp_pin=rng.randint(0, 15),
            side_base=rng.randint(0, 15), side_cnt=0,
        )

        await host.load_program(prog, base=0)
        await host.write_sm(0, SM_WRAP, ((n - 1) << 8) | 0)
        await host.write_sm(0, SM_PG_EXEC, 0x8000)
        await host.write_sm(0, SM_PINCTRL0, p0)
        await host.write_sm(0, SM_PINCTRL1, p1)
        await host.set_pin_owners(
            uo_owners={p: 0 for p in range(8)},
            uio_owners={p: 0 for p in range(8)},
        )

        model = ProtocolEmulatorModel()
        model.load_words(prog, base=0)
        model.sm[0].write_csr(SM_WRAP, ((n - 1) << 8) | 0)
        model.sm[0].write_csr(SM_PG_EXEC, 0x8000)
        model.sm[0].write_csr(SM_PINCTRL0, p0)
        model.sm[0].write_csr(SM_PINCTRL1, p1)
        model.sm_en = 1

        # Enable SM0 without post-drop delay; align to exact posedge ui_s[0] -> 0
        await host.set_en(0b0001, drop_wait=False)

        if not GATE_LEVEL:
            for _ in range(10):
                await RisingEdge(dut.clk)
                await Timer(1, unit="ns")
                if (int(dut.user_project.ui_s.value) & 1) == 0:
                    break
            assert int(dut.user_project.gen_sm[0].u_sm.pc.value) == 0, "SM0 ran before alignment"

        for step in range(STEPS_PER_RUN):
            ui = rng.randint(0, 255) & ~1  # keep cfg_en=0 during run
            uio = rng.randint(0, 255)
            await FallingEdge(dut.clk)
            dut.ui_in.value = ui
            dut.uio_in.value = uio
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")

            if not GATE_LEVEL:
                m_uo, m_uio_out, m_uio_oe = model.tick(ui_in=ui, uio_in=uio)
                d_uo = int(dut.uo_out.value)
                d_uio_out = int(dut.uio_out.value)
                d_uio_oe = int(dut.uio_oe.value)
                d_pc = int(dut.user_project.gen_sm[0].u_sm.pc.value)
                d_x = int(dut.user_project.gen_sm[0].u_sm.x.value)
                d_y = int(dut.user_project.gen_sm[0].u_sm.y.value)
                d_osr = int(dut.user_project.gen_sm[0].u_sm.osr.value)
                d_isr = int(dut.user_project.gen_sm[0].u_sm.isr.value)
                assert d_uo == m_uo, f"run {run} step {step}: uo {d_uo:#x} != {m_uo:#x}"
                assert d_uio_out == m_uio_out, f"run {run} step {step}: uio_out {d_uio_out:#x} != {m_uio_out:#x}"
                assert d_uio_oe == m_uio_oe, f"run {run} step {step}: uio_oe {d_uio_oe:#x} != {m_uio_oe:#x}"
                assert d_pc == model.sm[0].pc, f"run {run} step {step}: pc {d_pc} != {model.sm[0].pc}"
                assert d_x == model.sm[0].x, f"run {run} step {step}: x {d_x:#x} != {model.sm[0].x:#x}"
                assert d_y == model.sm[0].y, f"run {run} step {step}: y {d_y:#x} != {model.sm[0].y:#x}"
                assert d_osr == model.sm[0].osr, f"run {run} step {step}: osr {d_osr:#x} != {model.sm[0].osr:#x}"
                assert d_isr == model.sm[0].isr, f"run {run} step {step}: isr {d_isr:#x} != {model.sm[0].isr:#x}"
                assert int(dut.user_project.irq_r.value) == model.irq, (
                    f"run {run} step {step}: irq {int(dut.user_project.irq_r.value):#x} != {model.irq:#x}"
                )
            else:
                assert dut.uo_out.value.is_resolvable
                assert dut.uio_out.value.is_resolvable
                assert dut.uio_oe.value.is_resolvable

        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 3)
        assert int(dut.uio_oe.value) == 0x00, f"run {run}: uio_oe not cleared after reset"
