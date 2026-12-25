# SPDX-License-Identifier: Apache-2.0
"""Reference host-MCU SPI loader helpers for Protocol Emulator v2.

Drives the single-clock synchronous 32-bit SPI config/debug frame on:
  ui_in[0]  = cfg_en
  ui_in[1]  = cfg_sck  (sampled through 2-flop sync; hold >= 3 clk cycles per edge)
  ui_in[2]  = cfg_mosi
  uo_out[7] = cfg_miso
"""

from __future__ import annotations
from typing import Dict, List

from tools.asm import (
    CMD_AUX_RD, CMD_AUX_WR, CMD_GLB_RD, CMD_GLB_WR,
    CMD_ID_RD, CMD_IMEM_RD, CMD_IMEM_WR, CMD_RX_POP,
    CMD_SM_RD, CMD_SM_WR, CMD_TX_PUSH,
    GLB_OWNER_HI, GLB_OWNER_LO, GLB_SM_CTRL,
)


def encode_frame(cmd: int, addr: int, wdata: int = 0) -> int:
    return ((cmd & 0xFF) << 24) | ((addr & 0xFF) << 16) | (wdata & 0xFFFF)


async def cocotb_spi_xfer(dut, cmd: int, addr: int, wdata: int = 0, half_clks: int = 4, drop_wait: bool = True) -> int:
    """Perform one 32-bit config SPI transaction on a cocotb DUT."""
    from cocotb.triggers import ClockCycles

    frame = encode_frame(cmd, addr, wdata)
    base_ui = int(dut.ui_in.value) & ~0b111
    dut.ui_in.value = base_ui | 0b001  # cfg_en=1, sck=0, mosi=0
    await ClockCycles(dut.clk, half_clks)

    rdata = 0
    for i in range(31, -1, -1):
        mosi = (frame >> i) & 1
        dut.ui_in.value = base_ui | 0b001 | (mosi << 2)
        await ClockCycles(dut.clk, half_clks)
        dut.ui_in.value = base_ui | 0b011 | (mosi << 2)  # sck=1
        await ClockCycles(dut.clk, half_clks)
        if i <= 15:
            bit = (int(dut.uo_out.value) >> 7) & 1
            rdata = (rdata << 1) | bit
        dut.ui_in.value = base_ui | 0b001 | (mosi << 2)  # sck=0
        await ClockCycles(dut.clk, half_clks)

    dut.ui_in.value = base_ui  # drop cfg_en
    if drop_wait:
        await ClockCycles(dut.clk, half_clks)
    return rdata


class CocotbHost:
    """High-level register/FIFO/IMEM driver over cocotb_spi_xfer."""

    def __init__(self, dut, half_clks: int = 4):
        self.dut = dut
        self.half_clks = half_clks

    async def xfer(self, cmd: int, addr: int, wdata: int = 0, drop_wait: bool = True) -> int:
        return await cocotb_spi_xfer(self.dut, cmd, addr, wdata, self.half_clks, drop_wait=drop_wait)

    async def read_id(self) -> tuple[int, int, int]:
        return (
            await self.xfer(CMD_ID_RD, 0),
            await self.xfer(CMD_ID_RD, 1),
            await self.xfer(CMD_ID_RD, 2),
        )

    async def write_imem(self, addr: int, word: int) -> None:
        await self.xfer(CMD_IMEM_WR, addr & 0x7F, word & 0xFFFF)

    async def read_imem(self, addr: int) -> int:
        return await self.xfer(CMD_IMEM_RD, addr & 0x7F, 0)

    async def load_program(self, words: List[int], base: int = 0, verify: bool = False) -> None:
        for i, w in enumerate(words):
            await self.write_imem(base + i, w)
        if verify:
            for i, w in enumerate(words):
                got = await self.read_imem(base + i)
                assert got == (w & 0xFFFF), f"IMEM[{base+i}] mismatch: wrote 0x{w:04x}, read 0x{got:04x}"

    async def write_sm(self, sm: int, reg: int, val: int) -> None:
        await self.xfer(CMD_SM_WR, ((sm & 3) << 6) | (reg & 0xF), val)

    async def read_sm(self, sm: int, reg: int) -> int:
        return await self.xfer(CMD_SM_RD, ((sm & 3) << 6) | (reg & 0xF), 0)

    async def write_aux(self, aux: int, reg: int, val: int) -> None:
        await self.xfer(CMD_AUX_WR, ((aux & 1) << 7) | (reg & 0xF), val)

    async def read_aux(self, aux: int, reg: int) -> int:
        return await self.xfer(CMD_AUX_RD, ((aux & 1) << 7) | (reg & 0xF), 0)

    async def write_glb(self, reg: int, val: int) -> None:
        await self.xfer(CMD_GLB_WR, reg & 0xF, val)

    async def read_glb(self, reg: int) -> int:
        return await self.xfer(CMD_GLB_RD, reg & 0xF, 0)

    async def push_tx(self, sm: int, byte: int) -> None:
        await self.xfer(CMD_TX_PUSH, sm & 3, byte & 0xFF)

    async def pop_rx(self, sm: int) -> tuple[int, int]:
        val = await self.xfer(CMD_RX_POP, sm & 3, 0)
        return (val >> 8) & 0x7, val & 0xFF

    async def set_pin_owners(self, uo_owners: Dict[int, int] = None, uio_owners: Dict[int, int] = None) -> None:
        lo = 0
        for pin, sm in (uo_owners or {}).items():
            lo |= (sm & 3) << (pin * 2)
        hi = 0
        for pin, sm in (uio_owners or {}).items():
            hi |= (sm & 3) << (pin * 2)
        if uo_owners is not None:
            await self.write_glb(GLB_OWNER_LO, lo)
        if uio_owners is not None:
            await self.write_glb(GLB_OWNER_HI, hi)

    async def set_en(self, mask: int, rst_mask: int = 0, step_mask: int = 0, drop_wait: bool = True) -> None:
        await self.write_glb_dw(GLB_SM_CTRL, (mask & 0xF) | ((rst_mask & 0xF) << 4) | ((step_mask & 0xF) << 8), drop_wait=drop_wait)

    async def write_glb_dw(self, reg: int, val: int, drop_wait: bool = True) -> None:
        await self.xfer(CMD_GLB_WR, reg & 0xF, val, drop_wait=drop_wait)
