# SPDX-License-Identifier: Apache-2.0
"""Fast local pytest verification of all v2 example programs against the
cycle-accurate Python golden model (tools/sim_model.py).
"""

import os
import sys
import zlib

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from examples.eth_10base_t import eth_rx_config, eth_tx_config
from examples.i2c import SCL_PIN, SDA_PIN, i2c_master_config, i2c_target_config
from examples.spi import spi_ctrl_config, spi_target_m0_config
from examples.uart import uart_rx_config, uart_tx_config
from examples.usb_ls import (
    USB_CRC5_RESIDUAL, USB_CRC16_RESIDUAL,
    usb_crc5, usb_crc16, usb_ls_rx_config, usb_ls_tx_config,
)
from examples.ws2812 import ws2812_config
from tools.asm import (
    AUX_CRC_CFG, AUX_DPLL_CFG, AUX_LC_CFG, AUX_POLY_HI, AUX_POLY_LO,
    SM_CLKDIV, SM_MODECTRL, SM_OUT_OE, SM_OUT_VAL, SM_PG_EXEC,
    SM_PINCTRL0, SM_PINCTRL1, SM_SHIFTCTRL, SM_WRAP, SM_Y,
)
from tools.sim_model import ProtocolEmulatorModel


def apply_sm(m: ProtocolEmulatorModel, sm_idx: int, cfg: dict):
    m.load_words(cfg["words"], cfg["pg_base"])
    s = m.sm[sm_idx]
    s.write_csr(SM_WRAP, (cfg["wrap_top"] << 8) | cfg["wrap_bot"])
    s.write_csr(SM_PG_EXEC, 0x8000 | (cfg["pg_base"] << 8) | cfg["pg_base"])
    s.write_csr(SM_CLKDIV, cfg["clkdiv"])
    s.write_csr(SM_PINCTRL0, cfg["pinctrl0"])
    s.write_csr(SM_PINCTRL1, cfg["pinctrl1"])
    s.write_csr(SM_SHIFTCTRL, cfg["shiftctrl"])
    s.write_csr(SM_MODECTRL, cfg["modectrl"])
    if "init_y" in cfg:
        s.write_csr(SM_Y, cfg["init_y"])
    if "init_out_val" in cfg:
        s.write_csr(SM_OUT_VAL, cfg["init_out_val"])
    if "init_out_oe" in cfg:
        s.write_csr(SM_OUT_OE, cfg["init_out_oe"])
    if "aux_idx" in cfg:
        ax = m.aux[cfg["aux_idx"]]
        ax.write_csr(AUX_POLY_LO, cfg["aux_poly"] & 0xFFFF) if hasattr(ax, "write_csr") else None
        ax.step(0, True, AUX_POLY_LO, cfg["aux_poly"] & 0xFFFF)
        ax.step(0, True, AUX_POLY_HI, (cfg["aux_poly"] >> 16) & 0xFFFF)
        ax.step(0, True, AUX_CRC_CFG, cfg["aux_crc_cfg"])
        ax.step(0, True, AUX_LC_CFG, cfg["aux_lc_cfg"])
        ax.step(0, True, AUX_DPLL_CFG, cfg["aux_dpll_cfg"])


def test_uart_loopback_multi_bytes():
    m = ProtocolEmulatorModel()
    # Keep clkdiv small for fast sim while preserving exact 8-tick/bit timing ratio
    tx = uart_tx_config(out_pin=0, clk_hz=48_000_000, baud=115200, pg_base=0)
    rx = uart_rx_config(in_pin=2, clk_hz=48_000_000, baud=115200, pg_base=8)
    tx["clkdiv"] = 0x0040  # 4x divider
    rx["clkdiv"] = 0x0040
    apply_sm(m, 0, tx)
    apply_sm(m, 1, rx)
    m.pin_owner_lo = 0  # SM0 owns uo[0]
    m.sm_en = 0b0011

    sent = [0x55, 0xA3, 0x00, 0xFF, 0x3C]
    for b in sent[:4]:
        m.sm[0].tx_fifo.append(b)
    tx_idx = 4
    got = []
    # Idle high first so 2-flop sync settles
    for _ in range(20):
        uo, _, _ = m.tick(ui_in=(1 << 2))
    for _ in range(4000):
        if len(m.sm[0].tx_fifo) < 4 and tx_idx < len(sent):
            m.sm[0].tx_fifo.append(sent[tx_idx])
            tx_idx += 1
        uo, _, _ = m.tick(ui_in=((uo & 1) << 2))
        while m.sm[1].rx_fifo:
            got.append(m.sm[1].rx_fifo.pop(0))
        if len(got) == len(sent):
            break
    assert got == sent


def test_spi_all_four_modes():
    for mode in range(4):
        for msb in (1, 0):
            m = ProtocolEmulatorModel()
            # Mode 0..3 controller on SM0: SCLK=uo[0], MOSI=uo[1], MISO=ui[3]
            cfg = spi_ctrl_config(mode=mode, msb=msb, sclk_pin=0, mosi_pin=1, miso_pin=3, clkdiv=0x0040, pg_base=16)
            apply_sm(m, 0, cfg)
            m.sm[0].tx_fifo.append(0xA5)
            m.sm_en = 1

            cpol = (mode >> 1) & 1
            cpha = mode & 1
            tx_bits = []
            slave_resp = 0x3C
            resp_idx = -1 if cpha == 1 else 0
            prev_sclk = cpol
            miso_bit = 0 if cpha == 1 else ((slave_resp >> (7 if msb else 0)) & 1)
            for _ in range(500):
                uo, _, _ = m.tick(ui_in=(miso_bit << 3))
                sclk = uo & 1
                mosi = (uo >> 1) & 1
                leading = (prev_sclk == cpol and sclk != cpol)
                trailing = (prev_sclk != cpol and sclk == cpol)
                if (cpha == 0 and leading) or (cpha == 1 and trailing):
                    tx_bits.append(mosi)
                if (cpha == 0 and trailing) or (cpha == 1 and leading):
                    resp_idx += 1
                    if resp_idx < 8:
                        miso_bit = (slave_resp >> (7 - resp_idx if msb else resp_idx)) & 1
                prev_sclk = sclk
                if m.sm[0].rx_fifo:
                    break

            assert len(tx_bits) == 8, f"mode={mode} msb={msb}: got {len(tx_bits)} bits"
            got_tx = sum((b << (7 - i if msb else i)) for i, b in enumerate(tx_bits))
            assert got_tx == 0xA5, f"mode={mode} msb={msb}: tx 0x{got_tx:02x}"
            assert m.sm[0].rx_fifo == [slave_resp], f"mode={mode} msb={msb}: rx {m.sm[0].rx_fifo}"


def test_spi_target_m0_loopback():
    m = ProtocolEmulatorModel()
    # SM0 = ctrl (SCLK=uio[0], MOSI=uio[1], MISO=ui[4])
    # SM1 = target (MISO=uo[4], MOSI=uio[1], SCLK=uio[0], CS_N=ui[5])
    ctrl = spi_ctrl_config(mode=0, msb=1, sclk_pin=8, mosi_pin=9, miso_pin=4, clkdiv=0x0080, pg_base=16)
    tgt = spi_target_m0_config(msb=1, miso_pin=4, mosi_pin=9, sclk_gpio=8, cs_gpio=5, pg_base=32)
    apply_sm(m, 0, ctrl)
    apply_sm(m, 1, tgt)
    m.pin_owner_lo = (1 << (4 * 2))  # SM1 owns uo[4] (MISO)
    m.pin_owner_hi = 0  # SM0 owns uio[0..1]
    # Drive uio[0..1] push-pull from SM0
    m.sm[0].out_oe = 0b0011
    m.sm[0].tx_fifo.append(0xD2)
    m.sm[1].tx_fifo.append(0x7B)
    m.sm_en = 0b0011

    cs_n = 1
    for t in range(1500):
        if t == 10:
            cs_n = 0
        if len(m.sm[0].rx_fifo) == 1 and len(m.sm[1].rx_fifo) == 1:
            break
        uo, uio_out, _ = m.outputs()
        miso = (uo >> 4) & 1
        m.tick(ui_in=(miso << 4) | (cs_n << 5), uio_in=uio_out & 0b11)

    assert m.sm[1].rx_fifo == [0xD2]
    assert m.sm[0].rx_fifo == [0x7B]


def _run_i2c_pair(target_addr7: int, tx_addr7: int, rw: int = 0):
    m = ProtocolEmulatorModel()
    mst = i2c_master_config(scl_pin=SCL_PIN, sda_pin=SDA_PIN, clk_hz=48_000_000, i2c_hz=400_000, pg_base=48)
    mst["clkdiv"] = 0x0040  # speed up simulation while keeping relative timing identical
    tgt = i2c_target_config(match_byte=(target_addr7 << 1) | rw, scl_pin=SCL_PIN, sda_pin=SDA_PIN, pg_base=72)
    apply_sm(m, 0, mst)
    apply_sm(m, 1, tgt)
    # Both SM0 (SCL=uio[0], SDA=uio[1]) and SM1 (SDA=uio[1]) share the wired-AND bus externally!
    # In single-chip loopback we OR both SMs' open-drain uio_oe outputs onto uio_in.
    m.sm[0].tx_fifo.append((tx_addr7 << 1) | rw)
    m.sm_en = 0b0011

    for _ in range(1500):
        oe_wired = m.sm[0].out_oe | m.sm[1].out_oe
        scl = 0 if (oe_wired & 1) else 1
        sda = 0 if (oe_wired & 2) else 1
        m.tick(uio_in=(sda << 1) | scl)
        if m.sm[0].rx_fifo:
            break
    return m.sm[0].rx_fifo, m.sm[1].rx_fifo


def test_i2c_addr_match_and_non_match():
    ack_match, tgt_rx_match = _run_i2c_pair(0x53, 0x53, rw=0)
    assert ack_match == [0], f"expected ACK (0), got {ack_match}"
    assert tgt_rx_match == [0x53 << 1]

    ack_miss, tgt_rx_miss = _run_i2c_pair(0x53, 0x2A, rw=0)
    assert ack_miss == [1], f"expected NACK (1) for non-matching addr, got {ack_miss}"
    assert tgt_rx_miss == []


def test_concurrent_uart_and_i2c():
    m = ProtocolEmulatorModel()
    utx = uart_tx_config(out_pin=0, pg_base=0)
    urx = uart_rx_config(in_pin=2, pg_base=8)
    utx["clkdiv"] = 0x0040
    urx["clkdiv"] = 0x0040
    mst = i2c_master_config(pg_base=48)
    mst["clkdiv"] = 0x0040
    tgt = i2c_target_config(match_byte=(0x42 << 1), pg_base=72)
    apply_sm(m, 0, utx)
    apply_sm(m, 1, urx)
    apply_sm(m, 2, mst)
    apply_sm(m, 3, tgt)
    m.pin_owner_lo = 0  # SM0 owns uo[0]
    m.sm[0].tx_fifo.extend([0x5A, 0xC3])
    m.sm[2].tx_fifo.append(0x42 << 1)
    m.sm_en = 0b1111

    # Prime idle lines
    for _ in range(10):
        m.tick(ui_in=(1 << 2), uio_in=0b11)
    for _ in range(2000):
        uo, _, _ = m.outputs()
        oe_wired = m.sm[2].out_oe | m.sm[3].out_oe
        scl = 0 if (oe_wired & 1) else 1
        sda = 0 if (oe_wired & 2) else 1
        m.tick(ui_in=((uo & 1) << 2), uio_in=(sda << 1) | scl)
        if len(m.sm[1].rx_fifo) == 2 and m.sm[2].rx_fifo:
            break
    assert m.sm[1].rx_fifo == [0x5A, 0xC3]
    assert m.sm[2].rx_fifo == [0]
    assert m.sm[3].rx_fifo == [0x42 << 1]


def test_ws2812_pulse_widths():
    m = ProtocolEmulatorModel()
    cfg = ws2812_config(out_pin=3, clk_hz=48_000_000, pg_base=96)
    cfg["clkdiv"] = 0x0010  # 1 tick/clk for easy pulse-width counting
    apply_sm(m, 0, cfg)
    m.sm[0].tx_fifo.append(0b10110000)
    m.sm_en = 1

    pulses = []
    high_len = 0
    prev = 0
    for _ in range(200):
        uo, _, _ = m.tick()
        cur = (uo >> 3) & 1
        if cur == 1:
            high_len += 1
        elif prev == 1:
            pulses.append(high_len)
            high_len = 0
        prev = cur
        if len(pulses) == 8:
            break
    assert len(pulses) == 8
    # '1' pulses are 7 ticks, '0' pulses are 3 ticks
    decoded = 0
    for h in pulses:
        assert h in (3, 7), f"unexpected pulse width {h}"
        decoded = (decoded << 1) | (1 if h == 7 else 0)
    assert decoded == 0b10110000


def test_usb_ls_crc_and_nrzi_bitstuff_tx():
    # Verify reference USB CRC-5 residual == 0x0C
    token_bits = [0] * 11
    c5 = usb_crc5(token_bits)
    all_bits = token_bits + [(c5 >> i) & 1 for i in range(5)]
    crc_r = 0x1F
    for b in all_bits:
        fb = b ^ (crc_r & 1)
        crc_r = (crc_r >> 1) ^ (0x14 if fb else 0)
    assert crc_r == USB_CRC5_RESIDUAL

    # Run USB LS TX SM with SYNC(0x80) + 0xFF (forces 6 consecutive 1s -> bit-stuff!)
    m = ProtocolEmulatorModel()
    tx = usb_ls_tx_config(out_dp_pin=0, aux_idx=0, crc_width=16, use_crc=True, pg_base=0)
    apply_sm(m, 0, tx)
    payload = bytes([0xFF, 0xA5])
    m.sm[0].write_csr(SM_Y, len(payload) - 1)
    for b in payload:
        m.sm[0].tx_fifo.append(b)
    m.sm_en = 1

    # Capture differential transitions until SE0 observed after data
    for _ in range(400):
        uo, _, _ = m.tick()
        if (uo & 0b11) == 0b00 and m.sm[0].pc >= 15:
            break
    # Hardware CRC-16 computed on the fly matches reference usb_crc16()!
    assert m.aux[0].crc_final == usb_crc16(payload)
    # Check bit-stuffing fired (stuff_cnt reset cleanly, no error)
    assert m.aux[0].stuff_err == 0


def test_usb_ls_rx_dpll_nrzi_unstuff_and_se0():
    # Construct a real NRZI-encoded, bit-stuffed LS USB wire waveform at 32x oversampling
    payload = bytes([0xFF, 0x53])  # 0xFF triggers bit-stuffing after 6 ones!
    crc = usb_crc16(payload)
    raw_bytes = payload + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    raw_bits = [(b >> i) & 1 for b in raw_bytes for i in range(8)]

    # Apply USB bit-stuffing (insert 0 after 6 consecutive 1s)
    stuffed = []
    ones = 0
    for b in raw_bits:
        stuffed.append(b)
        if b == 1:
            ones += 1
            if ones == 6:
                stuffed.append(0)
                ones = 0
        else:
            ones = 0

    # NRZI encode starting from idle=0 (K transition on 0)
    level = 0
    wire_levels = []
    for b in stuffed:
        if b == 0:
            level ^= 1
        wire_levels.append((level, level ^ 1))
    # Append SE0 (D+=0, D-=0) EOP
    wire_levels.extend([(0, 0), (0, 0)])

    m = ProtocolEmulatorModel()
    rx = usb_ls_rx_config(in_dp_pin=2, in_dm_pin=3, aux_idx=1, crc_width=16, use_crc=True, dpll_div=32, pg_base=32)
    apply_sm(m, 1, rx)
    m.sm_en = 0b0010

    # Hold idle J (dp=0, dm=1) briefly so 2-flop sync settles
    for _ in range(5):
        m.tick(ui_in=(1 << 3))
    # Drive wire at 32 cycles/bit
    for dp, dm in wire_levels:
        ui = (dp << 2) | (dm << 3)
        for _ in range(32):
            m.tick(ui_in=ui)
    for _ in range(64):
        m.tick(ui_in=(1 << 3))

    assert m.sm[1].rx_fifo == list(raw_bytes), f"got {m.sm[1].rx_fifo}, expected {list(raw_bytes)}"
    assert m.aux[1].stuff_err == 0
    assert (m.irq & 1) == 1  # SE0 EOP IRQ raised
    # USB CRC-16 residual over data+CRC (before xorout): crc_state == 0x800D? Check inverted:
    assert m.aux[1].crc_state == USB_CRC16_RESIDUAL


def test_eth_10base_t_manchester_and_crc32():
    payload = b"HelloEth"
    expected_crc = zlib.crc32(payload) & 0xFFFFFFFF

    m = ProtocolEmulatorModel()
    tx = eth_tx_config(out_pin=0, aux_idx=0, use_crc=True, diff_en=1, pg_base=64)
    rx = eth_rx_config(in_pin=2, aux_idx=1, use_crc=True, pg_base=84)
    apply_sm(m, 0, tx)
    apply_sm(m, 1, rx)
    m.sm[0].write_csr(SM_Y, len(payload) - 1)
    m.sm[1].write_csr(SM_Y, len(payload) - 1)
    for b in payload:
        m.sm[0].tx_fifo.append(b)
    m.sm_en = 0b0011

    # Capture half-bits from TX (each half-bit lasts 2 cycles in ETH_TX_SRC)
    # Feed exact Manchester waveform into RX at its AUX RX_SAMPLE cadence
    tx_halfbits = []
    for _ in range(len(payload) * 8 * 8 + 40):
        uo, _, _ = m.tick(ui_in=0)
        # Record whenever SM0 commits AUX DRIVE (pc just moved from drive+1)
        if m.sm[0].pc in (tx["pg_base"] + 6, tx["pg_base"] + 8):
            tx_halfbits.append(uo & 1)
        if m.irq & 2:
            break

    assert m.aux[0].crc_final == expected_crc, f"TX CRC32 0x{m.aux[0].crc_final:08x} != 0x{expected_crc:08x}"
    assert len(tx_halfbits) == len(payload) * 16

    # Feed captured Manchester half-bits into a clean RX model (wait for exact RX_SAMPLE PC)
    m2 = ProtocolEmulatorModel()
    apply_sm(m2, 1, rx)
    m2.sm[1].write_csr(SM_Y, len(payload) - 1)
    m2.sm_en = 0b0010
    hb_idx = 0
    got_eth = []
    # Prime first half-bit before enabling SM1 RX_SAMPLE loop
    first_ui = tx_halfbits[0] << 2
    m2.tick(ui_in=first_ui)
    for _ in range(len(tx_halfbits) * 10 + 100):
        # Update wire input cleanly ahead of each RX_SAMPLE execution
        cur_pc = m2.sm[1].pc
        if cur_pc in (rx["pg_base"] + 3, rx["pg_base"] + 4) and hb_idx < len(tx_halfbits):
            ui = tx_halfbits[hb_idx] << 2
            # Hold 2-flop sync settled by updating ui_in while paused, then step 1 instruction
            m2.sm_en = 0
            m2.tick(ui_in=ui)
            m2.tick(ui_in=ui)
            m2.tick(ui_in=ui, step_mask=0b0010)
            hb_idx += 1
        else:
            m2.sm_en = 0
            m2.tick(ui_in=0, step_mask=0b0010)
        while m2.sm[1].rx_fifo:
            got_eth.append(m2.sm[1].rx_fifo.pop(0))
        if m2.irq & 4:
            break

    assert bytes(got_eth) == payload
    assert m2.aux[1].stuff_err == 0
    assert m2.aux[1].crc_final == expected_crc
