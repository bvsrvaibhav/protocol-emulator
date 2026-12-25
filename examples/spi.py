# SPDX-License-Identifier: Apache-2.0
"""Full-duplex SPI controller (all 4 modes 0..3) and mode-0 target for v2."""

from tools.asm import assemble, pack_pinctrl0, pack_pinctrl1, pack_shiftctrl


def make_spi_ctrl_src(mode: int = 0) -> str:
    """mode: 0=(CPOL=0,CPHA=0), 1=(0,1), 2=(1,0), 3=(1,1).
    sideset bit 0 = SCLK, out_base = MOSI, in_base = MISO.
    """
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    idle = cpol
    active = cpol ^ 1
    if cpha == 0:
        return f"""
.sideset 1
loop:
    PULL             side {idle}
    SET  X, 7        side {idle}
bit:
    OUT  PINS, 1     side {idle}   [1]   ; drive MOSI while SCLK idle
    IN   PINS, 1     side {active} [1]   ; sample MISO on leading edge
    JMP  X--, bit    side {idle}         ; return SCLK idle (trailing edge)
    PUSH             side {idle}
"""
    return f"""
.sideset 1
loop:
    PULL             side {idle}
    SET  X, 7        side {idle}
bit:
    OUT  PINS, 1     side {active} [1]   ; drive MOSI on leading edge
    IN   PINS, 1     side {idle}   [1]   ; sample MISO on trailing edge
    JMP  X--, bit    side {idle}
    PUSH             side {idle}
"""


SPI_TARGET_M0_SRC = """
loop:
    PULL                         ; preload response byte into OSR
    SET  X, 7
    WAIT 0, GPIO, 12             ; wait CS_N (uio[4] = pin 12) low
bit:
    OUT  PINS, 1                 ; present MISO while SCLK low
    WAIT 1, GPIO, 8              ; wait SCLK (uio[0] = pin 8) rising edge
    IN   PINS, 1                 ; sample MOSI
    WAIT 0, GPIO, 8              ; wait SCLK falling edge
    JMP  X--, bit
    PUSH
    WAIT 1, GPIO, 12             ; wait CS_N high
"""


def spi_ctrl_config(
    mode: int = 0,
    msb: int = 1,
    sclk_pin: int = 0,
    mosi_pin: int = 1,
    miso_pin: int = 3,
    clkdiv: int = 0x0020,
    pg_base: int = 16,
):
    cpol = (mode >> 1) & 1
    words, _, side_cnt = assemble(make_spi_ctrl_src(mode), pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": clkdiv,
        "pinctrl0": pack_pinctrl0(out_base=mosi_pin, out_cnt=1, set_base=mosi_pin, set_cnt=1),
        "pinctrl1": pack_pinctrl1(in_base=miso_pin, jmp_pin=miso_pin, side_base=sclk_pin, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(out_msb=msb, in_msb=msb, pull_thresh=8, push_thresh=8),
        "modectrl": 0,
        "init_out_val": cpol << sclk_pin,
    }


def spi_target_m0_config(
    msb: int = 1,
    miso_pin: int = 4,
    mosi_pin: int = 1,
    sclk_gpio: int = 8,
    cs_gpio: int = 12,
    pg_base: int = 32,
):
    src = SPI_TARGET_M0_SRC.replace("GPIO, 8", f"GPIO, {sclk_gpio}").replace("GPIO, 12", f"GPIO, {cs_gpio}")
    words, _, side_cnt = assemble(src, pg_base=pg_base)
    return {
        "words": words,
        "pg_base": pg_base,
        "wrap_bot": pg_base,
        "wrap_top": pg_base + len(words) - 1,
        "clkdiv": 0x0010,
        "pinctrl0": pack_pinctrl0(out_base=miso_pin, out_cnt=1, set_base=miso_pin, set_cnt=1),
        "pinctrl1": pack_pinctrl1(in_base=mosi_pin, jmp_pin=cs_gpio, side_base=0, side_cnt=side_cnt),
        "shiftctrl": pack_shiftctrl(out_msb=msb, in_msb=msb, pull_thresh=8, push_thresh=8),
        "modectrl": 0,
        "init_out_val": 0,
    }
