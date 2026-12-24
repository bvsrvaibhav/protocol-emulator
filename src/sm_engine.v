/*
 * Copyright (c) 2026 Sriram Vaibhav
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Single PIO-style programmable protocol engine (SM) with:
//   - 16-bit instruction execution with delay/sideset ([12:8])
//   - Hardware wrap loop (wrap_bot..wrap_top) + 1-deep call/return stack
//   - 12.4 fractional clock divider
//   - 16-bit OSR, ISR, X, Y registers
//   - 4 x 8-bit TX FIFO and 4 x 8-bit RX FIFO (auto-aligned for MSB/LSB modes)
//   - Per-group open-drain or push-pull output control across uo[7:0] / uio[7:0]
//   - Direct attachment to one shared protocol-agnostic AUX unit (CRC/LC/DPLL)

module sm_engine #(
    parameter IMEM_ADDR_W = 7
) (
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   sm_en,
    input  wire                   sm_rst_pulse,
    input  wire                   sm_step_pulse,

    // Shared instruction memory read port (via 1-entry registered IR cache in top)
    output wire [IMEM_ADDR_W-1:0] imem_addr,
    input  wire [15:0]            imem_rdata,
    input  wire                   ir_ready,

    // Host CSR interface
    input  wire                   csr_we,
    input  wire [3:0]             csr_addr,
    input  wire [15:0]            csr_wdata,
    output reg  [15:0]            csr_rdata,

    // Host FIFO interface
    input  wire                   tx_push_en,
    input  wire [7:0]             tx_push_data,
    input  wire                   rx_pop_en,
    output wire [15:0]            rx_pop_rdata,

    // Unified synced input bus {uio_in_s[7:0], ui_in_s[7:0]}
    input  wire [15:0]            in_bus,

    // Global 8-bit inter-engine IRQ bus
    input  wire [7:0]             irq_in,
    output reg  [7:0]             irq_set_mask,
    output reg  [7:0]             irq_clr_mask,

    // Attached AUX unit signals (muxed in top according to aux_sel)
    output wire [1:0]             aux_sel_out,
    input  wire [31:0]            aux_crc_final,
    input  wire                   aux_tx_bit,
    input  wire                   aux_rx_bit,
    input  wire                   aux_rx_valid,
    input  wire                   aux_stuff_pend,
    input  wire                   aux_tx_hold,
    input  wire                   aux_stuff_err,
    input  wire                   aux_se0,
    input  wire                   aux_dpll_tick,
    input  wire [15:0]            aux_status,
    output reg                    aux_crc_rst,
    output reg                    aux_crc_feed_en,
    output reg                    aux_crc_feed_bit,
    output reg                    aux_lc_rst,
    output reg                    aux_lc_tx_en,
    output reg                    aux_lc_tx_next_en,
    output reg                    aux_lc_tx_bit,
    output reg                    aux_lc_rx_en,
    output reg                    aux_dpll_rst,
    output reg                    aux_dpll_clr_tick,

    // Per-SM outputs (routed through global pin_owner crossbar in top)
    output wire [15:0]            out_val_bus,
    output wire [7:0]             out_oe_bus
);

  // CSR registers
  reg [IMEM_ADDR_W-1:0] wrap_bot;
  reg [IMEM_ADDR_W-1:0] wrap_top;
  reg [IMEM_ADDR_W-1:0] pg_base;
  reg [15:0]            clkdiv;
  reg [15:0]            pinctrl0;  // [3:0]out_base, [7:4]out_cnt, [11:8]set_base, [14:12]set_cnt
  reg [15:0]            pinctrl1;  // [3:0]in_base, [7:4]jmp_pin, [11:8]side_base, [13:12]side_cnt
  reg [15:0]            shiftctrl; // [0]out_msb, [1]in_msb, [2]autopull, [3]autopush,
                                   // [4]aux_crc_auto_in, [9:5]pull_th, [14:10]push_th, [15]aux_crc_auto_out
  reg [9:0]             modectrl;  // [2:0]od_mask, [4:3]aux_sel, [6:5]aux_cond_sel, [8:7]aux_rd_sel, [9]diff_en

  // Core state
  reg [IMEM_ADDR_W-1:0] pc;
  reg [IMEM_ADDR_W-1:0] ret_pc;
  reg [15:0]            osr;
  reg [15:0]            isr;
  reg [15:0]            x;
  reg [15:0]            y;
  reg [4:0]             osr_cnt;
  reg [4:0]             isr_cnt;
  reg [4:0]             delay_cnt;
  reg [15:0]            div_acc;
  reg                   stalled_r;

  // Per-SM pad registers: 0..7 = uo_out, 8..15 = uio
  reg [15:0]            out_val;
  reg [7:0]             out_oe;

  // 4 x 8-bit TX FIFO
  reg [7:0]             tx_mem0, tx_mem1, tx_mem2, tx_mem3;
  reg [1:0]             tx_wp, tx_rp;
  reg [2:0]             tx_cnt;

  // 4 x 8-bit RX FIFO
  reg [7:0]             rx_mem0, rx_mem1, rx_mem2, rx_mem3;
  reg [1:0]             rx_wp, rx_rp;
  reg [2:0]             rx_cnt;

  wire tx_empty = (tx_cnt == 3'd0);
  wire tx_full  = (tx_cnt == 3'd4);
  wire rx_empty = (rx_cnt == 3'd0);
  wire rx_full  = (rx_cnt == 3'd4);

  reg [7:0] tx_head;
  reg [7:0] rx_head;
  always @(*) begin
    case (tx_rp)
      2'd0:    tx_head = tx_mem0;
      2'd1:    tx_head = tx_mem1;
      2'd2:    tx_head = tx_mem2;
      default: tx_head = tx_mem3;
    endcase
    case (rx_rp)
      2'd0:    rx_head = rx_mem0;
      2'd1:    rx_head = rx_mem1;
      2'd2:    rx_head = rx_mem2;
      default: rx_head = rx_mem3;
    endcase
  end

  assign rx_pop_rdata = {5'b00000, rx_cnt, rx_head};
  assign imem_addr    = pc;
  assign out_val_bus  = out_val;
  assign out_oe_bus   = out_oe;
  assign aux_sel_out  = modectrl[4:3];

  // Decoded CSR fields
  wire [3:0] out_base  = pinctrl0[3:0];
  wire [3:0] out_cnt   = pinctrl0[7:4];
  wire [3:0] set_base  = pinctrl0[11:8];
  wire [2:0] set_cnt   = pinctrl0[14:12];
  wire [3:0] in_base   = pinctrl1[3:0];
  wire [3:0] jmp_pin   = pinctrl1[7:4];
  wire [3:0] side_base = pinctrl1[11:8];
  wire [1:0] side_cnt  = pinctrl1[13:12];

  wire       out_msb         = shiftctrl[0];
  wire       in_msb          = shiftctrl[1];
  wire       autopull        = shiftctrl[2];
  wire       autopush        = shiftctrl[3];
  wire       aux_crc_auto_in = shiftctrl[4];
  wire [4:0] pull_th_raw     = shiftctrl[9:5];
  wire [4:0] push_th_raw     = shiftctrl[14:10];
  wire       aux_crc_auto_out= shiftctrl[15];
  wire [4:0] pull_thresh     = (pull_th_raw == 5'd0) ? 5'd16 : pull_th_raw;
  wire [4:0] push_thresh     = (push_th_raw == 5'd0) ? 5'd16 : push_th_raw;

  wire       od_out       = modectrl[0];
  wire       od_set       = modectrl[1];
  wire       od_side      = modectrl[2];
  wire [1:0] aux_cond_sel = modectrl[6:5];
  wire [1:0] aux_rd_sel   = modectrl[8:7];
  wire       diff_en      = modectrl[9];

  // Status word
  wire [15:0] status_word = {
      aux_stuff_err, aux_se0, aux_rx_valid, aux_stuff_pend,
      stalled_r, rx_empty, tx_empty, rx_full, tx_full,
      rx_cnt, 1'b0, tx_cnt
  };

  // Combinational CSR reads
  always @(*) begin
    case (csr_addr)
      4'h0:    csr_rdata = {1'b0, wrap_top, 1'b0, wrap_bot};
      4'h1:    csr_rdata = {1'b0, pc, 1'b0, pg_base};
      4'h2:    csr_rdata = clkdiv;
      4'h3:    csr_rdata = pinctrl0;
      4'h4:    csr_rdata = pinctrl1;
      4'h5:    csr_rdata = shiftctrl;
      4'h6:    csr_rdata = {6'b000000, modectrl};
      4'h7:    csr_rdata = status_word;
      4'h8:    csr_rdata = x;
      4'h9:    csr_rdata = y;
      4'hA:    csr_rdata = osr;
      4'hB:    csr_rdata = isr;
      4'hC:    csr_rdata = out_val;
      4'hD:    csr_rdata = {8'h00, out_oe};
      default: csr_rdata = 16'h0000;
    endcase
  end

  // Fractional clock divider (period = clkdiv / 16, clamped >= 1.0)
  wire [15:0] clkdiv_eff = (clkdiv < 16'h0010) ? 16'h0010 : clkdiv;
  wire        div_fire   = (clkdiv_eff == 16'h0010) || (div_acc < 16'h0010);
  wire        need_fetch = (delay_cnt == 5'd0) && !ir_ready;
  wire        exec_tick  = (sm_step_pulse || (sm_en && div_fire)) && !need_fetch;

  // Instruction decode
  wire [2:0]  op       = imem_rdata[15:13];
  wire [4:0]  ds       = imem_rdata[12:8];
  wire [7:0]  pay      = imem_rdata[7:0];
  wire [2:0]  sub3     = pay[7:5];
  wire [4:0]  arg5     = pay[4:0];
  wire [4:0]  cnt_eff  = (arg5 == 5'd0) ? 5'd16 : arg5;
  wire [15:0] cnt_mask = (arg5 == 5'd0) ? 16'hFFFF : ((16'd1 << arg5) - 16'd1);

  reg [4:0] instr_delay;
  reg [1:0] instr_side;
  always @(*) begin
    case (side_cnt)
      2'd1: begin
        instr_side  = {1'b0, ds[4]};
        instr_delay = {1'b0, ds[3:0]};
      end
      2'd2: begin
        instr_side  = ds[4:3];
        instr_delay = {2'b00, ds[2:0]};
      end
      default: begin
        instr_side  = 2'b00;
        instr_delay = ds;
      end
    endcase
  end

  // AUX condition select for JMP AUX_COND
  reg aux_cond_bit;
  always @(*) begin
    case (aux_cond_sel)
      2'd0:    aux_cond_bit = aux_tx_hold; // stuff_pending OR Manchester 2nd half-bit
      2'd1:    aux_cond_bit = aux_rx_valid;
      2'd2:    aux_cond_bit = aux_se0;
      default: aux_cond_bit = (osr_cnt < pull_thresh);
    endcase
  end

  // AUX register read mux for MOV src=7
  reg [15:0] aux_rd_val;
  always @(*) begin
    case (aux_rd_sel)
      2'd0:    aux_rd_val = aux_crc_final[15:0];
      2'd1:    aux_rd_val = aux_crc_final[31:16];
      2'd2:    aux_rd_val = aux_status;
      default: aux_rd_val = 16'h0000;
    endcase
  end

  // Bit-reverse helpers (16-bit and byte-level)
  function [15:0] bitrev16(input [15:0] v);
    integer k;
    begin
      for (k = 0; k < 16; k = k + 1)
        bitrev16[k] = v[15 - k];
    end
  endfunction

  // Pin group write helpers computed combinationally into next_out_val/next_out_oe
  // Helper: apply a group write at base (0..15) of count (0..8) with optional open-drain
  reg [15:0] shift_out_val;
  reg [15:0] shift_out_osr;
  always @(*) begin
    if (out_msb) begin
      shift_out_val = (osr >> (5'd16 - cnt_eff)) & cnt_mask;
      shift_out_osr = osr << cnt_eff;
    end else begin
      shift_out_val = osr & cnt_mask;
      shift_out_osr = osr >> cnt_eff;
    end
  end

  wire [15:0] in_bus_rot = ({in_bus, in_bus} >> in_base);
  reg  [15:0] shift_in_raw;
  always @(*) begin
    case (sub3)
      3'd0:    shift_in_raw = in_bus_rot & cnt_mask;
      3'd1:    shift_in_raw = x & cnt_mask;
      3'd2:    shift_in_raw = y & cnt_mask;
      3'd3:    shift_in_raw = 16'h0000;
      3'd4:    shift_in_raw = isr & cnt_mask;
      3'd5:    shift_in_raw = osr & cnt_mask;
      3'd6:    shift_in_raw = {15'b0, aux_rx_bit} & cnt_mask;
      default: shift_in_raw = aux_crc_final[15:0] & cnt_mask;
    endcase
  end

  wire [15:0] shift_in_isr = in_msb
      ? ((isr << cnt_eff) | shift_in_raw)
      : ((isr >> cnt_eff) | (shift_in_raw << (5'd16 - cnt_eff)));

  wire [4:0]  osr_cnt_next = (({1'b0, osr_cnt} + {1'b0, cnt_eff}) >= 6'd16) ? 5'd16 : (osr_cnt + cnt_eff);
  wire [4:0]  isr_cnt_next = (({1'b0, isr_cnt} + {1'b0, cnt_eff}) >= 6'd16) ? 5'd16 : (isr_cnt + cnt_eff);

  // MOV source + op
  reg [15:0] mov_src_val;
  reg [15:0] mov_val;
  always @(*) begin
    case (pay[2:0])
      3'd0:    mov_src_val = in_bus_rot;
      3'd1:    mov_src_val = x;
      3'd2:    mov_src_val = y;
      3'd3:    mov_src_val = 16'h0000;
      3'd4:    mov_src_val = status_word;
      3'd5:    mov_src_val = isr;
      3'd6:    mov_src_val = osr;
      default: mov_src_val = aux_rd_val;
    endcase
  end

  always @(*) begin
    case (pay[4:3])
      2'd0:    mov_val = mov_src_val;
      2'd1:    mov_val = ~mov_src_val;
      2'd2:    mov_val = bitrev16(mov_src_val);
      default: mov_val = {mov_src_val[7:0], mov_src_val[15:8]};
    endcase
  end

  // Wrap-next PC helper
  wire [IMEM_ADDR_W-1:0] pc_inc = (pc == wrap_top) ? wrap_bot : (pc + {{(IMEM_ADDR_W-1){1'b0}}, 1'b1});
  wire [IMEM_ADDR_W-1:0] pg_target = pg_base + {{(IMEM_ADDR_W-5){1'b0}}, arg5};

  // Combinational next-state computation for execution cycle
  reg                    do_exec;
  reg                    will_stall;
  reg                    sm_tx_pop;
  reg                    sm_rx_push;
  reg [7:0]              sm_rx_push_byte;
  reg [IMEM_ADDR_W-1:0]  next_pc;
  reg [IMEM_ADDR_W-1:0]  next_ret_pc;
  reg [15:0]             next_osr, next_isr, next_x, next_y;
  reg [4:0]              next_osr_cnt, next_isr_cnt;
  reg [15:0]             next_out_val;
  reg [7:0]              next_out_oe;
  reg [9:0]              next_modectrl;

  // WAIT condition check
  wire wait_pol = pay[7];
  wire [1:0] wait_src = pay[6:5];
  reg wait_sample;
  always @(*) begin
    case (wait_src)
      2'd0:    wait_sample = in_bus[arg5[3:0]];
      2'd1:    wait_sample = in_bus[(in_base + arg5[3:0]) & 4'hF];
      2'd2:    wait_sample = irq_in[arg5[2:0]];
      default: begin
        case (arg5[1:0])
          2'd0:    wait_sample = aux_dpll_tick;
          2'd1:    wait_sample = aux_se0;
          2'd2:    wait_sample = aux_stuff_pend;
          default: wait_sample = aux_rx_valid;
        endcase
      end
    endcase
  end

  integer i;
  integer idx_tmp;

  always @(*) begin
    do_exec          = exec_tick && (delay_cnt == 5'd0);
    will_stall       = 1'b0;
    sm_tx_pop        = 1'b0;
    sm_rx_push       = 1'b0;
    sm_rx_push_byte  = 8'h00;
    next_pc          = pc;
    next_ret_pc      = ret_pc;
    next_osr         = osr;
    next_isr         = isr;
    next_x           = x;
    next_y           = y;
    next_osr_cnt     = osr_cnt;
    next_isr_cnt     = isr_cnt;
    next_out_val     = out_val;
    next_out_oe      = out_oe;
    next_modectrl    = modectrl;
    irq_set_mask     = 8'h00;
    irq_clr_mask     = 8'h00;
    aux_crc_rst      = 1'b0;
    aux_crc_feed_en  = 1'b0;
    aux_crc_feed_bit = 1'b0;
    aux_lc_rst       = 1'b0;
    aux_lc_tx_en     = 1'b0;
    aux_lc_tx_next_en= 1'b0;
    aux_lc_tx_bit    = 1'b0;
    aux_lc_rx_en     = 1'b0;
    aux_dpll_rst     = 1'b0;
    aux_dpll_clr_tick= 1'b0;

    if (do_exec) begin
      next_pc = pc_inc;
      case (op)
        3'b000: begin // JMP
          case (sub3)
            3'd0: next_pc = pg_target;
            3'd1: if (x == 16'd0) next_pc = pg_target;
            3'd2: begin
              if (x != 16'd0) begin
                next_x  = x - 16'd1;
                next_pc = pg_target;
              end
            end
            3'd3: if (y == 16'd0) next_pc = pg_target;
            3'd4: begin
              if (y != 16'd0) begin
                next_y  = y - 16'd1;
                next_pc = pg_target;
              end
            end
            3'd5: if (x != y) next_pc = pg_target;
            3'd6: if (in_bus[jmp_pin]) next_pc = pg_target;
            default: if (aux_cond_bit) next_pc = pg_target;
          endcase
        end

        3'b001: begin // WAIT
          if (wait_sample != wait_pol) begin
            will_stall = 1'b1;
            next_pc    = pc;
          end else begin
            if (wait_src == 2'd2 && arg5[4] && wait_pol) begin
              irq_clr_mask[arg5[2:0]] = 1'b1;
            end
            if (wait_src == 2'd3 && arg5[1:0] == 2'd0 && wait_pol) begin
              aux_dpll_clr_tick = 1'b1;
            end
          end
        end

        3'b010: begin // IN
          if (autopush && (isr_cnt_next >= push_thresh) && rx_full) begin
            will_stall = 1'b1;
            next_pc    = pc;
          end else begin
            next_isr     = shift_in_isr;
            next_isr_cnt = isr_cnt_next;
            if (aux_crc_auto_in && (cnt_eff == 5'd1)) begin
              aux_crc_feed_en  = 1'b1;
              aux_crc_feed_bit = shift_in_raw[0];
            end
            if (autopush && (isr_cnt_next >= push_thresh)) begin
              sm_rx_push      = 1'b1;
              sm_rx_push_byte = in_msb ? shift_in_isr[7:0] : shift_in_isr[15:8];
              next_isr        = 16'h0000;
              next_isr_cnt    = 5'd0;
            end
          end
        end

        3'b011: begin // OUT
          if (autopull && (osr_cnt >= pull_thresh) && tx_empty) begin
            will_stall = 1'b1;
            next_pc    = pc;
          end else begin
            next_osr     = shift_out_osr;
            next_osr_cnt = osr_cnt_next;
            if (aux_crc_auto_out && (cnt_eff == 5'd1)) begin
              aux_crc_feed_en  = 1'b1;
              aux_crc_feed_bit = shift_out_val[0];
            end
            case (sub3)
              3'd0: begin // OUT PINS
                for (i = 0; i < 8; i = i + 1) begin
                  if (i < out_cnt) begin
                    idx_tmp = (out_base + i) & 15;
                    if (od_out && (idx_tmp >= 8)) begin
                      next_out_val[idx_tmp]     = 1'b0;
                      next_out_oe[idx_tmp - 8]  = ~shift_out_val[i];
                    end else begin
                      next_out_val[idx_tmp]     = shift_out_val[i];
                    end
                  end
                end
              end
              3'd1: next_x = shift_out_val;
              3'd2: next_y = shift_out_val;
              3'd3: ; // NULL
              3'd4: begin // OUT PINDIRS
                for (i = 0; i < 8; i = i + 1) begin
                  if (i < out_cnt) begin
                    idx_tmp = (out_base + i) & 15;
                    if (idx_tmp >= 8) next_out_oe[idx_tmp - 8] = shift_out_val[i];
                  end
                end
              end
              3'd5: next_pc = shift_out_val[IMEM_ADDR_W-1:0];
              3'd6: begin // OUT AUX_TX
                aux_lc_tx_en  = 1'b1;
                aux_lc_tx_bit = shift_out_val[0];
              end
              default: begin // OUT AUX_CRC
                aux_crc_feed_en  = 1'b1;
                aux_crc_feed_bit = shift_out_val[0];
              end
            endcase
            // Auto-pull if threshold reached after shift
            if (autopull && (osr_cnt_next >= pull_thresh) && !tx_empty) begin
              sm_tx_pop    = 1'b1;
              next_osr     = out_msb ? {tx_head, 8'h00} : {8'h00, tx_head};
              next_osr_cnt = 5'd0;
            end
          end
        end

        3'b100: begin // PUSH / PULL
          if (!pay[7]) begin // PUSH
            if (!pay[6] || (isr_cnt >= push_thresh)) begin
              if (rx_full) begin
                if (pay[5]) begin
                  will_stall = 1'b1;
                  next_pc    = pc;
                end
              end else begin
                sm_rx_push = 1'b1;
                if (pay[1]) sm_rx_push_byte = pay[0] ? isr[15:8] : isr[7:0];
                else        sm_rx_push_byte = in_msb ? isr[7:0]  : isr[15:8];
                next_isr     = 16'h0000;
                next_isr_cnt = 5'd0;
              end
            end
          end else begin // PULL
            if (!pay[6] || (osr_cnt >= pull_thresh)) begin
              if (tx_empty) begin
                if (pay[5]) begin
                  will_stall = 1'b1;
                  next_pc    = pc;
                end else begin
                  next_osr     = x;
                  next_osr_cnt = 5'd0;
                end
              end else begin
                sm_tx_pop = 1'b1;
                if (pay[1]) begin
                  if (pay[0]) next_osr = {tx_head, osr[7:0]};
                  else        next_osr = {osr[15:8], tx_head};
                end else begin
                  next_osr = out_msb ? {tx_head, 8'h00} : {8'h00, tx_head};
                end
                next_osr_cnt = 5'd0;
              end
            end
          end
        end

        3'b101: begin // MOV
          case (sub3)
            3'd0: begin // MOV PINS
              for (i = 0; i < 8; i = i + 1) begin
                if (i < out_cnt) begin
                  idx_tmp = (out_base + i) & 15;
                  if (od_out && (idx_tmp >= 8)) begin
                    next_out_val[idx_tmp]    = 1'b0;
                    next_out_oe[idx_tmp - 8] = ~mov_val[i];
                  end else begin
                    next_out_val[idx_tmp]    = mov_val[i];
                  end
                end
              end
            end
            3'd1: next_x = mov_val;
            3'd2: next_y = mov_val;
            3'd3: begin // CALL
              next_ret_pc = pc_inc;
              next_pc     = mov_val[IMEM_ADDR_W-1:0];
            end
            3'd4: next_pc = mov_val[IMEM_ADDR_W-1:0];
            3'd5: begin next_isr = mov_val; next_isr_cnt = 5'd0; end
            3'd6: begin next_osr = mov_val; next_osr_cnt = 5'd0; end
            default: begin // PINDIRS
              for (i = 0; i < 8; i = i + 1) begin
                if (i < out_cnt) begin
                  idx_tmp = (out_base + i) & 15;
                  if (idx_tmp >= 8) next_out_oe[idx_tmp - 8] = mov_val[i];
                end
              end
            end
          endcase
        end

        3'b110: begin // IRQ / AUX
          if (!pay[7]) begin // IRQ / RET
            if (arg5[4]) begin
              next_pc = ret_pc; // RET from 1-deep call stack
            end else begin
              case (pay[6:5])
                2'd0: irq_set_mask[arg5[2:0]] = 1'b1; // IRQ SET
                2'd1: irq_clr_mask[arg5[2:0]] = 1'b1; // IRQ CLEAR
                default: begin                        // IRQ WAIT (stall until flag == 0)
                  if (irq_in[arg5[2:0]]) begin
                    will_stall = 1'b1;
                    next_pc    = pc;
                  end
                end
              endcase
            end
          end else begin // AUX commands
            case (pay[6:5])
              2'd0: begin
                case (arg5[3:0])
                  4'd0: aux_crc_rst       = 1'b1;
                  4'd1: aux_lc_rst        = 1'b1;
                  4'd2: aux_dpll_rst      = 1'b1;
                  4'd3: aux_dpll_clr_tick = 1'b1;
                  4'd4: aux_lc_tx_next_en = 1'b1;
                  4'd5: aux_lc_rx_en      = 1'b1;
                  4'd6: begin next_isr = aux_crc_final[15:0];  next_isr_cnt = 5'd0; end
                  4'd7: begin next_isr = aux_crc_final[31:16]; next_isr_cnt = 5'd0; end
                  4'd8: begin next_osr = aux_crc_final[15:0];  next_osr_cnt = 5'd0; end
                  4'd9: begin next_osr = aux_crc_final[31:16]; next_osr_cnt = 5'd0; end
                  default: ;
                endcase
              end
              2'd1: next_modectrl[6:5] = arg5[1:0]; // select aux_cond_sel
              2'd2: begin // Drive out_base from aux_tx_bit (differential if diff_en)
                idx_tmp = out_base & 15;
                if (od_out && (idx_tmp >= 8)) begin
                  next_out_val[idx_tmp]    = 1'b0;
                  next_out_oe[idx_tmp - 8] = ~aux_tx_bit;
                end else begin
                  next_out_val[idx_tmp]    = aux_tx_bit;
                end
                if (diff_en) begin
                  idx_tmp = (out_base + 4'd1) & 15;
                  if (od_out && (idx_tmp >= 8)) begin
                    next_out_val[idx_tmp]    = 1'b0;
                    next_out_oe[idx_tmp - 8] = aux_tx_bit;
                  end else begin
                    next_out_val[idx_tmp]    = ~aux_tx_bit;
                  end
                end
              end
              default: next_modectrl[8:7] = arg5[1:0]; // select aux_rd_sel
            endcase
          end
        end

        default: begin // SET
          case (sub3)
            3'd0: begin // SET PINS
              for (i = 0; i < 5; i = i + 1) begin
                if (i < set_cnt) begin
                  idx_tmp = (set_base + i) & 15;
                  if (od_set && (idx_tmp >= 8)) begin
                    next_out_val[idx_tmp]    = 1'b0;
                    next_out_oe[idx_tmp - 8] = ~arg5[i];
                  end else begin
                    next_out_val[idx_tmp]    = arg5[i];
                  end
                end
              end
            end
            3'd1: next_x = {11'b0, arg5};
            3'd2: next_y = {11'b0, arg5};
            3'd3: ; // reserved
            3'd4: begin // SET PINDIRS
              for (i = 0; i < 5; i = i + 1) begin
                if (i < set_cnt) begin
                  idx_tmp = (set_base + i) & 15;
                  if (idx_tmp >= 8) next_out_oe[idx_tmp - 8] = arg5[i];
                end
              end
            end
            3'd5: next_x = {x[10:0], arg5};
            3'd6: next_y = {y[10:0], arg5};
            default: next_modectrl[4:3] = arg5[1:0]; // dynamic AUX_SEL
          endcase
        end
      endcase

      // Sideset commits on non-stalled instruction execution
      if (!will_stall && (side_cnt != 2'd0)) begin
        for (i = 0; i < 2; i = i + 1) begin
          if (i < side_cnt) begin
            idx_tmp = (side_base + i) & 15;
            if (od_side && (idx_tmp >= 8)) begin
              next_out_val[idx_tmp]    = 1'b0;
              next_out_oe[idx_tmp - 8] = ~instr_side[i];
            end else begin
              next_out_val[idx_tmp]    = instr_side[i];
            end
          end
        end
      end
    end
  end

  // Wait-IRQ-set special case: when IRQ flag was set by this instruction wait, keep pc
  // (handled above by will_stall=1 and next_pc=pc).

  always @(posedge clk) begin
    if (!rst_n || sm_rst_pulse) begin
      wrap_bot  <= {IMEM_ADDR_W{1'b0}};
      wrap_top  <= {IMEM_ADDR_W{1'b1}};
      pg_base   <= {IMEM_ADDR_W{1'b0}};
      clkdiv    <= 16'h0010;
      pinctrl0  <= 16'h1010; // out_cnt=1, set_cnt=1, base=0
      pinctrl1  <= 16'h0000;
      shiftctrl <= 16'h2100; // push_thresh=8, pull_thresh=8, LSB-first
      modectrl  <= 10'h000;
      pc        <= {IMEM_ADDR_W{1'b0}};
      ret_pc    <= {IMEM_ADDR_W{1'b0}};
      osr       <= 16'h0000;
      isr       <= 16'h0000;
      x         <= 16'h0000;
      y         <= 16'h0000;
      osr_cnt   <= 5'd0;
      isr_cnt   <= 5'd0;
      delay_cnt <= 5'd0;
      div_acc   <= 16'h0000;
      stalled_r <= 1'b0;
      out_val   <= 16'h0000;
      out_oe    <= 8'h00;
      tx_wp     <= 2'd0;
      tx_rp     <= 2'd0;
      tx_cnt    <= 3'd0;
      rx_wp     <= 2'd0;
      rx_rp     <= 2'd0;
      rx_cnt    <= 3'd0;
      tx_mem0   <= 8'h00; tx_mem1 <= 8'h00; tx_mem2 <= 8'h00; tx_mem3 <= 8'h00;
      rx_mem0   <= 8'h00; rx_mem1 <= 8'h00; rx_mem2 <= 8'h00; rx_mem3 <= 8'h00;
    end else begin
      // Fractional divider accumulator (freeze if stalled waiting for IMEM fetch)
      if (sm_en && !sm_step_pulse && !(div_fire && need_fetch)) begin
        if (clkdiv_eff == 16'h0010) begin
          div_acc <= 16'h0000;
        end else if (div_acc < 16'h0010) begin
          div_acc <= div_acc + clkdiv_eff - 16'h0010;
        end else begin
          div_acc <= div_acc - 16'h0010;
        end
      end

      // Execution step (delay_cnt counts down even during background IR prefetch)
      if (delay_cnt != 5'd0) begin
        if (sm_step_pulse || (sm_en && div_fire)) begin
          delay_cnt <= delay_cnt - 5'd1;
          stalled_r <= 1'b0;
        end
      end else if (exec_tick) begin
        pc        <= next_pc;
        ret_pc    <= next_ret_pc;
        osr       <= next_osr;
        isr       <= next_isr;
        x         <= next_x;
        y         <= next_y;
        osr_cnt   <= next_osr_cnt;
        isr_cnt   <= next_isr_cnt;
        out_val   <= next_out_val;
        out_oe    <= next_out_oe;
        modectrl  <= next_modectrl;
        stalled_r <= will_stall;
        if (!will_stall) delay_cnt <= instr_delay;
      end

      // TX FIFO push (host) & pop (SM)
      if (tx_push_en && !tx_full) begin
        case (tx_wp)
          2'd0:    tx_mem0 <= tx_push_data;
          2'd1:    tx_mem1 <= tx_push_data;
          2'd2:    tx_mem2 <= tx_push_data;
          default: tx_mem3 <= tx_push_data;
        endcase
        tx_wp <= tx_wp + 2'd1;
      end
      if (sm_tx_pop && !tx_empty) begin
        tx_rp <= tx_rp + 2'd1;
      end
      case ({tx_push_en && !tx_full, sm_tx_pop && !tx_empty})
        2'b10: tx_cnt <= tx_cnt + 3'd1;
        2'b01: tx_cnt <= tx_cnt - 3'd1;
        default: ;
      endcase

      // RX FIFO push (SM) & pop (host)
      if (sm_rx_push && !rx_full) begin
        case (rx_wp)
          2'd0:    rx_mem0 <= sm_rx_push_byte;
          2'd1:    rx_mem1 <= sm_rx_push_byte;
          2'd2:    rx_mem2 <= sm_rx_push_byte;
          default: rx_mem3 <= sm_rx_push_byte;
        endcase
        rx_wp <= rx_wp + 2'd1;
      end
      if (rx_pop_en && !rx_empty) begin
        rx_rp <= rx_rp + 2'd1;
      end
      case ({sm_rx_push && !rx_full, rx_pop_en && !rx_empty})
        2'b10: rx_cnt <= rx_cnt + 3'd1;
        2'b01: rx_cnt <= rx_cnt - 3'd1;
        default: ;
      endcase

      // Host CSR writes take precedence over idle defaults
      if (csr_we) begin
        case (csr_addr)
          4'h0: begin
            wrap_bot <= csr_wdata[IMEM_ADDR_W-1:0];
            wrap_top <= csr_wdata[8+IMEM_ADDR_W-1:8];
          end
          4'h1: begin
            pg_base <= csr_wdata[IMEM_ADDR_W-1:0];
            if (csr_wdata[15]) begin
              pc        <= csr_wdata[8+IMEM_ADDR_W-1:8];
              ret_pc    <= csr_wdata[IMEM_ADDR_W-1:0];
              delay_cnt <= 5'd0;
              stalled_r <= 1'b0;
            end
          end
          4'h2: clkdiv    <= csr_wdata;
          4'h3: pinctrl0  <= csr_wdata;
          4'h4: pinctrl1  <= csr_wdata;
          4'h5: shiftctrl <= csr_wdata;
          4'h6: modectrl  <= csr_wdata[9:0];
          4'h8: x         <= csr_wdata;
          4'h9: y         <= csr_wdata;
          4'hA: begin osr <= csr_wdata; osr_cnt <= 5'd0; end
          4'hB: begin isr <= csr_wdata; isr_cnt <= 5'd0; end
          4'hC: out_val   <= csr_wdata;
          4'hD: out_oe    <= csr_wdata[7:0];
          default: ;
        endcase
      end
    end
  end

endmodule
