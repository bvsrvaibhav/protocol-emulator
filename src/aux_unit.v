/*
 * Copyright (c) 2026 Sriram Vaibhav
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Protocol-agnostic hardware assist unit (AUX):
//   1. Programmable 1..32-bit CRC engine (reflected or MSB-first, arbitrary poly)
//   2. Line coder + bit-stuff/unstuff engine (NRZ / NRZI / Manchester)
//   3. Oversampling edge detector / DPLL clock recovery + differential SE0 detect
//
// All state runs synchronously on clk with active-low rst_n.

module aux_unit (
    input  wire        clk,
    input  wire        rst_n,

    // Synced 16-bit input bus: {uio_in_s[7:0], ui_in_s[7:0]}
    input  wire [15:0] in_bus,

    // Host CSR write/read interface
    input  wire        csr_we,
    input  wire [3:0]  csr_addr,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,

    // Assigned SM runtime interface
    input  wire        sm_crc_rst,
    input  wire        sm_crc_feed_en,
    input  wire        sm_crc_feed_bit,
    input  wire        sm_lc_rst,
    input  wire        sm_lc_tx_en,      // 1 = encode new data bit (sm_lc_tx_bit)
    input  wire        sm_lc_tx_next_en, // 1 = emit stuff bit or 2nd Manchester half-bit
    input  wire        sm_lc_tx_bit,
    input  wire        sm_lc_rx_en,      // 1 = sample dpll_pin_dp through line coder/unstuffer
    input  wire        sm_dpll_rst,
    input  wire        sm_dpll_clr_tick,

    // Runtime outputs back to SM(s)
    output wire [31:0] crc_final,
    output wire        tx_bit_out,
    output wire        rx_bit_out,
    output wire        rx_valid,
    output wire        stuff_pending,
    output wire        tx_hold,
    output wire        stuff_err,
    output wire        se0,
    output wire        dpll_tick,
    output wire        diff_en_out,
    output wire [15:0] status_word
);

  // CSR registers
  reg [31:0] crc_poly;
  reg [31:0] crc_state;
  reg [7:0]  crc_cfg;   // [4:0]=width (0=>32), [5]=refin, [6]=xor_inv, [7]=init_ones

  reg [8:0]  lc_cfg;    // [1:0]=mode (0=NRZ,1=NRZI,2=Manch), [2]=inv, [3]=idle,
                        // [4]=stuff_en, [7:5]=stuff_len, [8]=stuff_val
  reg [15:0] dpll_cfg;  // [5:0]=div, [9:6]=pin_dp, [13:10]=pin_dm, [14]=diff_en, [15]=dpll_en

  // Line coder / bit-stuff state
  reg        lc_prev;
  reg [2:0]  stuff_cnt;
  reg        stuff_pend_r;
  reg        stuff_err_r;
  reg        tx_bit_r;
  reg        rx_bit_r;
  reg        rx_valid_r;
  reg        tx_phase_r;
  reg        rx_phase_r;
  reg        rx_first_r;

  // DPLL state
  reg [5:0]  dpll_cnt;
  reg        dpll_dp_prev;
  reg        dpll_tick_r;

  // Decoded config fields
  wire [4:0] crc_w_raw    = crc_cfg[4:0];
  wire [5:0] crc_width    = (crc_w_raw == 5'd0) ? 6'd32 : {1'b0, crc_w_raw};
  wire       crc_refin    = crc_cfg[5];
  wire       crc_xor_inv  = crc_cfg[6];
  wire       crc_init_one = crc_cfg[7];

  wire [31:0] crc_mask = (crc_w_raw == 5'd0) ? 32'hFFFF_FFFF : ((32'd1 << crc_w_raw) - 32'd1);
  wire [5:0]  crc_msb_idx = crc_width - 6'd1;
  wire        crc_msb_bit = crc_state[crc_msb_idx[4:0]];

  wire        crc_fb_ref  = sm_crc_feed_bit ^ crc_state[0];
  wire        crc_fb_msb  = sm_crc_feed_bit ^ crc_msb_bit;
  wire [31:0] crc_next_ref = (crc_state >> 1) ^ (crc_fb_ref ? crc_poly : 32'd0);
  wire [31:0] crc_next_msb = ((crc_state << 1) ^ (crc_fb_msb ? crc_poly : 32'd0)) & crc_mask;
  wire [31:0] crc_rst_val  = crc_init_one ? crc_mask : 32'd0;

  assign crc_final = (crc_state ^ (crc_xor_inv ? crc_mask : 32'd0)) & crc_mask;

  wire [1:0] lc_mode   = lc_cfg[1:0];
  wire       lc_inv    = lc_cfg[2];
  wire       lc_idle   = lc_cfg[3];
  wire       stuff_en  = lc_cfg[4];
  wire [2:0] stuff_len = lc_cfg[7:5];
  wire       stuff_val = lc_cfg[8];

  wire [5:0] dpll_div     = dpll_cfg[5:0];
  wire [3:0] dpll_pin_dp  = dpll_cfg[9:6];
  wire [3:0] dpll_pin_dm  = dpll_cfg[13:10];
  wire       dpll_diff_en = dpll_cfg[14];
  wire       dpll_en      = dpll_cfg[15];

  wire raw_dp  = in_bus[dpll_pin_dp];
  wire raw_dm  = in_bus[dpll_pin_dm];
  wire se0_w   = dpll_diff_en & ~raw_dp & ~raw_dm;
  wire dp_edge = dpll_en & (raw_dp != dpll_dp_prev) & ~se0_w;

  // Next stuff counter helper for TX/RX
  wire [2:0] rx_nrzi_dec = {2'b00, (raw_dp == lc_prev) ? ~lc_inv : lc_inv};
  wire       rx_nrzi_bit = rx_nrzi_dec[0];
  wire [3:0] tx_cnt_inc  = {1'b0, stuff_cnt} + 4'd1;
  wire [3:0] stuff_len4  = {1'b0, stuff_len};

  assign tx_bit_out    = tx_bit_r;
  assign rx_bit_out    = rx_bit_r;
  assign rx_valid      = rx_valid_r;
  assign stuff_pending = stuff_pend_r;
  assign tx_hold       = stuff_pend_r | ((lc_mode == 2'd2) & tx_phase_r);
  assign stuff_err     = stuff_err_r;
  assign se0           = se0_w;
  assign dpll_tick     = dpll_tick_r;
  assign diff_en_out   = dpll_diff_en;

  assign status_word = {
      3'b000,
      rx_phase_r,
      tx_phase_r,
      stuff_cnt,
      lc_prev,
      rx_bit_r,
      tx_bit_r,
      dpll_tick_r,
      stuff_err_r,
      se0_w,
      rx_valid_r,
      stuff_pend_r
  };

  // Combinational CSR read mux
  always @(*) begin
    case (csr_addr)
      4'h0:    csr_rdata = crc_poly[15:0];
      4'h1:    csr_rdata = crc_poly[31:16];
      4'h2:    csr_rdata = crc_state[15:0];
      4'h3:    csr_rdata = crc_state[31:16];
      4'h4:    csr_rdata = {8'h00, crc_cfg};
      4'h5:    csr_rdata = crc_final[15:0];
      4'h6:    csr_rdata = crc_final[31:16];
      4'h7:    csr_rdata = {7'h00, lc_cfg};
      4'h8:    csr_rdata = dpll_cfg;
      4'h9:    csr_rdata = status_word;
      default: csr_rdata = 16'h0000;
    endcase
  end

  wire aux_cmd_crc_rst   = csr_we & (csr_addr == 4'hA) & csr_wdata[0];
  wire aux_cmd_lc_rst    = csr_we & (csr_addr == 4'hA) & csr_wdata[1];
  wire aux_cmd_dpll_rst  = csr_we & (csr_addr == 4'hA) & csr_wdata[2];
  wire aux_cmd_clr_tick  = csr_we & (csr_addr == 4'hA) & csr_wdata[3];
  wire aux_cmd_clr_serr  = csr_we & (csr_addr == 4'hA) & csr_wdata[4];

  always @(posedge clk) begin
    if (!rst_n) begin
      crc_poly     <= 32'hEDB8_8320; // Default: Ethernet CRC-32 reflected poly
      crc_state    <= 32'h0000_0000;
      crc_cfg      <= 8'hE0;         // width=32, refin=1, xor_inv=1, init_ones=1
      lc_cfg       <= 9'h000;
      dpll_cfg     <= 16'h0020;      // div=32, disabled
      lc_prev      <= 1'b0;
      stuff_cnt    <= 3'd0;
      stuff_pend_r <= 1'b0;
      stuff_err_r  <= 1'b0;
      tx_bit_r     <= 1'b0;
      rx_bit_r     <= 1'b0;
      rx_valid_r   <= 1'b0;
      tx_phase_r   <= 1'b0;
      rx_phase_r   <= 1'b0;
      rx_first_r   <= 1'b0;
      dpll_cnt     <= 6'd0;
      dpll_dp_prev <= 1'b0;
      dpll_tick_r  <= 1'b0;
    end else begin
      // Host CSR writes
      if (csr_we) begin
        case (csr_addr)
          4'h0: crc_poly[15:0]  <= csr_wdata;
          4'h1: crc_poly[31:16] <= csr_wdata;
          4'h2: crc_state[15:0] <= csr_wdata;
          4'h3: crc_state[31:16]<= csr_wdata;
          4'h4: crc_cfg         <= csr_wdata[7:0];
          4'h7: lc_cfg          <= csr_wdata[8:0];
          4'h8: dpll_cfg        <= csr_wdata;
          default: ;
        endcase
      end

      // CRC runtime operations
      if (sm_crc_rst || aux_cmd_crc_rst) begin
        crc_state <= crc_rst_val;
      end else if (sm_crc_feed_en) begin
        crc_state <= crc_refin ? crc_next_ref : crc_next_msb;
      end

      // Sticky stuff/Manchester error clear
      if (aux_cmd_clr_serr) begin
        stuff_err_r <= 1'b0;
      end

      // Line coder reset
      if (sm_lc_rst || aux_cmd_lc_rst) begin
        lc_prev      <= lc_idle;
        stuff_cnt    <= 3'd0;
        stuff_pend_r <= 1'b0;
        stuff_err_r  <= 1'b0;
        tx_bit_r     <= lc_idle;
        rx_bit_r     <= 1'b0;
        rx_valid_r   <= 1'b0;
        tx_phase_r   <= 1'b0;
        rx_phase_r   <= 1'b0;
        rx_first_r   <= 1'b0;
      end else if (sm_lc_tx_next_en) begin
        if (stuff_pend_r) begin
          // Forced inverted stuff bit (does not consume data bit)
          if (lc_mode == 2'd1) begin
            // NRZI: toggle on stuffed 0 (or hold if stuff_val==0 & ~inv)
            if (~stuff_val == lc_inv) begin
              tx_bit_r <= ~lc_prev;
              lc_prev  <= ~lc_prev;
            end else begin
              tx_bit_r <= lc_prev;
            end
          end else begin
            tx_bit_r <= ~stuff_val;
            lc_prev  <= ~stuff_val;
          end
          stuff_pend_r <= 1'b0;
          stuff_cnt    <= 3'd0;
        end else if (lc_mode == 2'd2 && tx_phase_r) begin
          // Second half-bit of Manchester symbol
          tx_bit_r   <= lc_prev ^ lc_inv;
          tx_phase_r <= 1'b0;
        end
      end else if (sm_lc_tx_en) begin
        if (lc_mode == 2'd0) begin
          // NRZ
          tx_bit_r <= sm_lc_tx_bit ^ lc_inv;
          lc_prev  <= sm_lc_tx_bit ^ lc_inv;
          if (stuff_en) begin
            if (sm_lc_tx_bit == stuff_val) begin
              if (tx_cnt_inc >= stuff_len4) begin
                stuff_pend_r <= 1'b1;
                stuff_cnt    <= 3'd0;
              end else begin
                stuff_cnt <= tx_cnt_inc[2:0];
              end
            end else begin
              stuff_cnt <= 3'd0;
            end
          end
        end else if (lc_mode == 2'd1) begin
          // NRZI: lc_inv=0 toggles on 0 (USB); lc_inv=1 toggles on 1
          if (sm_lc_tx_bit == lc_inv) begin
            tx_bit_r <= ~lc_prev;
            lc_prev  <= ~lc_prev;
          end else begin
            tx_bit_r <= lc_prev;
          end
          if (stuff_en) begin
            if (sm_lc_tx_bit == stuff_val) begin
              if (tx_cnt_inc >= stuff_len4) begin
                stuff_pend_r <= 1'b1;
                stuff_cnt    <= 3'd0;
              end else begin
                stuff_cnt <= tx_cnt_inc[2:0];
              end
            end else begin
              stuff_cnt <= 3'd0;
            end
          end
        end else begin
          // Manchester: first half-bit; store raw bit in lc_prev for 2nd half-bit
          tx_bit_r   <= (~sm_lc_tx_bit) ^ lc_inv;
          lc_prev    <= sm_lc_tx_bit;
          tx_phase_r <= 1'b1;
        end
      end else if (sm_lc_rx_en) begin
        if (lc_mode == 2'd0) begin
          // NRZ RX with optional bit-unstuffing
          lc_prev <= raw_dp;
          if (stuff_en && stuff_pend_r) begin
            if ((raw_dp ^ lc_inv) == stuff_val) stuff_err_r <= 1'b1;
            stuff_pend_r <= 1'b0;
            stuff_cnt    <= 3'd0;
            rx_valid_r   <= 1'b0;
          end else begin
            rx_bit_r   <= raw_dp ^ lc_inv;
            rx_valid_r <= 1'b1;
            if (stuff_en) begin
              if ((raw_dp ^ lc_inv) == stuff_val) begin
                if (tx_cnt_inc >= stuff_len4) begin
                  stuff_pend_r <= 1'b1;
                  stuff_cnt    <= 3'd0;
                end else begin
                  stuff_cnt <= tx_cnt_inc[2:0];
                end
              end else begin
                stuff_cnt <= 3'd0;
              end
            end
          end
        end else if (lc_mode == 2'd1) begin
          // NRZI RX with optional bit-unstuffing
          lc_prev <= raw_dp;
          if (stuff_en && stuff_pend_r) begin
            if (rx_nrzi_bit == stuff_val) stuff_err_r <= 1'b1;
            stuff_pend_r <= 1'b0;
            stuff_cnt    <= 3'd0;
            rx_valid_r   <= 1'b0;
          end else begin
            rx_bit_r   <= rx_nrzi_bit;
            rx_valid_r <= 1'b1;
            if (stuff_en) begin
              if (rx_nrzi_bit == stuff_val) begin
                if (tx_cnt_inc >= stuff_len4) begin
                  stuff_pend_r <= 1'b1;
                  stuff_cnt    <= 3'd0;
                end else begin
                  stuff_cnt <= tx_cnt_inc[2:0];
                end
              end else begin
                stuff_cnt <= 3'd0;
              end
            end
          end
        end else begin
          // Manchester RX: sample 1st half-bit, verify transition on 2nd half-bit
          if (!rx_phase_r) begin
            rx_first_r <= raw_dp;
            rx_phase_r <= 1'b1;
            rx_valid_r <= 1'b0;
          end else begin
            if (raw_dp == rx_first_r) stuff_err_r <= 1'b1;
            rx_bit_r   <= raw_dp ^ lc_inv;
            rx_phase_r <= 1'b0;
            rx_valid_r <= 1'b1;
          end
        end
      end

      // Oversampling edge detector / DPLL
      if (sm_dpll_rst || aux_cmd_dpll_rst) begin
        dpll_cnt     <= (dpll_div >> 1);
        dpll_dp_prev <= raw_dp;
        dpll_tick_r  <= 1'b0;
      end else if (dpll_en) begin
        dpll_dp_prev <= raw_dp;
        if (dp_edge) begin
          dpll_cnt <= (dpll_div > 6'd1) ? (dpll_div >> 1) : 6'd0;
          if (sm_dpll_clr_tick || aux_cmd_clr_tick) dpll_tick_r <= 1'b0;
        end else if (dpll_cnt == 6'd0) begin
          dpll_cnt    <= (dpll_div > 6'd0) ? (dpll_div - 6'd1) : 6'd0;
          dpll_tick_r <= 1'b1;
        end else begin
          dpll_cnt <= dpll_cnt - 6'd1;
          if (sm_dpll_clr_tick || aux_cmd_clr_tick) dpll_tick_r <= 1'b0;
        end
      end else if (sm_dpll_clr_tick || aux_cmd_clr_tick) begin
        dpll_tick_r <= 1'b0;
      end
    end
  end

endmodule
