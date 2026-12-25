/*
 * Copyright (c) 2026 Sriram Vaibhav
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Protocol Emulator v2 (Tiny Tapeout CMOS5L 8x4)
//   - 4 independent PIO-style programmable protocol engines (SM0..SM3)
//   - Shared instruction memory (parameterized IMEM_DEPTH, baseline 128 x 16-bit)
//   - 2 protocol-agnostic hardware assist units (CRC-32, NRZ/NRZI/Manchester + bit-stuff, DPLL/SE0)
//   - 8-bit inter-engine IRQ/sync bus + per-pin ownership crossbar (push-pull & open-drain)
//   - Single-clock synchronous SPI config/debug interface on ui_in[0:2] / uo_out[7]
//
// Pin map:
//   ui_in[0]   : cfg_en (1 = config/debug SPI mode, 0 = normal protocol run)
//   ui_in[1]   : cfg_sck (when cfg_en=1) / pio_in1 (when cfg_en=0)
//   ui_in[2]   : cfg_mosi (when cfg_en=1) / pio_in2 (when cfg_en=0)
//   ui_in[7:3] : pio_in[7:3]
//   uo_out[7]  : cfg_miso (when cfg_en=1) / pio_out7 (when cfg_en=0)
//   uo_out[6:0]: pio_out[6:0]
//   uio[7:0]   : bidirectional I/O (per-pin uio_out + uio_oe; push-pull or open-drain)

module tt_um_bvsrvaibhav_protocol_emulator #(
    parameter IMEM_DEPTH  = 128,
    parameter IMEM_ADDR_W = 7
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  // 2-flop input synchronizers for all 16 external inputs
  reg [7:0] ui_q,  ui_s;
  reg [7:0] uio_q, uio_s;
  always @(posedge clk) begin
    if (!rst_n) begin
      ui_q  <= 8'h00; ui_s  <= 8'h00;
      uio_q <= 8'h00; uio_s <= 8'h00;
    end else begin
      ui_q  <= ui_in;  ui_s  <= ui_q;
      uio_q <= uio_in; uio_s <= uio_q;
    end
  end

  wire [15:0] in_bus   = {uio_s, ui_s};
  wire        cfg_en   = ui_s[0];
  wire        cfg_sck  = ui_s[1];
  wire        cfg_mosi = ui_s[2];
  wire        cfg_miso;

  // Shared instruction memory (128 x 16-bit) with a SINGLE shared read port
  // (SRAM-macro ready; cuts 5x 128:1 muxes down to 1x 128:1 mux)
  reg [15:0]            imem [0:IMEM_DEPTH-1];
  reg [15:0]            ir       [0:3];
  reg [IMEM_ADDR_W-1:0] ir_pc    [0:3];
  reg [3:0]             ir_valid;
  reg [1:0]             imem_rr;

  // Global control CSRs
  reg [3:0]  sm_en_r;
  reg [3:0]  sm_rst_pulse;
  reg [3:0]  sm_step_pulse;
  reg [7:0]  irq_r;
  reg [15:0] pin_owner_lo; // pins 0..7  (uo_out[7:0]), 2 bits per pin
  reg [15:0] pin_owner_hi; // pins 8..15 (uio[7:0]),    2 bits per pin

  // Config SPI controller
  wire [7:0]  req_cmd;
  wire [7:0]  req_addr;
  wire [15:0] req_wdata;
  wire        req_rd_stb;
  wire        req_wr_stb;
  reg  [15:0] rsp_rdata;

  cfg_spi u_cfg_spi (
      .clk       (clk),
      .rst_n     (rst_n),
      .cfg_en    (cfg_en),
      .cfg_sck   (cfg_sck),
      .cfg_mosi  (cfg_mosi),
      .cfg_miso  (cfg_miso),
      .req_cmd   (req_cmd),
      .req_addr  (req_addr),
      .req_wdata (req_wdata),
      .rsp_rdata (rsp_rdata),
      .req_rd_stb(req_rd_stb),
      .req_wr_stb(req_wr_stb)
  );

  // Per-SM wiring
  wire [IMEM_ADDR_W-1:0] sm_imem_addr [0:3];
  wire [15:0] sm_csr_rdata  [0:3];
  wire [15:0] sm_rx_rdata   [0:3];
  wire [7:0]  sm_irq_set    [0:3];
  wire [7:0]  sm_irq_clr    [0:3];
  wire [1:0]  sm_aux_sel    [0:3];
  wire [15:0] sm_out_val    [0:3];
  wire [7:0]  sm_out_oe     [0:3];

  wire        sm_aux_crc_rst       [0:3];
  wire        sm_aux_crc_feed_en   [0:3];
  wire        sm_aux_crc_feed_bit  [0:3];
  wire        sm_aux_lc_rst        [0:3];
  wire        sm_aux_lc_tx_en      [0:3];
  wire        sm_aux_lc_tx_next_en [0:3];
  wire        sm_aux_lc_tx_bit     [0:3];
  wire        sm_aux_lc_rx_en      [0:3];
  wire        sm_aux_dpll_rst      [0:3];
  wire        sm_aux_dpll_clr_tick [0:3];

  // AUX unit wiring (x2)
  wire [15:0] aux_csr_rdata [0:1];
  wire [31:0] aux_crc_final [0:1];
  wire        aux_tx_bit    [0:1];
  wire        aux_rx_bit    [0:1];
  wire        aux_rx_valid  [0:1];
  wire        aux_stuff_pend[0:1];
  wire        aux_tx_hold   [0:1];
  wire        aux_stuff_err [0:1];
  wire        aux_se0       [0:1];
  wire        aux_dpll_tick [0:1];
  wire        aux_diff_en   [0:1];
  wire [15:0] aux_status    [0:1];

  // Priority-encode which SM owns AUX0 / AUX1 (SM0 > SM1 > SM2 > SM3)
  reg [1:0] aux_owner [0:1];
  reg       aux_owned [0:1];
  always @(*) begin
    aux_owner[0] = 2'd0; aux_owned[0] = 1'b0;
    if      (sm_aux_sel[0] == 2'd1) begin aux_owner[0] = 2'd0; aux_owned[0] = 1'b1; end
    else if (sm_aux_sel[1] == 2'd1) begin aux_owner[0] = 2'd1; aux_owned[0] = 1'b1; end
    else if (sm_aux_sel[2] == 2'd1) begin aux_owner[0] = 2'd2; aux_owned[0] = 1'b1; end
    else if (sm_aux_sel[3] == 2'd1) begin aux_owner[0] = 2'd3; aux_owned[0] = 1'b1; end

    aux_owner[1] = 2'd0; aux_owned[1] = 1'b0;
    if      (sm_aux_sel[0] == 2'd2) begin aux_owner[1] = 2'd0; aux_owned[1] = 1'b1; end
    else if (sm_aux_sel[1] == 2'd2) begin aux_owner[1] = 2'd1; aux_owned[1] = 1'b1; end
    else if (sm_aux_sel[2] == 2'd2) begin aux_owner[1] = 2'd2; aux_owned[1] = 1'b1; end
    else if (sm_aux_sel[3] == 2'd2) begin aux_owner[1] = 2'd3; aux_owned[1] = 1'b1; end
  end

  // Instantiate 2 AUX units
  genvar a;
  generate
    for (a = 0; a < 2; a = a + 1) begin : gen_aux
      localparam AUX_ID = (a == 1) ? 1'b1 : 1'b0;
      wire [1:0] ow = aux_owner[a];
      wire       oe = aux_owned[a];
      aux_unit u_aux (
          .clk              (clk),
          .rst_n            (rst_n),
          .in_bus           (in_bus),
          .csr_we           (req_wr_stb && (req_cmd == 8'h30) && (req_addr[7] == AUX_ID)),
          .csr_addr         (req_addr[3:0]),
          .csr_wdata        (req_wdata),
          .csr_rdata        (aux_csr_rdata[a]),
          .sm_crc_rst       (oe && sm_aux_crc_rst[ow]),
          .sm_crc_feed_en   (oe && sm_aux_crc_feed_en[ow]),
          .sm_crc_feed_bit  (sm_aux_crc_feed_bit[ow]),
          .sm_lc_rst        (oe && sm_aux_lc_rst[ow]),
          .sm_lc_tx_en      (oe && sm_aux_lc_tx_en[ow]),
          .sm_lc_tx_next_en (oe && sm_aux_lc_tx_next_en[ow]),
          .sm_lc_tx_bit     (sm_aux_lc_tx_bit[ow]),
          .sm_lc_rx_en      (oe && sm_aux_lc_rx_en[ow]),
          .sm_dpll_rst      (oe && sm_aux_dpll_rst[ow]),
          .sm_dpll_clr_tick (oe && sm_aux_dpll_clr_tick[ow]),
          .crc_final        (aux_crc_final[a]),
          .tx_bit_out       (aux_tx_bit[a]),
          .rx_bit_out       (aux_rx_bit[a]),
          .rx_valid         (aux_rx_valid[a]),
          .stuff_pending    (aux_stuff_pend[a]),
          .tx_hold          (aux_tx_hold[a]),
          .stuff_err        (aux_stuff_err[a]),
          .se0              (aux_se0[a]),
          .dpll_tick        (aux_dpll_tick[a]),
          .diff_en_out      (aux_diff_en[a]),
          .status_word      (aux_status[a])
      );
    end
  endgenerate

  // Single shared IMEM read arbiter (round-robin across SMs needing fetch)
  wire [3:0] sm_ir_ready = {
      ir_valid[3] && (ir_pc[3] == sm_imem_addr[3]),
      ir_valid[2] && (ir_pc[2] == sm_imem_addr[2]),
      ir_valid[1] && (ir_pc[1] == sm_imem_addr[1]),
      ir_valid[0] && (ir_pc[0] == sm_imem_addr[0])
  };
  wire [3:0] sm_need_ir = (sm_en_r | sm_step_pulse) & ~sm_ir_ready;

  reg [1:0] imem_grant_sm;
  reg       imem_grant_en;
  wire [1:0] rr0 = imem_rr;
  wire [1:0] rr1 = imem_rr + 2'd1;
  wire [1:0] rr2 = imem_rr + 2'd2;
  wire [1:0] rr3 = imem_rr + 2'd3;
  always @(*) begin
    if      (sm_need_ir[rr0]) begin imem_grant_sm = rr0; imem_grant_en = 1'b1; end
    else if (sm_need_ir[rr1]) begin imem_grant_sm = rr1; imem_grant_en = 1'b1; end
    else if (sm_need_ir[rr2]) begin imem_grant_sm = rr2; imem_grant_en = 1'b1; end
    else if (sm_need_ir[rr3]) begin imem_grant_sm = rr3; imem_grant_en = 1'b1; end
    else                      begin imem_grant_sm = rr0; imem_grant_en = 1'b0; end
  end

  wire [IMEM_ADDR_W-1:0] imem_a0 = sm_imem_addr[0];
  wire [IMEM_ADDR_W-1:0] imem_a1 = sm_imem_addr[1];
  wire [IMEM_ADDR_W-1:0] imem_a2 = sm_imem_addr[2];
  wire [IMEM_ADDR_W-1:0] imem_a3 = sm_imem_addr[3];
  reg  [IMEM_ADDR_W-1:0] imem_sm_raddr;
  always @(*) begin
    case (imem_grant_sm)
      2'd0:    imem_sm_raddr = imem_a0;
      2'd1:    imem_sm_raddr = imem_a1;
      2'd2:    imem_sm_raddr = imem_a2;
      default: imem_sm_raddr = imem_a3;
    endcase
  end

  wire [IMEM_ADDR_W-1:0] imem_raddr = cfg_en ? req_addr[IMEM_ADDR_W-1:0] : imem_sm_raddr;
  wire [15:0]            imem_rdata = imem[imem_raddr];

  // Instantiate 4 PIO-style protocol engines (pause execution while cfg_en=1 unless single-stepping)
  genvar s;
  generate
    for (s = 0; s < 4; s = s + 1) begin : gen_sm
      localparam [1:0] SM_ID = (s == 0) ? 2'd0 : (s == 1) ? 2'd1 : (s == 2) ? 2'd2 : 2'd3;
      wire [1:0]  asel = sm_aux_sel[s];
      wire        aidx = (asel == 2'd2) ? 1'b1 : 1'b0;
      wire        aon  = (asel == 2'd1) || (asel == 2'd2);

      sm_engine #(
          .IMEM_ADDR_W(IMEM_ADDR_W)
      ) u_sm (
          .clk              (clk),
          .rst_n            (rst_n),
          .sm_en            (sm_en_r[s] && !cfg_en),
          .sm_rst_pulse     (sm_rst_pulse[s]),
          .sm_step_pulse    (sm_step_pulse[s]),
          .imem_addr        (sm_imem_addr[s]),
          .imem_rdata       (ir[s]),
          .ir_ready         (sm_ir_ready[s]),
          .csr_we           (req_wr_stb && (req_cmd == 8'h10) && (req_addr[7:6] == SM_ID)),
          .csr_addr         (req_addr[3:0]),
          .csr_wdata        (req_wdata),
          .csr_rdata        (sm_csr_rdata[s]),
          .tx_push_en       (req_wr_stb && (req_cmd == 8'h20) && (req_addr[1:0] == SM_ID)),
          .tx_push_data     (req_wdata[7:0]),
          .rx_pop_en        (req_wr_stb && (req_cmd == 8'h21) && (req_addr[1:0] == SM_ID)),
          .rx_pop_rdata     (sm_rx_rdata[s]),
          .in_bus           (in_bus),
          .irq_in           (irq_r),
          .irq_set_mask     (sm_irq_set[s]),
          .irq_clr_mask     (sm_irq_clr[s]),
          .aux_sel_out      (sm_aux_sel[s]),
          .aux_crc_final    (aon ? aux_crc_final[aidx] : 32'd0),
          .aux_tx_bit       (aon ? aux_tx_bit[aidx]    : 1'b0),
          .aux_rx_bit       (aon ? aux_rx_bit[aidx]    : 1'b0),
          .aux_rx_valid     (aon ? aux_rx_valid[aidx]  : 1'b0),
          .aux_stuff_pend   (aon ? aux_stuff_pend[aidx]: 1'b0),
          .aux_tx_hold      (aon ? aux_tx_hold[aidx]   : 1'b0),
          .aux_stuff_err    (aon ? aux_stuff_err[aidx] : 1'b0),
          .aux_se0          (aon ? aux_se0[aidx]       : 1'b0),
          .aux_dpll_tick    (aon ? aux_dpll_tick[aidx] : 1'b0),
          .aux_status       (aon ? aux_status[aidx]    : 16'd0),
          .aux_crc_rst      (sm_aux_crc_rst[s]),
          .aux_crc_feed_en  (sm_aux_crc_feed_en[s]),
          .aux_crc_feed_bit (sm_aux_crc_feed_bit[s]),
          .aux_lc_rst       (sm_aux_lc_rst[s]),
          .aux_lc_tx_en     (sm_aux_lc_tx_en[s]),
          .aux_lc_tx_next_en(sm_aux_lc_tx_next_en[s]),
          .aux_lc_tx_bit    (sm_aux_lc_tx_bit[s]),
          .aux_lc_rx_en     (sm_aux_lc_rx_en[s]),
          .aux_dpll_rst     (sm_aux_dpll_rst[s]),
          .aux_dpll_clr_tick(sm_aux_dpll_clr_tick[s]),
          .out_val_bus      (sm_out_val[s]),
          .out_oe_bus       (sm_out_oe[s])
      );
    end
  endgenerate

  // Per-pin output ownership crossbar (explicit case muxes for Icarus/Yosys safety)
  wire [15:0] ov0 = sm_out_val[0];
  wire [15:0] ov1 = sm_out_val[1];
  wire [15:0] ov2 = sm_out_val[2];
  wire [15:0] ov3 = sm_out_val[3];
  wire [7:0]  oe0 = sm_out_oe[0];
  wire [7:0]  oe1 = sm_out_oe[1];
  wire [7:0]  oe2 = sm_out_oe[2];
  wire [7:0]  oe3 = sm_out_oe[3];

  reg [7:0] uo_mux;
  reg [7:0] uio_out_mux;
  reg [7:0] uio_oe_mux;
  integer p;
  reg [1:0] ow_p;
  always @(*) begin
    for (p = 0; p < 8; p = p + 1) begin
      ow_p = pin_owner_lo[p*2 +: 2];
      case (ow_p)
        2'd0:    uo_mux[p] = ov0[p];
        2'd1:    uo_mux[p] = ov1[p];
        2'd2:    uo_mux[p] = ov2[p];
        default: uo_mux[p] = ov3[p];
      endcase
    end
    for (p = 0; p < 8; p = p + 1) begin
      ow_p = pin_owner_hi[p*2 +: 2];
      case (ow_p)
        2'd0: begin uio_out_mux[p] = ov0[p + 8]; uio_oe_mux[p] = oe0[p]; end
        2'd1: begin uio_out_mux[p] = ov1[p + 8]; uio_oe_mux[p] = oe1[p]; end
        2'd2: begin uio_out_mux[p] = ov2[p + 8]; uio_oe_mux[p] = oe2[p]; end
        default: begin uio_out_mux[p] = ov3[p + 8]; uio_oe_mux[p] = oe3[p]; end
      endcase
    end
  end

  assign uo_out  = {cfg_en ? cfg_miso : uo_mux[7], uo_mux[6:0]};
  assign uio_out = uio_out_mux;
  assign uio_oe  = uio_oe_mux;

  // Flatten read buses for clean sensitivity in always @(*)
  wire [15:0] sm_cr0 = sm_csr_rdata[0], sm_cr1 = sm_csr_rdata[1];
  wire [15:0] sm_cr2 = sm_csr_rdata[2], sm_cr3 = sm_csr_rdata[3];
  wire [15:0] sm_rr0 = sm_rx_rdata[0],  sm_rr1 = sm_rx_rdata[1];
  wire [15:0] sm_rr2 = sm_rx_rdata[2],  sm_rr3 = sm_rx_rdata[3];
  wire [15:0] ax_cr0 = aux_csr_rdata[0], ax_cr1 = aux_csr_rdata[1];

  // Combinational read mux for config SPI (reuses the single IMEM read port!)
  always @(*) begin
    case (req_cmd)
      8'h02: rsp_rdata = imem_rdata;
      8'h11: begin
        case (req_addr[7:6])
          2'd0:    rsp_rdata = sm_cr0;
          2'd1:    rsp_rdata = sm_cr1;
          2'd2:    rsp_rdata = sm_cr2;
          default: rsp_rdata = sm_cr3;
        endcase
      end
      8'h21: begin
        case (req_addr[1:0])
          2'd0:    rsp_rdata = sm_rr0;
          2'd1:    rsp_rdata = sm_rr1;
          2'd2:    rsp_rdata = sm_rr2;
          default: rsp_rdata = sm_rr3;
        endcase
      end
      8'h31: rsp_rdata = req_addr[7] ? ax_cr1 : ax_cr0;
      8'h41: begin
        case (req_addr[3:0])
          4'h0:    rsp_rdata = {12'h000, sm_en_r};
          4'h1:    rsp_rdata = {8'h00, irq_r};
          4'h2:    rsp_rdata = pin_owner_lo;
          4'h3:    rsp_rdata = pin_owner_hi;
          4'h4:    rsp_rdata = in_bus;
          4'h5:    rsp_rdata = {uio_out_mux, uo_mux};
          4'h6:    rsp_rdata = {8'h00, uio_oe_mux};
          default: rsp_rdata = 16'h0000;
        endcase
      end
      8'h50: begin
        case (req_addr[1:0])
          2'd0:    rsp_rdata = 16'h5045; // "PE"
          2'd1:    rsp_rdata = {8'h02, 8'd128};
          2'd2:    rsp_rdata = {4'd4, 4'd2, 4'd4, 4'd8};
          default: rsp_rdata = 16'h0000;
        endcase
      end
      default: rsp_rdata = 16'h0000;
    endcase
  end

  // Combined SM IRQ set/clear masks
  wire [7:0] all_irq_set = sm_irq_set[0] | sm_irq_set[1] | sm_irq_set[2] | sm_irq_set[3];
  wire [7:0] all_irq_clr = sm_irq_clr[0] | sm_irq_clr[1] | sm_irq_clr[2] | sm_irq_clr[3];
  wire [7:0] host_irq_clr = (req_wr_stb && req_cmd == 8'h40 && req_addr[3:0] == 4'h1) ? req_wdata[7:0]  : 8'h00;
  wire [7:0] host_irq_set = (req_wr_stb && req_cmd == 8'h40 && req_addr[3:0] == 4'h1) ? req_wdata[15:8] : 8'h00;

  always @(posedge clk) begin
    if (!rst_n) begin
      sm_en_r       <= 4'b0000;
      sm_rst_pulse  <= 4'b0000;
      sm_step_pulse <= 4'b0000;
      irq_r         <= 8'h00;
      pin_owner_lo  <= 16'h0000;
      pin_owner_hi  <= 16'h0000;
      ir_valid      <= 4'b0000;
      imem_rr       <= 2'd0;
      ir[0] <= 16'h0000; ir[1] <= 16'h0000; ir[2] <= 16'h0000; ir[3] <= 16'h0000;
      ir_pc[0] <= {IMEM_ADDR_W{1'b0}}; ir_pc[1] <= {IMEM_ADDR_W{1'b0}};
      ir_pc[2] <= {IMEM_ADDR_W{1'b0}}; ir_pc[3] <= {IMEM_ADDR_W{1'b0}};
    end else begin
      sm_rst_pulse  <= 4'b0000;
      sm_step_pulse <= 4'b0000;
      irq_r         <= (irq_r & ~(all_irq_clr | host_irq_clr)) | (all_irq_set | host_irq_set);

      // Single-port IMEM fetch into winning SM's 1-entry IR cache (reset wins over fetch)
      if (req_wr_stb && (req_cmd == 8'h01)) begin
        imem[req_addr[IMEM_ADDR_W-1:0]] <= req_wdata;
        ir_valid                        <= 4'b0000;
      end else begin
        if (!cfg_en && imem_grant_en && !sm_rst_pulse[imem_grant_sm]) begin
          ir[imem_grant_sm]    <= imem_rdata;
          ir_pc[imem_grant_sm] <= imem_sm_raddr;
          imem_rr              <= imem_grant_sm + 2'd1;
        end
        ir_valid <= (ir_valid | ((!cfg_en && imem_grant_en) ? (4'b0001 << imem_grant_sm) : 4'b0000)) & ~sm_rst_pulse;
      end

      if (req_wr_stb && (req_cmd == 8'h40)) begin
        case (req_addr[3:0])
          4'h0: begin
            sm_en_r       <= req_wdata[3:0];
            sm_rst_pulse  <= req_wdata[7:4];
            sm_step_pulse <= req_wdata[11:8];
          end
          4'h2: pin_owner_lo <= req_wdata;
          4'h3: pin_owner_hi <= req_wdata;
          default: ;
        endcase
      end
    end
  end

  wire _unused = &{ena, req_rd_stb, aux_diff_en[0], aux_diff_en[1], 1'b0};

endmodule
