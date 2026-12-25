/*
 * Copyright (c) 2026 Sriram Vaibhav
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Single-clock synchronous 32-bit SPI config/debug controller.
// Frame (MSB-first): [31:24] cmd | [23:16] addr | [15:0] wdata
// At bit 15 (after cmd+addr arrive), rdata[15:0] is latched and shifted out
// on cfg_miso during bits 16..31. At bit 31, write commands execute (and
// RX FIFO pop cmd 0x21 advances its read pointer).
// Zero CDC: cfg_en, cfg_sck, cfg_mosi are already 2-flop synced to clk.

module cfg_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cfg_en,
    input  wire        cfg_sck,
    input  wire        cfg_mosi,
    output wire        cfg_miso,

    // Decoded transaction interface to top
    output reg  [7:0]  req_cmd,
    output reg  [7:0]  req_addr,
    output reg  [15:0] req_wdata,
    input  wire [15:0] rsp_rdata,
    output reg         req_rd_stb, // 1-cycle pulse after bit 15 (for side-free read capture)
    output reg         req_wr_stb  // 1-cycle pulse after bit 31
);

  reg        sck_d;
  reg [4:0]  bit_cnt;
  reg [31:0] sh_in;
  reg [15:0] sh_out;
  reg        latch_rd_d;

  wire sck_rise = cfg_en &&  cfg_sck && !sck_d;
  wire sck_fall = cfg_en && !cfg_sck &&  sck_d;
  wire [31:0] sh_in_next = {sh_in[30:0], cfg_mosi};

  assign cfg_miso = sh_out[15];

  always @(posedge clk) begin
    if (!rst_n) begin
      sck_d      <= 1'b0;
      bit_cnt    <= 5'd0;
      sh_in      <= 32'h0000_0000;
      sh_out     <= 16'h0000;
      req_cmd    <= 8'h00;
      req_addr   <= 8'h00;
      req_wdata  <= 16'h0000;
      req_rd_stb <= 1'b0;
      req_wr_stb <= 1'b0;
      latch_rd_d <= 1'b0;
    end else begin
      sck_d      <= cfg_sck;
      req_rd_stb <= 1'b0;
      req_wr_stb <= 1'b0;
      latch_rd_d <= 1'b0;

      if (latch_rd_d) begin
        // Capture combinational rsp_rdata 1 cycle after req_cmd/req_addr update
        sh_out <= rsp_rdata;
      end

      if (!cfg_en) begin
        bit_cnt <= 5'd0;
        sh_out  <= 16'h0000;
      end else begin
        if (sck_rise) begin
          sh_in <= sh_in_next;
          if (bit_cnt == 5'd15) begin
            req_cmd    <= sh_in_next[15:8];
            req_addr   <= sh_in_next[7:0];
            req_rd_stb <= 1'b1;
            latch_rd_d <= 1'b1;
          end else if (bit_cnt == 5'd31) begin
            req_cmd    <= sh_in_next[31:24];
            req_addr   <= sh_in_next[23:16];
            req_wdata  <= sh_in_next[15:0];
            req_wr_stb <= 1'b1;
          end
          bit_cnt <= bit_cnt + 5'd1;
        end else if (sck_fall && (bit_cnt >= 5'd17)) begin
          sh_out <= {sh_out[14:0], 1'b0};
        end
      end
    end
  end

endmodule
