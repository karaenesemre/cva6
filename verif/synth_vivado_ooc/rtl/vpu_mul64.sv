// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: 64-bit SIMD multiplier for vpu_valu: low half of 8 x 8, 4 x 16, 2 x 32 or 1 x 64 bit products.
//              - Ten 16 x 16 products, shared by all SEWs, each registered right behind the multiplier so that it
//                maps to one DSP48E1 (A*B with MREG). The registers have no reset: a DSP48E1 has no asynchronous one.
//              - p_o is combinational from these registers, one cycle after en_i.

module vpu_mul64
  import vpu_pkg::*;
(
    input  logic        clk_i,
    input  logic        en_i,
    input  eew_e        sew_i,   // SEW of a_i and b_i
    input  logic [63:0] a_i,
    input  logic [63:0] b_i,
    input  eew_e        sew_p_i, // SEW of the registered products
    output logic [63:0] p_o
);

  localparam int unsigned N_DSP = 10;

  // 16-bit digits of the operands
  logic [3:0][15:0] a, b;
  assign a = a_i;
  assign b = b_i;

  logic [N_DSP-1:0][15:0] x, y;
  logic [N_DSP-1:0][31:0] p;

  //                 SEW = 64      SEW = 32      SEW = 16      SEW = 8 (low byte of the product)
  //   p[0]          a0*b0         a0*b0         a0*b0         byte 0
  //   p[1]          a1*b1                       a1*b1         byte 2
  //   p[2], p[3]    a0*b1, a1*b0  a0*b1, a1*b0                byte 1, byte 3
  //   p[4]          a0*b2         a2*b2         a2*b2         byte 4
  //   p[5], p[7]    a0*b3, a3*b0  a2*b3, a3*b2
  //   p[6]          a2*b0                       a3*b3         byte 6
  //   p[8], p[9]    a1*b2, a2*b1                              byte 5, byte 7
  always_comb begin
    automatic logic e8  = (sew_i == EEW_8);
    automatic logic e64 = (sew_i == EEW_64);
    x[0] = a[0];                              y[0] = b[0];
    x[1] = a[1];                              y[1] = b[1];
    x[2] = e8  ? {8'd0, a[0][15:8]} : a[0];   y[2] = e8  ? {8'd0, b[0][15:8]} : b[1];
    x[3] = e8  ? {8'd0, a[1][15:8]} : a[1];   y[3] = e8  ? {8'd0, b[1][15:8]} : b[0];
    x[4] = e64 ? a[0] : a[2];                 y[4] = b[2];
    x[5] = e64 ? a[0] : a[2];                 y[5] = b[3];
    x[6] = e64 ? a[2] : a[3];                 y[6] = e64 ? b[0] : b[3];
    x[7] = a[3];                              y[7] = e64 ? b[0] : b[2];
    x[8] = e8  ? {8'd0, a[2][15:8]} : a[1];   y[8] = e8  ? {8'd0, b[2][15:8]} : b[2];
    x[9] = e8  ? {8'd0, a[3][15:8]} : a[2];   y[9] = e8  ? {8'd0, b[3][15:8]} : b[1];
  end

  for (genvar k = 0; k < N_DSP; k++) begin : gen_dsp
    (* use_dsp = "yes" *) logic [31:0] p_q;
    always_ff @(posedge clk_i) begin
      if (en_i) p_q <= x[k] * y[k];
    end
    assign p[k] = p_q;
  end

  // In LUTs: as post-adders of the DSPs they would need a second copy of the products that are used twice
  (* use_dsp = "no" *) logic [32:0] s16, lo;
  (* use_dsp = "no" *) logic [15:0] s48, s48b;
  (* use_dsp = "no" *) logic [31:0] hi;

  always_comb begin
    automatic logic e64 = (sew_p_i == EEW_64);
    s16  = {1'b0, p[2]} + {1'b0, p[3]};   // weight 2^16 (within each half)
    s48  = p[5][15:0] + p[7][15:0];       // weight 2^48
    s48b = p[8][15:0] + p[9][15:0];
    lo   = {1'b0, p[0]} + {1'b0, s16[15:0], 16'd0};
    hi   = (e64 ? p[1] : p[4]) + {s48, 16'd0};
    if (e64) begin // what the two 32-bit halves do not have in common
      hi = hi + (p[4] + p[6]) + {s48b, 16'd0} + {15'd0, s16[32:16]} + {31'd0, lo[32]};
    end
    unique case (sew_p_i)
      EEW_8:   p_o = {p[9][7:0], p[6][7:0], p[8][7:0], p[4][7:0], p[3][7:0], p[1][7:0], p[2][7:0], p[0][7:0]};
      EEW_16:  p_o = {p[6][15:0], p[4][15:0], p[1][15:0], p[0][15:0]};
      default: p_o = {hi, lo[31:0]};
    endcase
  end

endmodule
