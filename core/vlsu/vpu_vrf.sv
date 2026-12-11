// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Shared 32 x 512-bit (v0..v31) Vector Register File (Phase 2D)
//              - Byte-granular scatter write ports for VLSU EARTH fan-out
//                (up to VLSU_WR_PORTS concurrent 1..8 B aligned/unaligned writes).
//              - Sequencer byte-enable write port (vmv.s.x / legacy zeroing) &
//                read port (vmv.x.s / legacy VEXT).
//              - VLSU read ports (store data + indexed offsets) & dedicated v0 mask port.
//              - Future VALU read/write port hooks cleanly exposed.

module vpu_vrf
  import vpu_pkg::*;
#(
    parameter int unsigned N_VLSU_WR = VLSU_WR_PORTS
) (
    input  logic                            clk_i,
    input  logic                            rst_ni,

    // VLSU byte-granular scatter write ports (EARTH fan-out)
    input  logic [N_VLSU_WR-1:0]            vlsu_wr_en_i,
    input  logic [N_VLSU_WR-1:0][4:0]       vlsu_wr_vreg_i,
    input  logic [N_VLSU_WR-1:0][5:0]       vlsu_wr_boff_i,
    input  logic [N_VLSU_WR-1:0][7:0]       vlsu_wr_be_i,
    input  logic [N_VLSU_WR-1:0][63:0]      vlsu_wr_data_i,

    // Sequencer write port (vmv.s.x, legacy upper-half zeroing)
    input  logic                            seq_wr_en_i,
    input  logic [4:0]                      seq_wr_vreg_i,
    input  logic [VLENB-1:0]                seq_wr_be_i,
    input  logic [VLEN-1:0]                 seq_wr_data_i,

    // Future VALU write port (byte-granular)
    input  logic                            valu_wr_en_i,
    input  logic [4:0]                      valu_wr_vreg_i,
    input  logic [VLENB-1:0]                valu_wr_be_i,
    input  logic [VLEN-1:0]                 valu_wr_data_i,

    // VLSU read ports (rd0 = store data vs3, rd1 = load index vs2, rd2 = store index vs2)
    input  logic [4:0]                      vlsu_rd0_vreg_i,
    output logic [VLEN-1:0]                 vlsu_rd0_data_o,
    input  logic [4:0]                      vlsu_rd1_vreg_i,
    output logic [VLEN-1:0]                 vlsu_rd1_data_o,
    input  logic [4:0]                      vlsu_rd2_vreg_i,
    output logic [VLEN-1:0]                 vlsu_rd2_data_o,

    // Sequencer read port (vmv.x.s / legacy VEXT)
    input  logic [4:0]                      seq_rd_vreg_i,
    output logic [VLEN-1:0]                 seq_rd_data_o,

    // VALU read ports (rd0 = vs2, rd1 = vs1, rd2 = vd accumulator for vmacc)
    input  logic [4:0]                      valu_rd0_vreg_i,
    output logic [VLEN-1:0]                 valu_rd0_data_o,
    input  logic [4:0]                      valu_rd1_vreg_i,
    output logic [VLEN-1:0]                 valu_rd1_data_o,
    input  logic [4:0]                      valu_rd2_vreg_i,
    output logic [VLEN-1:0]                 valu_rd2_data_o,

    // Dedicated v0 mask register output
    output logic [VLEN-1:0]                 v0_mask_o
);

  // 32 x 64 bytes = 32 x 512-bit VRF storage
  logic [NUM_VREGS-1:0][VLENB-1:0][7:0] vrf_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      for (int r = 0; r < NUM_VREGS; r++) begin
        vrf_q[r] <= '0;
      end
    end else begin
      // 1) VLSU scatter write ports (byte-granular EARTH fan-out)
      for (int w = 0; w < N_VLSU_WR; w++) begin
        if (vlsu_wr_en_i[w]) begin
          for (int b = 0; b < 8; b++) begin
            if (vlsu_wr_be_i[w][b] && ({1'b0, vlsu_wr_boff_i[w]} + 7'(b) < 7'(VLENB))) begin
              vrf_q[vlsu_wr_vreg_i[w]][vlsu_wr_boff_i[w] + 6'(b)] <= vlsu_wr_data_i[w][b*8 +: 8];
            end
          end
        end
      end

      // 2) Sequencer byte-enable write port (vmv.s.x / legacy zeroing)
      if (seq_wr_en_i) begin
        for (int b = 0; b < VLENB; b++) begin
          if (seq_wr_be_i[b]) begin
            vrf_q[seq_wr_vreg_i][b] <= seq_wr_data_i[b*8 +: 8];
          end
        end
      end

      // 3) Future VALU byte-enable write port
      if (valu_wr_en_i) begin
        for (int b = 0; b < VLENB; b++) begin
          if (valu_wr_be_i[b]) begin
            vrf_q[valu_wr_vreg_i][b] <= valu_wr_data_i[b*8 +: 8];
          end
        end
      end
    end
  end

  // Combinational read ports (flattened 512-bit view, byte 0 in [7:0])
  assign vlsu_rd0_data_o = vrf_q[vlsu_rd0_vreg_i];
  assign vlsu_rd1_data_o = vrf_q[vlsu_rd1_vreg_i];
  assign vlsu_rd2_data_o = vrf_q[vlsu_rd2_vreg_i];
  assign seq_rd_data_o   = vrf_q[seq_rd_vreg_i];
  assign valu_rd0_data_o = vrf_q[valu_rd0_vreg_i];
  assign valu_rd1_data_o = vrf_q[valu_rd1_vreg_i];
  assign valu_rd2_data_o = vrf_q[valu_rd2_vreg_i];
  assign v0_mask_o       = vrf_q[0];

endmodule
