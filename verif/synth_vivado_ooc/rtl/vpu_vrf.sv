// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Shared 32 x 512-bit (v0..v31) Vector Register File (Vivado OOC Sandbox)
//              Refactored into 32 independent 512-bit register instances (generate per
//              vreg) with shared pre-aligned 64-byte scatter masks/data so Vivado never
//              triggers 3D-RAM inference ([Synth 8-11357] hang) while preserving exact
//              cycle-for-cycle behavior and port priority (VLSU 0..N-1 < seq < valu).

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

    // VALU write port (byte-granular)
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

  // ---------------------------------------------------------------------------
  // Pre-align each VLSU scatter port ONCE onto a 64-byte / 512-bit canvas
  // (avoids 32x replication of dynamic boff byte-shifters and eliminates 3D-RAM)
  // ---------------------------------------------------------------------------
  logic [N_VLSU_WR-1:0][VLENB-1:0] vlsu_be64;
  logic [N_VLSU_WR-1:0][VLEN-1:0]  vlsu_data64;

  always_comb begin
    for (int w = 0; w < N_VLSU_WR; w++) begin
      vlsu_be64[w]   = {{(VLENB-8){1'b0}}, vlsu_wr_be_i[w]} << vlsu_wr_boff_i[w];
      vlsu_data64[w] = {{(VLEN-64){1'b0}}, vlsu_wr_data_i[w]} << ({3'd0, vlsu_wr_boff_i[w]} * 9'd8);
    end
  end

  // Combinational wire view of all 32 independent 512-bit vector registers
  // (NOT a 3D flopped RAM array -> zero Vivado [Synth 8-11357] RAM inference hang)
  logic [NUM_VREGS-1:0][VLEN-1:0] vrf_q;

  for (genvar r = 0; r < NUM_VREGS; r++) begin : gen_vreg
    (* ram_style = "registers" *)
    logic [VLEN-1:0] vrf_r_q;
    logic [VLEN-1:0] vrf_r_d;

    always_comb begin
      vrf_r_d = vrf_r_q;

      // 1) VLSU scatter write ports (higher port index wins on same-byte collision)
      for (int w = 0; w < N_VLSU_WR; w++) begin
        if (vlsu_wr_en_i[w] && (vlsu_wr_vreg_i[w] == 5'(r))) begin
          for (int k = 0; k < VLENB; k++) begin
            if (vlsu_be64[w][k]) begin
              vrf_r_d[k*8 +: 8] = vlsu_data64[w][k*8 +: 8];
            end
          end
        end
      end

      // 2) Sequencer byte-enable write port (overrides VLSU, matching original priority)
      if (seq_wr_en_i && (seq_wr_vreg_i == 5'(r))) begin
        for (int k = 0; k < VLENB; k++) begin
          if (seq_wr_be_i[k]) begin
            vrf_r_d[k*8 +: 8] = seq_wr_data_i[k*8 +: 8];
          end
        end
      end

      // 3) VALU byte-enable write port (highest priority, matching original priority)
      if (valu_wr_en_i && (valu_wr_vreg_i == 5'(r))) begin
        for (int k = 0; k < VLENB; k++) begin
          if (valu_wr_be_i[k]) begin
            vrf_r_d[k*8 +: 8] = valu_wr_data_i[k*8 +: 8];
          end
        end
      end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) begin
        vrf_r_q <= '0;
      end else begin
        vrf_r_q <= vrf_r_d;
      end
    end

    assign vrf_q[r] = vrf_r_q;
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
