// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: 32 x 512-bit vector register file in LUTRAM: 4 banks of 64 x 64 bits, three read copies.
//              - 64-bit word w of register v is in bank (v + w) mod 4, row {v, w[2]} (vrf_bank, vrf_row). The words
//                of a register, and the same word of consecutive registers, are in different banks.
//              - Every RAM has one write port. Per bank and cycle one writer is taken: the sequencer, which cannot
//                wait, then the VLSU, then the VALU. A VALU write that has lost goes before the VLSU in the next
//                cycle. Who loses keeps valid and data, nothing is queued here.
//              - Reads are synchronous: request and grant in cycle t, the data is registered at the end of t. The
//                registers are the response registers of the VALU ports below and the LUTRAM queues of vlsu_core.
//              - Two read copies have an arbitration, in the order listed in section 3. The third one belongs to the
//                sequencer, whose data leaves through the result channel in the same cycle: behind the arbitration
//                the late requests of the VALU would be in that path, and a register costs vmv.x.s a cycle.
//              - v0 is also kept in flip-flops, because the mask is needed in other places at the same time. It is
//                written by the same four bank ports, so it cannot differ from the RAM.
//              - The registers have no reset. They start at 0 after configuration.

module vpu_vrf
  import vpu_pkg::*;
(
    input  logic                                clk_i,
    input  logic                                rst_ni,

    // VLSU write ports: never both in the same bank, ready for both together
    input  logic      [VLSU_WR_PORTS-1:0]       vlsu_wr_valid_i,
    output logic                                vlsu_wr_ready_o,
    input  vrf_word_t [VLSU_WR_PORTS-1:0]       vlsu_wr_i,
    input  logic      [VLSU_WR_PORTS-1:0][7:0]  vlsu_wr_be_i,
    input  logic      [VLSU_WR_PORTS-1:0][63:0] vlsu_wr_data_i,

    // VALU write port
    input  logic                                valu_wr_valid_i,
    output logic                                valu_wr_ready_o,
    input  vrf_word_t                           valu_wr_i,
    input  logic [7:0]                          valu_wr_be_i,
    input  logic [63:0]                         valu_wr_data_i,

    // Sequencer write port, always taken, from a register: word 0 with byte enables (vmv.s.x), or words 4..7 (hi, legacy zeroing)
    input  logic                                seq_wr_valid_i,
    input  logic                                seq_wr_hi_i,
    input  logic [4:0]                          seq_wr_vreg_i,
    input  logic [7:0]                          seq_wr_be_i,
    input  logic [63:0]                         seq_wr_data_i,

    // VALU read ports (0 = vs2, 1 = vs1, 2 = vd) with a response register each
    input  logic      [2:0]                     valu_rd_req_valid_i,
    output logic      [2:0]                     valu_rd_req_ready_o,
    input  vrf_word_t [2:0]                     valu_rd_req_i,
    output logic      [2:0]                     valu_rd_rsp_valid_o,
    input  logic      [2:0]                     valu_rd_rsp_ready_i,
    output logic      [2:0][63:0]               valu_rd_rsp_data_o,

    // VLSU read ports (0 = store data, 1 = load index, 2 = store index). Data comes with ready.
    input  logic      [2:0]                     vlsu_rd_valid_i,
    output logic      [2:0]                     vlsu_rd_ready_o,
    input  vrf_word_t [2:0]                     vlsu_rd_i,
    output logic      [2:0][63:0]               vlsu_rd_data_o,

    // Sequencer read port (vmv.x.s, legacy VEXT), from a register, data in the same cycle. valid is only for the checks
    input  logic                                seq_rd_valid_i,
    input  vrf_word_t                           seq_rd_i,
    output logic [63:0]                         seq_rd_data_o,

    output logic [VLEN-1:0]                     v0_mask_o
);

  localparam int unsigned N_BANK = 4;
  localparam int unsigned N_ROW  = NUM_VREGS * VLEN / 64 / N_BANK;
  localparam int unsigned N_COPY = 3;

  // ---------------------------------------------------------------------------
  // 1. Write arbitration, per bank
  // ---------------------------------------------------------------------------
  logic                                      valu_first_q; // the VALU write has lost in the last cycle
  logic [N_BANK-1:0]                         wr_en, wr_valu_gnt;
  logic [N_BANK-1:0][VLSU_WR_PORTS-1:0]      wr_vlsu_lost;
  logic [N_BANK-1:0][5:0]                    wr_row;
  logic [N_BANK-1:0][7:0]                    wr_be;
  logic [N_BANK-1:0][63:0]                   wr_data;

  for (genvar b = 0; b < N_BANK; b++) begin : gen_wr
    logic                     seq_hit, valu_hit;
    logic [VLSU_WR_PORTS-1:0] vlsu_hit, vlsu_gnt;

    always_comb begin
      // Words 4..7 of a register are in four different banks, all in row {vreg, 1}
      seq_hit  = seq_wr_valid_i && (seq_wr_hi_i || (seq_wr_vreg_i[1:0] == 2'(b)));
      valu_hit = valu_wr_valid_i && (vrf_bank(valu_wr_i) == 2'(b));
      for (int p = 0; p < VLSU_WR_PORTS; p++) begin
        vlsu_hit[p] = vlsu_wr_valid_i[p] && (vrf_bank(vlsu_wr_i[p]) == 2'(b));
      end

      vlsu_gnt        = vlsu_hit & ~{VLSU_WR_PORTS{seq_hit || (valu_hit && valu_first_q)}};
      wr_valu_gnt[b]  = valu_hit && !seq_hit && (valu_first_q || !(|vlsu_hit));
      wr_vlsu_lost[b] = vlsu_hit & ~vlsu_gnt;

      wr_en[b]   = seq_hit || wr_valu_gnt[b] || (|vlsu_gnt);
      wr_row[b]  = vrf_row(valu_wr_i);
      wr_be[b]   = valu_wr_be_i;
      wr_data[b] = valu_wr_data_i;
      if (seq_hit) begin
        wr_row[b]  = {seq_wr_vreg_i, seq_wr_hi_i};
        wr_be[b]   = seq_wr_hi_i ? 8'hFF : seq_wr_be_i;
        wr_data[b] = seq_wr_data_i;
      end else if (!wr_valu_gnt[b]) begin
        for (int p = 0; p < VLSU_WR_PORTS; p++) begin
          if (vlsu_hit[p]) begin
            wr_row[b]  = vrf_row(vlsu_wr_i[p]);
            wr_be[b]   = vlsu_wr_be_i[p];
            wr_data[b] = vlsu_wr_data_i[p];
          end
        end
      end
    end
  end

  // If only one of the two VLSU words is taken, both are written again in the next cycle, with the same data
  assign vlsu_wr_ready_o = !(|wr_vlsu_lost);
  assign valu_wr_ready_o = |wr_valu_gnt;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) valu_first_q <= 1'b0;
    else         valu_first_q <= valu_wr_valid_i && !valu_wr_ready_o;
  end

  // ---------------------------------------------------------------------------
  // 2. Banks: three read copies, one 64 x 8-bit RAM per byte lane, one write port
  // ---------------------------------------------------------------------------
  logic [N_COPY-1:0][N_BANK-1:0][5:0]  rd_row;
  logic [N_COPY-1:0][N_BANK-1:0][63:0] rd_bank;

  for (genvar c = 0; c < N_COPY; c++) begin : gen_copy
    for (genvar b = 0; b < N_BANK; b++) begin : gen_bank
      for (genvar k = 0; k < 8; k++) begin : gen_lane
        (* ram_style = "distributed" *) logic [7:0] mem_q [N_ROW] = '{default: 8'd0};
        always_ff @(posedge clk_i) begin
          if (wr_en[b] && wr_be[b][k]) mem_q[wr_row[b]] <= wr_data[b][k*8 +: 8];
        end
        assign rd_bank[c][b][k*8 +: 8] = mem_q[rd_row[c][b]];
      end
    end
  end

  logic [7:0][63:0] v0_q = '0;
  always_ff @(posedge clk_i) begin
    for (int b = 0; b < N_BANK; b++) begin
      for (int k = 0; k < 8; k++) begin
        if (wr_en[b] && (wr_row[b][5:1] == 5'd0) && wr_be[b][k]) begin
          v0_q[{wr_row[b][0], 2'(b)}][k*8 +: 8] <= wr_data[b][k*8 +: 8];
        end
      end
    end
  end
  assign v0_mask_o = v0_q;

  // ---------------------------------------------------------------------------
  // 3. Read arbitration, highest priority first
  //      copy 0: VALU vs2, store data
  //      copy 1: VALU vd, VALU vs1, store index, load index
  //      copy 2: sequencer
  //    vd has to be before vs1: vmacc asks for vd in a later stage than for vs1, and that stage must be able to
  //    move on. The VALU goes before the VLSU, which fetches ahead. It cannot lock out an access of the VLSU for
  //    good: the host retires in order and stops issuing when that instruction does not finish.
  //    Store data and load index are last, because the VLSU also uses these ports to ask for a word that it may not
  //    need (vlsu_core, section 4). Such a request comes in the issue cycle, in which a vmv.s.x just before it is
  //    still on its way into the RAM and has no lock any more. Ports 0 and 1 get the written bytes directly.
  // ---------------------------------------------------------------------------
  function automatic logic clash(input logic valid, input vrf_word_t a, input vrf_word_t b);
    return valid && (vrf_bank(a) == vrf_bank(b));
  endfunction

  function automatic logic seq_writes(input vrf_word_t a); // the sequencer writes this word in this cycle
    return seq_wr_valid_i && (seq_wr_vreg_i == a.vreg) && (seq_wr_hi_i ? a.word[2] : (a.word == 3'd0));
  endfunction

  logic vs2_gnt, vs1_gnt, vd_gnt, sd_gnt, li_gnt, si_gnt;

  assign vs2_gnt = valu_rd_req_valid_i[0];
  assign sd_gnt  = vlsu_rd_valid_i[0]     && !clash(valu_rd_req_valid_i[0], valu_rd_req_i[0], vlsu_rd_i[0]);
  assign vd_gnt  = valu_rd_req_valid_i[2];
  assign vs1_gnt = valu_rd_req_valid_i[1] && !clash(valu_rd_req_valid_i[2], valu_rd_req_i[2], valu_rd_req_i[1]);
  assign si_gnt  = vlsu_rd_valid_i[2]     && !clash(valu_rd_req_valid_i[2], valu_rd_req_i[2], vlsu_rd_i[2])
                                          && !clash(valu_rd_req_valid_i[1], valu_rd_req_i[1], vlsu_rd_i[2]);
  assign li_gnt  = vlsu_rd_valid_i[1]     && !clash(valu_rd_req_valid_i[2], valu_rd_req_i[2], vlsu_rd_i[1])
                                          && !clash(valu_rd_req_valid_i[1], valu_rd_req_i[1], vlsu_rd_i[1])
                                          && !clash(vlsu_rd_valid_i[2],     vlsu_rd_i[2],     vlsu_rd_i[1]);

  for (genvar b = 0; b < N_BANK; b++) begin : gen_rd_row
    assign rd_row[0][b] = ({6{vs2_gnt && (vrf_bank(valu_rd_req_i[0]) == 2'(b))}} & vrf_row(valu_rd_req_i[0]))
                        | ({6{sd_gnt  && (vrf_bank(vlsu_rd_i[0])     == 2'(b))}} & vrf_row(vlsu_rd_i[0]));
    assign rd_row[1][b] = ({6{vd_gnt  && (vrf_bank(valu_rd_req_i[2]) == 2'(b))}} & vrf_row(valu_rd_req_i[2]))
                        | ({6{vs1_gnt && (vrf_bank(valu_rd_req_i[1]) == 2'(b))}} & vrf_row(valu_rd_req_i[1]))
                        | ({6{li_gnt  && (vrf_bank(vlsu_rd_i[1])     == 2'(b))}} & vrf_row(vlsu_rd_i[1]))
                        | ({6{si_gnt  && (vrf_bank(vlsu_rd_i[2])     == 2'(b))}} & vrf_row(vlsu_rd_i[2]));
    assign rd_row[2][b] = vrf_row(seq_rd_i);
  end

  assign vlsu_rd_ready_o   = {si_gnt, li_gnt, sd_gnt};
  assign vlsu_rd_data_o[2] = rd_bank[1][vrf_bank(vlsu_rd_i[2])];
  for (genvar p = 0; p < 2; p++) begin : gen_vlsu_fwd
    logic [63:0] ram;
    logic        fwd;
    assign ram = rd_bank[p][vrf_bank(vlsu_rd_i[p])];
    assign fwd = seq_writes(vlsu_rd_i[p]);
    for (genvar k = 0; k < 8; k++) begin : gen_lane
      assign vlsu_rd_data_o[p][k*8 +: 8] = (fwd && (seq_wr_hi_i || seq_wr_be_i[k])) ? seq_wr_data_i[k*8 +: 8] : ram[k*8 +: 8];
    end
  end
  assign seq_rd_data_o     = rd_bank[2][vrf_bank(seq_rd_i)];

  // VALU response registers. A request whose register is still full keeps its bank from the ports below it.
  logic [2:0]       valu_rd_gnt;
  logic [2:0][63:0] valu_rd_word;
  assign valu_rd_gnt     = {vd_gnt, vs1_gnt, vs2_gnt};
  assign valu_rd_word[0] = rd_bank[0][vrf_bank(valu_rd_req_i[0])];
  assign valu_rd_word[1] = rd_bank[1][vrf_bank(valu_rd_req_i[1])];
  assign valu_rd_word[2] = rd_bank[1][vrf_bank(valu_rd_req_i[2])];

  for (genvar p = 0; p < 3; p++) begin : gen_valu_rsp
    logic        rsp_valid_q;
    logic [63:0] rsp_data_q;
    logic        fire;

    assign valu_rd_req_ready_o[p] = valu_rd_gnt[p] && (!rsp_valid_q || valu_rd_rsp_ready_i[p]);
    assign fire                   = valu_rd_req_valid_i[p] && valu_rd_req_ready_o[p];
    assign valu_rd_rsp_valid_o[p] = rsp_valid_q;
    assign valu_rd_rsp_data_o[p]  = rsp_data_q;

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni)                     rsp_valid_q <= 1'b0;
      else if (fire)                   rsp_valid_q <= 1'b1;
      else if (valu_rd_rsp_ready_i[p]) rsp_valid_q <= 1'b0;
    end
    always_ff @(posedge clk_i) if (fire) rsp_data_q <= valu_rd_word[p];
  end

`ifndef SYNTHESIS
  initial begin
    if ((DLEN != 64) || (VLSU_WR_PORTS != 2)) $fatal(1, "[vpu_vrf] built for DLEN = 64 and VLSU_WR_PORTS = 2");
  end

  // Register view for the testbenches
  logic [NUM_VREGS-1:0][7:0][63:0] vrf_q;
  for (genvar v = 0; v < NUM_VREGS; v++) begin : gen_view
    for (genvar w = 0; w < 8; w++) begin : gen_word
      for (genvar k = 0; k < 8; k++) begin : gen_lane
        assign vrf_q[v][w][k*8 +: 8] = gen_copy[0].gen_bank[(v + w) % N_BANK].gen_lane[k].mem_q[v*2 + w/4];
      end
    end
  end

  a_v0_copy : assert property (@(posedge clk_i) vrf_q[0] == v0_q)
  else $error("[vpu_vrf] the copy of v0 differs from the RAM");
  a_vlsu_banks : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (&vlsu_wr_valid_i) |-> (vrf_bank(vlsu_wr_i[0]) != vrf_bank(vlsu_wr_i[1])))
  else $error("[vpu_vrf] both VLSU writes in one bank");
  // One cycle behind the VLSU, and at most one more per sequencer write in the way
  a_valu_wait : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (valu_wr_valid_i && valu_first_q && !seq_wr_valid_i) |-> valu_wr_ready_o)
  else $error("[vpu_vrf] the VALU write has lost twice");

  // The register locks of vpu_sequencer must keep every read away from a word that is written in the same cycle:
  // it would get the old data. For the VLSU this only holds for the words that it keeps: see vpu_portable_top.
  function automatic logic being_written(input vrf_word_t a);
    return wr_en[vrf_bank(a)] && (wr_row[vrf_bank(a)] == vrf_row(a));
  endfunction
  a_rd_lock : assert property (@(posedge clk_i) disable iff (!rst_ni)
      !((vs2_gnt && being_written(valu_rd_req_i[0])) || (vs1_gnt && being_written(valu_rd_req_i[1])) ||
        (vd_gnt  && being_written(valu_rd_req_i[2])) || (seq_rd_valid_i && being_written(seq_rd_i))))
  else $error("[vpu_vrf] a word is read in the cycle in which it is written");
`endif

endmodule
