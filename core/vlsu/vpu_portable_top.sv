// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Host-Agnostic & Memory-Backend-Agnostic RVV 1.0 VPU / VLSU Top.
//              Instantiates vpu_sequencer, vpu_vrf, vlsu_core, and vpu_valu
//              using ONLY the three generic interfaces from vlsu_if_pkg:
//                1. Host control interface (issue / commit / result)
//                2. Memory backend request / response interface
//                3. Explicit host <-> VLSU ordering handshake

module vpu_portable_top
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter int unsigned VLSU_ST_TIDS           = 2, // in-flight store TIDs (2..4)
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b0,
    parameter int unsigned XLEN                   = VLSU_HOST_XLEN,
    parameter int unsigned ADDR_W                 = VLSU_ADDR_W,
    parameter int unsigned DATA_W                 = VLSU_DATA_W,
    parameter int unsigned TID_W                  = VLSU_TID_W,
    parameter type         mem_req_t              = vlsu_mem_req_t,
    parameter type         mem_rsp_t              = vlsu_mem_rsp_t
) (
    input  logic                  clk_i,
    input  logic                  rst_ni,

    // 1. Host-Agnostic Control Interface (Issue / Commit / Result)
    input  logic                  host_issue_valid_i,
    output logic                  host_issue_ready_o,
    input  vlsu_host_issue_req_t  host_issue_req_i,
    output vlsu_host_issue_resp_t host_issue_resp_o,

    input  logic                  host_commit_valid_i,
    input  vlsu_host_commit_t     host_commit_i,

    output logic                  host_result_valid_o,
    input  logic                  host_result_ready_i,
    output vlsu_host_result_t     host_result_o,

    // 2. Backend-Agnostic Memory Interface
    output logic                  mem_req_valid_o,
    input  logic                  mem_req_ready_i,
    output mem_req_t              mem_req_o,

    input  logic                  mem_rsp_valid_i,
    output logic                  mem_rsp_ready_o,
    input  mem_rsp_t              mem_rsp_i,

    // 3. Explicit Host <-> VLSU Ordering Handshake
    input  logic                  host_stbuf_empty_i,
    output logic                  vlsu_st_pending_o,
    output logic                  vlsu_st_addr_valid_o,
    output logic [ADDR_W-1:0]     vlsu_st_addr_o,

    // 4. Performance Telemetry Outputs
    output logic                  perf_issue_stall_o,
    output logic                  vlsu_busy_o,
    output logic                  valu_busy_o
);

  // ---------------------------------------------------------------------------
  // Internal Interconnects
  // ---------------------------------------------------------------------------
  // Sequencer <-> VRF
  logic                           vrf_seq_wr_en;
  logic [4:0]                     vrf_seq_wr_vreg;
  logic [VLENB-1:0]               vrf_seq_wr_be;
  logic [VLEN-1:0]                vrf_seq_wr_data;
  logic [4:0]                     vrf_seq_rd_vreg;
  logic [VLEN-1:0]                vrf_seq_rd_data;

  // VLSU Core <-> VRF
  logic [VLSU_WR_PORTS-1:0]       vrf_vlsu_wr_en;
  logic [VLSU_WR_PORTS-1:0][4:0]  vrf_vlsu_wr_vreg;
  logic [VLSU_WR_PORTS-1:0][5:0]  vrf_vlsu_wr_boff;
  logic [VLSU_WR_PORTS-1:0][7:0]  vrf_vlsu_wr_be;
  logic [VLSU_WR_PORTS-1:0][63:0] vrf_vlsu_wr_data;
  logic [4:0]                     vrf_vlsu_rd0_vreg;
  logic [VLEN-1:0]                vrf_vlsu_rd0_data;
  logic [4:0]                     vrf_vlsu_rd1_vreg;
  logic [VLEN-1:0]                vrf_vlsu_rd1_data;
  logic [4:0]                     vrf_vlsu_rd2_vreg;
  logic [VLEN-1:0]                vrf_vlsu_rd2_data;
  logic [VLEN-1:0]                vrf_v0_mask;

  // Sequencer <-> VLSU Core
  logic                           vlsu_disp_valid;
  logic                           vlsu_disp_ready;
  vlsu_uop_t                      vlsu_disp_uop;
  logic                           vlsu_disp_commit;
  logic                           vlsu_disp_kill;
  logic                           vlsu_commit_valid;
  logic [VLSU_CMD_ID_W-1:0]       vlsu_commit_cmd_id;
  logic                           vlsu_commit_kill;
  logic                           vlsu_ld_done_valid;
  logic [VLSU_CMD_ID_W-1:0]       vlsu_ld_done_cmd_id;
  logic                           vlsu_ff_vl_valid;
  logic [VL_W-1:0]                vlsu_ff_vl;
  logic                           vlsu_ff_exc;
  logic                           vlsu_st_done_valid;
  logic [VLSU_CMD_ID_W-1:0]       vlsu_st_done_cmd_id;

  // Sequencer <-> VALU & VALU <-> VRF interconnects
  logic                           valu_disp_valid;
  logic                           valu_disp_ready;
  valu_uop_t                      valu_disp_uop;
  logic                           valu_disp_commit;
  logic                           valu_disp_kill;
  logic                           valu_commit_valid;
  logic [VLSU_CMD_ID_W-1:0]       valu_commit_cmd_id;
  logic                           valu_commit_kill;
  logic                           valu_done_valid;
  logic [VLSU_CMD_ID_W-1:0]       valu_done_cmd_id;

  logic [2:0]                     valu_rd_req_valid;  // 0 = vs2, 1 = vs1, 2 = vd
  logic [2:0]                     valu_rd_req_ready;
  vrf_dword_t [2:0]               valu_rd_req;
  logic [2:0]                     valu_rd_rsp_valid_q;
  logic [2:0]                     valu_rd_rsp_ready;
  logic [2:0][DLEN-1:0]           valu_rd_rsp_data_q;
  logic [2:0][VLEN-1:0]           vrf_valu_rd_data;
  logic                           valu_wr_valid;
  vrf_dword_t                     valu_wr;
  logic [DLENB-1:0]               valu_wr_be;
  logic [DLEN-1:0]                valu_wr_data;
  logic                           valu_wr_note_valid; // for chaining (Phase 5, step 6), not used yet
  vrf_wr_note_t                   valu_wr_note;

  // ---------------------------------------------------------------------------
  // 1. Centralized VPU Sequencer & Scoreboard
  // ---------------------------------------------------------------------------
  vpu_sequencer #(
      .XLEN   (XLEN),
      .ADDR_W (ADDR_W)
  ) i_vpu_sequencer (
      .clk_i                (clk_i),
      .rst_ni               (rst_ni),
      .host_issue_valid_i   (host_issue_valid_i),
      .host_issue_ready_o   (host_issue_ready_o),
      .host_issue_req_i     (host_issue_req_i),
      .host_issue_resp_o    (host_issue_resp_o),
      .host_commit_valid_i  (host_commit_valid_i),
      .host_commit_i        (host_commit_i),
      .host_result_valid_o  (host_result_valid_o),
      .host_result_ready_i  (host_result_ready_i),
      .host_result_o        (host_result_o),
      .vrf_seq_wr_en_o      (vrf_seq_wr_en),
      .vrf_seq_wr_vreg_o    (vrf_seq_wr_vreg),
      .vrf_seq_wr_be_o      (vrf_seq_wr_be),
      .vrf_seq_wr_data_o    (vrf_seq_wr_data),
      .vrf_seq_rd_vreg_o    (vrf_seq_rd_vreg),
      .vrf_seq_rd_data_i    (vrf_seq_rd_data),
      .vlsu_disp_valid_o    (vlsu_disp_valid),
      .vlsu_disp_ready_i    (vlsu_disp_ready),
      .vlsu_disp_uop_o      (vlsu_disp_uop),
      .vlsu_disp_commit_o   (vlsu_disp_commit),
      .vlsu_disp_kill_o     (vlsu_disp_kill),
      .vlsu_commit_valid_o  (vlsu_commit_valid),
      .vlsu_commit_cmd_id_o (vlsu_commit_cmd_id),
      .vlsu_commit_kill_o   (vlsu_commit_kill),
      .vlsu_ld_done_valid_i (vlsu_ld_done_valid),
      .vlsu_ld_done_cmd_id_i(vlsu_ld_done_cmd_id),
      .vlsu_ff_vl_valid_i   (vlsu_ff_vl_valid),
      .vlsu_ff_vl_i         (vlsu_ff_vl),
      .vlsu_ff_exc_i        (vlsu_ff_exc),
      .vlsu_st_done_valid_i (vlsu_st_done_valid),
      .vlsu_st_done_cmd_id_i(vlsu_st_done_cmd_id),
      .valu_disp_valid_o    (valu_disp_valid),
      .valu_disp_ready_i    (valu_disp_ready),
      .valu_disp_uop_o      (valu_disp_uop),
      .valu_disp_commit_o   (valu_disp_commit),
      .valu_disp_kill_o     (valu_disp_kill),
      .valu_commit_valid_o  (valu_commit_valid),
      .valu_commit_cmd_id_o (valu_commit_cmd_id),
      .valu_commit_kill_o   (valu_commit_kill),
      .valu_done_valid_i    (valu_done_valid),
      .valu_done_cmd_id_i   (valu_done_cmd_id),
      .perf_issue_stall_o   (perf_issue_stall_o)
  );

  // ---------------------------------------------------------------------------
  // 2. Shared 32 x 512-bit Vector Register File
  // ---------------------------------------------------------------------------
  vpu_vrf #(
      .N_VLSU_WR (VLSU_WR_PORTS)
  ) i_vpu_vrf (
      .clk_i           (clk_i),
      .rst_ni          (rst_ni),
      .vlsu_wr_en_i    (vrf_vlsu_wr_en),
      .vlsu_wr_vreg_i  (vrf_vlsu_wr_vreg),
      .vlsu_wr_boff_i  (vrf_vlsu_wr_boff),
      .vlsu_wr_be_i    (vrf_vlsu_wr_be),
      .vlsu_wr_data_i  (vrf_vlsu_wr_data),
      .seq_wr_en_i     (vrf_seq_wr_en),
      .seq_wr_vreg_i   (vrf_seq_wr_vreg),
      .seq_wr_be_i     (vrf_seq_wr_be),
      .seq_wr_data_i   (vrf_seq_wr_data),
      .valu_wr_en_i    (valu_wr_valid),
      .valu_wr_vreg_i  (valu_wr.vreg),
      .valu_wr_be_i    (VLENB'(valu_wr_be) << {valu_wr.word, $clog2(DLENB)'(0)}),
      .valu_wr_data_i  ({(VLEN / DLEN) {valu_wr_data}}),
      .vlsu_rd0_vreg_i (vrf_vlsu_rd0_vreg),
      .vlsu_rd0_data_o (vrf_vlsu_rd0_data),
      .vlsu_rd1_vreg_i (vrf_vlsu_rd1_vreg),
      .vlsu_rd1_data_o (vrf_vlsu_rd1_data),
      .vlsu_rd2_vreg_i (vrf_vlsu_rd2_vreg),
      .vlsu_rd2_data_o (vrf_vlsu_rd2_data),
      .seq_rd_vreg_i   (vrf_seq_rd_vreg),
      .seq_rd_data_o   (vrf_seq_rd_data),
      .valu_rd0_vreg_i (valu_rd_req[0].vreg),
      .valu_rd0_data_o (vrf_valu_rd_data[0]),
      .valu_rd1_vreg_i (valu_rd_req[1].vreg),
      .valu_rd1_data_o (vrf_valu_rd_data[1]),
      .valu_rd2_vreg_i (valu_rd_req[2].vreg),
      .valu_rd2_data_o (vrf_valu_rd_data[2]),
      .v0_mask_o       (vrf_v0_mask)
  );

  // ---------------------------------------------------------------------------
  // 3. Modular VLSU Core (EARTH + WarpPool Load Coalescer & Store Bypass)
  // ---------------------------------------------------------------------------
  vlsu_core #(
      .ENABLE_VLSU_COALESCE   (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT     (VLSU_COALESCE_WAIT),
      .ST_TIDS                (VLSU_ST_TIDS),
      .ENABLE_HOST_ORDER_SYNC (ENABLE_HOST_ORDER_SYNC),
      .ADDR_W                 (ADDR_W),
      .DATA_W                 (DATA_W),
      .TID_W                  (TID_W),
      .mem_req_t              (mem_req_t),
      .mem_rsp_t              (mem_rsp_t)
  ) i_vlsu_core (
      .clk_i                (clk_i),
      .rst_ni               (rst_ni),
      .vlsu_disp_valid_i    (vlsu_disp_valid),
      .vlsu_disp_ready_o    (vlsu_disp_ready),
      .vlsu_disp_uop_i      (vlsu_disp_uop),
      .vlsu_disp_commit_i   (vlsu_disp_commit),
      .vlsu_disp_kill_i     (vlsu_disp_kill),
      .vlsu_commit_valid_i  (vlsu_commit_valid),
      .vlsu_commit_cmd_id_i (vlsu_commit_cmd_id),
      .vlsu_commit_kill_i   (vlsu_commit_kill),
      .vlsu_ld_done_valid_o (vlsu_ld_done_valid),
      .vlsu_ld_done_cmd_id_o(vlsu_ld_done_cmd_id),
      .vlsu_ff_vl_valid_o   (vlsu_ff_vl_valid),
      .vlsu_ff_vl_o         (vlsu_ff_vl),
      .vlsu_ff_exc_o        (vlsu_ff_exc),
      .vlsu_st_done_valid_o (vlsu_st_done_valid),
      .vlsu_st_done_cmd_id_o(vlsu_st_done_cmd_id),
      .vlsu_busy_o          (vlsu_busy_o),
      .vrf_wr_en_o          (vrf_vlsu_wr_en),
      .vrf_wr_vreg_o        (vrf_vlsu_wr_vreg),
      .vrf_wr_boff_o        (vrf_vlsu_wr_boff),
      .vrf_wr_be_o          (vrf_vlsu_wr_be),
      .vrf_wr_data_o        (vrf_vlsu_wr_data),
      .vrf_rd0_vreg_o       (vrf_vlsu_rd0_vreg),
      .vrf_rd0_data_i       (vrf_vlsu_rd0_data),
      .vrf_rd1_vreg_o       (vrf_vlsu_rd1_vreg),
      .vrf_rd1_data_i       (vrf_vlsu_rd1_data),
      .vrf_rd2_vreg_o       (vrf_vlsu_rd2_vreg),
      .vrf_rd2_data_i       (vrf_vlsu_rd2_data),
      .v0_mask_i            (vrf_v0_mask),
      .mem_req_valid_o      (mem_req_valid_o),
      .mem_req_ready_i      (mem_req_ready_i),
      .mem_req_o            (mem_req_o),
      .mem_rsp_valid_i      (mem_rsp_valid_i),
      .mem_rsp_ready_o      (mem_rsp_ready_o),
      .mem_rsp_i            (mem_rsp_i),
      .host_stbuf_empty_i   (host_stbuf_empty_i),
      .vlsu_st_pending_o    (vlsu_st_pending_o),
      .vlsu_st_addr_valid_o (vlsu_st_addr_valid_o),
      .vlsu_st_addr_o       (vlsu_st_addr_o)
  );

  // ---------------------------------------------------------------------------
  // 4. Integer VALU
  // ---------------------------------------------------------------------------
  // Read ports: the flip-flop VRF answers in the same cycle. One register per port makes it look like the
  // synchronous-read VRF that the handshakes of vpu_valu are made for. Writes are always taken.
  for (genvar p = 0; p < 3; p++) begin : gen_valu_rd
    assign valu_rd_req_ready[p] = !valu_rd_rsp_valid_q[p] || valu_rd_rsp_ready[p];

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni)                                          valu_rd_rsp_valid_q[p] <= 1'b0;
      else if (valu_rd_req_valid[p] && valu_rd_req_ready[p]) valu_rd_rsp_valid_q[p] <= 1'b1;
      else if (valu_rd_rsp_ready[p])                        valu_rd_rsp_valid_q[p] <= 1'b0;
    end
    always_ff @(posedge clk_i) begin
      if (valu_rd_req_valid[p] && valu_rd_req_ready[p]) begin
        valu_rd_rsp_data_q[p] <= vrf_valu_rd_data[p][valu_rd_req[p].word * DLEN +: DLEN];
      end
    end
  end

  vpu_valu i_vpu_valu (
      .clk_i               (clk_i),
      .rst_ni              (rst_ni),
      .valu_disp_valid_i   (valu_disp_valid),
      .valu_disp_ready_o   (valu_disp_ready),
      .valu_disp_uop_i     (valu_disp_uop),
      .valu_disp_commit_i  (valu_disp_commit),
      .valu_disp_kill_i    (valu_disp_kill),
      .valu_commit_valid_i (valu_commit_valid),
      .valu_commit_cmd_id_i(valu_commit_cmd_id),
      .valu_commit_kill_i  (valu_commit_kill),
      .valu_done_valid_o   (valu_done_valid),
      .valu_done_cmd_id_o  (valu_done_cmd_id),
      .valu_busy_o         (valu_busy_o),
      .vrf_rd_req_valid_o  (valu_rd_req_valid),
      .vrf_rd_req_ready_i  (valu_rd_req_ready),
      .vrf_rd_req_o        (valu_rd_req),
      .vrf_rd_rsp_valid_i  (valu_rd_rsp_valid_q),
      .vrf_rd_rsp_ready_o  (valu_rd_rsp_ready),
      .vrf_rd_rsp_data_i   (valu_rd_rsp_data_q),
      .v0_mask_i           (vrf_v0_mask),
      .vrf_wr_valid_o      (valu_wr_valid),
      .vrf_wr_ready_i      (1'b1),
      .vrf_wr_o            (valu_wr),
      .vrf_wr_be_o         (valu_wr_be),
      .vrf_wr_data_o       (valu_wr_data),
      .vrf_wr_note_valid_o (valu_wr_note_valid),
      .vrf_wr_note_o       (valu_wr_note)
  );

endmodule
