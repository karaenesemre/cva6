// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Modular RVV 1.0 VPU / VLSU Top-Level Wrapper (Phase 2D)
//              Preserves the exact ariane.sv port and parameter interface while
//              cleanly wiring:
//                - vpu_sequencer (CV-X-IF front-end, RVV 1.0 + legacy decoder,
//                  internal vtype/vl/vstart CSRs, 32-reg VRF scoreboard, VALU hook)
//                - vpu_vrf       (shared 32 x 512-bit VRF with byte-granular scatter
//                  write ports, dedicated v0 mask port, and VALU port hooks)
//                - vlsu_core     (EARTH + WarpPool load coalescer, unaligned gearbox,
//                  commit-gated store bypass path, HPDcache requester)
//                - cvxif_example_coprocessor (CUS_ADD / CUS_NOP / compressed bypass)

module vlsu_top
  import vpu_pkg::*;
#(
    // VLSU Coalescer & Behavioral VALU Parameters
    parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT   = 4,
    parameter int unsigned VALU_LATENCY         = 1,
    // CVXIF Types
    parameter int unsigned NrRgprPorts          = 2,
    parameter int unsigned XLEN                 = 64,
    parameter int unsigned PLEN                 = 56,
    parameter int unsigned DcacheIdWidth        = 4,
    parameter type         readregflags_t       = logic,
    parameter type         writeregflags_t      = logic,
    parameter type         id_t                 = logic,
    parameter type         hartid_t             = logic,
    parameter type         x_compressed_req_t   = logic,
    parameter type         x_compressed_resp_t  = logic,
    parameter type         x_issue_req_t        = logic,
    parameter type         x_issue_resp_t       = logic,
    parameter type         x_register_t         = logic,
    parameter type         x_commit_t           = logic,
    parameter type         x_result_t           = logic,
    parameter type         cvxif_req_t          = logic,
    parameter type         cvxif_resp_t         = logic
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,
    // CV-X-IF interface
    input  cvxif_req_t               cvxif_req_i,
    output cvxif_resp_t              cvxif_resp_o,
    // Direct physically-indexed HPDcache requester port
    output logic                     vlsu_dcache_req_valid_o,
    input  logic                     vlsu_dcache_req_ready_i,
    output logic                     vlsu_dcache_req_we_o,
    output logic [PLEN-1:0]          vlsu_dcache_req_paddr_o,
    output logic [DcacheIdWidth-1:0] vlsu_dcache_req_tid_o,
    output logic [2:0]               vlsu_dcache_req_size_o,
    output logic [XLEN/8-1:0]        vlsu_dcache_req_be_o,
    output logic [XLEN-1:0]          vlsu_dcache_req_wdata_o,
    output logic                     vlsu_dcache_req_cacheable_o,
    output logic                     vlsu_dcache_req_bufferable_o,
    input  logic                     vlsu_dcache_rsp_valid_i,
    input  logic [XLEN-1:0]          vlsu_dcache_rsp_rdata_i,
    input  logic [DcacheIdWidth-1:0] vlsu_dcache_rsp_tid_i,
    input  logic                     vlsu_dcache_rsp_error_i,
    input  logic                     vlsu_dcache_rsp_aborted_i
);

  // ---------------------------------------------------------------------------
  // Internal Interconnects
  // ---------------------------------------------------------------------------
  cvxif_req_t  copro_cvxif_req;
  cvxif_resp_t copro_cvxif_resp;

  // Sequencer <-> VRF
  logic             vrf_seq_wr_en;
  logic [4:0]       vrf_seq_wr_vreg;
  logic [VLENB-1:0] vrf_seq_wr_be;
  logic [VLEN-1:0]  vrf_seq_wr_data;
  logic [4:0]       vrf_seq_rd_vreg;
  logic [VLEN-1:0]  vrf_seq_rd_data;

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
  logic                     vlsu_disp_valid;
  logic                     vlsu_disp_ready;
  vlsu_uop_t                vlsu_disp_uop;
  logic                     vlsu_disp_commit;
  logic                     vlsu_disp_kill;
  logic                     vlsu_commit_valid;
  logic [VLSU_CMD_ID_W-1:0] vlsu_commit_cmd_id;
  logic                     vlsu_commit_kill;
  logic                     vlsu_ld_done_valid;
  logic [VLSU_CMD_ID_W-1:0] vlsu_ld_done_cmd_id;
  logic                     vlsu_ff_vl_valid;
  logic [VL_W-1:0]          vlsu_ff_vl;
  logic                     vlsu_ff_exc;
  logic                     vlsu_st_done_valid;
  logic [VLSU_CMD_ID_W-1:0] vlsu_st_done_cmd_id;

  // Sequencer <-> VALU & VALU <-> VRF interconnects
  logic                     valu_disp_valid;
  logic                     valu_disp_ready;
  valu_uop_t                valu_disp_uop;
  logic                     valu_disp_kill;
  logic                     valu_commit_valid;
  logic [VLSU_CMD_ID_W-1:0] valu_commit_cmd_id;
  logic                     valu_commit_kill;
  logic                     valu_done_valid;
  logic [VLSU_CMD_ID_W-1:0] valu_done_cmd_id;

  logic                     vrf_valu_wr_en;
  logic [4:0]               vrf_valu_wr_vreg;
  logic [VLENB-1:0]         vrf_valu_wr_be;
  logic [VLEN-1:0]          vrf_valu_wr_data;
  logic [4:0]               vrf_valu_rd0_vreg;
  logic [VLEN-1:0]          vrf_valu_rd0_data;
  logic [4:0]               vrf_valu_rd1_vreg;
  logic [VLEN-1:0]          vrf_valu_rd1_data;
  logic [4:0]               vrf_valu_rd2_vreg;
  logic [VLEN-1:0]          vrf_valu_rd2_data;

  // Performance telemetry taps
  logic perf_issue_stall;
  logic vlsu_busy;
  logic valu_busy;

  // ---------------------------------------------------------------------------
  // 1. Centralized VPU Sequencer & Scoreboard
  // ---------------------------------------------------------------------------
  vpu_sequencer #(
      .XLEN                (XLEN),
      .PLEN                (PLEN),
      .readregflags_t      (readregflags_t),
      .writeregflags_t     (writeregflags_t),
      .id_t                (id_t),
      .hartid_t            (hartid_t),
      .x_compressed_req_t  (x_compressed_req_t),
      .x_compressed_resp_t (x_compressed_resp_t),
      .x_issue_req_t       (x_issue_req_t),
      .x_issue_resp_t      (x_issue_resp_t),
      .x_register_t        (x_register_t),
      .x_commit_t          (x_commit_t),
      .x_result_t          (x_result_t),
      .cvxif_req_t         (cvxif_req_t),
      .cvxif_resp_t        (cvxif_resp_t)
  ) i_vpu_sequencer (
      .clk_i                (clk_i),
      .rst_ni               (rst_ni),
      .cvxif_req_i          (cvxif_req_i),
      .cvxif_resp_o         (cvxif_resp_o),
      .copro_cvxif_req_o    (copro_cvxif_req),
      .copro_cvxif_resp_i   (copro_cvxif_resp),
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
      .valu_disp_kill_o     (valu_disp_kill),
      .valu_commit_valid_o  (valu_commit_valid),
      .valu_commit_cmd_id_o (valu_commit_cmd_id),
      .valu_commit_kill_o   (valu_commit_kill),
      .valu_done_valid_i    (valu_done_valid),
      .valu_done_cmd_id_i   (valu_done_cmd_id),
      .perf_issue_stall_o   (perf_issue_stall)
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
      .valu_wr_en_i    (vrf_valu_wr_en),
      .valu_wr_vreg_i  (vrf_valu_wr_vreg),
      .valu_wr_be_i    (vrf_valu_wr_be),
      .valu_wr_data_i  (vrf_valu_wr_data),
      .vlsu_rd0_vreg_i (vrf_vlsu_rd0_vreg),
      .vlsu_rd0_data_o (vrf_vlsu_rd0_data),
      .vlsu_rd1_vreg_i (vrf_vlsu_rd1_vreg),
      .vlsu_rd1_data_o (vrf_vlsu_rd1_data),
      .vlsu_rd2_vreg_i (vrf_vlsu_rd2_vreg),
      .vlsu_rd2_data_o (vrf_vlsu_rd2_data),
      .seq_rd_vreg_i   (vrf_seq_rd_vreg),
      .seq_rd_data_o   (vrf_seq_rd_data),
      .valu_rd0_vreg_i (vrf_valu_rd0_vreg),
      .valu_rd0_data_o (vrf_valu_rd0_data),
      .valu_rd1_vreg_i (vrf_valu_rd1_vreg),
      .valu_rd1_data_o (vrf_valu_rd1_data),
      .valu_rd2_vreg_i (vrf_valu_rd2_vreg),
      .valu_rd2_data_o (vrf_valu_rd2_data),
      .v0_mask_o       (vrf_v0_mask)
  );

  // ---------------------------------------------------------------------------
  // 3. Modular VLSU Core (EARTH + WarpPool Load Coalescer & Store Bypass)
  // ---------------------------------------------------------------------------
  vlsu_core #(
      .ENABLE_VLSU_COALESCE (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT   (VLSU_COALESCE_WAIT),
      .XLEN                 (XLEN),
      .PLEN                 (PLEN),
      .DcacheIdWidth        (DcacheIdWidth)
  ) i_vlsu_core (
      .clk_i                       (clk_i),
      .rst_ni                      (rst_ni),
      .vlsu_disp_valid_i           (vlsu_disp_valid),
      .vlsu_disp_ready_o           (vlsu_disp_ready),
      .vlsu_disp_uop_i             (vlsu_disp_uop),
      .vlsu_disp_commit_i          (vlsu_disp_commit),
      .vlsu_disp_kill_i            (vlsu_disp_kill),
      .vlsu_commit_valid_i         (vlsu_commit_valid),
      .vlsu_commit_cmd_id_i        (vlsu_commit_cmd_id),
      .vlsu_commit_kill_i          (vlsu_commit_kill),
      .vlsu_ld_done_valid_o        (vlsu_ld_done_valid),
      .vlsu_ld_done_cmd_id_o       (vlsu_ld_done_cmd_id),
      .vlsu_ff_vl_valid_o          (vlsu_ff_vl_valid),
      .vlsu_ff_vl_o                (vlsu_ff_vl),
      .vlsu_ff_exc_o               (vlsu_ff_exc),
      .vlsu_st_done_valid_o        (vlsu_st_done_valid),
      .vlsu_st_done_cmd_id_o       (vlsu_st_done_cmd_id),
      .vlsu_busy_o                 (vlsu_busy),
      .vrf_wr_en_o                 (vrf_vlsu_wr_en),
      .vrf_wr_vreg_o               (vrf_vlsu_wr_vreg),
      .vrf_wr_boff_o               (vrf_vlsu_wr_boff),
      .vrf_wr_be_o                 (vrf_vlsu_wr_be),
      .vrf_wr_data_o               (vrf_vlsu_wr_data),
      .vrf_rd0_vreg_o              (vrf_vlsu_rd0_vreg),
      .vrf_rd0_data_i              (vrf_vlsu_rd0_data),
      .vrf_rd1_vreg_o              (vrf_vlsu_rd1_vreg),
      .vrf_rd1_data_i              (vrf_vlsu_rd1_data),
      .vrf_rd2_vreg_o              (vrf_vlsu_rd2_vreg),
      .vrf_rd2_data_i              (vrf_vlsu_rd2_data),
      .v0_mask_i                   (vrf_v0_mask),
      .vlsu_dcache_req_valid_o     (vlsu_dcache_req_valid_o),
      .vlsu_dcache_req_ready_i     (vlsu_dcache_req_ready_i),
      .vlsu_dcache_req_we_o        (vlsu_dcache_req_we_o),
      .vlsu_dcache_req_paddr_o     (vlsu_dcache_req_paddr_o),
      .vlsu_dcache_req_tid_o       (vlsu_dcache_req_tid_o),
      .vlsu_dcache_req_size_o      (vlsu_dcache_req_size_o),
      .vlsu_dcache_req_be_o        (vlsu_dcache_req_be_o),
      .vlsu_dcache_req_wdata_o     (vlsu_dcache_req_wdata_o),
      .vlsu_dcache_req_cacheable_o (vlsu_dcache_req_cacheable_o),
      .vlsu_dcache_req_bufferable_o(vlsu_dcache_req_bufferable_o),
      .vlsu_dcache_rsp_valid_i     (vlsu_dcache_rsp_valid_i),
      .vlsu_dcache_rsp_rdata_i     (vlsu_dcache_rsp_rdata_i),
      .vlsu_dcache_rsp_tid_i       (vlsu_dcache_rsp_tid_i),
      .vlsu_dcache_rsp_error_i     (vlsu_dcache_rsp_error_i),
      .vlsu_dcache_rsp_aborted_i   (vlsu_dcache_rsp_aborted_i)
  );

  // ---------------------------------------------------------------------------
  // 4. Minimal Behavioral Integer VALU (Phase 3A)
  // ---------------------------------------------------------------------------
  vpu_valu_behav #(
      .VALU_LATENCY (VALU_LATENCY)
  ) i_vpu_valu_behav (
      .clk_i               (clk_i),
      .rst_ni              (rst_ni),
      .valu_disp_valid_i   (valu_disp_valid),
      .valu_disp_ready_o   (valu_disp_ready),
      .valu_disp_uop_i     (valu_disp_uop),
      .valu_disp_kill_i    (valu_disp_kill),
      .valu_commit_valid_i (valu_commit_valid),
      .valu_commit_cmd_id_i(valu_commit_cmd_id),
      .valu_commit_kill_i  (valu_commit_kill),
      .valu_done_valid_o   (valu_done_valid),
      .valu_done_cmd_id_o  (valu_done_cmd_id),
      .valu_busy_o         (valu_busy),
      .vrf_rd0_vreg_o      (vrf_valu_rd0_vreg),
      .vrf_rd0_data_i      (vrf_valu_rd0_data),
      .vrf_rd1_vreg_o      (vrf_valu_rd1_vreg),
      .vrf_rd1_data_i      (vrf_valu_rd1_data),
      .vrf_rd2_vreg_o      (vrf_valu_rd2_vreg),
      .vrf_rd2_data_i      (vrf_valu_rd2_data),
      .v0_mask_i           (vrf_v0_mask),
      .vrf_wr_en_o         (vrf_valu_wr_en),
      .vrf_wr_vreg_o       (vrf_valu_wr_vreg),
      .vrf_wr_be_o         (vrf_valu_wr_be),
      .vrf_wr_data_o       (vrf_valu_wr_data)
  );

  // ---------------------------------------------------------------------------
  // 5. Wrapped Example Coprocessor (preserves CUS_ADD / CUS_NOP / compressed)
  // ---------------------------------------------------------------------------
  cvxif_example_coprocessor #(
      .NrRgprPorts         (NrRgprPorts),
      .XLEN                (XLEN),
      .readregflags_t      (readregflags_t),
      .writeregflags_t     (writeregflags_t),
      .id_t                (id_t),
      .hartid_t            (hartid_t),
      .x_compressed_req_t  (x_compressed_req_t),
      .x_compressed_resp_t (x_compressed_resp_t),
      .x_issue_req_t       (x_issue_req_t),
      .x_issue_resp_t      (x_issue_resp_t),
      .x_register_t        (x_register_t),
      .x_commit_t          (x_commit_t),
      .x_result_t          (x_result_t),
      .cvxif_req_t         (cvxif_req_t),
      .cvxif_resp_t        (cvxif_resp_t)
  ) i_cvxif_coprocessor (
      .clk_i        (clk_i),
      .rst_ni       (rst_ni),
      .cvxif_req_i  (copro_cvxif_req),
      .cvxif_resp_o (copro_cvxif_resp)
  );

`ifndef SYNTHESIS
  logic [63:0] cvxif_issue_stall_cycles_q;
  logic [63:0] vlsu_busy_cycles_q;
  logic [63:0] valu_busy_cycles_q;
  logic [63:0] vlsu_valu_overlap_cycles_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      cvxif_issue_stall_cycles_q <= 64'd0;
      vlsu_busy_cycles_q         <= 64'd0;
      valu_busy_cycles_q         <= 64'd0;
      vlsu_valu_overlap_cycles_q <= 64'd0;
    end else begin
      if (perf_issue_stall)       cvxif_issue_stall_cycles_q <= cvxif_issue_stall_cycles_q + 64'd1;
      if (vlsu_busy)              vlsu_busy_cycles_q         <= vlsu_busy_cycles_q         + 64'd1;
      if (valu_busy)              valu_busy_cycles_q         <= valu_busy_cycles_q         + 64'd1;
      if (vlsu_busy && valu_busy) vlsu_valu_overlap_cycles_q <= vlsu_valu_overlap_cycles_q + 64'd1;
    end
  end

  final begin
    $display("[vpu_perf] cvxif_issue_stall_cycles=%0d vlsu_busy_cycles=%0d valu_busy_cycles=%0d vlsu_valu_overlap_cycles=%0d",
             cvxif_issue_stall_cycles_q, vlsu_busy_cycles_q, valu_busy_cycles_q, vlsu_valu_overlap_cycles_q);
  end
`endif

endmodule
