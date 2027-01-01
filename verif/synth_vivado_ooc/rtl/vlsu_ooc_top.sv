// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Self-Contained Vivado Out-of-Context (OOC) Synthesis Top Wrapper.
//              Instantiates the host/cache-agnostic vpu_portable_top coupled to
//              the private Read-Only vL1D + 64 B WCB + AXI4 backend
//              (vlsu_vl1d_axi_adapter) via internal vlsu_mem_req_t / vlsu_mem_rsp_t.
//
//              All top-level ports are flattened to plain logic / logic [N-1:0]
//              vectors (no SV struct or unpacked array ports) and all functional
//              inputs/outputs are exposed so Vivado cannot prune real hardware.

module vlsu_ooc_top
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter int unsigned VALU_LATENCY           = 1,
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b1,
    parameter int unsigned VL1D_SIZE_BYTES        = 16384,
    parameter int unsigned VL1D_WAYS              = 4,
    parameter int unsigned VL1D_LINE_BYTES        = 64,
    parameter int unsigned MSHR_DEPTH             = 8,
    parameter int unsigned WCB_DEPTH              = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC     = 96,
    parameter int unsigned WCB_FULL_FLUSH_CYC     = 8,
    parameter bit          ENABLE_HOST_INVAL      = 1'b1,
    parameter bit          PREFETCH               = 1'b1,
    parameter int unsigned XLEN                   = VLSU_HOST_XLEN,
    parameter int unsigned ADDR_W                 = VLSU_ADDR_W,
    parameter int unsigned DATA_W                 = VLSU_DATA_W,
    parameter int unsigned TID_W                  = VLSU_TID_W,
    parameter int unsigned AXI_ID_W               = 4
) (
    input  logic                        clk_i,
    /* verilator lint_off SYNCASYNCNET */
    // vpu_portable_top uses async reset while vlsu_vl1d_axi_adapter uses sync reset (Vivado BRAM DRC)
    input  logic                        rst_ni,
    /* verilator lint_on SYNCASYNCNET */

    // -------------------------------------------------------------------------
    // 1. Flattened Host-Agnostic Control Interface (Issue / Commit / Result)
    // -------------------------------------------------------------------------
    input  logic                        host_issue_valid_i,
    output logic                        host_issue_ready_o,
    input  logic [31:0]                 host_issue_instr_i,
    input  logic [VLSU_HOST_ID_W-1:0]   host_issue_id_i,
    input  logic [VLSU_HOST_HART_W-1:0] host_issue_hartid_i,
    input  logic [XLEN-1:0]             host_issue_rs0_i,
    input  logic [XLEN-1:0]             host_issue_rs1_i,
    input  logic [1:0]                  host_issue_rs_valid_i,
    output logic                        host_issue_claimed_o,
    output logic                        host_issue_accept_o,
    output logic                        host_issue_writeback_o,
    output logic [1:0]                  host_issue_register_read_o,

    input  logic                        host_commit_valid_i,
    input  logic [VLSU_HOST_ID_W-1:0]   host_commit_id_i,
    input  logic [VLSU_HOST_HART_W-1:0] host_commit_hartid_i,
    input  logic                        host_commit_kill_i,

    output logic                        host_result_valid_o,
    input  logic                        host_result_ready_i,
    output logic [VLSU_HOST_ID_W-1:0]   host_result_id_o,
    output logic [VLSU_HOST_HART_W-1:0] host_result_hartid_o,
    output logic [XLEN-1:0]             host_result_data_o,
    output logic [4:0]                  host_result_rd_o,
    output logic                        host_result_we_o,
    output logic                        host_result_exc_o,
    output logic [5:0]                  host_result_exccode_o,

    // -------------------------------------------------------------------------
    // 2. Explicit Host <-> VLSU Ordering & Coherence Sideband Ports
    // -------------------------------------------------------------------------
    input  logic                        host_stbuf_empty_i,
    input  logic                        host_drain_wcb_i,
    input  logic                        host_st_valid_i,
    input  logic [ADDR_W-1:0]           host_st_addr_i,
    output logic                        host_st_conflict_o,
    output logic                        vlsu_st_pending_o,
    output logic                        vlsu_st_addr_valid_o,
    output logic [ADDR_W-1:0]           vlsu_st_addr_o,
    output logic                        vl1d_st_busy_o,

    input  logic                        snoop_inval_valid_i,
    input  logic [ADDR_W-1:0]           snoop_inval_addr_i,

    output logic                        host_inval_req_valid_o,
    input  logic                        host_inval_req_ready_i,
    output logic [ADDR_W-1:0]           host_inval_req_addr_o,
    input  logic                        host_inval_rsp_valid_i,

    // -------------------------------------------------------------------------
    // 3. AXI4 Master Interface (from Private RO-vL1D + 64 B WCB)
    // -------------------------------------------------------------------------
    output logic                        axi_arvalid_o,
    input  logic                        axi_arready_i,
    output logic [AXI_ID_W-1:0]         axi_arid_o,
    output logic [ADDR_W-1:0]           axi_araddr_o,
    output logic [7:0]                  axi_arlen_o,
    output logic [2:0]                  axi_arsize_o,
    output logic [1:0]                  axi_arburst_o,
    output logic [3:0]                  axi_arcache_o,

    input  logic                        axi_rvalid_i,
    output logic                        axi_rready_o,
    input  logic [AXI_ID_W-1:0]         axi_rid_i,
    input  logic [DATA_W-1:0]           axi_rdata_i,
    input  logic [1:0]                  axi_rresp_i,
    input  logic                        axi_rlast_i,

    output logic                        axi_awvalid_o,
    input  logic                        axi_awready_i,
    output logic [AXI_ID_W-1:0]         axi_awid_o,
    output logic [ADDR_W-1:0]           axi_awaddr_o,
    output logic [7:0]                  axi_awlen_o,
    output logic [2:0]                  axi_awsize_o,
    output logic [1:0]                  axi_awburst_o,
    output logic [3:0]                  axi_awcache_o,

    output logic                        axi_wvalid_o,
    input  logic                        axi_wready_i,
    output logic [DATA_W-1:0]           axi_wdata_o,
    output logic [DATA_W/8-1:0]         axi_wstrb_o,
    output logic                        axi_wlast_o,

    input  logic                        axi_bvalid_i,
    output logic                        axi_bready_o,
    input  logic [AXI_ID_W-1:0]         axi_bid_i,
    input  logic [1:0]                  axi_bresp_i,

    // -------------------------------------------------------------------------
    // 4. Performance & Coherence Telemetry Outputs
    // -------------------------------------------------------------------------
    output logic                        perf_issue_stall_o,
    output logic                        vlsu_busy_o,
    output logic                        valu_busy_o,
    output logic [63:0]                 vl1d_rd_hit_o,
    output logic [63:0]                 vl1d_rd_miss_o,
    output logic [63:0]                 vl1d_rd_merge_o,
    output logic [63:0]                 vl1d_snoop_inval_o,
    output logic [63:0]                 vl1d_mshr_poison_o,
    output logic [63:0]                 vl1d_wcb_flush_o,
    output logic [63:0]                 vl1d_host_inval_o
);

  // ---------------------------------------------------------------------------
  // Internal Struct Marshalling (Flat Top Ports <-> Generic Package Structs)
  // ---------------------------------------------------------------------------
  vlsu_host_issue_req_t  host_issue_req;
  vlsu_host_issue_resp_t host_issue_resp;
  vlsu_host_commit_t     host_commit;
  vlsu_host_result_t     host_result;

  logic                  mem_req_valid;
  logic                  mem_req_ready;
  vlsu_mem_req_t         mem_req;

  logic                  mem_rsp_valid;
  logic                  mem_rsp_ready;
  vlsu_mem_rsp_t         mem_rsp;

  always_comb begin
    host_issue_req          = '0;
    host_issue_req.instr    = host_issue_instr_i;
    host_issue_req.id       = host_issue_id_i;
    host_issue_req.hartid   = host_issue_hartid_i;
    host_issue_req.rs0      = host_issue_rs0_i;
    host_issue_req.rs1      = host_issue_rs1_i;
    host_issue_req.rs_valid = host_issue_rs_valid_i;

    host_commit             = '0;
    host_commit.id          = host_commit_id_i;
    host_commit.hartid      = host_commit_hartid_i;
    host_commit.commit_kill = host_commit_kill_i;
  end

  assign host_issue_claimed_o       = host_issue_resp.claimed;
  assign host_issue_accept_o        = host_issue_resp.accept;
  assign host_issue_writeback_o     = host_issue_resp.writeback;
  assign host_issue_register_read_o = host_issue_resp.register_read;

  assign host_result_id_o           = host_result.id;
  assign host_result_hartid_o       = host_result.hartid;
  assign host_result_data_o         = host_result.data;
  assign host_result_rd_o           = host_result.rd;
  assign host_result_we_o           = host_result.we;
  assign host_result_exc_o          = host_result.exc;
  assign host_result_exccode_o      = host_result.exccode;

  // ---------------------------------------------------------------------------
  // 1. Host- & Cache-Agnostic Portable VPU / VLSU Core
  // ---------------------------------------------------------------------------
  vpu_portable_top #(
      .ENABLE_VLSU_COALESCE   (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT     (VLSU_COALESCE_WAIT),
      .VALU_LATENCY           (VALU_LATENCY),
      .ENABLE_HOST_ORDER_SYNC (ENABLE_HOST_ORDER_SYNC),
      .XLEN                   (XLEN),
      .ADDR_W                 (ADDR_W),
      .DATA_W                 (DATA_W),
      .TID_W                  (TID_W),
      .mem_req_t              (vlsu_mem_req_t),
      .mem_rsp_t              (vlsu_mem_rsp_t)
  ) i_vpu_portable_top (
      .clk_i                (clk_i),
      .rst_ni               (rst_ni),
      .host_issue_valid_i   (host_issue_valid_i),
      .host_issue_ready_o   (host_issue_ready_o),
      .host_issue_req_i     (host_issue_req),
      .host_issue_resp_o    (host_issue_resp),
      .host_commit_valid_i  (host_commit_valid_i),
      .host_commit_i        (host_commit),
      .host_result_valid_o  (host_result_valid_o),
      .host_result_ready_i  (host_result_ready_i),
      .host_result_o        (host_result),
      .mem_req_valid_o      (mem_req_valid),
      .mem_req_ready_i      (mem_req_ready),
      .mem_req_o            (mem_req),
      .mem_rsp_valid_i      (mem_rsp_valid),
      .mem_rsp_ready_o      (mem_rsp_ready),
      .mem_rsp_i            (mem_rsp),
      .host_stbuf_empty_i   (host_stbuf_empty_i),
      .vlsu_st_pending_o    (vlsu_st_pending_o),
      .vlsu_st_addr_valid_o (vlsu_st_addr_valid_o),
      .vlsu_st_addr_o       (vlsu_st_addr_o),
      .perf_issue_stall_o   (perf_issue_stall_o),
      .vlsu_busy_o          (vlsu_busy_o),
      .valu_busy_o          (valu_busy_o)
  );

  // ---------------------------------------------------------------------------
  // 2. Private Read-Only vL1D + 64 B WCB + AXI4 Master Backend
  // ---------------------------------------------------------------------------
  vlsu_vl1d_axi_adapter #(
      .VL1D_SIZE_BYTES    (VL1D_SIZE_BYTES),
      .VL1D_WAYS          (VL1D_WAYS),
      .VL1D_LINE_BYTES    (VL1D_LINE_BYTES),
      .MSHR_DEPTH         (MSHR_DEPTH),
      .WCB_DEPTH          (WCB_DEPTH),
      .WCB_IDLE_FLUSH_CYC (WCB_IDLE_FLUSH_CYC),
      .WCB_FULL_FLUSH_CYC (WCB_FULL_FLUSH_CYC),
      .ADDR_W             (ADDR_W),
      .DATA_W             (DATA_W),
      .TID_W              (TID_W),
      .AXI_ID_W           (AXI_ID_W),
      .ENABLE_HOST_INVAL  (ENABLE_HOST_INVAL),
      .PREFETCH           (PREFETCH),
      .mem_req_t          (vlsu_mem_req_t),
      .mem_rsp_t          (vlsu_mem_rsp_t)
  ) i_vlsu_vl1d_axi_adapter (
      .clk_i                  (clk_i),
      .rst_ni                 (rst_ni),
      .mem_req_valid_i        (mem_req_valid),
      .mem_req_ready_o        (mem_req_ready),
      .mem_req_i              (mem_req),
      .mem_rsp_valid_o        (mem_rsp_valid),
      .mem_rsp_ready_i        (mem_rsp_ready),
      .mem_rsp_o              (mem_rsp),
      .axi_arvalid_o          (axi_arvalid_o),
      .axi_arready_i          (axi_arready_i),
      .axi_arid_o             (axi_arid_o),
      .axi_araddr_o           (axi_araddr_o),
      .axi_arlen_o            (axi_arlen_o),
      .axi_arsize_o           (axi_arsize_o),
      .axi_arburst_o          (axi_arburst_o),
      .axi_arcache_o          (axi_arcache_o),
      .axi_rvalid_i           (axi_rvalid_i),
      .axi_rready_o           (axi_rready_o),
      .axi_rid_i              (axi_rid_i),
      .axi_rdata_i            (axi_rdata_i),
      .axi_rresp_i            (axi_rresp_i),
      .axi_rlast_i            (axi_rlast_i),
      .axi_awvalid_o          (axi_awvalid_o),
      .axi_awready_i          (axi_awready_i),
      .axi_awid_o             (axi_awid_o),
      .axi_awaddr_o           (axi_awaddr_o),
      .axi_awlen_o            (axi_awlen_o),
      .axi_awsize_o           (axi_awsize_o),
      .axi_awburst_o          (axi_awburst_o),
      .axi_awcache_o          (axi_awcache_o),
      .axi_wvalid_o           (axi_wvalid_o),
      .axi_wready_i           (axi_wready_i),
      .axi_wdata_o            (axi_wdata_o),
      .axi_wstrb_o            (axi_wstrb_o),
      .axi_wlast_o            (axi_wlast_o),
      .axi_bvalid_i           (axi_bvalid_i),
      .axi_bready_o           (axi_bready_o),
      .axi_bid_i              (axi_bid_i),
      .axi_bresp_i            (axi_bresp_i),
      .snoop_inval_valid_i    (snoop_inval_valid_i),
      .snoop_inval_addr_i     (snoop_inval_addr_i),
      .host_drain_wcb_i       (host_drain_wcb_i),
      .host_stbuf_empty_i     (host_stbuf_empty_i),
      .host_st_valid_i        (host_st_valid_i),
      .host_st_addr_i         (host_st_addr_i),
      .host_st_conflict_o     (host_st_conflict_o),
      .host_inval_req_valid_o (host_inval_req_valid_o),
      .host_inval_req_ready_i (host_inval_req_ready_i),
      .host_inval_req_addr_o  (host_inval_req_addr_o),
      .host_inval_rsp_valid_i (host_inval_rsp_valid_i),
      .vl1d_st_busy_o         (vl1d_st_busy_o),
      .vl1d_rd_hit_o          (vl1d_rd_hit_o),
      .vl1d_rd_miss_o         (vl1d_rd_miss_o),
      .vl1d_rd_merge_o        (vl1d_rd_merge_o),
      .vl1d_snoop_inval_o     (vl1d_snoop_inval_o),
      .vl1d_mshr_poison_o     (vl1d_mshr_poison_o),
      .vl1d_wcb_flush_o       (vl1d_wcb_flush_o),
      .vl1d_host_inval_o      (vl1d_host_inval_o)
  );

endmodule
