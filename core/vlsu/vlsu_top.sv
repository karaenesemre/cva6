// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Thin CVA6 Integration Shell for Modular RVV 1.0 VPU / VLSU.
//              Preserves exact backward compatibility with ariane.sv and
//              tb_vlsu_stress_wrap.sv while supporting dual memory backends:
//                - MEM_BACKEND=0 (default): Shared HPDCache via 0-cycle
//                  vlsu_hpdcache_adapter
//                - MEM_BACKEND=1: Private Read-Only vL1D + 64 B WCB + AXI4
//                  Master + Option-A HPDCache cross-invalidation via
//                  vlsu_vl1d_axi_adapter

module vlsu_top
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    // VLSU Coalescer, Ordering Sync, Backend & Behavioral VALU Parameters
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter int unsigned VLSU_ST_TIDS           = 2, // in-flight store TIDs (2..4)
    parameter int unsigned VALU_LATENCY           = 1,
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b0,
    parameter bit          MEM_BACKEND            = 1'b0, // 0=Shared HPDCache, 1=Private RO-vL1D AXI4
    parameter int unsigned VL1D_SIZE_BYTES        = 16384,
    parameter int unsigned VL1D_WAYS              = 4,
    parameter int unsigned VL1D_LINE_BYTES        = 64,
    parameter int unsigned VL1D_MSHR_DEPTH        = 8,
    parameter int unsigned VL1D_WCB_DEPTH         = 4,
    parameter int unsigned VL1D_WCB_IDLE_FLUSH    = 96,
    parameter int unsigned VL1D_WCB_FULL_FLUSH    = 8,
    parameter bit          VL1D_PREFETCH          = 1'b0,           // next-line prefetch of the private vL1D
    parameter logic [63:0] VL1D_PF_REGION_BASE    = 64'h8000_0000,  // ... in this region only: ordinary memory
    parameter logic [63:0] VL1D_PF_REGION_LENGTH  = 64'h4000_0000,
    // CVXIF Types
    parameter int unsigned NrRgprPorts            = 2,
    parameter int unsigned XLEN                   = 64,
    parameter int unsigned PLEN                   = 56,
    parameter int unsigned DcacheIdWidth          = 4,
    parameter type         readregflags_t         = logic,
    parameter type         writeregflags_t        = logic,
    parameter type         id_t                   = logic,
    parameter type         hartid_t               = logic,
    parameter type         x_compressed_req_t     = logic,
    parameter type         x_compressed_resp_t    = logic,
    parameter type         x_issue_req_t          = logic,
    parameter type         x_issue_resp_t         = logic,
    parameter type         x_register_t           = logic,
    parameter type         x_commit_t             = logic,
    parameter type         x_result_t             = logic,
    parameter type         cvxif_req_t            = logic,
    parameter type         cvxif_resp_t           = logic
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,
    // CV-X-IF interface
    input  cvxif_req_t               cvxif_req_i,
    output cvxif_resp_t              cvxif_resp_o,
    // Direct physically-indexed HPDcache requester port
    // (MEM_BACKEND=0: load/store data; MEM_BACKEND=1: 16 B CMO_INVAL_NLINE)
    output logic                     vlsu_dcache_req_valid_o,
    input  logic                     vlsu_dcache_req_ready_i,
    output logic                     vlsu_dcache_req_we_o,
    output logic                     vlsu_dcache_req_inval_o,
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
    input  logic                     vlsu_dcache_rsp_aborted_i,
    // Explicit host <-> VLSU ordering handshake
    input  logic                     host_stbuf_empty_i,
    output logic                     vlsu_st_pending_o,
    output logic                     vlsu_st_addr_valid_o,
    output logic [PLEN-1:0]          vlsu_st_addr_o,
    // Option-A private vL1D coherence sideband
    input  logic                     snoop_inval_valid_i,
    input  logic [PLEN-1:0]          snoop_inval_addr_i,
    input  logic                     host_drain_wcb_i,
    // Retired scalar store / AMO held back while its line waits in the WCB (constant 0 for MEM_BACKEND=0)
    input  logic                     host_st_valid_i,
    input  logic [PLEN-1:0]          host_st_addr_i,
    output logic                     host_st_conflict_o,
    output logic                     vlsu_st_committed_busy_o,
    output logic                     vlsu_st_spec_busy_o,
    // Private RO-vL1D AXI4 Master interface (active only when MEM_BACKEND=1)
    output logic                     vl1d_axi_arvalid_o,
    input  logic                     vl1d_axi_arready_i,
    output logic [3:0]               vl1d_axi_arid_o,
    output logic [PLEN-1:0]          vl1d_axi_araddr_o,
    output logic [7:0]               vl1d_axi_arlen_o,
    output logic [2:0]               vl1d_axi_arsize_o,
    output logic [1:0]               vl1d_axi_arburst_o,
    output logic [3:0]               vl1d_axi_arcache_o,
    input  logic                     vl1d_axi_rvalid_i,
    output logic                     vl1d_axi_rready_o,
    input  logic [3:0]               vl1d_axi_rid_i,
    input  logic [XLEN-1:0]          vl1d_axi_rdata_i,
    input  logic [1:0]               vl1d_axi_rresp_i,
    input  logic                     vl1d_axi_rlast_i,
    output logic                     vl1d_axi_awvalid_o,
    input  logic                     vl1d_axi_awready_i,
    output logic [3:0]               vl1d_axi_awid_o,
    output logic [PLEN-1:0]          vl1d_axi_awaddr_o,
    output logic [7:0]               vl1d_axi_awlen_o,
    output logic [2:0]               vl1d_axi_awsize_o,
    output logic [1:0]               vl1d_axi_awburst_o,
    output logic [3:0]               vl1d_axi_awcache_o,
    output logic                     vl1d_axi_wvalid_o,
    input  logic                     vl1d_axi_wready_i,
    output logic [XLEN-1:0]          vl1d_axi_wdata_o,
    output logic [XLEN/8-1:0]        vl1d_axi_wstrb_o,
    output logic                     vl1d_axi_wlast_o,
    input  logic                     vl1d_axi_bvalid_i,
    output logic                     vl1d_axi_bready_o,
    input  logic [3:0]               vl1d_axi_bid_i,
    input  logic [1:0]               vl1d_axi_bresp_i,
    // Read-only vL1D telemetry counters
    output logic [63:0]              vl1d_rd_hit_o,
    output logic [63:0]              vl1d_rd_miss_o,
    output logic [63:0]              vl1d_rd_merge_o,
    output logic [63:0]              vl1d_snoop_inval_o,
    output logic [63:0]              vl1d_mshr_poison_o,
    output logic [63:0]              vl1d_wcb_flush_o,
    output logic [63:0]              vl1d_host_inval_o
);

  // ---------------------------------------------------------------------------
  // Internal Interconnects Between Zero-Cycle Adapters & Portable Core
  // ---------------------------------------------------------------------------
  cvxif_req_t            copro_cvxif_req;
  cvxif_resp_t           copro_cvxif_resp;

  // Host-agnostic control bundle (CV-X-IF adapter <-> vpu_portable_top)
  logic                  host_issue_valid;
  logic                  host_issue_ready;
  vlsu_host_issue_req_t  host_issue_req;
  vlsu_host_issue_resp_t host_issue_resp;
  logic                  host_commit_valid;
  vlsu_host_commit_t     host_commit;
  logic                  host_result_valid;
  logic                  host_result_ready;
  vlsu_host_result_t     host_result;

  // Backend-agnostic memory bundle (vpu_portable_top <-> selected backend)
  logic                  mem_req_valid;
  logic                  mem_req_ready;
  vlsu_mem_req_t         mem_req;
  logic                  mem_rsp_valid;
  logic                  mem_rsp_ready;
  vlsu_mem_rsp_t         mem_rsp;

  // Performance & ordering taps
  logic                  perf_issue_stall;
  logic                  vlsu_busy;
  logic                  valu_busy;
  logic                  vl1d_st_busy;

  // ---------------------------------------------------------------------------
  // 1. Zero-Cycle CV-X-IF Host Adapter
  // ---------------------------------------------------------------------------
  vlsu_cvxif_adapter #(
      .XLEN            (XLEN),
      .readregflags_t  (readregflags_t),
      .writeregflags_t (writeregflags_t),
      .id_t            (id_t),
      .hartid_t        (hartid_t),
      .cvxif_req_t     (cvxif_req_t),
      .cvxif_resp_t    (cvxif_resp_t)
  ) i_vlsu_cvxif_adapter (
      .cvxif_req_i         (cvxif_req_i),
      .cvxif_resp_o        (cvxif_resp_o),
      .copro_cvxif_req_o   (copro_cvxif_req),
      .copro_cvxif_resp_i  (copro_cvxif_resp),
      .host_issue_valid_o  (host_issue_valid),
      .host_issue_ready_i  (host_issue_ready),
      .host_issue_req_o    (host_issue_req),
      .host_issue_resp_i   (host_issue_resp),
      .host_commit_valid_o (host_commit_valid),
      .host_commit_o       (host_commit),
      .host_result_valid_i (host_result_valid),
      .host_result_ready_o (host_result_ready),
      .host_result_i       (host_result)
  );

  // ---------------------------------------------------------------------------
  // 2. Host- & Cache-Agnostic Portable VPU / VLSU Core
  // ---------------------------------------------------------------------------
  vpu_portable_top #(
      .ENABLE_VLSU_COALESCE   (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT     (VLSU_COALESCE_WAIT),
      .VLSU_ST_TIDS           (VLSU_ST_TIDS),
      .VALU_LATENCY           (VALU_LATENCY),
      .ENABLE_HOST_ORDER_SYNC (ENABLE_HOST_ORDER_SYNC),
      .XLEN                   (XLEN),
      .ADDR_W                 (PLEN),
      .DATA_W                 (XLEN),
      .TID_W                  (DcacheIdWidth),
      .mem_req_t              (vlsu_mem_req_t),
      .mem_rsp_t              (vlsu_mem_rsp_t)
  ) i_vpu_portable_top (
      .clk_i                (clk_i),
      .rst_ni               (rst_ni),
      .host_issue_valid_i   (host_issue_valid),
      .host_issue_ready_o   (host_issue_ready),
      .host_issue_req_i     (host_issue_req),
      .host_issue_resp_o    (host_issue_resp),
      .host_commit_valid_i  (host_commit_valid),
      .host_commit_i        (host_commit),
      .host_result_valid_o  (host_result_valid),
      .host_result_ready_i  (host_result_ready),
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
      .perf_issue_stall_o   (perf_issue_stall),
      .vlsu_busy_o          (vlsu_busy),
      .valu_busy_o          (valu_busy)
  );

  // ---------------------------------------------------------------------------
  // 2b. Deadlock-Free Committed vs. Speculative Vector Store Tracking
  //     (Observes host_issue / host_commit / host_result without editing core)
  // ---------------------------------------------------------------------------
  logic [15:0] spec_st_bm_q;
  logic [15:0] comm_st_bm_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin : p_st_commit_track
    if (!rst_ni) begin
      spec_st_bm_q <= 16'd0;
      comm_st_bm_q <= 16'd0;
    end else begin
      automatic logic issue_st_accept = host_issue_valid && host_issue_ready &&
                                        host_issue_resp.accept &&
                                        (host_issue_req.instr[6:0] == 7'b0100111);
      automatic logic same_cyc_commit = issue_st_accept && host_commit_valid &&
                                        (host_commit.id == host_issue_req.id);

      // Clear completed store ID on host_result handshake
      if (host_result_valid && host_result_ready) begin
        comm_st_bm_q[host_result.id[3:0]] <= 1'b0;
        spec_st_bm_q[host_result.id[3:0]] <= 1'b0;
      end

      // Promote or discard deferred commit of a previously issued store
      if (host_commit_valid && !(same_cyc_commit)) begin
        if (spec_st_bm_q[host_commit.id[3:0]]) begin
          spec_st_bm_q[host_commit.id[3:0]] <= 1'b0;
          if (!host_commit.commit_kill) begin
            comm_st_bm_q[host_commit.id[3:0]] <= 1'b1;
          end
        end
      end

      // Track newly accepted vector store (same-cycle commit or speculative)
      if (issue_st_accept) begin
        if (same_cyc_commit) begin
          if (!host_commit.commit_kill) begin
            comm_st_bm_q[host_issue_req.id[3:0]] <= 1'b1;
          end
        end else begin
          spec_st_bm_q[host_issue_req.id[3:0]] <= 1'b1;
        end
      end
    end
  end

  assign vlsu_st_committed_busy_o = (|comm_st_bm_q) || vl1d_st_busy;
  assign vlsu_st_spec_busy_o      = (|spec_st_bm_q) || vlsu_st_pending_o;

  // ---------------------------------------------------------------------------
  // 3. Parameterized Memory Backend (0 = Shared HPDCache, 1 = Private RO-vL1D)
  // ---------------------------------------------------------------------------
  generate
    if (!MEM_BACKEND) begin : gen_shared_hpdcache_backend
      vlsu_hpdcache_adapter #(
          .ADDR_W    (PLEN),
          .DATA_W    (XLEN),
          .TID_W     (DcacheIdWidth),
          .mem_req_t (vlsu_mem_req_t),
          .mem_rsp_t (vlsu_mem_rsp_t)
      ) i_vlsu_hpdcache_adapter (
          .mem_req_valid_i           (mem_req_valid),
          .mem_req_ready_o           (mem_req_ready),
          .mem_req_i                 (mem_req),
          .mem_rsp_valid_o           (mem_rsp_valid),
          .mem_rsp_ready_i           (mem_rsp_ready),
          .mem_rsp_o                 (mem_rsp),
          .hpdcache_req_valid_o      (vlsu_dcache_req_valid_o),
          .hpdcache_req_ready_i      (vlsu_dcache_req_ready_i),
          .hpdcache_req_we_o         (vlsu_dcache_req_we_o),
          .hpdcache_req_paddr_o      (vlsu_dcache_req_paddr_o),
          .hpdcache_req_tid_o        (vlsu_dcache_req_tid_o),
          .hpdcache_req_size_o       (vlsu_dcache_req_size_o),
          .hpdcache_req_be_o         (vlsu_dcache_req_be_o),
          .hpdcache_req_wdata_o      (vlsu_dcache_req_wdata_o),
          .hpdcache_req_cacheable_o  (vlsu_dcache_req_cacheable_o),
          .hpdcache_req_bufferable_o (vlsu_dcache_req_bufferable_o),
          .hpdcache_rsp_valid_i      (vlsu_dcache_rsp_valid_i),
          .hpdcache_rsp_rdata_i      (vlsu_dcache_rsp_rdata_i),
          .hpdcache_rsp_tid_i        (vlsu_dcache_rsp_tid_i),
          .hpdcache_rsp_error_i      (vlsu_dcache_rsp_error_i),
          .hpdcache_rsp_aborted_i    (vlsu_dcache_rsp_aborted_i)
      );

      assign vlsu_dcache_req_inval_o = 1'b0;
      assign vl1d_st_busy            = 1'b0;
      assign host_st_conflict_o      = 1'b0;

      assign vl1d_axi_arvalid_o = 1'b0;
      assign vl1d_axi_arid_o    = '0;
      assign vl1d_axi_araddr_o  = '0;
      assign vl1d_axi_arlen_o   = '0;
      assign vl1d_axi_arsize_o  = '0;
      assign vl1d_axi_arburst_o = '0;
      assign vl1d_axi_arcache_o = '0;
      assign vl1d_axi_rready_o  = 1'b0;
      assign vl1d_axi_awvalid_o = 1'b0;
      assign vl1d_axi_awid_o    = '0;
      assign vl1d_axi_awaddr_o  = '0;
      assign vl1d_axi_awlen_o   = '0;
      assign vl1d_axi_awsize_o  = '0;
      assign vl1d_axi_awburst_o = '0;
      assign vl1d_axi_awcache_o = '0;
      assign vl1d_axi_wvalid_o  = 1'b0;
      assign vl1d_axi_wdata_o   = '0;
      assign vl1d_axi_wstrb_o   = '0;
      assign vl1d_axi_wlast_o   = 1'b0;
      assign vl1d_axi_bready_o  = 1'b0;

      assign vl1d_rd_hit_o      = 64'd0;
      assign vl1d_rd_miss_o     = 64'd0;
      assign vl1d_rd_merge_o    = 64'd0;
      assign vl1d_snoop_inval_o = 64'd0;
      assign vl1d_mshr_poison_o = 64'd0;
      assign vl1d_wcb_flush_o   = 64'd0;
      assign vl1d_host_inval_o  = 64'd0;
    end else begin : gen_private_vl1d_axi_backend
      logic            host_inval_req_valid;
      logic [PLEN-1:0] host_inval_req_addr;
      logic [DcacheIdWidth-1:0] inval_tid_q;

      always_ff @(posedge clk_i or negedge rst_ni) begin : p_inval_tid
        if (!rst_ni) begin
          inval_tid_q <= '0;
        end else if (host_inval_req_valid && vlsu_dcache_req_ready_i) begin
          inval_tid_q <= inval_tid_q + DcacheIdWidth'(1);
        end
      end

      vlsu_vl1d_axi_adapter #(
          .VL1D_SIZE_BYTES    (VL1D_SIZE_BYTES),
          .VL1D_WAYS          (VL1D_WAYS),
          .VL1D_LINE_BYTES    (VL1D_LINE_BYTES),
          .MSHR_DEPTH         (VL1D_MSHR_DEPTH),
          .WCB_DEPTH          (VL1D_WCB_DEPTH),
          .WCB_IDLE_FLUSH_CYC (VL1D_WCB_IDLE_FLUSH),
          .WCB_FULL_FLUSH_CYC (VL1D_WCB_FULL_FLUSH),
          .ADDR_W             (PLEN),
          .DATA_W             (XLEN),
          .TID_W              (DcacheIdWidth),
          .AXI_ID_W           (4),
          .ENABLE_HOST_INVAL  (1'b1),
          .PREFETCH           (VL1D_PREFETCH),
          .PF_REGION_BASE     (VL1D_PF_REGION_BASE),
          .PF_REGION_LENGTH   (VL1D_PF_REGION_LENGTH),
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
          .axi_arvalid_o          (vl1d_axi_arvalid_o),
          .axi_arready_i          (vl1d_axi_arready_i),
          .axi_arid_o             (vl1d_axi_arid_o),
          .axi_araddr_o           (vl1d_axi_araddr_o),
          .axi_arlen_o            (vl1d_axi_arlen_o),
          .axi_arsize_o           (vl1d_axi_arsize_o),
          .axi_arburst_o          (vl1d_axi_arburst_o),
          .axi_arcache_o          (vl1d_axi_arcache_o),
          .axi_rvalid_i           (vl1d_axi_rvalid_i),
          .axi_rready_o           (vl1d_axi_rready_o),
          .axi_rid_i              (vl1d_axi_rid_i),
          .axi_rdata_i            (vl1d_axi_rdata_i),
          .axi_rresp_i            (vl1d_axi_rresp_i),
          .axi_rlast_i            (vl1d_axi_rlast_i),
          .axi_awvalid_o          (vl1d_axi_awvalid_o),
          .axi_awready_i          (vl1d_axi_awready_i),
          .axi_awid_o             (vl1d_axi_awid_o),
          .axi_awaddr_o           (vl1d_axi_awaddr_o),
          .axi_awlen_o            (vl1d_axi_awlen_o),
          .axi_awsize_o           (vl1d_axi_awsize_o),
          .axi_awburst_o          (vl1d_axi_awburst_o),
          .axi_awcache_o          (vl1d_axi_awcache_o),
          .axi_wvalid_o           (vl1d_axi_wvalid_o),
          .axi_wready_i           (vl1d_axi_wready_i),
          .axi_wdata_o            (vl1d_axi_wdata_o),
          .axi_wstrb_o            (vl1d_axi_wstrb_o),
          .axi_wlast_o            (vl1d_axi_wlast_o),
          .axi_bvalid_i           (vl1d_axi_bvalid_i),
          .axi_bready_o           (vl1d_axi_bready_o),
          .axi_bid_i              (vl1d_axi_bid_i),
          .axi_bresp_i            (vl1d_axi_bresp_i),
          .snoop_inval_valid_i    (snoop_inval_valid_i),
          .snoop_inval_addr_i     (snoop_inval_addr_i),
          .host_drain_wcb_i       (host_drain_wcb_i),
          .host_stbuf_empty_i     (host_stbuf_empty_i),
          .host_st_valid_i        (host_st_valid_i),
          .host_st_addr_i         (host_st_addr_i),
          .host_st_conflict_o     (host_st_conflict_o),
          .host_inval_req_valid_o (host_inval_req_valid),
          .host_inval_req_ready_i (vlsu_dcache_req_ready_i),
          .host_inval_req_addr_o  (host_inval_req_addr),
          .host_inval_rsp_valid_i (vlsu_dcache_rsp_valid_i),
          .vl1d_st_busy_o         (vl1d_st_busy),
          .vl1d_rd_hit_o          (vl1d_rd_hit_o),
          .vl1d_rd_miss_o         (vl1d_rd_miss_o),
          .vl1d_rd_merge_o        (vl1d_rd_merge_o),
          .vl1d_snoop_inval_o     (vl1d_snoop_inval_o),
          .vl1d_mshr_poison_o     (vl1d_mshr_poison_o),
          .vl1d_wcb_flush_o       (vl1d_wcb_flush_o),
          .vl1d_host_inval_o      (vl1d_host_inval_o)
      );

      // Drive HPDCache Port-4 with deduplicated 16 B CMO_INVAL_NLINE requests
      assign vlsu_dcache_req_valid_o      = host_inval_req_valid;
      assign vlsu_dcache_req_we_o         = 1'b0;
      assign vlsu_dcache_req_inval_o      = 1'b1;
      assign vlsu_dcache_req_paddr_o      = host_inval_req_addr;
      assign vlsu_dcache_req_tid_o        = inval_tid_q;
      assign vlsu_dcache_req_size_o       = 3'd0;
      assign vlsu_dcache_req_be_o         = '0;
      assign vlsu_dcache_req_wdata_o      = '0;
      assign vlsu_dcache_req_cacheable_o  = 1'b0;
      assign vlsu_dcache_req_bufferable_o = 1'b0;
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // 4. Wrapped Example Coprocessor (preserves CUS_ADD / CUS_NOP / compressed)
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
