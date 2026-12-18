// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Thin CVA6 Integration Shell for Modular RVV 1.0 VPU / VLSU.
//              Preserves exact backward compatibility with ariane.sv while
//              physically separating CVA6 host & HPDcache protocols via
//              zero-cycle combinational adapters:
//                - vlsu_cvxif_adapter     (0-cycle CV-X-IF <-> vlsu_host_*)
//                - vpu_portable_top       (host- & cache-agnostic VPU core)
//                - vlsu_hpdcache_adapter  (0-cycle vlsu_mem_* <-> HPDcache port)
//                - cvxif_example_coprocessor (CUS_ADD / CUS_NOP / compressed bypass)

module vlsu_top
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    // VLSU Coalescer, Ordering Sync & Behavioral VALU Parameters
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter int unsigned VALU_LATENCY           = 1,
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b0,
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
    input  logic                     vlsu_dcache_rsp_aborted_i,
    // Explicit host <-> VLSU ordering handshake
    input  logic                     host_stbuf_empty_i,
    output logic                     vlsu_st_pending_o,
    output logic                     vlsu_st_addr_valid_o,
    output logic [PLEN-1:0]          vlsu_st_addr_o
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

  // Backend-agnostic memory bundle (vpu_portable_top <-> HPDcache adapter)
  logic                  mem_req_valid;
  logic                  mem_req_ready;
  vlsu_mem_req_t         mem_req;
  logic                  mem_rsp_valid;
  logic                  mem_rsp_ready;
  vlsu_mem_rsp_t         mem_rsp;

  // Performance telemetry taps
  logic                  perf_issue_stall;
  logic                  vlsu_busy;
  logic                  valu_busy;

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
  // 3. Zero-Cycle HPDcache Memory Backend Adapter
  // ---------------------------------------------------------------------------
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
