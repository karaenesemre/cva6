// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Private vL1D memory backend behind vpu_portable_top's vlsu_mem_req_t / vlsu_mem_rsp_t.
//              Wires two blocks together; its only own logic is the OR of their busy flags:
//                - vl1d_wcb_core:    RO-vL1D, MSHRs, WCB, tree-PLRU; no memory protocol, no host specifics
//                - vl1d_axi4_bridge: AXI4 master, scalar store snoops in, 16 B host invalidations out
//
//              100% Host- & Cache-Agnostic: imports ONLY vlsu_if_pkg (zero
//              vendor host or cache-subsystem package dependencies).

module vlsu_vl1d_axi_adapter
  import vlsu_if_pkg::*;
#(
    parameter int unsigned VL1D_SIZE_BYTES    = 16384,
    parameter int unsigned VL1D_WAYS          = 4,
    parameter int unsigned VL1D_LINE_BYTES    = 64,
    parameter int unsigned MSHR_DEPTH         = 8,
    parameter int unsigned WCB_DEPTH          = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC = 96, // idle cycles before a partial line drains (<= 255)
    parameter int unsigned WCB_FULL_FLUSH_CYC = 8,  // the same while no WCB entry is free
    parameter int unsigned ADDR_W             = VLSU_ADDR_W,
    parameter int unsigned DATA_W             = VLSU_DATA_W,
    parameter int unsigned TID_W              = VLSU_TID_W,
    parameter int unsigned AXI_ID_W           = 4,
    parameter bit          ENABLE_HOST_INVAL  = 1'b1,
    parameter bit          REQ_SKID           = 1'b1, // 1 = 2-entry registered mem_req skid, 0 = combinational
    parameter bit          PREFETCH           = 1'b0, // 1 = next-line prefetch, inside the region below only
    parameter logic [63:0] PF_REGION_BASE     = 64'h8000_0000,  // ordinary memory, in whole 4 KiB pages
    parameter logic [63:0] PF_REGION_LENGTH   = 64'h4000_0000,
    parameter type         mem_req_t          = vlsu_mem_req_t,
    parameter type         mem_rsp_t          = vlsu_mem_rsp_t
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,

    // -------------------------------------------------------------------------
    // 1. Generic VLSU Memory Interface (from/to vpu_portable_top)
    // -------------------------------------------------------------------------
    input  logic                     mem_req_valid_i,
    output logic                     mem_req_ready_o,
    input  mem_req_t                 mem_req_i,

    output logic                     mem_rsp_valid_o,
    input  logic                     mem_rsp_ready_i,
    output mem_rsp_t                 mem_rsp_o,

    // -------------------------------------------------------------------------
    // 2. AXI4 Master Interface (flat standard ports)
    // -------------------------------------------------------------------------
    output logic                     axi_arvalid_o,
    input  logic                     axi_arready_i,
    output logic [AXI_ID_W-1:0]      axi_arid_o,
    output logic [ADDR_W-1:0]        axi_araddr_o,
    output logic [7:0]               axi_arlen_o,
    output logic [2:0]               axi_arsize_o,
    output logic [1:0]               axi_arburst_o,
    output logic [3:0]               axi_arcache_o,

    input  logic                     axi_rvalid_i,
    output logic                     axi_rready_o,
    input  logic [AXI_ID_W-1:0]      axi_rid_i,
    input  logic [DATA_W-1:0]        axi_rdata_i,
    input  logic [1:0]               axi_rresp_i,
    input  logic                     axi_rlast_i,

    output logic                     axi_awvalid_o,
    input  logic                     axi_awready_i,
    output logic [AXI_ID_W-1:0]      axi_awid_o,
    output logic [ADDR_W-1:0]        axi_awaddr_o,
    output logic [7:0]               axi_awlen_o,
    output logic [2:0]               axi_awsize_o,
    output logic [1:0]               axi_awburst_o,
    output logic [3:0]               axi_awcache_o,

    output logic                     axi_wvalid_o,
    input  logic                     axi_wready_i,
    output logic [DATA_W-1:0]        axi_wdata_o,
    output logic [DATA_W/8-1:0]      axi_wstrb_o,
    output logic                     axi_wlast_o,

    input  logic                     axi_bvalid_i,
    output logic                     axi_bready_o,
    input  logic [AXI_ID_W-1:0]      axi_bid_i,
    input  logic [1:0]               axi_bresp_i,

    // -------------------------------------------------------------------------
    // 3. Coherence & Ordering Sideband Ports
    // -------------------------------------------------------------------------
    input  logic                     snoop_inval_valid_i,
    input  logic [ADDR_W-1:0]        snoop_inval_addr_i,

    input  logic                     host_drain_wcb_i,

    // No committed scalar store is on its way to memory. Needed by the prefetcher: the snoop of a store comes before
    // its data is in memory, so a line read in between would stay stale. Must not show a gap between the stages.
    input  logic                     host_stbuf_empty_i,

    // Oldest retired scalar store / AMO that the host still holds back. It must not reach memory
    // before older vector data of the same 64 B line: host_st_conflict_o stays high until the AXI
    // write response of that line, and the line is drained at once. The address is compared even
    // while host_st_valid_i is low (a store can leave in the cycle it retires).
    input  logic                     host_st_valid_i,
    input  logic [ADDR_W-1:0]        host_st_addr_i,
    output logic                     host_st_conflict_o,

    output logic                     host_inval_req_valid_o,
    input  logic                     host_inval_req_ready_i,
    output logic [ADDR_W-1:0]        host_inval_req_addr_o,
    input  logic                     host_inval_rsp_valid_i,

    output logic                     vl1d_st_busy_o,

    // -------------------------------------------------------------------------
    // 4. Read-Only Performance Telemetry Counters
    // -------------------------------------------------------------------------
    output logic [63:0]              vl1d_rd_hit_o,
    output logic [63:0]              vl1d_rd_miss_o,
    output logic [63:0]              vl1d_rd_merge_o,
    output logic [63:0]              vl1d_snoop_inval_o,
    output logic [63:0]              vl1d_mshr_poison_o,
    output logic [63:0]              vl1d_wcb_flush_o,
    output logic [63:0]              vl1d_host_inval_o
);

  localparam int unsigned SECTOR_BYTES = 16;  // line size of the host data cache
  localparam int unsigned RD_ID_W      = (MSHR_DEPTH > 1) ? $clog2(MSHR_DEPTH) : 1;
  localparam int unsigned WR_ID_W      = $clog2(WCB_DEPTH + 1);
  localparam int unsigned BEAT_W       = $clog2(VL1D_LINE_BYTES / (DATA_W / 8));

  // Line and uncached reads
  logic                                                   rd_req_valid, rd_req_ready, rd_req_uncached;
  logic [RD_ID_W-1:0]                                     rd_req_id, rd_rsp_id;
  logic [ADDR_W-1:0]                                      rd_req_addr;
  logic [2:0]                                             rd_req_size;
  logic                                                   rd_rsp_valid, rd_rsp_err, rd_rsp_last;
  logic [BEAT_W-1:0]                                      rd_rsp_beat;
  logic [DATA_W-1:0]                                      rd_rsp_data;

  // Line and uncached writes
  logic                                                   wr_req_valid, wr_req_ready;
  logic [WR_ID_W-1:0]                                     wr_req_id, wr_rd_id, wr_inval_id;
  logic [BEAT_W-1:0]                                      wr_rd_beat;
  logic [ADDR_W-1:0]                                      wr_rd_addr, wr_inval_addr;
  logic [2:0]                                             wr_rd_size;
  logic [DATA_W-1:0]                                      wr_rd_data;
  logic [DATA_W/8-1:0]                                    wr_rd_strb;
  logic                                                   wr_data_done, wr_cmpl, wr_cmpl_err;
  logic [WR_ID_W-1:0]                                     wr_data_done_id, wr_cmpl_id;
  logic [WCB_DEPTH-1:0]                                   wr_release;
  logic [WCB_DEPTH-1:0][VL1D_LINE_BYTES/SECTOR_BYTES-1:0] wr_sectors;
  logic                                                   uc_wr_credit;

  // Snoops
  logic                                                   snp_req_valid, snp_req_ready, snp_rsp_valid, snp_rsp_ready;
  logic [ADDR_W-1:0]                                      snp_req_addr;

  // The core frees an entry on the clock edge on which the bridge takes over, so the OR has no gap
  logic                                                   core_busy, bridge_busy;
  assign vl1d_st_busy_o = core_busy || bridge_busy;

  vl1d_wcb_core #(
      .VL1D_SIZE_BYTES    (VL1D_SIZE_BYTES),
      .VL1D_WAYS          (VL1D_WAYS),
      .VL1D_LINE_BYTES    (VL1D_LINE_BYTES),
      .SECTOR_BYTES       (SECTOR_BYTES),
      .MSHR_DEPTH         (MSHR_DEPTH),
      .WCB_DEPTH          (WCB_DEPTH),
      .WCB_IDLE_FLUSH_CYC (WCB_IDLE_FLUSH_CYC),
      .WCB_FULL_FLUSH_CYC (WCB_FULL_FLUSH_CYC),
      .ADDR_W             (ADDR_W),
      .DATA_W             (DATA_W),
      .TID_W              (TID_W),
      .REQ_SKID           (REQ_SKID),
      .PREFETCH           (PREFETCH),
      .PF_REGION_BASE     (PF_REGION_BASE),
      .PF_REGION_LENGTH   (PF_REGION_LENGTH),
      .mem_req_t          (mem_req_t),
      .mem_rsp_t          (mem_rsp_t)
  ) i_core (
      .clk_i,
      .rst_ni,
      .mem_req_valid_i,
      .mem_req_ready_o,
      .mem_req_i,
      .mem_rsp_valid_o,
      .mem_rsp_ready_i,
      .mem_rsp_o,
      .rd_req_valid_o      (rd_req_valid),
      .rd_req_ready_i      (rd_req_ready),
      .rd_req_id_o         (rd_req_id),
      .rd_req_addr_o       (rd_req_addr),
      .rd_req_uncached_o   (rd_req_uncached),
      .rd_req_size_o       (rd_req_size),
      .rd_rsp_valid_i      (rd_rsp_valid),
      .rd_rsp_id_i         (rd_rsp_id),
      .rd_rsp_beat_i       (rd_rsp_beat),
      .rd_rsp_data_i       (rd_rsp_data),
      .rd_rsp_err_i        (rd_rsp_err),
      .rd_rsp_last_i       (rd_rsp_last),
      .wr_req_valid_o      (wr_req_valid),
      .wr_req_ready_i      (wr_req_ready),
      .wr_req_id_o         (wr_req_id),
      .wr_rd_id_i          (wr_rd_id),
      .wr_rd_beat_i        (wr_rd_beat),
      .wr_rd_addr_o        (wr_rd_addr),
      .wr_rd_size_o        (wr_rd_size),
      .wr_rd_data_o        (wr_rd_data),
      .wr_rd_strb_o        (wr_rd_strb),
      .wr_data_done_i      (wr_data_done),
      .wr_data_done_id_i   (wr_data_done_id),
      .wr_cmpl_i           (wr_cmpl),
      .wr_cmpl_id_i        (wr_cmpl_id),
      .wr_cmpl_err_i       (wr_cmpl_err),
      .wr_release_i        (wr_release),
      .wr_sectors_o        (wr_sectors),
      .wr_inval_id_i       (wr_inval_id),
      .wr_inval_addr_o     (wr_inval_addr),
      .uc_wr_credit_i      (uc_wr_credit),
      .snp_req_valid_i     (snp_req_valid),
      .snp_req_ready_o     (snp_req_ready),
      .snp_req_addr_i      (snp_req_addr),
      .snp_rsp_valid_o     (snp_rsp_valid),
      .snp_rsp_ready_i     (snp_rsp_ready),
      .drain_i             (host_drain_wcb_i),
      .pf_allow_i          (host_stbuf_empty_i),
      .ext_st_valid_i      (host_st_valid_i),
      .ext_st_addr_i       (host_st_addr_i),
      .ext_st_conflict_o   (host_st_conflict_o),
      .busy_o              (core_busy),
      .cnt_rd_hit_o        (vl1d_rd_hit_o),
      .cnt_rd_miss_o       (vl1d_rd_miss_o),
      .cnt_rd_merge_o      (vl1d_rd_merge_o),
      .cnt_snoop_inval_o   (vl1d_snoop_inval_o),
      .cnt_no_install_o    (vl1d_mshr_poison_o),
      .cnt_wcb_flush_o     (vl1d_wcb_flush_o)
  );

  vl1d_axi4_bridge #(
      .LINE_BYTES        (VL1D_LINE_BYTES),
      .HOST_LINE_BYTES   (SECTOR_BYTES),
      .MSHR_DEPTH        (MSHR_DEPTH),
      .WCB_DEPTH         (WCB_DEPTH),
      .ADDR_W            (ADDR_W),
      .DATA_W            (DATA_W),
      .AXI_ID_W          (AXI_ID_W),
      .ENABLE_HOST_INVAL (ENABLE_HOST_INVAL)
  ) i_bridge (
      .clk_i,
      .rst_ni,
      .rd_req_valid_i    (rd_req_valid),
      .rd_req_ready_o    (rd_req_ready),
      .rd_req_id_i       (rd_req_id),
      .rd_req_addr_i     (rd_req_addr),
      .rd_req_uncached_i (rd_req_uncached),
      .rd_req_size_i     (rd_req_size),
      .rd_rsp_valid_o    (rd_rsp_valid),
      .rd_rsp_id_o       (rd_rsp_id),
      .rd_rsp_beat_o     (rd_rsp_beat),
      .rd_rsp_data_o     (rd_rsp_data),
      .rd_rsp_err_o      (rd_rsp_err),
      .rd_rsp_last_o     (rd_rsp_last),
      .wr_req_valid_i    (wr_req_valid),
      .wr_req_ready_o    (wr_req_ready),
      .wr_req_id_i       (wr_req_id),
      .wr_rd_id_o        (wr_rd_id),
      .wr_rd_beat_o      (wr_rd_beat),
      .wr_rd_addr_i      (wr_rd_addr),
      .wr_rd_size_i      (wr_rd_size),
      .wr_rd_data_i      (wr_rd_data),
      .wr_rd_strb_i      (wr_rd_strb),
      .wr_data_done_o    (wr_data_done),
      .wr_data_done_id_o (wr_data_done_id),
      .wr_cmpl_o         (wr_cmpl),
      .wr_cmpl_id_o      (wr_cmpl_id),
      .wr_cmpl_err_o     (wr_cmpl_err),
      .wr_release_o      (wr_release),
      .wr_sectors_i      (wr_sectors),
      .wr_inval_id_o     (wr_inval_id),
      .wr_inval_addr_i   (wr_inval_addr),
      .uc_wr_credit_o    (uc_wr_credit),
      .busy_o            (bridge_busy),
      .snp_req_valid_o   (snp_req_valid),
      .snp_req_ready_i   (snp_req_ready),
      .snp_req_addr_o    (snp_req_addr),
      .snp_rsp_valid_i   (snp_rsp_valid),
      .snp_rsp_ready_o   (snp_rsp_ready),
      .snoop_inval_valid_i,
      .snoop_inval_addr_i,
      .axi_arvalid_o,
      .axi_arready_i,
      .axi_arid_o,
      .axi_araddr_o,
      .axi_arlen_o,
      .axi_arsize_o,
      .axi_arburst_o,
      .axi_arcache_o,
      .axi_rvalid_i,
      .axi_rready_o,
      .axi_rid_i,
      .axi_rdata_i,
      .axi_rresp_i,
      .axi_rlast_i,
      .axi_awvalid_o,
      .axi_awready_i,
      .axi_awid_o,
      .axi_awaddr_o,
      .axi_awlen_o,
      .axi_awsize_o,
      .axi_awburst_o,
      .axi_awcache_o,
      .axi_wvalid_o,
      .axi_wready_i,
      .axi_wdata_o,
      .axi_wstrb_o,
      .axi_wlast_o,
      .axi_bvalid_i,
      .axi_bready_o,
      .axi_bid_i,
      .axi_bresp_i,
      .host_inval_req_valid_o,
      .host_inval_req_ready_i,
      .host_inval_req_addr_o,
      .host_inval_rsp_valid_i,
      .cnt_host_inval_o  (vl1d_host_inval_o)
  );

endmodule
