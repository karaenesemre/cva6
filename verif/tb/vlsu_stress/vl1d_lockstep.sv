// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Lockstep equivalence check for vlsu_vl1d_axi_adapter.
//
// Binds a reference copy of the adapter (vlsu_vl1d_axi_adapter_ref, taken from an older commit and renamed
// by run_vlsu_stress.lockstep_files) next to every adapter in the design. Both see the same inputs in every
// cycle, and every output bit has to match in every cycle: handshakes, payloads (also while valid is low)
// and counters. Any latency difference ends the simulation.
//
// Verification only. Add this file and the reference to the Verilator command line to switch it on.

module vl1d_lockstep_checker
  import vlsu_if_pkg::*;
#(
    parameter int unsigned VL1D_SIZE_BYTES    = 16384,
    parameter int unsigned VL1D_WAYS          = 4,
    parameter int unsigned VL1D_LINE_BYTES    = 64,
    parameter int unsigned MSHR_DEPTH         = 8,
    parameter int unsigned WCB_DEPTH          = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC = 96,
    parameter int unsigned WCB_FULL_FLUSH_CYC = 8,
    parameter int unsigned ADDR_W             = VLSU_ADDR_W,
    parameter int unsigned DATA_W             = VLSU_DATA_W,
    parameter int unsigned TID_W              = VLSU_TID_W,
    parameter int unsigned AXI_ID_W           = 4,
    parameter bit          ENABLE_HOST_INVAL  = 1'b1,
    parameter bit          REQ_SKID           = 1'b1
) (
    input logic                clk_i,
    input logic                rst_ni,
    input logic                mem_req_valid_i,
    input logic                mem_req_ready_o,
    input vlsu_mem_req_t       mem_req_i,
    input logic                mem_rsp_valid_o,
    input logic                mem_rsp_ready_i,
    input vlsu_mem_rsp_t       mem_rsp_o,
    input logic                axi_arvalid_o,
    input logic                axi_arready_i,
    input logic [AXI_ID_W-1:0] axi_arid_o,
    input logic [ADDR_W-1:0]   axi_araddr_o,
    input logic [7:0]          axi_arlen_o,
    input logic [2:0]          axi_arsize_o,
    input logic [1:0]          axi_arburst_o,
    input logic [3:0]          axi_arcache_o,
    input logic                axi_rvalid_i,
    input logic                axi_rready_o,
    input logic [AXI_ID_W-1:0] axi_rid_i,
    input logic [DATA_W-1:0]   axi_rdata_i,
    input logic [1:0]          axi_rresp_i,
    input logic                axi_rlast_i,
    input logic                axi_awvalid_o,
    input logic                axi_awready_i,
    input logic [AXI_ID_W-1:0] axi_awid_o,
    input logic [ADDR_W-1:0]   axi_awaddr_o,
    input logic [7:0]          axi_awlen_o,
    input logic [2:0]          axi_awsize_o,
    input logic [1:0]          axi_awburst_o,
    input logic [3:0]          axi_awcache_o,
    input logic                axi_wvalid_o,
    input logic                axi_wready_i,
    input logic [DATA_W-1:0]   axi_wdata_o,
    input logic [DATA_W/8-1:0] axi_wstrb_o,
    input logic                axi_wlast_o,
    input logic                axi_bvalid_i,
    input logic                axi_bready_o,
    input logic [AXI_ID_W-1:0] axi_bid_i,
    input logic [1:0]          axi_bresp_i,
    input logic                snoop_inval_valid_i,
    input logic [ADDR_W-1:0]   snoop_inval_addr_i,
    input logic                host_drain_wcb_i,
    input logic                host_st_valid_i,
    input logic [ADDR_W-1:0]   host_st_addr_i,
    input logic                host_st_conflict_o,
    input logic                host_inval_req_valid_o,
    input logic                host_inval_req_ready_i,
    input logic [ADDR_W-1:0]   host_inval_req_addr_o,
    input logic                host_inval_rsp_valid_i,
    input logic                vl1d_st_busy_o,
    input logic [63:0]         vl1d_rd_hit_o,
    input logic [63:0]         vl1d_rd_miss_o,
    input logic [63:0]         vl1d_rd_merge_o,
    input logic [63:0]         vl1d_snoop_inval_o,
    input logic [63:0]         vl1d_mshr_poison_o,
    input logic [63:0]         vl1d_wcb_flush_o,
    input logic [63:0]         vl1d_host_inval_o
);

  logic                ref_mem_req_ready, ref_mem_rsp_valid;
  vlsu_mem_rsp_t       ref_mem_rsp;
  logic                ref_arvalid, ref_rready, ref_awvalid, ref_wvalid, ref_wlast, ref_bready;
  logic [AXI_ID_W-1:0] ref_arid, ref_awid;
  logic [ADDR_W-1:0]   ref_araddr, ref_awaddr, ref_inval_addr;
  logic [7:0]          ref_arlen, ref_awlen;
  logic [2:0]          ref_arsize, ref_awsize;
  logic [1:0]          ref_arburst, ref_awburst;
  logic [3:0]          ref_arcache, ref_awcache;
  logic [DATA_W-1:0]   ref_wdata;
  logic [DATA_W/8-1:0] ref_wstrb;
  logic                ref_st_conflict, ref_inval_valid, ref_st_busy;
  logic [6:0][63:0]    ref_cnt;

  vlsu_vl1d_axi_adapter_ref #(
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
      .REQ_SKID           (REQ_SKID)
  ) i_ref (
      .clk_i,
      .rst_ni,
      .mem_req_valid_i,
      .mem_req_ready_o        (ref_mem_req_ready),
      .mem_req_i,
      .mem_rsp_valid_o        (ref_mem_rsp_valid),
      .mem_rsp_ready_i,
      .mem_rsp_o              (ref_mem_rsp),
      .axi_arvalid_o          (ref_arvalid),
      .axi_arready_i,
      .axi_arid_o             (ref_arid),
      .axi_araddr_o           (ref_araddr),
      .axi_arlen_o            (ref_arlen),
      .axi_arsize_o           (ref_arsize),
      .axi_arburst_o          (ref_arburst),
      .axi_arcache_o          (ref_arcache),
      .axi_rvalid_i,
      .axi_rready_o           (ref_rready),
      .axi_rid_i,
      .axi_rdata_i,
      .axi_rresp_i,
      .axi_rlast_i,
      .axi_awvalid_o          (ref_awvalid),
      .axi_awready_i,
      .axi_awid_o             (ref_awid),
      .axi_awaddr_o           (ref_awaddr),
      .axi_awlen_o            (ref_awlen),
      .axi_awsize_o           (ref_awsize),
      .axi_awburst_o          (ref_awburst),
      .axi_awcache_o          (ref_awcache),
      .axi_wvalid_o           (ref_wvalid),
      .axi_wready_i,
      .axi_wdata_o            (ref_wdata),
      .axi_wstrb_o            (ref_wstrb),
      .axi_wlast_o            (ref_wlast),
      .axi_bvalid_i,
      .axi_bready_o           (ref_bready),
      .axi_bid_i,
      .axi_bresp_i,
      .snoop_inval_valid_i,
      .snoop_inval_addr_i,
      .host_drain_wcb_i,
      .host_st_valid_i,
      .host_st_addr_i,
      .host_st_conflict_o     (ref_st_conflict),
      .host_inval_req_valid_o (ref_inval_valid),
      .host_inval_req_ready_i,
      .host_inval_req_addr_o  (ref_inval_addr),
      .host_inval_rsp_valid_i,
      .vl1d_st_busy_o         (ref_st_busy),
      .vl1d_rd_hit_o          (ref_cnt[0]),
      .vl1d_rd_miss_o         (ref_cnt[1]),
      .vl1d_rd_merge_o        (ref_cnt[2]),
      .vl1d_snoop_inval_o     (ref_cnt[3]),
      .vl1d_mshr_poison_o     (ref_cnt[4]),
      .vl1d_wcb_flush_o       (ref_cnt[5]),
      .vl1d_host_inval_o      (ref_cnt[6])
  );

  longint unsigned cycles_q = 0;  // compared cycles, over all resets
  logic            differs;

  function automatic void cmp(input string name, input logic [79:0] dut, input logic [79:0] golden);
    if (dut !== golden) begin
      differs = 1'b1;
      $display("FAIL [vl1d_lockstep] cycle=%0d %s: new=0x%0h ref=0x%0h", cycles_q, name, dut, golden);
    end
  endfunction

  /* verilator lint_off BLKSEQ */
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      cycles_q <= cycles_q + 1;
      differs = 1'b0;
      cmp("mem_req_ready", mem_req_ready_o, ref_mem_req_ready);
      cmp("mem_rsp_valid", mem_rsp_valid_o, ref_mem_rsp_valid);
      cmp("mem_rsp", mem_rsp_o, ref_mem_rsp);
      cmp("arvalid", axi_arvalid_o, ref_arvalid);
      cmp("ar", {axi_arid_o, axi_araddr_o}, {ref_arid, ref_araddr});
      cmp("ar attributes", {axi_arlen_o, axi_arsize_o, axi_arburst_o, axi_arcache_o},
          {ref_arlen, ref_arsize, ref_arburst, ref_arcache});
      cmp("rready", axi_rready_o, ref_rready);
      cmp("awvalid", axi_awvalid_o, ref_awvalid);
      cmp("aw", {axi_awid_o, axi_awaddr_o}, {ref_awid, ref_awaddr});
      cmp("aw attributes", {axi_awlen_o, axi_awsize_o, axi_awburst_o, axi_awcache_o},
          {ref_awlen, ref_awsize, ref_awburst, ref_awcache});
      cmp("wvalid", axi_wvalid_o, ref_wvalid);
      cmp("w", {axi_wlast_o, axi_wstrb_o, axi_wdata_o}, {ref_wlast, ref_wstrb, ref_wdata});
      cmp("bready", axi_bready_o, ref_bready);
      cmp("host_st_conflict", host_st_conflict_o, ref_st_conflict);
      cmp("host_inval_valid", host_inval_req_valid_o, ref_inval_valid);
      cmp("host_inval_addr", host_inval_req_addr_o, ref_inval_addr);
      cmp("vl1d_st_busy", vl1d_st_busy_o, ref_st_busy);
      cmp("cnt_rd_hit", vl1d_rd_hit_o, ref_cnt[0]);
      cmp("cnt_rd_miss", vl1d_rd_miss_o, ref_cnt[1]);
      cmp("cnt_rd_merge", vl1d_rd_merge_o, ref_cnt[2]);
      cmp("cnt_snoop_inval", vl1d_snoop_inval_o, ref_cnt[3]);
      cmp("cnt_mshr_poison", vl1d_mshr_poison_o, ref_cnt[4]);
      cmp("cnt_wcb_flush", vl1d_wcb_flush_o, ref_cnt[5]);
      cmp("cnt_host_inval", vl1d_host_inval_o, ref_cnt[6]);
      if (differs) $fatal(1, "[vl1d_lockstep] the adapter differs from its reference");
    end
  end
  /* verilator lint_on BLKSEQ */

  final $display("[vl1d_lockstep] 0 differences in %0d cycles (since the last reset: hit=%0d miss=%0d wcb_flush=%0d host_inval=%0d)",
                 cycles_q, vl1d_rd_hit_o, vl1d_rd_miss_o, vl1d_wcb_flush_o, vl1d_host_inval_o);

endmodule

bind vlsu_vl1d_axi_adapter vl1d_lockstep_checker #(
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
    .REQ_SKID           (REQ_SKID)
) i_vl1d_lockstep (.*);
