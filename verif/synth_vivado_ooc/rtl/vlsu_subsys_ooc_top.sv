// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Pure VLSU + Private RO-vL1D Subsystem Vivado OOC Synthesis Top.
//              Instantiates ONLY vlsu_core + vlsu_vl1d_axi_adapter connected via
//              internal vlsu_mem_req_t / vlsu_mem_rsp_t (excluding vpu_vrf,
//              vpu_valu_behav, and vpu_sequencer).
//
//              All top-level ports are flattened to plain logic / logic [N-1:0]
//              vectors and no functional inputs are tied to constants.

module vlsu_subsys_ooc_top
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b1,
    parameter int unsigned VL1D_SIZE_BYTES        = 16384,
    parameter int unsigned VL1D_WAYS              = 4,
    parameter int unsigned VL1D_LINE_BYTES        = 64,
    parameter int unsigned MSHR_DEPTH             = 8,
    parameter int unsigned WCB_DEPTH              = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC     = 96,
    parameter int unsigned WCB_FULL_FLUSH_CYC     = 8,
    parameter bit          ENABLE_HOST_INVAL      = 1'b1,
    parameter bit          PREFETCH               = 1'b0,
    parameter int unsigned ADDR_W                 = VLSU_ADDR_W,
    parameter int unsigned DATA_W                 = VLSU_DATA_W,
    parameter int unsigned TID_W                  = VLSU_TID_W,
    parameter int unsigned AXI_ID_W               = 4
) (
    input  logic                              clk_i,
    /* verilator lint_off SYNCASYNCNET */
    // vlsu_core uses async reset while vlsu_vl1d_axi_adapter uses sync reset (Vivado BRAM DRC)
    input  logic                              rst_ni,
    /* verilator lint_on SYNCASYNCNET */

    // -------------------------------------------------------------------------
    // 1. Flattened Micro-Op Dispatch & Deferred Commit / Kill (from Sequencer)
    // -------------------------------------------------------------------------
    input  logic                              vlsu_disp_valid_i,
    output logic                              vlsu_disp_ready_o,
    input  logic                              vlsu_disp_is_store_i,
    input  logic [2:0]                        vlsu_disp_mode_i,
    input  logic [1:0]                        vlsu_disp_eew_i,
    input  logic [1:0]                        vlsu_disp_idx_eew_i,
    input  logic                              vlsu_disp_is_ordered_i,
    input  logic [2:0]                        vlsu_disp_nf_i,
    input  logic [3:0]                        vlsu_disp_regs_per_field_i,
    input  logic [VL_W-1:0]                   vlsu_disp_vl_i,
    input  logic [VL_W-1:0]                   vlsu_disp_vstart_i,
    input  logic                              vlsu_disp_vm_i,
    input  logic                              vlsu_disp_is_ff_i,
    input  logic [PLEN_MAX-1:0]               vlsu_disp_base_addr_i,
    input  logic [63:0]                       vlsu_disp_stride_i,
    input  logic [4:0]                        vlsu_disp_vd_vs3_i,
    input  logic [4:0]                        vlsu_disp_vs2_i,
    input  logic [NUM_VREGS-1:0]              vlsu_disp_vreg_mask_i,
    input  logic [VLSU_CMD_ID_W-1:0]          vlsu_disp_cmd_id_i,
    input  logic [7:0]                        vlsu_disp_host_id_i,
    input  logic                              vlsu_disp_commit_i,
    input  logic                              vlsu_disp_kill_i,

    input  logic                              vlsu_commit_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0]          vlsu_commit_cmd_id_i,
    input  logic                              vlsu_commit_kill_i,

    // Completion & Status Outputs
    output logic                              vlsu_ld_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0]          vlsu_ld_done_cmd_id_o,
    output logic                              vlsu_ff_vl_valid_o,
    output logic [VL_W-1:0]                   vlsu_ff_vl_o,
    output logic                              vlsu_ff_exc_o,
    output logic                              vlsu_st_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0]          vlsu_st_done_cmd_id_o,
    output logic                              vlsu_busy_o,

    // -------------------------------------------------------------------------
    // 2. Flattened VRF Read / Scatter Write Boundary
    // -------------------------------------------------------------------------
    output logic [VLSU_WR_PORTS-1:0]          vrf_wr_en_o,
    output logic [VLSU_WR_PORTS*5-1:0]        vrf_wr_vreg_flat_o,
    output logic [VLSU_WR_PORTS*6-1:0]        vrf_wr_boff_flat_o,
    output logic [VLSU_WR_PORTS*8-1:0]        vrf_wr_be_flat_o,
    output logic [VLSU_WR_PORTS*64-1:0]       vrf_wr_data_flat_o,

    output logic [4:0]                        vrf_rd0_vreg_o,
    input  logic [VLEN-1:0]                   vrf_rd0_data_i,
    output logic [4:0]                        vrf_rd1_vreg_o,
    input  logic [VLEN-1:0]                   vrf_rd1_data_i,
    output logic [4:0]                        vrf_rd2_vreg_o,
    input  logic [VLEN-1:0]                   vrf_rd2_data_i,
    input  logic [VLEN-1:0]                   v0_mask_i,

    // -------------------------------------------------------------------------
    // 3. Ordering & Coherence Sideband Ports
    // -------------------------------------------------------------------------
    input  logic                              host_stbuf_empty_i,
    input  logic                              host_drain_wcb_i,
    input  logic                        host_st_valid_i,
    input  logic [ADDR_W-1:0]           host_st_addr_i,
    output logic                        host_st_conflict_o,
    output logic                              vlsu_st_pending_o,
    output logic                              vlsu_st_addr_valid_o,
    output logic [ADDR_W-1:0]                 vlsu_st_addr_o,
    output logic                              vl1d_st_busy_o,

    input  logic                              snoop_inval_valid_i,
    input  logic [ADDR_W-1:0]                 snoop_inval_addr_i,

    output logic                              host_inval_req_valid_o,
    input  logic                              host_inval_req_ready_i,
    output logic [ADDR_W-1:0]                 host_inval_req_addr_o,
    input  logic                              host_inval_rsp_valid_i,

    // -------------------------------------------------------------------------
    // 4. AXI4 Master Interface (from Private RO-vL1D + 64 B WCB)
    // -------------------------------------------------------------------------
    output logic                              axi_arvalid_o,
    input  logic                              axi_arready_i,
    output logic [AXI_ID_W-1:0]               axi_arid_o,
    output logic [ADDR_W-1:0]                 axi_araddr_o,
    output logic [7:0]                        axi_arlen_o,
    output logic [2:0]                        axi_arsize_o,
    output logic [1:0]                        axi_arburst_o,
    output logic [3:0]                        axi_arcache_o,

    input  logic                              axi_rvalid_i,
    output logic                              axi_rready_o,
    input  logic [AXI_ID_W-1:0]               axi_rid_i,
    input  logic [DATA_W-1:0]                 axi_rdata_i,
    input  logic [1:0]                        axi_rresp_i,
    input  logic                              axi_rlast_i,

    output logic                              axi_awvalid_o,
    input  logic                              axi_awready_i,
    output logic [AXI_ID_W-1:0]               axi_awid_o,
    output logic [ADDR_W-1:0]                 axi_awaddr_o,
    output logic [7:0]                        axi_awlen_o,
    output logic [2:0]                        axi_awsize_o,
    output logic [1:0]                        axi_awburst_o,
    output logic [3:0]                        axi_awcache_o,

    output logic                              axi_wvalid_o,
    input  logic                              axi_wready_i,
    output logic [DATA_W-1:0]                 axi_wdata_o,
    output logic [DATA_W/8-1:0]               axi_wstrb_o,
    output logic                              axi_wlast_o,

    input  logic                              axi_bvalid_i,
    output logic                              axi_bready_o,
    input  logic [AXI_ID_W-1:0]               axi_bid_i,
    input  logic [1:0]                        axi_bresp_i,

    // -------------------------------------------------------------------------
    // 5. Private vL1D Telemetry Outputs
    // -------------------------------------------------------------------------
    output logic [63:0]                       vl1d_rd_hit_o,
    output logic [63:0]                       vl1d_rd_miss_o,
    output logic [63:0]                       vl1d_rd_merge_o,
    output logic [63:0]                       vl1d_snoop_inval_o,
    output logic [63:0]                       vl1d_mshr_poison_o,
    output logic [63:0]                       vl1d_wcb_flush_o,
    output logic [63:0]                       vl1d_host_inval_o
);

  // ---------------------------------------------------------------------------
  // Internal Struct Marshalling
  // ---------------------------------------------------------------------------
  vlsu_uop_t                      vlsu_disp_uop;
  logic [VLSU_WR_PORTS-1:0][4:0]  vrf_wr_vreg;
  logic [VLSU_WR_PORTS-1:0][5:0]  vrf_wr_boff;
  logic [VLSU_WR_PORTS-1:0][7:0]  vrf_wr_be;
  logic [VLSU_WR_PORTS-1:0][63:0] vrf_wr_data;

  logic          mem_req_valid;
  logic          mem_req_ready;
  vlsu_mem_req_t mem_req;
  logic          mem_rsp_valid;
  logic          mem_rsp_ready;
  vlsu_mem_rsp_t mem_rsp;

  always_comb begin
    vlsu_disp_uop                = '0;
    vlsu_disp_uop.is_store       = vlsu_disp_is_store_i;
    vlsu_disp_uop.mode           = vlsu_mode_e'(vlsu_disp_mode_i);
    vlsu_disp_uop.eew            = eew_e'(vlsu_disp_eew_i);
    vlsu_disp_uop.idx_eew        = eew_e'(vlsu_disp_idx_eew_i);
    vlsu_disp_uop.is_ordered     = vlsu_disp_is_ordered_i;
    vlsu_disp_uop.nf             = vlsu_disp_nf_i;
    vlsu_disp_uop.regs_per_field = vlsu_disp_regs_per_field_i;
    vlsu_disp_uop.vl             = vlsu_disp_vl_i;
    vlsu_disp_uop.vstart         = vlsu_disp_vstart_i;
    vlsu_disp_uop.vm             = vlsu_disp_vm_i;
    vlsu_disp_uop.is_ff          = vlsu_disp_is_ff_i;
    vlsu_disp_uop.base_addr      = vlsu_disp_base_addr_i;
    vlsu_disp_uop.stride         = vlsu_disp_stride_i;
    vlsu_disp_uop.vd_vs3         = vlsu_disp_vd_vs3_i;
    vlsu_disp_uop.vs2            = vlsu_disp_vs2_i;
    vlsu_disp_uop.vreg_mask      = vlsu_disp_vreg_mask_i;
    vlsu_disp_uop.cmd_id         = vlsu_disp_cmd_id_i;
    vlsu_disp_uop.host_id        = vlsu_disp_host_id_i;
  end

  for (genvar w = 0; w < VLSU_WR_PORTS; w++) begin : gen_flatten_wr
    assign vrf_wr_vreg_flat_o[w*5  +: 5]  = vrf_wr_vreg[w];
    assign vrf_wr_boff_flat_o[w*6  +: 6]  = vrf_wr_boff[w];
    assign vrf_wr_be_flat_o[w*8    +: 8]  = vrf_wr_be[w];
    assign vrf_wr_data_flat_o[w*64 +: 64] = vrf_wr_data[w];
  end

  // ---------------------------------------------------------------------------
  // 1. Modular VLSU Core
  // ---------------------------------------------------------------------------
  vlsu_core #(
      .ENABLE_VLSU_COALESCE   (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT     (VLSU_COALESCE_WAIT),
      .ENABLE_HOST_ORDER_SYNC (ENABLE_HOST_ORDER_SYNC),
      .ADDR_W                 (ADDR_W),
      .DATA_W                 (DATA_W),
      .TID_W                  (TID_W),
      .mem_req_t              (vlsu_mem_req_t),
      .mem_rsp_t              (vlsu_mem_rsp_t)
  ) i_vlsu_core (
      .clk_i                (clk_i),
      .rst_ni               (rst_ni),
      .vlsu_disp_valid_i    (vlsu_disp_valid_i),
      .vlsu_disp_ready_o    (vlsu_disp_ready_o),
      .vlsu_disp_uop_i      (vlsu_disp_uop),
      .vlsu_disp_commit_i   (vlsu_disp_commit_i),
      .vlsu_disp_kill_i     (vlsu_disp_kill_i),
      .vlsu_commit_valid_i  (vlsu_commit_valid_i),
      .vlsu_commit_cmd_id_i (vlsu_commit_cmd_id_i),
      .vlsu_commit_kill_i   (vlsu_commit_kill_i),
      .vlsu_ld_done_valid_o (vlsu_ld_done_valid_o),
      .vlsu_ld_done_cmd_id_o(vlsu_ld_done_cmd_id_o),
      .vlsu_ff_vl_valid_o   (vlsu_ff_vl_valid_o),
      .vlsu_ff_vl_o         (vlsu_ff_vl_o),
      .vlsu_ff_exc_o        (vlsu_ff_exc_o),
      .vlsu_st_done_valid_o (vlsu_st_done_valid_o),
      .vlsu_st_done_cmd_id_o(vlsu_st_done_cmd_id_o),
      .vlsu_busy_o          (vlsu_busy_o),
      .vrf_wr_en_o          (vrf_wr_en_o),
      .vrf_wr_vreg_o        (vrf_wr_vreg),
      .vrf_wr_boff_o        (vrf_wr_boff),
      .vrf_wr_be_o          (vrf_wr_be),
      .vrf_wr_data_o        (vrf_wr_data),
      .vrf_rd0_vreg_o       (vrf_rd0_vreg_o),
      .vrf_rd0_data_i       (vrf_rd0_data_i),
      .vrf_rd1_vreg_o       (vrf_rd1_vreg_o),
      .vrf_rd1_data_i       (vrf_rd1_data_i),
      .vrf_rd2_vreg_o       (vrf_rd2_vreg_o),
      .vrf_rd2_data_i       (vrf_rd2_data_i),
      .v0_mask_i            (v0_mask_i),
      .mem_req_valid_o      (mem_req_valid),
      .mem_req_ready_i      (mem_req_ready),
      .mem_req_o            (mem_req),
      .mem_rsp_valid_i      (mem_rsp_valid),
      .mem_rsp_ready_o      (mem_rsp_ready),
      .mem_rsp_i            (mem_rsp),
      .host_stbuf_empty_i   (host_stbuf_empty_i),
      .vlsu_st_pending_o    (vlsu_st_pending_o),
      .vlsu_st_addr_valid_o (vlsu_st_addr_valid_o),
      .vlsu_st_addr_o       (vlsu_st_addr_o)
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
