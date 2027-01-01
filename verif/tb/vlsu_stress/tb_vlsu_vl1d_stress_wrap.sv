// Copyright 2026
// Standalone Verilator Testbench Wrapper for vpu_portable_top + vlsu_vl1d_axi_adapter
// Exercises the full 48-run S1-S12 RVV 1.0 VLSU Stress Suite through the private
// 16 KiB 4-way 64 B Read-Only vL1D + 64 B WCB + AXI4 Master backend.

module tb_vlsu_vl1d_stress_wrap
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT   = 4,
    parameter int unsigned VLSU_ST_TIDS         = 2,
    parameter int unsigned VALU_LATENCY         = 1,
    parameter int unsigned VL1D_SIZE_BYTES      = 16384,
    parameter int unsigned VL1D_WAYS            = 4,
    parameter int unsigned VL1D_LINE_BYTES      = 64,
    parameter int unsigned MSHR_DEPTH           = 8,
    parameter int unsigned WCB_DEPTH            = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC   = 96,
    parameter int unsigned WCB_FULL_FLUSH_CYC   = 8,
    parameter bit          PREFETCH             = 1'b0
) (
    input  logic        clk_i,
    input  logic        rst_ni,

    // Host-agnostic control interface (flattened for C++ TB)
    input  logic        host_issue_valid_i,
    output logic        host_issue_ready_o,
    input  logic [31:0] host_issue_instr_i,
    input  logic [7:0]  host_issue_id_i,
    input  logic [63:0] host_issue_rs0_i,
    input  logic [63:0] host_issue_rs1_i,
    input  logic [1:0]  host_issue_rs_valid_i,
    output logic        host_issue_accept_o,
    output logic        host_issue_writeback_o,
    output logic [1:0]  host_issue_reg_read_o,

    input  logic        host_commit_valid_i,
    input  logic [7:0]  host_commit_id_i,
    input  logic        host_commit_kill_i,

    output logic        host_result_valid_o,
    input  logic        host_result_ready_i,
    output logic [7:0]  host_result_id_o,
    output logic [4:0]  host_result_rd_o,
    output logic        host_result_we_o,
    output logic [63:0] host_result_data_o,
    output logic        host_result_exc_o,
    output logic [5:0]  host_result_exccode_o,

    // AXI4 Master interface from vlsu_vl1d_axi_adapter
    output logic        axi_arvalid_o,
    input  logic        axi_arready_i,
    output logic [3:0]  axi_arid_o,
    output logic [55:0] axi_araddr_o,
    output logic [7:0]  axi_arlen_o,
    output logic [2:0]  axi_arsize_o,
    output logic [1:0]  axi_arburst_o,
    output logic [3:0]  axi_arcache_o,

    input  logic        axi_rvalid_i,
    output logic        axi_rready_o,
    input  logic [3:0]  axi_rid_i,
    input  logic [63:0] axi_rdata_i,
    input  logic [1:0]  axi_rresp_i,
    input  logic        axi_rlast_i,

    output logic        axi_awvalid_o,
    input  logic        axi_awready_i,
    output logic [3:0]  axi_awid_o,
    output logic [55:0] axi_awaddr_o,
    output logic [7:0]  axi_awlen_o,
    output logic [2:0]  axi_awsize_o,
    output logic [1:0]  axi_awburst_o,
    output logic [3:0]  axi_awcache_o,

    output logic        axi_wvalid_o,
    input  logic        axi_wready_i,
    output logic [63:0] axi_wdata_o,
    output logic [7:0]  axi_wstrb_o,
    output logic        axi_wlast_o,

    input  logic        axi_bvalid_i,
    output logic        axi_bready_o,
    input  logic [3:0]  axi_bid_i,
    input  logic [1:0]  axi_bresp_i,

    // Coherence & ordering sideband
    input  logic        snoop_inval_valid_i,
    input  logic [55:0] snoop_inval_addr_i,
    input  logic        host_drain_wcb_i,
    output logic        host_inval_req_valid_o,
    input  logic        host_inval_req_ready_i,
    output logic [55:0] host_inval_req_addr_o,
    input  logic        host_inval_rsp_valid_i,
    output logic        vl1d_st_busy_o,

    // Read-only monitor taps of vpu_portable_top <-> vlsu_vl1d_axi_adapter bus
    output logic        mon_mem_req_valid_o,
    output logic        mon_mem_req_ready_o,
    output logic        mon_mem_req_we_o,
    output logic [55:0] mon_mem_req_addr_o,
    output logic [3:0]  mon_mem_req_tid_o,
    output logic [7:0]  mon_mem_req_be_o,
    output logic        mon_mem_rsp_valid_o,
    output logic [3:0]  mon_mem_rsp_tid_o,
    output logic        mon_mem_rsp_error_o,

    // vL1D Performance Counters
    output logic [63:0] vl1d_rd_hit_o,
    output logic [63:0] vl1d_rd_miss_o,
    output logic [63:0] vl1d_rd_merge_o,
    output logic [63:0] vl1d_snoop_inval_o,
    output logic [63:0] vl1d_mshr_poison_o,
    output logic [63:0] vl1d_wcb_flush_o,
    output logic [63:0] vl1d_host_inval_o,

    // Read-only VRF & VPU Debug Inspection Probes
    input  logic [4:0]  dbg_vrf_vreg_i,
    input  logic [2:0]  dbg_vrf_word_i,
    output logic [63:0] dbg_vrf_data_o,

    output logic        dbg_vlsu_busy_o,
    output logic        dbg_valu_busy_o,
    output logic [9:0]  dbg_vl_o,
    output logic [9:0]  dbg_vstart_o,
    output logic [63:0] dbg_ff_trunc_cnt_o,
    output logic [63:0] dbg_ff_exc_cnt_o,
    output logic [7:0]  dbg_sb_valid_o,
    output logic [3:0]  dbg_iq_valid_o,
    output logic [13:0] dbg_cq_busy_o,
    output logic [3:0]  dbg_sq_valid_o
);

  vlsu_host_issue_req_t  host_issue_req;
  vlsu_host_issue_resp_t host_issue_resp;
  vlsu_host_commit_t     host_commit;
  vlsu_host_result_t     host_result;

  always_comb begin
    host_issue_req          = '0;
    host_issue_req.instr    = host_issue_instr_i;
    host_issue_req.id       = host_issue_id_i;
    host_issue_req.hartid   = 64'd0;
    host_issue_req.rs0      = host_issue_rs0_i;
    host_issue_req.rs1      = host_issue_rs1_i;
    host_issue_req.rs_valid = host_issue_rs_valid_i;

    host_commit             = '0;
    host_commit.id          = host_commit_id_i;
    host_commit.hartid      = 64'd0;
    host_commit.commit_kill = host_commit_kill_i;
  end

  assign host_issue_accept_o    = host_issue_resp.accept;
  assign host_issue_writeback_o = host_issue_resp.writeback;
  assign host_issue_reg_read_o  = host_issue_resp.register_read;
  assign host_result_id_o       = host_result.id;
  assign host_result_rd_o       = host_result.rd;
  assign host_result_we_o       = host_result.we;
  assign host_result_data_o     = host_result.data;
  assign host_result_exc_o      = host_result.exc;
  assign host_result_exccode_o  = host_result.exccode;

  // Generic vlsu_mem bus connecting vpu_portable_top <-> vlsu_vl1d_axi_adapter
  logic          vlsu_st_pending;
  logic          mem_req_valid;
  logic          mem_req_ready;
  vlsu_mem_req_t mem_req;
  logic          mem_rsp_valid;
  logic          mem_rsp_ready;
  vlsu_mem_rsp_t mem_rsp;

  assign mon_mem_req_valid_o = mem_req_valid;
  assign mon_mem_req_ready_o = mem_req_ready;
  assign mon_mem_req_we_o    = (mem_req.op == VLSU_MEM_OP_STORE);
  assign mon_mem_req_addr_o  = mem_req.addr;
  assign mon_mem_req_tid_o   = mem_req.tid;
  assign mon_mem_req_be_o    = mem_req.be;
  assign mon_mem_rsp_valid_o = mem_rsp_valid;
  assign mon_mem_rsp_tid_o   = mem_rsp.tid;
  assign mon_mem_rsp_error_o = mem_rsp.error;

  vpu_portable_top #(
      .ENABLE_VLSU_COALESCE   (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT     (VLSU_COALESCE_WAIT),
      .VLSU_ST_TIDS           (VLSU_ST_TIDS),
      .VALU_LATENCY           (VALU_LATENCY),
      .ENABLE_HOST_ORDER_SYNC (1'b0)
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
      .host_stbuf_empty_i   (1'b1),
      .vlsu_st_pending_o    (vlsu_st_pending),
      .vlsu_st_addr_valid_o (),
      .vlsu_st_addr_o       (),
      .perf_issue_stall_o   (),
      .vlsu_busy_o          (dbg_vlsu_busy_o),
      .valu_busy_o          (dbg_valu_busy_o)
  );

  vlsu_vl1d_axi_adapter #(
      .VL1D_SIZE_BYTES    (VL1D_SIZE_BYTES),
      .VL1D_WAYS          (VL1D_WAYS),
      .VL1D_LINE_BYTES    (VL1D_LINE_BYTES),
      .MSHR_DEPTH         (MSHR_DEPTH),
      .WCB_DEPTH          (WCB_DEPTH),
      .WCB_IDLE_FLUSH_CYC (WCB_IDLE_FLUSH_CYC),
      .WCB_FULL_FLUSH_CYC (WCB_FULL_FLUSH_CYC),
      .PREFETCH           (PREFETCH)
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
      .host_stbuf_empty_i     (1'b1),
      .host_st_valid_i        (1'b0),
      .host_st_addr_i         ('0),
      .host_st_conflict_o     (),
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


`ifndef SYNTHESIS
  a_skid_store_pending : assert property (@(posedge clk_i) disable iff (!rst_ni)
      i_vlsu_vl1d_axi_adapter.i_core.skid_has_store |-> vlsu_st_pending)
  else $error("[vl1d_skid] store in skid while vlsu_st_pending_o is low");
`endif

  // Read-only debug inspection probes
  logic [511:0] dbg_vreg_flat;
  assign dbg_vreg_flat      = i_vpu_portable_top.i_vpu_vrf.vrf_q[dbg_vrf_vreg_i];
  assign dbg_vrf_data_o     = dbg_vreg_flat[({3'd0, dbg_vrf_word_i} * 64) +: 64];
  assign dbg_vl_o           = i_vpu_portable_top.i_vpu_sequencer.vl_q;
  assign dbg_vstart_o       = i_vpu_portable_top.i_vpu_sequencer.vstart_q;
  assign dbg_ff_trunc_cnt_o = i_vpu_portable_top.i_vlsu_core.vlsu_ff_trunc_cnt;
  assign dbg_ff_exc_cnt_o   = i_vpu_portable_top.i_vlsu_core.vlsu_ff_exc_cnt;

  always_comb begin
    for (int i = 0; i < 8; i++)  dbg_sb_valid_o[i] = i_vpu_portable_top.i_vpu_sequencer.sb_q[i].valid;
    for (int i = 0; i < 4; i++)  dbg_iq_valid_o[i] = i_vpu_portable_top.i_vlsu_core.iq_q[i].valid;
    dbg_cq_busy_o = '0;
    for (int i = 0; i < 16 - VLSU_ST_TIDS; i++) dbg_cq_busy_o[i]  = (i_vpu_portable_top.i_vlsu_core.cq_q[i].state != 2'd0);
    for (int i = 0; i < 4; i++)  dbg_sq_valid_o[i] = i_vpu_portable_top.i_vlsu_core.sq_q[i].valid;
  end

endmodule
