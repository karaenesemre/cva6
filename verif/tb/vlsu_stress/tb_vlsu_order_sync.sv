// Copyright 2026
// Standalone Verification Wrapper for vpu_portable_top with ENABLE_HOST_ORDER_SYNC=1.
// Compiles ONLY host/cache-agnostic portable VPU RTL (zero CV-X-IF / CVA6 / HPDcache files).

module tb_vlsu_order_sync
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b1
) (
    input  logic        clk_i,
    input  logic        rst_ni,

    // Flattened host-agnostic control interface
    input  logic        host_issue_valid_i,
    output logic        host_issue_ready_o,
    input  logic [31:0] host_issue_instr_i,
    input  logic [7:0]  host_issue_id_i,
    input  logic [63:0] host_issue_rs0_i,
    input  logic [63:0] host_issue_rs1_i,
    input  logic [1:0]  host_issue_rs_valid_i,
    output logic        host_issue_accept_o,

    input  logic        host_commit_valid_i,
    input  logic [7:0]  host_commit_id_i,
    input  logic        host_commit_kill_i,

    output logic        host_result_valid_o,
    input  logic        host_result_ready_i,
    output logic [7:0]  host_result_id_o,

    // Flattened backend-agnostic memory interface
    output logic        mem_req_valid_o,
    input  logic        mem_req_ready_i,
    output logic        mem_req_is_store_o,
    output logic [55:0] mem_req_addr_o,
    output logic [3:0]  mem_req_tid_o,
    output logic [7:0]  mem_req_be_o,
    output logic [63:0] mem_req_wdata_o,

    input  logic        mem_rsp_valid_i,
    output logic        mem_rsp_ready_o,
    input  logic [63:0] mem_rsp_rdata_i,
    input  logic [3:0]  mem_rsp_tid_i,
    input  logic        mem_rsp_error_i,

    // Explicit host <-> VLSU ordering handshake
    input  logic        host_stbuf_empty_i,
    output logic        vlsu_st_pending_o,
    output logic        vlsu_st_addr_valid_o,
    output logic [55:0] vlsu_st_addr_o,

    // Debug VRF readback
    input  logic [4:0]  dbg_vrf_vreg_i,
    input  logic [2:0]  dbg_vrf_word_i,
    output logic [63:0] dbg_vrf_data_o,
    output logic        vlsu_busy_o
);

  vlsu_host_issue_req_t  host_issue_req;
  vlsu_host_issue_resp_t host_issue_resp;
  vlsu_host_commit_t     host_commit;
  vlsu_host_result_t     host_result;
  vlsu_mem_req_t         mem_req;
  vlsu_mem_rsp_t         mem_rsp;

  always_comb begin
    host_issue_req          = '0;
    host_issue_req.instr    = host_issue_instr_i;
    host_issue_req.id       = host_issue_id_i;
    host_issue_req.hartid   = '0;
    host_issue_req.rs0      = host_issue_rs0_i;
    host_issue_req.rs1      = host_issue_rs1_i;
    host_issue_req.rs_valid = host_issue_rs_valid_i;

    host_commit             = '0;
    host_commit.id          = host_commit_id_i;
    host_commit.hartid      = '0;
    host_commit.commit_kill = host_commit_kill_i;

    mem_rsp                 = '0;
    mem_rsp.rdata           = mem_rsp_rdata_i;
    mem_rsp.tid             = mem_rsp_tid_i;
    mem_rsp.error           = mem_rsp_error_i;
    mem_rsp.aborted         = 1'b0;
  end

  assign host_issue_accept_o = host_issue_resp.accept;
  assign host_result_id_o    = host_result.id;
  assign mem_req_is_store_o  = (mem_req.op == VLSU_MEM_OP_STORE);
  assign mem_req_addr_o      = mem_req.addr;
  assign mem_req_tid_o       = mem_req.tid;
  assign mem_req_be_o        = mem_req.be;
  assign mem_req_wdata_o     = mem_req.wdata;

  vpu_portable_top #(
      .ENABLE_VLSU_COALESCE   (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT     (VLSU_COALESCE_WAIT),
      .ENABLE_HOST_ORDER_SYNC (ENABLE_HOST_ORDER_SYNC)
  ) i_dut (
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
      .mem_req_valid_o      (mem_req_valid_o),
      .mem_req_ready_i      (mem_req_ready_i),
      .mem_req_o            (mem_req),
      .mem_rsp_valid_i      (mem_rsp_valid_i),
      .mem_rsp_ready_o      (mem_rsp_ready_o),
      .mem_rsp_i            (mem_rsp),
      .host_stbuf_empty_i   (host_stbuf_empty_i),
      .vlsu_st_pending_o    (vlsu_st_pending_o),
      .vlsu_st_addr_valid_o (vlsu_st_addr_valid_o),
      .vlsu_st_addr_o       (vlsu_st_addr_o),
      .perf_issue_stall_o   (),
      .vlsu_busy_o          (vlsu_busy_o),
      .valu_busy_o          ()
  );

  logic [511:0] dbg_vreg_flat;
  assign dbg_vreg_flat  = i_dut.i_vpu_vrf.vrf_q[dbg_vrf_vreg_i];
  assign dbg_vrf_data_o = dbg_vreg_flat[({3'd0, dbg_vrf_word_i} * 64) +: 64];

endmodule
