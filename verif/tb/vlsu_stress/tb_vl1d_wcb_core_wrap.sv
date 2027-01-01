// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// vl1d_wcb_core alone at its own interface, with flat request and response ports for tb_vl1d_wcb_core.cpp.

module tb_vl1d_wcb_core_wrap
  import vlsu_if_pkg::*;
#(
    parameter bit           PREFETCH   = 1'b0,
    localparam int unsigned MSHR_DEPTH = 8,
    localparam int unsigned WCB_DEPTH  = 4
) (
    input  logic                         clk_i,
    input  logic                         rst_ni,

    input  logic                         req_valid_i,
    output logic                         req_ready_o,
    input  logic                         req_store_i,
    input  logic [VLSU_ADDR_W-1:0]       req_addr_i,
    input  logic [2:0]                   req_size_i,
    input  logic [7:0]                   req_be_i,
    input  logic [63:0]                  req_wdata_i,
    input  logic [VLSU_TID_W-1:0]        req_tid_i,
    input  logic                         req_cacheable_i,
    input  logic                         req_idempotent_i,
    output logic                         rsp_valid_o,
    input  logic                         rsp_ready_i,
    output logic [63:0]                  rsp_rdata_o,
    output logic [VLSU_TID_W-1:0]        rsp_tid_o,
    output logic                         rsp_error_o,

    output logic                         rd_req_valid_o,
    input  logic                         rd_req_ready_i,
    output logic [2:0]                   rd_req_id_o,
    output logic [VLSU_ADDR_W-1:0]       rd_req_addr_o,
    output logic                         rd_req_uncached_o,
    output logic [2:0]                   rd_req_size_o,
    input  logic                         rd_rsp_valid_i,
    input  logic [2:0]                   rd_rsp_id_i,
    input  logic [2:0]                   rd_rsp_beat_i,
    input  logic [63:0]                  rd_rsp_data_i,
    input  logic                         rd_rsp_err_i,
    input  logic                         rd_rsp_last_i,

    output logic                         wr_req_valid_o,
    input  logic                         wr_req_ready_i,
    output logic [2:0]                   wr_req_id_o,
    input  logic [2:0]                   wr_rd_id_i,
    input  logic [2:0]                   wr_rd_beat_i,
    output logic [VLSU_ADDR_W-1:0]       wr_rd_addr_o,
    output logic [2:0]                   wr_rd_size_o,
    output logic [63:0]                  wr_rd_data_o,
    output logic [7:0]                   wr_rd_strb_o,
    input  logic                         wr_data_done_i,
    input  logic [2:0]                   wr_data_done_id_i,
    input  logic                         wr_cmpl_i,
    input  logic [2:0]                   wr_cmpl_id_i,
    input  logic                         wr_cmpl_err_i,
    input  logic [WCB_DEPTH-1:0]         wr_release_i,
    output logic [WCB_DEPTH-1:0][3:0]    wr_sectors_o,
    input  logic [2:0]                   wr_inval_id_i,
    output logic [VLSU_ADDR_W-1:0]       wr_inval_addr_o,
    input  logic                         uc_wr_credit_i,

    input  logic                         snp_req_valid_i,
    output logic                         snp_req_ready_o,
    input  logic [VLSU_ADDR_W-1:0]       snp_req_addr_i,
    output logic                         snp_rsp_valid_o,
    input  logic                         snp_rsp_ready_i,

    input  logic                         drain_i,
    input  logic                         pf_allow_i,
    input  logic                         ext_st_valid_i,
    input  logic [VLSU_ADDR_W-1:0]       ext_st_addr_i,
    output logic                         ext_st_conflict_o,
    output logic                         busy_o,
    output logic [MSHR_DEPTH-1:0]        mshr_busy_o,   // taken MSHRs, read by hierarchical name

    output logic [63:0]                  cnt_rd_hit_o,
    output logic [63:0]                  cnt_rd_merge_o,
    output logic [63:0]                  cnt_no_install_o
);

  for (genvar m = 0; m < MSHR_DEPTH; m++) begin : gen_mshr_busy
    assign mshr_busy_o[m] = (i_core.mshr_q[m].state != 2'd0);
  end

  vlsu_mem_req_t req;
  vlsu_mem_rsp_t rsp;
  assign req = '{
      op:         req_store_i ? VLSU_MEM_OP_STORE : VLSU_MEM_OP_LOAD,
      addr:       req_addr_i,
      size:       req_size_i,
      be:         req_be_i,
      wdata:      req_wdata_i,
      tid:        req_tid_i,
      cacheable:  req_cacheable_i,
      bufferable: 1'b1,
      idempotent: req_idempotent_i
  };
  assign rsp_rdata_o = rsp.rdata;
  assign rsp_tid_o   = rsp.tid;
  assign rsp_error_o = rsp.error;

  // The prefetch region ends inside the lines that the bench uses
  vl1d_wcb_core #(
      .MSHR_DEPTH       (MSHR_DEPTH),
      .WCB_DEPTH        (WCB_DEPTH),
      .PREFETCH         (PREFETCH),
      .PF_REGION_BASE   (64'h8000_0000),
      .PF_REGION_LENGTH (64'd5 * 64'd4096)
  ) i_core (
      .mem_req_valid_i   (req_valid_i),
      .mem_req_ready_o   (req_ready_o),
      .mem_req_i         (req),
      .mem_rsp_valid_o   (rsp_valid_o),
      .mem_rsp_ready_i   (rsp_ready_i),
      .mem_rsp_o         (rsp),
      .cnt_rd_miss_o     (),
      .cnt_snoop_inval_o (),
      .cnt_wcb_flush_o   (),
      .*
  );

endmodule
