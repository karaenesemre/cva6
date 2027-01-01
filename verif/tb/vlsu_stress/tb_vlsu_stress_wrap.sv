// Copyright 2026
// Standalone Verilator Testbench Wrapper for vlsu_top (RVV 1.0 VLSU + Sequencer + VRF + VALU)
// NOTE: Strictly testbench-only wrapper; zero RTL files are modified.

module tb_vlsu_stress_wrap
  import vpu_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT   = 4,
    parameter int unsigned VLSU_ST_TIDS         = 2
) (
    input  logic        clk_i,
    input  logic        rst_ni,

    // CV-X-IF Issue + Register + Commit + Result (flattened for Verilator C++ TB)
    input  logic        xif_issue_valid_i,
    output logic        xif_issue_ready_o,
    input  logic [31:0] xif_issue_instr_i,
    input  logic [3:0]  xif_issue_id_i,
    input  logic        xif_issue_hartid_i,
    output logic        xif_issue_accept_o,
    output logic        xif_issue_writeback_o,
    output logic [1:0]  xif_issue_reg_read_o,

    input  logic        xif_reg_valid_i,
    output logic        xif_reg_ready_o,
    input  logic [63:0] xif_reg_rs0_i,
    input  logic [63:0] xif_reg_rs1_i,
    input  logic [1:0]  xif_reg_rs_valid_i,

    input  logic        xif_commit_valid_i,
    input  logic [3:0]  xif_commit_id_i,
    input  logic        xif_commit_hartid_i,
    input  logic        xif_commit_kill_i,

    output logic        xif_result_valid_o,
    input  logic        xif_result_ready_i,
    output logic [3:0]  xif_result_id_o,
    output logic [4:0]  xif_result_rd_o,
    output logic        xif_result_we_o,
    output logic [63:0] xif_result_data_o,
    output logic        xif_result_exc_o,
    output logic [5:0]  xif_result_exccode_o,

    // VLSU Direct HPDcache Memory Interface
    output logic        dcache_req_valid_o,
    input  logic        dcache_req_ready_i,
    output logic        dcache_req_we_o,
    output logic [55:0] dcache_req_paddr_o,
    output logic [3:0]  dcache_req_tid_o,
    output logic [2:0]  dcache_req_size_o,
    output logic [7:0]  dcache_req_be_o,
    output logic [63:0] dcache_req_wdata_o,
    output logic        dcache_req_cacheable_o,
    output logic        dcache_req_bufferable_o,

    input  logic        dcache_rsp_valid_i,
    input  logic [63:0] dcache_rsp_rdata_i,
    input  logic [3:0]  dcache_rsp_tid_i,
    input  logic        dcache_rsp_error_i,
    input  logic        dcache_rsp_aborted_i,

    // Read-only VRF & VPU Debug Inspection Probes (for bit-exact full-state verification)
    input  logic [4:0]  dbg_vrf_vreg_i,
    input  logic [2:0]  dbg_vrf_word_i,
    output logic [63:0] dbg_vrf_data_o,

    output logic        dbg_vlsu_busy_o,
    output logic        dbg_valu_busy_o,
    output logic [9:0]  dbg_vl_o,
    output logic        dbg_vtype_vill_o,
    output logic        dbg_vtype_vta_o,
    output logic        dbg_vtype_vma_o,
    output logic [2:0]  dbg_vtype_vsew_o,
    output logic [2:0]  dbg_vtype_vlmul_o,
    output logic [7:0]  dbg_vrf_vlsu_wr_en_o,
    output logic [39:0] dbg_vrf_vlsu_wr_vreg_o,
    output logic [47:0] dbg_vrf_vlsu_wr_boff_o,
    output logic [63:0] dbg_vrf_vlsu_wr_be_o,
    output logic        dbg_vrf_valu_wr_en_o,
    output logic [4:0]  dbg_vrf_valu_wr_vreg_o,
    output logic [63:0] dbg_vrf_valu_wr_be_o,
    output logic [9:0]  dbg_vstart_o,
    output logic [63:0] dbg_ff_trunc_cnt_o,
    output logic [63:0] dbg_ff_exc_cnt_o,
    output logic        dbg_vlsu_ff_exc_o,
    output logic [7:0]  dbg_sb_valid_o,
    output logic [3:0]  dbg_iq_valid_o,
    output logic [13:0] dbg_cq_busy_o,
    output logic [3:0]  dbg_sq_valid_o
);

  localparam int unsigned NrRgprPorts   = 2;
  localparam int unsigned XLEN          = 64;
  localparam int unsigned PLEN          = 56;
  localparam int unsigned DcacheIdWidth = 4;

  typedef logic [1:0] readregflags_t;
  typedef logic [0:0] writeregflags_t;
  typedef logic [3:0] id_t;
  typedef logic [0:0] hartid_t;

  typedef struct packed {
    logic [15:0] instr;
    hartid_t     hartid;
  } x_compressed_req_t;

  typedef struct packed {
    logic [31:0] instr;
    logic        accept;
  } x_compressed_resp_t;

  typedef struct packed {
    logic [31:0] instr;
    hartid_t     hartid;
    id_t         id;
  } x_issue_req_t;

  typedef struct packed {
    logic           accept;
    writeregflags_t writeback;
    readregflags_t  register_read;
    logic           exc;
  } x_issue_resp_t;

  typedef struct packed {
    hartid_t                  hartid;
    id_t                      id;
    logic [NrRgprPorts-1:0][XLEN-1:0] rs;
    readregflags_t            rs_valid;
  } x_register_t;

  typedef struct packed {
    hartid_t hartid;
    id_t     id;
    logic    commit_kill;
  } x_commit_t;

  typedef struct packed {
    hartid_t        hartid;
    id_t            id;
    logic [XLEN-1:0] data;
    logic [4:0]     rd;
    writeregflags_t we;
    logic           exc;
    logic [5:0]     exccode;
  } x_result_t;

  typedef struct packed {
    logic              compressed_valid;
    x_compressed_req_t compressed_req;
    logic              issue_valid;
    x_issue_req_t      issue_req;
    logic              register_valid;
    /* verilator lint_off SYMRSVDWORD */  // the field name is given by the CV-X-IF types
    x_register_t       register;
    /* verilator lint_on SYMRSVDWORD */
    logic              commit_valid;
    x_commit_t         commit;
    logic              result_ready;
  } cvxif_req_t;

  typedef struct packed {
    logic               compressed_ready;
    x_compressed_resp_t compressed_resp;
    logic               issue_ready;
    x_issue_resp_t      issue_resp;
    logic               register_ready;
    logic               result_valid;
    x_result_t          result;
  } cvxif_resp_t;

  cvxif_req_t  cvxif_req;
  cvxif_resp_t cvxif_resp;

  always_comb begin
    cvxif_req                      = '0;
    cvxif_req.compressed_valid     = 1'b0;
    cvxif_req.issue_valid          = xif_issue_valid_i;
    cvxif_req.issue_req.instr      = xif_issue_instr_i;
    cvxif_req.issue_req.id         = xif_issue_id_i;
    cvxif_req.issue_req.hartid     = xif_issue_hartid_i;
    cvxif_req.register_valid       = xif_reg_valid_i;
    cvxif_req.register.hartid      = xif_issue_hartid_i;
    cvxif_req.register.id          = xif_issue_id_i;
    cvxif_req.register.rs[0]       = xif_reg_rs0_i;
    cvxif_req.register.rs[1]       = xif_reg_rs1_i;
    cvxif_req.register.rs_valid    = xif_reg_rs_valid_i;
    cvxif_req.commit_valid         = xif_commit_valid_i;
    cvxif_req.commit.id            = xif_commit_id_i;
    cvxif_req.commit.hartid        = xif_commit_hartid_i;
    cvxif_req.commit.commit_kill   = xif_commit_kill_i;
    cvxif_req.result_ready         = xif_result_ready_i;
  end

  assign xif_issue_ready_o     = cvxif_resp.issue_ready;
  assign xif_issue_accept_o    = cvxif_resp.issue_resp.accept;
  assign xif_issue_writeback_o = cvxif_resp.issue_resp.writeback[0];
  assign xif_issue_reg_read_o  = cvxif_resp.issue_resp.register_read;
  assign xif_reg_ready_o       = cvxif_resp.register_ready;
  assign xif_result_valid_o    = cvxif_resp.result_valid;
  assign xif_result_id_o       = cvxif_resp.result.id;
  assign xif_result_rd_o       = cvxif_resp.result.rd;
  assign xif_result_we_o       = cvxif_resp.result.we[0];
  assign xif_result_data_o     = cvxif_resp.result.data;
  assign xif_result_exc_o      = cvxif_resp.result.exc;
  assign xif_result_exccode_o  = cvxif_resp.result.exccode;

  vlsu_top #(
      .ENABLE_VLSU_COALESCE   (ENABLE_VLSU_COALESCE),
      .VLSU_COALESCE_WAIT     (VLSU_COALESCE_WAIT),
      .VLSU_ST_TIDS           (VLSU_ST_TIDS),
      .ENABLE_HOST_ORDER_SYNC (1'b0),
      .NrRgprPorts            (NrRgprPorts),
      .XLEN                   (XLEN),
      .PLEN                   (PLEN),
      .DcacheIdWidth          (DcacheIdWidth),
      .readregflags_t         (readregflags_t),
      .writeregflags_t        (writeregflags_t),
      .id_t                   (id_t),
      .hartid_t               (hartid_t),
      .x_compressed_req_t     (x_compressed_req_t),
      .x_compressed_resp_t    (x_compressed_resp_t),
      .x_issue_req_t          (x_issue_req_t),
      .x_issue_resp_t         (x_issue_resp_t),
      .x_register_t           (x_register_t),
      .x_commit_t             (x_commit_t),
      .x_result_t             (x_result_t),
      .cvxif_req_t            (cvxif_req_t),
      .cvxif_resp_t           (cvxif_resp_t)
  ) i_vlsu_top (
      .clk_i                       (clk_i),
      .rst_ni                      (rst_ni),
      .cvxif_req_i                 (cvxif_req),
      .cvxif_resp_o                (cvxif_resp),
      .vlsu_dcache_req_valid_o     (dcache_req_valid_o),
      .vlsu_dcache_req_ready_i     (dcache_req_ready_i),
      .vlsu_dcache_req_we_o        (dcache_req_we_o),
      .vlsu_dcache_req_paddr_o     (dcache_req_paddr_o),
      .vlsu_dcache_req_tid_o       (dcache_req_tid_o),
      .vlsu_dcache_req_size_o      (dcache_req_size_o),
      .vlsu_dcache_req_be_o        (dcache_req_be_o),
      .vlsu_dcache_req_wdata_o     (dcache_req_wdata_o),
      .vlsu_dcache_req_cacheable_o (dcache_req_cacheable_o),
      .vlsu_dcache_req_bufferable_o(dcache_req_bufferable_o),
      .vlsu_dcache_rsp_valid_i     (dcache_rsp_valid_i),
      .vlsu_dcache_rsp_rdata_i     (dcache_rsp_rdata_i),
      .vlsu_dcache_rsp_tid_i       (dcache_rsp_tid_i),
      .vlsu_dcache_rsp_error_i     (dcache_rsp_error_i),
      .vlsu_dcache_rsp_aborted_i   (dcache_rsp_aborted_i),
      .host_stbuf_empty_i          (1'b1),
      .vlsu_st_pending_o           (),
      .vlsu_st_addr_valid_o        (),
      .vlsu_st_addr_o              (),
      .vlsu_dcache_req_inval_o     (),
      .snoop_inval_valid_i         (1'b0),
      .snoop_inval_addr_i          ('0),
      .host_drain_wcb_i            (1'b0),
      .host_st_valid_i             (1'b0),
      .host_st_addr_i              ('0),
      .host_st_conflict_o          (),
      .vlsu_st_committed_busy_o    (),
      .vlsu_st_spec_busy_o         (),
      .vl1d_axi_arvalid_o          (),
      .vl1d_axi_arready_i          (1'b0),
      .vl1d_axi_arid_o             (),
      .vl1d_axi_araddr_o           (),
      .vl1d_axi_arlen_o            (),
      .vl1d_axi_arsize_o           (),
      .vl1d_axi_arburst_o          (),
      .vl1d_axi_arcache_o          (),
      .vl1d_axi_rvalid_i           (1'b0),
      .vl1d_axi_rready_o           (),
      .vl1d_axi_rid_i              ('0),
      .vl1d_axi_rdata_i            ('0),
      .vl1d_axi_rresp_i            ('0),
      .vl1d_axi_rlast_i            (1'b0),
      .vl1d_axi_awvalid_o          (),
      .vl1d_axi_awready_i          (1'b0),
      .vl1d_axi_awid_o             (),
      .vl1d_axi_awaddr_o           (),
      .vl1d_axi_awlen_o            (),
      .vl1d_axi_awsize_o           (),
      .vl1d_axi_awburst_o          (),
      .vl1d_axi_awcache_o          (),
      .vl1d_axi_wvalid_o           (),
      .vl1d_axi_wready_i           (1'b0),
      .vl1d_axi_wdata_o            (),
      .vl1d_axi_wstrb_o            (),
      .vl1d_axi_wlast_o            (),
      .vl1d_axi_bvalid_i           (1'b0),
      .vl1d_axi_bready_o           (),
      .vl1d_axi_bid_i              ('0),
      .vl1d_axi_bresp_i            ('0),
      .vl1d_rd_hit_o               (),
      .vl1d_rd_miss_o              (),
      .vl1d_rd_merge_o             (),
      .vl1d_snoop_inval_o          (),
      .vl1d_mshr_poison_o          (),
      .vl1d_wcb_flush_o            (),
      .vl1d_host_inval_o           ()
  );

  // Read-only hierarchical probes into VRF and VPU sequencer state
  logic [511:0] dbg_vreg_flat;
  assign dbg_vreg_flat = i_vlsu_top.i_vpu_portable_top.i_vpu_vrf.vrf_q[dbg_vrf_vreg_i];
  assign dbg_vrf_data_o = dbg_vreg_flat[({3'd0, dbg_vrf_word_i} * 64) +: 64];

  assign dbg_vlsu_busy_o       = i_vlsu_top.vlsu_busy;
  assign dbg_valu_busy_o       = i_vlsu_top.valu_busy;
  assign dbg_vl_o              = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.vl_q;
  assign dbg_vtype_vill_o      = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.vtype_q.vill;
  assign dbg_vtype_vta_o       = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.vtype_q.vta;
  assign dbg_vtype_vma_o       = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.vtype_q.vma;
  assign dbg_vtype_vsew_o      = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.vtype_q.vsew;
  assign dbg_vtype_vlmul_o     = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.vtype_q.vlmul;
  // The probe keeps room for 8 ports; the ones that do not exist read as 0
  always_comb begin
    dbg_vrf_vlsu_wr_en_o   = '0;
    dbg_vrf_vlsu_wr_vreg_o = '0;
    dbg_vrf_vlsu_wr_boff_o = '0;
    dbg_vrf_vlsu_wr_be_o   = '0;
    for (int w = 0; w < VLSU_WR_PORTS; w++) begin
      dbg_vrf_vlsu_wr_en_o[w]          = i_vlsu_top.i_vpu_portable_top.vrf_vlsu_wr_valid[w] &&
                                         i_vlsu_top.i_vpu_portable_top.vrf_vlsu_wr_ready;
      dbg_vrf_vlsu_wr_vreg_o[w*5 +: 5] = i_vlsu_top.i_vpu_portable_top.vrf_vlsu_wr[w].vreg;
      dbg_vrf_vlsu_wr_boff_o[w*6 +: 6] = {i_vlsu_top.i_vpu_portable_top.vrf_vlsu_wr[w].word, 3'b000};
      dbg_vrf_vlsu_wr_be_o[w*8 +: 8]   = i_vlsu_top.i_vpu_portable_top.vrf_vlsu_wr_be[w];
    end
  end
  assign dbg_vrf_valu_wr_en_o   = i_vlsu_top.i_vpu_portable_top.valu_wr_valid &&
                                  i_vlsu_top.i_vpu_portable_top.valu_wr_ready;
  assign dbg_vrf_valu_wr_vreg_o = i_vlsu_top.i_vpu_portable_top.valu_wr.vreg;
  assign dbg_vrf_valu_wr_be_o   = 64'(i_vlsu_top.i_vpu_portable_top.valu_wr_be) << {i_vlsu_top.i_vpu_portable_top.valu_wr.word, 3'b000};

  assign dbg_vstart_o          = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.vstart_q;
  assign dbg_ff_trunc_cnt_o    = i_vlsu_top.i_vpu_portable_top.i_vlsu_core.vlsu_ff_trunc_cnt;
  assign dbg_ff_exc_cnt_o      = i_vlsu_top.i_vpu_portable_top.i_vlsu_core.vlsu_ff_exc_cnt;
  assign dbg_vlsu_ff_exc_o     = i_vlsu_top.i_vpu_portable_top.vlsu_ff_exc;

  for (genvar sbi = 0; sbi < 8; sbi++) begin : gen_dbg_sb
    assign dbg_sb_valid_o[sbi] = i_vlsu_top.i_vpu_portable_top.i_vpu_sequencer.sb_q[sbi].valid;
  end
  for (genvar iqi = 0; iqi < 4; iqi++) begin : gen_dbg_iq
    assign dbg_iq_valid_o[iqi] = i_vlsu_top.i_vpu_portable_top.i_vlsu_core.iq_q[iqi].valid;
  end
  if (VLSU_ST_TIDS > 2) assign dbg_cq_busy_o[13:16-VLSU_ST_TIDS] = '0;
  for (genvar cqi = 0; cqi < 16 - VLSU_ST_TIDS; cqi++) begin : gen_dbg_cq
    assign dbg_cq_busy_o[cqi] = (i_vlsu_top.i_vpu_portable_top.i_vlsu_core.cq_q[cqi].state != 2'd0);
  end
  for (genvar sqi = 0; sqi < 4; sqi++) begin : gen_dbg_sq
    assign dbg_sq_valid_o[sqi] = i_vlsu_top.i_vpu_portable_top.i_vlsu_core.sq_q[sqi].valid;
  end

endmodule
