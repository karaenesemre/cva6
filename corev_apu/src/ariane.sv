// Copyright 2017-2019 ETH Zurich and University of Bologna.
// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License.  You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51. Unless required by applicable law
// or agreed to in writing, software, hardware and materials distributed under
// the License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
// CONDITIONS OF ANY KIND, either express or implied. See the License for the
// specific language governing permissions and limitations under the License.
//
// Author: Florian Zaruba, ETH Zurich
// Date: 19.03.2017
// Description: Ariane Top-level module

`include "cvxif_types.svh"

module ariane import ariane_pkg::*; #(
  parameter config_pkg::cva6_cfg_t CVA6Cfg = config_pkg::cva6_cfg_empty,
  parameter type rvfi_probes_instr_t = logic,
  parameter type rvfi_probes_csr_t = logic,
  parameter type rvfi_probes_t = struct packed {
    logic csr;
    logic instr;
  },
  // CVXIF Types
  localparam type readregflags_t      = `READREGFLAGS_T(CVA6Cfg),
  localparam type writeregflags_t     = `WRITEREGFLAGS_T(CVA6Cfg),
  localparam type id_t                = `ID_T(CVA6Cfg),
  localparam type hartid_t            = `HARTID_T(CVA6Cfg),
  localparam type x_compressed_req_t  = `X_COMPRESSED_REQ_T(CVA6Cfg, hartid_t),
  localparam type x_compressed_resp_t = `X_COMPRESSED_RESP_T(CVA6Cfg),
  localparam type x_issue_req_t       = `X_ISSUE_REQ_T(CVA6Cfg, hartid_t, id_t),
  localparam type x_issue_resp_t      = `X_ISSUE_RESP_T(CVA6Cfg, writeregflags_t, readregflags_t),
  localparam type x_register_t        = `X_REGISTER_T(CVA6Cfg, hartid_t, id_t, readregflags_t),
  localparam type x_commit_t          = `X_COMMIT_T(CVA6Cfg, hartid_t, id_t),
  localparam type x_result_t          = `X_RESULT_T(CVA6Cfg, hartid_t, id_t, writeregflags_t),
  localparam type cvxif_req_t         = `CVXIF_REQ_T(CVA6Cfg, x_compressed_req_t, x_issue_req_t, x_register_t, x_commit_t),
  localparam type cvxif_resp_t        = `CVXIF_RESP_T(CVA6Cfg, x_compressed_resp_t, x_issue_resp_t, x_result_t),
  // AXI Types
  parameter int unsigned AxiAddrWidth = ariane_axi::AddrWidth,
  parameter int unsigned AxiDataWidth = ariane_axi::DataWidth,
  parameter int unsigned AxiIdWidth   = ariane_axi::IdWidth,
  parameter type axi_ar_chan_t = ariane_axi::ar_chan_t,
  parameter type axi_aw_chan_t = ariane_axi::aw_chan_t,
  parameter type axi_w_chan_t  = ariane_axi::w_chan_t,
  parameter type noc_req_t = ariane_axi::req_t,
  parameter type noc_resp_t = ariane_axi::resp_t,
  // VLSU Coalescer & Memory Backend parameters
  parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
  parameter int unsigned VLSU_COALESCE_WAIT   = 4,
  parameter bit          VLSU_MEM_BACKEND     = 1'b0, // 0=Shared HPDCache, 1=Private RO-vL1D AXI4
  parameter bit          VLSU_VL1D_PREFETCH   = 1'b0  // Private RO-vL1D: next-line prefetch
) (
  input  logic                         clk_i,
  input  logic                         rst_ni,
  // Core ID, Cluster ID and boot address are considered more or less static
  input  logic [CVA6Cfg.VLEN-1:0]       boot_addr_i,  // reset boot address
  input  logic [CVA6Cfg.XLEN-1:0]       hart_id_i,    // hart id in a multicore environment (reflected in a CSR)

  // Interrupt inputs
  input  logic [1:0]                   irq_i,        // level sensitive IR lines, mip & sip (async)
  input  logic                         ipi_i,        // inter-processor interrupts (async)
  // Timer facilities
  input  logic                         time_irq_i,   // timer interrupt in (async)
  input  logic                         debug_req_i,  // debug request (async)
  // RISC-V formal interface port (`rvfi`):
  // Can be left open when formal tracing is not needed.
  output rvfi_probes_t rvfi_probes_o,
  // memory side
  output noc_req_t                     noc_req_o,
  input  noc_resp_t                    noc_resp_i
);

  cvxif_req_t  cvxif_req;
  cvxif_resp_t cvxif_resp;

  // CVA6 core AXI port (before optional 2-to-1 mux with private RO-vL1D)
  noc_req_t  cva6_noc_req;
  noc_resp_t cva6_noc_resp;

  // VLSU direct HPDcache requester port signals
  logic                             vlsu_dcache_req_valid;
  logic                             vlsu_dcache_req_ready;
  logic                             vlsu_dcache_req_we;
  logic                             vlsu_dcache_req_inval;
  logic [CVA6Cfg.PLEN-1:0]          vlsu_dcache_req_paddr;
  logic [CVA6Cfg.DcacheIdWidth-1:0] vlsu_dcache_req_tid;
  logic [2:0]                       vlsu_dcache_req_size;
  logic [CVA6Cfg.XLEN/8-1:0]        vlsu_dcache_req_be;
  logic [CVA6Cfg.XLEN-1:0]          vlsu_dcache_req_wdata;
  logic                             vlsu_dcache_req_cacheable;
  logic                             vlsu_dcache_req_bufferable;
  logic                             vlsu_dcache_rsp_valid;
  logic [CVA6Cfg.XLEN-1:0]          vlsu_dcache_rsp_rdata;
  logic [CVA6Cfg.DcacheIdWidth-1:0] vlsu_dcache_rsp_tid;
  logic                             vlsu_dcache_rsp_error;
  logic                             vlsu_dcache_rsp_aborted;

  // Option-A private vL1D coherence & ordering handshake wires
  logic                    dcache_snoop_st_valid;
  logic [CVA6Cfg.PLEN-1:0] dcache_snoop_st_paddr;
  logic                    host_stbuf_empty;
  logic                    vlsu_st_pending;
  logic                    vlsu_st_committed_busy;
  logic                    vlsu_st_spec_busy;
  logic                    host_ld_waiting_vlsu;
  logic                    host_fence_waiting;
  logic                    host_st_valid;
  logic [CVA6Cfg.PLEN-1:0] host_st_paddr;
  logic                    host_st_conflict;

  // Private RO-vL1D flat AXI4 master signals
  logic                    vl1d_axi_arvalid;
  logic                    vl1d_axi_arready;
  logic [3:0]              vl1d_axi_arid;
  logic [CVA6Cfg.PLEN-1:0] vl1d_axi_araddr;
  logic [7:0]              vl1d_axi_arlen;
  logic [2:0]              vl1d_axi_arsize;
  logic [1:0]              vl1d_axi_arburst;
  logic [3:0]              vl1d_axi_arcache;
  logic                    vl1d_axi_rvalid;
  logic                    vl1d_axi_rready;
  logic [3:0]              vl1d_axi_rid;
  logic [CVA6Cfg.XLEN-1:0] vl1d_axi_rdata;
  logic [1:0]              vl1d_axi_rresp;
  logic                    vl1d_axi_rlast;
  logic                    vl1d_axi_awvalid;
  logic                    vl1d_axi_awready;
  logic [3:0]              vl1d_axi_awid;
  logic [CVA6Cfg.PLEN-1:0] vl1d_axi_awaddr;
  logic [7:0]              vl1d_axi_awlen;
  logic [2:0]              vl1d_axi_awsize;
  logic [1:0]              vl1d_axi_awburst;
  logic [3:0]              vl1d_axi_awcache;
  logic                    vl1d_axi_wvalid;
  logic                    vl1d_axi_wready;
  logic [CVA6Cfg.XLEN-1:0] vl1d_axi_wdata;
  logic [CVA6Cfg.XLEN/8-1:0] vl1d_axi_wstrb;
  logic                    vl1d_axi_wlast;
  logic                    vl1d_axi_bvalid;
  logic                    vl1d_axi_bready;
  logic [3:0]              vl1d_axi_bid;
  logic [1:0]              vl1d_axi_bresp;

  // Read-only vL1D telemetry counters (probed by ariane_testharness)
  logic [63:0] vl1d_rd_hit;
  logic [63:0] vl1d_rd_miss;
  logic [63:0] vl1d_rd_merge;
  logic [63:0] vl1d_snoop_inval;
  logic [63:0] vl1d_mshr_poison;
  logic [63:0] vl1d_wcb_flush;
  logic [63:0] vl1d_host_inval;

  cva6 #(
    .CVA6Cfg ( CVA6Cfg ),
    .rvfi_probes_t ( rvfi_probes_t ),
    .noc_req_t (noc_req_t),
    .noc_resp_t (noc_resp_t)
  ) i_cva6 (
    .clk_i                ( clk_i                     ),
    .rst_ni               ( rst_ni                    ),
    .boot_addr_i          ( boot_addr_i               ),
    .hart_id_i            ( hart_id_i                 ),
    .irq_i                ( irq_i                     ),
    .ipi_i                ( ipi_i                     ),
    .time_irq_i           ( time_irq_i                ),
    .debug_req_i          ( debug_req_i               ),
    .rvfi_probes_o        ( rvfi_probes_o             ),
    .cvxif_req_o          ( cvxif_req                 ),
    .cvxif_resp_i         ( cvxif_resp                ),
    .noc_req_o            ( cva6_noc_req              ),
    .noc_resp_i           ( cva6_noc_resp             ),
    .vlsu_dcache_req_valid_i     ( vlsu_dcache_req_valid      ),
    .vlsu_dcache_req_ready_o     ( vlsu_dcache_req_ready      ),
    .vlsu_dcache_req_we_i        ( vlsu_dcache_req_we         ),
    .vlsu_dcache_req_inval_i     ( vlsu_dcache_req_inval      ),
    .vlsu_dcache_req_paddr_i     ( vlsu_dcache_req_paddr      ),
    .vlsu_dcache_req_tid_i       ( vlsu_dcache_req_tid        ),
    .vlsu_dcache_req_size_i      ( vlsu_dcache_req_size       ),
    .vlsu_dcache_req_be_i        ( vlsu_dcache_req_be         ),
    .vlsu_dcache_req_wdata_i     ( vlsu_dcache_req_wdata      ),
    .vlsu_dcache_req_cacheable_i ( vlsu_dcache_req_cacheable  ),
    .vlsu_dcache_req_bufferable_i( vlsu_dcache_req_bufferable ),
    .vlsu_dcache_rsp_valid_o     ( vlsu_dcache_rsp_valid      ),
    .vlsu_dcache_rsp_rdata_o     ( vlsu_dcache_rsp_rdata      ),
    .vlsu_dcache_rsp_tid_o       ( vlsu_dcache_rsp_tid        ),
    .vlsu_dcache_rsp_error_o     ( vlsu_dcache_rsp_error      ),
    .vlsu_dcache_rsp_aborted_o   ( vlsu_dcache_rsp_aborted    ),
    .dcache_snoop_st_valid_o     ( dcache_snoop_st_valid      ),
    .dcache_snoop_st_paddr_o     ( dcache_snoop_st_paddr      ),
    .host_stbuf_empty_o          ( host_stbuf_empty           ),
    .vlsu_st_committed_busy_i    ( vlsu_st_committed_busy     ),
    .vlsu_st_spec_busy_i         ( vlsu_st_spec_busy          ),
    .host_ld_waiting_vlsu_o      ( host_ld_waiting_vlsu       ),
    .host_st_valid_o             ( host_st_valid              ),
    .host_st_paddr_o             ( host_st_paddr              ),
    .host_st_conflict_i          ( host_st_conflict           ),
    .host_fence_waiting_o        ( host_fence_waiting         ),
    .dcls_from_common_i          ( '0                         ),
    .dcls_to_common_o            (                            )
  );

  if (CVA6Cfg.CvxifEn) begin: gen_cvxif
    if (CVA6Cfg.CoproType == config_pkg::COPRO_EXAMPLE) begin: gen_COPRO_EXAMPLE
      vlsu_top #(
        .ENABLE_VLSU_COALESCE   ( ENABLE_VLSU_COALESCE ),
        .VLSU_COALESCE_WAIT     ( VLSU_COALESCE_WAIT   ),
        .ENABLE_HOST_ORDER_SYNC ( 1'b1                 ),
        .MEM_BACKEND            ( VLSU_MEM_BACKEND     ),
        .VL1D_PREFETCH          ( VLSU_VL1D_PREFETCH   ),
        // The first cached region is the DRAM
        .VL1D_PF_REGION_BASE    ( CVA6Cfg.CachedRegionAddrBase[0] ),
        .VL1D_PF_REGION_LENGTH  ( CVA6Cfg.CachedRegionLength[0]   ),
        .NrRgprPorts            ( CVA6Cfg.NrRgprPorts  ),
        .XLEN                   ( CVA6Cfg.XLEN         ),
        .PLEN                   ( CVA6Cfg.PLEN         ),
        .DcacheIdWidth          ( CVA6Cfg.DcacheIdWidth),
        .readregflags_t         ( readregflags_t       ),
        .writeregflags_t        ( writeregflags_t      ),
        .id_t                   ( id_t                 ),
        .hartid_t               ( hartid_t             ),
        .x_compressed_req_t     ( x_compressed_req_t   ),
        .x_compressed_resp_t    ( x_compressed_resp_t  ),
        .x_issue_req_t          ( x_issue_req_t        ),
        .x_issue_resp_t         ( x_issue_resp_t       ),
        .x_register_t           ( x_register_t         ),
        .x_commit_t             ( x_commit_t           ),
        .x_result_t             ( x_result_t           ),
        .cvxif_req_t            ( cvxif_req_t          ),
        .cvxif_resp_t           ( cvxif_resp_t         )
      ) i_vlsu_top (
        .clk_i                       ( clk_i                      ),
        .rst_ni                      ( rst_ni                     ),
        .cvxif_req_i                 ( cvxif_req                  ),
        .cvxif_resp_o                ( cvxif_resp                 ),
        .vlsu_dcache_req_valid_o     ( vlsu_dcache_req_valid      ),
        .vlsu_dcache_req_ready_i     ( vlsu_dcache_req_ready      ),
        .vlsu_dcache_req_we_o        ( vlsu_dcache_req_we         ),
        .vlsu_dcache_req_inval_o     ( vlsu_dcache_req_inval      ),
        .vlsu_dcache_req_paddr_o     ( vlsu_dcache_req_paddr      ),
        .vlsu_dcache_req_tid_o       ( vlsu_dcache_req_tid        ),
        .vlsu_dcache_req_size_o      ( vlsu_dcache_req_size       ),
        .vlsu_dcache_req_be_o        ( vlsu_dcache_req_be         ),
        .vlsu_dcache_req_wdata_o     ( vlsu_dcache_req_wdata      ),
        .vlsu_dcache_req_cacheable_o ( vlsu_dcache_req_cacheable  ),
        .vlsu_dcache_req_bufferable_o( vlsu_dcache_req_bufferable ),
        .vlsu_dcache_rsp_valid_i     ( vlsu_dcache_rsp_valid      ),
        .vlsu_dcache_rsp_rdata_i     ( vlsu_dcache_rsp_rdata      ),
        .vlsu_dcache_rsp_tid_i       ( vlsu_dcache_rsp_tid        ),
        .vlsu_dcache_rsp_error_i     ( vlsu_dcache_rsp_error      ),
        .vlsu_dcache_rsp_aborted_i   ( vlsu_dcache_rsp_aborted    ),
        .host_stbuf_empty_i          ( host_stbuf_empty           ),
        .vlsu_st_pending_o           ( vlsu_st_pending            ),
        .vlsu_st_addr_valid_o        ( /* unused */               ),
        .vlsu_st_addr_o              ( /* unused */               ),
        .snoop_inval_valid_i         ( dcache_snoop_st_valid      ),
        .snoop_inval_addr_i          ( dcache_snoop_st_paddr      ),
        // A fence drains at once: every vector store still pending is younger and has no commit yet
        .host_drain_wcb_i            ( (host_ld_waiting_vlsu && !vlsu_st_pending) || host_fence_waiting ),
        .host_st_valid_i             ( host_st_valid              ),
        .host_st_addr_i              ( host_st_paddr              ),
        .host_st_conflict_o          ( host_st_conflict           ),
        .vlsu_st_committed_busy_o    ( vlsu_st_committed_busy     ),
        .vlsu_st_spec_busy_o         ( vlsu_st_spec_busy          ),
        .vl1d_axi_arvalid_o          ( vl1d_axi_arvalid           ),
        .vl1d_axi_arready_i          ( vl1d_axi_arready           ),
        .vl1d_axi_arid_o             ( vl1d_axi_arid              ),
        .vl1d_axi_araddr_o           ( vl1d_axi_araddr            ),
        .vl1d_axi_arlen_o            ( vl1d_axi_arlen             ),
        .vl1d_axi_arsize_o           ( vl1d_axi_arsize            ),
        .vl1d_axi_arburst_o          ( vl1d_axi_arburst           ),
        .vl1d_axi_arcache_o          ( vl1d_axi_arcache           ),
        .vl1d_axi_rvalid_i           ( vl1d_axi_rvalid            ),
        .vl1d_axi_rready_o           ( vl1d_axi_rready            ),
        .vl1d_axi_rid_i              ( vl1d_axi_rid               ),
        .vl1d_axi_rdata_i            ( vl1d_axi_rdata             ),
        .vl1d_axi_rresp_i            ( vl1d_axi_rresp             ),
        .vl1d_axi_rlast_i            ( vl1d_axi_rlast             ),
        .vl1d_axi_awvalid_o          ( vl1d_axi_awvalid           ),
        .vl1d_axi_awready_i          ( vl1d_axi_awready           ),
        .vl1d_axi_awid_o             ( vl1d_axi_awid              ),
        .vl1d_axi_awaddr_o           ( vl1d_axi_awaddr            ),
        .vl1d_axi_awlen_o            ( vl1d_axi_awlen             ),
        .vl1d_axi_awsize_o           ( vl1d_axi_awsize            ),
        .vl1d_axi_awburst_o          ( vl1d_axi_awburst           ),
        .vl1d_axi_awcache_o          ( vl1d_axi_awcache           ),
        .vl1d_axi_wvalid_o           ( vl1d_axi_wvalid            ),
        .vl1d_axi_wready_i           ( vl1d_axi_wready            ),
        .vl1d_axi_wdata_o            ( vl1d_axi_wdata             ),
        .vl1d_axi_wstrb_o            ( vl1d_axi_wstrb             ),
        .vl1d_axi_wlast_o            ( vl1d_axi_wlast             ),
        .vl1d_axi_bvalid_i           ( vl1d_axi_bvalid            ),
        .vl1d_axi_bready_o           ( vl1d_axi_bready            ),
        .vl1d_axi_bid_i              ( vl1d_axi_bid               ),
        .vl1d_axi_bresp_i            ( vl1d_axi_bresp             ),
        .vl1d_rd_hit_o               ( vl1d_rd_hit                ),
        .vl1d_rd_miss_o              ( vl1d_rd_miss               ),
        .vl1d_rd_merge_o             ( vl1d_rd_merge              ),
        .vl1d_snoop_inval_o          ( vl1d_snoop_inval           ),
        .vl1d_mshr_poison_o          ( vl1d_mshr_poison           ),
        .vl1d_wcb_flush_o            ( vl1d_wcb_flush             ),
        .vl1d_host_inval_o           ( vl1d_host_inval            )
      );
    end else begin: gen_COPRO_NONE
      assign cvxif_resp.compressed_resp = '0;
      assign cvxif_resp.issue_resp = '0;
      assign cvxif_resp.result_valid = '0;
      assign cvxif_resp.result = '0;
      assign cvxif_resp.compressed_ready = 1'b1;
      assign cvxif_resp.issue_ready = 1'b1;
      assign cvxif_resp.register_ready = 1'b1;
      assign vlsu_dcache_req_valid      = 1'b0;
      assign vlsu_dcache_req_we         = 1'b0;
      assign vlsu_dcache_req_inval      = 1'b0;
      assign vlsu_dcache_req_paddr      = '0;
      assign vlsu_dcache_req_tid        = '0;
      assign vlsu_dcache_req_size       = '0;
      assign vlsu_dcache_req_be         = '0;
      assign vlsu_dcache_req_wdata      = '0;
      assign vlsu_dcache_req_cacheable  = 1'b0;
      assign vlsu_dcache_req_bufferable = 1'b0;
      assign vlsu_st_pending            = 1'b0;
      assign vlsu_st_committed_busy     = 1'b0;
      assign vlsu_st_spec_busy          = 1'b0;
      assign host_st_conflict           = 1'b0;
      assign vl1d_axi_arvalid = 1'b0;
      assign vl1d_axi_arid    = '0;
      assign vl1d_axi_araddr  = '0;
      assign vl1d_axi_arlen   = '0;
      assign vl1d_axi_arsize  = '0;
      assign vl1d_axi_arburst = '0;
      assign vl1d_axi_arcache = '0;
      assign vl1d_axi_rready  = 1'b0;
      assign vl1d_axi_awvalid = 1'b0;
      assign vl1d_axi_awid    = '0;
      assign vl1d_axi_awaddr  = '0;
      assign vl1d_axi_awlen   = '0;
      assign vl1d_axi_awsize  = '0;
      assign vl1d_axi_awburst = '0;
      assign vl1d_axi_awcache = '0;
      assign vl1d_axi_wvalid  = 1'b0;
      assign vl1d_axi_wdata   = '0;
      assign vl1d_axi_wstrb   = '0;
      assign vl1d_axi_wlast   = 1'b0;
      assign vl1d_axi_bready  = 1'b0;
      assign vl1d_rd_hit      = 64'd0;
      assign vl1d_rd_miss     = 64'd0;
      assign vl1d_rd_merge    = 64'd0;
      assign vl1d_snoop_inval = 64'd0;
      assign vl1d_mshr_poison = 64'd0;
      assign vl1d_wcb_flush   = 64'd0;
      assign vl1d_host_inval  = 64'd0;
    end
  end else begin: gen_no_cvxif
    assign cvxif_resp = '0;
    assign vlsu_dcache_req_valid      = 1'b0;
    assign vlsu_dcache_req_we         = 1'b0;
    assign vlsu_dcache_req_inval      = 1'b0;
    assign vlsu_dcache_req_paddr      = '0;
    assign vlsu_dcache_req_tid        = '0;
    assign vlsu_dcache_req_size       = '0;
    assign vlsu_dcache_req_be         = '0;
    assign vlsu_dcache_req_wdata      = '0;
    assign vlsu_dcache_req_cacheable  = 1'b0;
    assign vlsu_dcache_req_bufferable = 1'b0;
    assign vlsu_st_pending            = 1'b0;
    assign vlsu_st_committed_busy     = 1'b0;
    assign vlsu_st_spec_busy          = 1'b0;
    assign host_st_conflict           = 1'b0;
    assign vl1d_axi_arvalid = 1'b0;
    assign vl1d_axi_arid    = '0;
    assign vl1d_axi_araddr  = '0;
    assign vl1d_axi_arlen   = '0;
    assign vl1d_axi_arsize  = '0;
    assign vl1d_axi_arburst = '0;
    assign vl1d_axi_arcache = '0;
    assign vl1d_axi_rready  = 1'b0;
    assign vl1d_axi_awvalid = 1'b0;
    assign vl1d_axi_awid    = '0;
    assign vl1d_axi_awaddr  = '0;
    assign vl1d_axi_awlen   = '0;
    assign vl1d_axi_awsize  = '0;
    assign vl1d_axi_awburst = '0;
    assign vl1d_axi_awcache = '0;
    assign vl1d_axi_wvalid  = 1'b0;
    assign vl1d_axi_wdata   = '0;
    assign vl1d_axi_wstrb   = '0;
    assign vl1d_axi_wlast   = 1'b0;
    assign vl1d_axi_bready  = 1'b0;
    assign vl1d_rd_hit      = 64'd0;
    assign vl1d_rd_miss     = 64'd0;
    assign vl1d_rd_merge    = 64'd0;
    assign vl1d_snoop_inval = 64'd0;
    assign vl1d_mshr_poison = 64'd0;
    assign vl1d_wcb_flush   = 64'd0;
    assign vl1d_host_inval  = 64'd0;
  end

  // ---------------------------------------------------------------------------
  // System AXI4 Master Wiring:
  //   - VLSU_MEM_BACKEND=0: 0-cycle direct pass-through from i_cva6
  //   - VLSU_MEM_BACKEND=1: 2-to-1 AXI4 arbiter merging CVA6 + Private RO-vL1D
  //                         BEFORE ariane_testharness's +dram_latency shim
  // ---------------------------------------------------------------------------
  generate
    if (!VLSU_MEM_BACKEND) begin : gen_axi_direct
      assign noc_req_o     = cva6_noc_req;
      assign cva6_noc_resp = noc_resp_i;

      assign vl1d_axi_arready = 1'b0;
      assign vl1d_axi_rvalid  = 1'b0;
      assign vl1d_axi_rid     = '0;
      assign vl1d_axi_rdata   = '0;
      assign vl1d_axi_rresp   = '0;
      assign vl1d_axi_rlast   = 1'b0;
      assign vl1d_axi_awready = 1'b0;
      assign vl1d_axi_wready  = 1'b0;
      assign vl1d_axi_bvalid  = 1'b0;
      assign vl1d_axi_bid     = '0;
      assign vl1d_axi_bresp   = '0;
    end else begin : gen_axi_vl1d_mux
      noc_req_t  vl1d_noc_req;
      noc_resp_t vl1d_noc_resp;

      always_comb begin : p_pack_vl1d_axi
        vl1d_noc_req           = '0;
        vl1d_noc_req.ar_valid  = vl1d_axi_arvalid;
        vl1d_noc_req.ar.id     = {{(AxiIdWidth-4){1'b0}}, vl1d_axi_arid};
        vl1d_noc_req.ar.addr   = {{(AxiAddrWidth-CVA6Cfg.PLEN){1'b0}}, vl1d_axi_araddr};
        vl1d_noc_req.ar.len    = vl1d_axi_arlen;
        vl1d_noc_req.ar.size   = vl1d_axi_arsize;
        vl1d_noc_req.ar.burst  = vl1d_axi_arburst;
        vl1d_noc_req.ar.cache  = vl1d_axi_arcache;
        vl1d_noc_req.r_ready   = vl1d_axi_rready;

        vl1d_noc_req.aw_valid  = vl1d_axi_awvalid;
        vl1d_noc_req.aw.id     = {{(AxiIdWidth-4){1'b0}}, vl1d_axi_awid};
        vl1d_noc_req.aw.addr   = {{(AxiAddrWidth-CVA6Cfg.PLEN){1'b0}}, vl1d_axi_awaddr};
        vl1d_noc_req.aw.len    = vl1d_axi_awlen;
        vl1d_noc_req.aw.size   = vl1d_axi_awsize;
        vl1d_noc_req.aw.burst  = vl1d_axi_awburst;
        vl1d_noc_req.aw.cache  = vl1d_axi_awcache;
        vl1d_noc_req.w_valid   = vl1d_axi_wvalid;
        vl1d_noc_req.w.data    = vl1d_axi_wdata;
        vl1d_noc_req.w.strb    = vl1d_axi_wstrb;
        vl1d_noc_req.w.last    = vl1d_axi_wlast;
        vl1d_noc_req.b_ready   = vl1d_axi_bready;
      end

      assign vl1d_axi_arready = vl1d_noc_resp.ar_ready;
      assign vl1d_axi_rvalid  = vl1d_noc_resp.r_valid;
      assign vl1d_axi_rid     = vl1d_noc_resp.r.id[3:0];
      assign vl1d_axi_rdata   = vl1d_noc_resp.r.data;
      assign vl1d_axi_rresp   = vl1d_noc_resp.r.resp;
      assign vl1d_axi_rlast   = vl1d_noc_resp.r.last;
      assign vl1d_axi_awready = vl1d_noc_resp.aw_ready;
      assign vl1d_axi_wready  = vl1d_noc_resp.w_ready;
      assign vl1d_axi_bvalid  = vl1d_noc_resp.b_valid;
      assign vl1d_axi_bid     = vl1d_noc_resp.b.id[3:0];
      assign vl1d_axi_bresp   = vl1d_noc_resp.b.resp;

      vlsu_axi_2to1_mux #(
          .axi_req_t      ( noc_req_t  ),
          .axi_resp_t     ( noc_resp_t ),
          .VL1D_ID_PREFIX ( 3'b010     )
      ) i_vlsu_axi_2to1_mux (
          .clk_i       ( clk_i         ),
          .rst_ni      ( rst_ni        ),
          .cva6_req_i  ( cva6_noc_req  ),
          .cva6_resp_o ( cva6_noc_resp ),
          .vl1d_req_i  ( vl1d_noc_req  ),
          .vl1d_resp_o ( vl1d_noc_resp ),
          .mst_req_o   ( noc_req_o     ),
          .mst_resp_i  ( noc_resp_i    )
      );
    end
  endgenerate

endmodule // ariane
