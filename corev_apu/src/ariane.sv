// Copyright 2017-2019 ETH Zurich and University of Bologna.
// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License.  You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51. Unless required by applicable law
// or agreed to in writing, software, hardware and materials distributed under
// this License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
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
  // VLSU Coalescer parameters
  parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
  parameter int unsigned VLSU_COALESCE_WAIT   = 4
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

  // VLSU direct HPDcache requester port signals
  logic                             vlsu_dcache_req_valid;
  logic                             vlsu_dcache_req_ready;
  logic                             vlsu_dcache_req_we;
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

  cva6 #(
    .CVA6Cfg ( CVA6Cfg ),
    //.rvfi_probes_instr_t ( rvfi_probes_instr_t ),
    //.rvfi_probes_csr_t ( rvfi_probes_csr_t ),
    .rvfi_probes_t ( rvfi_probes_t ),
    //.axi_ar_chan_t (axi_ar_chan_t),
    //.axi_aw_chan_t (axi_aw_chan_t),
    //.axi_w_chan_t (axi_w_chan_t),
    .noc_req_t (noc_req_t),
    .noc_resp_t (noc_resp_t)
    //.readregflags_t (readregflags_t),
    //.writeregflags_t (writeregflags_t),
    //.id_t (id_t),
    //.hartid_t (hartid_t),
    //.x_compressed_req_t (x_compressed_req_t),
    //.x_compressed_resp_t (x_compressed_resp_t),
    //.x_issue_req_t (x_issue_req_t),
    //.x_issue_resp_t (x_issue_resp_t),
    //.x_register_t (x_register_t),
    //.x_commit_t (x_commit_t),
    //.x_result_t (x_result_t),
    //.cvxif_req_t (cvxif_req_t),
    //.cvxif_resp_t (cvxif_resp_t)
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
    .noc_req_o            ( noc_req_o                 ),
    .noc_resp_i           ( noc_resp_i                ),
    .vlsu_dcache_req_valid_i     ( vlsu_dcache_req_valid      ),
    .vlsu_dcache_req_ready_o     ( vlsu_dcache_req_ready      ),
    .vlsu_dcache_req_we_i        ( vlsu_dcache_req_we         ),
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
    .vlsu_dcache_rsp_aborted_o   ( vlsu_dcache_rsp_aborted    )
  );



  if (CVA6Cfg.CvxifEn) begin: gen_cvxif
    if (CVA6Cfg.CoproType == config_pkg::COPRO_EXAMPLE) begin: gen_COPRO_EXAMPLE
      vlsu_top #(
        .ENABLE_VLSU_COALESCE (ENABLE_VLSU_COALESCE),
        .VLSU_COALESCE_WAIT (VLSU_COALESCE_WAIT),
        .ENABLE_HOST_ORDER_SYNC (1'b0),
        .NrRgprPorts (CVA6Cfg.NrRgprPorts),
        .XLEN (CVA6Cfg.XLEN),
        .PLEN (CVA6Cfg.PLEN),
        .DcacheIdWidth (CVA6Cfg.DcacheIdWidth),
        .readregflags_t (readregflags_t),
        .writeregflags_t (writeregflags_t),
        .id_t (id_t),
        .hartid_t (hartid_t),
        .x_compressed_req_t (x_compressed_req_t),
        .x_compressed_resp_t (x_compressed_resp_t),
        .x_issue_req_t (x_issue_req_t),
        .x_issue_resp_t (x_issue_resp_t),
        .x_register_t (x_register_t),
        .x_commit_t (x_commit_t),
        .x_result_t (x_result_t),
        .cvxif_req_t (cvxif_req_t),
        .cvxif_resp_t (cvxif_resp_t)
      ) i_vlsu_top (
        .clk_i                       ( clk_i                      ),
        .rst_ni                      ( rst_ni                     ),
        .cvxif_req_i                 ( cvxif_req                  ),
        .cvxif_resp_o                ( cvxif_resp                 ),
        .vlsu_dcache_req_valid_o     ( vlsu_dcache_req_valid      ),
        .vlsu_dcache_req_ready_i     ( vlsu_dcache_req_ready      ),
        .vlsu_dcache_req_we_o        ( vlsu_dcache_req_we         ),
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
        // TODO: export wbuffer_empty from core/cva6.sv when enabling ENABLE_HOST_ORDER_SYNC=1
        .host_stbuf_empty_i          ( 1'b1                       ),
        .vlsu_st_pending_o           ( /* unused */               ),
        .vlsu_st_addr_valid_o        ( /* unused */               ),
        .vlsu_st_addr_o              ( /* unused */               )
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
      assign vlsu_dcache_req_paddr      = '0;
      assign vlsu_dcache_req_tid        = '0;
      assign vlsu_dcache_req_size       = '0;
      assign vlsu_dcache_req_be         = '0;
      assign vlsu_dcache_req_wdata      = '0;
      assign vlsu_dcache_req_cacheable  = 1'b0;
      assign vlsu_dcache_req_bufferable = 1'b0;
      
    end
  end else begin: gen_no_cvxif
    assign cvxif_resp = '0;
    assign vlsu_dcache_req_valid      = 1'b0;
    assign vlsu_dcache_req_we         = 1'b0;
    assign vlsu_dcache_req_paddr      = '0;
    assign vlsu_dcache_req_tid        = '0;
    assign vlsu_dcache_req_size       = '0;
    assign vlsu_dcache_req_be         = '0;
    assign vlsu_dcache_req_wdata      = '0;
    assign vlsu_dcache_req_cacheable  = 1'b0;
    assign vlsu_dcache_req_bufferable = 1'b0;
  end


endmodule // ariane
