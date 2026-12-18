// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Zero-Cycle Combinational VLSU Memory <-> HPDcache Requester Adapter.
//              Bridges the backend-agnostic vlsu_mem_req_t / vlsu_mem_rsp_t
//              interface to CVA6's physically-indexed HPDcache requester port
//              with zero pipeline registers and zero added latency.

module vlsu_hpdcache_adapter
  import vlsu_if_pkg::*;
#(
    parameter int unsigned ADDR_W    = VLSU_ADDR_W,
    parameter int unsigned DATA_W    = VLSU_DATA_W,
    parameter int unsigned TID_W     = VLSU_TID_W,
    parameter type         mem_req_t = vlsu_mem_req_t,
    parameter type         mem_rsp_t = vlsu_mem_rsp_t
) (
    // Backend-agnostic internal VLSU memory interface
    input  logic                mem_req_valid_i,
    output logic                mem_req_ready_o,
    input  mem_req_t            mem_req_i,

    output logic                mem_rsp_valid_o,
    input  logic                mem_rsp_ready_i,
    output mem_rsp_t            mem_rsp_o,

    // CVA6 physically-indexed HPDcache requester interface
    output logic                hpdcache_req_valid_o,
    input  logic                hpdcache_req_ready_i,
    output logic                hpdcache_req_we_o,
    output logic [ADDR_W-1:0]   hpdcache_req_paddr_o,
    output logic [TID_W-1:0]    hpdcache_req_tid_o,
    output logic [2:0]          hpdcache_req_size_o,
    output logic [DATA_W/8-1:0] hpdcache_req_be_o,
    output logic [DATA_W-1:0]   hpdcache_req_wdata_o,
    output logic                hpdcache_req_cacheable_o,
    output logic                hpdcache_req_bufferable_o,

    input  logic                hpdcache_rsp_valid_i,
    input  logic [DATA_W-1:0]   hpdcache_rsp_rdata_i,
    input  logic [TID_W-1:0]    hpdcache_rsp_tid_i,
    input  logic                hpdcache_rsp_error_i,
    input  logic                hpdcache_rsp_aborted_i
);

  // Request channel (0-cycle combinational)
  assign hpdcache_req_valid_o      = mem_req_valid_i;
  assign mem_req_ready_o           = hpdcache_req_ready_i;
  assign hpdcache_req_we_o         = (mem_req_i.op == VLSU_MEM_OP_STORE);
  assign hpdcache_req_paddr_o      = mem_req_i.addr[ADDR_W-1:0];
  assign hpdcache_req_tid_o        = mem_req_i.tid[TID_W-1:0];
  assign hpdcache_req_size_o       = mem_req_i.size;
  assign hpdcache_req_be_o         = mem_req_i.be[DATA_W/8-1:0];
  assign hpdcache_req_wdata_o      = mem_req_i.wdata[DATA_W-1:0];
  assign hpdcache_req_cacheable_o  = mem_req_i.cacheable;
  assign hpdcache_req_bufferable_o = mem_req_i.bufferable;

  // Response channel (0-cycle combinational; HPDcache responses are non-stalling)
  // mem_rsp_ready_i is always asserted by vlsu_core; gated cleanly if backend supports stalls.
  assign mem_rsp_valid_o = hpdcache_rsp_valid_i && mem_rsp_ready_i;

  always_comb begin
    mem_rsp_o         = '0;
    mem_rsp_o.rdata   = mem_rsp_i_rdata_cast(hpdcache_rsp_rdata_i);
    mem_rsp_o.tid     = mem_rsp_i_tid_cast(hpdcache_rsp_tid_i);
    mem_rsp_o.error   = hpdcache_rsp_error_i;
    mem_rsp_o.aborted = hpdcache_rsp_aborted_i;
  end

  function automatic logic [$bits(mem_rsp_o.rdata)-1:0] mem_rsp_i_rdata_cast(
      input logic [DATA_W-1:0] d
  );
    return ($bits(mem_rsp_o.rdata))'(d);
  endfunction

  function automatic logic [$bits(mem_rsp_o.tid)-1:0] mem_rsp_i_tid_cast(
      input logic [TID_W-1:0] t
  );
    return ($bits(mem_rsp_o.tid))'(t);
  endfunction

endmodule
