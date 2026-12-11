// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: AXI4 Burst Merger / Coalescer (Passive Pass-Through Skeleton)
//              Inserted between the CVA6/HPDcache AXI4 master output and the
//              memory interconnect. When ENABLE_COALESCE == 1'b0, all AXI4
//              AW/W/B/AR/R channels are forwarded combinatorially with
//              0-cycle latency.

module axi_burst_merger #(
    parameter bit  ENABLE_COALESCE = 1'b0,
    parameter type axi_req_t       = logic,
    parameter type axi_resp_t      = logic
) (
    input  logic      clk_i,
    input  logic      rst_ni,
    // Slave port (from CVA6 / HPDcache AXI4 master)
    input  axi_req_t  slv_req_i,
    output axi_resp_t slv_resp_o,
    // Master port (to memory interconnect / AXI Xbar)
    output axi_req_t  mst_req_o,
    input  axi_resp_t mst_resp_i
);

  generate
    if (!ENABLE_COALESCE) begin : gen_passthrough
      // AW channel
      assign mst_req_o.aw        = slv_req_i.aw;
      assign mst_req_o.aw_valid  = slv_req_i.aw_valid;
      assign slv_resp_o.aw_ready = mst_resp_i.aw_ready;

      // W channel
      assign mst_req_o.w         = slv_req_i.w;
      assign mst_req_o.w_valid   = slv_req_i.w_valid;
      assign slv_resp_o.w_ready  = mst_resp_i.w_ready;

      // B channel
      assign slv_resp_o.b        = mst_resp_i.b;
      assign slv_resp_o.b_valid  = mst_resp_i.b_valid;
      assign mst_req_o.b_ready   = slv_req_i.b_ready;

      // AR channel
      assign mst_req_o.ar        = slv_req_i.ar;
      assign mst_req_o.ar_valid  = slv_req_i.ar_valid;
      assign slv_resp_o.ar_ready = mst_resp_i.ar_ready;

      // R channel
      assign slv_resp_o.r        = mst_resp_i.r;
      assign slv_resp_o.r_valid  = mst_resp_i.r_valid;
      assign mst_req_o.r_ready   = slv_req_i.r_ready;
    end else begin : gen_coalesce_placeholder
      // Coalescing FSM not yet implemented; keep 0-cycle pass-through
      assign mst_req_o  = slv_req_i;
      assign slv_resp_o = mst_resp_i;
    end
  endgenerate

endmodule
