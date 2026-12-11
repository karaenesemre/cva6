// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: VLSU Top-Level Wrapper (Passive Pass-Through Skeleton)
//              Wraps the existing cvxif_example_coprocessor without altering
//              any CV-X-IF signals or timing (preserving CUS_ADD/CUS_NOP).

module vlsu_top #(
    // CVXIF Types
    parameter int unsigned NrRgprPorts         = 2,
    parameter int unsigned XLEN                = 32,
    parameter type         readregflags_t      = logic,
    parameter type         writeregflags_t     = logic,
    parameter type         id_t                = logic,
    parameter type         hartid_t            = logic,
    parameter type         x_compressed_req_t  = logic,
    parameter type         x_compressed_resp_t = logic,
    parameter type         x_issue_req_t       = logic,
    parameter type         x_issue_resp_t      = logic,
    parameter type         x_register_t        = logic,
    parameter type         x_commit_t          = logic,
    parameter type         x_result_t          = logic,
    parameter type         cvxif_req_t         = logic,
    parameter type         cvxif_resp_t        = logic
) (
    input  logic        clk_i,
    input  logic        rst_ni,
    input  cvxif_req_t  cvxif_req_i,
    output cvxif_resp_t cvxif_resp_o
);

  cvxif_example_coprocessor #(
      .NrRgprPorts        (NrRgprPorts),
      .XLEN               (XLEN),
      .readregflags_t     (readregflags_t),
      .writeregflags_t    (writeregflags_t),
      .id_t               (id_t),
      .hartid_t           (hartid_t),
      .x_compressed_req_t (x_compressed_req_t),
      .x_compressed_resp_t(x_compressed_resp_t),
      .x_issue_req_t      (x_issue_req_t),
      .x_issue_resp_t     (x_issue_resp_t),
      .x_register_t       (x_register_t),
      .x_commit_t         (x_commit_t),
      .x_result_t         (x_result_t),
      .cvxif_req_t        (cvxif_req_t),
      .cvxif_resp_t       (cvxif_resp_t)
  ) i_cvxif_coprocessor (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .cvxif_req_i (cvxif_req_i),
      .cvxif_resp_o(cvxif_resp_o)
  );

endmodule
