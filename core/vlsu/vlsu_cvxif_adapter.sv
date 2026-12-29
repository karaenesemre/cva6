// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Zero-Cycle Combinational CV-X-IF <-> Host-Agnostic VPU Adapter.
//              Converts CVA6 CV-X-IF request/response structs to/from the
//              vendor-neutral vlsu_host_* signals while routing non-VPU
//              instructions (CUS_ADD / CUS_NOP / compressed) to the companion
//              example coprocessor with zero added latency.

module vlsu_cvxif_adapter
  import vlsu_if_pkg::*;
#(
    parameter int unsigned XLEN            = 64,
    parameter type         readregflags_t  = logic,
    parameter type         writeregflags_t = logic,
    parameter type         id_t            = logic,
    parameter type         hartid_t        = logic,
    parameter type         cvxif_req_t     = logic,
    parameter type         cvxif_resp_t    = logic
) (
    // CVA6 CV-X-IF interface
    input  cvxif_req_t            cvxif_req_i,
    output cvxif_resp_t           cvxif_resp_o,

    // Companion non-VPU coprocessor pass-through (CUS_ADD / CUS_NOP / compressed)
    output cvxif_req_t            copro_cvxif_req_o,
    input  cvxif_resp_t           copro_cvxif_resp_i,

    // Host-agnostic VPU control interface
    output logic                  host_issue_valid_o,
    input  logic                  host_issue_ready_i,
    output vlsu_host_issue_req_t  host_issue_req_o,
    input  vlsu_host_issue_resp_t host_issue_resp_i,

    output logic                  host_commit_valid_o,
    output vlsu_host_commit_t     host_commit_o,

    input  logic                  host_result_valid_i,
    output logic                  host_result_ready_o,
    input  vlsu_host_result_t     host_result_i
);

  // ---------------------------------------------------------------------------
  // 1. CV-X-IF -> Host-Agnostic Issue & Commit (0-cycle combinational)
  // ---------------------------------------------------------------------------
  always_comb begin
    host_issue_valid_o        = cvxif_req_i.issue_valid;
    host_issue_req_o          = '0;
    host_issue_req_o.instr    = cvxif_req_i.issue_req.instr;
    host_issue_req_o.id       = VLSU_HOST_ID_W'(cvxif_req_i.issue_req.id);
    host_issue_req_o.hartid   = VLSU_HOST_HART_W'(cvxif_req_i.issue_req.hartid);
    host_issue_req_o.rs0      = VLSU_HOST_XLEN'(cvxif_req_i.register.rs[0]);
    host_issue_req_o.rs1      = VLSU_HOST_XLEN'(cvxif_req_i.register.rs[1]);
    host_issue_req_o.rs_valid = cvxif_req_i.register.rs_valid[1:0];

    host_commit_valid_o       = cvxif_req_i.commit_valid;
    host_commit_o             = '0;
    host_commit_o.id          = VLSU_HOST_ID_W'(cvxif_req_i.commit.id);
    host_commit_o.hartid      = VLSU_HOST_HART_W'(cvxif_req_i.commit.hartid);
    host_commit_o.commit_kill = cvxif_req_i.commit.commit_kill;
  end

  // ---------------------------------------------------------------------------
  // 2. Non-VPU Coprocessor Bypass Routing (0-cycle combinational)
  // ---------------------------------------------------------------------------
  always_comb begin
    copro_cvxif_req_o                = cvxif_req_i;
    copro_cvxif_req_o.issue_valid    = cvxif_req_i.issue_valid    && !host_issue_resp_i.claimed;
    copro_cvxif_req_o.register_valid = cvxif_req_i.register_valid && !host_issue_resp_i.claimed;
  end

  // Result arbitration priority: companion coprocessor > VPU
  assign host_result_ready_o = cvxif_req_i.result_ready && !copro_cvxif_resp_i.result_valid;

  // ---------------------------------------------------------------------------
  // 3. Host-Agnostic / Coprocessor -> CV-X-IF Response (0-cycle combinational)
  // ---------------------------------------------------------------------------
  always_comb begin
    cvxif_resp_o                  = '0;
    cvxif_resp_o.compressed_ready = copro_cvxif_resp_i.compressed_ready;
    cvxif_resp_o.compressed_resp  = copro_cvxif_resp_i.compressed_resp;

    // Issue & Register handshake
    if (cvxif_req_i.issue_valid && host_issue_resp_i.claimed) begin
      cvxif_resp_o.issue_resp.accept        = host_issue_resp_i.accept;
      cvxif_resp_o.issue_resp.writeback     = host_issue_resp_i.writeback ? writeregflags_t'(1) : '0;
      cvxif_resp_o.issue_resp.register_read = readregflags_t'(host_issue_resp_i.register_read);
      cvxif_resp_o.issue_resp.exc           = host_issue_resp_i.exc;
      cvxif_resp_o.issue_ready              = host_issue_ready_i;
      cvxif_resp_o.register_ready           = host_issue_ready_i;
    end else begin
      cvxif_resp_o.issue_resp     = copro_cvxif_resp_i.issue_resp;
      cvxif_resp_o.issue_ready    = copro_cvxif_resp_i.issue_ready;
      cvxif_resp_o.register_ready = copro_cvxif_resp_i.register_ready;
    end

    // Result channel
    if (copro_cvxif_resp_i.result_valid) begin
      cvxif_resp_o.result_valid = 1'b1;
      cvxif_resp_o.result       = copro_cvxif_resp_i.result;
    end else if (host_result_valid_i) begin
      cvxif_resp_o.result_valid  = 1'b1;
      cvxif_resp_o.result.hartid = hartid_t'(host_result_i.hartid);
      cvxif_resp_o.result.id     = id_t'(host_result_i.id);
      cvxif_resp_o.result.data   = host_result_i.data[XLEN-1:0];
      cvxif_resp_o.result.rd      = host_result_i.rd;
      cvxif_resp_o.result.we      = host_result_i.we ? writeregflags_t'(1) : '0;
      cvxif_resp_o.result.exc     = host_result_i.exc;
      cvxif_resp_o.result.exccode = host_result_i.exccode;
    end else begin
      cvxif_resp_o.result_valid = 1'b0;
      cvxif_resp_o.result       = '0;
    end
  end

endmodule
