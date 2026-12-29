// Copyright 2024 Thales DIS France SAS
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Original Author: Guillaume Chauvon

module cvxif_issue_register_commit_if_driver #(
    parameter config_pkg::cva6_cfg_t CVA6Cfg = config_pkg::cva6_cfg_empty,
    parameter type x_issue_req_t = logic,
    parameter type x_issue_resp_t = logic,
    parameter type x_register_t = logic,
    parameter type x_commit_t = logic,
    parameter type scoreboard_entry_t = logic
) (
    // CVA6 inputs
    input logic clk_i,
    input logic rst_ni,
    // Un-issued instructions are flushed (mispredict or pipeline flush)
    input logic flush_i,
    // The whole scoreboard is flushed
    input logic flush_sb_i,
    // Debug single step: every retiring instruction flushes
    input logic single_step_i,
    // Scoreboard entries that are issued and not cancelled, indexed by transaction ID
    input logic [CVA6Cfg.NR_SB_ENTRIES-1:0] sb_issued_i,
    input scoreboard_entry_t [CVA6Cfg.NR_SB_ENTRIES-1:0] sb_entry_i,
    input logic [CVA6Cfg.XLEN-1:0] hart_id_i,
    // CVXIF Issue interface
    input logic issue_ready_i,
    input x_issue_resp_t issue_resp_i,
    output logic issue_valid_o,
    output x_issue_req_t issue_req_o,
    // CVXIF Register interface
    input logic register_ready_i,
    output logic register_valid_o,
    output x_register_t register_o,
    // CVXIF Commit interface
    output logic commit_valid_o,
    output x_commit_t commit_o,
    // IRO in/out
    input logic valid_i,
    input logic [31:0] x_off_instr_i,
    input logic [CVA6Cfg.TRANS_ID_BITS-1:0] x_trans_id_i,
    input [(CVA6Cfg.NrRgprPorts/CVA6Cfg.NrIssuePorts)-1:0][CVA6Cfg.XLEN-1:0] register_i,
    input logic [(CVA6Cfg.NrRgprPorts/CVA6Cfg.NrIssuePorts)-1:0] rs_valid_i
);
  localparam int unsigned NR_SB = CVA6Cfg.NR_SB_ENTRIES;
  localparam int unsigned ID_W = CVA6Cfg.TRANS_ID_BITS;

  logic kill_q, kill_d;

  // X_ISSUE_REGISTER_SPLIT = 0 : Issue and register transactions are synchronous
  // Mandatory assignment
  assign register_valid_o  = issue_valid_o;
  assign register_o.hartid = issue_req_o.hartid;
  assign register_o.id     = issue_req_o.id;

  always_comb begin
    // Trans IDs are reused after a flush: finish killing the old ones first
    issue_valid_o       = valid_i && ~flush_i && ~kill_q;
    issue_req_o.instr   = x_off_instr_i;
    issue_req_o.hartid  = hart_id_i;
    issue_req_o.id      = x_trans_id_i;
    register_o.rs       = register_i;
    register_o.rs_valid = rs_valid_i;
  end

  // ---------------------------------------------------------------------------
  // Commit / kill
  //
  // Invariant: an offloaded instruction is committed only once no older
  // instruction can flush the pipeline any more. Every accepted instruction gets
  // exactly one commit or one kill.
  //
  // Only older instructions are waited for, so the wait follows program order and
  // cannot deadlock. Offloaded instructions issue on port 0 only: at issue, every
  // valid scoreboard entry is older.
  // ---------------------------------------------------------------------------
  // Offloaded instruction that was rejected, or that may return an exception
  logic [NR_SB-1:0] x_trap_q;
  // Entry may still flush the pipeline
  logic [NR_SB-1:0] sb_unsafe;

  always_comb begin : p_unsafe
    for (int unsigned i = 0; i < NR_SB; i++) begin
      unique case (sb_entry_i[i].fu)
        // A misprediction is resolved, and closes issue_valid_o, in the only cycle
        // an instruction could issue behind the branch: it never reaches this point.
        ariane_pkg::NONE, ariane_pkg::ALU, ariane_pkg::AES, ariane_pkg::CTRL_FLOW,
        ariane_pkg::MULT, ariane_pkg::FPU, ariane_pkg::FPU_VEC:
        sb_unsafe[i] = 1'b0;
        // Can fault until it has written back
        ariane_pkg::LOAD:  sb_unsafe[i] = !sb_entry_i[i].valid;
        ariane_pkg::CVXIF: sb_unsafe[i] = x_trap_q[i] && !sb_entry_i[i].valid;
        // STORE (AMO included), CSR and fences: until they retire. A retired store is in
        // the commit queue, which the coprocessor sees through host_stbuf_empty.
        default:           sb_unsafe[i] = 1'b1;
      endcase
      // Interrupts and debug requests are attached to an instruction in ID as an exception.
      // Triggers and single step can flush on the retirement of any instruction.
      if (sb_entry_i[i].ex.valid || sb_entry_i[i].ex.timing || single_step_i || CVA6Cfg.Sdtrig)
        sb_unsafe[i] = 1'b1;
      if (!sb_issued_i[i]) sb_unsafe[i] = 1'b0;
    end
  end

  // Accepted instructions waiting for their commit, in program order
  logic [NR_SB-1:0][ ID_W-1:0] pend_id_q;
  logic [NR_SB-1:0][NR_SB-1:0] pend_wait_q, pend_wait_d;  // older entries still unsafe
  logic [ID_W-1:0] pend_rptr_q, pend_wptr_q;
  logic [ID_W:0] pend_cnt_q, pend_cnt_d;
  logic issue_hs, commit_at_issue, pend_push, pend_pop;

  assign issue_hs = issue_valid_o && issue_ready_i;
  // Nothing older is unsafe: commit together with the issue handshake
  assign commit_at_issue = issue_hs && (pend_cnt_q == '0) && !(|sb_unsafe);
  assign pend_push = issue_hs && issue_resp_i.accept && !commit_at_issue;
  assign pend_pop = (pend_cnt_q != '0) &&
                    (kill_q || ((pend_wait_q[pend_rptr_q] & sb_unsafe) == '0));
  assign pend_cnt_d = pend_cnt_q + (ID_W+1)'(pend_push) - (ID_W+1)'(pend_pop);
  // A flush kills everything still waiting, one instruction per cycle
  assign kill_d = (kill_q || flush_sb_i) && (pend_cnt_d != '0);

  always_comb begin : p_wait
    // A bit only ever clears: a freed entry is seen as not issued for at least one cycle
    for (int unsigned e = 0; e < NR_SB; e++) pend_wait_d[e] = pend_wait_q[e] & sb_unsafe;
    if (pend_push) pend_wait_d[pend_wptr_q] = sb_unsafe;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin : p_regs
    if (!rst_ni) begin
      x_trap_q    <= '0;
      pend_id_q   <= '0;
      pend_wait_q <= '0;
      pend_rptr_q <= '0;
      pend_wptr_q <= '0;
      pend_cnt_q  <= '0;
      kill_q      <= 1'b0;
    end else begin
      if (issue_hs) x_trap_q[x_trans_id_i] <= !issue_resp_i.accept || issue_resp_i.exc;
      if (pend_push) begin
        pend_id_q[pend_wptr_q] <= x_trans_id_i;
        pend_wptr_q            <= pend_wptr_q + 1'b1;
      end
      if (pend_pop) pend_rptr_q <= pend_rptr_q + 1'b1;
      pend_wait_q <= pend_wait_d;
      pend_cnt_q  <= pend_cnt_d;
      kill_q      <= kill_d;
    end
  end

  assign commit_valid_o       = pend_pop || commit_at_issue;
  assign commit_o.hartid      = issue_req_o.hartid;
  assign commit_o.id          = (pend_cnt_q != '0) ? pend_id_q[pend_rptr_q] : issue_req_o.id;
  assign commit_o.commit_kill = kill_q;

  //pragma translate_off
  // A flushing instruction is itself unsafe, so nothing younger commits in the flush cycle
  assert property (@(posedge clk_i) disable iff (!rst_ni) flush_sb_i && !kill_q |-> !commit_valid_o)
  else $fatal(1, "[cvxif] instruction committed in the cycle that flushes it");
  assert property (@(posedge clk_i) disable iff (!rst_ni) flush_i |-> !issue_valid_o)
  else $fatal(1, "[cvxif] instruction offloaded in a flush cycle");
  assert property (@(posedge clk_i) disable iff (!rst_ni) pend_push |-> pend_cnt_q < (ID_W+1)'(NR_SB))
  else $fatal(1, "[cvxif] commit queue overflow");
  //pragma translate_on

endmodule
