// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Synthesizable single-lane integer VALU, DLEN bits per cycle (vpu_pkg::DLEN, default 64).
//              - Executes valu_uop_t micro-ops from vpu_sequencer in order, for SEW = 8/16/32/64 and
//                LMUL = mf8..m8: vadd.{vv,vx,vi}, vsub.{vv,vx}, vmul.{vv,vx}, vmacc.{vv,vx},
//                vsrl.{vi,vx}, vsll.{vi,vx}, vand.{vv,vx}, vor.{vv,vx}, vmv.v.{v,x,i}, vredsum.vs.
//              - Inactive, prestart and tail elements stay undisturbed (byte enables).
//              - Only the DLEN-bit words that hold elements vstart..vl-1 are visited, one per cycle.
//              - Pipeline, for a word requested in cycle t:
//                  t    read request
//                  t+1  operands arrive; add, shift, logic, move, reduction step, or multiply (DSP registers)
//                  t+2  write, or the last step of vmul and vmacc, which then write in t+3
//                vmacc asks for its accumulator vd in t+1. At full speed that is one word behind vs1 and vs2, so
//                the three reads of LMUL >= 4 are never all in the same bank of the VRF.
//              - Nothing enters the pipeline before its commit, so a kill only touches the dispatch queue.
//              - Every VRF port has a valid/ready handshake and any of them may stall. The pipeline relies on
//                the register locks of vpu_sequencer: no op in flight reads or writes a register that
//                another one writes.

module vpu_valu
  import vpu_pkg::*;
(
    input  logic                     clk_i,
    input  logic                     rst_ni,

    // Decoded micro-op dispatch from vpu_sequencer
    input  logic                     valu_disp_valid_i,
    output logic                     valu_disp_ready_o,
    input  valu_uop_t                valu_disp_uop_i,
    input  logic                     valu_disp_commit_i,
    input  logic                     valu_disp_kill_i,

    // Deferred host commit / kill channel from vpu_sequencer
    input  logic                     valu_commit_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0] valu_commit_cmd_id_i,
    input  logic                     valu_commit_kill_i,

    // Completion (in the cycle of the last write) & busy status
    output logic                     valu_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0] valu_done_cmd_id_o,
    output logic                     valu_busy_o,

    // VRF read ports (0 = vs2, 1 = vs1, 2 = vd as accumulator). A port answers its requests in order,
    // one cycle after the request or later.
    output logic       [2:0]           vrf_rd_req_valid_o,
    input  logic       [2:0]           vrf_rd_req_ready_i,
    output vrf_dword_t [2:0]           vrf_rd_req_o,
    input  logic       [2:0]           vrf_rd_rsp_valid_i,
    output logic       [2:0]           vrf_rd_rsp_ready_o,
    input  logic       [2:0][DLEN-1:0] vrf_rd_rsp_data_i,
    input  logic [VLEN-1:0]            v0_mask_i,

    // VRF write port
    output logic                     vrf_wr_valid_o,
    input  logic                     vrf_wr_ready_i,
    output vrf_dword_t               vrf_wr_o,
    output logic [DLENB-1:0]         vrf_wr_be_o,
    output logic [DLEN-1:0]          vrf_wr_data_o,

    // Write notification, for chaining: this op is finished with this word of its destination. It also comes for
    // a word without an active element, which needs no write. Words outside vstart..vl-1 get none; they are
    // finished with valu_done_valid_o.
    output logic                     vrf_wr_note_valid_o,
    output vrf_wr_note_t             vrf_wr_note_o
);

  localparam int unsigned N_LANE64 = DLEN / 64;
  localparam int unsigned DOFF_W   = $clog2(DLENB);  // byte offset in a word
  localparam int unsigned GWORD_W  = 3 + DWORD_W;    // word index in a group of up to 8 registers

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  // SEW-partitioned 64-bit adder on one carry chain. A spacer bit below each byte passes the carry on within an
  // element (1 + 0) and sets the carry into the first byte of an element to cin (cin + cin).
  function automatic logic [63:0] add_sew(
      input logic [63:0] a,
      input logic [63:0] b,
      input logic        cin,
      input eew_e        sew
  );
    logic [71:0] x, y, s;
    for (int i = 0; i < 8; i++) begin
      x[i*9] = ((3'(i) & 3'((4'd1 << sew) - 4'd1)) == 3'd0) ? cin : 1'b1;
      y[i*9] = ((3'(i) & 3'((4'd1 << sew) - 4'd1)) == 3'd0) ? cin : 1'b0;
      x[i*9 + 1 +: 8] = a[i*8 +: 8];
      y[i*9 + 1 +: 8] = b[i*8 +: 8];
    end
    s = x + y;
    for (int i = 0; i < 8; i++) add_sew[i*8 +: 8] = s[i*9 + 1 +: 8];
  endfunction

  // Shift of all elements by the same amount (vsll and vsrl exist only as .vx and .vi here): one 64-bit right
  // shifter, a mask against bits of the next element, and bit reversal for the left shift
  function automatic logic [63:0] shift_sew(
      input logic [63:0] a,
      input logic [5:0]  amount,
      input logic        left,
      input eew_e        sew
  );
    logic [63:0] v, m;
    logic [5:0]  s;
    unique case (sew)
      EEW_8:   begin s = {3'd0, amount[2:0]}; m = {8{8'hFF         >> s}}; end
      EEW_16:  begin s = {2'd0, amount[3:0]}; m = {4{16'hFFFF      >> s}}; end
      EEW_32:  begin s = {1'd0, amount[4:0]}; m = {2{32'hFFFF_FFFF >> s}}; end
      default: begin s = amount;              m = {64{1'b1}}       >> s;   end
    endcase
    for (int i = 0; i < 64; i++) v[i] = left ? a[63 - i] : a[i];
    v = (v >> s) & m;
    for (int i = 0; i < 64; i++) shift_sew[i] = left ? v[63 - i] : v[i];
  endfunction

  // Sum of the elements of one word, in element 0
  function automatic logic [63:0] sum_word(
      input logic [DLEN-1:0] v,
      input eew_e            sew
  );
    logic [63:0] s;
    s = v[63:0];
    for (int l = 1; l < N_LANE64; l++) s = add_sew(s, v[l*64 +: 64], 1'b0, sew);
    if (sew != EEW_64)                    s = add_sew({32'd0, s[63:32]}, {32'd0, s[31:0]}, 1'b0, sew);
    if (sew == EEW_8 || sew == EEW_16)    s = add_sew({48'd0, s[31:16]}, {48'd0, s[15:0]}, 1'b0, sew);
    if (sew == EEW_8)                     s = {56'd0, s[15:8] + s[7:0]};
    return s;
  endfunction

  // ---------------------------------------------------------------------------
  // 1. Dispatch queue: 2 entries, so valu_disp_ready_o is a register and a new op can follow without a gap
  // ---------------------------------------------------------------------------
  typedef struct packed {
    valu_op_e                 op;
    valu_src_e                src_mode;
    eew_e                     sew;
    logic                     vm;
    logic [4:0]               vd;
    logic [4:0]               vs1;
    logic [4:0]               vs2;
    logic [4:0]               imm5;
    logic [63:0]              rs1_data;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
    logic                     first;     // word is the first one
    logic [GWORD_W-1:0]       word;      // next word to read, counts up in the head entry
    logic [GWORD_W-1:0]       last_word;
    logic [DOFF_W-1:0]        first_off; // first byte of element vstart in the first word
    logic [DOFF_W-1:0]        end_off;   // first byte after element vl-1 in the last word, 0 = the word is full
  } disp_entry_t;

  disp_entry_t [1:0] dq_q;
  logic        [1:0] dq_valid_q, dq_committed_q, dq_killed_q;
  logic              dq_wptr_q, dq_rptr_q;
  logic              dq_push, dq_pop;
  disp_entry_t       dq_new, head;

  assign valu_disp_ready_o = !(&dq_valid_q);
  assign dq_push           = valu_disp_valid_i && valu_disp_ready_o && !valu_disp_kill_i;
  assign head              = dq_q[dq_rptr_q];

  always_comb begin
    automatic logic [VL_W-1:0] vstart_b = valu_disp_uop_i.vstart << valu_disp_uop_i.sew; // vl, vstart in bytes
    automatic logic [VL_W-1:0] vl_b     = valu_disp_uop_i.vl     << valu_disp_uop_i.sew;
    dq_new           = '0;
    dq_new.op        = valu_disp_uop_i.op;
    dq_new.src_mode  = valu_disp_uop_i.src_mode;
    dq_new.sew       = valu_disp_uop_i.sew;
    dq_new.vm        = valu_disp_uop_i.vm;
    dq_new.vd        = valu_disp_uop_i.vd;
    dq_new.vs1       = valu_disp_uop_i.vs1;
    dq_new.vs2       = valu_disp_uop_i.vs2;
    dq_new.imm5      = valu_disp_uop_i.imm5;
    dq_new.rs1_data  = valu_disp_uop_i.rs1_data;
    dq_new.cmd_id    = valu_disp_uop_i.cmd_id;
    dq_new.first     = 1'b1;
    dq_new.word      = GWORD_W'(vstart_b >> DOFF_W);
    dq_new.last_word = GWORD_W'((vl_b - VL_W'(1)) >> DOFF_W);
    dq_new.first_off = vstart_b[DOFF_W-1:0];
    dq_new.end_off   = vl_b[DOFF_W-1:0];
  end

  // ---------------------------------------------------------------------------
  // 2. Read requests and byte enables of the head op, one word at a time
  // ---------------------------------------------------------------------------
  typedef struct packed {
    valu_op_e                 op;
    eew_e                     sew;
    logic                     use_scalar;
    logic [63:0]              scalar;    // repeated for every element
    logic                     first;
    logic                     last;
    logic [1:0]               need;      // vs1, vs2: operands that come from the VRF
    logic [DLENB-1:0]         be;
    vrf_dword_t               dst;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
  } ex_info_t;

  logic       rq_active, rq_fire, rq_last;
  logic [1:0] rq_need, rq_sent_q;
  ex_info_t   rq_info;
  logic       ex_valid_q, ex_fire;
  ex_info_t   ex_q;

  assign rq_active          = dq_valid_q[dq_rptr_q] && dq_committed_q[dq_rptr_q] && (!ex_valid_q || ex_fire);
  assign rq_last            = (head.word == head.last_word);
  assign rq_fire            = rq_active && (&(~rq_need | rq_sent_q | vrf_rd_req_ready_i[1:0]));
  assign dq_pop             = dq_valid_q[dq_rptr_q] && (dq_killed_q[dq_rptr_q] || (rq_fire && rq_last));

  always_comb begin
    automatic logic [2:0]                reg_i     = head.word[GWORD_W-1:DWORD_W];
    automatic logic [DWORD_W-1:0]        word_i    = head.word[DWORD_W-1:0];
    automatic logic [GWORD_W+DOFF_W-1:0] elem_base = {head.word, DOFF_W'(0)} >> head.sew; // first element of the word
    automatic logic [DLENB-1:0]          v0_win    = '0;
    automatic logic [DLENB-1:0]          body      = '1;
    automatic logic [63:0]               scalar    = 64'd0;

    rq_need[0] = (head.op != VALU_MV);
    rq_need[1] = (head.src_mode == VALU_SRC_VV) && ((head.op != VALU_REDSUM) || head.first); // vredsum: vs1[0] once

    vrf_rd_req_o[0] = '{vreg: head.vs2 + {2'b00, reg_i}, word: word_i};
    vrf_rd_req_o[1] = '{vreg: head.vs1 + {2'b00, reg_i}, word: word_i}; // vredsum: word 0, as vstart is 0
    vrf_rd_req_o[2] = ex_q.dst;                                         // vmacc, from the execute stage

    // v0 bits of the elements of this word; a byte belongs to element (byte >> sew)
    v0_win = v0_mask_i[{elem_base[GWORD_W+DOFF_W-1:DOFF_W], DOFF_W'(0)} +: DLENB] >> elem_base[DOFF_W-1:0];
    if (head.first)                      body = body & ({DLENB{1'b1}} << head.first_off);
    if (rq_last && (head.end_off != '0)) body = body & ~({DLENB{1'b1}} << head.end_off);

    unique case (head.src_mode)
      VALU_SRC_VX: scalar = head.rs1_data;
      default:     scalar = ((head.op == VALU_SLL) || (head.op == VALU_SRL)) ? {59'd0, head.imm5}
                                                                             : {{59{head.imm5[4]}}, head.imm5};
    endcase

    rq_info            = '0;
    rq_info.op         = head.op;
    rq_info.sew        = head.sew;
    rq_info.use_scalar = (head.src_mode != VALU_SRC_VV);
    rq_info.first      = head.first;
    rq_info.last       = rq_last;
    rq_info.need       = rq_need;
    rq_info.cmd_id     = head.cmd_id;
    rq_info.dst        = (head.op == VALU_REDSUM) ? '{vreg: head.vd, word: '0}
                                                  : '{vreg: head.vd + {2'b00, reg_i}, word: word_i};
    for (int b = 0; b < DLENB; b++) rq_info.be[b] = body[b] && (head.vm || v0_win[b >> head.sew]);
    unique case (head.sew)
      EEW_8:   rq_info.scalar = {8{scalar[7:0]}};
      EEW_16:  rq_info.scalar = {4{scalar[15:0]}};
      EEW_32:  rq_info.scalar = {2{scalar[31:0]}};
      default: rq_info.scalar = scalar;
    endcase
  end

  // ---------------------------------------------------------------------------
  // 3. Execute. vmul and vmacc take one more cycle (mul_*) and share the adder and the result register with the
  //    other ops, which therefore wait for an older multiplication.
  // ---------------------------------------------------------------------------
  typedef struct packed {
    eew_e                     sew;
    logic                     acc;       // vmacc: vd comes from read port 2
    logic                     last;
    logic [DLENB-1:0]         be;
    vrf_dword_t               dst;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
  } mul_info_t;

  logic                  mul_valid_q, mul_fire;
  mul_info_t             mul_q;
  logic [DLEN-1:0]       mul_prod;
  logic                  res_valid_q, res_last_q, res_fire, res_free;
  logic [DLENB-1:0]      res_be_q;
  logic [DLEN-1:0]       res_data_q;
  vrf_dword_t            res_dst_q;
  logic [VLSU_CMD_ID_W-1:0] res_cmd_id_q;
  logic [63:0]           red_acc_q;

  logic                  ex_ops_ok, ex_is_mul, ex_is_red, ex_is_acc, ex_mul_ok, ex_to_mul, ex_to_res;
  logic [DLEN-1:0]       op_a, op_b, ex_sum, ex_data;

  assign ex_is_mul = (ex_q.op == VALU_MUL) || (ex_q.op == VALU_MACC);
  assign ex_is_red = (ex_q.op == VALU_REDSUM);
  assign ex_is_acc = (ex_q.op == VALU_MACC);
  assign ex_ops_ok = ex_valid_q && (&(~ex_q.need | vrf_rd_rsp_valid_i[1:0]));
  assign ex_mul_ok = ex_ops_ok && ex_is_mul && (!mul_valid_q || mul_fire);
  assign ex_to_mul = ex_mul_ok && (!ex_is_acc || vrf_rd_req_ready_i[2]);
  assign ex_to_res = ex_ops_ok && !ex_is_mul && !mul_valid_q && (res_free || (ex_is_red && !ex_q.last));
  assign ex_fire   = ex_to_mul || ex_to_res;
  assign mul_fire  = mul_valid_q && res_free && (!mul_q.acc || vrf_rd_rsp_valid_i[2]);

  assign vrf_rd_req_valid_o[1:0] = {2{rq_active}} & rq_need & ~rq_sent_q;
  assign vrf_rd_req_valid_o[2]   = ex_mul_ok && ex_is_acc;
  assign vrf_rd_rsp_ready_o[1:0] = {2{ex_fire}} & ex_q.need;
  assign vrf_rd_rsp_ready_o[2]   = mul_fire && mul_q.acc;

  assign op_a = vrf_rd_rsp_data_i[0];
  assign op_b = ex_q.use_scalar ? {N_LANE64{ex_q.scalar}} : vrf_rd_rsp_data_i[1];

  for (genvar l = 0; l < N_LANE64; l++) begin : gen_mul
    vpu_mul64 i_mul (
        .clk_i   (clk_i),
        .en_i    (ex_to_mul),
        .sew_i   (ex_q.sew),
        .a_i     (op_a[l*64 +: 64]),
        .b_i     (op_b[l*64 +: 64]),
        .sew_p_i (mul_q.sew),
        .p_o     (mul_prod[l*64 +: 64])
    );
  end

  // One adder per 64 bits: vadd, vsub, vredsum step (64-bit lane 0 only), last step of vmul and vmacc
  always_comb begin
    automatic logic [DLEN-1:0] red_in = '0;
    automatic logic [DLEN-1:0] add_a  = op_a;
    automatic logic [DLEN-1:0] add_b  = (ex_q.op == VALU_SUB) ? ~op_b : op_b;
    automatic logic            cin    = (ex_q.op == VALU_SUB);
    automatic eew_e            sew    = ex_q.sew;
    for (int b = 0; b < DLENB; b++) red_in[b*8 +: 8] = ex_q.be[b] ? op_a[b*8 +: 8] : 8'd0;
    if (mul_valid_q) begin
      add_a = mul_q.acc ? vrf_rd_rsp_data_i[2] : '0;
      add_b = mul_prod;
      cin   = 1'b0;
      sew   = mul_q.sew;
    end else if (ex_is_red) begin
      add_a = DLEN'(ex_q.first ? vrf_rd_rsp_data_i[1][63:0] : red_acc_q);
      add_b = DLEN'(sum_word(red_in, ex_q.sew));
    end
    for (int l = 0; l < N_LANE64; l++) begin
      ex_sum[l*64 +: 64] = add_sew(add_a[l*64 +: 64], add_b[l*64 +: 64], cin, sew);
    end

    ex_data = ex_sum;
    if (!mul_valid_q) begin
      unique case (ex_q.op)
        VALU_AND: ex_data = op_a & op_b;
        VALU_OR:  ex_data = op_a | op_b;
        VALU_MV:  ex_data = op_b;
        VALU_SLL, VALU_SRL: begin
          for (int l = 0; l < N_LANE64; l++) begin
            ex_data[l*64 +: 64] = shift_sew(op_a[l*64 +: 64], op_b[5:0], ex_q.op == VALU_SLL, ex_q.sew);
          end
        end
        default: ;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // 4. Write port, notification, completion
  // ---------------------------------------------------------------------------
  assign vrf_wr_valid_o      = res_valid_q && (|res_be_q);
  assign vrf_wr_o            = res_dst_q;
  assign vrf_wr_be_o         = res_be_q;
  assign vrf_wr_data_o       = res_data_q;
  assign res_fire            = res_valid_q && (vrf_wr_ready_i || !(|res_be_q));
  assign res_free            = !res_valid_q || res_fire;
  assign vrf_wr_note_valid_o = res_fire;
  assign vrf_wr_note_o       = '{cmd_id: res_cmd_id_q, dst: res_dst_q};
  assign valu_done_valid_o   = res_fire && res_last_q;
  assign valu_done_cmd_id_o  = res_cmd_id_q;
  assign valu_busy_o         = (|dq_valid_q) || ex_valid_q || mul_valid_q || res_valid_q;

  // ---------------------------------------------------------------------------
  // Registers
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      dq_valid_q     <= 2'b00;
      dq_committed_q <= 2'b00;
      dq_killed_q    <= 2'b00;
      dq_wptr_q      <= 1'b0;
      dq_rptr_q      <= 1'b0;
      rq_sent_q      <= 2'b00;
      ex_valid_q     <= 1'b0;
      mul_valid_q    <= 1'b0;
      res_valid_q    <= 1'b0;
    end else begin
      // Deferred commit / kill. A killed entry leaves the queue when it gets to the head. Its command ID can be
      // in use again by then, so it takes no further commits.
      for (int i = 0; i < 2; i++) begin
        if (valu_commit_valid_i && dq_valid_q[i] && !dq_committed_q[i] && !dq_killed_q[i] &&
            (dq_q[i].cmd_id == valu_commit_cmd_id_i)) begin
          dq_committed_q[i] <= !valu_commit_kill_i;
          dq_killed_q[i]    <= valu_commit_kill_i;
        end
      end
      if (dq_pop) begin
        dq_valid_q[dq_rptr_q]     <= 1'b0;
        dq_committed_q[dq_rptr_q] <= 1'b0;
        dq_killed_q[dq_rptr_q]    <= 1'b0;
        dq_rptr_q                 <= !dq_rptr_q;
      end
      if (dq_push) begin
        dq_valid_q[dq_wptr_q]     <= 1'b1;
        dq_committed_q[dq_wptr_q] <= valu_disp_commit_i;
        dq_wptr_q                 <= !dq_wptr_q;
      end

      if (rq_fire)        rq_sent_q <= 2'b00;
      else if (rq_active) rq_sent_q <= rq_sent_q | (rq_need & vrf_rd_req_ready_i[1:0]);

      if (rq_fire)       ex_valid_q <= 1'b1;
      else if (ex_fire)  ex_valid_q <= 1'b0;
      if (ex_to_mul)     mul_valid_q <= 1'b1;
      else if (mul_fire) mul_valid_q <= 1'b0;
      if (mul_fire || (ex_to_res && (!ex_is_red || ex_q.last))) res_valid_q <= 1'b1;
      else if (res_fire) res_valid_q <= 1'b0;
    end
  end

  // Reset-free payload
  always_ff @(posedge clk_i) begin
    if (rq_fire) begin
      dq_q[dq_rptr_q].word  <= head.word + GWORD_W'(1);
      dq_q[dq_rptr_q].first <= 1'b0;
      ex_q                  <= rq_info;
    end
    if (dq_push) dq_q[dq_wptr_q] <= dq_new;
    if (ex_to_mul) begin
      mul_q <= '{sew: ex_q.sew, acc: ex_is_acc, last: ex_q.last, be: ex_q.be, dst: ex_q.dst, cmd_id: ex_q.cmd_id};
    end
    if (ex_to_res && ex_is_red) red_acc_q <= ex_sum[63:0];
    if (mul_fire) begin
      res_data_q   <= ex_data;
      res_be_q     <= mul_q.be;
      res_last_q   <= mul_q.last;
      res_dst_q    <= mul_q.dst;
      res_cmd_id_q <= mul_q.cmd_id;
    end else if (ex_to_res && (!ex_is_red || ex_q.last)) begin
      res_data_q   <= ex_data;
      res_be_q     <= ex_is_red ? DLENB'(nbytes_to_mask(eew_to_bytes(ex_q.sew))) : ex_q.be;
      res_last_q   <= ex_q.last;
      res_dst_q    <= ex_q.dst;
      res_cmd_id_q <= ex_q.cmd_id;
    end
  end

`ifndef SYNTHESIS
  initial begin
    if ((DLEN != 64) && (DLEN != 128) && (DLEN != 256)) $fatal(1, "[vpu_valu] DLEN must be 64, 128 or 256");
  end

  a_shift_scalar : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (ex_valid_q && ((ex_q.op == VALU_SLL) || (ex_q.op == VALU_SRL))) |-> ex_q.use_scalar)
  else $error("[vpu_valu] shift with a vector shift amount");
  a_redsum_vstart : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (dq_push && (valu_disp_uop_i.op == VALU_REDSUM)) |-> (valu_disp_uop_i.vstart == '0))
  else $error("[vpu_valu] vredsum with vstart != 0");

  // Handshake rule: a request stays until it is taken
  for (genvar p = 0; p < 3; p++) begin : gen_sva_rd
    a_rd_stable : assert property (@(posedge clk_i) disable iff (!rst_ni)
        (vrf_rd_req_valid_o[p] && !vrf_rd_req_ready_i[p]) |=> (vrf_rd_req_valid_o[p] && $stable(vrf_rd_req_o[p])))
    else $error("[vpu_valu] read request %0d changed before it was taken", p);
  end
  a_wr_stable : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (vrf_wr_valid_o && !vrf_wr_ready_i) |=> (vrf_wr_valid_o && $stable({vrf_wr_o, vrf_wr_be_o, vrf_wr_data_o})))
  else $error("[vpu_valu] write changed before it was taken");
`endif

endmodule
