// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Unit test of vpu_valu against the behavioral VALU (vpu_valu_behav) as the reference model.
//   - Random programs of all ten ops, SEW, LMUL, vl, vstart, masks and overlapping register groups. The reference
//     runs the program first, one op at a time. vpu_valu then gets it with the register locks of vpu_sequencer.
//   - With +stall=1 every VRF port stalls at random and read data comes back after a random delay. The core itself
//     never stalls a port today, so only this test covers the handshakes.
//   - Commits come 0..6 cycles late, some ops are killed, command IDs are reused at once.
//   - Checked: destination group at completion, whole VRF at the end, the write notifications, no write before the
//     commit, nothing left in the pipeline.
// Plusargs: +seed=N +ops=N +stall=0|1. Run by run_valu_test.py.

module tb_vpu_valu
  import vpu_pkg::*;
;
  localparam int unsigned DW_PER_REG = VLEN / DLEN;

  typedef struct {
    valu_uop_t   uop;
    bit          kill;
    int          delay;   // commit / kill this many cycles after dispatch
    logic [31:0] wr_mask, rd_mask;
    logic [63:0] words;   // destination words that must be notified
  } op_t;

  logic clk = 1'b0, rst_n = 1'b0;
  always #5 clk = ~clk;

  int unsigned rs;
  function automatic int unsigned rnd(input int unsigned n);
    rs = rs ^ (rs << 13);
    rs = rs ^ (rs >> 17);
    rs = rs ^ (rs << 5);
    return (rs >> 4) % n;
  endfunction

  op_t                          ops   [];
  logic [7:0][VLEN-1:0]         exp_grp [];
  logic [31:0][VLEN-1:0]        init_vrf, ref_vrf, dut_vrf;
  int                           cover_op [10][4];
  int                           errors = 0;

  task automatic fail(input string msg);
    errors++;
    if (errors <= 10) $display("FAIL [VALU] t=%0t %s", $time, msg);
  endtask

  function automatic logic [31:0] group(input logic [4:0] v, input int n);
    return ((32'd1 << n) - 32'd1) << v;
  endfunction

  function automatic op_t gen_op();
    op_t o;
    int  sew = rnd(4), n = 1 << rnd(4), vlmax = (n * VLENB) >> sew, k = rnd(10), first, last;
    bit  red;
    o.uop        = '0;
    o.uop.op     = valu_op_e'(rnd(10));
    o.uop.sew    = eew_e'(sew);
    o.uop.nregs  = 4'(n);
    red          = (o.uop.op == VALU_REDSUM);
    unique case (o.uop.op)
      VALU_ADD, VALU_MV:  o.uop.src_mode = valu_src_e'(rnd(3));
      VALU_SLL, VALU_SRL: o.uop.src_mode = valu_src_e'(1 + rnd(2));
      VALU_REDSUM:        o.uop.src_mode = VALU_SRC_VV;
      default:            o.uop.src_mode = valu_src_e'(rnd(2));
    endcase
    o.uop.vl     = VL_W'((k < 4) ? 1 + rnd(vlmax) : (k < 7) ? vlmax : 1 + rnd((vlmax < 12) ? vlmax : 12));
    o.uop.vstart = (!red && rnd(4) == 0) ? VL_W'(rnd(int'(o.uop.vl))) : '0;
    o.uop.vm     = (o.uop.op == VALU_MV) || (rnd(3) != 0);
    o.uop.vs2    = 5'(rnd(32 / n) * n);
    o.uop.vs1    = red ? 5'(rnd(32)) : 5'(rnd(32 / n) * n);
    o.uop.vd     = red ? 5'(rnd(32)) : 5'(rnd(32 / n) * n);
    if (!o.uop.vm && !red && (o.uop.vd == 5'd0)) o.uop.vm = 1'b1;
    o.uop.imm5     = 5'(rnd(32));
    o.uop.rs1_data = {rnd(32'h7FFF_FFFF), rnd(32'h7FFF_FFFF)} ^ {64{rnd(2) == 0}};
    o.uop.host_id  = 8'(rnd(256));
    o.kill         = (rnd(10) == 0);
    o.delay        = (rnd(2) == 0) ? 0 : 1 + rnd(6);
    o.wr_mask      = group(o.uop.vd, red ? 1 : n);
    o.rd_mask      = ((o.uop.op != VALU_MV) ? group(o.uop.vs2, n) : '0)
                   | ((o.uop.src_mode == VALU_SRC_VV) ? group(o.uop.vs1, red ? 1 : n) : '0)
                   | ((o.uop.op == VALU_MACC) ? group(o.uop.vd, n) : '0) | (o.uop.vm ? 32'd0 : 32'd1);
    first = (int'(o.uop.vstart) << sew) / DLENB;
    last  = ((int'(o.uop.vl) << sew) - 1) / DLENB;
    o.words = '0;
    for (int w = red ? 0 : first; w <= (red ? 0 : last); w++) o.words[w] = 1'b1;
    return o;
  endfunction

  // ---------------------------------------------------------------------------
  // Reference model on its own VRF
  // ---------------------------------------------------------------------------
  logic                 ref_valid = 1'b0, ref_ready, ref_done, ref_wr_en;
  valu_uop_t            ref_uop;
  logic [4:0]           ref_rd0, ref_rd1, ref_rd2, ref_wr_vreg;
  logic [VLENB-1:0]     ref_wr_be;
  logic [VLEN-1:0]      ref_wr_data;

  vpu_valu_behav i_ref (
      .clk_i (clk), .rst_ni (rst_n),
      .valu_disp_valid_i (ref_valid), .valu_disp_ready_o (ref_ready), .valu_disp_uop_i (ref_uop),
      .valu_disp_commit_i (1'b1), .valu_disp_kill_i (1'b0),
      .valu_commit_valid_i (1'b0), .valu_commit_cmd_id_i ('0), .valu_commit_kill_i (1'b0),
      .valu_done_valid_o (ref_done), .valu_done_cmd_id_o (), .valu_busy_o (),
      .vrf_rd0_vreg_o (ref_rd0), .vrf_rd0_data_i (ref_vrf[ref_rd0]),
      .vrf_rd1_vreg_o (ref_rd1), .vrf_rd1_data_i (ref_vrf[ref_rd1]),
      .vrf_rd2_vreg_o (ref_rd2), .vrf_rd2_data_i (ref_vrf[ref_rd2]),
      .v0_mask_i (ref_vrf[0]),
      .vrf_wr_en_o (ref_wr_en), .vrf_wr_vreg_o (ref_wr_vreg), .vrf_wr_be_o (ref_wr_be), .vrf_wr_data_o (ref_wr_data)
  );
  always @(posedge clk) if (rst_n && ref_wr_en) begin
    for (int b = 0; b < VLENB; b++) if (ref_wr_be[b]) ref_vrf[ref_wr_vreg][b*8 +: 8] <= ref_wr_data[b*8 +: 8];
  end

  // ---------------------------------------------------------------------------
  // Design under test
  // ---------------------------------------------------------------------------
  logic                     d_valid = 1'b0, d_ready, d_commit, d_kill, c_valid = 1'b0, c_kill, done, busy;
  valu_uop_t                d_uop;
  logic [VLSU_CMD_ID_W-1:0] c_id, done_id;
  logic [2:0]               rq_valid, rq_ready = '0, rs_valid = '0, rs_ready;
  vrf_dword_t [2:0]         rq;
  logic [2:0][DLEN-1:0]     rs_data;
  logic                     w_valid, w_ready = 1'b0, n_valid;
  vrf_dword_t               w_dst;
  logic [DLENB-1:0]         w_be;
  logic [DLEN-1:0]          w_data;
  vrf_wr_note_t             note;

  vpu_valu i_dut (
      .clk_i (clk), .rst_ni (rst_n),
      .valu_disp_valid_i (d_valid), .valu_disp_ready_o (d_ready), .valu_disp_uop_i (d_uop),
      .valu_disp_commit_i (d_commit), .valu_disp_kill_i (d_kill),
      .valu_commit_valid_i (c_valid), .valu_commit_cmd_id_i (c_id), .valu_commit_kill_i (c_kill),
      .valu_done_valid_o (done), .valu_done_cmd_id_o (done_id), .valu_busy_o (busy),
      .vrf_rd_req_valid_o (rq_valid), .vrf_rd_req_ready_i (rq_ready), .vrf_rd_req_o (rq),
      .vrf_rd_rsp_valid_i (rs_valid), .vrf_rd_rsp_ready_o (rs_ready), .vrf_rd_rsp_data_i (rs_data),
      .v0_mask_i (dut_vrf[0]),
      .vrf_wr_valid_o (w_valid), .vrf_wr_ready_i (w_ready), .vrf_wr_o (w_dst), .vrf_wr_be_o (w_be), .vrf_wr_data_o (w_data),
      .vrf_wr_note_valid_o (n_valid), .vrf_wr_note_o (note)
  );

  // VRF read ports: data is read when the request is taken and waits in a small FIFO
  bit stall;
  for (genvar p = 0; p < 3; p++) begin : gen_rd
    logic [3:0][DLEN-1:0] fifo;  // [0] is the oldest
    int                   n = 0;
    always @(posedge clk) if (rst_n) begin
      automatic logic [3:0][DLEN-1:0] f = fifo;
      automatic int                   k = n;
      automatic bit                   v = rs_valid[p];
      if (rs_ready[p] && !rs_valid[p]) fail($sformatf("port %0d: response taken that is not there", p));
      if (rs_valid[p] && rs_ready[p]) begin
        f = f >> DLEN;
        k--;
        v = 1'b0;
      end
      if (rq_valid[p] && rq_ready[p]) begin
        f[k] = dut_vrf[rq[p].vreg][int'(rq[p].word) * DLEN +: DLEN];
        k++;
      end
      if (!v && (k != 0) && (!stall || (rnd(3) != 0))) v = 1'b1;
      rs_valid[p] <= v;
      rs_data[p]  <= v ? f[0] : {(DLEN / 32) {32'hDEAD_BEEF}};
      rq_ready[p] <= (k < 2) && (!stall || (rnd(2) != 0));
      fifo        <= f;
      n           <= k;
    end
  end

  // VRF write port
  always @(posedge clk) if (rst_n) begin
    w_ready <= !stall || (rnd(3) != 0);
    if (w_valid && w_ready) begin
      for (int b = 0; b < DLENB; b++) begin
        if (w_be[b]) dut_vrf[w_dst.vreg][(int'(w_dst.word) * DLENB + b) * 8 +: 8] <= w_data[b*8 +: 8];
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Dispatch with register locks, commit channel, checks
  // ---------------------------------------------------------------------------
  typedef struct {
    bit          valid, committed;
    int          idx, due;
    logic [63:0] seen;
  } sb_t;
  sb_t sb [8];
  int  next_op, n_done, n_kill, cyc, idle_cyc, chk_idx;
  bit  run = 1'b0;

  always @(posedge clk) if (rst_n && run) begin
    automatic logic [31:0] bw = '0, br = '0;
    automatic int          free = -1, sel = -1;
    cyc++;
    idle_cyc++;

    // Destination of the op that completed in the last cycle
    if (chk_idx >= 0) begin
      for (int r = 0; r < $countones(ops[chk_idx].wr_mask); r++) begin
        automatic logic [4:0] v = ops[chk_idx].uop.vd + 5'(r);
        if (dut_vrf[v] !== exp_grp[chk_idx][r]) begin
          fail($sformatf("op %0d (%s sew=%0d nregs=%0d vl=%0d vstart=%0d vm=%0d src=%0d): v%0d = %h, expected %h", chk_idx, ops[chk_idx].uop.op.name(),
               ops[chk_idx].uop.sew, ops[chk_idx].uop.nregs, ops[chk_idx].uop.vl, ops[chk_idx].uop.vstart, ops[chk_idx].uop.vm, ops[chk_idx].uop.src_mode,
               v, dut_vrf[v], exp_grp[chk_idx][r]));
        end
      end
    end
    chk_idx = -1;

    // Writes and notifications
    if (w_valid && w_ready && !(n_valid && (note.dst == w_dst))) fail("write without its notification");
    if (n_valid) begin
      automatic int i = int'(note.cmd_id);
      if ((i > 7) || !sb[i].valid || !sb[i].committed) fail("notification or write of an op that is not committed");
      else begin
        automatic int w = (int'(note.dst.vreg) - int'(ops[sb[i].idx].uop.vd)) * DW_PER_REG + int'(note.dst.word);
        if ((w < 0) || (w > 63) || !ops[sb[i].idx].words[w] || sb[i].seen[w]) fail($sformatf("op %0d: word %0d notified wrongly", sb[i].idx, w));
        else sb[i].seen[w] = 1'b1;
      end
    end
    if (done) begin
      automatic int i = int'(done_id);
      if (!sb[i].valid || !sb[i].committed) fail("completion of an op that is not committed");
      else begin
        if (sb[i].seen != ops[sb[i].idx].words) fail($sformatf("op %0d: notified words %h, expected %h", sb[i].idx, sb[i].seen, ops[sb[i].idx].words));
        chk_idx     = sb[i].idx;
        sb[i].valid = 1'b0;
        n_done++;
        idle_cyc    = 0;
      end
    end

    // Commit channel: one per cycle (the values driven in the last cycle have just been sampled)
    if (c_valid) begin
      if (c_kill) begin sb[c_id[2:0]].valid = 1'b0; n_kill++; idle_cyc = 0; end
      else        sb[c_id[2:0]].committed = 1'b1;
    end
    // Dispatch handshake
    if (d_valid && d_ready) begin
      automatic op_t o = ops[next_op];
      if (d_kill) n_kill++;
      else        sb[d_uop.cmd_id[2:0]] = '{valid: 1'b1, committed: d_commit, idx: next_op, due: cyc + o.delay, seen: '0};
      next_op++;
      idle_cyc = 0;
    end
    c_valid <= 1'b0;
    for (int i = 0; i < 8; i++) begin
      if (sb[i].valid && !sb[i].committed && (sb[i].due <= cyc + 1) && ((sel < 0) || (sb[i].idx < sb[sel].idx))) sel = i;
    end
    if (sel >= 0) begin
      c_valid <= 1'b1;
      c_id    <= VLSU_CMD_ID_W'(sel);
      c_kill  <= ops[sb[sel].idx].kill;
    end

    for (int i = 0; i < 8; i++) begin
      if (sb[i].valid) begin bw |= ops[sb[i].idx].wr_mask; br |= ops[sb[i].idx].rd_mask; end
      else if (free < 0) free = i;
    end
    d_valid <= 1'b0;
    if ((next_op < ops.size()) && (free >= 0) && ((ops[next_op].rd_mask & bw) == 0) && ((ops[next_op].wr_mask & (bw | br)) == 0)) begin
      d_valid      <= 1'b1;
      d_uop        <= ops[next_op].uop;
      d_uop.cmd_id <= VLSU_CMD_ID_W'(free);
      d_commit     <= (ops[next_op].delay == 0) && !ops[next_op].kill;
      d_kill       <= (ops[next_op].delay == 0) && ops[next_op].kill;
    end
  end

  initial begin
    automatic int seed = 1, n_ops = 3000, st = 1, cov_min = 1 << 30;
    void'($value$plusargs("seed=%d", seed));
    void'($value$plusargs("ops=%d", n_ops));
    void'($value$plusargs("stall=%d", st));
    stall = (st != 0);
    rs    = 32'h9E37_79B9 ^ (seed * 32'd2654435);
    for (int v = 0; v < 32; v++) for (int i = 0; i < VLEN / 16; i++) init_vrf[v][i*16 +: 16] = 16'(rnd(65536));
    ref_vrf = init_vrf;
    dut_vrf = init_vrf;
    ops     = new[n_ops];
    exp_grp = new[n_ops];
    for (int i = 0; i < n_ops; i++) ops[i] = gen_op();
    repeat (4) @(negedge clk);
    rst_n = 1'b1;

    for (int i = 0; i < n_ops; i++) if (!ops[i].kill) begin
      // Driven and sampled at the falling edge, away from the clock edge of the models
      @(negedge clk);
      if (!ref_ready) $fatal(1, "reference model not idle");
      ref_valid = 1'b1;
      ref_uop   = ops[i].uop;
      @(negedge clk);
      ref_valid = 1'b0;
      while (!ref_done) @(negedge clk);
      @(negedge clk);
      for (int r = 0; r < $countones(ops[i].wr_mask); r++) exp_grp[i][r] = ref_vrf[ops[i].uop.vd + 5'(r)];
      cover_op[int'(ops[i].uop.op)][int'(ops[i].uop.sew)]++;
    end

    chk_idx = -1;
    run     = 1'b1;
    while ((n_done + n_kill < n_ops) && (idle_cyc < 2000)) @(negedge clk);
    repeat (20) @(negedge clk);
    if (n_done + n_kill != n_ops) fail($sformatf("only %0d of %0d ops finished", n_done + n_kill, n_ops));
    if (busy)                     fail("still busy at the end");
    if (dut_vrf !== ref_vrf)      fail("final VRF differs from the reference");
    foreach (cover_op[o, s]) if (cover_op[o][s] < cov_min) cov_min = cover_op[o][s];
    if (cov_min == 0)             fail("an op and SEW pair was never tested");
    $display("[VALU_TEST] DLEN=%0d seed=%0d stall=%0d ops=%0d killed=%0d cycles=%0d min_ops_per_op_and_sew=%0d result=%s errors=%0d",
             DLEN, seed, st, n_done, n_kill, cyc, cov_min, (errors == 0) ? "PASS" : "FAIL", errors);
    $finish;
  end

endmodule
