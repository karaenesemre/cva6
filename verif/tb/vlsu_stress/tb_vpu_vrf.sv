// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Unit test of vpu_vrf: random traffic on all write and read ports against a plain array.
//   - Requests stay up until they are taken, as the writers and readers of the design do it. As with the register
//     locks of vpu_sequencer, a word is never written and read, or written by two writers, at the same time.
//   - +dense=1 uses few words, so nearly every cycle has writers and readers in the same bank.
//   - Checked: read data, data of the response registers under back-pressure, the whole VRF and the v0 mask after
//     every cycle, the waiting time of a VALU write (the assertions of vpu_vrf run as well), and that every kind of
//     conflict has really happened.
// Plusargs: +seed=N +cycles=N +dense=0|1. Run by run_valu_test.py.

module tb_vpu_vrf
  import vpu_pkg::*;
;
  logic clk = 1'b0, rst_n = 1'b0;
  always #5 clk = ~clk;

  int unsigned rs;
  function automatic int unsigned rnd(input int unsigned n);
    rs = rs ^ (rs << 13);
    rs = rs ^ (rs >> 17);
    rs = rs ^ (rs << 5);
    return (rs >> 4) % n;
  endfunction
  function automatic logic [63:0] rnd64();
    return {32'(rnd(32'h0FFF_FFFF)) << 4 | 32'(rnd(16)), 32'(rnd(32'h0FFF_FFFF)) << 4 | 32'(rnd(16))};
  endfunction

  logic      [1:0]       vlsu_wr_valid = '0;
  logic                  vlsu_wr_ready;
  vrf_word_t [1:0]       vlsu_wr;
  logic      [1:0][7:0]  vlsu_wr_be;
  logic      [1:0][63:0] vlsu_wr_data;
  logic                  valu_wr_valid = '0, valu_wr_ready;
  vrf_word_t             valu_wr;
  logic [7:0]            valu_wr_be;
  logic [63:0]           valu_wr_data;
  logic                  seq_wr_valid = '0, seq_wr_hi;
  logic [4:0]            seq_wr_vreg;
  logic [7:0]            seq_wr_be;
  logic [63:0]           seq_wr_data;
  logic      [2:0]       valu_rd_valid = '0, valu_rd_ready, valu_rsp_valid, valu_rsp_ready = '0;
  vrf_word_t [2:0]       valu_rd;
  logic      [2:0][63:0] valu_rsp_data;
  logic      [2:0]       vlsu_rd_valid = '0, vlsu_rd_ready;
  vrf_word_t [2:0]       vlsu_rd;
  logic      [2:0][63:0] vlsu_rd_data;
  logic                  seq_rd_valid = '0;
  vrf_word_t             seq_rd;
  logic [63:0]           seq_rd_data;
  logic [VLEN-1:0]       v0_mask;

  vpu_vrf i_dut (
      .clk_i (clk), .rst_ni (rst_n),
      .vlsu_wr_valid_i (vlsu_wr_valid), .vlsu_wr_ready_o (vlsu_wr_ready), .vlsu_wr_i (vlsu_wr),
      .vlsu_wr_be_i (vlsu_wr_be), .vlsu_wr_data_i (vlsu_wr_data),
      .valu_wr_valid_i (valu_wr_valid), .valu_wr_ready_o (valu_wr_ready), .valu_wr_i (valu_wr),
      .valu_wr_be_i (valu_wr_be), .valu_wr_data_i (valu_wr_data),
      .seq_wr_valid_i (seq_wr_valid), .seq_wr_hi_i (seq_wr_hi), .seq_wr_vreg_i (seq_wr_vreg),
      .seq_wr_be_i (seq_wr_be), .seq_wr_data_i (seq_wr_data),
      .valu_rd_req_valid_i (valu_rd_valid), .valu_rd_req_ready_o (valu_rd_ready), .valu_rd_req_i (valu_rd),
      .valu_rd_rsp_valid_o (valu_rsp_valid), .valu_rd_rsp_ready_i (valu_rsp_ready), .valu_rd_rsp_data_o (valu_rsp_data),
      .vlsu_rd_valid_i (vlsu_rd_valid), .vlsu_rd_ready_o (vlsu_rd_ready), .vlsu_rd_i (vlsu_rd), .vlsu_rd_data_o (vlsu_rd_data),
      .seq_rd_valid_i (seq_rd_valid), .seq_rd_i (seq_rd), .seq_rd_data_o (seq_rd_data),
      .v0_mask_o (v0_mask)
  );

  logic [255:0][63:0] ref_q = '0;  // index {vreg, word}
  int                 n_wr [256], n_rd [256]; // open writes and reads of a word
  logic [2:0]         exp_valid = '0;
  logic [2:0][63:0]   exp_data;
  int                 errors = 0, valu_wait = 0;
  int                 c_valu_lost = 0, c_vlsu_lost = 0, c_vlsu_half = 0, c_seq = 0, c_rd_lost [6] = '{default: 0}, c_reads = 0, c_fwd = 0;

  task automatic fail(input string msg);
    errors++;
    if (errors <= 10) $display("FAIL [VRF] t=%0t %s", $time, msg);
  endtask

  bit dense;
  // A random word that nobody else writes, and nobody reads if it is for a write
  function automatic bit pick(input bit wr, output vrf_word_t w);
    for (int t = 0; t < 8; t++) begin
      w = vrf_word_t'(dense ? 8'(rnd(48)) : 8'(rnd(256)));
      if ((n_wr[w] == 0) && !(wr && (n_rd[w] != 0))) return 1'b1;
    end
    return 1'b0;
  endfunction
  function automatic logic [63:0] merged(input logic [63:0] old, input logic [63:0] data, input logic [7:0] be);
    for (int b = 0; b < 8; b++) merged[b*8 +: 8] = be[b] ? data[b*8 +: 8] : old[b*8 +: 8];
  endfunction
  // fwd: this port also sees what the sequencer writes in the same cycle
  task automatic chk(input string port, input vrf_word_t w, input logic [63:0] got, input bit fwd = 1'b0);
    logic [63:0] exp;
    exp = ref_q[w];
    if (fwd && seq_wr_valid && (seq_wr_vreg == w.vreg) && (seq_wr_hi ? w.word[2] : (w.word == 3'd0))) begin
      exp = merged(exp, seq_wr_data, seq_wr_hi ? 8'hFF : seq_wr_be);
      c_fwd++;
    end
    c_reads++;
    if (got !== exp) fail($sformatf("%s v%0d word %0d: %h, expected %h", port, w.vreg, w.word, got, exp));
  endtask

  initial begin
    int        cycles, load;
    vrf_word_t w;
    bit        hi_ok;
    if (!$value$plusargs("seed=%d", rs)) rs = 1;
    if (!$value$plusargs("cycles=%d", cycles)) cycles = 60000;
    dense = $test$plusargs("dense=1");
    rs    = rs * 32'h9E37_79B9 + 32'd1;
    foreach (n_wr[i]) begin n_wr[i] = 0; n_rd[i] = 0; end
    repeat (3) @(negedge clk);
    rst_n = 1'b1;

    for (int cyc = 0; cyc < cycles; cyc++) begin
      @(negedge clk);
      load = ((cyc / 64) % 3) == 0 ? 90 : ((cyc / 64) % 3) == 1 ? 50 : 15; // percent, changes every 64 cycles
      // ---- new requests
      if (vlsu_wr_valid == 2'b00) begin
        for (int p = 0; p < 2; p++) begin
          if ((rnd(100) < load) && pick(1'b1, w) && !((p == 1) && vlsu_wr_valid[0] && (vrf_bank(w) == vrf_bank(vlsu_wr[0])))) begin
            vlsu_wr_valid[p] = 1'b1;
            vlsu_wr[p]       = w;
            vlsu_wr_be[p]    = 8'(rnd(256));
            vlsu_wr_data[p]  = rnd64();
            n_wr[w]++;
          end
        end
      end
      if (!valu_wr_valid && (rnd(100) < load) && pick(1'b1, w)) begin
        valu_wr_valid = 1'b1;
        valu_wr       = w;
        valu_wr_be    = 8'(rnd(256));
        valu_wr_data  = rnd64();
        n_wr[w]++;
      end
      seq_wr_valid = 1'b0;
      if ((rnd(100) < 12) && pick(1'b1, w)) begin
        seq_wr_hi = (rnd(2) == 0);
        hi_ok     = 1'b1;
        for (int i = 4; i < 8; i++) if ((n_wr[{w.vreg, 3'(i)}] != 0) || (n_rd[{w.vreg, 3'(i)}] != 0)) hi_ok = 1'b0;
        if (!seq_wr_hi) hi_ok = (n_wr[{w.vreg, 3'd0}] == 0) && (n_rd[{w.vreg, 3'd0}] == 0);
        if (hi_ok) begin
          seq_wr_valid = 1'b1;
          seq_wr_vreg  = w.vreg;
          seq_wr_be    = 8'(rnd(256));
          seq_wr_data  = rnd64(); // zero for hi in the design, but then forwarding would be hard to see
          for (int i = 0; i < 8; i++) if (seq_wr_hi ? (i >= 4) : (i == 0)) n_wr[{w.vreg, 3'(i)}]++;
        end
      end
      // The first word of a VLSU access may be the one that the sequencer writes in this cycle
      for (int p = 0; p < 2; p++) begin
        if (seq_wr_valid && !vlsu_rd_valid[p] && (rnd(100) < 50)) begin
          w = '{vreg: seq_wr_vreg, word: seq_wr_hi ? 3'(4 + rnd(4)) : 3'd0};
          vlsu_rd_valid[p] = 1'b1; vlsu_rd[p] = w; n_rd[w]++;
        end
      end
      for (int p = 0; p < 3; p++) begin
        if (!valu_rd_valid[p] && (rnd(100) < load) && pick(1'b0, w)) begin
          valu_rd_valid[p] = 1'b1; valu_rd[p] = w; n_rd[w]++;
        end
        if (!vlsu_rd_valid[p] && (rnd(100) < load) && pick(1'b0, w)) begin
          vlsu_rd_valid[p] = 1'b1; vlsu_rd[p] = w; n_rd[w]++;
        end
        valu_rsp_ready[p] = (rnd(100) < 70);
      end
      if (!seq_rd_valid && (rnd(100) < load) && pick(1'b0, w)) begin
        seq_rd_valid = 1'b1; seq_rd = w; n_rd[w]++;
      end

      // ---- what is taken at the next clock edge
      #2;
      if (v0_mask !== ref_q[7:0]) fail("v0 mask");
      if (i_dut.vrf_q !== ref_q) fail("VRF contents");
      if (valu_wr_valid && !valu_wr_ready) begin
        c_valu_lost++;
        valu_wait++;
        if (valu_wait > 12) fail("VALU write waits too long");
      end else valu_wait = 0;
      if ((|vlsu_wr_valid) && !vlsu_wr_ready) begin
        c_vlsu_lost++;
        if ((&vlsu_wr_valid) && (i_dut.wr_vlsu_lost != '0) && ($countones(i_dut.wr_vlsu_lost) == 1)) c_vlsu_half++;
      end
      if (seq_wr_valid && ((|vlsu_wr_valid) || valu_wr_valid)) c_seq++;

      for (int p = 0; p < 3; p++) begin
        if (valu_rsp_valid[p] !== exp_valid[p]) fail($sformatf("VALU response valid, port %0d", p));
        else if (valu_rsp_valid[p] && (valu_rsp_data[p] !== exp_data[p])) fail($sformatf("VALU response data, port %0d", p));
        if (valu_rsp_ready[p]) exp_valid[p] = 1'b0;
        if (valu_rd_valid[p] && !valu_rd_ready[p]) c_rd_lost[p]++;
        if (vlsu_rd_valid[p] && !vlsu_rd_ready[p]) c_rd_lost[3+p]++;
      end

      // Reads first: they see the contents before the edge
      for (int p = 0; p < 3; p++) begin
        if (valu_rd_valid[p] && valu_rd_ready[p]) begin
          if (exp_valid[p]) fail("VALU response register overwritten");
          exp_valid[p] = 1'b1;
          exp_data[p]  = ref_q[valu_rd[p]];
          c_reads++;
        end
        if (vlsu_rd_valid[p] && vlsu_rd_ready[p]) chk($sformatf("VLSU port %0d", p), vlsu_rd[p], vlsu_rd_data[p], p < 2);
      end
      if (seq_rd_valid) chk("sequencer", seq_rd, seq_rd_data);
      if (valu_wr_valid && valu_wr_ready) ref_q[valu_wr] = merged(ref_q[valu_wr], valu_wr_data, valu_wr_be);
      for (int p = 0; p < 2; p++) begin
        // One of two words may be in the RAM one cycle before the pair is taken. With ready both have to be.
        if (vlsu_wr_valid[p] && (vlsu_wr_ready || !(|(i_dut.wr_vlsu_lost[vrf_bank(vlsu_wr[p])])))) begin
          ref_q[vlsu_wr[p]] = merged(ref_q[vlsu_wr[p]], vlsu_wr_data[p], vlsu_wr_be[p]);
        end
      end
      if (seq_wr_valid) begin
        for (int i = 0; i < 8; i++) begin
          if (seq_wr_hi && (i >= 4)) ref_q[{seq_wr_vreg, 3'(i)}] = seq_wr_data;
          if (!seq_wr_hi && (i == 0)) ref_q[{seq_wr_vreg, 3'd0}] = merged(ref_q[{seq_wr_vreg, 3'd0}], seq_wr_data, seq_wr_be);
        end
      end

      // ---- after the edge the taken requests go away
      begin
        logic [2:0] f_valu, f_vlsu;
        logic       f_seq, f_vw, f_aw, f_sw;
        f_valu = valu_rd_valid & valu_rd_ready;
        f_vlsu = vlsu_rd_valid & vlsu_rd_ready;
        f_seq  = seq_rd_valid;
        f_vw   = (|vlsu_wr_valid) && vlsu_wr_ready;
        f_aw   = valu_wr_valid && valu_wr_ready;
        f_sw   = seq_wr_valid;
        @(posedge clk);
        #1;
        for (int p = 0; p < 3; p++) begin
          if (f_valu[p]) begin valu_rd_valid[p] = 1'b0; n_rd[valu_rd[p]]--; end
          if (f_vlsu[p]) begin vlsu_rd_valid[p] = 1'b0; n_rd[vlsu_rd[p]]--; end
        end
        if (f_seq) begin seq_rd_valid = 1'b0; n_rd[seq_rd]--; end
        if (f_vw) begin
          for (int p = 0; p < 2; p++) if (vlsu_wr_valid[p]) n_wr[vlsu_wr[p]]--;
          vlsu_wr_valid = 2'b00;
        end
        if (f_aw) begin valu_wr_valid = 1'b0; n_wr[valu_wr]--; end
        if (f_sw) begin
          for (int i = 0; i < 8; i++) if (seq_wr_hi ? (i >= 4) : (i == 0)) n_wr[{seq_wr_vreg, 3'(i)}]--;
          seq_wr_valid = 1'b0;
        end
      end
    end

    if ((c_valu_lost == 0) || (c_vlsu_lost == 0) || (c_vlsu_half == 0) || (c_seq == 0)) fail("a kind of write conflict has not happened");
    if (c_fwd == 0) fail("no read of a word that the sequencer writes");
    // VALU ports 0 and 2 have the highest priority of their copy, so they only wait for their own response register
    foreach (c_rd_lost[i]) if (c_rd_lost[i] == 0) fail($sformatf("read port %0d has never waited", i));
    $display("[VRF_TEST] seed=%0d dense=%0d reads=%0d valu_wr_waits=%0d vlsu_wr_waits=%0d one_of_two=%0d forwarded=%0d rd_waits=%0d/%0d/%0d/%0d/%0d/%0d result=%s errors=%0d",
             rs, dense, c_reads, c_valu_lost, c_vlsu_lost, c_vlsu_half, c_fwd, c_rd_lost[0], c_rd_lost[1], c_rd_lost[2], c_rd_lost[3],
             c_rd_lost[4], c_rd_lost[5], errors == 0 ? "PASS" : "FAIL", errors);
    if (errors != 0) $fatal(1, "VRF unit test failed");
    $finish;
  end
endmodule
