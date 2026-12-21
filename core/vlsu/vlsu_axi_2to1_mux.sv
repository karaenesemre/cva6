// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Lightweight 2-to-1 AXI4 Master Arbiter for Private RO-vL1D
//              Integration (MEM_BACKEND=1) in ariane.sv.
//              Arbitrates CVA6 (I$ + HPDCache D$) on port 0 and vlsu_vl1d_axi_adapter
//              on port 1 onto a single upstream AXI4 port without widening AXI IDs:
//                - CVA6 I$ uses IDs 6'b000_000 (0) & 6'b011_111 (31)
//                - CVA6 D$ uses IDs 6'b1xx_xxx (32..63)
//                - vL1D    uses IDs {VL1D_ID_PREFIX[2:0], vl1d_id[2:0]} = 6'b010_xxx (16..23)

module vlsu_axi_2to1_mux #(
    parameter type        axi_req_t      = logic,
    parameter type        axi_resp_t     = logic,
    parameter logic [2:0] VL1D_ID_PREFIX = 3'b010
) (
    input  logic      clk_i,
    input  logic      rst_ni,

    // Port 0: CVA6 (I$ + HPDCache D$)
    input  axi_req_t  cva6_req_i,
    output axi_resp_t cva6_resp_o,

    // Port 1: Private RO-vL1D AXI4 Master (IDs 0..7 prefixed with VL1D_ID_PREFIX)
    input  axi_req_t  vl1d_req_i,
    output axi_resp_t vl1d_resp_o,

    // Upstream merged AXI4 Master port
    output axi_req_t  mst_req_o,
    input  axi_resp_t mst_resp_i
);

  // ---------------------------------------------------------------------------
  // 1. AR Channel: Fair Round-Robin with Grant-Lock Until Handshake
  // ---------------------------------------------------------------------------
  logic ar_lock_q;
  logic ar_sel_q;   // 0 = cva6, 1 = vl1d
  logic ar_rr_q;    // preferred next port

  logic ar_sel;
  logic ar_valid_any;

  always_comb begin
    ar_valid_any = cva6_req_i.ar_valid || vl1d_req_i.ar_valid;
    if (ar_lock_q) begin
      ar_sel = ar_sel_q;
    end else if (cva6_req_i.ar_valid && vl1d_req_i.ar_valid) begin
      ar_sel = ar_rr_q;
    end else if (vl1d_req_i.ar_valid) begin
      ar_sel = 1'b1;
    end else begin
      ar_sel = 1'b0;
    end
  end

  // ---------------------------------------------------------------------------
  // 2. AW & W Channels: Grant-Locked AW + In-Order W-Owner FIFO
  // ---------------------------------------------------------------------------
  localparam int unsigned W_FIFO_DEPTH = 16;
  localparam int unsigned W_FIFO_PTR_W = $clog2(W_FIFO_DEPTH);

  logic [W_FIFO_DEPTH-1:0] w_owner_fifo_q;
  logic [W_FIFO_PTR_W-1:0] w_wptr_q;
  logic [W_FIFO_PTR_W-1:0] w_rptr_q;
  logic [W_FIFO_PTR_W:0]   w_cnt_q;

  logic w_fifo_empty, w_fifo_full;
  assign w_fifo_empty = (w_cnt_q == '0);
  assign w_fifo_full  = (w_cnt_q == (W_FIFO_PTR_W+1)'(W_FIFO_DEPTH));

  logic aw_lock_q;
  logic aw_sel_q;   // 0 = cva6, 1 = vl1d
  logic aw_rr_q;

  logic aw_sel;
  logic aw_valid_any;

  always_comb begin
    aw_valid_any = !w_fifo_full && (cva6_req_i.aw_valid || vl1d_req_i.aw_valid);
    if (aw_lock_q) begin
      aw_sel = aw_sel_q;
    end else if (cva6_req_i.aw_valid && vl1d_req_i.aw_valid) begin
      aw_sel = aw_rr_q;
    end else if (vl1d_req_i.aw_valid) begin
      aw_sel = 1'b1;
    end else begin
      aw_sel = 1'b0;
    end
  end

  logic aw_hs;
  assign aw_hs = mst_req_o.aw_valid && mst_resp_i.aw_ready;

  // W channel routing: FIFO head if non-empty, else same-cycle AW winner fall-through
  logic w_has_owner;
  logic w_owner;
  assign w_has_owner = !w_fifo_empty || aw_hs;
  assign w_owner     = !w_fifo_empty ? w_owner_fifo_q[w_rptr_q] : aw_sel;

  logic w_hs, w_last_hs;
  assign w_hs      = mst_req_o.w_valid && mst_resp_i.w_ready;
  assign w_last_hs = w_hs && mst_req_o.w.last;

  // ---------------------------------------------------------------------------
  // 3. R & B Channels: 0-Cycle Combinational ID-Prefix Demux
  // ---------------------------------------------------------------------------
  logic r_to_vl1d;
  logic b_to_vl1d;
  assign r_to_vl1d = (mst_resp_i.r.id[5:3] == VL1D_ID_PREFIX);
  assign b_to_vl1d = (mst_resp_i.b.id[5:3] == VL1D_ID_PREFIX);

  // ---------------------------------------------------------------------------
  // 4. Upstream & Downstream AXI4 Signal Muxing
  // ---------------------------------------------------------------------------
  always_comb begin
    mst_req_o   = '0;
    cva6_resp_o = '0;
    vl1d_resp_o = '0;

    // AR
    if (ar_sel) begin
      mst_req_o.ar_valid = vl1d_req_i.ar_valid;
      mst_req_o.ar       = vl1d_req_i.ar;
      mst_req_o.ar.id    = {VL1D_ID_PREFIX, vl1d_req_i.ar.id[2:0]};
      vl1d_resp_o.ar_ready = mst_resp_i.ar_ready;
    end else begin
      mst_req_o.ar_valid = cva6_req_i.ar_valid;
      mst_req_o.ar       = cva6_req_i.ar;
      cva6_resp_o.ar_ready = mst_resp_i.ar_ready;
    end

    // AW
    if (!w_fifo_full) begin
      if (aw_sel) begin
        mst_req_o.aw_valid = vl1d_req_i.aw_valid;
        mst_req_o.aw       = vl1d_req_i.aw;
        mst_req_o.aw.id    = {VL1D_ID_PREFIX, vl1d_req_i.aw.id[2:0]};
        vl1d_resp_o.aw_ready = mst_resp_i.aw_ready;
      end else begin
        mst_req_o.aw_valid = cva6_req_i.aw_valid;
        mst_req_o.aw       = cva6_req_i.aw;
        cva6_resp_o.aw_ready = mst_resp_i.aw_ready;
      end
    end

    // W
    if (w_has_owner) begin
      if (w_owner) begin
        mst_req_o.w_valid   = vl1d_req_i.w_valid;
        mst_req_o.w         = vl1d_req_i.w;
        vl1d_resp_o.w_ready = mst_resp_i.w_ready;
      end else begin
        mst_req_o.w_valid   = cva6_req_i.w_valid;
        mst_req_o.w         = cva6_req_i.w;
        cva6_resp_o.w_ready = mst_resp_i.w_ready;
      end
    end

    // R
    cva6_resp_o.r       = mst_resp_i.r;
    vl1d_resp_o.r       = mst_resp_i.r;
    vl1d_resp_o.r.id    = {3'b000, mst_resp_i.r.id[2:0]};
    cva6_resp_o.r_valid = mst_resp_i.r_valid && !r_to_vl1d;
    vl1d_resp_o.r_valid = mst_resp_i.r_valid &&  r_to_vl1d;
    mst_req_o.r_ready   = r_to_vl1d ? vl1d_req_i.r_ready : cva6_req_i.r_ready;

    // B
    cva6_resp_o.b       = mst_resp_i.b;
    vl1d_resp_o.b       = mst_resp_i.b;
    vl1d_resp_o.b.id    = {3'b000, mst_resp_i.b.id[2:0]};
    cva6_resp_o.b_valid = mst_resp_i.b_valid && !b_to_vl1d;
    vl1d_resp_o.b_valid = mst_resp_i.b_valid &&  b_to_vl1d;
    mst_req_o.b_ready   = b_to_vl1d ? vl1d_req_i.b_ready : cva6_req_i.b_ready;
  end

  // ---------------------------------------------------------------------------
  // 5. Sequential Arbiter Lock & W-Owner FIFO State
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      ar_lock_q      <= 1'b0;
      ar_sel_q       <= 1'b0;
      ar_rr_q        <= 1'b0;
      aw_lock_q      <= 1'b0;
      aw_sel_q       <= 1'b0;
      aw_rr_q        <= 1'b0;
      w_owner_fifo_q <= '0;
      w_wptr_q       <= '0;
      w_rptr_q       <= '0;
      w_cnt_q        <= '0;
    end else begin
      // AR grant lock
      if (mst_req_o.ar_valid && !mst_resp_i.ar_ready) begin
        ar_lock_q <= 1'b1;
        ar_sel_q  <= ar_sel;
      end else begin
        ar_lock_q <= 1'b0;
        if (mst_req_o.ar_valid && mst_resp_i.ar_ready) begin
          ar_rr_q <= ~ar_sel;
        end
      end

      // AW grant lock
      if (mst_req_o.aw_valid && !mst_resp_i.aw_ready) begin
        aw_lock_q <= 1'b1;
        aw_sel_q  <= aw_sel;
      end else begin
        aw_lock_q <= 1'b0;
        if (aw_hs) begin
          aw_rr_q <= ~aw_sel;
        end
      end

      // W-owner FIFO (skip push/pop when empty and same-cycle AW + WLAST both handshake)
      begin
        automatic logic w_bypass_complete = w_fifo_empty && aw_hs && w_last_hs;
        automatic logic w_push = aw_hs && !w_bypass_complete;
        automatic logic w_pop  = !w_fifo_empty && w_last_hs;

        if (w_push) begin
          w_owner_fifo_q[w_wptr_q] <= aw_sel;
          w_wptr_q                 <= w_wptr_q + W_FIFO_PTR_W'(1);
        end
        if (w_pop) begin
          w_rptr_q <= w_rptr_q + W_FIFO_PTR_W'(1);
        end
        unique case ({w_push, w_pop})
          2'b10:   w_cnt_q <= w_cnt_q + (W_FIFO_PTR_W+1)'(1);
          2'b01:   w_cnt_q <= w_cnt_q - (W_FIFO_PTR_W+1)'(1);
          default: ;
        endcase
      end
    end
  end

`ifndef SYNTHESIS
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (cva6_req_i.ar_valid && (cva6_req_i.ar.id[5:3] == VL1D_ID_PREFIX)) begin
        $fatal(1, "[vlsu_axi_2to1_mux] CVA6 AR ID 0x%02x collides with VL1D prefix!", cva6_req_i.ar.id);
      end
      if (cva6_req_i.aw_valid && (cva6_req_i.aw.id[5:3] == VL1D_ID_PREFIX)) begin
        $fatal(1, "[vlsu_axi_2to1_mux] CVA6 AW ID 0x%02x collides with VL1D prefix!", cva6_req_i.aw.id);
      end
    end
  end
`endif

endmodule
