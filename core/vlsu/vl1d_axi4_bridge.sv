// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Protocol bridge between the private vL1D and its surroundings: AXI4 towards memory, and
//              line invalidations towards the host data cache (HPDCache port 4, 16 B).
//
// Every signal of the cache side is protocol-neutral. Each read beat carries its position in the line, so the
// cache accepts the beats of a line in any order; AXI4 always starts at beat 0. A write passes three points, reported one by one:
//   wr_data_done  the bridge has taken address and data; the cache may not change the line any more
//   wr_cmpl       every observer sees the write (AXI: B response; CHI: Comp)
//   wr_release    the bridge no longer needs the entry. Here: its last host invalidation is queued.
//                 A bridge without host invalidations releases in the cycle of wr_cmpl.
//
// Nothing between the two sides is registered in addition: responsibility for a write moves from the cache to
// the inval queue to the in-flight counter on one clock edge each, so vl1d_st_busy never drops in between.

module vl1d_axi4_bridge #(
    parameter int unsigned LINE_BYTES        = 64,
    parameter int unsigned HOST_LINE_BYTES   = 16,  // line of the host data cache
    parameter int unsigned MSHR_DEPTH        = 8,
    parameter int unsigned WCB_DEPTH         = 4,
    parameter int unsigned ADDR_W            = 56,
    parameter int unsigned DATA_W            = 64,
    parameter int unsigned AXI_ID_W          = 4,
    parameter bit          ENABLE_HOST_INVAL = 1'b1,
    // Derived, do not override
    localparam int unsigned BEATS     = LINE_BYTES / (DATA_W / 8),
    localparam int unsigned BEAT_W    = $clog2(BEATS),
    localparam int unsigned SECTORS   = LINE_BYTES / HOST_LINE_BYTES,
    localparam int unsigned RD_ID_W   = (MSHR_DEPTH > 1) ? $clog2(MSHR_DEPTH) : 1,
    localparam int unsigned WR_ID_W   = $clog2(WCB_DEPTH + 1)  // WCB entries, then the uncached store
) (
    input  logic                              clk_i,
    input  logic                              rst_ni,

    // -------------------------------------------------------------------------
    // 1a. Cache side: line and uncached reads
    // -------------------------------------------------------------------------
    // A request is held until it is accepted
    input  logic                              rd_req_valid_i,
    output logic                              rd_req_ready_o,
    input  logic [RD_ID_W-1:0]                rd_req_id_i,
    input  logic [ADDR_W-1:0]                 rd_req_addr_i,
    input  logic                              rd_req_uncached_i,  // one beat of rd_req_size_i, else a full line
    input  logic [2:0]                        rd_req_size_i,

    // No ready: the cache only requests what it has room for
    output logic                              rd_rsp_valid_o,
    output logic [RD_ID_W-1:0]                rd_rsp_id_o,
    output logic [BEAT_W-1:0]                 rd_rsp_beat_o,      // position of this beat in the line
    output logic [DATA_W-1:0]                 rd_rsp_data_o,
    output logic                              rd_rsp_err_o,
    output logic                              rd_rsp_last_o,      // no more beats for this ID

    // -------------------------------------------------------------------------
    // 1b. Cache side: line and uncached writes
    // -------------------------------------------------------------------------
    // The offered write may change until it is accepted; the bridge samples it when ready is high
    input  logic                              wr_req_valid_i,
    output logic                              wr_req_ready_o,
    input  logic [WR_ID_W-1:0]                wr_req_id_i,

    // The bridge fetches an accepted write itself (combinational read port, no copy of the line)
    output logic [WR_ID_W-1:0]                wr_rd_id_o,
    output logic [BEAT_W-1:0]                 wr_rd_beat_o,
    input  logic [ADDR_W-1:0]                 wr_rd_addr_i,
    input  logic [2:0]                        wr_rd_size_i,  // uncached store only
    input  logic [DATA_W-1:0]                 wr_rd_data_i,
    input  logic [DATA_W/8-1:0]               wr_rd_strb_i,

    output logic                              wr_data_done_o,
    output logic [WR_ID_W-1:0]                wr_data_done_id_o,
    output logic                              wr_cmpl_o,
    output logic [WR_ID_W-1:0]                wr_cmpl_id_o,
    output logic                              wr_cmpl_err_o,
    output logic [WCB_DEPTH-1:0]              wr_release_o,

    // Written host cache lines of every WCB entry, stable from wr_req to wr_release, and the address read port
    // used while the invalidations are sent
    input  logic [WCB_DEPTH-1:0][SECTORS-1:0] wr_sectors_i,
    output logic [WR_ID_W-1:0]                wr_inval_id_o,
    input  logic [ADDR_W-1:0]                 wr_inval_addr_i,

    output logic                              uc_wr_credit_o,  // room for the side effects of one uncached store
    output logic                              busy_o,          // completed writes the host cannot see yet

    // -------------------------------------------------------------------------
    // 1c. Cache side: snoops
    // -------------------------------------------------------------------------
    output logic                              snp_req_valid_o,
    input  logic                              snp_req_ready_i,
    output logic [ADDR_W-1:0]                 snp_req_addr_o,
    input  logic                              snp_rsp_valid_i,
    output logic                              snp_rsp_ready_o,

    // -------------------------------------------------------------------------
    // 2. AXI4
    // -------------------------------------------------------------------------
    output logic                              axi_arvalid_o,
    input  logic                              axi_arready_i,
    output logic [AXI_ID_W-1:0]               axi_arid_o,
    output logic [ADDR_W-1:0]                 axi_araddr_o,
    output logic [7:0]                        axi_arlen_o,
    output logic [2:0]                        axi_arsize_o,
    output logic [1:0]                        axi_arburst_o,
    output logic [3:0]                        axi_arcache_o,

    input  logic                              axi_rvalid_i,
    output logic                              axi_rready_o,
    input  logic [AXI_ID_W-1:0]               axi_rid_i,
    input  logic [DATA_W-1:0]                 axi_rdata_i,
    input  logic [1:0]                        axi_rresp_i,
    input  logic                              axi_rlast_i,

    output logic                              axi_awvalid_o,
    input  logic                              axi_awready_i,
    output logic [AXI_ID_W-1:0]               axi_awid_o,
    output logic [ADDR_W-1:0]                 axi_awaddr_o,
    output logic [7:0]                        axi_awlen_o,
    output logic [2:0]                        axi_awsize_o,
    output logic [1:0]                        axi_awburst_o,
    output logic [3:0]                        axi_awcache_o,

    output logic                              axi_wvalid_o,
    input  logic                              axi_wready_i,
    output logic [DATA_W-1:0]                 axi_wdata_o,
    output logic [DATA_W/8-1:0]               axi_wstrb_o,
    output logic                              axi_wlast_o,

    input  logic                              axi_bvalid_i,
    output logic                              axi_bready_o,
    input  logic [AXI_ID_W-1:0]               axi_bid_i,
    input  logic [1:0]                        axi_bresp_i,

    // -------------------------------------------------------------------------
    // 3. Host data cache: scalar store snoops in, line invalidations out after the write response
    // -------------------------------------------------------------------------
    // A pulse in the cycle in which the host cache accepts a store or AMO. It cannot be held back.
    input  logic                              snoop_inval_valid_i,
    input  logic [ADDR_W-1:0]                 snoop_inval_addr_i,

    output logic                              host_inval_req_valid_o,
    input  logic                              host_inval_req_ready_i,
    output logic [ADDR_W-1:0]                 host_inval_req_addr_o,
    input  logic                              host_inval_rsp_valid_i,
    output logic [63:0]                       cnt_host_inval_o
);

  localparam logic [WR_ID_W-1:0] UC_ID         = WR_ID_W'(WCB_DEPTH);
  localparam int unsigned        HOST_OFF_W    = $clog2(HOST_LINE_BYTES);
  localparam int unsigned        INVAL_Q_DEPTH = 16;
  localparam int unsigned        INVAL_Q_PTR_W = $clog2(INVAL_Q_DEPTH);

  // ---------------------------------------------------------------------------
  // 1. AR / R. AXI returns the beats of a line in order, the beats of different IDs may interleave.
  // ---------------------------------------------------------------------------
  assign axi_arvalid_o  = rd_req_valid_i;
  assign rd_req_ready_o = axi_arready_i;
  assign axi_arid_o     = AXI_ID_W'(rd_req_id_i);
  assign axi_araddr_o   = rd_req_addr_i;
  assign axi_arlen_o    = rd_req_uncached_i ? 8'd0 : 8'(BEATS - 1);
  assign axi_arsize_o   = rd_req_uncached_i ? rd_req_size_i : 3'($clog2(DATA_W / 8));
  assign axi_arburst_o  = 2'b01;  // INCR
  assign axi_arcache_o  = rd_req_uncached_i ? 4'b0000 : 4'b1111;

  logic [MSHR_DEPTH-1:0][BEAT_W-1:0] beat_q;

  assign axi_rready_o   = 1'b1;
  assign rd_rsp_valid_o = axi_rvalid_i && (32'(axi_rid_i) < MSHR_DEPTH);
  assign rd_rsp_id_o    = axi_rid_i[RD_ID_W-1:0];
  assign rd_rsp_beat_o  = beat_q[rd_rsp_id_o];
  assign rd_rsp_data_o  = axi_rdata_i;
  assign rd_rsp_err_o   = (axi_rresp_i != 2'b00);
  assign rd_rsp_last_o  = axi_rlast_i;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      beat_q <= '0;
    end else begin
      if (rd_req_valid_i && rd_req_ready_o) beat_q[rd_req_id_i] <= '0;
      if (rd_rsp_valid_o) beat_q[rd_rsp_id_o] <= rd_rsp_beat_o + BEAT_W'(1);
    end
  end

  // ---------------------------------------------------------------------------
  // 2. AW / W: one write at a time
  // ---------------------------------------------------------------------------
  logic               wr_active_q;
  logic [WR_ID_W-1:0] wr_id_q;
  logic               wr_aw_done_q, wr_w_done_q;
  logic [BEAT_W-1:0]  wr_beat_q;
  logic               wr_is_uc;

  assign wr_req_ready_o = !wr_active_q;
  assign wr_is_uc       = (wr_id_q == UC_ID);
  assign wr_rd_id_o     = wr_id_q;
  assign wr_rd_beat_o   = wr_beat_q;

  assign axi_awvalid_o  = wr_active_q && !wr_aw_done_q;
  assign axi_awid_o     = AXI_ID_W'(wr_id_q);
  assign axi_awaddr_o   = wr_rd_addr_i;
  assign axi_awlen_o    = wr_is_uc ? 8'd0 : 8'(BEATS - 1);
  assign axi_awsize_o   = wr_is_uc ? wr_rd_size_i : 3'($clog2(DATA_W / 8));
  assign axi_awburst_o  = 2'b01;                         // INCR
  assign axi_awcache_o  = wr_is_uc ? 4'b0000 : 4'b0011;  // Bufferable write-through

  assign axi_wvalid_o   = wr_active_q && !wr_w_done_q;
  assign axi_wdata_o    = wr_rd_data_i;
  assign axi_wstrb_o    = wr_rd_strb_i;
  assign axi_wlast_o    = wr_is_uc || (wr_beat_q == BEAT_W'(BEATS - 1));

  logic aw_hs, w_hs;
  assign aw_hs = axi_awvalid_o && axi_awready_i;
  assign w_hs  = axi_wvalid_o && axi_wready_i;

  assign wr_data_done_o    = wr_active_q && (wr_aw_done_q || aw_hs) && (wr_w_done_q || (w_hs && axi_wlast_o));
  assign wr_data_done_id_o = wr_id_q;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      wr_active_q  <= 1'b0;
      wr_id_q      <= '0;
      wr_aw_done_q <= 1'b0;
      wr_w_done_q  <= 1'b0;
      wr_beat_q    <= '0;
    end else if (!wr_active_q) begin
      if (wr_req_valid_i) begin
        wr_active_q  <= 1'b1;
        wr_id_q      <= wr_req_id_i;
        wr_aw_done_q <= 1'b0;
        wr_w_done_q  <= 1'b0;
        wr_beat_q    <= '0;
      end
    end else begin
      if (aw_hs) wr_aw_done_q <= 1'b1;
      if (w_hs) begin
        if (axi_wlast_o) wr_w_done_q <= 1'b1;
        else             wr_beat_q   <= wr_beat_q + BEAT_W'(1);
      end
      if (wr_data_done_o) wr_active_q <= 1'b0;
    end
  end

  // ---------------------------------------------------------------------------
  // 3. B: always accepted, the cache keeps the entry until then
  // ---------------------------------------------------------------------------
  assign axi_bready_o  = 1'b1;
  assign wr_cmpl_o     = axi_bvalid_i;
  assign wr_cmpl_id_o  = WR_ID_W'(axi_bid_i);
  assign wr_cmpl_err_o = (axi_bresp_i != 2'b00);

  // ---------------------------------------------------------------------------
  // 4. Post-B host invalidations, one per written host cache line
  // ---------------------------------------------------------------------------
  if (ENABLE_HOST_INVAL) begin : gen_host_inval
    logic [WCB_DEPTH-1:0][SECTORS-1:0]    pend_q;   // sectors of completed writes still to be queued
    logic [INVAL_Q_DEPTH-1:0][ADDR_W-1:HOST_OFF_W] inval_q;
    logic [INVAL_Q_PTR_W-1:0]             inval_wptr_q, inval_rptr_q;
    logic [INVAL_Q_PTR_W:0]               inval_cnt_q;
    logic [5:0]                           inval_inflight_cnt_q;
    logic [63:0]                          cnt_host_inval_q;

    logic                                 q_full, push, push_uc, push_line, pop;
    logic [WR_ID_W-1:0]                   push_idx;
    logic [$clog2(SECTORS)-1:0]           push_sector;
    logic [SECTORS-1:0]                   push_rest;

    assign q_full = (inval_cnt_q == (INVAL_Q_PTR_W+1)'(INVAL_Q_DEPTH));

    // Lowest entry first, lowest sector first
    always_comb begin
      push_line   = 1'b0;
      push_idx    = '0;
      push_sector = '0;
      push_rest   = '0;
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (!push_line && (pend_q[i] != '0)) begin
          push_line = 1'b1;
          push_idx  = WR_ID_W'(i);
          push_rest = pend_q[i] & (pend_q[i] - SECTORS'(1));
          for (int unsigned s = SECTORS; s > 0; s--) begin
            if (pend_q[i][s-1]) push_sector = ($clog2(SECTORS))'(s - 1);
          end
        end
      end
    end

    // An uncached store has no entry to wait in: its invalidation is queued in the cycle of the response.
    // Known gap: it is lost if the queue is full in that cycle (docs/vlsu_handoff.md, open issues).
    assign push_uc       = wr_cmpl_o && (wr_cmpl_id_o == UC_ID);
    assign push          = (push_uc || push_line) && !q_full;
    assign pop           = host_inval_req_valid_o && host_inval_req_ready_i;
    assign wr_inval_id_o = push_uc ? UC_ID : push_idx;

    always_comb begin
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        wr_release_o[i] = (wr_cmpl_o && (wr_cmpl_id_o == WR_ID_W'(i)) && (wr_sectors_i[i] == '0)) ||
                          (push && !push_uc && (push_idx == WR_ID_W'(i)) && (push_rest == '0));
      end
    end

    always_ff @(posedge clk_i) begin
      if (!rst_ni) begin
        pend_q               <= '0;
        inval_q              <= '0;
        inval_wptr_q         <= '0;
        inval_rptr_q         <= '0;
        inval_cnt_q          <= '0;
        inval_inflight_cnt_q <= '0;
        cnt_host_inval_q     <= '0;
      end else begin
        for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
          if (wr_cmpl_o && (wr_cmpl_id_o == WR_ID_W'(i)))               pend_q[i] <= wr_sectors_i[i];
          else if (push && !push_uc && (push_idx == WR_ID_W'(i)))       pend_q[i] <= push_rest;
        end
        if (push) begin
          inval_q[inval_wptr_q] <= push_uc ? wr_inval_addr_i[ADDR_W-1:HOST_OFF_W]
                                           : {wr_inval_addr_i[ADDR_W-1:$clog2(LINE_BYTES)], push_sector};
          inval_wptr_q          <= inval_wptr_q + INVAL_Q_PTR_W'(1);
          cnt_host_inval_q      <= cnt_host_inval_q + 64'd1;
        end
        if (pop) inval_rptr_q <= inval_rptr_q + INVAL_Q_PTR_W'(1);
        unique case ({push, pop})
          2'b10:   inval_cnt_q <= inval_cnt_q + (INVAL_Q_PTR_W+1)'(1);
          2'b01:   inval_cnt_q <= inval_cnt_q - (INVAL_Q_PTR_W+1)'(1);
          default: ;
        endcase
        unique case ({pop, host_inval_rsp_valid_i})
          2'b10:   inval_inflight_cnt_q <= inval_inflight_cnt_q + 6'd1;
          2'b01:   inval_inflight_cnt_q <= inval_inflight_cnt_q - 6'd1;
          default: ;
        endcase
      end
    end

    assign host_inval_req_valid_o = (inval_cnt_q != '0);
    assign host_inval_req_addr_o  = {inval_q[inval_rptr_q], {HOST_OFF_W{1'b0}}};
    assign uc_wr_credit_o         = (inval_cnt_q < (INVAL_Q_PTR_W+1)'(INVAL_Q_DEPTH - 2));
    assign busy_o                 = (inval_cnt_q != '0) || (inval_inflight_cnt_q != '0);
    assign cnt_host_inval_o       = cnt_host_inval_q;
  end else begin : gen_no_host_inval
    always_comb begin
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        wr_release_o[i] = wr_cmpl_o && (wr_cmpl_id_o == WR_ID_W'(i));
      end
    end
    assign wr_inval_id_o          = '0;
    assign host_inval_req_valid_o = 1'b0;
    assign host_inval_req_addr_o  = '0;
    assign uc_wr_credit_o         = 1'b1;
    assign busy_o                 = 1'b0;
    assign cnt_host_inval_o       = '0;

    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_host_inval;
    assign unused_host_inval = &{1'b0, wr_sectors_i, wr_inval_addr_i, host_inval_req_ready_i, host_inval_rsp_valid_i};
    /* verilator lint_on UNUSEDSIGNAL */
  end

  // ---------------------------------------------------------------------------
  // 5. Scalar store snoops, passed on in the same cycle. The host waits for no answer, so the response is always
  //    taken; this keeps the cache ready for a snoop in every cycle.
  // ---------------------------------------------------------------------------
  assign snp_req_valid_o = snoop_inval_valid_i;
  assign snp_req_addr_o  = snoop_inval_addr_i;
  assign snp_rsp_ready_o = 1'b1;

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_snp_rsp;
  assign unused_snp_rsp = &{1'b0, snp_req_ready_i, snp_rsp_valid_i};
  /* verilator lint_on UNUSEDSIGNAL */

`ifndef SYNTHESIS
  // The host cannot repeat a snoop: one that is not taken at once is lost, and with it coherence
  a_snoop_lost : assert property (@(posedge clk_i) disable iff (!rst_ni) !(snp_req_valid_o && !snp_req_ready_i))
  else $fatal(1, "[vl1d_axi4_bridge] snoop not accepted in its only cycle");
  initial begin
    a_rd_ids_fit : assert (MSHR_DEPTH <= (1 << AXI_ID_W))
    else $fatal(1, "[vl1d_axi4_bridge] AXI_ID_W too small for the MSHRs");
    a_wr_ids_fit : assert (WCB_DEPTH < (1 << AXI_ID_W))
    else $fatal(1, "[vl1d_axi4_bridge] AXI_ID_W too small for the WCB entries and the uncached store");
  end
  a_b_id : assert property (@(posedge clk_i) disable iff (!rst_ni)
      axi_bvalid_i |-> (32'(axi_bid_i) <= WCB_DEPTH))
  else $error("[vl1d_axi4_bridge] write response with an unknown ID");
`endif

endmodule
