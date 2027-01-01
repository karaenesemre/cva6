// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Protocol and coherence rules of the private vL1D, bound to every adapter in the design:
//   vl1d_adapter_sva  ports of vlsu_vl1d_axi_adapter: AXI4 master, TIDs, scalar store hold, busy
//   vl1d_core_sva     inside vl1d_wcb_core: refill installs, MSHRs, early WCB flush
//
// Verification only. Add this file to the Verilator command line to switch it on. The names of rules for the
// surroundings (memory, host, VLSU) start with m_, those of the design with a_. At the end of the run the
// counters show how often the less obvious rules had something to check.
//
// Left out on purpose, the design does not promise it: a stalled mem_rsp_o may change, because a response with a
// higher priority can go first, and so may a wr_req that the bridge has not accepted yet.

`define VL1D_RULE(NAME, EXPR, TEXT) \
  NAME : assert property (@(posedge clk_i) disable iff (!rst_ni) EXPR) else $error(`"[vl1d_sva] NAME: TEXT`");

module vl1d_adapter_sva
  import vlsu_if_pkg::*;
#(
    parameter int unsigned VL1D_LINE_BYTES   = 64,
    parameter int unsigned MSHR_DEPTH        = 8,
    parameter int unsigned WCB_DEPTH         = 4,
    parameter int unsigned ADDR_W            = VLSU_ADDR_W,
    parameter int unsigned DATA_W            = VLSU_DATA_W,
    parameter int unsigned AXI_ID_W          = 4,
    parameter bit          ENABLE_HOST_INVAL = 1'b1
) (
    input logic                clk_i,
    input logic                rst_ni,
    input logic                mem_req_valid_i,
    input logic                mem_req_ready_o,
    input vlsu_mem_req_t       mem_req_i,
    input logic                mem_rsp_valid_o,
    input logic                mem_rsp_ready_i,
    input vlsu_mem_rsp_t       mem_rsp_o,
    input logic                axi_arvalid_o,
    input logic                axi_arready_i,
    input logic [AXI_ID_W-1:0] axi_arid_o,
    input logic [ADDR_W-1:0]   axi_araddr_o,
    input logic [7:0]          axi_arlen_o,
    input logic [2:0]          axi_arsize_o,
    input logic [1:0]          axi_arburst_o,
    input logic [3:0]          axi_arcache_o,
    input logic                axi_rvalid_i,
    input logic                axi_rready_o,
    input logic [AXI_ID_W-1:0] axi_rid_i,
    input logic                axi_rlast_i,
    input logic                axi_awvalid_o,
    input logic                axi_awready_i,
    input logic [AXI_ID_W-1:0] axi_awid_o,
    input logic [ADDR_W-1:0]   axi_awaddr_o,
    input logic [7:0]          axi_awlen_o,
    input logic [2:0]          axi_awsize_o,
    input logic [1:0]          axi_awburst_o,
    input logic [3:0]          axi_awcache_o,
    input logic                axi_wvalid_o,
    input logic                axi_wready_i,
    input logic [DATA_W-1:0]   axi_wdata_o,
    input logic [DATA_W/8-1:0] axi_wstrb_o,
    input logic                axi_wlast_o,
    input logic                axi_bvalid_i,
    input logic                axi_bready_o,
    input logic [AXI_ID_W-1:0] axi_bid_i,
    input logic [ADDR_W-1:0]   host_st_addr_i,
    input logic                host_st_conflict_o,
    input logic                host_inval_req_valid_o,
    input logic                host_inval_req_ready_i,
    input logic                host_inval_rsp_valid_i,
    input logic                host_stbuf_empty_i,
    input logic                vl1d_st_busy_o,
    input logic [63:0]         vl1d_host_inval_o
);

  localparam int unsigned         OFF_W = $clog2(VL1D_LINE_BYTES);
  localparam int unsigned         IDS   = 1 << AXI_ID_W;
  localparam logic [2:0]          SIZE  = 3'($clog2(DATA_W / 8));
  localparam logic [7:0]          LEN   = 8'(VL1D_LINE_BYTES / (DATA_W / 8) - 1);
  localparam logic [AXI_ID_W-1:0] UC_ID = AXI_ID_W'(WCB_DEPTH);  // write ID of the uncached store

  logic req_hs, rsp_hs, ar_hs, r_hs, aw_hs, w_hs, b_hs, inval_hs;
  assign req_hs   = mem_req_valid_i && mem_req_ready_o;
  assign rsp_hs   = mem_rsp_valid_o && mem_rsp_ready_i;
  assign ar_hs    = axi_arvalid_o && axi_arready_i;
  assign r_hs     = axi_rvalid_i && axi_rready_o;
  assign aw_hs    = axi_awvalid_o && axi_awready_i;
  assign w_hs     = axi_wvalid_o && axi_wready_i;
  assign b_hs     = axi_bvalid_i && axi_bready_o;
  assign inval_hs = host_inval_req_valid_o && host_inval_req_ready_i;

  logic [(1<<VLSU_TID_W)-1:0]     tid_busy_q;            // request accepted, not answered
  logic [IDS-1:0]                 rd_busy_q, wr_busy_q;  // AR to last R beat, AW to B
  logic [IDS-1:0][7:0]            rd_left_q;             // R beats after the next one
  logic [IDS-1:0][ADDR_W-1:OFF_W] wr_line_q;
  logic                           aw_open_q, w_early_q;  // address without all of its data, data without address
  logic [AXI_ID_W-1:0]            aw_id_q;
  logic [7:0]                     aw_len_q, w_beat_q;
  logic [15:0]                    inval_open_q;          // host invalidations not answered

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      tid_busy_q   <= '0;
      rd_busy_q    <= '0;
      wr_busy_q    <= '0;
      aw_open_q    <= 1'b0;
      w_early_q    <= 1'b0;
      w_beat_q     <= '0;
      inval_open_q <= '0;
    end else begin
      if (rsp_hs) tid_busy_q[mem_rsp_o.tid] <= 1'b0;
      if (req_hs) tid_busy_q[mem_req_i.tid] <= 1'b1;

      if (r_hs) begin
        rd_left_q[axi_rid_i] <= rd_left_q[axi_rid_i] - 8'd1;
        if (axi_rlast_i) rd_busy_q[axi_rid_i] <= 1'b0;
      end
      if (ar_hs) begin
        rd_busy_q[axi_arid_o] <= 1'b1;
        rd_left_q[axi_arid_o] <= axi_arlen_o;
      end

      if (b_hs) wr_busy_q[axi_bid_i] <= 1'b0;
      if (aw_hs) begin
        wr_busy_q[axi_awid_o] <= 1'b1;
        wr_line_q[axi_awid_o] <= axi_awaddr_o[ADDR_W-1:OFF_W];
        aw_id_q               <= axi_awid_o;
        aw_len_q              <= axi_awlen_o;
      end
      if (w_hs) w_beat_q <= axi_wlast_o ? 8'd0 : w_beat_q + 8'd1;
      aw_open_q <= (aw_open_q || (aw_hs && !w_early_q)) && !(w_hs && axi_wlast_o);
      w_early_q <= (w_early_q || (w_hs && axi_wlast_o && !aw_open_q)) && !aw_hs;

      inval_open_q <= inval_open_q + 16'(inval_hs) - 16'(host_inval_rsp_valid_i);
    end
  end

  // ---------------------------------------------------------------------------
  // AXI4: a stalled channel holds, no burst leaves its 4 KiB page, an ID is used once at a time
  // ---------------------------------------------------------------------------
  `VL1D_RULE(a_ar_stable, (axi_arvalid_o && !axi_arready_i) |=> (axi_arvalid_o &&
      $stable({axi_arid_o, axi_araddr_o, axi_arlen_o, axi_arsize_o, axi_arburst_o, axi_arcache_o})), stalled AR changed)
  `VL1D_RULE(a_aw_stable, (axi_awvalid_o && !axi_awready_i) |=> (axi_awvalid_o &&
      $stable({axi_awid_o, axi_awaddr_o, axi_awlen_o, axi_awsize_o, axi_awburst_o, axi_awcache_o})), stalled AW changed)
  `VL1D_RULE(a_w_stable, (axi_wvalid_o && !axi_wready_i) |=> (axi_wvalid_o &&
      $stable({axi_wdata_o, axi_wstrb_o, axi_wlast_o})), stalled W changed)
  `VL1D_RULE(a_ar_4k, axi_arvalid_o |-> ((13'(axi_araddr_o[11:0]) + ((13'(axi_arlen_o) + 13'd1) << axi_arsize_o)) <= 13'd4096),
      read burst crosses a 4 KiB page)
  `VL1D_RULE(a_aw_4k, axi_awvalid_o |-> ((13'(axi_awaddr_o[11:0]) + ((13'(axi_awlen_o) + 13'd1) << axi_awsize_o)) <= 13'd4096),
      write burst crosses a 4 KiB page)
  `VL1D_RULE(a_ar_id_free, axi_arvalid_o |-> (32'(axi_arid_o) < MSHR_DEPTH) && !rd_busy_q[axi_arid_o], read ID in use or unknown)
  `VL1D_RULE(a_aw_id_free, axi_awvalid_o |-> (axi_awid_o <= UC_ID) && !wr_busy_q[axi_awid_o], write ID in use or unknown)
  // A full line from its first byte, or a single uncached beat
  `VL1D_RULE(a_ar_shape, axi_arvalid_o |-> (axi_arburst_o == 2'b01) &&
      ((axi_arcache_o == 4'b0000) ? ((axi_arlen_o == 8'd0) && (axi_arsize_o <= SIZE))
                                  : ((axi_arlen_o == LEN) && (axi_arsize_o == SIZE) && (axi_araddr_o[OFF_W-1:0] == '0))),
      neither a line nor a single beat)
  `VL1D_RULE(a_aw_shape, axi_awvalid_o |-> (axi_awburst_o == 2'b01) && ((axi_awcache_o == 4'b0000) == (axi_awid_o == UC_ID)) &&
      ((axi_awid_o == UC_ID) ? ((axi_awlen_o == 8'd0) && (axi_awsize_o <= SIZE))
                             : ((axi_awlen_o == LEN) && (axi_awsize_o == SIZE) && (axi_awaddr_o[OFF_W-1:0] == '0))),
      neither a line nor a single beat)
  // One write at a time: its data belongs to the open address or to the one on offer
  `VL1D_RULE(a_w_has_aw, axi_wvalid_o |-> !w_early_q && (aw_open_q || axi_awvalid_o), data without an address)
  `VL1D_RULE(a_w_last, axi_wvalid_o |-> (axi_wlast_o == (w_beat_q == (aw_open_q ? aw_len_q : axi_awlen_o))), WLAST on the wrong beat)

  // ---------------------------------------------------------------------------
  // VLSU and host
  // ---------------------------------------------------------------------------
  `VL1D_RULE(a_rsp_tid_busy, mem_rsp_valid_o |-> tid_busy_q[mem_rsp_o.tid], response for a TID without a request)

  // A scalar store must not pass vector data of its line before the B response. This includes the uncached
  // store, whose write ID is WCB_DEPTH: its line holds the scalar store back in the same way.
  for (genvar i = 0; i <= WCB_DEPTH; i++) begin : gen_conflict
    `VL1D_RULE(a_conflict_until_b, (wr_busy_q[i] && (wr_line_q[i] == host_st_addr_i[ADDR_W-1:OFF_W])) |-> host_st_conflict_o,
        scalar store released before the B response)
  end

  // The data of an accepted scalar store may still be on its way to memory, long after its snoop. A prefetch that
  // reads memory now would bring the old line into the cache. Read below the ports, to cover the wiring as well.
  `VL1D_RULE(a_pf_gate, vlsu_vl1d_axi_adapter.i_core.pf_alloc |-> host_stbuf_empty_i, prefetch while a scalar store is under way)

  // Fences wait for this signal
  `VL1D_RULE(a_busy_until_done, ((wr_busy_q != '0) || host_inval_req_valid_o || (inval_open_q != '0)) |-> vl1d_st_busy_o,
      busy dropped while a write or a host invalidation is open)

  // ---------------------------------------------------------------------------
  // Surroundings
  // ---------------------------------------------------------------------------
  // vlsu_core uses the TID of a store again in the cycle in which it takes the response
  `VL1D_RULE(m_req_tid_free, req_hs |-> !tid_busy_q[mem_req_i.tid] || (rsp_hs && (mem_rsp_o.tid == mem_req_i.tid)), VLSU reuses a busy TID)
  `VL1D_RULE(m_r_expected, axi_rvalid_i |-> rd_busy_q[axi_rid_i] && (axi_rlast_i == (rd_left_q[axi_rid_i] == 8'd0)),
      R beat without a read or RLAST on the wrong beat)
  `VL1D_RULE(m_b_expected, axi_bvalid_i |-> wr_busy_q[axi_bid_i] && !(aw_open_q && (aw_id_q == axi_bid_i)),
      B response before address and data)
  `VL1D_RULE(m_inval_rsp_expected, host_inval_rsp_valid_i |-> (inval_open_q != '0), invalidation response without a request)

  // ---------------------------------------------------------------------------
  // Counters
  // ---------------------------------------------------------------------------
  // Known gap (docs/vlsu_handoff.md, open issues): the host invalidation of an uncached store is lost if the queue
  // is full in the cycle of its B response, and then the count of queued invalidations stands still. vlsu_core
  // sends no uncached stores today. Counted here; becomes an assertion once the bridge is fixed.
  longint unsigned hold_line_q = 0, hold_uc_q = 0, uc_inval_lost_q = 0;
  logic            uc_b_q;
  logic [63:0]     inval_cnt_q;
  always_ff @(posedge clk_i) begin
    uc_b_q      <= rst_ni && ENABLE_HOST_INVAL && b_hs && (axi_bid_i == UC_ID);
    inval_cnt_q <= vl1d_host_inval_o;
    if (rst_ni) begin
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (wr_busy_q[i] && (wr_line_q[i] == host_st_addr_i[ADDR_W-1:OFF_W])) hold_line_q <= hold_line_q + 1;
      end
      if (wr_busy_q[UC_ID] && (wr_line_q[UC_ID] == host_st_addr_i[ADDR_W-1:OFF_W])) hold_uc_q <= hold_uc_q + 1;
      if (uc_b_q && (vl1d_host_inval_o == inval_cnt_q)) uc_inval_lost_q <= uc_inval_lost_q + 1;
    end
  end

  final $display("[vl1d_sva] adapter: scalar_store_held_by_line=%0d held_by_uncached=%0d uncached_inval_lost=%0d (known gap)",
                 hold_line_q, hold_uc_q, uc_inval_lost_q);

endmodule

module vl1d_core_sva #(
    parameter int unsigned MSHR_DEPTH         = 8,
    parameter int unsigned MSHR_IDX_W         = 3,
    parameter int unsigned MAX_TIDS           = 16,
    parameter int unsigned WCB_DEPTH          = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC = 96,
    parameter int unsigned WCB_FULL_FLUSH_CYC = 8,
    parameter int unsigned VL1D_WAYS          = 4,
    parameter int unsigned SET_W              = 6,
    parameter int unsigned TAG_W              = 44,
    parameter int unsigned BYTE_OFF_W         = 6,
    parameter logic [1:0]  MSHR_FREE          = 2'd0,  // state encodings of the core
    parameter logic [1:0]  MSHR_DRAIN_RSP     = 2'd3,
    parameter logic [2:0]  WCB_FREE           = 3'd0,
    parameter logic [2:0]  WCB_OPEN           = 3'd1,
    parameter logic [2:0]  WCB_RELEASE        = 3'd4,
    parameter logic [2:0]  UC_ST_IDLE         = 3'd0,
    parameter logic [2:0]  UC_ST_RSP          = 3'd4
) (
    input logic                   clk_i,
    input logic                   rst_ni,
    input logic                   wcb_has_free,
    input logic                   drain_i,
    input logic                   wr_req_valid_o,
    input logic                   store_wcb_fire,
    input logic                   store_uc_fire,
    input logic [SET_W+TAG_W-1:0] req_line,
    input logic                   snoop_fire,
    input logic [SET_W+TAG_W-1:0] snoop_line,
    input logic                   pf_alloc,
    input logic                   rd_req_valid_o,
    input logic                   rd_req_uncached_o,
    input logic [MSHR_IDX_W-1:0]  rd_req_id_o,
    input logic                   rd_rsp_valid_i,
    input logic                   rd_rsp_last_i,
    input logic [MSHR_IDX_W-1:0]  rd_rsp_id_i,
    input logic                   vl1d_install_en,
    input logic [SET_W-1:0]       vl1d_install_set,
    input logic [TAG_W-1:0]       vl1d_install_tag
);

  // The entry types are local to the core, so mshr_q and wcb_q are read by hierarchical name. The states come in as
  // parameters: Verilator 5.032 crashes on an enum name of a module that has type parameters.

  // ---------------------------------------------------------------------------
  // Refills. The rule keeps its own record of what happened to a line since its MSHR was taken; it does not
  // look at the no_install bit of the core. The MSHR is found by the address that is installed, not by the ID
  // on the bus, so an install after the last beat is checked as well while its MSHR is taken.
  // ---------------------------------------------------------------------------
  logic [MSHR_DEPTH-1:0]                  filling, touched, stale_q, installing, mshr_free;
  logic [MSHR_DEPTH-1:0][SET_W+TAG_W-1:0] fill_line;
  logic [MSHR_DEPTH-1:0][MAX_TIDS-1:0]    waiters;

  // Own stores that are accepted but not visible in memory yet: the WCB entries, then the uncached store
  logic [WCB_DEPTH:0]                  own_open;
  logic [WCB_DEPTH:0][SET_W+TAG_W-1:0] own_line;
  for (genvar i = 0; i < WCB_DEPTH; i++) begin : gen_own
    assign own_open[i] = (vl1d_wcb_core.wcb_q[i].state != WCB_FREE) && (vl1d_wcb_core.wcb_q[i].state != WCB_RELEASE);
    assign own_line[i] = vl1d_wcb_core.wcb_q[i].line_addr;
  end
  assign own_open[WCB_DEPTH] = (vl1d_wcb_core.uc_st_state_q != UC_ST_IDLE) && (vl1d_wcb_core.uc_st_state_q != UC_ST_RSP);
  assign own_line[WCB_DEPTH] = vl1d_wcb_core.uc_st_addr_q[BYTE_OFF_W +: SET_W+TAG_W];

  for (genvar m = 0; m < MSHR_DEPTH; m++) begin : gen_mshr
    assign filling[m]    = (vl1d_wcb_core.mshr_q[m].state != MSHR_FREE) && !vl1d_wcb_core.mshr_q[m].is_uncached;
    assign fill_line[m]  = vl1d_wcb_core.mshr_q[m].line_addr;
    assign waiters[m]    = vl1d_wcb_core.mshr_q[m].waiter_mask;
    assign mshr_free[m]  = (vl1d_wcb_core.mshr_q[m].state == MSHR_FREE);
    assign touched[m]    = (snoop_fire && (snoop_line == fill_line[m])) ||
                           ((store_wcb_fire || store_uc_fire) && (req_line == fill_line[m]));
    assign installing[m] = vl1d_install_en && filling[m] && (fill_line[m] == {vl1d_install_tag, vl1d_install_set});

    `VL1D_RULE(a_drain_has_waiter,
        (vl1d_wcb_core.mshr_q[m].state == MSHR_DRAIN_RSP) |-> (vl1d_wcb_core.mshr_q[m].waiter_mask != '0),
        MSHR waits for a response that nobody wants)
    // A read that may end in the cache never starts before an own store to its line is visible, and a store that
    // comes later makes it stale. This fails in the cycle of the mistake, not when a load finds the old data.
    for (genvar i = 0; i <= WCB_DEPTH; i++) begin : gen_own_store
      `VL1D_RULE(a_refill_vs_store, (filling[m] && !stale_q[m] && own_open[i]) |-> (own_line[i] != fill_line[m]),
          refill may install data older than an own store)
    end
    for (genvar n = m + 1; n < MSHR_DEPTH; n++) begin : gen_pair
      `VL1D_RULE(a_mshr_unique, (filling[m] && filling[n]) |-> (fill_line[m] != fill_line[n]), two MSHRs for one line)
    end
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) stale_q <= '0;
    else         stale_q <= filling & (stale_q | touched);
  end

  `VL1D_RULE(a_no_stale_install, vl1d_install_en |-> ((installing & (stale_q | touched)) == '0),
      installed a line that was snooped or stored to during its refill)
  // Today the line enters the cache in the cycle of its last beat. If that changes, look at the MSHR life time
  // above again: it must still cover the install.
  `VL1D_RULE(a_install_at_last_beat, vl1d_install_en |-> rd_rsp_valid_i && rd_rsp_last_i && installing[rd_rsp_id_i],
      line installed outside the last beat of its MSHR)

  // A line that is in the cache already is not read again. Two copies would be worse than a wasted read: a snoop or a
  // store removes only one of them.
  logic [VL1D_WAYS-1:0] read_cached;
  for (genvar w = 0; w < VL1D_WAYS; w++) begin : gen_read_cached
    assign read_cached[w] = vl1d_wcb_core.valid_q[fill_line[rd_req_id_o][SET_W-1:0]][w] &&
                            (vl1d_wcb_core.gen_tag_way[w].tag_ram[fill_line[rd_req_id_o][SET_W-1:0]] == fill_line[rd_req_id_o][SET_W +: TAG_W]);
  end
  `VL1D_RULE(a_read_not_cached, (rd_req_valid_o && !rd_req_uncached_o) |-> (read_cached == '0), read of a line that is in the cache)

  // Loads always find two MSHRs that prefetches have left free
  `VL1D_RULE(a_pf_reserve, pf_alloc |-> ($countones(mshr_free) > 2), prefetch took one of the last two free MSHRs)

  // ---------------------------------------------------------------------------
  // WCB: while no entry is free, an idle one is offered to the bridge early
  // ---------------------------------------------------------------------------
  logic [WCB_DEPTH-1:0] idle_full;
  logic [WCB_DEPTH-1:0] early_only;  // nothing but the short threshold drains this entry
  for (genvar i = 0; i < WCB_DEPTH; i++) begin : gen_wcb
    assign idle_full[i]  = (vl1d_wcb_core.wcb_q[i].state == WCB_OPEN) && !wcb_has_free &&
                           (vl1d_wcb_core.wcb_q[i].idle_cnt >= 8'(WCB_FULL_FLUSH_CYC));
    assign early_only[i] = idle_full[i] && !drain_i && !vl1d_wcb_core.wcb_q[i].force_drain &&
                           !(&vl1d_wcb_core.wcb_q[i].word_touched) &&
                           (vl1d_wcb_core.wcb_q[i].idle_cnt < 8'(WCB_IDLE_FLUSH_CYC));
    `VL1D_RULE(a_wcb_full_flush, idle_full[i] |-> wr_req_valid_o, idle entry not offered although no entry is free)
  end

  // ---------------------------------------------------------------------------
  // Counters
  // ---------------------------------------------------------------------------
  longint unsigned install_q = 0, refused_q = 0, last_beat_q = 0, full_flush_q = 0, prefetch_q = 0, unjoined_q = 0;
  always_ff @(posedge clk_i) begin
    if (rst_ni) begin
      if (vl1d_install_en) install_q <= install_q + 1;
      if (rd_rsp_valid_i && rd_rsp_last_i && filling[rd_rsp_id_i]) begin
        if (stale_q[rd_rsp_id_i])      refused_q   <= refused_q + 1;
        else if (touched[rd_rsp_id_i]) last_beat_q <= last_beat_q + 1;
      end
      if (early_only != '0) full_flush_q <= full_flush_q + 1;
      if (pf_alloc) prefetch_q <= prefetch_q + 1;
      if (rd_rsp_valid_i && rd_rsp_last_i && filling[rd_rsp_id_i] && (waiters[rd_rsp_id_i] == '0)) unjoined_q <= unjoined_q + 1;
    end
  end

  final $display("[vl1d_sva] core: installs=%0d stale_refills=%0d made_stale_in_last_beat=%0d early_flush_cycles=%0d prefetches=%0d done_before_first_use=%0d",
                 install_q, refused_q, last_beat_q, full_flush_q, prefetch_q, unjoined_q);

endmodule

`undef VL1D_RULE

bind vlsu_vl1d_axi_adapter vl1d_adapter_sva #(
    .VL1D_LINE_BYTES   (VL1D_LINE_BYTES),
    .MSHR_DEPTH        (MSHR_DEPTH),
    .WCB_DEPTH         (WCB_DEPTH),
    .ADDR_W            (ADDR_W),
    .DATA_W            (DATA_W),
    .AXI_ID_W          (AXI_ID_W),
    .ENABLE_HOST_INVAL (ENABLE_HOST_INVAL)
) i_vl1d_adapter_sva (.*);

bind vl1d_wcb_core vl1d_core_sva #(
    .MSHR_DEPTH         (MSHR_DEPTH),
    .MSHR_IDX_W         (MSHR_IDX_W),
    .MAX_TIDS           (MAX_TIDS),
    .WCB_DEPTH          (WCB_DEPTH),
    .WCB_IDLE_FLUSH_CYC (WCB_IDLE_FLUSH_CYC),
    .WCB_FULL_FLUSH_CYC (WCB_FULL_FLUSH_CYC),
    .VL1D_WAYS          (VL1D_WAYS),
    .SET_W              (SET_W),
    .TAG_W              (TAG_W),
    .BYTE_OFF_W         (BYTE_OFF_W),
    .MSHR_FREE          (MSHR_FREE),
    .MSHR_DRAIN_RSP     (MSHR_DRAIN_RSP),
    .WCB_FREE           (WCB_FREE),
    .WCB_OPEN           (WCB_OPEN),
    .WCB_RELEASE        (WCB_RELEASE),
    .UC_ST_IDLE         (UC_ST_IDLE),
    .UC_ST_RSP          (UC_ST_RSP)
) i_vl1d_core_sva (.*);
