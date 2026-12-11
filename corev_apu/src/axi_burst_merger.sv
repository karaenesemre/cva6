// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: AXI4 Opportunistic Read (AR/R) & Write (AW/W/B) Burst Merger (Phase 1A + 1B)
//              Inserted between the CVA6/HPDcache AXI4 master output and the
//              memory interconnect.
//              - ENABLE_COALESCE == 1'b0: 0-cycle combinational pass-through
//                on all AXI4 channels (AW/W/B/AR/R).
//              - ENABLE_COALESCE == 1'b1:
//                * Read Path (AR/R): Opportunistic AR buffer merges up to 2
//                  contiguous INCR read requests matching the parametric
//                  ARID/ARCACHE filter within the same 4 KiB page into a
//                  single AXI4 INCR burst with configurable WATCHDOG_CYCLES
//                  timeout and immediate flush on incoming AW. Non-coalesceable
//                  ARs take a 0-cycle combinational fast-path bypass. An R-channel
//                  demux table splits merged responses back into id0 then id1.
//                * Write Path (AW/W/B): Opportunistic AW/W buffer merges up to
//                  2 contiguous INCR cacheable/bufferable write requests matching
//                  the parametric AWID/AWCACHE filter within the same 4 KiB page
//                  and WBUF_DEPTH beat limit into a single AXI4 INCR burst.
//                  W beats are seamlessly stitched (WLAST=0 on AW0's last beat,
//                  WLAST=1 only on the final merged beat), and the single master
//                  B response is split into two slave B responses (id0 then id1)
//                  with BRESP propagation. Non-coalesceable/MMIO/atomic/exclusive
//                  writes take a 0-cycle fast-path bypass when the W pipeline is
//                  idle. Cross-channel RAW/WAR safety flushes pending AW on AR
//                  arrival and pending AR on AW arrival.

module axi_burst_merger #(
    parameter bit          ENABLE_COALESCE        = 1'b0,
    parameter int unsigned WATCHDOG_CYCLES        = 3,
    parameter int unsigned AW_WATCHDOG_CYCLES     = WATCHDOG_CYCLES,
    parameter              ARID_COALESCE_MASK     = '0,
    parameter              ARID_COALESCE_MATCH    = '0,
    parameter              AWID_COALESCE_MASK     = '0,
    parameter              AWID_COALESCE_MATCH    = '0,
    parameter bit          REQUIRE_FULL_CACHEABLE = 1'b1,
    parameter int unsigned WBUF_DEPTH             = 32,
    parameter type         axi_req_t              = logic,
    parameter type         axi_resp_t             = logic
) (
    input  logic        clk_i,
    input  logic        rst_ni,
    // Slave port (from CVA6 / HPDcache AXI4 master)
    input  axi_req_t    slv_req_i,
    output axi_resp_t   slv_resp_o,
    // Master port (to memory interconnect / AXI Xbar)
    output axi_req_t    mst_req_o,
    input  axi_resp_t   mst_resp_i,
    // Performance / debug counters
    output logic [63:0] slv_ar_cnt_o,
    output logic [63:0] mst_ar_cnt_o,
    output logic [63:0] merged_ar_cnt_o,
    output logic [63:0] slv_aw_cnt_o,
    output logic [63:0] mst_aw_cnt_o,
    output logic [63:0] merged_aw_cnt_o
);

  localparam logic [1:0] AXI_BURST_INCR = 2'b01;

  // Performance counters (visible in waveforms and exported on ports)
  logic [63:0] slv_ar_cnt;
  logic [63:0] mst_ar_cnt;
  logic [63:0] merged_ar_cnt;
  logic [63:0] slv_aw_cnt;
  logic [63:0] mst_aw_cnt;
  logic [63:0] merged_aw_cnt;

  assign slv_ar_cnt_o    = slv_ar_cnt;
  assign mst_ar_cnt_o    = mst_ar_cnt;
  assign merged_ar_cnt_o = merged_ar_cnt;
  assign slv_aw_cnt_o    = slv_aw_cnt;
  assign mst_aw_cnt_o    = mst_aw_cnt;
  assign merged_aw_cnt_o = merged_aw_cnt;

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

      // Passive counters (zero impact on combinational pass-through)
      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          slv_ar_cnt    <= 64'd0;
          mst_ar_cnt    <= 64'd0;
          merged_ar_cnt <= 64'd0;
          slv_aw_cnt    <= 64'd0;
          mst_aw_cnt    <= 64'd0;
          merged_aw_cnt <= 64'd0;
        end else begin
          if (slv_req_i.ar_valid && slv_resp_o.ar_ready) begin
            slv_ar_cnt <= slv_ar_cnt + 64'd1;
          end
          if (mst_req_o.ar_valid && mst_resp_i.ar_ready) begin
            mst_ar_cnt <= mst_ar_cnt + 64'd1;
          end
          if (slv_req_i.aw_valid && slv_resp_o.aw_ready) begin
            slv_aw_cnt <= slv_aw_cnt + 64'd1;
          end
          if (mst_req_o.aw_valid && mst_resp_i.aw_ready) begin
            mst_aw_cnt <= mst_aw_cnt + 64'd1;
          end
        end
      end

    end else begin : gen_coalesce
      localparam int unsigned ID_WIDTH        = $bits(slv_req_i.ar.id);
      localparam int unsigned ADDR_WIDTH      = $bits(slv_req_i.ar.addr);
      localparam int unsigned USER_WIDTH      = $bits(slv_req_i.ar.user);
      localparam int unsigned AWUSER_WIDTH    = $bits(slv_req_i.aw.user);
      localparam int unsigned ATOP_WIDTH      = $bits(slv_req_i.aw.atop);
      localparam int unsigned DATA_WIDTH      = $bits(slv_req_i.w.data);
      localparam int unsigned STRB_WIDTH      = $bits(slv_req_i.w.strb);
      localparam int unsigned WUSER_WIDTH     = $bits(slv_req_i.w.user);
      localparam int unsigned BUSER_WIDTH     = $bits(mst_resp_i.b.user);
      localparam int unsigned NUM_IDS         = 1 << ID_WIDTH;
      localparam int unsigned WDOG_W          = (WATCHDOG_CYCLES > 0) ? $clog2(WATCHDOG_CYCLES + 1) : 1;
      localparam int unsigned AW_WDOG_W       = (AW_WATCHDOG_CYCLES > 0) ? $clog2(AW_WATCHDOG_CYCLES + 1) : 1;
      localparam int unsigned WBUF_PTR_W      = $clog2(WBUF_DEPTH);
      localparam int unsigned MAX_MERGE_BEATS = (WBUF_DEPTH < 256) ? WBUF_DEPTH : 256;
      localparam int unsigned W_EMIT_DEPTH    = 4;
      localparam int unsigned W_EMIT_PTR_W    = $clog2(W_EMIT_DEPTH);

      localparam logic [ID_WIDTH-1:0] AR_ID_MASK  = ID_WIDTH'(ARID_COALESCE_MASK);
      localparam logic [ID_WIDTH-1:0] AR_ID_MATCH = ID_WIDTH'(ARID_COALESCE_MATCH);
      localparam logic [ID_WIDTH-1:0] AW_ID_MASK  = ID_WIDTH'(AWID_COALESCE_MASK);
      localparam logic [ID_WIDTH-1:0] AW_ID_MATCH = ID_WIDTH'(AWID_COALESCE_MATCH);

      // -----------------------------------------------------------------------
      // Common Helpers: alignment & parametric ID / CACHE coalesce filters
      // -----------------------------------------------------------------------
      function automatic logic is_size_aligned(
          input logic [ADDR_WIDTH-1:0] addr,
          input logic [2:0]            size
      );
        logic [ADDR_WIDTH-1:0] mask;
        mask = (ADDR_WIDTH'(1) << size) - ADDR_WIDTH'(1);
        return ((addr & mask) == '0);
      endfunction

      function automatic logic is_arid_coalesce_ok(
          input logic [ID_WIDTH-1:0] id
      );
        return ((id & AR_ID_MASK) == (AR_ID_MATCH & AR_ID_MASK));
      endfunction

      function automatic logic is_arcache_coalesce_ok(
          input logic [3:0] cache
      );
        return REQUIRE_FULL_CACHEABLE ? (cache == 4'b1111) : cache[1];
      endfunction

      function automatic logic is_awid_coalesce_ok(
          input logic [ID_WIDTH-1:0] id
      );
        return ((id & AW_ID_MASK) == (AW_ID_MATCH & AW_ID_MASK));
      endfunction

      function automatic logic is_awcache_coalesce_ok(
          input logic [3:0] cache
      );
        // Write merging requires modifiable (cache[1]) & bufferable (cache[0]);
        // when REQUIRE_FULL_CACHEABLE=1, require cache == 4'b1111 (cacheable+bufferable).
        return REQUIRE_FULL_CACHEABLE ? (cache == 4'b1111) : (cache[1] && cache[0]);
      endfunction

      // -----------------------------------------------------------------------
      // Types: Read (AR/R) and Write (AW/W/B)
      // -----------------------------------------------------------------------
      typedef struct packed {
        logic [ID_WIDTH-1:0]   id;
        logic [ADDR_WIDTH-1:0] addr;
        logic [7:0]            len;
        logic [2:0]            size;
        logic [1:0]            burst;
        logic                  lock;
        logic [3:0]            cache;
        logic [2:0]            prot;
        logic [3:0]            qos;
        logic [3:0]            region;
        logic [USER_WIDTH-1:0] user;
      } ar_buf_t;

      typedef struct packed {
        logic                valid;
        logic                merged;
        logic [ID_WIDTH-1:0] id0;
        logic [ID_WIDTH-1:0] id1;
        logic [7:0]          len0;
        logic [8:0]          beat_cnt;
      } demux_entry_t;

      typedef enum logic [1:0] {
        ST_IDLE = 2'd0,
        ST_HOLD = 2'd1,
        ST_SEND = 2'd2
      } ar_state_e;

      typedef struct packed {
        logic [ID_WIDTH-1:0]     id;
        logic [ADDR_WIDTH-1:0]   addr;
        logic [7:0]              len;
        logic [2:0]              size;
        logic [1:0]              burst;
        logic                    lock;
        logic [3:0]              cache;
        logic [2:0]              prot;
        logic [3:0]              qos;
        logic [3:0]              region;
        logic [ATOP_WIDTH-1:0]   atop;
        logic [AWUSER_WIDTH-1:0] user;
      } aw_buf_t;

      typedef struct packed {
        logic [DATA_WIDTH-1:0]  data;
        logic [STRB_WIDTH-1:0]  strb;
        logic [WUSER_WIDTH-1:0] user;
      } w_beat_t;

      typedef struct packed {
        logic                valid;
        logic                merged;
        logic [ID_WIDTH-1:0] id0;
        logic [ID_WIDTH-1:0] id1;
      } b_demux_entry_t;

      typedef enum logic [1:0] {
        WST_IDLE = 2'd0,
        WST_HOLD = 2'd1,
        WST_SEND = 2'd2
      } aw_state_e;

      // -----------------------------------------------------------------------
      // State Registers (Read Path + Write Path)
      // -----------------------------------------------------------------------
      // Read path state
      ar_state_e                 state_q;
      ar_buf_t                   buf_ar0_q;
      logic [7:0]                buf_len0_q;
      logic [ID_WIDTH-1:0]       buf_id1_q;
      logic                      buf_merged_q;
      logic [WDOG_W-1:0]         wdog_cnt_q;
      logic [NUM_IDS-1:0]        id_inflight_q;
      demux_entry_t              demux_q [NUM_IDS];

      // Write path state
      aw_state_e                 w_state_q;
      aw_buf_t                   buf_aw0_q;
      logic [ID_WIDTH-1:0]       buf_aw_id1_q;
      logic                      buf_aw_merged_q;
      logic [AW_WDOG_W-1:0]      w_wdog_cnt_q;

      logic [NUM_IDS-1:0]        b_id_inflight_q;
      b_demux_entry_t            b_demux_q [NUM_IDS];

      // Write data FIFO (for buffered/coalesced writes)
      w_beat_t                   w_fifo_q [WBUF_DEPTH];
      logic [WBUF_PTR_W-1:0]     w_fifo_wptr_q;
      logic [WBUF_PTR_W-1:0]     w_fifo_rptr_q;
      logic [WBUF_PTR_W:0]       w_fifo_cnt_q;
      logic [9:0]                slv_w_owed_cnt_q;

      // Master W-emit burst length queue (re-generates exact WLAST)
      logic [7:0]                w_emit_len_q [W_EMIT_DEPTH];
      logic [W_EMIT_PTR_W-1:0]   w_emit_wptr_q;
      logic [W_EMIT_PTR_W-1:0]   w_emit_rptr_q;
      logic [W_EMIT_PTR_W:0]     w_emit_cnt_q;
      logic [7:0]                w_emit_beat_cnt_q;

      // Fast-path bypass W tracking
      logic                      bypass_w_pending_q;
      logic                      bypass_w_done_early_q;

      // B-channel second-response split latch
      logic                      b_split_second_q;
      logic [ID_WIDTH-1:0]       b_split_id0_q;
      logic [ID_WIDTH-1:0]       b_split_id1_q;
      logic [1:0]                b_split_resp_q;
      logic [BUSER_WIDTH-1:0]    b_split_user_q;

      // =======================================================================
      // READ PATH (AR / R) — Phase 1A + Cross-Channel RAW Guard
      // =======================================================================
      logic [16:0]           in_bytes0_17;
      logic [16:0]           in_end_off_17;
      logic                  in_is_coalesce_class;
      logic                  fast_bypass;

      logic [ADDR_WIDTH-1:0] ar0_bytes;
      logic [ADDR_WIDTH-1:0] ar0_next_addr;
      logic [9:0]            total_beats;
      logic [7:0]            merged_len;
      logic [16:0]           merged_bytes_17;
      logic [16:0]           merged_end_off_17;
      logic                  can_merge;
      logic                  can_issue_mst;

      assign in_bytes0_17  = 17'({9'd0, slv_req_i.ar.len} + 17'd1) << slv_req_i.ar.size;
      assign in_end_off_17 = 17'({5'd0, slv_req_i.ar.addr[11:0]}) + in_bytes0_17;

      assign in_is_coalesce_class = (WATCHDOG_CYCLES > 0)
                                 && is_arid_coalesce_ok(slv_req_i.ar.id)
                                 && is_arcache_coalesce_ok(slv_req_i.ar.cache)
                                 && (slv_req_i.ar.burst == AXI_BURST_INCR)
                                 && !slv_req_i.ar.lock
                                 && (slv_req_i.ar.len < 8'd255)
                                 && is_size_aligned(slv_req_i.ar.addr, slv_req_i.ar.size)
                                 && (in_end_off_17 < 17'd4096);

      // 0-cycle combinational fast-path bypass in ST_IDLE for non-coalesceable ARs.
      // (w_state_q != WST_HOLD) cannot drop 1->0 while slv.ar_valid is high because
      // WST_IDLE never enters WST_HOLD while slv.ar_valid == 1.
      assign fast_bypass = (state_q == ST_IDLE)
                        && (w_state_q != WST_HOLD)
                        && slv_req_i.ar_valid
                        && !in_is_coalesce_class
                        && !id_inflight_q[slv_req_i.ar.id];

      // Merge check between buffered AR0 and incoming AR1 (in ST_HOLD)
      assign ar0_bytes         = (ADDR_WIDTH'({1'b0, buf_ar0_q.len}) + ADDR_WIDTH'(1)) << buf_ar0_q.size;
      assign ar0_next_addr     = buf_ar0_q.addr + ar0_bytes;
      assign total_beats       = 10'({2'b0, buf_ar0_q.len}) + 10'({2'b0, slv_req_i.ar.len}) + 10'd2;
      assign merged_len        = 8'(total_beats - 10'd1);
      assign merged_bytes_17   = 17'({7'd0, total_beats}) << buf_ar0_q.size;
      assign merged_end_off_17 = 17'({5'd0, buf_ar0_q.addr[11:0]}) + merged_bytes_17;

      assign can_merge = !slv_req_i.aw_valid
                      && is_arid_coalesce_ok(buf_ar0_q.id)
                      && is_arid_coalesce_ok(slv_req_i.ar.id)
                      && is_arcache_coalesce_ok(buf_ar0_q.cache)
                      && is_arcache_coalesce_ok(slv_req_i.ar.cache)
                      && (buf_ar0_q.burst == AXI_BURST_INCR)
                      && (slv_req_i.ar.burst == AXI_BURST_INCR)
                      && (buf_ar0_q.size == slv_req_i.ar.size)
                      && (buf_ar0_q.cache == slv_req_i.ar.cache)
                      && (buf_ar0_q.prot == slv_req_i.ar.prot)
                      && (buf_ar0_q.qos == slv_req_i.ar.qos)
                      && (buf_ar0_q.region == slv_req_i.ar.region)
                      && (buf_ar0_q.user == slv_req_i.ar.user)
                      && !buf_ar0_q.lock
                      && !slv_req_i.ar.lock
                      && (buf_ar0_q.addr[ADDR_WIDTH-1:12] == slv_req_i.ar.addr[ADDR_WIDTH-1:12])
                      && (ar0_next_addr == slv_req_i.ar.addr)
                      && (total_beats <= 10'd256)
                      && (merged_end_off_17 <= 17'd4096)
                      && !id_inflight_q[slv_req_i.ar.id];

      assign can_issue_mst = !id_inflight_q[buf_ar0_q.id]
                          && (!buf_merged_q || !id_inflight_q[buf_id1_q]);

      always_comb begin
        if (fast_bypass) begin
          slv_resp_o.ar_ready = mst_resp_i.ar_ready;
        end else if (state_q == ST_IDLE) begin
          slv_resp_o.ar_ready = 1'b1;
        end else if (state_q == ST_HOLD) begin
          slv_resp_o.ar_ready = slv_req_i.ar_valid && can_merge;
        end else begin
          slv_resp_o.ar_ready = 1'b0;
        end
      end

      always_comb begin
        if (fast_bypass) begin
          mst_req_o.ar_valid  = 1'b1;
          mst_req_o.ar        = slv_req_i.ar;
        end else begin
          mst_req_o.ar_valid  = (state_q == ST_SEND) && can_issue_mst;
          mst_req_o.ar.id     = buf_ar0_q.id;
          mst_req_o.ar.addr   = buf_ar0_q.addr;
          mst_req_o.ar.len    = buf_ar0_q.len;
          mst_req_o.ar.size   = buf_ar0_q.size;
          mst_req_o.ar.burst  = buf_ar0_q.burst;
          mst_req_o.ar.lock   = buf_ar0_q.lock;
          mst_req_o.ar.cache  = buf_ar0_q.cache;
          mst_req_o.ar.prot   = buf_ar0_q.prot;
          mst_req_o.ar.qos    = buf_ar0_q.qos;
          mst_req_o.ar.region = buf_ar0_q.region;
          mst_req_o.ar.user   = buf_ar0_q.user;
        end
      end

      // R Channel Demux & Response Splitting
      demux_entry_t r_entry;
      logic         r_in_first_half;

      assign r_entry         = demux_q[mst_resp_i.r.id];
      assign r_in_first_half = (r_entry.beat_cnt <= {1'b0, r_entry.len0});

      assign slv_resp_o.r_valid = mst_resp_i.r_valid;
      assign mst_req_o.r_ready  = slv_req_i.r_ready;

      always_comb begin
        slv_resp_o.r = mst_resp_i.r;
        if (r_entry.valid && r_entry.merged) begin
          if (r_in_first_half) begin
            slv_resp_o.r.id   = r_entry.id0;
            slv_resp_o.r.last = (r_entry.beat_cnt == {1'b0, r_entry.len0});
          end else begin
            slv_resp_o.r.id   = r_entry.id1;
            slv_resp_o.r.last = mst_resp_i.r.last;
          end
        end
      end

      // =======================================================================
      // WRITE PATH (AW / W / B) — Phase 1B
      // =======================================================================
      logic w_fifo_empty;
      logic w_fifo_full;
      logic w_emit_empty;
      logic w_emit_full;

      assign w_fifo_empty = (w_fifo_cnt_q == '0);
      assign w_fifo_full  = (w_fifo_cnt_q == (WBUF_PTR_W+1)'(WBUF_DEPTH));
      assign w_emit_empty = (w_emit_cnt_q == '0);
      assign w_emit_full  = (w_emit_cnt_q == (W_EMIT_PTR_W+1)'(W_EMIT_DEPTH));

      logic [16:0]           aw_in_bytes0_17;
      logic [16:0]           aw_in_end_off_17;
      logic                  aw_in_is_coalesce_class;
      logic                  aw_fast_bypass;
      logic                  w_bypass_mode;

      logic [ADDR_WIDTH-1:0] aw0_bytes;
      logic [ADDR_WIDTH-1:0] aw0_next_addr;
      logic [9:0]            aw_total_beats;
      logic [7:0]            aw_merged_len;
      logic [16:0]           aw_merged_bytes_17;
      logic [16:0]           aw_merged_end_off_17;
      logic                  aw_can_merge;
      logic                  aw_buf_can_accept;

      assign aw_in_bytes0_17  = 17'({9'd0, slv_req_i.aw.len} + 17'd1) << slv_req_i.aw.size;
      assign aw_in_end_off_17 = 17'({5'd0, slv_req_i.aw.addr[11:0]}) + aw_in_bytes0_17;

      assign aw_in_is_coalesce_class = (AW_WATCHDOG_CYCLES > 0)
                                    && is_awid_coalesce_ok(slv_req_i.aw.id)
                                    && is_awcache_coalesce_ok(slv_req_i.aw.cache)
                                    && (slv_req_i.aw.burst == AXI_BURST_INCR)
                                    && !slv_req_i.aw.lock
                                    && (slv_req_i.aw.atop == '0)
                                    && (slv_req_i.aw.len < 8'(MAX_MERGE_BEATS - 1))
                                    && is_size_aligned(slv_req_i.aw.addr, slv_req_i.aw.size)
                                    && (aw_in_end_off_17 < 17'd4096);

      // 0-cycle combinational fast-path bypass in WST_IDLE for non-coalesceable AWs
      // when W pipeline is completely empty and AR is not in ST_HOLD.
      // Note: bypass_w_done_early_q does NOT gate aw_fast_bypass so mst.aw_valid stays
      // stable if W completes before mst.aw_ready!
      assign aw_fast_bypass = (w_state_q == WST_IDLE)
                           && (state_q != ST_HOLD)
                           && slv_req_i.aw_valid
                           && !aw_in_is_coalesce_class
                           && !b_id_inflight_q[slv_req_i.aw.id]
                           && w_fifo_empty
                           && w_emit_empty
                           && (slv_w_owed_cnt_q == 10'd0)
                           && !bypass_w_pending_q;

      // Direct W pass-through active during a fast-path bypass write
      assign w_bypass_mode = bypass_w_pending_q || (aw_fast_bypass && !bypass_w_done_early_q);

      // Buffered AW accept condition in WST_IDLE: ensures b_id_inflight == 0 and w_emit has space
      // so WST_SEND can always assert mst.aw_valid and push w_emit_q immediately!
      assign aw_buf_can_accept = (w_state_q == WST_IDLE)
                              && slv_req_i.aw_valid
                              && !aw_fast_bypass
                              && !bypass_w_pending_q
                              && !bypass_w_done_early_q
                              && !b_id_inflight_q[slv_req_i.aw.id]
                              && !w_emit_full;

      // Merge check between buffered AW0 and incoming AW1 (in WST_HOLD)
      assign aw0_bytes            = (ADDR_WIDTH'({1'b0, buf_aw0_q.len}) + ADDR_WIDTH'(1)) << buf_aw0_q.size;
      assign aw0_next_addr        = buf_aw0_q.addr + aw0_bytes;
      assign aw_total_beats       = 10'({2'b0, buf_aw0_q.len}) + 10'({2'b0, slv_req_i.aw.len}) + 10'd2;
      assign aw_merged_len        = 8'(aw_total_beats - 10'd1);
      assign aw_merged_bytes_17   = 17'({7'd0, aw_total_beats}) << buf_aw0_q.size;
      assign aw_merged_end_off_17 = 17'({5'd0, buf_aw0_q.addr[11:0]}) + aw_merged_bytes_17;

      assign aw_can_merge = !slv_req_i.ar_valid
                         && !w_fifo_full
                         && is_awid_coalesce_ok(buf_aw0_q.id)
                         && is_awid_coalesce_ok(slv_req_i.aw.id)
                         && is_awcache_coalesce_ok(buf_aw0_q.cache)
                         && is_awcache_coalesce_ok(slv_req_i.aw.cache)
                         && (buf_aw0_q.burst == AXI_BURST_INCR)
                         && (slv_req_i.aw.burst == AXI_BURST_INCR)
                         && (buf_aw0_q.size == slv_req_i.aw.size)
                         && (buf_aw0_q.cache == slv_req_i.aw.cache)
                         && (buf_aw0_q.prot == slv_req_i.aw.prot)
                         && (buf_aw0_q.qos == slv_req_i.aw.qos)
                         && (buf_aw0_q.region == slv_req_i.aw.region)
                         && (buf_aw0_q.user == slv_req_i.aw.user)
                         && !buf_aw0_q.lock
                         && !slv_req_i.aw.lock
                         && (buf_aw0_q.atop == '0)
                         && (slv_req_i.aw.atop == '0)
                         && (buf_aw0_q.addr[ADDR_WIDTH-1:12] == slv_req_i.aw.addr[ADDR_WIDTH-1:12])
                         && (aw0_next_addr == slv_req_i.aw.addr)
                         && (aw_total_beats <= 10'(MAX_MERGE_BEATS))
                         && (aw_merged_end_off_17 <= 17'd4096)
                         && !b_id_inflight_q[slv_req_i.aw.id];

      // AW Channel Outputs
      always_comb begin
        if (aw_fast_bypass) begin
          slv_resp_o.aw_ready = mst_resp_i.aw_ready;
        end else if (w_state_q == WST_IDLE) begin
          slv_resp_o.aw_ready = aw_buf_can_accept;
        end else if (w_state_q == WST_HOLD) begin
          slv_resp_o.aw_ready = slv_req_i.aw_valid && aw_can_merge;
        end else begin
          slv_resp_o.aw_ready = 1'b0;
        end
      end

      always_comb begin
        if (aw_fast_bypass) begin
          mst_req_o.aw_valid  = 1'b1;
          mst_req_o.aw        = slv_req_i.aw;
        end else begin
          mst_req_o.aw_valid  = (w_state_q == WST_SEND);
          mst_req_o.aw.id     = buf_aw0_q.id;
          mst_req_o.aw.addr   = buf_aw0_q.addr;
          mst_req_o.aw.len    = buf_aw0_q.len;
          mst_req_o.aw.size   = buf_aw0_q.size;
          mst_req_o.aw.burst  = buf_aw0_q.burst;
          mst_req_o.aw.lock   = buf_aw0_q.lock;
          mst_req_o.aw.cache  = buf_aw0_q.cache;
          mst_req_o.aw.prot   = buf_aw0_q.prot;
          mst_req_o.aw.qos    = buf_aw0_q.qos;
          mst_req_o.aw.region = buf_aw0_q.region;
          mst_req_o.aw.atop   = buf_aw0_q.atop;
          mst_req_o.aw.user   = buf_aw0_q.user;
        end
      end

      // W Channel Outputs (0-cycle bypass OR stitched W-FIFO + W-Emit stream)
      logic w_emit_is_last;
      assign w_emit_is_last = (w_emit_beat_cnt_q == w_emit_len_q[w_emit_rptr_q]);

      always_comb begin
        if (w_bypass_mode) begin
          mst_req_o.w_valid  = slv_req_i.w_valid;
          mst_req_o.w        = slv_req_i.w;
          slv_resp_o.w_ready = mst_resp_i.w_ready;
        end else begin
          slv_resp_o.w_ready = !w_fifo_full && (slv_w_owed_cnt_q > 10'd0) && !bypass_w_done_early_q;
          mst_req_o.w_valid  = !w_fifo_empty && !w_emit_empty;
          mst_req_o.w.data   = w_fifo_q[w_fifo_rptr_q].data;
          mst_req_o.w.strb   = w_fifo_q[w_fifo_rptr_q].strb;
          mst_req_o.w.last   = w_emit_is_last;
          mst_req_o.w.user   = w_fifo_q[w_fifo_rptr_q].user;
        end
      end

      // B Channel Response Splitting (single mst.b -> id0 then id1 for merged writes)
      b_demux_entry_t b_entry;
      assign b_entry = b_demux_q[mst_resp_i.b.id];

      always_comb begin
        if (b_split_second_q) begin
          mst_req_o.b_ready  = 1'b0;
          slv_resp_o.b_valid = 1'b1;
          slv_resp_o.b.id    = b_split_id1_q;
          slv_resp_o.b.resp  = b_split_resp_q;
          slv_resp_o.b.user  = b_split_user_q;
        end else begin
          mst_req_o.b_ready  = slv_req_i.b_ready;
          slv_resp_o.b_valid = mst_resp_i.b_valid;
          slv_resp_o.b       = mst_resp_i.b;
          if (b_entry.valid && b_entry.merged) begin
            slv_resp_o.b.id  = b_entry.id0;
          end
        end
      end

      // =======================================================================
      // Sequential State Updates (Read + Write Paths & Counters)
      // =======================================================================
      logic       slv_ar_hs;
      logic       mst_ar_hs;
      logic       mst_r_hs;
      logic       slv_aw_hs;
      logic       slv_aw_buf_hs;
      logic       mst_aw_hs;
      logic       w_bypass_hs;
      logic       w_fifo_push;
      logic       w_fifo_pop;
      logic       w_emit_push;
      logic [7:0] w_emit_push_len;
      logic       w_emit_pop;
      logic       slv_b_hs;

      assign slv_ar_hs     = slv_req_i.ar_valid && slv_resp_o.ar_ready;
      assign mst_ar_hs     = mst_req_o.ar_valid && mst_resp_i.ar_ready;
      assign mst_r_hs      = mst_resp_i.r_valid && slv_req_i.r_ready;

      assign slv_aw_hs     = slv_req_i.aw_valid && slv_resp_o.aw_ready;
      assign slv_aw_buf_hs = slv_aw_hs && !aw_fast_bypass;
      assign mst_aw_hs     = mst_req_o.aw_valid && mst_resp_i.aw_ready;
      assign w_bypass_hs   = w_bypass_mode && slv_req_i.w_valid && mst_resp_i.w_ready;
      assign w_fifo_push   = !w_bypass_mode && slv_req_i.w_valid && slv_resp_o.w_ready;
      assign w_fifo_pop    = !w_bypass_mode && mst_req_o.w_valid && mst_resp_i.w_ready;
      assign w_emit_pop    = w_fifo_pop && w_emit_is_last;
      assign slv_b_hs      = slv_resp_o.b_valid && slv_req_i.b_ready;

      // Determine W-emit queue push on any transition into WST_SEND (finalized AW length)
      always_comb begin
        w_emit_push     = 1'b0;
        w_emit_push_len = 8'd0;
        if ((w_state_q == WST_IDLE) && aw_buf_can_accept &&
            !(aw_in_is_coalesce_class && !slv_req_i.ar_valid)) begin
          w_emit_push     = 1'b1;
          w_emit_push_len = slv_req_i.aw.len;
        end else if (w_state_q == WST_HOLD) begin
          if (slv_req_i.ar_valid || w_fifo_full) begin
            w_emit_push     = 1'b1;
            w_emit_push_len = buf_aw0_q.len;
          end else if (slv_req_i.aw_valid) begin
            w_emit_push     = 1'b1;
            w_emit_push_len = aw_can_merge ? aw_merged_len : buf_aw0_q.len;
          end else if (w_wdog_cnt_q >= AW_WDOG_W'(AW_WATCHDOG_CYCLES)) begin
            w_emit_push     = 1'b1;
            w_emit_push_len = buf_aw0_q.len;
          end
        end
      end

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          // Read path reset
          state_q               <= ST_IDLE;
          buf_ar0_q             <= '0;
          buf_len0_q            <= 8'd0;
          buf_id1_q             <= '0;
          buf_merged_q          <= 1'b0;
          wdog_cnt_q            <= '0;
          id_inflight_q         <= '0;
          slv_ar_cnt            <= 64'd0;
          mst_ar_cnt            <= 64'd0;
          merged_ar_cnt         <= 64'd0;
          for (int unsigned i = 0; i < NUM_IDS; i++) begin
            demux_q[i] <= '0;
          end

          // Write path reset
          w_state_q             <= WST_IDLE;
          buf_aw0_q             <= '0;
          buf_aw_id1_q          <= '0;
          buf_aw_merged_q       <= 1'b0;
          w_wdog_cnt_q          <= '0;
          b_id_inflight_q       <= '0;
          w_fifo_wptr_q         <= '0;
          w_fifo_rptr_q         <= '0;
          w_fifo_cnt_q          <= '0;
          slv_w_owed_cnt_q      <= 10'd0;
          w_emit_wptr_q         <= '0;
          w_emit_rptr_q         <= '0;
          w_emit_cnt_q          <= '0;
          w_emit_beat_cnt_q     <= 8'd0;
          bypass_w_pending_q    <= 1'b0;
          bypass_w_done_early_q <= 1'b0;
          b_split_second_q      <= 1'b0;
          b_split_id0_q         <= '0;
          b_split_id1_q         <= '0;
          b_split_resp_q        <= 2'b00;
          b_split_user_q        <= '0;
          slv_aw_cnt            <= 64'd0;
          mst_aw_cnt            <= 64'd0;
          merged_aw_cnt         <= 64'd0;
          for (int unsigned i = 0; i < NUM_IDS; i++) begin
            b_demux_q[i] <= '0;
          end
          for (int unsigned i = 0; i < WBUF_DEPTH; i++) begin
            w_fifo_q[i] <= '0;
          end
          for (int unsigned i = 0; i < W_EMIT_DEPTH; i++) begin
            w_emit_len_q[i] <= 8'd0;
          end
        end else begin
          // -------------------------------------------------------------------
          // Performance counters
          // -------------------------------------------------------------------
          if (slv_ar_hs) begin
            slv_ar_cnt <= slv_ar_cnt + 64'd1;
          end
          if (mst_ar_hs) begin
            mst_ar_cnt <= mst_ar_cnt + 64'd1;
            if ((state_q == ST_SEND) && buf_merged_q) begin
              merged_ar_cnt <= merged_ar_cnt + 64'd1;
            end
          end

          if (slv_aw_hs) begin
            slv_aw_cnt <= slv_aw_cnt + 64'd1;
          end
          if (mst_aw_hs) begin
            mst_aw_cnt <= mst_aw_cnt + 64'd1;
            if ((w_state_q == WST_SEND) && buf_aw_merged_q) begin
              merged_aw_cnt <= merged_aw_cnt + 64'd1;
            end
          end

          // -------------------------------------------------------------------
          // R-channel completion & beat counter update
          // -------------------------------------------------------------------
          if (mst_r_hs) begin
            if (mst_resp_i.r.last) begin
              demux_q[mst_resp_i.r.id].valid    <= 1'b0;
              demux_q[mst_resp_i.r.id].beat_cnt <= 9'd0;
              id_inflight_q[r_entry.id0]        <= 1'b0;
              if (r_entry.merged) begin
                id_inflight_q[r_entry.id1]      <= 1'b0;
              end
            end else begin
              demux_q[mst_resp_i.r.id].beat_cnt <= r_entry.beat_cnt + 9'd1;
            end
          end

          // -------------------------------------------------------------------
          // AR coalescing FSM
          // -------------------------------------------------------------------
          unique case (state_q)
            ST_IDLE: begin
              if (fast_bypass) begin
                if (mst_ar_hs) begin
                  demux_q[slv_req_i.ar.id].valid    <= 1'b1;
                  demux_q[slv_req_i.ar.id].merged   <= 1'b0;
                  demux_q[slv_req_i.ar.id].id0      <= slv_req_i.ar.id;
                  demux_q[slv_req_i.ar.id].id1      <= '0;
                  demux_q[slv_req_i.ar.id].len0     <= slv_req_i.ar.len;
                  demux_q[slv_req_i.ar.id].beat_cnt <= 9'd0;
                  id_inflight_q[slv_req_i.ar.id]    <= 1'b1;
                end
              end else if (slv_req_i.ar_valid) begin
                buf_ar0_q.id     <= slv_req_i.ar.id;
                buf_ar0_q.addr   <= slv_req_i.ar.addr;
                buf_ar0_q.len    <= slv_req_i.ar.len;
                buf_ar0_q.size   <= slv_req_i.ar.size;
                buf_ar0_q.burst  <= slv_req_i.ar.burst;
                buf_ar0_q.lock   <= slv_req_i.ar.lock;
                buf_ar0_q.cache  <= slv_req_i.ar.cache;
                buf_ar0_q.prot   <= slv_req_i.ar.prot;
                buf_ar0_q.qos    <= slv_req_i.ar.qos;
                buf_ar0_q.region <= slv_req_i.ar.region;
                buf_ar0_q.user   <= slv_req_i.ar.user;
                buf_len0_q       <= slv_req_i.ar.len;
                buf_id1_q        <= '0;
                buf_merged_q     <= 1'b0;
                if (in_is_coalesce_class && !slv_req_i.aw_valid) begin
                  state_q    <= ST_HOLD;
                  wdog_cnt_q <= WDOG_W'(1);
                end else begin
                  state_q    <= ST_SEND;
                  wdog_cnt_q <= '0;
                end
              end
            end

            ST_HOLD: begin
              if (slv_req_i.aw_valid) begin
                state_q <= ST_SEND;
              end else if (slv_req_i.ar_valid) begin
                if (can_merge) begin
                  buf_ar0_q.len <= merged_len;
                  buf_id1_q     <= slv_req_i.ar.id;
                  buf_merged_q  <= 1'b1;
                  state_q       <= ST_SEND;
                end else begin
                  state_q <= ST_SEND;
                end
              end else if (wdog_cnt_q >= WDOG_W'(WATCHDOG_CYCLES)) begin
                state_q <= ST_SEND;
              end else begin
                wdog_cnt_q <= wdog_cnt_q + WDOG_W'(1);
              end
            end

            ST_SEND: begin
              if (mst_ar_hs) begin
                demux_q[buf_ar0_q.id].valid    <= 1'b1;
                demux_q[buf_ar0_q.id].merged   <= buf_merged_q;
                demux_q[buf_ar0_q.id].id0      <= buf_ar0_q.id;
                demux_q[buf_ar0_q.id].id1      <= buf_id1_q;
                demux_q[buf_ar0_q.id].len0     <= buf_len0_q;
                demux_q[buf_ar0_q.id].beat_cnt <= 9'd0;

                id_inflight_q[buf_ar0_q.id]    <= 1'b1;
                if (buf_merged_q) begin
                  id_inflight_q[buf_id1_q]     <= 1'b1;
                end

                state_q <= ST_IDLE;
              end
            end

            default: begin
              state_q <= ST_IDLE;
            end
          endcase

          // -------------------------------------------------------------------
          // B-channel completion & response splitting
          // -------------------------------------------------------------------
          if (slv_b_hs) begin
            if (b_split_second_q) begin
              b_split_second_q              <= 1'b0;
              b_demux_q[b_split_id0_q].valid <= 1'b0;
              b_id_inflight_q[b_split_id0_q] <= 1'b0;
              b_id_inflight_q[b_split_id1_q] <= 1'b0;
            end else if (b_entry.valid && b_entry.merged) begin
              // First response (id0) accepted by slave; emit second (id1) next cycle
              b_split_second_q <= 1'b1;
              b_split_id0_q    <= b_entry.id0;
              b_split_id1_q    <= b_entry.id1;
              b_split_resp_q   <= mst_resp_i.b.resp;
              b_split_user_q   <= mst_resp_i.b.user;
            end else begin
              b_demux_q[mst_resp_i.b.id].valid <= 1'b0;
              b_id_inflight_q[b_entry.id0]     <= 1'b0;
            end
          end

          // -------------------------------------------------------------------
          // W-FIFO, W-Emit Queue & Fast-Path W Tracking
          // -------------------------------------------------------------------
          if (w_fifo_push) begin
            w_fifo_q[w_fifo_wptr_q].data <= slv_req_i.w.data;
            w_fifo_q[w_fifo_wptr_q].strb <= slv_req_i.w.strb;
            w_fifo_q[w_fifo_wptr_q].user <= slv_req_i.w.user;
            w_fifo_wptr_q                <= w_fifo_wptr_q + WBUF_PTR_W'(1);
          end
          if (w_fifo_pop) begin
            w_fifo_rptr_q <= w_fifo_rptr_q + WBUF_PTR_W'(1);
          end
          unique case ({w_fifo_push, w_fifo_pop})
            2'b10:   w_fifo_cnt_q <= w_fifo_cnt_q + (WBUF_PTR_W+1)'(1);
            2'b01:   w_fifo_cnt_q <= w_fifo_cnt_q - (WBUF_PTR_W+1)'(1);
            default: ;
          endcase

          slv_w_owed_cnt_q <= slv_w_owed_cnt_q
                            + (slv_aw_buf_hs ? (10'({2'b0, slv_req_i.aw.len}) + 10'd1) : 10'd0)
                            - (w_fifo_push   ? 10'd1 : 10'd0);

          if (w_emit_push) begin
            w_emit_len_q[w_emit_wptr_q] <= w_emit_push_len;
            w_emit_wptr_q               <= w_emit_wptr_q + W_EMIT_PTR_W'(1);
          end
          if (w_emit_pop) begin
            w_emit_rptr_q     <= w_emit_rptr_q + W_EMIT_PTR_W'(1);
            w_emit_beat_cnt_q <= 8'd0;
          end else if (w_fifo_pop) begin
            w_emit_beat_cnt_q <= w_emit_beat_cnt_q + 8'd1;
          end
          unique case ({w_emit_push, w_emit_pop})
            2'b10:   w_emit_cnt_q <= w_emit_cnt_q + (W_EMIT_PTR_W+1)'(1);
            2'b01:   w_emit_cnt_q <= w_emit_cnt_q - (W_EMIT_PTR_W+1)'(1);
            default: ;
          endcase

          // Fast-path bypass W state tracking
          if (bypass_w_pending_q) begin
            if (w_bypass_hs && slv_req_i.w.last) begin
              bypass_w_pending_q <= 1'b0;
            end
          end else if (aw_fast_bypass) begin
            if (mst_aw_hs) begin
              bypass_w_done_early_q <= 1'b0;
              if (!(w_bypass_hs && slv_req_i.w.last) && !bypass_w_done_early_q) begin
                bypass_w_pending_q <= 1'b1;
              end
            end else if (w_bypass_hs && slv_req_i.w.last) begin
              bypass_w_done_early_q <= 1'b1;
            end
          end

          // -------------------------------------------------------------------
          // AW coalescing FSM
          // -------------------------------------------------------------------
          unique case (w_state_q)
            WST_IDLE: begin
              if (aw_fast_bypass) begin
                if (mst_aw_hs) begin
                  b_demux_q[slv_req_i.aw.id].valid  <= 1'b1;
                  b_demux_q[slv_req_i.aw.id].merged <= 1'b0;
                  b_demux_q[slv_req_i.aw.id].id0    <= slv_req_i.aw.id;
                  b_demux_q[slv_req_i.aw.id].id1    <= '0;
                  b_id_inflight_q[slv_req_i.aw.id]  <= 1'b1;
                end
              end else if (aw_buf_can_accept) begin
                buf_aw0_q.id     <= slv_req_i.aw.id;
                buf_aw0_q.addr   <= slv_req_i.aw.addr;
                buf_aw0_q.len    <= slv_req_i.aw.len;
                buf_aw0_q.size   <= slv_req_i.aw.size;
                buf_aw0_q.burst  <= slv_req_i.aw.burst;
                buf_aw0_q.lock   <= slv_req_i.aw.lock;
                buf_aw0_q.cache  <= slv_req_i.aw.cache;
                buf_aw0_q.prot   <= slv_req_i.aw.prot;
                buf_aw0_q.qos    <= slv_req_i.aw.qos;
                buf_aw0_q.region <= slv_req_i.aw.region;
                buf_aw0_q.atop   <= slv_req_i.aw.atop;
                buf_aw0_q.user   <= slv_req_i.aw.user;
                buf_aw_id1_q     <= '0;
                buf_aw_merged_q  <= 1'b0;
                if (aw_in_is_coalesce_class && !slv_req_i.ar_valid) begin
                  w_state_q    <= WST_HOLD;
                  w_wdog_cnt_q <= AW_WDOG_W'(1);
                end else begin
                  w_state_q    <= WST_SEND;
                  w_wdog_cnt_q <= '0;
                end
              end
            end

            WST_HOLD: begin
              if (slv_req_i.ar_valid || w_fifo_full) begin
                // Immediate flush of pending AW when AR arrives or W-FIFO fills
                w_state_q <= WST_SEND;
              end else if (slv_req_i.aw_valid) begin
                if (aw_can_merge) begin
                  buf_aw0_q.len   <= aw_merged_len;
                  buf_aw_id1_q    <= slv_req_i.aw.id;
                  buf_aw_merged_q <= 1'b1;
                  w_state_q       <= WST_SEND;
                end else begin
                  // Non-mergeable AW arrived: flush pending AW0 immediately
                  w_state_q <= WST_SEND;
                end
              end else if (w_wdog_cnt_q >= AW_WDOG_W'(AW_WATCHDOG_CYCLES)) begin
                // Watchdog expired: flush pending AW0
                w_state_q <= WST_SEND;
              end else begin
                w_wdog_cnt_q <= w_wdog_cnt_q + AW_WDOG_W'(1);
              end
            end

            WST_SEND: begin
              if (mst_aw_hs) begin
                b_demux_q[buf_aw0_q.id].valid  <= 1'b1;
                b_demux_q[buf_aw0_q.id].merged <= buf_aw_merged_q;
                b_demux_q[buf_aw0_q.id].id0    <= buf_aw0_q.id;
                b_demux_q[buf_aw0_q.id].id1    <= buf_aw_id1_q;

                b_id_inflight_q[buf_aw0_q.id]  <= 1'b1;
                if (buf_aw_merged_q) begin
                  b_id_inflight_q[buf_aw_id1_q] <= 1'b1;
                end

                w_state_q <= WST_IDLE;
              end
            end

            default: begin
              w_state_q <= WST_IDLE;
            end
          endcase
        end
      end
    end
  endgenerate

  // pragma translate_off
  final begin
    $display("[axi_burst_merger] ENABLE_COALESCE=%0d WATCHDOG_CYCLES=%0d AW_WATCHDOG_CYCLES=%0d slv_ar_cnt=%0d mst_ar_cnt=%0d merged_ar_cnt=%0d slv_aw_cnt=%0d mst_aw_cnt=%0d merged_aw_cnt=%0d",
             ENABLE_COALESCE, WATCHDOG_CYCLES, AW_WATCHDOG_CYCLES, slv_ar_cnt, mst_ar_cnt, merged_ar_cnt, slv_aw_cnt, mst_aw_cnt, merged_aw_cnt);
  end
  // pragma translate_on

endmodule
