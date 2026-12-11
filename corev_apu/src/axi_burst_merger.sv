// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: AXI4 Opportunistic Read (AR/R) Burst Merger / Coalescer (Phase 1A)
//              Inserted between the CVA6/HPDcache AXI4 master output and the
//              memory interconnect.
//              - ENABLE_COALESCE == 1'b0: 0-cycle combinational pass-through
//                on all AXI4 channels (AW/W/B/AR/R).
//              - ENABLE_COALESCE == 1'b1: AW/W/B pass straight through;
//                opportunistic AR buffer merges up to 2 contiguous INCR read
//                requests matching the parametric ARID/ARCACHE filter within
//                the same 4 KiB page into a single AXI4 INCR burst with
//                configurable WATCHDOG_CYCLES timeout and immediate flush on
//                incoming AW. Non-coalesceable AR requests arriving in ST_IDLE
//                with !id_inflight[id] take a 0-cycle combinational fast-path
//                bypass directly to mst_req_o.ar. An R-channel demux table
//                indexed by mst.r.id transparently splits merged responses
//                back into the two original transactions (id0 then id1).

module axi_burst_merger #(
    parameter bit          ENABLE_COALESCE        = 1'b0,
    parameter int unsigned WATCHDOG_CYCLES        = 3,
    parameter              ARID_COALESCE_MASK     = '0,
    parameter              ARID_COALESCE_MATCH    = '0,
    parameter bit          REQUIRE_FULL_CACHEABLE = 1'b1,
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
    output logic [63:0] merged_ar_cnt_o
);

  localparam logic [1:0] AXI_BURST_INCR = 2'b01;

  // Performance counters (visible in waveforms and exported on ports)
  logic [63:0] slv_ar_cnt;
  logic [63:0] mst_ar_cnt;
  logic [63:0] merged_ar_cnt;

  assign slv_ar_cnt_o    = slv_ar_cnt;
  assign mst_ar_cnt_o    = mst_ar_cnt;
  assign merged_ar_cnt_o = merged_ar_cnt;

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
        end else begin
          if (slv_req_i.ar_valid && slv_resp_o.ar_ready) begin
            slv_ar_cnt <= slv_ar_cnt + 64'd1;
          end
          if (mst_req_o.ar_valid && mst_resp_i.ar_ready) begin
            mst_ar_cnt <= mst_ar_cnt + 64'd1;
          end
        end
      end

    end else begin : gen_coalesce
      localparam int unsigned ID_WIDTH   = $bits(slv_req_i.ar.id);
      localparam int unsigned ADDR_WIDTH = $bits(slv_req_i.ar.addr);
      localparam int unsigned USER_WIDTH = $bits(slv_req_i.ar.user);
      localparam int unsigned NUM_IDS    = 1 << ID_WIDTH;
      localparam int unsigned WDOG_W     = (WATCHDOG_CYCLES > 0) ? $clog2(WATCHDOG_CYCLES + 1) : 1;

      localparam logic [ID_WIDTH-1:0] ID_MASK  = ID_WIDTH'(ARID_COALESCE_MASK);
      localparam logic [ID_WIDTH-1:0] ID_MATCH = ID_WIDTH'(ARID_COALESCE_MATCH);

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

      // -----------------------------------------------------------------------
      // AW / W / B channels: direct pass-through in Phase 1A
      // -----------------------------------------------------------------------
      assign mst_req_o.aw        = slv_req_i.aw;
      assign mst_req_o.aw_valid  = slv_req_i.aw_valid;
      assign slv_resp_o.aw_ready = mst_resp_i.aw_ready;

      assign mst_req_o.w         = slv_req_i.w;
      assign mst_req_o.w_valid   = slv_req_i.w_valid;
      assign slv_resp_o.w_ready  = mst_resp_i.w_ready;

      assign slv_resp_o.b        = mst_resp_i.b;
      assign slv_resp_o.b_valid  = mst_resp_i.b_valid;
      assign mst_req_o.b_ready   = slv_req_i.b_ready;

      // -----------------------------------------------------------------------
      // Helpers: alignment and parametric ARID / ARCACHE coalesce filters
      // -----------------------------------------------------------------------
      function automatic logic is_size_aligned(
          input logic [ADDR_WIDTH-1:0] addr,
          input logic [2:0]            size
      );
        logic [ADDR_WIDTH-1:0] mask;
        mask = (ADDR_WIDTH'(1) << size) - ADDR_WIDTH'(1);
        return ((addr & mask) == '0);
      endfunction

      function automatic logic is_id_coalesce_ok(
          input logic [ID_WIDTH-1:0] id
      );
        return ((id & ID_MASK) == (ID_MATCH & ID_MASK));
      endfunction

      function automatic logic is_cache_coalesce_ok(
          input logic [3:0] cache
      );
        return REQUIRE_FULL_CACHEABLE ? (cache == 4'b1111) : cache[1];
      endfunction

      // -----------------------------------------------------------------------
      // State, AR buffer, watchdog, in-flight bitmap, and R demux table
      // -----------------------------------------------------------------------
      ar_state_e                 state_q;
      ar_buf_t                   buf_ar0_q;
      logic [7:0]                buf_len0_q;
      logic [ID_WIDTH-1:0]       buf_id1_q;
      logic                      buf_merged_q;
      logic [WDOG_W-1:0]         wdog_cnt_q;

      logic [NUM_IDS-1:0]        id_inflight_q;
      demux_entry_t              demux_q [NUM_IDS];

      // -----------------------------------------------------------------------
      // Coalesce classification & fast-path bypass logic
      // -----------------------------------------------------------------------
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

      // Static classification of incoming AR (depends only on slv_req_i.ar and
      // parameters, guaranteeing AXI4 ARVALID/AR payload stability on fast_bypass)
      assign in_bytes0_17  = 17'({9'd0, slv_req_i.ar.len} + 17'd1) << slv_req_i.ar.size;
      assign in_end_off_17 = 17'({5'd0, slv_req_i.ar.addr[11:0]}) + in_bytes0_17;

      assign in_is_coalesce_class = (WATCHDOG_CYCLES > 0)
                                 && is_id_coalesce_ok(slv_req_i.ar.id)
                                 && is_cache_coalesce_ok(slv_req_i.ar.cache)
                                 && (slv_req_i.ar.burst == AXI_BURST_INCR)
                                 && !slv_req_i.ar.lock
                                 && (slv_req_i.ar.len < 8'd255)
                                 && is_size_aligned(slv_req_i.ar.addr, slv_req_i.ar.size)
                                 && (in_end_off_17 < 17'd4096);

      // 0-cycle combinational fast-path bypass in ST_IDLE for non-coalesceable ARs
      assign fast_bypass = (state_q == ST_IDLE)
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
                      && is_id_coalesce_ok(buf_ar0_q.id)
                      && is_id_coalesce_ok(slv_req_i.ar.id)
                      && is_cache_coalesce_ok(buf_ar0_q.cache)
                      && is_cache_coalesce_ok(slv_req_i.ar.cache)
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

      // Master AR issue gating in ST_SEND: ensure demux slot & same-ID ordering
      assign can_issue_mst = !id_inflight_q[buf_ar0_q.id]
                          && (!buf_merged_q || !id_inflight_q[buf_id1_q]);

      // -----------------------------------------------------------------------
      // AR Channel Outputs (0-cycle fast-path muxed with buffered ST_SEND)
      // -----------------------------------------------------------------------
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

      // -----------------------------------------------------------------------
      // R Channel Demux & Response Splitting
      // -----------------------------------------------------------------------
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

      // -----------------------------------------------------------------------
      // Sequential State, Demux Table, In-Flight Tracking & Performance Counters
      // -----------------------------------------------------------------------
      logic slv_ar_hs;
      logic mst_ar_hs;
      logic mst_r_hs;

      assign slv_ar_hs = slv_req_i.ar_valid && slv_resp_o.ar_ready;
      assign mst_ar_hs = mst_req_o.ar_valid && mst_resp_i.ar_ready;
      assign mst_r_hs  = mst_resp_i.r_valid && slv_req_i.r_ready;

      always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
          state_q       <= ST_IDLE;
          buf_ar0_q     <= '0;
          buf_len0_q    <= 8'd0;
          buf_id1_q     <= '0;
          buf_merged_q  <= 1'b0;
          wdog_cnt_q    <= '0;
          id_inflight_q <= '0;
          slv_ar_cnt    <= 64'd0;
          mst_ar_cnt    <= 64'd0;
          merged_ar_cnt <= 64'd0;
          for (int unsigned i = 0; i < NUM_IDS; i++) begin
            demux_q[i] <= '0;
          end
        end else begin
          // Performance counters
          if (slv_ar_hs) begin
            slv_ar_cnt <= slv_ar_cnt + 64'd1;
          end
          if (mst_ar_hs) begin
            mst_ar_cnt <= mst_ar_cnt + 64'd1;
            if ((state_q == ST_SEND) && buf_merged_q) begin
              merged_ar_cnt <= merged_ar_cnt + 64'd1;
            end
          end

          // R-channel completion & beat counter update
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

          // AR coalescing FSM
          unique case (state_q)
            ST_IDLE: begin
              if (fast_bypass) begin
                // 0-cycle fast-path bypass: allocate demux & inflight on handshake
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
                // Immediate flush of pending AR when an AW arrives
                state_q <= ST_SEND;
              end else if (slv_req_i.ar_valid) begin
                if (can_merge) begin
                  buf_ar0_q.len <= merged_len;
                  buf_id1_q     <= slv_req_i.ar.id;
                  buf_merged_q  <= 1'b1;
                  state_q       <= ST_SEND;
                end else begin
                  // Non-mergeable AR arrived: flush pending AR0 immediately; AR1 stays held
                  state_q <= ST_SEND;
                end
              end else if (wdog_cnt_q >= WDOG_W'(WATCHDOG_CYCLES)) begin
                // Watchdog expired: flush pending AR0
                state_q <= ST_SEND;
              end else begin
                wdog_cnt_q <= wdog_cnt_q + WDOG_W'(1);
              end
            end

            ST_SEND: begin
              if (mst_ar_hs) begin
                // Allocate demux entry and mark IDs in-flight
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
        end
      end
    end
  endgenerate

  // pragma translate_off
  final begin
    $display("[axi_burst_merger] ENABLE_COALESCE=%0d WATCHDOG_CYCLES=%0d slv_ar_cnt=%0d mst_ar_cnt=%0d merged_ar_cnt=%0d",
             ENABLE_COALESCE, WATCHDOG_CYCLES, slv_ar_cnt, mst_ar_cnt, merged_ar_cnt);
  end
  // pragma translate_on

endmodule
