// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Non-blocking read-only private vL1D with a 64 B write-combining buffer (WCB). It knows neither the
//              memory protocol nor the host: a bridge (vl1d_axi4_bridge) translates its line reads, line writes
//              and coherence ports. Imports only vlsu_if_pkg.
//
// Architecture:
//   - Read-Only Private vL1D: 16 KiB default (64 sets x 4 ways x 64 B lines),
//     tree-PLRU replacement (any power-of-two way count), 1-cycle hit path at 1 hit/cycle,
//     no dirty bits / silent eviction.
//   - Non-Blocking Refill MSHRs (MSHR_DEPTH=8): full-line refills whose beats may arrive in any order,
//     secondary-miss merging across load TIDs, per-beat error tracking (Fault-Only-First safe). A line that is
//     snooped or stored to while its refill is under way still answers its loads but is not installed (no_install).
//   - Uncacheable / Non-Idempotent Bypass: single-beat reads and writes with zero vL1D allocation; the store
//     response waits for the completion of the write.
//   - 64 B Write-Combining Buffer (WCB_DEPTH=4): byte-granular write coalescing, self-invalidation of the vL1D
//     and of refills under way, strict WCB-to-load RAW guard. An entry stays until the bridge releases it.
//   - 2-entry mem_req skid (REQ_SKID=1) with registered ready: cuts the vlsu_core ->
//     WCB/tag CAM path. All hazard, tag and MSHR lookups happen at the skid output,
//     so a waiting request always observes snoops and drains that preceded its lookup.
//   - Non-stalling Snoop Invalidation Port: 1-cycle invalidation across all ways + refills under way.
//   - Optional next-line prefetch (PREFETCH=1) on a miss and on the first use of a prefetched line, into the cache.

module vl1d_wcb_core
  import vlsu_if_pkg::*;
#(
    parameter int unsigned VL1D_SIZE_BYTES    = 16384,
    parameter int unsigned VL1D_WAYS          = 4,
    parameter int unsigned VL1D_LINE_BYTES    = 64,
    parameter int unsigned SECTOR_BYTES       = 16,   // granularity of wr_sectors_o
    parameter int unsigned MSHR_DEPTH         = 8,
    parameter int unsigned WCB_DEPTH          = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC = 96,   // idle cycles before a partial line drains (<= 255)
    parameter int unsigned WCB_FULL_FLUSH_CYC = 8,    // the same while no WCB entry is free
    parameter int unsigned ADDR_W             = VLSU_ADDR_W,
    parameter int unsigned DATA_W             = VLSU_DATA_W,
    parameter int unsigned TID_W              = VLSU_TID_W,
    parameter bit          REQ_SKID           = 1'b1, // 1 = 2-entry registered mem_req skid, 0 = combinational
    parameter bit          PREFETCH           = 1'b1, // 1 = next-line prefetch
    // Ordinary memory, in whole 4 KiB pages: nothing outside is prefetched, because a read there can have side effects
    parameter logic [63:0] PF_REGION_BASE     = 64'h8000_0000,
    parameter logic [63:0] PF_REGION_LENGTH   = 64'h4000_0000,
    parameter type         mem_req_t          = vlsu_mem_req_t,
    parameter type         mem_rsp_t          = vlsu_mem_rsp_t,
    // Derived, do not override
    localparam int unsigned WORDS_PER_LINE    = VL1D_LINE_BYTES / (DATA_W / 8),              // 8
    localparam int unsigned WORD_OFF_W        = $clog2(WORDS_PER_LINE),                      // 3
    localparam int unsigned SECTORS           = VL1D_LINE_BYTES / SECTOR_BYTES,              // 4
    localparam int unsigned MSHR_IDX_W        = (MSHR_DEPTH > 1) ? $clog2(MSHR_DEPTH) : 1,   // 3
    localparam int unsigned WR_ID_W           = $clog2(WCB_DEPTH + 1)  // WCB entries, then the uncached store
) (
    input  logic                              clk_i,
    input  logic                              rst_ni,

    // -------------------------------------------------------------------------
    // 1. VLSU side
    // -------------------------------------------------------------------------
    input  logic                              mem_req_valid_i,
    output logic                              mem_req_ready_o,
    input  mem_req_t                          mem_req_i,

    output logic                              mem_rsp_valid_o,
    input  logic                              mem_rsp_ready_i,
    output mem_rsp_t                          mem_rsp_o,

    // -------------------------------------------------------------------------
    // 2. Memory side: reads
    // -------------------------------------------------------------------------
    // Held until accepted. Uncached: one beat of rd_req_size_o at the exact address; else a full line.
    output logic                              rd_req_valid_o,
    input  logic                              rd_req_ready_i,
    output logic [MSHR_IDX_W-1:0]             rd_req_id_o,
    output logic [ADDR_W-1:0]                 rd_req_addr_o,
    output logic                              rd_req_uncached_o,
    output logic [2:0]                        rd_req_size_o,

    // Always taken. The beats of a line may come in any order (rd_rsp_beat_i is the position in the line, 0 for
    // an uncached read) and mixed with other IDs; rd_rsp_last_i marks the final one of its ID.
    input  logic                              rd_rsp_valid_i,
    input  logic [MSHR_IDX_W-1:0]             rd_rsp_id_i,
    input  logic [WORD_OFF_W-1:0]             rd_rsp_beat_i,
    input  logic [DATA_W-1:0]                 rd_rsp_data_i,
    input  logic                              rd_rsp_err_i,
    input  logic                              rd_rsp_last_i,

    // -------------------------------------------------------------------------
    // 3. Memory side: writes
    // -------------------------------------------------------------------------
    // The offered ID may change, and valid may drop, until the cycle in which ready is high
    output logic                              wr_req_valid_o,
    input  logic                              wr_req_ready_i,
    output logic [WR_ID_W-1:0]                wr_req_id_o,

    // Combinational read port of the accepted writes, usable from wr_req until wr_data_done_i
    input  logic [WR_ID_W-1:0]                wr_rd_id_i,
    input  logic [WORD_OFF_W-1:0]             wr_rd_beat_i,
    output logic [ADDR_W-1:0]                 wr_rd_addr_o,
    output logic [2:0]                        wr_rd_size_o,       // uncached store only
    output logic [DATA_W-1:0]                 wr_rd_data_o,
    output logic [DATA_W/8-1:0]               wr_rd_strb_o,

    // Three separate points in the life of a write, in this order (wr_cmpl_i and wr_release_i may coincide):
    input  logic                              wr_data_done_i,     // address and data are taken
    input  logic [WR_ID_W-1:0]                wr_data_done_id_i,
    input  logic                              wr_cmpl_i,          // globally visible: loads and scalar stores may go on
    input  logic [WR_ID_W-1:0]                wr_cmpl_id_i,
    input  logic                              wr_cmpl_err_i,
    input  logic [WCB_DEPTH-1:0]              wr_release_i,       // the WCB entry may be used again

    // What the bridge needs to clean up other caches between wr_cmpl and wr_release
    output logic [WCB_DEPTH-1:0][SECTORS-1:0] wr_sectors_o,       // written sectors
    input  logic [WR_ID_W-1:0]                wr_inval_id_i,
    output logic [ADDR_W-1:0]                 wr_inval_addr_o,
    input  logic                              uc_wr_credit_i,     // the bridge can take one more uncached store

    // -------------------------------------------------------------------------
    // 4. Coherence & ordering
    // -------------------------------------------------------------------------
    // Another agent has written this line. The response comes once no later lookup can return the old data; there
    // is nothing else to report, because the vL1D holds only clean lines. Ready depends on the response channel
    // alone, never on the progress of own requests, so a snoop cannot deadlock against a refill or a write.
    input  logic                              snp_req_valid_i,
    output logic                              snp_req_ready_o,
    input  logic [ADDR_W-1:0]                 snp_req_addr_i,
    output logic                              snp_rsp_valid_o,
    input  logic                              snp_rsp_ready_i,

    input  logic                              drain_i,            // write out all WCB lines now

    // No accepted store of another agent is still on its way to memory. Such a store may have sent its snoop already,
    // so nothing would remove an old line that a prefetch reads now. Demand loads are held back by the VLSU itself.
    input  logic                              pf_allow_i,

    // Oldest retired store / AMO that another agent still holds back. It must not reach memory before older vector
    // data of the same line: conflict stays high until wr_cmpl_i of that line, and the line is drained at once.
    // Combinational on purpose, and compared even while valid is low: a store can leave in the cycle it retires.
    input  logic                              ext_st_valid_i,
    input  logic [ADDR_W-1:0]                 ext_st_addr_i,
    output logic                              ext_st_conflict_o,

    output logic                              busy_o,             // a store has not been released yet

    // -------------------------------------------------------------------------
    // 5. Performance counters
    // -------------------------------------------------------------------------
    output logic [63:0]                       cnt_rd_hit_o,
    output logic [63:0]                       cnt_rd_miss_o,
    output logic [63:0]                       cnt_rd_merge_o,
    output logic [63:0]                       cnt_snoop_inval_o,
    output logic [63:0]                       cnt_no_install_o,
    output logic [63:0]                       cnt_wcb_flush_o
);

  // ---------------------------------------------------------------------------
  // 0. mem_req Skid Buffer (FIFO order, 1 req/cycle, registered ready)
  //    skid_* is the request seen by every lookup below. A store waiting here is
  //    still tracked by vlsu_core's st_inflight_q, so vlsu_st_pending_o stays high.
  // ---------------------------------------------------------------------------
  logic     skid_valid;
  logic     skid_ready;
  mem_req_t skid_req;
  /* verilator lint_off UNUSEDSIGNAL */
  logic     skid_has_store; // probed by the testbench skid_store -> vlsu_st_pending assertion
  /* verilator lint_on UNUSEDSIGNAL */

  if (REQ_SKID) begin : gen_req_skid
    logic     head_valid_q, spill_valid_q;
    mem_req_t head_q, spill_q;

    assign mem_req_ready_o = !spill_valid_q;
    assign skid_valid      = head_valid_q;
    assign skid_req        = head_q;
    assign skid_has_store  = (head_valid_q  && (head_q.op  == VLSU_MEM_OP_STORE)) ||
                             (spill_valid_q && (spill_q.op == VLSU_MEM_OP_STORE));

    always_ff @(posedge clk_i) begin
      if (!rst_ni) begin
        head_valid_q  <= 1'b0;
        spill_valid_q <= 1'b0;
      end else if (!head_valid_q || skid_ready) begin
        head_valid_q  <= spill_valid_q || mem_req_valid_i;
        spill_valid_q <= 1'b0;
      end else if (mem_req_valid_i) begin
        spill_valid_q <= 1'b1;
      end
    end

    // Reset-free payload
    always_ff @(posedge clk_i) begin
      if (!head_valid_q || skid_ready) head_q <= spill_valid_q ? spill_q : mem_req_i;
      if (!spill_valid_q) spill_q <= mem_req_i;
    end

`ifndef SYNTHESIS
    // Reference FIFO: checks order, loss and duplication across the skid
    mem_req_t ref_q[$];
    always @(posedge clk_i) begin
      if (!rst_ni) begin
        ref_q.delete();
      end else begin
        if (skid_valid && skid_ready) begin
          a_skid_fifo_order : assert (ref_q.size() != 0 && ref_q[0] == skid_req)
          else $error("[vl1d_skid] FIFO order / payload mismatch at skid output");
          if (ref_q.size() != 0) void'(ref_q.pop_front());
        end
        if (mem_req_valid_i && mem_req_ready_o) ref_q.push_back(mem_req_i);
      end
    end

    // A stalled request must hold valid and payload until accepted
    a_skid_stable : assert property (@(posedge clk_i) disable iff (!rst_ni)
        (skid_valid && !skid_ready) |=> (skid_valid && $stable(skid_req)))
    else $error("[vl1d_skid] stalled request changed");
    a_skid_no_spill_without_head : assert property (@(posedge clk_i) disable iff (!rst_ni)
        spill_valid_q |-> head_valid_q)
    else $error("[vl1d_skid] spill occupied without head");
`endif
  end else begin : gen_no_req_skid
    assign mem_req_ready_o = skid_ready;
    assign skid_valid      = mem_req_valid_i;
    assign skid_req        = mem_req_i;
    assign skid_has_store  = 1'b0;
  end

  // ---------------------------------------------------------------------------
  // Derived Geometry Constants
  // ---------------------------------------------------------------------------
  localparam int unsigned BE_W           = DATA_W / 8;                       // 8
  localparam int unsigned WORD_BYTES_W   = $clog2(BE_W);                     // 3
  localparam int unsigned BYTE_OFF_W     = $clog2(VL1D_LINE_BYTES);          // 6
  localparam int unsigned NUM_SETS       = VL1D_SIZE_BYTES / (VL1D_WAYS * VL1D_LINE_BYTES); // 64
  localparam int unsigned SET_W          = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;           // 6
  localparam int unsigned WAY_W          = (VL1D_WAYS > 1) ? $clog2(VL1D_WAYS) : 1;         // 2
  localparam int unsigned LINE_ADDR_W    = ADDR_W - BYTE_OFF_W;              // 50
  localparam int unsigned TAG_W          = LINE_ADDR_W - SET_W;              // 44
  localparam int unsigned MAX_TIDS       = (1 << TID_W);                     // 16
  localparam int unsigned WCB_IDX_W      = (WCB_DEPTH > 1) ? $clog2(WCB_DEPTH) : 1;
  localparam int unsigned ST_RSP_DEPTH   = 8;
  localparam int unsigned ST_RSP_PTR_W   = $clog2(ST_RSP_DEPTH);

  localparam logic [WR_ID_W-1:0] UC_WR_ID = WR_ID_W'(WCB_DEPTH);

  // ---------------------------------------------------------------------------
  // 1. Read-Only Private vL1D Tag, Data & PLRU Arrays
  //    Vivado OOC synthesis note:
  //      - data_ram (16 KiB = 256 x 512b) uses a dedicated reset-free SDP BRAM
  //        template (* ram_style = "block" *) -> infers 8 x RAMB36E1 instead of
  //        131,072 FFs.
  //      - tag_ram (64 x 44b per way) uses dedicated reset-free 1D distributed
  //        RAM (* ram_style = "distributed" *) -> infers RAM64M instead of 11k FFs.
  // ---------------------------------------------------------------------------
  localparam int unsigned DATA_RAM_DEPTH = NUM_SETS * VL1D_WAYS;      // 256
  localparam int unsigned DATA_RAM_W     = WORDS_PER_LINE * DATA_W;   // 512
  localparam int unsigned DATA_ADDR_W    = $clog2(DATA_RAM_DEPTH);    // 8

`ifndef SYNTHESIS
  initial begin
    a_ways_pow2 : assert ((VL1D_WAYS > 0) && ((VL1D_WAYS & (VL1D_WAYS - 1)) == 0))
    else $fatal(1, "[vl1d] VL1D_WAYS must be a power of two");
  end
`endif

  logic [NUM_SETS-1:0][VL1D_WAYS-1:0] valid_q;

  // Combinational install controls (computed in section 6D, consumed by BRAM/LUTRAM)
  logic                  vl1d_install_en;
  logic [SET_W-1:0]      vl1d_install_set;
  logic [WAY_W-1:0]      vl1d_install_way;
  logic [TAG_W-1:0]      vl1d_install_tag;
  logic [DATA_RAM_W-1:0] vl1d_install_line;

  (* ram_style = "block" *)
  logic [DATA_RAM_W-1:0] data_ram [0:DATA_RAM_DEPTH-1];
  logic [DATA_RAM_W-1:0] hit_line_q;
  logic [WORD_OFF_W-1:0] hit_woff_q;

  // ---------------------------------------------------------------------------
  // 2. Non-Blocking Refill MSHRs (Cacheable 64 B Bursts + Uncacheable Bypass)
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    MSHR_FREE      = 2'd0,
    MSHR_SEND_REQ  = 2'd1,
    MSHR_REFILL    = 2'd2,
    MSHR_DRAIN_RSP = 2'd3
  } mshr_state_e;

  typedef struct packed {
    mshr_state_e               state;
    logic                      is_uncached;
    logic                      no_install;
    logic [LINE_ADDR_W-1:0]    line_addr;
    logic [ADDR_W-1:0]         exact_addr;
    logic [2:0]                exact_size;
    logic [WORDS_PER_LINE-1:0] err_mask;
    logic [MAX_TIDS-1:0]       waiter_mask;
  } mshr_entry_t;

  mshr_entry_t                        mshr_q      [MSHR_DEPTH];
  logic [DATA_W-1:0]                  mshr_data_q [MSHR_DEPTH][WORDS_PER_LINE];
  logic [MAX_TIDS-1:0][WORD_OFF_W-1:0] tid_woff_q;

  // Read request latch (holds the request until the bridge accepts it)
  logic                  rd_active_q;
  logic [MSHR_IDX_W-1:0] rd_idx_q;

  // ---------------------------------------------------------------------------
  // 3. 64 B Write-Combining Buffer (WCB) + Uncacheable Store Bypass Tracker
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    WCB_FREE       = 3'd0,
    WCB_OPEN       = 3'd1,
    WCB_DRAIN      = 3'd2,
    WCB_WAIT_CMPL  = 3'd3,
    WCB_RELEASE    = 3'd4   // complete; the bridge still needs line_addr
  } wcb_state_e;

  typedef struct packed {
    wcb_state_e                  state;
    logic [LINE_ADDR_W-1:0]      line_addr;
    logic [SECTORS-1:0]   sectors;       // written sectors
    logic [7:0]                  idle_cnt;
    logic                        force_drain;
    logic [WORDS_PER_LINE-1:0]   word_touched;
  } wcb_entry_t;

  wcb_entry_t      wcb_q      [WCB_DEPTH];
  logic [DATA_W-1:0] wcb_data_q [WCB_DEPTH][WORDS_PER_LINE];
  logic [BE_W-1:0]   wcb_strb_q [WCB_DEPTH][WORDS_PER_LINE];
  logic [WCB_IDX_W-1:0] wcb_rr_q;

  // Uncacheable / ordered single-beat store tracker
  typedef enum logic [2:0] {
    UC_ST_IDLE      = 3'd0,
    UC_ST_SEND      = 3'd1,  // offered to the bridge
    UC_ST_ISSUED    = 3'd2,  // accepted, address or data not taken yet
    UC_ST_WAIT_CMPL = 3'd3,
    UC_ST_RSP       = 3'd4
  } uc_st_state_e;

  uc_st_state_e        uc_st_state_q;
  logic [ADDR_W-1:0]   uc_st_addr_q;
  logic [2:0]          uc_st_size_q;
  logic [BE_W-1:0]     uc_st_be_q;
  logic [DATA_W-1:0]   uc_st_wdata_q;
  logic [TID_W-1:0]    uc_st_tid_q;
  logic                uc_st_err_q;

  // ---------------------------------------------------------------------------
  // 4. Response FIFOs
  // ---------------------------------------------------------------------------
  // 1-cycle cacheable load hit response metadata (rdata comes from BRAM hit_line_q)
  logic             hit_rsp_valid_q;
  logic [TID_W-1:0] hit_rsp_tid_q;

  // Posted cacheable store response FIFO (returns TID immediately on WCB accept)
  logic [ST_RSP_DEPTH-1:0][TID_W-1:0] st_rsp_fifo_q;
  logic [ST_RSP_PTR_W-1:0] st_rsp_wptr_q;
  logic [ST_RSP_PTR_W-1:0] st_rsp_rptr_q;
  logic [ST_RSP_PTR_W:0]   st_rsp_cnt_q;

  // Performance counters
  logic [63:0] cnt_rd_hit_q;
  logic [63:0] cnt_rd_miss_q;
  logic [63:0] cnt_rd_merge_q;
  logic [63:0] cnt_snoop_inval_q;
  logic [63:0] cnt_no_install_q;
  logic [63:0] cnt_wcb_flush_q;

  assign cnt_rd_hit_o      = cnt_rd_hit_q;
  assign cnt_rd_miss_o     = cnt_rd_miss_q;
  assign cnt_rd_merge_o    = cnt_rd_merge_q;
  assign cnt_snoop_inval_o = cnt_snoop_inval_q;
  assign cnt_no_install_o = cnt_no_install_q;
  assign cnt_wcb_flush_o   = cnt_wcb_flush_q;

  // ---------------------------------------------------------------------------
  // 5. Combinational Request Decode, Tag Lookup & Hazard Checks
  // ---------------------------------------------------------------------------
  logic                   req_is_load;
  logic                   req_is_store;
  logic                   req_is_cacheable;
  logic [ADDR_W-1:0]      req_addr;
  logic [LINE_ADDR_W-1:0] req_line;
  logic [SET_W-1:0]       req_set;
  logic [TAG_W-1:0]       req_tag;
  logic [WORD_OFF_W-1:0]  req_woff;
  logic [TID_W-1:0]       req_tid;

  assign req_is_load      = skid_valid && (skid_req.op == VLSU_MEM_OP_LOAD);
  assign req_is_store     = skid_valid && (skid_req.op == VLSU_MEM_OP_STORE);
  assign req_is_cacheable = skid_req.cacheable && skid_req.idempotent;
  assign req_addr         = skid_req.addr[ADDR_W-1:0];
  assign req_line         = req_addr[ADDR_W-1:BYTE_OFF_W];
  assign req_set          = req_addr[BYTE_OFF_W +: SET_W];
  assign req_tag          = req_addr[BYTE_OFF_W + SET_W +: TAG_W];
  assign req_woff         = req_addr[WORD_BYTES_W +: WORD_OFF_W];
  assign req_tid          = skid_req.tid[TID_W-1:0];

  // Snoop handshake: the lookup takes one cycle, the response follows in the next
  logic snoop_fire;
  logic snp_rsp_valid_q;
  assign snp_req_ready_o = !snp_rsp_valid_q || snp_rsp_ready_i;
  assign snp_rsp_valid_o = snp_rsp_valid_q;
  assign snoop_fire      = snp_req_valid_i && snp_req_ready_o;
  always_ff @(posedge clk_i) begin
    if (!rst_ni)              snp_rsp_valid_q <= 1'b0;
    else if (snp_req_ready_o) snp_rsp_valid_q <= snp_req_valid_i;
  end

  // Snoop address decomposition (sub-line offset bits intentionally ignored for 64 B invalidation)
  logic [LINE_ADDR_W-1:0] snoop_line;
  assign snoop_line = snp_req_addr_i[ADDR_W-1:BYTE_OFF_W];

  // Second lookup port of the tags: a snoop, or the waiting prefetch in a cycle without one
  logic                   pf_req_q;
  logic [LINE_ADDR_W-1:0] pf_line_q;
  logic [LINE_ADDR_W-1:0] probe_line;
  logic [SET_W-1:0]       probe_set;
  logic [TAG_W-1:0]       probe_tag;
  assign probe_line = (PREFETCH && !snp_req_valid_i) ? pf_line_q : snoop_line;
  assign probe_set  = probe_line[SET_W-1:0];
  assign probe_tag  = probe_line[SET_W +: TAG_W];

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_subline_bits;
  assign unused_subline_bits = &{1'b0, snp_req_addr_i[BYTE_OFF_W-1:0],
                                 ext_st_addr_i[BYTE_OFF_W-1:0], skid_req.bufferable};
  /* verilator lint_on UNUSEDSIGNAL */

  // Per-way 1D distributed tag RAM (2 async read ports, 1 reset-free sync write port)
  logic [TAG_W-1:0] req_way_tag   [VL1D_WAYS];
  logic [TAG_W-1:0] probe_way_tag [VL1D_WAYS];
  for (genvar w = 0; w < VL1D_WAYS; w++) begin : gen_tag_way
    (* ram_style = "distributed" *)
    logic [TAG_W-1:0] tag_ram [0:NUM_SETS-1];
    always_ff @(posedge clk_i) begin
      if (vl1d_install_en && (vl1d_install_way == WAY_W'(w))) begin
        tag_ram[vl1d_install_set] <= vl1d_install_tag;
      end
    end
    assign req_way_tag[w]   = tag_ram[req_set];
    assign probe_way_tag[w] = tag_ram[probe_set];
  end

  // vL1D tag lookup for incoming request
  logic               vl1d_hit;
  logic [WAY_W-1:0]   vl1d_hit_way;
  always_comb begin
    vl1d_hit     = 1'b0;
    vl1d_hit_way = '0;
    for (int unsigned w = 0; w < VL1D_WAYS; w++) begin
      if (valid_q[req_set][w] && (req_way_tag[w] == req_tag)) begin
        vl1d_hit     = 1'b1;
        vl1d_hit_way = WAY_W'(w);
      end
    end
  end

  // vL1D tag lookup for a snoop invalidation or a prefetch
  logic               probe_hit;
  logic [WAY_W-1:0]   probe_way;
  always_comb begin
    probe_hit = 1'b0;
    probe_way = '0;
    for (int unsigned w = 0; w < VL1D_WAYS; w++) begin
      if (valid_q[probe_set][w] && (probe_way_tag[w] == probe_tag)) begin
        probe_hit = 1'b1;
        probe_way = WAY_W'(w);
      end
    end
  end

  // MSHR lookup for incoming load
  logic                  mshr_has_free;
  logic [MSHR_IDX_W-1:0] mshr_free_idx;
  logic                  mshr_merge_hit;
  logic [MSHR_IDX_W-1:0] mshr_merge_idx;
  logic                  mshr_line_hazard; // no_install or draining MSHR on same line
  always_comb begin
    mshr_has_free    = 1'b0;
    mshr_free_idx    = '0;
    mshr_merge_hit   = 1'b0;
    mshr_merge_idx   = '0;
    mshr_line_hazard = 1'b0;
    for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
      if (mshr_q[m].state == MSHR_FREE) begin
        if (!mshr_has_free) begin
          mshr_has_free = 1'b1;
          mshr_free_idx = MSHR_IDX_W'(m);
        end
      end else if (!mshr_q[m].is_uncached && (mshr_q[m].line_addr == req_line)) begin
        if (((mshr_q[m].state == MSHR_SEND_REQ) || (mshr_q[m].state == MSHR_REFILL)) &&
            !mshr_q[m].no_install &&
            !(snoop_fire && (snoop_line == req_line))) begin
          mshr_merge_hit = 1'b1;
          mshr_merge_idx = MSHR_IDX_W'(m);
        end else begin
          mshr_line_hazard = 1'b1;
        end
      end
    end
  end

  // WCB lookup for incoming load / store
  logic                 wcb_has_free;
  logic [WCB_IDX_W-1:0] wcb_free_idx;
  logic                 wcb_open_hit;
  logic [WCB_IDX_W-1:0] wcb_open_idx;
  logic                 wcb_any_hit;      // any WCB entry before completion matches req_line
  logic                 wcb_draining_hit; // WCB_DRAIN or WCB_WAIT_CMPL matches req_line
  logic                 wcb_any_active;   // any WCB entry before completion (for UC load ordering)
  logic                 wcb_has_open;
  logic [WCB_IDX_W-1:0] wcb_evict_idx;
  always_comb begin
    wcb_has_free     = 1'b0;
    wcb_free_idx     = '0;
    wcb_open_hit     = 1'b0;
    wcb_open_idx     = '0;
    wcb_any_hit      = 1'b0;
    wcb_draining_hit = 1'b0;
    wcb_any_active   = 1'b0;
    wcb_has_open     = 1'b0;
    wcb_evict_idx    = '0;
    for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
      automatic logic [WCB_IDX_W-1:0] idx = wcb_rr_q + WCB_IDX_W'(i);
      if (wcb_q[idx].state == WCB_FREE) begin
        if (!wcb_has_free) begin
          wcb_has_free = 1'b1;
          wcb_free_idx = idx;
        end
      end else begin
        if (wcb_q[idx].state != WCB_RELEASE) begin
          wcb_any_active = 1'b1;
          if (wcb_q[idx].line_addr == req_line) begin
            wcb_any_hit = 1'b1;
            if (wcb_q[idx].state == WCB_OPEN) begin
              wcb_open_hit = 1'b1;
              wcb_open_idx = idx;
            end else begin
              wcb_draining_hit = 1'b1;
            end
          end
        end
        if (wcb_q[idx].state == WCB_OPEN && !wcb_has_open) begin
          wcb_has_open  = 1'b1;
          wcb_evict_idx = idx;
        end
      end
    end
  end

  // Retired store / AMO of another agent against vector data that is not globally visible yet
  logic [WCB_DEPTH-1:0]   ext_st_wcb_match;
  logic [LINE_ADDR_W-1:0] ext_st_line;
  assign ext_st_line = ext_st_addr_i[ADDR_W-1:BYTE_OFF_W];
  for (genvar i = 0; i < WCB_DEPTH; i++) begin : gen_ext_st_match
    assign ext_st_wcb_match[i] = (wcb_q[i].state inside {WCB_OPEN, WCB_DRAIN, WCB_WAIT_CMPL}) &&
                                  (wcb_q[i].line_addr == ext_st_line);
  end
  assign ext_st_conflict_o = (|ext_st_wcb_match) ||
                              ((uc_st_state_q inside {UC_ST_SEND, UC_ST_ISSUED, UC_ST_WAIT_CMPL}) &&
                               (uc_st_addr_q[ADDR_W-1:BYTE_OFF_W] == ext_st_line));

  // Same-line UC store hazard check
  logic uc_st_line_hit;
  logic uc_st_busy;
  assign uc_st_busy     = (uc_st_state_q != UC_ST_IDLE);
  assign uc_st_line_hit = (uc_st_state_q inside {UC_ST_SEND, UC_ST_ISSUED, UC_ST_WAIT_CMPL}) &&
                          (uc_st_addr_q[ADDR_W-1:BYTE_OFF_W] == req_line);

  // Same-cycle snoop collision with incoming request
  logic snoop_req_same_line;
  assign snoop_req_same_line = snoop_fire && (snoop_line == req_line);

  // Response channel readiness & acceptance decisions
  logic st_rsp_full;
  assign st_rsp_full = (st_rsp_cnt_q == (ST_RSP_PTR_W+1)'(ST_RSP_DEPTH));

  // The hit register is free, or its response leaves this cycle. Lookup and acceptance stay in
  // one cycle, so back-to-back hits open no window in which a snoop or store could be missed.
  logic hit_slot_ready;

  logic load_hit_fire;
  logic load_merge_fire;
  logic load_miss_fire;
  logic load_uc_fire;
  logic store_wcb_fire;
  logic store_uc_fire;

  always_comb begin
    skid_ready = 1'b0;
    load_hit_fire   = 1'b0;
    load_merge_fire = 1'b0;
    load_miss_fire  = 1'b0;
    load_uc_fire    = 1'b0;
    store_wcb_fire  = 1'b0;
    store_uc_fire   = 1'b0;

    if (req_is_load) begin
      if (req_is_cacheable) begin
        // Block on WCB/UC-store RAW hazard, same-cycle snoop on same line, or a no_install/draining MSHR
        if (!wcb_any_hit && !uc_st_line_hit && !snoop_req_same_line && !mshr_line_hazard) begin
          if (vl1d_hit) begin
            // 1-cycle cache hit (only stall if the previous hit response cannot leave this cycle)
            if (hit_slot_ready) begin
              skid_ready = 1'b1;
              load_hit_fire   = 1'b1;
            end
          end else if (mshr_merge_hit) begin
            skid_ready = 1'b1;
            load_merge_fire = 1'b1;
          end else if (mshr_has_free) begin
            skid_ready = 1'b1;
            load_miss_fire  = 1'b1;
          end
        end
      end else begin
        // Uncacheable / ordered load bypass: drain prior writes first, then allocate dedicated MSHR
        if (!wcb_any_active && !uc_st_busy && mshr_has_free) begin
          skid_ready = 1'b1;
          load_uc_fire    = 1'b1;
        end
      end
    end else if (req_is_store) begin
      if (req_is_cacheable) begin
        // Cacheable store into WCB (stall if same line currently draining, UC store on same line, or WCB/rsp full)
        if (!wcb_draining_hit && !uc_st_line_hit && !st_rsp_full && (wcb_open_hit || wcb_has_free)) begin
          skid_ready = 1'b1;
          store_wcb_fire  = 1'b1;
        end
      end else begin
        // Uncacheable / ordered store bypass: drain matching WCB line first, ensure the bridge can take its side effects
        if (!wcb_any_hit && !uc_st_busy && uc_wr_credit_i) begin
          skid_ready = 1'b1;
          store_uc_fire   = 1'b1;
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // 6. Response Channel Arbitration (mem_rsp_o)
  //    Priority: uc_st_rsp > mshr_drain_rsp > st_rsp_fifo > hit_rsp_valid_q
  // ---------------------------------------------------------------------------
  logic                  mshr_drain_found;
  logic [MSHR_IDX_W-1:0] mshr_drain_idx;
  logic                  mshr_waiter_found;
  logic [TID_W-1:0]      mshr_waiter_tid;

  always_comb begin
    mshr_drain_found  = 1'b0;
    mshr_drain_idx    = '0;
    mshr_waiter_found = 1'b0;
    mshr_waiter_tid   = '0;
    for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
      if (!mshr_drain_found && (mshr_q[m].state == MSHR_DRAIN_RSP)) begin
        mshr_drain_found = 1'b1;
        mshr_drain_idx   = MSHR_IDX_W'(m);
      end
    end
    if (mshr_drain_found) begin
      for (int unsigned t = 0; t < MAX_TIDS; t++) begin
        if (!mshr_waiter_found && mshr_q[mshr_drain_idx].waiter_mask[t]) begin
          mshr_waiter_found = 1'b1;
          mshr_waiter_tid   = TID_W'(t);
        end
      end
    end
  end

  logic st_rsp_nonempty;
  assign st_rsp_nonempty = (st_rsp_cnt_q != '0);

  logic rsp_sel_uc_st;
  logic rsp_sel_mshr;
  logic rsp_sel_st_fifo;
  logic rsp_sel_hit;

  assign rsp_sel_uc_st   = (uc_st_state_q == UC_ST_RSP);
  assign rsp_sel_mshr    = !rsp_sel_uc_st && mshr_drain_found && mshr_waiter_found;
  assign rsp_sel_st_fifo = !rsp_sel_uc_st && !rsp_sel_mshr && st_rsp_nonempty;
  assign rsp_sel_hit     = !rsp_sel_uc_st && !rsp_sel_mshr && !rsp_sel_st_fifo && hit_rsp_valid_q;

  assign mem_rsp_valid_o = rsp_sel_uc_st || rsp_sel_mshr || rsp_sel_st_fifo || rsp_sel_hit;

  always_comb begin
    automatic logic [WORD_OFF_W-1:0] woff_sel = '0;
    mem_rsp_o = '0;
    if (rsp_sel_uc_st) begin
      mem_rsp_o.tid     = VLSU_TID_W'(uc_st_tid_q);
      mem_rsp_o.rdata   = '0;
      mem_rsp_o.error   = uc_st_err_q;
      mem_rsp_o.aborted = 1'b0;
    end else if (rsp_sel_mshr) begin
      woff_sel          = mshr_q[mshr_drain_idx].is_uncached ? '0 : tid_woff_q[mshr_waiter_tid];
      mem_rsp_o.tid     = VLSU_TID_W'(mshr_waiter_tid);
      mem_rsp_o.rdata   = VLSU_DATA_W'(mshr_data_q[mshr_drain_idx][woff_sel]);
      mem_rsp_o.error   = mshr_q[mshr_drain_idx].err_mask[woff_sel];
      mem_rsp_o.aborted = 1'b0;
    end else if (rsp_sel_st_fifo) begin
      mem_rsp_o.tid     = VLSU_TID_W'(st_rsp_fifo_q[st_rsp_rptr_q]);
      mem_rsp_o.rdata   = '0;
      mem_rsp_o.error   = 1'b0;
      mem_rsp_o.aborted = 1'b0;
    end else if (rsp_sel_hit) begin
      mem_rsp_o.tid     = VLSU_TID_W'(hit_rsp_tid_q);
      mem_rsp_o.rdata   = VLSU_DATA_W'(hit_line_q[hit_woff_q * DATA_W +: DATA_W]);
      mem_rsp_o.error   = 1'b0;
      mem_rsp_o.aborted = 1'b0;
    end
  end

  logic mem_rsp_hs;
  assign mem_rsp_hs     = mem_rsp_valid_o && mem_rsp_ready_i;
  assign hit_slot_ready = !hit_rsp_valid_q || (rsp_sel_hit && mem_rsp_ready_i);

`ifndef SYNTHESIS
  // A hit that lost arbitration (or met a stalled consumer) keeps its TID, word and BRAM line
  a_hit_rsp_hold : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (hit_rsp_valid_q && !(rsp_sel_hit && mem_rsp_ready_i)) |=>
      (hit_rsp_valid_q && $stable(hit_rsp_tid_q) && $stable(hit_woff_q) && $stable(hit_line_q)))
  else $error("[vl1d_hit] pending hit response overwritten");
  // No lookup may hit on a line that is being invalidated in the same cycle
  a_hit_no_snoop : assert property (@(posedge clk_i) disable iff (!rst_ni)
      load_hit_fire |-> !(snoop_fire && (snoop_line == req_line)))
  else $error("[vl1d_hit] hit accepted during a snoop of the same line");
`endif

  // ---------------------------------------------------------------------------
  // 6B. Next-Line Prefetch
  //     A miss, or the first use of a prefetched line, asks for the next line of the same 4 KiB page. One request
  //     waits at a time and a newer one replaces it. It looks up the cache, the MSHRs and the WCB, and then takes
  //     an MSHR without a waiter; the line goes into the cache like any other refill.
  // ---------------------------------------------------------------------------
  logic pf_alloc;  // the waiting request takes an MSHR

  if (PREFETCH) begin : gen_prefetch
    localparam int unsigned PF_RESERVE  = 2;  // MSHRs that stay free for loads
    localparam int unsigned PF_STREAMS  = 4;  // access streams that are followed at the same time
    localparam int unsigned PAGE_LINE_W = 12 - BYTE_OFF_W;
    localparam int unsigned STREAM_W    = $clog2(PF_STREAMS);

`ifndef SYNTHESIS
    initial begin
      a_pf_region_pages : assert ((PF_REGION_BASE[11:0] == '0) && (PF_REGION_LENGTH[11:0] == '0))
      else $fatal(1, "[vl1d_pf] the prefetch region must consist of whole 4 KiB pages");
    end
`endif

    // Stream table: the last prefetched line of each stream, until a load uses it
    logic [PF_STREAMS-1:0]                  stream_valid_q, stream_match;
    logic [PF_STREAMS-1:0][LINE_ADDR_W-1:0] stream_line_q;
    logic [STREAM_W-1:0]                    stream_rr_q, stream_idx;
    logic                                   load_fire, stream_use;
    always_comb begin
      stream_idx = stream_rr_q;
      for (int i = int'(PF_STREAMS) - 1; i >= 0; i--) begin
        stream_match[i] = stream_valid_q[i] && (stream_line_q[i] == req_line);
        if (!stream_valid_q[i]) stream_idx = STREAM_W'(i);
      end
    end
    assign load_fire  = load_hit_fire || load_merge_fire || load_miss_fire;
    assign stream_use = load_fire && (stream_match != '0);

    // Lookup of the waiting request
    logic                pf_lookup, pf_in_region, pf_present, pf_in_wcb, pf_drop, pf_trigger;
    logic [MSHR_IDX_W:0] mshr_free_cnt;
    logic [63:0]         pf_addr;
    assign pf_lookup    = pf_req_q && !snp_req_valid_i;
    assign pf_addr      = 64'({pf_line_q, {BYTE_OFF_W{1'b0}}});
    assign pf_in_region = (pf_addr >= PF_REGION_BASE) && ((pf_addr - PF_REGION_BASE) < PF_REGION_LENGTH);
    always_comb begin
      mshr_free_cnt = '0;
      pf_present    = probe_hit;
      for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
        if (mshr_q[m].state == MSHR_FREE) mshr_free_cnt = mshr_free_cnt + 1'b1;
        else if (!mshr_q[m].is_uncached && (mshr_q[m].line_addr == pf_line_q)) pf_present = 1'b1;
      end
      // Own stores that are not globally visible yet: memory still has the old line
      pf_in_wcb = (uc_st_state_q inside {UC_ST_SEND, UC_ST_ISSUED, UC_ST_WAIT_CMPL}) &&
                  (uc_st_addr_q[ADDR_W-1:BYTE_OFF_W] == pf_line_q);
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if ((wcb_q[i].state inside {WCB_OPEN, WCB_DRAIN, WCB_WAIT_CMPL}) && (wcb_q[i].line_addr == pf_line_q)) pf_in_wcb = 1'b1;
      end
    end

    // A store or a snoop that comes after pf_alloc finds the MSHR and sets no_install. A store that is accepted in
    // the same cycle would not, so the prefetch waits for the next cycle and finds the store in the WCB.
    assign pf_drop    = pf_lookup && (!pf_in_region || pf_present || pf_in_wcb);
    assign pf_alloc   = pf_lookup && pf_in_region && !pf_present && !pf_in_wcb && pf_allow_i &&
                        (mshr_free_cnt > (MSHR_IDX_W+1)'(PF_RESERVE)) && !load_miss_fire && !load_uc_fire &&
                        !((store_wcb_fire || store_uc_fire) && (req_line == pf_line_q));
    assign pf_trigger = (load_miss_fire || stream_use) && !(&req_line[PAGE_LINE_W-1:0]);

    always_ff @(posedge clk_i) begin
      if (!rst_ni) begin
        pf_req_q       <= 1'b0;
        stream_valid_q <= '0;
        stream_rr_q    <= '0;
      end else begin
        if (pf_trigger)               pf_req_q <= 1'b1;
        else if (pf_alloc || pf_drop) pf_req_q <= 1'b0;

        if (stream_use) stream_valid_q <= stream_valid_q & ~stream_match;
        if (pf_alloc) begin
          stream_valid_q[stream_idx] <= 1'b1;
          if (stream_idx == stream_rr_q) stream_rr_q <= stream_rr_q + 1'b1;
        end
      end
    end

    // Reset-free payload
    always_ff @(posedge clk_i) begin
      if (pf_trigger) pf_line_q <= {req_line[LINE_ADDR_W-1:PAGE_LINE_W], req_line[PAGE_LINE_W-1:0] + 1'b1};
      if (pf_alloc)   stream_line_q[stream_idx] <= pf_line_q;
    end
  end else begin : gen_no_prefetch
    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_pf;
    assign unused_pf = &{1'b0, pf_allow_i, pf_req_q};
    /* verilator lint_on UNUSEDSIGNAL */
    assign pf_req_q  = 1'b0;
    assign pf_line_q = '0;
    assign pf_alloc  = 1'b0;
  end

  // One allocation port for the MSHRs: a load, or a prefetch in a cycle without one
  logic [ADDR_W-1:0] alloc_addr;
  assign alloc_addr = pf_alloc ? {pf_line_q, {BYTE_OFF_W{1'b0}}} : req_addr;

  // ---------------------------------------------------------------------------
  // 7. Memory Requests
  // ---------------------------------------------------------------------------
  assign rd_req_valid_o    = rd_active_q;
  assign rd_req_id_o       = rd_idx_q;
  assign rd_req_uncached_o = mshr_q[rd_idx_q].is_uncached;
  assign rd_req_size_o     = mshr_q[rd_idx_q].exact_size;
  assign rd_req_addr_o     = mshr_q[rd_idx_q].is_uncached ? mshr_q[rd_idx_q].exact_addr
                                                          : {mshr_q[rd_idx_q].line_addr, {BYTE_OFF_W{1'b0}}};

  // Busy / ordering status output (the bridge reports what it still has to do after wr_release itself)
  logic any_wcb_nonfree;
  always_comb begin
    any_wcb_nonfree = 1'b0;
    for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
      if (wcb_q[i].state != WCB_FREE) any_wcb_nonfree = 1'b1;
    end
  end
  assign busy_o = any_wcb_nonfree || (uc_st_state_q != UC_ST_IDLE);

  // Next WCB entry eligible to start draining
  logic                 wcb_drain_cand_valid;
  logic [WCB_IDX_W-1:0] wcb_drain_cand_idx;
  always_comb begin
    wcb_drain_cand_valid = 1'b0;
    wcb_drain_cand_idx   = '0;
    for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
      automatic logic [WCB_IDX_W-1:0] idx = wcb_rr_q + WCB_IDX_W'(i);
      automatic logic full_line  = &wcb_q[idx].word_touched;
      // Two thresholds: a partial line may wait long for the rest of its bytes (e.g. the next misaligned
      // store, still waiting for its load data), but not while it keeps a new line from being opened.
      automatic logic idle_hit   = (wcb_q[idx].idle_cnt >= 8'(WCB_IDLE_FLUSH_CYC)) ||
                                   (!wcb_has_free && (wcb_q[idx].idle_cnt >= 8'(WCB_FULL_FLUSH_CYC)));
      if (!wcb_drain_cand_valid && (wcb_q[idx].state == WCB_OPEN) &&
          (wcb_q[idx].force_drain || full_line || idle_hit || drain_i)) begin
        wcb_drain_cand_valid = 1'b1;
        wcb_drain_cand_idx   = idx;
      end
    end
  end

  // Writes: offer the uncached store first, then the next WCB entry. The bridge reads the accepted one by its ID.
  assign wr_req_valid_o = (uc_st_state_q == UC_ST_SEND) || wcb_drain_cand_valid;
  assign wr_req_id_o    = (uc_st_state_q == UC_ST_SEND) ? UC_WR_ID : WR_ID_W'(wcb_drain_cand_idx);

  logic [WCB_IDX_W-1:0] wr_rd_idx, wr_inval_idx;
  assign wr_rd_idx       = wr_rd_id_i[WCB_IDX_W-1:0];
  assign wr_inval_idx    = wr_inval_id_i[WCB_IDX_W-1:0];
  assign wr_rd_addr_o    = (wr_rd_id_i == UC_WR_ID)    ? uc_st_addr_q : {wcb_q[wr_rd_idx].line_addr, {BYTE_OFF_W{1'b0}}};
  assign wr_rd_size_o    = uc_st_size_q;
  assign wr_rd_data_o    = (wr_rd_id_i == UC_WR_ID)    ? uc_st_wdata_q : wcb_data_q[wr_rd_idx][wr_rd_beat_i];
  assign wr_rd_strb_o    = (wr_rd_id_i == UC_WR_ID)    ? uc_st_be_q : wcb_strb_q[wr_rd_idx][wr_rd_beat_i];
  assign wr_inval_addr_o = (wr_inval_id_i == UC_WR_ID) ? uc_st_addr_q : {wcb_q[wr_inval_idx].line_addr, {BYTE_OFF_W{1'b0}}};
  for (genvar i = 0; i < WCB_DEPTH; i++) begin : gen_wr_sectors
    assign wr_sectors_o[i] = wcb_q[i].sectors;
  end

  // Next MSHR waiting to send its read request
  logic                  rd_cand_valid;
  logic [MSHR_IDX_W-1:0] rd_cand_idx;
  always_comb begin
    rd_cand_valid = 1'b0;
    rd_cand_idx   = '0;
    for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
      if (!rd_cand_valid && (mshr_q[m].state == MSHR_SEND_REQ)) begin
        rd_cand_valid = 1'b1;
        rd_cand_idx   = MSHR_IDX_W'(m);
      end
    end
  end

  // ---------------------------------------------------------------------------
  // 7A. Tree-PLRU Replacement State (VL1D_WAYS - 1 bits per set)
  //     Heap order: node 0 is the root and node n has the children 2n+1 and 2n+2, so level l starts
  //     at node 2^l - 1. A node bit names the half to replace next (0 = lower ways, 1 = upper ways).
  // ---------------------------------------------------------------------------
  logic [SET_W-1:0] refill_set;
  logic [WAY_W-1:0] plru_way; // way the tree gives up in refill_set
  assign refill_set = mshr_q[rd_rsp_id_i].line_addr[SET_W-1:0];

  if (VL1D_WAYS > 1) begin : gen_plru
    localparam int unsigned NODES = VL1D_WAYS - 1;

    logic [NUM_SETS-1:0][NODES-1:0] plru_q;
    logic [NODES-1:0]               hit_node, hit_dir, refill_node, refill_dir;

    // The nodes on the path to a way ...
    function automatic logic [NODES-1:0] path_nodes(input logic [WAY_W-1:0] way);
      for (int unsigned l = 0; l < WAY_W; l++) begin
        for (int unsigned n = 0; n < (1 << l); n++) begin
          path_nodes[(1 << l) - 1 + n] = ((32'(way) >> (WAY_W - l)) == n);
        end
      end
    endfunction

    // ... and the direction that points each of them away from it
    function automatic logic [NODES-1:0] path_dirs(input logic [WAY_W-1:0] way);
      for (int unsigned l = 0; l < WAY_W; l++) begin
        for (int unsigned n = 0; n < (1 << l); n++) begin
          path_dirs[(1 << l) - 1 + n] = !way[WAY_W-1-l];
        end
      end
    endfunction

    // Follow the node bits from the root down to a way
    function automatic logic [WAY_W-1:0] tree_way(input logic [NODES-1:0] tree);
      tree_way = '0;
      for (int unsigned l = 0; l < WAY_W; l++) begin
        for (int unsigned n = 0; n < (1 << l); n++) begin
          if ((32'(tree_way) >> (WAY_W - l)) == n) tree_way[WAY_W-1-l] = tree[(1 << l) - 1 + n];
        end
      end
    endfunction

    assign plru_way    = tree_way(plru_q[refill_set]);
    assign hit_node    = path_nodes(vl1d_hit_way);
    assign hit_dir     = path_dirs(vl1d_hit_way);
    assign refill_node = path_nodes(vl1d_install_way);
    assign refill_dir  = path_dirs(vl1d_install_way);

    // A hit and a refill can touch the same set in the same cycle. Every node is written on its own,
    // so both updates survive: the result is that of the hit followed by the refill.
    always_ff @(posedge clk_i) begin
      if (!rst_ni) begin
        plru_q <= '0;
      end else begin
        for (int unsigned n = 0; n < NODES; n++) begin
          if (load_hit_fire && hit_node[n])      plru_q[req_set][n]          <= hit_dir[n];
          if (vl1d_install_en && refill_node[n]) plru_q[vl1d_install_set][n] <= refill_dir[n];
        end
      end
    end
  end else begin : gen_no_plru
    assign plru_way = '0;
  end

  // ---------------------------------------------------------------------------
  // 7B. Combinational vL1D Refill Install Decode + Dedicated SDP BRAM Process
  // ---------------------------------------------------------------------------
  always_comb begin
    automatic logic [MSHR_IDX_W-1:0]     rid            = rd_rsp_id_i;
    automatic logic [WORDS_PER_LINE-1:0] nxt_err        = mshr_q[rid].err_mask |
                                                          (rd_rsp_err_i ? (WORDS_PER_LINE'(1) << rd_rsp_beat_i) : '0);
    automatic logic                      same_cyc_snoop = snoop_fire && (snoop_line == mshr_q[rid].line_addr);
    automatic logic                      same_cyc_store = (store_wcb_fire || store_uc_fire) && (req_line == mshr_q[rid].line_addr);
    automatic logic                      eff_no_install   = mshr_q[rid].no_install || same_cyc_snoop || same_cyc_store;
    automatic logic                      any_beat_err   = (nxt_err != '0);
    automatic logic                      has_inv        = 1'b0;
    automatic logic [WAY_W-1:0]          tgt_way        = '0;

    vl1d_install_en   = 1'b0;
    vl1d_install_set  = refill_set;
    vl1d_install_way  = '0;
    vl1d_install_tag  = mshr_q[rid].line_addr[SET_W +: TAG_W];
    vl1d_install_line = '0;

    for (int unsigned k = 0; k < WORDS_PER_LINE; k++) begin
      vl1d_install_line[k * DATA_W +: DATA_W] =
          (WORD_OFF_W'(k) == rd_rsp_beat_i) ? rd_rsp_data_i : mshr_data_q[rid][k];
    end

    // Victim: the lowest invalid way (reset, snooped or stored-to line), else the tree-PLRU way
    for (int unsigned w = 0; w < VL1D_WAYS; w++) begin
      if (!has_inv && !valid_q[refill_set][w]) begin
        has_inv = 1'b1;
        tgt_way = WAY_W'(w);
      end
    end
    vl1d_install_way = has_inv ? tgt_way : plru_way;

    if (rd_rsp_valid_i && rd_rsp_last_i &&
        !mshr_q[rid].is_uncached && !eff_no_install && !any_beat_err) begin
      vl1d_install_en = 1'b1;
    end
  end

  // {set, way}, or the set alone when the cache is direct-mapped
  logic [DATA_ADDR_W-1:0] data_raddr, data_waddr;
  if (VL1D_WAYS > 1) begin : gen_data_addr
    assign data_raddr = {req_set, vl1d_hit_way};
    assign data_waddr = {vl1d_install_set, vl1d_install_way};
  end else begin : gen_data_addr_direct
    assign data_raddr = req_set;
    assign data_waddr = vl1d_install_set;
  end

  // Reset-free Simple Dual-Port BRAM (READ_FIRST preserves exact Verilog NBA semantics)
  always_ff @(posedge clk_i) begin
    if (load_hit_fire) begin
      hit_line_q <= data_ram[data_raddr];
    end
    if (vl1d_install_en) begin
      data_ram[data_waddr] <= vl1d_install_line;
    end
  end

  // Synchronous-reset vL1D valid array (eliminates Vivado REQP-1839/1840
  // async-control DRC warnings on RAMB36E1 address/enable pins)
  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      valid_q <= '0;
    end else begin
      if ((store_wcb_fire || store_uc_fire) && vl1d_hit) begin
        valid_q[req_set][vl1d_hit_way] <= 1'b0;
      end
      if (snoop_fire && probe_hit) begin
        valid_q[probe_set][probe_way] <= 1'b0;
      end
      if (vl1d_install_en) begin
        valid_q[vl1d_install_set][vl1d_install_way] <= 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // 8. Main Sequential State Updates (synchronous reset for Vivado BRAM DRC cleanliness)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
        mshr_q[m] <= '0;
      end
      tid_woff_q           <= '0;
      rd_active_q          <= 1'b0;
      rd_idx_q             <= '0;
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        wcb_q[i] <= '0;
      end
      wcb_rr_q             <= '0;
      uc_st_state_q        <= UC_ST_IDLE;
      uc_st_addr_q         <= '0;
      uc_st_size_q         <= '0;
      uc_st_be_q           <= '0;
      uc_st_wdata_q        <= '0;
      uc_st_tid_q          <= '0;
      uc_st_err_q          <= 1'b0;
      hit_rsp_valid_q      <= 1'b0;
      hit_rsp_tid_q        <= '0;
      hit_woff_q           <= '0;
      st_rsp_wptr_q        <= '0;
      st_rsp_rptr_q        <= '0;
      st_rsp_cnt_q         <= '0;
      st_rsp_fifo_q        <= '0;
      cnt_rd_hit_q         <= 64'd0;
      cnt_rd_miss_q        <= 64'd0;
      cnt_rd_merge_q       <= 64'd0;
      cnt_snoop_inval_q    <= 64'd0;
      cnt_no_install_q    <= 64'd0;
      cnt_wcb_flush_q      <= 64'd0;
    end else begin
      automatic logic st_rsp_push = store_wcb_fire;
      automatic logic st_rsp_pop  = rsp_sel_st_fifo && mem_rsp_hs;

      // -----------------------------------------------------------------------
      // A. Response consumption on mem_rsp_o
      // -----------------------------------------------------------------------
      if (mem_rsp_hs) begin
        if (rsp_sel_hit) begin
          hit_rsp_valid_q <= 1'b0;
        end else if (rsp_sel_uc_st) begin
          uc_st_state_q <= UC_ST_IDLE;
        end else if (rsp_sel_mshr) begin
          automatic logic [MAX_TIDS-1:0] rem_mask =
              mshr_q[mshr_drain_idx].waiter_mask & ~(MAX_TIDS'(1) << mshr_waiter_tid);
          mshr_q[mshr_drain_idx].waiter_mask <= rem_mask;
          if (rem_mask == '0) begin
            mshr_q[mshr_drain_idx].state       <= MSHR_FREE;
            mshr_q[mshr_drain_idx].no_install    <= 1'b0;
            mshr_q[mshr_drain_idx].is_uncached <= 1'b0;
          end
        end
      end

      // Posted store response FIFO update
      if (st_rsp_push) begin
        st_rsp_fifo_q[st_rsp_wptr_q] <= req_tid;
        st_rsp_wptr_q                <= st_rsp_wptr_q + ST_RSP_PTR_W'(1);
      end
      if (st_rsp_pop) begin
        st_rsp_rptr_q <= st_rsp_rptr_q + ST_RSP_PTR_W'(1);
      end
      unique case ({st_rsp_push, st_rsp_pop})
        2'b10:   st_rsp_cnt_q <= st_rsp_cnt_q + (ST_RSP_PTR_W+1)'(1);
        2'b01:   st_rsp_cnt_q <= st_rsp_cnt_q - (ST_RSP_PTR_W+1)'(1);
        default: ;
      endcase

      // -----------------------------------------------------------------------
      // B. Incoming VLSU Load / Store Acceptance
      // -----------------------------------------------------------------------
      if (load_hit_fire) begin
        hit_rsp_valid_q   <= 1'b1;
        hit_rsp_tid_q     <= req_tid;
        hit_woff_q        <= req_woff;
        cnt_rd_hit_q      <= cnt_rd_hit_q + 64'd1;
      end else if (load_merge_fire) begin
        mshr_q[mshr_merge_idx].waiter_mask[req_tid] <= 1'b1;
        tid_woff_q[req_tid]                         <= req_woff;
        cnt_rd_merge_q                              <= cnt_rd_merge_q + 64'd1;
      end else if (load_miss_fire || load_uc_fire) begin
        tid_woff_q[req_tid]               <= req_woff;
        cnt_rd_miss_q                     <= cnt_rd_miss_q + 64'd1;
      end
      if (load_miss_fire || load_uc_fire || pf_alloc) begin
        mshr_q[mshr_free_idx].state       <= MSHR_SEND_REQ;
        mshr_q[mshr_free_idx].is_uncached <= load_uc_fire;
        mshr_q[mshr_free_idx].no_install    <= 1'b0;
        mshr_q[mshr_free_idx].line_addr   <= alloc_addr[ADDR_W-1:BYTE_OFF_W];
        mshr_q[mshr_free_idx].exact_addr  <= alloc_addr;
        mshr_q[mshr_free_idx].exact_size  <= skid_req.size;
        mshr_q[mshr_free_idx].err_mask    <= '0;
        mshr_q[mshr_free_idx].waiter_mask <= pf_alloc ? '0 : (MAX_TIDS'(1) << req_tid);
      end

      // Trigger immediate WCB drain if a load stalls on a WCB RAW hazard
      if (req_is_load && wcb_any_hit && wcb_open_hit) begin
        wcb_q[wcb_open_idx].force_drain <= 1'b1;
      end
      if (req_is_load && !req_is_cacheable && wcb_any_active) begin
        for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
          if (wcb_q[i].state == WCB_OPEN) wcb_q[i].force_drain <= 1'b1;
        end
      end

      // A retired store / AMO of another agent waits for this line: write it out now
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (ext_st_valid_i && ext_st_wcb_match[i]) wcb_q[i].force_drain <= 1'b1;
      end

      // Store acceptance: do not install a matching refill under way (vL1D self-inval in sync-reset block)
      if (store_wcb_fire || store_uc_fire) begin
        for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
          if (((mshr_q[m].state == MSHR_SEND_REQ) || (mshr_q[m].state == MSHR_REFILL)) &&
              !mshr_q[m].is_uncached && (mshr_q[m].line_addr == req_line) && !mshr_q[m].no_install) begin
            mshr_q[m].no_install <= 1'b1;
            cnt_no_install_q  <= cnt_no_install_q + 64'd1;
          end
        end
      end

      // Cacheable store WCB write / allocate
      if (store_wcb_fire) begin
        automatic logic [WCB_IDX_W-1:0] widx = wcb_open_hit ? wcb_open_idx : wcb_free_idx;
        if (!wcb_open_hit) begin
          wcb_q[widx].state         <= WCB_OPEN;
          wcb_q[widx].line_addr     <= req_line;
          wcb_q[widx].sectors <= (SECTORS'(1) << req_addr[BYTE_OFF_W-1:$clog2(SECTOR_BYTES)]);
          wcb_q[widx].idle_cnt      <= 8'd0;
          wcb_q[widx].force_drain   <= 1'b0;
          wcb_q[widx].word_touched  <= (&skid_req.be[BE_W-1:0])
                                       ? (WORDS_PER_LINE'(1) << req_woff) : '0;
          for (int unsigned k = 0; k < WORDS_PER_LINE; k++) begin
            wcb_data_q[widx][k] <= '0;
            wcb_strb_q[widx][k] <= '0;
          end
          wcb_data_q[widx][req_woff] <= skid_req.wdata[DATA_W-1:0];
          wcb_strb_q[widx][req_woff] <= skid_req.be[BE_W-1:0];
        end else begin
          wcb_q[widx].sectors[req_addr[BYTE_OFF_W-1:$clog2(SECTOR_BYTES)]] <= 1'b1;
          wcb_q[widx].idle_cnt                                <= 8'd0;
          wcb_q[widx].word_touched[req_woff]                  <=
              &(wcb_strb_q[widx][req_woff] | skid_req.be[BE_W-1:0]);
          for (int unsigned b = 0; b < BE_W; b++) begin
            if (skid_req.be[b]) begin
              wcb_data_q[widx][req_woff][b*8 +: 8] <= skid_req.wdata[b*8 +: 8];
              wcb_strb_q[widx][req_woff][b]        <= 1'b1;
            end
          end
        end
      end else if (req_is_store && req_is_cacheable && !wcb_open_hit && !wcb_has_free && wcb_has_open) begin
        // WCB full on new line -> force drain oldest open entry
        wcb_q[wcb_evict_idx].force_drain <= 1'b1;
      end else if (req_is_store && !req_is_cacheable && wcb_open_hit) begin
        // UC store hits open WCB line -> force drain it first
        wcb_q[wcb_open_idx].force_drain <= 1'b1;
      end

      // Uncacheable store acceptance
      if (store_uc_fire) begin
        uc_st_state_q <= UC_ST_SEND;
        uc_st_addr_q  <= req_addr;
        uc_st_size_q  <= skid_req.size;
        uc_st_be_q    <= skid_req.be[BE_W-1:0];
        uc_st_wdata_q <= skid_req.wdata[DATA_W-1:0];
        uc_st_tid_q   <= req_tid;
        uc_st_err_q   <= 1'b0;
      end

      // Increment idle counters on open WCB entries not written this cycle
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (wcb_q[i].state == WCB_OPEN) begin
          if (!(store_wcb_fire && ((wcb_open_hit && (WCB_IDX_W'(i) == wcb_open_idx)) ||
                                   (!wcb_open_hit && (WCB_IDX_W'(i) == wcb_free_idx))))) begin
            if (wcb_q[i].idle_cnt < 8'hFF) begin
              wcb_q[i].idle_cnt <= wcb_q[i].idle_cnt + 8'd1;
            end
          end
        end
      end

      // -----------------------------------------------------------------------
      // C. Snoop Invalidation (Non-Stalling: refills under way are not installed; vL1D clear in sync-reset block)
      // -----------------------------------------------------------------------
      if (snoop_fire) begin
        if (probe_hit) begin
          cnt_snoop_inval_q <= cnt_snoop_inval_q + 64'd1;
        end
        for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
          if (((mshr_q[m].state == MSHR_SEND_REQ) || (mshr_q[m].state == MSHR_REFILL)) &&
              !mshr_q[m].is_uncached && (mshr_q[m].line_addr == snoop_line) && !mshr_q[m].no_install) begin
            mshr_q[m].no_install <= 1'b1;
            cnt_no_install_q  <= cnt_no_install_q + 64'd1;
          end
        end
      end

      // -----------------------------------------------------------------------
      // D. Read Request Handshake & Refill Beat Collection (install: section 7B)
      // -----------------------------------------------------------------------
      if (rd_active_q) begin
        if (rd_req_ready_i) begin
          rd_active_q             <= 1'b0;
          mshr_q[rd_idx_q].state  <= MSHR_REFILL;
        end
      end else if (rd_cand_valid) begin
        rd_active_q <= 1'b1;
        rd_idx_q    <= rd_cand_idx;
      end

      if (rd_rsp_valid_i) begin
        mshr_data_q[rd_rsp_id_i][rd_rsp_beat_i] <= rd_rsp_data_i;
        if (rd_rsp_err_i)  mshr_q[rd_rsp_id_i].err_mask[rd_rsp_beat_i] <= 1'b1;
        if (rd_rsp_last_i) begin
          // A prefetch that no load has joined, not even in this cycle, has nothing to answer
          if (PREFETCH && (mshr_q[rd_rsp_id_i].waiter_mask == '0) &&
              !(load_merge_fire && (mshr_merge_idx == rd_rsp_id_i))) begin
            mshr_q[rd_rsp_id_i].state      <= MSHR_FREE;
            mshr_q[rd_rsp_id_i].no_install <= 1'b0;
          end else begin
            mshr_q[rd_rsp_id_i].state <= MSHR_DRAIN_RSP;
          end
        end
      end

      // -----------------------------------------------------------------------
      // E. Writes: acceptance by the bridge, data taken, completion, release
      // -----------------------------------------------------------------------
      if (wr_req_valid_o && wr_req_ready_i && (wr_req_id_o == UC_WR_ID)) begin
        uc_st_state_q <= UC_ST_ISSUED;
      end else if (wr_req_valid_o && wr_req_ready_i) begin
        wcb_q[wcb_drain_cand_idx].state <= WCB_DRAIN;
        wcb_rr_q                        <= wcb_drain_cand_idx + WCB_IDX_W'(1);
        cnt_wcb_flush_q                 <= cnt_wcb_flush_q + 64'd1;
      end

      if (wr_data_done_i) begin
        if (wr_data_done_id_i == UC_WR_ID) uc_st_state_q <= UC_ST_WAIT_CMPL;
        else wcb_q[wr_data_done_id_i[WCB_IDX_W-1:0]].state <= WCB_WAIT_CMPL;
      end

      // Errors of combined lines are not reported: their stores have already retired (docs/vlsu_handoff.md, open issues)
      if (wr_cmpl_i && (wr_cmpl_id_i == UC_WR_ID)) begin
        uc_st_err_q   <= wr_cmpl_err_i;
        uc_st_state_q <= UC_ST_RSP;
      end
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (wr_release_i[i]) begin
          wcb_q[i].state <= WCB_FREE;
        end else if (wr_cmpl_i && (wr_cmpl_id_i == WR_ID_W'(i)) && (wcb_q[i].state == WCB_WAIT_CMPL)) begin
          wcb_q[i].state <= WCB_RELEASE;
        end
      end
    end
  end

endmodule
