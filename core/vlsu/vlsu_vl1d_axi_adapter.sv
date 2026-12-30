// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Standalone Parameterized Non-Blocking Read-Only Private vL1D +
//              64 B Write-Combining Buffer (WCB) + AXI4 Master + Cross-Invalidation
//              Backend behind vpu_portable_top's vlsu_mem_req_t / vlsu_mem_rsp_t.
//
//              100% Host- & Cache-Agnostic: imports ONLY vlsu_if_pkg (zero
//              vendor host or cache-subsystem package dependencies).
//
// Architecture:
//   - Read-Only Private vL1D: 16 KiB default (64 sets x 4 ways x 64 B lines),
//     tree-PLRU replacement (any power-of-two way count), 1-cycle hit path at 1 hit/cycle,
//     no dirty bits / silent eviction.
//   - Non-Blocking Refill MSHRs (MSHR_DEPTH=8): 8-beat 64 B AXI4 INCR refills,
//     secondary-miss merging across load TIDs, per-beat RRESP error tracking
//     (Fault-Only-First safe), and Refill-vs-Snoop poisoning.
//   - Uncacheable / Non-Idempotent Bypass: single-beat ARLEN=0 / AWLEN=0 AXI4
//     transactions with zero vL1D allocation and synchronous B-response wait.
//   - 64 B Write-Combining Buffer (WCB_DEPTH=4): byte-granular write coalescing,
//     self-invalidation of vL1D + MSHR poisoning, strict WCB-to-load RAW guard,
//     8-beat 64 B AXI4 AW/W drain, and post-B deduplicated 16 B host invalidations.
//   - 2-entry mem_req skid (REQ_SKID=1) with registered ready: cuts the vlsu_core ->
//     WCB/tag CAM path. All hazard, tag and MSHR lookups happen at the skid output,
//     so a waiting request always observes snoops and drains that preceded its lookup.
//   - Non-stalling Scalar Snoop Invalidation Port: 1-cycle invalidation across
//     all ways + in-flight MSHR poisoning.

module vlsu_vl1d_axi_adapter
  import vlsu_if_pkg::*;
#(
    parameter int unsigned VL1D_SIZE_BYTES    = 16384,
    parameter int unsigned VL1D_WAYS          = 4,
    parameter int unsigned VL1D_LINE_BYTES    = 64,
    parameter int unsigned MSHR_DEPTH         = 8,
    parameter int unsigned WCB_DEPTH          = 4,
    parameter int unsigned WCB_IDLE_FLUSH_CYC = 96, // idle cycles before a partial line drains (<= 255)
    parameter int unsigned WCB_FULL_FLUSH_CYC = 8,  // the same while no WCB entry is free
    parameter int unsigned ADDR_W             = VLSU_ADDR_W,
    parameter int unsigned DATA_W             = VLSU_DATA_W,
    parameter int unsigned TID_W              = VLSU_TID_W,
    parameter int unsigned AXI_ID_W           = 4,
    parameter bit          ENABLE_HOST_INVAL  = 1'b1,
    parameter bit          REQ_SKID           = 1'b1, // 1 = 2-entry registered mem_req skid, 0 = combinational
    parameter type         mem_req_t          = vlsu_mem_req_t,
    parameter type         mem_rsp_t          = vlsu_mem_rsp_t
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,

    // -------------------------------------------------------------------------
    // 1. Generic VLSU Memory Interface (from/to vpu_portable_top)
    // -------------------------------------------------------------------------
    input  logic                     mem_req_valid_i,
    output logic                     mem_req_ready_o,
    input  mem_req_t                 mem_req_i,

    output logic                     mem_rsp_valid_o,
    input  logic                     mem_rsp_ready_i,
    output mem_rsp_t                 mem_rsp_o,

    // -------------------------------------------------------------------------
    // 2. AXI4 Master Interface (flat standard ports)
    // -------------------------------------------------------------------------
    output logic                     axi_arvalid_o,
    input  logic                     axi_arready_i,
    output logic [AXI_ID_W-1:0]      axi_arid_o,
    output logic [ADDR_W-1:0]        axi_araddr_o,
    output logic [7:0]               axi_arlen_o,
    output logic [2:0]               axi_arsize_o,
    output logic [1:0]               axi_arburst_o,
    output logic [3:0]               axi_arcache_o,

    input  logic                     axi_rvalid_i,
    output logic                     axi_rready_o,
    input  logic [AXI_ID_W-1:0]      axi_rid_i,
    input  logic [DATA_W-1:0]        axi_rdata_i,
    input  logic [1:0]               axi_rresp_i,
    input  logic                     axi_rlast_i,

    output logic                     axi_awvalid_o,
    input  logic                     axi_awready_i,
    output logic [AXI_ID_W-1:0]      axi_awid_o,
    output logic [ADDR_W-1:0]        axi_awaddr_o,
    output logic [7:0]               axi_awlen_o,
    output logic [2:0]               axi_awsize_o,
    output logic [1:0]               axi_awburst_o,
    output logic [3:0]               axi_awcache_o,

    output logic                     axi_wvalid_o,
    input  logic                     axi_wready_i,
    output logic [DATA_W-1:0]        axi_wdata_o,
    output logic [DATA_W/8-1:0]      axi_wstrb_o,
    output logic                     axi_wlast_o,

    input  logic                     axi_bvalid_i,
    output logic                     axi_bready_o,
    input  logic [AXI_ID_W-1:0]      axi_bid_i,
    input  logic [1:0]               axi_bresp_i,

    // -------------------------------------------------------------------------
    // 3. Coherence & Ordering Sideband Ports
    // -------------------------------------------------------------------------
    input  logic                     snoop_inval_valid_i,
    input  logic [ADDR_W-1:0]        snoop_inval_addr_i,

    input  logic                     host_drain_wcb_i,

    // Oldest retired scalar store / AMO that the host still holds back. It must not reach memory
    // before older vector data of the same 64 B line: host_st_conflict_o stays high until the AXI
    // write response of that line, and the line is drained at once. The address is compared even
    // while host_st_valid_i is low (a store can leave in the cycle it retires).
    input  logic                     host_st_valid_i,
    input  logic [ADDR_W-1:0]        host_st_addr_i,
    output logic                     host_st_conflict_o,

    output logic                     host_inval_req_valid_o,
    input  logic                     host_inval_req_ready_i,
    output logic [ADDR_W-1:0]        host_inval_req_addr_o,
    input  logic                     host_inval_rsp_valid_i,

    output logic                     vl1d_st_busy_o,

    // -------------------------------------------------------------------------
    // 4. Read-Only Performance Telemetry Counters
    // -------------------------------------------------------------------------
    output logic [63:0]              vl1d_rd_hit_o,
    output logic [63:0]              vl1d_rd_miss_o,
    output logic [63:0]              vl1d_rd_merge_o,
    output logic [63:0]              vl1d_snoop_inval_o,
    output logic [63:0]              vl1d_mshr_poison_o,
    output logic [63:0]              vl1d_wcb_flush_o,
    output logic [63:0]              vl1d_host_inval_o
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
  localparam int unsigned WORDS_PER_LINE = VL1D_LINE_BYTES / BE_W;           // 8
  localparam int unsigned WORD_OFF_W     = $clog2(WORDS_PER_LINE);           // 3
  localparam int unsigned BYTE_OFF_W     = $clog2(VL1D_LINE_BYTES);          // 6
  localparam int unsigned NUM_SETS       = VL1D_SIZE_BYTES / (VL1D_WAYS * VL1D_LINE_BYTES); // 64
  localparam int unsigned SET_W          = (NUM_SETS > 1) ? $clog2(NUM_SETS) : 1;           // 6
  localparam int unsigned WAY_W          = (VL1D_WAYS > 1) ? $clog2(VL1D_WAYS) : 1;         // 2
  localparam int unsigned LINE_ADDR_W    = ADDR_W - BYTE_OFF_W;              // 50
  localparam int unsigned TAG_W          = LINE_ADDR_W - SET_W;              // 44
  localparam int unsigned MAX_TIDS       = (1 << TID_W);                     // 16
  localparam int unsigned MSHR_IDX_W     = (MSHR_DEPTH > 1) ? $clog2(MSHR_DEPTH) : 1;
  localparam int unsigned WCB_IDX_W      = (WCB_DEPTH > 1) ? $clog2(WCB_DEPTH) : 1;
  localparam int unsigned SUBLINES_PER_L = VL1D_LINE_BYTES / 16;             // 4 (16 B HPDCache lines)
  localparam int unsigned ST_RSP_DEPTH   = 8;
  localparam int unsigned ST_RSP_PTR_W   = $clog2(ST_RSP_DEPTH);
  localparam int unsigned INVAL_Q_DEPTH  = 16;
  localparam int unsigned INVAL_Q_PTR_W  = $clog2(INVAL_Q_DEPTH);

  localparam logic [AXI_ID_W-1:0] UC_ST_AXI_ID = AXI_ID_W'(WCB_DEPTH);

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
    MSHR_SEND_AR   = 2'd1,
    MSHR_REFILL    = 2'd2,
    MSHR_DRAIN_RSP = 2'd3
  } mshr_state_e;

  typedef struct packed {
    mshr_state_e               state;
    logic                      is_uncached;
    logic                      poisoned;
    logic [LINE_ADDR_W-1:0]    line_addr;
    logic [ADDR_W-1:0]         exact_addr;
    logic [2:0]                exact_size;
    logic [WORD_OFF_W-1:0]     beat_cnt;
    logic [WORDS_PER_LINE-1:0] err_mask;
    logic [MAX_TIDS-1:0]       waiter_mask;
  } mshr_entry_t;

  mshr_entry_t                        mshr_q      [MSHR_DEPTH];
  logic [DATA_W-1:0]                  mshr_data_q [MSHR_DEPTH][WORDS_PER_LINE];
  logic [MAX_TIDS-1:0][WORD_OFF_W-1:0] tid_woff_q;

  // AXI AR stability latch (holds ARVALID/ARADDR/ARID/ARLEN constant until ARREADY)
  logic                  ar_active_q;
  logic [MSHR_IDX_W-1:0] ar_idx_q;

  // ---------------------------------------------------------------------------
  // 3. 64 B Write-Combining Buffer (WCB) + Uncacheable Store Bypass Tracker
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    WCB_FREE       = 3'd0,
    WCB_OPEN       = 3'd1,
    WCB_DRAIN_AWW  = 3'd2,
    WCB_WAIT_B     = 3'd3,
    WCB_EMIT_INVAL = 3'd4
  } wcb_state_e;

  typedef struct packed {
    wcb_state_e                  state;
    logic [LINE_ADDR_W-1:0]      line_addr;
    logic [SUBLINES_PER_L-1:0]   subline_dirty;
    logic [7:0]                  idle_cnt;
    logic                        force_drain;
    logic [WORDS_PER_LINE-1:0]   word_touched;
  } wcb_entry_t;

  wcb_entry_t      wcb_q      [WCB_DEPTH];
  logic [DATA_W-1:0] wcb_data_q [WCB_DEPTH][WORDS_PER_LINE];
  logic [BE_W-1:0]   wcb_strb_q [WCB_DEPTH][WORDS_PER_LINE];
  logic [WCB_IDX_W-1:0] wcb_rr_q;

  // Uncacheable / ordered single-beat store tracker
  typedef enum logic [1:0] {
    UC_ST_IDLE     = 2'd0,
    UC_ST_SEND_AWW = 2'd1,
    UC_ST_WAIT_B   = 2'd2,
    UC_ST_RSP      = 2'd3
  } uc_st_state_e;

  uc_st_state_e        uc_st_state_q;
  logic [ADDR_W-1:0]   uc_st_addr_q;
  logic [2:0]          uc_st_size_q;
  logic [BE_W-1:0]     uc_st_be_q;
  logic [DATA_W-1:0]   uc_st_wdata_q;
  logic [TID_W-1:0]    uc_st_tid_q;
  logic                uc_st_err_q;

  // Shared AXI AW/W serialization state (serves 1 WCB burst or 1 UC store at a time)
  logic                  wr_bus_active_q;
  logic                  wr_bus_is_uc_q;
  logic [WCB_IDX_W-1:0]  wr_bus_wcb_idx_q;
  logic                  wr_aw_done_q;
  logic                  wr_w_done_q;
  logic [WORD_OFF_W-1:0] wr_beat_cnt_q;

  // ---------------------------------------------------------------------------
  // 4. Response FIFOs & Deduplicated 16 B Host Invalidation Queue
  // ---------------------------------------------------------------------------
  // 1-cycle cacheable load hit response metadata (rdata comes from BRAM hit_line_q)
  logic             hit_rsp_valid_q;
  logic [TID_W-1:0] hit_rsp_tid_q;

  // Posted cacheable store response FIFO (returns TID immediately on WCB accept)
  logic [ST_RSP_DEPTH-1:0][TID_W-1:0] st_rsp_fifo_q;
  logic [ST_RSP_PTR_W-1:0] st_rsp_wptr_q;
  logic [ST_RSP_PTR_W-1:0] st_rsp_rptr_q;
  logic [ST_RSP_PTR_W:0]   st_rsp_cnt_q;

  // Deduplicated 16 B host invalidation FIFO
  logic [INVAL_Q_DEPTH-1:0][ADDR_W-5:0] inval_q; // 16 B-aligned address [ADDR_W-1:4]
  logic [INVAL_Q_PTR_W-1:0] inval_wptr_q;
  logic [INVAL_Q_PTR_W-1:0] inval_rptr_q;
  logic [INVAL_Q_PTR_W:0]   inval_cnt_q;
  logic [5:0]               inval_inflight_cnt_q;

  // Performance counters
  logic [63:0] cnt_rd_hit_q;
  logic [63:0] cnt_rd_miss_q;
  logic [63:0] cnt_rd_merge_q;
  logic [63:0] cnt_snoop_inval_q;
  logic [63:0] cnt_mshr_poison_q;
  logic [63:0] cnt_wcb_flush_q;
  logic [63:0] cnt_host_inval_q;

  assign vl1d_rd_hit_o      = cnt_rd_hit_q;
  assign vl1d_rd_miss_o     = cnt_rd_miss_q;
  assign vl1d_rd_merge_o    = cnt_rd_merge_q;
  assign vl1d_snoop_inval_o = cnt_snoop_inval_q;
  assign vl1d_mshr_poison_o = cnt_mshr_poison_q;
  assign vl1d_wcb_flush_o   = cnt_wcb_flush_q;
  assign vl1d_host_inval_o  = cnt_host_inval_q;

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

  // Snoop address decomposition (sub-line offset bits intentionally ignored for 64 B invalidation)
  logic [LINE_ADDR_W-1:0] snoop_line;
  logic [SET_W-1:0]       snoop_set;
  logic [TAG_W-1:0]       snoop_tag;
  assign snoop_line = snoop_inval_addr_i[ADDR_W-1:BYTE_OFF_W];
  assign snoop_set  = snoop_inval_addr_i[BYTE_OFF_W +: SET_W];
  assign snoop_tag  = snoop_inval_addr_i[BYTE_OFF_W + SET_W +: TAG_W];

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_subline_bits;
  assign unused_subline_bits = &{1'b0, snoop_inval_addr_i[BYTE_OFF_W-1:0],
                                 host_st_addr_i[BYTE_OFF_W-1:0], skid_req.bufferable};
  /* verilator lint_on UNUSEDSIGNAL */

  // Per-way 1D distributed tag RAM (2 async read ports, 1 reset-free sync write port)
  logic [TAG_W-1:0] req_way_tag   [VL1D_WAYS];
  logic [TAG_W-1:0] snoop_way_tag [VL1D_WAYS];
  for (genvar w = 0; w < VL1D_WAYS; w++) begin : gen_tag_way
    (* ram_style = "distributed" *)
    logic [TAG_W-1:0] tag_ram [0:NUM_SETS-1];
    always_ff @(posedge clk_i) begin
      if (vl1d_install_en && (vl1d_install_way == WAY_W'(w))) begin
        tag_ram[vl1d_install_set] <= vl1d_install_tag;
      end
    end
    assign req_way_tag[w]   = tag_ram[req_set];
    assign snoop_way_tag[w] = tag_ram[snoop_set];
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

  // vL1D tag lookup for scalar snoop invalidation
  logic               snoop_vl1d_hit;
  logic [WAY_W-1:0]   snoop_vl1d_way;
  always_comb begin
    snoop_vl1d_hit = 1'b0;
    snoop_vl1d_way = '0;
    for (int unsigned w = 0; w < VL1D_WAYS; w++) begin
      if (valid_q[snoop_set][w] && (snoop_way_tag[w] == snoop_tag)) begin
        snoop_vl1d_hit = 1'b1;
        snoop_vl1d_way = WAY_W'(w);
      end
    end
  end

  // MSHR lookup for incoming load
  logic                  mshr_has_free;
  logic [MSHR_IDX_W-1:0] mshr_free_idx;
  logic                  mshr_merge_hit;
  logic [MSHR_IDX_W-1:0] mshr_merge_idx;
  logic                  mshr_line_hazard; // poisoned or draining or uncached MSHR on same line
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
        if (((mshr_q[m].state == MSHR_SEND_AR) || (mshr_q[m].state == MSHR_REFILL)) &&
            !mshr_q[m].poisoned &&
            !(snoop_inval_valid_i && (snoop_line == req_line))) begin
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
  logic                 wcb_any_hit;      // any non-free WCB entry (except WCB_EMIT_INVAL) matches req_line
  logic                 wcb_draining_hit; // WCB_DRAIN_AWW or WCB_WAIT_B matches req_line
  logic                 wcb_any_active;   // any WCB entry before B completion (for UC load ordering)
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
        if (wcb_q[idx].state != WCB_EMIT_INVAL) begin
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

  // Retired scalar store / AMO against vector data that has no write response yet
  logic [WCB_DEPTH-1:0]   host_st_wcb_match;
  logic [LINE_ADDR_W-1:0] host_st_line;
  assign host_st_line = host_st_addr_i[ADDR_W-1:BYTE_OFF_W];
  for (genvar i = 0; i < WCB_DEPTH; i++) begin : gen_host_st_match
    assign host_st_wcb_match[i] = (wcb_q[i].state inside {WCB_OPEN, WCB_DRAIN_AWW, WCB_WAIT_B}) &&
                                  (wcb_q[i].line_addr == host_st_line);
  end
  assign host_st_conflict_o = (|host_st_wcb_match) ||
                              ((uc_st_state_q inside {UC_ST_SEND_AWW, UC_ST_WAIT_B}) &&
                               (uc_st_addr_q[ADDR_W-1:BYTE_OFF_W] == host_st_line));

  // Same-line UC store hazard check
  logic uc_st_line_hit;
  logic uc_st_busy;
  assign uc_st_busy     = (uc_st_state_q != UC_ST_IDLE);
  assign uc_st_line_hit = ((uc_st_state_q == UC_ST_SEND_AWW) || (uc_st_state_q == UC_ST_WAIT_B)) &&
                          (uc_st_addr_q[ADDR_W-1:BYTE_OFF_W] == req_line);

  // Same-cycle snoop collision with incoming request
  logic snoop_req_same_line;
  assign snoop_req_same_line = snoop_inval_valid_i && (snoop_line == req_line);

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
        // Block on WCB/UC-store RAW hazard, same-cycle snoop on same line, or poisoned/draining MSHR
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
        // Uncacheable / ordered store bypass: drain matching WCB line first, ensure inval FIFO headroom
        if (!wcb_any_hit && !uc_st_busy && (inval_cnt_q < (INVAL_Q_PTR_W+1)'(INVAL_Q_DEPTH - 2))) begin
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
      load_hit_fire |-> !(snoop_inval_valid_i && (snoop_line == req_line)))
  else $error("[vl1d_hit] hit accepted during a snoop of the same line");
`endif

  // ---------------------------------------------------------------------------
  // 7. AXI4 AR / R / AW / W / B Channel Combinational Drivers
  // ---------------------------------------------------------------------------
  // AR channel (driven strictly from latched ar_active_q / ar_idx_q for AXI stability)
  assign axi_arvalid_o = ar_active_q;
  assign axi_arid_o    = AXI_ID_W'(ar_idx_q);
  assign axi_araddr_o  = mshr_q[ar_idx_q].is_uncached
                       ? mshr_q[ar_idx_q].exact_addr
                       : {mshr_q[ar_idx_q].line_addr, {BYTE_OFF_W{1'b0}}};
  assign axi_arlen_o   = mshr_q[ar_idx_q].is_uncached ? 8'd0 : 8'(WORDS_PER_LINE - 1);
  assign axi_arsize_o  = mshr_q[ar_idx_q].is_uncached ? mshr_q[ar_idx_q].exact_size : 3'(WORD_BYTES_W);
  assign axi_arburst_o = 2'b01; // INCR
  assign axi_arcache_o = mshr_q[ar_idx_q].is_uncached ? 4'b0000 : 4'b1111;

  // R channel: always ready (MSHR slots buffer full bursts before draining responses)
  assign axi_rready_o = 1'b1;

  // AW & W channels (driven strictly from latched wr_bus_* registers)
  assign axi_awvalid_o = wr_bus_active_q && !wr_aw_done_q;
  assign axi_awid_o    = wr_bus_is_uc_q ? UC_ST_AXI_ID : AXI_ID_W'(wr_bus_wcb_idx_q);
  assign axi_awaddr_o  = wr_bus_is_uc_q
                       ? uc_st_addr_q
                       : {wcb_q[wr_bus_wcb_idx_q].line_addr, {BYTE_OFF_W{1'b0}}};
  assign axi_awlen_o   = wr_bus_is_uc_q ? 8'd0 : 8'(WORDS_PER_LINE - 1);
  assign axi_awsize_o  = wr_bus_is_uc_q ? uc_st_size_q : 3'(WORD_BYTES_W);
  assign axi_awburst_o = 2'b01; // INCR
  assign axi_awcache_o = wr_bus_is_uc_q ? 4'b0000 : 4'b0011; // Bufferable write-through

  assign axi_wvalid_o  = wr_bus_active_q && !wr_w_done_q;
  assign axi_wdata_o   = wr_bus_is_uc_q ? uc_st_wdata_q : wcb_data_q[wr_bus_wcb_idx_q][wr_beat_cnt_q];
  assign axi_wstrb_o   = wr_bus_is_uc_q ? uc_st_be_q    : wcb_strb_q[wr_bus_wcb_idx_q][wr_beat_cnt_q];
  assign axi_wlast_o   = wr_bus_is_uc_q ? 1'b1          : (wr_beat_cnt_q == WORD_OFF_W'(WORDS_PER_LINE - 1));

  // B channel: always ready (WCB entries and UC store hold state until B returns)
  assign axi_bready_o = 1'b1;

  // Deduplicated 16 B host invalidation output port (disabled when ENABLE_HOST_INVAL == 0)
  assign host_inval_req_valid_o = ENABLE_HOST_INVAL ? (inval_cnt_q != '0) : 1'b0;
  assign host_inval_req_addr_o  = ENABLE_HOST_INVAL ? {inval_q[inval_rptr_q], 4'b0000} : '0;

  // Busy / ordering status output (high until all WCB, AXI writes, and enabled host invals complete)
  logic any_wcb_nonfree;
  always_comb begin
    any_wcb_nonfree = 1'b0;
    for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
      if (wcb_q[i].state != WCB_FREE) any_wcb_nonfree = 1'b1;
    end
  end
  assign vl1d_st_busy_o = any_wcb_nonfree
                       || (uc_st_state_q != UC_ST_IDLE)
                       || (ENABLE_HOST_INVAL && ((inval_cnt_q != '0) || (inval_inflight_cnt_q != '0)));

  // Next WCB entry eligible to start draining to AXI AW/W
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
          (wcb_q[idx].force_drain || full_line || idle_hit || host_drain_wcb_i)) begin
        wcb_drain_cand_valid = 1'b1;
        wcb_drain_cand_idx   = idx;
      end
    end
  end

  // Next MSHR waiting to send AR
  logic                  ar_cand_valid;
  logic [MSHR_IDX_W-1:0] ar_cand_idx;
  always_comb begin
    ar_cand_valid = 1'b0;
    ar_cand_idx   = '0;
    for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
      if (!ar_cand_valid && (mshr_q[m].state == MSHR_SEND_AR)) begin
        ar_cand_valid = 1'b1;
        ar_cand_idx   = MSHR_IDX_W'(m);
      end
    end
  end

  // Next WCB entry in WCB_EMIT_INVAL ready to push 16 B invalidation into inval_q
  logic                  inval_push_valid;
  logic [WCB_IDX_W-1:0]  inval_push_wcb_idx;
  logic [1:0]            inval_push_sub_idx;
  logic [ADDR_W-5:0]     inval_push_addr;
  always_comb begin
    inval_push_valid   = 1'b0;
    inval_push_wcb_idx = '0;
    inval_push_sub_idx = 2'd0;
    inval_push_addr    = '0;
    if (inval_cnt_q < (INVAL_Q_PTR_W+1)'(INVAL_Q_DEPTH)) begin
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (!inval_push_valid && (wcb_q[i].state == WCB_EMIT_INVAL) && (wcb_q[i].subline_dirty != '0)) begin
          inval_push_valid   = 1'b1;
          inval_push_wcb_idx = WCB_IDX_W'(i);
          for (int unsigned s = 0; s < SUBLINES_PER_L; s++) begin
            if (wcb_q[i].subline_dirty[s]) begin
              inval_push_sub_idx = 2'(s);
              break;
            end
          end
          inval_push_addr = {wcb_q[i].line_addr, inval_push_sub_idx};
        end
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
  assign refill_set = mshr_q[axi_rid_i[MSHR_IDX_W-1:0]].line_addr[SET_W-1:0];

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
    automatic logic [MSHR_IDX_W-1:0]     rid            = axi_rid_i[MSHR_IDX_W-1:0];
    automatic logic [WORD_OFF_W-1:0]     beat           = mshr_q[rid].beat_cnt;
    automatic logic                      berr           = (axi_rresp_i != 2'b00);
    automatic logic [WORDS_PER_LINE-1:0] nxt_err        = mshr_q[rid].err_mask | (berr ? (WORDS_PER_LINE'(1) << beat) : '0);
    automatic logic                      same_cyc_snoop = snoop_inval_valid_i && (snoop_line == mshr_q[rid].line_addr);
    automatic logic                      same_cyc_store = (store_wcb_fire || store_uc_fire) && (req_line == mshr_q[rid].line_addr);
    automatic logic                      eff_poisoned   = mshr_q[rid].poisoned || same_cyc_snoop || same_cyc_store;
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
          (WORD_OFF_W'(k) == beat) ? axi_rdata_i : mshr_data_q[rid][k];
    end

    // Victim: the lowest invalid way (reset, snooped or stored-to line), else the tree-PLRU way
    for (int unsigned w = 0; w < VL1D_WAYS; w++) begin
      if (!has_inv && !valid_q[refill_set][w]) begin
        has_inv = 1'b1;
        tgt_way = WAY_W'(w);
      end
    end
    vl1d_install_way = has_inv ? tgt_way : plru_way;

    if (axi_rvalid_i && axi_rready_o && axi_rlast_i &&
        (axi_rid_i < AXI_ID_W'(MSHR_DEPTH)) &&
        !mshr_q[rid].is_uncached && !eff_poisoned && !any_beat_err) begin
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
      if (snoop_inval_valid_i && snoop_vl1d_hit) begin
        valid_q[snoop_set][snoop_vl1d_way] <= 1'b0;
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
      ar_active_q          <= 1'b0;
      ar_idx_q             <= '0;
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
      wr_bus_active_q      <= 1'b0;
      wr_bus_is_uc_q       <= 1'b0;
      wr_bus_wcb_idx_q     <= '0;
      wr_aw_done_q         <= 1'b0;
      wr_w_done_q          <= 1'b0;
      wr_beat_cnt_q        <= '0;
      hit_rsp_valid_q      <= 1'b0;
      hit_rsp_tid_q        <= '0;
      hit_woff_q           <= '0;
      st_rsp_wptr_q        <= '0;
      st_rsp_rptr_q        <= '0;
      st_rsp_cnt_q         <= '0;
      st_rsp_fifo_q        <= '0;
      inval_wptr_q         <= '0;
      inval_rptr_q         <= '0;
      inval_cnt_q          <= '0;
      inval_inflight_cnt_q <= '0;
      inval_q              <= '0;
      cnt_rd_hit_q         <= 64'd0;
      cnt_rd_miss_q        <= 64'd0;
      cnt_rd_merge_q       <= 64'd0;
      cnt_snoop_inval_q    <= 64'd0;
      cnt_mshr_poison_q    <= 64'd0;
      cnt_wcb_flush_q      <= 64'd0;
      cnt_host_inval_q     <= 64'd0;
    end else begin
      automatic logic st_rsp_push = store_wcb_fire;
      automatic logic st_rsp_pop  = rsp_sel_st_fifo && mem_rsp_hs;
      automatic logic inv_push_uc = ENABLE_HOST_INVAL && (uc_st_state_q == UC_ST_WAIT_B) && axi_bvalid_i && (axi_bid_i == UC_ST_AXI_ID);
      automatic logic inv_push    = ENABLE_HOST_INVAL && (inval_push_valid || inv_push_uc) && (inval_cnt_q < (INVAL_Q_PTR_W+1)'(INVAL_Q_DEPTH));
      automatic logic inv_pop     = ENABLE_HOST_INVAL && host_inval_req_valid_o && host_inval_req_ready_i;
      automatic logic inv_rsp_in  = ENABLE_HOST_INVAL && host_inval_rsp_valid_i;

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
            mshr_q[mshr_drain_idx].poisoned    <= 1'b0;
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
        mshr_q[mshr_free_idx].state       <= MSHR_SEND_AR;
        mshr_q[mshr_free_idx].is_uncached <= load_uc_fire;
        mshr_q[mshr_free_idx].poisoned    <= 1'b0;
        mshr_q[mshr_free_idx].line_addr   <= req_line;
        mshr_q[mshr_free_idx].exact_addr  <= req_addr;
        mshr_q[mshr_free_idx].exact_size  <= skid_req.size;
        mshr_q[mshr_free_idx].beat_cnt    <= '0;
        mshr_q[mshr_free_idx].err_mask    <= '0;
        mshr_q[mshr_free_idx].waiter_mask <= (MAX_TIDS'(1) << req_tid);
        tid_woff_q[req_tid]               <= req_woff;
        cnt_rd_miss_q                     <= cnt_rd_miss_q + 64'd1;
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

      // A retired scalar store / AMO waits for this line: write it out now
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if (host_st_valid_i && host_st_wcb_match[i]) wcb_q[i].force_drain <= 1'b1;
      end

      // Store acceptance: poison matching in-flight MSHR (vL1D self-inval in sync-reset block)
      if (store_wcb_fire || store_uc_fire) begin
        for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
          if (((mshr_q[m].state == MSHR_SEND_AR) || (mshr_q[m].state == MSHR_REFILL)) &&
              !mshr_q[m].is_uncached && (mshr_q[m].line_addr == req_line) && !mshr_q[m].poisoned) begin
            mshr_q[m].poisoned <= 1'b1;
            cnt_mshr_poison_q  <= cnt_mshr_poison_q + 64'd1;
          end
        end
      end

      // Cacheable store WCB write / allocate
      if (store_wcb_fire) begin
        automatic logic [WCB_IDX_W-1:0] widx = wcb_open_hit ? wcb_open_idx : wcb_free_idx;
        if (!wcb_open_hit) begin
          wcb_q[widx].state         <= WCB_OPEN;
          wcb_q[widx].line_addr     <= req_line;
          wcb_q[widx].subline_dirty <= (SUBLINES_PER_L'(1) << req_woff[WORD_OFF_W-1:1]);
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
          wcb_q[widx].subline_dirty[req_woff[WORD_OFF_W-1:1]] <= 1'b1;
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
        uc_st_state_q <= UC_ST_SEND_AWW;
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
      // C. Scalar Snoop Invalidation (Non-Stalling: Poisons MSHR; vL1D clear in sync-reset block)
      // -----------------------------------------------------------------------
      if (snoop_inval_valid_i) begin
        if (snoop_vl1d_hit) begin
          cnt_snoop_inval_q <= cnt_snoop_inval_q + 64'd1;
        end
        for (int unsigned m = 0; m < MSHR_DEPTH; m++) begin
          if (((mshr_q[m].state == MSHR_SEND_AR) || (mshr_q[m].state == MSHR_REFILL)) &&
              !mshr_q[m].is_uncached && (mshr_q[m].line_addr == snoop_line) && !mshr_q[m].poisoned) begin
            mshr_q[m].poisoned <= 1'b1;
            cnt_mshr_poison_q  <= cnt_mshr_poison_q + 64'd1;
          end
        end
      end

      // -----------------------------------------------------------------------
      // D. AXI4 AR Handshake & Refill R-Beat Collection + Atomic vL1D Install
      // -----------------------------------------------------------------------
      if (ar_active_q) begin
        if (axi_arready_i) begin
          ar_active_q             <= 1'b0;
          mshr_q[ar_idx_q].state  <= MSHR_REFILL;
        end
      end else if (ar_cand_valid) begin
        ar_active_q <= 1'b1;
        ar_idx_q    <= ar_cand_idx;
      end

      if (axi_rvalid_i && axi_rready_o && (axi_rid_i < AXI_ID_W'(MSHR_DEPTH))) begin
        automatic logic [MSHR_IDX_W-1:0] rid  = axi_rid_i[MSHR_IDX_W-1:0];
        automatic logic [WORD_OFF_W-1:0] beat = mshr_q[rid].beat_cnt;
        automatic logic                  berr = (axi_rresp_i != 2'b00);
        automatic logic [WORDS_PER_LINE-1:0] nxt_err =
            mshr_q[rid].err_mask | (berr ? (WORDS_PER_LINE'(1) << beat) : '0);

        mshr_data_q[rid][beat] <= axi_rdata_i;
        mshr_q[rid].err_mask   <= nxt_err;
        mshr_q[rid].beat_cnt   <= beat + WORD_OFF_W'(1);

        if (axi_rlast_i) begin
          mshr_q[rid].state <= MSHR_DRAIN_RSP;
        end
      end

      // -----------------------------------------------------------------------
      // E. AXI4 AW / W / B Drain Controller (WCB + Uncacheable Store)
      // -----------------------------------------------------------------------
      if (!wr_bus_active_q) begin
        if (uc_st_state_q == UC_ST_SEND_AWW) begin
          wr_bus_active_q <= 1'b1;
          wr_bus_is_uc_q  <= 1'b1;
          wr_aw_done_q    <= 1'b0;
          wr_w_done_q     <= 1'b0;
          wr_beat_cnt_q   <= '0;
        end else if (wcb_drain_cand_valid) begin
          wr_bus_active_q                <= 1'b1;
          wr_bus_is_uc_q                 <= 1'b0;
          wr_bus_wcb_idx_q               <= wcb_drain_cand_idx;
          wr_aw_done_q                   <= 1'b0;
          wr_w_done_q                    <= 1'b0;
          wr_beat_cnt_q                  <= '0;
          wcb_q[wcb_drain_cand_idx].state <= WCB_DRAIN_AWW;
          wcb_rr_q                       <= wcb_drain_cand_idx + WCB_IDX_W'(1);
          cnt_wcb_flush_q                <= cnt_wcb_flush_q + 64'd1;
        end
      end else begin
        automatic logic aw_hs   = axi_awvalid_o && axi_awready_i;
        automatic logic w_hs    = axi_wvalid_o  && axi_wready_i;
        automatic logic aw_fin  = wr_aw_done_q  || aw_hs;
        automatic logic w_fin   = wr_w_done_q   || (w_hs && axi_wlast_o);

        if (aw_hs) wr_aw_done_q <= 1'b1;
        if (w_hs) begin
          if (axi_wlast_o) wr_w_done_q   <= 1'b1;
          else             wr_beat_cnt_q <= wr_beat_cnt_q + WORD_OFF_W'(1);
        end

        if (aw_fin && w_fin) begin
          wr_bus_active_q <= 1'b0;
          if (wr_bus_is_uc_q) begin
            uc_st_state_q <= UC_ST_WAIT_B;
          end else begin
            wcb_q[wr_bus_wcb_idx_q].state <= WCB_WAIT_B;
          end
        end
      end

      // AXI4 B response handling
      if (axi_bvalid_i && axi_bready_o) begin
        if (axi_bid_i == UC_ST_AXI_ID) begin
          uc_st_err_q   <= (axi_bresp_i != 2'b00);
          uc_st_state_q <= UC_ST_RSP;
        end else begin
          automatic logic [WCB_IDX_W-1:0] bidx = axi_bid_i[WCB_IDX_W-1:0];
          if (wcb_q[bidx].state == WCB_WAIT_B) begin
            wcb_q[bidx].state <= ENABLE_HOST_INVAL ? WCB_EMIT_INVAL : WCB_FREE;
          end
        end
      end

      // -----------------------------------------------------------------------
      // F. Post-B Deduplicated 16 B Host Invalidation Emission
      // -----------------------------------------------------------------------
      if (inv_push) begin
        if (inv_push_uc) begin
          inval_q[inval_wptr_q] <= uc_st_addr_q[ADDR_W-1:4];
        end else begin
          automatic logic [SUBLINES_PER_L-1:0] rem_sub =
              wcb_q[inval_push_wcb_idx].subline_dirty & ~(SUBLINES_PER_L'(1) << inval_push_sub_idx);
          inval_q[inval_wptr_q]                    <= inval_push_addr;
          wcb_q[inval_push_wcb_idx].subline_dirty  <= rem_sub;
          if (rem_sub == '0) begin
            wcb_q[inval_push_wcb_idx].state <= WCB_FREE;
          end
        end
        inval_wptr_q     <= inval_wptr_q + INVAL_Q_PTR_W'(1);
        cnt_host_inval_q <= cnt_host_inval_q + 64'd1;
      end

      // Free any WCB_EMIT_INVAL entry with zero dirty sublines
      for (int unsigned i = 0; i < WCB_DEPTH; i++) begin
        if ((wcb_q[i].state == WCB_EMIT_INVAL) && (wcb_q[i].subline_dirty == '0)) begin
          wcb_q[i].state <= WCB_FREE;
        end
      end

      if (inv_pop) begin
        inval_rptr_q <= inval_rptr_q + INVAL_Q_PTR_W'(1);
      end
      unique case ({inv_push, inv_pop})
        2'b10:   inval_cnt_q <= inval_cnt_q + (INVAL_Q_PTR_W+1)'(1);
        2'b01:   inval_cnt_q <= inval_cnt_q - (INVAL_Q_PTR_W+1)'(1);
        default: ;
      endcase

      unique case ({inv_pop, inv_rsp_in})
        2'b10:   inval_inflight_cnt_q <= inval_inflight_cnt_q + 6'd1;
        2'b01:   inval_inflight_cnt_q <= inval_inflight_cnt_q - 6'd1;
        default: ;
      endcase
    end
  end

endmodule
