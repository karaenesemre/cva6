// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Modular Vector Load/Store Unit Core (Phase 2D + Vivado OOC Step-1 Diet)
//              Sandbox copy applying area & 50 MHz timing optimizations (D1+D2+D3+D5+D6)
//              while keeping queue parameters unchanged (IQ=4, SQ=4, CQ=14, MAX_WAITERS=8):
//                - D1: Bypass CQ cross-field merge on vlseg*ff.v; single-waiter ff_seg_buf_q
//                      update reusing Stage-8 shifted data (eliminates 8x8 byte crossbar).
//                - D2: Sever cq_ff_flush combinational loop from exp_valid/cq_merge_hit and
//                      drop last_even_line_q+1 comparator tier.
//                - D3: Single shared AGU + single SQ_DEPTH RAW check + cq_q.iq_mask[3:0]
//                      WAR bitmask + 4-bit popcount iq_rsp_dec.
//                - D5: Hierarchical EEW-aligned 512->64b VRF extractors + 2x v0_mask_i muxes.
//                - T1: Registered has_more / init_done / pend_zero flags per IQ entry.
//                - T2: Direct 1-hot cq_merge_oh / cq_alloc_oh + local cq_q[c].waiter_cnt.
//                - T3: Single-stage 56b AGU (folding +8 & parallel base+cfboff) + flat RR mux.
//                - F1: Beat path for single-field unit-stride, mask and whole-register ops: one
//                      8 B memory word per cycle for every EEW, offset, vstart and mask. The
//                      element path keeps strided, indexed, segmented and fault-only-first ops.
//                - F2: Store beats combine the current and previous 8 B source words (residue
//                      register) through one byte rotator, so no beat needs two VRF reads.

module vlsu_core
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b0,
    parameter int unsigned ST_TIDS                = 2, // in-flight stores (2..4); each one takes a load TID
    parameter int unsigned ADDR_W                 = VLSU_ADDR_W,
    parameter int unsigned DATA_W                 = VLSU_DATA_W,
    parameter int unsigned TID_W                  = VLSU_TID_W,
    parameter type         mem_req_t              = vlsu_mem_req_t,
    parameter type         mem_rsp_t              = vlsu_mem_rsp_t
) (
    input  logic                            clk_i,
    input  logic                            rst_ni,

    // Decoded micro-op dispatch from vpu_sequencer
    input  logic                            vlsu_disp_valid_i,
    output logic                            vlsu_disp_ready_o,
    input  vlsu_uop_t                       vlsu_disp_uop_i,
    input  logic                            vlsu_disp_commit_i,
    input  logic                            vlsu_disp_kill_i,

    // Deferred host commit/kill from vpu_sequencer
    input  logic                            vlsu_commit_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0]        vlsu_commit_cmd_id_i,
    input  logic                            vlsu_commit_kill_i,

    // Independent load / store completion pulses to vpu_sequencer
    output logic                            vlsu_ld_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0]        vlsu_ld_done_cmd_id_o,
    output logic                            vlsu_ff_vl_valid_o,
    output logic [VL_W-1:0]                 vlsu_ff_vl_o,
    output logic                            vlsu_ff_exc_o,
    output logic                            vlsu_st_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0]        vlsu_st_done_cmd_id_o,
    output logic                            vlsu_busy_o,

    // Shared VRF byte-granular scatter write ports (EARTH fan-out)
    output logic [VLSU_WR_PORTS-1:0]        vrf_wr_en_o,
    output logic [VLSU_WR_PORTS-1:0][4:0]   vrf_wr_vreg_o,
    output logic [VLSU_WR_PORTS-1:0][5:0]   vrf_wr_boff_o,
    output logic [VLSU_WR_PORTS-1:0][7:0]   vrf_wr_be_o,
    output logic [VLSU_WR_PORTS-1:0][63:0]  vrf_wr_data_o,

    // Shared VRF read ports (rd0 = store data, rd1 = load index, rd2 = store index) + v0 mask
    output logic [4:0]                      vrf_rd0_vreg_o,
    input  logic [VLEN-1:0]                 vrf_rd0_data_i,
    output logic [4:0]                      vrf_rd1_vreg_o,
    input  logic [VLEN-1:0]                 vrf_rd1_data_i,
    output logic [4:0]                      vrf_rd2_vreg_o,
    input  logic [VLEN-1:0]                 vrf_rd2_data_i,
    input  logic [VLEN-1:0]                 v0_mask_i,

    // Backend-agnostic memory request / response interface
    output logic                            mem_req_valid_o,
    input  logic                            mem_req_ready_i,
    output mem_req_t                        mem_req_o,
    input  logic                            mem_rsp_valid_i,
    output logic                            mem_rsp_ready_o,
    input  mem_rsp_t                        mem_rsp_i,

    // Explicit host <-> VLSU ordering handshake
    input  logic                            host_stbuf_empty_i,
    output logic                            vlsu_st_pending_o,
    output logic                            vlsu_st_addr_valid_o,
    output logic [ADDR_W-1:0]               vlsu_st_addr_o
);

  localparam int unsigned IQ_DEPTH        = 4;
  localparam int unsigned SQ_DEPTH        = 4;
  localparam int unsigned ST_MAX_INFLIGHT = ST_TIDS;                      // top TIDs for stores
  localparam int unsigned CQ_DEPTH        = (1 << TID_W) - ST_MAX_INFLIGHT; // TIDs 0..CQ_DEPTH-1 for loads
  localparam int unsigned ST_TID_BASE     = CQ_DEPTH;
  localparam int unsigned ST_SLOT_W       = (ST_MAX_INFLIGHT > 1) ? $clog2(ST_MAX_INFLIGHT) : 1;
  localparam int unsigned ST_CNT_W        = $clog2(ST_MAX_INFLIGHT + 1);
  localparam int unsigned MAX_WAITERS     = VLSU_WR_PORTS; // 8
  localparam int unsigned WORD_W          = ADDR_W - 3;

  // ---------------------------------------------------------------------------
  // 1. Internal State Types (IQ, CQ + Waiter Metadata, SQ + Inflight Store TIDs)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                     valid;
    logic                     committed;
    logic                     killed;
    vlsu_mode_e               mode;
    eew_e                     eew;
    eew_e                     idx_eew;
    logic                     is_ordered;
    logic                     is_ff;
    logic [2:0]               nf;
    logic [3:0]               regs_per_field;
    logic [VL_W-1:0]          vl;
    logic                     vm;
    logic                     no_wait;
    logic                     beat;          // F1: vl and expand_cnt count bytes, not elements
    logic [4:0]               vd;
    logic [4:0]               vs2;
    logic [ADDR_W-1:0]        base_addr;
    logic [ADDR_W-1:0]        stride_eff;
    logic [ADDR_W-1:0]        cur_addr;
    logic [VL_W-1:0]          init_rem;      // DSP-free strided vstart pre-step counter
    logic                     init_done;     // T1: registered (init_rem == 0)
    logic [VL_W-1:0]          expand_cnt;
    logic                     has_more;      // T1: registered (expand_cnt < vl)
    logic [2:0]               field_cnt;
    logic                     sub_phase;
    logic [VL_W-1:0]          pending_cnt;
    logic                     pend_zero;     // T1: registered (pending_cnt == 0)
    logic [SQ_DEPTH-1:0]      older_sq_mask;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
    logic                     ff_trunc;
    logic [VL_W-1:0]          ff_new_vl;
    logic                     ff_exc;
  } iq_entry_t;

  typedef enum logic [1:0] {
    CQ_FREE     = 2'd0,
    CQ_OPEN     = 2'd1,
    CQ_INFLIGHT = 2'd2
  } cq_state_e;

  typedef struct packed {
    logic       valid;
    logic       is_ff_split0;
    logic       is_ff_elem_last;
    logic [2:0] ff_field;
    logic [2:0] ff_bshift;
    logic [1:0] iq_idx;
    logic [4:0] vreg;
    logic [5:0] vrf_boff;
    logic [2:0] mem_boff;
    logic [7:0] be;       // VRF byte enables, relative to vrf_boff
  } cq_waiter_t;

  typedef struct packed {
    cq_state_e                    state;
    logic                         no_wait;
    logic                         is_ordered;
    logic                         is_ff;
    logic                         is_ff_seg;
    logic [1:0]                   ff_iq_idx;
    logic [VL_W-1:0]              ff_first_elem;
    logic [IQ_DEPTH-1:0]          iq_mask;       // D3: 4-bit summary of waiting IQs
    logic [WORD_W-1:0]            word_addr;
    logic [3:0]                   wait_cnt;
    logic [3:0]                   waiter_cnt;
    cq_waiter_t [MAX_WAITERS-1:0] waiters;
  } cq_entry_t;

  typedef struct packed {
    logic                     valid;
    logic                     committed;
    logic                     killed;
    vlsu_mode_e               mode;
    eew_e                     eew;
    eew_e                     idx_eew;
    logic                     is_ordered;
    logic [2:0]               nf;
    logic [3:0]               regs_per_field;
    logic [VL_W-1:0]          vl;
    logic                     vm;
    logic                     beat;          // F1: vl and issue_cnt count bytes, not elements
    logic [2:0]               rot;           // F2: constant source-to-memory byte rotation
    logic [4:0]               vs3;
    logic [4:0]               vs2;
    logic [ADDR_W-1:0]        base_addr;
    logic [ADDR_W-1:0]        stride_eff;
    logic [ADDR_W-1:0]        cur_addr;
    logic [VL_W-1:0]          init_rem;      // DSP-free strided vstart pre-step counter
    logic [WORD_W-1:0]        min_word;
    logic [WORD_W-1:0]        max_word;
    logic [VL_W-1:0]          issue_cnt;
    logic [2:0]               field_cnt;
    logic                     sub_phase;
    logic [ST_CNT_W-1:0]      inflight_cnt;
    logic [IQ_DEPTH-1:0]      older_iq_mask;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
  } sq_entry_t;

  typedef struct packed {
    logic        valid;
    logic [4:0]  vreg;
    logic [5:0]  boff;
    logic [7:0]  be;
    logic [63:0] data;
  } ff_seg_slot_t;

  typedef struct packed {
    logic              valid;
    logic [1:0]        sq_idx;
    logic [WORD_W-1:0] word_addr;
  } st_inflight_t;

  iq_entry_t    iq_q [IQ_DEPTH];
  cq_entry_t    cq_q [CQ_DEPTH];
  sq_entry_t    sq_q [SQ_DEPTH];
  st_inflight_t st_inflight_q [ST_MAX_INFLIGHT];

  always_comb begin
    vlsu_busy_o       = 1'b0;
    vlsu_st_pending_o = 1'b0;
    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (iq_q[i].valid && !iq_q[i].killed) vlsu_busy_o = 1'b1;
    end
    for (int s = 0; s < SQ_DEPTH; s++) begin
      if (sq_q[s].valid && !sq_q[s].killed) begin
        vlsu_busy_o       = 1'b1;
        vlsu_st_pending_o = 1'b1;
      end
    end
    for (int c = 0; c < CQ_DEPTH; c++) begin
      if (cq_q[c].state != CQ_FREE) vlsu_busy_o = 1'b1;
    end
    for (int t = 0; t < ST_MAX_INFLIGHT; t++) begin
      if (st_inflight_q[t].valid) begin
        vlsu_busy_o       = 1'b1;
        vlsu_st_pending_o = 1'b1;
      end
    end
  end

  logic [1:0] rr_iq_ptr_q;
  logic [1:0] sq_alloc_ptr_q;
  logic [1:0] sq_exec_ptr_q;

  // Fault-only-first split-element hold buffer (non-segmented crossing elements)
  logic        ff_hold_valid_q;
  logic [4:0]  ff_hold_vreg_q;
  logic [5:0]  ff_hold_boff_q;
  logic [7:0]  ff_hold_be_q;
  logic [63:0] ff_hold_data_q;

  // Fault-only-first atomic 1-element multi-field staging buffer (segmented vlseg*ff.v)
  ff_seg_slot_t ff_seg_buf_q [MAX_WAITERS];
  logic         ff_seg_commit_q;

  // Performance & FF diagnostic counters (simulation / debug)
  logic [63:0] vlsu_elem_req_cnt; // element pieces, or 8 B beats for F1 loads
  logic [63:0] vlsu_l1d_req_cnt;
  logic [63:0] vlsu_coalesced_cnt;
  logic [63:0] vlsu_store_req_cnt;
  logic [63:0] vlsu_ff_trunc_cnt;
  logic [63:0] vlsu_ff_exc_cnt;

  // ---------------------------------------------------------------------------
  // 2. Helper Functions (D5: Hierarchical EEW-Aligned Mux; D6: Zero-DSP Mult)
  // ---------------------------------------------------------------------------
  function automatic logic [8:0] elem_to_total_boff(
      input logic [VL_W-1:0] elem_idx,
      input eew_e            eew
  );
    unique case (eew)
      EEW_8:   return elem_idx[8:0];
      EEW_16:  return {elem_idx[7:0], 1'b0};
      EEW_32:  return {elem_idx[6:0], 2'b00};
      EEW_64:  return {elem_idx[5:0], 3'b000};
      default: return elem_idx[8:0];
    endcase
  endfunction

  // D5: Shared hierarchical 8:1 (64b) -> 2:1 (32b) -> 2:1 (16b) -> 2:1 (8b) extractor
  // Exploits natural EEW alignment of elem_to_total_boff for both indices & store data.
  function automatic logic [63:0] extract_aligned_elem(
      input logic [VLEN-1:0] vreg_data,
      input logic [5:0]      boff,
      input eew_e            eew
  );
    logic [63:0] w64;
    logic [31:0] w32;
    logic [15:0] w16;
    logic [7:0]  w8;
    w64 = vreg_data[{boff[5:3], 6'b000000} +: 64];
    w32 = boff[2] ? w64[63:32] : w64[31:0];
    w16 = boff[1] ? w32[31:16] : w32[15:0];
    w8  = boff[0] ? w16[15:8]  : w16[7:0];
    unique case (eew)
      EEW_8:   return {56'd0, w8};
      EEW_16:  return {48'd0, w16};
      EEW_32:  return {32'd0, w32};
      EEW_64:  return w64;
      default: return 64'd0;
    endcase
  endfunction

  function automatic logic [4:0] calc_field_vreg_off(
      input logic [2:0] fcnt,
      input logic [3:0] rpf
  );
    unique case (rpf)
      4'd1:    return {2'b00, fcnt};
      4'd2:    return {1'b0,  fcnt, 1'b0};
      4'd4:    return {       fcnt, 2'b00};
      default: return {2'b00, fcnt};
    endcase
  endfunction

  function automatic logic [6:0] calc_field_byte_off(
      input logic [2:0] fcnt,
      input eew_e       eew
  );
    unique case (eew)
      EEW_8:   return {4'b0000, fcnt};
      EEW_16:  return {3'b000,  fcnt, 1'b0};
      EEW_32:  return {2'b00,   fcnt, 2'b00};
      EEW_64:  return {1'b0,    fcnt, 3'b000};
      default: return {4'b0000, fcnt};
    endcase
  endfunction

  function automatic logic [6:0] calc_seg_elem_stride(
      input logic [2:0] nf,
      input eew_e       eew
  );
    automatic logic [3:0] nfields = {1'b0, nf} + 4'd1;
    unique case (eew)
      EEW_8:   return {3'b000, nfields};
      EEW_16:  return {2'b00,  nfields, 1'b0};
      EEW_32:  return {1'b0,   nfields, 2'b00};
      EEW_64:  return {        nfields, 3'b000};
      default: return {3'b000, nfields};
    endcase
  endfunction

  // D6: Zero-DSP shift-and-add computation of idx * (nf + 1) * eew_bytes (max 512 * 64 = 32768)
  function automatic logic [16:0] mul_idx_seg_nodsp(
      input logic [VL_W-1:0] idx,
      input logic [2:0]      nf,
      input eew_e            eew
  );
    logic [3:0]  nfields;
    logic [13:0] prod_nf;
    nfields = {1'b0, nf} + 4'd1;
    prod_nf = (nfields[0] ? {4'd0, idx}         : 14'd0)
            + (nfields[1] ? {3'd0, idx, 1'b0}   : 14'd0)
            + (nfields[2] ? {2'd0, idx, 2'b00}  : 14'd0)
            + (nfields[3] ? {1'd0, idx, 3'b000} : 14'd0);
    unique case (eew)
      EEW_8:   return {3'd0, prod_nf};
      EEW_16:  return {2'd0, prod_nf, 1'b0};
      EEW_32:  return {1'd0, prod_nf, 2'b00};
      EEW_64:  return {      prod_nf, 3'b000};
      default: return {3'd0, prod_nf};
    endcase
  endfunction

  // F1: bytes left in an 8 B beat that starts at byte cnt of an op ending at byte lim (0..8)
  function automatic logic [3:0] beat_bytes_left(input logic [VL_W-1:0] lim, input logic [VL_W-1:0] cnt);
    logic [VL_W-1:0] rem;
    rem = lim - cnt;
    return (|rem[VL_W-1:3]) ? 4'd8 : {1'b0, rem[2:0]};
  endfunction

  // F1: v0 mask of the 8 bytes starting at register-group byte pos. Byte i belongs to element
  // (pos + i) >> eew, so two adjacent v0 bytes always hold all mask bits needed.
  function automatic logic [7:0] beat_mask_lanes(
      input logic [VLEN-1:0] v0,
      input logic [8:0]      pos,
      input eew_e            eew
  );
    logic [8:0] e0;
    logic [5:0] q0, q1;
    logic [7:0] win, lanes;
    logic [3:0] rel;
    e0  = pos >> eew;
    q0  = e0[8:3];
    q1  = q0 + 6'd1; // wraps only past the last element, which the length bound masks off
    win = 8'({v0[{q1, 3'b000} +: 8], v0[{q0, 3'b000} +: 8]} >> e0[2:0]);
    for (int i = 0; i < 8; i++) begin
      unique case (eew)
        EEW_8:   rel = 4'(i);
        EEW_16:  rel = ({3'b000, pos[0]}   + 4'(i)) >> 1;
        EEW_32:  rel = ({2'b00,  pos[1:0]} + 4'(i)) >> 2;
        default: rel = ({1'b0,   pos[2:0]} + 4'(i)) >> 3;
      endcase
      lanes[i] = win[rel[2:0]];
    end
    return lanes;
  endfunction

  function automatic logic [2:0] nbytes_to_size(input logic [3:0] nb);
    if (nb == 4'd1)      return 3'd0;
    else if (nb == 4'd2) return 3'd1;
    else if (nb <= 4'd4) return 3'd2;
    else                 return 3'd3;
  endfunction

  // ---------------------------------------------------------------------------
  // 3. Dispatch Preparation (IQ / SQ Free Slots, Zero-DSP Bounding Box)
  // ---------------------------------------------------------------------------
  logic       iq_has_free;
  logic [1:0] iq_free_idx;
  logic       sq_has_free;

  always_comb begin
    iq_has_free = 1'b0;
    iq_free_idx = 2'd0;
    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (!iq_q[i].valid && !iq_has_free) begin
        iq_has_free = 1'b1;
        iq_free_idx = 2'(i);
      end
    end
  end

  assign sq_has_free       = !sq_q[sq_alloc_ptr_q].valid;
  assign vlsu_disp_ready_o = vlsu_disp_uop_i.is_store ? sq_has_free : iq_has_free;

  // D6: Zero-DSP effective stride, initial cur_addr, init_rem, and store bounding box
  logic [ADDR_W-1:0] disp_stride_eff;
  logic [ADDR_W-1:0] disp_start_addr;
  logic [VL_W-1:0]   disp_init_rem;
  logic [WORD_W-1:0] disp_min_word;
  logic [WORD_W-1:0] disp_max_word;
  logic              disp_beat;
  logic [VL_W-1:0]   disp_vl_bytes;

  always_comb begin
    automatic logic [6:0]        seg_span        = calc_seg_elem_stride(vlsu_disp_uop_i.nf, vlsu_disp_uop_i.eew);
    automatic logic [ADDR_W-1:0] base_p          = vlsu_disp_uop_i.base_addr[ADDR_W-1:0];
    automatic logic              disp_is_strided = (vlsu_disp_uop_i.mode == VLSU_STRIDED);
    automatic logic              disp_is_idx     = (vlsu_disp_uop_i.mode == VLSU_IDX_UNORD) ||
                                                   (vlsu_disp_uop_i.mode == VLSU_IDX_ORD);
    automatic logic [16:0]       vstart_off      = mul_idx_seg_nodsp(vlsu_disp_uop_i.vstart, vlsu_disp_uop_i.nf, vlsu_disp_uop_i.eew);
    automatic logic [16:0]       last_off        = mul_idx_seg_nodsp(vlsu_disp_uop_i.vl - 10'd1, vlsu_disp_uop_i.nf, vlsu_disp_uop_i.eew);
    automatic logic [ADDR_W-1:0] addr_first      = '0;
    automatic logic [ADDR_W-1:0] addr_hi         = '0;

    if (disp_is_strided) begin
      disp_stride_eff = vlsu_disp_uop_i.stride[ADDR_W-1:0];
      disp_start_addr = base_p;
      disp_init_rem   = vlsu_disp_uop_i.vstart;
    end else if (disp_is_idx) begin
      disp_stride_eff = {{(ADDR_W-7){1'b0}}, seg_span};
      disp_start_addr = base_p;
      disp_init_rem   = 10'd0;
    end else begin
      disp_stride_eff = {{(ADDR_W-7){1'b0}}, seg_span};
      addr_first      = base_p + {{(ADDR_W-17){1'b0}}, vstart_off};
      disp_start_addr = addr_first;
      disp_init_rem   = 10'd0;
    end

    if (disp_is_idx || disp_is_strided) begin
      // Conservative full-range bounding box for indexed & strided stores (eliminates 56x10 DSP mult)
      disp_min_word = '0;
      disp_max_word = {WORD_W{1'b1}};
    end else begin
      addr_hi       = base_p + {{(ADDR_W-17){1'b0}}, last_off} + {{(ADDR_W-7){1'b0}}, (seg_span - 7'd1)};
      disp_min_word = disp_start_addr[ADDR_W-1:3];
      disp_max_word = addr_hi[ADDR_W-1:3];
    end

    // F1: single-field contiguous ops move whole 8 B words. vlm/vsm and vs<n>r arrive with EEW=8
    // and vl<n>re<eew> with its encoded EEW, so the uop's eew (never vtype.vsew) scales vl and vstart.
    disp_beat     = (vlsu_disp_uop_i.nf == 3'd0) && !vlsu_disp_uop_i.is_ff &&
                    !disp_is_strided && !disp_is_idx;
    disp_vl_bytes = vlsu_disp_uop_i.vl << vlsu_disp_uop_i.eew;
  end

  // ---------------------------------------------------------------------------
  // 4. Single-Entry Shared AGU, Mask Skip, Unaligned Splitter & Memory RAW (T1+T3)
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0] iq_exp_active;

  always_comb begin
    for (int i = 0; i < IQ_DEPTH; i++) begin
      // T1: Purely registered 1-bit flags (single LUT6, zero 10-bit comparators)
      iq_exp_active[i] = iq_q[i].valid && iq_q[i].committed && !iq_q[i].killed &&
                         iq_q[i].init_done && iq_q[i].has_more &&
                         (!iq_q[i].is_ordered || iq_q[i].pend_zero);
    end
  end

  // Stage 4A: T3 flat 6-input LUT6 round-robin selector (rr_iq_ptr_q[1:0] + iq_exp_active[3:0])
  logic            cand_valid;
  logic [1:0]      cand_iq_idx;
  logic [VL_W-1:0] cand_elem_idx;
  logic [8:0]      cand_idx_boff;

  assign cand_valid = |iq_exp_active;
  always_comb begin
    unique case (rr_iq_ptr_q)
      2'd0: cand_iq_idx = iq_exp_active[0] ? 2'd0 : iq_exp_active[1] ? 2'd1 : iq_exp_active[2] ? 2'd2 : 2'd3;
      2'd1: cand_iq_idx = iq_exp_active[1] ? 2'd1 : iq_exp_active[2] ? 2'd2 : iq_exp_active[3] ? 2'd3 : 2'd0;
      2'd2: cand_iq_idx = iq_exp_active[2] ? 2'd2 : iq_exp_active[3] ? 2'd3 : iq_exp_active[0] ? 2'd0 : 2'd1;
      2'd3: cand_iq_idx = iq_exp_active[3] ? 2'd3 : iq_exp_active[0] ? 2'd0 : iq_exp_active[1] ? 2'd1 : 2'd2;
    endcase

    cand_elem_idx = iq_q[cand_iq_idx].expand_cnt;
    cand_idx_boff = elem_to_total_boff(cand_elem_idx, iq_q[cand_iq_idx].idx_eew);
  end

  // VRF read port 1 reads indexed offset vector vs2 for the selected candidate IQ
  assign vrf_rd1_vreg_o = iq_q[cand_iq_idx].vs2 + {2'b00, cand_idx_boff[8:6]};

  // Stage 4B: T3 flattened single-stage 56b AGU + single 4-entry RAW + single v0_mask_i mux
  logic              cand_is_idx;
  logic              cand_mask_skip;
  logic              cand_mask_skip_fire;
  logic              exp_valid;
  logic              exp_raw_blocked;
  logic [1:0]        exp_iq_idx;
  logic              exp_no_wait;
  logic              exp_is_ordered;
  logic              exp_is_ff;
  logic              exp_is_ff_seg;
  logic [2:0]        exp_field_cnt;
  logic [2:0]        exp_ff_bshift;
  logic              exp_ff_elem_last;
  logic [VL_W-1:0]   exp_elem_idx;
  logic [ADDR_W-1:0] exp_elem_addr;
  logic [WORD_W-1:0] exp_word_addr;
  logic [2:0]        exp_mem_boff;
  logic [7:0]        exp_be;
  logic [3:0]        exp_beat_bytes; // F1: bytes consumed by this beat, active or not
  logic [4:0]        exp_vreg;
  logic [5:0]        exp_vrf_boff;
  logic              exp_last_piece;

  always_comb begin
    automatic iq_entry_t         ce          = iq_q[cand_iq_idx];
    automatic logic [63:0]       idx_off     = extract_aligned_elem(vrf_rd1_data_i, cand_idx_boff[5:0], ce.idx_eew);
    automatic logic [6:0]        cfboff      = calc_field_byte_off(ce.field_cnt, ce.eew);
    automatic logic [6:0]        small_off   = 7'd0;
    automatic logic [ADDR_W-1:0] base_plus_f = ce.base_addr + {{(ADDR_W-7){1'b0}}, cfboff};
    automatic logic [ADDR_W-1:0] agu_op_a    = '0;
    automatic logic [ADDR_W-1:0] agu_op_b    = '0;
    automatic logic [ADDR_W-1:0] eaddr_eff   = '0;
    automatic logic [3:0]        esize       = eew_to_bytes(ce.eew);
    automatic logic [2:0]        boff0       = 3'd0;
    automatic logic [3:0]        avail0      = 4'd0;
    automatic logic              crosses     = 1'b0;
    automatic logic [8:0]        tot_boff    = elem_to_total_boff(cand_elem_idx, ce.eew);
    automatic logic [5:0]        vboff0      = tot_boff[5:0];
    automatic logic [WORD_W-1:0] swa         = '0;
    automatic logic              rblk        = 1'b0;
    automatic logic [3:0]        b_mem       = 4'd8 - {1'b0, ce.cur_addr[2:0]};
    automatic logic [3:0]        b_reg       = (&ce.expand_cnt[5:3]) ? (4'd8 - {1'b0, ce.expand_cnt[2:0]}) : 4'd8;
    automatic logic [3:0]        b_len       = beat_bytes_left(ce.vl, ce.expand_cnt);
    automatic logic [7:0]        b_be        = 8'd0;

    cand_is_idx    = (ce.mode == VLSU_IDX_UNORD) || (ce.mode == VLSU_IDX_ORD);
    exp_iq_idx     = cand_iq_idx;
    exp_no_wait    = ce.no_wait;
    exp_is_ordered = ce.is_ordered;
    exp_is_ff      = ce.is_ff;
    exp_is_ff_seg  = ce.is_ff && (ce.nf != 3'd0);
    exp_field_cnt  = ce.field_cnt;
    exp_elem_idx   = cand_elem_idx;

    // Single v0_mask_i bit-select on selected IQ (replaces 4 replicated 512:1 muxes)
    cand_mask_skip      = cand_valid && !ce.sub_phase && (ce.field_cnt == 3'd0) &&
                          !ce.vm && !v0_mask_i[cand_elem_idx[8:0]];
    // F1: a beat ends at the next memory word, VRF register or op boundary, whichever is first.
    // A register split leaves the address inside the same word, so its second half merges in the CQ.
    exp_beat_bytes = (b_mem < b_reg) ? b_mem : b_reg;
    if (b_len < exp_beat_bytes) exp_beat_bytes = b_len;
    b_be = nbytes_to_mask(exp_beat_bytes)
         & (ce.vm ? 8'hFF : beat_mask_lanes(v0_mask_i, ce.expand_cnt[8:0], ce.eew));
    if (ce.beat) cand_mask_skip = cand_valid && (b_be == 8'd0);
    cand_mask_skip_fire = cand_mask_skip &&
                          !(exp_is_ff_seg && (!ce.pend_zero || ff_seg_commit_q));

    // T3: Single-stage 56-bit AGU:
    //   - Folds sub_phase (+1 word == +8 bytes, preserving low 3-bit boff0!) into small_off.
    //   - For indexed sub_phase==0, base_addr + cfboff runs in parallel with VRF rd1 + extractor.
    small_off = (cand_is_idx && ce.sub_phase) ? 7'd8
                                              : (cfboff + (ce.sub_phase ? 7'd8 : 7'd0));
    agu_op_a  = (cand_is_idx && !ce.sub_phase) ? base_plus_f : ce.cur_addr;
    agu_op_b  = (cand_is_idx && !ce.sub_phase) ? idx_off[ADDR_W-1:0]
                                               : {{(ADDR_W-7){1'b0}}, small_off};
    eaddr_eff = agu_op_a + agu_op_b;

    boff0   = eaddr_eff[2:0];
    avail0  = 4'd8 - {1'b0, boff0};
    crosses = (esize > avail0);
    swa     = eaddr_eff[ADDR_W-1:3];

    if (!ce.sub_phase) begin
      exp_mem_boff   = boff0;
      exp_be         = nbytes_to_mask(crosses ? avail0 : esize);
      exp_vrf_boff   = vboff0;
      exp_ff_bshift  = 3'd0;
      exp_last_piece = !crosses;
    end else begin
      exp_mem_boff   = 3'd0;
      exp_be         = nbytes_to_mask(esize - avail0);
      exp_vrf_boff   = vboff0 + {2'b00, avail0};
      exp_ff_bshift  = avail0[2:0];
      exp_last_piece = 1'b1;
    end

    exp_elem_addr = eaddr_eff;
    exp_word_addr = swa;
    exp_vreg      = ce.vd + calc_field_vreg_off(ce.field_cnt, ce.regs_per_field) + {2'b00, tot_boff[8:6]};
    if (ce.beat) begin
      exp_be         = b_be;
      exp_vrf_boff   = ce.expand_cnt[5:0];
      exp_vreg       = ce.vd + {2'b00, ce.expand_cnt[8:6]};
      exp_last_piece = 1'b1;
    end

    // Single SQ_DEPTH (4-entry) RAW comparator
    rblk = 1'b0;
    for (int s = 0; s < SQ_DEPTH; s++) begin
      if (ce.older_sq_mask[s] && sq_q[s].valid && !sq_q[s].killed) begin
        if ((swa >= sq_q[s].min_word) && (swa <= sq_q[s].max_word)) begin
          rblk = 1'b1;
        end
      end
    end
    exp_raw_blocked  = rblk;
    exp_ff_elem_last = exp_is_ff_seg && exp_last_piece && (ce.field_cnt == ce.nf);
    exp_valid        = cand_valid && !cand_mask_skip && !exp_raw_blocked;
  end

  logic [VL_W-1:0]   st_cnt_step;
  logic [ADDR_W-1:0] st_addr_step;
  logic [VL_W-1:0]   exp_cnt_step;
  logic [ADDR_W-1:0] exp_addr_step;
  assign exp_cnt_step  = iq_q[cand_iq_idx].beat ? {{(VL_W-4){1'b0}}, exp_beat_bytes} : VL_W'(1);
  assign exp_addr_step = iq_q[cand_iq_idx].beat ? {{(ADDR_W-4){1'b0}}, exp_beat_bytes} : iq_q[cand_iq_idx].stride_eff;

  // ---------------------------------------------------------------------------
  // 5. Response Demux (Load TIDs from 0, Store TIDs at the top) & Direct 1-Hot CQ CAM (T2)
  // ---------------------------------------------------------------------------
  logic             rsp_fire;
  logic [TID_W-1:0] rsp_tid;
  logic             load_rsp_fire;
  logic [TID_W-1:0] load_rsp_idx;
  logic             st_rsp_fire;
  logic [ST_SLOT_W-1:0] st_rsp_slot;

  assign mem_rsp_ready_o = 1'b1;
  assign rsp_fire        = mem_rsp_valid_i && !mem_rsp_i.aborted;
  assign rsp_tid         = mem_rsp_i.tid[TID_W-1:0];
  assign load_rsp_fire   = rsp_fire && (rsp_tid < TID_W'(ST_TID_BASE));
  assign load_rsp_idx    = load_rsp_fire ? rsp_tid : '0;
  assign st_rsp_fire     = rsp_fire && (rsp_tid >= TID_W'(ST_TID_BASE));
  assign st_rsp_slot     = ST_SLOT_W'(rsp_tid - TID_W'(ST_TID_BASE));

  // T2: Direct 1-hot priority masks (eliminates 14->4 encode + 14:1 waiter_cnt mux + 4->14 decode)
  logic [CQ_DEPTH-1:0] cq_free_vec;
  logic [CQ_DEPTH-1:0] cq_alloc_oh;
  logic                cq_has_free;
  logic [CQ_DEPTH-1:0] cq_merge_cand;
  logic [CQ_DEPTH-1:0] cq_merge_oh;
  logic                cq_merge_any;
  logic                exp_do_merge;
  logic                exp_do_alloc;
  cq_waiter_t          exp_waiter_pkt;

  always_comb begin
    automatic logic [3:0] max_w = (exp_is_ff && !exp_is_ff_seg && ff_hold_valid_q) ? 4'(MAX_WAITERS - 1) : 4'(MAX_WAITERS);

    for (int i = 0; i < CQ_DEPTH; i++) begin
      // Free vector depends ONLY on registered cq_q[i].state (independent of exp_word_addr!)
      cq_free_vec[i] = (cq_q[i].state == CQ_FREE);

      // Parallel per-entry merge eligibility (D1: bypasses merge on vlseg*ff)
      cq_merge_cand[i] = 1'b0;
      if (ENABLE_VLSU_COALESCE && exp_valid && !exp_is_ordered && !exp_is_ff_seg &&
          (cq_q[i].word_addr == exp_word_addr) &&
          (cq_q[i].waiter_cnt < max_w)) begin
        if (exp_is_ff) begin
          if (cq_q[i].is_ff && !cq_q[i].is_ff_seg &&
              (cq_q[i].ff_iq_idx == exp_iq_idx) && (cq_q[i].state == CQ_OPEN)) begin
            cq_merge_cand[i] = 1'b1;
          end
        end else begin
          if (!cq_q[i].is_ff && !cq_q[i].is_ordered &&
              ((cq_q[i].state == CQ_OPEN) ||
               ((cq_q[i].state == CQ_INFLIGHT) && !(load_rsp_fire && (load_rsp_idx == TID_W'(i)))))) begin
            cq_merge_cand[i] = 1'b1;
          end
        end
      end
    end

    // Lowest-index 1-hot isolation via single CARRY4 (x & (~x + 1))
    cq_alloc_oh  = cq_free_vec   & (~cq_free_vec   + CQ_DEPTH'(1));
    cq_has_free  = |cq_free_vec;
    cq_merge_oh  = cq_merge_cand & (~cq_merge_cand + CQ_DEPTH'(1));
    cq_merge_any = |cq_merge_cand;

    exp_waiter_pkt = '{
      valid:           1'b1,
      is_ff_split0:    exp_is_ff && !exp_is_ff_seg && !exp_last_piece,
      is_ff_elem_last: exp_ff_elem_last,
      ff_field:        exp_field_cnt,
      ff_bshift:       exp_ff_bshift,
      iq_idx:          exp_iq_idx,
      vreg:            exp_vreg,
      vrf_boff:        exp_vrf_boff,
      mem_boff:        exp_mem_boff,
      be:              exp_be
    };
  end

  assign exp_do_merge = exp_valid && cq_merge_any;
  // FF loads issue strictly one 8 B word at a time (and wait for segmented element commit)
  assign exp_do_alloc = exp_valid && !cq_merge_any && cq_has_free
                     && (!exp_is_ff || (iq_q[exp_iq_idx].pend_zero && !ff_seg_commit_q));

  // ---------------------------------------------------------------------------
  // 6. WarpPool Store Bypass Path (Direct VRF Read, Unaligned Splitter, WAR/WAW)
  // ---------------------------------------------------------------------------
  logic                st_head_valid;
  logic                st_head_active;
  logic                st_head_mask_skip;
  logic [WORD_W-1:0]   st_sub_word_addr;
  logic [2:0]          st_sub_mem_boff;
  logic [3:0]          st_sub_nbytes;
  logic                st_sub_last_piece;
  logic [ADDR_W-1:0]   st_paddr;
  logic [2:0]          st_size;
  logic [DATA_W/8-1:0] st_be;
  logic [DATA_W-1:0]   st_wdata;
  logic                st_has_free_tid;
  logic [ST_SLOT_W-1:0] st_free_tid_slot;
  logic                st_waw_inflight;
  logic                st_war_blocked;
  logic [CQ_DEPTH-1:0] cq_war_flush;
  logic                req_store_valid;

  // Same-cycle release: a store response frees its TID and same-word block immediately, which
  // keeps 1 store/cycle with the default 2 TIDs across the registered mem_req skid in the backend.
  logic [ST_MAX_INFLIGHT-1:0] st_inflight_live;
  always_comb begin
    for (int t = 0; t < ST_MAX_INFLIGHT; t++) begin
      st_inflight_live[t] = st_inflight_q[t].valid && !(st_rsp_fire && (st_rsp_slot == ST_SLOT_W'(t)));
    end
  end

  // F2: byte cursor of the head store beat. When its bytes span two 8 B source words, the lower word
  // comes from the residue register and the VRF supplies the upper one, so LMUL register crossings
  // cost nothing. Every consumed beat reloads the residue, including beats skipped by the mask. Only
  // a first beat that already spans two words (vstart != 0) needs one priming cycle.
  logic [63:0] st_res_q;
  logic        st_res_valid_q;
  logic [3:0]  st_beat_bytes;
  logic        st_beat_span;
  logic        st_prime;
  logic        st_advance;
  logic [6:0]  st_src_word;
  logic [63:0] st_src_data;
  always_comb begin
    automatic sq_entry_t  sc    = sq_q[sq_exec_ptr_q];
    automatic logic [3:0] b_mem = 4'd8 - {1'b0, sc.cur_addr[2:0]};
    automatic logic [3:0] b_len = beat_bytes_left(sc.vl, sc.issue_cnt);
    st_beat_bytes = (b_len < b_mem) ? b_len : b_mem;
    st_beat_span  = sc.beat && (({1'b0, sc.issue_cnt[2:0]} + st_beat_bytes) > 4'd8);
    st_prime      = st_head_valid && st_beat_span && !st_res_valid_q;
    st_src_word   = sc.issue_cnt[9:3] + 7'(st_beat_span && st_res_valid_q);
  end

  // Direct read addresses of store data (vs3 -> rd0) & store index (vs2 -> rd2) from shared VRF
  logic [8:0] st_total_boff_comb;
  logic [8:0] st_idx_total_boff_comb;
  assign st_total_boff_comb     = sq_q[sq_exec_ptr_q].beat ? {st_src_word[5:0], 3'b000}
                                : elem_to_total_boff(sq_q[sq_exec_ptr_q].issue_cnt, sq_q[sq_exec_ptr_q].eew);
  assign st_idx_total_boff_comb = elem_to_total_boff(sq_q[sq_exec_ptr_q].issue_cnt, sq_q[sq_exec_ptr_q].idx_eew);
  assign vrf_rd0_vreg_o         = sq_q[sq_exec_ptr_q].vs3
                                + calc_field_vreg_off(sq_q[sq_exec_ptr_q].field_cnt, sq_q[sq_exec_ptr_q].regs_per_field)
                                + {2'b00, st_total_boff_comb[8:6]};
  assign vrf_rd2_vreg_o         = sq_q[sq_exec_ptr_q].vs2 + {2'b00, st_idx_total_boff_comb[8:6]};

  always_comb begin
    automatic sq_entry_t         sc               = sq_q[sq_exec_ptr_q];
    automatic logic              st_is_idx        = (sc.mode == VLSU_IDX_UNORD) || (sc.mode == VLSU_IDX_ORD);
    automatic logic [63:0]       st_idx_off       = extract_aligned_elem(vrf_rd2_data_i, st_idx_total_boff_comb[5:0], sc.idx_eew);
    automatic logic [6:0]        st_fboff         = calc_field_byte_off(sc.field_cnt, sc.eew);
    automatic logic [ADDR_W-1:0] st_elem_addr     = (st_is_idx ? (sc.base_addr + st_idx_off[ADDR_W-1:0]) : sc.cur_addr)
                                                  + {{(ADDR_W-7){1'b0}}, st_fboff};
    automatic logic [5:0]        st_vrf_boff      = st_total_boff_comb[5:0];
    automatic logic [3:0]        st_elem_size     = eew_to_bytes(sc.eew);
    automatic logic [2:0]        st_boff0         = st_elem_addr[2:0];
    automatic logic [3:0]        st_avail0        = 4'd8 - {1'b0, st_boff0};
    automatic logic              st_crosses       = (st_elem_size > st_avail0);
    // D5: EEW-aligned hierarchical extractor replaces 8x 64:1 byte-mux loop
    automatic logic [63:0]       st_elem_bytes64  = extract_aligned_elem(vrf_rd0_data_i, st_vrf_boff, sc.beat ? EEW_64 : sc.eew);
    automatic logic [63:0]       st_sub_data_lo   = 64'd0;
    automatic logic              has_older_waiter = 1'b0;
    automatic logic [7:0]        b_be             = 8'd0;
    automatic logic [63:0]       b_src            = 64'd0;

    if (!sc.sub_phase) begin
      st_sub_word_addr  = st_elem_addr[ADDR_W-1:3];
      st_sub_mem_boff   = st_boff0;
      st_sub_nbytes     = st_crosses ? st_avail0 : st_elem_size;
      st_sub_data_lo    = st_elem_bytes64;
      st_sub_last_piece = !st_crosses;
    end else begin
      st_sub_word_addr  = st_elem_addr[ADDR_W-1:3] + WORD_W'(1);
      st_sub_mem_boff   = 3'd0;
      st_sub_nbytes     = st_elem_size - st_avail0;
      st_sub_data_lo    = st_elem_bytes64 >> ({2'd0, st_avail0} * 6'd8);
      st_sub_last_piece = 1'b1;
    end

    st_paddr = {st_sub_word_addr, st_sub_mem_boff};
    st_size  = nbytes_to_size(st_sub_nbytes);
    st_be    = nbytes_to_mask(st_sub_nbytes) << st_sub_mem_boff;
    st_wdata = st_sub_data_lo << ({3'd0, st_sub_mem_boff} * 6'd8);

    st_src_data = st_elem_bytes64;
    b_be = nbytes_to_mask(st_beat_bytes)
         & (sc.vm ? 8'hFF : beat_mask_lanes(v0_mask_i, sc.issue_cnt[8:0], sc.eew));
    if (sc.beat) begin
      // F2: source byte k comes from the residue if it precedes the current word, then one rotation
      // by (source offset - memory offset), which is constant for the whole op, aligns all lanes.
      for (int k = 0; k < 8; k++) begin
        b_src[k*8 +: 8] = (st_beat_span && (3'(k) >= sc.issue_cnt[2:0])) ? st_res_q[k*8 +: 8]
                                                                         : st_src_data[k*8 +: 8];
      end
      for (int m = 0; m < 8; m++) begin
        st_wdata[m*8 +: 8] = b_src[{3'(m) + sc.rot, 3'b000} +: 8];
      end
      st_sub_word_addr  = sc.cur_addr[ADDR_W-1:3];
      st_sub_last_piece = 1'b1;
      st_paddr          = {st_sub_word_addr, 3'b000};
      st_size           = 3'd3;
      st_be             = b_be << sc.cur_addr[2:0];
    end

    st_head_valid     = sc.valid && sc.committed && !sc.killed && (sc.init_rem == 10'd0) && (sc.issue_cnt < sc.vl);
    st_head_mask_skip = st_head_valid && !sc.sub_phase && (sc.field_cnt == 3'd0) && !sc.vm && !v0_mask_i[sc.issue_cnt[8:0]];
    if (sc.beat) st_head_mask_skip = st_head_valid && !st_prime && (b_be == 8'd0);
    st_head_active    = st_head_valid && !st_head_mask_skip && !st_prime;

    // Free store TID slot & same-word inflight store WAW ordering
    st_has_free_tid  = 1'b0;
    st_free_tid_slot = '0;
    st_waw_inflight  = 1'b0;
    for (int t = 0; t < ST_MAX_INFLIGHT; t++) begin
      if (!st_inflight_live[t] && !st_has_free_tid) begin
        st_has_free_tid  = 1'b1;
        st_free_tid_slot = ST_SLOT_W'(t);
      end
      if (st_inflight_live[t] && (st_inflight_q[t].word_addr == st_sub_word_addr)) begin
        st_waw_inflight = 1'b1;
      end
    end

    // Memory WAR check: D3 uses 4-bit cq_q.iq_mask; D6 drops 28x 53-bit range comparators
    st_war_blocked = 1'b0;
    cq_war_flush   = '0;

    if (st_head_active) begin
      for (int i = 0; i < IQ_DEPTH; i++) begin
        if (sc.older_iq_mask[i] && iq_q[i].valid && !iq_q[i].killed && iq_q[i].has_more) begin
          st_war_blocked = 1'b1;
        end
      end

      for (int c = 0; c < CQ_DEPTH; c++) begin
        has_older_waiter = (cq_q[c].state != CQ_FREE) && (|(cq_q[c].iq_mask & sc.older_iq_mask));
        if (has_older_waiter) begin
          if (cq_q[c].word_addr == st_sub_word_addr) begin
            st_war_blocked = 1'b1;
          end
          if (cq_q[c].state == CQ_OPEN) begin
            cq_war_flush[c] = 1'b1;
          end
        end
      end
    end

    // Ordered indexed stores (vsoxei*) issue strictly one element/piece at a time to preserve program order
    // The host store-buffer gate (see host_order_stall below) is part of this term on purpose: ANDed in after it,
    // Vivado built the WAR check as a serial LUT chain, which cost 3 ns on the store address path.
    req_store_valid = st_head_active && (!ENABLE_HOST_ORDER_SYNC || host_stbuf_empty_i)
                   && st_has_free_tid && !st_war_blocked && !st_waw_inflight
                   && (!sc.is_ordered || (sc.inflight_cnt == '0));
  end

  // ---------------------------------------------------------------------------
  // 7. Simplified Load Selector & Memory Port Arbitration (D2: Decoupled from EXP)
  // ---------------------------------------------------------------------------
  logic [CQ_DEPTH-1:0] cq_ff_flush;
  logic [CQ_DEPTH-1:0] cq_issue_eligible;
  logic                req_load_valid;
  logic [TID_W-1:0]    req_load_idx;
  logic                host_order_stall;
  logic                sel_store_req;
  logic                sel_load_req;
  logic                store_req_fire;
  logic                load_req_fire;

  always_comb begin
    req_load_valid = 1'b0;
    req_load_idx   = '0;

    for (int i = 0; i < CQ_DEPTH; i++) begin
      // D2+T1: Purely registered inputs (severs IQ->VRF->AGU->CAM critical path from mem_req_o)
      cq_ff_flush[i] = (cq_q[i].state == CQ_OPEN) && cq_q[i].is_ff &&
                       (   !iq_q[cq_q[i].ff_iq_idx].has_more
                        || iq_q[cq_q[i].ff_iq_idx].killed
                        || iq_q[cq_q[i].ff_iq_idx].sub_phase
                        || cq_q[i].is_ff_seg );

      cq_issue_eligible[i] = (cq_q[i].state == CQ_OPEN)
                          && (   !ENABLE_VLSU_COALESCE
                              || cq_q[i].no_wait
                              || cq_q[i].is_ordered
                              || cq_war_flush[i]
                              || cq_ff_flush[i]
                              || (cq_q[i].waiter_cnt == 4'(MAX_WAITERS))
                              || !cq_has_free
                              || (cq_q[i].wait_cnt >= 4'(VLSU_COALESCE_WAIT)) );
    end

    // Priority 0: WAR-blocking older CQ entries flush immediately
    for (int i = 0; i < CQ_DEPTH; i++) begin
      if (!req_load_valid && cq_issue_eligible[i] && cq_war_flush[i]) begin
        req_load_valid = 1'b1;
        req_load_idx   = TID_W'(i);
      end
    end

    // Priority 1: any eligible even 64-bit word (addr[3]==0)
    if (!req_load_valid) begin
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if (!req_load_valid && cq_issue_eligible[i] && (cq_q[i].word_addr[0] == 1'b0)) begin
          req_load_valid = 1'b1;
          req_load_idx   = TID_W'(i);
        end
      end
    end

    // Priority 2: any eligible odd 64-bit word (addr[3]==1)
    if (!req_load_valid) begin
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if (!req_load_valid && cq_issue_eligible[i]) begin
          req_load_valid = 1'b1;
          req_load_idx   = TID_W'(i);
        end
      end
    end
  end

  // Optional host store-buffer ordering gate (0-cycle; completely bypassed when ENABLE_HOST_ORDER_SYNC==0).
  // No vector access, load or store, leaves while a retired scalar store is still on its way to memory:
  // a vector store that overtakes it would be overwritten by the older data. Every store the host reports
  // here is older than the waiting instruction, which gets its commit only after all of them have retired.
  // req_store_valid already contains the same condition.
  assign host_order_stall = ENABLE_HOST_ORDER_SYNC && !host_stbuf_empty_i;

  assign sel_store_req = req_store_valid;
  assign sel_load_req  = !req_store_valid && req_load_valid && !host_order_stall;

  // Line-level / address store visibility for external host coherence monitoring
  assign vlsu_st_addr_valid_o = sel_store_req;
  assign vlsu_st_addr_o       = sel_store_req ? st_paddr : '0;

  assign mem_req_valid_o = sel_store_req || sel_load_req;
  always_comb begin
    mem_req_o            = '0;
    mem_req_o.op         = sel_store_req ? VLSU_MEM_OP_STORE : VLSU_MEM_OP_LOAD;
    mem_req_o.addr       = sel_store_req ? st_paddr
                                         : {cq_q[req_load_idx].word_addr, 3'b000};
    mem_req_o.tid        = sel_store_req ? (TID_W'(ST_TID_BASE) + TID_W'(st_free_tid_slot))
                                         : req_load_idx;
    mem_req_o.size       = sel_store_req ? st_size  : 3'd3;
    mem_req_o.be         = sel_store_req ? st_be    : {(DATA_W/8){1'b1}};
    mem_req_o.wdata      = sel_store_req ? st_wdata : '0;
    mem_req_o.cacheable  = 1'b1;
    mem_req_o.bufferable = 1'b1;
    mem_req_o.idempotent = 1'b1;
  end

  assign store_req_fire = sel_store_req && mem_req_ready_i;
  assign st_advance     = st_prime || st_head_mask_skip || store_req_fire;
  assign st_cnt_step    = sq_q[sq_exec_ptr_q].beat ? {{(VL_W-4){1'b0}}, st_beat_bytes} : VL_W'(1);
  assign st_addr_step   = sq_q[sq_exec_ptr_q].beat ? {{(ADDR_W-4){1'b0}}, st_beat_bytes} : sq_q[sq_exec_ptr_q].stride_eff;
  assign load_req_fire  = sel_load_req  && mem_req_ready_i;

  // ---------------------------------------------------------------------------
  // 8. EARTH Load Fan-Out to Shared VRF, 4-Bit Popcount & Completion Selection
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0][3:0]    iq_rsp_dec;
  logic [MAX_WAITERS-1:0][63:0] rsp_shifted_data;
  logic        ff_split0_hit;
  logic [4:0]  ff_split0_vreg;
  logic [5:0]  ff_split0_boff;
  logic [7:0]  ff_split0_be;
  logic [63:0] ff_split0_data;

  always_comb begin
    automatic cq_waiter_t wt    = '0;
    automatic logic [3:0] cnt_i = 4'd0;
    vrf_wr_en_o      = '0;
    vrf_wr_vreg_o    = '0;
    vrf_wr_boff_o    = '0;
    vrf_wr_be_o      = '0;
    vrf_wr_data_o    = '0;
    rsp_shifted_data = '0;
    iq_rsp_dec       = '0;
    ff_split0_hit    = 1'b0;
    ff_split0_vreg   = 5'd0;
    ff_split0_boff   = 6'd0;
    ff_split0_be     = 8'd0;
    ff_split0_data   = 64'd0;

    if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
      for (int w = 0; w < MAX_WAITERS; w++) begin
        wt = cq_q[load_rsp_idx].waiters[w];
        rsp_shifted_data[w] = mem_rsp_i.rdata[DATA_W-1:0] >> ({3'd0, wt.mem_boff} * 6'd8);
        if (wt.valid) begin
          // Segmented FF stages into ff_seg_buf_q and commits atomically on element completion
          if (!cq_q[load_rsp_idx].is_ff_seg && !iq_q[wt.iq_idx].killed && !mem_rsp_i.error) begin
            if (wt.is_ff_split0) begin
              // Hold lower piece of an unaligned non-seg FF element until its upper piece succeeds
              ff_split0_hit  = 1'b1;
              ff_split0_vreg = wt.vreg;
              ff_split0_boff = wt.vrf_boff;
              ff_split0_be   = wt.be;
              ff_split0_data = rsp_shifted_data[w];
            end else begin
              vrf_wr_en_o[w]   = 1'b1;
              vrf_wr_vreg_o[w] = wt.vreg;
              vrf_wr_boff_o[w] = wt.vrf_boff;
              vrf_wr_be_o[w]   = wt.be;
              vrf_wr_data_o[w] = rsp_shifted_data[w];
            end
          end
        end
      end

      // D3: 4-bit popcount per IQ (replaces 8-stage 10-bit adder cascade)
      for (int i = 0; i < IQ_DEPTH; i++) begin
        cnt_i = 4'd0;
        for (int w = 0; w < MAX_WAITERS; w++) begin
          if (cq_q[load_rsp_idx].waiters[w].valid && (cq_q[load_rsp_idx].waiters[w].iq_idx == 2'(i))) begin
            cnt_i = cnt_i + 4'd1;
          end
        end
        iq_rsp_dec[i] = cnt_i;
      end

      // Commit previously held non-seg FF split0 piece once its upper piece succeeds on port MAX_WAITERS-1
      if (cq_q[load_rsp_idx].is_ff && !cq_q[load_rsp_idx].is_ff_seg && ff_hold_valid_q &&
          !iq_q[cq_q[load_rsp_idx].ff_iq_idx].killed && !mem_rsp_i.error) begin
        vrf_wr_en_o[MAX_WAITERS-1]   = 1'b1;
        vrf_wr_vreg_o[MAX_WAITERS-1] = ff_hold_vreg_q;
        vrf_wr_boff_o[MAX_WAITERS-1] = ff_hold_boff_q;
        vrf_wr_be_o[MAX_WAITERS-1]   = ff_hold_be_q;
        vrf_wr_data_o[MAX_WAITERS-1] = ff_hold_data_q;
      end
    end else if (ff_seg_commit_q) begin
      // Atomic 1-cycle multi-field VRF commit for completed vlseg*ff.v element
      for (int f = 0; f < MAX_WAITERS; f++) begin
        if (ff_seg_buf_q[f].valid) begin
          vrf_wr_en_o[f]   = 1'b1;
          vrf_wr_vreg_o[f] = ff_seg_buf_q[f].vreg;
          vrf_wr_boff_o[f] = ff_seg_buf_q[f].boff;
          vrf_wr_be_o[f]   = ff_seg_buf_q[f].be;
          vrf_wr_data_o[f] = ff_seg_buf_q[f].data;
        end
      end
    end
  end

  // Load completion pulse: pick one finished IQ per cycle (guarantees zero lost pulses)
  logic       ld_done_sel;
  logic [1:0] ld_done_iq_idx;

  always_comb begin
    ld_done_sel    = 1'b0;
    ld_done_iq_idx = 2'd0;
    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (!ld_done_sel && iq_q[i].valid && iq_q[i].committed && !iq_q[i].killed &&
          !iq_q[i].has_more && iq_q[i].pend_zero &&
          !(iq_q[i].is_ff && ff_seg_commit_q)) begin
        ld_done_sel    = 1'b1;
        ld_done_iq_idx = 2'(i);
      end
    end
  end

  assign vlsu_ld_done_valid_o  = ld_done_sel;
  assign vlsu_ld_done_cmd_id_o = iq_q[ld_done_iq_idx].cmd_id;
  assign vlsu_ff_vl_valid_o    = ld_done_sel && iq_q[ld_done_iq_idx].ff_trunc;
  assign vlsu_ff_vl_o          = iq_q[ld_done_iq_idx].ff_new_vl;
  assign vlsu_ff_exc_o         = ld_done_sel && iq_q[ld_done_iq_idx].ff_exc;

  // Store completion pulse: in-order at sq_exec_ptr_q
  logic st_head_done;
  assign st_head_done = sq_q[sq_exec_ptr_q].valid && sq_q[sq_exec_ptr_q].committed &&
                        !sq_q[sq_exec_ptr_q].killed &&
                        (sq_q[sq_exec_ptr_q].issue_cnt >= sq_q[sq_exec_ptr_q].vl) &&
                        (sq_q[sq_exec_ptr_q].inflight_cnt == '0);

  assign vlsu_st_done_valid_o  = st_head_done;
  assign vlsu_st_done_cmd_id_o = sq_q[sq_exec_ptr_q].cmd_id;

  // ---------------------------------------------------------------------------
  // 9. Sequential State Updates (IQ, CQ, SQ, Inflight Store TIDs, Counters)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rr_iq_ptr_q        <= 2'd0;
      sq_alloc_ptr_q     <= 2'd0;
      sq_exec_ptr_q      <= 2'd0;
      st_res_valid_q     <= 1'b0;
      ff_hold_valid_q    <= 1'b0;
      ff_hold_vreg_q     <= 5'd0;
      ff_hold_boff_q     <= 6'd0;
      ff_hold_be_q       <= 8'd0;
      ff_hold_data_q     <= 64'd0;
      ff_seg_commit_q    <= 1'b0;
      for (int f = 0; f < MAX_WAITERS; f++) ff_seg_buf_q[f] <= '0;
      vlsu_elem_req_cnt  <= 64'd0;
      vlsu_l1d_req_cnt   <= 64'd0;
      vlsu_coalesced_cnt <= 64'd0;
      vlsu_store_req_cnt <= 64'd0;
      vlsu_ff_trunc_cnt  <= 64'd0;
      vlsu_ff_exc_cnt    <= 64'd0;
      for (int i = 0; i < IQ_DEPTH; i++) iq_q[i] <= '0;
      for (int i = 0; i < CQ_DEPTH; i++) cq_q[i] <= '0;
      for (int i = 0; i < SQ_DEPTH; i++) sq_q[i] <= '0;
      for (int t = 0; t < ST_MAX_INFLIGHT; t++) st_inflight_q[t] <= '0;
    end else begin
      // 0) Clear segmented FF staging buffer after its atomic 1-cycle VRF commit
      if (ff_seg_commit_q && !(load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT))) begin
        ff_seg_commit_q <= 1'b0;
        for (int f = 0; f < MAX_WAITERS; f++) begin
          ff_seg_buf_q[f].valid <= 1'b0;
        end
      end

      // 1) Age wait_cnt for OPEN CQ entries
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if ((cq_q[i].state == CQ_OPEN) && (cq_q[i].wait_cnt < 4'hF)) begin
          cq_q[i].wait_cnt <= cq_q[i].wait_cnt + 4'd1;
        end
      end

      // 2) Deferred commit / kill from vpu_sequencer (gated on !killed && !committed to prevent cmd_id aliasing)
      if (vlsu_commit_valid_i) begin
        for (int s = 0; s < SQ_DEPTH; s++) begin
          if (sq_q[s].valid && !sq_q[s].killed && !sq_q[s].committed &&
              (sq_q[s].cmd_id == vlsu_commit_cmd_id_i)) begin
            if (vlsu_commit_kill_i) begin
              sq_q[s].killed <= 1'b1;
            end else begin
              sq_q[s].committed <= 1'b1;
            end
          end
        end
        for (int i = 0; i < IQ_DEPTH; i++) begin
          if (iq_q[i].valid && !iq_q[i].killed && !iq_q[i].committed &&
              (iq_q[i].cmd_id == vlsu_commit_cmd_id_i)) begin
            if (vlsu_commit_kill_i) begin
              iq_q[i].killed <= 1'b1;
            end else begin
              iq_q[i].committed <= 1'b1;
            end
          end
        end
      end

      // 3) Free completed or killed IQ entries, step DSP-free strided vstart, and update pending_cnt/pend_zero
      for (int i = 0; i < IQ_DEPTH; i++) begin
        if (iq_q[i].valid) begin
          automatic logic            exp_inc_i = (exp_do_merge || exp_do_alloc) && (exp_iq_idx == 2'(i));
          automatic logic [VL_W-1:0] nxt_pend  = iq_q[i].pending_cnt + {9'd0, exp_inc_i} - {6'd0, iq_rsp_dec[i]};

          // D6+T1: DSP-free strided vstart address pre-step (0 cycles when vstart == 0)
          if (!iq_q[i].killed && !iq_q[i].init_done) begin
            iq_q[i].cur_addr <= iq_q[i].cur_addr + iq_q[i].stride_eff;
            iq_q[i].init_rem <= iq_q[i].init_rem - 10'd1;
            if (iq_q[i].init_rem == 10'd1) begin
              iq_q[i].init_done <= 1'b1;
            end
          end

          // T1: Unified pending_cnt + pend_zero update (covers response dec & expansion inc simultaneously)
          if (exp_inc_i || (iq_rsp_dec[i] != 4'd0)) begin
            iq_q[i].pending_cnt <= nxt_pend;
            iq_q[i].pend_zero   <= (nxt_pend == 10'd0);
          end

          // Release completed IQ (after pulsing vlsu_ld_done) or drained killed IQ
          if ((ld_done_sel && (ld_done_iq_idx == 2'(i))) ||
              (iq_q[i].killed && iq_q[i].pend_zero)) begin
            iq_q[i].valid <= 1'b0;
            if (iq_q[i].is_ff) begin
              ff_hold_valid_q <= 1'b0;
              ff_seg_commit_q <= 1'b0;
              for (int f = 0; f < MAX_WAITERS; f++) begin
                ff_seg_buf_q[f].valid <= 1'b0;
              end
            end
            for (int s = 0; s < SQ_DEPTH; s++) begin
              sq_q[s].older_iq_mask[i] <= 1'b0;
            end
          end
        end
      end

      // D6: DSP-free strided vstart address pre-step for SQ entries
      for (int s = 0; s < SQ_DEPTH; s++) begin
        if (sq_q[s].valid && !sq_q[s].killed && (sq_q[s].init_rem != 10'd0)) begin
          sq_q[s].cur_addr <= sq_q[s].cur_addr + sq_q[s].stride_eff;
          sq_q[s].init_rem <= sq_q[s].init_rem - 10'd1;
        end
      end

      // 4) Load response frees CQ entry & handles Fault-Only-First (vle*ff / vlseg*ff)
      if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
        cq_q[load_rsp_idx].state      <= CQ_FREE;
        cq_q[load_rsp_idx].is_ordered <= 1'b0;
        cq_q[load_rsp_idx].is_ff      <= 1'b0;
        cq_q[load_rsp_idx].is_ff_seg  <= 1'b0;
        cq_q[load_rsp_idx].iq_mask    <= '0;
        cq_q[load_rsp_idx].waiter_cnt <= 4'd0;
        cq_q[load_rsp_idx].wait_cnt   <= 4'd0;
        for (int w = 0; w < MAX_WAITERS; w++) begin
          cq_q[load_rsp_idx].waiters[w].valid <= 1'b0;
        end

        if (cq_q[load_rsp_idx].is_ff) begin
          automatic logic [1:0] fiq = cq_q[load_rsp_idx].ff_iq_idx;
          if (mem_rsp_i.error) begin
            // Halt remaining expansion on fault; discard partial element state; truncate vl if elem > 0
            ff_hold_valid_q <= 1'b0;
            ff_seg_commit_q <= 1'b0;
            for (int f = 0; f < MAX_WAITERS; f++) begin
              ff_seg_buf_q[f].valid <= 1'b0;
            end
            if (iq_q[fiq].valid && !iq_q[fiq].killed) begin
              iq_q[fiq].expand_cnt <= iq_q[fiq].vl;
              iq_q[fiq].has_more   <= 1'b0;
              iq_q[fiq].field_cnt  <= 3'd0;
              iq_q[fiq].sub_phase  <= 1'b0;
              if (cq_q[load_rsp_idx].ff_first_elem == 10'd0) begin
                iq_q[fiq].ff_exc <= 1'b1;
                vlsu_ff_exc_cnt  <= vlsu_ff_exc_cnt + 64'd1;
              end else begin
                iq_q[fiq].ff_trunc  <= 1'b1;
                iq_q[fiq].ff_new_vl <= cq_q[load_rsp_idx].ff_first_elem;
                vlsu_ff_trunc_cnt   <= vlsu_ff_trunc_cnt + 64'd1;
              end
            end
          end else if (cq_q[load_rsp_idx].is_ff_seg) begin
            // D1: Single-waiter update (is_ff_seg bypasses CQ merge -> only waiters[0] is valid)
            automatic cq_waiter_t wt0 = cq_q[load_rsp_idx].waiters[0];
            if (iq_q[fiq].valid && !iq_q[fiq].killed && wt0.valid) begin
              automatic logic [2:0]  fslot   = wt0.ff_field;
              automatic logic [63:0] sd0     = rsp_shifted_data[0];
              automatic logic [7:0]  bm0     = wt0.be;
              automatic logic [7:0]  bm_sh   = bm0 << wt0.ff_bshift;
              automatic logic [63:0] sd_sh   = sd0 << ({3'd0, wt0.ff_bshift} * 6'd8);
              if (wt0.ff_bshift == 3'd0) begin
                ff_seg_buf_q[fslot].valid <= 1'b1;
                ff_seg_buf_q[fslot].vreg  <= wt0.vreg;
                ff_seg_buf_q[fslot].boff  <= wt0.vrf_boff;
                ff_seg_buf_q[fslot].be    <= bm0;
                ff_seg_buf_q[fslot].data  <= sd0;
              end else begin
                ff_seg_buf_q[fslot].valid <= 1'b1;
                ff_seg_buf_q[fslot].be    <= ff_seg_buf_q[fslot].be | bm_sh;
                for (int b = 0; b < 8; b++) begin
                  if (bm_sh[b]) begin
                    ff_seg_buf_q[fslot].data[b*8 +: 8] <= sd_sh[b*8 +: 8];
                  end
                end
              end
              if (wt0.is_ff_elem_last) begin
                ff_seg_commit_q <= 1'b1;
              end
            end
          end else if (ff_split0_hit) begin
            ff_hold_valid_q <= 1'b1;
            ff_hold_vreg_q  <= ff_split0_vreg;
            ff_hold_boff_q  <= ff_split0_boff;
            ff_hold_be_q    <= ff_split0_be;
            ff_hold_data_q  <= ff_split0_data;
          end else if (ff_hold_valid_q) begin
            ff_hold_valid_q <= 1'b0;
          end
        end
      end

      // 5) Load memory request transitions CQ OPEN -> INFLIGHT
      if (load_req_fire) begin
        cq_q[req_load_idx].state <= CQ_INFLIGHT;
        vlsu_l1d_req_cnt         <= vlsu_l1d_req_cnt + 64'd1;
      end

      // 6) IQ -> CQ expansion: T2 direct 1-hot per-entry CQ writes + unified IQ advance
      for (int c = 0; c < CQ_DEPTH; c++) begin
        if (exp_do_merge && cq_merge_oh[c]) begin
          cq_q[c].waiters[cq_q[c].waiter_cnt[2:0]] <= exp_waiter_pkt;
          cq_q[c].iq_mask[exp_iq_idx]              <= 1'b1;
          cq_q[c].waiter_cnt                       <= cq_q[c].waiter_cnt + 4'd1;
        end else if (exp_do_alloc && cq_alloc_oh[c]) begin
          cq_q[c].state         <= CQ_OPEN;
          cq_q[c].no_wait       <= exp_no_wait;
          cq_q[c].is_ordered    <= exp_is_ordered;
          cq_q[c].is_ff         <= exp_is_ff;
          cq_q[c].is_ff_seg     <= exp_is_ff_seg;
          cq_q[c].ff_iq_idx     <= exp_iq_idx;
          cq_q[c].ff_first_elem <= exp_elem_idx;
          cq_q[c].iq_mask       <= (IQ_DEPTH'(1) << exp_iq_idx);
          cq_q[c].word_addr     <= exp_word_addr;
          cq_q[c].wait_cnt      <= 4'd0;
          cq_q[c].waiter_cnt    <= 4'd1;
          cq_q[c].waiters[0]    <= exp_waiter_pkt;
          for (int w = 1; w < MAX_WAITERS; w++) begin
            cq_q[c].waiters[w].valid <= 1'b0;
          end
        end
      end

      if (cand_mask_skip_fire) begin
        automatic logic [VL_W-1:0] nxt_exp = iq_q[cand_iq_idx].expand_cnt + exp_cnt_step;
        iq_q[cand_iq_idx].expand_cnt <= nxt_exp;
        iq_q[cand_iq_idx].has_more   <= (nxt_exp < iq_q[cand_iq_idx].vl);
        iq_q[cand_iq_idx].cur_addr   <= iq_q[cand_iq_idx].cur_addr + exp_addr_step;
        rr_iq_ptr_q <= cand_iq_idx + 2'd1;
      end else if (exp_do_merge || exp_do_alloc) begin
        if (exp_last_piece) begin
          iq_q[exp_iq_idx].sub_phase <= 1'b0;
          if (iq_q[exp_iq_idx].field_cnt == iq_q[exp_iq_idx].nf) begin
            automatic logic [VL_W-1:0] nxt_exp = iq_q[exp_iq_idx].expand_cnt + exp_cnt_step;
            iq_q[exp_iq_idx].field_cnt  <= 3'd0;
            iq_q[exp_iq_idx].expand_cnt <= nxt_exp;
            iq_q[exp_iq_idx].has_more   <= (nxt_exp < iq_q[exp_iq_idx].vl);
            iq_q[exp_iq_idx].cur_addr   <= iq_q[exp_iq_idx].cur_addr + exp_addr_step;
            // Alternate between streams on every beat: a stream that kept the port would also take
            // every MSHR and DRAM slot, and delay e.g. the index load of a following gather
            rr_iq_ptr_q <= exp_iq_idx + 2'd1;
          end else begin
            iq_q[exp_iq_idx].field_cnt <= iq_q[exp_iq_idx].field_cnt + 3'd1;
          end
        end else begin
          iq_q[exp_iq_idx].sub_phase <= 1'b1;
          if (cand_is_idx) begin
            iq_q[exp_iq_idx].cur_addr <= exp_elem_addr;
          end
        end

        vlsu_elem_req_cnt <= vlsu_elem_req_cnt + 64'd1;
        if (exp_do_merge) begin
          vlsu_coalesced_cnt <= vlsu_coalesced_cnt + 64'd1;
        end
      end else if (cand_valid) begin
        // Rotate round-robin pointer when selected IQ is blocked (RAW, FF wait, or CQ full)
        rr_iq_ptr_q <= cand_iq_idx + 2'd1;
      end

      // 7) Store response & Store issue updates
      if (st_rsp_fire && st_inflight_q[st_rsp_slot].valid) begin
        automatic logic [1:0] rsq = st_inflight_q[st_rsp_slot].sq_idx;
        st_inflight_q[st_rsp_slot].valid <= 1'b0;
        if (sq_q[rsq].valid) begin
          sq_q[rsq].inflight_cnt <= sq_q[rsq].inflight_cnt - ST_CNT_W'(1);
        end
      end

      if (st_head_mask_skip) begin
        sq_q[sq_exec_ptr_q].issue_cnt <= sq_q[sq_exec_ptr_q].issue_cnt + st_cnt_step;
        sq_q[sq_exec_ptr_q].cur_addr  <= sq_q[sq_exec_ptr_q].cur_addr + st_addr_step;
      end else if (store_req_fire) begin
        st_inflight_q[st_free_tid_slot].valid     <= 1'b1;
        st_inflight_q[st_free_tid_slot].sq_idx    <= sq_exec_ptr_q;
        st_inflight_q[st_free_tid_slot].word_addr <= st_sub_word_addr;

        // Handle simultaneous store issue + store response for the same sq_exec_ptr_q
        if (st_rsp_fire && st_inflight_q[st_rsp_slot].valid &&
            (st_inflight_q[st_rsp_slot].sq_idx == sq_exec_ptr_q)) begin
          sq_q[sq_exec_ptr_q].inflight_cnt <= sq_q[sq_exec_ptr_q].inflight_cnt;
        end else begin
          sq_q[sq_exec_ptr_q].inflight_cnt <= sq_q[sq_exec_ptr_q].inflight_cnt + ST_CNT_W'(1);
        end

        if (st_sub_last_piece) begin
          sq_q[sq_exec_ptr_q].sub_phase <= 1'b0;
          if (sq_q[sq_exec_ptr_q].field_cnt == sq_q[sq_exec_ptr_q].nf) begin
            sq_q[sq_exec_ptr_q].field_cnt <= 3'd0;
            sq_q[sq_exec_ptr_q].issue_cnt <= sq_q[sq_exec_ptr_q].issue_cnt + st_cnt_step;
            sq_q[sq_exec_ptr_q].cur_addr  <= sq_q[sq_exec_ptr_q].cur_addr + st_addr_step;
          end else begin
            sq_q[sq_exec_ptr_q].field_cnt <= sq_q[sq_exec_ptr_q].field_cnt + 3'd1;
          end
        end else begin
          sq_q[sq_exec_ptr_q].sub_phase <= 1'b1;
        end

        vlsu_store_req_cnt <= vlsu_store_req_cnt + 64'd1;
      end

      // Advance sq_exec_ptr_q when head store completes or was killed
      if (st_advance) begin
        st_res_valid_q <= 1'b1;
      end
      if (st_head_done || (sq_q[sq_exec_ptr_q].valid && sq_q[sq_exec_ptr_q].killed)) begin
        st_res_valid_q            <= 1'b0;
        sq_q[sq_exec_ptr_q].valid <= 1'b0;
        sq_exec_ptr_q             <= sq_exec_ptr_q + 2'd1;
        for (int i = 0; i < IQ_DEPTH; i++) begin
          iq_q[i].older_sq_mask[sq_exec_ptr_q] <= 1'b0;
        end
      end

      // 8) Accept newly dispatched load or store micro-op (discard if same-cycle kill)
      if (vlsu_disp_valid_i && vlsu_disp_ready_o && !vlsu_disp_kill_i) begin
        if (!vlsu_disp_uop_i.is_store) begin
          iq_q[iq_free_idx].valid          <= 1'b1;
          iq_q[iq_free_idx].committed      <= vlsu_disp_commit_i;
          iq_q[iq_free_idx].killed         <= 1'b0;
          iq_q[iq_free_idx].mode           <= vlsu_disp_uop_i.mode;
          iq_q[iq_free_idx].eew            <= vlsu_disp_uop_i.eew;
          iq_q[iq_free_idx].idx_eew        <= vlsu_disp_uop_i.idx_eew;
          iq_q[iq_free_idx].is_ordered     <= vlsu_disp_uop_i.is_ordered;
          iq_q[iq_free_idx].is_ff          <= vlsu_disp_uop_i.is_ff;
          iq_q[iq_free_idx].nf             <= vlsu_disp_uop_i.nf;
          iq_q[iq_free_idx].regs_per_field <= vlsu_disp_uop_i.regs_per_field;
          iq_q[iq_free_idx].vl             <= disp_beat ? disp_vl_bytes : vlsu_disp_uop_i.vl;
          iq_q[iq_free_idx].vm             <= vlsu_disp_uop_i.vm;
          iq_q[iq_free_idx].no_wait        <= disp_beat; // a beat gains little from waiting for merges
          iq_q[iq_free_idx].beat           <= disp_beat;
          iq_q[iq_free_idx].vd             <= vlsu_disp_uop_i.vd_vs3;
          iq_q[iq_free_idx].vs2            <= vlsu_disp_uop_i.vs2;
          iq_q[iq_free_idx].base_addr      <= vlsu_disp_uop_i.base_addr[ADDR_W-1:0];
          iq_q[iq_free_idx].stride_eff     <= disp_stride_eff;
          iq_q[iq_free_idx].cur_addr       <= disp_start_addr;
          iq_q[iq_free_idx].init_rem       <= disp_init_rem;
          iq_q[iq_free_idx].init_done      <= (disp_init_rem == 10'd0);
          iq_q[iq_free_idx].expand_cnt     <= disp_beat ? (vlsu_disp_uop_i.vstart << vlsu_disp_uop_i.eew)
                                                        : vlsu_disp_uop_i.vstart;
          iq_q[iq_free_idx].has_more       <= (vlsu_disp_uop_i.vstart < vlsu_disp_uop_i.vl);
          iq_q[iq_free_idx].field_cnt      <= 3'd0;
          iq_q[iq_free_idx].sub_phase      <= 1'b0;
          iq_q[iq_free_idx].pending_cnt    <= 10'd0;
          iq_q[iq_free_idx].pend_zero      <= 1'b1;
          iq_q[iq_free_idx].cmd_id         <= vlsu_disp_uop_i.cmd_id;
          iq_q[iq_free_idx].ff_trunc       <= 1'b0;
          iq_q[iq_free_idx].ff_new_vl      <= 10'd0;
          iq_q[iq_free_idx].ff_exc         <= 1'b0;
          for (int s = 0; s < SQ_DEPTH; s++) begin
            iq_q[iq_free_idx].older_sq_mask[s] <= sq_q[s].valid && !sq_q[s].killed &&
                !((st_head_done || sq_q[sq_exec_ptr_q].killed) && (2'(s) == sq_exec_ptr_q));
          end
        end else begin
          sq_q[sq_alloc_ptr_q].valid          <= 1'b1;
          sq_q[sq_alloc_ptr_q].committed      <= vlsu_disp_commit_i;
          sq_q[sq_alloc_ptr_q].killed         <= 1'b0;
          sq_q[sq_alloc_ptr_q].mode           <= vlsu_disp_uop_i.mode;
          sq_q[sq_alloc_ptr_q].eew            <= vlsu_disp_uop_i.eew;
          sq_q[sq_alloc_ptr_q].idx_eew        <= vlsu_disp_uop_i.idx_eew;
          sq_q[sq_alloc_ptr_q].is_ordered     <= vlsu_disp_uop_i.is_ordered;
          sq_q[sq_alloc_ptr_q].nf             <= vlsu_disp_uop_i.nf;
          sq_q[sq_alloc_ptr_q].regs_per_field <= vlsu_disp_uop_i.regs_per_field;
          sq_q[sq_alloc_ptr_q].vl             <= disp_beat ? disp_vl_bytes : vlsu_disp_uop_i.vl;
          sq_q[sq_alloc_ptr_q].beat           <= disp_beat;
          sq_q[sq_alloc_ptr_q].rot            <= 3'd0 - vlsu_disp_uop_i.base_addr[2:0];
          sq_q[sq_alloc_ptr_q].vm             <= vlsu_disp_uop_i.vm;
          sq_q[sq_alloc_ptr_q].vs3            <= vlsu_disp_uop_i.vd_vs3;
          sq_q[sq_alloc_ptr_q].vs2            <= vlsu_disp_uop_i.vs2;
          sq_q[sq_alloc_ptr_q].base_addr      <= vlsu_disp_uop_i.base_addr[ADDR_W-1:0];
          sq_q[sq_alloc_ptr_q].stride_eff     <= disp_stride_eff;
          sq_q[sq_alloc_ptr_q].cur_addr       <= disp_start_addr;
          sq_q[sq_alloc_ptr_q].init_rem       <= disp_init_rem;
          sq_q[sq_alloc_ptr_q].min_word       <= disp_min_word;
          sq_q[sq_alloc_ptr_q].max_word       <= disp_max_word;
          sq_q[sq_alloc_ptr_q].issue_cnt      <= disp_beat ? (vlsu_disp_uop_i.vstart << vlsu_disp_uop_i.eew)
                                                           : vlsu_disp_uop_i.vstart;
          sq_q[sq_alloc_ptr_q].field_cnt      <= 3'd0;
          sq_q[sq_alloc_ptr_q].sub_phase      <= 1'b0;
          sq_q[sq_alloc_ptr_q].inflight_cnt   <= '0;
          sq_q[sq_alloc_ptr_q].cmd_id         <= vlsu_disp_uop_i.cmd_id;
          for (int i = 0; i < IQ_DEPTH; i++) begin
            sq_q[sq_alloc_ptr_q].older_iq_mask[i] <= iq_q[i].valid && !iq_q[i].killed &&
                !(ld_done_sel && (ld_done_iq_idx == 2'(i)));
          end
          sq_alloc_ptr_q <= sq_alloc_ptr_q + 2'd1;
        end
      end
    end
  end

  // F2: reset-free residue payload
  always_ff @(posedge clk_i) begin
    if (st_advance) st_res_q <= st_src_data;
  end

`ifndef SYNTHESIS
  initial begin
    if (ST_TIDS < 2 || ST_TIDS > 4) $fatal(1, "[vlsu_core] ST_TIDS must be 2, 3 or 4");
  end

  // F2: a spanning beat must combine with exactly the source word before the one on the read port
  logic [6:0] st_res_word_q;
  always_ff @(posedge clk_i) if (st_advance) st_res_word_q <= st_src_word;
  a_st_residue_sync : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (st_head_valid && st_beat_span && st_res_valid_q) |-> (st_src_word == st_res_word_q + 7'd1))
  else $error("[vlsu_core] store residue out of step with the byte cursor");
  a_st_beat_be : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (sel_store_req && sq_q[sq_exec_ptr_q].beat) |-> (st_be != 8'd0))
  else $error("[vlsu_core] store beat without active bytes");

  final begin
    $display("[vlsu_top] ENABLE_VLSU_COALESCE=%0d VLSU_COALESCE_WAIT=%0d vlsu_elem_req_cnt=%0d vlsu_l1d_req_cnt=%0d vlsu_coalesced_cnt=%0d vlsu_store_req_cnt=%0d vlsu_ff_trunc_cnt=%0d vlsu_ff_exc_cnt=%0d",
             ENABLE_VLSU_COALESCE, VLSU_COALESCE_WAIT, vlsu_elem_req_cnt, vlsu_l1d_req_cnt,
             vlsu_coalesced_cnt, vlsu_store_req_cnt, vlsu_ff_trunc_cnt, vlsu_ff_exc_cnt);
  end
`endif

endmodule
