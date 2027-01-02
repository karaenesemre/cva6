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
//                      WAR bitmask + registered waiter counts per IQ (iq_cnt).
//                - D5: Hierarchical EEW-aligned extractors + v0_mask_i muxes.
//                - T1: Registered has_more / init_done / pend_zero flags per IQ entry.
//                - T2: Direct 1-hot cq_merge_oh / cq_alloc_oh + local cq_q[c].waiter_cnt.
//                - T3: Single-stage 56b AGU (folding +8 & parallel base+cfboff) + flat RR mux.
//                - F1: Beat path for single-field unit-stride, mask and whole-register ops: one
//                      8 B memory word per cycle for every EEW, offset, vstart and mask. The
//                      element path keeps strided, indexed, segmented and fault-only-first ops.
//                - F2: Store beats combine the current and previous 8 B source words (residue
//                      register) through one byte rotator, so no beat needs two VRF reads.
//                - W1: Two 64-bit VRF write ports instead of one per waiter. Responses go through a
//                      TID-indexed buffer, and elements of one response that share a VRF word are
//                      written together (section 8). A write that loses its bank waits in the write stage.
//                - Q1: The VRF is read synchronously, 64 bits at a time. Index and store data words are fetched
//                      ahead into small LUTRAM queues (section 4).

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

    // VRF write ports: one 64-bit word each, never both in the same bank. ready is for both together.
    output logic      [VLSU_WR_PORTS-1:0]       vrf_wr_valid_o,
    input  logic                                vrf_wr_ready_i,
    output vrf_word_t [VLSU_WR_PORTS-1:0]       vrf_wr_o,
    output logic      [VLSU_WR_PORTS-1:0][7:0]  vrf_wr_be_o,
    output logic      [VLSU_WR_PORTS-1:0][63:0] vrf_wr_data_o,

    // VRF read ports (0 = store data, 1 = load index, 2 = store index) + v0 mask. Data comes with ready.
    output logic      [2:0]                 vrf_rd_valid_o,
    input  logic      [2:0]                 vrf_rd_ready_i,
    output vrf_word_t [2:0]                 vrf_rd_o,
    input  logic      [2:0][63:0]           vrf_rd_data_i,
    input  logic      [VLEN-1:0]            v0_mask_i,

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
  localparam int unsigned MAX_WAITERS     = 8; // elements (or beats) that can share one response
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
    CQ_INFLIGHT = 2'd2,
    CQ_WRITE    = 2'd3   // response arrived, some of its VRF words are not selected yet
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
    logic [IQ_DEPTH-1:0][3:0]     iq_cnt;        // waiter_cnt per IQ entry
    vrf_word_t                    word0;         // W1: VRF words of the first write cycle, in different banks
    vrf_word_t                    word1;
    logic                         word1_valid;
    logic                         more_words;    // W1: the waiters may need more than word0 and word1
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
    vrf_word_t   word;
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

  // Fault-only-first split-element hold buffer (non-segmented crossing elements): the memory word with the
  // lower piece, which is written together with the upper piece once that one has succeeded
  logic        ff_hold_valid_q;
  logic [2:0]  ff_hold_mem_boff_q; // the lower piece is bytes mem_boff..7 of the held word
  logic [7:0]  ff_hold_be_q;       // its lanes in the VRF word that both pieces share
  logic [63:0] ff_hold_data_q;

  // Fault-only-first 1-element multi-field staging buffer (segmented vlseg*ff.v), one VRF word per field.
  // It is written only when every field of the element has succeeded, two fields per cycle.
  ff_seg_slot_t ff_seg_buf_q [8];
  logic         ff_seg_commit_q;
  logic [1:0]   ff_seg_iq_q;
  logic [1:0]   ff_seg_cnt_q;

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

  // D5: Shared hierarchical 2:1 (32b) -> 2:1 (16b) -> 2:1 (8b) extractor
  // Exploits natural EEW alignment of elem_to_total_boff for both indices & store data.
  function automatic logic [63:0] extract_aligned_elem(
      input logic [63:0] w64,
      input logic [2:0]  boff,
      input eew_e        eew
  );
    logic [31:0] w32;
    logic [15:0] w16;
    logic [7:0]  w8;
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

  // Q1: is this the last element in its 64-bit VRF word?
  function automatic logic elem_ends_word(input logic [2:0] elem_idx, input eew_e eew);
    unique case (eew)
      EEW_8:   return &elem_idx[2:0];
      EEW_16:  return &elem_idx[1:0];
      EEW_32:  return elem_idx[0];
      default: return 1'b1;
    endcase
  endfunction

  function automatic logic [7:0] rotl8(input logic [7:0] b, input logic [2:0] n);
    return 8'({b, b} >> (4'd8 - {1'b0, n}));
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
  logic              disp_idx;
  logic [5:0]        disp_idx_first, disp_idx_last; // Q1: index words of elements vstart and vl-1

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
    automatic logic [8:0]        idx_first_b     = elem_to_total_boff(vlsu_disp_uop_i.vstart, vlsu_disp_uop_i.idx_eew);
    automatic logic [8:0]        idx_last_b      = elem_to_total_boff(vlsu_disp_uop_i.vl - 10'd1, vlsu_disp_uop_i.idx_eew);

    disp_idx       = disp_is_idx;
    disp_idx_first = idx_first_b[8:3];
    disp_idx_last  = idx_last_b[8:3];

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
  // 4. Q1: VRF Operand Fetch for Load Index, Store Data and Store Index
  // ---------------------------------------------------------------------------
  // A granted word is written into its queue at the end of the request cycle. There is one queue of two words per
  // IQ entry for load indices, and one each for store data and store index, because stores run in order. The
  // requests follow the order in which the expander and the store head use the words. Two words are enough for one
  // word per cycle.
  // The first word is asked for in the dispatch cycle, when its register number is still in the micro-op, and the
  // rest from the queue entry. So an access that finds the queues empty starts as early as with a VRF that is read
  // in the same cycle. The register locks are open at dispatch, which means that the data is in the VRF. If the VRF
  // refuses, or vstart != 0, or the first element may be masked out, the entry also asks for the first word.
  // Whether something is dispatched, and what, is known late in the cycle. So ports 0 and 1 ask for the registers in
  // the micro-op whenever they have nothing else to do, and the dispatch only decides if the word is kept.
  logic [IQ_DEPTH-1:0]      li_more_q;            // index words left to fetch
  logic [IQ_DEPTH-1:0]      li_ok_q;              // next index is in the queue, or the load has no index
  logic [IQ_DEPTH-1:0][1:0] li_cnt_q;
  logic [IQ_DEPTH-1:0][5:0] li_word_q, li_last_q; // next and last index word, counted from vs2
  logic [IQ_DEPTH-1:0]      li_req;
  logic [1:0]               li_sel;
  logic                     li_disp;              // first index word of the load that is being dispatched
  logic                     li_push, li_pop;
  logic                     disp_first;           // dispatch of an access that starts with word 0 of its registers
  logic [IQ_DEPTH-1:0][8:0]  iq_idx_boff;       // byte offset of the next index
  logic [IQ_DEPTH-1:0][63:0] li_data;           // word with the next index, read before the expander selects a load

  always_comb begin
    for (int i = 0; i < IQ_DEPTH; i++) begin
      li_req[i] = iq_q[i].valid && !iq_q[i].killed && li_more_q[i] && !li_cnt_q[i][1];
    end
    // An empty queue first
    li_sel = 2'd0;
    for (int i = IQ_DEPTH-1; i >= 0; i--) if (li_req[i])                             li_sel = 2'(i);
    for (int i = IQ_DEPTH-1; i >= 0; i--) if (li_req[i] && (li_cnt_q[i] == 2'd0)) li_sel = 2'(i);
  end
  assign disp_first        = vlsu_disp_valid_i && vlsu_disp_ready_o && !vlsu_disp_kill_i && (vlsu_disp_uop_i.vstart == '0);
  assign li_disp           = disp_first && !vlsu_disp_uop_i.is_store && disp_idx && !(|li_req) && vrf_rd_ready_i[1];
  assign vrf_rd_valid_o[1] = 1'b1;
  assign vrf_rd_o[1].vreg  = (|li_req) ? (iq_q[li_sel].vs2 + {2'b00, li_word_q[li_sel][5:3]}) : vlsu_disp_uop_i.vs2;
  assign vrf_rd_o[1].word  = (|li_req) ? li_word_q[li_sel][2:0] : 3'd0;
  assign li_push           = (|li_req) && vrf_rd_ready_i[1];

  // Stores: each generator works on the head, or ahead on a younger store that is committed and so cannot be
  // killed. *_done_q: all words of the store are fetched. If a killed store leaves the head, both restart.
  logic [SQ_DEPTH-1:0] sd_done_q, si_done_q;
  logic [1:0]          sd_ptr_q, si_ptr_q;
  logic                sd_run_q, si_run_q;     // position registers are in use, else the store starts
  logic [1:0]          sd_cnt_q, si_cnt_q;
  logic                sd_wptr_q, sd_rptr_q, si_wptr_q, si_rptr_q;
  logic [VL_W-1:0]     sd_pos_q, sd_pos, sd_pos_nxt;       // byte position in the register group of a field
  logic [2:0]          sd_field_q, sd_field, sd_field_nxt;
  logic [6:0]          si_word_q, si_word;                 // index word, counted from vs2
  logic                sd_act, sd_more, sd_skip, sd_push, sd_pop, sd_disp;
  logic                si_act, si_more, si_push, si_pop, si_disp;
  logic                st_disp; // first word of a store that is being dispatched, as the head or committed
  (* ram_style = "distributed" *) logic [63:0] sd_data_q [2];
  (* ram_style = "distributed" *) logic [63:0] si_data_q [2];

  assign st_disp = disp_first && vlsu_disp_uop_i.is_store && ((sq_alloc_ptr_q == sq_exec_ptr_q) || vlsu_disp_commit_i);
  // A generator that waits at the free entry has nothing else to do. The index comes through port 1, as for a load.
  assign sd_disp = st_disp && (sd_ptr_q == sq_alloc_ptr_q) && ((vlsu_disp_uop_i.nf == 3'd0) || vlsu_disp_uop_i.vm);
  assign si_disp = st_disp && (si_ptr_q == sq_alloc_ptr_q) && disp_idx && !si_cnt_q[1] && !(|li_req) && vrf_rd_ready_i[1];

  always_comb begin
    automatic sq_entry_t se = sq_q[sd_ptr_q];
    sd_act   = se.valid && !se.killed && !sd_done_q[sd_ptr_q] && ((sd_ptr_q == sq_exec_ptr_q) || se.committed);
    sd_pos   = sd_run_q ? sd_pos_q   : (se.beat ? se.issue_cnt : (se.issue_cnt << se.eew));
    sd_field = sd_run_q ? sd_field_q : 3'd0;
    sd_more  = sd_pos < (se.beat ? se.vl : (se.vl << se.eew));
    // Fields: a word per element and field, in element order. Masked elements are left out, as in the head.
    sd_skip  = (se.nf != 3'd0) && !se.vm && (sd_field == 3'd0) && !v0_mask_i[9'(sd_pos >> se.eew)];

    sd_pos_nxt   = {sd_pos[VL_W-1:3] + (VL_W-3)'(1), 3'b000};
    sd_field_nxt = 3'd0;
    if (se.nf != 3'd0) begin
      sd_pos_nxt = sd_pos + VL_W'(eew_to_bytes(se.eew));
      if (!sd_skip && (sd_field != se.nf)) begin
        sd_pos_nxt   = sd_pos;
        sd_field_nxt = sd_field + 3'd1;
      end
    end

    vrf_rd_valid_o[0] = sd_act && sd_more && !sd_skip && !sd_cnt_q[1];
    vrf_rd_o[0].vreg  = se.vs3 + calc_field_vreg_off(sd_field, se.regs_per_field) + {2'b00, sd_pos[8:6]};
    vrf_rd_o[0].word  = sd_pos[5:3];
    if (!se.valid) begin
      vrf_rd_valid_o[0] = !sd_cnt_q[1];
      vrf_rd_o[0]       = '{vreg: vlsu_disp_uop_i.vd_vs3, word: 3'd0};
      sd_pos_nxt        = (vlsu_disp_uop_i.nf == 3'd0) ? VL_W'(8) : '0;
      sd_field_nxt      = (vlsu_disp_uop_i.nf == 3'd0) ? 3'd0     : 3'd1;
    end
  end
  assign sd_push = vrf_rd_valid_o[0] && vrf_rd_ready_i[0] && (sq_q[sd_ptr_q].valid || sd_disp);

  always_comb begin
    automatic sq_entry_t  se      = sq_q[si_ptr_q];
    automatic logic       is_idx  = (se.mode == VLSU_IDX_UNORD) || (se.mode == VLSU_IDX_ORD);
    automatic logic [8:0] first_b = elem_to_total_boff(se.issue_cnt, se.idx_eew);
    automatic logic [8:0] last_b  = elem_to_total_boff(se.vl - VL_W'(1), se.idx_eew);
    si_act  = se.valid && !se.killed && !si_done_q[si_ptr_q] && ((si_ptr_q == sq_exec_ptr_q) || se.committed);
    si_word = si_run_q ? si_word_q : {1'b0, first_b[8:3]};
    si_more = is_idx && (si_run_q || (se.issue_cnt < se.vl)) && (si_word <= {1'b0, last_b[8:3]});

    vrf_rd_valid_o[2] = si_act && si_more && !si_cnt_q[1];
    vrf_rd_o[2].vreg  = se.vs2 + {2'b00, si_word[5:3]};
    vrf_rd_o[2].word  = si_word[2:0];
    if (!se.valid) si_word = 7'd0;
  end
  assign si_push = (vrf_rd_valid_o[2] && vrf_rd_ready_i[2]) || si_disp;

  always_ff @(posedge clk_i) begin
    if (sd_push) sd_data_q[sd_wptr_q] <= vrf_rd_data_i[0];
    if (si_push) si_data_q[si_wptr_q] <= vrf_rd_data_i[vrf_rd_valid_o[2] ? 2 : 1];
  end

  for (genvar i = 0; i < IQ_DEPTH; i++) begin : gen_li
    (* ram_style = "distributed" *) logic [63:0] li_data_q [2];
    always_ff @(posedge clk_i) begin
      if ((li_push && (li_sel == 2'(i))) || (li_disp && (iq_free_idx == 2'(i)))) begin
        li_data_q[li_push ? li_word_q[i][0] : 1'b0] <= vrf_rd_data_i[1];
      end
    end
    assign iq_idx_boff[i] = elem_to_total_boff(iq_q[i].expand_cnt, iq_q[i].idx_eew);
    assign li_data[i]     = li_data_q[iq_idx_boff[i][3]];
  end

  // ---------------------------------------------------------------------------
  // 4A. Single-Entry Shared AGU, Mask Skip, Unaligned Splitter & Memory RAW (T1+T3)
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0] iq_exp_active;

  always_comb begin
    for (int i = 0; i < IQ_DEPTH; i++) begin
      // T1: Purely registered 1-bit flags (single LUT6, zero 10-bit comparators). A killed entry is never
      // committed and a completed one has no more elements, so valid and killed are not needed (a_exp_active).
      iq_exp_active[i] = iq_q[i].committed && iq_q[i].init_done && iq_q[i].has_more && li_ok_q[i] &&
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
    cand_idx_boff = iq_idx_boff[cand_iq_idx];
  end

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
  vrf_word_t         exp_vrf_word;   // W1: VRF word of this piece (does not depend on the AGU)
  logic              exp_vrf_cross;  // W1: a beat that also reaches into the next word of the register
  logic              exp_last_piece;

  always_comb begin
    automatic iq_entry_t         ce          = iq_q[cand_iq_idx];
    automatic logic [63:0]       idx_off     = extract_aligned_elem(li_data[cand_iq_idx], cand_idx_boff[2:0],
                                                                    ce.idx_eew);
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
    automatic logic [SQ_DEPTH-1:0] raw_hit   = '0;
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
    //   - For indexed sub_phase==0, base_addr + cfboff runs in parallel with index queue + extractor.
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
    exp_vrf_word.vreg = exp_vreg;
    exp_vrf_word.word = ce.beat ? ce.expand_cnt[5:3] : tot_boff[5:3];
    exp_vrf_cross     = ce.beat && (({1'b0, ce.expand_cnt[2:0]} + exp_beat_bytes) > 4'd8);

    // Single SQ_DEPTH (4-entry) RAW comparator
    for (int s = 0; s < SQ_DEPTH; s++) begin
      raw_hit[s] = (ce.older_sq_mask[s] && sq_q[s].valid && !sq_q[s].killed)
                 & (swa >= sq_q[s].min_word) & (swa <= sq_q[s].max_word);
    end
    exp_raw_blocked  = |raw_hit;
    exp_ff_elem_last = exp_is_ff_seg && exp_last_piece && (ce.field_cnt == ce.nf);
    exp_valid        = cand_valid && !cand_mask_skip && !exp_raw_blocked;
  end

  // The index word is used up with its last element. The queue starts empty for a new load, so the word that stays
  // behind after the last element of a load does no harm.
  assign li_pop = cand_is_idx && elem_ends_word(cand_elem_idx[2:0], iq_q[cand_iq_idx].idx_eew) &&
                  (cand_mask_skip_fire || (exp_fire && exp_last_piece &&
                                           (iq_q[cand_iq_idx].field_cnt == iq_q[cand_iq_idx].nf)));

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
  logic [CQ_DEPTH-1:0] cq_exp_word_hit;
  logic                wr_stall;       // the write stage waits for its VRF banks (section 8)
  logic                exp_do_merge;
  logic                exp_do_alloc;
  logic                exp_alloc_ok;
  logic                exp_fire;       // the piece goes to the CQ: exp_do_merge or exp_do_alloc
  cq_waiter_t          exp_waiter_pkt;

  always_comb begin
    for (int i = 0; i < CQ_DEPTH; i++) begin
      // Free vector depends ONLY on registered cq_q[i].state (independent of exp_word_addr!)
      cq_free_vec[i] = (cq_q[i].state == CQ_FREE);

      // Parallel per-entry merge eligibility (D1: bypasses merge on vlseg*ff)
      cq_merge_cand[i] = 1'b0;
      if (ENABLE_VLSU_COALESCE && !exp_is_ordered && !exp_is_ff_seg &&
          (cq_q[i].word_addr == exp_word_addr) &&
          (cq_q[i].waiter_cnt < 4'(MAX_WAITERS))) begin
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

    // W1: is the VRF word of the new piece already one of the two words of the entry?
    for (int i = 0; i < CQ_DEPTH; i++) begin
      cq_exp_word_hit[i] = (exp_vrf_word == cq_q[i].word0) ||
                           (cq_q[i].word1_valid && (exp_vrf_word == cq_q[i].word1));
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
  // FF loads issue strictly one 8 B word at a time (and wait for segmented element commit). The entry in the write
  // stage is free already, but must keep its waiters until they are written.
  assign exp_alloc_ok = cq_has_free && !(wr_stall && cq_alloc_oh[wr_idx_q])
                     && (!exp_is_ff || (iq_q[exp_iq_idx].pend_zero && !ff_seg_commit_q));
  assign exp_do_alloc = exp_valid && !cq_merge_any && exp_alloc_ok;
  assign exp_fire     = exp_valid && (cq_merge_any || exp_alloc_ok);

  // ---------------------------------------------------------------------------
  // 6. WarpPool Store Bypass Path (Unaligned Splitter, WAR/WAW)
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
  // comes from the residue register and the data queue supplies the upper one, so LMUL register crossings
  // cost nothing. Every word leaves the queue with the first beat that uses it, including beats skipped by the
  // mask, and stays in the residue for the rest. Only a first beat that already spans two words (vstart != 0)
  // needs one priming cycle.
  logic [63:0] st_res_q;
  logic        st_res_valid_q;
  logic [3:0]  st_beat_bytes;
  logic        st_beat_span;
  logic        st_prime;
  logic        st_advance;
  logic        st_use_res;  // the residue holds the word with the first byte of the beat
  logic        st_src_need; // the head needs the front of the data queue
  logic        st_elem_done;
  logic        st_last_elem;
  logic [63:0] st_src_data;
  always_comb begin
    automatic sq_entry_t  sc    = sq_q[sq_exec_ptr_q];
    automatic logic [3:0] b_mem = 4'd8 - {1'b0, sc.cur_addr[2:0]};
    automatic logic [3:0] b_len = beat_bytes_left(sc.vl, sc.issue_cnt);
    st_beat_bytes = (b_len < b_mem) ? b_len : b_mem;
    st_beat_span  = sc.beat && (({1'b0, sc.issue_cnt[2:0]} + st_beat_bytes) > 4'd8);
    st_prime      = st_head_valid && st_beat_span && !st_res_valid_q;
    st_use_res    = sc.beat && st_res_valid_q && (sc.issue_cnt[2:0] != 3'd0);
    st_src_need   = !st_use_res || st_beat_span;
  end

  always_comb begin
    automatic sq_entry_t         sc               = sq_q[sq_exec_ptr_q];
    automatic logic              st_is_idx        = (sc.mode == VLSU_IDX_UNORD) || (sc.mode == VLSU_IDX_ORD);
    automatic logic [8:0]        st_idx_boff      = elem_to_total_boff(sc.issue_cnt, sc.idx_eew);
    automatic logic [63:0]       st_idx_off       = extract_aligned_elem(si_data_q[si_rptr_q], st_idx_boff[2:0], sc.idx_eew);
    automatic logic [6:0]        st_fboff         = calc_field_byte_off(sc.field_cnt, sc.eew);
    automatic logic [ADDR_W-1:0] st_elem_addr     = (st_is_idx ? (sc.base_addr + st_idx_off[ADDR_W-1:0]) : sc.cur_addr)
                                                  + {{(ADDR_W-7){1'b0}}, st_fboff};
    automatic logic [8:0]        st_vrf_boff      = elem_to_total_boff(sc.issue_cnt, sc.eew);
    automatic logic [3:0]        st_elem_size     = eew_to_bytes(sc.eew);
    automatic logic [2:0]        st_boff0         = st_elem_addr[2:0];
    automatic logic [3:0]        st_avail0        = 4'd8 - {1'b0, st_boff0};
    automatic logic              st_crosses       = (st_elem_size > st_avail0);
    // D5: EEW-aligned hierarchical extractor replaces 8x 64:1 byte-mux loop
    automatic logic [63:0]       st_elem_bytes64  = extract_aligned_elem(sd_data_q[sd_rptr_q], st_vrf_boff[2:0], sc.eew);
    automatic logic [63:0]       st_sub_data_lo   = 64'd0;
    automatic logic              has_older_waiter = 1'b0;
    automatic logic              st_elem_masked   = !sc.sub_phase && (sc.field_cnt == 3'd0) && !sc.vm && !v0_mask_i[sc.issue_cnt[8:0]];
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

    st_src_data = sd_data_q[sd_rptr_q];
    b_be = nbytes_to_mask(st_beat_bytes)
         & (sc.vm ? 8'hFF : beat_mask_lanes(v0_mask_i, sc.issue_cnt[8:0], sc.eew));
    if (sc.beat) begin
      // F2: source byte k comes from the residue if it precedes the current word, then one rotation
      // by (source offset - memory offset), which is constant for the whole op, aligns all lanes.
      for (int k = 0; k < 8; k++) begin
        b_src[k*8 +: 8] = (st_use_res && (3'(k) >= sc.issue_cnt[2:0])) ? st_res_q[k*8 +: 8]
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

    // The head waits for its index and data. Only a masked element of a segmented store has no data in the queue.
    st_head_valid     = sc.valid && sc.committed && !sc.killed && (sc.init_rem == 10'd0) && (sc.issue_cnt < sc.vl) &&
                        (!st_is_idx || (si_cnt_q != 2'd0)) &&
                        (!st_src_need || (sd_cnt_q != 2'd0) || (!sc.beat && (sc.nf != 3'd0) && st_elem_masked));
    st_head_mask_skip = st_head_valid && st_elem_masked;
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
        // An entry in CQ_WRITE has its data already, so a store to the same word can go
        has_older_waiter = (cq_q[c].state inside {CQ_OPEN, CQ_INFLIGHT}) && (|(cq_q[c].iq_mask & sc.older_iq_mask));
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

  // Q1: words of the store queues that are used up with this cycle
  always_comb begin
    automatic sq_entry_t sc = sq_q[sq_exec_ptr_q];
    st_last_elem = ((sc.issue_cnt + VL_W'(1)) == sc.vl);
    st_elem_done = st_head_mask_skip || (store_req_fire && st_sub_last_piece && (sc.field_cnt == sc.nf));
    if (sc.beat)              sd_pop = st_advance && st_src_need;
    else if (sc.nf != 3'd0)   sd_pop = store_req_fire && st_sub_last_piece;
    else                      sd_pop = st_elem_done && (elem_ends_word(sc.issue_cnt[2:0], sc.eew) || st_last_elem);
    si_pop = ((sc.mode == VLSU_IDX_UNORD) || (sc.mode == VLSU_IDX_ORD)) &&
             st_elem_done && (elem_ends_word(sc.issue_cnt[2:0], sc.idx_eew) || st_last_elem);
  end

  // ---------------------------------------------------------------------------
  // 8. W1: Response Buffer, VRF Word Merge, Two Write Ports & 4-Bit Popcount
  // ---------------------------------------------------------------------------
  // A response is never stalled (mem_rsp_ready_o = 1): its data goes to rsp_buf_q, which has one place per load
  // TID, so it cannot overflow. The VRF is then written in two steps.
  //   Select (cycle t, can be the response cycle): picks up to two VRF words of one response, in different banks.
  //     The first two are precomputed in the CQ entry, so the late response TID only drives a mux. When the last
  //     words are selected, the entry is freed and pending_cnt drops (sel_fin). A response that needs more select
  //     cycles finds its next words during the write of the previous ones, and knows late in the cycle whether they
  //     are the last. It therefore finishes one cycle after the last select (wr_fin_q), its writes are not delayed.
  //   Write (t+1): merges all waiters of the response that hit these words and drives the ports. Everything here
  //     starts from registers.
  // The scoreboard sees vlsu_ld_done_valid_o in t+1 and releases the registers in t+2, when the VRF holds the data,
  // so a response with up to two words takes no extra cycle. With wr_fin_q both come one cycle later.
  // If the VRF does not take the words (wr_stall), the write stage keeps them, nothing is selected, and no load
  // reports completion. Responses that arrive meanwhile wait in rsp_buf_q.
  logic                 load_rsp_new;
  logic [DATA_W-1:0]    rsp_buf_q [CQ_DEPTH];
  logic [CQ_DEPTH-1:0]  rsp_err_q;
  logic [TID_W-1:0]     rspq_q [1 << TID_W]; // responses that found the select stage busy, oldest first
  logic [TID_W-1:0]     rspq_wptr_q, rspq_rptr_q;
  logic                 rspq_empty, rspq_push, rspq_pop;

  logic                 sel_valid;           // VRF words of a response
  logic                 sel_last;            // no more words of this response after these
  logic                 sel_fin;             // the response is finished in its first select cycle
  logic                 sel_err;
  logic [TID_W-1:0]     sel_idx;
  logic                 sel_ff_seg;          // staged fields of a segmented fault-only-first element instead
  logic                 sel_ff_seg_last;
  vrf_word_t [1:0]      sel_word;
  logic [1:0]           sel_word_valid;
  logic [IQ_DEPTH-1:0][3:0] sel_cnt;         // waiters of the selected response per IQ entry
  logic [IQ_DEPTH-1:0][3:0] iq_rsp_dec;

  logic                 wr_valid_q;
  logic                 wr_more_q;           // the response in the write stage still has words to select
  logic                 wr_err_q;
  logic                 wr_ff_seg_q;
  logic [TID_W-1:0]     wr_idx_q;
  vrf_word_t [1:0]      wr_word_q;           // for staged fields, word[0].word[1:0] holds the slot pair
  logic [1:0]           wr_word_valid_q;
  logic [MAX_WAITERS-1:0][1:0] wr_done_q;    // pieces written in earlier cycles
  logic                 wr_fin_q;            // the response at wr_idx_q had its last select in the cycle before
  logic                 sel_fin_q;           // sel_fin of the cycle before; never together with wr_fin_q
  logic [IQ_DEPTH-1:0][3:0] sel_cnt_q;       // waiters per IQ entry of the response selected in the cycle before
  logic [IQ_DEPTH-1:0]  exp_inc_q;           // expansion of the cycle before, not in pending_cnt yet

  // A waiter has one piece, or two if it is a beat that crosses a word boundary ([w][1] is the next word)
  logic      [1:0][MAX_WAITERS-1:0][1:0] wr_hit;      // per port
  logic      [MAX_WAITERS-1:0][1:0]      wr_piece;
  vrf_word_t [MAX_WAITERS-1:0][1:0]      wr_piece_word;
  logic      [MAX_WAITERS-1:0][1:0][7:0] wr_piece_be; // VRF byte lanes
  logic      [1:0][7:0]                  wr_be;
  logic      [1:0][63:0]                 wr_data;
  logic                                  wr_split0_hit;
  logic      [2:0]                       wr_split0_mem_boff;
  logic      [7:0]                       wr_split0_be;
  vrf_word_t [1:0]                       pick_word;
  logic      [1:0]                       pick_valid;
  logic                                  pick_last;

  // Response side
  assign load_rsp_new = load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT);
  assign rspq_empty   = (rspq_wptr_q == rspq_rptr_q);
  assign rspq_pop     = !wr_stall && !wr_more_q && !ff_seg_commit_q && !rspq_empty;
  assign rspq_push    = load_rsp_new && (wr_stall || wr_more_q || ff_seg_commit_q || !rspq_empty);
  assign wr_stall     = !vrf_wr_ready_i;

  // Select stage
  always_comb begin
    automatic cq_entry_t  se    = '0;
    automatic logic       m4    = (iq_q[ff_seg_iq_q].regs_per_field == 4'd4);

    sel_idx   = wr_more_q ? wr_idx_q : !rspq_empty ? rspq_q[rspq_rptr_q] : load_rsp_idx;
    sel_err   = wr_more_q ? wr_err_q : !rspq_empty ? rsp_err_q[rspq_q[rspq_rptr_q]] : mem_rsp_i.error;
    sel_valid = !wr_stall && (wr_more_q || (!ff_seg_commit_q && (!rspq_empty || load_rsp_new)));
    se        = cq_q[sel_idx];
    sel_last  = wr_more_q ? pick_last : !se.more_words;
    sel_fin   = sel_valid && !wr_more_q && !se.more_words;

    // Staged fields: two per cycle, or one with EMUL = 4, whose two fields are in the same bank
    sel_ff_seg      = !wr_stall && ff_seg_commit_q && !wr_more_q;
    sel_ff_seg_last = m4 ? ff_seg_cnt_q[0] : ({ff_seg_cnt_q, 1'b1} >= iq_q[ff_seg_iq_q].nf);

    if (sel_ff_seg) begin
      sel_word          = '0;
      sel_word[0].word  = m4 ? 3'd0 : {1'b0, ff_seg_cnt_q};
      sel_word_valid[0] = !m4 || !ff_seg_cnt_q[0];
      sel_word_valid[1] = m4 ? ff_seg_cnt_q[0] : ({ff_seg_cnt_q, 1'b1} <= iq_q[ff_seg_iq_q].nf);
    end else if (wr_more_q) begin
      sel_word       = pick_word;
      sel_word_valid = pick_valid;
    end else begin
      sel_word       = {se.word1, se.word0};
      sel_word_valid = {se.word1_valid, 1'b1};
    end

    sel_cnt    = se.iq_cnt;
    iq_rsp_dec = sel_fin ? sel_cnt : '0;
  end

  // Write stage: waiter pieces of the response, their match with the selected words, and the merged data
  always_comb begin
    automatic cq_entry_t   we      = cq_q[wr_idx_q];
    automatic logic        hold    = we.is_ff && !we.is_ff_seg && ff_hold_valid_q;
    automatic logic [63:0] mem     = rsp_buf_q[wr_idx_q];
    automatic logic [2:0]  rot     = 3'd0;
    automatic logic [7:0]  lanes   = 8'd0;
    automatic logic [7:0]  lo_mask = 8'd0;
    automatic logic [7:0]  be_p    = 8'd0;
    automatic logic [1:0][7:0][2:0] src = '0;

    // The lower piece of a split element and the bytes that this response writes never share a memory lane:
    // elements are contiguous, so bytes mem_boff..7 belong to the next split element, if to any
    for (int m = 0; m < 8; m++) begin
      if (hold && (3'(m) >= ff_hold_mem_boff_q)) mem[m*8 +: 8] = ff_hold_data_q[m*8 +: 8];
    end

    wr_hit             = '0;
    wr_piece           = '0;
    wr_piece_word      = '0;
    wr_piece_be        = '0;
    wr_be              = '0;
    wr_data            = '0;
    wr_split0_hit      = 1'b0;
    wr_split0_mem_boff = 3'd0;
    wr_split0_be       = 8'd0;

    for (int w = 0; w < MAX_WAITERS; w++) begin
      lanes   = rotl8(we.waiters[w].be, we.waiters[w].vrf_boff[2:0]);
      lo_mask = 8'hFF << we.waiters[w].vrf_boff[2:0];
      rot     = we.waiters[w].vrf_boff[2:0] - we.waiters[w].mem_boff; // VRF lane minus memory lane

      wr_piece_word[w][0].vreg = we.waiters[w].vreg;
      wr_piece_word[w][0].word = we.waiters[w].vrf_boff[5:3];
      wr_piece_word[w][1].vreg = we.waiters[w].vreg;
      wr_piece_word[w][1].word = we.waiters[w].vrf_boff[5:3] + 3'd1;
      wr_piece_be[w][0]        = lanes & lo_mask;
      wr_piece_be[w][1]        = lanes & ~lo_mask;
      if (hold && (we.waiters[w].ff_bshift != 3'd0)) begin
        wr_piece_be[w][0] = wr_piece_be[w][0] | ff_hold_be_q; // upper piece: same VRF word, same rotation
      end
      wr_piece[w][0] = we.waiters[w].valid && !we.waiters[w].is_ff_split0;
      wr_piece[w][1] = wr_piece[w][0] && (|wr_piece_be[w][1]);

      if (we.waiters[w].valid && we.waiters[w].is_ff_split0) begin
        wr_split0_hit      = 1'b1;
        wr_split0_mem_boff = we.waiters[w].mem_boff;
        wr_split0_be       = lanes;
      end

      for (int p = 0; p < 2; p++) begin
        be_p = 8'd0;
        for (int h = 0; h < 2; h++) begin
          wr_hit[p][w][h] = wr_word_valid_q[p] && wr_piece[w][h] && (wr_piece_word[w][h] == wr_word_q[p]);
          if (wr_hit[p][w][h]) be_p = be_p | wr_piece_be[w][h];
        end
        wr_be[p] = wr_be[p] | be_p;
        for (int b = 0; b < 8; b++) begin
          if (be_p[b]) src[p][b] = src[p][b] | (3'(b) - rot); // one waiter per byte lane (a_wr_lane_once)
        end
      end
    end

    for (int p = 0; p < 2; p++) begin
      for (int b = 0; b < 8; b++) wr_data[p][b*8 +: 8] = mem[{src[p][b], 3'b000} +: 8];
    end

    // VRF ports: merged response words, or staged fields of a segmented fault-only-first element
    vrf_wr_valid_o = '0;
    vrf_wr_o       = '0;
    vrf_wr_be_o    = '0;
    vrf_wr_data_o  = '0;
    for (int p = 0; p < 2; p++) begin
      if (wr_ff_seg_q) begin
        vrf_wr_valid_o[p] = wr_word_valid_q[p];
        vrf_wr_o[p]       = ff_seg_buf_q[{wr_word_q[0].word[1:0], 1'(p)}].word;
        vrf_wr_be_o[p]    = ff_seg_buf_q[{wr_word_q[0].word[1:0], 1'(p)}].be;
        vrf_wr_data_o[p]  = ff_seg_buf_q[{wr_word_q[0].word[1:0], 1'(p)}].data;
      end else begin
        // Without a look at wr_be, which is late and would be in the path of vrf_wr_ready_i
        vrf_wr_valid_o[p] = wr_valid_q && wr_word_valid_q[p] && !wr_err_q && !we.is_ff_seg;
        vrf_wr_o[p]       = wr_word_q[p];
        vrf_wr_be_o[p]    = wr_be[p];
        vrf_wr_data_o[p]  = wr_data[p];
      end
    end
  end

  // Words for the next cycle of a response that needs more than two: the first piece that is left, and the
  // first one in another bank
  always_comb begin
    automatic logic [MAX_WAITERS-1:0][1:0] left = wr_piece & ~wr_done_q & ~wr_hit[0] & ~wr_hit[1];
    pick_word  = '0;
    pick_valid = 2'b00;
    for (int w = MAX_WAITERS-1; w >= 0; w--) begin
      for (int h = 1; h >= 0; h--) begin
        if (left[w][h]) begin
          pick_word[0]  = wr_piece_word[w][h];
          pick_valid[0] = 1'b1;
        end
      end
    end
    for (int w = MAX_WAITERS-1; w >= 0; w--) begin
      for (int h = 1; h >= 0; h--) begin
        if (left[w][h] && (vrf_bank(wr_piece_word[w][h]) != vrf_bank(pick_word[0]))) begin
          pick_word[1]  = wr_piece_word[w][h];
          pick_valid[1] = 1'b1;
        end
      end
    end
    pick_last = 1'b1;
    for (int w = 0; w < MAX_WAITERS; w++) begin
      for (int h = 0; h < 2; h++) begin
        if (left[w][h] && (wr_piece_word[w][h] != pick_word[0]) &&
            !(pick_valid[1] && (wr_piece_word[w][h] == pick_word[1]))) begin
          pick_last = 1'b0;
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
      if (!ld_done_sel && !wr_stall && iq_q[i].valid && iq_q[i].committed && !iq_q[i].killed &&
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
      ff_hold_mem_boff_q <= 3'd0;
      ff_hold_be_q       <= 8'd0;
      ff_seg_commit_q    <= 1'b0;
      ff_seg_iq_q        <= 2'd0;
      ff_seg_cnt_q       <= 2'd0;
      rspq_wptr_q        <= '0;
      rspq_rptr_q        <= '0;
      wr_valid_q         <= 1'b0;
      wr_more_q          <= 1'b0;
      wr_ff_seg_q        <= 1'b0;
      wr_err_q           <= 1'b0;
      wr_idx_q           <= '0;
      wr_word_q          <= '0;
      wr_word_valid_q    <= 2'b00;
      wr_done_q          <= '0;
      wr_fin_q           <= 1'b0;
      sel_fin_q          <= 1'b0;
      sel_cnt_q          <= '0;
      exp_inc_q          <= '0;
      li_more_q          <= '0;
      li_ok_q            <= '0;
      li_cnt_q           <= '0;
      li_word_q          <= '0;
      li_last_q          <= '0;
      sd_done_q          <= '0;
      sd_ptr_q           <= 2'd0;
      sd_run_q           <= 1'b0;
      sd_cnt_q           <= 2'd0;
      sd_wptr_q          <= 1'b0;
      sd_rptr_q          <= 1'b0;
      sd_pos_q           <= '0;
      sd_field_q         <= 3'd0;
      si_done_q          <= '0;
      si_ptr_q           <= 2'd0;
      si_run_q           <= 1'b0;
      si_cnt_q           <= 2'd0;
      si_wptr_q          <= 1'b0;
      si_rptr_q          <= 1'b0;
      si_word_q          <= '0;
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
      // 0) W1: response queue, select -> write stage register, fault-only-first staging
      if (rspq_push) rspq_wptr_q <= rspq_wptr_q + TID_W'(1);
      if (rspq_pop)  rspq_rptr_q <= rspq_rptr_q + TID_W'(1);

      if (!wr_stall) begin
        wr_valid_q  <= sel_valid;
        wr_more_q   <= sel_valid && !sel_last;
        wr_ff_seg_q <= sel_ff_seg;
        if (sel_valid) begin
          wr_idx_q <= sel_idx;
          wr_err_q <= sel_err;
        end
        wr_word_q       <= sel_word;
        wr_word_valid_q <= sel_word_valid;
        wr_done_q       <= wr_more_q ? (wr_done_q | (wr_hit[0] | wr_hit[1])) : '0;
      end
      wr_fin_q     <= sel_valid && wr_more_q && pick_last; // a pulse, also if the write stage then has to wait
      sel_fin_q    <= sel_fin;
      sel_cnt_q    <= sel_cnt;

      if (sel_ff_seg) begin
        ff_seg_cnt_q <= ff_seg_cnt_q + 2'd1;
        if (sel_ff_seg_last) ff_seg_commit_q <= 1'b0;
      end

      // A split element waits here for its upper piece. The entry with the upper piece takes the hold over
      // in its (last) write cycle and can leave the lower piece of the next split element behind.
      if (wr_valid_q && !wr_stall && !wr_more_q && !wr_err_q && cq_q[wr_idx_q].is_ff && !cq_q[wr_idx_q].is_ff_seg) begin
        ff_hold_valid_q    <= wr_split0_hit;
        ff_hold_mem_boff_q <= wr_split0_mem_boff;
        ff_hold_be_q       <= wr_split0_be;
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
          automatic logic            exp_inc_i = exp_fire && (exp_iq_idx == 2'(i));
          // What the registers say about the pieces that are still out, before the responses of this cycle
          automatic logic [VL_W-1:0] cur_pend  = iq_q[i].pending_cnt + {9'd0, exp_inc_q[i]}
                                               - {6'd0, ((sel_fin_q || wr_fin_q) ? sel_cnt_q[i] : 4'd0)};

          // D6+T1: DSP-free strided vstart address pre-step (0 cycles when vstart == 0)
          if (!iq_q[i].killed && !iq_q[i].init_done) begin
            iq_q[i].cur_addr <= iq_q[i].cur_addr + iq_q[i].stride_eff;
            iq_q[i].init_rem <= iq_q[i].init_rem - 10'd1;
            if (iq_q[i].init_rem == 10'd1) begin
              iq_q[i].init_done <= 1'b1;
            end
          end

          // New pieces and finished responses are known late in the cycle, so pending_cnt takes both from registers
          // one cycle later. pend_zero is exact all the same: with a new piece it is always 0, and without one it
          // is set if the response of this cycle brings the last pieces.
          exp_inc_q[i]        <= exp_inc_i;
          iq_q[i].pending_cnt <= cur_pend;
          iq_q[i].pend_zero   <= !exp_inc_i && (cur_pend == {6'd0, iq_rsp_dec[i]});

          // Release completed IQ (after pulsing vlsu_ld_done) or drained killed IQ
          if ((ld_done_sel && (ld_done_iq_idx == 2'(i))) ||
              (iq_q[i].killed && iq_q[i].pend_zero)) begin
            iq_q[i].valid <= 1'b0;
            if (iq_q[i].is_ff) begin
              ff_hold_valid_q <= 1'b0;
              ff_seg_commit_q <= 1'b0;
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

      // 4) The CQ entry of a response is free as soon as its last VRF words are selected, or one cycle later
      //    (wr_fin_q). The write stage can still read the waiters of a free entry: an allocation changes them at
      //    the end of the next cycle at the earliest, and not while the write stage waits (exp_do_alloc).
      if (load_rsp_new) begin
        cq_q[load_rsp_idx].state <= CQ_WRITE;
      end
      for (int c = 0; c < CQ_DEPTH; c++) begin
        if ((sel_fin && (sel_idx == TID_W'(c))) || (wr_fin_q && (wr_idx_q == TID_W'(c)))) begin
          cq_q[c].state      <= CQ_FREE;
          cq_q[c].is_ordered <= 1'b0;
          cq_q[c].iq_mask    <= '0;
          cq_q[c].waiter_cnt <= 4'd0;
          cq_q[c].iq_cnt     <= '0;
          cq_q[c].wait_cnt   <= 4'd0;
        end
      end
      if (sel_fin) begin
        // Fault-Only-First (vle*ff / vlseg*ff): always finished in the first select cycle (a_ff_one_select)
        if (cq_q[sel_idx].is_ff) begin
          automatic logic [1:0] fiq = cq_q[sel_idx].ff_iq_idx;
          if (sel_err) begin
            // Halt remaining expansion on fault; discard partial element state; truncate vl if elem > 0
            ff_hold_valid_q <= 1'b0;
            if (iq_q[fiq].valid && !iq_q[fiq].killed) begin
              iq_q[fiq].expand_cnt <= iq_q[fiq].vl;
              iq_q[fiq].has_more   <= 1'b0;
              iq_q[fiq].field_cnt  <= 3'd0;
              iq_q[fiq].sub_phase  <= 1'b0;
              if (cq_q[sel_idx].ff_first_elem == 10'd0) begin
                iq_q[fiq].ff_exc <= 1'b1;
                vlsu_ff_exc_cnt  <= vlsu_ff_exc_cnt + 64'd1;
              end else begin
                iq_q[fiq].ff_trunc  <= 1'b1;
                iq_q[fiq].ff_new_vl <= cq_q[sel_idx].ff_first_elem;
                vlsu_ff_trunc_cnt   <= vlsu_ff_trunc_cnt + 64'd1;
              end
            end
          end else if (cq_q[sel_idx].is_ff_seg && cq_q[sel_idx].waiters[0].is_ff_elem_last &&
                       iq_q[fiq].valid && !iq_q[fiq].killed) begin
            // Every field of the element has succeeded: write the staged words
            ff_seg_commit_q <= 1'b1;
            ff_seg_iq_q     <= fiq;
            ff_seg_cnt_q    <= 2'd0;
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
          cq_q[c].iq_cnt[exp_iq_idx]               <= cq_q[c].iq_cnt[exp_iq_idx] + 4'd1;
          // W1: a beat that crosses a word boundary merges only with waiters of another load
          if (exp_vrf_cross) begin
            cq_q[c].more_words <= 1'b1;
          end else if (!cq_exp_word_hit[c]) begin
            if (!cq_q[c].word1_valid && (vrf_bank(exp_vrf_word) != vrf_bank(cq_q[c].word0))) begin
              cq_q[c].word1       <= exp_vrf_word;
              cq_q[c].word1_valid <= 1'b1;
            end else begin
              cq_q[c].more_words <= 1'b1;
            end
          end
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
          for (int i = 0; i < IQ_DEPTH; i++) cq_q[c].iq_cnt[i] <= {3'd0, exp_iq_idx == 2'(i)};
          cq_q[c].word0         <= exp_vrf_word;
          cq_q[c].word1.vreg    <= exp_vrf_word.vreg;
          cq_q[c].word1.word    <= exp_vrf_word.word + 3'd1;
          cq_q[c].word1_valid   <= exp_vrf_cross;
          cq_q[c].more_words    <= 1'b0;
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
      end else if (exp_fire) begin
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

      // Q1: load index queues
      for (int i = 0; i < IQ_DEPTH; i++) begin
        automatic logic       push_i = li_push && (li_sel == 2'(i));
        automatic logic       pop_i  = li_pop && (cand_iq_idx == 2'(i));
        automatic logic [1:0] nxt_li = li_cnt_q[i] + {1'b0, push_i} - {1'b0, pop_i};
        if (push_i) begin
          li_word_q[i] <= li_word_q[i] + 6'd1;
          li_more_q[i] <= (li_word_q[i] != li_last_q[i]);
        end
        if (push_i || pop_i) begin
          li_cnt_q[i] <= nxt_li;
          li_ok_q[i]  <= (nxt_li != 2'd0);
        end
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

      // Q1: store data and store index queues
      if (sd_push) sd_wptr_q <= ~sd_wptr_q;
      if (sd_pop)  sd_rptr_q <= ~sd_rptr_q;
      sd_cnt_q <= sd_cnt_q + {1'b0, sd_push} - {1'b0, sd_pop};
      if (sd_act && !sd_more) begin
        sd_done_q[sd_ptr_q] <= 1'b1;
        sd_ptr_q            <= sd_ptr_q + 2'd1;
        sd_run_q            <= 1'b0;
      end else if (sd_push || (sd_act && sd_skip)) begin
        sd_run_q   <= 1'b1;
        sd_pos_q   <= sd_pos_nxt;
        sd_field_q <= sd_field_nxt;
      end
      if (si_push) si_wptr_q <= ~si_wptr_q;
      if (si_pop)  si_rptr_q <= ~si_rptr_q;
      si_cnt_q <= si_cnt_q + {1'b0, si_push} - {1'b0, si_pop};
      if (si_act && !si_more) begin
        si_done_q[si_ptr_q] <= 1'b1;
        si_ptr_q            <= si_ptr_q + 2'd1;
        si_run_q            <= 1'b0;
      end else if (si_push) begin
        si_run_q  <= 1'b1;
        si_word_q <= si_word + 7'd1;
      end
      if (sq_q[sq_exec_ptr_q].valid && sq_q[sq_exec_ptr_q].killed) begin
        {sd_done_q, sd_run_q, sd_cnt_q, sd_wptr_q, sd_rptr_q} <= '0;
        {si_done_q, si_run_q, si_cnt_q, si_wptr_q, si_rptr_q} <= '0;
        sd_ptr_q <= sq_exec_ptr_q + 2'd1;
        si_ptr_q <= sq_exec_ptr_q + 2'd1;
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
          if (li_disp) begin
            li_more_q[iq_free_idx]         <= (disp_idx_last != 6'd0);
            li_ok_q[iq_free_idx]           <= 1'b1;
            li_cnt_q[iq_free_idx]          <= 2'd1;
            li_word_q[iq_free_idx]         <= 6'd1;
          end else begin
            li_more_q[iq_free_idx]         <= disp_idx;
            li_ok_q[iq_free_idx]           <= !disp_idx;
            li_cnt_q[iq_free_idx]          <= 2'd0;
            li_word_q[iq_free_idx]         <= disp_idx_first;
          end
          li_last_q[iq_free_idx]           <= disp_idx_last;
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
          sd_done_q[sq_alloc_ptr_q]           <= 1'b0;
          si_done_q[sq_alloc_ptr_q]           <= 1'b0;
          for (int i = 0; i < IQ_DEPTH; i++) begin
            sq_q[sq_alloc_ptr_q].older_iq_mask[i] <= iq_q[i].valid && !iq_q[i].killed &&
                !(ld_done_sel && (ld_done_iq_idx == 2'(i)));
          end
          sq_alloc_ptr_q <= sq_alloc_ptr_q + 2'd1;
        end
      end
    end
  end

  // W1: reset-free payload: response buffer and its queue, fault-only-first hold and staging data
  always_ff @(posedge clk_i) begin
    if (load_rsp_fire) begin
      rsp_buf_q[load_rsp_idx] <= mem_rsp_i.rdata[DATA_W-1:0];
      rsp_err_q[load_rsp_idx] <= mem_rsp_i.error;
    end
    if (rspq_push) rspq_q[rspq_wptr_q] <= load_rsp_idx;
    if (wr_valid_q && !wr_stall && !wr_more_q && wr_split0_hit) ff_hold_data_q <= rsp_buf_q[wr_idx_q];
    // A field of a segmented fault-only-first element: one waiter, so its word is on port 0
    if (wr_valid_q && !wr_err_q && cq_q[wr_idx_q].is_ff && cq_q[wr_idx_q].is_ff_seg) begin
      automatic logic [2:0] fslot = cq_q[wr_idx_q].waiters[0].ff_field;
      ff_seg_buf_q[fslot].word <= wr_word_q[0];
      ff_seg_buf_q[fslot].be   <= (cq_q[wr_idx_q].waiters[0].ff_bshift == 3'd0) ? wr_be[0]
                                                                                 : (ff_seg_buf_q[fslot].be | wr_be[0]);
      for (int b = 0; b < 8; b++) begin
        if (wr_be[0][b]) ff_seg_buf_q[fslot].data[b*8 +: 8] <= wr_data[0][b*8 +: 8];
      end
    end
  end

  // F2: reset-free residue payload
  always_ff @(posedge clk_i) begin
    if (st_advance && st_src_need) st_res_q <= st_src_data;
  end

`ifndef SYNTHESIS
  initial begin
    if (ST_TIDS < 2 || ST_TIDS > 4) $fatal(1, "[vlsu_core] ST_TIDS must be 2, 3 or 4");
    if (VLSU_WR_PORTS != 2) $fatal(1, "[vlsu_core] the write stage is built for VLSU_WR_PORTS = 2");
  end

  // W1: the two write ports never address the same bank, so a banked VRF can take both
  a_wr_banks : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (&vrf_wr_valid_o) |-> (vrf_bank(vrf_wr_o[0]) != vrf_bank(vrf_wr_o[1])))
  else $error("[vlsu_core] both VRF write ports in one bank");

  // W1: every byte lane of a merged word comes from one waiter, and a finished response leaves no piece behind
  logic wr_lane_twice, wr_piece_lost;
  always_comb begin
    automatic logic [1:0][7:0] seen = '0;
    wr_lane_twice = 1'b0;
    for (int p = 0; p < 2; p++) begin
      for (int w = 0; w < MAX_WAITERS; w++) begin
        for (int h = 0; h < 2; h++) begin
          if (wr_hit[p][w][h]) begin
            if (|(seen[p] & wr_piece_be[w][h])) wr_lane_twice = 1'b1;
            seen[p] = seen[p] | wr_piece_be[w][h];
          end
        end
      end
    end
    wr_piece_lost = |(wr_piece & ~wr_done_q & ~wr_hit[0] & ~wr_hit[1]);
  end
  a_wr_lane_once : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (wr_valid_q && !wr_err_q) |-> !wr_lane_twice)
  else $error("[vlsu_core] two waiters write the same VRF byte");
  a_wr_complete : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (wr_valid_q && !wr_more_q) |-> !wr_piece_lost)
  else $error("[vlsu_core] CQ entry freed with VRF words left to write");

  // The elements of a fault-only-first response are neighbours, so they never need a second select cycle
  a_ff_one_select : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (sel_valid && cq_q[sel_idx].is_ff) |-> sel_fin)
  else $error("[vlsu_core] a fault-only-first response with more than one select cycle");
  a_fin_once : assert property (@(posedge clk_i) disable iff (!rst_ni)
      wr_fin_q |-> ((cq_q[wr_idx_q].state == CQ_WRITE) && !(sel_fin && (sel_idx == wr_idx_q)) && !sel_fin_q))
  else $error("[vlsu_core] a response has finished twice");
  // The write stage reads the waiters and the data of its entry until the VRF has taken the words, and the entry can
  // be free by then. Only requests that are out get a response, else it would spoil that data.
  logic                         wr_waited_q;
  logic [DATA_W-1:0]            wr_mem_q;
  cq_waiter_t [MAX_WAITERS-1:0] wr_waiters_q;
  always_ff @(posedge clk_i) begin
    wr_waited_q  <= rst_ni && wr_valid_q && wr_stall;
    wr_mem_q     <= rsp_buf_q[wr_idx_q];
    wr_waiters_q <= cq_q[wr_idx_q].waiters;
  end
  a_wr_source_hold : assert property (@(posedge clk_i) disable iff (!rst_ni)
      wr_waited_q |-> ((cq_q[wr_idx_q].waiters == wr_waiters_q) && (rsp_buf_q[wr_idx_q] == wr_mem_q)))
  else $error("[vlsu_core] waiters or data have changed while the write stage waited");
  a_rsp_inflight : assert property (@(posedge clk_i) disable iff (!rst_ni)
      load_rsp_fire |-> (cq_q[load_rsp_idx].state == CQ_INFLIGHT))
  else $error("[vlsu_core] response without a request");
  // pend_zero is exact: no piece of the load is out, counting what is not in pending_cnt yet. The pieces that are out
  // are the waiters of the CQ entries in use.
  logic [IQ_DEPTH-1:0][VL_W-1:0] cq_pieces, iq_pieces;
  logic [CQ_DEPTH-1:0][IQ_DEPTH-1:0][3:0] cq_cnt;
  always_comb begin
    cq_pieces = '0;
    cq_cnt    = '0;
    for (int i = 0; i < IQ_DEPTH; i++) begin
      for (int c = 0; c < CQ_DEPTH; c++) begin
        for (int w = 0; w < MAX_WAITERS; w++) begin
          if ((cq_q[c].state != CQ_FREE) && cq_q[c].waiters[w].valid && (cq_q[c].waiters[w].iq_idx == 2'(i)))
            cq_cnt[c][i] = cq_cnt[c][i] + 4'd1;
        end
        cq_pieces[i] = cq_pieces[i] + VL_W'(cq_cnt[c][i]);
      end
      iq_pieces[i] = iq_q[i].pending_cnt + VL_W'(exp_inc_q[i]) - VL_W'(sel_fin_q ? sel_cnt_q[i] : 4'd0);
    end
  end
  for (genvar c = 0; c < CQ_DEPTH; c++) begin : gen_iq_cnt
    a_iq_cnt : assert property (@(posedge clk_i) disable iff (!rst_ni)
        (cq_q[c].state != CQ_FREE) |-> (cq_q[c].iq_cnt == cq_cnt[c]))
    else $error("[vlsu_core] iq_cnt does not match the waiters");
  end
  for (genvar i = 0; i < IQ_DEPTH; i++) begin : gen_pend
    a_pend_pieces : assert property (@(posedge clk_i) disable iff (!rst_ni)
        iq_q[i].valid |-> (iq_pieces[i] == cq_pieces[i]))
    else $error("[vlsu_core] pending_cnt does not match the waiters in the CQ");
    a_pend_zero : assert property (@(posedge clk_i) disable iff (!rst_ni)
        iq_q[i].valid |-> (iq_q[i].pend_zero == (iq_pieces[i] == '0)))
    else $error("[vlsu_core] pend_zero does not match the pieces that are out");
    a_pend_count : assert property (@(posedge clk_i) disable iff (!rst_ni)
        iq_q[i].valid |-> (iq_pieces[i] >= (VL_W'(iq_rsp_dec[i]) + VL_W'(wr_fin_q ? sel_cnt_q[i] : 4'd0))))
    else $error("[vlsu_core] more pieces finished than are out");
    a_exp_active : assert property (@(posedge clk_i) disable iff (!rst_ni)
        iq_exp_active[i] |-> (iq_q[i].valid && !iq_q[i].killed))
    else $error("[vlsu_core] a free or killed load expands");
  end

  // W1: a load reports completion only when no response of it is outstanding or still has words to select
  logic ld_done_early;
  always_comb begin
    ld_done_early = 1'b0;
    for (int c = 0; c < CQ_DEPTH; c++) begin
      if ((cq_q[c].state != CQ_FREE) && cq_q[c].iq_mask[ld_done_iq_idx]) ld_done_early = 1'b1;
    end
  end
  a_ld_done_after_select : assert property (@(posedge clk_i) disable iff (!rst_ni)
      ld_done_sel |-> !ld_done_early)
  else $error("[vlsu_core] load completed before its last VRF words were selected");

  // W1: waiters exist only for committed loads, which can no longer be killed
  a_no_killed_waiter : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (wr_valid_q && cq_q[wr_idx_q].waiters[0].valid) |-> !iq_q[cq_q[wr_idx_q].waiters[0].iq_idx].killed)
  else $error("[vlsu_core] VRF write of a killed load");

  // F2 + Q1: the queues and the residue hold exactly the words that the store head and the expander want to use
  vrf_word_t                         st_res_word_q, st_want_lo, st_want_src, st_want_idx, ld_want_idx;
  vrf_word_t [1:0]                   sd_word_q, si_word_tag_q;
  vrf_word_t [IQ_DEPTH-1:0][1:0]     li_word_tag_q;
  always_ff @(posedge clk_i) begin
    if (li_push) li_word_tag_q[li_sel][li_word_q[li_sel][0]] <= vrf_rd_o[1];
    if (li_disp) li_word_tag_q[iq_free_idx][0]               <= vrf_rd_o[1];
    if (sd_push) sd_word_q[sd_wptr_q]                        <= vrf_rd_o[0];
    if (si_push) si_word_tag_q[si_wptr_q]                    <= vrf_rd_o[vrf_rd_valid_o[2] ? 2 : 1];
    if (st_advance && st_src_need) st_res_word_q             <= sd_word_q[sd_rptr_q];
  end
  always_comb begin
    automatic sq_entry_t  sc = sq_q[sq_exec_ptr_q];
    automatic logic [8:0] b;
    b                = sc.beat ? sc.issue_cnt[8:0] : elem_to_total_boff(sc.issue_cnt, sc.eew);
    st_want_lo       = vrf_word_t'({sc.vs3 + calc_field_vreg_off(sc.field_cnt, sc.regs_per_field), 3'b000} + {2'b00, b[8:3]});
    st_want_src      = vrf_word_t'(st_want_lo + 8'(st_use_res));
    b                = elem_to_total_boff(sc.issue_cnt, sc.idx_eew);
    st_want_idx      = vrf_word_t'({sc.vs2, 3'b000} + {2'b00, b[8:3]});
    ld_want_idx      = vrf_word_t'({iq_q[cand_iq_idx].vs2, 3'b000} + {2'b00, cand_idx_boff[8:3]});
  end
  a_st_residue_sync : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (st_head_valid && st_use_res) |-> (st_res_word_q == st_want_lo))
  else $error("[vlsu_core] store residue out of step with the byte cursor");
  a_st_data_sync : assert property (@(posedge clk_i) disable iff (!rst_ni)
      ((st_head_active || st_prime || sd_pop) && st_src_need) |-> ((sd_cnt_q != 2'd0) && (sd_word_q[sd_rptr_q] == st_want_src)))
  else $error("[vlsu_core] store data queue out of step with the head");
  a_st_idx_sync : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (st_head_valid && (sq_q[sq_exec_ptr_q].mode inside {VLSU_IDX_UNORD, VLSU_IDX_ORD})) |->
      (si_word_tag_q[si_rptr_q] == st_want_idx))
  else $error("[vlsu_core] store index queue out of step with the head");
  a_ld_idx_sync : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (cand_valid && cand_is_idx) |-> ((li_cnt_q[cand_iq_idx] != 2'd0) &&
                                       (li_word_tag_q[cand_iq_idx][cand_idx_boff[3]] == ld_want_idx)))
  else $error("[vlsu_core] load index queue out of step with the expander");
  // The generators are through with a store before it leaves the head, and every word is used by its store
  a_st_fetch_end : assert property (@(posedge clk_i) disable iff (!rst_ni)
      st_head_done |-> ((sd_done_q[sq_exec_ptr_q] || (sd_act && !sd_more && (sd_ptr_q == sq_exec_ptr_q))) &&
                        (si_done_q[sq_exec_ptr_q] || (si_act && !si_more && (si_ptr_q == sq_exec_ptr_q)))))
  else $error("[vlsu_core] a store has finished before its operand fetch");
  a_st_queue_end : assert property (@(posedge clk_i) disable iff (!rst_ni)
      (st_head_done && ((sd_ptr_q - sq_exec_ptr_q) == 2'd1) && !sd_run_q) |-> (sd_cnt_q == 2'd0))
  else $error("[vlsu_core] a finished store has left data words behind");
  // The write stage holds its words while it waits
  for (genvar p = 0; p < VLSU_WR_PORTS; p++) begin : gen_wr_hold
    a_wr_hold : assert property (@(posedge clk_i) disable iff (!rst_ni)
        (vrf_wr_valid_o[p] && wr_stall) |=> (vrf_wr_valid_o[p] && $stable(vrf_wr_o[p]) && $stable(vrf_wr_be_o[p]) &&
                                             $stable(vrf_wr_data_o[p] & {{8{vrf_wr_be_o[p][7]}}, {8{vrf_wr_be_o[p][6]}}, {8{vrf_wr_be_o[p][5]}},
                                                     {8{vrf_wr_be_o[p][4]}}, {8{vrf_wr_be_o[p][3]}}, {8{vrf_wr_be_o[p][2]}}, {8{vrf_wr_be_o[p][1]}},
                                                     {8{vrf_wr_be_o[p][0]}}})))
    else $error("[vlsu_core] the write stage has changed while the VRF was not ready");
  end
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
