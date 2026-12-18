// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Modular Vector Load/Store Unit Core (Phase 2D)
//              - Consumes ONLY pre-decoded vlsu_uop_t micro-ops from vpu_sequencer
//                (never decodes raw 32-bit RISC-V opcodes or bitfields).
//              - Supports RVV 1.0 Unit-stride (vle/vse/vle*ff), Strided (vlse/vsse
//                with signed 64-bit pos/neg/0 stride), Mask (vlm/vsm), Whole-Register
//                (vl{1,2,4,8}re* / vs{1,2,4,8}r), and legacy custom-0 micro-ops
//                (VLD64, VLSE32, VLXE32, VST64, VSSE32).
//              - EARTH byte-level Gearbox + 8 B word splitter for unaligned loads
//                and stores across EEW=8/16/32/64.
//              - 4-entry Load IQ + 14-entry 8 B-word Load Coalescing Queue (CQ,
//                TIDs 0..13, 8 waiters/entry) coalescing intra-instruction (EARTH)
//                and inter-instruction (WarpPool) loads onto OPEN & INFLIGHT words.
//              - Inactive masked elements (vm==0 && !v0[i]) generate zero memory
//                requests and leave VRF untouched.
//              - 4-entry WarpPool Store Queue (SQ, TIDs 14..15) bypassing Load CQ
//                directly to the memory backend with host commit gating, direct VRF
//                read under sequencer WAR lock, and Memory RAW/WAR hazard safety.

module vlsu_core
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE   = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT     = 4,
    parameter bit          ENABLE_HOST_ORDER_SYNC = 1'b0,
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
  localparam int unsigned CQ_DEPTH        = 14; // TIDs 0..13 for Loads
  localparam int unsigned ST_TID_BASE     = 14; // TIDs 14..15 for Stores
  localparam int unsigned ST_MAX_INFLIGHT = 2;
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
    logic                     use_cl_order;
    logic                     no_wait;
    logic [4:0]               vd;
    logic [4:0]               vs2;
    logic [ADDR_W-1:0]        base_addr;
    logic [ADDR_W-1:0]        stride_eff;
    logic [ADDR_W-1:0]        cur_addr;
    logic [VL_W-1:0]          expand_cnt;
    logic [2:0]               field_cnt;
    logic                     sub_phase;
    logic [VL_W-1:0]          pending_cnt;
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
    logic [3:0] nbytes;
  } cq_waiter_t;

  typedef struct packed {
    cq_state_e                    state;
    logic                         no_wait;
    logic                         is_ordered;
    logic                         is_ff;
    logic                         is_ff_seg;
    logic [1:0]                   ff_iq_idx;
    logic [VL_W-1:0]              ff_first_elem;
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
    logic [4:0]               vs3;
    logic [4:0]               vs2;
    logic [ADDR_W-1:0]        base_addr;
    logic [ADDR_W-1:0]        stride_eff;
    logic [ADDR_W-1:0]        cur_addr;
    logic [WORD_W-1:0]        min_word;
    logic [WORD_W-1:0]        max_word;
    logic [VL_W-1:0]          issue_cnt;
    logic [2:0]               field_cnt;
    logic                     sub_phase;
    logic [1:0]               inflight_cnt;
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

  logic [1:0]        rr_iq_ptr_q;
  logic [1:0]        sq_alloc_ptr_q;
  logic [1:0]        sq_exec_ptr_q;
  logic [ADDR_W-5:0] last_even_line_q;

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
  logic [63:0] vlsu_elem_req_cnt;
  logic [63:0] vlsu_l1d_req_cnt;
  logic [63:0] vlsu_coalesced_cnt;
  logic [63:0] vlsu_store_req_cnt;
  logic [63:0] vlsu_ff_trunc_cnt;
  logic [63:0] vlsu_ff_exc_cnt;

  // ---------------------------------------------------------------------------
  // 2. Helper Functions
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

  function automatic logic [63:0] extract_idx_offset(
      input logic [VLEN-1:0] vreg_data,
      input logic [5:0]      boff,
      input eew_e            idx_eew
  );
    unique case (idx_eew)
      EEW_8:   return {56'd0, vreg_data[{boff,      3'b000}    +: 8]};
      EEW_16:  return {48'd0, vreg_data[{boff[5:1], 4'b0000}   +: 16]};
      EEW_32:  return {32'd0, vreg_data[{boff[5:2], 5'b00000}  +: 32]};
      EEW_64:  return         vreg_data[{boff[5:3], 6'b000000} +: 64];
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

  function automatic logic [2:0] nbytes_to_size(input logic [3:0] nb);
    if (nb == 4'd1)      return 3'd0;
    else if (nb == 4'd2) return 3'd1;
    else if (nb <= 4'd4) return 3'd2;
    else                 return 3'd3;
  endfunction

  // ---------------------------------------------------------------------------
  // 3. Dispatch Preparation (IQ / SQ Free Slots, Bounding Box, Commit/Kill)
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

  // Compute effective stride, initial cur_addr, and store bounding box on dispatch
  logic [ADDR_W-1:0] disp_stride_eff;
  logic [ADDR_W-1:0] disp_start_addr;
  logic [WORD_W-1:0] disp_min_word;
  logic [WORD_W-1:0] disp_max_word;
  logic              disp_use_cl_order;
  logic              disp_no_wait;

  always_comb begin
    automatic logic [6:0]        seg_span    = calc_seg_elem_stride(vlsu_disp_uop_i.nf, vlsu_disp_uop_i.eew);
    automatic logic [ADDR_W-1:0] base_p      = vlsu_disp_uop_i.base_addr[ADDR_W-1:0];
    automatic logic [ADDR_W-1:0] vstart_ext  = {{(ADDR_W-VL_W){1'b0}}, vlsu_disp_uop_i.vstart};
    automatic logic [ADDR_W-1:0] last_idx    = {{(ADDR_W-VL_W){1'b0}}, (vlsu_disp_uop_i.vl - 10'd1)};
    automatic logic [ADDR_W-1:0] addr_first  = '0;
    automatic logic [ADDR_W-1:0] addr_last   = '0;
    automatic logic [ADDR_W-1:0] addr_lo     = '0;
    automatic logic [ADDR_W-1:0] addr_hi     = '0;
    automatic logic              neg_stride  = 1'b0;
    automatic logic              disp_is_idx = 1'b0;

    disp_is_idx = (vlsu_disp_uop_i.mode == VLSU_IDX_UNORD) ||
                  (vlsu_disp_uop_i.mode == VLSU_IDX_ORD);

    if (vlsu_disp_uop_i.mode == VLSU_STRIDED) begin
      disp_stride_eff = vlsu_disp_uop_i.stride[ADDR_W-1:0];
      neg_stride      = vlsu_disp_uop_i.stride[63];
    end else begin
      disp_stride_eff = {{(ADDR_W-7){1'b0}}, seg_span};
      neg_stride      = 1'b0;
    end

    addr_first      = base_p + (vstart_ext * disp_stride_eff);
    addr_last       = base_p + (last_idx   * disp_stride_eff);
    disp_start_addr = addr_first;

    if (disp_is_idx) begin
      // Indexed stores can target arbitrary addresses: cover full space for exact RAW/WAR safety
      disp_min_word = '0;
      disp_max_word = {WORD_W{1'b1}};
    end else begin
      if (neg_stride) begin
        addr_lo = addr_last;
        addr_hi = addr_first + {{(ADDR_W-7){1'b0}}, (seg_span - 7'd1)};
      end else begin
        addr_lo = addr_first;
        addr_hi = addr_last  + {{(ADDR_W-7){1'b0}}, (seg_span - 7'd1)};
      end
      disp_min_word = addr_lo[ADDR_W-1:3];
      disp_max_word = addr_hi[ADDR_W-1:3];
    end

    // Preserve Phase 2A/2B cache-line-first order for aligned 8-elem non-seg non-FF loads
    disp_use_cl_order = !vlsu_disp_uop_i.is_store && !vlsu_disp_uop_i.is_ff &&
                        (vlsu_disp_uop_i.nf == 3'd0) &&
                        (vlsu_disp_uop_i.vl == 10'd8) && (vlsu_disp_uop_i.vstart == 10'd0) &&
                        (  (((vlsu_disp_uop_i.mode == VLSU_UNIT) || (vlsu_disp_uop_i.mode == VLSU_WHOLE)) &&
                            (vlsu_disp_uop_i.eew == EEW_64) && (base_p[2:0] == 3'b000))
                        || ((vlsu_disp_uop_i.mode == VLSU_STRIDED) && (disp_stride_eff[2:0] == 3'b000)) );

    // Aligned 64-bit unit-stride / whole-register non-seg loads already cover full 8 B words -> 0 wait
    disp_no_wait = !vlsu_disp_uop_i.is_store && !vlsu_disp_uop_i.is_ff &&
                   (vlsu_disp_uop_i.nf == 3'd0) &&
                   (vlsu_disp_uop_i.eew == EEW_64) &&
                   (base_p[2:0] == 3'b000) && vlsu_disp_uop_i.vm &&
                   ((vlsu_disp_uop_i.mode == VLSU_UNIT) || (vlsu_disp_uop_i.mode == VLSU_WHOLE));
  end

  // ---------------------------------------------------------------------------
  // 4. Per-IQ Address Calculation, Mask Skip, Unaligned Splitter & Memory RAW
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0]              iq_is_idx;
  logic [IQ_DEPTH-1:0]              iq_exp_active;
  logic [IQ_DEPTH-1:0]              iq_mask_skip;
  logic [IQ_DEPTH-1:0][WORD_W-1:0]  iq_sub_word_addr;
  logic [IQ_DEPTH-1:0][2:0]         iq_sub_mem_boff;
  logic [IQ_DEPTH-1:0][3:0]         iq_sub_nbytes;
  logic [IQ_DEPTH-1:0][4:0]         iq_sub_vreg;
  logic [IQ_DEPTH-1:0][5:0]         iq_sub_vrf_boff;
  logic [IQ_DEPTH-1:0][2:0]         iq_sub_bshift;
  logic [IQ_DEPTH-1:0]              iq_sub_last_piece;
  logic [IQ_DEPTH-1:0]              iq_raw_blocked;

  always_comb begin
    automatic iq_entry_t         e;
    automatic logic [VL_W-1:0]   elem_idx;
    automatic logic [2:0]        ln3;
    automatic logic [ADDR_W-1:0] soff3;
    automatic logic [6:0]        fboff;
    automatic logic [ADDR_W-1:0] elem_addr;
    automatic logic [3:0]        elem_size;
    automatic logic [2:0]        boff0;
    automatic logic [3:0]        avail0;
    automatic logic              crosses;
    automatic logic [8:0]        total_boff;
    automatic logic [4:0]        vreg_i;
    automatic logic [5:0]        vboff_i;
    automatic logic [WORD_W-1:0] swa;
    automatic logic              rblk;

    for (int i = 0; i < IQ_DEPTH; i++) begin
      e = iq_q[i];
      iq_is_idx[i] = (e.mode == VLSU_IDX_UNORD) || (e.mode == VLSU_IDX_ORD);

      if (e.use_cl_order) begin
        ln3      = {e.expand_cnt[1:0], e.expand_cnt[2]};
        elem_idx = {7'd0, ln3};
      end else begin
        ln3      = e.expand_cnt[2:0];
        elem_idx = e.expand_cnt;
      end

      soff3 = (ln3[0] ? e.stride_eff : '0)
            + (ln3[1] ? {e.stride_eff[ADDR_W-2:0], 1'b0} : '0)
            + (ln3[2] ? {e.stride_eff[ADDR_W-3:0], 2'b00} : '0);

      fboff = calc_field_byte_off(e.field_cnt, e.eew);
      if (e.use_cl_order) begin
        elem_addr = e.base_addr + soff3;
      end else begin
        elem_addr = e.cur_addr + {{(ADDR_W-7){1'b0}}, fboff};
      end

      elem_size  = eew_to_bytes(e.eew);
      boff0      = elem_addr[2:0];
      avail0     = 4'd8 - {1'b0, boff0};
      crosses    = (elem_size > avail0);
      total_boff = elem_to_total_boff(elem_idx, e.eew);
      vreg_i     = e.vd + calc_field_vreg_off(e.field_cnt, e.regs_per_field) + {2'b00, total_boff[8:6]};
      vboff_i    = total_boff[5:0];

      if (!e.sub_phase) begin
        swa                  = elem_addr[ADDR_W-1:3];
        iq_sub_mem_boff[i]   = boff0;
        iq_sub_nbytes[i]     = crosses ? avail0 : elem_size;
        iq_sub_vrf_boff[i]   = vboff_i;
        iq_sub_bshift[i]     = 3'd0;
        iq_sub_last_piece[i] = !crosses;
      end else begin
        swa                  = elem_addr[ADDR_W-1:3] + WORD_W'(1);
        iq_sub_mem_boff[i]   = 3'd0;
        iq_sub_nbytes[i]     = elem_size - avail0;
        iq_sub_vrf_boff[i]   = vboff_i + {2'b00, avail0};
        iq_sub_bshift[i]     = avail0[2:0];
        iq_sub_last_piece[i] = 1'b1;
      end

      iq_sub_word_addr[i] = swa;
      iq_sub_vreg[i]      = vreg_i;

      iq_exp_active[i] = e.valid && e.committed && !e.killed && (e.expand_cnt < e.vl) &&
                         (!e.is_ordered || (e.pending_cnt == 10'd0));
      // Inactive masked element (v0[elem_idx] == 0): skip all fields of element in 1 cycle
      iq_mask_skip[i]  = iq_exp_active[i] && !e.sub_phase && (e.field_cnt == 3'd0) &&
                         !e.vm && !v0_mask_i[elem_idx[8:0]] &&
                         !(e.is_ff && (e.nf != 3'd0) && ((e.pending_cnt != 10'd0) || ff_seg_commit_q));

      // Memory RAW check for non-indexed IQs (indexed IQs check RAW after reading vs2)
      rblk = 1'b0;
      if (!iq_is_idx[i]) begin
        for (int s = 0; s < SQ_DEPTH; s++) begin
          if (e.older_sq_mask[s] && sq_q[s].valid && !sq_q[s].killed) begin
            if ((swa >= sq_q[s].min_word) && (swa <= sq_q[s].max_word)) begin
              rblk = 1'b1;
            end
          end
        end
      end
      iq_raw_blocked[i] = rblk;
    end
  end

  // Stage 4A: Select candidate IQ purely from registered state (zero loop on vrf_rd1)
  logic            cand_valid;
  logic [1:0]      cand_iq_idx;
  logic [VL_W-1:0] cand_elem_idx;
  logic [8:0]      cand_idx_boff;

  always_comb begin
    automatic logic [1:0] idx_k = 2'd0;
    cand_valid  = 1'b0;
    cand_iq_idx = 2'd0;

    // Priority 0: aligned 64-bit unit/whole loads keep cache-line heads contiguous
    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (!cand_valid && iq_exp_active[i] && !iq_mask_skip[i] &&
          iq_q[i].no_wait && !iq_raw_blocked[i]) begin
        cand_valid  = 1'b1;
        cand_iq_idx = 2'(i);
      end
    end

    // Priority 1: round-robin across active coalescable/indexed/segmented loads (WarpPool)
    if (!cand_valid) begin
      for (int k = 0; k < IQ_DEPTH; k++) begin
        idx_k = rr_iq_ptr_q + 2'(k);
        if (!cand_valid && iq_exp_active[idx_k] && !iq_mask_skip[idx_k] && !iq_raw_blocked[idx_k]) begin
          cand_valid  = 1'b1;
          cand_iq_idx = idx_k;
        end
      end
    end

    cand_elem_idx = iq_q[cand_iq_idx].use_cl_order
                  ? {7'd0, iq_q[cand_iq_idx].expand_cnt[1:0], iq_q[cand_iq_idx].expand_cnt[2]}
                  : iq_q[cand_iq_idx].expand_cnt;
    cand_idx_boff = elem_to_total_boff(cand_elem_idx, iq_q[cand_iq_idx].idx_eew);
  end

  // VRF read port 1 reads indexed offset vector vs2 for the selected candidate IQ
  assign vrf_rd1_vreg_o = iq_q[cand_iq_idx].vs2 + {2'b00, cand_idx_boff[8:6]};

  // Stage 4B: Compute final expansion address, unaligned split, and RAW check (indexed + non-indexed)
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
  logic [3:0]        exp_nbytes;
  logic [4:0]        exp_vreg;
  logic [5:0]        exp_vrf_boff;
  logic              exp_last_piece;

  always_comb begin
    automatic iq_entry_t         ce       = iq_q[cand_iq_idx];
    automatic logic [63:0]       idx_off  = extract_idx_offset(vrf_rd1_data_i, cand_idx_boff[5:0], ce.idx_eew);
    automatic logic [6:0]        cfboff   = calc_field_byte_off(ce.field_cnt, ce.eew);
    automatic logic [ADDR_W-1:0] eaddr    = ce.sub_phase ? ce.cur_addr
                                          : (ce.base_addr + idx_off[ADDR_W-1:0] + {{(ADDR_W-7){1'b0}}, cfboff});
    automatic logic [3:0]        esize    = eew_to_bytes(ce.eew);
    automatic logic [2:0]        boff0    = eaddr[2:0];
    automatic logic [3:0]        avail0   = 4'd8 - {1'b0, boff0};
    automatic logic              crosses  = (esize > avail0);
    automatic logic [8:0]        tot_boff = elem_to_total_boff(cand_elem_idx, ce.eew);
    automatic logic [5:0]        vboff0   = tot_boff[5:0];
    automatic logic [WORD_W-1:0] iwa      = '0;
    automatic logic              rblk     = 1'b0;

    exp_iq_idx     = cand_iq_idx;
    exp_no_wait    = ce.no_wait;
    exp_is_ordered = ce.is_ordered;
    exp_is_ff      = ce.is_ff;
    exp_is_ff_seg = ce.is_ff && (ce.nf != 3'd0);
    exp_field_cnt = ce.field_cnt;
    exp_elem_idx  = cand_elem_idx;
    exp_elem_addr = eaddr;

    if (iq_is_idx[cand_iq_idx]) begin
      if (!ce.sub_phase) begin
        iwa            = eaddr[ADDR_W-1:3];
        exp_mem_boff   = boff0;
        exp_nbytes     = crosses ? avail0 : esize;
        exp_vrf_boff   = vboff0;
        exp_ff_bshift  = 3'd0;
        exp_last_piece = !crosses;
      end else begin
        iwa            = eaddr[ADDR_W-1:3] + WORD_W'(1);
        exp_mem_boff   = 3'd0;
        exp_nbytes     = esize - avail0;
        exp_vrf_boff   = vboff0 + {2'b00, avail0};
        exp_ff_bshift  = avail0[2:0];
        exp_last_piece = 1'b1;
      end
      exp_word_addr = iwa;
      exp_vreg      = ce.vd + calc_field_vreg_off(ce.field_cnt, ce.regs_per_field) + {2'b00, tot_boff[8:6]};

      rblk = 1'b0;
      for (int s = 0; s < SQ_DEPTH; s++) begin
        if (ce.older_sq_mask[s] && sq_q[s].valid && !sq_q[s].killed) begin
          if ((iwa >= sq_q[s].min_word) && (iwa <= sq_q[s].max_word)) begin
            rblk = 1'b1;
          end
        end
      end
      exp_raw_blocked = rblk;
    end else begin
      exp_word_addr   = iq_sub_word_addr[cand_iq_idx];
      exp_mem_boff    = iq_sub_mem_boff[cand_iq_idx];
      exp_nbytes      = iq_sub_nbytes[cand_iq_idx];
      exp_vreg        = iq_sub_vreg[cand_iq_idx];
      exp_vrf_boff    = iq_sub_vrf_boff[cand_iq_idx];
      exp_ff_bshift   = iq_sub_bshift[cand_iq_idx];
      exp_last_piece  = iq_sub_last_piece[cand_iq_idx];
      exp_raw_blocked = 1'b0;
    end

    exp_ff_elem_last = exp_is_ff_seg && exp_last_piece && (ce.field_cnt == ce.nf);
    exp_valid        = cand_valid && !exp_raw_blocked;
  end

  // ---------------------------------------------------------------------------
  // 5. Response Demux (Load TIDs 0..13 vs Store TIDs 14..15) & CQ CAM Lookup
  // ---------------------------------------------------------------------------
  logic             rsp_fire;
  logic [TID_W-1:0] rsp_tid;
  logic             load_rsp_fire;
  logic [TID_W-1:0] load_rsp_idx;
  logic             st_rsp_fire;
  logic             st_rsp_slot;

  assign mem_rsp_ready_o = 1'b1;
  assign rsp_fire        = mem_rsp_valid_i && !mem_rsp_i.aborted;
  assign rsp_tid         = mem_rsp_i.tid[TID_W-1:0];
  assign load_rsp_fire   = rsp_fire && (rsp_tid < TID_W'(ST_TID_BASE));
  assign load_rsp_idx    = load_rsp_fire ? rsp_tid : '0;
  assign st_rsp_fire     = rsp_fire && (rsp_tid >= TID_W'(ST_TID_BASE));
  assign st_rsp_slot     = rsp_tid[0];

  logic             cq_merge_hit;
  logic [TID_W-1:0] cq_merge_idx;
  logic             cq_has_free;
  logic [TID_W-1:0] cq_free_idx;
  logic             exp_do_merge;
  logic             exp_do_alloc;

  always_comb begin
    automatic logic [3:0] max_w = (exp_is_ff && !exp_is_ff_seg && ff_hold_valid_q) ? 4'(MAX_WAITERS - 1) : 4'(MAX_WAITERS);

    cq_merge_hit = 1'b0;
    cq_merge_idx = '0;
    cq_has_free  = 1'b0;
    cq_free_idx  = '0;

    for (int i = 0; i < CQ_DEPTH; i++) begin
      if ((cq_q[i].state == CQ_FREE) && !cq_has_free) begin
        cq_has_free = 1'b1;
        cq_free_idx = TID_W'(i);
      end

      if (ENABLE_VLSU_COALESCE && exp_valid && !exp_is_ordered && !cq_merge_hit &&
          (cq_q[i].word_addr == exp_word_addr) &&
          (cq_q[i].waiter_cnt < max_w)) begin
        if (exp_is_ff) begin
          // FF loads coalesce strictly within their own OPEN 8 B word (and same elem for vlseg*ff)
          if (cq_q[i].is_ff && (cq_q[i].ff_iq_idx == exp_iq_idx) && (cq_q[i].state == CQ_OPEN) &&
              (!exp_is_ff_seg || (cq_q[i].ff_first_elem == exp_elem_idx))) begin
            cq_merge_hit = 1'b1;
            cq_merge_idx = TID_W'(i);
          end
        end else begin
          if (!cq_q[i].is_ff && !cq_q[i].is_ordered &&
              ((cq_q[i].state == CQ_OPEN) ||
               ((cq_q[i].state == CQ_INFLIGHT) && !(load_rsp_fire && (load_rsp_idx == TID_W'(i)))))) begin
            cq_merge_hit = 1'b1;
            cq_merge_idx = TID_W'(i);
          end
        end
      end
    end
  end

  assign exp_do_merge = exp_valid && cq_merge_hit;
  // FF loads issue strictly one 8 B word at a time (and wait for segmented element commit)
  assign exp_do_alloc = exp_valid && !cq_merge_hit && cq_has_free
                     && (!exp_is_ff || ((iq_q[exp_iq_idx].pending_cnt == 10'd0) && !ff_seg_commit_q));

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
  logic                st_free_tid_slot;
  logic                st_waw_inflight;
  logic                st_war_blocked;
  logic [CQ_DEPTH-1:0] cq_war_flush;
  logic                req_store_valid;

  // Direct read addresses of store data (vs3 -> rd0) & store index (vs2 -> rd2) from shared VRF
  logic [8:0] st_total_boff_comb;
  logic [8:0] st_idx_total_boff_comb;
  assign st_total_boff_comb     = elem_to_total_boff(sq_q[sq_exec_ptr_q].issue_cnt, sq_q[sq_exec_ptr_q].eew);
  assign st_idx_total_boff_comb = elem_to_total_boff(sq_q[sq_exec_ptr_q].issue_cnt, sq_q[sq_exec_ptr_q].idx_eew);
  assign vrf_rd0_vreg_o         = sq_q[sq_exec_ptr_q].vs3
                                + calc_field_vreg_off(sq_q[sq_exec_ptr_q].field_cnt, sq_q[sq_exec_ptr_q].regs_per_field)
                                + {2'b00, st_total_boff_comb[8:6]};
  assign vrf_rd2_vreg_o         = sq_q[sq_exec_ptr_q].vs2 + {2'b00, st_idx_total_boff_comb[8:6]};

  always_comb begin
    automatic sq_entry_t         sc               = sq_q[sq_exec_ptr_q];
    automatic logic              st_is_idx        = (sc.mode == VLSU_IDX_UNORD) || (sc.mode == VLSU_IDX_ORD);
    automatic logic [63:0]       st_idx_off       = extract_idx_offset(vrf_rd2_data_i, st_idx_total_boff_comb[5:0], sc.idx_eew);
    automatic logic [6:0]        st_fboff         = calc_field_byte_off(sc.field_cnt, sc.eew);
    automatic logic [ADDR_W-1:0] st_elem_addr     = (st_is_idx ? (sc.base_addr + st_idx_off[ADDR_W-1:0]) : sc.cur_addr)
                                                  + {{(ADDR_W-7){1'b0}}, st_fboff};
    automatic logic [5:0]        st_vrf_boff      = st_total_boff_comb[5:0];
    automatic logic [3:0]        st_elem_size     = eew_to_bytes(sc.eew);
    automatic logic [2:0]        st_boff0         = st_elem_addr[2:0];
    automatic logic [3:0]        st_avail0        = 4'd8 - {1'b0, st_boff0};
    automatic logic              st_crosses       = (st_elem_size > st_avail0);
    automatic logic [63:0]       st_elem_bytes64  = 64'd0;
    automatic logic [63:0]       st_sub_data_lo   = 64'd0;
    automatic logic              has_older_waiter = 1'b0;

    for (int b = 0; b < 8; b++) begin
      if (({1'b0, st_vrf_boff} + 7'(b)) < 7'(VLENB)) begin
        st_elem_bytes64[b*8 +: 8] = vrf_rd0_data_i[({1'b0, st_vrf_boff} + 7'(b)) * 8 +: 8];
      end
    end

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

    st_head_valid     = sc.valid && sc.committed && !sc.killed && (sc.issue_cnt < sc.vl);
    st_head_mask_skip = st_head_valid && !sc.sub_phase && (sc.field_cnt == 3'd0) && !sc.vm && !v0_mask_i[sc.issue_cnt[8:0]];
    st_head_active    = st_head_valid && !st_head_mask_skip;

    // Free store TID slot (TIDs 14..15) & same-word inflight store WAW ordering
    st_has_free_tid  = 1'b0;
    st_free_tid_slot = 1'b0;
    st_waw_inflight  = 1'b0;
    for (int t = 0; t < ST_MAX_INFLIGHT; t++) begin
      if (!st_inflight_q[t].valid && !st_has_free_tid) begin
        st_has_free_tid  = 1'b1;
        st_free_tid_slot = 1'(t);
      end
      if (st_inflight_q[t].valid && (st_inflight_q[t].word_addr == st_sub_word_addr)) begin
        st_waw_inflight = 1'b1;
      end
    end

    // Memory WAR check: wait for older unexpanded IQs and overlapping CQ entries
    st_war_blocked = 1'b0;
    cq_war_flush   = '0;

    if (st_head_active) begin
      for (int i = 0; i < IQ_DEPTH; i++) begin
        if (sc.older_iq_mask[i] && iq_q[i].valid && !iq_q[i].killed &&
            (iq_q[i].expand_cnt < iq_q[i].vl)) begin
          st_war_blocked = 1'b1;
        end
      end

      for (int c = 0; c < CQ_DEPTH; c++) begin
        has_older_waiter = 1'b0;
        if (cq_q[c].state != CQ_FREE) begin
          for (int w = 0; w < MAX_WAITERS; w++) begin
            if (cq_q[c].waiters[w].valid && sc.older_iq_mask[cq_q[c].waiters[w].iq_idx]) begin
              has_older_waiter = 1'b1;
            end
          end
          if (has_older_waiter) begin
            if (cq_q[c].word_addr == st_sub_word_addr) begin
              st_war_blocked = 1'b1;
            end
            if ((cq_q[c].state == CQ_OPEN) &&
                (cq_q[c].word_addr >= sc.min_word) && (cq_q[c].word_addr <= sc.max_word)) begin
              cq_war_flush[c] = 1'b1;
            end
          end
        end
      end
    end

    // Ordered indexed stores (vsoxei*) issue strictly one element/piece at a time to preserve program order
    req_store_valid = st_head_active && st_has_free_tid && !st_war_blocked && !st_waw_inflight
                   && (!sc.is_ordered || (sc.inflight_cnt == 2'd0));
  end

  // ---------------------------------------------------------------------------
  // 7. Cache-Line-First Load Selector & Memory Port Arbitration (Store > Load)
  // ---------------------------------------------------------------------------
  logic [CQ_DEPTH-1:0] cq_ff_flush;
  logic [CQ_DEPTH-1:0] cq_issue_eligible;
  logic                req_load_valid;
  logic [TID_W-1:0]    req_load_idx;
  logic                load_order_stall;
  logic                sel_store_req;
  logic                sel_load_req;
  logic                store_req_fire;
  logic                load_req_fire;

  always_comb begin
    req_load_valid = 1'b0;
    req_load_idx   = '0;

    for (int i = 0; i < CQ_DEPTH; i++) begin
      cq_ff_flush[i] = (cq_q[i].state == CQ_OPEN) && cq_q[i].is_ff &&
                       (   (iq_q[cq_q[i].ff_iq_idx].expand_cnt >= iq_q[cq_q[i].ff_iq_idx].vl)
                        || iq_q[cq_q[i].ff_iq_idx].killed
                        || (cq_q[i].is_ff_seg && (iq_q[cq_q[i].ff_iq_idx].expand_cnt != cq_q[i].ff_first_elem))
                        || (exp_valid && exp_is_ff && (exp_iq_idx == cq_q[i].ff_iq_idx) && !cq_merge_hit) );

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

    // Priority 1a: contiguous next 16 B cache-line even word (maximizes downstream burst merging)
    if (!req_load_valid) begin
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if (!req_load_valid && cq_issue_eligible[i] && (cq_q[i].word_addr[0] == 1'b0) &&
            (cq_q[i].word_addr[WORD_W-1:1] == (last_even_line_q + (ADDR_W-4)'(1)))) begin
          req_load_valid = 1'b1;
          req_load_idx   = TID_W'(i);
        end
      end
    end

    // Priority 1b: any eligible even 64-bit word (addr[3]==0)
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

  // Optional host store-buffer ordering gate (0-cycle; completely bypassed when ENABLE_HOST_ORDER_SYNC==0)
  assign load_order_stall = ENABLE_HOST_ORDER_SYNC && !host_stbuf_empty_i;

  assign sel_store_req = req_store_valid;
  assign sel_load_req  = !req_store_valid && req_load_valid && !load_order_stall;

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
  assign load_req_fire  = sel_load_req  && mem_req_ready_i;

  // ---------------------------------------------------------------------------
  // 8. EARTH Load Fan-Out to Shared VRF & Completion Pulse Selection
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0][VL_W-1:0] iq_rsp_dec;
  logic        ff_split0_hit;
  logic [4:0]  ff_split0_vreg;
  logic [5:0]  ff_split0_boff;
  logic [7:0]  ff_split0_be;
  logic [63:0] ff_split0_data;

  always_comb begin
    automatic cq_waiter_t  wt    = '0;
    automatic logic [63:0] sdata = 64'd0;
    vrf_wr_en_o    = '0;
    vrf_wr_vreg_o  = '0;
    vrf_wr_boff_o  = '0;
    vrf_wr_be_o    = '0;
    vrf_wr_data_o  = '0;
    iq_rsp_dec     = '0;
    ff_split0_hit  = 1'b0;
    ff_split0_vreg = 5'd0;
    ff_split0_boff = 6'd0;
    ff_split0_be   = 8'd0;
    ff_split0_data = 64'd0;

    if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
      for (int w = 0; w < MAX_WAITERS; w++) begin
        wt = cq_q[load_rsp_idx].waiters[w];
        if (wt.valid) begin
          iq_rsp_dec[wt.iq_idx] = iq_rsp_dec[wt.iq_idx] + 10'd1;
          sdata = mem_rsp_i.rdata[DATA_W-1:0] >> ({3'd0, wt.mem_boff} * 6'd8);
          // Segmented FF stages into ff_seg_buf_q and commits atomically on element completion
          if (!cq_q[load_rsp_idx].is_ff_seg && !iq_q[wt.iq_idx].killed && !mem_rsp_i.error) begin
            if (wt.is_ff_split0) begin
              // Hold lower piece of an unaligned non-seg FF element until its upper piece succeeds
              ff_split0_hit  = 1'b1;
              ff_split0_vreg = wt.vreg;
              ff_split0_boff = wt.vrf_boff;
              ff_split0_be   = nbytes_to_mask(wt.nbytes);
              ff_split0_data = sdata;
            end else begin
              vrf_wr_en_o[w]   = 1'b1;
              vrf_wr_vreg_o[w] = wt.vreg;
              vrf_wr_boff_o[w] = wt.vrf_boff;
              vrf_wr_be_o[w]   = nbytes_to_mask(wt.nbytes);
              vrf_wr_data_o[w] = sdata;
            end
          end
        end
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
          (iq_q[i].expand_cnt >= iq_q[i].vl) && (iq_q[i].pending_cnt == 10'd0) &&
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
                        (sq_q[sq_exec_ptr_q].inflight_cnt == 2'd0);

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
      last_even_line_q   <= '0;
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

      // 3) Free completed or killed IQ entries (and apply response pending_cnt decrements)
      for (int i = 0; i < IQ_DEPTH; i++) begin
        if (iq_q[i].valid) begin
          // Parallel mask-skip for inactive masked elements
          if (iq_mask_skip[i]) begin
            iq_q[i].expand_cnt <= iq_q[i].expand_cnt + 10'd1;
            iq_q[i].cur_addr   <= iq_q[i].cur_addr + iq_q[i].stride_eff;
          end

          // Update pending_cnt from load responses and CQ expansion
          if (iq_rsp_dec[i] != 10'd0) begin
            iq_q[i].pending_cnt <= iq_q[i].pending_cnt - iq_rsp_dec[i];
          end

          // Release completed IQ (after pulsing vlsu_ld_done) or drained killed IQ
          if ((ld_done_sel && (ld_done_iq_idx == 2'(i))) ||
              (iq_q[i].killed && (iq_q[i].pending_cnt == 10'd0))) begin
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

      // 4) Load response frees CQ entry & handles Fault-Only-First (vle*ff / vlseg*ff)
      if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
        cq_q[load_rsp_idx].state      <= CQ_FREE;
        cq_q[load_rsp_idx].is_ordered <= 1'b0;
        cq_q[load_rsp_idx].is_ff      <= 1'b0;
        cq_q[load_rsp_idx].is_ff_seg  <= 1'b0;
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
            // Stage returning fields of current vlseg*ff element; commit atomically on last field
            if (iq_q[fiq].valid && !iq_q[fiq].killed) begin
              for (int w = 0; w < MAX_WAITERS; w++) begin
                automatic cq_waiter_t  wt_s   = cq_q[load_rsp_idx].waiters[w];
                if (wt_s.valid) begin
                  automatic logic [2:0]  fslot = wt_s.ff_field;
                  automatic logic [63:0] sd    = mem_rsp_i.rdata[DATA_W-1:0] >> ({3'd0, wt_s.mem_boff} * 6'd8);
                  automatic logic [7:0]  bm    = nbytes_to_mask(wt_s.nbytes);
                  if (wt_s.ff_bshift == 3'd0) begin
                    ff_seg_buf_q[fslot].valid <= 1'b1;
                    ff_seg_buf_q[fslot].vreg  <= wt_s.vreg;
                    ff_seg_buf_q[fslot].boff  <= wt_s.vrf_boff;
                    ff_seg_buf_q[fslot].be    <= bm;
                    ff_seg_buf_q[fslot].data  <= sd;
                  end else begin
                    ff_seg_buf_q[fslot].valid <= 1'b1;
                    ff_seg_buf_q[fslot].be    <= ff_seg_buf_q[fslot].be | (bm << wt_s.ff_bshift);
                    for (int b = 0; b < 8; b++) begin
                      if (bm[b] && ({1'b0, wt_s.ff_bshift} + 4'(b) < 4'd8)) begin
                        ff_seg_buf_q[fslot].data[(wt_s.ff_bshift + 3'(b)) * 8 +: 8] <= sd[b*8 +: 8];
                      end
                    end
                  end
                  if (wt_s.is_ff_elem_last) begin
                    ff_seg_commit_q <= 1'b1;
                  end
                end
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
        if (cq_q[req_load_idx].word_addr[0] == 1'b0) begin
          last_even_line_q <= cq_q[req_load_idx].word_addr[WORD_W-1:1];
        end
      end

      // 6) IQ -> CQ expansion (merge onto existing OPEN/INFLIGHT word OR allocate new CQ)
      if (exp_do_merge) begin
        automatic logic [2:0] wslot = cq_q[cq_merge_idx].waiter_cnt[2:0];
        cq_q[cq_merge_idx].waiters[wslot] <= '{
          valid:           1'b1,
          is_ff_split0:    exp_is_ff && !exp_is_ff_seg && !exp_last_piece,
          is_ff_elem_last: exp_ff_elem_last,
          ff_field:        exp_field_cnt,
          ff_bshift:       exp_ff_bshift,
          iq_idx:          exp_iq_idx,
          vreg:            exp_vreg,
          vrf_boff:        exp_vrf_boff,
          mem_boff:        exp_mem_boff,
          nbytes:          exp_nbytes
        };
        cq_q[cq_merge_idx].waiter_cnt <= cq_q[cq_merge_idx].waiter_cnt + 4'd1;

        iq_q[exp_iq_idx].pending_cnt <= iq_q[exp_iq_idx].pending_cnt + 10'd1 - iq_rsp_dec[exp_iq_idx];
        if (exp_last_piece) begin
          iq_q[exp_iq_idx].sub_phase <= 1'b0;
          if (iq_q[exp_iq_idx].field_cnt == iq_q[exp_iq_idx].nf) begin
            iq_q[exp_iq_idx].field_cnt  <= 3'd0;
            iq_q[exp_iq_idx].expand_cnt <= iq_q[exp_iq_idx].expand_cnt + 10'd1;
            iq_q[exp_iq_idx].cur_addr   <= iq_q[exp_iq_idx].cur_addr + iq_q[exp_iq_idx].stride_eff;
            if (!exp_no_wait) begin
              rr_iq_ptr_q <= exp_iq_idx + 2'd1;
            end
          end else begin
            iq_q[exp_iq_idx].field_cnt <= iq_q[exp_iq_idx].field_cnt + 3'd1;
          end
        end else begin
          iq_q[exp_iq_idx].sub_phase <= 1'b1;
          if (iq_is_idx[exp_iq_idx]) begin
            iq_q[exp_iq_idx].cur_addr <= exp_elem_addr;
          end
        end

        vlsu_elem_req_cnt  <= vlsu_elem_req_cnt  + 64'd1;
        vlsu_coalesced_cnt <= vlsu_coalesced_cnt + 64'd1;
      end else if (exp_do_alloc) begin
        cq_q[cq_free_idx].state         <= CQ_OPEN;
        cq_q[cq_free_idx].no_wait       <= exp_no_wait;
        cq_q[cq_free_idx].is_ordered    <= exp_is_ordered;
        cq_q[cq_free_idx].is_ff         <= exp_is_ff;
        cq_q[cq_free_idx].is_ff_seg     <= exp_is_ff_seg;
        cq_q[cq_free_idx].ff_iq_idx     <= exp_iq_idx;
        cq_q[cq_free_idx].ff_first_elem <= exp_elem_idx;
        cq_q[cq_free_idx].word_addr     <= exp_word_addr;
        cq_q[cq_free_idx].wait_cnt      <= 4'd0;
        cq_q[cq_free_idx].waiter_cnt    <= 4'd1;
        cq_q[cq_free_idx].waiters[0]    <= '{
          valid:           1'b1,
          is_ff_split0:    exp_is_ff && !exp_is_ff_seg && !exp_last_piece,
          is_ff_elem_last: exp_ff_elem_last,
          ff_field:        exp_field_cnt,
          ff_bshift:       exp_ff_bshift,
          iq_idx:          exp_iq_idx,
          vreg:            exp_vreg,
          vrf_boff:        exp_vrf_boff,
          mem_boff:        exp_mem_boff,
          nbytes:          exp_nbytes
        };
        for (int w = 1; w < MAX_WAITERS; w++) begin
          cq_q[cq_free_idx].waiters[w].valid <= 1'b0;
        end

        iq_q[exp_iq_idx].pending_cnt <= iq_q[exp_iq_idx].pending_cnt + 10'd1 - iq_rsp_dec[exp_iq_idx];
        if (exp_last_piece) begin
          iq_q[exp_iq_idx].sub_phase <= 1'b0;
          if (iq_q[exp_iq_idx].field_cnt == iq_q[exp_iq_idx].nf) begin
            iq_q[exp_iq_idx].field_cnt  <= 3'd0;
            iq_q[exp_iq_idx].expand_cnt <= iq_q[exp_iq_idx].expand_cnt + 10'd1;
            iq_q[exp_iq_idx].cur_addr   <= iq_q[exp_iq_idx].cur_addr + iq_q[exp_iq_idx].stride_eff;
            if (!exp_no_wait) begin
              rr_iq_ptr_q <= exp_iq_idx + 2'd1;
            end
          end else begin
            iq_q[exp_iq_idx].field_cnt <= iq_q[exp_iq_idx].field_cnt + 3'd1;
          end
        end else begin
          iq_q[exp_iq_idx].sub_phase <= 1'b1;
          if (iq_is_idx[exp_iq_idx]) begin
            iq_q[exp_iq_idx].cur_addr <= exp_elem_addr;
          end
        end

        vlsu_elem_req_cnt <= vlsu_elem_req_cnt + 64'd1;
      end else if (cand_valid && exp_raw_blocked) begin
        // Rotate round-robin pointer when an indexed IQ hits RAW so older IQs can make progress
        rr_iq_ptr_q <= cand_iq_idx + 2'd1;
      end

      // 7) Store response & Store issue updates
      if (st_rsp_fire && st_inflight_q[st_rsp_slot].valid) begin
        automatic logic [1:0] rsq = st_inflight_q[st_rsp_slot].sq_idx;
        st_inflight_q[st_rsp_slot].valid <= 1'b0;
        if (sq_q[rsq].valid) begin
          sq_q[rsq].inflight_cnt <= sq_q[rsq].inflight_cnt - 2'd1;
        end
      end

      if (st_head_mask_skip) begin
        sq_q[sq_exec_ptr_q].issue_cnt <= sq_q[sq_exec_ptr_q].issue_cnt + 10'd1;
        sq_q[sq_exec_ptr_q].cur_addr  <= sq_q[sq_exec_ptr_q].cur_addr + sq_q[sq_exec_ptr_q].stride_eff;
      end else if (store_req_fire) begin
        st_inflight_q[st_free_tid_slot].valid     <= 1'b1;
        st_inflight_q[st_free_tid_slot].sq_idx    <= sq_exec_ptr_q;
        st_inflight_q[st_free_tid_slot].word_addr <= st_sub_word_addr;

        // Handle simultaneous store issue + store response for the same sq_exec_ptr_q
        if (st_rsp_fire && st_inflight_q[st_rsp_slot].valid &&
            (st_inflight_q[st_rsp_slot].sq_idx == sq_exec_ptr_q)) begin
          sq_q[sq_exec_ptr_q].inflight_cnt <= sq_q[sq_exec_ptr_q].inflight_cnt;
        end else begin
          sq_q[sq_exec_ptr_q].inflight_cnt <= sq_q[sq_exec_ptr_q].inflight_cnt + 2'd1;
        end

        if (st_sub_last_piece) begin
          sq_q[sq_exec_ptr_q].sub_phase <= 1'b0;
          if (sq_q[sq_exec_ptr_q].field_cnt == sq_q[sq_exec_ptr_q].nf) begin
            sq_q[sq_exec_ptr_q].field_cnt <= 3'd0;
            sq_q[sq_exec_ptr_q].issue_cnt <= sq_q[sq_exec_ptr_q].issue_cnt + 10'd1;
            sq_q[sq_exec_ptr_q].cur_addr  <= sq_q[sq_exec_ptr_q].cur_addr + sq_q[sq_exec_ptr_q].stride_eff;
          end else begin
            sq_q[sq_exec_ptr_q].field_cnt <= sq_q[sq_exec_ptr_q].field_cnt + 3'd1;
          end
        end else begin
          sq_q[sq_exec_ptr_q].sub_phase <= 1'b1;
        end

        vlsu_store_req_cnt <= vlsu_store_req_cnt + 64'd1;
      end

      // Advance sq_exec_ptr_q when head store completes or was killed
      if (st_head_done || (sq_q[sq_exec_ptr_q].valid && sq_q[sq_exec_ptr_q].killed)) begin
        sq_q[sq_exec_ptr_q].valid <= 1'b0;
        sq_exec_ptr_q             <= sq_exec_ptr_q + 2'd1;
        for (int i = 0; i < IQ_DEPTH; i++) begin
          iq_q[i].older_sq_mask[sq_exec_ptr_q] <= 1'b0;
        end
      end

      // 8) Accept newly dispatched load or store micro-op (discard if same-cycle kill)
      if (vlsu_disp_valid_i && vlsu_disp_ready_o && !vlsu_disp_kill_i) begin
        if (!vlsu_disp_uop_i.is_store) begin
          iq_q[iq_free_idx].valid         <= 1'b1;
          iq_q[iq_free_idx].committed     <= vlsu_disp_commit_i;
          iq_q[iq_free_idx].killed        <= 1'b0;
          iq_q[iq_free_idx].mode          <= vlsu_disp_uop_i.mode;
          iq_q[iq_free_idx].eew           <= vlsu_disp_uop_i.eew;
          iq_q[iq_free_idx].idx_eew       <= vlsu_disp_uop_i.idx_eew;
          iq_q[iq_free_idx].is_ordered    <= vlsu_disp_uop_i.is_ordered;
          iq_q[iq_free_idx].is_ff         <= vlsu_disp_uop_i.is_ff;
          iq_q[iq_free_idx].nf            <= vlsu_disp_uop_i.nf;
          iq_q[iq_free_idx].regs_per_field <= vlsu_disp_uop_i.regs_per_field;
          iq_q[iq_free_idx].vl            <= vlsu_disp_uop_i.vl;
          iq_q[iq_free_idx].vm            <= vlsu_disp_uop_i.vm;
          iq_q[iq_free_idx].use_cl_order  <= disp_use_cl_order;
          iq_q[iq_free_idx].no_wait       <= disp_no_wait;
          iq_q[iq_free_idx].vd            <= vlsu_disp_uop_i.vd_vs3;
          iq_q[iq_free_idx].vs2           <= vlsu_disp_uop_i.vs2;
          iq_q[iq_free_idx].base_addr     <= vlsu_disp_uop_i.base_addr[ADDR_W-1:0];
          iq_q[iq_free_idx].stride_eff    <= disp_stride_eff;
          iq_q[iq_free_idx].cur_addr      <= disp_start_addr;
          iq_q[iq_free_idx].expand_cnt    <= vlsu_disp_uop_i.vstart;
          iq_q[iq_free_idx].field_cnt     <= 3'd0;
          iq_q[iq_free_idx].sub_phase     <= 1'b0;
          iq_q[iq_free_idx].pending_cnt   <= 10'd0;
          iq_q[iq_free_idx].cmd_id        <= vlsu_disp_uop_i.cmd_id;
          iq_q[iq_free_idx].ff_trunc      <= 1'b0;
          iq_q[iq_free_idx].ff_new_vl     <= 10'd0;
          iq_q[iq_free_idx].ff_exc        <= 1'b0;
          for (int s = 0; s < SQ_DEPTH; s++) begin
            iq_q[iq_free_idx].older_sq_mask[s] <= sq_q[s].valid && !sq_q[s].killed &&
                !((st_head_done || sq_q[sq_exec_ptr_q].killed) && (2'(s) == sq_exec_ptr_q));
          end
        end else begin
          sq_q[sq_alloc_ptr_q].valid        <= 1'b1;
          sq_q[sq_alloc_ptr_q].committed    <= vlsu_disp_commit_i;
          sq_q[sq_alloc_ptr_q].killed       <= 1'b0;
          sq_q[sq_alloc_ptr_q].mode         <= vlsu_disp_uop_i.mode;
          sq_q[sq_alloc_ptr_q].eew          <= vlsu_disp_uop_i.eew;
          sq_q[sq_alloc_ptr_q].idx_eew      <= vlsu_disp_uop_i.idx_eew;
          sq_q[sq_alloc_ptr_q].is_ordered   <= vlsu_disp_uop_i.is_ordered;
          sq_q[sq_alloc_ptr_q].nf           <= vlsu_disp_uop_i.nf;
          sq_q[sq_alloc_ptr_q].regs_per_field <= vlsu_disp_uop_i.regs_per_field;
          sq_q[sq_alloc_ptr_q].vl           <= vlsu_disp_uop_i.vl;
          sq_q[sq_alloc_ptr_q].vm           <= vlsu_disp_uop_i.vm;
          sq_q[sq_alloc_ptr_q].vs3          <= vlsu_disp_uop_i.vd_vs3;
          sq_q[sq_alloc_ptr_q].vs2          <= vlsu_disp_uop_i.vs2;
          sq_q[sq_alloc_ptr_q].base_addr    <= vlsu_disp_uop_i.base_addr[ADDR_W-1:0];
          sq_q[sq_alloc_ptr_q].stride_eff   <= disp_stride_eff;
          sq_q[sq_alloc_ptr_q].cur_addr     <= disp_start_addr;
          sq_q[sq_alloc_ptr_q].min_word     <= disp_min_word;
          sq_q[sq_alloc_ptr_q].max_word     <= disp_max_word;
          sq_q[sq_alloc_ptr_q].issue_cnt    <= vlsu_disp_uop_i.vstart;
          sq_q[sq_alloc_ptr_q].field_cnt    <= 3'd0;
          sq_q[sq_alloc_ptr_q].sub_phase    <= 1'b0;
          sq_q[sq_alloc_ptr_q].inflight_cnt <= 2'd0;
          sq_q[sq_alloc_ptr_q].cmd_id       <= vlsu_disp_uop_i.cmd_id;
          for (int i = 0; i < IQ_DEPTH; i++) begin
            sq_q[sq_alloc_ptr_q].older_iq_mask[i] <= iq_q[i].valid && !iq_q[i].killed &&
                !(ld_done_sel && (ld_done_iq_idx == 2'(i)));
          end
          sq_alloc_ptr_q <= sq_alloc_ptr_q + 2'd1;
        end
      end
    end
  end

`ifndef SYNTHESIS
  final begin
    $display("[vlsu_top] ENABLE_VLSU_COALESCE=%0d VLSU_COALESCE_WAIT=%0d vlsu_elem_req_cnt=%0d vlsu_l1d_req_cnt=%0d vlsu_coalesced_cnt=%0d vlsu_store_req_cnt=%0d vlsu_ff_trunc_cnt=%0d vlsu_ff_exc_cnt=%0d",
             ENABLE_VLSU_COALESCE, VLSU_COALESCE_WAIT, vlsu_elem_req_cnt, vlsu_l1d_req_cnt,
             vlsu_coalesced_cnt, vlsu_store_req_cnt, vlsu_ff_trunc_cnt, vlsu_ff_exc_cnt);
  end
`endif

endmodule
