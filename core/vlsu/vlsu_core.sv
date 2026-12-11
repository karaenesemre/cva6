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
//                directly to HPDcache WBUF with CV-X-IF commit gating, direct VRF
//                read under sequencer WAR lock, and Memory RAW/WAR hazard safety.

module vlsu_core
  import vpu_pkg::*;
#(
    parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT   = 4,
    parameter int unsigned XLEN                 = 64,
    parameter int unsigned PLEN                 = 56,
    parameter int unsigned DcacheIdWidth        = 4
) (
    input  logic                            clk_i,
    input  logic                            rst_ni,

    // Decoded micro-op dispatch from vpu_sequencer
    input  logic                            vlsu_disp_valid_i,
    output logic                            vlsu_disp_ready_o,
    input  vlsu_uop_t                       vlsu_disp_uop_i,
    input  logic                            vlsu_disp_commit_i,
    input  logic                            vlsu_disp_kill_i,

    // Deferred CV-X-IF commit/kill from vpu_sequencer
    input  logic                            vlsu_commit_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0]        vlsu_commit_cmd_id_i,
    input  logic                            vlsu_commit_kill_i,

    // Independent load / store completion pulses to vpu_sequencer
    output logic                            vlsu_ld_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0]        vlsu_ld_done_cmd_id_o,
    output logic                            vlsu_st_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0]        vlsu_st_done_cmd_id_o,

    // Shared VRF byte-granular scatter write ports (EARTH fan-out)
    output logic [VLSU_WR_PORTS-1:0]        vrf_wr_en_o,
    output logic [VLSU_WR_PORTS-1:0][4:0]   vrf_wr_vreg_o,
    output logic [VLSU_WR_PORTS-1:0][5:0]   vrf_wr_boff_o,
    output logic [VLSU_WR_PORTS-1:0][7:0]   vrf_wr_be_o,
    output logic [VLSU_WR_PORTS-1:0][63:0]  vrf_wr_data_o,

    // Shared VRF read ports (rd0 = store data, rd1 = indexed offsets) + v0 mask
    output logic [4:0]                      vrf_rd0_vreg_o,
    input  logic [VLEN-1:0]                 vrf_rd0_data_i,
    output logic [4:0]                      vrf_rd1_vreg_o,
    input  logic [VLEN-1:0]                 vrf_rd1_data_i,
    input  logic [VLEN-1:0]                 v0_mask_i,

    // Direct physically-indexed HPDcache requester port
    output logic                            vlsu_dcache_req_valid_o,
    input  logic                            vlsu_dcache_req_ready_i,
    output logic                            vlsu_dcache_req_we_o,
    output logic [PLEN-1:0]                 vlsu_dcache_req_paddr_o,
    output logic [DcacheIdWidth-1:0]        vlsu_dcache_req_tid_o,
    output logic [2:0]                      vlsu_dcache_req_size_o,
    output logic [XLEN/8-1:0]               vlsu_dcache_req_be_o,
    output logic [XLEN-1:0]                 vlsu_dcache_req_wdata_o,
    output logic                            vlsu_dcache_req_cacheable_o,
    output logic                            vlsu_dcache_req_bufferable_o,
    input  logic                            vlsu_dcache_rsp_valid_i,
    input  logic [XLEN-1:0]                 vlsu_dcache_rsp_rdata_i,
    input  logic [DcacheIdWidth-1:0]        vlsu_dcache_rsp_tid_i,
    input  logic                            vlsu_dcache_rsp_error_i,
    input  logic                            vlsu_dcache_rsp_aborted_i
);

  localparam int unsigned IQ_DEPTH        = 4;
  localparam int unsigned SQ_DEPTH        = 4;
  localparam int unsigned CQ_DEPTH        = 14; // TIDs 0..13 for Loads
  localparam int unsigned ST_TID_BASE     = 14; // TIDs 14..15 for Stores
  localparam int unsigned ST_MAX_INFLIGHT = 2;
  localparam int unsigned MAX_WAITERS     = VLSU_WR_PORTS; // 8
  localparam int unsigned WORD_W          = PLEN - 3;

  // Silence unused response error input cleanly
  logic rsp_error_unused;
  assign rsp_error_unused = vlsu_dcache_rsp_error_i;

  // ---------------------------------------------------------------------------
  // 1. Internal State Types (IQ, CQ + Waiter Metadata, SQ + Inflight Store TIDs)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                     valid;
    logic                     killed;
    vlsu_mode_e               mode;
    eew_e                     eew;
    logic [VL_W-1:0]          vl;
    logic                     vm;
    logic                     use_cl_order;
    logic                     no_wait;
    logic [4:0]               vd;
    logic [PLEN-1:0]          base_addr;
    logic [PLEN-1:0]          stride_eff;
    logic [PLEN-1:0]          cur_addr;
    logic [VL_W-1:0]          expand_cnt;
    logic                     sub_phase;
    logic [VL_W-1:0]          pending_cnt;
    logic [SQ_DEPTH-1:0]      older_sq_mask;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
    logic [7:0][31:0]         idx_offs;
  } iq_entry_t;

  typedef enum logic [1:0] {
    CQ_FREE     = 2'd0,
    CQ_OPEN     = 2'd1,
    CQ_INFLIGHT = 2'd2
  } cq_state_e;

  typedef struct packed {
    logic       valid;
    logic [1:0] iq_idx;
    logic [4:0] vreg;
    logic [5:0] vrf_boff;
    logic [2:0] mem_boff;
    logic [3:0] nbytes;
  } cq_waiter_t;

  typedef struct packed {
    cq_state_e                    state;
    logic                         no_wait;
    logic [WORD_W-1:0]            word_addr;
    logic [3:0]                   wait_cnt;
    logic [3:0]                   waiter_cnt;
    cq_waiter_t [MAX_WAITERS-1:0] waiters;
  } cq_entry_t;

  typedef struct packed {
    logic                     valid;
    logic                     committed;
    logic                     killed;
    eew_e                     eew;
    logic [VL_W-1:0]          vl;
    logic                     vm;
    logic [4:0]               vs3;
    logic [PLEN-1:0]          stride_eff;
    logic [PLEN-1:0]          cur_addr;
    logic [WORD_W-1:0]        min_word;
    logic [WORD_W-1:0]        max_word;
    logic [VL_W-1:0]          issue_cnt;
    logic                     sub_phase;
    logic [1:0]               inflight_cnt;
    logic [IQ_DEPTH-1:0]      older_iq_mask;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
  } sq_entry_t;

  typedef struct packed {
    logic              valid;
    logic [1:0]        sq_idx;
    logic [WORD_W-1:0] word_addr;
  } st_inflight_t;

  iq_entry_t    iq_q [IQ_DEPTH];
  cq_entry_t    cq_q [CQ_DEPTH];
  sq_entry_t    sq_q [SQ_DEPTH];
  st_inflight_t st_inflight_q [ST_MAX_INFLIGHT];

  logic [1:0]        rr_iq_ptr_q;
  logic [1:0]        sq_alloc_ptr_q;
  logic [1:0]        sq_exec_ptr_q;
  logic [PLEN-5:0]   last_even_line_q;

  // Performance counters (simulation / debug)
  logic [63:0] vlsu_elem_req_cnt;
  logic [63:0] vlsu_l1d_req_cnt;
  logic [63:0] vlsu_coalesced_cnt;
  logic [63:0] vlsu_store_req_cnt;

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

  // VRF read port 1 snapshots indexed offsets on VLSU_IDX_UNORD dispatch
  assign vrf_rd1_vreg_o = vlsu_disp_uop_i.vs2;

  // Compute effective stride, initial cur_addr, and store bounding box on dispatch
  logic [PLEN-1:0]   disp_stride_eff;
  logic [PLEN-1:0]   disp_start_addr;
  logic [WORD_W-1:0] disp_min_word;
  logic [WORD_W-1:0] disp_max_word;
  logic              disp_use_cl_order;
  logic              disp_no_wait;

  always_comb begin
    automatic logic [3:0]      ebytes     = eew_to_bytes(vlsu_disp_uop_i.eew);
    automatic logic [PLEN-1:0] base_p     = vlsu_disp_uop_i.base_addr[PLEN-1:0];
    automatic logic [PLEN-1:0] vstart_ext = {{(PLEN-VL_W){1'b0}}, vlsu_disp_uop_i.vstart};
    automatic logic [PLEN-1:0] last_idx   = {{(PLEN-VL_W){1'b0}}, (vlsu_disp_uop_i.vl - 10'd1)};
    automatic logic [PLEN-1:0] addr_first;
    automatic logic [PLEN-1:0] addr_last;
    automatic logic [PLEN-1:0] addr_lo;
    automatic logic [PLEN-1:0] addr_hi;
    automatic logic            neg_stride;

    if (vlsu_disp_uop_i.mode == VLSU_STRIDED) begin
      disp_stride_eff = vlsu_disp_uop_i.stride[PLEN-1:0];
      neg_stride      = vlsu_disp_uop_i.stride[63];
    end else begin
      disp_stride_eff = {{(PLEN-4){1'b0}}, ebytes};
      neg_stride      = 1'b0;
    end

    addr_first      = base_p + (vstart_ext * disp_stride_eff);
    addr_last       = base_p + (last_idx   * disp_stride_eff);
    disp_start_addr = addr_first;

    if (neg_stride) begin
      addr_lo = addr_last;
      addr_hi = addr_first + {{(PLEN-4){1'b0}}, (ebytes - 4'd1)};
    end else begin
      addr_lo = addr_first;
      addr_hi = addr_last  + {{(PLEN-4){1'b0}}, (ebytes - 4'd1)};
    end
    disp_min_word = addr_lo[PLEN-1:3];
    disp_max_word = addr_hi[PLEN-1:3];

    // Preserve Phase 2A/2B cache-line-first order (0,2,4,6,1,3,5,7) for aligned 8-elem loads
    disp_use_cl_order = !vlsu_disp_uop_i.is_store && (vlsu_disp_uop_i.vl == 10'd8) &&
                        (vlsu_disp_uop_i.vstart == 10'd0) &&
                        (  (((vlsu_disp_uop_i.mode == VLSU_UNIT) || (vlsu_disp_uop_i.mode == VLSU_WHOLE)) &&
                            (vlsu_disp_uop_i.eew == EEW_64) && (base_p[2:0] == 3'b000))
                        || ((vlsu_disp_uop_i.mode == VLSU_STRIDED) && (disp_stride_eff[2:0] == 3'b000)) );

    // Aligned 64-bit unit-stride / whole-register loads already cover full 8 B words -> 0 wait
    disp_no_wait = !vlsu_disp_uop_i.is_store && (vlsu_disp_uop_i.eew == EEW_64) &&
                   (base_p[2:0] == 3'b000) && vlsu_disp_uop_i.vm &&
                   ((vlsu_disp_uop_i.mode == VLSU_UNIT) || (vlsu_disp_uop_i.mode == VLSU_WHOLE));
  end

  // ---------------------------------------------------------------------------
  // 4. Per-IQ Address Calculation, Mask Skip, Unaligned Splitter & Memory RAW
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0]              iq_exp_active;
  logic [IQ_DEPTH-1:0]              iq_mask_skip;
  logic [IQ_DEPTH-1:0][WORD_W-1:0]  iq_sub_word_addr;
  logic [IQ_DEPTH-1:0][2:0]         iq_sub_mem_boff;
  logic [IQ_DEPTH-1:0][3:0]         iq_sub_nbytes;
  logic [IQ_DEPTH-1:0][4:0]         iq_sub_vreg;
  logic [IQ_DEPTH-1:0][5:0]         iq_sub_vrf_boff;
  logic [IQ_DEPTH-1:0]              iq_sub_last_piece;
  logic [IQ_DEPTH-1:0]              iq_raw_blocked;

  always_comb begin
    automatic iq_entry_t       e;
    automatic logic [VL_W-1:0] elem_idx;
    automatic logic [2:0]      ln3;
    automatic logic [PLEN-1:0] soff3;
    automatic logic [PLEN-1:0] elem_addr;
    automatic logic [3:0]      elem_size;
    automatic logic [2:0]      boff0;
    automatic logic [3:0]      avail0;
    automatic logic            crosses;
    automatic logic [8:0]      total_boff;
    automatic logic [4:0]      vreg_i;
    automatic logic [5:0]      vboff_i;
    automatic logic [WORD_W-1:0] swa;
    automatic logic            rblk;

    for (int i = 0; i < IQ_DEPTH; i++) begin
      e = iq_q[i];

      if (e.use_cl_order) begin
        ln3      = {e.expand_cnt[1:0], e.expand_cnt[2]};
        elem_idx = {7'd0, ln3};
      end else begin
        ln3      = e.expand_cnt[2:0];
        elem_idx = e.expand_cnt;
      end

      soff3 = (ln3[0] ? e.stride_eff : '0)
            + (ln3[1] ? {e.stride_eff[PLEN-2:0], 1'b0} : '0)
            + (ln3[2] ? {e.stride_eff[PLEN-3:0], 2'b00} : '0);

      if (e.mode == VLSU_IDX_UNORD) begin
        elem_addr = e.base_addr + {{(PLEN-32){1'b0}}, e.idx_offs[ln3]};
      end else if (e.use_cl_order) begin
        elem_addr = e.base_addr + soff3;
      end else begin
        elem_addr = e.cur_addr;
      end

      elem_size  = eew_to_bytes(e.eew);
      boff0      = elem_addr[2:0];
      avail0     = 4'd8 - {1'b0, boff0};
      crosses    = (elem_size > avail0);
      total_boff = elem_to_total_boff(elem_idx, e.eew);
      vreg_i     = e.vd + {2'b00, total_boff[8:6]};
      vboff_i    = total_boff[5:0];

      if (!e.sub_phase) begin
        swa                  = elem_addr[PLEN-1:3];
        iq_sub_mem_boff[i]   = boff0;
        iq_sub_nbytes[i]     = crosses ? avail0 : elem_size;
        iq_sub_vrf_boff[i]   = vboff_i;
        iq_sub_last_piece[i] = !crosses;
      end else begin
        swa                  = elem_addr[PLEN-1:3] + WORD_W'(1);
        iq_sub_mem_boff[i]   = 3'd0;
        iq_sub_nbytes[i]     = elem_size - avail0;
        iq_sub_vrf_boff[i]   = vboff_i + {2'b00, avail0};
        iq_sub_last_piece[i] = 1'b1;
      end

      iq_sub_word_addr[i] = swa;
      iq_sub_vreg[i]      = vreg_i;

      iq_exp_active[i] = e.valid && !e.killed && (e.expand_cnt < e.vl);
      // Inactive masked element (v0[elem_idx] == 0): skip without issuing memory req
      iq_mask_skip[i]  = iq_exp_active[i] && !e.sub_phase && !e.vm && !v0_mask_i[elem_idx[8:0]];

      // Memory RAW check against older active stores using store bounding box
      rblk = 1'b0;
      for (int s = 0; s < SQ_DEPTH; s++) begin
        if (e.older_sq_mask[s] && sq_q[s].valid && !sq_q[s].killed) begin
          if ((swa >= sq_q[s].min_word) && (swa <= sq_q[s].max_word)) begin
            rblk = 1'b1;
          end
        end
      end
      iq_raw_blocked[i] = rblk;
    end
  end

  // Select one active, non-masked, non-RAW-blocked IQ to expand into CQ
  logic            exp_valid;
  logic [1:0]      exp_iq_idx;
  logic            exp_no_wait;
  logic [WORD_W-1:0] exp_word_addr;
  logic [2:0]      exp_mem_boff;
  logic [3:0]      exp_nbytes;
  logic [4:0]      exp_vreg;
  logic [5:0]      exp_vrf_boff;
  logic            exp_last_piece;

  always_comb begin
    automatic logic [1:0] idx_k = 2'd0;
    exp_valid   = 1'b0;
    exp_iq_idx  = 2'd0;

    // Priority 0: aligned 64-bit unit/whole loads keep cache-line heads contiguous
    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (!exp_valid && iq_exp_active[i] && !iq_mask_skip[i] &&
          iq_q[i].no_wait && !iq_raw_blocked[i]) begin
        exp_valid  = 1'b1;
        exp_iq_idx = 2'(i);
      end
    end

    // Priority 1: round-robin across active coalescable loads (enables WarpPool inter-inst merging)
    if (!exp_valid) begin
      for (int k = 0; k < IQ_DEPTH; k++) begin
        idx_k = rr_iq_ptr_q + 2'(k);
        if (!exp_valid && iq_exp_active[idx_k] && !iq_mask_skip[idx_k] && !iq_raw_blocked[idx_k]) begin
          exp_valid  = 1'b1;
          exp_iq_idx = idx_k;
        end
      end
    end

    exp_no_wait    = iq_q[exp_iq_idx].no_wait;
    exp_word_addr  = iq_sub_word_addr[exp_iq_idx];
    exp_mem_boff   = iq_sub_mem_boff[exp_iq_idx];
    exp_nbytes     = iq_sub_nbytes[exp_iq_idx];
    exp_vreg       = iq_sub_vreg[exp_iq_idx];
    exp_vrf_boff   = iq_sub_vrf_boff[exp_iq_idx];
    exp_last_piece = iq_sub_last_piece[exp_iq_idx];
  end

  // ---------------------------------------------------------------------------
  // 5. Response Demux (Load TIDs 0..13 vs Store TIDs 14..15) & CQ CAM Lookup
  // ---------------------------------------------------------------------------
  logic                     rsp_fire;
  logic [DcacheIdWidth-1:0] rsp_tid;
  logic                     load_rsp_fire;
  logic [DcacheIdWidth-1:0] load_rsp_idx;
  logic                     st_rsp_fire;
  logic                     st_rsp_slot;

  assign rsp_fire      = vlsu_dcache_rsp_valid_i && !vlsu_dcache_rsp_aborted_i;
  assign rsp_tid       = vlsu_dcache_rsp_tid_i;
  assign load_rsp_fire = rsp_fire && (rsp_tid < DcacheIdWidth'(ST_TID_BASE));
  assign load_rsp_idx  = load_rsp_fire ? rsp_tid : '0;
  assign st_rsp_fire   = rsp_fire && (rsp_tid >= DcacheIdWidth'(ST_TID_BASE));
  assign st_rsp_slot   = rsp_tid[0];

  logic                     cq_merge_hit;
  logic [DcacheIdWidth-1:0] cq_merge_idx;
  logic                     cq_has_free;
  logic [DcacheIdWidth-1:0] cq_free_idx;
  logic                     exp_do_merge;
  logic                     exp_do_alloc;

  always_comb begin
    cq_merge_hit = 1'b0;
    cq_merge_idx = '0;
    cq_has_free  = 1'b0;
    cq_free_idx  = '0;

    for (int i = 0; i < CQ_DEPTH; i++) begin
      if ((cq_q[i].state == CQ_FREE) && !cq_has_free) begin
        cq_has_free = 1'b1;
        cq_free_idx = DcacheIdWidth'(i);
      end

      if (ENABLE_VLSU_COALESCE && exp_valid && !cq_merge_hit &&
          (cq_q[i].word_addr == exp_word_addr) &&
          (cq_q[i].waiter_cnt < 4'(MAX_WAITERS)) &&
          ((cq_q[i].state == CQ_OPEN) ||
           ((cq_q[i].state == CQ_INFLIGHT) && !(load_rsp_fire && (load_rsp_idx == DcacheIdWidth'(i)))))) begin
        cq_merge_hit = 1'b1;
        cq_merge_idx = DcacheIdWidth'(i);
      end
    end
  end

  assign exp_do_merge = exp_valid && cq_merge_hit;
  assign exp_do_alloc = exp_valid && !cq_merge_hit && cq_has_free;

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
  logic [PLEN-1:0]     st_paddr;
  logic [2:0]          st_size;
  logic [XLEN/8-1:0]   st_be;
  logic [XLEN-1:0]     st_wdata;
  logic                st_has_free_tid;
  logic                st_free_tid_slot;
  logic                st_waw_inflight;
  logic                st_war_blocked;
  logic [CQ_DEPTH-1:0] cq_war_flush;
  logic                req_store_valid;

  // Direct read address of store data from shared VRF (separate from data read block to avoid UNOPTFLAT)
  logic [8:0] st_total_boff_comb;
  assign st_total_boff_comb = elem_to_total_boff(sq_q[sq_exec_ptr_q].issue_cnt, sq_q[sq_exec_ptr_q].eew);
  assign vrf_rd0_vreg_o     = sq_q[sq_exec_ptr_q].vs3 + {2'b00, st_total_boff_comb[8:6]};

  always_comb begin
    automatic sq_entry_t   sc               = sq_q[sq_exec_ptr_q];
    automatic logic [5:0]  st_vrf_boff      = st_total_boff_comb[5:0];
    automatic logic [3:0]  st_elem_size     = eew_to_bytes(sc.eew);
    automatic logic [2:0]  st_boff0         = sc.cur_addr[2:0];
    automatic logic [3:0]  st_avail0        = 4'd8 - {1'b0, st_boff0};
    automatic logic        st_crosses       = (st_elem_size > st_avail0);
    automatic logic [63:0] st_elem_bytes64  = 64'd0;
    automatic logic [63:0] st_sub_data_lo   = 64'd0;
    automatic logic        has_older_waiter = 1'b0;

    for (int b = 0; b < 8; b++) begin
      if (({1'b0, st_vrf_boff} + 7'(b)) < 7'(VLENB)) begin
        st_elem_bytes64[b*8 +: 8] = vrf_rd0_data_i[({1'b0, st_vrf_boff} + 7'(b)) * 8 +: 8];
      end
    end

    if (!sc.sub_phase) begin
      st_sub_word_addr  = sc.cur_addr[PLEN-1:3];
      st_sub_mem_boff   = st_boff0;
      st_sub_nbytes     = st_crosses ? st_avail0 : st_elem_size;
      st_sub_data_lo    = st_elem_bytes64;
      st_sub_last_piece = !st_crosses;
    end else begin
      st_sub_word_addr  = sc.cur_addr[PLEN-1:3] + WORD_W'(1);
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
    st_head_mask_skip = st_head_valid && !sc.sub_phase && !sc.vm && !v0_mask_i[sc.issue_cnt[8:0]];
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

    req_store_valid = st_head_active && st_has_free_tid && !st_war_blocked && !st_waw_inflight;
  end

  // ---------------------------------------------------------------------------
  // 7. Cache-Line-First Load Selector & HPDcache Port Arbitration (Store > Load)
  // ---------------------------------------------------------------------------
  logic [CQ_DEPTH-1:0]      cq_issue_eligible;
  logic                     req_load_valid;
  logic [DcacheIdWidth-1:0] req_load_idx;
  logic                     sel_store_req;
  logic                     sel_load_req;
  logic                     store_req_fire;
  logic                     load_req_fire;

  always_comb begin
    req_load_valid = 1'b0;
    req_load_idx   = '0;

    for (int i = 0; i < CQ_DEPTH; i++) begin
      cq_issue_eligible[i] = (cq_q[i].state == CQ_OPEN)
                          && (   !ENABLE_VLSU_COALESCE
                              || cq_q[i].no_wait
                              || cq_war_flush[i]
                              || (cq_q[i].waiter_cnt == 4'(MAX_WAITERS))
                              || !cq_has_free
                              || (cq_q[i].wait_cnt >= 4'(VLSU_COALESCE_WAIT)) );
    end

    // Priority 0: WAR-blocking older CQ entries flush immediately
    for (int i = 0; i < CQ_DEPTH; i++) begin
      if (!req_load_valid && cq_issue_eligible[i] && cq_war_flush[i]) begin
        req_load_valid = 1'b1;
        req_load_idx   = DcacheIdWidth'(i);
      end
    end

    // Priority 1a: contiguous next 16 B cache-line even word (maximizes AXI burst merging)
    if (!req_load_valid) begin
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if (!req_load_valid && cq_issue_eligible[i] && (cq_q[i].word_addr[0] == 1'b0) &&
            (cq_q[i].word_addr[WORD_W-1:1] == (last_even_line_q + (PLEN-4)'(1)))) begin
          req_load_valid = 1'b1;
          req_load_idx   = DcacheIdWidth'(i);
        end
      end
    end

    // Priority 1b: any eligible even 64-bit word (addr[3]==0)
    if (!req_load_valid) begin
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if (!req_load_valid && cq_issue_eligible[i] && (cq_q[i].word_addr[0] == 1'b0)) begin
          req_load_valid = 1'b1;
          req_load_idx   = DcacheIdWidth'(i);
        end
      end
    end

    // Priority 2: any eligible odd 64-bit word (addr[3]==1)
    if (!req_load_valid) begin
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if (!req_load_valid && cq_issue_eligible[i]) begin
          req_load_valid = 1'b1;
          req_load_idx   = DcacheIdWidth'(i);
        end
      end
    end
  end

  assign sel_store_req = req_store_valid;
  assign sel_load_req  = !req_store_valid && req_load_valid;

  assign vlsu_dcache_req_valid_o      = sel_store_req || sel_load_req;
  assign vlsu_dcache_req_we_o         = sel_store_req;
  assign vlsu_dcache_req_paddr_o      = sel_store_req ? st_paddr
                                                      : {cq_q[req_load_idx].word_addr, 3'b000};
  assign vlsu_dcache_req_tid_o        = sel_store_req ? (DcacheIdWidth'(ST_TID_BASE) + DcacheIdWidth'(st_free_tid_slot))
                                                      : req_load_idx;
  assign vlsu_dcache_req_size_o       = sel_store_req ? st_size  : 3'd3;
  assign vlsu_dcache_req_be_o         = sel_store_req ? st_be    : {(XLEN/8){1'b1}};
  assign vlsu_dcache_req_wdata_o      = sel_store_req ? st_wdata : '0;
  assign vlsu_dcache_req_cacheable_o  = 1'b1;
  assign vlsu_dcache_req_bufferable_o = 1'b1;

  assign store_req_fire = sel_store_req && vlsu_dcache_req_ready_i;
  assign load_req_fire  = sel_load_req  && vlsu_dcache_req_ready_i;

  // ---------------------------------------------------------------------------
  // 8. EARTH Load Fan-Out to Shared VRF & Completion Pulse Selection
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0][VL_W-1:0] iq_rsp_dec;

  always_comb begin
    automatic cq_waiter_t wt = '0;
    vrf_wr_en_o   = '0;
    vrf_wr_vreg_o = '0;
    vrf_wr_boff_o = '0;
    vrf_wr_be_o   = '0;
    vrf_wr_data_o = '0;
    iq_rsp_dec    = '0;

    if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
      for (int w = 0; w < MAX_WAITERS; w++) begin
        wt = cq_q[load_rsp_idx].waiters[w];
        if (wt.valid) begin
          iq_rsp_dec[wt.iq_idx] = iq_rsp_dec[wt.iq_idx] + 10'd1;
          if (!iq_q[wt.iq_idx].killed) begin
            vrf_wr_en_o[w]   = 1'b1;
            vrf_wr_vreg_o[w] = wt.vreg;
            vrf_wr_boff_o[w] = wt.vrf_boff;
            vrf_wr_be_o[w]   = nbytes_to_mask(wt.nbytes);
            vrf_wr_data_o[w] = vlsu_dcache_rsp_rdata_i >> ({3'd0, wt.mem_boff} * 6'd8);
          end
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
      if (!ld_done_sel && iq_q[i].valid && !iq_q[i].killed &&
          (iq_q[i].expand_cnt >= iq_q[i].vl) && (iq_q[i].pending_cnt == 10'd0)) begin
        ld_done_sel    = 1'b1;
        ld_done_iq_idx = 2'(i);
      end
    end
  end

  assign vlsu_ld_done_valid_o  = ld_done_sel;
  assign vlsu_ld_done_cmd_id_o = iq_q[ld_done_iq_idx].cmd_id;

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
      vlsu_elem_req_cnt  <= 64'd0;
      vlsu_l1d_req_cnt   <= 64'd0;
      vlsu_coalesced_cnt <= 64'd0;
      vlsu_store_req_cnt <= 64'd0;
      for (int i = 0; i < IQ_DEPTH; i++) iq_q[i] <= '0;
      for (int i = 0; i < CQ_DEPTH; i++) cq_q[i] <= '0;
      for (int i = 0; i < SQ_DEPTH; i++) sq_q[i] <= '0;
      for (int t = 0; t < ST_MAX_INFLIGHT; t++) st_inflight_q[t] <= '0;
    end else begin
      // 1) Age wait_cnt for OPEN CQ entries
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if ((cq_q[i].state == CQ_OPEN) && (cq_q[i].wait_cnt < 4'hF)) begin
          cq_q[i].wait_cnt <= cq_q[i].wait_cnt + 4'd1;
        end
      end

      // 2) Deferred commit / kill from vpu_sequencer
      if (vlsu_commit_valid_i) begin
        for (int s = 0; s < SQ_DEPTH; s++) begin
          if (sq_q[s].valid && (sq_q[s].cmd_id == vlsu_commit_cmd_id_i)) begin
            if (vlsu_commit_kill_i) begin
              sq_q[s].killed <= 1'b1;
            end else begin
              sq_q[s].committed <= 1'b1;
            end
          end
        end
        if (vlsu_commit_kill_i) begin
          for (int i = 0; i < IQ_DEPTH; i++) begin
            if (iq_q[i].valid && (iq_q[i].cmd_id == vlsu_commit_cmd_id_i)) begin
              iq_q[i].killed <= 1'b1;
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
            for (int s = 0; s < SQ_DEPTH; s++) begin
              sq_q[s].older_iq_mask[i] <= 1'b0;
            end
          end
        end
      end

      // 4) Load response frees CQ entry
      if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
        cq_q[load_rsp_idx].state      <= CQ_FREE;
        cq_q[load_rsp_idx].waiter_cnt <= 4'd0;
        cq_q[load_rsp_idx].wait_cnt   <= 4'd0;
        for (int w = 0; w < MAX_WAITERS; w++) begin
          cq_q[load_rsp_idx].waiters[w].valid <= 1'b0;
        end
      end

      // 5) Load HPDcache request transitions CQ OPEN -> INFLIGHT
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
          valid:    1'b1,
          iq_idx:   exp_iq_idx,
          vreg:     exp_vreg,
          vrf_boff: exp_vrf_boff,
          mem_boff: exp_mem_boff,
          nbytes:   exp_nbytes
        };
        cq_q[cq_merge_idx].waiter_cnt <= cq_q[cq_merge_idx].waiter_cnt + 4'd1;

        iq_q[exp_iq_idx].pending_cnt <= iq_q[exp_iq_idx].pending_cnt + 10'd1 - iq_rsp_dec[exp_iq_idx];
        if (exp_last_piece) begin
          iq_q[exp_iq_idx].expand_cnt <= iq_q[exp_iq_idx].expand_cnt + 10'd1;
          iq_q[exp_iq_idx].sub_phase  <= 1'b0;
          iq_q[exp_iq_idx].cur_addr   <= iq_q[exp_iq_idx].cur_addr + iq_q[exp_iq_idx].stride_eff;
          if (!exp_no_wait) begin
            rr_iq_ptr_q <= exp_iq_idx + 2'd1;
          end
        end else begin
          iq_q[exp_iq_idx].sub_phase <= 1'b1;
        end

        vlsu_elem_req_cnt  <= vlsu_elem_req_cnt  + 64'd1;
        vlsu_coalesced_cnt <= vlsu_coalesced_cnt + 64'd1;
      end else if (exp_do_alloc) begin
        cq_q[cq_free_idx].state       <= CQ_OPEN;
        cq_q[cq_free_idx].no_wait     <= exp_no_wait;
        cq_q[cq_free_idx].word_addr   <= exp_word_addr;
        cq_q[cq_free_idx].wait_cnt    <= 4'd0;
        cq_q[cq_free_idx].waiter_cnt  <= 4'd1;
        cq_q[cq_free_idx].waiters[0]  <= '{
          valid:    1'b1,
          iq_idx:   exp_iq_idx,
          vreg:     exp_vreg,
          vrf_boff: exp_vrf_boff,
          mem_boff: exp_mem_boff,
          nbytes:   exp_nbytes
        };
        for (int w = 1; w < MAX_WAITERS; w++) begin
          cq_q[cq_free_idx].waiters[w].valid <= 1'b0;
        end

        iq_q[exp_iq_idx].pending_cnt <= iq_q[exp_iq_idx].pending_cnt + 10'd1 - iq_rsp_dec[exp_iq_idx];
        if (exp_last_piece) begin
          iq_q[exp_iq_idx].expand_cnt <= iq_q[exp_iq_idx].expand_cnt + 10'd1;
          iq_q[exp_iq_idx].sub_phase  <= 1'b0;
          iq_q[exp_iq_idx].cur_addr   <= iq_q[exp_iq_idx].cur_addr + iq_q[exp_iq_idx].stride_eff;
          if (!exp_no_wait) begin
            rr_iq_ptr_q <= exp_iq_idx + 2'd1;
          end
        end else begin
          iq_q[exp_iq_idx].sub_phase <= 1'b1;
        end

        vlsu_elem_req_cnt <= vlsu_elem_req_cnt + 64'd1;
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
          sq_q[sq_exec_ptr_q].issue_cnt <= sq_q[sq_exec_ptr_q].issue_cnt + 10'd1;
          sq_q[sq_exec_ptr_q].sub_phase <= 1'b0;
          sq_q[sq_exec_ptr_q].cur_addr  <= sq_q[sq_exec_ptr_q].cur_addr + sq_q[sq_exec_ptr_q].stride_eff;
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
          iq_q[iq_free_idx].killed        <= 1'b0;
          iq_q[iq_free_idx].mode          <= vlsu_disp_uop_i.mode;
          iq_q[iq_free_idx].eew           <= vlsu_disp_uop_i.eew;
          iq_q[iq_free_idx].vl            <= vlsu_disp_uop_i.vl;
          iq_q[iq_free_idx].vm            <= vlsu_disp_uop_i.vm;
          iq_q[iq_free_idx].use_cl_order  <= disp_use_cl_order;
          iq_q[iq_free_idx].no_wait       <= disp_no_wait;
          iq_q[iq_free_idx].vd            <= vlsu_disp_uop_i.vd_vs3;
          iq_q[iq_free_idx].base_addr     <= vlsu_disp_uop_i.base_addr[PLEN-1:0];
          iq_q[iq_free_idx].stride_eff    <= disp_stride_eff;
          iq_q[iq_free_idx].cur_addr      <= disp_start_addr;
          iq_q[iq_free_idx].expand_cnt    <= vlsu_disp_uop_i.vstart;
          iq_q[iq_free_idx].sub_phase     <= 1'b0;
          iq_q[iq_free_idx].pending_cnt   <= 10'd0;
          iq_q[iq_free_idx].cmd_id        <= vlsu_disp_uop_i.cmd_id;
          for (int s = 0; s < SQ_DEPTH; s++) begin
            iq_q[iq_free_idx].older_sq_mask[s] <= sq_q[s].valid && !sq_q[s].killed &&
                !((st_head_done || sq_q[sq_exec_ptr_q].killed) && (2'(s) == sq_exec_ptr_q));
          end
          for (int k = 0; k < 8; k++) begin
            iq_q[iq_free_idx].idx_offs[k] <= vrf_rd1_data_i[k*32 +: 32];
          end
        end else begin
          sq_q[sq_alloc_ptr_q].valid        <= 1'b1;
          sq_q[sq_alloc_ptr_q].committed    <= vlsu_disp_commit_i;
          sq_q[sq_alloc_ptr_q].killed       <= 1'b0;
          sq_q[sq_alloc_ptr_q].eew          <= vlsu_disp_uop_i.eew;
          sq_q[sq_alloc_ptr_q].vl           <= vlsu_disp_uop_i.vl;
          sq_q[sq_alloc_ptr_q].vm           <= vlsu_disp_uop_i.vm;
          sq_q[sq_alloc_ptr_q].vs3          <= vlsu_disp_uop_i.vd_vs3;
          sq_q[sq_alloc_ptr_q].stride_eff   <= disp_stride_eff;
          sq_q[sq_alloc_ptr_q].cur_addr     <= disp_start_addr;
          sq_q[sq_alloc_ptr_q].min_word     <= disp_min_word;
          sq_q[sq_alloc_ptr_q].max_word     <= disp_max_word;
          sq_q[sq_alloc_ptr_q].issue_cnt    <= vlsu_disp_uop_i.vstart;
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
    $display("[vlsu_top] ENABLE_VLSU_COALESCE=%0d VLSU_COALESCE_WAIT=%0d vlsu_elem_req_cnt=%0d vlsu_l1d_req_cnt=%0d vlsu_coalesced_cnt=%0d vlsu_store_req_cnt=%0d",
             ENABLE_VLSU_COALESCE, VLSU_COALESCE_WAIT, vlsu_elem_req_cnt, vlsu_l1d_req_cnt,
             vlsu_coalesced_cnt, vlsu_store_req_cnt);
  end
`endif

endmodule
