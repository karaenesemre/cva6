// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: VLSU Top-Level (Phase 2C: EARTH + WarpPool Load Coalescer & Hazard-Safe Store Path)
//              - Preserves CUS_ADD / CUS_NOP / compressed instructions via
//                wrapped cvxif_example_coprocessor.
//              - 8 x 512-bit (64 B = 8 x 64-bit) VRF (v0..v7).
//              - Six conflict-free custom-0 (opcode 7'b0001011) 32-bit CV-X-IF
//                instructions:
//                  * VLD64  vd,  (rs1):      funct7={4'b0000, vd},  funct3=0, rd=x0, rs2=x0
//                  * VEXT   rd,  vs1, imm3:  funct7={4'b0001, vs1}, funct3=imm3, rs1=x0, rs2=x0
//                  * VLSE32 vd,  (rs1), rs2: funct7={4'b0010, vd},  funct3=0, rd=x0
//                  * VLXE32 vd,  (rs1), vs2: funct7={4'b0011, vd},  funct3=vs2, rd=x0, rs2=x0
//                  * VST64  vs3, (rs1):      funct7={4'b0100, vs3}, funct3=0, rd=x0, rs2=x0
//                  * VSSE32 vs3, (rs1), rs2: funct7={4'b0101, vs3}, funct3=0, rd=x0
//              - Non-blocking 4-entry Load Instruction Queue (IQ) with WAW/RAW
//                hazard checking and round-robin inter-instruction expansion.
//              - 14-entry 8 B-word Load Coalescing Queue (CQ, TIDs 0..13) + Waiter
//                Metadata Tracker supporting intra-instruction (EARTH) and
//                inter-instruction (WarpPool) merging onto OPEN & INFLIGHT loads.
//              - 4-entry WarpPool Store Queue (SQ, bypassing Load CQ directly to
//                HPDcache WBUF using TIDs 14..15) with CV-X-IF commit gating
//                (no HPDcache write before commit / discard on commit_kill),
//                VRF RAW stall, Memory WAR wait (with immediate CQ flush), and
//                Memory RAW protection blocking younger overlapping loads.

module vlsu_top #(
    // VLSU Coalescer Parameters
    parameter bit          ENABLE_VLSU_COALESCE = 1'b1,
    parameter int unsigned VLSU_COALESCE_WAIT   = 4,
    // CVXIF Types
    parameter int unsigned NrRgprPorts          = 2,
    parameter int unsigned XLEN                 = 64,
    parameter int unsigned PLEN                 = 56,
    parameter int unsigned DcacheIdWidth        = 4,
    parameter type         readregflags_t       = logic,
    parameter type         writeregflags_t      = logic,
    parameter type         id_t                 = logic,
    parameter type         hartid_t             = logic,
    parameter type         x_compressed_req_t   = logic,
    parameter type         x_compressed_resp_t  = logic,
    parameter type         x_issue_req_t        = logic,
    parameter type         x_issue_resp_t       = logic,
    parameter type         x_register_t         = logic,
    parameter type         x_commit_t           = logic,
    parameter type         x_result_t           = logic,
    parameter type         cvxif_req_t          = logic,
    parameter type         cvxif_resp_t         = logic
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,
    // CV-X-IF interface
    input  cvxif_req_t               cvxif_req_i,
    output cvxif_resp_t              cvxif_resp_o,
    // Direct physically-indexed HPDcache requester port
    output logic                     vlsu_dcache_req_valid_o,
    input  logic                     vlsu_dcache_req_ready_i,
    output logic                     vlsu_dcache_req_we_o,
    output logic [PLEN-1:0]          vlsu_dcache_req_paddr_o,
    output logic [DcacheIdWidth-1:0] vlsu_dcache_req_tid_o,
    output logic [2:0]               vlsu_dcache_req_size_o,
    output logic [XLEN/8-1:0]        vlsu_dcache_req_be_o,
    output logic [XLEN-1:0]          vlsu_dcache_req_wdata_o,
    output logic                     vlsu_dcache_req_cacheable_o,
    output logic                     vlsu_dcache_req_bufferable_o,
    input  logic                     vlsu_dcache_rsp_valid_i,
    input  logic [XLEN-1:0]          vlsu_dcache_rsp_rdata_i,
    input  logic [DcacheIdWidth-1:0] vlsu_dcache_rsp_tid_i,
    input  logic                     vlsu_dcache_rsp_error_i,
    input  logic                     vlsu_dcache_rsp_aborted_i
);

  localparam logic [6:0]  OPCODE_CUSTOM0  = 7'b0001011;
  localparam int unsigned IQ_DEPTH        = 4;
  localparam int unsigned SQ_DEPTH        = 4;
  localparam int unsigned CQ_DEPTH        = 14; // TIDs 0..13 for Loads
  localparam int unsigned ST_TID_BASE     = 14; // TIDs 14..15 for Stores
  localparam int unsigned ST_MAX_INFLIGHT = 2;
  localparam int unsigned MAX_WAITERS     = 8;

  // ---------------------------------------------------------------------------
  // 1. Instruction Decode (custom-0, conflict-free with CUS_ADD / CUS_NOP)
  // ---------------------------------------------------------------------------
  logic [31:0] issue_instr;
  logic        is_vld64;
  logic        is_vext;
  logic        is_vlse32;
  logic        is_vlxe32;
  logic        is_vst64;
  logic        is_vsse32;
  logic        is_vlsu_load;
  logic        is_vlsu_store;
  logic        is_vlsu_instr;
  logic [2:0]  instr_vreg;   // vd for loads, vs1 for VEXT, vs3 for stores
  logic [2:0]  instr_funct3; // imm3 for VEXT, vs2 for VLXE32
  logic [4:0]  instr_rd;

  assign issue_instr  = cvxif_req_i.issue_req.instr;
  assign instr_vreg   = issue_instr[27:25];
  assign instr_funct3 = issue_instr[14:12];
  assign instr_rd     = issue_instr[11:7];

  // VLD64  vd,  (rs1):      opcode=0x0b, funct3=0, rd=x0, rs2=x0, funct7[6:3]=4'b0000
  assign is_vld64  = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                  && (issue_instr[14:12] == 3'b000)
                  && (issue_instr[11:7]  == 5'b00000)
                  && (issue_instr[24:20] == 5'b00000)
                  && (issue_instr[31:28] == 4'b0000);

  // VEXT   rd,  vs1, imm3:  opcode=0x0b, rs1=x0, rs2=x0, funct7[6:3]=4'b0001
  assign is_vext   = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                  && (issue_instr[19:15] == 5'b00000)
                  && (issue_instr[24:20] == 5'b00000)
                  && (issue_instr[31:28] == 4'b0001);

  // VLSE32 vd,  (rs1), rs2: opcode=0x0b, funct3=0, rd=x0, funct7[6:3]=4'b0010
  assign is_vlse32 = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                  && (issue_instr[14:12] == 3'b000)
                  && (issue_instr[11:7]  == 5'b00000)
                  && (issue_instr[31:28] == 4'b0010);

  // VLXE32 vd,  (rs1), vs2: opcode=0x0b, rd=x0, rs2=x0, funct7[6:3]=4'b0011
  assign is_vlxe32 = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                  && (issue_instr[11:7]  == 5'b00000)
                  && (issue_instr[24:20] == 5'b00000)
                  && (issue_instr[31:28] == 4'b0011);

  // VST64  vs3, (rs1):      opcode=0x0b, funct3=0, rd=x0, rs2=x0, funct7[6:3]=4'b0100
  assign is_vst64  = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                  && (issue_instr[14:12] == 3'b000)
                  && (issue_instr[11:7]  == 5'b00000)
                  && (issue_instr[24:20] == 5'b00000)
                  && (issue_instr[31:28] == 4'b0100);

  // VSSE32 vs3, (rs1), rs2: opcode=0x0b, funct3=0, rd=x0, funct7[6:3]=4'b0101
  assign is_vsse32 = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                  && (issue_instr[14:12] == 3'b000)
                  && (issue_instr[11:7]  == 5'b00000)
                  && (issue_instr[31:28] == 4'b0101);

  assign is_vlsu_load  = is_vld64 || is_vlse32 || is_vlxe32;
  assign is_vlsu_store = is_vst64 || is_vsse32;
  assign is_vlsu_instr = is_vlsu_load || is_vlsu_store || is_vext;

  // ---------------------------------------------------------------------------
  // 2. Existing CV-X-IF Example Coprocessor (CUS_ADD / CUS_NOP / compressed)
  // ---------------------------------------------------------------------------
  cvxif_req_t  copro_cvxif_req;
  cvxif_resp_t copro_cvxif_resp;

  always_comb begin
    copro_cvxif_req                = cvxif_req_i;
    copro_cvxif_req.issue_valid    = cvxif_req_i.issue_valid    && !is_vlsu_instr;
    copro_cvxif_req.register_valid = cvxif_req_i.register_valid && !is_vlsu_instr;
  end

  cvxif_example_coprocessor #(
      .NrRgprPorts        (NrRgprPorts),
      .XLEN               (XLEN),
      .readregflags_t     (readregflags_t),
      .writeregflags_t    (writeregflags_t),
      .id_t               (id_t),
      .hartid_t           (hartid_t),
      .x_compressed_req_t (x_compressed_req_t),
      .x_compressed_resp_t(x_compressed_resp_t),
      .x_issue_req_t      (x_issue_req_t),
      .x_issue_resp_t     (x_issue_resp_t),
      .x_register_t       (x_register_t),
      .x_commit_t         (x_commit_t),
      .x_result_t         (x_result_t),
      .cvxif_req_t        (cvxif_req_t),
      .cvxif_resp_t       (cvxif_resp_t)
  ) i_cvxif_coprocessor (
      .clk_i       (clk_i),
      .rst_ni      (rst_ni),
      .cvxif_req_i (copro_cvxif_req),
      .cvxif_resp_o(copro_cvxif_resp)
  );

  // ---------------------------------------------------------------------------
  // 3. Vector Register File (VRF): 8 x 512-bit (8 lanes x 64-bit per register)
  // ---------------------------------------------------------------------------
  logic [7:0][7:0][63:0] vrf_q;

  // ---------------------------------------------------------------------------
  // 4. Load IQ, Load CQ, and WarpPool Store Queue (SQ) Types & State
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    CMD_VLD64  = 2'd0,
    CMD_VLSE32 = 2'd1,
    CMD_VLXE32 = 2'd2
  } vlsu_cmd_e;

  typedef struct packed {
    logic                valid;
    vlsu_cmd_e           cmd_type;
    logic [2:0]          vd;
    id_t                 cvxif_id;
    hartid_t             cvxif_hartid;
    logic [PLEN-1:0]     base_addr;
    logic [PLEN-1:0]     stride;
    logic [7:0][31:0]    idx_offs;
    logic [SQ_DEPTH-1:0] older_sq_mask;
    logic [3:0]          expand_cnt;
    logic [7:0]          done_mask;
    logic                res_pending;
  } iq_entry_t;

  typedef enum logic [1:0] {
    CQ_FREE     = 2'd0,
    CQ_OPEN     = 2'd1,
    CQ_INFLIGHT = 2'd2
  } cq_state_e;

  typedef struct packed {
    logic       valid;
    logic [1:0] iq_idx;
    logic [2:0] dst_vd;
    logic [2:0] dst_elem;
    logic       word_half;
  } cq_waiter_t;

  typedef struct packed {
    cq_state_e                    state;
    logic                         is_64b;
    logic [PLEN-4:0]              word_addr;
    logic [3:0]                   wait_cnt;
    logic [3:0]                   waiter_cnt;
    cq_waiter_t [MAX_WAITERS-1:0] waiters;
  } cq_entry_t;

  typedef enum logic {
    ST_VST64  = 1'b0,
    ST_VSSE32 = 1'b1
  } vlsu_st_cmd_e;

  typedef struct packed {
    logic                 valid;
    logic                 committed;
    vlsu_st_cmd_e         cmd_type;
    id_t                  cvxif_id;
    hartid_t              cvxif_hartid;
    logic [7:0][63:0]     sdata;
    logic [7:0][PLEN-4:0] word_addrs;
    logic [7:0]           word_halves;
    logic [IQ_DEPTH-1:0]  older_iq_mask;
    logic [3:0]           issue_cnt;
    logic [3:0]           ack_cnt;
    logic                 res_pending;
  } sq_entry_t;

  typedef struct packed {
    logic            valid;
    logic [1:0]      sq_idx;
    logic [PLEN-4:0] word_addr;
  } st_inflight_t;

  iq_entry_t    iq_q          [IQ_DEPTH];
  cq_entry_t    cq_q          [CQ_DEPTH];
  sq_entry_t    sq_q          [SQ_DEPTH];
  st_inflight_t st_inflight_q [ST_MAX_INFLIGHT];

  logic [1:0]      rr_iq_ptr_q;
  logic [1:0]      sq_alloc_ptr_q;
  logic [1:0]      sq_exec_ptr_q;
  logic [PLEN-5:0] last_even_line_q;

  // VEXT 1-cycle response register
  logic            vext_valid_q;
  logic [XLEN-1:0] vext_data_q;
  logic [4:0]      vext_rd_q;
  id_t             vext_id_q;
  hartid_t         vext_hartid_q;

  // Performance counters
  logic [63:0] vlsu_elem_req_cnt;
  logic [63:0] vlsu_l1d_req_cnt;
  logic [63:0] vlsu_coalesced_cnt;
  logic [63:0] vlsu_store_req_cnt;

  // ---------------------------------------------------------------------------
  // 5. IQ / SQ Allocation, VRF Hazard Detection (WAW / RAW) & Result Selection
  // ---------------------------------------------------------------------------
  logic [7:0] vreg_busy_write;
  logic       iq_has_free;
  logic [1:0] iq_free_idx;
  logic       iq_has_res;
  logic [1:0] iq_res_idx;

  logic       sq_full;
  logic       sq_has_res;
  logic [1:0] sq_res_idx;

  assign sq_full = sq_q[sq_alloc_ptr_q].valid;

  always_comb begin
    vreg_busy_write = 8'h00;
    iq_has_free     = 1'b0;
    iq_free_idx     = 2'd0;
    iq_has_res      = 1'b0;
    iq_res_idx      = 2'd0;

    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (iq_q[i].valid) begin
        vreg_busy_write[iq_q[i].vd] = 1'b1;
        if (iq_q[i].res_pending && !iq_has_res) begin
          iq_has_res = 1'b1;
          iq_res_idx = 2'(i);
        end
      end else if (!iq_has_free) begin
        iq_has_free = 1'b1;
        iq_free_idx = 2'(i);
      end
    end

    sq_has_res = 1'b0;
    sq_res_idx = 2'd0;
    for (int s = 0; s < SQ_DEPTH; s++) begin
      if (sq_q[s].valid && sq_q[s].res_pending && !sq_has_res) begin
        sq_has_res = 1'b1;
        sq_res_idx = 2'(s);
      end
    end
  end

  logic vld64_can_accept;
  logic vlse32_can_accept;
  logic vlxe32_can_accept;
  logic vst64_can_accept;
  logic vsse32_can_accept;
  logic vext_can_accept;

  assign vld64_can_accept  = iq_has_free && !vreg_busy_write[instr_vreg]
                          && cvxif_req_i.register.rs_valid[0];
  assign vlse32_can_accept = iq_has_free && !vreg_busy_write[instr_vreg]
                          && cvxif_req_i.register.rs_valid[0]
                          && cvxif_req_i.register.rs_valid[1];
  assign vlxe32_can_accept = iq_has_free && !vreg_busy_write[instr_vreg]
                          && !vreg_busy_write[instr_funct3]
                          && cvxif_req_i.register.rs_valid[0];
  // VRF RAW stall: wait for any active load writing vs3 before accepting store
  assign vst64_can_accept  = !sq_full && !vreg_busy_write[instr_vreg]
                          && cvxif_req_i.register.rs_valid[0];
  assign vsse32_can_accept = !sq_full && !vreg_busy_write[instr_vreg]
                          && cvxif_req_i.register.rs_valid[0]
                          && cvxif_req_i.register.rs_valid[1];
  assign vext_can_accept   = !vext_valid_q && !vreg_busy_write[instr_vreg];

  // Result channel arbitration: copro_alu (non-stalling) > VEXT > IQ load > SQ store
  logic use_copro_res;
  logic use_vext_res;
  logic use_iq_res;
  logic use_sq_res;

  assign use_copro_res = copro_cvxif_resp.result_valid;
  assign use_vext_res  = !use_copro_res && vext_valid_q;
  assign use_iq_res    = !use_copro_res && !vext_valid_q && iq_has_res;
  assign use_sq_res    = !use_copro_res && !vext_valid_q && !iq_has_res && sq_has_res;

  always_comb begin
    cvxif_resp_o.compressed_ready = copro_cvxif_resp.compressed_ready;
    cvxif_resp_o.compressed_resp  = copro_cvxif_resp.compressed_resp;

    // Issue & Register channel
    if (cvxif_req_i.issue_valid && is_vld64) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = '0;
      cvxif_resp_o.issue_resp.register_read = readregflags_t'(2'b01);
      cvxif_resp_o.issue_ready              = vld64_can_accept;
      cvxif_resp_o.register_ready           = cvxif_resp_o.issue_ready;
    end else if (cvxif_req_i.issue_valid && is_vlse32) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = '0;
      cvxif_resp_o.issue_resp.register_read = readregflags_t'(2'b11);
      cvxif_resp_o.issue_ready              = vlse32_can_accept;
      cvxif_resp_o.register_ready           = cvxif_resp_o.issue_ready;
    end else if (cvxif_req_i.issue_valid && is_vlxe32) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = '0;
      cvxif_resp_o.issue_resp.register_read = readregflags_t'(2'b01);
      cvxif_resp_o.issue_ready              = vlxe32_can_accept;
      cvxif_resp_o.register_ready           = cvxif_resp_o.issue_ready;
    end else if (cvxif_req_i.issue_valid && is_vst64) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = '0;
      cvxif_resp_o.issue_resp.register_read = readregflags_t'(2'b01);
      cvxif_resp_o.issue_ready              = vst64_can_accept;
      cvxif_resp_o.register_ready           = cvxif_resp_o.issue_ready;
    end else if (cvxif_req_i.issue_valid && is_vsse32) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = '0;
      cvxif_resp_o.issue_resp.register_read = readregflags_t'(2'b11);
      cvxif_resp_o.issue_ready              = vsse32_can_accept;
      cvxif_resp_o.register_ready           = cvxif_resp_o.issue_ready;
    end else if (cvxif_req_i.issue_valid && is_vext) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = writeregflags_t'(1);
      cvxif_resp_o.issue_resp.register_read = '0;
      cvxif_resp_o.issue_ready              = vext_can_accept;
      cvxif_resp_o.register_ready           = cvxif_resp_o.issue_ready;
    end else begin
      cvxif_resp_o.issue_resp     = copro_cvxif_resp.issue_resp;
      cvxif_resp_o.issue_ready    = copro_cvxif_resp.issue_ready;
      cvxif_resp_o.register_ready = copro_cvxif_resp.register_ready;
    end

    // Result channel
    if (use_copro_res) begin
      cvxif_resp_o.result_valid = 1'b1;
      cvxif_resp_o.result       = copro_cvxif_resp.result;
    end else if (use_vext_res) begin
      cvxif_resp_o.result_valid  = 1'b1;
      cvxif_resp_o.result.hartid = vext_hartid_q;
      cvxif_resp_o.result.id     = vext_id_q;
      cvxif_resp_o.result.data   = vext_data_q;
      cvxif_resp_o.result.rd     = vext_rd_q;
      cvxif_resp_o.result.we     = writeregflags_t'(1);
    end else if (use_iq_res) begin
      cvxif_resp_o.result_valid  = 1'b1;
      cvxif_resp_o.result.hartid = iq_q[iq_res_idx].cvxif_hartid;
      cvxif_resp_o.result.id     = iq_q[iq_res_idx].cvxif_id;
      cvxif_resp_o.result.data   = '0;
      cvxif_resp_o.result.rd     = 5'd0;
      cvxif_resp_o.result.we     = '0;
    end else if (use_sq_res) begin
      cvxif_resp_o.result_valid  = 1'b1;
      cvxif_resp_o.result.hartid = sq_q[sq_res_idx].cvxif_hartid;
      cvxif_resp_o.result.id     = sq_q[sq_res_idx].cvxif_id;
      cvxif_resp_o.result.data   = '0;
      cvxif_resp_o.result.rd     = 5'd0;
      cvxif_resp_o.result.we     = '0;
    end else begin
      cvxif_resp_o.result_valid = 1'b0;
      cvxif_resp_o.result       = '0;
    end
  end

  logic load_issue_hs;
  logic store_issue_hs;
  logic vext_issue_hs;

  assign load_issue_hs  = cvxif_req_i.issue_valid && is_vlsu_load  && cvxif_resp_o.issue_ready;
  assign store_issue_hs = cvxif_req_i.issue_valid && is_vlsu_store && cvxif_resp_o.issue_ready;
  assign vext_issue_hs  = cvxif_req_i.issue_valid && is_vext       && cvxif_resp_o.issue_ready;

  // ---------------------------------------------------------------------------
  // 5b. CV-X-IF Commit Gate & Precomputed Store Beat Word Addresses
  // ---------------------------------------------------------------------------
  logic                st_same_cyc_commit;
  logic                st_same_cyc_kill;
  logic [SQ_DEPTH-1:0] sq_commit_hit;
  logic [SQ_DEPTH-1:0] sq_kill_hit;

  assign st_same_cyc_commit = cvxif_req_i.commit_valid
                           && (cvxif_req_i.commit.id     == cvxif_req_i.issue_req.id)
                           && (cvxif_req_i.commit.hartid == cvxif_req_i.issue_req.hartid)
                           && !cvxif_req_i.commit.commit_kill;
  assign st_same_cyc_kill   = cvxif_req_i.commit_valid
                           && (cvxif_req_i.commit.id     == cvxif_req_i.issue_req.id)
                           && (cvxif_req_i.commit.hartid == cvxif_req_i.issue_req.hartid)
                           &&  cvxif_req_i.commit.commit_kill;

  always_comb begin
    for (int s = 0; s < SQ_DEPTH; s++) begin
      sq_commit_hit[s] = sq_q[s].valid && !sq_q[s].committed && cvxif_req_i.commit_valid
                      && (cvxif_req_i.commit.id     == sq_q[s].cvxif_id)
                      && (cvxif_req_i.commit.hartid == sq_q[s].cvxif_hartid)
                      && !cvxif_req_i.commit.commit_kill;
      sq_kill_hit[s]   = sq_q[s].valid && !sq_q[s].committed && cvxif_req_i.commit_valid
                      && (cvxif_req_i.commit.id     == sq_q[s].cvxif_id)
                      && (cvxif_req_i.commit.hartid == sq_q[s].cvxif_hartid)
                      &&  cvxif_req_i.commit.commit_kill;
    end
  end

  logic [7:0][PLEN-4:0] st_accept_word_addrs;
  logic [7:0]           st_accept_word_halves;

  always_comb begin
    automatic logic [PLEN-1:0] base_a   = cvxif_req_i.register.rs[0][PLEN-1:0];
    automatic logic [PLEN-1:0] stride_a = cvxif_req_i.register.rs[1][PLEN-1:0];
    for (int k = 0; k < 8; k++) begin
      automatic logic [2:0]      lane_k = 3'(k);
      automatic logic [PLEN-1:0] off_k;
      automatic logic [PLEN-1:0] addr_k;
      if (is_vst64) begin
        off_k = {{(PLEN-6){1'b0}}, lane_k, 3'b000};
      end else begin
        off_k = (lane_k[0] ? stride_a : '0)
              + (lane_k[1] ? {stride_a[PLEN-2:0], 1'b0} : '0)
              + (lane_k[2] ? {stride_a[PLEN-3:0], 2'b0} : '0);
      end
      addr_k                   = base_a + off_k;
      st_accept_word_addrs[k]  = addr_k[PLEN-1:3];
      st_accept_word_halves[k] = addr_k[2];
    end
  end

  // ---------------------------------------------------------------------------
  // 6. Per-IQ Address Calculation, Memory RAW Check & Element Expansion (IQ->CQ)
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0][2:0]      iq_next_lane;
  logic [IQ_DEPTH-1:0][PLEN-4:0] iq_next_word_addr;
  logic [IQ_DEPTH-1:0]           iq_next_word_half;
  logic [IQ_DEPTH-1:0]           iq_next_raw_blocked;

  always_comb begin
    for (int i = 0; i < IQ_DEPTH; i++) begin
      automatic iq_entry_t       e = iq_q[i];
      automatic logic [2:0]      ln;
      automatic logic [PLEN-1:0] soff;
      automatic logic [PLEN-1:0] paddr_i;
      automatic logic            raw_blk;

      // Cache-line-first lane order (0,2,4,6,1,3,5,7) for VLD64 and 8B-aligned strided VLSE32
      if (e.cmd_type == CMD_VLD64) begin
        ln = {e.expand_cnt[1:0], e.expand_cnt[2]};
      end else if ((e.cmd_type == CMD_VLSE32) && (e.stride[2:0] == 3'b000)) begin
        ln = {e.expand_cnt[1:0], e.expand_cnt[2]};
      end else begin
        ln = e.expand_cnt[2:0];
      end

      soff = (ln[0] ? e.stride : '0)
           + (ln[1] ? {e.stride[PLEN-2:0], 1'b0} : '0)
           + (ln[2] ? {e.stride[PLEN-3:0], 2'b0} : '0);

      unique case (e.cmd_type)
        CMD_VLD64:  paddr_i = e.base_addr + {{(PLEN-6){1'b0}}, ln, 3'b000};
        CMD_VLSE32: paddr_i = e.base_addr + soff;
        CMD_VLXE32: paddr_i = e.base_addr + {{(PLEN-32){1'b0}}, e.idx_offs[ln]};
        default:    paddr_i = e.base_addr;
      endcase

      iq_next_lane[i]      = ln;
      iq_next_word_addr[i] = paddr_i[PLEN-1:3];
      iq_next_word_half[i] = paddr_i[2];

      // Memory RAW check: block younger load element if any older uncompleted store overlaps its 8B word
      raw_blk = 1'b0;
      for (int s = 0; s < SQ_DEPTH; s++) begin
        if (e.older_sq_mask[s] && sq_q[s].valid && !sq_q[s].res_pending) begin
          for (int k = 0; k < 8; k++) begin
            if (sq_q[s].word_addrs[k] == paddr_i[PLEN-1:3]) begin
              raw_blk = 1'b1;
            end
          end
        end
      end
      iq_next_raw_blocked[i] = raw_blk;
    end
  end

  logic            exp_valid;
  logic [1:0]      exp_iq_idx;
  logic            exp_is_vld64;
  logic [2:0]      exp_lane;
  logic [PLEN-4:0] exp_word_addr;
  logic            exp_word_half;
  logic            exp_is_64b;

  always_comb begin
    automatic logic [1:0] idx_k = 2'd0;
    exp_valid    = 1'b0;
    exp_iq_idx   = 2'd0;
    exp_is_vld64 = 1'b0;

    // Priority to any unfinished, non-RAW-blocked VLD64 so its 4 cache-line heads stay contiguous
    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (!exp_valid && iq_q[i].valid && !iq_q[i].res_pending &&
          (iq_q[i].cmd_type == CMD_VLD64) && (iq_q[i].expand_cnt < 4'd8) &&
          !iq_next_raw_blocked[i]) begin
        exp_valid    = 1'b1;
        exp_iq_idx   = 2'(i);
        exp_is_vld64 = 1'b1;
      end
    end

    // Round-robin across active non-RAW-blocked VLSE32/VLXE32 commands
    if (!exp_valid) begin
      for (int k = 0; k < IQ_DEPTH; k++) begin
        idx_k = rr_iq_ptr_q + 2'(k);
        if (!exp_valid && iq_q[idx_k].valid && !iq_q[idx_k].res_pending &&
            (iq_q[idx_k].expand_cnt < 4'd8) && !iq_next_raw_blocked[idx_k]) begin
          exp_valid  = 1'b1;
          exp_iq_idx = idx_k;
        end
      end
    end

    exp_is_64b    = (iq_q[exp_iq_idx].cmd_type == CMD_VLD64);
    exp_lane      = iq_next_lane[exp_iq_idx];
    exp_word_addr = iq_next_word_addr[exp_iq_idx];
    exp_word_half = iq_next_word_half[exp_iq_idx];
  end

  // ---------------------------------------------------------------------------
  // 7. Response Demux (Load TIDs 0..13 vs Store TIDs 14..15) & CQ CAM Lookup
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

      if (ENABLE_VLSU_COALESCE && exp_valid && !exp_is_64b && !cq_merge_hit &&
          !cq_q[i].is_64b && (cq_q[i].word_addr == exp_word_addr) &&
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
  // 8. WarpPool Store Bypass Path (WAR Hazard Check + Inflight TID Tracking)
  // ---------------------------------------------------------------------------
  logic                     st_head_active;
  logic [2:0]               st_lane;
  logic                     st_is_64b;
  logic [PLEN-4:0]          st_word_addr;
  logic                     st_word_half;
  logic [PLEN-1:0]          st_paddr;
  logic [2:0]               st_size;
  logic [XLEN/8-1:0]        st_be;
  logic [31:0]              st_elem32;
  logic [XLEN-1:0]          st_wdata;
  logic                     st_has_free_tid;
  logic                     st_free_tid_slot;
  logic                     st_waw_inflight;
  logic                     st_war_blocked;
  logic [CQ_DEPTH-1:0]      cq_war_flush;
  logic                     req_store_valid;

  always_comb begin
    automatic sq_entry_t sc = sq_q[sq_exec_ptr_q];
    automatic logic has_older_waiter = 1'b0;
    automatic logic overlaps_any_beat = 1'b0;

    st_head_active = sc.valid && sc.committed && !sc.res_pending && (sc.issue_cnt < 4'd8);
    st_lane        = sc.issue_cnt[2:0];
    st_is_64b      = (sc.cmd_type == ST_VST64);
    st_word_addr   = sc.word_addrs[st_lane];
    st_word_half   = sc.word_halves[st_lane];
    st_paddr       = st_is_64b ? {st_word_addr, 3'b000} : {st_word_addr, st_word_half, 2'b00};
    st_size        = st_is_64b ? 3'd3 : 3'd2;
    st_be          = st_is_64b ? 8'hFF : (st_word_half ? 8'hF0 : 8'h0F);
    st_elem32      = st_lane[0] ? sc.sdata[{1'b0, st_lane[2:1]}][63:32]
                                : sc.sdata[{1'b0, st_lane[2:1]}][31:0];
    st_wdata       = st_is_64b ? sc.sdata[st_lane]
                               : (st_word_half ? {st_elem32, 32'h0} : {32'h0, st_elem32});

    // Free store TID slot (TIDs 14..15) & same-word inflight store WAW check
    st_has_free_tid  = 1'b0;
    st_free_tid_slot = 1'b0;
    st_waw_inflight  = 1'b0;
    for (int t = 0; t < ST_MAX_INFLIGHT; t++) begin
      if (!st_inflight_q[t].valid && !st_has_free_tid) begin
        st_has_free_tid  = 1'b1;
        st_free_tid_slot = 1'(t);
      end
      if (st_inflight_q[t].valid && (st_inflight_q[t].word_addr == st_word_addr)) begin
        st_waw_inflight = 1'b1;
      end
    end

    // Memory WAR check: wait for older unexpanded IQ loads and overlapping CQ entries
    st_war_blocked = 1'b0;
    cq_war_flush   = '0;

    if (st_head_active) begin
      for (int i = 0; i < IQ_DEPTH; i++) begin
        if (sc.older_iq_mask[i] && iq_q[i].valid && !iq_q[i].res_pending &&
            (iq_q[i].expand_cnt < 4'd8)) begin
          st_war_blocked = 1'b1;
        end
      end

      for (int c = 0; c < CQ_DEPTH; c++) begin
        has_older_waiter  = 1'b0;
        overlaps_any_beat = 1'b0;
        if (cq_q[c].state != CQ_FREE) begin
          for (int w = 0; w < MAX_WAITERS; w++) begin
            if (cq_q[c].waiters[w].valid && sc.older_iq_mask[cq_q[c].waiters[w].iq_idx]) begin
              has_older_waiter = 1'b1;
            end
          end
          if (has_older_waiter) begin
            if (cq_q[c].word_addr == st_word_addr) begin
              st_war_blocked = 1'b1;
            end
            for (int k = 0; k < 8; k++) begin
              if (cq_q[c].word_addr == sc.word_addrs[k]) begin
                overlaps_any_beat = 1'b1;
              end
            end
            if (overlaps_any_beat && (cq_q[c].state == CQ_OPEN)) begin
              cq_war_flush[c] = 1'b1;
            end
          end
        end
      end
    end

    req_store_valid = st_head_active && st_has_free_tid && !st_war_blocked && !st_waw_inflight;
  end

  // ---------------------------------------------------------------------------
  // 9. Cache-Line-First Load Selector & HPDcache Port Arbitration (Store > Load)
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
                              || cq_q[i].is_64b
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
            (cq_q[i].word_addr[PLEN-4:1] == (last_even_line_q + (PLEN-4)'(1)))) begin
          req_load_valid = 1'b1;
          req_load_idx   = DcacheIdWidth'(i);
        end
      end
    end

    // Priority 1b: any eligible even 64-bit word (addr[3]==0, word 0 of 16 B cache line)
    if (!req_load_valid) begin
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if (!req_load_valid && cq_issue_eligible[i] && (cq_q[i].word_addr[0] == 1'b0)) begin
          req_load_valid = 1'b1;
          req_load_idx   = DcacheIdWidth'(i);
        end
      end
    end

    // Priority 2: odd 64-bit words (addr[3]==1, word 1 of 16 B cache line)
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
  assign vlsu_dcache_req_size_o       = sel_store_req ? st_size  : 3'd3; // 8B load, 4B/8B store
  assign vlsu_dcache_req_be_o         = sel_store_req ? st_be    : {(XLEN/8){1'b1}};
  assign vlsu_dcache_req_wdata_o      = sel_store_req ? st_wdata : '0;
  assign vlsu_dcache_req_cacheable_o  = 1'b1;
  assign vlsu_dcache_req_bufferable_o = 1'b1;

  assign store_req_fire = sel_store_req && vlsu_dcache_req_ready_i;
  assign load_req_fire  = sel_load_req  && vlsu_dcache_req_ready_i;

  // ---------------------------------------------------------------------------
  // 10. EARTH Load Fan-Out & Store Completion Detection
  // ---------------------------------------------------------------------------
  logic [IQ_DEPTH-1:0][7:0] iq_done_set;
  logic [IQ_DEPTH-1:0]      iq_completing;
  logic [SQ_DEPTH-1:0]      sq_completing;

  always_comb begin
    automatic logic [1:0] rsq = st_inflight_q[st_rsp_slot].sq_idx;
    iq_done_set   = '0;
    iq_completing = '0;
    sq_completing = '0;

    if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
      for (int w = 0; w < MAX_WAITERS; w++) begin
        if (cq_q[load_rsp_idx].waiters[w].valid) begin
          iq_done_set[cq_q[load_rsp_idx].waiters[w].iq_idx][cq_q[load_rsp_idx].waiters[w].dst_elem] = 1'b1;
        end
      end
    end

    for (int i = 0; i < IQ_DEPTH; i++) begin
      if (iq_q[i].valid && !iq_q[i].res_pending &&
          ((iq_q[i].done_mask | iq_done_set[i]) == 8'hFF)) begin
        iq_completing[i] = 1'b1;
      end
    end

    if (st_rsp_fire && st_inflight_q[st_rsp_slot].valid) begin
      if (sq_q[rsq].valid && !sq_q[rsq].res_pending && (sq_q[rsq].ack_cnt == 4'd7)) begin
        sq_completing[rsq] = 1'b1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // 11. Sequential State Updates (IQ, CQ, SQ, VRF Fan-Out, Counters)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vrf_q              <= '0;
      rr_iq_ptr_q        <= 2'd0;
      sq_alloc_ptr_q     <= 2'd0;
      sq_exec_ptr_q      <= 2'd0;
      last_even_line_q   <= '0;
      vext_valid_q       <= 1'b0;
      vext_data_q        <= '0;
      vext_rd_q          <= 5'd0;
      vext_id_q          <= '0;
      vext_hartid_q      <= '0;
      vlsu_elem_req_cnt  <= 64'd0;
      vlsu_l1d_req_cnt   <= 64'd0;
      vlsu_coalesced_cnt <= 64'd0;
      vlsu_store_req_cnt <= 64'd0;
      for (int i = 0; i < IQ_DEPTH; i++) begin
        iq_q[i] <= '0;
      end
      for (int i = 0; i < CQ_DEPTH; i++) begin
        cq_q[i] <= '0;
      end
      for (int s = 0; s < SQ_DEPTH; s++) begin
        sq_q[s] <= '0;
      end
      for (int t = 0; t < ST_MAX_INFLIGHT; t++) begin
        st_inflight_q[t] <= '0;
      end
    end else begin
      // 1) VEXT completion & accept
      if (use_vext_res && cvxif_req_i.result_ready) begin
        vext_valid_q <= 1'b0;
      end
      if (vext_issue_hs) begin
        vext_valid_q  <= 1'b1;
        vext_data_q   <= vrf_q[instr_vreg][instr_funct3];
        vext_rd_q     <= instr_rd;
        vext_id_q     <= cvxif_req_i.issue_req.id;
        vext_hartid_q <= cvxif_req_i.issue_req.hartid;
      end

      // 2) IQ & SQ CV-X-IF completion handshakes
      if (use_iq_res && cvxif_req_i.result_ready) begin
        iq_q[iq_res_idx].valid       <= 1'b0;
        iq_q[iq_res_idx].res_pending <= 1'b0;
      end
      if (use_sq_res && cvxif_req_i.result_ready) begin
        sq_q[sq_res_idx].valid       <= 1'b0;
        sq_q[sq_res_idx].res_pending <= 1'b0;
      end

      // 3) Deferred CV-X-IF commit / kill for waiting SQ entries
      for (int s = 0; s < SQ_DEPTH; s++) begin
        if (sq_commit_hit[s]) begin
          sq_q[s].committed <= 1'b1;
        end else if (sq_kill_hit[s]) begin
          sq_q[s].valid     <= 1'b0;
          sq_q[s].committed <= 1'b0;
        end
      end

      // 4) Clear completed / killed age-dependency bits across IQ and SQ
      for (int s = 0; s < SQ_DEPTH; s++) begin
        if (sq_q[s].valid) begin
          for (int i = 0; i < IQ_DEPTH; i++) begin
            if (!iq_q[i].valid || iq_q[i].res_pending || iq_completing[i]) begin
              sq_q[s].older_iq_mask[i] <= 1'b0;
            end
          end
        end
      end
      for (int i = 0; i < IQ_DEPTH; i++) begin
        if (iq_q[i].valid) begin
          for (int s = 0; s < SQ_DEPTH; s++) begin
            if (!sq_q[s].valid || sq_q[s].res_pending || sq_completing[s] || sq_kill_hit[s]) begin
              iq_q[i].older_sq_mask[s] <= 1'b0;
            end
          end
        end
      end

      // 5) IQ new load allocation (snapshot older active SQ entries for RAW protection)
      if (load_issue_hs) begin
        iq_q[iq_free_idx].valid        <= 1'b1;
        iq_q[iq_free_idx].cmd_type     <= is_vld64  ? CMD_VLD64  :
                                          is_vlse32 ? CMD_VLSE32 : CMD_VLXE32;
        iq_q[iq_free_idx].vd           <= instr_vreg;
        iq_q[iq_free_idx].cvxif_id     <= cvxif_req_i.issue_req.id;
        iq_q[iq_free_idx].cvxif_hartid <= cvxif_req_i.issue_req.hartid;
        iq_q[iq_free_idx].base_addr    <= cvxif_req_i.register.rs[0][PLEN-1:0];
        iq_q[iq_free_idx].stride       <= is_vlse32 ? cvxif_req_i.register.rs[1][PLEN-1:0] : '0;
        iq_q[iq_free_idx].expand_cnt   <= 4'd0;
        iq_q[iq_free_idx].done_mask    <= 8'h00;
        iq_q[iq_free_idx].res_pending  <= 1'b0;

        for (int s = 0; s < SQ_DEPTH; s++) begin
          iq_q[iq_free_idx].older_sq_mask[s] <= sq_q[s].valid && !sq_q[s].res_pending &&
                                                !sq_completing[s] && !sq_kill_hit[s];
        end

        if (is_vlxe32) begin
          // Snapshot 8 x 32-bit byte offsets from vrf[vs2][3:0] (handles vs2 == vd safely)
          for (int k = 0; k < 4; k++) begin
            iq_q[iq_free_idx].idx_offs[2*k]     <= vrf_q[instr_funct3][k][31:0];
            iq_q[iq_free_idx].idx_offs[2*k + 1] <= vrf_q[instr_funct3][k][63:32];
          end
        end else begin
          iq_q[iq_free_idx].idx_offs <= '0;
        end

        // Zero upper 256 bits of destination VRF register for 32-bit packed loads
        if (is_vlse32 || is_vlxe32) begin
          vrf_q[instr_vreg][7:4] <= '0;
        end
      end

      // 6) SQ new store allocation (with commit gate & VRF snapshot; discard if same-cycle kill)
      if (store_issue_hs && !st_same_cyc_kill) begin
        sq_q[sq_alloc_ptr_q].valid        <= 1'b1;
        sq_q[sq_alloc_ptr_q].committed    <= st_same_cyc_commit;
        sq_q[sq_alloc_ptr_q].cmd_type     <= is_vst64 ? ST_VST64 : ST_VSSE32;
        sq_q[sq_alloc_ptr_q].cvxif_id     <= cvxif_req_i.issue_req.id;
        sq_q[sq_alloc_ptr_q].cvxif_hartid <= cvxif_req_i.issue_req.hartid;
        sq_q[sq_alloc_ptr_q].sdata        <= vrf_q[instr_vreg];
        sq_q[sq_alloc_ptr_q].word_addrs   <= st_accept_word_addrs;
        sq_q[sq_alloc_ptr_q].word_halves  <= st_accept_word_halves;
        sq_q[sq_alloc_ptr_q].issue_cnt    <= 4'd0;
        sq_q[sq_alloc_ptr_q].ack_cnt      <= 4'd0;
        sq_q[sq_alloc_ptr_q].res_pending  <= 1'b0;
        for (int i = 0; i < IQ_DEPTH; i++) begin
          sq_q[sq_alloc_ptr_q].older_iq_mask[i] <= iq_q[i].valid && !iq_q[i].res_pending &&
                                                   !iq_completing[i];
        end
        sq_alloc_ptr_q <= sq_alloc_ptr_q + 2'd1;
      end

      // 7) Age CQ_OPEN wait counters
      for (int i = 0; i < CQ_DEPTH; i++) begin
        if ((cq_q[i].state == CQ_OPEN) && (cq_q[i].wait_cnt < 4'd15)) begin
          cq_q[i].wait_cnt <= cq_q[i].wait_cnt + 4'd1;
        end
      end

      // 8) Element expansion into CQ (merge or allocate)
      if (exp_do_merge) begin
        automatic logic [2:0] wslot = cq_q[cq_merge_idx].waiter_cnt[2:0];
        cq_q[cq_merge_idx].waiters[wslot].valid     <= 1'b1;
        cq_q[cq_merge_idx].waiters[wslot].iq_idx    <= exp_iq_idx;
        cq_q[cq_merge_idx].waiters[wslot].dst_vd    <= iq_q[exp_iq_idx].vd;
        cq_q[cq_merge_idx].waiters[wslot].dst_elem  <= exp_lane;
        cq_q[cq_merge_idx].waiters[wslot].word_half <= exp_word_half;
        cq_q[cq_merge_idx].waiter_cnt               <= cq_q[cq_merge_idx].waiter_cnt + 4'd1;
        if (cq_q[cq_merge_idx].state == CQ_OPEN) begin
          cq_q[cq_merge_idx].wait_cnt <= 4'd0;
        end

        iq_q[exp_iq_idx].expand_cnt <= iq_q[exp_iq_idx].expand_cnt + 4'd1;
        if (!exp_is_vld64) begin
          rr_iq_ptr_q <= exp_iq_idx + 2'd1;
        end
        vlsu_elem_req_cnt  <= vlsu_elem_req_cnt  + 64'd1;
        vlsu_coalesced_cnt <= vlsu_coalesced_cnt + 64'd1;
      end else if (exp_do_alloc) begin
        cq_q[cq_free_idx].state                <= CQ_OPEN;
        cq_q[cq_free_idx].is_64b               <= exp_is_64b;
        cq_q[cq_free_idx].word_addr            <= exp_word_addr;
        cq_q[cq_free_idx].wait_cnt             <= 4'd0;
        cq_q[cq_free_idx].waiter_cnt           <= 4'd1;
        for (int w = 0; w < MAX_WAITERS; w++) begin
          cq_q[cq_free_idx].waiters[w] <= '0;
        end
        cq_q[cq_free_idx].waiters[0].valid     <= 1'b1;
        cq_q[cq_free_idx].waiters[0].iq_idx    <= exp_iq_idx;
        cq_q[cq_free_idx].waiters[0].dst_vd    <= iq_q[exp_iq_idx].vd;
        cq_q[cq_free_idx].waiters[0].dst_elem  <= exp_lane;
        cq_q[cq_free_idx].waiters[0].word_half <= exp_word_half;

        iq_q[exp_iq_idx].expand_cnt <= iq_q[exp_iq_idx].expand_cnt + 4'd1;
        if (!exp_is_vld64) begin
          rr_iq_ptr_q <= exp_iq_idx + 2'd1;
        end
        vlsu_elem_req_cnt <= vlsu_elem_req_cnt + 64'd1;
      end

      // 9) HPDcache request issue handshakes (Store bypass or Load CQ)
      if (store_req_fire) begin
        st_inflight_q[st_free_tid_slot].valid     <= 1'b1;
        st_inflight_q[st_free_tid_slot].sq_idx    <= sq_exec_ptr_q;
        st_inflight_q[st_free_tid_slot].word_addr <= st_word_addr;
        sq_q[sq_exec_ptr_q].issue_cnt             <= sq_q[sq_exec_ptr_q].issue_cnt + 4'd1;
        vlsu_store_req_cnt                        <= vlsu_store_req_cnt + 64'd1;
      end else if (load_req_fire) begin
        cq_q[req_load_idx].state <= CQ_INFLIGHT;
        if (cq_q[req_load_idx].word_addr[0] == 1'b0) begin
          last_even_line_q <= cq_q[req_load_idx].word_addr[PLEN-4:1];
        end
        vlsu_l1d_req_cnt <= vlsu_l1d_req_cnt + 64'd1;
      end

      // 10) HPDcache load response -> EARTH align/shift fan-out to all waiters
      if (load_rsp_fire && (cq_q[load_rsp_idx].state == CQ_INFLIGHT)) begin
        if (cq_q[load_rsp_idx].is_64b) begin
          vrf_q[cq_q[load_rsp_idx].waiters[0].dst_vd][cq_q[load_rsp_idx].waiters[0].dst_elem] <=
              vlsu_dcache_rsp_rdata_i;
        end else begin
          for (int w = 0; w < MAX_WAITERS; w++) begin
            if (cq_q[load_rsp_idx].waiters[w].valid) begin
              automatic cq_waiter_t wt = cq_q[load_rsp_idx].waiters[w];
              automatic logic [31:0] rdata32 =
                  wt.word_half ? vlsu_dcache_rsp_rdata_i[63:32] : vlsu_dcache_rsp_rdata_i[31:0];
              if (wt.dst_elem[0] == 1'b0) begin
                vrf_q[wt.dst_vd][{1'b0, wt.dst_elem[2:1]}][31:0]  <= rdata32;
              end else begin
                vrf_q[wt.dst_vd][{1'b0, wt.dst_elem[2:1]}][63:32] <= rdata32;
              end
            end
          end
        end

        cq_q[load_rsp_idx].state      <= CQ_FREE;
        cq_q[load_rsp_idx].waiter_cnt <= 4'd0;
        for (int w = 0; w < MAX_WAITERS; w++) begin
          cq_q[load_rsp_idx].waiters[w].valid <= 1'b0;
        end
      end

      // 11) HPDcache store response -> track beat acks & advance SQ execution pointer
      if (st_rsp_fire && st_inflight_q[st_rsp_slot].valid) begin
        automatic logic [1:0] rsq = st_inflight_q[st_rsp_slot].sq_idx;
        st_inflight_q[st_rsp_slot].valid <= 1'b0;
        sq_q[rsq].ack_cnt                <= sq_q[rsq].ack_cnt + 4'd1;
        if (sq_q[rsq].ack_cnt == 4'd7) begin
          sq_q[rsq].res_pending <= 1'b1;
        end
      end

      if (sq_completing[sq_exec_ptr_q] || sq_kill_hit[sq_exec_ptr_q] ||
          (!sq_q[sq_exec_ptr_q].valid && (sq_exec_ptr_q != sq_alloc_ptr_q))) begin
        sq_exec_ptr_q <= sq_exec_ptr_q + 2'd1;
      end

      // 12) Update IQ done masks & trigger CV-X-IF completion when all 8 load elements arrive
      for (int i = 0; i < IQ_DEPTH; i++) begin
        if (iq_q[i].valid && !iq_q[i].res_pending && (iq_done_set[i] != 8'h00)) begin
          automatic logic [7:0] next_mask = iq_q[i].done_mask | iq_done_set[i];
          iq_q[i].done_mask <= next_mask;
          if (next_mask == 8'hFF) begin
            iq_q[i].res_pending <= 1'b1;
          end
        end
      end
    end
  end

  // pragma translate_off
  final begin
    $display("[vlsu_top] ENABLE_VLSU_COALESCE=%0d VLSU_COALESCE_WAIT=%0d vlsu_elem_req_cnt=%0d vlsu_l1d_req_cnt=%0d vlsu_coalesced_cnt=%0d vlsu_store_req_cnt=%0d",
             ENABLE_VLSU_COALESCE, VLSU_COALESCE_WAIT, vlsu_elem_req_cnt, vlsu_l1d_req_cnt, vlsu_coalesced_cnt, vlsu_store_req_cnt);
  end
  // pragma translate_on

endmodule
