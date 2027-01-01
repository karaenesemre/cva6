// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Centralized RVV 1.0 VPU Sequencer & Scoreboard (Host-Agnostic)
//              - Vendor-neutral host control front-end & instruction decoder:
//                * RVV 1.0 OP-V config (vsetvli / vsetivli / vsetvl)
//                * RVV 1.0 scalar-vector moves (vmv.x.s / vmv.s.x)
//                * RVV 1.0 LOAD-FP / STORE-FP: unit-stride (vle/vse/vle*ff),
//                  strided (vlse/vsse), mask (vlm/vsm), whole-register (vl*r/vs*r)
//                * Legacy custom-0 (0x0b): VLD64, VEXT, VLSE32, VLXE32, VST64, VSSE32
//              - Internal RVV 1.0 CSR state (VLEN=512, ELEN=64, VLENB=64):
//                vtype (reset vill=1), vl (reset 0), vstart (reset 0).
//              - Centralized 32-register VRF Scoreboard (RAW/WAW/WAR + v0 mask RAW)
//                covering full EMUL/NFIELDS register groups.
//              - Forwards host commit/kill tagged by cmd_id to vlsu_core and
//                provides clean valu_dispatch hook for OP-V VALU.

module vpu_sequencer
  import vpu_pkg::*;
  import vlsu_if_pkg::*;
#(
    parameter int unsigned XLEN   = VLSU_HOST_XLEN,
    parameter int unsigned ADDR_W = VLSU_ADDR_W
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,

    // Host-agnostic control interface (Issue / Commit / Result)
    input  logic                     host_issue_valid_i,
    output logic                     host_issue_ready_o,
    input  vlsu_host_issue_req_t     host_issue_req_i,
    output vlsu_host_issue_resp_t    host_issue_resp_o,

    input  logic                     host_commit_valid_i,
    input  vlsu_host_commit_t        host_commit_i,

    output logic                     host_result_valid_o,
    input  logic                     host_result_ready_i,
    output vlsu_host_result_t        host_result_o,

    // Shared VRF ports (for vmv.x.s, vmv.s.x, legacy VEXT & legacy upper-256b zero)
    output logic                     vrf_seq_wr_valid_o, // always taken
    output logic                     vrf_seq_wr_hi_o,    // words 4..7 instead of word 0 with byte enables
    output logic [4:0]               vrf_seq_wr_vreg_o,
    output logic [7:0]               vrf_seq_wr_be_o,
    output logic [63:0]              vrf_seq_wr_data_o,
    output logic                     vrf_seq_rd_valid_o, // always taken, data in the same cycle; one cycle after issue
    output vrf_word_t                vrf_seq_rd_o,
    input  logic [63:0]              vrf_seq_rd_data_i,

    // Decoded micro-op dispatch to vlsu_core
    output logic                     vlsu_disp_valid_o,
    input  logic                     vlsu_disp_ready_i,
    output vlsu_uop_t                vlsu_disp_uop_o,
    output logic                     vlsu_disp_commit_o,
    output logic                     vlsu_disp_kill_o,

    // Deferred host commit/kill channel to vlsu_core
    output logic                     vlsu_commit_valid_o,
    output logic [VLSU_CMD_ID_W-1:0] vlsu_commit_cmd_id_o,
    output logic                     vlsu_commit_kill_o,

    // Completion notifications from vlsu_core (independent load & store pulses)
    input  logic                     vlsu_ld_done_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0] vlsu_ld_done_cmd_id_i,
    input  logic                     vlsu_ff_vl_valid_i,
    input  logic [VL_W-1:0]          vlsu_ff_vl_i,
    input  logic                     vlsu_ff_exc_i,
    input  logic                     vlsu_st_done_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0] vlsu_st_done_cmd_id_i,

    // VALU dispatch, commit/kill, and completion interface
    output logic                     valu_disp_valid_o,
    input  logic                     valu_disp_ready_i,
    output valu_uop_t                valu_disp_uop_o,
    output logic                     valu_disp_commit_o,
    output logic                     valu_disp_kill_o,
    output logic                     valu_commit_valid_o,
    output logic [VLSU_CMD_ID_W-1:0] valu_commit_cmd_id_o,
    output logic                     valu_commit_kill_o,
    input  logic                     valu_done_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0] valu_done_cmd_id_i,

    // Performance telemetry
    output logic                     perf_issue_stall_o
);

  localparam logic [6:0]  OPCODE_CUSTOM0  = 7'b0001011; // 0x0b (legacy Phase 2A-2C)
  localparam logic [6:0]  OPCODE_LOAD_FP  = 7'b0000111; // 0x07 (RVV 1.0 loads)
  localparam logic [6:0]  OPCODE_STORE_FP = 7'b0100111; // 0x27 (RVV 1.0 stores)
  localparam logic [6:0]  OPCODE_OP_V     = 7'b1010111; // 0x57 (RVV 1.0 config / vmv)
  localparam logic [6:0]  OPCODE_SYSTEM   = 7'b1110011; // 0x73 (Zicsr vstart, vl, vtype, vlenb)
  localparam logic [11:0] CSR_VSTART      = 12'h008;
  localparam logic [11:0] CSR_VL          = 12'hC20;
  localparam logic [11:0] CSR_VTYPE       = 12'hC21;
  localparam logic [11:0] CSR_VLENB       = 12'hC22;

  localparam int unsigned SB_DEPTH        = 8;          // 4 IQ loads + 4 SQ stores

  // ---------------------------------------------------------------------------
  // 1. Internal RVV 1.0 CSR State
  // ---------------------------------------------------------------------------
  vtype_t          vtype_q;
  logic [VL_W-1:0] vl_q;
  logic [VL_W-1:0] vstart_q;
  logic [63:0]     ff_exc_cnt_q;

  // ---------------------------------------------------------------------------
  // 2. Centralized 32-Register VRF Scoreboard (cmd_id 0..7)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic                 valid;
    logic                 committed;
    logic                 clr_vstart;
    logic                 is_store;
    logic                 is_ff;
    logic                 zero_hi;     // legacy VLSE32/VLXE32: clear vd[511:256] on commit
    logic [4:0]           zero_vreg;
    logic                 res_pending;
    logic                 exc;
    logic [5:0]           exccode;
    logic [NUM_VREGS-1:0] wr_mask;
    logic [NUM_VREGS-1:0] rd_mask;
    logic [VLSU_HOST_ID_W-1:0]   host_id;
    logic [VLSU_HOST_HART_W-1:0] host_hartid;
  } sb_entry_t;

  sb_entry_t sb_q [SB_DEPTH];

  logic [NUM_VREGS-1:0] vreg_busy_write;
  logic [NUM_VREGS-1:0] vreg_busy_read;
  logic                 sb_has_free;
  logic [2:0]           sb_free_idx;
  logic                 sb_has_res;
  logic [2:0]           sb_res_idx;
  logic                 sb_has_ff_inflight;
  logic                 sb_has_uncomm;
  logic                 sb_has_uncomm_vstart;

  always_comb begin
    vreg_busy_write      = '0;
    vreg_busy_read       = '0;
    sb_has_free          = 1'b0;
    sb_free_idx          = 3'd0;
    sb_has_res           = 1'b0;
    sb_res_idx           = 3'd0;
    sb_has_ff_inflight   = 1'b0;
    sb_has_uncomm        = 1'b0;
    sb_has_uncomm_vstart = 1'b0;

    for (int i = 0; i < SB_DEPTH; i++) begin
      if (sb_q[i].valid) begin
        vreg_busy_write = vreg_busy_write | sb_q[i].wr_mask;
        vreg_busy_read  = vreg_busy_read  | sb_q[i].rd_mask;
        if (!sb_q[i].committed) begin
          sb_has_uncomm = 1'b1;
          if (sb_q[i].clr_vstart && (vstart_q != 10'd0)) begin
            sb_has_uncomm_vstart = 1'b1;
          end
        end
        if (sb_q[i].is_ff && !sb_q[i].res_pending) begin
          sb_has_ff_inflight = 1'b1;
        end
        if (sb_q[i].res_pending && !sb_has_res) begin
          sb_has_res = 1'b1;
          sb_res_idx = 3'(i);
        end
      end else if (!sb_has_free) begin
        sb_has_free = 1'b1;
        sb_free_idx = 3'(i);
      end
    end
  end

  // Local 1-cycle response register (for committed vset*, vmv.x.s, vmv.s.x, vstart CSR, VEXT, vl==0 no-ops)
  logic                        seq_res_valid_q;
  logic [XLEN-1:0]             seq_res_data_q;
  logic [4:0]                  seq_res_rd_q;
  logic                        seq_res_we_q;
  logic [VLSU_HOST_ID_W-1:0]   seq_res_id_q;
  logic [VLSU_HOST_HART_W-1:0] seq_res_hartid_q;

  // Deferred-commit buffer for speculative local sequencer ops (0-cycle bypass on same-cycle commit)
  logic                        loc_pend_valid_q;
  logic [VLSU_HOST_ID_W-1:0]   loc_pend_id_q;
  logic [VLSU_HOST_HART_W-1:0] loc_pend_hartid_q;
  logic [4:0]                  loc_pend_rd_q;
  logic                        loc_pend_we_q;
  logic [XLEN-1:0]             loc_pend_data_q;
  logic                        loc_pend_is_vset_q;
  vtype_t                      loc_pend_vtype_q;
  logic [VL_W-1:0]             loc_pend_vl_q;
  logic                        loc_pend_is_vstart_wr_q;
  logic [VL_W-1:0]             loc_pend_vstart_q;
  logic                        loc_pend_clr_vstart_q;
  logic                        loc_pend_is_vmv_sx_q;
  logic [4:0]                  loc_pend_vrf_vreg_q;
  logic [7:0]                  loc_pend_vrf_be_q;
  logic [XLEN-1:0]             loc_pend_vrf_data_q;

  // ---------------------------------------------------------------------------
  // 3. Helper Functions (VLMAX, EMUL, VRF Register Group Bitmask)
  // ---------------------------------------------------------------------------
  function automatic logic [VL_W-1:0] calc_vlmax(
      input logic [2:0] vsew,
      input logic [2:0] vlmul
  );
    logic [VL_W-1:0] base_vlen_sew;
    unique case (vsew[1:0])
      2'b00:   base_vlen_sew = 10'd64; // VLEN/8
      2'b01:   base_vlen_sew = 10'd32; // VLEN/16
      2'b10:   base_vlen_sew = 10'd16; // VLEN/32
      2'b11:   base_vlen_sew = 10'd8;  // VLEN/64
      default: base_vlen_sew = 10'd0;
    endcase
    unique case (vlmul)
      3'b000:  return base_vlen_sew;         // m1
      3'b001:  return base_vlen_sew << 1;    // m2
      3'b010:  return base_vlen_sew << 2;    // m4
      3'b011:  return base_vlen_sew << 3;    // m8
      3'b111:  return base_vlen_sew >> 1;    // mf2
      3'b110:  return base_vlen_sew >> 2;    // mf4
      3'b101:  return base_vlen_sew >> 3;    // mf8
      default: return 10'd0;
    endcase
  endfunction

  function automatic logic is_vtype_legal(input logic [63:0] raw);
    logic [2:0] sew;
    logic [2:0] lmul;
    sew  = raw[5:3];
    lmul = raw[2:0];
    if (|raw[63:8]) return 1'b0;          // reserved upper bits must be 0
    if (sew[2])     return 1'b0;          // SEW > 64 unsupported (ELEN=64)
    if (lmul == 3'b100) return 1'b0;      // reserved LMUL encoding
    // Minimum fractional LMUL >= SEW / ELEN (ELEN=64)
    if ((sew[1:0] == 2'b01) && (lmul == 3'b101)) return 1'b0;                 // e16, mf8 illegal
    if ((sew[1:0] == 2'b10) && ((lmul == 3'b101) || (lmul == 3'b110))) return 1'b0; // e32, mf8/mf4 illegal
    if ((sew[1:0] == 2'b11) && lmul[2]) return 1'b0;                          // e64, any mf* illegal
    return 1'b1;
  endfunction

  function automatic logic signed [3:0] lmul_to_log2(input logic [2:0] vlmul);
    unique case (vlmul)
      3'b000:  return 4'sd0;
      3'b001:  return 4'sd1;
      3'b010:  return 4'sd2;
      3'b011:  return 4'sd3;
      3'b111:  return -4'sd1;
      3'b110:  return -4'sd2;
      3'b101:  return -4'sd3;
      default: return -4'sd8;
    endcase
  endfunction

  function automatic logic [NUM_VREGS-1:0] make_vreg_mask(
      input logic [4:0] base_reg,
      input logic [3:0] nregs
  );
    logic [NUM_VREGS-1:0] base_mask;
    unique case (nregs)
      4'd1:    base_mask = 32'h0000_0001;
      4'd2:    base_mask = 32'h0000_0003;
      4'd3:    base_mask = 32'h0000_0007;
      4'd4:    base_mask = 32'h0000_000F;
      4'd5:    base_mask = 32'h0000_001F;
      4'd6:    base_mask = 32'h0000_003F;
      4'd7:    base_mask = 32'h0000_007F;
      4'd8:    base_mask = 32'h0000_00FF;
      default: base_mask = 32'h0000_0001;
    endcase
    return base_mask << base_reg;
  endfunction

  function automatic logic [6:0] calc_seg_total_nregs(
      input logic [2:0] nf,
      input logic [3:0] rpf
  );
    automatic logic [3:0] nfields = {1'b0, nf} + 4'd1;
    unique case (rpf)
      4'd1:    return {3'b000, nfields};
      4'd2:    return {2'b00,  nfields, 1'b0};
      4'd4:    return {1'b0,   nfields, 2'b00};
      4'd8:    return {        nfields, 3'b000};
      default: return {3'b000, nfields};
    endcase
  endfunction

  // ---------------------------------------------------------------------------
  // 4. Unified Instruction Decoder (RVV 1.0 + Legacy custom-0)
  // ---------------------------------------------------------------------------
  logic [31:0] instr;
  logic [6:0]  opcode;
  logic [2:0]  funct3;
  logic [4:0]  rd_idx;
  logic [4:0]  rs1_idx;
  logic [4:0]  rs2_idx;
  logic [5:0]  funct6;
  logic        vm_bit;

  assign instr   = host_issue_req_i.instr;
  assign opcode  = instr[6:0];
  assign rd_idx  = instr[11:7];
  assign funct3  = instr[14:12];
  assign rs1_idx = instr[19:15];
  assign rs2_idx = instr[24:20];
  assign vm_bit  = instr[25];
  assign funct6  = instr[31:26];

  // --- Legacy custom-0 (0x0b) ---
  logic is_leg_vld64, is_leg_vext, is_leg_vlse32, is_leg_vlxe32, is_leg_vst64, is_leg_vsse32;
  logic is_leg_load, is_leg_store, is_leg_any;

  assign is_leg_vld64  = (opcode == OPCODE_CUSTOM0) && (funct3 == 3'b000) && (rd_idx == 5'd0) && (rs2_idx == 5'd0) && (instr[31:28] == 4'b0000);
  assign is_leg_vext   = (opcode == OPCODE_CUSTOM0) && (rs1_idx == 5'd0)  && (rs2_idx == 5'd0) && (instr[31:28] == 4'b0001);
  assign is_leg_vlse32 = (opcode == OPCODE_CUSTOM0) && (funct3 == 3'b000) && (rd_idx == 5'd0) && (instr[31:28] == 4'b0010);
  assign is_leg_vlxe32 = (opcode == OPCODE_CUSTOM0) && (rd_idx == 5'd0)   && (rs2_idx == 5'd0) && (instr[31:28] == 4'b0011);
  assign is_leg_vst64  = (opcode == OPCODE_CUSTOM0) && (funct3 == 3'b000) && (rd_idx == 5'd0) && (rs2_idx == 5'd0) && (instr[31:28] == 4'b0100);
  assign is_leg_vsse32 = (opcode == OPCODE_CUSTOM0) && (funct3 == 3'b000) && (rd_idx == 5'd0) && (instr[31:28] == 4'b0101);

  assign is_leg_load   = is_leg_vld64 || is_leg_vlse32 || is_leg_vlxe32;
  assign is_leg_store  = is_leg_vst64 || is_leg_vsse32;
  assign is_leg_any    = is_leg_load  || is_leg_store  || is_leg_vext;

  // --- RVV 1.0 OP-V (0x57): vsetvli / vsetivli / vsetvl / vmv.x.s / vmv.s.x ---
  logic is_rvv_vsetvli, is_rvv_vsetivli, is_rvv_vsetvl, is_rvv_vset;
  logic is_rvv_vmv_xs, is_rvv_vmv_sx;

  assign is_rvv_vsetvli  = (opcode == OPCODE_OP_V) && (funct3 == 3'b111) && (instr[31] == 1'b0);
  assign is_rvv_vsetivli = (opcode == OPCODE_OP_V) && (funct3 == 3'b111) && (instr[31:30] == 2'b11);
  assign is_rvv_vsetvl   = (opcode == OPCODE_OP_V) && (funct3 == 3'b111) && (instr[31:25] == 7'b1000000);
  assign is_rvv_vset     = is_rvv_vsetvli || is_rvv_vsetivli || is_rvv_vsetvl;

  assign is_rvv_vmv_xs   = (opcode == OPCODE_OP_V) && (funct3 == 3'b010) && (funct6 == 6'b010000)
                        && (vm_bit == 1'b1) && (rs1_idx == 5'd0);
  assign is_rvv_vmv_sx   = (opcode == OPCODE_OP_V) && (funct3 == 3'b110) && (funct6 == 6'b010000)
                        && (vm_bit == 1'b1) && (rs2_idx == 5'd0);

  // --- RVV 1.0 LOAD-FP (0x07) & STORE-FP (0x27) ---
  logic is_rvv_ls_width;
  logic is_rvv_load_op;
  logic is_rvv_store_op;
  logic is_rvv_ls_op;

  assign is_rvv_ls_width = (instr[28] == 1'b0) &&
                           ((funct3 == 3'b000) || (funct3 == 3'b101) ||
                            (funct3 == 3'b110) || (funct3 == 3'b111));
  assign is_rvv_load_op  = (opcode == OPCODE_LOAD_FP)  && is_rvv_ls_width;
  assign is_rvv_store_op = (opcode == OPCODE_STORE_FP) && is_rvv_ls_width;
  assign is_rvv_ls_op    = is_rvv_load_op || is_rvv_store_op;

  // --- RVV 1.0 Zicsr access to vstart (CSR 0x008) and the read-only vl / vtype / vlenb (0xC20-0xC22) ---
  logic            is_rvv_csr;
  logic            is_rvv_csr_vstart;
  logic            is_rvv_csr_ro;
  logic [XLEN-1:0] csr_ro_rdata;
  logic            csr_is_imm;
  logic            csr_do_write;
  logic [XLEN-1:0] csr_src;
  logic [XLEN-1:0] csr_old_vstart;
  logic [VL_W-1:0] csr_next_vstart;

  assign is_rvv_csr        = (opcode == OPCODE_SYSTEM) && (funct3[1:0] != 2'b00);
  assign is_rvv_csr_vstart = is_rvv_csr && (instr[31:20] == CSR_VSTART);
  assign is_rvv_csr_ro     = is_rvv_csr && ((instr[31:20] == CSR_VL) || (instr[31:20] == CSR_VTYPE) ||
                                            (instr[31:20] == CSR_VLENB));
  assign csr_is_imm        = funct3[2];
  assign csr_do_write      = (funct3[1:0] == 2'b01) || (rs1_idx != 5'd0);
  assign csr_src           = csr_is_imm ? {{(XLEN-5){1'b0}}, rs1_idx} : host_issue_req_i.rs0;
  assign csr_old_vstart    = {{(XLEN-VL_W){1'b0}}, vstart_q};

  always_comb begin
    unique case (instr[21:20])
      CSR_VL[1:0]:    csr_ro_rdata = {{(XLEN-VL_W){1'b0}}, vl_q};
      CSR_VTYPE[1:0]: csr_ro_rdata = {vtype_q.vill, {(XLEN-9){1'b0}}, vtype_q.vma, vtype_q.vta,
                                      vtype_q.vsew, vtype_q.vlmul};
      default:        csr_ro_rdata = XLEN'(VLENB);
    endcase
    unique case (funct3[1:0])
      2'b01:   csr_next_vstart = {1'b0, csr_src[8:0]};
      2'b10:   csr_next_vstart = {1'b0, vstart_q[8:0] | csr_src[8:0]};
      2'b11:   csr_next_vstart = {1'b0, vstart_q[8:0] & ~csr_src[8:0]};
      default: csr_next_vstart = vstart_q;
    endcase
  end

  // Claim all VPU/RVV opcodes (plus the vector CSRs above) so host adapter routes non-VPU ops elsewhere
  logic is_vpu_opcode;
  assign is_vpu_opcode = is_leg_any || (opcode == OPCODE_OP_V) || is_rvv_ls_op ||
                         is_rvv_csr_vstart || is_rvv_csr_ro;

  // ---------------------------------------------------------------------------
  // 5. vsetvli / vsetivli / vsetvl Next-State Computation
  // ---------------------------------------------------------------------------
  logic [63:0]     vset_vtype_raw;
  logic            vset_legal_raw;
  logic [VL_W-1:0] vset_new_vlmax;
  logic [VL_W-1:0] vset_old_vlmax;
  logic            vset_keep_vl;
  vtype_t          vset_next_vtype;
  logic [VL_W-1:0] vset_next_vl;
  logic [63:0]     vset_avl;

  always_comb begin
    if (is_rvv_vsetvli) begin
      vset_vtype_raw = {53'd0, instr[30:20]};
    end else if (is_rvv_vsetivli) begin
      vset_vtype_raw = {54'd0, instr[29:20]};
    end else begin
      vset_vtype_raw = host_issue_req_i.rs1;
    end

    vset_legal_raw = is_vtype_legal(vset_vtype_raw);
    vset_new_vlmax = calc_vlmax(vset_vtype_raw[5:3], vset_vtype_raw[2:0]);
    vset_old_vlmax = calc_vlmax(vtype_q.vsew, vtype_q.vlmul);
    vset_keep_vl   = !is_rvv_vsetivli && (rs1_idx == 5'd0) && (rd_idx == 5'd0);

    if (is_rvv_vsetivli) begin
      vset_avl = {59'd0, rs1_idx}; // uimm[4:0]
    end else if (rs1_idx != 5'd0) begin
      vset_avl = host_issue_req_i.rs0;
    end else begin
      vset_avl = 64'hFFFF_FFFF_FFFF_FFFF; // rd != x0, rs1 == x0 -> VLMAX
    end

    // Keep-vl (rd==x0 && rs1==x0) requires old vtype valid AND identical VLMAX
    if (!vset_legal_raw || (vset_keep_vl && (vtype_q.vill || (vset_new_vlmax != vset_old_vlmax)))) begin
      vset_next_vtype = '{vill: 1'b1, vma: 1'b0, vta: 1'b0, vsew: 3'b000, vlmul: 3'b000};
      vset_next_vl    = 10'd0;
    end else begin
      vset_next_vtype = '{
        vill:  1'b0,
        vma:   vset_vtype_raw[7],
        vta:   vset_vtype_raw[6],
        vsew:  vset_vtype_raw[5:3],
        vlmul: vset_vtype_raw[2:0]
      };
      if (vset_keep_vl) begin
        vset_next_vl = vl_q;
      end else if (vset_avl <= {54'd0, vset_new_vlmax}) begin
        vset_next_vl = vset_avl[VL_W-1:0];
      end else begin
        vset_next_vl = vset_new_vlmax;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // 6. Full Decode into Micro-Op, Legality, Register Reads & VRF Masks
  // ---------------------------------------------------------------------------
  logic                 dec_accept;
  logic                 dec_is_local;    // vset*, vmv.x.s, vmv.s.x, VEXT, or vl==0 no-op
  logic                 dec_is_vlsu;     // dispatches to vlsu_core
  logic                 dec_is_valu;     // dispatches to vpu_valu
  logic                 dec_writeback;
  logic [1:0]           dec_reg_read;
  logic                 dec_rs_ready;
  logic [NUM_VREGS-1:0] dec_vrf_wr_mask;
  logic [NUM_VREGS-1:0] dec_vrf_rd_mask;
  logic                 dec_legacy_zero_hi;
  vlsu_uop_t            dec_vlsu_uop;
  valu_uop_t            dec_valu_uop;

  // VRF read port selection (combinational) for vmv.x.s and legacy VEXT
  // vmv.x.s and the legacy VEXT read the VRF in the cycle after their issue, from a register, so that the decoder is
  // not in series with the VRF. The result channel gets the word in the same cycle. The source needs no lock for
  // it: nothing that is issued later can write in that cycle.
  logic       seq_rd_q;
  vrf_word_t  seq_rd_word_q;
  logic [1:0] seq_rd_sew_q; // VEXT: 64 bits
  always_ff @(posedge clk_i) begin
    seq_rd_word_q.vreg <= is_leg_vext ? {2'b00, instr[27:25]} : rs2_idx;
    seq_rd_word_q.word <= is_leg_vext ? funct3 : 3'd0;
    seq_rd_sew_q       <= is_leg_vext ? 2'b11 : vtype_q.vsew[1:0];
  end
  assign vrf_seq_rd_valid_o = seq_rd_q;
  assign vrf_seq_rd_o       = seq_rd_word_q;

  // Sign-extended scalar result for vmv.x.s / VEXT
  logic [XLEN-1:0] seq_rd_val;

  always_comb begin
    unique case (seq_rd_sew_q)
      2'b00:   seq_rd_val = {{56{vrf_seq_rd_data_i[7]}},  vrf_seq_rd_data_i[7:0]};
      2'b01:   seq_rd_val = {{48{vrf_seq_rd_data_i[15]}}, vrf_seq_rd_data_i[15:0]};
      2'b10:   seq_rd_val = {{32{vrf_seq_rd_data_i[31]}}, vrf_seq_rd_data_i[31:0]};
      2'b11:   seq_rd_val = vrf_seq_rd_data_i[63:0];
      default: seq_rd_val = 64'd0;
    endcase
  end

  always_comb begin
    automatic eew_e                 ls_eew = EEW_8;
    automatic eew_e                 data_eew = EEW_8;
    automatic logic [2:0]           nf_field = instr[31:29];
    automatic logic [1:0]           mop = instr[27:26];
    automatic logic signed [3:0]    log2_eew = 4'sd0;
    automatic logic signed [3:0]    log2_sew = 4'sd0;
    automatic logic signed [3:0]    log2_emul = 4'sd0;
    automatic logic [3:0]           nregs = 4'd1;
    automatic logic [3:0]           data_nregs = 4'd1;
    automatic logic [6:0]           seg_total_nregs = 7'd1;
    automatic logic [6:0]           idx_seg_total_nregs = 7'd1;
    automatic logic                 emul_legal = 1'b0;
    automatic logic                 seg_nregs_legal = 1'b0;
    automatic logic                 idx_seg_nregs_legal = 1'b0;
    automatic logic                 reg_aligned = 1'b0;
    automatic logic                 data_reg_aligned = 1'b0;
    automatic logic                 idx_reg_aligned = 1'b0;
    automatic logic                 mask_overlap_ok = 1'b1;
    automatic logic                 idx_mask_overlap_ok = 1'b1;
    automatic logic                 idx_vd_vs2_overlap_ok = 1'b1;
    automatic logic [NUM_VREGS-1:0] seg_data_mask = '0;
    automatic logic [NUM_VREGS-1:0] idx_data_mask = '0;
    automatic logic [NUM_VREGS-1:0] idx_vs2_mask = '0;
    automatic logic [VL_W-1:0]      mask_evl = 10'd0;
    automatic logic [4:0]           leg_vreg = {2'b00, instr[27:25]};
    automatic logic [4:0]           leg_vs2  = {2'b00, funct3};
    automatic logic [3:0]           w_nregs  = 4'd1;
    automatic logic [VL_W-1:0]      w_evl    = 10'd8;
    automatic logic                 w_nf_ok  = 1'b0;
    automatic logic                 w_al_ok  = 1'b0;
    automatic logic                 w_st_ok  = 1'b0;
    automatic logic                 valu_match     = 1'b0;
    automatic valu_op_e             valu_op        = VALU_ADD;
    automatic valu_src_e            valu_src       = VALU_SRC_VV;
    automatic logic                 valu_reads_vs2 = 1'b0;
    automatic logic                 valu_reads_vs1 = 1'b0;
    automatic logic                 valu_reads_vd  = 1'b0;
    automatic logic                 valu_is_red    = 1'b0;
    automatic logic                 valu_vd_al     = 1'b1;
    automatic logic                 valu_vs2_al    = 1'b1;
    automatic logic                 valu_vs1_al    = 1'b1;
    automatic logic                 valu_mask_ok   = 1'b1;
    automatic logic                 valu_vstart_ok = 1'b1;

    dec_accept         = 1'b0;
    dec_is_local       = 1'b0;
    dec_is_vlsu        = 1'b0;
    dec_is_valu        = 1'b0;
    dec_writeback      = 1'b0;
    dec_reg_read       = 2'b00;
    dec_vrf_wr_mask    = '0;
    dec_vrf_rd_mask    = '0;
    dec_legacy_zero_hi = 1'b0;
    dec_vlsu_uop       = '0;
    dec_valu_uop       = '0;

    // Common fields for vlsu_uop
    dec_vlsu_uop.base_addr = PLEN_MAX'(host_issue_req_i.rs0[ADDR_W-1:0]);
    dec_vlsu_uop.stride    = host_issue_req_i.rs1;
    dec_vlsu_uop.vstart    = vstart_q;
    dec_vlsu_uop.cmd_id    = {1'b0, sb_free_idx};
    dec_vlsu_uop.host_id   = host_issue_req_i.id;

    // Common fields for valu_uop
    dec_valu_uop.vd        = rd_idx;
    dec_valu_uop.vs1       = rs1_idx;
    dec_valu_uop.vs2       = rs2_idx;
    dec_valu_uop.imm5      = rs1_idx;
    dec_valu_uop.rs1_data  = host_issue_req_i.rs0;
    dec_valu_uop.vl        = vl_q;
    dec_valu_uop.vstart    = vstart_q;
    dec_valu_uop.vm        = vm_bit;
    dec_valu_uop.cmd_id    = {1'b0, sb_free_idx};
    dec_valu_uop.host_id   = host_issue_req_i.id;

    unique case (funct3)
      3'b000:  begin ls_eew = EEW_8;  log2_eew = 4'sd0; end
      3'b101:  begin ls_eew = EEW_16; log2_eew = 4'sd1; end
      3'b110:  begin ls_eew = EEW_32; log2_eew = 4'sd2; end
      3'b111:  begin ls_eew = EEW_64; log2_eew = 4'sd3; end
      default: begin ls_eew = EEW_8;  log2_eew = 4'sd0; end
    endcase

    unique case (vtype_q.vsew[1:0])
      2'b00:   data_eew = EEW_8;
      2'b01:   data_eew = EEW_16;
      2'b10:   data_eew = EEW_32;
      2'b11:   data_eew = EEW_64;
      default: data_eew = EEW_8;
    endcase

    unique case (vtype_q.vlmul)
      3'b001:  data_nregs = 4'd2;
      3'b010:  data_nregs = 4'd4;
      3'b011:  data_nregs = 4'd8;
      default: data_nregs = 4'd1;
    endcase

    log2_sew  = {2'b00, vtype_q.vsew[1:0]};
    log2_emul = lmul_to_log2(vtype_q.vlmul) + log2_eew - log2_sew;
    emul_legal = !vtype_q.vill && (log2_emul >= -4'sd3) && (log2_emul <= 4'sd3);
    if (log2_emul == 4'sd1)      nregs = 4'd2;
    else if (log2_emul == 4'sd2) nregs = 4'd4;
    else if (log2_emul == 4'sd3) nregs = 4'd8;
    else                         nregs = 4'd1;

    seg_total_nregs     = calc_seg_total_nregs(nf_field, nregs);
    idx_seg_total_nregs = calc_seg_total_nregs(nf_field, data_nregs);
    seg_nregs_legal     = (seg_total_nregs     <= 7'd8) && (({2'b00, rd_idx} + seg_total_nregs)     <= 7'd32);
    idx_seg_nregs_legal = (idx_seg_total_nregs <= 7'd8) && (({2'b00, rd_idx} + idx_seg_total_nregs) <= 7'd32);

    reg_aligned         = ((rd_idx  & {1'b0, (nregs      - 4'd1)}) == 5'd0);
    data_reg_aligned    = ((rd_idx  & {1'b0, (data_nregs - 4'd1)}) == 5'd0);
    idx_reg_aligned     = ((rs2_idx & {1'b0, (nregs      - 4'd1)}) == 5'd0);
    mask_overlap_ok     = vm_bit || (rd_idx != 5'd0);
    idx_mask_overlap_ok = vm_bit || (rd_idx != 5'd0);
    seg_data_mask       = make_vreg_mask(rd_idx,  seg_total_nregs[3:0]);
    idx_data_mask       = make_vreg_mask(rd_idx,  idx_seg_total_nregs[3:0]);
    idx_vs2_mask        = make_vreg_mask(rs2_idx, nregs);

    // RVV 1.0 Section 5.2 / 7.6 / 7.8.3 destination vs index register overlap legality
    if ((idx_data_mask & idx_vs2_mask) == 32'd0) begin
      idx_vd_vs2_overlap_ok = 1'b1;
    end else if (nf_field != 3'd0) begin
      // RVV 1.0 Section 7.8.3: segmented indexed loads disallow any overlap between vd groups and vs2
      idx_vd_vs2_overlap_ok = 1'b0;
    end else if (data_eew == ls_eew) begin
      idx_vd_vs2_overlap_ok = (rd_idx == rs2_idx);
    end else if (data_eew < ls_eew) begin
      idx_vd_vs2_overlap_ok = (rd_idx == rs2_idx);
    end else begin
      idx_vd_vs2_overlap_ok = (log2_emul >= 4'sd0) &&
                              ({1'b0, rs2_idx} == ({1'b0, rd_idx} + {2'b00, data_nregs} - {2'b00, nregs}));
    end

    mask_evl        = (vl_q + 10'd7) >> 3;

    // -------------------------------------------------------------------------
    // A. RVV 1.0 Configuration (vsetvli / vsetivli / vsetvl) & vstart CSR (0x008)
    // -------------------------------------------------------------------------
    if (is_rvv_vset) begin
      dec_accept    = 1'b1;
      dec_is_local  = 1'b1;
      dec_writeback = (rd_idx != 5'd0);
      if (is_rvv_vsetvli) begin
        dec_reg_read = (rs1_idx != 5'd0) ? 2'b01 : 2'b00;
      end else if (is_rvv_vsetivli) begin
        dec_reg_read = 2'b00;
      end else begin
        dec_reg_read = {1'b1, (rs1_idx != 5'd0)};
      end

    end else if (is_rvv_csr_vstart) begin
      dec_accept    = 1'b1;
      dec_is_local  = 1'b1;
      dec_writeback = (rd_idx != 5'd0);
      dec_reg_read  = csr_is_imm ? 2'b00 : 2'b01;

    end else if (is_rvv_csr_ro) begin
      // Read-only: any write is illegal
      if (!csr_do_write) begin
        dec_accept    = 1'b1;
        dec_is_local  = 1'b1;
        dec_writeback = (rd_idx != 5'd0);
      end

    // -------------------------------------------------------------------------
    // B. RVV 1.0 vmv.x.s / vmv.s.x (Section 16.1)
    // -------------------------------------------------------------------------
    end else if (is_rvv_vmv_xs) begin
      if (!vtype_q.vill) begin
        dec_accept      = 1'b1;
        dec_is_local    = 1'b1;
        dec_writeback   = (rd_idx != 5'd0);
        dec_reg_read    = 2'b00;
        dec_vrf_rd_mask = make_vreg_mask(rs2_idx, 4'd1);
      end
    end else if (is_rvv_vmv_sx) begin
      if (!vtype_q.vill) begin
        dec_accept      = 1'b1;
        dec_is_local    = 1'b1;
        dec_writeback   = 1'b0;
        dec_reg_read    = 2'b01;
        dec_vrf_wr_mask = (vl_q != 10'd0) ? make_vreg_mask(rd_idx, 4'd1) : 32'd0;
      end

    // -------------------------------------------------------------------------
    // B2. RVV 1.0 Integer VALU (OP-V 0x57, Phase 3A + Phase 4 behavioral VALU)
    //     vadd.{vv,vx,vi}, vsub.{vv,vx}, vmul.{vv,vx}, vmacc.{vv,vx},
    //     vsrl.{vi,vx}, vsll.{vi,vx}, vand.{vv,vx}, vor.{vv,vx},
    //     vmv.v.{v,x,i}, vredsum.vs
    // -------------------------------------------------------------------------
    end else if (opcode == OPCODE_OP_V) begin
      unique case (funct3)
        3'b000: begin // OPIVV
          unique case (funct6)
            6'b000000: begin valu_match = 1'b1; valu_op = VALU_ADD; valu_src = VALU_SRC_VV; valu_reads_vs2 = 1'b1; valu_reads_vs1 = 1'b1; end
            6'b000010: begin valu_match = 1'b1; valu_op = VALU_SUB; valu_src = VALU_SRC_VV; valu_reads_vs2 = 1'b1; valu_reads_vs1 = 1'b1; end
            6'b001001: begin valu_match = 1'b1; valu_op = VALU_AND; valu_src = VALU_SRC_VV; valu_reads_vs2 = 1'b1; valu_reads_vs1 = 1'b1; end
            6'b001010: begin valu_match = 1'b1; valu_op = VALU_OR;  valu_src = VALU_SRC_VV; valu_reads_vs2 = 1'b1; valu_reads_vs1 = 1'b1; end
            6'b010111: begin
              if (vm_bit && (rs2_idx == 5'd0)) begin
                valu_match = 1'b1; valu_op = VALU_MV; valu_src = VALU_SRC_VV; valu_reads_vs1 = 1'b1;
              end
            end
            default: ;
          endcase
        end
        3'b100: begin // OPIVX
          unique case (funct6)
            6'b000000: begin valu_match = 1'b1; valu_op = VALU_ADD; valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; end
            6'b000010: begin valu_match = 1'b1; valu_op = VALU_SUB; valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; end
            6'b001001: begin valu_match = 1'b1; valu_op = VALU_AND; valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; end
            6'b001010: begin valu_match = 1'b1; valu_op = VALU_OR;  valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; end
            6'b100101: begin valu_match = 1'b1; valu_op = VALU_SLL; valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; end
            6'b101000: begin valu_match = 1'b1; valu_op = VALU_SRL; valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; end
            6'b010111: begin
              if (vm_bit && (rs2_idx == 5'd0)) begin
                valu_match = 1'b1; valu_op = VALU_MV; valu_src = VALU_SRC_VX;
              end
            end
            default: ;
          endcase
        end
        3'b011: begin // OPIVI
          unique case (funct6)
            6'b000000: begin valu_match = 1'b1; valu_op = VALU_ADD; valu_src = VALU_SRC_VI; valu_reads_vs2 = 1'b1; end
            6'b100101: begin valu_match = 1'b1; valu_op = VALU_SLL; valu_src = VALU_SRC_VI; valu_reads_vs2 = 1'b1; end
            6'b101000: begin valu_match = 1'b1; valu_op = VALU_SRL; valu_src = VALU_SRC_VI; valu_reads_vs2 = 1'b1; end
            6'b010111: begin
              if (vm_bit && (rs2_idx == 5'd0)) begin
                valu_match = 1'b1; valu_op = VALU_MV; valu_src = VALU_SRC_VI;
              end
            end
            default: ;
          endcase
        end
        3'b010: begin // OPMVV
          unique case (funct6)
            6'b000000: begin valu_match = 1'b1; valu_op = VALU_REDSUM; valu_src = VALU_SRC_VV; valu_reads_vs2 = 1'b1; valu_reads_vs1 = 1'b1; end
            6'b100101: begin valu_match = 1'b1; valu_op = VALU_MUL;    valu_src = VALU_SRC_VV; valu_reads_vs2 = 1'b1; valu_reads_vs1 = 1'b1; end
            6'b101101: begin valu_match = 1'b1; valu_op = VALU_MACC;   valu_src = VALU_SRC_VV; valu_reads_vs2 = 1'b1; valu_reads_vs1 = 1'b1; valu_reads_vd = 1'b1; end
            default: ;
          endcase
        end
        3'b110: begin // OPMVX
          unique case (funct6)
            6'b100101: begin valu_match = 1'b1; valu_op = VALU_MUL;  valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; end
            6'b101101: begin valu_match = 1'b1; valu_op = VALU_MACC; valu_src = VALU_SRC_VX; valu_reads_vs2 = 1'b1; valu_reads_vd = 1'b1; end
            default: ;
          endcase
        end
        default: ;
      endcase

      // RVV 1.0 Section 14.1: for reduction ops, vd & vs1 are single registers
      // (no LMUL alignment required), vd may overlap v0/vs2/vs1, and vstart must be 0.
      valu_is_red    = (valu_op == VALU_REDSUM);
      valu_vd_al     = valu_is_red || data_reg_aligned;
      valu_vs2_al    = !valu_reads_vs2 || ((rs2_idx & {1'b0, (data_nregs - 4'd1)}) == 5'd0);
      valu_vs1_al    = valu_is_red || !valu_reads_vs1 || ((rs1_idx & {1'b0, (data_nregs - 4'd1)}) == 5'd0);
      valu_mask_ok   = valu_is_red || vm_bit || (rd_idx != 5'd0);
      valu_vstart_ok = !valu_is_red || (vstart_q == 10'd0);

      if (valu_match && !vtype_q.vill && valu_vd_al && valu_vs2_al && valu_vs1_al && valu_mask_ok && valu_vstart_ok) begin
        dec_accept   = 1'b1;
        dec_reg_read = (valu_src == VALU_SRC_VX) ? 2'b01 : 2'b00;
        if ((vl_q == 10'd0) || (vstart_q >= vl_q)) begin
          dec_is_local = 1'b1; // vl == 0 no-op
        end else begin
          dec_is_valu           = 1'b1;
          dec_valu_uop.op       = valu_op;
          dec_valu_uop.src_mode = valu_src;
          dec_valu_uop.sew      = data_eew;
          dec_valu_uop.nregs    = data_nregs;
          dec_vrf_wr_mask       = make_vreg_mask(rd_idx, valu_is_red ? 4'd1 : data_nregs);
          dec_vrf_rd_mask       = (valu_reads_vs2 ? make_vreg_mask(rs2_idx, data_nregs) : 32'd0)
                                | (valu_reads_vs1 ? make_vreg_mask(rs1_idx, valu_is_red ? 4'd1 : data_nregs) : 32'd0)
                                | (valu_reads_vd  ? make_vreg_mask(rd_idx,  data_nregs) : 32'd0)
                                | (vm_bit         ? 32'd0                               : 32'h0000_0001);
        end
      end

    // -------------------------------------------------------------------------
    // C. RVV 1.0 Vector Loads & Stores (LOAD-FP 0x07 / STORE-FP 0x27)
    // -------------------------------------------------------------------------
    end else if (is_rvv_ls_op) begin
      if (mop == 2'b00) begin
        // --- Whole-Register Load/Store (lumop/sumop == 5'b01000) — RVV 1.0 Sec 7.9 ---
        if (rs2_idx == 5'b01000) begin
          w_nregs = {1'b0, nf_field} + 4'd1;
          w_nf_ok = (nf_field == 3'b000) || (nf_field == 3'b001) ||
                    (nf_field == 3'b011) || (nf_field == 3'b111);
          w_al_ok = ((rd_idx & {1'b0, (w_nregs - 4'd1)}) == 5'd0);
          w_st_ok = is_rvv_load_op || (funct3 == 3'b000);
          unique case (ls_eew)
            EEW_8:   w_evl = {w_nregs, 6'b000000};
            EEW_16:  w_evl = {1'b0, w_nregs, 5'b00000};
            EEW_32:  w_evl = {2'b00, w_nregs, 4'b0000};
            EEW_64:  w_evl = {3'b000, w_nregs, 3'b000};
            default: w_evl = {3'b000, w_nregs, 3'b000};
          endcase
          if (vm_bit && w_nf_ok && w_al_ok && w_st_ok) begin
            dec_accept   = 1'b1;
            dec_reg_read = 2'b01;
            if (vstart_q >= w_evl) begin
              dec_is_local = 1'b1; // vstart >= evl no-op (0 mem txns, 0 VRF updates, resets vstart)
            end else begin
              dec_is_vlsu                 = 1'b1;
              dec_vlsu_uop.is_store       = is_rvv_store_op;
              dec_vlsu_uop.mode           = VLSU_WHOLE;
              dec_vlsu_uop.nf             = 3'd0;
              dec_vlsu_uop.regs_per_field = 4'd1;
              if (vstart_q == 10'd0) begin
                // Fast path (vstart==0): move NREGS * 8 x 64-bit chunks
                dec_vlsu_uop.eew    = EEW_64;
                dec_vlsu_uop.vl     = {3'b000, w_nregs, 3'b000};
                dec_vlsu_uop.vstart = 10'd0;
              end else begin
                // Non-zero vstart: transfer elements [vstart .. evl-1] in encoded EEW units
                dec_vlsu_uop.eew    = ls_eew;
                dec_vlsu_uop.vl     = w_evl;
                dec_vlsu_uop.vstart = vstart_q;
              end
              dec_vlsu_uop.vm             = 1'b1;
              dec_vlsu_uop.vd_vs3         = rd_idx;
              dec_vlsu_uop.vreg_mask      = make_vreg_mask(rd_idx, w_nregs);
              if (is_rvv_load_op) dec_vrf_wr_mask = dec_vlsu_uop.vreg_mask;
              else                dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask;
            end
          end

        // --- Mask Load/Store: vlm.v / vsm.v (lumop/sumop == 5'b01011) ---
        end else if (rs2_idx == 5'b01011) begin
          if (!vtype_q.vill && vm_bit && (funct3 == 3'b000) && (nf_field == 3'b000)) begin
            dec_accept   = 1'b1;
            dec_reg_read = 2'b01;
            if ((mask_evl == 10'd0) || (vstart_q >= mask_evl)) begin
              dec_is_local = 1'b1; // evl == 0 no-op
            end else begin
              dec_is_vlsu                 = 1'b1;
              dec_vlsu_uop.is_store       = is_rvv_store_op;
              dec_vlsu_uop.mode           = VLSU_MASK;
              dec_vlsu_uop.eew            = EEW_8;
              dec_vlsu_uop.nf             = 3'd0;
              dec_vlsu_uop.regs_per_field = 4'd1;
              dec_vlsu_uop.vl             = mask_evl;
              dec_vlsu_uop.vm             = 1'b1;
              dec_vlsu_uop.vd_vs3         = rd_idx;
              dec_vlsu_uop.vreg_mask      = make_vreg_mask(rd_idx, 4'd1);
              if (is_rvv_load_op) dec_vrf_wr_mask = dec_vlsu_uop.vreg_mask;
              else                dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask;
            end
          end

        // --- Unit-Stride Load/Store (nf=0..7): vle/vse/vlseg/vsseg (00000) & vle*ff/vlseg*ff (10000) ---
        end else if ((rs2_idx == 5'b00000) || (is_rvv_load_op && (rs2_idx == 5'b10000))) begin
          if (emul_legal && seg_nregs_legal && reg_aligned && (is_rvv_store_op || mask_overlap_ok)) begin
            dec_accept   = 1'b1;
            dec_reg_read = 2'b01;
            if ((vl_q == 10'd0) || (vstart_q >= vl_q)) begin
              dec_is_local = 1'b1; // vl == 0 no-op
            end else begin
              dec_is_vlsu                 = 1'b1;
              dec_vlsu_uop.is_store       = is_rvv_store_op;
              dec_vlsu_uop.mode           = VLSU_UNIT;
              dec_vlsu_uop.eew            = ls_eew;
              dec_vlsu_uop.nf             = nf_field;
              dec_vlsu_uop.regs_per_field = nregs;
              dec_vlsu_uop.vl             = vl_q;
              dec_vlsu_uop.vm             = vm_bit;
              dec_vlsu_uop.is_ff          = (rs2_idx == 5'b10000);
              dec_vlsu_uop.vd_vs3         = rd_idx;
              dec_vlsu_uop.vreg_mask      = seg_data_mask;
              if (is_rvv_load_op) begin
                dec_vrf_wr_mask = dec_vlsu_uop.vreg_mask;
                dec_vrf_rd_mask = vm_bit ? 32'd0 : 32'h0000_0001; // v0 mask RAW
              end else begin
                dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask | (vm_bit ? 32'd0 : 32'h0000_0001);
              end
            end
          end
        end

      // --- Strided Load/Store (nf=0..7): vlse/vsse/vlsseg/vssseg (mop == 2'b10) ---
      end else if (mop == 2'b10) begin
        if (emul_legal && seg_nregs_legal && reg_aligned && (is_rvv_store_op || mask_overlap_ok)) begin
          dec_accept   = 1'b1;
          dec_reg_read = 2'b11;
          if ((vl_q == 10'd0) || (vstart_q >= vl_q)) begin
            dec_is_local = 1'b1; // vl == 0 no-op
          end else begin
            dec_is_vlsu                 = 1'b1;
            dec_vlsu_uop.is_store       = is_rvv_store_op;
            dec_vlsu_uop.mode           = VLSU_STRIDED;
            dec_vlsu_uop.eew            = ls_eew;
            dec_vlsu_uop.nf             = nf_field;
            dec_vlsu_uop.regs_per_field = nregs;
            dec_vlsu_uop.vl             = vl_q;
            dec_vlsu_uop.vm             = vm_bit;
            dec_vlsu_uop.vd_vs3         = rd_idx;
            dec_vlsu_uop.vreg_mask      = seg_data_mask;
            if (is_rvv_load_op) begin
              dec_vrf_wr_mask = dec_vlsu_uop.vreg_mask;
              dec_vrf_rd_mask = vm_bit ? 32'd0 : 32'h0000_0001;
            end else begin
              dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask | (vm_bit ? 32'd0 : 32'h0000_0001);
            end
          end
        end

      // --- Indexed Unordered (mop == 2'b01) & Ordered (mop == 2'b11) Load/Store (nf=0..7) ---
      // vl{u,o}xei*, vs{u,o}xei*, vl{u,o}xseg*ei*, vs{u,o}xseg*ei*
      end else if ((mop == 2'b01) || (mop == 2'b11)) begin
        if (emul_legal && idx_seg_nregs_legal && data_reg_aligned && idx_reg_aligned &&
            (is_rvv_store_op || (idx_mask_overlap_ok && idx_vd_vs2_overlap_ok))) begin
          dec_accept   = 1'b1;
          dec_reg_read = 2'b01;
          if ((vl_q == 10'd0) || (vstart_q >= vl_q)) begin
            dec_is_local = 1'b1; // vl == 0 no-op
          end else begin
            dec_is_vlsu                 = 1'b1;
            dec_vlsu_uop.is_store       = is_rvv_store_op;
            dec_vlsu_uop.mode           = (mop == 2'b11) ? VLSU_IDX_ORD : VLSU_IDX_UNORD;
            dec_vlsu_uop.eew            = data_eew;
            dec_vlsu_uop.idx_eew        = ls_eew;
            dec_vlsu_uop.is_ordered     = (mop == 2'b11);
            dec_vlsu_uop.nf             = nf_field;
            dec_vlsu_uop.regs_per_field = data_nregs;
            dec_vlsu_uop.vl             = vl_q;
            dec_vlsu_uop.vm             = vm_bit;
            dec_vlsu_uop.is_ff          = 1'b0;
            dec_vlsu_uop.vd_vs3         = rd_idx;
            dec_vlsu_uop.vs2            = rs2_idx;
            dec_vlsu_uop.vreg_mask      = idx_data_mask;
            if (is_rvv_load_op) begin
              dec_vrf_wr_mask = idx_data_mask;
              dec_vrf_rd_mask = idx_vs2_mask | (vm_bit ? 32'd0 : 32'h0000_0001);
            end else begin
              dec_vrf_rd_mask = idx_data_mask | idx_vs2_mask | (vm_bit ? 32'd0 : 32'h0000_0001);
            end
          end
        end
      end

    // -------------------------------------------------------------------------
    // D. Legacy custom-0 (0x0b): VLD64, VEXT, VLSE32, VLXE32, VST64, VSSE32
    // -------------------------------------------------------------------------
    end else if (is_leg_vext) begin
      dec_accept      = 1'b1;
      dec_is_local    = 1'b1;
      dec_writeback   = 1'b1;
      dec_reg_read    = 2'b00;
      dec_vrf_rd_mask = make_vreg_mask(leg_vreg, 4'd1);
    end else if (is_leg_vld64) begin
      dec_accept                  = 1'b1;
      dec_is_vlsu                 = 1'b1;
      dec_reg_read                = 2'b01;
      dec_vlsu_uop.is_store       = 1'b0;
      dec_vlsu_uop.mode           = VLSU_UNIT;
      dec_vlsu_uop.eew            = EEW_64;
      dec_vlsu_uop.nf             = 3'd0;
      dec_vlsu_uop.regs_per_field = 4'd1;
      dec_vlsu_uop.vl             = 10'd8;
      dec_vlsu_uop.vstart         = 10'd0;
      dec_vlsu_uop.vm             = 1'b1;
      dec_vlsu_uop.vd_vs3         = leg_vreg;
      dec_vlsu_uop.vreg_mask      = make_vreg_mask(leg_vreg, 4'd1);
      dec_vrf_wr_mask             = dec_vlsu_uop.vreg_mask;
    end else if (is_leg_vlse32) begin
      dec_accept                  = 1'b1;
      dec_is_vlsu                 = 1'b1;
      dec_reg_read                = 2'b11;
      dec_legacy_zero_hi          = 1'b1;
      dec_vlsu_uop.is_store       = 1'b0;
      dec_vlsu_uop.mode           = VLSU_STRIDED;
      dec_vlsu_uop.eew            = EEW_32;
      dec_vlsu_uop.nf             = 3'd0;
      dec_vlsu_uop.regs_per_field = 4'd1;
      dec_vlsu_uop.vl             = 10'd8;
      dec_vlsu_uop.vstart         = 10'd0;
      dec_vlsu_uop.vm             = 1'b1;
      dec_vlsu_uop.vd_vs3         = leg_vreg;
      dec_vlsu_uop.vreg_mask      = make_vreg_mask(leg_vreg, 4'd1);
      dec_vrf_wr_mask             = dec_vlsu_uop.vreg_mask;
    end else if (is_leg_vlxe32) begin
      dec_accept                  = 1'b1;
      dec_is_vlsu                 = 1'b1;
      dec_reg_read                = 2'b01;
      dec_legacy_zero_hi          = 1'b1;
      dec_vlsu_uop.is_store       = 1'b0;
      dec_vlsu_uop.mode           = VLSU_IDX_UNORD;
      dec_vlsu_uop.eew            = EEW_32;
      dec_vlsu_uop.idx_eew        = EEW_32;
      dec_vlsu_uop.nf             = 3'd0;
      dec_vlsu_uop.regs_per_field = 4'd1;
      dec_vlsu_uop.vl             = 10'd8;
      dec_vlsu_uop.vstart         = 10'd0;
      dec_vlsu_uop.vm             = 1'b1;
      dec_vlsu_uop.vd_vs3         = leg_vreg;
      dec_vlsu_uop.vs2            = leg_vs2;
      dec_vlsu_uop.vreg_mask      = make_vreg_mask(leg_vreg, 4'd1);
      dec_vrf_wr_mask             = dec_vlsu_uop.vreg_mask;
      dec_vrf_rd_mask             = make_vreg_mask(leg_vs2, 4'd1);
    end else if (is_leg_vst64) begin
      dec_accept                  = 1'b1;
      dec_is_vlsu                 = 1'b1;
      dec_reg_read                = 2'b01;
      dec_vlsu_uop.is_store       = 1'b1;
      dec_vlsu_uop.mode           = VLSU_UNIT;
      dec_vlsu_uop.eew            = EEW_64;
      dec_vlsu_uop.nf             = 3'd0;
      dec_vlsu_uop.regs_per_field = 4'd1;
      dec_vlsu_uop.vl             = 10'd8;
      dec_vlsu_uop.vstart         = 10'd0;
      dec_vlsu_uop.vm             = 1'b1;
      dec_vlsu_uop.vd_vs3         = leg_vreg;
      dec_vlsu_uop.vreg_mask      = make_vreg_mask(leg_vreg, 4'd1);
      dec_vrf_rd_mask             = dec_vlsu_uop.vreg_mask;
    end else if (is_leg_vsse32) begin
      dec_accept                  = 1'b1;
      dec_is_vlsu                 = 1'b1;
      dec_reg_read                = 2'b11;
      dec_vlsu_uop.is_store       = 1'b1;
      dec_vlsu_uop.mode           = VLSU_STRIDED;
      dec_vlsu_uop.eew            = EEW_32;
      dec_vlsu_uop.nf             = 3'd0;
      dec_vlsu_uop.regs_per_field = 4'd1;
      dec_vlsu_uop.vl             = 10'd8;
      dec_vlsu_uop.vstart         = 10'd0;
      dec_vlsu_uop.vm             = 1'b1;
      dec_vlsu_uop.vd_vs3         = leg_vreg;
      dec_vlsu_uop.vreg_mask      = make_vreg_mask(leg_vreg, 4'd1);
      dec_vrf_rd_mask             = dec_vlsu_uop.vreg_mask;
    end

    // Required scalar operands valid check
    dec_rs_ready = (!dec_reg_read[0] || host_issue_req_i.rs_valid[0])
                && (!dec_reg_read[1] || host_issue_req_i.rs_valid[1]);
  end

  // ---------------------------------------------------------------------------
  // 7. VRF Scoreboard Hazard Check, Dispatch & Host Control Handshake
  // ---------------------------------------------------------------------------
  logic vrf_raw_hazard;
  logic vrf_waw_hazard;
  logic vrf_war_hazard;
  logic vrf_hazard;

  assign vrf_raw_hazard = |(dec_vrf_rd_mask & vreg_busy_write);
  assign vrf_waw_hazard = |(dec_vrf_wr_mask & vreg_busy_write);
  assign vrf_war_hazard = |(dec_vrf_wr_mask & vreg_busy_read);
  assign vrf_hazard     = vrf_raw_hazard || vrf_waw_hazard || vrf_war_hazard;

  logic local_can_accept;
  logic vlsu_can_accept;
  logic valu_can_accept;

  assign local_can_accept = dec_is_local && !seq_res_valid_q && !loc_pend_valid_q && dec_rs_ready
                         && !vrf_hazard && !sb_has_ff_inflight && !sb_has_uncomm_vstart
                         && (!(is_rvv_csr_vstart || is_rvv_vset) || !sb_has_uncomm);
  assign vlsu_can_accept  = dec_is_vlsu  && !loc_pend_valid_q && sb_has_free && vlsu_disp_ready_i
                         && dec_rs_ready && !vrf_hazard && !sb_has_ff_inflight && !sb_has_uncomm_vstart;
  assign valu_can_accept  = dec_is_valu  && !loc_pend_valid_q && sb_has_free && valu_disp_ready_i
                         && dec_rs_ready && !vrf_hazard && !sb_has_ff_inflight && !sb_has_uncomm_vstart;

  // Same-cycle commit/kill detection on host control interface
  logic same_cyc_commit;
  logic same_cyc_kill;
  assign same_cyc_commit = host_commit_valid_i
                        && (host_commit_i.id     == host_issue_req_i.id)
                        && (host_commit_i.hartid == host_issue_req_i.hartid)
                        && !host_commit_i.commit_kill;
  assign same_cyc_kill   = host_commit_valid_i
                        && (host_commit_i.id     == host_issue_req_i.id)
                        && (host_commit_i.hartid == host_issue_req_i.hartid)
                        &&  host_commit_i.commit_kill;

  // Deferred commit/kill matching against pending speculative local op
  logic loc_commit_hit;
  logic loc_commit_fire;
  logic loc_commit_kill;
  assign loc_commit_hit  = loc_pend_valid_q && host_commit_valid_i
                        && (host_commit_i.id     == loc_pend_id_q)
                        && (host_commit_i.hartid == loc_pend_hartid_q);
  assign loc_commit_fire = loc_commit_hit && !host_commit_i.commit_kill;
  assign loc_commit_kill = loc_commit_hit &&  host_commit_i.commit_kill;

  // Deferred commit/kill matching against active uncommitted scoreboard entries
  logic                def_commit_hit;
  logic [2:0]          def_commit_idx;
  logic                def_commit_kill;

  always_comb begin
    def_commit_hit  = 1'b0;
    def_commit_idx  = 3'd0;
    def_commit_kill = 1'b0;
    if (host_commit_valid_i && !loc_commit_hit) begin
      for (int i = 0; i < SB_DEPTH; i++) begin
        if (sb_q[i].valid && !sb_q[i].committed && !sb_q[i].res_pending && !def_commit_hit &&
            (sb_q[i].host_id == host_commit_i.id) &&
            (sb_q[i].host_hartid == host_commit_i.hartid)) begin
          def_commit_hit  = 1'b1;
          def_commit_idx  = 3'(i);
          def_commit_kill = host_commit_i.commit_kill;
        end
      end
    end
  end

  assign vlsu_commit_valid_o  = def_commit_hit;
  assign vlsu_commit_cmd_id_o = {1'b0, def_commit_idx};
  assign vlsu_commit_kill_o   = def_commit_kill;

  assign valu_commit_valid_o  = def_commit_hit;
  assign valu_commit_cmd_id_o = {1'b0, def_commit_idx};
  assign valu_commit_kill_o   = def_commit_kill;

  // Result channel arbitration: local sequencer op > vlsu/valu completion
  logic use_seq_res;
  logic use_sb_res;

  assign use_seq_res = seq_res_valid_q;
  assign use_sb_res  = !seq_res_valid_q && sb_has_res;

  always_comb begin
    // Issue channel
    host_issue_resp_o         = '0;
    host_issue_resp_o.claimed = is_vpu_opcode;
    host_issue_ready_o        = 1'b0;

    if (host_issue_valid_i && is_vpu_opcode) begin
      if (loc_pend_valid_q) begin
        // Stall until pending speculative local op (vset*/vstart/vmv.s.x) commits or kills
        // so legality and CSR-dependent decode use resolved architectural state.
        host_issue_resp_o.accept = 1'b0;
        host_issue_ready_o       = 1'b0;
      end else if (dec_accept) begin
        host_issue_resp_o.accept        = 1'b1;
        host_issue_resp_o.writeback     = dec_writeback;
        host_issue_resp_o.register_read = dec_reg_read;
        host_issue_resp_o.exc           = dec_is_vlsu && dec_vlsu_uop.is_ff;
        host_issue_ready_o              = dec_is_local ? local_can_accept
                                        : dec_is_valu  ? valu_can_accept
                                                       : vlsu_can_accept;
      end else begin
        // Illegal RVV instruction: reject immediately so host raises ILLEGAL_INSTR
        host_issue_resp_o.accept = 1'b0;
        host_issue_ready_o       = 1'b1;
      end
    end

    // Result channel
    if (use_seq_res) begin
      host_result_valid_o   = 1'b1;
      host_result_o.hartid  = seq_res_hartid_q;
      host_result_o.id      = seq_res_id_q;
      host_result_o.data    = VLSU_HOST_XLEN'(seq_rd_q ? seq_rd_val : seq_res_data_q);
      host_result_o.rd      = seq_res_rd_q;
      host_result_o.we      = seq_res_we_q;
      host_result_o.exc     = 1'b0;
      host_result_o.exccode = 6'd0;
    end else if (use_sb_res) begin
      host_result_valid_o   = 1'b1;
      host_result_o.hartid  = sb_q[sb_res_idx].host_hartid;
      host_result_o.id      = sb_q[sb_res_idx].host_id;
      host_result_o.data    = '0;
      host_result_o.rd      = 5'd0;
      host_result_o.we      = 1'b0;
      host_result_o.exc     = sb_q[sb_res_idx].exc;
      host_result_o.exccode = sb_q[sb_res_idx].exccode;
    end else begin
      host_result_valid_o = 1'b0;
      host_result_o       = '0;
    end
  end

  logic local_issue_hs;
  logic vlsu_issue_hs;
  logic valu_issue_hs;

  assign local_issue_hs     = host_issue_valid_i && is_vpu_opcode && dec_accept && dec_is_local && host_issue_ready_o;
  assign vlsu_issue_hs      = host_issue_valid_i && is_vpu_opcode && dec_accept && dec_is_vlsu  && host_issue_ready_o;
  assign valu_issue_hs      = host_issue_valid_i && is_vpu_opcode && dec_accept && dec_is_valu  && host_issue_ready_o;
  assign perf_issue_stall_o = host_issue_valid_i && is_vpu_opcode && dec_accept && !host_issue_ready_o;

  // VLSU dispatch outputs
  assign vlsu_disp_valid_o  = vlsu_issue_hs;
  assign vlsu_disp_uop_o    = dec_vlsu_uop;
  assign vlsu_disp_commit_o = same_cyc_commit;
  assign vlsu_disp_kill_o   = same_cyc_kill;

  // VALU dispatch outputs
  assign valu_disp_valid_o  = valu_issue_hs;
  assign valu_disp_uop_o    = dec_valu_uop;
  assign valu_disp_commit_o = same_cyc_commit;
  assign valu_disp_kill_o   = same_cyc_kill;

  // Compute vmv.s.x byte-enable for both same-cycle and deferred-commit paths
  logic [7:0] vmv_sx_be;
  assign vmv_sx_be = nbytes_to_mask(eew_to_bytes(eew_e'(vtype_q.vsew[1:0])));

  // Sequencer VRF write port (committed vmv.s.x element-0 write OR legacy VLSE32/VLXE32 upper-256b zero).
  // The write leaves from a register, one cycle after the commit, so that neither the decoder nor the commit channel
  // is in series with the arbitration of the VRF. An instruction that is issued in that cycle reads the VRF later,
  // except for the first word that the VLSU asks for in the issue cycle: the VRF forwards the written bytes to it.
  logic        seq_wr_valid, seq_wr_hi;
  logic [4:0]  seq_wr_vreg;
  logic [7:0]  seq_wr_be;
  logic [63:0] seq_wr_data;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) vrf_seq_wr_valid_o <= 1'b0;
    else         vrf_seq_wr_valid_o <= seq_wr_valid;
  end
  always_ff @(posedge clk_i) begin
    vrf_seq_wr_hi_o   <= seq_wr_hi;
    vrf_seq_wr_vreg_o <= seq_wr_vreg;
    vrf_seq_wr_be_o   <= seq_wr_be;
    vrf_seq_wr_data_o <= seq_wr_data;
  end

  always_comb begin
    seq_wr_valid = 1'b0;
    seq_wr_hi    = 1'b0;
    seq_wr_vreg  = 5'd0;
    seq_wr_be    = '0;
    seq_wr_data  = '0;

    if (loc_commit_fire && loc_pend_is_vmv_sx_q) begin
      seq_wr_valid = 1'b1;
      seq_wr_vreg  = loc_pend_vrf_vreg_q;
      seq_wr_be    = loc_pend_vrf_be_q;
      seq_wr_data  = loc_pend_vrf_data_q;
    end else if (local_issue_hs && same_cyc_commit && is_rvv_vmv_sx && (vl_q != 10'd0)) begin
      seq_wr_valid = 1'b1;
      seq_wr_vreg  = rd_idx;
      seq_wr_be    = vmv_sx_be;
      seq_wr_data  = host_issue_req_i.rs0;
    end else if ((vlsu_issue_hs && dec_legacy_zero_hi && same_cyc_commit) ||
                 (def_commit_hit && !def_commit_kill && sb_q[def_commit_idx].zero_hi)) begin
      // Preserve Phase 2B legacy custom-0 VLSE32/VLXE32 upper 256-bit zeroing. All writers of
      // this port fire on the commit channel, which carries one instruction per cycle.
      seq_wr_valid = 1'b1;
      seq_wr_hi    = 1'b1;
      seq_wr_vreg  = def_commit_hit ? sb_q[def_commit_idx].zero_vreg : dec_vlsu_uop.vd_vs3;
    end
  end

  // ---------------------------------------------------------------------------
  // 8. Sequential Updates (CSRs, Local Result, Scoreboard)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vtype_q                 <= '{vill: 1'b1, vma: 1'b0, vta: 1'b0, vsew: 3'b000, vlmul: 3'b000};
      vl_q                    <= 10'd0;
      vstart_q                <= 10'd0;
      ff_exc_cnt_q            <= 64'd0;
      seq_rd_q                <= 1'b0;
      seq_res_valid_q         <= 1'b0;
      seq_res_data_q          <= '0;
      seq_res_rd_q            <= 5'd0;
      seq_res_we_q            <= 1'b0;
      seq_res_id_q            <= '0;
      seq_res_hartid_q        <= '0;
      loc_pend_valid_q        <= 1'b0;
      loc_pend_id_q           <= '0;
      loc_pend_hartid_q       <= '0;
      loc_pend_rd_q           <= 5'd0;
      loc_pend_we_q           <= 1'b0;
      loc_pend_data_q         <= '0;
      loc_pend_is_vset_q      <= 1'b0;
      loc_pend_vtype_q        <= '0;
      loc_pend_vl_q           <= 10'd0;
      loc_pend_is_vstart_wr_q <= 1'b0;
      loc_pend_vstart_q       <= 10'd0;
      loc_pend_clr_vstart_q   <= 1'b0;
      loc_pend_is_vmv_sx_q    <= 1'b0;
      loc_pend_vrf_vreg_q     <= 5'd0;
      loc_pend_vrf_be_q       <= '0;
      loc_pend_vrf_data_q     <= '0;
      for (int i = 0; i < SB_DEPTH; i++) begin
        sb_q[i] <= '0;
      end
    end else begin
      // 1) Local result completion. The data of vmv.x.s and VEXT comes one cycle after the issue.
      seq_rd_q <= local_issue_hs && !same_cyc_kill && (is_rvv_vmv_xs || is_leg_vext);
      if (seq_rd_q) begin
        seq_res_data_q  <= seq_rd_val;
        loc_pend_data_q <= seq_rd_val;
      end
      if (use_seq_res && host_result_ready_i) begin
        seq_res_valid_q <= 1'b0;
      end

      // 2) Scoreboard host result completion
      if (use_sb_res && host_result_ready_i) begin
        sb_q[sb_res_idx].valid       <= 1'b0;
        sb_q[sb_res_idx].committed   <= 1'b0;
        sb_q[sb_res_idx].clr_vstart  <= 1'b0;
        sb_q[sb_res_idx].is_ff       <= 1'b0;
        sb_q[sb_res_idx].res_pending <= 1'b0;
        sb_q[sb_res_idx].exc         <= 1'b0;
        sb_q[sb_res_idx].exccode     <= 6'd0;
        sb_q[sb_res_idx].wr_mask     <= '0;
        sb_q[sb_res_idx].rd_mask     <= '0;
      end

      // 3) Deferred commit/kill on pending speculative local sequencer op
      if (loc_commit_hit) begin
        loc_pend_valid_q <= 1'b0;
        if (loc_commit_fire) begin
          seq_res_valid_q  <= 1'b1;
          seq_res_rd_q     <= loc_pend_rd_q;
          seq_res_we_q     <= loc_pend_we_q;
          seq_res_id_q     <= loc_pend_id_q;
          seq_res_hartid_q <= loc_pend_hartid_q;
          seq_res_data_q   <= seq_rd_q ? seq_rd_val : loc_pend_data_q;
          if (loc_pend_is_vset_q) begin
            vtype_q  <= loc_pend_vtype_q;
            vl_q     <= loc_pend_vl_q;
            vstart_q <= 10'd0;
          end else if (loc_pend_is_vstart_wr_q) begin
            vstart_q <= loc_pend_vstart_q;
          end else if (loc_pend_clr_vstart_q) begin
            vstart_q <= 10'd0;
          end
        end
      end

      // 4) Deferred commit / commit_kill on scoreboard entries
      if (def_commit_hit) begin
        if (def_commit_kill) begin
          sb_q[def_commit_idx].valid       <= 1'b0;
          sb_q[def_commit_idx].committed   <= 1'b0;
          sb_q[def_commit_idx].clr_vstart  <= 1'b0;
          sb_q[def_commit_idx].is_ff       <= 1'b0;
          sb_q[def_commit_idx].res_pending <= 1'b0;
          sb_q[def_commit_idx].exc         <= 1'b0;
          sb_q[def_commit_idx].exccode     <= 6'd0;
          sb_q[def_commit_idx].wr_mask     <= '0;
          sb_q[def_commit_idx].rd_mask     <= '0;
        end else begin
          sb_q[def_commit_idx].committed   <= 1'b1;
          if (sb_q[def_commit_idx].clr_vstart) begin
            vstart_q <= 10'd0;
          end
        end
      end

      // 5) vlsu_core load & store completion pulses release VRF locks & mark result ready
      if (vlsu_ld_done_valid_i) begin
        automatic logic [2:0] lidx = vlsu_ld_done_cmd_id_i[2:0];
        if (sb_q[lidx].valid) begin
          sb_q[lidx].wr_mask     <= '0;
          sb_q[lidx].rd_mask     <= '0;
          sb_q[lidx].res_pending <= 1'b1;
          sb_q[lidx].exc         <= vlsu_ff_exc_i;
          sb_q[lidx].exccode     <= vlsu_ff_exc_i ? 6'd5 : 6'd0; // 5 = Load Access Fault
        end
        if (vlsu_ff_vl_valid_i) begin
          vl_q <= vlsu_ff_vl_i;
        end
        if (vlsu_ff_exc_i) begin
          ff_exc_cnt_q <= ff_exc_cnt_q + 64'd1;
        end
      end
      if (vlsu_st_done_valid_i) begin
        automatic logic [2:0] sidx = vlsu_st_done_cmd_id_i[2:0];
        if (sb_q[sidx].valid) begin
          sb_q[sidx].wr_mask     <= '0;
          sb_q[sidx].rd_mask     <= '0;
          sb_q[sidx].res_pending <= 1'b1;
          sb_q[sidx].exc         <= 1'b0;
          sb_q[sidx].exccode     <= 6'd0;
        end
      end
      if (valu_done_valid_i) begin
        automatic logic [2:0] vidx = valu_done_cmd_id_i[2:0];
        if (sb_q[vidx].valid) begin
          sb_q[vidx].wr_mask     <= '0;
          sb_q[vidx].rd_mask     <= '0;
          sb_q[vidx].res_pending <= 1'b1;
          sb_q[vidx].exc         <= 1'b0;
          sb_q[vidx].exccode     <= 6'd0;
        end
      end

      // 6) Local sequencer instruction execution (vset*, vstart CSR, vmv.x.s, vmv.s.x, VEXT, vl==0)
      if (local_issue_hs && !same_cyc_kill) begin
        automatic logic [XLEN-1:0] loc_res_val = '0;
        if (is_rvv_vset)             loc_res_val = {{(XLEN-VL_W){1'b0}}, vset_next_vl};
        else if (is_rvv_csr_vstart)  loc_res_val = csr_old_vstart;
        else if (is_rvv_csr_ro)      loc_res_val = csr_ro_rdata;
        else                         loc_res_val = '0; // vmv.x.s and VEXT: see 1)

        if (same_cyc_commit) begin
          // 0-cycle fast path when host commits on issue cycle
          seq_res_valid_q  <= 1'b1;
          seq_res_rd_q     <= rd_idx;
          seq_res_we_q     <= dec_writeback;
          seq_res_id_q     <= host_issue_req_i.id;
          seq_res_hartid_q <= host_issue_req_i.hartid;
          seq_res_data_q   <= loc_res_val;

          if (is_rvv_vset) begin
            vtype_q  <= vset_next_vtype;
            vl_q     <= vset_next_vl;
            vstart_q <= 10'd0;
          end else if (is_rvv_csr_vstart) begin
            if (csr_do_write) begin
              vstart_q <= csr_next_vstart;
            end
          end else if (!is_leg_vext && !is_rvv_csr_ro) begin
            vstart_q <= 10'd0;
          end
        end else begin
          // Deferred commit path: buffer speculative local op until host_commit_valid_i
          loc_pend_valid_q        <= 1'b1;
          loc_pend_id_q           <= host_issue_req_i.id;
          loc_pend_hartid_q       <= host_issue_req_i.hartid;
          loc_pend_rd_q           <= rd_idx;
          loc_pend_we_q           <= dec_writeback;
          loc_pend_data_q         <= loc_res_val;
          loc_pend_is_vset_q      <= is_rvv_vset;
          loc_pend_vtype_q        <= vset_next_vtype;
          loc_pend_vl_q           <= vset_next_vl;
          loc_pend_is_vstart_wr_q <= is_rvv_csr_vstart && csr_do_write;
          loc_pend_vstart_q       <= csr_next_vstart;
          loc_pend_clr_vstart_q   <= !is_rvv_csr_vstart && !is_rvv_csr_ro && !is_leg_vext;
          loc_pend_is_vmv_sx_q    <= is_rvv_vmv_sx && (vl_q != 10'd0);
          loc_pend_vrf_vreg_q     <= rd_idx;
          loc_pend_vrf_be_q       <= vmv_sx_be;
          loc_pend_vrf_data_q     <= host_issue_req_i.rs0;
        end
      end

      // 7) VLSU or VALU dispatch scoreboard allocation (discard if same-cycle kill)
      if (vlsu_issue_hs || valu_issue_hs) begin
        if (!same_cyc_kill) begin
          sb_q[sb_free_idx].valid       <= 1'b1;
          sb_q[sb_free_idx].committed   <= same_cyc_commit;
          sb_q[sb_free_idx].clr_vstart  <= !is_leg_any;
          sb_q[sb_free_idx].is_store    <= vlsu_issue_hs ? dec_vlsu_uop.is_store : 1'b0;
          sb_q[sb_free_idx].is_ff       <= vlsu_issue_hs ? dec_vlsu_uop.is_ff    : 1'b0;
          sb_q[sb_free_idx].zero_hi     <= vlsu_issue_hs && dec_legacy_zero_hi;
          sb_q[sb_free_idx].zero_vreg   <= dec_vlsu_uop.vd_vs3;
          sb_q[sb_free_idx].res_pending <= 1'b0;
          sb_q[sb_free_idx].exc         <= 1'b0;
          sb_q[sb_free_idx].exccode     <= 6'd0;
          sb_q[sb_free_idx].wr_mask     <= dec_vrf_wr_mask;
          sb_q[sb_free_idx].rd_mask     <= dec_vrf_rd_mask;
          sb_q[sb_free_idx].host_id     <= host_issue_req_i.id;
          sb_q[sb_free_idx].host_hartid <= host_issue_req_i.hartid;
          if (same_cyc_commit && !is_leg_any) begin
            vstart_q <= 10'd0;
          end
        end
      end
    end
  end

endmodule
