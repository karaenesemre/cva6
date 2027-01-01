// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Shared RVV 1.0 VPU / VLSU Package (Phase 2D)
//              Defines VLEN=512, ELEN=64, VLENB=64 parameters, vtype_t,
//              vlsu_mode_e, eew_e, decoded vlsu_uop_t, and skeleton valu_uop_t.

package vpu_pkg;

  localparam int unsigned VLEN          = 512;
  localparam int unsigned ELEN          = 64;
  localparam int unsigned VLENB         = VLEN / 8; // 64 bytes per vector register
  localparam int unsigned NUM_VREGS     = 32;
  localparam int unsigned DLEN          = 64;       // VALU datapath width per cycle (64, 128 or 256)
  localparam int unsigned DLENB         = DLEN / 8;
  localparam int unsigned DWORD_W       = $clog2(VLEN / DLEN);
  localparam int unsigned VL_W          = 10;       // holds 0..512 (VLMAX for e8,m8)
  localparam int unsigned VLSU_CMD_ID_W = 4;        // up to 16 internal cmd IDs
  localparam int unsigned VLSU_WR_PORTS = 2;        // 64-bit VRF write ports of vlsu_core
  localparam int unsigned PLEN_MAX      = 56;

  typedef enum logic [2:0] {
    VLSU_UNIT      = 3'd0,
    VLSU_STRIDED   = 3'd1,
    VLSU_IDX_UNORD = 3'd2,
    VLSU_IDX_ORD   = 3'd3,
    VLSU_MASK      = 3'd4,
    VLSU_WHOLE     = 3'd5
  } vlsu_mode_e;

  typedef enum logic [1:0] {
    EEW_8  = 2'd0,
    EEW_16 = 2'd1,
    EEW_32 = 2'd2,
    EEW_64 = 2'd3
  } eew_e;

  typedef struct packed {
    logic       vill;
    logic       vma;
    logic       vta;
    logic [2:0] vsew;
    logic [2:0] vlmul;
  } vtype_t;

  // Decoded micro-op dispatched from vpu_sequencer -> vlsu_core
  // (vlsu_core NEVER decodes raw 32-bit RISC-V opcodes/bitfields)
  typedef struct packed {
    logic                     is_store;
    vlsu_mode_e               mode;
    eew_e                     eew;
    eew_e                     idx_eew;
    logic                     is_ordered;     // 1 = indexed-ordered (vloxei/vsoxei/vloxseg/vsoxseg)
    logic [2:0]               nf;             // 0..7 (NFIELDS = nf + 1, 1..8)
    logic [3:0]               regs_per_field; // 1, 2, 4, or 8 (max(EMUL, 1))
    logic [VL_W-1:0]          vl;             // effective element count (evl, 0..512)
    logic [VL_W-1:0]          vstart;         // starting element index
    logic                     vm;             // 1 = unmasked, 0 = masked by v0.t
    logic                     is_ff;          // fault-only-first flag (vle*ff.v / vlseg*ff.v)
    logic [PLEN_MAX-1:0]      base_addr;      // physical base address
    logic [63:0]              stride;         // signed 64-bit byte stride
    logic [4:0]               vd_vs3;         // base dest (load) or data src (store) reg
    logic [4:0]               vs2;            // index register group (for indexed ops)
    logic [NUM_VREGS-1:0]     vreg_mask;      // VRF register group bitmask (wr for load, rd for store)
    logic [VLSU_CMD_ID_W-1:0] cmd_id;         // sequencer-assigned internal ID
    logic [7:0]               host_id;        // host transaction ID
  } vlsu_uop_t;

  // 64-bit word of the VRF. It is in bank (vreg + word) mod 4 and row {vreg, word[2]} of that bank.
  typedef struct packed {
    logic [4:0] vreg;
    logic [2:0] word;
  } vrf_word_t;

  function automatic logic [1:0] vrf_bank(input vrf_word_t w);
    return w.vreg[1:0] + w.word[1:0];
  endfunction

  function automatic logic [5:0] vrf_row(input vrf_word_t w);
    return {w.vreg, w.word[2]};
  endfunction

  // DLEN-bit word of the VRF, the unit of the VALU
  typedef struct packed {
    logic [4:0]         vreg;
    logic [DWORD_W-1:0] word;
  } vrf_dword_t;

  // Notification that an op is finished with one DLEN-bit word of its destination
  typedef struct packed {
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
    vrf_dword_t               dst;
  } vrf_wr_note_t;

  // Vector ALU operation & source mode enums (Phase 3A + Phase 4)
  typedef enum logic [3:0] {
    VALU_ADD    = 4'd0,
    VALU_SUB    = 4'd1,
    VALU_MUL    = 4'd2,
    VALU_MACC   = 4'd3,
    VALU_SRL    = 4'd4,
    VALU_SLL    = 4'd5,
    VALU_AND    = 4'd6,
    VALU_OR     = 4'd7,
    VALU_MV     = 4'd8,
    VALU_REDSUM = 4'd9
  } valu_op_e;

  typedef enum logic [1:0] {
    VALU_SRC_VV = 2'd0,
    VALU_SRC_VX = 2'd1,
    VALU_SRC_VI = 2'd2
  } valu_src_e;

  // Decoded micro-op for Vector ALU (VALU) dispatch from vpu_sequencer
  typedef struct packed {
    valu_op_e                 op;
    valu_src_e                src_mode;
    eew_e                     sew;
    logic [3:0]               nregs;       // 1, 2, 4, or 8
    logic                     vm;          // 1 = unmasked, 0 = masked by v0.t
    logic [4:0]               vd;
    logic [4:0]               vs1;
    logic [4:0]               vs2;
    logic [4:0]               imm5;        // raw 5-bit immediate (simm5 or uimm5)
    logic [63:0]              rs1_data;
    logic [VL_W-1:0]          vl;
    logic [VL_W-1:0]          vstart;
    logic [VLSU_CMD_ID_W-1:0] cmd_id;
    logic [7:0]               host_id;
  } valu_uop_t;

  function automatic logic [3:0] eew_to_bytes(input eew_e eew);
    unique case (eew)
      EEW_8:   return 4'd1;
      EEW_16:  return 4'd2;
      EEW_32:  return 4'd4;
      EEW_64:  return 4'd8;
      default: return 4'd1;
    endcase
  endfunction

  function automatic logic [7:0] nbytes_to_mask(input logic [3:0] nbytes);
    unique case (nbytes)
      4'd1:    return 8'b0000_0001;
      4'd2:    return 8'b0000_0011;
      4'd3:    return 8'b0000_0111;
      4'd4:    return 8'b0000_1111;
      4'd5:    return 8'b0001_1111;
      4'd6:    return 8'b0011_1111;
      4'd7:    return 8'b0111_1111;
      4'd8:    return 8'b1111_1111;
      default: return 8'b0000_0000;
    endcase
  endfunction

endpackage
