// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: Minimal Configurable-Latency Behavioral Integer VALU (Phase 3A)
//              - Consumes pre-decoded valu_uop_t micro-ops from vpu_sequencer.
//              - Supports SEW = 8/16/32/64, LMUL = mf8..m8 (nregs = 1/2/4/8),
//                v0.t masking (tail & inactive lanes undisturbed), and
//                configurable latency (VALU_LATENCY cycles + 1 reg/cycle for LMUL>1).
//              - Operations: vadd.{vv,vx,vi}, vsub.{vv,vx}, vmul.{vv,vx},
//                vmacc.{vv,vx}, vsrl.{vi,vx}, vsll.{vi,vx}, vand.{vv,vx},
//                vor.{vv,vx}, vmv.v.{v,x,i}.

module vpu_valu_behav
  import vpu_pkg::*;
#(
    parameter int unsigned VALU_LATENCY = 1
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,

    // Decoded micro-op dispatch from vpu_sequencer
    input  logic                     valu_disp_valid_i,
    output logic                     valu_disp_ready_o,
    input  valu_uop_t                valu_disp_uop_i,
    input  logic                     valu_disp_commit_i,
    input  logic                     valu_disp_kill_i,

    // Deferred host kill channel from vpu_sequencer
    input  logic                     valu_commit_valid_i,
    input  logic [VLSU_CMD_ID_W-1:0] valu_commit_cmd_id_i,
    input  logic                     valu_commit_kill_i,

    // Completion notification & busy status to vpu_sequencer / perf counters
    output logic                     valu_done_valid_o,
    output logic [VLSU_CMD_ID_W-1:0] valu_done_cmd_id_o,
    output logic                     valu_busy_o,

    // Shared VRF ports (rd0 = vs2, rd1 = vs1, rd2 = vd acc, wr = byte-granular vd)
    output logic [4:0]               vrf_rd0_vreg_o,
    input  logic [VLEN-1:0]          vrf_rd0_data_i,
    output logic [4:0]               vrf_rd1_vreg_o,
    input  logic [VLEN-1:0]          vrf_rd1_data_i,
    output logic [4:0]               vrf_rd2_vreg_o,
    input  logic [VLEN-1:0]          vrf_rd2_data_i,
    input  logic [VLEN-1:0]          v0_mask_i,

    output logic                     vrf_wr_en_o,
    output logic [4:0]               vrf_wr_vreg_o,
    output logic [VLENB-1:0]         vrf_wr_be_o,
    output logic [VLEN-1:0]          vrf_wr_data_o
);

  localparam int unsigned INIT_LAT = (VALU_LATENCY > 1) ? (VALU_LATENCY - 1) : 0;

  typedef enum logic {
    VALU_IDLE = 1'b0,
    VALU_EXEC = 1'b1
  } valu_state_e;

  valu_state_e state_q;
  valu_uop_t   uop_q;
  logic        committed_q;
  logic [2:0]  reg_idx_q;
  logic [7:0]  lat_cnt_q;

  assign valu_disp_ready_o = (state_q == VALU_IDLE);
  assign valu_busy_o       = (state_q == VALU_EXEC);

  // VRF combinational read addresses for current register slice in the LMUL group
  assign vrf_rd0_vreg_o = uop_q.vs2 + {2'b00, reg_idx_q};
  assign vrf_rd1_vreg_o = uop_q.vs1 + {2'b00, reg_idx_q};
  assign vrf_rd2_vreg_o = uop_q.vd  + {2'b00, reg_idx_q};

  logic cur_commit_hit;
  logic cur_killed;
  logic cur_committed;
  assign cur_commit_hit = (state_q == VALU_EXEC) && valu_commit_valid_i &&
                          (valu_commit_cmd_id_i == uop_q.cmd_id);
  assign cur_killed     = cur_commit_hit && valu_commit_kill_i;
  assign cur_committed  = committed_q || (cur_commit_hit && !valu_commit_kill_i);

  logic is_last_reg;
  assign is_last_reg = ({1'b0, reg_idx_q} + 4'd1 >= uop_q.nregs);

  // ---------------------------------------------------------------------------
  // Combinational 512-bit Lane ALU across SEW = 8 / 16 / 32 / 64
  // ---------------------------------------------------------------------------
  logic [VLENB-1:0] res_be;
  logic [VLEN-1:0]  res_data;

  function automatic logic [63:0] alu_op64(
      input valu_op_e    op,
      input eew_e        sew,
      input logic [63:0] a,
      input logic [63:0] b,
      input logic [63:0] acc
  );
    logic [5:0] shamt;
    unique case (sew)
      EEW_8:   shamt = {3'b000, b[2:0]};
      EEW_16:  shamt = {2'b00,  b[3:0]};
      EEW_32:  shamt = {1'b0,   b[4:0]};
      EEW_64:  shamt =          b[5:0];
      default: shamt = {3'b000, b[2:0]};
    endcase

    unique case (op)
      VALU_ADD:  return a + b;
      VALU_SUB:  return a - b;
      VALU_MUL:  return a * b;
      VALU_MACC: return acc + (a * b);
      VALU_SRL:  return a >> shamt;
      VALU_SLL:  return a << shamt;
      VALU_AND:  return a & b;
      VALU_OR:   return a | b;
      VALU_MV:   return b;
      default:   return 64'd0;
    endcase
  endfunction

  always_comb begin
    automatic logic [63:0]     imm_ext = ((uop_q.op == VALU_SLL) || (uop_q.op == VALU_SRL))
                                       ? {59'd0, uop_q.imm5}
                                       : {{59{uop_q.imm5[4]}}, uop_q.imm5};
    automatic logic [VL_W-1:0] elem_i  = '0;
    automatic logic            active  = 1'b0;
    automatic logic [63:0]     op_a    = 64'd0;
    automatic logic [63:0]     op_b    = 64'd0;
    automatic logic [63:0]     op_c    = 64'd0;
    automatic logic [63:0]     r       = 64'd0;

    res_be   = '0;
    res_data = '0;

    unique case (uop_q.sew)
      EEW_8: begin
        for (int k = 0; k < 64; k++) begin
          elem_i = {1'b0, reg_idx_q, 6'(k)};
          active = (elem_i >= uop_q.vstart) && (elem_i < uop_q.vl) &&
                   (uop_q.vm || v0_mask_i[elem_i[8:0]]);
          if (active) begin
            op_a = {56'd0, vrf_rd0_data_i[k*8 +: 8]};
            op_b = (uop_q.src_mode == VALU_SRC_VV) ? {56'd0, vrf_rd1_data_i[k*8 +: 8]}
                 : (uop_q.src_mode == VALU_SRC_VX) ? {56'd0, uop_q.rs1_data[7:0]}
                                                   : {56'd0, imm_ext[7:0]};
            op_c = {56'd0, vrf_rd2_data_i[k*8 +: 8]};
            r    = alu_op64(uop_q.op, EEW_8, op_a, op_b, op_c);
            res_be[k]            = 1'b1;
            res_data[k*8 +: 8]   = r[7:0];
          end
        end
      end

      EEW_16: begin
        for (int k = 0; k < 32; k++) begin
          elem_i = {2'b00, reg_idx_q, 5'(k)};
          active = (elem_i >= uop_q.vstart) && (elem_i < uop_q.vl) &&
                   (uop_q.vm || v0_mask_i[elem_i[8:0]]);
          if (active) begin
            op_a = {48'd0, vrf_rd0_data_i[k*16 +: 16]};
            op_b = (uop_q.src_mode == VALU_SRC_VV) ? {48'd0, vrf_rd1_data_i[k*16 +: 16]}
                 : (uop_q.src_mode == VALU_SRC_VX) ? {48'd0, uop_q.rs1_data[15:0]}
                                                   : {48'd0, imm_ext[15:0]};
            op_c = {48'd0, vrf_rd2_data_i[k*16 +: 16]};
            r    = alu_op64(uop_q.op, EEW_16, op_a, op_b, op_c);
            res_be[k*2 +: 2]     = 2'b11;
            res_data[k*16 +: 16] = r[15:0];
          end
        end
      end

      EEW_32: begin
        for (int k = 0; k < 16; k++) begin
          elem_i = {3'b000, reg_idx_q, 4'(k)};
          active = (elem_i >= uop_q.vstart) && (elem_i < uop_q.vl) &&
                   (uop_q.vm || v0_mask_i[elem_i[8:0]]);
          if (active) begin
            op_a = {32'd0, vrf_rd0_data_i[k*32 +: 32]};
            op_b = (uop_q.src_mode == VALU_SRC_VV) ? {32'd0, vrf_rd1_data_i[k*32 +: 32]}
                 : (uop_q.src_mode == VALU_SRC_VX) ? {32'd0, uop_q.rs1_data[31:0]}
                                                   : {32'd0, imm_ext[31:0]};
            op_c = {32'd0, vrf_rd2_data_i[k*32 +: 32]};
            r    = alu_op64(uop_q.op, EEW_32, op_a, op_b, op_c);
            res_be[k*4 +: 4]     = 4'b1111;
            res_data[k*32 +: 32] = r[31:0];
          end
        end
      end

      EEW_64: begin
        for (int k = 0; k < 8; k++) begin
          elem_i = {4'b0000, reg_idx_q, 3'(k)};
          active = (elem_i >= uop_q.vstart) && (elem_i < uop_q.vl) &&
                   (uop_q.vm || v0_mask_i[elem_i[8:0]]);
          if (active) begin
            op_a = vrf_rd0_data_i[k*64 +: 64];
            op_b = (uop_q.src_mode == VALU_SRC_VV) ? vrf_rd1_data_i[k*64 +: 64]
                 : (uop_q.src_mode == VALU_SRC_VX) ? uop_q.rs1_data
                                                   : imm_ext;
            op_c = vrf_rd2_data_i[k*64 +: 64];
            r    = alu_op64(uop_q.op, EEW_64, op_a, op_b, op_c);
            res_be[k*8 +: 8]     = 8'hFF;
            res_data[k*64 +: 64] = r;
          end
        end
      end

      default: begin
        res_be   = '0;
        res_data = '0;
      end
    endcase
  end

  logic fire_write;
  assign fire_write = (state_q == VALU_EXEC) && cur_committed && !cur_killed && (lat_cnt_q == 8'd0);

  assign vrf_wr_en_o        = fire_write;
  assign vrf_wr_vreg_o      = uop_q.vd + {2'b00, reg_idx_q};
  assign vrf_wr_be_o        = res_be;
  assign vrf_wr_data_o      = res_data;

  assign valu_done_valid_o  = fire_write && is_last_reg;
  assign valu_done_cmd_id_o = uop_q.cmd_id;

  // ---------------------------------------------------------------------------
  // Sequential Control
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      state_q     <= VALU_IDLE;
      uop_q       <= '0;
      committed_q <= 1'b0;
      reg_idx_q   <= 3'd0;
      lat_cnt_q   <= 8'd0;
    end else begin
      unique case (state_q)
        VALU_IDLE: begin
          if (valu_disp_valid_i && valu_disp_ready_o && !valu_disp_kill_i) begin
            state_q     <= VALU_EXEC;
            uop_q       <= valu_disp_uop_i;
            committed_q <= valu_disp_commit_i;
            reg_idx_q   <= 3'd0;
            lat_cnt_q   <= 8'(INIT_LAT);
          end
        end

        VALU_EXEC: begin
          if (cur_killed) begin
            state_q     <= VALU_IDLE;
            committed_q <= 1'b0;
            reg_idx_q   <= 3'd0;
            lat_cnt_q   <= 8'd0;
          end else begin
            if (cur_commit_hit && !valu_commit_kill_i) begin
              committed_q <= 1'b1;
            end
            if (lat_cnt_q != 8'd0) begin
              lat_cnt_q <= lat_cnt_q - 8'd1;
            end else if (cur_committed) begin
              if (is_last_reg) begin
                state_q     <= VALU_IDLE;
                committed_q <= 1'b0;
                reg_idx_q   <= 3'd0;
              end else begin
                reg_idx_q <= reg_idx_q + 3'd1;
              end
            end
          end
        end

        default: begin
          state_q <= VALU_IDLE;
        end
      endcase
    end
  end

endmodule
