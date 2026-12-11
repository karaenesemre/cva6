// Copyright 2026
//
// Licensed under the Solderpad Hardware Licence, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
// You may obtain a copy of the License at https://solderpad.org/licenses/
//
// Description: VLSU Top-Level (Phase 2A: Minimal Working Vector Load Slice)
//              - Preserves existing CUS_ADD / CUS_NOP / compressed instructions
//                via wrapped cvxif_example_coprocessor.
//              - Implements 8 x 512-bit (64 B = 8 x 64-bit) VRF (v0..v7).
//              - Implements two conflict-free custom-0 (opcode 7'b0001011)
//                32-bit CV-X-IF instructions:
//                  * VLD64 vd, (rs1):
//                      .insn r 0x0b, 0, vd, x0, rs1, x0
//                      funct7 = {4'b0000, vd[2:0]}, funct3 = 3'b000, rd = x0, rs2 = x0
//                      Issues 8 pipelined/outstanding 64-bit cacheable reads
//                      from rs1 + {0,8,..,56} to HPDcache VLSU requester port,
//                      collects responses out-of-order via tid into vrf[vd],
//                      and completes with result_valid (we = 0).
//                  * VEXT rd, vs1, imm3:
//                      .insn r 0x0b, imm3, (8 + vs1), rd, x0, x0
//                      funct7 = {4'b0001, vs1[2:0]}, funct3 = imm3[2:0], rs1 = x0, rs2 = x0
//                      Returns 64-bit element vrf[vs1][imm3] to scalar rd (we = 1).

module vlsu_top #(
    // CVXIF Types
    parameter int unsigned NrRgprPorts         = 2,
    parameter int unsigned XLEN                = 64,
    parameter int unsigned PLEN                = 56,
    parameter int unsigned DcacheIdWidth       = 4,
    parameter type         readregflags_t      = logic,
    parameter type         writeregflags_t     = logic,
    parameter type         id_t                = logic,
    parameter type         hartid_t            = logic,
    parameter type         x_compressed_req_t  = logic,
    parameter type         x_compressed_resp_t = logic,
    parameter type         x_issue_req_t       = logic,
    parameter type         x_issue_resp_t      = logic,
    parameter type         x_register_t        = logic,
    parameter type         x_commit_t          = logic,
    parameter type         x_result_t          = logic,
    parameter type         cvxif_req_t         = logic,
    parameter type         cvxif_resp_t        = logic
) (
    input  logic                     clk_i,
    input  logic                     rst_ni,
    // CV-X-IF interface
    input  cvxif_req_t               cvxif_req_i,
    output cvxif_resp_t              cvxif_resp_o,
    // Direct physically-indexed HPDcache requester port
    output logic                     vlsu_dcache_req_valid_o,
    input  logic                     vlsu_dcache_req_ready_i,
    output logic [PLEN-1:0]          vlsu_dcache_req_paddr_o,
    output logic [DcacheIdWidth-1:0] vlsu_dcache_req_tid_o,
    output logic [2:0]               vlsu_dcache_req_size_o,
    output logic [XLEN/8-1:0]        vlsu_dcache_req_be_o,
    output logic                     vlsu_dcache_req_cacheable_o,
    output logic                     vlsu_dcache_req_bufferable_o,
    input  logic                     vlsu_dcache_rsp_valid_i,
    input  logic [XLEN-1:0]          vlsu_dcache_rsp_rdata_i,
    input  logic [DcacheIdWidth-1:0] vlsu_dcache_rsp_tid_i,
    input  logic                     vlsu_dcache_rsp_error_i,
    input  logic                     vlsu_dcache_rsp_aborted_i
);

  localparam logic [6:0] OPCODE_CUSTOM0 = 7'b0001011;

  // ---------------------------------------------------------------------------
  // 1. Instruction decode for VLD64 and VEXT (custom-0, conflict-free)
  // ---------------------------------------------------------------------------
  logic [31:0] issue_instr;
  logic        is_vld64;
  logic        is_vext;
  logic        is_vlsu_instr;
  logic [2:0]  instr_vreg;
  logic [2:0]  instr_imm3;
  logic [4:0]  instr_rd;

  assign issue_instr   = cvxif_req_i.issue_req.instr;
  assign instr_vreg    = issue_instr[27:25];
  assign instr_imm3    = issue_instr[14:12];
  assign instr_rd      = issue_instr[11:7];

  // VLD64 vd, (rs1): opcode=custom-0, funct3=0, rd=x0, rs2=x0, funct7[6:3]=4'b0000
  assign is_vld64 = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                 && (issue_instr[14:12] == 3'b000)
                 && (issue_instr[11:7]  == 5'b00000)
                 && (issue_instr[24:20] == 5'b00000)
                 && (issue_instr[31:28] == 4'b0000);

  // VEXT rd, vs1, imm3: opcode=custom-0, rs1=x0, rs2=x0, funct7[6:3]=4'b0001
  assign is_vext  = (issue_instr[6:0]   == OPCODE_CUSTOM0)
                 && (issue_instr[19:15] == 5'b00000)
                 && (issue_instr[24:20] == 5'b00000)
                 && (issue_instr[31:28] == 4'b0001);

  assign is_vlsu_instr = is_vld64 || is_vext;

  // ---------------------------------------------------------------------------
  // 2. Existing CV-X-IF example coprocessor (CUS_ADD / CUS_NOP / compressed)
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
  // 4. VLD64 Pipelined MUM Engine & VEXT Response Buffer
  // ---------------------------------------------------------------------------
  typedef enum logic {
    VLD_IDLE   = 1'b0,
    VLD_ACTIVE = 1'b1
  } vld_state_e;

  vld_state_e        vld_state_q;
  logic [PLEN-1:0]   vld_base_addr_q;
  logic [2:0]        vld_vd_q;
  id_t               vld_id_q;
  hartid_t           vld_hartid_q;
  logic [3:0]        vld_issue_cnt_q;
  logic [7:0]        vld_resp_mask_q;

  // Pending CV-X-IF completion for VLD64 (we = 0)
  logic              vld_res_valid_q;
  id_t               vld_res_id_q;
  hartid_t           vld_res_hartid_q;

  // Pending CV-X-IF completion for VEXT (we = 1)
  logic              vext_valid_q;
  logic [XLEN-1:0]   vext_data_q;
  logic [4:0]        vext_rd_q;
  id_t               vext_id_q;
  hartid_t           vext_hartid_q;

  logic              vld_can_accept;
  logic              vext_can_accept;
  logic              vld_issue_hs;
  logic              vext_issue_hs;

  assign vld_can_accept  = (vld_state_q == VLD_IDLE) && !vld_res_valid_q;
  assign vext_can_accept = (vld_state_q == VLD_IDLE) && !vext_valid_q;

  // Result channel arbitration: copro_alu (1-cycle non-stalling) > VLD64 > VEXT
  logic use_copro_res;
  logic use_vld_res;
  logic use_vext_res;

  assign use_copro_res = copro_cvxif_resp.result_valid;
  assign use_vld_res   = !use_copro_res && vld_res_valid_q;
  assign use_vext_res  = !use_copro_res && !vld_res_valid_q && vext_valid_q;

  // ---------------------------------------------------------------------------
  // 5. CV-X-IF Response Multiplexing
  // ---------------------------------------------------------------------------
  always_comb begin
    // Compressed channel always handled by wrapped coprocessor
    cvxif_resp_o.compressed_ready = copro_cvxif_resp.compressed_ready;
    cvxif_resp_o.compressed_resp  = copro_cvxif_resp.compressed_resp;

    // Issue & Register channel
    if (cvxif_req_i.issue_valid && is_vld64) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = '0;
      cvxif_resp_o.issue_resp.register_read = readregflags_t'(1); // rs1 valid required
      cvxif_resp_o.issue_ready              = vld_can_accept && cvxif_req_i.register.rs_valid[0];
      cvxif_resp_o.register_ready           = cvxif_resp_o.issue_ready;
    end else if (cvxif_req_i.issue_valid && is_vext) begin
      cvxif_resp_o.issue_resp.accept        = 1'b1;
      cvxif_resp_o.issue_resp.writeback     = writeregflags_t'(1); // writeback to scalar rd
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
    end else if (use_vld_res) begin
      cvxif_resp_o.result_valid  = 1'b1;
      cvxif_resp_o.result.hartid = vld_res_hartid_q;
      cvxif_resp_o.result.id     = vld_res_id_q;
      cvxif_resp_o.result.data   = '0;
      cvxif_resp_o.result.rd     = 5'd0;
      cvxif_resp_o.result.we     = '0;
    end else if (use_vext_res) begin
      cvxif_resp_o.result_valid  = 1'b1;
      cvxif_resp_o.result.hartid = vext_hartid_q;
      cvxif_resp_o.result.id     = vext_id_q;
      cvxif_resp_o.result.data   = vext_data_q;
      cvxif_resp_o.result.rd     = vext_rd_q;
      cvxif_resp_o.result.we     = writeregflags_t'(1);
    end else begin
      cvxif_resp_o.result_valid = 1'b0;
      cvxif_resp_o.result       = '0;
    end
  end

  assign vld_issue_hs  = cvxif_req_i.issue_valid && is_vld64 && cvxif_resp_o.issue_ready;
  assign vext_issue_hs = cvxif_req_i.issue_valid && is_vext  && cvxif_resp_o.issue_ready;

  // ---------------------------------------------------------------------------
  // 6. HPDcache VLSU Requester Outputs (8 pipelined 64-bit cacheable reads)
  //    Issue even lanes (0,2,4,6 -> +0,+16,+32,+48) first so all 4 distinct
  //    16 B cache lines allocate MSHRs back-to-back without RTAB bubbles from
  //    odd-word secondary hits, then issue odd lanes (1,3,5,7 -> +8,+24,+40,+56).
  // ---------------------------------------------------------------------------
  logic [2:0] req_lane;
  assign req_lane                     = {vld_issue_cnt_q[1:0], vld_issue_cnt_q[2]};
  assign vlsu_dcache_req_valid_o      = (vld_state_q == VLD_ACTIVE) && (vld_issue_cnt_q < 4'd8);
  assign vlsu_dcache_req_paddr_o      = vld_base_addr_q + {{(PLEN-6){1'b0}}, req_lane, 3'b000};
  assign vlsu_dcache_req_tid_o        = DcacheIdWidth'(req_lane);
  assign vlsu_dcache_req_size_o       = 3'd3; // 8 bytes (64-bit)
  assign vlsu_dcache_req_be_o         = {(XLEN/8){1'b1}};
  assign vlsu_dcache_req_cacheable_o  = 1'b1;
  assign vlsu_dcache_req_bufferable_o = 1'b1;

  // ---------------------------------------------------------------------------
  // 7. Sequential Control, VRF Writes & MUM Response Collection
  // ---------------------------------------------------------------------------
  logic [2:0] rsp_lane;
  logic [7:0] vld_resp_mask_next;
  logic       vlsu_rsp_valid_ok;

  assign rsp_lane           = vlsu_dcache_rsp_tid_i[2:0];
  assign vlsu_rsp_valid_ok  = (vld_state_q == VLD_ACTIVE) && vlsu_dcache_rsp_valid_i && !vlsu_dcache_rsp_aborted_i;
  assign vld_resp_mask_next = vld_resp_mask_q | (8'd1 << rsp_lane);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vrf_q            <= '0;
      vld_state_q      <= VLD_IDLE;
      vld_base_addr_q  <= '0;
      vld_vd_q         <= 3'd0;
      vld_id_q         <= '0;
      vld_hartid_q     <= '0;
      vld_issue_cnt_q  <= 4'd0;
      vld_resp_mask_q  <= 8'h00;
      vld_res_valid_q  <= 1'b0;
      vld_res_id_q     <= '0;
      vld_res_hartid_q <= '0;
      vext_valid_q     <= 1'b0;
      vext_data_q      <= '0;
      vext_rd_q        <= 5'd0;
      vext_id_q        <= '0;
      vext_hartid_q    <= '0;
    end else begin
      // Clear pending CV-X-IF results on handshake
      if (use_vld_res && cvxif_req_i.result_ready) begin
        vld_res_valid_q <= 1'b0;
      end
      if (use_vext_res && cvxif_req_i.result_ready) begin
        vext_valid_q <= 1'b0;
      end

      // Accept VEXT: read VRF lane into 1-cycle response register
      if (vext_issue_hs) begin
        vext_valid_q  <= 1'b1;
        vext_data_q   <= vrf_q[instr_vreg][instr_imm3];
        vext_rd_q     <= instr_rd;
        vext_id_q     <= cvxif_req_i.issue_req.id;
        vext_hartid_q <= cvxif_req_i.issue_req.hartid;
      end

      // VLD64 state machine (pipelined request issue + concurrent OoO response collect)
      unique case (vld_state_q)
        VLD_IDLE: begin
          if (vld_issue_hs) begin
            vld_state_q     <= VLD_ACTIVE;
            vld_base_addr_q <= cvxif_req_i.register.rs[0][PLEN-1:0];
            vld_vd_q        <= instr_vreg;
            vld_id_q        <= cvxif_req_i.issue_req.id;
            vld_hartid_q    <= cvxif_req_i.issue_req.hartid;
            vld_issue_cnt_q <= 4'd0;
            vld_resp_mask_q <= 8'h00;
          end
        end

        VLD_ACTIVE: begin
          if (vlsu_dcache_req_valid_o && vlsu_dcache_req_ready_i) begin
            vld_issue_cnt_q <= vld_issue_cnt_q + 4'd1;
          end

          if (vlsu_rsp_valid_ok) begin
            vrf_q[vld_vd_q][rsp_lane] <= vlsu_dcache_rsp_rdata_i;
            vld_resp_mask_q           <= vld_resp_mask_next;
            if (vld_resp_mask_next == 8'hFF) begin
              vld_state_q      <= VLD_IDLE;
              vld_res_valid_q  <= 1'b1;
              vld_res_id_q     <= vld_id_q;
              vld_res_hartid_q <= vld_hartid_q;
            end
          end
        end

        default: begin
          vld_state_q <= VLD_IDLE;
        end
      endcase
    end
  end

endmodule
