// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Independent check of the private vL1D in the SoC simulator: while no write of the core is on its way to memory, every
// valid line has to be equal to the DRAM array. It looks at one set per cycle, so a line that stays stale for 64
// quiet cycles is always found, no matter whether the program ever reads it.
//
// Verification only. Add this file to VFLAGS of build_sim.sh (vl1d backend). `bad` has to be 0 at the end of the log.
// +vl1d_snoop_off hides the scalar stores from the vL1D: programs that share lines must then report stale lines,
// which shows that the check works.

module vl1d_dram_check #(
    parameter int unsigned NUM_WORDS = 2**25
) (
    input logic clk_i,
    input logic rst_ni
);

`define VL1D_SOC  ariane_testharness.i_ariane
`define VL1D_CORE `VL1D_SOC.gen_cvxif.gen_COPRO_EXAMPLE.i_vlsu_top.gen_private_vl1d_axi_backend.i_vlsu_vl1d_axi_adapter.i_core
`define VL1D_DRAM ariane_testharness.i_sram.gen_cut[0].i_tc_sram_wrapper.i_tc_sram.sram

  localparam int unsigned WAYS   = 4;
  localparam int unsigned WCBS   = 4;
  localparam int unsigned WORD_W = $clog2(NUM_WORDS);
  localparam logic [63:0] BASE   = 64'h8000_0000;

  logic [5:0]            set_q;
  logic [WAYS-1:0][43:0] tag;
  logic [WCBS-1:0]       wcb_quiet;
  logic                  quiet;
  longint unsigned       quiet_cycles_q = 0, lines_q = 0, outside_q = 0, bad_q = 0;
  logic [63:0]           outside_addr_q = '0;  // last line seen outside the DRAM array

  for (genvar w = 0; w < WAYS; w++) begin : gen_way
    assign tag[w] = `VL1D_CORE.gen_tag_way[w].tag_ram[set_q];
  end
  // A free entry, or an open one: its data is not in memory yet, but then its line is not in the cache either
  for (genvar i = 0; i < WCBS; i++) begin : gen_wcb
    assign wcb_quiet[i] = (`VL1D_CORE.wcb_q[i].state == 3'd0) || (`VL1D_CORE.wcb_q[i].state == 3'd1);
  end
  assign quiet = `VL1D_SOC.host_stbuf_empty && !`VL1D_SOC.dcache_snoop_st_valid && (`VL1D_CORE.uc_st_state_q == 3'd0) && (&wcb_quiet);

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      set_q <= '0;
    end else begin
      set_q <= set_q + 6'd1;
      if (quiet) begin
        quiet_cycles_q <= quiet_cycles_q + 1;
        for (int w = 0; w < WAYS; w++) begin
          automatic logic [63:0] addr = 64'({tag[w], set_q, 6'd0});
          if (`VL1D_CORE.valid_q[set_q][w] && ((addr < BASE) || (addr >= BASE + 64'(NUM_WORDS) * 8))) begin
            outside_q      <= outside_q + 1;  // nothing to compare with
            outside_addr_q <= addr;
          end else if (`VL1D_CORE.valid_q[set_q][w]) begin
            lines_q <= lines_q + 1;
            for (int k = 0; k < 8; k++) begin
              if (`VL1D_CORE.data_ram[{set_q, 2'(w)}][64*k +: 64] !== `VL1D_DRAM[WORD_W'({addr[63:6], 3'(k)})]) begin
                bad_q <= bad_q + 1;
                if (bad_q < 4) $display("[vl1d_dram] STALE t=%0t set=%0d way=%0d addr=%h", $time, set_q, w, {addr[63:6], 3'(k), 3'd0});
              end
            end
          end
        end
      end
    end
  end

  // At a clock edge: Verilator undoes a force that is given in an initial block
  always_ff @(posedge clk_i) if (!rst_ni && $test$plusargs("vl1d_snoop_off")) force `VL1D_CORE.snoop_fire = 1'b0;

  final $display("[vl1d_dram] quiet_cycles=%0d lines_checked=%0d bad=%0d outside=%0d last_outside=%h", quiet_cycles_q, lines_q, bad_q,
                 outside_q, outside_addr_q);

`undef VL1D_SOC
`undef VL1D_CORE
`undef VL1D_DRAM

endmodule

bind ariane_testharness vl1d_dram_check #(.NUM_WORDS(NUM_WORDS)) i_vl1d_dram_check (.clk_i(clk_i), .rst_ni(ndmreset_n));
