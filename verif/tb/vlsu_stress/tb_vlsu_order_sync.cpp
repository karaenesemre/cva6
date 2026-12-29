// Copyright 2026
// Standalone Verification Check for vpu_portable_top ENABLE_HOST_ORDER_SYNC=1:
//   1. Holding host_stbuf_empty_i=0 cleanly stalls vector load memory requests (0 reads issued).
//   2. Releasing host_stbuf_empty_i=1 unblocks vector loads and completes bit-exactly with 0 errors.
//   3. A committed vector store issues 0 writes while host_stbuf_empty_i=0 (it must not overtake an
//      older scalar store) and all of them after the release. vlsu_st_pending_o stays continuously 1
//      from dispatch until final write response retirement, vlsu_st_addr_valid_o / vlsu_st_addr_o
//      report exact store addresses, and writes already sent complete while host_stbuf_empty_i is 0
//      again and a younger vector load waits for release.

#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <vector>

#include "Vtb_vlsu_order_sync.h"
#include "verilated.h"

struct PendingRsp {
  bool     is_store;
  uint8_t  tid;
  uint64_t rdata;
  uint64_t deliver_cycle;
};

static constexpr uint64_t MEM_BASE = 0x80010000ULL;
static constexpr size_t   MEM_SIZE = 4096;
// CHECK 3 stores 4 x e32 = 16 aligned bytes: one request per 8-byte beat on the unit-stride fast path
static constexpr uint64_t EXP_STORE_REQS = 2;

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);
  auto top = std::make_unique<Vtb_vlsu_order_sync>();

  std::vector<uint8_t> mem(MEM_SIZE, 0);
  // Populate source buffer at MEM_BASE + 0x000 (4 x uint32 = 16 B)
  const uint32_t expected[4] = {0x11223344U, 0x55667788U, 0x99AABBCCU, 0xDDEEFF00U};
  for (int i = 0; i < 4; i++) {
    std::memcpy(&mem[i * 4], &expected[i], 4);
  }

  auto reset = [&]() {
    top->clk_i = 0;
    top->rst_ni = 0;
    top->host_issue_valid_i = 0;
    top->host_issue_instr_i = 0;
    top->host_issue_id_i = 0;
    top->host_issue_rs0_i = 0;
    top->host_issue_rs1_i = 0;
    top->host_issue_rs_valid_i = 0;
    top->host_commit_valid_i = 0;
    top->host_commit_id_i = 0;
    top->host_commit_kill_i = 0;
    top->host_result_ready_i = 1;
    top->mem_req_ready_i = 1;
    top->mem_rsp_valid_i = 0;
    top->mem_rsp_rdata_i = 0;
    top->mem_rsp_tid_i = 0;
    top->mem_rsp_error_i = 0;
    top->host_stbuf_empty_i = 1;
    top->dbg_vrf_vreg_i = 0;
    top->dbg_vrf_word_i = 0;
    for (int i = 0; i < 4; i++) {
      top->clk_i = 0; top->eval();
      top->clk_i = 1; top->eval();
    }
    top->rst_ni = 1;
    top->clk_i = 0; top->eval();
  };

  reset();

  uint64_t cycle = 0;
  std::vector<PendingRsp> pending;
  int errors = 0;
  uint64_t load_reqs_while_stalled = 0;
  uint64_t store_reqs_seen = 0;
  uint64_t store_reqs_while_stalled = 0;
  uint64_t st_addr_valid_matches = 0;
  bool st_pending_dropped_early = false;

  auto step_cycle = [&](uint64_t rd_lat, uint64_t wr_lat, bool expect_st_pending = false) {
    // Drive due memory response (at most 1 per cycle)
    int due_idx = -1;
    for (size_t i = 0; i < pending.size(); i++) {
      if (pending[i].deliver_cycle <= cycle) {
        due_idx = static_cast<int>(i);
        break;
      }
    }
    if (due_idx >= 0) {
      top->mem_rsp_valid_i = 1;
      top->mem_rsp_rdata_i = pending[due_idx].rdata;
      top->mem_rsp_tid_i   = pending[due_idx].tid;
      top->mem_rsp_error_i = 0;
    } else {
      top->mem_rsp_valid_i = 0;
      top->mem_rsp_rdata_i = 0;
      top->mem_rsp_tid_i   = 0;
      top->mem_rsp_error_i = 0;
    }

    top->clk_i = 0;
    top->eval();

    if (expect_st_pending && !top->vlsu_st_pending_o) {
      st_pending_dropped_early = true;
    }

    if (top->mem_req_valid_o && top->mem_req_ready_i) {
      uint64_t addr = top->mem_req_addr_o;
      uint64_t off  = (addr & ~7ULL) - MEM_BASE;
      if (top->mem_req_is_store_o) {
        store_reqs_seen++;
        if (!top->host_stbuf_empty_i) {
          store_reqs_while_stalled++;
        }
        if (top->vlsu_st_addr_valid_o && (top->vlsu_st_addr_o == addr)) {
          st_addr_valid_matches++;
        } else {
          std::cerr << "ERROR cycle=" << cycle << " vlsu_st_addr mismatch: valid="
                    << int(top->vlsu_st_addr_valid_o) << " st_addr=0x" << std::hex
                    << top->vlsu_st_addr_o << " req_addr=0x" << addr << std::dec << "\n";
          errors++;
        }
        uint8_t  be = top->mem_req_be_o;
        uint64_t wd = top->mem_req_wdata_o;
        for (int b = 0; b < 8; b++) {
          if ((be >> b) & 1) {
            mem[off + b] = static_cast<uint8_t>((wd >> (b * 8)) & 0xFF);
          }
        }
        pending.push_back({true, top->mem_req_tid_o, 0, cycle + wr_lat});
      } else {
        if (!top->host_stbuf_empty_i) {
          load_reqs_while_stalled++;
        }
        uint64_t rd = 0;
        for (int b = 0; b < 8; b++) {
          rd |= (static_cast<uint64_t>(mem[off + b]) << (b * 8));
        }
        pending.push_back({false, top->mem_req_tid_o, rd, cycle + rd_lat});
      }
    }

    top->clk_i = 1;
    top->eval();

    if (due_idx >= 0) {
      pending.erase(pending.begin() + due_idx);
    }
    cycle++;
  };

  auto issue_op = [&](uint32_t instr, uint8_t id, uint64_t rs0, bool same_cyc_commit) {
    top->host_issue_valid_i    = 1;
    top->host_issue_instr_i    = instr;
    top->host_issue_id_i       = id;
    top->host_issue_rs0_i      = rs0;
    top->host_issue_rs1_i      = 0;
    top->host_issue_rs_valid_i = 0b11;
    top->host_commit_valid_i   = same_cyc_commit ? 1 : 0;
    top->host_commit_id_i      = id;
    top->host_commit_kill_i    = 0;
    top->clk_i = 0; top->eval();
    if (!top->host_issue_ready_o || !top->host_issue_accept_o) {
      std::cerr << "ERROR: instruction 0x" << std::hex << instr << " not accepted!\n";
      errors++;
    }
    step_cycle(3, 8);
    top->host_issue_valid_i  = 0;
    top->host_commit_valid_i = 0;
  };

  // =========================================================================
  // CHECK 1: vsetivli x0, 4, e32, m1, ta, ma
  // =========================================================================
  issue_op(0xCD027057U, 1, 0, true);
  step_cycle(3, 8);

  // =========================================================================
  // CHECK 2: Hold host_stbuf_empty_i=0, issue vle32.v v1, (MEM_BASE+0x000)
  //          Verify 0 memory reads are issued during a 25-cycle stall window,
  //          then release host_stbuf_empty_i=1 and verify bit-exact completion.
  // =========================================================================
  top->host_stbuf_empty_i = 0;
  issue_op(0x0200E087U, 2, MEM_BASE, true);

  for (int k = 0; k < 25; k++) {
    step_cycle(3, 8);
  }
  if (load_reqs_while_stalled != 0) {
    std::cerr << "ERROR: issued " << load_reqs_while_stalled
              << " load reqs while host_stbuf_empty_i=0!\n";
    errors++;
  }
  if (!top->vlsu_busy_o) {
    std::cerr << "ERROR: vlsu_busy_o should still be 1 while load is stalled!\n";
    errors++;
  }

  // Release host_stbuf_empty_i=1 and drain load
  top->host_stbuf_empty_i = 1;
  bool got_ld_res = false;
  for (int k = 0; k < 40; k++) {
    top->clk_i = 0; top->eval();
    if (top->host_result_valid_o && top->host_result_id_o == 2) got_ld_res = true;
    step_cycle(3, 8);
    if (got_ld_res && !top->vlsu_busy_o) break;
  }
  if (!got_ld_res) {
    std::cerr << "ERROR: vle32.v did not complete after releasing host_stbuf_empty_i=1!\n";
    errors++;
  }

  // Verify VRF v1 contents bit-exactly
  top->dbg_vrf_vreg_i = 1;
  top->dbg_vrf_word_i = 0; top->eval();
  uint64_t v1_w0 = top->dbg_vrf_data_o;
  top->dbg_vrf_word_i = 1; top->eval();
  uint64_t v1_w1 = top->dbg_vrf_data_o;
  uint64_t exp_w0 = uint64_t(expected[0]) | (uint64_t(expected[1]) << 32);
  uint64_t exp_w1 = uint64_t(expected[2]) | (uint64_t(expected[3]) << 32);
  if (v1_w0 != exp_w0 || v1_w1 != exp_w1) {
    std::cerr << "ERROR: VRF v1 mismatch after order-sync release! got=(" << std::hex
              << v1_w0 << "," << v1_w1 << ") exp=(" << exp_w0 << "," << exp_w1 << ")\n";
    errors++;
  }

  // =========================================================================
  // CHECK 3: Issue vse32.v v1, (MEM_BASE+0x100) with DEFERRED commit + 8-cycle
  //          write response latency, first with host_stbuf_empty_i=0.
  //          Verify:
  //            - vlsu_st_pending_o == 1 from dispatch through deferred commit &
  //              all in-flight write responses until final store retirement.
  //            - No store beat issues while host_stbuf_empty_i == 0, committed or not;
  //              all of them issue after host_stbuf_empty_i == 1.
  //            - Beats already sent complete with host_stbuf_empty_i back at 0.
  //            - A younger vle32.v v2 issued during this window stalls until
  //              host_stbuf_empty_i == 1, then loads exact stored data.
  //            - vlsu_st_pending_o drops cleanly to 0 after store retires.
  // =========================================================================
  top->host_stbuf_empty_i = 0;
  issue_op(0x0200E0A7U, 3, MEM_BASE + 0x100ULL, false); // deferred commit

  // For 5 cycles before commit, vlsu_st_pending_o MUST stay 1
  for (int k = 0; k < 5; k++) {
    step_cycle(3, 8, /*expect_st_pending=*/true);
  }
  // Deliver deferred commit for store id=3
  top->host_commit_valid_i = 1;
  top->host_commit_id_i    = 3;
  top->host_commit_kill_i  = 0;
  step_cycle(3, 8, /*expect_st_pending=*/true);
  top->host_commit_valid_i = 0;

  // Issue younger vle32.v v2, (MEM_BASE+0x100) while store is in flight & host_stbuf_empty_i=0
  issue_op(0x0200E107U, 4, MEM_BASE + 0x100ULL, true);

  // The committed store must wait for the older scalar stores
  for (int k = 0; k < 25; k++) {
    step_cycle(3, 8, /*expect_st_pending=*/true);
  }
  if (store_reqs_while_stalled != 0) {
    std::cerr << "ERROR: vse32.v issued " << store_reqs_while_stalled
              << " writes while host_stbuf_empty_i=0!\n";
    errors++;
  }

  // Release until the last beat has left, then hold host_stbuf_empty_i=0 again
  top->host_stbuf_empty_i = 1;
  for (int k = 0; k < 40 && store_reqs_seen < EXP_STORE_REQS; k++) {
    step_cycle(3, 8, /*expect_st_pending=*/true);
  }
  top->host_stbuf_empty_i = 0;

  // Wait for store result id=3 while host_stbuf_empty_i is 0
  bool got_st_res = false;
  for (int k = 0; k < 80; k++) {
    top->clk_i = 0; top->eval();
    bool st_done_now = (top->host_result_valid_o && top->host_result_id_o == 3);
    if (st_done_now) got_st_res = true;
    // Before final store completes, vlsu_st_pending_o must remain 1 while pending stores exist
    bool expect_pend = (!got_st_res && (!pending.empty() || store_reqs_seen < EXP_STORE_REQS));
    step_cycle(3, 8, expect_pend);
    if (got_st_res) break;
  }
  // One extra cycle to ensure store SQ slot has fully retired -> vlsu_st_pending_o must drop to 0
  step_cycle(3, 8);
  top->clk_i = 0; top->eval();
  if (!got_st_res) {
    std::cerr << "ERROR: vse32.v did not complete after its writes were sent!\n";
    errors++;
  }
  if (st_pending_dropped_early) {
    std::cerr << "ERROR: vlsu_st_pending_o dropped to 0 while store was still queued/in-flight!\n";
    errors++;
  }
  if (top->vlsu_st_pending_o) {
    std::cerr << "ERROR: vlsu_st_pending_o remained 1 after all stores completed!\n";
    errors++;
  }
  if (store_reqs_seen != EXP_STORE_REQS || st_addr_valid_matches != EXP_STORE_REQS) {
    std::cerr << "ERROR: store_reqs_seen=" << store_reqs_seen
              << " st_addr_valid_matches=" << st_addr_valid_matches << " (expected " << EXP_STORE_REQS
              << "/" << EXP_STORE_REQS << ")\n";
    errors++;
  }
  if (load_reqs_while_stalled != 0) {
    std::cerr << "ERROR: younger vle32.v issued " << load_reqs_while_stalled
              << " reads while host_stbuf_empty_i=0!\n";
    errors++;
  }

  // Now release host_stbuf_empty_i=1 so younger vle32.v v2 completes and reads back stored data
  top->host_stbuf_empty_i = 1;
  bool got_ld2_res = false;
  for (int k = 0; k < 40; k++) {
    top->clk_i = 0; top->eval();
    if (top->host_result_valid_o && top->host_result_id_o == 4) got_ld2_res = true;
    step_cycle(3, 8);
    if (got_ld2_res && !top->vlsu_busy_o) break;
  }
  if (!got_ld2_res) {
    std::cerr << "ERROR: younger vle32.v v2 did not complete after release!\n";
    errors++;
  }

  top->dbg_vrf_vreg_i = 2;
  top->dbg_vrf_word_i = 0; top->eval();
  uint64_t v2_w0 = top->dbg_vrf_data_o;
  top->dbg_vrf_word_i = 1; top->eval();
  uint64_t v2_w1 = top->dbg_vrf_data_o;
  if (v2_w0 != exp_w0 || v2_w1 != exp_w1) {
    std::cerr << "ERROR: VRF v2 readback mismatch! got=(" << std::hex
              << v2_w0 << "," << v2_w1 << ") exp=(" << exp_w0 << "," << exp_w1 << ")\n";
    errors++;
  }

  // Verify stored memory bytes at MEM_BASE + 0x100
  for (int i = 0; i < 4; i++) {
    uint32_t obs = 0;
    std::memcpy(&obs, &mem[0x100 + i * 4], 4);
    if (obs != expected[i]) {
      std::cerr << "ERROR: stored mem[" << i << "] mismatch! got=0x" << std::hex << obs
                << " exp=0x" << expected[i] << std::dec << "\n";
      errors++;
    }
  }

  std::cout << "[VLSU_ORDER_SYNC] ENABLE_HOST_ORDER_SYNC=1 result="
            << (errors == 0 ? "PASS" : "FAIL")
            << " stalled_ld_reqs=" << load_reqs_while_stalled
            << " stalled_st_reqs=" << store_reqs_while_stalled
            << " store_reqs=" << store_reqs_seen
            << " st_addr_matches=" << st_addr_valid_matches
            << " st_pending_early_drop=" << (st_pending_dropped_early ? 1 : 0)
            << " errors=" << errors << "\n";

  top->final();
  return (errors == 0) ? 0 : 1;
}
