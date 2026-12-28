// Copyright 2026
// Standalone Cycle-Accurate Stress Testbench for vlsu_top (RVV 1.0 VLSU + Sequencer + VRF + VALU)
//
// Features:
// - Zero-bubble back-to-back CV-X-IF instruction issuance from real assembled RVV 1.0 ELFs.
// - Deterministic-seed randomized dcache_req_ready=0 backpressure and variable 1..25 cycle
//   read latencies (with OoO TID response delivery) across multiple adversarial latency profiles.
// - Strict protocol assertions: invalid/unmapped address detection (vl=0 safety), illegal
//   instruction reject detection, TID reuse check, HPDcache BE-alignment check, and live WAR check.
// - Bit-exact full-state comparison of ALL memory bytes (including 64B pre/post guard bands)
//   and ALL 32 x 64B VRF registers (including tail elements) against independent Python RVV 1.0
//   golden reference outputs.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "Vtb_vlsu_stress_wrap.h"
#include "verilated.h"

struct ExpectedBeat {
  uint32_t elem_idx;
  uint64_t paddr;
  uint64_t word_addr;
  uint32_t be;  // exact byte enables of a contiguous store word, 0 = not checked
};

struct VecOp {
  uint32_t    seq_idx;
  uint64_t    pc;
  uint32_t    instr;
  uint64_t    rs1_val;
  uint64_t    rs2_val;
  uint8_t     rs1_valid;
  uint8_t     rs2_valid;
  uint8_t     expect_rd_wb;
  uint8_t     rd_idx;
  uint64_t    expect_rd_val;
  uint8_t     expect_zero_mem;
  uint8_t     expect_illegal;
  uint8_t     expect_ordered;
  uint8_t     is_store;
  uint8_t     expect_kill;
  uint32_t    kill_delay;
  uint8_t     expect_ff_exc;
  uint8_t     expect_ff_trunc;
  uint32_t    post_vl;
  uint32_t    post_vstart;
  std::vector<ExpectedBeat> exp_beats;
  std::string desc;
};

struct ActiveOrderedTrack {
  uint32_t    seq_idx = 0;
  uint64_t    pc = 0;
  uint32_t    instr = 0;
  uint8_t     expect_ordered = 0;
  uint8_t     is_store = 0;
  size_t      beat_idx = 0;
  std::vector<ExpectedBeat> exp_beats;
  std::string desc;
};

struct InflightOp {
  bool     active = false;
  uint32_t seq_idx = 0;
  uint64_t pc = 0;
  uint32_t instr = 0;
  uint64_t issue_cycle = 0;
  bool     committed = false;
  uint64_t commit_cycle = 0;
  uint8_t  expect_rd_wb = 0;
  uint8_t  rd_idx = 0;
  uint64_t expect_rd_val = 0;
  uint8_t  expect_zero_mem = 0;
  uint8_t  expect_ordered = 0;
  uint8_t  is_store = 0;
  bool     is_killed = false;
  uint8_t  expect_ff_exc = 0;
  uint8_t  expect_ff_trunc = 0;
  uint32_t post_vl = 0;
  uint32_t post_vstart = 0;
  bool     is_unordered_load = false;
  std::string desc;
};

struct PendingMemRsp {
  bool     is_store;
  uint8_t  tid;
  uint64_t paddr;
  uint64_t word_addr;
  uint64_t req_cycle;
  uint64_t deliver_cycle;
  uint64_t rdata_at_req;
  uint32_t trigger_seq;
  uint64_t trigger_pc;
  uint32_t trigger_instr;
  std::string trigger_desc;
  bool     has_ord_tag = false;
  uint32_t ord_seq_idx = 0;
  uint32_t ord_elem_idx = 0;
  bool     rsp_error = false;
};

struct MemWriteTrace {
  uint64_t cycle = 0;
  uint64_t pc = 0;
  uint32_t instr = 0;
  uint64_t paddr = 0;
  uint8_t  val = 0;
  std::string desc;
};

struct VrfWriteTrace {
  uint64_t cycle = 0;
  bool     from_valu = false;
  uint64_t pc = 0;
  uint32_t instr = 0;
  std::string desc;
};

static bool load_binary_file(const std::string &path, std::vector<uint8_t> &out) {
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  if (!f) return false;
  std::streamsize sz = f.tellg();
  f.seekg(0, std::ios::beg);
  out.resize(static_cast<size_t>(sz));
  return static_cast<bool>(f.read(reinterpret_cast<char *>(out.data()), sz));
}

static bool load_ops_file(const std::string &path, std::vector<VecOp> &ops) {
  std::ifstream f(path);
  if (!f) return false;
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    if (line[0] == 'B' && line.size() > 1 && line[1] == ' ') {
      std::istringstream bss(line.substr(2));
      uint32_t bseq = 0, belem = 0;
      std::string bpaddr_s;
      if (!(bss >> bseq >> belem >> bpaddr_s)) return false;
      if (ops.empty() || ops.back().seq_idx != bseq) return false;
      uint64_t bpaddr = std::stoull(bpaddr_s, nullptr, 16);
      uint32_t bbe = 0;
      bss >> bbe;
      ops.back().exp_beats.push_back({belem, bpaddr, bpaddr & ~7ULL, bbe});
      continue;
    }
    std::istringstream iss(line);
    VecOp op{};
    std::string pc_s, instr_s, rs1_s, rs2_s, exp_rd_s;
    unsigned r1v = 0, r2v = 0, wb = 0, rdi = 0, zmem = 0, ill = 0, ord = 0, is_st = 0;
    unsigned ekill = 0, kdel = 0, eff_exc = 0, eff_trunc = 0, pvl = 0, pvstart = 0;
    if (!(iss >> op.seq_idx >> pc_s >> instr_s >> rs1_s >> rs2_s >> r1v >> r2v >> wb >> rdi >> exp_rd_s
              >> zmem >> ill >> ord >> is_st >> ekill >> kdel >> eff_exc >> eff_trunc >> pvl >> pvstart)) {
      return false;
    }
    op.pc = std::stoull(pc_s, nullptr, 16);
    op.instr = static_cast<uint32_t>(std::stoul(instr_s, nullptr, 16));
    op.rs1_val = std::stoull(rs1_s, nullptr, 16);
    op.rs2_val = std::stoull(rs2_s, nullptr, 16);
    op.rs1_valid = static_cast<uint8_t>(r1v);
    op.rs2_valid = static_cast<uint8_t>(r2v);
    op.expect_rd_wb = static_cast<uint8_t>(wb);
    op.rd_idx = static_cast<uint8_t>(rdi);
    op.expect_rd_val = std::stoull(exp_rd_s, nullptr, 16);
    op.expect_zero_mem = static_cast<uint8_t>(zmem);
    op.expect_illegal = static_cast<uint8_t>(ill);
    op.expect_ordered = static_cast<uint8_t>(ord);
    op.is_store = static_cast<uint8_t>(is_st);
    op.expect_kill = static_cast<uint8_t>(ekill);
    op.kill_delay = kdel;
    op.expect_ff_exc = static_cast<uint8_t>(eff_exc);
    op.expect_ff_trunc = static_cast<uint8_t>(eff_trunc);
    op.post_vl = pvl;
    op.post_vstart = pvstart;
    std::getline(iss, op.desc);
    // Trim leading tabs/spaces
    size_t pos = op.desc.find_first_not_of(" \t");
    op.desc = (pos == std::string::npos) ? "" : op.desc.substr(pos);
    ops.push_back(op);
  }
  return true;
}

static void read_vrf_snapshot(Vtb_vlsu_stress_wrap *top, std::vector<uint8_t> &vrf_out) {
  vrf_out.assign(32 * 64, 0);
  for (uint8_t r = 0; r < 32; r++) {
    top->dbg_vrf_vreg_i = r;
    for (uint8_t w = 0; w < 8; w++) {
      top->dbg_vrf_word_i = w;
      top->eval();
      uint64_t val = top->dbg_vrf_data_o;
      for (int b = 0; b < 8; b++) {
        vrf_out[r * 64 + w * 8 + b] = static_cast<uint8_t>((val >> (b * 8)) & 0xFF);
      }
    }
  }
}

int main(int argc, char **argv) {
  Verilated::commandArgs(argc, argv);

  std::string ops_path, init_mem_path, gold_mem_path, gold_vrf_path;
  uint64_t mem_base = 0x80010000ULL;
  uint64_t fault_base = 0ULL;
  uint64_t fault_size = 0x400ULL;
  int64_t  exp_ff_trunc = -1;
  int64_t  exp_ff_exc = -1;
  bool     check_vstart = false;
  bool     check_vl_final = false;
  uint32_t seed = 101;
  int      profile = 0;
  int      commit_delay = 0;
  uint64_t max_cycles = 200000;
  std::string test_name = "unnamed";

  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--ops" && i + 1 < argc) ops_path = argv[++i];
    else if (a == "--init-mem" && i + 1 < argc) init_mem_path = argv[++i];
    else if (a == "--gold-mem" && i + 1 < argc) gold_mem_path = argv[++i];
    else if (a == "--gold-vrf" && i + 1 < argc) gold_vrf_path = argv[++i];
    else if (a == "--mem-base" && i + 1 < argc) mem_base = std::stoull(argv[++i], nullptr, 0);
    else if (a == "--fault-base" && i + 1 < argc) fault_base = std::stoull(argv[++i], nullptr, 0);
    else if (a == "--fault-size" && i + 1 < argc) fault_size = std::stoull(argv[++i], nullptr, 0);
    else if (a == "--exp-ff-trunc" && i + 1 < argc) exp_ff_trunc = std::stoll(argv[++i]);
    else if (a == "--exp-ff-exc" && i + 1 < argc) exp_ff_exc = std::stoll(argv[++i]);
    else if (a == "--check-vstart") check_vstart = true;
    else if (a == "--check-vl-final") check_vl_final = true;
    else if (a == "--seed" && i + 1 < argc) seed = static_cast<uint32_t>(std::stoul(argv[++i]));
    else if (a == "--profile" && i + 1 < argc) profile = std::stoi(argv[++i]);
    else if (a == "--commit-delay" && i + 1 < argc) commit_delay = std::stoi(argv[++i]);
    else if (a == "--max-cycles" && i + 1 < argc) max_cycles = std::stoull(argv[++i]);
    else if (a == "--name" && i + 1 < argc) test_name = argv[++i];
  }

  std::vector<VecOp> ops;
  std::vector<uint8_t> sim_mem, gold_mem, gold_vrf;
  if (!load_ops_file(ops_path, ops)) {
    std::cerr << "ERROR: Failed to load ops file: " << ops_path << "\n";
    return 2;
  }
  if (!load_binary_file(init_mem_path, sim_mem) ||
      !load_binary_file(gold_mem_path, gold_mem) ||
      !load_binary_file(gold_vrf_path, gold_vrf)) {
    std::cerr << "ERROR: Failed to load memory/VRF binary files\n";
    return 2;
  }
  if (sim_mem.size() != gold_mem.size() || gold_vrf.size() != 32 * 64) {
    std::cerr << "ERROR: Memory or VRF size mismatch\n";
    return 2;
  }

  const uint64_t mem_size = sim_mem.size();
  std::vector<MemWriteTrace> mem_wr_trace(mem_size);
  std::vector<VrfWriteTrace> vrf_byte_wr_trace(32 * 64);

  std::mt19937 rng(seed);
  auto next_read_latency = [&](uint64_t req_num) -> uint64_t {
    if (profile == 1) {
      // Bimodal adversarial: 50% very fast (1..2), 50% very slow (20..25)
      std::uniform_int_distribution<int> coin(0, 1);
      if (coin(rng) == 0) {
        std::uniform_int_distribution<int> fast(1, 2);
        return static_cast<uint64_t>(fast(rng));
      } else {
        std::uniform_int_distribution<int> slow(20, 25);
        return static_cast<uint64_t>(slow(rng));
      }
    } else if (profile == 2) {
      // Inverted/descending wave: earlier requests in each 32-req window are slow (18..25),
      // later requests are fast (1..4) — maximizes WAW/WAR/LMUL overlap races!
      uint64_t phase = req_num % 32;
      if (phase < 16) {
        std::uniform_int_distribution<int> slow(18, 25);
        return static_cast<uint64_t>(slow(rng));
      } else {
        std::uniform_int_distribution<int> fast(1, 4);
        return static_cast<uint64_t>(fast(rng));
      }
    } else {
      // Uniform full-range [1, 25] cycles
      std::uniform_int_distribution<int> uni(1, 25);
      return static_cast<uint64_t>(uni(rng));
    }
  };

  auto next_store_latency = [&](uint64_t req_num) -> uint64_t {
    if (profile == 1) {
      // Bimodal adversarial store response latency: 50% very fast (1..2), 50% very slow (20..25)
      std::uniform_int_distribution<int> coin(0, 1);
      if (coin(rng) == 0) {
        std::uniform_int_distribution<int> fast(1, 2);
        return static_cast<uint64_t>(fast(rng));
      } else {
        std::uniform_int_distribution<int> slow(20, 25);
        return static_cast<uint64_t>(slow(rng));
      }
    } else if (profile == 2) {
      // Inverted/descending wave: earlier store requests slow (18..25), later fast (1..4)
      uint64_t phase = req_num % 16;
      if (phase < 8) {
        std::uniform_int_distribution<int> slow(18, 25);
        return static_cast<uint64_t>(slow(rng));
      } else {
        std::uniform_int_distribution<int> fast(1, 4);
        return static_cast<uint64_t>(fast(rng));
      }
    } else {
      std::uniform_int_distribution<int> d(1, 15);
      return static_cast<uint64_t>(d(rng));
    }
  };

  int burst_stall_rem = 0;
  auto next_req_ready = [&]() -> bool {
    if (burst_stall_rem > 0) {
      burst_stall_rem--;
      return false;
    }
    std::uniform_int_distribution<int> pct(0, 99);
    int r = pct(rng);
    if (profile == 1) {
      // Bursty 50% stalls (1..4 cycle ready=0 bursts)
      if (r < 25) {
        std::uniform_int_distribution<int> blen(1, 3);
        burst_stall_rem = blen(rng);
        return false;
      }
      return (r >= 40);
    } else if (profile == 2) {
      return (r >= 40);  // 40% ready=0 backpressure
    } else {
      return (r >= 35);  // 35% ready=0 backpressure
    }
  };

  auto top = std::make_unique<Vtb_vlsu_stress_wrap>();

  // Reset DUT
  top->clk_i = 0;
  top->rst_ni = 0;
  top->xif_issue_valid_i = 0;
  top->xif_issue_instr_i = 0;
  top->xif_issue_id_i = 0;
  top->xif_issue_hartid_i = 0;
  top->xif_reg_valid_i = 0;
  top->xif_reg_rs0_i = 0;
  top->xif_reg_rs1_i = 0;
  top->xif_reg_rs_valid_i = 0;
  top->xif_commit_valid_i = 0;
  top->xif_commit_id_i = 0;
  top->xif_commit_hartid_i = 0;
  top->xif_commit_kill_i = 0;
  top->xif_result_ready_i = 1;
  top->dcache_req_ready_i = 0;
  top->dcache_rsp_valid_i = 0;
  top->dcache_rsp_rdata_i = 0;
  top->dcache_rsp_tid_i = 0;
  top->dcache_rsp_error_i = 0;
  top->dcache_rsp_aborted_i = 0;
  top->dbg_vrf_vreg_i = 0;
  top->dbg_vrf_word_i = 0;

  for (int i = 0; i < 6; i++) {
    top->clk_i = 0;
    top->eval();
    top->clk_i = 1;
    top->eval();
  }
  top->rst_ni = 1;
  top->clk_i = 0;
  top->eval();

  constexpr int NUM_XIF_IDS = 16;
  InflightOp inflight[NUM_XIF_IDS];
  std::deque<uint8_t> free_xif_ids;
  for (uint8_t id = 0; id < NUM_XIF_IDS; id++) free_xif_ids.push_back(id);

  std::vector<PendingMemRsp> pending_rsps;
  bool tid_busy[16] = {false};
  std::deque<ActiveOrderedTrack> store_op_queue;
  std::deque<ActiveOrderedTrack> ordered_load_queue;
  int active_unordered_loads = 0;
  uint64_t expected_total_store_beats = 0;
  bool has_any_killed_op = false;
  for (const auto &op : ops) {
    if (op.expect_kill) has_any_killed_op = true;
    if (op.is_store && !op.expect_illegal && !op.expect_kill) {
      expected_total_store_beats += op.exp_beats.size();
    }
  }
  auto in_fault_region = [&](uint64_t word_addr) -> bool {
    return (fault_base != 0ULL) && (word_addr >= fault_base) && ((word_addr + 8ULL) <= (fault_base + fault_size));
  };

  size_t   issue_ptr = 0;
  uint64_t cycle = 0;
  uint64_t total_mem_reads = 0;
  uint64_t total_mem_writes = 0;
  uint64_t total_ready0_stalls = 0;
  uint64_t min_rd_lat_seen = 999999;
  uint64_t max_rd_lat_seen = 0;
  int      drain_idle_cycles = 0;
  bool     protocol_fail = false;
  std::vector<std::string> fail_logs;

  auto record_fail = [&](const std::string &msg) {
    protocol_fail = true;
    fail_logs.push_back(msg);
  };

  auto last_issued_op = [&]() -> const VecOp * {
    if (issue_ptr == 0) return nullptr;
    return &ops[issue_ptr - 1];
  };

  while (cycle < max_cycles) {
    // 1. Drive memory response channel (pick one ready response, randomized OoO among ready)
    std::vector<size_t> ready_indices;
    for (size_t i = 0; i < pending_rsps.size(); i++) {
      if (pending_rsps[i].deliver_cycle <= cycle) {
        ready_indices.push_back(i);
      }
    }

    bool driving_rsp = false;
    PendingMemRsp chosen_rsp{};
    size_t chosen_pos = 0;
    if (!ready_indices.empty()) {
      std::uniform_int_distribution<size_t> pick(0, ready_indices.size() - 1);
      chosen_pos = ready_indices[pick(rng)];
      chosen_rsp = pending_rsps[chosen_pos];
      driving_rsp = true;

      uint64_t rdata = 0;
      if (chosen_rsp.rsp_error) {
        rdata = 0xDEADBEEFDEADBEEFULL;
      } else if (!chosen_rsp.is_store) {
        uint64_t off = chosen_rsp.word_addr - mem_base;
        for (int b = 0; b < 8; b++) {
          rdata |= (static_cast<uint64_t>(sim_mem[off + b]) << (b * 8));
        }
        if (rdata != chosen_rsp.rdata_at_req) {
          std::ostringstream oss;
          oss << "FAIL [WAR_DATA_CHANGE] cycle=" << cycle
              << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << chosen_rsp.trigger_pc
              << " instr=0x" << std::setw(8) << chosen_rsp.trigger_instr
              << " (" << chosen_rsp.trigger_desc << ")"
              << " addr=0x" << std::setw(14) << chosen_rsp.word_addr
              << " expected_hex=0x" << std::setw(16) << chosen_rsp.rdata_at_req
              << " observed_hex=0x" << std::setw(16) << rdata
              << " (word overwritten by younger store while older load TID=" << std::dec << int(chosen_rsp.tid)
              << " was inflight since cycle " << chosen_rsp.req_cycle << ")";
          record_fail(oss.str());
        }
      }
      top->dcache_rsp_valid_i = 1;
      top->dcache_rsp_rdata_i = rdata;
      top->dcache_rsp_tid_i = chosen_rsp.tid;
      top->dcache_rsp_error_i = chosen_rsp.rsp_error ? 1 : 0;
      top->dcache_rsp_aborted_i = 0;
    } else {
      top->dcache_rsp_valid_i = 0;
      top->dcache_rsp_rdata_i = 0;
      top->dcache_rsp_tid_i = 0;
      top->dcache_rsp_error_i = 0;
      top->dcache_rsp_aborted_i = 0;
    }

    // 2. Drive deterministic randomized ready=0 backpressure on dcache_req_ready_i
    bool req_ready = next_req_ready();
    top->dcache_req_ready_i = req_ready ? 1 : 0;

    // Check if an older inflight op has a scheduled deferred commit/kill ready this cycle
    int deferred_commit_id = -1;
    for (int id = 0; id < NUM_XIF_IDS; id++) {
      if (inflight[id].active && !inflight[id].committed && inflight[id].commit_cycle <= cycle) {
        deferred_commit_id = id;
        break;
      }
    }

    // 3. Drive CV-X-IF issue (zero-bubble back-to-back!)
    bool next_needs_same_cyc_commit = false;
    if (issue_ptr < ops.size()) {
      const VecOp &nop = ops[issue_ptr];
      if (!nop.expect_illegal) {
        next_needs_same_cyc_commit = (nop.expect_kill && nop.kill_delay == 0) ||
                                     (!nop.expect_kill && commit_delay == 0);
      }
    }
    bool try_issue = (issue_ptr < ops.size()) && !free_xif_ids.empty() &&
                     !(deferred_commit_id >= 0 && next_needs_same_cyc_commit);
    uint8_t cand_id = try_issue ? free_xif_ids.front() : 0;
    if (try_issue) {
      const VecOp &op = ops[issue_ptr];
      top->xif_issue_valid_i = 1;
      top->xif_issue_instr_i = op.instr;
      top->xif_issue_id_i = cand_id;
      top->xif_issue_hartid_i = 0;
      top->xif_reg_valid_i = 1;
      top->xif_reg_rs0_i = op.rs1_val;
      top->xif_reg_rs1_i = op.rs2_val;
      top->xif_reg_rs_valid_i = 0b11;
    } else {
      top->xif_issue_valid_i = 0;
      top->xif_issue_instr_i = 0;
      top->xif_issue_id_i = 0;
      top->xif_issue_hartid_i = 0;
      top->xif_reg_valid_i = 0;
      top->xif_reg_rs0_i = 0;
      top->xif_reg_rs1_i = 0;
      top->xif_reg_rs_valid_i = 0;
    }

    // First clear commit before initial combinational eval
    top->xif_commit_valid_i = 0;
    top->xif_commit_id_i = 0;
    top->xif_commit_hartid_i = 0;
    top->xif_commit_kill_i = 0;
    top->xif_result_ready_i = 1;

    top->clk_i = 0;
    top->eval();

    // Handle commit / kill channel
    bool same_cyc_kill_fired = false;
    bool same_cyc_commit_fired = false;
    if (deferred_commit_id >= 0) {
      top->xif_commit_valid_i = 1;
      top->xif_commit_id_i = static_cast<uint8_t>(deferred_commit_id);
      top->xif_commit_hartid_i = 0;
      top->xif_commit_kill_i = inflight[deferred_commit_id].is_killed ? 1 : 0;
      top->eval();
    } else if (try_issue && top->xif_issue_ready_o && top->xif_issue_accept_o) {
      const VecOp &op = ops[issue_ptr];
      if (op.expect_kill && op.kill_delay == 0) {
        top->xif_commit_valid_i = 1;
        top->xif_commit_id_i = cand_id;
        top->xif_commit_hartid_i = 0;
        top->xif_commit_kill_i = 1;
        same_cyc_kill_fired = true;
        top->eval();
      } else if (!op.expect_kill && commit_delay == 0) {
        top->xif_commit_valid_i = 1;
        top->xif_commit_id_i = cand_id;
        top->xif_commit_hartid_i = 0;
        top->xif_commit_kill_i = 0;
        same_cyc_commit_fired = true;
        top->eval();
      }
    }

    // 4. Sample DUT outputs BEFORE posedge
    bool issue_hs = try_issue && top->xif_issue_ready_o;
    bool issue_accept = (top->xif_issue_accept_o != 0);
    bool res_fire = (top->xif_result_valid_o != 0) && (top->xif_result_ready_i != 0);
    uint8_t  res_id   = top->xif_result_id_o;
    uint8_t  res_rd   = top->xif_result_rd_o;
    bool     res_we   = (top->xif_result_we_o != 0);
    uint64_t res_data = top->xif_result_data_o;
    bool     res_exc  = (top->xif_result_exc_o != 0);
    uint8_t  res_exccode = top->xif_result_exccode_o;

    bool     dreq_valid = (top->dcache_req_valid_o != 0);
    bool     dreq_we    = (top->dcache_req_we_o != 0);
    uint64_t dreq_paddr = top->dcache_req_paddr_o;
    uint8_t  dreq_tid   = top->dcache_req_tid_o;
    uint8_t  dreq_be    = top->dcache_req_be_o;
    uint64_t dreq_wdata = top->dcache_req_wdata_o;

    // Track per-byte VRF write activity (both VLSU scatter ports and VALU port) for exact diagnostics
    {
      const VecOp *lo = last_issued_op();
      uint64_t cur_pc = lo ? lo->pc : 0;
      uint32_t cur_in = lo ? lo->instr : 0;
      std::string cur_ds = lo ? lo->desc : "";
      uint8_t vlsu_en = top->dbg_vrf_vlsu_wr_en_o;
      if (vlsu_en) {
        uint64_t vregs = top->dbg_vrf_vlsu_wr_vreg_o;
        uint64_t boffs = top->dbg_vrf_vlsu_wr_boff_o;
        uint64_t bes   = top->dbg_vrf_vlsu_wr_be_o;
        for (int w = 0; w < 8; w++) {
          if ((vlsu_en >> w) & 1) {
            uint8_t vr = static_cast<uint8_t>((vregs >> (w * 5)) & 0x1F);
            uint8_t bo = static_cast<uint8_t>((boffs >> (w * 6)) & 0x3F);
            uint8_t be = static_cast<uint8_t>((bes   >> (w * 8)) & 0xFF);
            for (int b = 0; b < 8; b++) {
              if (((be >> b) & 1) && (bo + b < 64)) {
                vrf_byte_wr_trace[vr * 64 + bo + b] = {cycle, false, cur_pc, cur_in, cur_ds};
              }
            }
          }
        }
      }
      if (top->dbg_vrf_valu_wr_en_o) {
        uint8_t vr = top->dbg_vrf_valu_wr_vreg_o;
        uint64_t vbe = top->dbg_vrf_valu_wr_be_o;
        for (int b = 0; b < 64; b++) {
          if ((vbe >> b) & 1ULL) {
            vrf_byte_wr_trace[vr * 64 + b] = {cycle, true, cur_pc, cur_in, cur_ds};
          }
        }
      }
    }

    // Check backpressure count
    if (dreq_valid && !req_ready) {
      total_ready0_stalls++;
    }

    // Check invalid/out-of-bounds memory request (catches vl=0 bug immediately!)
    if (dreq_valid) {
      uint64_t word_addr = dreq_paddr & ~7ULL;
      bool in_valid_mem = (word_addr >= mem_base && (word_addr + 8) <= (mem_base + mem_size));
      bool in_fault_win = in_fault_region(word_addr);
      if (!in_valid_mem && !in_fault_win) {
        const VecOp *lo = last_issued_op();
        std::ostringstream oss;
        oss << "FAIL [INVALID_MEM_TXN] cycle=" << cycle
            << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << (lo ? lo->pc : 0)
            << " instr=0x" << std::setw(8) << (lo ? lo->instr : 0)
            << " (" << (lo ? lo->desc : "none") << ")"
            << " addr=0x" << std::setw(14) << dreq_paddr
            << " we=" << std::dec << int(dreq_we)
            << " expected_hex=NO_TXN observed_hex=0x" << std::hex << dreq_paddr;
        record_fail(oss.str());
        break;
      }
      // Check BE alignment for stores (same rule as HPDcache prop_core_req_be_align)
      if (dreq_we) {
        uint8_t boff = static_cast<uint8_t>(dreq_paddr & 7ULL);
        uint8_t aligned_be = static_cast<uint8_t>((dreq_be >> boff) << boff);
        if (aligned_be != dreq_be) {
          const VecOp *lo = last_issued_op();
          std::ostringstream oss;
          oss << "FAIL [UNALIGNED_BE] cycle=" << cycle
              << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << (lo ? lo->pc : 0)
              << " instr=0x" << std::setw(8) << (lo ? lo->instr : 0)
              << " addr=0x" << std::setw(14) << dreq_paddr
              << " expected_hex=0x" << std::setw(2) << int(aligned_be)
              << " observed_hex=0x" << std::setw(2) << int(dreq_be);
          record_fail(oss.str());
        }
      }
    }

    // Handle accepted memory request
    bool dreq_fire = dreq_valid && req_ready;
    if (dreq_fire) {
      uint64_t word_addr = dreq_paddr & ~7ULL;
      uint64_t off = word_addr - mem_base;
      const VecOp *lo = last_issued_op();

      if (tid_busy[dreq_tid] && !(driving_rsp && chosen_rsp.tid == dreq_tid)) {
        std::ostringstream oss;
        oss << "FAIL [DUPLICATE_INFLIGHT_TID] cycle=" << cycle
            << " tid=" << int(dreq_tid)
            << " addr=0x" << std::hex << dreq_paddr;
        record_fail(oss.str());
      }

      if (dreq_we) {
        bool is_fault_addr = in_fault_region(word_addr);
        // Check WAR: is any older load currently inflight on this exact 8B word?
        for (const auto &pr : pending_rsps) {
          if (!pr.is_store && pr.word_addr == word_addr &&
              !(driving_rsp && pr.tid == chosen_rsp.tid)) {
            std::ostringstream oss;
            oss << "FAIL [MEM_WAR_VIOLATION] cycle=" << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << (lo ? lo->pc : 0)
                << " instr=0x" << std::setw(8) << (lo ? lo->instr : 0)
                << " addr=0x" << std::setw(14) << dreq_paddr
                << " (store issued while older load TID=" << std::dec << int(pr.tid)
                << " to same 8B word is still inflight)";
            record_fail(oss.str());
          }
        }
        bool     ord_tag_valid = false;
        uint32_t ord_seq_tag = 0;
        uint32_t ord_elem_tag = 0;

        // Track in-order store queue & enforce strict element-order serialization for vsoxei*
        if (store_op_queue.empty()) {
          if (has_any_killed_op) {
            std::ostringstream oss;
            oss << "FAIL [KILLED_STORE_LEAKED] cycle=" << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << (lo ? lo->pc : 0)
                << " instr=0x" << std::setw(8) << (lo ? lo->instr : 0)
                << " addr=0x" << std::setw(14) << dreq_paddr
                << " (store write fired with no non-killed store expected)";
            record_fail(oss.str());
          }
        } else {
          ActiveOrderedTrack &st = store_op_queue.front();
          if (st.beat_idx < st.exp_beats.size()) {
            const ExpectedBeat &eb = st.exp_beats[st.beat_idx];
            if (st.expect_ordered) {
              if (dreq_paddr != eb.paddr) {
                std::ostringstream oss;
                oss << "FAIL [ORDERED_STORE_ORDER] cycle=" << cycle
                    << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << st.pc
                    << " instr=0x" << std::setw(8) << st.instr
                    << " (" << st.desc << ") elem=" << std::dec << eb.elem_idx
                    << " expected_addr=0x" << std::hex << eb.paddr
                    << " observed_addr=0x" << dreq_paddr;
                record_fail(oss.str());
              }
              for (const auto &pr : pending_rsps) {
                if (pr.is_store && pr.has_ord_tag && pr.ord_seq_idx == st.seq_idx &&
                    pr.ord_elem_idx != eb.elem_idx) {
                  std::ostringstream oss;
                  oss << "FAIL [ORDERED_STORE_OVERLAP] cycle=" << cycle
                      << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << st.pc
                      << " instr=0x" << std::setw(8) << st.instr
                      << " (" << st.desc << ") addr=0x" << std::setw(14) << dreq_paddr
                      << " elem=" << std::dec << eb.elem_idx
                      << " issued while earlier elem=" << pr.ord_elem_idx
                      << " (TID=" << int(pr.tid) << ") write response still pending";
                  record_fail(oss.str());
                }
              }
              ord_tag_valid = true;
              ord_seq_tag = st.seq_idx;
              ord_elem_tag = eb.elem_idx;
            }
            if (eb.be != 0 && (dreq_paddr != eb.paddr || dreq_be != eb.be)) {
              std::ostringstream oss;
              oss << "FAIL [STORE_BEAT_MISMATCH] cycle=" << cycle << " (" << st.desc << ") expected_addr=0x"
                  << std::hex << eb.paddr << " be=0x" << eb.be << " observed_addr=0x" << dreq_paddr
                  << " be=0x" << int(dreq_be);
              record_fail(oss.str());
            }
            st.beat_idx++;
            if (st.beat_idx == st.exp_beats.size()) {
              store_op_queue.pop_front();
            }
          }
        }

        // Apply byte-enabled store to simulated memory (unless fault window)
        if (!is_fault_addr) {
          for (int b = 0; b < 8; b++) {
            if ((dreq_be >> b) & 1) {
              uint8_t bv = static_cast<uint8_t>((dreq_wdata >> (b * 8)) & 0xFF);
              sim_mem[off + b] = bv;
              mem_wr_trace[off + b] = {cycle, lo ? lo->pc : 0, lo ? lo->instr : 0,
                                       word_addr + b, bv, lo ? lo->desc : ""};
            }
          }
        }
        uint64_t lat = next_store_latency(total_mem_writes);
        pending_rsps.push_back({
            true, dreq_tid, dreq_paddr, word_addr, cycle, cycle + lat, 0,
            lo ? lo->seq_idx : 0, lo ? lo->pc : 0, lo ? lo->instr : 0, lo ? lo->desc : "",
            ord_tag_valid, ord_seq_tag, ord_elem_tag, is_fault_addr
        });
        tid_busy[dreq_tid] = true;
        total_mem_writes++;
      } else {
        bool is_fault_addr = in_fault_region(word_addr);
        bool     ord_tag_valid = false;
        uint32_t ord_seq_tag = 0;
        uint32_t ord_elem_tag = 0;

        // Enforce strict element-order serialization & no cross-element coalescing for vloxei*
        if (!ordered_load_queue.empty()) {
          ActiveOrderedTrack *matched_ol = nullptr;
          for (auto &ol : ordered_load_queue) {
            if (ol.beat_idx < ol.exp_beats.size() && ol.exp_beats[ol.beat_idx].word_addr == word_addr) {
              matched_ol = &ol;
              break;
            }
          }
          if (matched_ol != nullptr) {
            const ExpectedBeat &eb = matched_ol->exp_beats[matched_ol->beat_idx];
            for (const auto &pr : pending_rsps) {
              if (!pr.is_store && pr.has_ord_tag && pr.ord_seq_idx == matched_ol->seq_idx &&
                  pr.ord_elem_idx != eb.elem_idx) {
                std::ostringstream oss;
                oss << "FAIL [ORDERED_LOAD_OVERLAP] cycle=" << cycle
                    << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << matched_ol->pc
                    << " instr=0x" << std::setw(8) << matched_ol->instr
                    << " (" << matched_ol->desc << ") addr=0x" << std::setw(14) << word_addr
                    << " elem=" << std::dec << eb.elem_idx
                    << " issued while earlier elem=" << pr.ord_elem_idx
                    << " (TID=" << int(pr.tid) << ") read response still pending";
                record_fail(oss.str());
              }
            }
            ord_tag_valid = true;
            ord_seq_tag = matched_ol->seq_idx;
            ord_elem_tag = eb.elem_idx;
            matched_ol->beat_idx++;
          } else if (active_unordered_loads == 0) {
            const ActiveOrderedTrack &ol = ordered_load_queue.front();
            uint64_t exp_waddr = (ol.beat_idx < ol.exp_beats.size()) ? ol.exp_beats[ol.beat_idx].word_addr : 0;
            uint32_t exp_elem  = (ol.beat_idx < ol.exp_beats.size()) ? ol.exp_beats[ol.beat_idx].elem_idx : 0;
            bool earlier_pending = false;
            for (const auto &pr : pending_rsps) {
              if (!pr.is_store && pr.has_ord_tag && pr.ord_seq_idx == ol.seq_idx) {
                earlier_pending = true;
                break;
              }
            }
            std::ostringstream oss;
            oss << (earlier_pending ? "FAIL [ORDERED_LOAD_OVERLAP] cycle=" : "FAIL [ORDERED_LOAD_ORDER] cycle=")
                << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << ol.pc
                << " instr=0x" << std::setw(8) << ol.instr
                << " (" << ol.desc << ") expected_elem=" << std::dec << exp_elem
                << " expected_word=0x" << std::hex << exp_waddr
                << " observed_word=0x" << word_addr;
            record_fail(oss.str());
          }
        }

        uint64_t snap = 0xDEADBEEFDEADBEEFULL;
        if (!is_fault_addr) {
          snap = 0;
          for (int b = 0; b < 8; b++) {
            snap |= (static_cast<uint64_t>(sim_mem[off + b]) << (b * 8));
          }
        }
        uint64_t lat = next_read_latency(total_mem_reads);
        min_rd_lat_seen = std::min(min_rd_lat_seen, lat);
        max_rd_lat_seen = std::max(max_rd_lat_seen, lat);
        pending_rsps.push_back({
            false, dreq_tid, dreq_paddr, word_addr, cycle, cycle + lat, snap,
            lo ? lo->seq_idx : 0, lo ? lo->pc : 0, lo ? lo->instr : 0, lo ? lo->desc : "",
            ord_tag_valid, ord_seq_tag, ord_elem_tag, is_fault_addr
        });
        tid_busy[dreq_tid] = true;
        total_mem_reads++;
      }
    }

    // 5. Clock posedge
    top->clk_i = 1;
    top->eval();

    // 6. Retire delivered memory response
    if (driving_rsp) {
      if (!(dreq_fire && dreq_tid == chosen_rsp.tid)) {
        tid_busy[chosen_rsp.tid] = false;
      }
      pending_rsps.erase(pending_rsps.begin() + static_cast<ptrdiff_t>(chosen_pos));
    }

    // 7. Update deferred commit / kill state
    if (deferred_commit_id >= 0) {
      if (inflight[deferred_commit_id].is_killed) {
        inflight[deferred_commit_id].active = false;
        inflight[deferred_commit_id].committed = true;
        free_xif_ids.push_back(static_cast<uint8_t>(deferred_commit_id));
      } else {
        inflight[deferred_commit_id].committed = true;
      }
    }

    // 8. Handle CV-X-IF issue handshake (including expected ILLEGAL_INSTR reject & kill verification)
    if (issue_hs) {
      const VecOp &op = ops[issue_ptr];
      if (op.expect_illegal) {
        if (issue_accept) {
          std::ostringstream oss;
          oss << "FAIL [EXPECTED_ILLEGAL_ACCEPTED] cycle=" << cycle
              << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << op.pc
              << " instr=0x" << std::setw(8) << op.instr
              << " (" << op.desc << ") addr=N/A expected_hex=REJECT(0) observed_hex=ACCEPT(1)";
          record_fail(oss.str());
          break;
        }
        if (check_vstart && top->dbg_vstart_o != op.post_vstart) {
          std::ostringstream oss;
          oss << "FAIL [VSTART_ILLEGAL_CORRUPTED] cycle=" << cycle
              << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << op.pc
              << " instr=0x" << std::setw(8) << op.instr
              << " (" << op.desc << ") expected_vstart=" << std::dec << op.post_vstart
              << " observed_vstart=" << int(top->dbg_vstart_o);
          record_fail(oss.str());
        }
        // Correctly rejected with accept==0 (ILLEGAL_INSTR): no CV-X-IF result expected
        issue_ptr++;
      } else {
        if (!issue_accept) {
          std::ostringstream oss;
          oss << "FAIL [ILLEGAL_INSTR_REJECT] cycle=" << cycle
              << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << op.pc
              << " instr=0x" << std::setw(8) << op.instr
              << " (" << op.desc << ") addr=N/A expected_hex=ACCEPT(1) observed_hex=REJECT(0)";
          record_fail(oss.str());
          break;
        }
        if (same_cyc_kill_fired) {
          issue_ptr++;
        } else {
          free_xif_ids.pop_front();
          InflightOp &slot = inflight[cand_id];
          slot.active = true;
          slot.seq_idx = op.seq_idx;
          slot.pc = op.pc;
          slot.instr = op.instr;
          slot.issue_cycle = cycle;
          slot.is_killed = (op.expect_kill != 0);
          slot.committed = same_cyc_commit_fired;
          if (slot.is_killed) {
            slot.commit_cycle = cycle + op.kill_delay;
          } else if (commit_delay > 0) {
            std::uniform_int_distribution<int> cd(1, commit_delay);
            slot.commit_cycle = cycle + static_cast<uint64_t>(cd(rng));
          } else {
            slot.commit_cycle = cycle;
          }
          slot.expect_rd_wb = op.expect_rd_wb;
          slot.rd_idx = op.rd_idx;
          slot.expect_rd_val = op.expect_rd_val;
          slot.expect_zero_mem = op.expect_zero_mem;
          slot.expect_ordered = op.expect_ordered;
          slot.is_store = op.is_store;
          slot.expect_ff_exc = op.expect_ff_exc;
          slot.expect_ff_trunc = op.expect_ff_trunc;
          slot.post_vl = op.post_vl;
          slot.post_vstart = op.post_vstart;
          slot.is_unordered_load = (!op.is_store && !op.expect_ordered && !op.expect_zero_mem &&
                                    !op.expect_kill && ((op.instr & 0x7FU) == 0x07U));
          slot.desc = op.desc;
          if (!slot.is_killed) {
            if (op.is_store && !op.exp_beats.empty()) {
              store_op_queue.push_back({
                  op.seq_idx, op.pc, op.instr, op.expect_ordered, op.is_store, 0, op.exp_beats, op.desc
              });
            } else if (!op.is_store && op.expect_ordered && !op.exp_beats.empty()) {
              ordered_load_queue.push_back({
                  op.seq_idx, op.pc, op.instr, op.expect_ordered, op.is_store, 0, op.exp_beats, op.desc
              });
            } else if (slot.is_unordered_load) {
              active_unordered_loads++;
            }
          }
          issue_ptr++;
        }
      }
    }

    // 9. Handle CV-X-IF result completion
    if (res_fire) {
      InflightOp &slot = inflight[res_id];
      if (!slot.active) {
        std::ostringstream oss;
        oss << (has_any_killed_op ? "FAIL [KILLED_OP_RESULT] cycle=" : "FAIL [SPURIOUS_XIF_RESULT] cycle=")
            << cycle << " id=" << int(res_id);
        record_fail(oss.str());
      } else if (slot.is_killed) {
        std::ostringstream oss;
        oss << "FAIL [KILLED_OP_RESULT] cycle=" << cycle
            << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << slot.pc
            << " instr=0x" << std::setw(8) << slot.instr
            << " (" << slot.desc << ") id=" << std::dec << int(res_id)
            << " (op retired result before/despite deferred commit_kill=1)";
        record_fail(oss.str());
        slot.active = false;
        free_xif_ids.push_back(res_id);
      } else {
        if (slot.expect_rd_wb) {
          if (!res_we || res_rd != slot.rd_idx || res_data != slot.expect_rd_val) {
            std::ostringstream oss;
            oss << "FAIL [XIF_SCALAR_WB_MISMATCH] cycle=" << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << slot.pc
                << " instr=0x" << std::setw(8) << slot.instr
                << " (" << slot.desc << ") rd=x" << std::dec << int(slot.rd_idx)
                << " expected_hex=0x" << std::hex << std::setw(16) << std::setfill('0') << slot.expect_rd_val
                << " observed_hex=0x" << std::setw(16) << res_data
                << " (we=" << int(res_we) << " obs_rd=x" << std::dec << int(res_rd) << ")";
            record_fail(oss.str());
          }
        }
        if (slot.expect_ff_exc) {
          if (top->dbg_vl_o != slot.post_vl) {
            std::ostringstream oss;
            oss << "FAIL [FF_EXC_VL_CORRUPTED] cycle=" << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << slot.pc
                << " instr=0x" << std::setw(8) << slot.instr
                << " (" << slot.desc << ") expected_vl=" << std::dec << slot.post_vl
                << " observed_vl=" << int(top->dbg_vl_o);
            record_fail(oss.str());
          }
          // Verify CV-X-IF / vlsu_host_result_t synchronous exception signaling (exc==1, exccode==5 Load Access Fault)
          bool host_exc_reported = res_exc && (res_exccode == 5);
          if (!host_exc_reported) {
            std::ostringstream oss;
            oss << "FAIL [FF_EXC_NOT_REPORTED_ON_HOST_IF] cycle=" << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << slot.pc
                << " instr=0x" << std::setw(8) << slot.instr
                << " (" << slot.desc << ") expected_exc=1(cause=5) observed_host_exc=" << std::dec << int(res_exc)
                << "(cause=" << int(res_exccode) << ")"
                << " (internal vlsu_ff_exc_cnt=" << top->dbg_ff_exc_cnt_o
                << ", vl_q=" << int(top->dbg_vl_o) << ")";
            record_fail(oss.str());
          }
        }
        if (slot.expect_ff_trunc) {
          if (top->dbg_vl_o != slot.post_vl) {
            std::ostringstream oss;
            oss << "FAIL [FF_VL_TRUNC_MISMATCH] cycle=" << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << slot.pc
                << " instr=0x" << std::setw(8) << slot.instr
                << " (" << slot.desc << ") expected_vl=" << std::dec << slot.post_vl
                << " observed_vl=" << int(top->dbg_vl_o);
            record_fail(oss.str());
          }
        }
        if (check_vstart) {
          bool other_active = false;
          for (int k = 0; k < NUM_XIF_IDS; k++) {
            if (k != res_id && inflight[k].active) other_active = true;
          }
          if (!other_active && top->dbg_vstart_o != slot.post_vstart) {
            std::ostringstream oss;
            oss << "FAIL [VSTART_MISMATCH] cycle=" << cycle
                << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << slot.pc
                << " instr=0x" << std::setw(8) << slot.instr
                << " (" << slot.desc << ") expected_vstart=" << std::dec << slot.post_vstart
                << " observed_vstart=" << int(top->dbg_vstart_o);
            record_fail(oss.str());
          }
        }
        if (slot.is_unordered_load && active_unordered_loads > 0) {
          active_unordered_loads--;
        }
        if (slot.expect_ordered && !slot.is_store) {
          for (auto it = ordered_load_queue.begin(); it != ordered_load_queue.end(); ++it) {
            if (it->seq_idx == slot.seq_idx) {
              if (it->beat_idx != it->exp_beats.size()) {
                std::ostringstream oss;
                oss << "FAIL [ORDERED_LOAD_COALESCED] cycle=" << cycle
                    << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << it->pc
                    << " instr=0x" << std::setw(8) << it->instr
                    << " (" << it->desc << ") expected_reads=" << std::dec << it->exp_beats.size()
                    << " observed_reads=" << it->beat_idx
                    << " (cross-element CQ coalescing or missing ordered read beats)";
                record_fail(oss.str());
              }
              ordered_load_queue.erase(it);
              break;
            }
          }
        }
        slot.active = false;
        free_xif_ids.push_back(res_id);
      }
    }

    cycle++;

    // 10. Check completion + 30-cycle idle drain (to catch any rogue late VRF/mem writes!)
    bool any_inflight = false;
    for (int id = 0; id < NUM_XIF_IDS; id++) {
      if (inflight[id].active) any_inflight = true;
    }
    if (issue_ptr == ops.size() && !any_inflight && pending_rsps.empty() &&
        !top->dbg_vlsu_busy_o && !top->dbg_valu_busy_o) {
      drain_idle_cycles++;
      if (drain_idle_cycles >= 30) break;
    } else {
      drain_idle_cycles = 0;
    }
  }

  // Timeout check
  bool any_inflight = false;
  for (int id = 0; id < NUM_XIF_IDS; id++) {
    if (inflight[id].active) any_inflight = true;
  }
  if (cycle >= max_cycles || issue_ptr < ops.size() || any_inflight || !pending_rsps.empty()) {
    const VecOp *stuck_op = (issue_ptr < ops.size()) ? &ops[issue_ptr] : last_issued_op();
    std::ostringstream oss;
    oss << "FAIL [TIMEOUT_OR_DEADLOCK] cycle=" << cycle
        << " issued=" << issue_ptr << "/" << ops.size()
        << " pending_mem=" << pending_rsps.size()
        << " vlsu_busy=" << int(top->dbg_vlsu_busy_o)
        << " valu_busy=" << int(top->dbg_valu_busy_o)
        << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << (stuck_op ? stuck_op->pc : 0)
        << " instr=0x" << std::setw(8) << (stuck_op ? stuck_op->instr : 0)
        << " (" << (stuck_op ? stuck_op->desc : "none") << ")";
    record_fail(oss.str());
  }

  // Post-drain resource leak check (sb_q, iq_q, cq_q, sq_q MUST all be empty)
  if (top->dbg_sb_valid_o != 0 || top->dbg_iq_valid_o != 0 ||
      top->dbg_cq_busy_o != 0 || top->dbg_sq_valid_o != 0) {
    std::ostringstream oss;
    oss << "FAIL [RESOURCE_LEAK] cycle=" << cycle
        << " sb_valid=0x" << std::hex << int(top->dbg_sb_valid_o)
        << " iq_valid=0x" << int(top->dbg_iq_valid_o)
        << " cq_busy=0x" << int(top->dbg_cq_busy_o)
        << " sq_valid=0x" << int(top->dbg_sq_valid_o);
    record_fail(oss.str());
  }

  // Killed-store total write count check
  if (has_any_killed_op && total_mem_writes > expected_total_store_beats) {
    std::ostringstream oss;
    oss << "FAIL [KILLED_STORE_LEAKED] cycle=" << cycle
        << " expected_writes=" << std::dec << expected_total_store_beats
        << " observed_writes=" << total_mem_writes;
    record_fail(oss.str());
  }

  // Fault-only-first diagnostic counter checks
  if (exp_ff_trunc >= 0 && top->dbg_ff_trunc_cnt_o != static_cast<uint64_t>(exp_ff_trunc)) {
    std::ostringstream oss;
    oss << "FAIL [FF_TRUNC_CNT_MISMATCH] cycle=" << cycle
        << " expected=" << std::dec << exp_ff_trunc
        << " observed=" << top->dbg_ff_trunc_cnt_o;
    record_fail(oss.str());
  }
  if (exp_ff_exc >= 0 && top->dbg_ff_exc_cnt_o != static_cast<uint64_t>(exp_ff_exc)) {
    std::ostringstream oss;
    oss << "FAIL [FF_EXC_CNT_MISMATCH] cycle=" << cycle
        << " expected=" << std::dec << exp_ff_exc
        << " observed=" << top->dbg_ff_exc_cnt_o;
    record_fail(oss.str());
  }

  // Final architectural vl / vstart check (catches speculative vsetvli kill corruption & vstart leaks)
  if (!ops.empty()) {
    if (check_vl_final && top->dbg_vl_o != ops.back().post_vl) {
      std::ostringstream oss;
      oss << "FAIL [FINAL_VL_MISMATCH] cycle=" << cycle
          << " expected_vl=" << std::dec << ops.back().post_vl
          << " observed_vl=" << int(top->dbg_vl_o);
      record_fail(oss.str());
    }
    if (check_vstart && top->dbg_vstart_o != ops.back().post_vstart) {
      std::ostringstream oss;
      oss << "FAIL [FINAL_VSTART_MISMATCH] cycle=" << cycle
          << " expected_vstart=" << std::dec << ops.back().post_vstart
          << " observed_vstart=" << int(top->dbg_vstart_o);
      record_fail(oss.str());
    }
  }

  // Read full 32 x 64-byte VRF state directly from DUT
  std::vector<uint8_t> sim_vrf;
  read_vrf_snapshot(top.get(), sim_vrf);

  // =========================================================================
  // Full Bit-Exact Verification: Memory (including all 64B guard bands) + VRF
  // =========================================================================
  size_t mem_mismatches = 0;
  for (size_t off = 0; off < mem_size; off++) {
    if (sim_mem[off] != gold_mem[off]) {
      if (mem_mismatches < 10) {
        const auto &wt = mem_wr_trace[off];
        std::ostringstream oss;
        oss << "FAIL [MEM_MISMATCH] cycle=" << wt.cycle
            << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << wt.pc
            << " instr=0x" << std::setw(8) << wt.instr
            << " (" << (wt.desc.empty() ? "unwritten/guard" : wt.desc) << ")"
            << " addr=0x" << std::setw(14) << (mem_base + off)
            << " expected_hex=0x" << std::setw(2) << int(gold_mem[off])
            << " observed_hex=0x" << std::setw(2) << int(sim_mem[off]);
        fail_logs.push_back(oss.str());
      }
      mem_mismatches++;
    }
  }

  size_t vrf_mismatches = 0;
  for (size_t r = 0; r < 32; r++) {
    for (size_t b = 0; b < 64; b++) {
      size_t idx = r * 64 + b;
      if (sim_vrf[idx] != gold_vrf[idx]) {
        if (vrf_mismatches < 10) {
          const auto &vt = vrf_byte_wr_trace[idx];
          std::ostringstream oss;
          oss << "FAIL [VRF_MISMATCH] cycle=" << vt.cycle
              << " pc=0x" << std::hex << std::setw(8) << std::setfill('0') << vt.pc
              << " instr=0x" << std::setw(8) << vt.instr
              << " (" << (vt.desc.empty() ? "vlsu/init" : vt.desc) << ")"
              << " addr=v" << std::dec << r << "[byte=" << b << ",elem32=" << (b / 4) << "]"
              << " expected_hex=0x" << std::hex << std::setw(2) << std::setfill('0') << int(gold_vrf[idx])
              << " observed_hex=0x" << std::setw(2) << int(sim_vrf[idx]);
          fail_logs.push_back(oss.str());
        }
        vrf_mismatches++;
      }
    }
  }

  bool passed = (!protocol_fail && mem_mismatches == 0 && vrf_mismatches == 0);
  std::cout << "[VLSU_STRESS] test=" << test_name
            << " seed=" << seed
            << " profile=" << profile
            << " commit_delay=" << commit_delay
            << " result=" << (passed ? "PASS" : "FAIL")
            << " cycles=" << cycle
            << " ops=" << issue_ptr << "/" << ops.size()
            << " mem_rd=" << total_mem_reads
            << " mem_wr=" << total_mem_writes
            << " ready0_stalls=" << total_ready0_stalls
            << " rd_lat_range=" << (total_mem_reads ? min_rd_lat_seen : 0) << ".." << max_rd_lat_seen
            << " mem_err=" << mem_mismatches
            << " vrf_err=" << vrf_mismatches
            << "\n";

  for (const auto &line : fail_logs) {
    std::cout << "  " << line << "\n";
  }

  top->final();
  return passed ? 0 : 1;
}
