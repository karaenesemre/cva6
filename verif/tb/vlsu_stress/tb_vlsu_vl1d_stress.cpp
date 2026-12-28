// Copyright 2026
// Full S1-S12 RVV 1.0 Stress Driver targeting vpu_portable_top + vlsu_vl1d_axi_adapter + AXI4 DRAM.
// Preserves ALL S1-S12 checkers bit-for-bit (ordered indexed S9, speculative kill S10,
// fault-only-first S11 with per-beat SLVERR, vstart S12, full 16 KiB mem + 32x64B VRF check).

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

#include "Vtb_vlsu_vl1d_stress_wrap.h"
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

struct MonPendingTid {
  bool     valid = false;
  bool     is_store = false;
  bool     has_ord_tag = false;
  uint32_t ord_seq_idx = 0;
  uint32_t ord_elem_idx = 0;
};

struct AxiReadBurst {
  uint8_t  id;
  uint64_t base_addr;
  uint8_t  len;
  uint8_t  size;
  uint8_t  cur_beat;
  uint64_t ready_cycle;
};

struct AxiWriteReq {
  uint8_t  id;
  uint64_t base_addr;
  uint8_t  len;
  uint8_t  size;
};

struct AxiWriteBeat {
  uint64_t data;
  uint8_t  strb;
  bool     last;
};

struct AxiBResp {
  uint8_t  id;
  uint8_t  resp;
  uint64_t ready_cycle;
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
    size_t pos = op.desc.find_first_not_of(" \t");
    op.desc = (pos == std::string::npos) ? "" : op.desc.substr(pos);
    ops.push_back(op);
  }
  return true;
}

static void read_vrf_snapshot(Vtb_vlsu_vl1d_stress_wrap *top, std::vector<uint8_t> &vrf_out) {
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
  uint64_t max_cycles = 300000;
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
  if (!load_ops_file(ops_path, ops) ||
      !load_binary_file(init_mem_path, sim_mem) ||
      !load_binary_file(gold_mem_path, gold_mem) ||
      !load_binary_file(gold_vrf_path, gold_vrf)) {
    std::cerr << "ERROR: Failed to load input artifacts\n";
    return 2;
  }
  const uint64_t mem_size = sim_mem.size();
  std::mt19937 rng(seed);

  auto next_axi_lat = [&](uint64_t seq) -> uint64_t {
    if (profile == 1) {
      std::uniform_int_distribution<int> coin(0, 1);
      return coin(rng) ? static_cast<uint64_t>(std::uniform_int_distribution<int>(18, 25)(rng))
                       : static_cast<uint64_t>(std::uniform_int_distribution<int>(1, 3)(rng));
    } else if (profile == 2) {
      return ((seq % 16) < 8) ? static_cast<uint64_t>(std::uniform_int_distribution<int>(16, 24)(rng))
                              : static_cast<uint64_t>(std::uniform_int_distribution<int>(1, 4)(rng));
    }
    return static_cast<uint64_t>(std::uniform_int_distribution<int>(2, 18)(rng));
  };
  auto next_ready = [&]() -> bool {
    int p = std::uniform_int_distribution<int>(0, 99)(rng);
    return (profile == 1) ? (p >= 40) : (p >= 25);
  };

  auto top = std::make_unique<Vtb_vlsu_vl1d_stress_wrap>();
  top->clk_i = 0;
  top->rst_ni = 0;
  top->host_issue_valid_i = 0;
  top->host_commit_valid_i = 0;
  top->host_result_ready_i = 1;
  top->axi_arready_i = 0;
  top->axi_rvalid_i = 0;
  top->axi_awready_i = 0;
  top->axi_wready_i = 0;
  top->axi_bvalid_i = 0;
  top->snoop_inval_valid_i = 0;
  top->snoop_inval_addr_i = 0;
  top->host_drain_wcb_i = 0;
  top->host_inval_req_ready_i = 1;
  top->host_inval_rsp_valid_i = 0;
  top->dbg_vrf_vreg_i = 0;
  top->dbg_vrf_word_i = 0;

  for (int i = 0; i < 6; i++) {
    top->clk_i = 0; top->eval();
    top->clk_i = 1; top->eval();
  }
  top->rst_ni = 1;
  top->clk_i = 0;
  top->eval();

  constexpr int NUM_HOST_IDS = 16;
  InflightOp inflight[NUM_HOST_IDS];
  std::deque<uint8_t> free_ids;
  for (uint8_t id = 0; id < NUM_HOST_IDS; id++) free_ids.push_back(id);

  MonPendingTid mon_tids[16];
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
  auto in_fault_region = [&](uint64_t addr) -> bool {
    return (fault_base != 0ULL) && (addr >= fault_base) && (addr < (fault_base + fault_size));
  };

  // AXI4 DRAM Slave queues
  std::vector<AxiReadBurst> axi_rd_bursts;
  int active_r_burst = -1;
  std::deque<AxiWriteReq>  axi_aw_q;
  std::deque<AxiWriteBeat> axi_w_q;
  std::deque<AxiBResp>     axi_b_q;
  uint64_t axi_ar_cnt = 0, axi_aw_cnt = 0;
  uint64_t mon_rd_cnt = 0, mon_wr_cnt = 0;
  std::deque<uint64_t> host_inval_rsp_cycles;

  size_t issue_ptr = 0;
  uint64_t cycle = 0;
  int drain_idle_cycles = 0;
  bool protocol_fail = false;
  std::vector<std::string> fail_logs;
  auto record_fail = [&](const std::string &msg) {
    protocol_fail = true;
    fail_logs.push_back(msg);
  };
  auto last_issued_op = [&]() -> const VecOp * {
    return issue_ptr ? &ops[issue_ptr - 1] : nullptr;
  };

  while (cycle < max_cycles) {
    // 1. Drive AXI4 R channel (per-beat SLVERR on fault window, multi-ID OoO burst selection)
    if (active_r_burst < 0) {
      std::vector<int> ready_idx;
      for (size_t i = 0; i < axi_rd_bursts.size(); i++) {
        if (axi_rd_bursts[i].ready_cycle <= cycle) ready_idx.push_back(static_cast<int>(i));
      }
      if (!ready_idx.empty()) {
        active_r_burst = ready_idx[std::uniform_int_distribution<size_t>(0, ready_idx.size() - 1)(rng)];
      }
    }
    bool driving_r = false;
    if (active_r_burst >= 0) {
      const auto &rb = axi_rd_bursts[active_r_burst];
      uint64_t beat_addr = (rb.base_addr & ~7ULL) + (static_cast<uint64_t>(rb.cur_beat) * 8ULL);
      bool fault = in_fault_region(beat_addr);
      uint64_t rdata = 0;
      if (fault) {
        rdata = 0xDEADBEEFDEADBEEFULL;
      } else if (beat_addr >= mem_base && (beat_addr + 8ULL) <= (mem_base + mem_size)) {
        uint64_t off = beat_addr - mem_base;
        for (int b = 0; b < 8; b++) rdata |= (static_cast<uint64_t>(sim_mem[off + b]) << (b * 8));
      } else {
        fault = true;
        rdata = 0xDEADBEEFDEADBEEFULL;
      }
      top->axi_rvalid_i = 1;
      top->axi_rid_i    = rb.id;
      top->axi_rdata_i  = rdata;
      top->axi_rresp_i  = fault ? 2 : 0; // SLVERR=2'b10, OKAY=2'b00
      top->axi_rlast_i  = (rb.cur_beat == rb.len) ? 1 : 0;
      driving_r = true;
    } else {
      top->axi_rvalid_i = 0;
      top->axi_rid_i    = 0;
      top->axi_rdata_i  = 0;
      top->axi_rresp_i  = 0;
      top->axi_rlast_i  = 0;
    }

    // 2. Drive AXI4 B channel
    bool driving_b = false;
    if (!axi_b_q.empty() && axi_b_q.front().ready_cycle <= cycle) {
      top->axi_bvalid_i = 1;
      top->axi_bid_i    = axi_b_q.front().id;
      top->axi_bresp_i  = axi_b_q.front().resp;
      driving_b = true;
    } else {
      top->axi_bvalid_i = 0;
      top->axi_bid_i    = 0;
      top->axi_bresp_i  = 0;
    }

    // 3. Drive AXI4 AR/AW/W ready backpressure & host_inval ack
    top->axi_arready_i = next_ready() ? 1 : 0;
    top->axi_awready_i = next_ready() ? 1 : 0;
    top->axi_wready_i  = next_ready() ? 1 : 0;
    top->host_inval_req_ready_i = next_ready() ? 1 : 0;
    bool driving_inval_rsp = (!host_inval_rsp_cycles.empty() && host_inval_rsp_cycles.front() <= cycle);
    top->host_inval_rsp_valid_i = driving_inval_rsp ? 1 : 0;

    // Drain WCB once all ops issued & VLSU/VALU idle
    bool any_inflight_pre = false;
    for (int id = 0; id < NUM_HOST_IDS; id++) if (inflight[id].active) any_inflight_pre = true;
    top->host_drain_wcb_i = (issue_ptr == ops.size() && !any_inflight_pre &&
                             !top->dbg_vlsu_busy_o && !top->dbg_valu_busy_o) ? 1 : 0;

    // 4. Deferred commit check & Host issue
    int deferred_commit_id = -1;
    for (int id = 0; id < NUM_HOST_IDS; id++) {
      if (inflight[id].active && !inflight[id].committed && inflight[id].commit_cycle <= cycle) {
        deferred_commit_id = id;
        break;
      }
    }
    bool next_needs_same_cyc_commit = false;
    if (issue_ptr < ops.size()) {
      const VecOp &nop = ops[issue_ptr];
      if (!nop.expect_illegal) {
        next_needs_same_cyc_commit = (nop.expect_kill && nop.kill_delay == 0) ||
                                     (!nop.expect_kill && commit_delay == 0);
      }
    }
    bool try_issue = (issue_ptr < ops.size()) && !free_ids.empty() &&
                     !(deferred_commit_id >= 0 && next_needs_same_cyc_commit);
    uint8_t cand_id = try_issue ? free_ids.front() : 0;
    if (try_issue) {
      const VecOp &op = ops[issue_ptr];
      top->host_issue_valid_i = 1;
      top->host_issue_instr_i = op.instr;
      top->host_issue_id_i = cand_id;
      top->host_issue_rs0_i = op.rs1_val;
      top->host_issue_rs1_i = op.rs2_val;
      top->host_issue_rs_valid_i = 0b11;
    } else {
      top->host_issue_valid_i = 0;
      top->host_issue_instr_i = 0;
      top->host_issue_id_i = 0;
      top->host_issue_rs0_i = 0;
      top->host_issue_rs1_i = 0;
      top->host_issue_rs_valid_i = 0;
    }
    top->host_commit_valid_i = 0;
    top->host_commit_id_i = 0;
    top->host_commit_kill_i = 0;
    top->host_result_ready_i = 1;

    top->clk_i = 0;
    top->eval();

    bool same_cyc_kill_fired = false;
    bool same_cyc_commit_fired = false;
    if (deferred_commit_id >= 0) {
      top->host_commit_valid_i = 1;
      top->host_commit_id_i = static_cast<uint8_t>(deferred_commit_id);
      top->host_commit_kill_i = inflight[deferred_commit_id].is_killed ? 1 : 0;
      top->eval();
    } else if (try_issue && top->host_issue_ready_o && top->host_issue_accept_o) {
      const VecOp &op = ops[issue_ptr];
      if (op.expect_kill && op.kill_delay == 0) {
        top->host_commit_valid_i = 1;
        top->host_commit_id_i = cand_id;
        top->host_commit_kill_i = 1;
        same_cyc_kill_fired = true;
        top->eval();
      } else if (!op.expect_kill && commit_delay == 0) {
        top->host_commit_valid_i = 1;
        top->host_commit_id_i = cand_id;
        top->host_commit_kill_i = 0;
        same_cyc_commit_fired = true;
        top->eval();
      }
    }

    // 5. Sample DUT outputs BEFORE posedge
    bool issue_hs     = try_issue && top->host_issue_ready_o;
    bool issue_accept = (top->host_issue_accept_o != 0);
    bool res_fire     = (top->host_result_valid_o != 0) && (top->host_result_ready_i != 0);
    uint8_t  res_id   = top->host_result_id_o;
    uint8_t  res_rd   = top->host_result_rd_o;
    bool     res_we   = (top->host_result_we_o != 0);
    uint64_t res_data = top->host_result_data_o;
    bool     res_exc  = (top->host_result_exc_o != 0);
    uint8_t  res_exccode = top->host_result_exccode_o;

    // Monitor vpu_portable_top <-> vlsu_vl1d_axi_adapter requests for S3/S6/S9/S10 protocol checks
    bool mreq_valid = (top->mon_mem_req_valid_o != 0);
    bool mreq_ready = (top->mon_mem_req_ready_o != 0);
    bool mreq_we    = (top->mon_mem_req_we_o != 0);
    uint64_t mreq_addr = top->mon_mem_req_addr_o;
    uint8_t  mreq_tid  = top->mon_mem_req_tid_o;
    uint8_t  mreq_be   = top->mon_mem_req_be_o;
    bool mrsp_valid = (top->mon_mem_rsp_valid_o != 0);
    uint8_t mrsp_tid = top->mon_mem_rsp_tid_o;

    if (mreq_valid) {
      uint64_t word_addr = mreq_addr & ~7ULL;
      bool in_valid_mem = (word_addr >= mem_base && (word_addr + 8) <= (mem_base + mem_size));
      bool in_fault_win = in_fault_region(word_addr);
      if (!in_valid_mem && !in_fault_win) {
        const VecOp *lo = last_issued_op();
        std::ostringstream oss;
        oss << "FAIL [INVALID_MEM_TXN] cycle=" << cycle << " addr=0x" << std::hex << mreq_addr
            << " (" << (lo ? lo->desc : "none") << ")";
        record_fail(oss.str());
        break;
      }
      if (mreq_we) {
        uint8_t boff = static_cast<uint8_t>(mreq_addr & 7ULL);
        uint8_t aligned_be = static_cast<uint8_t>((mreq_be >> boff) << boff);
        if (aligned_be != mreq_be) {
          std::ostringstream oss;
          oss << "FAIL [UNALIGNED_BE] cycle=" << cycle << " addr=0x" << std::hex << mreq_addr;
          record_fail(oss.str());
        }
      }
    }

    if (mreq_valid && mreq_ready) {
      uint64_t word_addr = mreq_addr & ~7ULL;
      if (mreq_we) {
        bool ord_tag_v = false; uint32_t ord_s = 0, ord_e = 0;
        if (store_op_queue.empty()) {
          if (has_any_killed_op) {
            record_fail("FAIL [KILLED_STORE_LEAKED] cycle=" + std::to_string(cycle));
          }
        } else {
          ActiveOrderedTrack &st = store_op_queue.front();
          if (st.beat_idx < st.exp_beats.size()) {
            const ExpectedBeat &eb = st.exp_beats[st.beat_idx];
            if (st.expect_ordered) {
              if (mreq_addr != eb.paddr) {
                std::ostringstream oss;
                oss << "FAIL [ORDERED_STORE_ORDER] cycle=" << cycle << " exp=0x" << std::hex << eb.paddr << " obs=0x" << mreq_addr;
                record_fail(oss.str());
              }
              for (int t = 0; t < 16; t++) {
                if (mon_tids[t].valid && mon_tids[t].is_store && mon_tids[t].has_ord_tag &&
                    mon_tids[t].ord_seq_idx == st.seq_idx && mon_tids[t].ord_elem_idx != eb.elem_idx) {
                  record_fail("FAIL [ORDERED_STORE_OVERLAP] cycle=" + std::to_string(cycle));
                }
              }
              ord_tag_v = true; ord_s = st.seq_idx; ord_e = eb.elem_idx;
            }
            if (eb.be != 0 && (mreq_addr != eb.paddr || mreq_be != eb.be)) {
              std::ostringstream oss;
              oss << "FAIL [STORE_BEAT_MISMATCH] cycle=" << cycle << " (" << st.desc << ") expected_addr=0x"
                  << std::hex << eb.paddr << " be=0x" << eb.be << " observed_addr=0x" << mreq_addr
                  << " be=0x" << int(mreq_be);
              record_fail(oss.str());
            }
            st.beat_idx++;
            if (st.beat_idx == st.exp_beats.size()) store_op_queue.pop_front();
          }
        }
        mon_tids[mreq_tid] = {true, true, ord_tag_v, ord_s, ord_e};
        mon_wr_cnt++;
      } else {
        bool ord_tag_v = false; uint32_t ord_s = 0, ord_e = 0;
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
            for (int t = 0; t < 16; t++) {
              if (mon_tids[t].valid && !mon_tids[t].is_store && mon_tids[t].has_ord_tag &&
                  mon_tids[t].ord_seq_idx == matched_ol->seq_idx && mon_tids[t].ord_elem_idx != eb.elem_idx) {
                record_fail("FAIL [ORDERED_LOAD_OVERLAP] cycle=" + std::to_string(cycle));
              }
            }
            ord_tag_v = true; ord_s = matched_ol->seq_idx; ord_e = eb.elem_idx;
            matched_ol->beat_idx++;
          } else if (active_unordered_loads == 0) {
            record_fail("FAIL [ORDERED_LOAD_ORDER] cycle=" + std::to_string(cycle));
          }
        }
        mon_tids[mreq_tid] = {true, false, ord_tag_v, ord_s, ord_e};
        mon_rd_cnt++;
      }
    }
    if (mrsp_valid) {
      if (!(mreq_valid && mreq_ready && mreq_tid == mrsp_tid)) {
        mon_tids[mrsp_tid].valid = false;
      }
    }

    // Sample AXI4 handshakes BEFORE posedge
    bool ar_hs = top->axi_arvalid_o && top->axi_arready_i;
    bool r_hs  = driving_r && top->axi_rready_o;
    bool aw_hs = top->axi_awvalid_o && top->axi_awready_i;
    bool w_hs  = top->axi_wvalid_o  && top->axi_wready_i;
    bool b_hs  = driving_b && top->axi_bready_o;
    bool inv_hs = top->host_inval_req_valid_o && top->host_inval_req_ready_i;

    uint8_t  s_arid   = top->axi_arid_o;
    uint64_t s_araddr = top->axi_araddr_o;
    uint8_t  s_arlen  = top->axi_arlen_o;
    uint8_t  s_arsize = top->axi_arsize_o;
    uint8_t  s_awid   = top->axi_awid_o;
    uint64_t s_awaddr = top->axi_awaddr_o;
    uint8_t  s_awlen  = top->axi_awlen_o;
    uint8_t  s_awsize = top->axi_awsize_o;
    uint64_t s_wdata  = top->axi_wdata_o;
    uint8_t  s_wstrb  = top->axi_wstrb_o;
    bool     s_wlast  = (top->axi_wlast_o != 0);

    // 6. Clock posedge
    top->clk_i = 1;
    top->eval();

    // 7. Update AXI4 slave state
    if (ar_hs) {
      axi_rd_bursts.push_back({s_arid, s_araddr, s_arlen, s_arsize, 0, cycle + next_axi_lat(axi_ar_cnt)});
      axi_ar_cnt++;
    }
    if (r_hs) {
      auto &rb = axi_rd_bursts[active_r_burst];
      if (rb.cur_beat == rb.len) {
        axi_rd_bursts.erase(axi_rd_bursts.begin() + active_r_burst);
        active_r_burst = -1;
      } else {
        rb.cur_beat++;
      }
    }
    if (aw_hs) {
      axi_aw_q.push_back({s_awid, s_awaddr, s_awlen, s_awsize});
      axi_aw_cnt++;
    }
    if (w_hs) {
      axi_w_q.push_back({s_wdata, s_wstrb, s_wlast});
    }
    // Commit complete AW+W burst into DRAM & enqueue B response
    while (!axi_aw_q.empty()) {
      const auto &aw = axi_aw_q.front();
      size_t needed = static_cast<size_t>(aw.len) + 1;
      if (axi_w_q.size() < needed) break;
      uint8_t bresp = 0;
      for (size_t k = 0; k < needed; k++) {
        AxiWriteBeat wb = axi_w_q.front();
        axi_w_q.pop_front();
        uint64_t baddr = (aw.base_addr & ~7ULL) + (k * 8ULL);
        if (wb.strb != 0) {
          if (in_fault_region(baddr)) {
            bresp = 2;
          } else if (baddr >= mem_base && (baddr + 8ULL) <= (mem_base + mem_size)) {
            uint64_t off = baddr - mem_base;
            for (int b = 0; b < 8; b++) {
              if ((wb.strb >> b) & 1) {
                sim_mem[off + b] = static_cast<uint8_t>((wb.data >> (b * 8)) & 0xFF);
              }
            }
          } else {
            bresp = 2;
          }
        }
      }
      axi_b_q.push_back({aw.id, bresp, cycle + next_axi_lat(axi_aw_cnt)});
      axi_aw_q.pop_front();
    }
    if (b_hs) axi_b_q.pop_front();
    if (inv_hs) host_inval_rsp_cycles.push_back(cycle + 1 + (rng() % 4));
    if (driving_inval_rsp) host_inval_rsp_cycles.pop_front();

    // 8. Deferred commit / issue / result accounting (identical to tb_vlsu_stress.cpp)
    if (deferred_commit_id >= 0) {
      if (inflight[deferred_commit_id].is_killed) {
        inflight[deferred_commit_id].active = false;
        inflight[deferred_commit_id].committed = true;
        free_ids.push_back(static_cast<uint8_t>(deferred_commit_id));
      } else {
        inflight[deferred_commit_id].committed = true;
      }
    }
    if (issue_hs) {
      const VecOp &op = ops[issue_ptr];
      if (op.expect_illegal) {
        if (issue_accept) {
          record_fail("FAIL [EXPECTED_ILLEGAL_ACCEPTED] cycle=" + std::to_string(cycle));
          break;
        }
        if (check_vstart && top->dbg_vstart_o != op.post_vstart) {
          record_fail("FAIL [VSTART_ILLEGAL_CORRUPTED] cycle=" + std::to_string(cycle));
        }
        issue_ptr++;
      } else {
        if (!issue_accept) {
          record_fail("FAIL [ILLEGAL_INSTR_REJECT] cycle=" + std::to_string(cycle) + " " + op.desc);
          break;
        }
        if (same_cyc_kill_fired) {
          issue_ptr++;
        } else {
          free_ids.pop_front();
          InflightOp &slot = inflight[cand_id];
          slot.active = true;
          slot.seq_idx = op.seq_idx;
          slot.pc = op.pc;
          slot.instr = op.instr;
          slot.issue_cycle = cycle;
          slot.is_killed = (op.expect_kill != 0);
          slot.committed = same_cyc_commit_fired;
          if (slot.is_killed) slot.commit_cycle = cycle + op.kill_delay;
          else if (commit_delay > 0) slot.commit_cycle = cycle + static_cast<uint64_t>(std::uniform_int_distribution<int>(1, commit_delay)(rng));
          else slot.commit_cycle = cycle;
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
              store_op_queue.push_back({op.seq_idx, op.pc, op.instr, op.expect_ordered, op.is_store, 0, op.exp_beats, op.desc});
            } else if (!op.is_store && op.expect_ordered && !op.exp_beats.empty()) {
              ordered_load_queue.push_back({op.seq_idx, op.pc, op.instr, op.expect_ordered, op.is_store, 0, op.exp_beats, op.desc});
            } else if (slot.is_unordered_load) {
              active_unordered_loads++;
            }
          }
          issue_ptr++;
        }
      }
    }
    if (res_fire) {
      InflightOp &slot = inflight[res_id];
      if (!slot.active || slot.is_killed) {
        record_fail("FAIL [KILLED_OP_RESULT] cycle=" + std::to_string(cycle));
        if (slot.active) { slot.active = false; free_ids.push_back(res_id); }
      } else {
        if (slot.expect_rd_wb && (!res_we || res_rd != slot.rd_idx || res_data != slot.expect_rd_val)) {
          record_fail("FAIL [XIF_SCALAR_WB_MISMATCH] cycle=" + std::to_string(cycle));
        }
        if (slot.expect_ff_exc) {
          if (top->dbg_vl_o != slot.post_vl) record_fail("FAIL [FF_EXC_VL_CORRUPTED] cycle=" + std::to_string(cycle));
          if (!(res_exc && res_exccode == 5)) record_fail("FAIL [FF_EXC_NOT_REPORTED_ON_HOST_IF] cycle=" + std::to_string(cycle));
        }
        if (slot.expect_ff_trunc && top->dbg_vl_o != slot.post_vl) {
          record_fail("FAIL [FF_VL_TRUNC_MISMATCH] cycle=" + std::to_string(cycle));
        }
        if (check_vstart) {
          bool other_active = false;
          for (int k = 0; k < NUM_HOST_IDS; k++) if (k != res_id && inflight[k].active) other_active = true;
          if (!other_active && top->dbg_vstart_o != slot.post_vstart) {
            record_fail("FAIL [VSTART_MISMATCH] cycle=" + std::to_string(cycle));
          }
        }
        if (slot.is_unordered_load && active_unordered_loads > 0) active_unordered_loads--;
        if (slot.expect_ordered && !slot.is_store) {
          for (auto it = ordered_load_queue.begin(); it != ordered_load_queue.end(); ++it) {
            if (it->seq_idx == slot.seq_idx) {
              if (it->beat_idx != it->exp_beats.size()) {
                record_fail("FAIL [ORDERED_LOAD_COALESCED] cycle=" + std::to_string(cycle));
              }
              ordered_load_queue.erase(it);
              break;
            }
          }
        }
        slot.active = false;
        free_ids.push_back(res_id);
      }
    }

    cycle++;
    bool any_inf = false;
    for (int id = 0; id < NUM_HOST_IDS; id++) if (inflight[id].active) any_inf = true;
    if (issue_ptr == ops.size() && !any_inf && !top->dbg_vlsu_busy_o && !top->dbg_valu_busy_o &&
        !top->vl1d_st_busy_o && axi_rd_bursts.empty() && axi_aw_q.empty() && axi_b_q.empty()) {
      drain_idle_cycles++;
      if (drain_idle_cycles >= 30) break;
    } else {
      drain_idle_cycles = 0;
    }
  }

  bool any_inf = false;
  for (int id = 0; id < NUM_HOST_IDS; id++) if (inflight[id].active) any_inf = true;
  if (cycle >= max_cycles || issue_ptr < ops.size() || any_inf || top->vl1d_st_busy_o) {
    record_fail("FAIL [TIMEOUT_OR_DEADLOCK] cycle=" + std::to_string(cycle) +
                " issued=" + std::to_string(issue_ptr) + "/" + std::to_string(ops.size()) +
                " vl1d_st_busy=" + std::to_string(int(top->vl1d_st_busy_o)));
  }
  if (top->dbg_sb_valid_o != 0 || top->dbg_iq_valid_o != 0 ||
      top->dbg_cq_busy_o != 0 || top->dbg_sq_valid_o != 0) {
    record_fail("FAIL [RESOURCE_LEAK] cycle=" + std::to_string(cycle));
  }
  if (has_any_killed_op && mon_wr_cnt > expected_total_store_beats) {
    record_fail("FAIL [KILLED_STORE_LEAKED] cycle=" + std::to_string(cycle));
  }
  if (exp_ff_trunc >= 0 && top->dbg_ff_trunc_cnt_o != static_cast<uint64_t>(exp_ff_trunc)) {
    record_fail("FAIL [FF_TRUNC_CNT_MISMATCH] cycle=" + std::to_string(cycle));
  }
  if (exp_ff_exc >= 0 && top->dbg_ff_exc_cnt_o != static_cast<uint64_t>(exp_ff_exc)) {
    record_fail("FAIL [FF_EXC_CNT_MISMATCH] cycle=" + std::to_string(cycle));
  }
  if (!ops.empty()) {
    if (check_vl_final && top->dbg_vl_o != ops.back().post_vl) {
      record_fail("FAIL [FINAL_VL_MISMATCH]");
    }
    if (check_vstart && top->dbg_vstart_o != ops.back().post_vstart) {
      record_fail("FAIL [FINAL_VSTART_MISMATCH]");
    }
  }

  std::vector<uint8_t> sim_vrf;
  read_vrf_snapshot(top.get(), sim_vrf);

  size_t mem_err = 0, vrf_err = 0;
  for (size_t off = 0; off < mem_size; off++) {
    if (sim_mem[off] != gold_mem[off]) {
      if (mem_err < 10) {
        std::ostringstream oss;
        oss << "FAIL [MEM_MISMATCH] addr=0x" << std::hex << (mem_base + off)
            << " exp=0x" << int(gold_mem[off]) << " obs=0x" << int(sim_mem[off]);
        fail_logs.push_back(oss.str());
      }
      mem_err++;
    }
  }
  for (size_t r = 0; r < 32; r++) {
    for (size_t b = 0; b < 64; b++) {
      if (sim_vrf[r * 64 + b] != gold_vrf[r * 64 + b]) {
        if (vrf_err < 10) {
          std::ostringstream oss;
          oss << "FAIL [VRF_MISMATCH] v" << std::dec << r << "[" << b << "]"
              << " exp=0x" << std::hex << int(gold_vrf[r * 64 + b])
              << " obs=0x" << int(sim_vrf[r * 64 + b]);
          fail_logs.push_back(oss.str());
        }
        vrf_err++;
      }
    }
  }

  bool passed = (!protocol_fail && mem_err == 0 && vrf_err == 0);
  std::cout << "[VLSU_STRESS_VL1D] test=" << test_name
            << " seed=" << seed
            << " profile=" << profile
            << " commit_delay=" << commit_delay
            << " result=" << (passed ? "PASS" : "FAIL")
            << " cycles=" << cycle
            << " ops=" << issue_ptr << "/" << ops.size()
            << " mem_rd=" << mon_rd_cnt
            << " mem_wr=" << mon_wr_cnt
            << " axi_ar=" << axi_ar_cnt
            << " axi_aw=" << axi_aw_cnt
            << " vl1d_hit=" << top->vl1d_rd_hit_o
            << " vl1d_miss=" << top->vl1d_rd_miss_o
            << " vl1d_merge=" << top->vl1d_rd_merge_o
            << " wcb_flush=" << top->vl1d_wcb_flush_o
            << " host_inval=" << top->vl1d_host_inval_o
            << " mem_err=" << mem_err
            << " vrf_err=" << vrf_err
            << "\n";
  for (const auto &l : fail_logs) std::cout << "  " << l << "\n";
  top->final();
  return passed ? 0 : 1;
}
