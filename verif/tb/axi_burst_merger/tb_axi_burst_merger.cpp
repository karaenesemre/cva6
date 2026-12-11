// Copyright 2026
// Standalone self-checking Verilator testbench for axi_burst_merger (Phase 1A)
//
// Tests:
//   (a) Two contiguous 64 B reads -> single 128 B INCR burst (both distinct IDs & same ID)
//   (b) 4 KiB boundary (0x0FC0 + 0x1000) -> 2 separate transactions
//   (c) ARCACHE[1] == 0 (MMIO) -> no merge, immediate flush
//   (d) Single read + watchdog timeout flush
//   (e) Random ar_ready/r_ready backpressure + out-of-order / interleaved R returns
//       across different ARIDs + random AW arrivals + same-ID in-flight hazard
//   (f) Pending AR flushed immediately when AW arrives

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <map>
#include <random>
#include <vector>

#include "Vtb_axi_burst_merger_wrap.h"
#include "verilated.h"

static constexpr uint8_t BURST_FIXED = 0;
static constexpr uint8_t BURST_INCR  = 1;
static constexpr uint8_t BURST_WRAP  = 2;

struct ArReq {
  uint8_t  id;
  uint64_t addr;
  uint8_t  len;
  uint8_t  size;
  uint8_t  burst;
  uint8_t  lock;
  uint8_t  cache;
  uint8_t  prot;
  uint8_t  qos;
  uint8_t  region;
  uint8_t  user;
};

struct ExpectedBeat {
  uint64_t data;
  bool     last;
};

struct MstTxn {
  uint8_t  id;
  uint64_t addr;
  uint8_t  len;
  uint8_t  size;
  uint8_t  burst;
  uint8_t  cache;
  uint32_t beat_idx;
  uint32_t delay;
};

// Deterministic memory model: 64-bit word at aligned byte address `addr`
static inline uint64_t mem_read64(uint64_t addr) {
  uint64_t aligned = addr & ~7ULL;
  return (0xA500000000000000ULL) ^ (aligned * 0x9E3779B97F4A7C15ULL) ^ aligned;
}

class TbHarness {
 public:
  Vtb_axi_burst_merger_wrap* dut;
  uint64_t cycle = 0;
  std::mt19937 rng{0xC0A1E5CE};

  // Per-ID expected R beats queue (AXI4 guarantees same-ID in-order)
  std::map<uint8_t, std::deque<ExpectedBeat>> exp_r;

  // Slave-side AR stimulus queue
  std::deque<ArReq> slv_ar_q;

  // Master-side observed AR log and active responder pool
  std::vector<MstTxn> mst_ar_log;
  std::vector<MstTxn> active_mst_txns;

  // Randomization knobs
  bool random_ar_ready = false;
  bool random_r_ready  = false;
  bool random_ooo_r    = false;
  int  ar_ready_pct    = 100;
  int  r_ready_pct     = 100;
  int  max_r_delay     = 0;

  // AW pulse knob
  bool inject_aw_next  = false;

  // AXI4 Master AR stability checker
  bool     prev_mst_ar_valid = false;
  ArReq    prev_mst_ar{};

  // Current R beat driven on master side
  bool     cur_r_valid = false;
  int      cur_r_pool_idx = -1;
  uint8_t  cur_r_id   = 0;
  uint64_t cur_r_data = 0;
  bool     cur_r_last = false;

  TbHarness() {
    dut = new Vtb_axi_burst_merger_wrap();
  }
  ~TbHarness() {
    dut->final();
    delete dut;
  }

  void reset() {
    dut->clk_i         = 0;
    dut->rst_ni        = 0;
    dut->slv_aw_id     = 0;
    dut->slv_aw_addr   = 0;
    dut->slv_aw_len    = 0;
    dut->slv_aw_size   = 3;
    dut->slv_aw_burst  = BURST_INCR;
    dut->slv_aw_valid  = 0;
    dut->mst_aw_ready  = 1;

    dut->slv_ar_id     = 0;
    dut->slv_ar_addr   = 0;
    dut->slv_ar_len    = 0;
    dut->slv_ar_size   = 3;
    dut->slv_ar_burst  = BURST_INCR;
    dut->slv_ar_lock   = 0;
    dut->slv_ar_cache  = 0xF;
    dut->slv_ar_prot   = 0;
    dut->slv_ar_qos    = 0;
    dut->slv_ar_region = 0;
    dut->slv_ar_user   = 0;
    dut->slv_ar_valid  = 0;

    dut->mst_ar_ready  = 1;
    dut->slv_r_ready   = 1;

    dut->mst_r_id      = 0;
    dut->mst_r_data    = 0;
    dut->mst_r_resp    = 0;
    dut->mst_r_last    = 0;
    dut->mst_r_user    = 0;
    dut->mst_r_valid   = 0;

    exp_r.clear();
    slv_ar_q.clear();
    mst_ar_log.clear();
    active_mst_txns.clear();
    prev_mst_ar_valid = false;
    cur_r_valid = false;
    cur_r_pool_idx = -1;
    inject_aw_next = false;

    for (int i = 0; i < 4; i++) {
      dut->clk_i = 0; dut->eval();
      dut->clk_i = 1; dut->eval();
    }
    dut->rst_ni = 1;
    dut->clk_i = 0; dut->eval();
    cycle = 0;
  }

  void push_read(const ArReq& r) {
    slv_ar_q.push_back(r);
    // Record expected beats for this slave AR
    uint64_t step = 1ULL << r.size;
    for (int i = 0; i <= r.len; i++) {
      uint64_t beat_addr = (r.burst == BURST_FIXED) ? r.addr : (r.addr + i * step);
      exp_r[r.id].push_back(ExpectedBeat{mem_read64(beat_addr), i == r.len});
    }
  }

  size_t pending_expected_beats() const {
    size_t tot = 0;
    for (auto& kv : exp_r) tot += kv.second.size();
    return tot;
  }

  void drive_inputs() {
    // Drive AW if requested
    if (inject_aw_next) {
      dut->slv_aw_valid = 1;
      dut->slv_aw_addr  = 0x00004000ULL;
      dut->slv_aw_id    = 0;
      dut->slv_aw_len   = 0;
      dut->slv_aw_size  = 3;
      dut->slv_aw_burst = BURST_INCR;
      inject_aw_next    = false;
    } else {
      dut->slv_aw_valid = 0;
    }

    // Drive slave AR from front of queue
    if (!slv_ar_q.empty()) {
      const ArReq& r = slv_ar_q.front();
      dut->slv_ar_valid  = 1;
      dut->slv_ar_id     = r.id;
      dut->slv_ar_addr   = r.addr;
      dut->slv_ar_len    = r.len;
      dut->slv_ar_size   = r.size;
      dut->slv_ar_burst  = r.burst;
      dut->slv_ar_lock   = r.lock;
      dut->slv_ar_cache  = r.cache;
      dut->slv_ar_prot   = r.prot;
      dut->slv_ar_qos    = r.qos;
      dut->slv_ar_region = r.region;
      dut->slv_ar_user   = r.user;
    } else {
      dut->slv_ar_valid  = 0;
    }

    // Randomize ready signals
    if (random_ar_ready) {
      dut->mst_ar_ready = ((int)(rng() % 100) < ar_ready_pct) ? 1 : 0;
    } else {
      dut->mst_ar_ready = 1;
    }

    if (random_r_ready) {
      dut->slv_r_ready = ((int)(rng() % 100) < r_ready_pct) ? 1 : 0;
    } else {
      dut->slv_r_ready = 1;
    }

    // Pick next R beat if none currently held valid
    if (!cur_r_valid && !active_mst_txns.empty()) {
      // Collect indices of ready transactions respecting AXI4 same-ID ordering:
      // only the oldest active txn for any given ID may send a beat!
      std::vector<int> candidates;
      std::map<uint8_t, bool> seen_id;
      for (int i = 0; i < (int)active_mst_txns.size(); i++) {
        uint8_t tid = active_mst_txns[i].id;
        if (seen_id[tid]) continue;
        seen_id[tid] = true;
        if (active_mst_txns[i].delay == 0) {
          candidates.push_back(i);
        }
      }
      if (!candidates.empty()) {
        int pick = random_ooo_r ? candidates[rng() % candidates.size()] : candidates[0];
        const MstTxn& t = active_mst_txns[pick];
        uint64_t step = 1ULL << t.size;
        uint64_t beat_addr = (t.burst == BURST_FIXED) ? t.addr : (t.addr + t.beat_idx * step);
        cur_r_valid    = true;
        cur_r_pool_idx = pick;
        cur_r_id       = t.id;
        cur_r_data     = mem_read64(beat_addr);
        cur_r_last     = (t.beat_idx == t.len);
      }
    }

    dut->mst_r_valid = cur_r_valid ? 1 : 0;
    dut->mst_r_id    = cur_r_id;
    dut->mst_r_data  = cur_r_data;
    dut->mst_r_resp  = 0;
    dut->mst_r_last  = cur_r_last ? 1 : 0;
    dut->mst_r_user  = 0;
  }

  void step_cycle() {
    drive_inputs();
    dut->clk_i = 0;
    dut->eval();

    // Check AXI4 master AR stability before posedge
    if (prev_mst_ar_valid) {
      if (!dut->mst_ar_valid ||
          dut->mst_ar_id    != prev_mst_ar.id ||
          dut->mst_ar_addr  != prev_mst_ar.addr ||
          dut->mst_ar_len   != prev_mst_ar.len ||
          dut->mst_ar_size  != prev_mst_ar.size ||
          dut->mst_ar_burst != prev_mst_ar.burst ||
          dut->mst_ar_cache != prev_mst_ar.cache) {
        std::cerr << "FAIL [cycle " << cycle << "]: AXI4 violation: mst.ar changed while ar_valid && !ar_ready!\n";
        std::exit(1);
      }
    }

    // Sample handshakes BEFORE posedge
    bool slv_ar_hs = dut->slv_ar_valid && dut->slv_ar_ready;
    bool mst_ar_hs = dut->mst_ar_valid && dut->mst_ar_ready;
    bool slv_r_hs  = dut->slv_r_valid  && dut->slv_r_ready;
    bool mst_r_hs  = dut->mst_r_valid  && dut->mst_r_ready;

    // Verify R handshake integrity
    if (slv_r_hs) {
      uint8_t  rid   = dut->slv_r_id;
      uint64_t rdata = dut->slv_r_data;
      bool     rlast = dut->slv_r_last != 0;
      if (exp_r[rid].empty()) {
        std::cerr << "FAIL [cycle " << cycle << "]: Unexpected R beat for id=" << (int)rid << "\n";
        std::exit(1);
      }
      ExpectedBeat eb = exp_r[rid].front();
      exp_r[rid].pop_front();
      if (rdata != eb.data || rlast != eb.last) {
        std::cerr << "FAIL [cycle " << cycle << "]: R mismatch for id=" << (int)rid
                  << " got data=0x" << std::hex << rdata << " last=" << rlast
                  << " expected data=0x" << eb.data << " last=" << eb.last << std::dec << "\n";
        std::exit(1);
      }
    }

    // Track master AR stability for next cycle
    if (dut->mst_ar_valid && !dut->mst_ar_ready) {
      prev_mst_ar_valid  = true;
      prev_mst_ar.id     = dut->mst_ar_id;
      prev_mst_ar.addr   = dut->mst_ar_addr;
      prev_mst_ar.len    = dut->mst_ar_len;
      prev_mst_ar.size   = dut->mst_ar_size;
      prev_mst_ar.burst  = dut->mst_ar_burst;
      prev_mst_ar.cache  = dut->mst_ar_cache;
    } else {
      prev_mst_ar_valid = false;
    }

    // Record master AR handshake
    MstTxn new_mst{};
    bool has_new_mst = false;
    if (mst_ar_hs) {
      new_mst.id       = dut->mst_ar_id;
      new_mst.addr     = dut->mst_ar_addr;
      new_mst.len      = dut->mst_ar_len;
      new_mst.size     = dut->mst_ar_size;
      new_mst.burst    = dut->mst_ar_burst;
      new_mst.cache    = dut->mst_ar_cache;
      new_mst.beat_idx = 0;
      new_mst.delay    = (max_r_delay > 0) ? (rng() % (max_r_delay + 1)) : 0;
      mst_ar_log.push_back(new_mst);
      has_new_mst = true;
    }

    // Rising clock edge
    dut->clk_i = 1;
    dut->eval();
    cycle++;

    // Update queues after posedge
    if (slv_ar_hs) {
      slv_ar_q.pop_front();
    }
    if (mst_r_hs) {
      assert(cur_r_valid && cur_r_pool_idx >= 0);
      auto& t = active_mst_txns[cur_r_pool_idx];
      if (t.beat_idx == t.len) {
        active_mst_txns.erase(active_mst_txns.begin() + cur_r_pool_idx);
      } else {
        t.beat_idx++;
      }
      cur_r_valid    = false;
      cur_r_pool_idx = -1;
    }
    for (auto& t : active_mst_txns) {
      if (t.delay > 0) t.delay--;
    }
    if (has_new_mst) {
      active_mst_txns.push_back(new_mst);
    }
  }

  void drain(uint64_t max_steps = 50000) {
    uint64_t start = cycle;
    while (!slv_ar_q.empty() || !active_mst_txns.empty() || pending_expected_beats() > 0) {
      step_cycle();
      if (cycle - start > max_steps) {
        std::cerr << "FAIL: Timeout waiting for drain! slv_ar_q=" << slv_ar_q.size()
                  << " active_mst=" << active_mst_txns.size()
                  << " exp_beats=" << pending_expected_beats() << "\n";
        std::exit(1);
      }
    }
    // Check counter invariant
    if (dut->slv_ar_cnt_o != dut->mst_ar_cnt_o + dut->merged_ar_cnt_o) {
      std::cerr << "FAIL: Counter invariant broken! slv=" << dut->slv_ar_cnt_o
                << " mst=" << dut->mst_ar_cnt_o
                << " merged=" << dut->merged_ar_cnt_o << "\n";
      std::exit(1);
    }
  }
};

static ArReq make_ar(uint8_t id, uint64_t addr, uint8_t len, uint8_t size = 3,
                     uint8_t burst = BURST_INCR, uint8_t cache = 0xF, uint8_t lock = 0) {
  ArReq r{};
  r.id     = id;
  r.addr   = addr;
  r.len    = len;
  r.size   = size;
  r.burst  = burst;
  r.lock   = lock;
  r.cache  = cache;
  r.prot   = 0;
  r.qos    = 0;
  r.region = 0;
  r.user   = 0;
  return r;
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  TbHarness tb;

  // =========================================================================
  // Test (a): Two contiguous 64 B reads -> single 128 B INCR burst
  //           Subtest a1: distinct IDs (id0=2, id1=5)
  //           Subtest a2: identical IDs (id0=3, id1=3)
  // =========================================================================
  tb.reset();
  tb.push_read(make_ar(2, 0x80001000ULL, 7, 3, BURST_INCR, 0xF)); // 64 B (8 beats)
  tb.push_read(make_ar(5, 0x80001040ULL, 7, 3, BURST_INCR, 0xF)); // 64 B (8 beats)
  tb.drain();
  assert(tb.mst_ar_log.size() == 1);
  assert(tb.mst_ar_log[0].id == 2);
  assert(tb.mst_ar_log[0].addr == 0x80001000ULL);
  assert(tb.mst_ar_log[0].len == 15); // 16 beats = 128 B
  assert(tb.mst_ar_log[0].size == 3);
  assert(tb.mst_ar_log[0].burst == BURST_INCR);
  assert(tb.dut->slv_ar_cnt_o == 2 && tb.dut->mst_ar_cnt_o == 1 && tb.dut->merged_ar_cnt_o == 1);
  std::cout << "[PASS] Test (a1): Contiguous 64B + 64B (distinct IDs 2,5) -> 1x 128B INCR burst\n";

  tb.reset();
  tb.push_read(make_ar(3, 0x80002000ULL, 7, 3, BURST_INCR, 0xF));
  tb.push_read(make_ar(3, 0x80002040ULL, 7, 3, BURST_INCR, 0xF));
  tb.drain();
  assert(tb.mst_ar_log.size() == 1);
  assert(tb.mst_ar_log[0].id == 3 && tb.mst_ar_log[0].len == 15);
  assert(tb.dut->slv_ar_cnt_o == 2 && tb.dut->mst_ar_cnt_o == 1 && tb.dut->merged_ar_cnt_o == 1);
  std::cout << "[PASS] Test (a2): Contiguous 64B + 64B (same ID 3,3) -> 1x 128B INCR burst\n";

  // =========================================================================
  // Test (b): 4 KiB boundary (0x0FC0 + 0x1000) -> 2 separate transactions
  // =========================================================================
  tb.reset();
  tb.push_read(make_ar(1, 0x80000FC0ULL, 7, 3, BURST_INCR, 0xF)); // ends at 0x80001000
  tb.push_read(make_ar(2, 0x80001000ULL, 7, 3, BURST_INCR, 0xF)); // next 4 KiB page
  tb.drain();
  assert(tb.mst_ar_log.size() == 2);
  assert(tb.mst_ar_log[0].addr == 0x80000FC0ULL && tb.mst_ar_log[0].len == 7);
  assert(tb.mst_ar_log[1].addr == 0x80001000ULL && tb.mst_ar_log[1].len == 7);
  assert(tb.dut->slv_ar_cnt_o == 2 && tb.dut->mst_ar_cnt_o == 2 && tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Test (b): 4 KiB boundary (0x0FC0 + 0x1000) -> 2 separate transactions\n";

  // =========================================================================
  // Test (c1): ARCACHE[1] == 0 (MMIO, 4'b0000) -> 0-cycle fast-path bypass, no merge
  // Test (c2): ARCACHE == 4'b0010 (HPDcache uncached) -> 0-cycle fast-path bypass, no merge
  //            when REQUIRE_FULL_CACHEABLE == 1'b1 (default)
  // =========================================================================
  tb.reset();
  tb.push_read(make_ar(4, 0x10000000ULL, 0, 3, BURST_INCR, 0x0)); // Device-nGnRnE (ARCACHE=4'b0000)
  tb.push_read(make_ar(5, 0x10000008ULL, 0, 3, BURST_INCR, 0x0)); // contiguous addr, still MMIO
  // Verify 0-cycle fast-path bypass: first AR issues on cycle 0 itself!
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 1);
  assert(tb.mst_ar_log[0].id == 4 && tb.mst_ar_log[0].addr == 0x10000000ULL && tb.mst_ar_log[0].len == 0);
  // Second AR also bypasses in 0 cycles on cycle 1!
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 2);
  assert(tb.mst_ar_log[1].id == 5 && tb.mst_ar_log[1].addr == 0x10000008ULL && tb.mst_ar_log[1].len == 0);
  tb.drain();
  assert(tb.dut->slv_ar_cnt_o == 2 && tb.dut->mst_ar_cnt_o == 2 && tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Test (c1): ARCACHE=4'b0000 (MMIO) -> 0-cycle fast-path bypass, no merge\n";

  tb.reset();
  tb.push_read(make_ar(6, 0x00010000ULL, 0, 3, BURST_INCR, 0x2)); // HPDcache uncached (ARCACHE=4'b0010)
  tb.push_read(make_ar(7, 0x00010008ULL, 0, 3, BURST_INCR, 0x2)); // contiguous addr, still uncached
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 1);
  assert(tb.mst_ar_log[0].id == 6 && tb.mst_ar_log[0].addr == 0x00010000ULL && tb.mst_ar_log[0].cache == 0x2);
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 2);
  assert(tb.mst_ar_log[1].id == 7 && tb.mst_ar_log[1].addr == 0x00010008ULL && tb.mst_ar_log[1].cache == 0x2);
  tb.drain();
  assert(tb.dut->slv_ar_cnt_o == 2 && tb.dut->mst_ar_cnt_o == 2 && tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Test (c2): ARCACHE=4'b0010 (uncached) -> 0-cycle fast-path bypass, no merge\n";

  // Verify fast-path bypass under ar_ready==0 backpressure (AXI4 ARVALID stability)
  tb.reset();
  tb.random_ar_ready = true;
  tb.ar_ready_pct = 0; // force ar_ready=0 for 3 cycles
  tb.push_read(make_ar(10, 0x00010020ULL, 1, 3, BURST_INCR, 0x2));
  for (int i = 0; i < 3; i++) {
    tb.step_cycle();
    assert(tb.mst_ar_log.empty());
  }
  tb.ar_ready_pct = 100;
  tb.random_ar_ready = false;
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 1 && tb.mst_ar_log[0].id == 10 && tb.mst_ar_log[0].addr == 0x00010020ULL);
  tb.drain();
  std::cout << "[PASS] Test (c3): Fast-path bypass maintains AXI4 ARVALID stability under backpressure\n";

  // =========================================================================
  // Test (d): Single read + watchdog timeout flush
  // =========================================================================
  tb.reset();
  tb.push_read(make_ar(7, 0x80003000ULL, 7, 3, BURST_INCR, 0xF));
  uint64_t start_cyc = tb.cycle;
  tb.step_cycle(); // cycle 0: accepted into ST_HOLD
  assert(tb.mst_ar_log.empty());
  for (int w = 0; w < 3; w++) {
    tb.step_cycle(); // 3 watchdog hold cycles
    assert(tb.mst_ar_log.empty());
  }
  tb.step_cycle(); // cycle 4: flushed on mst.ar!
  assert(tb.mst_ar_log.size() == 1);
  assert(tb.mst_ar_log[0].id == 7 && tb.mst_ar_log[0].addr == 0x80003000ULL && tb.mst_ar_log[0].len == 7);
  tb.drain();
  assert(tb.dut->slv_ar_cnt_o == 1 && tb.dut->mst_ar_cnt_o == 1 && tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Test (d): Single read flushed cleanly after WATCHDOG_CYCLES=3 (issued at delta="
            << (tb.cycle - start_cyc) << " cyc total incl. R)\n";

  // =========================================================================
  // Test (f): Pending AR flushed immediately when AW arrives
  // =========================================================================
  tb.reset();
  tb.push_read(make_ar(6, 0x80004000ULL, 7, 3, BURST_INCR, 0xF));
  tb.step_cycle(); // accepted into ST_HOLD
  assert(tb.mst_ar_log.empty());
  // Inject AW on cycle 1 (before watchdog expires!) alongside a contiguous AR1
  tb.inject_aw_next = true;
  tb.push_read(make_ar(8, 0x80004040ULL, 7, 3, BURST_INCR, 0xF));
  tb.step_cycle(); // AW forces ST_HOLD -> ST_SEND, AR1 not merged
  tb.step_cycle(); // AR0 flushed on mst.ar!
  assert(tb.mst_ar_log.size() == 1);
  assert(tb.mst_ar_log[0].id == 6 && tb.mst_ar_log[0].len == 7);
  tb.drain();
  assert(tb.mst_ar_log.size() == 2);
  assert(tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Test (f): Pending AR immediately flushed on AW arrival without merging\n";

  // =========================================================================
  // Test (g): 256-beat limit (128+128=256 merges; 129+128=257 does not merge)
  // =========================================================================
  tb.reset();
  tb.push_read(make_ar(1, 0x80005000ULL, 127, 3, BURST_INCR, 0xF)); // 128 beats = 1024 B
  tb.push_read(make_ar(2, 0x80005400ULL, 127, 3, BURST_INCR, 0xF)); // 128 beats = 1024 B -> 256 beats total
  tb.drain();
  assert(tb.mst_ar_log.size() == 1 && tb.mst_ar_log[0].len == 255);
  assert(tb.dut->merged_ar_cnt_o == 1);

  tb.reset();
  tb.push_read(make_ar(1, 0x80006000ULL, 128, 3, BURST_INCR, 0xF)); // 129 beats = 1032 B
  tb.push_read(make_ar(2, 0x80006408ULL, 127, 3, BURST_INCR, 0xF)); // 128 beats -> 257 > 256 -> NO merge
  tb.drain();
  assert(tb.mst_ar_log.size() == 2 && tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Test (g): 256-beat limit (128+128 merges to len=255; 129+128 stays 2 txns)\n";

  // =========================================================================
  // Test (h): !id_inflight[id1] rule - older read with id1=9 still in flight
  // =========================================================================
  tb.reset();
  tb.max_r_delay = 20; // keep older id=9 read in flight
  tb.push_read(make_ar(9, 0x80007800ULL, 1, 3, BURST_INCR, 0xF));
  for (int i = 0; i < 6; i++) tb.step_cycle(); // flush older id=9 onto mst.ar (now id_inflight[9]==1)
  assert(tb.mst_ar_log.size() == 1 && tb.mst_ar_log[0].id == 9);
  // Now send contiguous pair (id0=1, id1=9) while id=9 is still in flight
  tb.push_read(make_ar(1, 0x80007000ULL, 7, 3, BURST_INCR, 0xF));
  tb.push_read(make_ar(9, 0x80007040ULL, 7, 3, BURST_INCR, 0xF));
  tb.drain();
  assert(tb.mst_ar_log.size() == 3 && tb.dut->merged_ar_cnt_o == 0);
  tb.max_r_delay = 0;
  std::cout << "[PASS] Test (h): !id_inflight[id1] prevents merging when older id1 read is in flight\n";

  // =========================================================================
  // Test (e): Randomized stress with backpressure + OoO / interleaved R
  //           across different ARIDs, contiguous pairs, 4KiB crossings,
  //           MMIO, same-ID in-flight hazard, and occasional AW pulses
  // =========================================================================
  tb.reset();
  tb.random_ar_ready = true;
  tb.random_r_ready  = true;
  tb.random_ooo_r    = true;
  tb.ar_ready_pct    = 45;
  tb.r_ready_pct     = 50;
  tb.max_r_delay     = 8;

  std::mt19937 gen(0x12345678);
  const int NUM_ITERS = 300;
  int total_slv_reqs = 0;

  for (int it = 0; it < NUM_ITERS; it++) {
    int mode = gen() % 6;
    if (mode <= 2) {
      // Contiguous pair within same 4 KiB page (high chance of merge!)
      uint64_t page = (0x80000000ULL + ((gen() % 16) << 12));
      uint64_t off  = (gen() % 28) * 64; // 0..1792, well inside 4KiB
      uint8_t  len0 = (gen() % 8);       // 1..8 beats (8..64 B)
      uint8_t  len1 = (gen() % 8);
      uint8_t  id0  = gen() % 16;
      uint8_t  id1  = gen() % 16;
      uint64_t addr0 = page + off;
      uint64_t addr1 = addr0 + (uint64_t)(len0 + 1) * 8;
      tb.push_read(make_ar(id0, addr0, len0, 3, BURST_INCR, 0xF));
      tb.push_read(make_ar(id1, addr1, len1, 3, BURST_INCR, 0xF));
      total_slv_reqs += 2;
    } else if (mode == 3) {
      // 4 KiB boundary pair
      uint64_t page = (0x80010000ULL + ((gen() % 8) << 12));
      uint8_t  id0  = gen() % 16;
      uint8_t  id1  = gen() % 16;
      tb.push_read(make_ar(id0, page + 0xFC0, 7, 3, BURST_INCR, 0xF));
      tb.push_read(make_ar(id1, page + 0x1000, 7, 3, BURST_INCR, 0xF));
      total_slv_reqs += 2;
    } else if (mode == 4) {
      // Mix of MMIO (4'b0000) and HPDcache uncached (4'b0010) -> fast-path bypass, no merge
      uint64_t base = 0x10000000ULL + ((gen() % 64) * 16);
      uint8_t  cache_val = (gen() % 2) ? 0x0 : 0x2;
      tb.push_read(make_ar(gen() % 16, base,     0, 3, BURST_INCR, cache_val));
      tb.push_read(make_ar(gen() % 16, base + 8, 0, 3, BURST_INCR, cache_val));
      total_slv_reqs += 2;
    } else {
      // Random single read (sometimes FIXED or different size)
      uint64_t addr  = 0x80020000ULL + ((gen() % 256) * 16);
      uint8_t  size  = (gen() % 2) ? 3 : 2;
      uint8_t  burst = (gen() % 4 == 0) ? BURST_FIXED : BURST_INCR;
      uint8_t  len   = gen() % 4;
      tb.push_read(make_ar(gen() % 16, addr, len, size, burst, 0xF));
      total_slv_reqs += 1;
    }

    // Step a few random cycles between bursts (0..5) and occasionally pulse AW
    int gap = gen() % 5;
    for (int g = 0; g < gap; g++) {
      if ((gen() % 20) == 0) tb.inject_aw_next = true;
      tb.step_cycle();
    }
  }

  tb.drain(200000);
  assert((int)tb.dut->slv_ar_cnt_o == total_slv_reqs);
  assert(tb.dut->merged_ar_cnt_o > 50); // ensure substantial merging actually occurred
  std::cout << "[PASS] Test (e): Randomized stress (" << total_slv_reqs << " slave ARs -> "
            << tb.dut->mst_ar_cnt_o << " master ARs, " << tb.dut->merged_ar_cnt_o
            << " merged) with random ar_ready/r_ready backpressure & OoO/interleaved R returns!\n";

  std::cout << "ALL STANDALONE TESTS PASSED!\n";
  return 0;
}
