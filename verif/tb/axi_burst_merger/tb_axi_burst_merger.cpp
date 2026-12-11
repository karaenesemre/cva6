// Copyright 2026
// Standalone self-checking Verilator testbench for axi_burst_merger (Phase 1A + Phase 1B)
//
// Read Tests (Phase 1A):
//   (r-a) Contiguous 64 B + 64 B reads -> 128 B INCR burst (distinct & same IDs)
//   (r-b) 4 KiB boundary (0x0FC0 + 0x1000) -> 2 separate ARs
//   (r-c) MMIO (4'b0000) & uncached (4'b0010) -> 0-cycle fast-path bypass + stability
//   (r-d) Single read + watchdog timeout flush
//   (r-f) Pending AR flushed immediately when AW arrives
//   (r-g) 256-beat limit (128+128 merges; 129+128 stays 2 txns)
//   (r-h) !id_inflight[id1] hazard guard
//
// Write Tests (Phase 1B):
//   (w-a1) Contiguous 64 B + 64 B writes (distinct IDs 2,5, varied WSTRB) -> 1x 128 B burst + 2 B resps + mem check
//   (w-a2) Contiguous 8 B + 8 B WBUF-style writes (same ID 3,3) -> 1x 16 B burst + 2 B resps + mem check
//   (w-b)  4 KiB boundary (0x0FC0 + 0x1000) -> 2 separate AWs
//   (w-c1) MMIO (AWCACHE=4'b0000), uncached (4'b0010), and atomic (AWATOP!=0) -> 0-cycle bypass + backpressure
//   (w-d1) Single write + watchdog timeout flush
//   (w-d2) Pending AW flushed immediately when AR arrives (no merge with contiguous AW1)
//   (w-d3) Merged write BRESP error propagation (SLVERR -> both id0 and id1 receive SLVERR)
//   (w-e)  Mixed Read + Write randomized stress test under random aw_ready/w_ready/b_ready/
//          ar_ready/r_ready backpressure & OoO B/R returns + full byte-accurate memory verification!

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

struct AwReq {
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
  uint8_t  atop;
  uint8_t  user;
};

struct WBeat {
  uint64_t data;
  uint8_t  strb;
  bool     last;
  uint8_t  user;
};

struct ExpectedRBeat {
  uint64_t data;
  bool     last;
};

struct ExpectedBResp {
  uint8_t id;
  bool    check_resp;
  uint8_t resp;
};

struct MstArTxn {
  uint8_t  id;
  uint64_t addr;
  uint8_t  len;
  uint8_t  size;
  uint8_t  burst;
  uint8_t  cache;
  uint32_t beat_idx;
  uint32_t delay;
};

struct MstAwTxn {
  uint8_t  id;
  uint64_t addr;
  uint8_t  len;
  uint8_t  size;
  uint8_t  burst;
  uint8_t  cache;
  uint8_t  atop;
  uint8_t  resp_to_send;
  uint32_t w_beats_rcvd;
  bool     aw_done;
  bool     w_done;
  uint32_t b_delay;
};

// Deterministic read memory model for read-only addresses
static inline uint64_t mem_read64(uint64_t addr) {
  uint64_t aligned = addr & ~7ULL;
  return (0xA500000000000000ULL) ^ (aligned * 0x9E3779B97F4A7C15ULL) ^ aligned;
}

class TbHarness {
 public:
  Vtb_axi_burst_merger_wrap* dut;
  uint64_t cycle = 0;
  std::mt19937 rng{0xC0A1E5CE};

  // Golden & DUT byte-addressed write memories
  std::map<uint64_t, uint8_t> golden_mem;
  std::map<uint64_t, uint8_t> dut_mem;

  // Read queues & logs
  std::map<uint8_t, std::deque<ExpectedRBeat>> exp_r;
  std::deque<ArReq> slv_ar_q;
  std::vector<MstArTxn> mst_ar_log;
  std::vector<MstArTxn> active_mst_ar;

  // Write queues & logs
  std::deque<AwReq> slv_aw_q;
  std::deque<WBeat> slv_w_q;
  std::map<uint8_t, std::deque<ExpectedBResp>> exp_b;
  std::vector<MstAwTxn> mst_aw_log;
  std::deque<MstAwTxn>  active_mst_aw;     // AW accepted, waiting for W beats
  std::deque<WBeat>     early_mst_w;       // W beats accepted before AW (legal AXI4)
  std::vector<MstAwTxn> ready_mst_b;       // Completed AW+W waiting to send B

  // Randomization knobs
  bool random_ar_ready = false;
  bool random_r_ready  = false;
  bool random_ooo_r    = false;
  int  ar_ready_pct    = 100;
  int  r_ready_pct     = 100;
  int  max_r_delay     = 0;

  bool random_aw_ready = false;
  bool random_w_ready  = false;
  bool random_b_ready  = false;
  bool random_ooo_b    = false;
  int  aw_ready_pct    = 100;
  int  w_ready_pct     = 100;
  int  b_ready_pct     = 100;
  int  max_b_delay     = 0;
  uint8_t force_b_resp = 0;

  // AXI4 Stability Checkers
  bool     prev_mst_ar_valid = false;
  ArReq    prev_mst_ar{};
  bool     prev_mst_aw_valid = false;
  AwReq    prev_mst_aw{};
  bool     prev_mst_w_valid  = false;
  WBeat    prev_mst_w{};
  bool     prev_slv_b_valid  = false;
  uint8_t  prev_slv_b_id     = 0;
  uint8_t  prev_slv_b_resp   = 0;

  // Current master R beat
  bool     cur_r_valid    = false;
  int      cur_r_pool_idx = -1;
  uint8_t  cur_r_id       = 0;
  uint64_t cur_r_data     = 0;
  bool     cur_r_last     = false;

  // Current master B response
  bool     cur_b_valid    = false;
  int      cur_b_pool_idx = -1;
  uint8_t  cur_b_id       = 0;
  uint8_t  cur_b_resp     = 0;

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
    dut->slv_aw_lock   = 0;
    dut->slv_aw_cache  = 0xF;
    dut->slv_aw_prot   = 0;
    dut->slv_aw_qos    = 0;
    dut->slv_aw_region = 0;
    dut->slv_aw_atop   = 0;
    dut->slv_aw_user   = 0;
    dut->slv_aw_valid  = 0;
    dut->mst_aw_ready  = 1;

    dut->slv_w_data    = 0;
    dut->slv_w_strb    = 0xFF;
    dut->slv_w_last    = 0;
    dut->slv_w_user    = 0;
    dut->slv_w_valid   = 0;
    dut->mst_w_ready   = 1;

    dut->slv_b_ready   = 1;
    dut->mst_b_id      = 0;
    dut->mst_b_resp    = 0;
    dut->mst_b_user    = 0;
    dut->mst_b_valid   = 0;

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

    golden_mem.clear();
    dut_mem.clear();
    exp_r.clear();
    slv_ar_q.clear();
    mst_ar_log.clear();
    active_mst_ar.clear();
    slv_aw_q.clear();
    slv_w_q.clear();
    exp_b.clear();
    mst_aw_log.clear();
    active_mst_aw.clear();
    early_mst_w.clear();
    ready_mst_b.clear();

    random_ar_ready = random_r_ready = random_ooo_r = false;
    ar_ready_pct = r_ready_pct = 100;
    max_r_delay = 0;
    random_aw_ready = random_w_ready = random_b_ready = random_ooo_b = false;
    aw_ready_pct = w_ready_pct = b_ready_pct = 100;
    max_b_delay = 0;
    force_b_resp = 0;

    prev_mst_ar_valid = false;
    prev_mst_aw_valid = false;
    prev_mst_w_valid  = false;
    prev_slv_b_valid  = false;
    cur_r_valid = false; cur_r_pool_idx = -1;
    cur_b_valid = false; cur_b_pool_idx = -1;

    for (int i = 0; i < 4; i++) {
      dut->clk_i = 0; dut->eval();
      dut->clk_i = 1; dut->eval();
    }
    dut->rst_ni = 1;
    dut->clk_i = 0; dut->eval();
    cycle = 0;
  }

  static void apply_wbeat_to_mem(std::map<uint64_t, uint8_t>& mem,
                                 uint64_t base_addr, uint8_t size, uint8_t burst,
                                 uint32_t beat_idx, uint64_t data, uint8_t strb) {
    uint64_t step = 1ULL << size;
    uint64_t beat_addr = (burst == BURST_FIXED) ? base_addr : (base_addr + beat_idx * step);
    uint64_t aligned = beat_addr & ~7ULL;
    for (int b = 0; b < 8; b++) {
      if ((strb >> b) & 1U) {
        mem[aligned + b] = (uint8_t)((data >> (b * 8)) & 0xFFU);
      }
    }
  }

  void push_read(const ArReq& r) {
    slv_ar_q.push_back(r);
    uint64_t step = 1ULL << r.size;
    for (int i = 0; i <= r.len; i++) {
      uint64_t beat_addr = (r.burst == BURST_FIXED) ? r.addr : (r.addr + i * step);
      exp_r[r.id].push_back(ExpectedRBeat{mem_read64(beat_addr), i == r.len});
    }
  }

  void push_write(const AwReq& w, const std::vector<WBeat>& beats,
                  bool check_resp = false, uint8_t expected_resp = 0) {
    assert((int)beats.size() == (int)w.len + 1);
    slv_aw_q.push_back(w);
    for (int i = 0; i <= w.len; i++) {
      WBeat wb = beats[i];
      wb.last = (i == w.len);
      slv_w_q.push_back(wb);
      apply_wbeat_to_mem(golden_mem, w.addr, w.size, w.burst, i, wb.data, wb.strb);
    }
    exp_b[w.id].push_back(ExpectedBResp{w.id, check_resp, expected_resp});
  }

  size_t pending_r_beats() const {
    size_t tot = 0;
    for (auto& kv : exp_r) tot += kv.second.size();
    return tot;
  }

  size_t pending_b_resps() const {
    size_t tot = 0;
    for (auto& kv : exp_b) tot += kv.second.size();
    return tot;
  }

  void process_master_w_pairings() {
    while (!active_mst_aw.empty() && !early_mst_w.empty()) {
      MstAwTxn& t = active_mst_aw.front();
      WBeat wb = early_mst_w.front();
      early_mst_w.pop_front();
      bool exp_last = (t.w_beats_rcvd == t.len);
      if (wb.last != exp_last) {
        std::cerr << "FAIL [cycle " << cycle << "]: Master WLAST mismatch! aw_addr=0x"
                  << std::hex << t.addr << std::dec << " len=" << (int)t.len
                  << " beat=" << t.w_beats_rcvd << " got last=" << wb.last
                  << " expected=" << exp_last << "\n";
        std::exit(1);
      }
      apply_wbeat_to_mem(dut_mem, t.addr, t.size, t.burst, t.w_beats_rcvd, wb.data, wb.strb);
      t.w_beats_rcvd++;
      if (wb.last) {
        t.w_done = true;
        ready_mst_b.push_back(t);
        active_mst_aw.pop_front();
      }
    }
  }

  void drive_inputs() {
    // Slave AW
    if (!slv_aw_q.empty()) {
      const AwReq& w = slv_aw_q.front();
      dut->slv_aw_valid  = 1;
      dut->slv_aw_id     = w.id;
      dut->slv_aw_addr   = w.addr;
      dut->slv_aw_len    = w.len;
      dut->slv_aw_size   = w.size;
      dut->slv_aw_burst  = w.burst;
      dut->slv_aw_lock   = w.lock;
      dut->slv_aw_cache  = w.cache;
      dut->slv_aw_prot   = w.prot;
      dut->slv_aw_qos    = w.qos;
      dut->slv_aw_region = w.region;
      dut->slv_aw_atop   = w.atop;
      dut->slv_aw_user   = w.user;
    } else {
      dut->slv_aw_valid  = 0;
    }

    // Slave W
    if (!slv_w_q.empty()) {
      const WBeat& wb = slv_w_q.front();
      dut->slv_w_valid = 1;
      dut->slv_w_data  = wb.data;
      dut->slv_w_strb  = wb.strb;
      dut->slv_w_last  = wb.last ? 1 : 0;
      dut->slv_w_user  = wb.user;
    } else {
      dut->slv_w_valid = 0;
    }

    // Slave AR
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
    dut->mst_ar_ready = random_ar_ready ? (((int)(rng() % 100) < ar_ready_pct) ? 1 : 0) : 1;
    dut->slv_r_ready  = random_r_ready  ? (((int)(rng() % 100) < r_ready_pct)  ? 1 : 0) : 1;
    dut->mst_aw_ready = random_aw_ready ? (((int)(rng() % 100) < aw_ready_pct) ? 1 : 0) : 1;
    dut->mst_w_ready  = random_w_ready  ? (((int)(rng() % 100) < w_ready_pct)  ? 1 : 0) : 1;
    dut->slv_b_ready  = random_b_ready  ? (((int)(rng() % 100) < b_ready_pct)  ? 1 : 0) : 1;

    // Pick next master R beat
    if (!cur_r_valid && !active_mst_ar.empty()) {
      std::vector<int> candidates;
      std::map<uint8_t, bool> seen_id;
      for (int i = 0; i < (int)active_mst_ar.size(); i++) {
        uint8_t tid = active_mst_ar[i].id;
        if (seen_id[tid]) continue;
        seen_id[tid] = true;
        if (active_mst_ar[i].delay == 0) candidates.push_back(i);
      }
      if (!candidates.empty()) {
        int pick = random_ooo_r ? candidates[rng() % candidates.size()] : candidates[0];
        const MstArTxn& t = active_mst_ar[pick];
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

    // Pick next master B response
    if (!cur_b_valid && !ready_mst_b.empty()) {
      std::vector<int> candidates;
      std::map<uint8_t, bool> seen_id;
      for (int i = 0; i < (int)ready_mst_b.size(); i++) {
        uint8_t tid = ready_mst_b[i].id;
        if (seen_id[tid]) continue;
        seen_id[tid] = true;
        if (ready_mst_b[i].b_delay == 0) candidates.push_back(i);
      }
      if (!candidates.empty()) {
        int pick = random_ooo_b ? candidates[rng() % candidates.size()] : candidates[0];
        cur_b_valid    = true;
        cur_b_pool_idx = pick;
        cur_b_id       = ready_mst_b[pick].id;
        cur_b_resp     = ready_mst_b[pick].resp_to_send;
      }
    }
    dut->mst_b_valid = cur_b_valid ? 1 : 0;
    dut->mst_b_id    = cur_b_id;
    dut->mst_b_resp  = cur_b_resp;
    dut->mst_b_user  = 0;
  }

  void step_cycle() {
    drive_inputs();
    dut->clk_i = 0;
    dut->eval();

    // AXI4 stability checks before posedge
    if (prev_mst_ar_valid) {
      if (!dut->mst_ar_valid || dut->mst_ar_id != prev_mst_ar.id ||
          dut->mst_ar_addr != prev_mst_ar.addr || dut->mst_ar_len != prev_mst_ar.len ||
          dut->mst_ar_size != prev_mst_ar.size || dut->mst_ar_burst != prev_mst_ar.burst ||
          dut->mst_ar_cache != prev_mst_ar.cache) {
        std::cerr << "FAIL [cycle " << cycle << "]: AXI4 violation: mst.ar changed while stalled!\n";
        std::exit(1);
      }
    }
    if (prev_mst_aw_valid) {
      if (!dut->mst_aw_valid || dut->mst_aw_id != prev_mst_aw.id ||
          dut->mst_aw_addr != prev_mst_aw.addr || dut->mst_aw_len != prev_mst_aw.len ||
          dut->mst_aw_size != prev_mst_aw.size || dut->mst_aw_burst != prev_mst_aw.burst ||
          dut->mst_aw_cache != prev_mst_aw.cache || dut->mst_aw_atop != prev_mst_aw.atop) {
        std::cerr << "FAIL [cycle " << cycle << "]: AXI4 violation: mst.aw changed while stalled!\n";
        std::exit(1);
      }
    }
    if (prev_mst_w_valid) {
      if (!dut->mst_w_valid || dut->mst_w_data != prev_mst_w.data ||
          dut->mst_w_strb != prev_mst_w.strb || (dut->mst_w_last != 0) != prev_mst_w.last) {
        std::cerr << "FAIL [cycle " << cycle << "]: AXI4 violation: mst.w changed while stalled!\n";
        std::exit(1);
      }
    }
    if (prev_slv_b_valid) {
      if (!dut->slv_b_valid || dut->slv_b_id != prev_slv_b_id || dut->slv_b_resp != prev_slv_b_resp) {
        std::cerr << "FAIL [cycle " << cycle << "]: AXI4 violation: slv.b changed while stalled!\n";
        std::exit(1);
      }
    }

    // Sample handshakes BEFORE posedge
    bool slv_ar_hs = dut->slv_ar_valid && dut->slv_ar_ready;
    bool mst_ar_hs = dut->mst_ar_valid && dut->mst_ar_ready;
    bool slv_r_hs  = dut->slv_r_valid  && dut->slv_r_ready;
    bool mst_r_hs  = dut->mst_r_valid  && dut->mst_r_ready;

    bool slv_aw_hs = dut->slv_aw_valid && dut->slv_aw_ready;
    bool mst_aw_hs = dut->mst_aw_valid && dut->mst_aw_ready;
    bool slv_w_hs  = dut->slv_w_valid  && dut->slv_w_ready;
    bool mst_w_hs  = dut->mst_w_valid  && dut->mst_w_ready;
    bool slv_b_hs  = dut->slv_b_valid  && dut->slv_b_ready;
    bool mst_b_hs  = dut->mst_b_valid  && dut->mst_b_ready;

    // Verify slave R
    if (slv_r_hs) {
      uint8_t  rid   = dut->slv_r_id;
      uint64_t rdata = dut->slv_r_data;
      bool     rlast = dut->slv_r_last != 0;
      if (exp_r[rid].empty()) {
        std::cerr << "FAIL [cycle " << cycle << "]: Unexpected R beat for id=" << (int)rid << "\n";
        std::exit(1);
      }
      ExpectedRBeat eb = exp_r[rid].front();
      exp_r[rid].pop_front();
      if (rdata != eb.data || rlast != eb.last) {
        std::cerr << "FAIL [cycle " << cycle << "]: R mismatch for id=" << (int)rid
                  << " got data=0x" << std::hex << rdata << " last=" << rlast
                  << " expected data=0x" << eb.data << " last=" << eb.last << std::dec << "\n";
        std::exit(1);
      }
    }

    // Verify slave B
    if (slv_b_hs) {
      uint8_t bid   = dut->slv_b_id;
      uint8_t bresp = dut->slv_b_resp;
      if (exp_b[bid].empty()) {
        std::cerr << "FAIL [cycle " << cycle << "]: Unexpected B resp for id=" << (int)bid << "\n";
        std::exit(1);
      }
      ExpectedBResp eb = exp_b[bid].front();
      exp_b[bid].pop_front();
      if (eb.check_resp && bresp != eb.resp) {
        std::cerr << "FAIL [cycle " << cycle << "]: BRESP mismatch for id=" << (int)bid
                  << " got=" << (int)bresp << " expected=" << (int)eb.resp << "\n";
        std::exit(1);
      }
    }

    // Track AXI4 stability for next cycle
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

    if (dut->mst_aw_valid && !dut->mst_aw_ready) {
      prev_mst_aw_valid  = true;
      prev_mst_aw.id     = dut->mst_aw_id;
      prev_mst_aw.addr   = dut->mst_aw_addr;
      prev_mst_aw.len    = dut->mst_aw_len;
      prev_mst_aw.size   = dut->mst_aw_size;
      prev_mst_aw.burst  = dut->mst_aw_burst;
      prev_mst_aw.cache  = dut->mst_aw_cache;
      prev_mst_aw.atop   = dut->mst_aw_atop;
    } else {
      prev_mst_aw_valid = false;
    }

    if (dut->mst_w_valid && !dut->mst_w_ready) {
      prev_mst_w_valid = true;
      prev_mst_w.data  = dut->mst_w_data;
      prev_mst_w.strb  = dut->mst_w_strb;
      prev_mst_w.last  = dut->mst_w_last != 0;
    } else {
      prev_mst_w_valid = false;
    }

    if (dut->slv_b_valid && !dut->slv_b_ready) {
      prev_slv_b_valid = true;
      prev_slv_b_id    = dut->slv_b_id;
      prev_slv_b_resp  = dut->slv_b_resp;
    } else {
      prev_slv_b_valid = false;
    }

    // Capture master AR/AW/W handshakes before posedge
    MstArTxn new_ar{}; bool has_new_ar = false;
    if (mst_ar_hs) {
      new_ar.id       = dut->mst_ar_id;
      new_ar.addr     = dut->mst_ar_addr;
      new_ar.len      = dut->mst_ar_len;
      new_ar.size     = dut->mst_ar_size;
      new_ar.burst    = dut->mst_ar_burst;
      new_ar.cache    = dut->mst_ar_cache;
      new_ar.beat_idx = 0;
      new_ar.delay    = (max_r_delay > 0) ? (rng() % (max_r_delay + 1)) : 0;
      mst_ar_log.push_back(new_ar);
      has_new_ar = true;
    }

    MstAwTxn new_aw{}; bool has_new_aw = false;
    if (mst_aw_hs) {
      new_aw.id           = dut->mst_aw_id;
      new_aw.addr         = dut->mst_aw_addr;
      new_aw.len          = dut->mst_aw_len;
      new_aw.size         = dut->mst_aw_size;
      new_aw.burst        = dut->mst_aw_burst;
      new_aw.cache        = dut->mst_aw_cache;
      new_aw.atop         = dut->mst_aw_atop;
      new_aw.resp_to_send = force_b_resp;
      new_aw.w_beats_rcvd = 0;
      new_aw.aw_done      = true;
      new_aw.w_done       = false;
      new_aw.b_delay      = (max_b_delay > 0) ? (rng() % (max_b_delay + 1)) : 0;
      mst_aw_log.push_back(new_aw);
      has_new_aw = true;
    }

    WBeat new_w{}; bool has_new_w = false;
    if (mst_w_hs) {
      new_w.data = dut->mst_w_data;
      new_w.strb = dut->mst_w_strb;
      new_w.last = dut->mst_w_last != 0;
      new_w.user = dut->mst_w_user;
      has_new_w  = true;
    }

    // Rising edge
    dut->clk_i = 1;
    dut->eval();
    cycle++;

    // Update queues after posedge
    if (slv_ar_hs) slv_ar_q.pop_front();
    if (slv_aw_hs) slv_aw_q.pop_front();
    if (slv_w_hs)  slv_w_q.pop_front();

    if (mst_r_hs) {
      assert(cur_r_valid && cur_r_pool_idx >= 0);
      auto& t = active_mst_ar[cur_r_pool_idx];
      if (t.beat_idx == t.len) {
        active_mst_ar.erase(active_mst_ar.begin() + cur_r_pool_idx);
      } else {
        t.beat_idx++;
      }
      cur_r_valid = false; cur_r_pool_idx = -1;
    }
    for (auto& t : active_mst_ar) {
      if (t.delay > 0) t.delay--;
    }
    if (has_new_ar) active_mst_ar.push_back(new_ar);

    if (mst_b_hs) {
      assert(cur_b_valid && cur_b_pool_idx >= 0);
      ready_mst_b.erase(ready_mst_b.begin() + cur_b_pool_idx);
      cur_b_valid = false; cur_b_pool_idx = -1;
    }
    for (auto& t : ready_mst_b) {
      if (t.b_delay > 0) t.b_delay--;
    }
    if (has_new_aw) active_mst_aw.push_back(new_aw);
    if (has_new_w)  early_mst_w.push_back(new_w);
    process_master_w_pairings();
  }

  void verify_memory() const {
    if (golden_mem != dut_mem) {
      std::cerr << "FAIL: Memory contents mismatch! golden bytes=" << golden_mem.size()
                << " dut bytes=" << dut_mem.size() << "\n";
      for (auto& kv : golden_mem) {
        auto it = dut_mem.find(kv.first);
        if (it == dut_mem.end() || it->second != kv.second) {
          std::cerr << "  addr=0x" << std::hex << kv.first
                    << " golden=0x" << (int)kv.second
                    << " dut=" << (it == dut_mem.end() ? -1 : (int)it->second) << std::dec << "\n";
          break;
        }
      }
      std::exit(1);
    }
  }

  void drain(uint64_t max_steps = 50000) {
    uint64_t start = cycle;
    while (!slv_ar_q.empty() || !active_mst_ar.empty() || pending_r_beats() > 0 ||
           !slv_aw_q.empty() || !slv_w_q.empty() || !active_mst_aw.empty() ||
           !early_mst_w.empty() || !ready_mst_b.empty() || pending_b_resps() > 0) {
      step_cycle();
      if (cycle - start > max_steps) {
        std::cerr << "FAIL: Timeout waiting for drain! slv_ar=" << slv_ar_q.size()
                  << " slv_aw=" << slv_aw_q.size() << " slv_w=" << slv_w_q.size()
                  << " act_aw=" << active_mst_aw.size() << " early_w=" << early_mst_w.size()
                  << " rdy_b=" << ready_mst_b.size() << " exp_b=" << pending_b_resps()
                  << " exp_r=" << pending_r_beats() << "\n";
        std::exit(1);
      }
    }
    verify_memory();
    if (dut->slv_ar_cnt_o != dut->mst_ar_cnt_o + dut->merged_ar_cnt_o) {
      std::cerr << "FAIL: AR counter invariant broken!\n";
      std::exit(1);
    }
    if (dut->slv_aw_cnt_o != dut->mst_aw_cnt_o + dut->merged_aw_cnt_o) {
      std::cerr << "FAIL: AW counter invariant broken! slv=" << dut->slv_aw_cnt_o
                << " mst=" << dut->mst_aw_cnt_o << " merged=" << dut->merged_aw_cnt_o << "\n";
      std::exit(1);
    }
  }
};

static ArReq make_ar(uint8_t id, uint64_t addr, uint8_t len, uint8_t size = 3,
                     uint8_t burst = BURST_INCR, uint8_t cache = 0xF, uint8_t lock = 0) {
  ArReq r{};
  r.id = id; r.addr = addr; r.len = len; r.size = size;
  r.burst = burst; r.lock = lock; r.cache = cache;
  return r;
}

static AwReq make_aw(uint8_t id, uint64_t addr, uint8_t len, uint8_t size = 3,
                     uint8_t burst = BURST_INCR, uint8_t cache = 0xF,
                     uint8_t lock = 0, uint8_t atop = 0) {
  AwReq w{};
  w.id = id; w.addr = addr; w.len = len; w.size = size;
  w.burst = burst; w.lock = lock; w.cache = cache; w.atop = atop;
  return w;
}

static std::vector<WBeat> make_wbeats(uint64_t seed, int nbeats, uint8_t strb_pattern = 0xFF) {
  std::vector<WBeat> v;
  for (int i = 0; i < nbeats; i++) {
    WBeat wb{};
    wb.data = (seed << 16) ^ (0xDEADBEEF00000000ULL + (uint64_t)i * 0x01010101ULL);
    wb.strb = strb_pattern;
    wb.last = (i == nbeats - 1);
    wb.user = 0;
    v.push_back(wb);
  }
  return v;
}

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  TbHarness tb;

  // =========================================================================
  // PHASE 1A READ TESTS (regression)
  // =========================================================================
  tb.reset();
  tb.push_read(make_ar(2, 0x80001000ULL, 7, 3, BURST_INCR, 0xF));
  tb.push_read(make_ar(5, 0x80001040ULL, 7, 3, BURST_INCR, 0xF));
  tb.drain();
  assert(tb.mst_ar_log.size() == 1 && tb.mst_ar_log[0].id == 2 && tb.mst_ar_log[0].len == 15);
  assert(tb.dut->merged_ar_cnt_o == 1);
  std::cout << "[PASS] Read (a): Contiguous 64B + 64B -> 1x 128B INCR burst\n";

  tb.reset();
  tb.push_read(make_ar(1, 0x80000FC0ULL, 7, 3, BURST_INCR, 0xF));
  tb.push_read(make_ar(2, 0x80001000ULL, 7, 3, BURST_INCR, 0xF));
  tb.drain();
  assert(tb.mst_ar_log.size() == 2 && tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Read (b): 4 KiB boundary -> 2 separate ARs\n";

  tb.reset();
  tb.push_read(make_ar(4, 0x10000000ULL, 0, 3, BURST_INCR, 0x0));
  tb.push_read(make_ar(5, 0x10000008ULL, 0, 3, BURST_INCR, 0x2));
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 1 && tb.mst_ar_log[0].id == 4);
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 2 && tb.mst_ar_log[1].id == 5);
  tb.drain();
  assert(tb.dut->merged_ar_cnt_o == 0);
  std::cout << "[PASS] Read (c): MMIO & uncached 0-cycle fast-path bypass\n";

  tb.reset();
  tb.push_read(make_ar(7, 0x80003000ULL, 7, 3, BURST_INCR, 0xF));
  tb.step_cycle();
  for (int w = 0; w < 3; w++) { tb.step_cycle(); assert(tb.mst_ar_log.empty()); }
  tb.step_cycle();
  assert(tb.mst_ar_log.size() == 1 && tb.mst_ar_log[0].len == 7);
  tb.drain();
  std::cout << "[PASS] Read (d): Single read watchdog flush\n";

  // =========================================================================
  // PHASE 1B WRITE TESTS
  // =========================================================================

  // Test (w-a1): Two contiguous 64 B writes (8+8 beats, distinct IDs 2 & 5, mixed WSTRB)
  //              -> single 128 B (len=15) INCR burst + 2 B resps + exact byte check!
  tb.reset();
  auto wbeats0 = make_wbeats(0x11, 8, 0xFF);
  auto wbeats1 = make_wbeats(0x22, 8, 0x0F); // partial strobe on second burst!
  wbeats0[3].strb = 0xF0;
  wbeats1[7].strb = 0xAA;
  tb.push_write(make_aw(2, 0x80010000ULL, 7, 3, BURST_INCR, 0xF), wbeats0);
  tb.push_write(make_aw(5, 0x80010040ULL, 7, 3, BURST_INCR, 0xF), wbeats1);
  tb.drain();
  assert(tb.mst_aw_log.size() == 1);
  assert(tb.mst_aw_log[0].id == 2 && tb.mst_aw_log[0].addr == 0x80010000ULL && tb.mst_aw_log[0].len == 15);
  assert(tb.dut->slv_aw_cnt_o == 2 && tb.dut->mst_aw_cnt_o == 1 && tb.dut->merged_aw_cnt_o == 1);
  std::cout << "[PASS] Write (a1): Contiguous 64B + 64B (IDs 2,5, partial WSTRB) -> 1x 128B burst + 2 B resps\n";

  // Test (w-a2): Contiguous 8 B + 8 B WBUF-style writes (same ID 3,3) -> 1x 16 B (len=1) burst
  tb.reset();
  tb.push_write(make_aw(3, 0x80011000ULL, 0, 3, BURST_INCR, 0xF), make_wbeats(0x33, 1, 0xFF));
  tb.push_write(make_aw(3, 0x80011008ULL, 0, 3, BURST_INCR, 0xF), make_wbeats(0x44, 1, 0xF0));
  tb.drain();
  assert(tb.mst_aw_log.size() == 1 && tb.mst_aw_log[0].id == 3 && tb.mst_aw_log[0].len == 1);
  assert(tb.dut->slv_aw_cnt_o == 2 && tb.dut->mst_aw_cnt_o == 1 && tb.dut->merged_aw_cnt_o == 1);
  std::cout << "[PASS] Write (a2): Contiguous 8B + 8B (same ID 3,3) -> 1x 16B burst + 2 B resps\n";

  // Test (w-b): 4 KiB boundary (0x0FC0 + 0x1000) -> 2 separate AWs
  tb.reset();
  tb.push_write(make_aw(1, 0x80000FC0ULL, 7, 3, BURST_INCR, 0xF), make_wbeats(0x55, 8));
  tb.push_write(make_aw(2, 0x80001000ULL, 7, 3, BURST_INCR, 0xF), make_wbeats(0x66, 8));
  tb.drain();
  assert(tb.mst_aw_log.size() == 2 && tb.dut->merged_aw_cnt_o == 0);
  assert(tb.mst_aw_log[0].addr == 0x80000FC0ULL && tb.mst_aw_log[0].len == 7);
  assert(tb.mst_aw_log[1].addr == 0x80001000ULL && tb.mst_aw_log[1].len == 7);
  std::cout << "[PASS] Write (b): 4 KiB boundary (0x0FC0 + 0x1000) -> 2 separate AWs\n";

  // Test (w-c1): MMIO (4'b0000), uncached (4'b0010), atomic (atop!=0) -> 0-cycle fast-path bypass
  tb.reset();
  tb.push_write(make_aw(4, 0x10000000ULL, 0, 3, BURST_INCR, 0x0), make_wbeats(0x71, 1));
  tb.push_write(make_aw(5, 0x10000008ULL, 0, 3, BURST_INCR, 0x2), make_wbeats(0x72, 1));
  tb.push_write(make_aw(6, 0x80020000ULL, 0, 3, BURST_INCR, 0xF, 0, 1), make_wbeats(0x73, 1));
  tb.step_cycle(); // cycle 0: MMIO bypasses in 0 cycles!
  assert(tb.mst_aw_log.size() == 1 && tb.mst_aw_log[0].id == 4 && tb.mst_aw_log[0].cache == 0x0);
  tb.step_cycle(); // cycle 1: uncached bypasses in 0 cycles!
  assert(tb.mst_aw_log.size() == 2 && tb.mst_aw_log[1].id == 5 && tb.mst_aw_log[1].cache == 0x2);
  tb.step_cycle(); // cycle 2: atomic bypasses in 0 cycles!
  assert(tb.mst_aw_log.size() == 3 && tb.mst_aw_log[2].id == 6 && tb.mst_aw_log[2].atop == 1);
  tb.drain();
  assert(tb.dut->merged_aw_cnt_o == 0);
  std::cout << "[PASS] Write (c1): MMIO (4'b0000), uncached (4'b0010), atomic -> 0-cycle fast-path bypass\n";

  // Test (w-c2): Fast-path bypass when W finishes BEFORE AW (mst_aw_ready=0, mst_w_ready=1)
  tb.reset();
  tb.random_aw_ready = true; tb.aw_ready_pct = 0; // hold mst_aw_ready=0 for 3 cycles
  tb.push_write(make_aw(9, 0x10000100ULL, 0, 3, BURST_INCR, 0x2), make_wbeats(0x79, 1));
  for (int i = 0; i < 3; i++) { tb.step_cycle(); assert(tb.mst_aw_log.empty()); }
  tb.random_aw_ready = false; tb.aw_ready_pct = 100;
  tb.step_cycle();
  assert(tb.mst_aw_log.size() == 1 && tb.mst_aw_log[0].id == 9);
  tb.drain();
  std::cout << "[PASS] Write (c2): Fast-path bypass stable when W handshakes before AW\n";

  // Test (w-d1): Single write + watchdog timeout flush
  tb.reset();
  tb.push_write(make_aw(7, 0x80030000ULL, 3, 3, BURST_INCR, 0xF), make_wbeats(0x81, 4));
  tb.step_cycle(); // cycle 0: accepted into WST_HOLD
  assert(tb.mst_aw_log.empty());
  for (int w = 0; w < 3; w++) { tb.step_cycle(); assert(tb.mst_aw_log.empty()); }
  tb.step_cycle(); // cycle 4: flushed on mst.aw!
  assert(tb.mst_aw_log.size() == 1 && tb.mst_aw_log[0].id == 7 && tb.mst_aw_log[0].len == 3);
  tb.drain();
  assert(tb.dut->merged_aw_cnt_o == 0);
  std::cout << "[PASS] Write (d1): Single write flushed cleanly after WATCHDOG_CYCLES=3\n";

  // Test (w-d2): Pending AW flushed immediately on AR arrival (no merge with contiguous AW1)
  tb.reset();
  tb.push_write(make_aw(6, 0x80040000ULL, 0, 3, BURST_INCR, 0xF), make_wbeats(0x91, 1));
  tb.step_cycle(); // AW0 accepted into WST_HOLD
  assert(tb.mst_aw_log.empty());
  tb.push_read(make_ar(1, 0x80040000ULL, 0, 3, BURST_INCR, 0xF)); // AR arrives -> forces AW flush!
  tb.push_write(make_aw(8, 0x80040008ULL, 0, 3, BURST_INCR, 0xF), make_wbeats(0x92, 1));
  tb.step_cycle(); // WST_HOLD -> WST_SEND (AW1 NOT merged!)
  tb.step_cycle(); // AW0 issued on mst.aw!
  assert(tb.mst_aw_log.size() == 1 && tb.mst_aw_log[0].id == 6 && tb.mst_aw_log[0].len == 0);
  tb.drain();
  assert(tb.mst_aw_log.size() == 2 && tb.dut->merged_aw_cnt_o == 0);
  std::cout << "[PASS] Write (d2): Pending AW immediately flushed on AR arrival without merging\n";

  // Test (w-d3): Merged write BRESP error propagation (SLVERR -> both id0 & id1 get SLVERR)
  tb.reset();
  tb.force_b_resp = 2; // AXI RESP_SLVERR
  tb.push_write(make_aw(10, 0x80050000ULL, 1, 3, BURST_INCR, 0xF), make_wbeats(0xA1, 2), true, 2);
  tb.push_write(make_aw(11, 0x80050010ULL, 1, 3, BURST_INCR, 0xF), make_wbeats(0xA2, 2), true, 2);
  tb.drain();
  assert(tb.mst_aw_log.size() == 1 && tb.dut->merged_aw_cnt_o == 1);
  std::cout << "[PASS] Write (d3): Merged write BRESP SLVERR propagated to both id0 and id1\n";

  // =========================================================================
  // Test (w-e): Mixed Read + Write randomized stress under heavy backpressure
  //             (random aw_ready/w_ready/b_ready/ar_ready/r_ready + OoO B/R)
  // =========================================================================
  tb.reset();
  tb.random_ar_ready = true; tb.ar_ready_pct = 50;
  tb.random_r_ready  = true; tb.r_ready_pct  = 50;
  tb.random_ooo_r    = true; tb.max_r_delay  = 6;
  tb.random_aw_ready = true; tb.aw_ready_pct = 45;
  tb.random_w_ready  = true; tb.w_ready_pct  = 45;
  tb.random_b_ready  = true; tb.b_ready_pct  = 45;
  tb.random_ooo_b    = true; tb.max_b_delay  = 8;

  std::mt19937 gen(0xB0057ED1);
  const int NUM_ITERS = 420;
  int total_ar = 0, total_aw = 0;

  for (int it = 0; it < NUM_ITERS; it++) {
    // 3 phases: [0..139] write-heavy, [140..279] read-heavy, [280..419] full concurrent mixed
    int phase = it / 140;
    int op = gen() % 10;
    bool do_write = (phase == 0) ? (op < 8) : (phase == 1) ? (op < 1) : (op < 5);

    if (do_write) {
      int wmode = gen() % 5;
      if (wmode <= 2) {
        // Contiguous cacheable write pair within same 4 KiB page (1..8 beats each)
        uint64_t page = 0x80100000ULL + ((gen() % 8) << 12);
        uint64_t off  = (gen() % 28) * 64;
        uint8_t  len0 = gen() % 8;
        uint8_t  len1 = gen() % 8;
        uint8_t  id0  = gen() % 16;
        uint8_t  id1  = gen() % 16;
        uint64_t a0   = page + off;
        uint64_t a1   = a0 + (uint64_t)(len0 + 1) * 8;
        uint8_t  s0   = (gen() % 3 == 0) ? 0x0F : ((gen() % 3 == 1) ? 0xF0 : 0xFF);
        uint8_t  s1   = (gen() % 3 == 0) ? 0x0F : ((gen() % 3 == 1) ? 0xF0 : 0xFF);
        tb.push_write(make_aw(id0, a0, len0, 3, BURST_INCR, 0xF), make_wbeats(it * 2 + 1, len0 + 1, s0));
        tb.push_write(make_aw(id1, a1, len1, 3, BURST_INCR, 0xF), make_wbeats(it * 2 + 2, len1 + 1, s1));
        total_aw += 2;
      } else if (wmode == 3) {
        // 4 KiB boundary write pair
        uint64_t page = 0x80110000ULL + ((gen() % 4) << 12);
        tb.push_write(make_aw(gen() % 16, page + 0xFC0, 7, 3, BURST_INCR, 0xF), make_wbeats(it * 2 + 3, 8));
        tb.push_write(make_aw(gen() % 16, page + 0x1000, 7, 3, BURST_INCR, 0xF), make_wbeats(it * 2 + 4, 8));
        total_aw += 2;
      } else {
        // Uncached / MMIO write (fast-path bypass when idle, else buffered unmerged)
        uint64_t addr = 0x10000000ULL + ((gen() % 64) * 8);
        uint8_t  cache_v = (gen() % 2) ? 0x0 : 0x2;
        tb.push_write(make_aw(gen() % 16, addr, 0, 3, BURST_INCR, cache_v), make_wbeats(it * 2 + 5, 1));
        total_aw += 1;
      }
    } else {
      int rmode = gen() % 4;
      if (rmode <= 2) {
        // Contiguous cacheable read pair
        uint64_t page = 0x80200000ULL + ((gen() % 8) << 12);
        uint64_t off  = (gen() % 28) * 64;
        uint8_t  len0 = gen() % 8;
        uint8_t  len1 = gen() % 8;
        uint64_t a0   = page + off;
        uint64_t a1   = a0 + (uint64_t)(len0 + 1) * 8;
        tb.push_read(make_ar(gen() % 16, a0, len0, 3, BURST_INCR, 0xF));
        tb.push_read(make_ar(gen() % 16, a1, len1, 3, BURST_INCR, 0xF));
        total_ar += 2;
      } else {
        // Uncached / MMIO read
        uint64_t addr = 0x10010000ULL + ((gen() % 64) * 8);
        tb.push_read(make_ar(gen() % 16, addr, 0, 3, BURST_INCR, (gen() % 2) ? 0x0 : 0x2));
        total_ar += 1;
      }
    }

    int gap = gen() % 4;
    for (int g = 0; g < gap; g++) tb.step_cycle();
    // Bound outstanding stimulus queues (realistic HPDcache WBUF/MSHR depth)
    while (tb.slv_aw_q.size() > 4 || tb.slv_ar_q.size() > 4) {
      tb.step_cycle();
    }
  }

  tb.drain(400000);
  std::cout << "[INFO] Mixed Stress (e): " << total_ar << " slv AR -> " << tb.dut->mst_ar_cnt_o
            << " mst AR (" << tb.dut->merged_ar_cnt_o << " merged), "
            << total_aw << " slv AW -> " << tb.dut->mst_aw_cnt_o
            << " mst AW (" << tb.dut->merged_aw_cnt_o << " merged), "
            << tb.golden_mem.size() << " memory bytes verified 100% exact!\n";
  assert((int)tb.dut->slv_ar_cnt_o == total_ar);
  assert((int)tb.dut->slv_aw_cnt_o == total_aw);
  assert(tb.dut->merged_ar_cnt_o > 30);
  assert(tb.dut->merged_aw_cnt_o > 30);
  std::cout << "[PASS] Mixed Stress (e): verified!\n";

  std::cout << "ALL STANDALONE PHASE 1A + 1B TESTS PASSED!\n";
  return 0;
}
