// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Random traffic for vlsu_vl1d_axi_adapter at its AXI4 port (direct port of tb_vlsu_vl1d_coherence_wrap).
//
// It aims at the corners the directed benches rarely reach: a stalled host invalidation port with a full queue,
// uncached stores between WCB drains, interleaved R beats, B out of order, snoops and scalar stores on busy
// lines, bus errors. The bench checks what the adapter answers and writes:
//   - loads against the history of their word (vl1d_word_history.h), error bits against the bus
//   - every write against the stores it has to contain, every read against the loads that wait for it (with PREFETCH
//     also against earlier loads of the line before it in the same 4 KiB page)
//   - a scalar store leaves only when the vector data of its line is complete
//   - one host invalidation per written 16 B sector, and vl1d_st_busy_o until the last one is answered
// vl1d_sva.sv adds the protocol rules. With vl1d_lockstep.sv the adapter is also compared with its reference in
// every cycle. The stimulus is fixed: the same seed gives the same run.
//
// A scalar store reaches memory before its snoop here. In the SoC the snoop comes first, and vlsu_core closes the
// gap with host_stbuf_empty; that gate is outside this bench.
//
// Arguments: seed=<number>, and corrupt=rdata|wdata|snoop, which spoils a read beat, a write beat or a snoop now and
// then: such a run has to fail.

#include <verilated.h>
#include "Vtb_vlsu_vl1d_coherence_wrap.h"
#include "vl1d_word_history.h"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

static constexpr uint64_t BASE = 0x80000000ULL;
static constexpr unsigned UC = 4;            // AXI write ID of the uncached store, 0-3 are the WCB entries
static constexpr unsigned INVAL_QUEUE = 16;  // entries in the invalidation queue of the bridge
#ifndef PREFETCH
#define PREFETCH 0
#endif

struct Fuzz : WordHistory {
    struct Tid   { bool busy = false, store = false, uc = false, cmpl = false, err = false; uint64_t addr = 0, snooped = 0, t = 0; unsigned size = 3, own = 0; };
    struct Read  { uint8_t id; bool uc, early; uint64_t addr; unsigned beat, beats; uint64_t data[8]; uint64_t t; };
    struct Addr  { uint8_t id; uint64_t addr; unsigned beats, size; };
    struct Burst { unsigned beats = 0; uint64_t data[8] = {}; uint8_t strb[8] = {}; };
    struct Write { uint8_t id; uint64_t line; Burst b; bool applied; uint64_t t; std::vector<Store> stores; };
    struct Snoop { uint64_t addr, t; };

    Vtb_vlsu_vl1d_coherence_wrap* dut = new Vtb_vlsu_vl1d_coherence_wrap;
    std::mt19937_64 rng;
    const char* corrupt;
    uint64_t cyc = 0;

    Tid tid[16];
    std::vector<Read>    reads;
    std::vector<Write>   writes;   // address and data accepted, no B response yet
    std::deque<Addr>     aws;      // addresses whose data has not all arrived
    std::deque<Burst>    bursts;   // complete data without its address
    Burst                burst;    // data burst under way
    std::deque<Snoop>    snoops;
    std::unordered_map<uint64_t, bool> asked;  // lines loaded since the line after them was last prefetched
    std::deque<uint64_t> invals;   // cycles in which the host answers the invalidations it has taken
    std::unordered_map<uint64_t, unsigned> due;  // written sectors whose invalidation is still to come
    unsigned n_due = 0, open = 0;  // ... their number; stores that are answered but not complete
    // Current request and scalar store
    bool req = false, rq_store = false; Store rq{}; uint64_t rq_addr = 0; unsigned rq_size = 3;
    bool ext = false, ext_new = false;  uint64_t ext_word = 0;
    // Per phase
    unsigned lines = 8, p_req = 80, p_store = 50, p_uc = 5, p_axi = 70, p_aw = 70, p_inval = 50, p_snoop = 5, p_ext = 5, p_rsp = 95, lat = 10;
    // Coverage
    uint64_t n_ld = 0, n_st = 0, n_uc_ld = 0, n_uc_st = 0, n_err = 0, n_rd = 0, n_wr = 0, n_mix = 0, n_b_ooo = 0, n_w_first = 0;
    uint64_t n_ext = 0, n_held = 0, n_inval = 0, n_stall = 0, n_lost = 0, n_reuse = 0, n_pf = 0;
    int last_rid = -1;

    Fuzz(uint64_t seed, const char* c) : rng(seed), corrupt(c) {}
    ~Fuzz() { dut->final(); delete dut; }

    bool pct(unsigned p) { return rng() % 100 < p; }
    bool spoil(const char* what, unsigned one_in) { return !std::strcmp(corrupt, what) && rng() % one_in == 0; }
    uint64_t addr() { return BASE + (rng() % lines) * 64 * (rng() % 8 == 0 ? 64 : 1) + 8 * (rng() % 8); }
    // For the host: half of the time a line that is being read right now
    uint64_t host_addr() { return reads.empty() || rng() % 2 ? addr() : (reads[rng() % reads.size()].addr & ~63ULL) + 8 * (rng() % 8); }
    [[noreturn]] void fail(const char* fmt, ...) {
        char b[300]; va_list a; va_start(a, fmt); std::vsnprintf(b, sizeof b, fmt, a); va_end(a);
        std::printf("FAIL [vl1d_fuzz] cycle=%llu: %s\n", (unsigned long long)cyc, b);
        std::fflush(stdout); std::_Exit(1);
    }
    static unsigned long long ll(uint64_t x) { return x; }

    void reset() {
        dut->clk_i = 0; dut->rst_ni = 0;
        dut->tb_direct_en_i = 1; dut->host_stbuf_empty_i = 1; dut->host_result_ready_i = 1;
        for (int i = 0; i < 6; i++) { dut->clk_i = 1; dut->eval(); dut->clk_i = 0; dut->eval(); }
        dut->rst_ni = 1; dut->eval();
    }

    void phase() {
        lines   = 1 + rng() % 24;
        p_req   = 20 + rng() % 81;
        p_store = rng() % 101;
        p_uc    = rng() % 3 ? rng() % 4 : rng() % 60;
        p_axi   = 10 + rng() % 91;
        p_aw    = rng() % 3 ? p_axi : 2 + rng() % 10;  // some data bursts finish before their address
        p_inval = rng() % 3 ? 100 : rng() % 30;
        p_snoop = rng() % 2 ? 0 : rng() % 30;
        p_ext   = rng() % 2 ? rng() % 3 : rng() % 25;
        p_rsp   = rng() % 3 ? 100 : 20 + rng() % 80;
        lat     = 1 + rng() % 40;
        if (rng() % 4 == 0) {  // the host takes almost no invalidation: the queue fills up behind an uncached store
            lines = 12; p_req = 100; p_store = 95; p_uc = 1 + rng() % 8; p_axi = p_aw = 100; p_inval = rng() % 4; lat = 60;
        }
    }

    void new_request(int t) {
        req = true; rq_store = pct(p_store);
        rq = Store{addr(), uint8_t(rng() % 3 ? 0xFF : 1 + rng() % 255), rng(), t, false, 0, pct(p_uc)};
        rq_addr = rq.word; rq_size = 3;
        if (rq.uc) {  // aligned to its size, byte enables inside
            rq_size = rng() % 4;
            const unsigned n = 1u << rq_size, off = (rng() % 8) & ~(n - 1);
            const uint8_t lanes = uint8_t(((1u << n) - 1) << off);
            rq_addr += off; rq.be = (rq.be & lanes) ? rq.be & lanes : lanes;
        }
        if (rq_store) rq.data = fresh(rq.word, rq.be, rq.data);
        const unsigned k = rng() % 3;
        dut->tb_req_is_store_i   = rq_store;
        dut->tb_req_cacheable_i  = !rq.uc || k == 1;
        dut->tb_req_idempotent_i = !rq.uc || k == 2;
        dut->tb_req_addr_i  = rq_addr;
        dut->tb_req_size_i  = rq_size;
        dut->tb_req_be_i    = rq.be;
        dut->tb_req_wdata_i = rq.data;
        dut->tb_req_tid_i   = t;
    }

    void take_response() {
        const unsigned n = dut->tb_rsp_tid_o; Tid& t = tid[n]; const uint64_t w = t.addr & ~7ULL;
        if (!t.busy) fail("response for idle TID %u", n);
        const bool e = t.store ? t.uc && t.err : bad(w);
        if (t.store && t.uc && !t.cmpl) fail("uncached store 0x%llx answered before its B response", ll(t.addr));
        if (bool(dut->tb_rsp_error_o) != e) fail("TID %u addr=0x%llx store=%d uncached=%d error=%d", n, ll(t.addr), t.store, t.uc, dut->tb_rsp_error_o);
        n_err += e;
        if (t.store && !t.uc && !t.cmpl) {
            open++;
            for (auto& s : pend[w & ~63ULL]) if (s.tid == int(n)) s.answered = true;
            for (auto& o : writes) for (auto& s : o.stores) if (s.tid == int(n)) s.answered = true;
        } else if (!t.store && !e) {
            const uint64_t lanes = mask(uint8_t(((1u << (1u << t.size)) - 1) << (t.addr & 7)));
            if (const char* m = check_load(w, t.own, t.snooped, dut->tb_rsp_rdata_o, lanes))
                fail("load 0x%llx (TID %u, size %u, uncached=%d, accepted in cycle %llu) %s: 0x%llx, memory has 0x%llx", ll(t.addr), n, t.size, t.uc,
                     ll(t.t), m, ll(dut->tb_rsp_rdata_o), ll(value(w)));
        }
        t.busy = false;
    }

    // An answered store to this line, or one that is already on its way, is not complete
    bool store_open(uint64_t line) {
        for (auto& a : aws) if ((a.addr & ~63ULL) == line) return true;
        for (auto& s : pend[line]) if (s.answered) return true;
        for (auto& w : writes) if (w.line == line) {
            if (w.id == UC) return true;  // answered only when complete
            for (auto& s : w.stores) if (s.answered) return true;
        }
        return false;
    }

    void take_read() {
        Read r{uint8_t(dut->axi_arid_o), dut->axi_arcache_o == 0, pct(50), dut->axi_araddr_o, 0, dut->axi_arlen_o + 1u, {}, cyc + 1 + rng() % lat};
        if (r.beats != (r.uc ? 1 : 8)) fail("read 0x%llx has %u beats", ll(r.addr), r.beats);
        uint64_t t = ~0ULL;  // acceptance of the oldest load that waits for this read
        for (auto& x : tid)
            if (x.busy && !x.store && x.uc == r.uc && (r.uc ? x.addr == r.addr && x.size == dut->axi_arsize_o : (x.addr & ~63ULL) == r.addr)) t = std::min(t, x.t);
        if (t == ~0ULL) {
            const uint64_t before = r.addr - 64;
            if (!PREFETCH || r.uc || (r.addr & 4095) == 0 || !asked[before]) fail("read 0x%llx (uncached=%d) without a load", ll(r.addr), r.uc);
            asked[before] = false; n_pf++;
            for (auto& x : tid) asked[before] |= x.busy && !x.store && !x.uc && (x.addr & ~63ULL) == before;
        }
        if (r.uc) {  // stays behind all older stores
            for (auto& l : pend) for (auto& s : l.second) if (s.t < t) fail("uncached read 0x%llx overtakes an older store", ll(r.addr));
            for (auto& w : writes) for (auto& s : w.stores) if (s.t < t) fail("uncached read 0x%llx overtakes an older store", ll(r.addr));
        }
        for (unsigned b = 0; b < r.beats; b++) r.data[b] = value((r.addr & ~7ULL) + 8 * b);
        reads.push_back(r); n_rd++;
    }

    void take_write(const Addr& a, const Burst& b) {
        Write w{a.id, a.addr & ~63ULL, {}, false, cyc + rng() % lat, {}};
        const bool uc = a.id == UC;
        if (b.beats != a.beats || a.beats != (uc ? 1 : 8)) fail("write 0x%llx id=%u has %u beats and %u data", ll(a.addr), a.id, a.beats, b.beats);
        if (uc) { const unsigned i = (a.addr >> 3) & 7; w.b.data[i] = b.data[0]; w.b.strb[i] = b.strb[0]; } else w.b = b;
        if (!take(w.line, w.b.data, w.b.strb, uc, w.stores)) fail("write id=%u line=0x%llx is not the merge of the accepted stores", a.id, ll(w.line));
        if (uc && (tid[w.stores[0].tid].addr != a.addr || tid[w.stores[0].tid].size != a.size)) fail("uncached store 0x%llx has the wrong address or size", ll(a.addr));
        for (auto& o : writes) if (o.id == w.id) fail("write id=%u used twice", w.id);
        writes.push_back(w); n_wr++;
    }

    void complete(const Write& w, bool err) {  // B response
        for (auto& s : w.stores) {
            if (!s.answered) { tid[s.tid].cmpl = true; tid[s.tid].err = err; } else open--;
        }
        // Known gap (docs/vlsu_handoff.md, open issues): the invalidation of an uncached store is lost if the queue
        // is full right now. vlsu_core sends no uncached stores today.
        if (w.id == UC && dut->vl1d_host_inval_o - n_inval == INVAL_QUEUE) { n_lost++; return; }
        for (unsigned s = 0; s < 4; s++) if (w.b.strb[2 * s] | w.b.strb[2 * s + 1]) { due[w.line + 16 * s]++; n_due++; }
    }

    void step(bool traffic) {
        const bool want = !req && traffic && pct(p_req); const int t = rng() % 16;
        if (want && !tid[t].busy) new_request(t);
        if (!ext && traffic && pct(p_ext)) { ext = ext_new = true; ext_word = host_addr(); }
        dut->tb_req_valid_i         = req;
        dut->tb_rsp_ready_i         = pct(p_rsp);
        if (PREFETCH) dut->host_stbuf_empty_i = pct(90);
        dut->axi_arready_i          = pct(p_axi);
        dut->axi_awready_i          = pct(p_aw);
        dut->axi_wready_i           = pct(p_axi);
        dut->host_inval_req_ready_i = pct(p_inval);
        dut->host_drain_wcb_i       = pct(traffic ? 2 : 100);
        dut->host_st_valid_i        = ext && (!ext_new || pct(50));  // the address counts even before valid
        dut->host_st_addr_i         = (ext ? ext_word : addr()) + rng() % 8;

        // Snoops: in order, at least one cycle after the scalar store; some come without a store
        const bool sv = !snoops.empty() && snoops.front().t < cyc;
        dut->snoop_inval_valid_i = sv ? !spoil("snoop", 20) : pct(p_snoop);
        dut->snoop_inval_addr_i  = sv ? snoops.front().addr : host_addr();

        // Read data: the beats of a read in order, different reads mixed; taken from memory with the address or now
        const size_t ri = reads.empty() ? 0 : rng() % reads.size();
        const bool rv = !reads.empty() && reads[ri].t <= cyc && pct(p_axi);
        dut->axi_rvalid_i = rv;    dut->axi_rid_i   = rng() % 8; dut->axi_rdata_i = rng();
        dut->axi_rresp_i  = rng() % 4; dut->axi_rlast_i = rng() % 2;
        if (rv) {
            const Read& r = reads[ri]; const uint64_t w = (r.addr & ~7ULL) + 8 * r.beat;
            dut->axi_rid_i = r.id; dut->axi_rlast_i = r.beat + 1 == r.beats;
            dut->axi_rresp_i = bad(w) ? 2 + rng() % 2 : 0;
            if (!bad(w)) dut->axi_rdata_i = r.early ? r.data[r.beat] : value(w);
            if (spoil("rdata", 1000)) dut->axi_rdata_i ^= 1ULL << (rng() % 64);
        }

        // B responses in any order, once the write is visible
        const size_t bi = writes.empty() ? 0 : rng() % writes.size();
        const bool bv = !writes.empty() && writes[bi].applied && writes[bi].t <= cyc && pct(p_axi), berr = pct(5);
        dut->axi_bvalid_i = bv; dut->axi_bid_i = bv ? writes[bi].id : rng() % (UC + 1);
        dut->axi_bresp_i  = berr ? 2 + rng() % 2 : 0;

        const bool ir = !invals.empty() && invals.front() <= cyc;
        dut->host_inval_rsp_valid_i = ir;
        dut->eval();
        // Like vlsu_core: use a TID again in the cycle in which its response is taken
        if (want && !req && dut->tb_rsp_valid_o && dut->tb_rsp_ready_i) {
            new_request(dut->tb_rsp_tid_o); dut->tb_req_valid_i = 1; dut->eval();
            n_reuse += dut->tb_req_ready_o;
        }

        // ---- VLSU side and snoops: a request accepted in the cycle of a snoop comes after it ----
        if ((open || n_due || !invals.empty()) && !dut->vl1d_st_busy_o) fail("busy is low with %u answered stores and %u invalidations open", open, unsigned(n_due + invals.size()));
        if (dut->tb_rsp_valid_o && dut->tb_rsp_ready_i) take_response();
        if (sv || dut->snoop_inval_valid_i) {
            const uint64_t line = dut->snoop_inval_addr_i & ~63ULL;
            for (unsigned i = 0; i < 8; i++) { Word& x = word(line + 8 * i); x.snooped = x.hist.back().first; }
            if (sv) snoops.pop_front();
        }
        if (req && dut->tb_req_ready_o) {
            Word& x = word(rq.word); Tid& t = tid[rq.tid];
            t = Tid{}; t.busy = true; t.store = rq_store; t.uc = rq.uc; t.addr = rq_addr; t.size = rq_size;
            t.snooped = x.snooped; t.own = x.accepted; t.t = rq.t = cyc;
            if (rq_store) accept(rq); else if (!rq.uc) asked[rq.word & ~63ULL] = true;
            (rq.uc ? (rq_store ? n_uc_st : n_uc_ld) : (rq_store ? n_st : n_ld))++;
            req = false;
        }

        // ---- Scalar store: held back while the adapter reports a conflict ----
        n_held += ext && dut->host_st_conflict_o;
        if (ext && !dut->host_st_conflict_o) {
            if (store_open(ext_word & ~63ULL)) fail("scalar store to 0x%llx passes an own store", ll(ext_word));
            const uint8_t be = uint8_t(1 + rng() % 255);
            put(ext_word, be, fresh(ext_word, be, rng()));
            snoops.push_back({ext_word, cyc + rng() % 8}); ext = false; n_ext++;
        }
        ext_new = false;

        // ---- AXI ----
        if (!dut->axi_rready_o || !dut->axi_bready_o) fail("R or B stalled: this memory model does not repeat a beat");
        if (rv) {
            n_mix += last_rid >= 0 && last_rid != reads[ri].id;
            last_rid = reads[ri].beat + 1 == reads[ri].beats ? -1 : reads[ri].id;
            if (++reads[ri].beat == reads[ri].beats) reads.erase(reads.begin() + ri);
        }
        if (dut->axi_arvalid_o && dut->axi_arready_i) take_read();
        if (bv) { n_b_ooo += bi != 0; complete(writes[bi], berr); writes.erase(writes.begin() + bi); }
        for (auto& w : writes) if (!w.applied && w.t <= cyc) { apply(w.line, w.b.data, w.b.strb, w.stores); w.applied = true; w.t = cyc + 1 + rng() % lat; }
        if (dut->axi_awvalid_o && dut->axi_awready_i) aws.push_back({uint8_t(dut->axi_awid_o), dut->axi_awaddr_o, dut->axi_awlen_o + 1u, dut->axi_awsize_o});
        if (dut->axi_wvalid_o && dut->axi_wready_i) {
            if (burst.beats == 8) fail("write burst longer than a line");
            burst.data[burst.beats] = dut->axi_wdata_o; burst.strb[burst.beats] = dut->axi_wstrb_o;
            if (dut->axi_wstrb_o && spoil("wdata", 1000)) burst.data[burst.beats] ^= mask(dut->axi_wstrb_o);
            burst.beats++;
            if (dut->axi_wlast_o) { n_w_first += aws.empty(); bursts.push_back(burst); burst = Burst{}; }
        }
        while (!aws.empty() && !bursts.empty()) { take_write(aws.front(), bursts.front()); aws.pop_front(); bursts.pop_front(); }

        // ---- Host invalidations ----
        n_stall += dut->host_inval_req_valid_o && !dut->host_inval_req_ready_i;
        if (ir) invals.pop_front();
        if (dut->host_inval_req_valid_o && dut->host_inval_req_ready_i) {
            const auto d = due.find(dut->host_inval_req_addr_o);
            if (d == due.end()) fail("host invalidation of 0x%llx without a completed write", ll(dut->host_inval_req_addr_o));
            if (--d->second == 0) due.erase(d);
            n_due--; n_inval++; invals.push_back(cyc + 1 + rng() % 6);
        }

        dut->clk_i = 1; dut->eval();
        dut->clk_i = 0; dut->eval();
        cyc++;
    }

    bool idle() {
        for (auto& t : tid) if (t.busy) return false;
        return !req && !ext && reads.empty() && writes.empty() && aws.empty() && bursts.empty() && snoops.empty() && invals.empty() && !dut->vl1d_st_busy_o;
    }
    void drain() {
        p_axi = p_aw = p_inval = p_rsp = 100; p_snoop = 0;
        for (int i = 0; i < 4000; i++) {
            step(false);
            if (!idle()) continue;
            if (left_over()) fail("a store to line 0x%llx never reached memory", ll(left_over()));
            if (n_due) fail("the host invalidation of 0x%llx never came", ll(due.begin()->first));
            return;
        }
        fail("TIMEOUT_OR_DEADLOCK");
    }

    void run() {
        reset();
        for (int p = 0; p < 1000; p++) {
            phase();
            for (int i = 0; i < 1000; i++) step(true);
            if (p % 4 == 3) drain();
        }
        const std::pair<const char*, uint64_t> seen[] = {
            {"loads", n_ld}, {"stores", n_st}, {"uncached_loads", n_uc_ld}, {"uncached_stores", n_uc_st}, {"hits", dut->vl1d_rd_hit_o},
            {"merges", dut->vl1d_rd_merge_o}, {"no_install", dut->vl1d_mshr_poison_o}, {"errors", n_err}, {"mixed_beats", n_mix},
            {"b_out_of_order", n_b_ooo}, {"tid_reused_at_once", n_reuse}, {"data_before_address", n_w_first}, {"scalar_stores", n_ext}, {"scalar_stores_held", n_held},
            {"host_invals", n_inval}, {"inval_stalls", n_stall}};
        for (auto& c : seen) if (c.second < 100) fail("the stimulus reaches %s only %llu times", c.first, ll(c.second));
        if (PREFETCH && n_pf < 100) fail("only %llu prefetches", ll(n_pf));
        std::printf("vl1d_fuzz result=PASS cycles=%llu reads=%llu writes=%llu", ll(cyc), ll(n_rd), ll(n_wr));
        for (auto& c : seen) std::printf(" %s=%llu", c.first, ll(c.second));
        std::printf(" prefetches=%llu uncached_invals_lost=%llu (known gap)\n", ll(n_pf), ll(n_lost));
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    uint64_t seed = 0x5eed; const char* corrupt = "";
    for (int i = 1; i < argc; i++) {
        if (!std::strncmp(argv[i], "corrupt=", 8)) corrupt = argv[i] + 8;
        if (!std::strncmp(argv[i], "seed=", 5)) seed = std::strtoull(argv[i] + 5, nullptr, 0);
    }
    if (*corrupt && std::strcmp(corrupt, "rdata") && std::strcmp(corrupt, "wdata") && std::strcmp(corrupt, "snoop")) {
        std::printf("unknown corrupt=%s\n", corrupt);
        return 2;
    }
    Fuzz f(seed, corrupt);
    f.run();
    return 0;
}
