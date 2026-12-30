// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Standalone bench of vl1d_wcb_core: random traffic against a memory that behaves unlike the AXI4 bridge.
//
//   - The beats of a line come back in any order and mixed with other IDs; data is read from memory when the
//     request is accepted or when the beat is sent.
//   - Several writes are under way at once; data_done, cmpl and release come with independent delays.
//   - Snoops use the full handshake: responses are held back, so requests are too.
//
// Every write to memory (own or external) gets a sequence number and every word keeps its history. A load must
// return a value the word really had, and not one that is older than
//   (a) the last own store to the word that was accepted before the load, or
//   (b) the last external write whose snoop response came before the load was accepted.
// Each line written to memory must be exactly the merge of the oldest accepted stores to it.
// Fixed seeds: the same binary always gives the same run.

#include <verilated.h>
#include "Vtb_vl1d_wcb_core_wrap.h"

#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>
#include <unordered_map>
#include <vector>

static constexpr uint64_t BASE = 0x80000000ULL;
static constexpr unsigned WCB = 4, UC = 4, SETS = 64;

struct Word {
    std::vector<std::pair<uint64_t, uint64_t>> hist;  // (sequence number, value from then on)
    std::vector<uint64_t> own;                        // sequence number of each applied own store
    unsigned accepted = 0;                            // own stores accepted so far
    uint64_t snooped = 0;                             // newest external write whose snoop was answered
    uint64_t last = 0;                                // bytes last written by an own store
};
struct Store { uint64_t word; uint8_t be; uint64_t data; int tid; bool answered; uint64_t t; };
struct Tid   { bool busy = false, store = false, uc = false, cmpl = false; uint64_t word = 0, snooped = 0, t = 0; unsigned own = 0; };
struct Read  { unsigned id; bool uc; uint64_t addr; std::vector<unsigned> beats; bool early; uint64_t data[8]; uint64_t t; };
struct Write {
    unsigned id; bool uc = false; uint64_t line = 0; std::vector<unsigned> beats; uint64_t data[8] = {}; uint8_t strb[8] = {};
    enum { READ, DONE, APPLIED, CMPL } st = READ; uint64_t t = 0; std::vector<Store> stores; bool addr_ok = false;
};
struct Snoop { uint64_t word, seq, t; };

struct Bench {
    Vtb_vl1d_wcb_core_wrap* dut = new Vtb_vl1d_wcb_core_wrap;
    std::mt19937_64 rng;
    uint64_t seed, cyc = 0, seq = 0;
    std::unordered_map<uint64_t, Word> mem;
    std::unordered_map<uint64_t, std::deque<Store>> pend;  // line -> accepted stores not yet taken by a write
    std::vector<Read> reads;
    std::vector<Write> writes;
    std::deque<Snoop> snoops, snp_wait;
    Tid tid[16];
    // Current request, external store and held read request
    bool req = false; Store rq{}; bool rq_store = false, rq_uc = false; uint64_t rq_addr = 0;
    bool ext = false; uint64_t ext_word = 0;
    bool rd_held = false; uint64_t rd_addr = 0; unsigned rd_id = 0;
    uint64_t credit_t = 0; std::deque<uint64_t> uc_t;  // last cycle with credit, acceptance of the uncached stores
    // Per phase
    unsigned lines = 8, p_req = 80, p_store = 50, p_uc = 5, p_mem = 70, p_rsp = 90, p_ext = 5, p_snp = 70, p_credit = 90, lat = 10;
    // Coverage
    uint64_t n_ld = 0, n_st = 0, n_ooo = 0, n_mix = 0, n_wr2 = 0, n_snp = 0, n_snp_stall = 0, n_conf = 0, n_ext = 0, n_err = 0, n_uc = 0, n_reuse = 0;

    explicit Bench(uint64_t s) : rng(s), seed(s) {}
    ~Bench() { dut->final(); delete dut; }

    bool pct(unsigned p) { return rng() % 100 < p; }
    [[noreturn]] void fail(const char* fmt, ...) {
        char b[300]; va_list a; va_start(a, fmt); std::vsnprintf(b, sizeof b, fmt, a); va_end(a);
        std::printf("FAIL [vl1d_core] seed=%llu cycle=%llu: %s\n", (unsigned long long)seed, (unsigned long long)cyc, b);
        std::fflush(stdout); std::_Exit(1);
    }
    static bool bad(uint64_t w) { return ((w >> 6) & 7) == 3 && ((w >> 3) & 7) == 5; }  // answers with a bus error
    static uint64_t mask(uint8_t be) { uint64_t m = 0; for (int i = 0; i < 8; i++) if (be >> i & 1) m |= 0xFFULL << (8 * i); return m; }
    Word& word(uint64_t w) {
        Word& x = mem[w];
        if (x.hist.empty()) x.hist.push_back({0, w * 0x9E3779B97F4A7C15ULL});
        return x;
    }
    void put(uint64_t w, uint8_t be, uint64_t d) {
        Word& x = word(w); const uint64_t m = mask(be);
        x.hist.push_back({++seq, (x.hist.back().second & ~m) | (d & m)});
    }
    uint64_t addr() {  // few lines, some of them in the same set
        const uint64_t l = rng() % lines;
        return BASE + ((l & 7) + (l >> 3) * SETS) * 64 + 8 * (rng() % 8);
    }
    void phase() {
        lines = 2 + rng() % 60;   p_req = 20 + rng() % 81; p_store = rng() % 101;     p_uc = rng() % 3 ? rng() % 4 : rng() % 50;
        p_mem = 10 + rng() % 91;  p_ext = rng() % 25;      p_snp = 10 + rng() % 91;   p_credit = rng() % 3 ? 100 : 10 + rng() % 60;
        p_rsp = rng() % 3 ? 100 : 20 + rng() % 80;         lat = 1 + rng() % 40;
    }

    void new_request() {
        std::vector<int> f;
        for (int t = 0; t < 16; t++) if (!tid[t].busy) f.push_back(t);
        if (f.empty()) return;
        req = true; rq_store = pct(p_store); rq_uc = pct(p_uc);
        rq = Store{addr(), uint8_t(rng() % 3 ? 0xFF : 1 + rng() % 255), rng(), f[rng() % f.size()], false, 0};
        rq_addr = rq.word;
        unsigned size = 3;
        if (rq_uc) {
            size = rng() % 4;
            const unsigned off = (rng() % 8) & ~((1u << size) - 1);
            rq_addr += off; rq.be = uint8_t(((1u << (1u << size)) - 1) << off);
        }
        // A store always changes every byte it writes, so two different merges never look the same
        const Word& x = word(rq.word);
        for (int i = 0; i < 8; i++) if (((rq.data ^ x.last) >> (8 * i) & 0xFF) == 0) rq.data ^= 1ULL << (8 * i);
        dut->req_store_i = rq_store; dut->req_addr_i = rq_addr; dut->req_size_i = size; dut->req_be_i = rq.be;
        dut->req_wdata_i = rq.data;  dut->req_tid_i = rq.tid;
        const unsigned k = rng() % 3;
        dut->req_cacheable_i = !rq_uc || k == 1; dut->req_idempotent_i = !rq_uc || k == 2;
    }

    // An own store to this line was answered or is on its way to memory, and its write is not complete. Stores that are still waiting at the
    // input have no answer yet; the VLSU reports those to the host itself.
    bool answered_store_open(uint64_t line) {
        for (auto& s : pend[line]) if (s.answered) return true;
        for (auto& w : writes) if (w.st != Write::CMPL && w.addr_ok && w.line == line) {
            if (w.uc) return true;  // answered only when complete, but already on its way to memory
            for (auto& s : w.stores) if (s.answered) return true;
        }
        return false;
    }
    void answered(int t) {
        for (auto& l : pend) for (auto& s : l.second) if (s.tid == t) s.answered = true;
        for (auto& w : writes) for (auto& s : w.stores) if (s.tid == t) s.answered = true;
    }

    // An uncached load goes to memory only after all stores accepted before it
    void check_uc_order(uint64_t w) {
        uint64_t t = ~0ULL;
        for (auto& x : tid) if (x.busy && x.uc && !x.store && x.word == w) t = std::min(t, x.t);
        if (t == ~0ULL) fail("uncached read without a load");
        auto older = [&](const Store& s) { if (s.t < t) fail("uncached read overtakes an older store"); };
        for (auto& l : pend) for (auto& s : l.second) older(s);
        for (auto& o : writes) if (o.st != Write::CMPL) for (auto& s : o.stores) older(s);
    }

    // The write must be the merge of the oldest stores to its line; those stores belong to it from now on
    void match(Write& w) {
        auto& q = pend[w.line];
        uint64_t d[8] = {}; uint8_t b[8] = {};
        for (size_t k = 0; k < q.size(); k++) {
            const unsigned i = (q[k].word >> 3) & 7; const uint64_t m = mask(q[k].be);
            d[i] = (d[i] & ~m) | (q[k].data & m); b[i] |= q[k].be;
            bool eq = true;
            for (int j = 0; j < 8; j++) eq &= b[j] == w.strb[j] && ((d[j] ^ w.data[j]) & mask(b[j])) == 0;
            if (eq) {
                w.stores.assign(q.begin(), q.begin() + k + 1); q.erase(q.begin(), q.begin() + k + 1);
                return;
            }
            if (w.uc) break;
        }
        fail("write id=%u line=0x%llx is not the merge of the accepted stores", w.id, (unsigned long long)w.line);
    }

    void step(bool traffic) {
        if (!req && traffic && pct(p_req)) new_request();
        if (!ext && traffic && pct(p_ext)) { ext = true; ext_word = addr(); }
        dut->req_valid_i    = req;
        dut->rsp_ready_i    = pct(p_rsp);
        dut->rd_req_ready_i = pct(p_mem);
        dut->wr_req_ready_i = pct(p_mem);
        dut->uc_wr_credit_i = pct(p_credit);
        dut->drain_i        = pct(traffic ? 2 : 100);
        dut->ext_st_valid_i = ext;
        dut->ext_st_addr_i  = ext ? ext_word : addr();

        // Snoops: in order, at least one cycle after the external write
        const bool sv = !snoops.empty() && snoops.front().t < cyc;
        dut->snp_req_valid_i = sv;
        dut->snp_req_addr_i  = sv ? snoops.front().word : addr();
        dut->snp_rsp_ready_i = pct(p_snp);

        // Read data: any request, any beat
        std::vector<size_t> c;
        for (size_t i = 0; i < reads.size(); i++) if (reads[i].t <= cyc) c.push_back(i);
        const bool rv = !c.empty() && pct(p_mem);
        const size_t ri = rv ? c[rng() % c.size()] : 0;
        size_t bi = 0;
        dut->rd_rsp_valid_i = rv; dut->rd_rsp_id_i = rng(); dut->rd_rsp_beat_i = rng(); dut->rd_rsp_data_i = rng();
        dut->rd_rsp_err_i   = rng(); dut->rd_rsp_last_i = rng();
        if (rv) {
            Read& r = reads[ri];
            bi = rng() % r.beats.size();
            const unsigned b = r.beats[bi];
            const uint64_t w = r.uc ? r.addr & ~7ULL : r.addr + 8 * b;
            dut->rd_rsp_id_i = r.id; dut->rd_rsp_beat_i = b; dut->rd_rsp_err_i = bad(w); dut->rd_rsp_last_i = r.beats.size() == 1;
            dut->rd_rsp_data_i = r.early ? r.data[b] : word(w).hist.back().second;
            n_ooo += bi != 0;
            n_mix += reads.size() > 1;
        }

        // Writes: one beat read, one data_done, one cmpl and any number of releases per cycle
        Write *rd = nullptr, *dn = nullptr, *cp = nullptr;
        std::shuffle(writes.begin(), writes.end(), rng);
        unsigned rel = 0;
        for (auto& w : writes) {
            if (w.st == Write::READ && !w.beats.empty() && !rd && pct(p_mem)) rd = &w;
            else if (w.st == Write::READ && w.beats.empty() && !dn && pct(p_mem)) dn = &w;
            else if (w.st == Write::APPLIED && w.t <= cyc && !cp && pct(p_mem)) cp = &w;
            else if (w.st == Write::CMPL && w.t <= cyc && !w.uc && pct(p_mem)) rel |= 1u << w.id;
        }
        dut->wr_rd_id_i = rd ? rd->id : rng() % (WCB + 1); dut->wr_rd_beat_i = rd ? rd->beats.back() : rng() % 8;
        dut->wr_data_done_i = dn != nullptr; dut->wr_data_done_id_i = dn ? dn->id : rng() % (WCB + 1);
        dut->wr_cmpl_i = cp != nullptr;      dut->wr_cmpl_id_i = cp ? cp->id : rng() % (WCB + 1);
        dut->wr_cmpl_err_i = cp && cp->uc ? bad(cp->stores[0].word) : pct(20);
        dut->wr_release_i = rel;
        Write* iv = nullptr;
        for (auto& w : writes) if (w.st == Write::CMPL && !w.uc) iv = &w;
        dut->wr_inval_id_i = iv ? iv->id : rng() % (WCB + 1);
        dut->eval();

        // ---- Requests and responses ----
        if (dut->rsp_valid_o && dut->rsp_ready_i) {
            Tid& t = tid[dut->rsp_tid_o];
            if (!t.busy) fail("response for idle TID %u", dut->rsp_tid_o);
            const bool e = (!t.store || t.uc) && bad(t.word);
            if (bool(dut->rsp_error_o) != e) fail("TID %u word=0x%llx error=%d", dut->rsp_tid_o, (unsigned long long)t.word, dut->rsp_error_o);
            n_err += e;
            if (t.store) {
                if (t.uc && !t.cmpl) fail("uncached store answered before its completion");
                answered(dut->rsp_tid_o);
            } else if (!e) {
                Word& x = word(t.word);
                if (x.own.size() < t.own) fail("load word=0x%llx answered before an older own store is in memory", (unsigned long long)t.word);
                const uint64_t lb = std::max(t.snooped, t.own ? x.own[t.own - 1] : 0);
                bool ok = false;
                for (size_t i = x.hist.size(); i-- > 0 && !ok;) {
                    ok = x.hist[i].second == dut->rsp_rdata_o;
                    if (x.hist[i].first <= lb) break;
                }
                if (!ok) fail("load word=0x%llx returned stale or wrong data 0x%llx (uncached=%d)", (unsigned long long)t.word, (unsigned long long)dut->rsp_rdata_o, t.uc);
            }
            t.busy = false;
        }
        if (dut->snp_rsp_valid_o && snp_wait.empty()) fail("snoop response without a request");
        if (dut->snp_rsp_valid_o && dut->snp_rsp_ready_i) {
            Word& x = word(snp_wait.front().word);
            x.snooped = std::max(x.snooped, snp_wait.front().seq); snp_wait.pop_front();
        }
        n_snp_stall += sv && !dut->snp_req_ready_o;
        if (sv && dut->snp_req_ready_o) { snp_wait.push_back(snoops.front()); snoops.pop_front(); n_snp++; }
        if (req && dut->req_ready_o) {
            Word& x = word(rq.word); Tid& t = tid[rq.tid];
            t = Tid{}; t.busy = true; t.store = rq_store; t.uc = rq_uc; t.word = rq.word; t.snooped = x.snooped; t.own = x.accepted; t.t = cyc;
            rq.t = cyc;
            if (rq_store) {
                x.accepted++; x.last = (x.last & ~mask(rq.be)) | (rq.data & mask(rq.be)); pend[rq.word & ~63ULL].push_back(rq); n_st++;
                if (rq_uc) uc_t.push_back(cyc);
            } else n_ld++;
            n_uc += rq_uc; req = false;
        }

        // ---- External store: held back while a line of the core conflicts ----
        n_conf += ext && dut->ext_st_conflict_o;
        if (ext && !dut->ext_st_conflict_o) {
            if (answered_store_open(ext_word & ~63ULL)) fail("external store to 0x%llx passes an own store", (unsigned long long)ext_word);
            put(ext_word, uint8_t(1 + rng() % 255), rng());
            snoops.push_back({ext_word, seq, cyc + rng() % 8}); ext = false; n_ext++;
        }

        // ---- Reads ----
        if (rd_held && (!dut->rd_req_valid_o || dut->rd_req_addr_o != rd_addr || dut->rd_req_id_o != rd_id)) fail("read request changed before it was accepted");
        rd_held = dut->rd_req_valid_o && !dut->rd_req_ready_i; rd_addr = dut->rd_req_addr_o; rd_id = dut->rd_req_id_o;
        if (rv) { reads[ri].beats.erase(reads[ri].beats.begin() + bi); if (reads[ri].beats.empty()) reads.erase(reads.begin() + ri); }
        if (dut->rd_req_valid_o && dut->rd_req_ready_i) {
            Read r{unsigned(dut->rd_req_id_o), bool(dut->rd_req_uncached_o), dut->rd_req_addr_o, {0}, pct(50), {}, cyc + 1 + rng() % lat};
            for (auto& o : reads) if (o.id == r.id) fail("read id=%u used twice", r.id);
            if (!r.uc && (r.addr & 63)) fail("line read is not aligned");
            if (!r.uc) for (unsigned b = 1; b < 8; b++) r.beats.push_back(b);
            for (unsigned b : r.beats) r.data[b] = word((r.uc ? r.addr & ~7ULL : r.addr + 8 * b)).hist.back().second;
            if (r.uc) check_uc_order(r.addr & ~7ULL);
            reads.push_back(r);
        }

        // ---- Writes ----
        if (iv) {
            unsigned s = 0;
            for (int j = 0; j < 8; j++) if (iv->strb[j]) s |= 1u << (j / 2);
            if (dut->wr_inval_addr_o != iv->line) fail("invalidation address of write id=%u changed before its release", iv->id);
            if ((dut->wr_sectors_o >> (4 * iv->id) & 0xF) != s) fail("written sectors of write id=%u are wrong", iv->id);
        }
        if (!writes.empty() && !dut->busy_o) fail("busy is low while a write is under way");
        if (dut->wr_req_valid_o && dut->wr_req_id_o == UC && (uc_t.empty() || credit_t <= uc_t.front())) fail("uncached store offered without credit");
        if (dut->uc_wr_credit_i) credit_t = cyc;
        if (rd) {
            const uint64_t a = dut->wr_rd_addr_o; const unsigned b = rd->beats.back();
            if (rd->uc) {
                const unsigned i = (a >> 3) & 7;
                rd->line = a & ~63ULL; rd->data[i] = dut->wr_rd_data_o; rd->strb[i] = dut->wr_rd_strb_o;
                if (dut->wr_rd_strb_o != uint8_t(((1u << (1u << dut->wr_rd_size_o)) - 1) << (a & 7))) fail("size or address of an uncached store is wrong");
            } else {
                if (rd->addr_ok && a != rd->line) fail("address of write id=%u changed", rd->id);
                rd->line = a; rd->data[b] = dut->wr_rd_data_o; rd->strb[b] = dut->wr_rd_strb_o;
            }
            rd->addr_ok = true; rd->beats.pop_back();
        }
        if (dn) { match(*dn); dn->st = Write::DONE; dn->t = cyc + rng() % lat; }
        if (cp) { cp->st = Write::CMPL; cp->t = cyc + 1 + rng() % lat; if (cp->uc) tid[cp->stores[0].tid].cmpl = true; }
        for (auto& w : writes) if (&w != dn && w.st == Write::DONE && w.t <= cyc) {  // now visible in memory
            for (unsigned j = 0; j < 8; j++) if (w.strb[j]) {
                put(w.line + 8 * j, w.strb[j], w.data[j]);
                for (auto& s : w.stores) if (((s.word >> 3) & 7) == j) word(s.word).own.push_back(seq);
            }
            w.st = Write::APPLIED; w.t = cyc + 1 + rng() % lat;
        }
        writes.erase(std::remove_if(writes.begin(), writes.end(), [&](const Write& w) {
            return w.st == Write::CMPL && (w.uc || (rel >> w.id & 1)); }), writes.end());
        if (dut->wr_req_valid_o && dut->wr_req_ready_i) {
            Write w; w.id = dut->wr_req_id_o; w.uc = w.id == UC;
            for (auto& o : writes) if (o.id == w.id) fail("write id=%u accepted twice", w.id);
            if (w.uc) w.beats = {0}; else for (unsigned b = 0; b < 8; b++) w.beats.push_back(b);
            std::shuffle(w.beats.begin(), w.beats.end(), rng);
            if (w.uc) uc_t.pop_front();
            n_wr2 += !writes.empty();
            for (auto& o : writes) n_reuse += o.st == Write::CMPL;
            writes.push_back(w);
        }

        dut->clk_i = 1; dut->eval();
        dut->clk_i = 0; dut->eval();
        cyc++;
    }

    bool idle() {
        for (auto& t : tid) if (t.busy) return false;
        return !req && !ext && reads.empty() && writes.empty() && snoops.empty() && snp_wait.empty() && !dut->busy_o;
    }
    void drain() {
        p_mem = p_rsp = p_snp = p_credit = 100;
        for (int i = 0; i < 4000; i++) {
            step(false);
            if (idle()) {
                for (auto& l : pend) if (!l.second.empty()) fail("a store to line 0x%llx never reached memory", (unsigned long long)l.first);
                return;
            }
        }
        fail("TIMEOUT_OR_DEADLOCK");
    }

    void run(unsigned phases) {
        dut->clk_i = 0; dut->rst_ni = 0;
        for (int i = 0; i < 6; i++) { dut->clk_i = 1; dut->eval(); dut->clk_i = 0; dut->eval(); }
        dut->rst_ni = 1; dut->eval();
        for (unsigned p = 0; p < phases; p++) {
            phase();
            for (int i = 0; i < 1000; i++) step(true);
            if (p % 4 == 3) drain();
        }
        drain();
        for (auto v : {n_ooo, n_mix, n_wr2, n_snp_stall, n_conf, n_err, n_uc, n_reuse, uint64_t(dut->cnt_rd_hit_o), uint64_t(dut->cnt_rd_merge_o),
                       uint64_t(dut->cnt_no_install_o)})
            if (v < 100) fail("the stimulus does not cover everything it should");
        std::printf("vl1d_core seed=%llu cycles=%llu loads=%llu stores=%llu uncached=%llu hits=%llu merges=%llu no_install=%llu beats_out_of_order=%llu "
                    "writes_overlapping=%llu snoops=%llu snoop_stalls=%llu ext_stores=%llu ext_held=%llu errors=%llu\n",
                    (unsigned long long)seed, (unsigned long long)cyc, (unsigned long long)n_ld, (unsigned long long)n_st, (unsigned long long)n_uc,
                    (unsigned long long)dut->cnt_rd_hit_o, (unsigned long long)dut->cnt_rd_merge_o, (unsigned long long)dut->cnt_no_install_o,
                    (unsigned long long)n_ooo, (unsigned long long)n_wr2, (unsigned long long)n_snp, (unsigned long long)n_snp_stall,
                    (unsigned long long)n_ext, (unsigned long long)n_conf, (unsigned long long)n_err);
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    for (uint64_t seed : {1, 2, 3}) { Bench b(seed); b.run(200); }
    std::printf("vl1d_core result=PASS\n");
    return 0;
}
