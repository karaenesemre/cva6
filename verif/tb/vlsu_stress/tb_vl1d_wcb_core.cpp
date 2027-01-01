// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Standalone bench of vl1d_wcb_core: random traffic against a memory that behaves unlike the AXI4 bridge.
//
//   - The beats of a line come back in any order and mixed with other IDs; data is read from memory when the
//     request is accepted or when the beat is sent.
//   - Several writes are under way at once; data_done, cmpl and release come with independent delays.
//   - Snoops use the full handshake: responses are held back, so requests are too.
//   - An external store reaches memory before its snoop, or, like a scalar store in the SoC, long after it. In the
//     second case the bench behaves like vlsu_core and sends no requests until the data is there.
//
// Every line read must be one that a load waits for, no line is read twice at a time, and no MSHR may be left at the
// end. Half of the phases use lines on both sides of a 4 KiB page boundary. With PREFETCH a line may also be read
// after a load of the line before it in the same page, but only inside the region set in the wrapper (PF_LINES).
//
// Loads and written lines are checked against the history of every word: vl1d_word_history.h.
// Fixed seeds: the same binary always gives the same run. Argument: seeds=<first>:<last>, default 1:3.

#include <verilated.h>
#include "Vtb_vl1d_wcb_core_wrap.h"
#include "vl1d_word_history.h"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <random>

static constexpr uint64_t BASE = 0x80000000ULL;
static constexpr unsigned WCB = 4, UC = 4, SETS = 64;
static constexpr uint64_t PF_BYTES = 5 * 4096;  // prefetch region: this many bytes from BASE, as in the wrapper
#ifndef PREFETCH
#define PREFETCH 0
#endif

using Store = WordHistory::Store;
struct Tid   { bool busy = false, store = false, uc = false, cmpl = false; uint64_t word = 0, snooped = 0, t = 0; unsigned own = 0; };
struct Read  { unsigned id; bool uc; uint64_t addr; std::vector<unsigned> beats; bool early; uint64_t data[8]; uint64_t t; };
struct Write {
    unsigned id; bool uc = false; uint64_t line = 0; std::vector<unsigned> beats; uint64_t data[8] = {}; uint8_t strb[8] = {};
    enum { READ, DONE, APPLIED, CMPL } st = READ; uint64_t t = 0; std::vector<Store> stores; bool addr_ok = false;
};
struct Snoop { uint64_t word, seq, t; };

struct Bench : WordHistory {
    Vtb_vl1d_wcb_core_wrap* dut = new Vtb_vl1d_wcb_core_wrap;
    std::mt19937_64 rng;
    uint64_t seed, cyc = 0;
    std::vector<Read> reads;
    std::vector<Write> writes;
    std::deque<Snoop> snoops, snp_wait;
    Tid tid[16];
    // Current request, external store and held read request
    bool req = false; Store rq{}; bool rq_store = false, rq_uc = false; uint64_t rq_addr = 0;
    bool ext = false, ext_late = false; uint64_t ext_word = 0;
    // External store whose snoop goes first: data on its way to memory, which it reaches in cycle t once the snoop is answered
    struct { bool on = false, answered = false; uint64_t word = 0, data = 0, t = 0; uint8_t be = 0; } late;
    uint64_t last_ld = BASE, lead = 0, recheck = 0;  // lead: load to send before such a store; recheck: word to load after it
    std::unordered_map<uint64_t, bool> asked;  // lines loaded since the line after them was last prefetched
    bool rd_held = false; uint64_t rd_addr = 0; unsigned rd_id = 0;
    uint64_t credit_t = 0; std::deque<uint64_t> uc_t;  // last cycle with credit, acceptance of the uncached stores
    // Per phase
    unsigned lines = 8, p_req = 80, p_store = 50, p_uc = 5, p_mem = 70, p_rsp = 90, p_ext = 5, p_snp = 70, p_credit = 90, lat = 10, p_late = 0, p_seq = 0, first = 0;
    uint64_t base = BASE;
    // Coverage
    uint64_t n_ld = 0, n_st = 0, n_ooo = 0, n_mix = 0, n_wr2 = 0, n_snp = 0, n_snp_stall = 0, n_conf = 0, n_ext = 0, n_err = 0, n_uc = 0, n_reuse = 0, n_late = 0, n_page = 0, n_pf = 0, n_outside = 0;

    explicit Bench(uint64_t s) : rng(s), seed(s) {}
    ~Bench() { dut->final(); delete dut; }

    bool pct(unsigned p) { return rng() % 100 < p; }
    [[noreturn]] void fail(const char* fmt, ...) {
        char b[300]; va_list a; va_start(a, fmt); std::vsnprintf(b, sizeof b, fmt, a); va_end(a);
        std::printf("FAIL [vl1d_core] seed=%llu cycle=%llu: %s\n", (unsigned long long)seed, (unsigned long long)cyc, b);
        std::fflush(stdout); std::_Exit(1);
    }
    uint64_t addr() {  // few lines, some of them in the same set
        const uint64_t l = rng() % lines;
        return base + (first + (l & 7) + (l >> 3) * SETS) * 64 + 8 * (rng() % 8);
    }
    void phase() {
        lines = 2 + rng() % 60;   p_req = 20 + rng() % 81; p_store = rng() % 101;     p_uc = rng() % 3 ? rng() % 4 : rng() % 50;
        p_mem = 10 + rng() % 91;  p_ext = rng() % 25;      p_snp = 10 + rng() % 91;   p_credit = rng() % 3 ? 100 : 10 + rng() % 60;
        p_rsp = rng() % 3 ? 100 : 20 + rng() % 80;         lat = 1 + rng() % 40;
        first = rng() % 2 ? 60 : 0;  // 60: four lines at the end of a page, four at the start of the next
        p_late = rng() % 4 ? 0 : 80;
        p_seq = rng() % 2 ? 0 : rng() % 90;
        base = BASE - (rng() % 4 ? 0 : 4 * 4096);  // now and then also below the prefetch region; many lines also reach past its end
    }

    bool waiting(uint64_t line) {  // a cacheable load of this line is not answered yet
        for (auto& x : tid) if (x.busy && !x.store && !x.uc && (x.word & ~63ULL) == line) return true;
        return false;
    }
    void new_request(uint64_t forced = 0) {  // forced: cacheable load of this word
        std::vector<int> f;
        for (int t = 0; t < 16; t++) if (!tid[t].busy) f.push_back(t);
        if (f.empty()) return;
        req = true; rq_store = !forced && pct(p_store); rq_uc = !forced && pct(p_uc);
        rq = Store{addr(), uint8_t(rng() % 3 ? 0xFF : 1 + rng() % 255), rng(), f[rng() % f.size()], false, 0, rq_uc};
        // Streams: loads of the line after the one loaded last, up to the last page that addr() reaches, and stores to it
        if (!rq_uc && pct(p_seq) && last_ld + 64 < base + 9 * 4096) rq.word = (last_ld & ~63ULL) + 64 + (rq.word & 56);
        // Loads that join a line read in its last beats
        if (!rq_store && !rq_uc && pct(25))
            for (auto& r : reads) if (!r.uc && r.beats.size() <= 2 && !waiting(r.addr)) { rq.word = r.addr + (rq.word & 56); break; }
        if (!rq_store && !rq_uc && recheck) { rq.word = recheck; recheck = 0; }
        if (forced) rq.word = forced;
        rq_addr = rq.word;
        unsigned size = 3;
        if (rq_uc) {
            size = rng() % 4;
            const unsigned off = (rng() % 8) & ~((1u << size) - 1);
            rq_addr += off; rq.be = uint8_t(((1u << (1u << size)) - 1) << off);
        }
        if (rq_store) rq.data = fresh(rq.word, rq.be, rq.data);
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

    void check_line_read(uint64_t line) {
        for (auto& o : reads) if (!o.uc && o.addr == line) fail("line 0x%llx is read twice at the same time", (unsigned long long)line);
        if (!waiting(line)) {
            if (!PREFETCH) fail("read of line 0x%llx that no load waits for", (unsigned long long)line);
            if (line < BASE || line >= BASE + PF_BYTES) fail("prefetch of 0x%llx outside the region", (unsigned long long)line);
            if ((line & 4095) == 0) fail("prefetch of 0x%llx crosses a 4 KiB page", (unsigned long long)line);
            if (!asked[line - 64]) fail("prefetch of 0x%llx without a load of the line before it", (unsigned long long)line);
            asked[line - 64] = waiting(line - 64);
            n_pf++;
        } else {
            n_outside += line < BASE || line >= BASE + PF_BYTES;
        }
        n_page += (line & 4095) == 4032;
    }

    // The write must be the merge of the oldest stores to its line; those stores belong to it from now on
    void match(Write& w) {
        if (!take(w.line, w.data, w.strb, w.uc, w.stores)) fail("write id=%u line=0x%llx is not the merge of the accepted stores", w.id, (unsigned long long)w.line);
    }

    void step(bool traffic) {
        if (!req && lead) { new_request(lead); if (req) lead = 0; }
        if (!req && traffic && !late.on && !(ext && ext_late) && pct(p_req)) new_request();
        if (!ext && !late.on && traffic && pct(p_ext)) {
            ext = true; ext_word = addr(); ext_late = pct(p_late);
            if (ext_late && (ext_word & 4095) >= 64) lead = ext_word - 64;
        }
        // Until such a store goes, snoops of lines that nobody reads here keep the lookup port busy. A prefetch that the
        // load of `lead` asks for can then still be waiting when the snoop of the store is done and its data is not in memory.
        while (ext && ext_late && snoops.size() < 3) snoops.push_back({addr() + 0x100000, 0, 0});
        dut->req_valid_i    = req;
        dut->rsp_ready_i    = pct(p_rsp);
        dut->rd_req_ready_i = pct(p_mem);
        dut->wr_req_ready_i = pct(p_mem);
        dut->uc_wr_credit_i = pct(p_credit);
        dut->drain_i        = pct(traffic ? 2 : 100);
        dut->pf_allow_i     = !late.on && pct(90);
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
        dut->rd_rsp_valid_i = rv; dut->rd_rsp_id_i = rng() % 8; dut->rd_rsp_beat_i = rng() % 8; dut->rd_rsp_data_i = rng();
        dut->rd_rsp_err_i   = rng() % 2; dut->rd_rsp_last_i = rng() % 2;
        if (rv) {
            Read& r = reads[ri];
            bi = rng() % r.beats.size();
            const unsigned b = r.beats[bi];
            const uint64_t w = r.uc ? r.addr & ~7ULL : r.addr + 8 * b;
            dut->rd_rsp_id_i = r.id; dut->rd_rsp_beat_i = b; dut->rd_rsp_err_i = bad(w); dut->rd_rsp_last_i = r.beats.size() == 1;
            dut->rd_rsp_data_i = r.early ? r.data[b] : value(w);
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
                if (const char* m = check_load(t.word, t.own, t.snooped, dut->rsp_rdata_o))
                    fail("load word=0x%llx %s: 0x%llx (uncached=%d)", (unsigned long long)t.word, m, (unsigned long long)dut->rsp_rdata_o, t.uc);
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
                accept(rq); n_st++;
                if (rq_uc) uc_t.push_back(cyc);
            } else {
                n_ld++;
                if (!rq_uc) { last_ld = rq.word; asked[rq.word & ~63ULL] = true; }
            }
            n_uc += rq_uc; req = false;
        }

        // ---- External store: held back while a line of the core conflicts ----
        n_conf += ext && dut->ext_st_conflict_o;
        bool ld_open = req || lead;
        for (auto& t : tid) ld_open |= t.busy && !t.store;
        if (ext && !dut->ext_st_conflict_o && !(ext_late && ld_open)) {  // a scalar store retires after all older loads
            if (answered_store_open(ext_word & ~63ULL)) fail("external store to 0x%llx passes an own store", (unsigned long long)ext_word);
            const uint8_t be = uint8_t(1 + rng() % 255);
            const uint64_t d = fresh(ext_word, be, rng());
            if (ext_late) {
                late = {true, false, ext_word, d, 0, be}; snoops.push_back({ext_word, 0, cyc}); n_late++;
            } else {
                put(ext_word, be, d); snoops.push_back({ext_word, seq, cyc + rng() % 8});
            }
            ext = false; n_ext++;
        } else if (late.on && !late.answered && snoops.empty() && snp_wait.empty()) {
            late.answered = true; late.t = cyc + rng() % 60;
        } else if (late.on && late.answered && late.t <= cyc) {
            put(late.word, late.be, late.data); word(late.word).snooped = seq; late.on = late.answered = false; recheck = late.word;
        }

        // ---- Reads ----
        if (rd_held && (!dut->rd_req_valid_o || dut->rd_req_addr_o != rd_addr || dut->rd_req_id_o != rd_id)) fail("read request changed before it was accepted");
        rd_held = dut->rd_req_valid_o && !dut->rd_req_ready_i; rd_addr = dut->rd_req_addr_o; rd_id = dut->rd_req_id_o;
        if (rv) { reads[ri].beats.erase(reads[ri].beats.begin() + bi); if (reads[ri].beats.empty()) reads.erase(reads.begin() + ri); }
        if (dut->rd_req_valid_o && dut->rd_req_ready_i) {
            Read r{unsigned(dut->rd_req_id_o), bool(dut->rd_req_uncached_o), dut->rd_req_addr_o, {0}, pct(50), {}, cyc + 1 + rng() % lat};
            for (auto& o : reads) if (o.id == r.id) fail("read id=%u used twice", r.id);
            if (!r.uc && (r.addr & 63)) fail("line read is not aligned");
            if (!r.uc) check_line_read(r.addr);
            if (!r.uc) for (unsigned b = 1; b < 8; b++) r.beats.push_back(b);
            for (unsigned b : r.beats) r.data[b] = value((r.addr & ~7ULL) + 8 * b);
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
            apply(w.line, w.data, w.strb, w.stores);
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
        return !req && !ext && !late.on && !dut->mshr_busy_o && reads.empty() && writes.empty() && snoops.empty() && snp_wait.empty() && !dut->busy_o;
    }
    void drain() {
        p_mem = p_rsp = p_snp = p_credit = 100;
        for (int i = 0; i < 4000; i++) {
            step(false);
            if (idle()) {
                if (left_over()) fail("a store to line 0x%llx never reached memory", (unsigned long long)left_over());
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
        for (auto v : {n_ooo, n_mix, n_wr2, n_snp_stall, n_conf, n_err, n_uc, n_reuse, n_late, n_page, uint64_t(dut->cnt_rd_hit_o), uint64_t(dut->cnt_rd_merge_o),
                       uint64_t(dut->cnt_no_install_o)})
            if (v < 100) fail("the stimulus does not cover everything it should");
        if (PREFETCH && (n_pf < 100 || n_outside < 100)) fail("too few prefetches or loads outside the region");
        std::printf("vl1d_core seed=%llu cycles=%llu loads=%llu stores=%llu uncached=%llu hits=%llu merges=%llu no_install=%llu beats_out_of_order=%llu "
                    "writes_overlapping=%llu snoops=%llu snoop_stalls=%llu ext_stores=%llu ext_held=%llu late_data=%llu page_end_reads=%llu prefetches=%llu reads_outside_region=%llu errors=%llu\n",
                    (unsigned long long)seed, (unsigned long long)cyc, (unsigned long long)n_ld, (unsigned long long)n_st, (unsigned long long)n_uc,
                    (unsigned long long)dut->cnt_rd_hit_o, (unsigned long long)dut->cnt_rd_merge_o, (unsigned long long)dut->cnt_no_install_o,
                    (unsigned long long)n_ooo, (unsigned long long)n_wr2, (unsigned long long)n_snp, (unsigned long long)n_snp_stall,
                    (unsigned long long)n_ext, (unsigned long long)n_conf, (unsigned long long)n_late,
                    (unsigned long long)n_page, (unsigned long long)n_pf, (unsigned long long)n_outside, (unsigned long long)n_err);
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    unsigned long long lo = 1, hi = 3;
    for (int i = 1; i < argc; i++) std::sscanf(argv[i], "seeds=%llu:%llu", &lo, &hi);
    for (unsigned long long seed = lo; seed <= hi; seed++) { Bench b(seed); b.run(200); }
    std::printf("vl1d_core result=PASS\n");
    return 0;
}
