// Copyright 2026
// Replacement testbench for vlsu_vl1d_axi_adapter (through the direct port of tb_vlsu_vl1d_coherence_wrap).
//
// Build once per way count with -GVL1D_WAYS=<n> and -CFLAGS -DVL1D_WAYS=<n>.
//
// A cycle-accurate reference model (tree-PLRU, lowest invalid way first) predicts hit, merge or miss for
// every load the cache accepts. It sees only ports: the hit / merge / miss counters tell in which cycle a
// load was looked up. The data of every response is checked as well.
//
//   P1: a hit line outlives the next refill
//   P2: a way emptied by a snoop is refilled before any valid way is given up
//   P3: a hit and a refill in the same set and cycle both reach the tree
//   P4: random loads and snoops on a few crowded sets
//
//   --only <P1..P4>   Run a single scenario

#include <verilated.h>
#include "Vtb_vlsu_vl1d_coherence_wrap.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <random>
#include <string>
#include <vector>

static constexpr unsigned WAYS = VL1D_WAYS;
static constexpr unsigned SETS = 16384 / 64 / WAYS;
static constexpr uint64_t BASE = 0x80000000ULL;  // set 0 for every way count

static uint64_t line_of(unsigned set, unsigned n) { return BASE / 64 + set + uint64_t(n) * SETS; }
static unsigned set_of(uint64_t line) { return unsigned(line % SETS); }
static uint64_t word_at(uint64_t addr) { return (addr >> 3) * 0x9E3779B97F4A7C15ULL; }

struct SetModel {
    std::array<uint64_t, WAYS> line{};
    std::array<bool, WAYS>     valid{};
    std::array<bool, WAYS>     node{};  // heap order, WAYS - 1 used; true = replace in the upper half

    int find(uint64_t l) const {
        for (unsigned w = 0; w < WAYS; w++) if (valid[w] && line[w] == l) return int(w);
        return -1;
    }
    unsigned victim() const {
        for (unsigned w = 0; w < WAYS; w++) if (!valid[w]) return w;
        unsigned n = 0;
        while (n < WAYS - 1) n = 2 * n + 1 + node[n];
        return n - (WAYS - 1);
    }
    void touch(unsigned way) {
        for (unsigned n = way + WAYS - 1; n != 0; n = (n - 1) / 2) node[(n - 1) / 2] = (n % 2) != 0;
    }
};

enum Outcome { HIT, MERGE, MISS };
static const char* const NAME[] = {"hit", "merge", "miss"};

struct Tb {
    Vtb_vlsu_vl1d_coherence_wrap* dut = new Vtb_vlsu_vl1d_coherence_wrap;
    std::mt19937 rng{0x9172u};
    uint64_t cyc = 0;
    bool     ok  = true;

    std::vector<SetModel> model{SETS};
    struct Refill { bool poisoned; };
    std::map<uint64_t, Refill> refills;  // lines between miss and last beat

    struct Read { uint8_t id; uint64_t addr; unsigned beat; uint64_t ready; };
    std::deque<Read> reads;
    int  rd_lat    = 4;
    bool rd_random = false;
    bool hold_last = false;  // keep back the last beat of a refill

    std::deque<uint64_t> lookups;  // accepted by the skid, not yet looked up
    std::map<uint8_t, uint64_t> waiting;  // TID -> address
    bool     req_valid = false, snoop_valid = false;
    uint64_t req_addr = 0, snoop_line = 0;
    uint8_t  req_tid = 0;

    Outcome  last = MISS;
    uint64_t n_out[3] = {}, n_snoop = 0, n_collide = 0;

    ~Tb() { dut->final(); delete dut; }

    void fail(const std::string& msg) {
        if (ok) std::printf("FAIL [vl1d_plru] ways=%u cycle=%llu: %s\n", WAYS, (unsigned long long)cyc, msg.c_str());
        ok = false;
    }

    void reset() {
        dut->clk_i = 0; dut->rst_ni = 0;
        dut->host_result_ready_i = 1; dut->host_stbuf_empty_i = 1;
        dut->tb_direct_en_i = 1; dut->tb_req_size_i = 3; dut->tb_req_be_i = 0xFF;
        dut->tb_req_cacheable_i = 1; dut->tb_req_idempotent_i = 1; dut->tb_rsp_ready_i = 1;
        for (int i = 0; i < 6; i++) { dut->clk_i = 1; dut->eval(); dut->clk_i = 0; dut->eval(); }
        dut->rst_ni = 1; dut->eval();
    }

    void step() {
        dut->tb_req_valid_i      = req_valid;
        dut->tb_req_addr_i       = req_addr;
        dut->tb_req_tid_i        = req_tid;
        dut->snoop_inval_valid_i = snoop_valid;
        dut->snoop_inval_addr_i  = snoop_line * 64;
        dut->axi_arready_i       = !rd_random || rng() % 4 != 0;

        const bool beat = !reads.empty() && reads.front().ready <= cyc &&
                          !(hold_last && reads.front().beat == 7) && !(rd_random && rng() % 5 == 0);
        const Read rd = reads.empty() ? Read{} : reads.front();
        const bool last_beat = beat && rd.beat == 7;
        dut->axi_rvalid_i = beat;
        dut->axi_rid_i    = rd.id;
        dut->axi_rdata_i  = word_at(rd.addr + 8 * rd.beat);
        dut->axi_rlast_i  = last_beat;
        dut->eval();

        const bool req_hs = req_valid && dut->tb_req_ready_o;
        const bool ar_hs  = dut->axi_arvalid_o && dut->axi_arready_i;
        const Read ar{uint8_t(dut->axi_arid_o), dut->axi_araddr_o, 0, cyc + (rd_random ? rng() % 12 : rd_lat)};
        if (dut->tb_rsp_valid_o) {
            auto it = waiting.find(dut->tb_rsp_tid_o);
            if (it == waiting.end()) fail("response without a request");
            else {
                if (dut->tb_rsp_rdata_o != word_at(it->second) || dut->tb_rsp_error_o) fail("wrong load data");
                waiting.erase(it);
            }
        }
        const uint64_t before[3] = {dut->vl1d_rd_hit_o, dut->vl1d_rd_merge_o, dut->vl1d_rd_miss_o};

        dut->clk_i = 1; dut->eval();
        dut->clk_i = 0; dut->eval();

        // The state before this clock edge decides the lookup and the victim
        const uint64_t after[3] = {dut->vl1d_rd_hit_o, dut->vl1d_rd_merge_o, dut->vl1d_rd_miss_o};
        const uint64_t rd_line  = rd.addr / 64;
        const unsigned way      = last_beat ? model[set_of(rd_line)].victim() : 0;
        int hit_set = -1;
        for (int o = 0; o < 3; o++) {
            if (after[o] == before[o]) continue;
            if (lookups.empty()) { fail("lookup without a request"); break; }
            const uint64_t line = lookups.front();
            lookups.pop_front();
            SetModel& s = model[set_of(line)];
            const int w = s.find(line);
            const Outcome want = w >= 0 ? HIT : refills.count(line) ? MERGE : MISS;
            if (o != want) {
                fail(std::string(NAME[o]) + " instead of " + NAME[want] + " in set " + std::to_string(set_of(line)) +
                     ", line " + std::to_string((line - BASE / 64) / SETS));
            }
            last = Outcome(o);
            n_out[o]++;
            if (want == HIT) { s.touch(unsigned(w)); hit_set = int(set_of(line)); }
            if (want == MISS) refills[line] = {false};
        }
        if (snoop_valid) {
            SetModel& s = model[set_of(snoop_line)];
            const int w = s.find(snoop_line);
            if (w >= 0) { s.valid[unsigned(w)] = false; n_snoop++; }
            auto it = refills.find(snoop_line);
            if (it != refills.end()) it->second.poisoned = true;
        }
        if (last_beat) {
            if (!refills[rd_line].poisoned) {
                SetModel& s = model[set_of(rd_line)];
                s.line[way] = rd_line; s.valid[way] = true; s.touch(way);
                n_collide += hit_set == int(set_of(rd_line));
            }
            refills.erase(rd_line);
        }

        if (beat) { if (last_beat) reads.pop_front(); else reads.front().beat++; }
        if (ar_hs) reads.push_back(ar);
        if (req_hs) { lookups.push_back(req_addr / 64); waiting[req_tid] = req_addr; req_valid = false; }
        snoop_valid = false;
        cyc++;
    }

    bool start(uint64_t addr) {  // needs a free TID
        for (uint8_t t = 0; t < 16; t++) {
            if (!waiting.count(t)) { req_valid = true; req_addr = addr; req_tid = t; return true; }
        }
        return false;
    }
    void settle() {
        int n = 0;
        do step(); while (ok && (req_valid || !waiting.empty() || !reads.empty() || !refills.empty()) && ++n < 2000);
        if (n >= 2000) fail("TIMEOUT_OR_DEADLOCK");
    }
    Outcome load(uint64_t line) { start(line * 64); settle(); return last; }
    void snoop(uint64_t line) { snoop_valid = true; snoop_line = line; step(); }
    void expect(uint64_t line, Outcome o, const char* what) {
        if (load(line) != o) fail(std::string(what) + ": " + NAME[last] + " instead of " + NAME[o]);
    }
    void fill(unsigned set) { for (unsigned n = 0; n < WAYS; n++) expect(line_of(set, n), MISS, "cold line"); }
    void flush() {  // empty the cache through snoops
        for (auto& s : model) for (unsigned w = 0; w < WAYS; w++) if (s.valid[w]) snoop(s.line[w]);
    }
};

static void p1_hot_line(Tb& t) {
    if (WAYS == 1) return;
    for (unsigned s = 0; s < SETS && t.ok; s++) {
        t.fill(s);
        t.expect(line_of(s, 0), HIT, "filled line");
        t.expect(line_of(s, WAYS), MISS, "new line");
        t.expect(line_of(s, 0), HIT, "hot line after the refill");
    }
}

static void p2_snooped_way(Tb& t) {
    for (unsigned k = 0; k < WAYS && t.ok; k++) {
        t.flush();
        t.fill(k);
        t.expect(line_of(k, k), HIT, "filled line");  // way k is the last one the tree would choose
        t.snoop(line_of(k, k));
        t.expect(line_of(k, WAYS), MISS, "new line");
        for (unsigned n = 0; n < WAYS; n++) if (n != k) t.expect(line_of(k, n), HIT, "valid line next to a snooped way");
        t.expect(line_of(k, WAYS), HIT, "line in the snooped way");
        t.expect(line_of(k, k), MISS, "snooped line");
    }
}

static void p3_same_cycle(Tb& t) {
    if (WAYS < 4) return;  // with two ways the refill rewrites the only bit
    t.flush();
    const unsigned s = 5;
    t.fill(s);                         // the next victims are way 0 and then way WAYS / 2
    t.hold_last = true;
    t.start(line_of(s, WAYS) * 64);
    for (int i = 0; i < 40; i++) t.step();
    t.start(line_of(s, WAYS / 2) * 64);
    t.step();                          // the hit is looked up in the next cycle, together with the last beat
    t.hold_last = false;
    const uint64_t n = t.n_collide;
    t.settle();
    if (t.n_collide != n + 1) t.fail("the hit and the refill missed each other");
    t.expect(line_of(s, WAYS + 1), MISS, "new line");
    t.expect(line_of(s, WAYS / 2), HIT, "line hit in the cycle of a refill");
}

static void p4_random(Tb& t) {
    t.rd_random = true;
    const uint64_t n = t.n_collide;
    for (int i = 0; i < 300000 && t.ok; i++) {
        const unsigned set = t.rng() % 3 * (SETS / 3), num = t.rng() % (WAYS + 1 + t.rng() % 3);
        if (!t.req_valid && t.rng() % 3 != 0) t.start(line_of(set, num) * 64 + 8 * (t.rng() % 8));
        if (t.rng() % 40 == 0) { t.snoop_valid = true; t.snoop_line = line_of(set, num); }
        t.step();
    }
    t.settle();
    t.rd_random = false;
    if (t.ok && t.n_collide - n < 500) t.fail("too few hits in the cycle of a refill of the same set");
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string only;
    for (int i = 1; i + 1 < argc; i++) if (std::string(argv[i]) == "--only") only = argv[i + 1];

    const struct { const char* name; void (*fn)(Tb&); } cases[] = {
        {"P1", p1_hot_line}, {"P2", p2_snooped_way}, {"P3", p3_same_cycle}, {"P4", p4_random}};
    int passed = 0, total = 0;
    for (const auto& c : cases) {
        if (!only.empty() && only != c.name) continue;
        Tb t;
        t.reset();
        c.fn(t);
        total++;
        passed += t.ok;
        std::printf("[%s] ways=%u %s: %llu hits, %llu merges, %llu misses, %llu snooped lines, %llu same-cycle hit+refill\n",
                    c.name, WAYS, !t.ok ? "FAIL" : t.cyc ? "PASS" : "PASS (needs more ways)", (unsigned long long)t.n_out[HIT], (unsigned long long)t.n_out[MERGE],
                    (unsigned long long)t.n_out[MISS], (unsigned long long)t.n_snoop, (unsigned long long)t.n_collide);
    }
    std::printf("vl1d_plru ways=%u result=%s %d/%d\n", WAYS, passed == total ? "PASS" : "FAIL", passed, total);
    return passed == total ? 0 : 1;
}
