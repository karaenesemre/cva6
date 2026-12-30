// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Random traffic for the lockstep check of vlsu_vl1d_axi_adapter (direct port of tb_vlsu_vl1d_coherence_wrap).
//
// The bench only keeps every interface legal; vl1d_lockstep.sv compares the adapter with its reference in every
// cycle. It aims at the corners the directed benches rarely reach: a stalled host invalidation port with a full
// queue, uncached stores between WCB drains, interleaved R beats, B out of order, snoops and scalar store checks
// on busy lines, bus errors. The stimulus is fixed: the same seed gives the same run.

#include <verilated.h>
#include "Vtb_vlsu_vl1d_coherence_wrap.h"

#include <cstdint>
#include <cstdio>
#include <deque>
#include <random>
#include <vector>

static constexpr uint64_t BASE = 0x80000000ULL;

struct Fuzz {
    Vtb_vlsu_vl1d_coherence_wrap* dut = new Vtb_vlsu_vl1d_coherence_wrap;
    std::mt19937_64 rng;
    uint64_t cyc = 0;

    struct Read { uint8_t id; unsigned left; uint64_t ready; };
    struct Resp { uint8_t id; uint64_t ready; };
    std::vector<Read> reads;
    std::vector<Resp> bs;
    std::deque<uint8_t>  aws;    // accepted addresses whose data has not all arrived
    std::deque<uint64_t> invals; // cycle in which the host answers
    unsigned w_lasts = 0;        // complete data bursts without their address
    uint32_t tids = 0;           // TIDs in flight
    bool     req = false;
    unsigned req_tid = 0;
    // Per phase
    unsigned lines = 8, p_req = 80, p_store = 50, p_uc = 5, p_axi = 70, p_inval = 50, p_snoop = 5, p_rsp = 95, lat = 10;
    // Coverage
    uint64_t n_uc_st = 0, n_rd = 0, n_wr = 0, n_conf = 0, n_inval = 0, n_stall = 0;

    explicit Fuzz(uint64_t seed) : rng(seed) {}
    ~Fuzz() { dut->final(); delete dut; }
    bool pct(unsigned p) { return rng() % 100 < p; }
    uint64_t addr() { return BASE + (rng() % lines) * 64 * (rng() % 8 == 0 ? 64 : 1) + 8 * (rng() % 8); }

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
        p_inval = rng() % 3 ? 100 : rng() % 30;
        p_snoop = rng() % 2 ? 2 : rng() % 40;
        p_rsp   = rng() % 3 ? 100 : 20 + rng() % 80;
        lat     = 1 + rng() % 40;
        if (rng() % 4 == 0) {  // the host takes almost no invalidation: the queue fills up behind an uncached store
            lines = 12; p_req = 100; p_store = 95; p_uc = 1 + rng() % 8; p_axi = 100; p_inval = rng() % 4; lat = 60;
        }
    }

    void step(bool traffic) {
        if (!req && traffic && pct(p_req)) {
            const unsigned t = rng() % 16;
            if (!(tids >> t & 1)) {
                const bool uc = pct(p_uc);
                req = true; req_tid = t; tids |= 1u << t;
                dut->tb_req_is_store_i   = pct(p_store);
                dut->tb_req_cacheable_i  = !uc;
                dut->tb_req_idempotent_i = !uc || rng() % 2;
                if (uc && dut->tb_req_idempotent_i == 0) dut->tb_req_cacheable_i = rng() % 2;
                dut->tb_req_addr_i  = addr();
                dut->tb_req_size_i  = uc ? rng() % 4 : 3;
                dut->tb_req_be_i    = rng() % 3 ? 0xFF : rng() % 256;
                dut->tb_req_wdata_i = rng();
                dut->tb_req_tid_i   = t;
                n_uc_st += uc && dut->tb_req_is_store_i;
            }
        }
        dut->tb_req_valid_i         = req;
        dut->tb_rsp_ready_i         = pct(p_rsp);
        dut->axi_arready_i          = pct(p_axi);
        dut->axi_awready_i          = pct(p_axi);
        dut->axi_wready_i           = pct(p_axi);
        dut->host_inval_req_ready_i = pct(p_inval);
        dut->snoop_inval_valid_i    = pct(p_snoop);
        dut->snoop_inval_addr_i     = addr();
        dut->host_st_valid_i        = pct(20);
        dut->host_st_addr_i         = addr();
        dut->host_drain_wcb_i       = pct(traffic ? 2 : 100);

        size_t r = reads.empty() ? 0 : rng() % reads.size();
        const bool rv = !reads.empty() && reads[r].ready <= cyc && pct(p_axi);
        dut->axi_rvalid_i = rv;
        dut->axi_rid_i    = rv ? reads[r].id : rng() % 8;
        dut->axi_rdata_i  = rng();
        dut->axi_rresp_i  = pct(1) ? 2 : 0;
        dut->axi_rlast_i  = rv && reads[r].left == 1;

        size_t b = bs.empty() ? 0 : rng() % bs.size();
        const bool bv = !bs.empty() && bs[b].ready <= cyc && pct(p_axi);
        dut->axi_bvalid_i = bv;
        dut->axi_bid_i    = bv ? bs[b].id : rng() % 5;
        dut->axi_bresp_i  = pct(5) ? 2 : 0;

        const bool ir = !invals.empty() && invals.front() <= cyc;
        dut->host_inval_rsp_valid_i = ir;
        dut->eval();

        n_stall += dut->host_inval_req_valid_o && !dut->host_inval_req_ready_i;
        n_conf  += dut->host_st_conflict_o;
        if (req && dut->tb_req_ready_o) req = false;
        if (dut->tb_rsp_valid_o && dut->tb_rsp_ready_i) tids &= ~(1u << dut->tb_rsp_tid_o);
        if (rv && --reads[r].left == 0) reads.erase(reads.begin() + r);
        if (bv) bs.erase(bs.begin() + b);
        if (ir) invals.pop_front();
        if (dut->axi_arvalid_o && dut->axi_arready_i) {
            reads.push_back({uint8_t(dut->axi_arid_o), unsigned(dut->axi_arlen_o) + 1, cyc + 1 + rng() % lat}); n_rd++;
        }
        if (dut->axi_awvalid_o && dut->axi_awready_i) { aws.push_back(dut->axi_awid_o); n_wr++; }
        if (dut->axi_wvalid_o && dut->axi_wready_i && dut->axi_wlast_o) w_lasts++;
        while (!aws.empty() && w_lasts != 0) {
            bs.push_back({aws.front(), cyc + 1 + rng() % lat}); aws.pop_front(); w_lasts--;
        }
        if (dut->host_inval_req_valid_o && dut->host_inval_req_ready_i) { invals.push_back(cyc + 1 + rng() % 6); n_inval++; }

        dut->clk_i = 1; dut->eval();
        dut->clk_i = 0; dut->eval();
        cyc++;
    }

    bool drain() {
        p_axi = p_inval = p_rsp = 100; p_snoop = 0;
        for (int i = 0; i < 4000; i++) {
            step(false);
            if (!req && tids == 0 && !dut->vl1d_st_busy_o && reads.empty() && bs.empty() && invals.empty()) return true;
        }
        return false;
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Fuzz f(0x5eedULL);
    f.reset();
    bool ok = true;
    for (int p = 0; p < 400 && ok; p++) {
        f.phase();
        for (int i = 0; i < 1000; i++) f.step(true);
        if (p % 4 == 3 && !f.drain()) { std::printf("FAIL [vl1d_fuzz] cycle=%llu: TIMEOUT_OR_DEADLOCK\n", (unsigned long long)f.cyc); ok = false; }
    }
    std::printf("vl1d_fuzz result=%s cycles=%llu reads=%llu writes=%llu uncached_stores=%llu host_invals=%llu inval_stalls=%llu "
                "st_conflict_cycles=%llu\n", ok ? "PASS" : "FAIL", (unsigned long long)f.cyc, (unsigned long long)f.n_rd,
                (unsigned long long)f.n_wr, (unsigned long long)f.n_uc_st, (unsigned long long)f.n_inval,
                (unsigned long long)f.n_stall, (unsigned long long)f.n_conf);
    return ok ? 0 : 1;
}
