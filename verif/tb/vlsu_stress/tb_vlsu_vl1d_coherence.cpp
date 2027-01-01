// Copyright 2026
// Dedicated Coherence Torture Testbench for vpu_portable_top + vlsu_vl1d_axi_adapter.
//
// Models a simulated scalar host + simulated 16 B-line scalar L1D + AXI4 DRAM
// (with configurable latency, backpressure, and per-beat SLVERR injection).
//
// Scenarios:
//   C1: Scalar Write -> VLSU Read (snoop invalidation)
//   C2: VLSU Write -> Scalar Read (WCB drain + vl1d_st_busy + deduplicated 16 B host_inval)
//   C3: WCB-to-Load RAW & Self-Invalidation (unaligned partial byte store -> immediate load)
//   C4: Refill-vs-Snoop Race (MSHR Poisoning during 30-cycle AXI AR refill)
//   C5: 4-Way Set Conflict Thrash & PLRU Eviction (8 lines -> same set + stores + snoops)
//   C6: Uncacheable Bypass (ARLEN=0 / AWLEN=0 / sync B) & Sub-Line SLVERR (beat 4 error)
//
// Negative Self-Check Flags (verify tests deterministically FAIL when coherence is broken):
//   --neg-no-snoop       Suppress snoop_inval_valid_i on scalar writes (breaks C1 & C4)
//   --neg-no-host-inval  Drop host_inval invalidations into simulated scalar L1D (breaks C2)
//   --only <C1..C13>     Run a single scenario

#include <verilated.h>
#include "Vtb_vlsu_vl1d_coherence_wrap.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <map>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#ifndef PREFETCH
#define PREFETCH 0
#endif

static constexpr uint64_t MEM_BASE = 0x80010000ULL;
static constexpr size_t   MEM_SIZE = 0x40000;  // 256 KiB (supports 4 KiB set-conflict stride)

// RVV 1.0 Instruction Encoders
static uint32_t enc_vsetivli(uint32_t rd, uint32_t uimm5, uint32_t vtypei) {
    return (0x3U << 30) | ((vtypei & 0x3FFU) << 20) | ((uimm5 & 0x1FU) << 15) |
           (0x7U << 12) | ((rd & 0x1FU) << 7) | 0x57U;
}
static uint32_t enc_vle(uint32_t vd, uint32_t rs1, uint32_t width) {
    // width: 0=e8, 6=e32, 7=e64; vm=1 (unmasked), mop=0 (unit-stride)
    return (1U << 25) | ((rs1 & 0x1FU) << 15) | ((width & 0x7U) << 12) |
           ((vd & 0x1FU) << 7) | 0x07U;
}
static uint32_t enc_vse(uint32_t vs3, uint32_t rs1, uint32_t width) {
    return (1U << 25) | ((rs1 & 0x1FU) << 15) | ((width & 0x7U) << 12) |
           ((vs3 & 0x1FU) << 7) | 0x27U;
}
static uint32_t enc_vadd_vi(uint32_t vd, uint32_t vs2, int32_t imm5) {
    return (1U << 25) | ((vs2 & 0x1FU) << 20) | ((uint32_t(imm5) & 0x1FU) << 15) |
           (0x3U << 12) | ((vd & 0x1FU) << 7) | 0x57U;
}

// Simulated 16 B-line Scalar L1D (modeling CVA6 HPDCache 16 B lines)
struct ScalarL1D {
    std::unordered_map<uint64_t, std::array<uint8_t, 16>> lines;
    std::vector<uint64_t> inval_log;
    bool drop_host_inval = false;

    void clear() {
        lines.clear();
        inval_log.clear();
    }

    uint64_t read64(uint64_t addr, const std::vector<uint8_t>& dram) {
        uint64_t line_base = addr & ~0xFULL;
        uint64_t off       = addr & 0xFULL;
        auto it = lines.find(line_base);
        if (it == lines.end()) {
            std::array<uint8_t, 16> line{};
            for (size_t i = 0; i < 16; ++i) {
                uint64_t a = line_base + i;
                line[i] = (a >= MEM_BASE && a < MEM_BASE + dram.size()) ? dram[a - MEM_BASE] : 0;
            }
            it = lines.emplace(line_base, line).first;
        }
        uint64_t v = 0;
        for (int b = 0; b < 8; ++b) v |= (uint64_t(it->second[off + b]) << (8 * b));
        return v;
    }

    void write64(uint64_t addr, uint64_t val, std::vector<uint8_t>& dram) {
        for (int b = 0; b < 8; ++b) {
            uint64_t a = addr + b;
            if (a >= MEM_BASE && a < MEM_BASE + dram.size()) {
                dram[a - MEM_BASE] = uint8_t((val >> (8 * b)) & 0xFF);
            }
        }
        uint64_t line_base = addr & ~0xFULL;
        auto it = lines.find(line_base);
        if (it != lines.end()) {
            uint64_t off = addr & 0xFULL;
            for (int b = 0; b < 8; ++b) it->second[off + b] = uint8_t((val >> (8 * b)) & 0xFF);
        }
    }

    void write8(uint64_t addr, uint8_t val, std::vector<uint8_t>& dram) {
        if (addr >= MEM_BASE && addr < MEM_BASE + dram.size()) dram[addr - MEM_BASE] = val;
        uint64_t line_base = addr & ~0xFULL;
        auto it = lines.find(line_base);
        if (it != lines.end()) it->second[addr & 0xFULL] = val;
    }

    void apply_host_inval(uint64_t addr) {
        uint64_t line_base = addr & ~0xFULL;
        inval_log.push_back(line_base);
        if (!drop_host_inval) {
            lines.erase(line_base);
        }
    }
};

struct AxiRdTx {
    uint8_t  id;
    uint64_t addr;
    uint8_t  len;
    uint8_t  size;
    uint8_t  beats_sent;
    uint64_t ready_cycle;
    std::array<uint64_t, 8> snap_data{};
    std::array<uint8_t, 8>  snap_rresp{};
};

struct AxiWrTx {
    uint8_t  id;
    uint64_t addr;
    uint8_t  len;
    uint8_t  size;
    uint8_t  beats_rcvd;
};

struct AxiBTx {
    uint8_t  id;
    uint64_t ready_cycle;
};

struct HostInvalPending {
    uint64_t addr;
    uint64_t ready_cycle;
};

struct CoherenceTB {
    Vtb_vlsu_vl1d_coherence_wrap* dut = nullptr;
    std::vector<uint8_t> dram;
    ScalarL1D scalar_l1d;
    std::mt19937 rng{0xC04E0001u};

    uint64_t cyc = 0;
    uint8_t  next_cmd_id = 1;

    // Configurable knobs
    int      fixed_rd_lat = 4;
    int      fixed_wr_lat = 4;
    bool     enable_bp    = true;
    int      inval_lat    = 3;
    bool     neg_no_snoop = false;

    // Sub-line SLVERR injection
    bool     slverr_en    = false;
    uint64_t slverr_addr_lo = 0;
    uint64_t slverr_addr_hi = 0;

    // Scheduled snoop hook (for C4 mid-refill injection)
    bool     c4_hook_armed    = false;
    uint64_t c4_target_line   = 0;
    uint64_t c4_fire_cycle    = 0;
    bool     c4_ar_seen       = false;
    bool     c4_fired         = false;
    std::array<uint64_t, 8> c4_new_words{};

    // AXI slave queues & monitors
    std::deque<AxiRdTx> rd_q;
    std::deque<AxiWrTx> wr_q;
    std::deque<AxiBTx>  b_q;
    std::deque<HostInvalPending> inval_q;

    uint64_t axi_ar_cnt = 0;
    std::unordered_map<uint64_t, uint64_t> ar_of_line;
    // Reads on AR so far; with the prefetcher only those of this line, because the next line may be read as well
    uint64_t ar_cnt(uint64_t line) { return PREFETCH ? ar_of_line[line] : axi_ar_cnt; }
    uint64_t axi_aw_cnt = 0;
    uint64_t axi_b_cnt  = 0;
    std::vector<std::pair<uint64_t, uint8_t>> ar_log;  // (addr, len)
    std::vector<std::pair<uint64_t, uint8_t>> aw_log;  // (addr, len)
    std::vector<uint8_t>                      wstrb_log;

    // Pending snoop pulse for next cycle
    bool     pend_snoop_valid = false;
    uint64_t pend_snoop_addr  = 0;

    // Direct-mode captured responses
    struct DirectRsp {
        uint8_t  tid;
        uint64_t rdata;
        bool     error;
        uint64_t cyc;
    };
    std::vector<DirectRsp> direct_rsps;

    CoherenceTB() : dram(MEM_SIZE, 0) {
        dut = new Vtb_vlsu_vl1d_coherence_wrap();
    }
    ~CoherenceTB() { dut->final(); delete dut; }

    void clear_dut_inputs() {
        dut->clk_i                  = 0;
        dut->rst_ni                 = 0;
        dut->host_issue_valid_i     = 0;
        dut->host_issue_instr_i     = 0;
        dut->host_issue_id_i        = 0;
        dut->host_issue_rs0_i       = 0;
        dut->host_issue_rs1_i       = 0;
        dut->host_issue_rs_valid_i  = 0;
        dut->host_commit_valid_i    = 0;
        dut->host_commit_id_i       = 0;
        dut->host_commit_kill_i     = 0;
        dut->host_result_ready_i    = 1;
        dut->host_stbuf_empty_i     = 1;
        dut->tb_direct_en_i         = 0;
        dut->tb_req_valid_i         = 0;
        dut->tb_req_is_store_i      = 0;
        dut->tb_req_addr_i          = 0;
        dut->tb_req_size_i          = 3;
        dut->tb_req_be_i            = 0xFF;
        dut->tb_req_wdata_i         = 0;
        dut->tb_req_tid_i           = 0;
        dut->tb_req_cacheable_i     = 1;
        dut->tb_req_idempotent_i    = 1;
        dut->tb_rsp_ready_i         = 1;
        dut->axi_arready_i          = 0;
        dut->axi_rvalid_i           = 0;
        dut->axi_rid_i              = 0;
        dut->axi_rdata_i            = 0;
        dut->axi_rresp_i            = 0;
        dut->axi_rlast_i            = 0;
        dut->axi_awready_i          = 0;
        dut->axi_wready_i           = 0;
        dut->axi_bvalid_i           = 0;
        dut->axi_bid_i              = 0;
        dut->axi_bresp_i            = 0;
        dut->snoop_inval_valid_i    = 0;
        dut->snoop_inval_addr_i     = 0;
        dut->host_drain_wcb_i       = 0;
        dut->host_st_valid_i        = 0;
        dut->host_st_addr_i         = 0;
        dut->host_inval_req_ready_i = 0;
        dut->host_inval_rsp_valid_i = 0;
        dut->dbg_vrf_vreg_i         = 0;
        dut->dbg_vrf_word_i         = 0;
    }

    void reset() {
        rd_q.clear();
        wr_q.clear();
        b_q.clear();
        inval_q.clear();
        ar_log.clear();
        aw_log.clear();
        wstrb_log.clear();
        direct_rsps.clear();
        scalar_l1d.clear();
        axi_ar_cnt       = 0;
        ar_of_line.clear();
        axi_aw_cnt       = 0;
        axi_b_cnt        = 0;
        pend_snoop_valid = false;
        c4_hook_armed    = false;
        c4_ar_seen       = false;
        c4_fired         = false;
        slverr_en        = false;
        cyc              = 0;
        next_cmd_id      = 1;

        clear_dut_inputs();
        dut->eval();
        for (int i = 0; i < 6; ++i) {
            dut->clk_i = 1; dut->eval();
            dut->clk_i = 0; dut->eval();
        }
        dut->rst_ni = 1;
        dut->eval();
    }

    uint64_t dram_read64(uint64_t addr) const {
        uint64_t v = 0;
        for (int b = 0; b < 8; ++b) {
            uint64_t a = addr + b;
            uint8_t byte = (a >= MEM_BASE && a < MEM_BASE + dram.size()) ? dram[a - MEM_BASE] : 0;
            v |= (uint64_t(byte) << (8 * b));
        }
        return v;
    }

    void dram_write64(uint64_t addr, uint64_t val, uint8_t strb = 0xFF) {
        for (int b = 0; b < 8; ++b) {
            if ((strb >> b) & 1U) {
                uint64_t a = addr + b;
                if (a >= MEM_BASE && a < MEM_BASE + dram.size()) {
                    dram[a - MEM_BASE] = uint8_t((val >> (8 * b)) & 0xFF);
                }
            }
        }
    }

    bool addr_has_slverr(uint64_t beat_addr) const {
        return slverr_en && (beat_addr >= slverr_addr_lo) && (beat_addr < slverr_addr_hi);
    }

    void step_cycle() {
        // 1. Drive AXI slave & sideband outputs for this cycle (before posedge)
        bool ar_rdy    = !enable_bp || ((rng() % 100) >= 25);
        bool aw_rdy    = !enable_bp || ((rng() % 100) >= 25);
        bool w_rdy     = !enable_bp || ((rng() % 100) >= 20);
        bool inval_rdy = !enable_bp || ((rng() % 100) >= 35);

        dut->axi_arready_i          = ar_rdy ? 1 : 0;
        dut->axi_awready_i          = aw_rdy ? 1 : 0;
        dut->axi_wready_i           = (!wr_q.empty() && w_rdy) ? 1 : 0;
        dut->host_inval_req_ready_i = inval_rdy ? 1 : 0;

        // C4 mid-refill snoop trigger
        if (c4_hook_armed && c4_ar_seen && !c4_fired && cyc == c4_fire_cycle) {
            c4_fired = true;
            for (int w = 0; w < 8; ++w) {
                scalar_l1d.write64(c4_target_line + w * 8ULL, c4_new_words[w], dram);
            }
            if (!neg_no_snoop) {
                pend_snoop_valid = true;
                pend_snoop_addr  = c4_target_line;
            }
        }

        dut->snoop_inval_valid_i = pend_snoop_valid ? 1 : 0;
        dut->snoop_inval_addr_i  = pend_snoop_addr;

        // Drive R channel from first ready rd_q entry
        int rd_sel = -1;
        for (size_t i = 0; i < rd_q.size(); ++i) {
            if (rd_q[i].ready_cycle <= cyc) { rd_sel = int(i); break; }
        }
        if (rd_sel >= 0) {
            const auto& rtx = rd_q[rd_sel];
            dut->axi_rvalid_i  = 1;
            dut->axi_rid_i     = rtx.id;
            dut->axi_rdata_i   = rtx.snap_data[rtx.beats_sent & 7U];
            dut->axi_rresp_i   = rtx.snap_rresp[rtx.beats_sent & 7U];
            dut->axi_rlast_i   = (rtx.beats_sent == rtx.len) ? 1 : 0;
        } else {
            dut->axi_rvalid_i = 0;
            dut->axi_rid_i    = 0;
            dut->axi_rdata_i  = 0;
            dut->axi_rresp_i  = 0;
            dut->axi_rlast_i  = 0;
        }

        // Drive B channel
        int b_sel = -1;
        for (size_t i = 0; i < b_q.size(); ++i) {
            if (b_q[i].ready_cycle <= cyc) { b_sel = int(i); break; }
        }
        if (b_sel >= 0) {
            dut->axi_bvalid_i = 1;
            dut->axi_bid_i    = b_q[b_sel].id;
            dut->axi_bresp_i  = 0;
        } else {
            dut->axi_bvalid_i = 0;
            dut->axi_bid_i    = 0;
            dut->axi_bresp_i  = 0;
        }

        // Drive host_inval_rsp_valid_i
        bool inval_rsp_fire = false;
        if (!inval_q.empty() && inval_q.front().ready_cycle <= cyc) {
            inval_rsp_fire = true;
            dut->host_inval_rsp_valid_i = 1;
        } else {
            dut->host_inval_rsp_valid_i = 0;
        }

        dut->eval();

        // Sample handshakes right before posedge
        bool ar_hs = dut->axi_arvalid_o && dut->axi_arready_i;
        uint8_t  ar_id   = dut->axi_arid_o;
        uint64_t ar_addr = dut->axi_araddr_o;
        uint8_t  ar_len  = dut->axi_arlen_o;
        uint8_t  ar_size = dut->axi_arsize_o;

        bool r_hs = dut->axi_rvalid_i && dut->axi_rready_o;

        bool aw_hs = dut->axi_awvalid_o && dut->axi_awready_i;
        uint8_t  aw_id   = dut->axi_awid_o;
        uint64_t aw_addr = dut->axi_awaddr_o;
        uint8_t  aw_len  = dut->axi_awlen_o;
        uint8_t  aw_size = dut->axi_awsize_o;

        bool w_hs = dut->axi_wvalid_o && dut->axi_wready_i;
        uint64_t w_data = dut->axi_wdata_o;
        uint8_t  w_strb = dut->axi_wstrb_o;
        bool     w_last = dut->axi_wlast_o != 0;

        bool b_hs = dut->axi_bvalid_i && dut->axi_bready_o;

        bool hi_hs   = dut->host_inval_req_valid_o && dut->host_inval_req_ready_i;
        uint64_t hi_addr = dut->host_inval_req_addr_o;

        bool drsp_hs = dut->tb_direct_en_i && dut->tb_rsp_valid_o && dut->tb_rsp_ready_i;
        DirectRsp drsp{uint8_t(dut->tb_rsp_tid_o), dut->tb_rsp_rdata_o, dut->tb_rsp_error_o != 0, cyc};

        // Posedge + Negedge
        dut->clk_i = 1; dut->eval();
        dut->clk_i = 0; dut->eval();
        cyc++;

        // Clear one-cycle snoop pulse
        pend_snoop_valid = false;
        pend_snoop_addr  = 0;

        // Commit sampled AXI/inval state transitions
        if (ar_hs) {
            axi_ar_cnt++;
            ar_of_line[ar_addr & ~63ULL]++;
            ar_log.push_back({ar_addr, ar_len});
            AxiRdTx rtx{ar_id, ar_addr, ar_len, ar_size, 0, cyc + uint64_t(fixed_rd_lat), {}, {}};
            for (int b = 0; b <= int(ar_len) && b < 8; ++b) {
                uint64_t aligned = (ar_addr + uint64_t(b) * 8ULL) & ~7ULL;
                rtx.snap_data[b]  = dram_read64(aligned);
                rtx.snap_rresp[b] = addr_has_slverr(aligned) ? 2 : 0;
            }
            rd_q.push_back(rtx);
            if (c4_hook_armed && !c4_ar_seen && (ar_addr & ~63ULL) == c4_target_line) {
                c4_ar_seen    = true;
                c4_fire_cycle = cyc + 10;
            }
        }
        if (r_hs && rd_sel >= 0) {
            auto& rtx = rd_q[rd_sel];
            if (rtx.beats_sent == rtx.len) {
                rd_q.erase(rd_q.begin() + rd_sel);
            } else {
                rtx.beats_sent++;
            }
        }
        if (aw_hs) {
            axi_aw_cnt++;
            aw_log.push_back({aw_addr, aw_len});
            wr_q.push_back(AxiWrTx{aw_id, aw_addr, aw_len, aw_size, 0});
        }
        if (w_hs && !wr_q.empty()) {
            auto& wtx = wr_q.front();
            uint64_t beat_addr = (wtx.addr & ~7ULL) + uint64_t(wtx.beats_rcvd) * 8ULL;
            dram_write64(beat_addr, w_data, w_strb);
            wstrb_log.push_back(w_strb);
            wtx.beats_rcvd++;
            if (w_last) {
                b_q.push_back(AxiBTx{wtx.id, cyc + uint64_t(fixed_wr_lat)});
                wr_q.pop_front();
            }
        }
        if (b_hs && b_sel >= 0) {
            axi_b_cnt++;
            b_q.erase(b_q.begin() + b_sel);
        }
        if (hi_hs) {
            scalar_l1d.apply_host_inval(hi_addr);
            inval_q.push_back(HostInvalPending{hi_addr, cyc + uint64_t(inval_lat)});
        }
        if (inval_rsp_fire) {
            inval_q.pop_front();
        }
        if (drsp_hs) {
            direct_rsps.push_back(drsp);
        }
    }

    // Issue a single RVV 1.0 instruction through vpu_portable_top (same-cycle commit)
    bool issue_rvv_op(uint32_t instr, uint64_t rs0 = 0, uint64_t rs1 = 0, uint8_t rs_valid = 1) {
        uint8_t id = next_cmd_id++;
        if (next_cmd_id == 0) next_cmd_id = 1;
        bool accepted = false;
        for (int tries = 0; tries < 5000; ++tries) {
            dut->host_issue_valid_i    = 1;
            dut->host_issue_instr_i    = instr;
            dut->host_issue_id_i       = id;
            dut->host_issue_rs0_i      = rs0;
            dut->host_issue_rs1_i      = rs1;
            dut->host_issue_rs_valid_i = rs_valid;
            dut->host_commit_valid_i   = 1;
            dut->host_commit_id_i      = id;
            dut->host_commit_kill_i    = 0;
            dut->eval();
            bool rdy = dut->host_issue_ready_o != 0;
            bool acc = dut->host_issue_accept_o != 0;
            step_cycle();
            if (rdy) {
                accepted = acc;
                break;
            }
        }
        dut->host_issue_valid_i  = 0;
        dut->host_commit_valid_i = 0;
        dut->eval();
        return accepted;
    }

    bool wait_vpu_idle(int max_cyc = 5000) {
        int quiet = 0;
        for (int i = 0; i < max_cyc; ++i) {
            step_cycle();
            bool busy = dut->dbg_vlsu_busy_o || dut->dbg_valu_busy_o || dut->vlsu_st_pending_o ||
                        dut->host_result_valid_o;
            if (!busy) {
                if (++quiet >= 4) return true;
            } else {
                quiet = 0;
            }
        }
        return false;
    }

    bool wait_all_idle(int max_cyc = 5000) {
        int quiet = 0;
        for (int i = 0; i < max_cyc; ++i) {
            step_cycle();
            bool busy = dut->dbg_vlsu_busy_o || dut->dbg_valu_busy_o || dut->vlsu_st_pending_o ||
                        dut->vl1d_st_busy_o || dut->host_result_valid_o ||
                        !rd_q.empty() || !wr_q.empty() || !b_q.empty() || !inval_q.empty();
            if (!busy) {
                if (++quiet >= 6) return true;
            } else {
                quiet = 0;
            }
        }
        return false;
    }

    uint64_t read_vrf64(uint8_t vreg, uint8_t word) {
        dut->dbg_vrf_vreg_i = vreg;
        dut->dbg_vrf_word_i = word;
        dut->eval();
        return dut->dbg_vrf_data_o;
    }

    void pulse_scalar_write64(uint64_t addr, uint64_t val) {
        scalar_l1d.write64(addr, val, dram);
        if (!neg_no_snoop) {
            pend_snoop_valid = true;
            pend_snoop_addr  = addr;
        }
        step_cycle();
    }

    void pulse_scalar_write8(uint64_t addr, uint8_t val) {
        scalar_l1d.write8(addr, val, dram);
        if (!neg_no_snoop) {
            pend_snoop_valid = true;
            pend_snoop_addr  = addr;
        }
        step_cycle();
    }

    // Issue a direct vlsu_mem_req_t (tb_direct_en_i = 1)
    bool issue_direct_req(bool is_store, uint64_t addr, uint8_t size, uint8_t be,
                          uint64_t wdata, uint8_t tid, bool cacheable, bool idempotent) {
        dut->tb_direct_en_i      = 1;
        dut->tb_req_valid_i      = 1;
        dut->tb_req_is_store_i   = is_store ? 1 : 0;
        dut->tb_req_addr_i       = addr;
        dut->tb_req_size_i       = size;
        dut->tb_req_be_i         = be;
        dut->tb_req_wdata_i      = wdata;
        dut->tb_req_tid_i        = tid;
        dut->tb_req_cacheable_i  = cacheable ? 1 : 0;
        dut->tb_req_idempotent_i = idempotent ? 1 : 0;
        for (int tries = 0; tries < 2000; ++tries) {
            dut->eval();
            bool rdy = dut->tb_req_ready_o != 0;
            step_cycle();
            if (rdy) {
                dut->tb_req_valid_i = 0;
                dut->eval();
                return true;
            }
        }
        dut->tb_req_valid_i = 0;
        return false;
    }
};

// -----------------------------------------------------------------------------
// C1: Scalar Write -> VLSU Read (Snoop Invalidation)
// -----------------------------------------------------------------------------
static bool run_C1(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 6;
    tb.fixed_wr_lat = 4;
    tb.enable_bp    = true;

    const uint64_t L0 = MEM_BASE + 0x1000;
    std::array<uint64_t, 8> pat_old{};
    for (int w = 0; w < 8; ++w) {
        pat_old[w] = 0x1100000000000000ULL | (uint64_t(w) << 32) | (0xCAFE0000ULL + w);
        tb.dram_write64(L0 + w * 8ULL, pat_old[w]);
    }

    // Set vl=8, e64, m1, tu, mu (vtypei = 0x18)
    if (!tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0)) {
        std::printf("[C1] FAIL: vsetivli rejected\n"); return false;
    }
    // Warm L0 in vL1D
    tb.issue_rvv_op(enc_vle(1, 10, 7), L0, 0, 1);
    if (!tb.wait_all_idle()) { std::printf("[C1] FAIL: timeout warm load\n"); return false; }
    uint64_t miss_after_warm = tb.dut->vl1d_rd_miss_o;
    uint64_t hit_before      = tb.dut->vl1d_rd_hit_o;

    // Second read should HIT vL1D cleanly with zero new misses
    tb.issue_rvv_op(enc_vle(2, 10, 7), L0, 0, 1);
    if (!tb.wait_all_idle()) { std::printf("[C1] FAIL: timeout hit load\n"); return false; }
    if (tb.dut->vl1d_rd_miss_o != miss_after_warm || tb.dut->vl1d_rd_hit_o <= hit_before) {
        std::printf("[C1] FAIL: expected vL1D hit on warmed line (hit=%llu->%llu miss=%llu->%llu)\n",
                    (unsigned long long)hit_before, (unsigned long long)tb.dut->vl1d_rd_hit_o,
                    (unsigned long long)miss_after_warm, (unsigned long long)tb.dut->vl1d_rd_miss_o);
        return false;
    }
    for (int w = 0; w < 8; ++w) {
        if (tb.read_vrf64(2, w) != pat_old[w]) {
            std::printf("[C1] FAIL: warmed read mismatch word %d\n", w); return false;
        }
    }

    // Scalar writes new data into L0 + pulses snoop_inval
    auto pat_new = pat_old;
    pat_new[2] = 0xDEAD0002BEEF2222ULL;
    pat_new[5] = 0xDEAD0005BEEF5555ULL;
    uint64_t snoop_before = tb.dut->vl1d_snoop_inval_o;
    tb.pulse_scalar_write64(L0 + 2 * 8ULL, pat_new[2]);
    tb.pulse_scalar_write64(L0 + 5 * 8ULL, pat_new[5]);

    uint64_t miss_before_reread = tb.dut->vl1d_rd_miss_o;
    tb.issue_rvv_op(enc_vle(3, 10, 7), L0, 0, 1);
    if (!tb.wait_all_idle()) { std::printf("[C1] FAIL: timeout post-snoop load\n"); return false; }

    for (int w = 0; w < 8; ++w) {
        uint64_t got = tb.read_vrf64(3, w);
        if (got != pat_new[w]) {
            std::printf("[C1] FAIL [STALE_DATA]: word %d got=0x%016llx exp=0x%016llx (snoop_inval=%llu)\n",
                        w, (unsigned long long)got, (unsigned long long)pat_new[w],
                        (unsigned long long)tb.dut->vl1d_snoop_inval_o);
            return false;
        }
    }
    if (tb.dut->vl1d_snoop_inval_o <= snoop_before) {
        std::printf("[C1] FAIL: vl1d_snoop_inval_o did not increment\n"); return false;
    }
    if (tb.dut->vl1d_rd_miss_o != miss_before_reread + 1) {
        std::printf("[C1] FAIL: expected exactly 1 vL1D miss after snoop (got delta=%llu)\n",
                    (unsigned long long)(tb.dut->vl1d_rd_miss_o - miss_before_reread));
        return false;
    }

    std::printf("[C1] PASS  cycles=%llu rd_hit=%llu rd_miss=%llu snoop_inval=%llu\n",
                (unsigned long long)tb.cyc, (unsigned long long)tb.dut->vl1d_rd_hit_o,
                (unsigned long long)tb.dut->vl1d_rd_miss_o,
                (unsigned long long)tb.dut->vl1d_snoop_inval_o);
    return true;
}

// -----------------------------------------------------------------------------
// C2: VLSU Write -> Scalar Read (WCB + vl1d_st_busy + Deduplicated 16 B host_inval)
// -----------------------------------------------------------------------------
static bool run_C2(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 5;
    tb.fixed_wr_lat = 8;
    tb.inval_lat    = 4;
    tb.enable_bp    = true;

    const uint64_t L_src  = MEM_BASE + 0x2000;
    const uint64_t L_dst  = MEM_BASE + 0x2100;  // 64 B full line
    const uint64_t L_part = MEM_BASE + 0x2200;  // partial 16 B sub-line test

    std::array<uint64_t, 8> p_init{}, p_new{};
    for (int w = 0; w < 8; ++w) {
        p_init[w] = 0xAAAA000000000000ULL + w;
        p_new[w]  = 0x5555123400000000ULL + (w * 0x1111ULL);
        tb.dram_write64(L_src + w * 8ULL, p_new[w]);
        tb.dram_write64(L_dst + w * 8ULL, p_init[w]);
        tb.dram_write64(L_part + w * 8ULL, p_init[w]);
    }

    // Scalar warms ALL four 16 B sub-lines of L_dst and L_part into simulated Scalar L1D
    for (int w = 0; w < 8; ++w) {
        if (tb.scalar_l1d.read64(L_dst + w * 8ULL, tb.dram) != p_init[w]) {
            std::printf("[C2] FAIL: scalar warmup mismatch\n"); return false;
        }
        if (tb.scalar_l1d.read64(L_part + w * 8ULL, tb.dram) != p_init[w]) {
            std::printf("[C2] FAIL: scalar warmup partial mismatch\n"); return false;
        }
    }
    tb.scalar_l1d.inval_log.clear();

    // VLSU loads p_new into v4 and stores all 64 B to L_dst
    tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0);
    tb.issue_rvv_op(enc_vle(4, 10, 7), L_src, 0, 1);
    tb.issue_rvv_op(enc_vse(4, 11, 7), L_dst, 0, 1);

    // Track that vl1d_st_busy_o asserts and stays high while WCB/AXI B/host_inval are active
    bool saw_st_busy = false;
    bool busy_dropped_early = false;
    for (int i = 0; i < 4000; ++i) {
        tb.step_cycle();
        if (tb.dut->vl1d_st_busy_o) saw_st_busy = true;
        if (saw_st_busy && !tb.dut->vl1d_st_busy_o) {
            if (!tb.wr_q.empty() || !tb.b_q.empty() || !tb.inval_q.empty()) {
                busy_dropped_early = true;
            }
            if (!tb.dut->dbg_vlsu_busy_o && !tb.dut->vlsu_st_pending_o) break;
        }
    }
    if (!tb.wait_all_idle()) { std::printf("[C2] FAIL: timeout after full 64B store\n"); return false; }

    if (!saw_st_busy || busy_dropped_early) {
        std::printf("[C2] FAIL: vl1d_st_busy_o check failed (saw=%d early_drop=%d)\n",
                    saw_st_busy, busy_dropped_early);
        return false;
    }

    uint64_t hi_after_full = tb.dut->vl1d_host_inval_o;
    if (hi_after_full != 4) {
        std::printf("[C2] FAIL: expected exactly 4 deduplicated 16B host_invals for 64B store, got %llu\n",
                    (unsigned long long)hi_after_full);
        return false;
    }
    // Check all 4 16 B sub-lines were invalidated
    for (int sl = 0; sl < 4; ++sl) {
        uint64_t exp_addr = L_dst + sl * 16ULL;
        if (std::find(tb.scalar_l1d.inval_log.begin(), tb.scalar_l1d.inval_log.end(), exp_addr) ==
            tb.scalar_l1d.inval_log.end()) {
            std::printf("[C2] FAIL: missing host_inval for 16B subline 0x%llx\n",
                        (unsigned long long)exp_addr);
            return false;
        }
    }

    // Scalar reads back L_dst through ScalarL1D -> MUST see VLSU's p_new (stale if host_inval broken!)
    for (int w = 0; w < 8; ++w) {
        uint64_t got = tb.scalar_l1d.read64(L_dst + w * 8ULL, tb.dram);
        if (got != p_new[w]) {
            std::printf("[C2] FAIL [SCALAR_STALE_READ]: L_dst word %d got=0x%016llx exp=0x%016llx\n",
                        w, (unsigned long long)got, (unsigned long long)p_new[w]);
            return false;
        }
    }

    // Partial 16 B VLSU store (vl=2, e64 -> L_part + 16..31) should emit ONLY 1 deduplicated host_inval!
    tb.scalar_l1d.inval_log.clear();
    tb.issue_rvv_op(enc_vsetivli(0, 2, 0x18), 0, 0, 0);
    tb.issue_rvv_op(enc_vse(4, 11, 7), L_part + 16, 0, 1);
    if (!tb.wait_all_idle()) { std::printf("[C2] FAIL: timeout after partial 16B store\n"); return false; }

    if (tb.dut->vl1d_host_inval_o != hi_after_full + 1 || tb.scalar_l1d.inval_log.size() != 1 ||
        tb.scalar_l1d.inval_log[0] != L_part + 16) {
        std::printf("[C2] FAIL: partial 16B store expected 1 host_inval at 0x%llx, got count=%zu\n",
                    (unsigned long long)(L_part + 16), tb.scalar_l1d.inval_log.size());
        return false;
    }
    for (int w = 0; w < 8; ++w) {
        uint64_t exp = (w == 2) ? p_new[0] : (w == 3) ? p_new[1] : p_init[w];
        uint64_t got = tb.scalar_l1d.read64(L_part + w * 8ULL, tb.dram);
        if (got != exp) {
            std::printf("[C2] FAIL [SCALAR_STALE_PARTIAL]: L_part word %d got=0x%016llx exp=0x%016llx\n",
                        w, (unsigned long long)got, (unsigned long long)exp);
            return false;
        }
    }

    std::printf("[C2] PASS  cycles=%llu wcb_flush=%llu host_inval=%llu (4 full + 1 partial)\n",
                (unsigned long long)tb.cyc, (unsigned long long)tb.dut->vl1d_wcb_flush_o,
                (unsigned long long)tb.dut->vl1d_host_inval_o);
    return true;
}

// -----------------------------------------------------------------------------
// C3: WCB-to-Load RAW & Self-Invalidation (Unaligned Partial Byte Store -> Immediate Load)
// -----------------------------------------------------------------------------
static bool run_C3(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 5;
    tb.fixed_wr_lat = 6;
    tb.enable_bp    = true;

    const uint64_t L2    = MEM_BASE + 0x3000;
    const uint64_t L_pat = MEM_BASE + 0x3100;

    std::array<uint8_t, 64> orig_bytes{}, patch_bytes{}, exp_bytes{};
    for (int i = 0; i < 64; ++i) {
        orig_bytes[i]  = uint8_t(0x10 + i);
        patch_bytes[i] = uint8_t(0xE0 ^ (i * 7));
        tb.dram[L2 - MEM_BASE + i]    = orig_bytes[i];
        tb.dram[L_pat - MEM_BASE + i] = patch_bytes[i];
    }
    exp_bytes = orig_bytes;
    for (int i = 0; i < 11; ++i) exp_bytes[5 + i] = patch_bytes[i];

    // Warm L2 in vL1D & load patch bytes into v2
    tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0);
    tb.issue_rvv_op(enc_vle(1, 10, 7), L2, 0, 1);
    tb.issue_rvv_op(enc_vle(2, 10, 7), L_pat, 0, 1);
    if (!tb.wait_all_idle()) { std::printf("[C3] FAIL: timeout warmup\n"); return false; }

    uint64_t wcb_before  = tb.dut->vl1d_wcb_flush_o;
    uint64_t miss_before = tb.dut->vl1d_rd_miss_o;

    // Issue unaligned partial byte store (vse8.v, vl=11 -> L2+5..L2+15) immediately
    // followed by full 64B load (vle64.v -> L2) with ZERO idle cycles between them!
    tb.issue_rvv_op(enc_vsetivli(0, 11, 0x00), 0, 0, 0);  // e8, vl=11
    tb.issue_rvv_op(enc_vse(2, 10, 0), L2 + 5, 0, 1);
    tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0);   // e64, vl=8
    tb.issue_rvv_op(enc_vle(3, 10, 7), L2, 0, 1);
    if (!tb.wait_all_idle()) { std::printf("[C3] FAIL: timeout RAW sequence\n"); return false; }

    // Verify all 64 bytes in v3 match exact byte-merged golden
    for (int w = 0; w < 8; ++w) {
        uint64_t exp_w = 0;
        for (int b = 0; b < 8; ++b) exp_w |= (uint64_t(exp_bytes[w * 8 + b]) << (8 * b));
        uint64_t got_w = tb.read_vrf64(3, w);
        if (got_w != exp_w) {
            std::printf("[C3] FAIL [RAW_MISMATCH]: word %d got=0x%016llx exp=0x%016llx\n",
                        w, (unsigned long long)got_w, (unsigned long long)exp_w);
            return false;
        }
    }
    if (tb.dut->vl1d_wcb_flush_o <= wcb_before || tb.dut->vl1d_rd_miss_o <= miss_before) {
        std::printf("[C3] FAIL: expected WCB flush + vL1D self-inval miss (wcb=%llu->%llu miss=%llu->%llu)\n",
                    (unsigned long long)wcb_before, (unsigned long long)tb.dut->vl1d_wcb_flush_o,
                    (unsigned long long)miss_before, (unsigned long long)tb.dut->vl1d_rd_miss_o);
        return false;
    }

    std::printf("[C3] PASS  cycles=%llu wcb_flush=%llu rd_miss=%llu (exact 64B partial-store merge)\n",
                (unsigned long long)tb.cyc, (unsigned long long)tb.dut->vl1d_wcb_flush_o,
                (unsigned long long)tb.dut->vl1d_rd_miss_o);
    return true;
}

// -----------------------------------------------------------------------------
// C4: Refill-vs-Snoop Race (MSHR Poisoning during 30-Cycle AXI AR Refill)
// -----------------------------------------------------------------------------
static bool run_C4(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 30;  // Long 30-cycle refill to open race window
    tb.fixed_wr_lat = 4;
    tb.enable_bp    = false;  // Deterministic timing for cycle +10 snoop injection

    const uint64_t L3 = MEM_BASE + 0x4000;
    std::array<uint64_t, 8> pat_old{}, pat_new{};
    for (int w = 0; w < 8; ++w) {
        pat_old[w] = 0x01D0000000000000ULL | (uint64_t(w) << 16) | 0x1111ULL;
        pat_new[w] = 0xF9E5000000000000ULL | (uint64_t(w) << 16) | 0x9999ULL;
        tb.dram_write64(L3 + w * 8ULL, pat_old[w]);
    }

    // Arm cycle +10 mid-refill scalar write + snoop_inval on L3
    tb.c4_hook_armed  = true;
    tb.c4_target_line = L3;
    tb.c4_ar_seen     = false;
    tb.c4_fired       = false;
    tb.c4_new_words   = pat_new;

    tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0);
    // Pre-snoop load (allocates MSHR, triggers 30-cycle AXI AR refill)
    tb.issue_rvv_op(enc_vle(5, 10, 7), L3, 0, 1);
    if (!tb.wait_all_idle()) {
        std::printf("[C4] FAIL [DEADLOCK]: pre-snoop poisoned refill did not complete\n");
        return false;
    }

    if (!tb.c4_fired) {
        std::printf("[C4] FAIL: mid-refill snoop hook never fired\n"); return false;
    }

    uint64_t poison_cnt = tb.dut->vl1d_mshr_poison_o;
    uint64_t miss_before_post = tb.dut->vl1d_rd_miss_o;

    // Now issue a fresh VLSU load to L3: MUST MISS vL1D (poisoned refill was NOT installed!)
    // and MUST return pat_new!
    tb.fixed_rd_lat = 6;
    tb.issue_rvv_op(enc_vle(6, 10, 7), L3, 0, 1);
    if (!tb.wait_all_idle()) {
        std::printf("[C4] FAIL: timeout post-poison load\n"); return false;
    }

    for (int w = 0; w < 8; ++w) {
        uint64_t got = tb.read_vrf64(6, w);
        if (got != pat_new[w]) {
            std::printf("[C4] FAIL [POISONED_LINE_INSTALLED]: word %d got=0x%016llx exp=0x%016llx (poison_cnt=%llu miss_delta=%llu)\n",
                        w, (unsigned long long)got, (unsigned long long)pat_new[w],
                        (unsigned long long)poison_cnt,
                        (unsigned long long)(tb.dut->vl1d_rd_miss_o - miss_before_post));
            return false;
        }
    }
    if (poison_cnt == 0) {
        std::printf("[C4] FAIL: vl1d_mshr_poison_o == 0\n"); return false;
    }
    if (tb.dut->vl1d_rd_miss_o != miss_before_post + 1) {
        std::printf("[C4] FAIL: post-poison load did not miss vL1D (miss_delta=%llu)\n",
                    (unsigned long long)(tb.dut->vl1d_rd_miss_o - miss_before_post));
        return false;
    }

    std::printf("[C4] PASS  cycles=%llu mshr_poison=%llu post_miss_delta=%llu (poisoned refill NOT installed)\n",
                (unsigned long long)tb.cyc, (unsigned long long)poison_cnt,
                (unsigned long long)(tb.dut->vl1d_rd_miss_o - miss_before_post));
    return true;
}

// -----------------------------------------------------------------------------
// C5: 4-Way Set Conflict Thrash & PLRU Eviction
// -----------------------------------------------------------------------------
static bool run_C5(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 4;
    tb.fixed_wr_lat = 4;
    tb.enable_bp    = true;

    // 8 lines spaced by 4096 B (64 sets * 64 B) -> ALL 8 map to Set 0 in 4-way 16 KiB vL1D!
    std::array<uint64_t, 8> lines{};
    std::array<std::array<uint8_t, 64>, 8> gold{};
    for (int k = 0; k < 8; ++k) {
        lines[k] = MEM_BASE + 0x10000ULL + uint64_t(k) * 0x1000ULL;
        for (int b = 0; b < 64; ++b) {
            uint8_t val = uint8_t(((k + 1) * 31 + b * 13) & 0xFF);
            gold[k][b] = val;
            tb.dram[lines[k] - MEM_BASE + b] = val;
        }
    }

    // Scalar warms all 8 lines into ScalarL1D
    for (int k = 0; k < 8; ++k) {
        for (int w = 0; w < 8; ++w) tb.scalar_l1d.read64(lines[k] + w * 8ULL, tb.dram);
    }

    // Pass 1: VLSU loads all 8 set-0 lines into v1..v8 (forces 4 PLRU evictions)
    tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0);
    for (int k = 0; k < 8; ++k) {
        tb.issue_rvv_op(enc_vle(1 + k, 10, 7), lines[k], 0, 1);
    }
    if (!tb.wait_all_idle()) { std::printf("[C5] FAIL: timeout pass 1\n"); return false; }

    // Pass 2: Interleave VLSU partial stores on odd lines (k=1,3,5,7) with scalar snoops on even lines (k=0,2,4,6)
    for (int k = 0; k < 8; ++k) {
        if ((k & 1) == 0) {
            // Scalar modifies 16 bytes at offset 8 + k*4
            int off = 8 + k * 4;
            for (int i = 0; i < 16; ++i) {
                uint8_t nv = uint8_t(0xC0 + k * 5 + i);
                gold[k][off + i] = nv;
                tb.pulse_scalar_write8(lines[k] + off + i, nv);
            }
        } else {
            // VLSU increments v(1+k) bytes via vadd.vi +3 (as e32) and stores partial 20 bytes at offset 3
            tb.issue_rvv_op(enc_vsetivli(0, 16, 0x10), 0, 0, 0);  // e32, vl=16
            tb.issue_rvv_op(enc_vadd_vi(16 + k, 1 + k, 3), 0, 0, 0);
            // Update golden for the 20 stored bytes from v(16+k)[0..19] written to lines[k]+3..22
            std::array<uint8_t, 64> tmp_v{};
            for (int lane = 0; lane < 16; ++lane) {
                uint32_t old32 = uint32_t(gold[k][lane * 4 + 0]) |
                                 (uint32_t(gold[k][lane * 4 + 1]) << 8) |
                                 (uint32_t(gold[k][lane * 4 + 2]) << 16) |
                                 (uint32_t(gold[k][lane * 4 + 3]) << 24);
                uint32_t new32 = old32 + 3U;
                tmp_v[lane * 4 + 0] = uint8_t(new32 & 0xFF);
                tmp_v[lane * 4 + 1] = uint8_t((new32 >> 8) & 0xFF);
                tmp_v[lane * 4 + 2] = uint8_t((new32 >> 16) & 0xFF);
                tmp_v[lane * 4 + 3] = uint8_t((new32 >> 24) & 0xFF);
            }
            for (int i = 0; i < 20; ++i) gold[k][3 + i] = tmp_v[i];
            tb.issue_rvv_op(enc_vsetivli(0, 20, 0x00), 0, 0, 0);  // e8, vl=20
            tb.issue_rvv_op(enc_vse(16 + k, 10, 0), lines[k] + 3, 0, 1);
        }
    }
    if (!tb.wait_all_idle()) { std::printf("[C5] FAIL: timeout pass 2\n"); return false; }

    // Pass 3: Re-read all 8 set-0 lines with VLSU (forcing another wave of evictions) and check bit-exact VRF + ScalarL1D
    tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0);
    for (int k = 0; k < 8; ++k) {
        tb.issue_rvv_op(enc_vle(9 + k, 10, 7), lines[k], 0, 1);
    }
    if (!tb.wait_all_idle()) { std::printf("[C5] FAIL: timeout pass 3\n"); return false; }

    for (int k = 0; k < 8; ++k) {
        for (int w = 0; w < 8; ++w) {
            uint64_t exp_w = 0;
            for (int b = 0; b < 8; ++b) exp_w |= (uint64_t(gold[k][w * 8 + b]) << (8 * b));
            uint64_t got_vrf = tb.read_vrf64(9 + k, w);
            if (got_vrf != exp_w) {
                std::printf("[C5] FAIL [VRF_MISMATCH]: line %d word %d got=0x%016llx exp=0x%016llx\n",
                            k, w, (unsigned long long)got_vrf, (unsigned long long)exp_w);
                return false;
            }
            uint64_t got_sc = tb.scalar_l1d.read64(lines[k] + w * 8ULL, tb.dram);
            if (got_sc != exp_w) {
                std::printf("[C5] FAIL [SCALAR_MISMATCH]: line %d word %d got=0x%016llx exp=0x%016llx\n",
                            k, w, (unsigned long long)got_sc, (unsigned long long)exp_w);
                return false;
            }
        }
    }

    std::printf("[C5] PASS  cycles=%llu rd_hit=%llu rd_miss=%llu wcb_flush=%llu snoop_inval=%llu host_inval=%llu\n",
                (unsigned long long)tb.cyc, (unsigned long long)tb.dut->vl1d_rd_hit_o,
                (unsigned long long)tb.dut->vl1d_rd_miss_o, (unsigned long long)tb.dut->vl1d_wcb_flush_o,
                (unsigned long long)tb.dut->vl1d_snoop_inval_o, (unsigned long long)tb.dut->vl1d_host_inval_o);
    return true;
}

// -----------------------------------------------------------------------------
// C6: Uncacheable Bypass (ARLEN=0 / AWLEN=0 / Sync B) & Sub-Line SLVERR
// -----------------------------------------------------------------------------
static bool run_C6(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 6;
    tb.fixed_wr_lat = 10;
    tb.enable_bp    = false;

    // --- Part A: Uncacheable Load & Store Bypass ---
    const uint64_t L_uc = MEM_BASE + 0x5000;
    const uint64_t uc_addr = L_uc + 0x18;  // Word 3
    const uint64_t uc_init = 0x123456789ABCDEF0ULL;
    tb.dram_write64(uc_addr, uc_init);

    // Warm scalar L1D on uc_addr so we also verify host_inval on uncacheable store
    (void)tb.scalar_l1d.read64(uc_addr, tb.dram);
    tb.scalar_l1d.inval_log.clear();

    // 1. Uncacheable Load (cacheable=0, idempotent=0, size=3)
    tb.ar_log.clear();
    tb.direct_rsps.clear();
    if (!tb.issue_direct_req(false, uc_addr, 3, 0xFF, 0, 1, false, false)) {
        std::printf("[C6] FAIL: uncacheable load issue timeout\n"); return false;
    }
    for (int i = 0; i < 200 && tb.direct_rsps.empty(); ++i) tb.step_cycle();
    if (tb.direct_rsps.size() != 1 || tb.direct_rsps[0].rdata != uc_init || tb.direct_rsps[0].error) {
        std::printf("[C6] FAIL: uncacheable load rsp mismatch\n"); return false;
    }
    if (tb.ar_log.size() != 1 || tb.ar_log[0].first != uc_addr || tb.ar_log[0].second != 0) {
        std::printf("[C6] FAIL: uncacheable load expected ARLEN=0 at 0x%llx, got count=%zu addr=0x%llx len=%u\n",
                    (unsigned long long)uc_addr, tb.ar_log.size(),
                    tb.ar_log.empty() ? 0ULL : (unsigned long long)tb.ar_log[0].first,
                    tb.ar_log.empty() ? 255U : tb.ar_log[0].second);
        return false;
    }

    // Second uncacheable load must STILL emit ARLEN=0 (not installed in vL1D!)
    tb.direct_rsps.clear();
    tb.issue_direct_req(false, uc_addr, 3, 0xFF, 0, 2, false, false);
    for (int i = 0; i < 200 && tb.direct_rsps.empty(); ++i) tb.step_cycle();
    if (tb.ar_log.size() != 2 || tb.ar_log[1].second != 0) {
        std::printf("[C6] FAIL: second uncacheable load did not bypass vL1D\n"); return false;
    }

    // 2. Uncacheable Store (cacheable=0, idempotent=0, size=2, be=0x0F -> lower 32 bits)
    tb.aw_log.clear();
    tb.wstrb_log.clear();
    tb.direct_rsps.clear();
    uint64_t b_before   = tb.axi_b_cnt;
    uint64_t wcb_before = tb.dut->vl1d_wcb_flush_o;
    const uint64_t uc_wdata = 0x00000000DEADBEEFULL;
    if (!tb.issue_direct_req(true, uc_addr, 2, 0x0F, uc_wdata, 3, false, false)) {
        std::printf("[C6] FAIL: uncacheable store issue timeout\n"); return false;
    }
    bool saw_rsp_before_b = false;
    for (int i = 0; i < 200 && tb.direct_rsps.empty(); ++i) {
        tb.step_cycle();
        if (!tb.direct_rsps.empty() && tb.axi_b_cnt == b_before) saw_rsp_before_b = true;
    }
    if (!tb.wait_all_idle()) { std::printf("[C6] FAIL: timeout after uncacheable store\n"); return false; }

    if (saw_rsp_before_b || tb.direct_rsps.size() != 1 || tb.direct_rsps[0].tid != 3) {
        std::printf("[C6] FAIL: uncacheable store did not wait synchronously for AXI B\n"); return false;
    }
    if (tb.aw_log.size() != 1 || tb.aw_log[0].first != uc_addr || tb.aw_log[0].second != 0 ||
        tb.wstrb_log.size() != 1 || tb.wstrb_log[0] != 0x0F) {
        std::printf("[C6] FAIL: uncacheable store expected AWLEN=0 WSTRB=0x0F at 0x%llx\n",
                    (unsigned long long)uc_addr);
        return false;
    }
    if (tb.dut->vl1d_wcb_flush_o != wcb_before) {
        std::printf("[C6] FAIL: uncacheable store used WCB instead of bypassing\n"); return false;
    }
    uint64_t exp_merged = (uc_init & 0xFFFFFFFF00000000ULL) | 0xDEADBEEFULL;
    if (tb.scalar_l1d.read64(uc_addr, tb.dram) != exp_merged) {
        std::printf("[C6] FAIL: uncacheable store DRAM/scalar coherence mismatch\n"); return false;
    }

    // --- Part B: Sub-Line SLVERR on Beat 4 of a 64 B Refill ---
    const uint64_t L_err = MEM_BASE + 0x6000;
    std::array<uint64_t, 8> err_line{};
    for (int w = 0; w < 8; ++w) {
        err_line[w] = 0x7700000000000000ULL | (uint64_t(w) << 24) | (0xABCD00ULL + w);
        tb.dram_write64(L_err + w * 8ULL, err_line[w]);
    }
    tb.slverr_en      = true;
    tb.slverr_addr_lo = L_err + 4 * 8ULL;  // Beat 4 ONLY
    tb.slverr_addr_hi = L_err + 5 * 8ULL;

    tb.fixed_rd_lat = 12;
    tb.direct_rsps.clear();
    uint64_t ar_before_err = tb.ar_cnt(L_err);

    // Issue 5 cacheable loads to beats 0..4 back-to-back (beat 0 misses -> 8-beat AR; beats 1..4 merge into same MSHR)
    for (int w = 0; w < 5; ++w) {
        if (!tb.issue_direct_req(false, L_err + w * 8ULL, 3, 0xFF, 0, uint8_t(w), true, true)) {
            std::printf("[C6] FAIL: sub-line SLVERR load %d issue timeout\n", w); return false;
        }
    }
    for (int i = 0; i < 400 && tb.direct_rsps.size() < 5; ++i) tb.step_cycle();
    if (tb.direct_rsps.size() != 5) {
        std::printf("[C6] FAIL: expected 5 responses for beats 0..4, got %zu\n", tb.direct_rsps.size());
        return false;
    }
    if (tb.ar_cnt(L_err) != ar_before_err + 1) {
        std::printf("[C6] FAIL: expected single merged 64B AR burst, got delta=%llu\n",
                    (unsigned long long)(tb.ar_cnt(L_err) - ar_before_err));
        return false;
    }

    // Check beats 0..3 returned error==0 with exact data, and beat 4 returned error==1
    std::array<bool, 5> seen{};
    for (const auto& r : tb.direct_rsps) {
        if (r.tid >= 5 || seen[r.tid]) {
            std::printf("[C6] FAIL: unexpected/duplicate tid=%u\n", r.tid); return false;
        }
        seen[r.tid] = true;
        if (r.tid < 4) {
            if (r.error || r.rdata != err_line[r.tid]) {
                std::printf("[C6] FAIL [FALSE_ERROR_ON_VALID_BEAT]: beat %u err=%d rdata=0x%016llx exp=0x%016llx\n",
                            r.tid, r.error, (unsigned long long)r.rdata, (unsigned long long)err_line[r.tid]);
                return false;
            }
        } else {
            if (!r.error) {
                std::printf("[C6] FAIL [MISSED_SLVERR]: beat 4 expected error=1, got 0\n");
                return false;
            }
        }
    }

    // Follow-up cacheable load to beat 0 MUST MISS vL1D (faulting 64 B line was NOT installed!)
    tb.slverr_en = false;
    tb.direct_rsps.clear();
    uint64_t ar_before_recheck = tb.ar_cnt(L_err);
    tb.issue_direct_req(false, L_err, 3, 0xFF, 0, 7, true, true);
    for (int i = 0; i < 200 && tb.direct_rsps.empty(); ++i) tb.step_cycle();
    if (tb.ar_cnt(L_err) != ar_before_recheck + 1 || tb.direct_rsps.empty() ||
        tb.direct_rsps[0].error || tb.direct_rsps[0].rdata != err_line[0]) {
        std::printf("[C6] FAIL [FAULTING_LINE_INSTALLED]: follow-up beat 0 load did not miss vL1D (ar_delta=%llu)\n",
                    (unsigned long long)(tb.ar_cnt(L_err) - ar_before_recheck));
        return false;
    }

    dut_cleanup:
    tb.dut->tb_direct_en_i = 0;
    std::printf("[C6] PASS  cycles=%llu uc_arlen0=2 uc_awlen0=1 beat4_slverr=1 fault_line_not_installed=1\n",
                (unsigned long long)tb.cyc);
    return true;
}

// Drive one direct request and hold it for exactly one accepted cycle; returns false if not ready now
static bool try_direct(CoherenceTB& tb, bool st, uint64_t addr, uint64_t wdata, uint8_t tid) {
    tb.dut->tb_direct_en_i = 1;
    tb.dut->eval();
    if (!tb.dut->tb_req_ready_o) return false;
    return tb.issue_direct_req(st, addr, 3, 0xFF, wdata, tid, true, true);
}

// -----------------------------------------------------------------------------
// C7: Scalar snoops land on both requests held in a FULL mem_req skid
// -----------------------------------------------------------------------------
static bool run_C7(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 6;
    tb.enable_bp    = false;
    const uint64_t L[3] = {MEM_BASE + 0x8000, MEM_BASE + 0x8040, MEM_BASE + 0x8080};
    for (int l = 0; l < 3; ++l)
        for (int w = 0; w < 8; ++w) tb.dram_write64(L[l] + w * 8ULL, 0x0100 * (l + 1) + w);

    // Warm all three lines
    for (int l = 0; l < 3; ++l) tb.issue_direct_req(false, L[l], 3, 0xFF, 0, uint8_t(l), true, true);
    if (!tb.wait_all_idle() || tb.direct_rsps.size() != 3) { std::printf("[C7] FAIL: warm-up\n"); return false; }
    tb.direct_rsps.clear();
    const uint64_t miss0 = tb.dut->vl1d_rd_miss_o, snp0 = tb.dut->vl1d_snoop_inval_o;

    // Block the response channel: load 0 completes its lookup, loads 1 and 2 fill the skid
    tb.dut->tb_rsp_ready_i = 0;
    for (int l = 0; l < 3; ++l) {
        if (!try_direct(tb, false, L[l], 0, uint8_t(4 + l))) {
            std::printf("[C7] FAIL: skid refused load %d early\n", l); return false;
        }
    }
    tb.step_cycle();
    if (!tb.dut->dbg_skid_full_o) { std::printf("[C7] FAIL: skid not full\n"); return false; }

    // Snoop the spill entry first, then the head, both while the skid is full. The head snoop
    // turns a stalled hit into a miss, which may then leave the skid without a response slot.
    tb.pulse_scalar_write64(L[2], 0xD00D000000000002ULL);
    if (!tb.dut->dbg_skid_full_o || !tb.direct_rsps.empty()) {
        std::printf("[C7] FAIL: skid not full at the second snoop\n"); return false;
    }
    tb.pulse_scalar_write64(L[1], 0xD00D000000000001ULL);
    for (int i = 0; i < 5; ++i) tb.step_cycle();
    tb.dut->tb_rsp_ready_i = 1;
    for (int i = 0; i < 400 && tb.direct_rsps.size() < 3; ++i) tb.step_cycle();
    const uint64_t exp[3] = {0x0100, 0xD00D000000000001ULL, 0xD00D000000000002ULL};
    if (tb.direct_rsps.size() != 3) { std::printf("[C7] FAIL: lost response\n"); return false; }
    unsigned seen = 0;
    for (const auto& r : tb.direct_rsps) {
        const int l = int(r.tid) - 4;
        if (l < 0 || l > 2 || (seen >> l & 1U) || r.error || r.rdata != exp[l]) {
            std::printf("[C7] FAIL [STALE_DATA]: tid=%u got=0x%016llx exp=0x%016llx\n", r.tid,
                        (unsigned long long)r.rdata, (l < 0 || l > 2) ? 0ULL : (unsigned long long)exp[l]);
            return false;
        }
        seen |= 1U << l;
    }
    const uint64_t dm = tb.dut->vl1d_rd_miss_o - miss0, ds = tb.dut->vl1d_snoop_inval_o - snp0;
    if (dm != 2 || ds != 2) {
        std::printf("[C7] FAIL: miss_delta=%llu snoop_delta=%llu (expected 2/2)\n",
                    (unsigned long long)dm, (unsigned long long)ds);
        return false;
    }
    if (!tb.wait_all_idle()) { std::printf("[C7] FAIL: timeout\n"); return false; }
    tb.dut->tb_direct_en_i = 0;
    std::printf("[C7] PASS  cycles=%llu skid_full_snoops=2 miss_delta=2 (waiting loads re-fetched)\n",
                (unsigned long long)tb.cyc);
    return true;
}

// -----------------------------------------------------------------------------
// C8: WCB drain while the mem_req skid is FULL of stores
//   A: direct stores, drain forced while both skid entries wait on a full response FIFO
//   B: RVV stores through the VPU, drain driven exactly as ariane.sv does
// -----------------------------------------------------------------------------
static bool run_C8(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_wr_lat = 6;
    tb.enable_bp    = false;
    const uint64_t D = MEM_BASE + 0x9000;
    auto pat = [](int i) { return 0xC800000000000000ULL + uint64_t(i) * 0x10001ULL; };
    for (int w = 0; w < 24; ++w) tb.dram_write64(D + w * 8ULL, 0x5A5A5A5A5A5A5A5AULL);

    // 8 stores (4 words in each of 2 lines) fill the response FIFO; 2 more fill the skid
    tb.dut->tb_rsp_ready_i = 0;
    auto addr = [&](int i) { return D + uint64_t(i / 4) * 64 + uint64_t(i % 4) * 8; };
    for (int i = 0; i < 10; ++i) {
        if (!try_direct(tb, true, addr(i), pat(i), uint8_t(i))) {
            std::printf("[C8] FAIL: skid refused store %d early\n", i); return false;
        }
    }
    tb.step_cycle();
    if (!tb.dut->dbg_skid_full_o) { std::printf("[C8] FAIL: skid not full\n"); return false; }
    const uint64_t fl0 = tb.dut->vl1d_wcb_flush_o;
    tb.dut->host_drain_wcb_i = 1;
    for (int i = 0; i < 28; ++i) tb.step_cycle();  // shorter than WCB_IDLE_FLUSH_CYC
    if (!tb.dut->dbg_skid_full_o || tb.dut->vl1d_wcb_flush_o != fl0 + 2) {
        std::printf("[C8] FAIL: drain under full skid flushed %llu lines (expected 2)\n",
                    (unsigned long long)(tb.dut->vl1d_wcb_flush_o - fl0));
        return false;
    }
    for (int i = 0; i < 10; ++i) {
        const uint64_t e = i < 8 ? pat(i) : 0x5A5A5A5A5A5A5A5AULL;
        if (tb.dram_read64(addr(i)) != e) {
            std::printf("[C8] FAIL: DRAM word %d wrong while skid held\n", i); return false;
        }
    }
    tb.dut->tb_rsp_ready_i = 1;
    if (!tb.wait_all_idle()) { std::printf("[C8] FAIL: timeout after release\n"); return false; }
    tb.dut->host_drain_wcb_i = 0;
    for (int i = 0; i < 10; ++i) {
        if (tb.direct_rsps.size() != 10 || tb.direct_rsps[i].tid != i || tb.dram_read64(addr(i)) != pat(i)) {
            std::printf("[C8] FAIL: store %d lost, reordered or corrupted\n", i); return false;
        }
    }
    tb.dut->tb_direct_en_i = 0;

    // Part B: 8 distinct partial lines overrun the 4-entry WCB, so stores back up into the skid
    tb.fixed_wr_lat = 40;
    const uint64_t SRC = MEM_BASE + 0xA000, DST = MEM_BASE + 0xB000;
    for (int w = 0; w < 8; ++w) tb.dram_write64(SRC + w * 8ULL, pat(100 + w));
    for (int l = 0; l < 8; ++l)
        for (int w = 0; w < 8; ++w) {
            tb.dram_write64(DST + l * 64ULL + w * 8ULL, 0);
            tb.scalar_l1d.read64(DST + l * 64ULL + w * 8ULL, tb.dram);  // scalar L1D holds old data
        }
    tb.issue_rvv_op(enc_vsetivli(0, 8, 0x18), 0, 0, 0);
    tb.issue_rvv_op(enc_vle(4, 10, 7), SRC, 0, 1);
    tb.issue_rvv_op(enc_vsetivli(0, 4, 0x18), 0, 0, 0);
    int full_cyc = 0, drain_cyc = 0, next = 0;
    bool done = false;
    uint8_t id = 200;
    for (int i = 0; i < 4000 && !done; ++i) {
        // Keep issuing while the host load waits, so new stores race the drain
        const bool iss = next < 8;
        tb.dut->host_issue_valid_i    = iss;
        tb.dut->host_commit_valid_i   = iss;
        tb.dut->host_issue_instr_i    = enc_vse(4, 11, 7);
        tb.dut->host_issue_id_i       = id;
        tb.dut->host_commit_id_i      = id;
        tb.dut->host_issue_rs0_i      = DST + uint64_t(next) * 64;
        tb.dut->host_issue_rs_valid_i = 1;
        tb.dut->host_drain_wcb_i      = 0;
        tb.dut->eval();
        tb.dut->host_drain_wcb_i = !tb.dut->vlsu_st_pending_o;  // ariane.sv: waiting && !st_pending
        tb.dut->eval();
        const bool acc = iss && tb.dut->host_issue_ready_o;
        full_cyc += tb.dut->dbg_skid_full_o;
        drain_cyc += tb.dut->host_drain_wcb_i && tb.dut->vl1d_st_busy_o;
        tb.step_cycle();
        if (acc) { next++; id++; }
        tb.dut->eval();
        done = next == 8 && !tb.dut->dbg_vlsu_busy_o && !tb.dut->vlsu_st_pending_o && !tb.dut->vl1d_st_busy_o;
    }
    tb.dut->host_issue_valid_i = tb.dut->host_commit_valid_i = tb.dut->host_drain_wcb_i = 0;
    if (!done || full_cyc == 0 || drain_cyc == 0) {
        std::printf("[C8] FAIL: scenario not reached (done=%d skid_full_cycles=%d drain_cycles=%d)\n",
                    done, full_cyc, drain_cyc);
        return false;
    }
    // Busy just dropped: the scalar side must now see every byte
    for (int l = 0; l < 8; ++l)
        for (int w = 0; w < 8; ++w) {
            const uint64_t e = w < 4 ? pat(100 + w) : 0;
            const uint64_t g = tb.scalar_l1d.read64(DST + l * 64ULL + w * 8ULL, tb.dram);
            if (g != e) {
                std::printf("[C8] FAIL [SCALAR_STALE_READ]: line %d word %d got=0x%016llx exp=0x%016llx\n", l, w,
                            (unsigned long long)g, (unsigned long long)e);
                return false;
            }
        }
    std::printf("[C8] PASS  cycles=%llu skid_full_cycles=%d drain_cycles=%d (no store lost or hidden)\n",
                (unsigned long long)tb.cyc, full_cyc, drain_cyc);
    return true;
}

// -----------------------------------------------------------------------------
// C9: Back-to-back vL1D hits at 1/cycle, with a scalar snoop swept over every cycle of the stream
// -----------------------------------------------------------------------------
static bool run_C9(CoherenceTB& tb) {
    const int N = 16;
    int stale_window_hits = 0;
    for (int off = -1; off < N + 6; ++off) {  // -1: no snoop
        tb.reset();
        tb.fixed_rd_lat = 6;
        tb.enable_bp    = false;
        const uint64_t L = MEM_BASE + 0xC000;
        auto old_v = [](int w) { return 0xC900000000000000ULL + uint64_t(w); };
        for (int w = 0; w < 8; ++w) tb.dram_write64(L + w * 8ULL, old_v(w));
        tb.issue_direct_req(false, L, 3, 0xFF, 0, 15, true, true);
        if (!tb.wait_all_idle()) { std::printf("[C9] FAIL: warm-up\n"); return false; }
        tb.direct_rsps.clear();
        const uint64_t hit0 = tb.dut->vl1d_rd_hit_o;

        // Stream N loads of word i%8 with TID i; the snoop rewrites the whole line at cycle `off`
        const uint64_t t0 = tb.cyc;
        int  sent = 0;
        bool ok = true;
        std::vector<uint64_t> acc_cyc(N, 0);
        uint64_t snoop_cyc = ~0ULL;
        for (int c = 0; c < 200 && (sent < N || int(tb.direct_rsps.size()) < N); ++c) {
            if (c == off) {
                for (int w = 0; w < 8; ++w) tb.scalar_l1d.write64(L + w * 8ULL, ~old_v(w), tb.dram);
                if (!tb.neg_no_snoop) { tb.pend_snoop_valid = true; tb.pend_snoop_addr = L; }
                snoop_cyc = tb.cyc;
            }
            const bool v = sent < N;
            tb.dut->tb_direct_en_i     = 1;
            tb.dut->tb_req_valid_i     = v;
            tb.dut->tb_req_is_store_i  = 0;
            tb.dut->tb_req_addr_i      = L + uint64_t(sent % 8) * 8;
            tb.dut->tb_req_size_i      = 3;
            tb.dut->tb_req_be_i        = 0xFF;
            tb.dut->tb_req_tid_i       = uint8_t(sent);
            tb.dut->tb_req_cacheable_i = tb.dut->tb_req_idempotent_i = 1;
            tb.dut->eval();
            const bool rdy = v && tb.dut->tb_req_ready_o;
            if (rdy) acc_cyc[sent] = tb.cyc;
            tb.step_cycle();
            sent += rdy;
        }
        tb.dut->tb_req_valid_i = 0;
        if (int(tb.direct_rsps.size()) != N) {
            std::printf("[C9] FAIL: off=%d lost response (%zu of %d)\n", off, tb.direct_rsps.size(), N);
            return false;
        }
        // All loads read the same line, so they answer in order. Lookup happens at the skid output,
        // at least one cycle after acceptance: a load accepted in or after the snoop cycle must miss.
        bool seen_new = false;
        for (int i = 0; i < N && ok; ++i) {
            const auto& r = tb.direct_rsps[i];
            const uint64_t o = old_v(i % 8);
            const bool is_new = r.rdata == ~o;
            if (r.tid != i || r.error || (!is_new && r.rdata != o)) ok = false;
            if (!is_new && (seen_new || acc_cyc[i] >= snoop_cyc)) ok = false;
            seen_new |= is_new;
            if (!ok)
                std::printf("[C9] FAIL [STALE_DATA]: off=%d load %d tid=%u got=0x%016llx old=0x%016llx\n", off, i, r.tid,
                            (unsigned long long)r.rdata, (unsigned long long)o);
        }
        if (!ok) return false;
        if (off < 0) {
            const uint64_t span = tb.direct_rsps[N - 1].cyc - tb.direct_rsps[0].cyc;
            if (span != uint64_t(N - 1) || tb.dut->vl1d_rd_hit_o - hit0 != uint64_t(N)) {
                std::printf("[C9] FAIL: %d hits took %llu cycles (expected 1 per cycle)\n", N,
                            (unsigned long long)span + 1);
                return false;
            }
        }
        if (seen_new) stale_window_hits++;
        (void)t0;
        if (!tb.wait_all_idle()) { std::printf("[C9] FAIL: timeout\n"); return false; }
    }
    tb.dut->tb_direct_en_i = 0;
    std::printf("[C9] PASS  16 hits in 16 cycles; snoop swept over 22 cycles, %d of them hit the stream\n",
                stale_window_hits);
    return true;
}

// -----------------------------------------------------------------------------
// C10: Hit responses compete with MSHR and store responses while rsp_ready toggles at random
// -----------------------------------------------------------------------------
static bool run_C10(CoherenceTB& tb) {
    tb.reset();
    tb.fixed_rd_lat = 5;
    tb.fixed_wr_lat = 5;
    tb.enable_bp    = true;
    const uint64_t R = MEM_BASE + 0x10000, W = MEM_BASE + 0x20000;
    std::mt19937 rng(0xC10u);
    auto val = [](uint64_t a) { return a * 0x9E3779B97F4A7C15ULL ^ 0xC10ULL; };
    for (uint64_t a = R; a < R + 0x8000; a += 8) tb.dram_write64(a, val(a));
    for (uint64_t a = W; a < W + 0x1000; a += 8) tb.dram_write64(a, 0);

    struct Live { bool on; bool st; uint64_t addr; };
    std::array<Live, 16> live{};
    std::map<uint64_t, uint64_t> wr;
    int done = 0, sent = 0, stalled_hits = 0;
    const int N = 6000;
    bool pend = false; Live cur{}; uint8_t ctid = 0; uint64_t cdata = 0;
    for (int c = 0; c < 200000 && done < N; ++c) {
        if (!pend && sent < N) {
            for (int t = 0; t < 16; ++t) {
                const int k = (t + sent) % 16;
                if (!live[k].on) {
                    // 70 % hot-line loads (hits), 15 % loads over 32 KiB (misses), 15 % stores
                    const unsigned p = rng() % 100;
                    cur.on = true; cur.st = p >= 85;
                    cur.addr = cur.st ? W + (rng() % 512) * 8
                                      : (p < 70 ? R + (rng() % 32) * 8 : R + (rng() % 4096) * 8);
                    ctid = uint8_t(k); cdata = (uint64_t(rng()) << 32) | rng(); pend = true;
                    break;
                }
            }
        }
        tb.dut->tb_direct_en_i     = 1;
        tb.dut->tb_req_valid_i     = pend;
        tb.dut->tb_req_is_store_i  = cur.st;
        tb.dut->tb_req_addr_i      = cur.addr;
        tb.dut->tb_req_size_i      = 3;
        tb.dut->tb_req_be_i        = 0xFF;
        tb.dut->tb_req_wdata_i     = cdata;
        tb.dut->tb_req_tid_i       = ctid;
        tb.dut->tb_req_cacheable_i = tb.dut->tb_req_idempotent_i = 1;
        tb.dut->tb_rsp_ready_i     = (rng() % 100) < ((c / 500) % 2 ? 40u : 90u);
        tb.dut->eval();
        stalled_hits += tb.dut->tb_rsp_valid_o && !tb.dut->tb_rsp_ready_i;
        const bool rdy = pend && tb.dut->tb_req_ready_o;
        const size_t n0 = tb.direct_rsps.size();
        if (rdy) { live[ctid] = cur; if (cur.st) wr[cur.addr] = cdata; pend = false; sent++; }
        tb.step_cycle();
        if (tb.direct_rsps.size() > n0) {
            const auto r = tb.direct_rsps.back();
            if (!live[r.tid].on || r.error || (!live[r.tid].st && r.rdata != val(live[r.tid].addr))) {
                std::printf("[C10] FAIL: tid=%u on=%d got=0x%016llx (dropped, duplicated or wrong response)\n", r.tid,
                            live[r.tid].on, (unsigned long long)r.rdata);
                return false;
            }
            live[r.tid].on = false; done++;
        }
    }
    tb.dut->tb_req_valid_i = 0;
    tb.dut->tb_rsp_ready_i = 1;
    if (done != N || !tb.wait_all_idle(20000)) { std::printf("[C10] FAIL: %d of %d responses\n", done, N); return false; }
    for (const auto& kv : wr)
        if (tb.dram_read64(kv.first) != kv.second) { std::printf("[C10] FAIL: store lost\n"); return false; }
    tb.dut->tb_direct_en_i = 0;
    std::printf("[C10] PASS  responses=%d hits=%llu misses=%llu stalled_rsp_cycles=%d\n", done,
                (unsigned long long)tb.dut->vl1d_rd_hit_o, (unsigned long long)tb.dut->vl1d_rd_miss_o, stalled_hits);
    return true;
}

// -----------------------------------------------------------------------------
// C11: WCB flush timing. A partial line waits WCB_IDLE_FLUSH_CYC (96) while an entry is free, but only
//      WCB_FULL_FLUSH_CYC (8) once all four entries are taken. No data may be lost either way.
// -----------------------------------------------------------------------------
static bool run_C11(CoherenceTB& tb) {
    int first_aw[5] = {};
    for (int lines = 1; lines <= 4; ++lines) {
        tb.reset();
        tb.fixed_wr_lat = 20;
        tb.enable_bp    = false;
        const uint64_t L = MEM_BASE + 0x30000;
        auto val = [&](int i) { return 0xC110000000000000ULL + uint64_t(lines * 16 + i); };
        for (int i = 0; i < 4; ++i) tb.dram_write64(L + i * 64ULL, 0);
        const uint64_t aw0 = tb.axi_aw_cnt;
        for (int i = 0; i < lines; ++i)
            if (!tb.issue_direct_req(true, L + i * 64ULL, 3, 0xFF, val(i), uint8_t(14 + (i & 1)), true, true)) return false;
        int n = 0;
        while (tb.axi_aw_cnt == aw0 && n < 300) { tb.step_cycle(); n++; }
        first_aw[lines] = n;
        if (!tb.wait_all_idle()) { std::printf("[C11] FAIL: timeout with %d lines\n", lines); return false; }
        for (int i = 0; i < lines; ++i)
            if (tb.dram_read64(L + i * 64ULL) != val(i)) { std::printf("[C11] FAIL: store lost\n"); return false; }
        const bool ok = lines < 4 ? (n >= 80 && n <= 110) : (n >= 1 && n <= 20);
        if (!ok) {
            std::printf("[C11] FAIL: %d open lines, first flush after %d cycles\n", lines, n);
            return false;
        }
    }
    tb.dut->tb_direct_en_i = 0;
    std::printf("[C11] PASS  first flush after %d/%d/%d cycles with 1/2/3 lines open, %d with all 4\n", first_aw[1],
                first_aw[2], first_aw[3], first_aw[4]);
    return true;
}

// -----------------------------------------------------------------------------
// C12: A retired scalar store or AMO to a line in the WCB is held until the B response of that line.
//      Waiting flushes this line at once and no other one; a store to a free line is never held.
// -----------------------------------------------------------------------------
static bool run_C12(CoherenceTB& tb) {
    const uint64_t L = MEM_BASE + 0x34000;
    int held[3] = {};
    for (int lat : {4, 60}) {
        // when = 0: the line is open, 1: its AW/W beats are on the way, 2: only B is missing
        for (int when = 0; when < 3; ++when) {
            tb.reset();
            tb.fixed_wr_lat = lat;
            tb.enable_bp    = false;
            for (int i = 0; i < 2; ++i) {
                tb.dram_write64(L + i * 64ULL + 8, 0);
                if (!tb.issue_direct_req(true, L + i * 64ULL + 8, 3, 0xFF, 0xC12ULL + i, uint8_t(14 + i), true, true)) return false;
            }
            tb.dut->host_st_valid_i = 1;
            tb.dut->host_st_addr_i  = L + 2 * 64ULL;
            for (int i = 0; i < 20; ++i) {
                tb.dut->eval();
                if (tb.dut->host_st_conflict_o) { std::printf("[C12] FAIL: store to a free line held\n"); return false; }
                tb.step_cycle();
            }
            if (tb.axi_aw_cnt != 0) { std::printf("[C12] FAIL: free line flushed the WCB\n"); return false; }
            // Another byte of line 0. Withdrawn in between for when > 0: the interlock must not depend on
            // having seen the store from the start.
            tb.dut->host_st_addr_i = L + 63;
            for (int n = 0; when > 0 && tb.axi_aw_cnt == 0 && n < 50; ++n) tb.step_cycle();
            if (when == 2) for (int i = 0; i < 3; ++i) { tb.dut->host_st_valid_i = 0; tb.step_cycle(); }
            tb.dut->host_st_valid_i = 1;
            int n = 0;
            for (;; ++n) {
                tb.dut->eval();
                if (!tb.dut->host_st_conflict_o) break;
                if (tb.axi_b_cnt != 0 && n > 400) { std::printf("[C12] FAIL: never released\n"); return false; }
                if (n > 500) { std::printf("[C12] FAIL: timeout\n"); return false; }
                tb.step_cycle();
            }
            if (tb.axi_b_cnt != 1 || tb.axi_aw_cnt != 1) {
                std::printf("[C12] FAIL: released after %d cycles with %llu AW and %llu B (lat=%d when=%d)\n", n,
                            (unsigned long long)tb.axi_aw_cnt, (unsigned long long)tb.axi_b_cnt, lat, when);
                return false;
            }
            held[when] = n;
            tb.dut->host_st_valid_i = 0;
            if (!tb.wait_all_idle()) { std::printf("[C12] FAIL: timeout at the end\n"); return false; }
            for (int i = 0; i < 2; ++i)
                if (tb.dram_read64(L + i * 64ULL + 8) != 0xC12ULL + i) {
                    std::printf("[C12] FAIL: store %d lost (lat=%d when=%d, got 0x%llx)\n", i, lat, when,
                                (unsigned long long)tb.dram_read64(L + i * 64ULL + 8));
                    return false;
                }
        }
    }
    tb.dut->tb_direct_en_i = 0;
    std::printf("[C12] PASS  held for %d/%d/%d cycles (line open / draining / waiting for B), other line untouched\n",
                held[0], held[1], held[2]);
    return true;
}

// -----------------------------------------------------------------------------
// C13: Four pages are read side by side, line by line. Every line is read from memory exactly once. With PREFETCH
//      only the first load of each page misses: the prefetcher keeps all four streams going, each to the end of
//      its page and no further. Without it every line misses.
// -----------------------------------------------------------------------------
static bool run_C13(CoherenceTB& tb) {
    const uint64_t P = MEM_BASE + 0x8000;  // the four pages fill the cache once, so nothing is replaced
    const int PAGES = 4, LINES = 64;
    tb.reset();
    tb.enable_bp = false;
    for (int i = 0; i < PAGES * LINES; ++i) tb.dram_write64(P + i * 64ULL + 8, 0xC130000000000000ULL + i);
    const uint64_t miss0 = tb.dut->vl1d_rd_miss_o;
    for (int l = 0; l < LINES; ++l) {
        for (int p = 0; p < PAGES; ++p) {
            const int i = p * LINES + l;
            tb.direct_rsps.clear();
            if (!tb.issue_direct_req(false, P + i * 64ULL + 8, 3, 0xFF, 0, uint8_t(i & 15), true, true) || !tb.wait_all_idle()) {
                std::printf("[C13] FAIL: timeout in page %d, line %d\n", p, l);
                return false;
            }
            if (tb.direct_rsps.size() != 1 || tb.direct_rsps[0].rdata != 0xC130000000000000ULL + i) {
                std::printf("[C13] FAIL: wrong data in page %d, line %d\n", p, l);
                return false;
            }
        }
    }
    const uint64_t miss = tb.dut->vl1d_rd_miss_o - miss0, want = PREFETCH ? PAGES : PAGES * LINES;
    if (miss != want || tb.axi_ar_cnt != uint64_t(PAGES * LINES)) {
        std::printf("[C13] FAIL: %llu load misses instead of %llu, %llu memory reads instead of %d\n", (unsigned long long)miss,
                    (unsigned long long)want, (unsigned long long)tb.axi_ar_cnt, PAGES * LINES);
        return false;
    }
    tb.dut->tb_direct_en_i = 0;
    std::printf("[C13] PASS  %llu misses for %d lines in %d pages\n", (unsigned long long)miss, PAGES * LINES, PAGES);
    return true;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    bool neg_no_snoop      = false;
    bool neg_no_host_inval = false;
    std::string only_case;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--neg-no-snoop") neg_no_snoop = true;
        else if (a == "--neg-no-host-inval") neg_no_host_inval = true;
        else if (a == "--only" && i + 1 < argc) only_case = argv[++i];
    }

    CoherenceTB tb;
    tb.neg_no_snoop               = neg_no_snoop;
    tb.scalar_l1d.drop_host_inval = neg_no_host_inval;

    struct Case { const char* name; bool (*fn)(CoherenceTB&); };
    std::vector<Case> cases = {
        {"C1", run_C1},
        {"C2", run_C2},
        {"C3", run_C3},
        {"C4", run_C4},
        {"C5", run_C5},
        {"C6", run_C6},
        {"C7", run_C7},
        {"C8", run_C8},
        {"C9", run_C9},
        {"C10", run_C10},
        {"C11", run_C11},
        {"C12", run_C12},
        {"C13", run_C13},
    };

    int passed = 0, total = 0;
    for (const auto& c : cases) {
        if (!only_case.empty() && only_case != c.name) continue;
        total++;
        if (c.fn(tb)) passed++;
    }

    std::printf("================ VL1D COHERENCE SUMMARY ================\n");
    std::printf("Result: %d / %d PASS (neg_no_snoop=%d neg_no_host_inval=%d)\n",
                passed, total, neg_no_snoop, neg_no_host_inval);
    std::printf("========================================================\n");
    return (passed == total) ? 0 : 1;
}
