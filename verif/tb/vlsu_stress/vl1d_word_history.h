// Copyright 2026
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
//
// Memory that remembers, shared by the random benches of the vL1D (tb_vl1d_wcb_core.cpp, tb_vlsu_vl1d_fuzz.cpp).
//
// Every write to memory (own or external) gets a sequence number and every word keeps its history. A load must
// return a value the word really had, and not one that is older than
//   (a) the last own store to the word that was accepted before the load, or
//   (b) the last external write whose snoop came before the load was accepted.
// Newer values are fine, even that of a store accepted after the load: vlsu_core keeps those two in order.
// Each line written to memory must be exactly the merge of the oldest accepted stores to it.

#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <utility>
#include <vector>

struct WordHistory {
    struct Word {
        std::vector<std::pair<uint64_t, uint64_t>> hist;  // (sequence number, value from then on)
        std::vector<uint64_t> own;                        // sequence number of each applied own store
        unsigned accepted = 0;                            // own stores accepted so far
        uint64_t snooped = 0;                             // newest external write whose snoop was answered
        uint8_t  gen[8] = {};                             // data already used, per byte
    };
    struct Store { uint64_t word; uint8_t be; uint64_t data; int tid; bool answered; uint64_t t; bool uc = false; };

    uint64_t seq = 0;
    std::unordered_map<uint64_t, Word> mem;
    std::unordered_map<uint64_t, std::deque<Store>> pend;  // line -> accepted stores not yet taken by a write

    static bool bad(uint64_t w) { return ((w >> 6) & 7) == 3 && ((w >> 3) & 7) == 5; }  // answers with a bus error
    static uint64_t mask(uint8_t be) { uint64_t m = 0; for (int i = 0; i < 8; i++) if (be >> i & 1) m |= 0xFFULL << (8 * i); return m; }
    static uint64_t pattern(uint64_t w, const uint8_t* gen) {
        const uint64_t h = w * 0x9E3779B97F4A7C15ULL; uint64_t d = 0;
        for (int i = 0; i < 8; i++) d |= uint64_t(uint8_t((h >> (8 * i)) + gen[i] * 0x9D)) << (8 * i);
        return d;
    }

    Word& word(uint64_t w) {
        Word& x = mem[w];
        if (x.hist.empty()) x.hist.push_back({0, pattern(w, x.gen)});
        return x;
    }
    uint64_t value(uint64_t w) { return word(w).hist.back().second; }

    // Data for the next write to this word: no byte repeats within 256 writes, so old data never looks current and
    // two different merges never look the same. Bytes that are not enabled carry `junk`.
    uint64_t fresh(uint64_t w, uint8_t be, uint64_t junk) {
        Word& x = word(w);
        for (int i = 0; i < 8; i++) x.gen[i] += be >> i & 1;
        return (pattern(w, x.gen) & mask(be)) | (junk & ~mask(be));
    }
    void put(uint64_t w, uint8_t be, uint64_t d) {
        Word& x = word(w); const uint64_t m = mask(be);
        x.hist.push_back({++seq, (x.hist.back().second & ~m) | (d & m)});
    }

    void accept(const Store& s) { word(s.word).accepted++; pend[s.word & ~63ULL].push_back(s); }

    // `own` and `snooped` are Word::accepted and Word::snooped at the time the load was accepted; only the bytes in
    // `lanes` count. Returns what is wrong, or nullptr.
    const char* check_load(uint64_t w, unsigned own, uint64_t snooped, uint64_t got, uint64_t lanes = ~0ULL) {
        Word& x = word(w);
        if (x.own.size() < own) return "answered before an older own store is in memory";
        const uint64_t lb = std::max(snooped, own ? x.own[own - 1] : 0);
        for (size_t i = x.hist.size(); i-- > 0;) {
            if (((x.hist[i].second ^ got) & lanes) == 0) return nullptr;
            if (x.hist[i].first <= lb) break;
        }
        return "returned stale or wrong data";
    }

    // Find the oldest stores to `line` whose merge is this write (for an uncached write: the oldest one alone) and
    // move them to `out`. False if there are none.
    bool take(uint64_t line, const uint64_t* data, const uint8_t* strb, bool uc, std::vector<Store>& out) {
        auto& q = pend[line];
        uint64_t d[8] = {}; uint8_t b[8] = {};
        for (size_t k = 0; k < q.size() && q[k].uc == uc; k++) {
            const unsigned i = (q[k].word >> 3) & 7; const uint64_t m = mask(q[k].be);
            d[i] = (d[i] & ~m) | (q[k].data & m); b[i] |= q[k].be;
            bool eq = true;
            for (int j = 0; j < 8; j++) eq &= b[j] == strb[j] && ((d[j] ^ data[j]) & mask(b[j])) == 0;
            if (eq) {
                out.assign(q.begin(), q.begin() + k + 1); q.erase(q.begin(), q.begin() + k + 1);
                return true;
            }
            if (uc) break;
        }
        return false;
    }
    // The write is visible in memory from now on
    void apply(uint64_t line, const uint64_t* data, const uint8_t* strb, const std::vector<Store>& stores) {
        for (unsigned j = 0; j < 8; j++) if (strb[j]) {
            put(line + 8 * j, strb[j], data[j]);
            for (auto& s : stores) if (((s.word >> 3) & 7) == j) word(s.word).own.push_back(seq);
        }
    }
    // Line of the first accepted store that no write has taken, 0 if there is none
    uint64_t left_over() { for (auto& l : pend) if (!l.second.empty()) return l.first; return 0; }
};
