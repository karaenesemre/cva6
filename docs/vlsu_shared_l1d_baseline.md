# Shared-L1D (`MEM_BACKEND=0`, HPDCache) Performance & Cache-Thrashing Baseline

**Branch:** `exp/vlsu-portable-vl1d`  
**Target Config:** `profile_perf64_cvxif_axi` (`MEM_HPDCACHE_AXI`, `CACHE_WB`, `XLEN=64`, `VLEN=512`, `PLEN=56`)  
**Configurations Swept:**
- `v0_a0`: `ENABLE_VLSU_COALESCE=0`, `ENABLE_COALESCE=0` (uncoalesced baseline)
- `v1_a0`: `ENABLE_VLSU_COALESCE=1` (`VLSU_COALESCE_WAIT=4`), `ENABLE_COALESCE=0` (VLSU 8 B coalescer only)
- `v1_a1`: `ENABLE_VLSU_COALESCE=1`, `ENABLE_COALESCE=1` (`WATCHDOG_CYCLES=3`, `AW_WATCHDOG_CYCLES=18`) (Full 3-Tier: VLSU + HPDCache + AXI4 Burst Merger)

All 36 sweep points (`bench_rvv_iaxpy`, `bench_rvv_spmv`, `bench_rvv_thrash_mix` Mode A & Mode B) were compiled bare-metal (zero libc/newlib dependencies) and verified **36 / 36 PASS (`tohost = 0`)** against bit-exact scalar references.

---

## 1. Phase 1 Audit: `+dram_latency` Memory Model & HPDCache Geometry

### 1.1 `+dram_latency=<N>` AXI4 Latency Shim Audit

Source: [`corev_apu/tb/ariane_testharness.sv:711-895`](../corev_apu/tb/ariane_testharness.sv#L711-L895) (inserted between `i_axi_burst_merger` and DRAM `slave[0]`).

| Property | Verified RTL Behavior | Exact Citation |
| :--- | :--- | :--- |
| **`+dram_latency=0`** | Pure 0-cycle combinational pass-through (`axi_dram_req = axi_merged_req; axi_merged_resp = axi_dram_resp;`) | `ariane_testharness.sv:778-781` |
| **Read path (`AR -> R`)** | **Per-burst (NOT per-beat):** Beat 0 of each read burst is delayed by `N` cycles (`dram_lat_r_delay_q >= dram_latency - 1`), then `dram_lat_r_active_q` latches `1` and all subsequent beats stream back-to-back at **1 beat/cycle** through `RLAST` | `ariane_testharness.sv:772-773`, `857-869` |
| **Write path (`AW/W -> B`)** | **Per-write-burst:** Each write burst's `B` response is queued in `dram_lat_b_fifo_q` (depth 32) and delayed by `N` cycles (`dram_lat_b_delay_q >= dram_latency - 1`) | `ariane_testharness.sv:774-775`, `888-893` |
| **FIFO Credit Buffering** | `DRAM_LAT_R_DEPTH = 256` beats, `DRAM_LAT_B_DEPTH = 32` responses; credit-gated `AR`/`AW` acceptance prevents overflow | `ariane_testharness.sv:731-734`, `765-767`, `786-796` |
| **Modeling Caveat (Important)** | Because the shim uses a **single head-of-FIFO delay counter** (`dram_lat_r_delay_q` / `dram_lat_b_delay_q` reset to `0` after each `RLAST` / `B` pop), back-to-back independent bursts do **not** overlap their `N`-cycle DRAM latencies (no multi-bank DRAM pipelining). Latency therefore scales realistically per-burst (never inflated by `8×N` per beat), while acting conservatively for multi-bank MLP—amplifying the value of burst reduction (`AR`/`AW` count reduction). | `ariane_testharness.sv:857-869`, `888-893` |

### 1.2 Shared HPDCache L1D Geometry (`profile_perf64_cvxif_axi`)

Sources: [`config/target/profile_perf64_cvxif_axi/rtl_cfg_pkg.sv:107-135`](../config/target/profile_perf64_cvxif_axi/rtl_cfg_pkg.sv#L107-L135), [`core/cache_subsystem/cva6_hpdcache_subsystem.sv:326-388`](../core/cache_subsystem/cva6_hpdcache_subsystem.sv#L326-L388).

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Total Data Capacity** | **32 KiB** (`DcacheByteSize = 32768`) | Shared by Scalar Load/Store, PTW, HWPF, and VLSU |
| **Organization** | **8-way, 256 sets, 16 B lines** (`DcacheLineWidth = 128b`, `clWords = 2`) | Random victim selection (`HPDCACHE_VICTIM_RANDOM`) |
| **Write Policy** | **Write-Back, Write-Allocate** (`CACHE_WB`, `wbEn = 1`, `wtEn = 0`) | `DcacheFlushOnFenceI = 1`, `DcacheFlushOnFence = 0` |
| **MSHR Geometry** | **16 MSHRs** (`mshrSets = 8`, `mshrWays = 2`, from `NrLoadBufEntries = 16`) | `refillFifoDepth = 4` beats, `refillCoreRspFeedthrough = 1` |
| **Write/Coalesce/Flush Buffers** | **7 entries** (`WtDcacheWbufDepth = 7`: `cbuf`, `wbufDir/Data`, `flush`) | `rtabEntries = 4`, `MaxOutstandingStores = 7` |
| **Requester Ports** | **5 × 64-bit (`reqWords = 1`)** (`PTW`, `LOAD`, `STORE_AMO`, `HWPF`, `VLSU`) | `DcacheIdWidth = 4` (16 TIDs/requester); `VLSU_INDEX = 4` |
| **Memory AXI4 Interface** | **64-bit data (`memDataWidth = 64`), 64-bit addr, 5-bit ID** | 2 AXI beats per 16 B line fill; merged downstream by `i_axi_burst_merger` |

### 1.3 Read-Only Observability Verification

[`corev_apu/tb/ariane_testharness.sv:903-969`](../corev_apu/tb/ariane_testharness.sv#L903-L969) already monitors HPDCache Stage-1/Stage-2 events by requester source ID (`VLSU_SID = 4`) and prints `[l1d_perf]` alongside `[vpu_perf]`, `[vlsu_top]`, `[axi_burst_merger]`, and `[perf_cpi]`:
- **Scalar L1D Read Hits** = `l1d_rd_hits - vlsu_rd_hits`
- **Scalar L1D Read Misses** = `l1d_rd_misses - vlsu_rd_misses`
- **VLSU L1D Read Hits / Misses** = `vlsu_rd_hits` / `vlsu_rd_misses`
- **VLSU Stores** = `vlsu_store_req_cnt` (`vlsu_wr_hits + vlsu_wr_misses`)

No functional RTL or testbench harness edits were required.

---

## 2. Benchmark 1: `bench_rvv_iaxpy` (Pure Streaming Anchor)

Source: [`verif/tests/custom/cvxif/bench_rvv_iaxpy.S`](../verif/tests/custom/cvxif/bench_rvv_iaxpy.S)  
Kernel: Double-buffered LMUL=2 (`vl=32`, 128 B/tile) `y[i] = 7*x[i] + y[i]` over `N = 1024` int32 elements (`4 KiB x[] + 4 KiB y[]`, cold in DRAM), followed by `fence.i` writeback flush and full 1024-element scalar self-check (`instret = 6,516`).

| Config | `+dram_lat` | Cycles (`perf_cpi`) | Speedup vs `v0_a0` | `vlsu_elem` | `vlsu_l1d` | `vlsu_st` | VLSU RD Hit/Miss | Scalar RD Hit/Miss | AXI `mst_ar` (`slv`) | AXI `mst_aw` (`slv`) | `vlsu_busy` | `issue_stall` |
| :--- | :---: | ---: | :---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: | ---: | ---: |
| `v0_a0` | 0 | 15,939 | 1.000× | 2,048 | 2,048 | 1,024 | 1,536 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 7,093 | 598 |
| `v0_a0` | 20 | 23,223 | 1.000× | 2,048 | 2,048 | 1,024 | 1,536 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 12,723 | 1,237 |
| `v0_a0` | 40 | 38,382 | 1.000× | 2,048 | 2,048 | 1,024 | 1,536 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 22,123 | 2,265 |
| `v0_a0` | 80 | 70,254 | 1.000× | 2,048 | 2,048 | 1,024 | 1,536 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 42,475 | 4,387 |
| `v1_a0` | 0 | 14,611 | 1.091× | 2,048 | 1,045 | 1,024 | 533 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 5,778 | 491 |
| `v1_a0` | 20 | 21,797 | 1.065× | 2,048 | 1,024 | 1,024 | 512 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 11,298 | 1,133 |
| `v1_a0` | 40 | 37,908 | 1.013× | 2,048 | 1,024 | 1,024 | 512 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 21,649 | 2,159 |
| `v1_a0` | 80 | 70,268 | 1.000× | 2,048 | 1,024 | 1,024 | 512 / 512 | 1,024 / 1 | 553 (553) | 256 (256) | 42,489 | 4,239 |
| `v1_a1` | 0 | 14,907 | 1.069× | 2,048 | 1,046 | 1,024 | 534 / 512 | 1,024 / 1 | 490 (553) | 128 (256) | 6,056 | 528 |
| `v1_a1` | 20 | 20,358 | 1.141× | 2,048 | 1,024 | 1,024 | 512 / 512 | 1,024 / 1 | 504 (553) | 128 (256) | 10,876 | 1,097 |
| `v1_a1` | 40 | 31,598 | 1.215× | 2,048 | 1,024 | 1,024 | 512 / 512 | 1,024 / 1 | 503 (553) | 145 (256) | 19,755 | 2,040 |
| `v1_a1` | 80 | 57,521 | **1.221×** | 2,048 | 1,024 | 1,024 | 512 / 512 | 1,024 / 1 | 502 (553) | 146 (256) | 38,518 | 4,000 |

**Takeaway:** VLSU coalescing (`v1_a0`) halves L1D port pressure (`2,048 → 1,024`) and wins at low DRAM latency (`1.091×` at `lat=0`), but cannot reduce DRAM bursts alone (`mst_ar=553`, `mst_aw=256`). Adding AXI4 burst merging (`v1_a1`) cuts `mst_aw` by `43%–50%` and `mst_ar` by `9%–11%`, scaling speedup to **1.221× at `lat=80`**.

---

## 3. Benchmark 2: `bench_rvv_spmv` (CSR SpMV Request-Reduction Funnel)

Source: [`verif/tests/custom/cvxif/bench_rvv_spmv.S`](../verif/tests/custom/cvxif/bench_rvv_spmv.S)  
Kernel: Bare-metal CSR SpMV (`128 × 256`, `NNZ = 2,048`, variable row lengths `12/16/20`, 50% power-law hot hub columns in `x[0..31]` + 50% paired banded columns across `x[32..255]`). Uses `vsetvli` (`tu, ma`), `vle32.v`, `vsll.vi`, `vluxei32.v`, `vmv.v.i`, `vmacc.vv`, `vse32.v`, and bit-exact 128-row verification (`instret = 15,196`).

| Config | `+dram_lat` | Cycles (`perf_cpi`) | Speedup vs `v0_a0` | Funnel: `elem` → `l1d` → `vl_miss` → `mst_ar` | VLSU L1D Hit% | Scalar RD Hit/Miss | `vlsu_busy` | `issue_stall` |
| :--- | :---: | ---: | :---: | :--- | :---: | :---: | ---: | ---: |
| `v0_a0` | 0 | 31,126 | 1.000× | `6,144 (100%)` → `6,144 (100.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 82.3% | 2,621 / 68 | 16,297 | 12,849 |
| `v0_a0` | 20 | 48,264 | 1.000× | `6,144 (100%)` → `6,144 (100.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 82.3% | 2,621 / 68 | 30,789 | 27,226 |
| `v0_a0` | 40 | 72,418 | 1.000× | `6,144 (100%)` → `6,144 (100.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 82.3% | 2,621 / 68 | 52,243 | 48,580 |
| `v0_a0` | 80 | 121,538 | 1.000× | `6,144 (100%)` → `6,144 (100.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 82.3% | 2,621 / 68 | 95,963 | 92,100 |
| `v1_a0` | 0 | 29,669 | 1.049× | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 64.6% | 2,621 / 68 | 14,935 | 11,392 |
| `v1_a0` | 20 | 48,499 | 0.995× | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 64.6% | 2,621 / 68 | 31,024 | 27,461 |
| `v1_a0` | 40 | 72,937 | 0.993× | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 64.6% | 2,621 / 68 | 52,762 | 49,099 |
| `v1_a0` | 80 | 122,057 | 0.996× | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,228 (20.0%)` | 64.6% | 2,621 / 68 | 96,482 | 92,619 |
| `v1_a1` | 0 | 31,214 | 0.997× | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,195 (19.4%)` | 64.6% | 2,621 / 68 | 15,966 | 12,537 |
| `v1_a1` | 20 | 47,852 | 1.009× | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,100 (17.9%)` | 64.6% | 2,621 / 68 | 29,889 | 26,418 |
| `v1_a1` | 40 | 69,746 | 1.038× | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,100 (17.9%)` | 64.6% | 2,621 / 68 | 49,083 | 45,512 |
| `v1_a1` | 80 | 113,746 | **1.069×** | `6,144 (100%)` → `3,072 (50.0%)` → `1,086 (17.7%)` → `1,100 (17.9%)` | 64.6% | 2,621 / 68 | 87,683 | 83,912 |

**Request-Reduction Funnel (`v1_a1`, `lat=40/80`):**
- `100.0%` (`6,144`) VLSU element requests (`2,048 col_idx + 2,048 vals + 2,048 x[col_idx]` gathers)
- `→ 50.0%` (`3,072`) post-coalescer L1D requests (`-50.0%` intra-row 8 B coalescing)
- `→ 17.7%` (`1,086`) VLSU L1D read misses (`1,024` cold 16 B lines for `col_idx`+`vals` + `62` cold lines for `x[]`; **93.9%** L1D hit rate on post-coalesced `x[]` gathers!)
- `→ 17.9%` (`1,100`) system AXI `mst_ar` bursts (`-10.4%` vs `1,228` unmerged)

Notice why `v1_a0` trails `v0_a0` by `0.4%–0.7%` at `lat=20..80`: `VLSU_COALESCE_WAIT=4` delays cold miss issue by 4 cycles without reducing HPDCache's 16 B line-fill count. Because HPDCache uses **16 B lines**, the 16 KiB cold `col_idx` + `vals` arrays generate `1,024` separate L1D misses (`94%` of all VLSU misses!). Moving to a **64 B-line private vL1D** immediately reduces those `1,024` misses by **4× (`→ 256` bursts)** while retaining 100% of `x[]` reuse.

---

## 4. Benchmark 3: `bench_rvv_thrash_mix` (Shared HPDCache Thrashing — Mode A vs. Mode B)

Source: [`verif/tests/custom/cvxif/bench_rvv_thrash_mix.S`](../verif/tests/custom/cvxif/bench_rvv_thrash_mix.S)  
- **Mode A (`-DTHRASH_MODE=0`):** 4 passes (1 warmup + 3 measured) over an **8 KiB hot scalar table** (`512 × 16 B` lines, pseudo-random coprime stride `+137 mod 512`, `2,048` scalar loads; fits in 2 of HPDCache's 8 ways).
- **Mode B (`-DTHRASH_MODE=1`):** Identical 4 scalar hot passes, with a **40 KiB vector streaming pass** (`10,240 × int32 = 2,560` lines = `1.25×` L1D capacity, `vle32.v + vadd.vi + vse32.v`) interleaved before each of the 3 measured scalar passes. Zero-traffic pass-3 vector checksum verifies all 10,240 elements (32 hot scratchpad loads).

| Config | `+dram_lat` | Mode | Cycles (`perf_cpi`) | Scalar RD Hit/Miss | Scalar Overall Miss% | Scalar Steady-State Miss% (Passes 1–3) | Miss Jump (`A→B`) | VLSU RD Hit/Miss | VLSU `elem→l1d` | AXI `mst_ar` / `mst_aw` | `vlsu_busy` |
| :--- | :---: | :---: | ---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | ---: |
| `v1_a1` | 0 | **A** | 17,977 | 1,536 / 512 | 25.0% | **0.0%** | — | 0 / 0 | 0 → 0 | 541 / 0 | 0 |
| `v1_a1` | 0 | **B** | 133,122 | 725 / 1,357 | **65.2%** | **55.0%** | **+40.2 pp (+55.0 pp ss)** | 9,772 / 5,588 | 30,720 → 15,360 | 6,255 / 4,039 | 106,821 |
| `v1_a1` | 20 | **A** | 28,787 | 1,536 / 512 | 25.0% | **0.0%** | — | 0 / 0 | 0 → 0 | 541 / 0 | 0 |
| `v1_a1` | 20 | **B** | 200,261 | 722 / 1,360 | **65.3%** | **55.2%** | **+40.3 pp (+55.2 pp ss)** | 9,835 / 5,569 | 30,720 → 15,404 | 6,396 / 4,000 | 147,942 |
| `v1_a1` | 40 | **A** | 39,607 | 1,536 / 512 | 25.0% | **0.0%** | — | 0 / 0 | 0 → 0 | 541 / 0 | 0 |
| `v1_a1` | 40 | **B** | 322,844 | 736 / 1,346 | **64.6%** | **54.3%** | **+39.6 pp (+54.3 pp ss)** | 9,826 / 5,604 | 30,720 → 15,430 | 6,433 / 4,038 | 241,427 |
| `v1_a1` | 80 | **A** | 61,247 | 1,536 / 512 | 25.0% | **0.0%** | — | 0 / 0 | 0 → 0 | 541 / 0 | 0 |
| `v1_a1` | 80 | **B** | 577,668 | 723 / 1,359 | **65.3%** | **55.1%** | **+40.3 pp (+55.1 pp ss)** | 9,847 / 5,569 | 30,720 → 15,416 | 6,402 / 4,001 | 439,806 |
| `v0_a0` | 0 | **A** | 15,939 | 1,536 / 512 | 25.0% | **0.0%** | — | 0 / 0 | 0 → 0 | 541 / 0 | 0 |
| `v0_a0` | 0 | **B** | 152,750 | 708 / 1,374 | **66.0%** | **56.1%** | **+41.0 pp (+56.1 pp ss)** | 25,148 / 5,572 | 30,720 → 30,720 | 6,992 / 4,021 | 129,711 |
| `v0_a0` | 40 | **A** | 37,571 | 1,536 / 512 | 25.0% | **0.0%** | — | 0 / 0 | 0 → 0 | 541 / 0 | 0 |
| `v0_a0` | 40 | **B** | 357,105 | 703 / 1,379 | **66.2%** | **56.4%** | **+41.2 pp (+56.4 pp ss)** | 25,189 / 5,531 | 30,720 → 30,720 | 6,956 / 3,983 | 279,130 |

**Key Thrashing Findings:**
1. **Severe Scalar Eviction (`0.0% → ~55%` steady-state miss rate):** Each 40 KiB vector stream sweeps 10 lines/set through the 8-way 32 KiB HPDCache, evicting >54% of the 8 KiB hot scalar working set on every pass (`+834..+848` extra scalar L1D misses, a **2.65×** jump in total scalar misses). At `lat=80`, those thrash-induced scalar misses alone add **~68k stall cycles**—exceeding the entire Mode A runtime (`61,247` cycles)!
2. **Dirty Writeback Amplification (`mst_aw = 4,001`):** Streaming `vse32.v` into a shared WB L1D that overflows its 32 KiB capacity generates `~4,000` unmerged 16 B victim writebacks (`merged_aw_cnt = 0` because random-victim evictions are non-contiguous!), costing `~320k` cycles in `AW/B` traffic at `lat=80`.
3. **AXI Merger Scalar Latency Tax:** Comparing Mode A `v1_a1` (`17,977` cyc) vs. `v0_a0` (`15,939` cyc) at `lat=0` reveals a `+2,038` cycle (`+12.8%`) overhead from `WATCHDOG_CYCLES=3` holding unmergeable pseudo-random scalar misses in the shared AXI merger—another direct motivation to separate vector memory traffic from the scalar cache path.

---

## 5. Data-Driven Phase 3 Recommendation: Private vL1D (`MEM_BACKEND=1`)

| Design Dimension | Recommended Phase 3 vL1D Spec | Quantitative Justification from Baseline Data |
| :--- | :--- | :--- |
| **Capacity & Associativity** | **16 KiB, 4-way set-associative** (64 sets × 4 ways × 64 B) — *optional 32 KiB config for large gather tables* | Holds SpMV/scatter-gather hot vectors (`vec_x` up to 8–12 KiB) at 50% of HPDCache's SRAM area while completely isolating CVA6's 32 KiB scalar HPDCache |
| **Cache Line Size** | **64 bytes (512 bits = `1 × VLEN`)** | Directly matches `VLEN=512` and a single 8-beat 64b AXI4 burst (`ARLEN=7`): cuts cold streaming/SpMV misses by **4×** (`iaxpy`: `512 → 128` fills; `spmv` `col_idx+vals`: `1,024 → 256` fills) **without** a `WATCHDOG_CYCLES` scalar latency penalty |
| **MSHR & Write Policy** | **8–16 MSHRs**, Write-Back with **streaming/no-allocate write-combining buffer (4 × 64 B)** | Sustains full `CQ_DEPTH=14` MLP; coalescing full 64 B vector stores into 8-beat AXI `AW` bursts eliminates the `4,001` unmerged 16 B random-victim evictions seen in `thrash_mix` Mode B |
| **Host Coherence / Ordering** | Enable **`ENABLE_HOST_ORDER_SYNC=1`** (`host_stbuf_empty_i`, `vlsu_st_pending_o`, `vlsu_st_addr_o`) + `fence` flush / line-invalidation hook | Guarantees scalar↔vector memory ordering across physically split L1Ds with minimal hardware complexity |

### Expected Impact vs. Tradeoff per Workload (Private 16 KiB 64 B-line vL1D vs. Shared 32 KiB 16 B-line HPDCache at `lat=40..80`)

| Workload | Expected Gain (`MEM_BACKEND=1` vs `v1_a1`) | Primary Mechanism | Key Tradeoff / Risk |
| :--- | :--- | :--- | :--- |
| **`bench_rvv_iaxpy`** | **~2.0×–2.8× faster** | 64 B native bursts cut `mst_ar` (`503 → ~130`) & `mst_aw` (`145 → ~64`) by ~3–4× with zero merger watchdog stalls | Requires clean `fence.i`/flush drain of vL1D dirty lines before scalar self-check |
| **`bench_rvv_spmv`** | **~1.8×–2.5× faster** | `col_idx`+`vals` 16 B misses (`1,024`) collapse 4× to `256` 64 B fills while `x[]` stays 100% resident in 16 KiB vL1D | Must handle `row_ptr`/`y` scalar-vector boundary cleanly (already separated on `y[]` via `fence`) |
| **`bench_rvv_thrash_mix` (Mode B)** | **Scalar miss rate `55% → 0.0%` steady-state**; **~2.5×–3.5× total speedup** | Complete elimination of `+847` scalar thrash misses + 4× fewer vector fill/writeback bursts via 64 B lines & write-combining | Extra 16 KiB SRAM area + explicit coherence/flush latency on shared scalar↔vector buffers |
