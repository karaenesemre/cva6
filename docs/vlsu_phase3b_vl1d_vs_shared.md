# Phase 3B Report: Private Read-Only vL1D (`MEM_BACKEND=1`) vs. Shared HPDCache (`MEM_BACKEND=0`)

**Branch:** `exp/vlsu-portable-vl1d`  
**Target Config:** `profile_perf64_cvxif_axi` (`XLEN=64`, `VLEN=512`, `PLEN=56`, `AxiIdWidth=6`)  
**Private vL1D Geometry (`MEM_BACKEND=1`):** 16 KiB, 4-way Tree-PLRU, 64 B lines (`1 × VLEN`), 8 non-blocking MSHRs (with refill-vs-snoop poisoning & per-beat `RRESP` propagation), 4 × 64 B Write-Combining Buffer (WCB, `WCB_IDLE_FLUSH_CYC=8`), deduplicated 16 B `HPDCACHE_REQ_CMO_INVAL_NLINE` host invalidation, native 8-beat AXI4 bursts (`ARLEN=7`/`AWLEN=7`), `i_axi_burst_merger` disabled (`ENABLE_COALESCE=0`).  
**Baseline Reference:** [`docs/vlsu_shared_l1d_baseline.md`](vlsu_shared_l1d_baseline.md) (`MEM_BACKEND=0`, Shared 32 KiB 8-way 16 B-line `CACHE_WB` HPDCache).

---

## 1. Option-A Hardware Coherence & Dual-Backend Integration Summary

**Strict Isolation Proof:**
- **0 edits** to `core/cache_subsystem/hpdcache/` (submodule untouched).
- **0 edits** to the portable VPU core (`core/vlsu/vpu_portable_top.sv`, `vlsu_core.sv`, `vpu_sequencer.sv`, `vpu_vrf.sv`, `vpu_valu_behav.sv`).
- `core/vlsu/vlsu_vl1d_axi_adapter.sv` received one 6-line bring-up fix (requiring full 8-byte word strobes `&(wcb_strb_q | be)` before marking a WCB word complete so `vse32.v` flushes at 64/64 bytes instead of 60/64 bytes) and was re-verified with **0 Verilator `-Wall` warnings**, **48 / 48** `vl1d_axi` stress PASS, and **6 / 6** `tb_vlsu_vl1d_coherence` PASS.

| Option-A Component | Exact Files & Line Citations | Architectural Behavior |
| :--- | :--- | :--- |
| **1. HPDCache Write-Through Mode** | [`config/target/profile_perf64_cvxif_axi/rtl_cfg_pkg.sv:113-118`](../config/target/profile_perf64_cvxif_axi/rtl_cfg_pkg.sv#L113-L118) | Selects `config_pkg::CACHE_WT` under `-DVLSU_MEM_BACKEND_VL1D` (or `-DVLSU_HPDCACHE_WT` for WB-vs-WT control); default `MEM_BACKEND=0` remains `CACHE_WB`. |
| **2. Port-4 Single-Line CMO Invalidation** | [`core/cache_subsystem/cva6_hpdcache_wrapper.sv:520-533`](../core/cache_subsystem/cva6_hpdcache_wrapper.sv#L520-L533), [`core/vlsu/vlsu_top.sv:426-445`](../core/vlsu/vlsu_top.sv#L426-L445) | When `MEM_BACKEND=1`, `vlsu_dcache_req_inval_o=1` reuses HPDCache requester port `VLSU_INDEX=4` to emit `HPDCACHE_REQ_CMO_INVAL_NLINE` (`phys_indexed=1`, `need_rsp=1`, rolling `tid`) for each dirty 16 B sub-line drained by the 64 B WCB (max 4 per 64 B burst) and routes `dcache_rsp_valid[VLSU_INDEX]` back to `host_inval_rsp_valid_i`. |
| **3. Scalar Store Snoop Tap & Glitch-Free `host_stbuf_empty`** | [`core/cache_subsystem/cva6_hpdcache_wrapper.sv:421-459`](../core/cache_subsystem/cva6_hpdcache_wrapper.sv#L421-L459), [`core/cva6_pipeline.sv:1056-1057`](../core/cva6_pipeline.sv#L1056-L1057) | Taps every accepted scalar store/AMO handshake on `STORE_AMO_INDEX` to drive `snoop_inval_valid_i` / `snoop_inval_addr_i` into vL1D (clearing matching tag + poisoning matching in-flight MSHR). Tracks `store_pipe_inflight_q` across the 1–2 cycle LSU→HPDCache `wbuf` handoff so `host_stbuf_empty_o = no_st_pending_ex && !lsu_commit_commit_ex && dcache_wbuffer_empty_i && !dcache_store_pipe_busy_i` has zero false-empty bubbles. |
| **4. Deadlock-Free Scalar Load Stall & WCB Drain** | [`core/load_unit.sv:356-379`](../core/load_unit.sv#L356-L379), [`core/vlsu/vlsu_top.sv:148-206`](../core/vlsu/vlsu_top.sv#L148-L206), [`corev_apu/src/ariane.sv:239-248`](../corev_apu/src/ariane.sv#L239-L248) | Tracks speculative vs. committed VLSU stores (`vlsu_st_committed_busy_o`, `vlsu_st_spec_busy_o`). `load_unit.sv` stalls via `vlsu_ld_stall = vlsu_st_committed_busy_i \|\| (vlsu_st_spec_busy_i && (commit_tran_id_i != lsu_ctrl_i.trans_id))` so younger scalar loads wait for VLSU stores + WCB + `CMO_INVAL_NLINE` acks without deadlocking an older ROB-head scalar load behind a younger speculative VLSU store. Asserts `host_drain_wcb_i = host_ld_waiting_vlsu && !vlsu_st_pending` to flush open WCB lines immediately once the VLSU finishes streaming. |
| **5. Disjoint-ID 2-to-1 AXI4 Arbiter** | [`core/vlsu/vlsu_axi_2to1_mux.sv`](../core/vlsu/vlsu_axi_2to1_mux.sv), [`corev_apu/src/ariane.sv:382-488`](../corev_apu/src/ariane.sv#L382-L488), [`corev_apu/tb/ariane_testharness.sv:691`](../corev_apu/tb/ariane_testharness.sv#L691) | Merges CVA6 AXI (I$ IDs `0, 31`; D$ IDs `32..63`) and vL1D AXI (`VL1D_ID_PREFIX=3'b010` → IDs `16..23`, 100% disjoint with runtime `$fatal` collision check) BEFORE `ariane_testharness`'s `+dram_latency` shim so both paths share the exact same per-burst DRAM latency model. Disables `i_axi_burst_merger` on `MEM_BACKEND=1`. |
| **6. Read-Only `[vl1d_perf]` Telemetry** | [`corev_apu/tb/ariane_testharness.sv:971-1017`](../corev_apu/tb/ariane_testharness.sv#L971-L1017) | Reports `rd_hit`, `rd_miss`, `rd_merge`, `snoop_inval`, `mshr_poison`, `wcb_flush`, `host_inval`, `mst_ar`, `mst_aw`, `scalar_rd_hit`, `scalar_rd_miss`. |

---

## 2. Full-CVA6 Verification & Zero-Fence Hardware Coherence Gate

All tests ran bare-metal with `+debug_disable` and ZERO software changes or added `fence` instructions:

| Build Target | Suite | Result | Notes |
| :--- | :--- | :---: | :--- |
| **`MEM_BACKEND=1` (`vl1d`, `CACHE_WT`)** | 10 existing Full-CVA6 RVV regressions + `bench_rvv_sparse_gcs` + `test_rvv_coherence` × `dram_latency={0, 40}` | **24 / 24 PASS** (`tohost = 0`) | Includes zero-fence scalar→vector (`snoop_inval`), vector→scalar (`vse32`/`vse8` + WCB + `CMO_INVAL_NLINE`), and 256-iter same-64 B-line ping-pong |
| **`MEM_BACKEND=0` (`shared_v1_a1`, `CACHE_WB`)** | 10 existing Full-CVA6 RVV regressions + `bench_rvv_iaxpy` (`lat=0, 40`) + `test_rvv_coherence` (`lat=0, 40`) | **14 / 14 PASS** (`tohost = 0`) | Zero regression; ordering handshake also fixed zero-fence `vse32 → lwu` race on `MEM_BACKEND=0` with **0-cycle delta** on `iaxpy` |
| **Standalone VLSU Stress (`vl1d_axi` & `direct`)** | `S1`–`S12` × 4 seeds (`vl1d_axi`) + `tb_vlsu_vl1d_coherence` (`C1`–`C6`) + `direct` wrap rebuild | **48 / 48 + 6 / 6 PASS** | 0 Verilator `-Wall` warnings on `vlsu_vl1d_axi_adapter.sv` (`ENABLE_HOST_INVAL=1 & 0`) |

---

## 3. Four-Point DRAM Latency Sweep: A/B Comparison (`MEM_BACKEND=0` vs. `MEM_BACKEND=1`)

All measurements taken with `+debug_disable` and identical `instret` across backends (`tohost = 0` on every point).

### 3.1 Benchmark 1: `bench_rvv_iaxpy` (Pure Streaming Anchor, `instret = 6,516`)

`N = 1024` int32 (`4 KiB x[] + 4 KiB y[]`, `vlsu_elem = 2,048`, `vlsu_l1d = 1,024`, `vlsu_st = 1,024`):

| `+dram_lat` | `v0_a0` Cycles | `v1_a1` Cycles (Shared) | **`vl1d` Cycles (Private)** | **Speedup vs `v1_a1`** | **Speedup vs `v0_a0`** | `vl1d` RD Hit / Miss / Merge | `vl1d` `wcb_flush` / `host_inval` | AXI `mst_ar` (`v1_a1` → `vl1d`) | AXI `mst_aw` (`v1_a1` → `vl1d`) | `vlsu_busy` (`v1_a1` → `vl1d`) |
| :---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **0** | 15,939 | 14,907 | **9,811** | **1.519×** | **1.625×** | 467 / 128 / 429 | 80 / 256 | 490 → **432** | 128 → **80** | 6,056 → **3,483** |
| **20** | 23,223 | 20,358 | **17,343** | **1.174×** | **1.339×** | 43 / 128 / 859 | 79 / 271 | 504 → **432** | 128 → **79** | 10,876 → **5,142** |
| **40** | 38,382 | 31,598 | **27,047** | **1.168×** | **1.419×** | 46 / 128 / 857 | 94 / 286 | 503 → **432** | 145 → **94** | 19,755 → **8,963** |
| **80** | 70,254 | 57,521 | **41,993** | **1.370×** | **1.673×** | 130 / 128 / 801 | 64 / 256 | 502 → **431** | 146 → **64** | 38,518 → **12,012** (**3.21×↓**) |

- **Why `vl1d` wins across every latency point:** Native 64 B refills cut vector load misses **4.00×** (`512 → 128`), WCB cuts `mst_aw` **2.28×** (`146 → 64` at `lat=80`), and disabling the shared AXI merger eliminates watchdog bubbles on scalar self-check/control traffic (`1.52×` even at `lat=0`).
- **Why total `mst_ar` is `431` rather than `~160`:** `bench_rvv_iaxpy` runs a 1,024-element scalar verification loop over `y[]` immediately after the vector kernel. Because `vse32.v` writes through vL1D's WCB and invalidates `y[]` in HPDCache (`host_inval=256`), the scalar self-check incurs `256` cold 16 B misses in HPDCache (`scalar_rd = 768 hit / 257 miss`, vs `1,024 hit / 1 miss` when `y[]` was already dirty in shared HPDCache). Despite paying those `256` post-kernel scalar verification misses, `vl1d` still delivers **1.37×** end-to-end speedup (and **3.21×** lower `vlsu_busy` inside the vector kernel itself).

---

### 3.2 Benchmark 2: `bench_rvv_spmv` (CSR SpMV Request-Reduction Funnel, `instret = 15,196`)

`128 × 256` CSR SpMV (`NNZ = 2,048`, `vlsu_elem = 6,144`, `vlsu_l1d = 3,072`, `vlsu_st = 1,920`):

| `+dram_lat` | `v0_a0` Cycles | `v1_a1` Cycles (Shared) | **`vl1d` Cycles (Private)** | **Speedup vs `v1_a1`** | **Speedup vs `v0_a0`** | `vl1d` Funnel: `elem → l1d → rd_miss` (`%`) | `vl1d` RD Hit / Merge | Scalar RD Hit/Miss (`v1_a1` → `vl1d`) | AXI `mst_ar` / `mst_aw` (`vl1d`) | `vlsu_busy` (`v1_a1` → `vl1d`) |
| :---: | ---: | ---: | ---: | :---: | :---: | :--- | :---: | :---: | :---: | :---: |
| **0** | 31,126 | 31,214 | **30,944** | **1.009×** | **1.006×** | `6,144 → 3,072 → 272 (4.43%)` | 2,027 / 773 | 2,621/68 → 1,981/580 | 899 / 256 | 15,966 → **11,822** |
| **20** | 48,264 | 47,852 | **48,949** | 0.978× | 0.986× | `6,144 → 3,072 → 272 (4.43%)` | 1,420 / 1,380 | 2,621/68 → 1,981/580 | 899 / 256 | 29,889 → **14,980** (**2.00×↓**) |
| **40** | 72,418 | 69,746 | **70,904** | 0.984× | **1.021×** | `6,144 → 3,072 → 272 (4.43%)` | 1,420 / 1,380 | 2,621/68 → 1,981/580 | 899 / 256 | 49,083 → **21,908** (**2.24×↓**) |
| **80** | 121,538 | 113,746 | **115,744** | 0.983× | **1.050×** | `6,144 → 3,072 → 272 (4.43%)` | 1,420 / 1,380 | 2,621/68 → 1,981/580 | 899 / 256 | 87,683 → **36,668** (**2.39×↓**) |

- **Massive Vector Funnel Compression:** vL1D slashes vector misses **3.99×** (`1,086 → 272`, dropping the end-to-end miss ratio from `17.7%` to **`4.43%`**!) and cuts `vlsu_busy` by **2.39×** (`87,683 → 36,668` at `lat=80`), while keeping `100%` of the hot `x[]` gather vector resident across all 128 rows (`256` cold 64 B lines for `col_idx`+`vals` + only `16` cold 64 B lines for `x[]`).
- **Honest Diagnosis of the `-1.7%` End-to-End Delta vs. `v1_a1`:** Because our Phase 3A VALU subset lacks `vredsum.vs`, [`bench_rvv_spmv.S`](../verif/tests/custom/cvxif/bench_rvv_spmv.S) emulates each row's horizontal reduction by executing `vse32.v` to a 64 B `row_scratch` buffer followed immediately by 16 scalar `lwu` instructions and a scalar `sw` to `y[row]`. Across 128 rows, that software workaround creates:
  1. **`+512` cross-cache scalar misses** (`scalar_rd_miss`: `68 → 580`, i.e., `128 rows × 4 × 16 B` lines invalidated in HPDCache by `vse32.v` and immediately refetched by scalar `lwu`), costing `~41k` cycles at `lat=80`.
  2. **`+128` WCB drains + `+128` scalar `CACHE_WT` stores** (`mst_aw = 256`), costing `~20k` cycles at `lat=80`.
  - Adding `vredsum.vs` (+ `vmv.x.s`) in Phase 4 eliminates the `row_scratch` round-trip completely (`-512` `mst_ar` and `-128` `mst_aw`), projecting **~63k cycles at `lat=80` (~1.8× faster than `v1_a1`)**.

---

### 3.3 Benchmark 3: `bench_rvv_thrash_mix` (Scalar Isolation & `WB vs. WT` Control)

#### Mode A — Pure Scalar Hot Working Set (`instret = 16,512`, `0` vector instructions — Honest `WB vs. WT` Control)

To separate `CACHE_WT` overhead from AXI-merger removal cleanly, Mode A was also run on `MEM_BACKEND=0` with `-DVLSU_HPDCACHE_WT` (`ENABLE_COALESCE=0`, `shared_wt`):

| `+dram_lat` | `v0_a0` (`WB`, no merger) | `v1_a1` (`WB` + Merger) | `shared_wt` (`WT`, no merger) | **`vl1d` (`WT`, no merger)** | Pure `WT` Delta (`vl1d` vs `v0_a0`) | `vl1d` vs `v1_a1` | Scalar RD Hit/Miss (SS Miss%) |
| :---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| **0** | 15,939 | 17,977 | 16,008 | **16,008** | `+69 cyc (+0.43%)` | **1.123×** | 1,536 / 512 (**0.0%**) |
| **20** | — | 28,787 | — | **26,963** | — | **1.068×** | 1,536 / 512 (**0.0%**) |
| **40** | 37,571 | 39,607 | 37,923 | **37,923** | `+352 cyc (+0.94%)` | **1.044×** | 1,536 / 512 (**0.0%**) |
| **80** | — | 61,247 | — | **59,843** | — | **1.023×** | 1,536 / 512 (**0.0%**) |

- `vl1d` and `shared_wt` are **bit-identical** on Mode A (`16,008` / `37,923`), confirming zero overhead from the 2-to-1 AXI mux or ordering logic when the VLSU is idle.
- Pure `CACHE_WT` overhead on read-dominant scalar loops is negligible (**+0.43% to +0.94%**), while removing the shared AXI merger watchdog saves **1,404–1,969 cycles** (**1.02×–1.12× faster** than `v1_a1`).

#### Mode B — Scalar Hot Working Set + 40 KiB Vector Stream Interleaved (`instret = 22,311`, `elem = 30,720 → l1d = 15,360`)

| `+dram_lat` | `v0_a0` Cycles | `v1_a1` Cycles (Shared) | **`vl1d` Cycles (Private)** | **Speedup vs `v1_a1`** | **Speedup vs `v0_a0`** | Scalar RD Hit/Miss (`v1_a1` → `vl1d`) | **Scalar SS Miss% (`v1_a1` → `vl1d`)** | `vl1d` RD Hit / Miss / Merge | AXI `mst_ar` (`v1_a1` → `vl1d`) | AXI `mst_aw` (`v1_a1` → `vl1d`) | `vlsu_busy` (`v1_a1` → `vl1d`) |
| :---: | ---: | ---: | ---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **0** | 152,750 | 133,122 | **90,989** | **1.463×** | **1.679×** | 725/1,357 → **1,560/521** | 55.0% → **0.0%** | 5,296 / 1,920 / 8,144 | 6,255 → **2,487** | 4,039 → **2,240** | 106,821 → **74,499** |
| **20** | — | 200,261 | **123,656** | **1.620×** | — | 722/1,360 → **1,560/521** | 55.2% → **0.0%** | 4 / 1,920 / 13,436 | 6,396 → **2,487** | 4,000 → **2,401** | 147,942 → **95,058** |
| **40** | 357,105 | 322,844 | **179,043** | **1.803×** | **1.995×** | 736/1,346 → **1,560/521** | 54.3% → **0.0%** | 4 / 1,920 / 13,436 | 6,433 → **2,487** | 4,038 → **2,402** | 241,427 → **139,949** |
| **80** | — | 577,668 | **242,954** | **2.378×** | — | 723/1,359 → **1,560/521** | 55.1% → **0.0%** | 6 / 1,920 / 13,434 | 6,402 → **2,487** | 4,001 → **1,922** | 439,806 → **178,976** (**2.46×↓**) |

- **100% Elimination of Scalar Cache Thrashing:** Steady-state scalar L1D miss rate drops from **54.3%–55.2%** (`1,346–1,360` misses) to **0.0%** (`521` total misses = `512` cold hot-table fills + `8` `vchk_scratch` verification lines + `1` init). Not a single scalar hot line is evicted by the 3 × 40 KiB vector streams!
- **2.57× Lower `AR` and 2.08× Lower `AW` Traffic:** 64 B vL1D fills + 64 B WCB streaming bursts collapse `mst_ar` (`6,402 → 2,487`) and replace `4,001` unmergeable random-victim 16 B writebacks with `1,922` contiguous 64 B bursts (`host_inval = 7,688`), driving a **2.378× end-to-end speedup** at `lat=80`.

---

## 4. Honest Tradeoff Breakdown & Phase 4 Bottleneck Diagnosis

### Gains vs. Option-A (`CACHE_WT`) Overhead
| Component | Measured Impact |
| :--- | :--- |
| **Private 16 KiB 64 B-line RO-vL1D + 64 B WCB** | Eliminates scalar thrashing (**55% → 0.0%** SS miss rate), cuts vector misses **4.0×**, cuts streaming `mst_aw` **2.1×–2.3×**, yields **1.37×** (`iaxpy`) and **2.38×** (`thrash_mix` Mode B) at `lat=80`. |
| **Disabling Shared AXI Merger on `MEM_BACKEND=1`** | Recovers `+1,400..+2,000` scalar watchdog cycles (**1.02×–1.12×** on pure-scalar Mode A). |
| **HPDCache `CACHE_WT` + Split-Cache Cross-Domain Tax** | Negligible on read-dominant scalar loops (**+0.4%–0.9%** on Mode A), but penalizes tight vector-write → scalar-read handoffs (e.g., `bench_rvv_spmv`'s `row_scratch` software reduction: `+512` scalar refetches + `128` scalar WT `y[row]` stores). |

### Top 3 Remaining Bottlenecks for Phase 4
1. **1-Element/Cycle `vlsu_core` Issue & Store Expansion (Top Architectural Bottleneck — Zhang et al. `arXiv:2311.10378`):**
   - Look at `thrash_mix` Mode B at `lat=0`: `vlsu_busy = 74,499` cycles for `30,720` load elements + `30,720` store elements (`~1.2` cycles/element!). Even with zero DRAM latency, `vlsu_core.sv`'s scalar `SEQ` expansion FSM (`1` element/cycle into `cq_q` and `sq_q`) caps throughput at 4 bytes/cycle for `SEW=32` instead of utilizing the full 64-bit (`8 B/cycle`) or 512-bit (`64 B/cycle`) datapath. Widening unit-stride `vlsu_core` expansion to **full 64-bit word (or 64 B line) beats per cycle** would cut `lat=0` `vlsu_busy` by `2×–4×` and further amplify `vl1d` speedup.
2. **Missing `vredsum.vs` / `vmv.x.s` in VALU:**
   - Adding native vector-to-scalar reduction in `vpu_valu_behav.sv` eliminates `bench_rvv_spmv`'s `row_scratch` cross-cache round-trip (`-512` scalar misses, `-128` WCB flushes), unlocking the full **~1.8×** vL1D speedup on SpMV.
3. **WCB Idle Timeout Sensitivity (`WCB_IDLE_FLUSH_CYC = 8`):**
   - Notice `thrash_mix` Mode B `wcb_flush` is `1,922` (exact minimum) at `lat=80`, but `2,401–2,402` (`+25%`) at `lat=20..40` (and `iaxpy` is `94` vs `64` at `lat=40`), because when load refills stall store arrival by `> 8` cycles, the idle timer prematurely flushes partially-filled WCB entries. Raising `WCB_IDLE_FLUSH_CYC` from `8` to `24` (or `32`)—safe because `host_drain_wcb_i` already forces immediate drain whenever a scalar load waits—will lock `wcb_flush` at the exact theoretical minimum (`64` on `iaxpy`, `1,920` on `thrash_mix`) across all latencies.
