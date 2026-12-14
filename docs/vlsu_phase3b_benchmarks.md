# Phase 3B: End-to-End RVV 1.0 Benchmark Suite & 2×2 Architectural Sweep

- **Branch / Commit Base:** `feat/vlsu-axi-coalescer` (`912d432f0`)
- **Target Configuration:** `profile_perf64_cvxif_axi` (CVA6 RV64GC + 32 KiB 8-way 16 B-line Write-Back HPDcache + CV-X-IF VPU/VLSU + AXI4 Burst Merger)
- **Simulator:** Verilator 5.032 (`--seed 1 +debug_disable=1 +tb_performance_mode`, 0-latency testharness SRAM)
- **Verification Verdict:** **16 / 16 PASS (`tohost = 0`)**

## 1. Benchmark Suite (`verif/tests/custom/cvxif/`)

| Benchmark | Workload & Dataset | RVV 1.0 Operations | Coalescing / Concurrency Focus |
| :--- | :--- | :--- | :--- |
| `bench_rvv_iaxpy.S` | `y[i] = 7*x[i] + y[i]`, 1024 `int32` (4 KiB `x`, 4 KiB `y`, cold in DRAM + `fence.i` WB flush) | `vle32.v`, `vmacc.vx`, `vse32.v` (`LMUL=2`, double-buffered) | Unit-stride L1D coalescing, VLSU∩VALU overlap, AXI4 AR & AW burst merging |
| `bench_rvv_rgb2gray.S` | 512 AoS `uint8` RGB pixels (1536 B in → 512 B out, cold in DRAM + `fence.i` WB flush) | `vlseg3e8.v`, `vsrl.vi`, `vmul.vx`, `vmacc.vx`, `vadd.vv`, `vse8.v` (`LMUL=1`, double-buffered) | Segmented AoS→SoA L1D coalescing (up to 84.4% reduction), VLSU∩VALU overlap |
| `bench_rvv_sparse_gcs.S` | 512 `int32` Gather-Compute-Scatter (2 KiB src/dst + 2 KiB gather/scatter index tables + `fence.i`) | `vle32.v`, `vluxei32.v`, `vmul.vx`, `vadd.vi`, `vsuxei32.v` (`LMUL=2`, double-buffered) | EARTH/WarpPool Load CQ coalescing on clustered irregular indexed gathers + scatter SQ |
| `bench_rvv_transpose.S` | 32×32 `int16` Matrix Transpose + bias (2 KiB in → 2 KiB out + `fence.i` WB flush) | 4-col unrolled `vlse16.v` (stride 64 B), `vadd.vi`, `vse16.v` (`LMUL=1`) | WarpPool inter-instruction strided coalescing across 4 adjacent columns + contiguous AW burst merging |

## 2. 2×2 Configuration Matrix Results

Configurations:
1. **Baseline:** `ENABLE_VLSU_COALESCE=0`, `ENABLE_COALESCE=0`
2. **VLSU-Only:** `ENABLE_VLSU_COALESCE=1`, `ENABLE_COALESCE=0`
3. **AXI-Only:** `ENABLE_VLSU_COALESCE=0`, `ENABLE_COALESCE=1`
4. **Full 3-Tier:** `ENABLE_VLSU_COALESCE=1`, `ENABLE_COALESCE=1`

*(Speedup = `(Baseline_Cycles / Config_Cycles - 1) × 100%`; `MPKI = (L1D_Misses / Instret) × 1000`. Note: Total Cycles include the scalar self-check loop and `fence.i` writeback; `VLSU Busy` isolates vector memory engine time. `L1D Hits` / `L1D Misses` are counted directly from HPDcache's `evt_{read,write}_req_o` and `evt_cache_{read,write}_miss_o` pulses with Stage-2 write-allocate de-duplication.)*

| Benchmark | Config | Cycles | Speedup vs Base | Instret | CPI | Issue Stall | VLSU Busy | VLSU∩VALU Overlap | L1D Load Req (`elem -> l1d`, Red.) | L1D Hits | L1D Misses | MPKI | AXI AR (`slv -> mst`, Merged) | AXI AW (`slv -> mst`, Merged) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :---: | :---: | ---: | ---: | ---: | :---: | :---: |
| `bench_rvv_iaxpy` | Baseline | 16,149 | +0.00% | 6,583 | 2.4516 | 598 | 7,093 | 60 / 64 | 2048 → 2048 (-0.0%) | 3,591 | 519 | 78.84 | 577 → 577 (-0.0%) | 260 → 260 (-0.0%) |
| `bench_rvv_iaxpy` | VLSU-Only | **14,821** | **+8.96%** | 6,583 | **2.2499** | **491** | **5,778** | 60 / 64 | **2048 → 1045 (-49.0%)** | **2,588** | 519 | 78.84 | 577 → 577 (-0.0%) | 260 → 260 (-0.0%) |
| `bench_rvv_iaxpy` | AXI-Only | 16,722 | -3.43% | 6,583 | 2.5387 | 649 | 7,664 | 60 / 64 | 2048 → 2048 (-0.0%) | 3,591 | 519 | 78.84 | 577 → 547 (-5.2%) | **260 → 134 (-48.5%)** |
| `bench_rvv_iaxpy` | Full 3-Tier | 15,128 | **+6.75%** | 6,583 | 2.2965 | 528 | 6,056 | 60 / 64 | **2048 → 1046 (-48.9%)** | **2,589** | 519 | 78.84 | **577 → 514 (-10.9%)** | **260 → 134 (-48.5%)** |
| `bench_rvv_rgb2gray` | Baseline | 13,739 | +0.00% | 8,976 | 1.5295 | 607 | 3,535 | 43 / 48 | 1536 → 1536 (-0.0%) | 3,975 | 135 | 15.04 | 202 → 202 (-0.0%) | 36 → 36 (-0.0%) |
| `bench_rvv_rgb2gray` | VLSU-Only | **12,252** | **+12.14%** | 8,976 | **1.3639** | 414 | **2,048** | 43 / 48 | 1536 → 264 (-82.8%) | 2,703 | 135 | 15.04 | 202 → 202 (-0.0%) | 36 → 36 (-0.0%) |
| `bench_rvv_rgb2gray` | AXI-Only | 13,864 | -0.90% | 8,976 | 1.5434 | 612 | 3,634 | 42 / 48 | 1536 → 1536 (-0.0%) | 3,975 | 135 | 15.04 | 202 → 202 (-0.0%) | **36 → 19 (-47.2%)** |
| `bench_rvv_rgb2gray` | Full 3-Tier | 12,360 | **+11.16%** | 8,976 | 1.3759 | **413** | 2,134 | **44 / 48** | **1536 → 240 (-84.4%)** | **2,679** | 135 | 15.04 | **202 → 196 (-3.0%)** | **36 → 19 (-47.2%)** |
| `bench_rvv_sparse_gcs` | Baseline | 14,647 | +0.00% | 8,527 | 1.7165 | 5,446 | 5,603 | 56 / 64 | 1536 → 1536 (-0.0%) | 3,591 | 519 | 60.87 | 580 → 580 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_sparse_gcs` | VLSU-Only | **13,613** | **+7.60%** | 8,527 | **1.5953** | **4,412** | **4,545** | 32 / 64 | 1536 → 817 (-46.8%) | 2,872 | 519 | 60.87 | 580 → 580 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_sparse_gcs` | AXI-Only | 15,594 | -6.07% | 8,527 | 1.8276 | 6,376 | 6,513 | 37 / 64 | 1536 → 1536 (-0.0%) | 3,591 | 519 | 60.87 | 580 → 580 (-0.0%) | **132 → 72 (-45.5%)** |
| `bench_rvv_sparse_gcs` | Full 3-Tier | 14,393 | **+1.76%** | 8,527 | 1.6868 | 5,177 | 5,303 | 32 / 64 | **1536 → 792 (-48.4%)** | **2,847** | 519 | 60.87 | **580 → 573 (-1.2%)** | **132 → 72 (-45.5%)** |
| `bench_rvv_transpose` | Baseline | 19,856 | +0.00% | 17,867 | 1.1108 | 1,597 | 4,419 | 24 / 32 | 1024 → 1024 (-0.0%) | 3,847 | 262 | 14.66 | 323 → 323 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_transpose` | VLSU-Only | **19,461** | **+2.03%** | 17,867 | **1.0887** | 1,241 | **4,048** | **32 / 32** | **1024 → 475 (-53.6%)** | **3,298** | 262 | 14.66 | 323 → 323 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_transpose` | AXI-Only | 20,383 | -2.59% | 17,867 | 1.1403 | 1,494 | 4,924 | 24 / 32 | 1024 → 1024 (-0.0%) | 3,847 | 262 | 14.66 | 323 → 323 (-0.0%) | **132 → 70 (-47.0%)** |
| `bench_rvv_transpose` | Full 3-Tier | 19,996 | -0.70% | 17,867 | 1.1186 | **1,133** | 4,560 | **32 / 32** | **1024 → 477 (-53.4%)** | 3,300 | 262 | 14.66 | 323 → 323 (-0.0%) | **132 → 70 (-47.0%)** |

## 3. Key Architectural Observations

1. **VLSU EARTH/WarpPool Coalescing Dominates L1D Traffic & Core Cycles:**
   - Cuts L1D load port requests by **48.9%** (`iaxpy`), **84.4%** (`rgb2gray`), **48.4%** (`sparse_gcs`), and **53.6%** (`transpose` — pure inter-instruction WarpPool merging across 4 strided columns).
   - Reduces VLSU busy cycles by **-18.5%** (`iaxpy`), **-42.1%** (`rgb2gray`), **-18.9%** (`sparse_gcs`), and **-8.4%** (`transpose`), cutting CV-X-IF issue stalls by **17.9%–31.8%**.
2. **Cross-Tier Synergy Between VLSU Coalescing and AXI4 AR Burst Merging:**
   - In `bench_rvv_iaxpy`, enabling VLSU coalescing **more than doubles AXI AR merges** (`30 → 63`, `-5.2% → -10.9%`).
   - In `bench_rvv_rgb2gray` and `bench_rvv_sparse_gcs`, AXI-Only produces `0` AR merges, whereas **Full 3-Tier unlocks AR merging** (`6` and `7` merges respectively) because VLSU coalescing compresses element streams into dense 8 B L1D misses that reach HPDcache MSHRs back-to-back within `WATCHDOG_CYCLES=3`.
3. **AXI4 AW Burst Merger Consistently Halves Writeback Bus Transactions:**
   - Across all 4 workloads, `axi_burst_merger` cuts AXI4 AW writeback transactions by **45.5%–48.5%** (near the 50% theoretical maximum of a 2-burst merger).
4. **0-Latency SRAM Watchdog Tradeoff:**
   - Because `ariane_testharness` models main memory as 0-latency SRAM, the `WATCHDOG_CYCLES=3` AR wait window adds ~1–6% cycle overhead on unmerged cache misses when `ENABLE_COALESCE=1`. Under realistic DDR/DRAM controllers (30–80 cycle row/command overhead), eliminating 10.9% of ARs and 48.5% of AWs converts directly into net latency and bandwidth wins.
5. **High VLSU∩VALU Concurrency:**
   - Software-pipelined double-buffering overlaps **93.8%** (`60/64` in `iaxpy`), **91.7%** (`44/48` in `rgb2gray`), and **100%** (`32/32` in `transpose`) of VALU execution cycles behind active VLSU memory transfers.
6. **L1D Hit Filtering vs. Constant Compulsory Misses (`MPKI`):**
   - All four working sets (`2–8 KiB`) fit inside the `32 KiB 8-way` HPDcache, so every L1D miss is a **compulsory cold-start miss** (`519`, `135`, `519`, `262`; VLSU Port 4 misses = `512`, `128`, `512`, `256` respectively). Consequently, `L1D Misses` and `MPKI` (`78.84`, `15.04`, `60.87`, `14.66`) stay invariant across all 4 configs.
   - Instead, VLSU EARTH/WarpPool coalescing acts as an **L1D hit filter**: merging multiple sub-word elements targeting the same 8 B word before the cache port eliminates **14.3%–32.6%** of total L1D hits (**61.0%–90.0%** of VLSU Port 4 read hits at `lat=0`, rising to **61.7%–93.3%** at `lat=40`). Filtering redundant hits decongests HPDcache's single pipeline so compulsory misses reach MSHRs back-to-back, unlocking cross-tier AXI4 AR burst merging.

## 4. Raw CSV Summary (`+dram_latency=0`)

```csv
benchmark,config,enable_vlsu_coalesce,enable_axi_coalesce,total_cycles,active_cycles,instret,cpi,speedup_pct,issue_stall_cycles,vlsu_busy_cycles,valu_busy_cycles,overlap_cycles,elem_req,l1d_req,coalesced_cnt,store_req,l1d_rd_hits,l1d_rd_misses,l1d_wr_hits,l1d_wr_misses,l1d_hits,l1d_misses,mpki,vlsu_rd_hits,vlsu_rd_misses,vlsu_wr_hits,vlsu_wr_misses,slv_ar,mst_ar,merged_ar,slv_aw,mst_aw,merged_aw,tohost
bench_rvv_iaxpy,Baseline,0,0,16149,16139,6583,2.4516,0.00,598,7093,64,60,2048,2048,0,1024,2563,514,1028,5,3591,519,78.84,1536,512,1024,0,577,577,0,260,260,0,0
bench_rvv_iaxpy,VLSU-Only,1,0,14821,14811,6583,2.2499,8.96,491,5778,64,60,2048,1045,1003,1024,1560,514,1028,5,2588,519,78.84,533,512,1024,0,577,577,0,260,260,0,0
bench_rvv_iaxpy,AXI-Only,0,1,16722,16712,6583,2.5387,-3.43,649,7664,64,60,2048,2048,0,1024,2563,514,1028,5,3591,519,78.84,1536,512,1024,0,577,547,30,260,134,126,0
bench_rvv_iaxpy,Full 3-Tier,1,1,15128,15118,6583,2.2965,6.75,528,6056,64,60,2048,1046,1002,1024,1561,514,1028,5,2589,519,78.84,534,512,1024,0,577,514,63,260,134,126,0
bench_rvv_rgb2gray,Baseline,0,0,13739,13729,8976,1.5295,0.00,607,3535,48,43,1536,1536,0,512,3491,98,484,37,3975,135,15.04,1440,96,480,32,202,202,0,36,36,0,0
bench_rvv_rgb2gray,VLSU-Only,1,0,12252,12242,8976,1.3639,12.14,414,2048,48,43,1536,264,1272,512,2219,98,484,37,2703,135,15.04,168,96,480,32,202,202,0,36,36,0,0
bench_rvv_rgb2gray,AXI-Only,0,1,13864,13854,8976,1.5434,-0.90,612,3634,48,42,1536,1536,0,512,3491,98,484,37,3975,135,15.04,1440,96,480,32,202,202,0,36,19,17,0
bench_rvv_rgb2gray,Full 3-Tier,1,1,12360,12350,8976,1.3759,11.16,413,2134,48,44,1536,240,1296,512,2195,98,484,37,2679,135,15.04,144,96,480,32,202,196,6,36,19,17,0
bench_rvv_sparse_gcs,Baseline,0,0,14647,14637,8527,1.7165,0.00,5446,5603,64,56,1536,1536,0,512,3203,386,388,133,3591,519,60.87,1152,384,384,128,580,580,0,132,132,0,0
bench_rvv_sparse_gcs,VLSU-Only,1,0,13613,13603,8527,1.5953,7.60,4412,4545,64,32,1536,817,719,512,2484,386,388,133,2872,519,60.87,433,384,384,128,580,580,0,132,132,0,0
bench_rvv_sparse_gcs,AXI-Only,0,1,15594,15584,8527,1.8276,-6.07,6376,6513,64,37,1536,1536,0,512,3203,386,388,133,3591,519,60.87,1152,384,384,128,580,580,0,132,72,60,0
bench_rvv_sparse_gcs,Full 3-Tier,1,1,14393,14383,8527,1.6868,1.76,5177,5303,64,32,1536,792,744,512,2459,386,388,133,2847,519,60.87,408,384,384,128,580,573,7,132,72,60,0
bench_rvv_transpose,Baseline,0,0,19856,19846,17867,1.1108,0.00,1597,4419,32,24,1024,1024,0,1024,2947,129,900,133,3847,262,14.66,896,128,896,128,323,323,0,132,132,0,0
bench_rvv_transpose,VLSU-Only,1,0,19461,19451,17867,1.0887,2.03,1241,4048,32,32,1024,475,549,1024,2398,129,900,133,3298,262,14.66,347,128,896,128,323,323,0,132,132,0,0
bench_rvv_transpose,AXI-Only,0,1,20383,20373,17867,1.1403,-2.59,1494,4924,32,24,1024,1024,0,1024,2947,129,900,133,3847,262,14.66,896,128,896,128,323,323,0,132,70,62,0
bench_rvv_transpose,Full 3-Tier,1,1,19996,19986,17867,1.1186,-0.70,1133,4560,32,32,1024,477,547,1024,2400,129,900,133,3300,262,14.66,349,128,896,128,323,323,0,132,70,62,0
```

---

## 5. Realistic DRAM Latency Sweep (`+dram_latency=40`)

- **Latency Model:** Configurable behavioral AXI4 main-memory latency shim in `corev_apu/tb/ariane_testharness.sv` between `i_axi_burst_merger` (`axi_merged_req`/`axi_merged_resp`) and `slave[0]`, controlled via `+dram_latency=<cycles>` (default `0` = 0-cycle combinational bypass).
  - Pipelined multi-ID AR/AW acceptance via credit-gated R-beat (`256`-beat) and B-response (`32`-entry) delay FIFOs preserving exact ID ordering, `RLAST`, and RAW/WAR safety.
  - Per-transaction DDR row/CAS latency: delays beat 0 of each read burst by `dram_latency` cycles while streaming consecutive beats of a burst back-to-back at 1 beat/cycle through `RLAST`, and delays each write `B` response by `dram_latency` cycles per write burst.
- **`+dram_latency=0` Sanity Check (`bench_rvv_iaxpy`, `Full 3-Tier`):** Default (no plusarg) and `+dram_latency=0` produce bit-identical results (`tohost = 0`, `vlsu_busy = 6,056`, `issue_stall = 528`, `l1d_req = 2048 -> 1046`, `slv_ar = 577 -> 514 (63 merged)`, `slv_aw = 260 -> 134 (126 merged)`, `15,124` cycles / `6,584` instret with Debian `riscv64-unknown-elf-gcc 13.2.0` vs `15,128` cycles / `6,583` instret in the original GCC build).
- **Verification Verdict (`+dram_latency=40`):** **16 / 16 PASS (`tohost = 0`)**

### 5.1 2×2 Configuration Matrix (`+dram_latency=40`)

*(Speedup vs Base = `(Baseline_Cycles / Config_Cycles - 1) × 100%`; VLSU→3-Tier Δ = `(VLSU-Only_Cycles / Full_3-Tier_Cycles - 1) × 100%`; `MPKI = (L1D_Misses / Instret) × 1000`.)*

| Benchmark | Config | Cycles | Speedup vs Base | VLSU→3-Tier Δ | CPI | Issue Stall | VLSU Busy | VLSU∩VALU Overlap | L1D Load Req (`elem -> l1d`, Red.) | L1D Hits | L1D Misses | MPKI | AXI AR (`slv -> mst`, Merged) | AXI AW (`slv -> mst`, Merged) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :---: | :---: | ---: | ---: | ---: | :---: | :---: |
| `bench_rvv_iaxpy` | Baseline | 39,674 | +0.00% | — | 6.0243 | 2,265 | 22,123 | 62 / 64 | 2048 → 2048 (-0.0%) | 3,591 | 519 | 78.83 | 577 → 577 (-0.0%) | 260 → 260 (-0.0%) |
| `bench_rvv_iaxpy` | VLSU-Only | 39,200 | +1.21% | ref | 5.9523 | 2,159 | 21,649 | 62 / 64 | **2048 → 1024 (-50.0%)** | **2,567** | 519 | 78.83 | 577 → 577 (-0.0%) | 260 → 260 (-0.0%) |
| `bench_rvv_iaxpy` | AXI-Only | 37,821 | +4.90% | — | 5.7429 | 2,231 | 21,651 | 62 / 64 | 2048 → 2048 (-0.0%) | 3,591 | 519 | 78.83 | 577 → 562 (-2.6%) | **260 → 225 (-13.5%)** |
| `bench_rvv_iaxpy` | Full 3-Tier | **35,925** | **+10.44%** | **+9.12%** | **5.4549** | **2,040** | **19,755** | 62 / 64 | **2048 → 1024 (-50.0%)** | **2,567** | 519 | 78.83 | **577 → 527 (-8.7%)** | **260 → 225 (-13.5%)** |
| `bench_rvv_rgb2gray` | Baseline | 18,410 | +0.00% | — | 2.0499 | 1,407 | 8,259 | 43 / 48 | 1536 → 1536 (-0.0%) | 3,975 | 135 | 15.04 | 200 → 200 (-0.0%) | 36 → 36 (-0.0%) |
| `bench_rvv_rgb2gray` | VLSU-Only | 16,307 | +12.90% | ref | 1.8156 | 1,149 | 6,126 | 31 / 48 | **1536 → 192 (-87.5%)** | **2,631** | 135 | 15.04 | 200 → 200 (-0.0%) | 36 → 36 (-0.0%) |
| `bench_rvv_rgb2gray` | AXI-Only | 18,207 | +1.11% | — | 2.0273 | 1,435 | 8,595 | 43 / 48 | 1536 → 1536 (-0.0%) | 3,975 | 135 | 15.04 | 200 → 200 (-0.0%) | **36 → 22 (-38.9%)** |
| `bench_rvv_rgb2gray` | Full 3-Tier | **15,311** | **+20.24%** | **+6.51%** | **1.7047** | **1,113** | **5,659** | 25 / 48 | **1536 → 192 (-87.5%)** | **2,631** | 135 | 15.04 | **200 → 187 (-6.5%)** | **36 → 22 (-38.9%)** |
| `bench_rvv_sparse_gcs` | Baseline | 37,481 | +0.00% | — | 4.3939 | 22,654 | 22,860 | 39 / 64 | 1536 → 1536 (-0.0%) | 3,591 | 519 | 60.86 | 578 → 578 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_sparse_gcs` | VLSU-Only | 37,374 | +0.29% | ref | 4.3813 | **22,454** | 22,787 | **60 / 64** | **1536 → 768 (-50.0%)** | **2,823** | 519 | 60.86 | 578 → 578 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_sparse_gcs` | AXI-Only | 35,781 | +4.75% | — | 4.1945 | 23,172 | 23,378 | 39 / 64 | 1536 → 1536 (-0.0%) | 3,591 | 519 | 60.86 | 578 → 577 (-0.2%) | **132 → 76 (-42.4%)** |
| `bench_rvv_sparse_gcs` | Full 3-Tier | **35,148** | **+6.64%** | **+6.33%** | **4.1203** | 22,526 | **22,780** | **60 / 64** | **1536 → 768 (-50.0%)** | **2,823** | 519 | 60.86 | **578 → 565 (-2.2%)** | **132 → 76 (-42.4%)** |
| `bench_rvv_transpose` | Baseline | 34,569 | +0.00% | — | 1.9341 | 3,315 | 13,614 | 29 / 32 | 1024 → 1024 (-0.0%) | 3,847 | 262 | 14.66 | 323 → 323 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_transpose` | VLSU-Only | 34,530 | +0.11% | ref | 1.9319 | **3,297** | **13,584** | **32 / 32** | 1024 → 472 (-53.9%) | 3,295 | 262 | 14.66 | 323 → 323 (-0.0%) | 132 → 132 (-0.0%) |
| `bench_rvv_transpose` | AXI-Only | 32,831 | +5.29% | — | 1.8369 | 3,545 | 14,096 | 28 / 32 | 1024 → 1024 (-0.0%) | 3,847 | 262 | 14.66 | 323 → 323 (-0.0%) | **132 → 76 (-42.4%)** |
| `bench_rvv_transpose` | Full 3-Tier | **32,768** | **+5.50%** | **+5.38%** | **1.8333** | 3,502 | 14,044 | **32 / 32** | **1024 → 471 (-54.0%)** | **3,294** | 262 | 14.66 | 323 → 323 (-0.0%) | **132 → 76 (-42.4%)** |

### 5.2 Key Architectural Takeaways (`+dram_latency=40`)

1. **Full 3-Tier Wins All 4 Workloads Under Realistic DRAM Latency:**
   - Whereas 0-latency SRAM penalized `WATCHDOG_CYCLES=3` (making `Full 3-Tier` 0.9%–5.4% slower than `VLSU-Only`), at `+dram_latency=40` **`Full 3-Tier` beats `Baseline` by +5.50% to +20.24%** and **beats `VLSU-Only` by +5.38% to +9.12%** on every benchmark.
2. **Super-Additive Cross-Tier Synergy:**
   - On 3 of 4 workloads, `Full 3-Tier` outperforms the sum of `VLSU-Only` and `AXI-Only` speedups (`iaxpy`: **+10.44%** vs `1.21% + 4.90%`; `rgb2gray`: **+20.24%** vs `12.90% + 1.11%`; `sparse_gcs`: **+6.64%** vs `0.29% + 4.75%`) because VLSU coalescing multiplies AXI4 AR burst merging by **3.3× to 13×** (`15 → 50`, `0 → 13`, `1 → 13`), converting each merged AR into a full ~40-cycle DRAM row/CAS savings.
3. **Peak VLSU Coalescing & L1D Hit Filtering Under Memory Pressure:**
   - Longer DRAM stall windows allow VLSU's 14-entry Load CQ to achieve the exact theoretical maximum L1D load reduction on `iaxpy` (**-50.0%**, `2048 → 1024`), `rgb2gray` (**-87.5%**, `1536 → 192`), and `sparse_gcs` (**-50.0%**, `1536 → 768`), cutting VLSU Port 4 L1D read hits by **-66.7%** (`1536 → 512`), **-93.3%** (`1440 → 96`), **-66.7%** (`1152 → 384`), and **-61.7%** (`896 → 343`) while compulsory `L1D Misses` and `MPKI` remain strictly constant (`519 / 78.83`, `135 / 15.04`, `519 / 60.86`, `262 / 14.66`).
4. **WBUF Credit Pacing vs `AW_WATCHDOG_CYCLES=18`:**
   - Under 40-cycle write `B` latency, HPDcache's 7-entry write buffer occasionally frees single slots faster than `AW_WATCHDOG_CYCLES=18 < 40`, moderating `iaxpy` AW merges from `126` (`0`-latency) to `35` (`-13.5%`), while `rgb2gray`, `sparse_gcs`, and `transpose` still merge **38.9%–42.4%** of writeback AWs.

### 5.3 Raw CSV Summary (`+dram_latency=40`)

```csv
benchmark,config,enable_vlsu_coalesce,enable_axi_coalesce,dram_latency,total_cycles,active_cycles,instret,cpi,speedup_pct,issue_stall_cycles,vlsu_busy_cycles,valu_busy_cycles,overlap_cycles,elem_req,l1d_req,coalesced_cnt,store_req,l1d_rd_hits,l1d_rd_misses,l1d_wr_hits,l1d_wr_misses,l1d_hits,l1d_misses,mpki,vlsu_rd_hits,vlsu_rd_misses,vlsu_wr_hits,vlsu_wr_misses,slv_ar,mst_ar,merged_ar,slv_aw,mst_aw,merged_aw,tohost
bench_rvv_iaxpy,Baseline,0,0,40,39674,39664,6584,6.0243,0.00,2265,22123,64,62,2048,2048,0,1024,2563,514,1028,5,3591,519,78.83,1536,512,1024,0,577,577,0,260,260,0,0
bench_rvv_iaxpy,VLSU-Only,1,0,40,39200,39190,6584,5.9523,1.21,2159,21649,64,62,2048,1024,1024,1024,1539,514,1028,5,2567,519,78.83,512,512,1024,0,577,577,0,260,260,0,0
bench_rvv_iaxpy,AXI-Only,0,1,40,37821,37811,6584,5.7429,4.90,2231,21651,64,62,2048,2048,0,1024,2563,514,1028,5,3591,519,78.83,1536,512,1024,0,577,562,15,260,225,35,0
bench_rvv_iaxpy,Full 3-Tier,1,1,40,35925,35915,6584,5.4549,10.44,2040,19755,64,62,2048,1024,1024,1024,1539,514,1028,5,2567,519,78.83,512,512,1024,0,577,527,50,260,225,35,0
bench_rvv_rgb2gray,Baseline,0,0,40,18410,18400,8976,2.0499,0.00,1407,8259,48,43,1536,1536,0,512,3491,98,484,37,3975,135,15.04,1440,96,480,32,200,200,0,36,36,0,0
bench_rvv_rgb2gray,VLSU-Only,1,0,40,16307,16297,8976,1.8156,12.90,1149,6126,48,31,1536,192,1344,512,2147,98,484,37,2631,135,15.04,96,96,480,32,200,200,0,36,36,0,0
bench_rvv_rgb2gray,AXI-Only,0,1,40,18207,18197,8976,2.0273,1.11,1435,8595,48,43,1536,1536,0,512,3491,98,484,37,3975,135,15.04,1440,96,480,32,200,200,0,36,22,14,0
bench_rvv_rgb2gray,Full 3-Tier,1,1,40,15311,15301,8976,1.7047,20.24,1113,5659,48,25,1536,192,1344,512,2147,98,484,37,2631,135,15.04,96,96,480,32,200,187,13,36,22,14,0
bench_rvv_sparse_gcs,Baseline,0,0,40,37481,37471,8528,4.3939,0.00,22654,22860,64,39,1536,1536,0,512,3203,386,388,133,3591,519,60.86,1152,384,384,128,578,578,0,132,132,0,0
bench_rvv_sparse_gcs,VLSU-Only,1,0,40,37374,37364,8528,4.3813,0.29,22454,22787,64,60,1536,768,768,512,2435,386,388,133,2823,519,60.86,384,384,384,128,578,578,0,132,132,0,0
bench_rvv_sparse_gcs,AXI-Only,0,1,40,35781,35771,8528,4.1945,4.75,23172,23378,64,39,1536,1536,0,512,3203,386,388,133,3591,519,60.86,1152,384,384,128,578,577,1,132,76,56,0
bench_rvv_sparse_gcs,Full 3-Tier,1,1,40,35148,35138,8528,4.1203,6.64,22526,22780,64,60,1536,768,768,512,2435,386,388,133,2823,519,60.86,384,384,384,128,578,565,13,132,76,56,0
bench_rvv_transpose,Baseline,0,0,40,34569,34559,17868,1.9341,0.00,3315,13614,32,29,1024,1024,0,1024,2947,129,900,133,3847,262,14.66,896,128,896,128,323,323,0,132,132,0,0
bench_rvv_transpose,VLSU-Only,1,0,40,34530,34520,17868,1.9319,0.11,3297,13584,32,32,1024,472,552,1024,2395,129,900,133,3295,262,14.66,344,128,896,128,323,323,0,132,132,0,0
bench_rvv_transpose,AXI-Only,0,1,40,32831,32821,17868,1.8369,5.29,3545,14096,32,28,1024,1024,0,1024,2947,129,900,133,3847,262,14.66,896,128,896,128,323,323,0,132,76,56,0
bench_rvv_transpose,Full 3-Tier,1,1,40,32768,32758,17868,1.8333,5.50,3502,14044,32,32,1024,471,553,1024,2394,129,900,133,3294,262,14.66,343,128,896,128,323,323,0,132,76,56,0
```

---

## 6. Verification & Fresh-Clone Setup

### 6.1 Submodule Patch Requirement (`hpdcache` Bufferable Attribute)

Reproducing the `AWCACHE = 4'b1111` AXI4 writeback burst-merging setup on a fresh clone of `feat/vlsu-axi-coalescer` requires the tracked submodule patch `verif/patches/hpdcache-bufferable-attribute.patch` (registered in `flows/repo_config/dependencies.yml`):

```bash
# Preferred (applies all dependency patches automatically):
./cook.py git-dependencies

# Or apply the hpdcache patch directly on a fresh submodule checkout:
git -C core/cache_subsystem/hpdcache apply ../../verif/patches/hpdcache-bufferable-attribute.patch
```

**Why it is required:** Upstream HPDcache carries only the `cacheable` bit into its AXI adapters. This patch propagates the `bufferable` PMA attribute across HPDcache's request/write-buffer interfaces so cacheable writebacks emit `AWCACHE = 4'b1111` (bufferable, cacheable, read/write allocate), enabling `axi_burst_merger` to legally coalesce adjacent writeback bursts.

### 6.2 32-Run VLSU Stress Suite (`S1–S8`) & RVV 1.0 Section 5.3 Fix

- **Harness & Golden Model (`verif/tb/vlsu_stress/`):** Standalone Verilator testbench (`tb_vlsu_stress_wrap.sv`, `tb_vlsu_stress.cpp`, `run_vlsu_stress.py`) checked bit-exactly against an independent pure-Python RVV 1.0 reference model (`rvv_golden_model.py`) over all 32 VRF registers (including tail elements) and full memory buffers with 64 B pre/post guard bytes (negative self-check verified).
- **Stress Matrix — 32 / 32 PASS (`S1–S8` × 4 seeds):** Zero-gap dependent vector sequences run under 4 deterministic randomized memory backpressure/latency seeds (`seed101_uni1to25_bp35`, `seed202_bimodal_bp50`, `seed303_inverted_bp40`, `seed404_bimodal_defcom`; 1–25 cycle variable latencies plus deferred CV-X-IF commit):
  - `S1` Unaligned memory aliasing + RMW chaining (`vse32` → overlapping `vle32` → `vmacc.vv`).
  - `S2` `LMUL=4` → `LMUL=2` sub-register overlap (`v4..v7` / `v6..v7`).
  - `S3` Tail-undisturbed (`tu`) preservation & `vl=0` invalid-address safety.
  - `S4` WAW race (slow negative odd-strided `vlse32` vs. fast `vmv.v.i`).
  - `S5` 64 B guard-byte & full-VRF state integrity.
  - `S6` Deep torture edge cases (segmented, indexed, strided, and unaligned mixes).
  - `S7` **RVV 1.0 Section 5.3 `vd == v0` Decode Fix:** Removed the non-compliant `(nregs == 1)` exemption in `core/vlsu/vpu_sequencer.sv` (`mask_overlap_ok`, `idx_mask_overlap_ok`, `valu_mask_ok`) so masked `vd == v0` loads and VALU ops (`vle32.v`/`vlse32.v`/`vadd.vv` with `v0.t`) are rejected with `cvxif_resp.issue_resp.accept == 0` (`ILLEGAL_INSTR`), leaving `v0` and memory untouched.
  - `S8` **Legal Zero-Gap `v0` Mask Hazards:** Verified mask WAR (`vle32`/`vlse32`/`vse32` masked → `vmv.v.i v0` and local 1-cycle `vmv.s.x v0`) and mask RAW (slow `vle32`/`vlse32` to `v0` → masked load/store/VALU), backed by a full live-mask scoreboard audit of `vpu_sequencer.sv`.
- **Full-CVA6 Regression Gate:** **20 / 20 PASS** across the 10-test CV-X-IF regression suite (`ENABLE_VLSU_COALESCE=0` and `1`), **0 Verilator `-Wall` warnings** in `core/vlsu/`, and **zero cycle regressions** on `bench_rvv_iaxpy` (`Full 3-Tier`: `15,124` cycles at `+dram_latency=0`, `35,925` cycles at `+dram_latency=40`).
