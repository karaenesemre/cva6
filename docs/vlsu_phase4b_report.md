# Phase 4B Report: 1 Hit/Cycle vL1D and 64-bit Unit-Stride Fast Path

**Branch:** `exp/vlsu-portable-vl1d`, `MEM_BACKEND=1`, target `profile_perf64_cvxif_axi`
**4A:** `9619f5716`. **4B:** `8a3124106` (final RTL).
**Raw data:** [`roi.csv`](../verif/tb/vlsu_bench/results/phase4b/roi.csv), [`app.csv`](../verif/tb/vlsu_bench/results/phase4b/app.csv)

## 1. Summary

- **The latency 0 target is met.** `micro_unit` takes **1,350 cycles** (4A: 2,496; target: 1,400; Ara: 1,206). Step 5 was therefore skipped, see section 5.
- **Unit-stride speed no longer depends on element width or alignment.** For 4 KiB + 4 KiB at latency 0, `unit_e8` to `unit_e64` take 1,359-1,370 cycles and the misaligned variants 1,400-1,412. In 4A, `unit_e8` took 10,075.
- **Cached data is read almost twice as fast.** `reuse_8K_x8` drops from 17,933 to 9,695 cycles and `reuse_16K_x8` from 36,285 to 19,326.
- **Short vectors start faster.** The latency 0 fit gives t0 = 9.7 cycles (4A: 12.5) and r_inf = 8.05 B/cycle (4A: 3.21). The shared memory port carries at most 8 B/cycle, so read this as "at the limit".
- **Gains shrink as latency grows**, because memory then dominates. At serial latency 80 most applications are within 1% of 4A.
- **Two results are more than 2% slower than 4A** and were accepted: `micro_gather_clustered` at latency 20 (+3.2%, 82 cycles) and `vsse8_s3` at latency 80 (+2.6%, 60 cycles). The cause of the first is not known; it does not depend on the write buffer timeouts.
- **Timing is not verified.** The 4A subsystem already misses 50 MHz by 2.2 ns, and 4B adds logic near the critical store path. See section 7.

### Against 4A and Ara

Cycles, serial latency. "L" is the memory latency. Ara figures are the supplied targets, not measured here; the limits listed in the Phase 4A report still apply.

| Benchmark | 4A | 4B | Change | Ara |
|---|---:|---:|---:|---:|
| `micro_unit` L0 | 2,496 | 1,350 | -46% | 1,206 |
| `unit_e32` L0 | 2,509 | 1,370 | -45% | 1,206 |
| `unit_e8_off1` L0 | 10,036 | 1,409 | -86% | 5,013 |
| `unit_e32_off4` L0 | 2,449 | 1,412 | -42% | 1,940 |
| `unit_e32_off1` L0 | 3,589 | 1,411 | -61% | trap |
| `mask_e32_100` L0 | 2,504 | 1,367 | -45% | 1,505 |
| `mask_e32_50` L0 | 1,910 | 1,536 | -20% | 1,505 |
| `mask_e32_12` L0 | 1,671 | 1,278 | -24% | 1,505 |
| `mask_e32_0` L0 | 1,196 | 653 | -45% | 1,505 |
| `reuse_8K_x8` L80 | 27,183 | 19,381 | -29% | 49,174 |
| `reuse_16K_x8` L80 | 53,979 | 38,341 | -29% | 97,302 |
| `micro_strided_8B` L80 | 7,231 | 7,152 | -1% | 73,683 |
| `micro_gather_clustered` L80 | 6,724 | 6,802 | +1% | 44,098 |
| `scatter_clustered_512` L80 | 6,926 | 6,922 | 0% | 40,935 |
| `bench_rvv_iaxpy` L0 | 9,731 | 8,565 | -12% | 1,919 |
| `bench_rvv_transpose` L80 | 44,211 | 43,862 | -1% | 83,459 |
| `bench_rvv_rgb2gray` L80 | 23,934 | 23,958 | 0% | 124,539 |
| `bench_rvv_spmv` L80 | 50,220 | 49,836 | -1% | 209,521 |

Ara is still ahead on aligned unit-stride streams (by about 12-14%), slightly on `mask_e32_50`, and by about 4.5x on `iaxpy`.

## 2. What changed

| Step | Commit | Change |
|---|---|---|
| 1 | `a45ec9a0d` | The vL1D returns one hit per cycle: a new hit is accepted while the previous one is being consumed |
| 2 | `d0b2ec318` | Unit-stride, mask and whole-register loads move up to 8 bytes per cycle at any alignment |
| 3 | `37e650da5` | The same for stores, with a 64-bit residue register; write buffer flush thresholds |
| 4 | `8a3124106` | `VLSU_ST_TIDS` parameter, default 2 |
| 5 | - | Skipped, target met |

The fast path covers one-field, non-fault-only-first accesses. Segment, strided, indexed and fault-only-first accesses keep the element path.

**Corner cases checked on request**

- **`vstart` scaling:** `vs<n>r.v`, `vlm.v` and `vsm.v` count bytes, `vl<n>re<eew>.v` uses its encoded width. Covered by S15 and mutant M28.
- **Residue after skipped beats:** masked, misaligned stores with one or more empty beats, also across LMUL registers. Covered by S14, assertion `a_st_residue_sync` and mutant M20.

**Write buffer thresholds.** Faster stores exposed the 32-cycle idle flush: a half-filled line shared by two misaligned stores was flushed while the second still waited for its data, and was then written twice (`unit_e32_off1` to `off3` 8-10% slower than 4A at latency 80). A single longer timeout fixed that but held entries too long for sparse stores (`vsse16_s8` +18% at latency 20). The rule is now `WCB_IDLE_FLUSH_CYC = 96`, and `WCB_FULL_FLUSH_CYC = 8` while no entry is free. `vlsu_top` exposes both as `VL1D_WCB_IDLE_FLUSH` and `VL1D_WCB_FULL_FLUSH`.

**Store TIDs**, cycles at the final RTL:

| Benchmark | 2 (default) | 3 | 4 |
|---|---:|---:|---:|
| `micro_unit` L0 | 1,350 | 1,335 | 1,392 |
| `bench_rvv_iaxpy` L0 | 8,565 | 8,356 | 8,593 |
| `bench_rvv_thrash_mix` mode B L0 | 55,273 | 54,799 | 58,926 |
| `unit_e32_off1` L80 | 7,473 | 9,357 | 9,318 |
| `unit_e8_off2` L80 | 7,350 | 9,187 | 9,188 |

**Step 1 on its own** made `vsse8_*` 3.2-3.6% slower at latency 0. Step 2 removes this. It only matters when bisecting.

## 3. Verification

All on the final RTL unless noted.

| Suite | Result |
|---|---|
| Stress, 21 programs x 4 seeds, `vl1d_axi` and `direct`, assertions on | 84/84 and 84/84 |
| Stress with 3 store TIDs (`vl1d_axi`) and 4 (both backends) | 84/84 each |
| Coherence C1-C11 | 11/11 |
| `--neg-no-snoop` (must fail) | C1, C4, C7 and C9 fail, as intended |
| `--neg-no-host-inval` (must fail) | C2, C5, C6 and C8 fail, as intended |
| Order-sync | pass |
| Mutation | 29/29 killed, none survived; baseline passes |
| 10 SoC tests x latency 0 and 40 x vL1D and shared HPDCache backend | 40/40 |
| Benchmark self-checks, serial 0/20/40/80 and pipelined 40/80 | 72/72 |

New: stress programs S13-S21; coherence cases C9 (16 hits in 16 cycles, snoop at every offset), C10 (6,000 mixed requests with stalling responses) and C11 (flush timing); per-beat address and byte-enable checks on stores; 12 mutants (M18-M29).

The order-sync test now expects two store requests for 16 bytes instead of four. Its address, ordering and data checks are unchanged.

**Interrupted simulations.** Runs were again stopped from outside in the middle of a program, mostly while six simulators of up to 2.4 GB each ran on this 15 GB machine. The sender was not found. The retired-instruction guard in `run_vlsu_bench.py` stayed active and rejected them, and they were repeated. Run at most three simulators at once here.

## 4. Counter change: do not compare `vlsu_elem_req_cnt` with older reports

On the fast path `vlsu_elem_req_cnt` counts **beats of up to 8 bytes, not elements**, and `vlsu_store_req_cnt` counts store beats. Fewer "elements" and fewer "coalesced" requests mean the merging now happens before the queue, not that less work was done. `spmv` at latency 0:

| | elem_req | l1d_req | coalesced |
|---|---:|---:|---:|
| 4A | 6,144 | 3,072 | 3,072 |
| 4B | 4,096 | 3,072 | 1,024 |

`vlsu_l1d_req_cnt` keeps its meaning and is the one to compare.

## 5. Why Step 5 was skipped

It was to run only if `micro_unit` missed 1,400 cycles at latency 0. The result is 1,350.

What is left: `micro_unit` sends 1,024 requests over one shared port, so 1,024 cycles is a hard floor and 326 cycles are overhead. About 3 dead cycles between store instructions, estimated from the RTL and not measured, over 32 stores make up roughly **95 cycles**. Removing them could bring `micro_unit` to about 1,255.

## 6. Vivado bundle

`verif/synth_vivado_ooc/` is **synced**: its eight shared RTL files are identical to `core/vlsu/` at the 4B commit, and both wrapper tops pass the two write buffer thresholds. `vlsu_subsys_ooc_top`, `vlsu_ooc_top` and `vlsu_core` lint without errors in Verilator. 4B has not been synthesized.

## 7. Timing risks

4A synthesis results (Vivado 2023.1, `xc7a100tcsg324-1`, 20 ns, `vlsu_subsys_ooc_top`, after synthesis, not routed): **WNS -2.216 ns**, 4,522 of 38,431 endpoints failing, about 45 MHz; 20,105 LUTs, 16,570 flip-flops, 7.5 BRAM, 0 DSP, 0 latches.

| 4A path | Slack | Effect of 4B |
|---|---:|---|
| Load: stream select, address, check against older stores, pending counter (42 levels) | -2.216 ns | The mask and beat length logic sits mostly beside this chain |
| Store: select, address, check against older loads, `vlsu_st_addr_o` | -1.882 ns | One more mux after the address |
| Store: the same logic into the request skid (34 levels) | +1.805 ns | That mux, the residue select and a byte rotation. **Main risk** |
| Memory response to request (store release) | +7.411 ns | Not extended |
| Skid to cache and write buffer | +8.896 ns | Write buffer drain select gains one term |

- **Mask path (risk 1):** `v0` window select, byte expansion and zero check feed the beat valid in the same cycle.
- **Store aligner (risk 2):** register file read, word select, residue select, byte rotation, then the skid. With `MEM_BACKEND=0` there is no skid, so this chain reaches HPDCache directly. A `vlsu_core` report was not available.
- **Recommended next step:** a pipeline register between address generation and the ordering checks, for loads and stores. This addresses the violations that predate 4B. It may cost cycles and needs its own verification. If only the mask path fails, register the mask window one beat ahead.

## 8. Reproduce

```bash
verif/tb/vlsu_bench/build_sim.sh build/sim_4b
verif/tb/vlsu_bench/run_vlsu_bench.py --sim 4b=build/sim_4b/Variane_testharness --out build/sweep -j 3
verif/tb/vlsu_bench/run_vlsu_bench.py --sim 4b=... --lat 40,80 --mode pipelined --out build/sweep_pipe -j 3
verif/tb/vlsu_bench/summarize.py 4A=verif/tb/vlsu_bench/results/phase4a:new 4B=verif/tb/vlsu_bench/results/phase4b:4b
verif/tb/vlsu_stress/run_vlsu_stress.py --backend vl1d_axi [--st-tids 3]
verif/tb/vlsu_stress/run_mutation_test.py
```

## 9. Full results

### Microbenchmarks: cycles to all stores visible (`mcycle_drained`), serial latency

| Region | 4A L0 | 4B L0 | 4A L20 | 4B L20 | 4A L40 | 4B L40 | 4A L80 | 4B L80 | Ara L0 | Ara L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `micro_unit` | 2,496 | 1,350 | 2,708 | 2,418 | 3,768 | 3,791 | 6,492 | 6,591 | 1,206 | - |
| `micro_strided_8B` | 1,806 | 1,709 | 2,936 | 2,852 | 4,356 | 4,272 | 7,231 | 7,152 | - | 73,683 |
| `micro_strided_64B` | 9,795 | 9,795 | 23,485 | 23,605 | 42,805 | 42,925 | 81,445 | 81,565 | - | - |
| `micro_gather_clustered` | 1,900 | 1,560 | 2,598 | 2,680 | 3,966 | 4,042 | 6,724 | 6,802 | - | 44,098 |
| `micro_gather_sparse` | 4,096 | 3,746 | 9,750 | 9,842 | 16,469 | 16,562 | 29,909 | 30,002 | - | - |
| `reuse_8K_x8` | 17,933 | 9,695 | 19,293 | 11,461 | 21,903 | 14,101 | 27,183 | 19,381 | - | 49,174 |
| `reuse_16K_x8` | 36,285 | 19,326 | 38,409 | 22,741 | 43,579 | 27,941 | 53,979 | 38,341 | - | 97,302 |
| `v2s_vl1` | 1,970 | 1,970 | 4,590 | 4,590 | 7,210 | 7,210 | 12,450 | 12,450 | - | - |
| `v2s_vl16` | 3,693 | 2,669 | 6,313 | 5,289 | 8,933 | 7,924 | 14,212 | 13,204 | - | - |
| `s2v_vl1` | 1,841 | 1,841 | 4,461 | 4,461 | 7,081 | 7,081 | 12,321 | 12,321 | - | - |
| `s2v_vl16` | 2,285 | 2,285 | 4,913 | 4,913 | 7,553 | 7,553 | 12,833 | 12,833 | - | - |
| `scatter_clustered_512` | 1,846 | 1,523 | 2,743 | 2,743 | 4,126 | 4,123 | 6,926 | 6,922 | - | 40,935 |
| `scatter_sparse_512` | 6,058 | 5,973 | 11,497 | 11,437 | 21,857 | 21,797 | 42,577 | 42,517 | - | - |
| `vsse8_s2` | 1,521 | 1,182 | 1,609 | 1,389 | 1,656 | 1,609 | 2,133 | 2,112 | - | 40,576 |
| `vsse8_s3` | 1,458 | 1,113 | 1,569 | 1,357 | 1,655 | 1,615 | 2,326 | 2,386 | - | 40,576 |
| `vsse8_s8` | 1,341 | 968 | 1,833 | 1,473 | 2,757 | 2,744 | 5,396 | 5,384 | - | 40,576 |
| `vsse16_s4` | 1,506 | 1,268 | 1,841 | 1,672 | 2,233 | 2,104 | 3,095 | 3,007 | - | - |
| `vsse16_s8` | 1,280 | 1,200 | 1,681 | 1,554 | 2,766 | 2,747 | 5,403 | 5,384 | - | - |
| `vsse16_s64` | 5,352 | 5,397 | 10,371 | 10,371 | 20,671 | 20,671 | 41,271 | 41,271 | - | - |
| `unit_e8` | 10,075 | 1,366 | 10,165 | 2,446 | 10,352 | 3,839 | 10,855 | 6,679 | - | - |
| `unit_e16` | 4,933 | 1,359 | 5,181 | 2,398 | 5,360 | 3,771 | 6,990 | 6,571 | - | - |
| `unit_e32` | 2,509 | 1,370 | 2,780 | 2,425 | 3,867 | 3,818 | 6,664 | 6,658 | 1,206 | - |
| `unit_e64` | 1,375 | 1,360 | 2,377 | 2,377 | 3,737 | 3,737 | 6,457 | 6,457 | - | - |
| `unit_e32_off1` | 3,589 | 1,411 | 3,988 | 2,492 | 4,858 | 4,092 | 8,337 | 7,473 | trap | - |
| `unit_e32_off2` | 3,576 | 1,400 | 3,923 | 2,426 | 4,733 | 3,979 | 8,247 | 7,350 | trap | - |
| `unit_e32_off3` | 3,586 | 1,407 | 3,949 | 2,457 | 4,779 | 4,038 | 8,333 | 7,436 | trap | - |
| `unit_e32_off4` | 2,449 | 1,412 | 2,963 | 2,495 | 4,475 | 4,081 | 10,155 | 7,475 | 1,940 | - |
| `unit_e8_off1` | 10,036 | 1,409 | 10,083 | 2,460 | 10,218 | 4,049 | 11,081 | 7,391 | 5,013 | - |
| `unit_e8_off2` | 10,008 | 1,401 | 10,051 | 2,431 | 10,152 | 3,992 | 10,899 | 7,350 | - | - |
| `unit_e8_off3` | 10,033 | 1,406 | 10,116 | 2,452 | 10,225 | 4,025 | 10,972 | 7,436 | 5,013 | - |
| `unit_e8_off4` | 10,011 | 1,411 | 10,089 | 2,463 | 10,209 | 4,052 | 11,002 | 7,393 | - | - |
| `mask_e32_100` | 2,504 | 1,367 | 2,738 | 2,424 | 3,812 | 3,817 | 6,579 | 6,657 | 1,505 | - |
| `mask_e32_50` | 1,910 | 1,536 | 2,525 | 2,504 | 3,862 | 3,841 | 6,535 | 6,641 | 1,505 | - |
| `mask_e32_12` | 1,671 | 1,278 | 2,220 | 2,109 | 3,550 | 3,488 | 6,301 | 6,250 | 1,505 | - |
| `mask_e32_0` | 1,196 | 653 | 1,241 | 713 | 1,301 | 773 | 1,421 | 893 | 1,505 | - |

### Microbenchmarks: `mcycle` to last vector retire / `vlsu_busy`, serial latency

| Region | 4A L0 | 4B L0 | 4A L20 | 4B L20 | 4A L40 | 4B L40 | 4A L80 | 4B L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `micro_unit` | 2,472 / 2,442 | 1,320 / 1,305 | 2,664 / 2,649 | 2,329 / 2,299 | 3,661 / 3,646 | 3,642 / 3,591 | 6,260 / 6,201 | 6,322 / 6,231 |
| `micro_strided_8B` | 1,740 / 1,684 | 1,656 / 1,600 | 2,826 / 2,750 | 2,751 / 2,675 | 4,166 / 4,067 | 4,091 / 3,992 | 6,881 / 6,702 | 6,811 / 6,632 |
| `micro_strided_64B` | 9,746 / 9,694 | 9,746 / 9,694 | 23,399 / 23,327 | 23,519 / 23,447 | 42,639 / 42,547 | 42,759 / 42,667 | 81,119 / 80,987 | 81,239 / 81,107 |
| `micro_gather_clustered` | 1,874 / 1,823 | 1,529 / 1,478 | 2,550 / 2,503 | 2,620 / 2,573 | 3,882 / 3,835 | 3,942 / 3,875 | 6,560 / 6,485 | 6,622 / 6,515 |
| `micro_gather_sparse` | 4,067 / 4,015 | 3,708 / 3,656 | 9,701 / 9,629 | 9,762 / 9,690 | 16,361 / 16,269 | 16,422 / 16,330 | 29,681 / 29,549 | 29,742 / 29,610 |
| `reuse_8K_x8` | 17,922 / 17,877 | 9,685 / 9,609 | 19,258 / 19,192 | 11,421 / 11,355 | 21,858 / 21,772 | 14,021 / 13,935 | 27,058 / 26,932 | 19,221 / 19,095 |
| `reuse_16K_x8` | 36,273 / 36,167 | 19,315 / 19,209 | 38,373 / 38,310 | 22,700 / 22,637 | 43,533 / 43,450 | 27,860 / 27,777 | 53,853 / 53,730 | 38,180 / 38,057 |
| `v2s_vl1` | 1,950 / 256 | 1,950 / 256 | 4,530 / 256 | 4,530 / 256 | 7,110 / 256 | 7,110 / 256 | 12,270 / 256 | 12,270 / 256 |
| `v2s_vl16` | 3,680 / 1,728 | 2,656 / 704 | 6,280 / 1,728 | 5,256 / 704 | 8,880 / 1,728 | 7,871 / 704 | 14,119 / 1,728 | 13,111 / 704 |
| `s2v_vl1` | 1,821 / 1,472 | 1,821 / 1,472 | 4,401 / 4,032 | 4,401 / 4,032 | 6,981 / 6,592 | 6,981 / 6,592 | 12,141 / 11,712 | 12,141 / 11,712 |
| `s2v_vl16` | 2,264 / 1,920 | 2,264 / 1,920 | 4,852 / 4,488 | 4,852 / 4,488 | 7,452 / 7,068 | 7,452 / 7,068 | 12,652 / 12,228 | 12,652 / 12,228 |
| `scatter_clustered_512` | 1,822 / 1,776 | 1,499 / 1,453 | 2,675 / 2,629 | 2,675 / 2,629 | 3,998 / 3,949 | 3,995 / 3,946 | 6,678 / 6,589 | 6,674 / 6,585 |
| `scatter_sparse_512` | 6,013 / 5,962 | 5,928 / 5,877 | 11,412 / 11,341 | 11,352 / 11,281 | 21,692 / 21,601 | 21,632 / 21,541 | 42,252 / 42,121 | 42,192 / 42,061 |
| `vsse8_s2` | 1,488 / 1,448 | 1,136 / 1,096 | 1,556 / 1,496 | 1,316 / 1,256 | 1,572 / 1,492 | 1,496 / 1,416 | 1,965 / 1,845 | 1,856 / 1,736 |
| `vsse8_s3` | 1,420 / 1,384 | 1,068 / 1,032 | 1,488 / 1,432 | 1,264 / 1,208 | 1,499 / 1,423 | 1,464 / 1,388 | 2,000 / 1,884 | 2,064 / 1,948 |
| `vsse8_s8` | 1,286 / 1,246 | 913 / 873 | 1,748 / 1,688 | 1,388 / 1,328 | 2,592 / 2,512 | 2,579 / 2,499 | 5,071 / 4,951 | 5,059 / 4,939 |
| `vsse16_s4` | 1,460 / 1,408 | 1,222 / 1,170 | 1,760 / 1,688 | 1,587 / 1,515 | 2,120 / 2,028 | 1,940 / 1,848 | 2,864 / 2,705 | 2,687 / 2,528 |
| `vsse16_s8` | 1,208 / 1,152 | 1,144 / 1,088 | 1,596 / 1,520 | 1,452 / 1,376 | 2,598 / 2,502 | 2,579 / 2,483 | 5,078 / 4,942 | 5,059 / 4,923 |
| `vsse16_s64` | 5,304 / 5,248 | 5,349 / 5,293 | 10,286 / 10,210 | 10,286 / 10,210 | 20,506 / 20,410 | 20,506 / 20,410 | 40,946 / 40,810 | 40,946 / 40,810 |
| `unit_e8` | 10,051 / 10,014 | 1,333 / 1,310 | 10,121 / 10,044 | 2,356 / 2,279 | 10,288 / 10,171 | 3,689 / 3,551 | 10,751 / 10,553 | 6,409 / 6,151 |
| `unit_e16` | 4,905 / 4,875 | 1,322 / 1,307 | 5,133 / 5,103 | 2,329 / 2,299 | 5,292 / 5,262 | 3,642 / 3,591 | 6,821 / 6,806 | 6,322 / 6,231 |
| `unit_e32` | 2,481 / 2,443 | 1,333 / 1,310 | 2,732 / 2,669 | 2,356 / 2,279 | 3,762 / 3,659 | 3,689 / 3,551 | 6,431 / 6,233 | 6,409 / 6,151 |
| `unit_e64` | 1,334 / 1,317 | 1,319 / 1,303 | 2,313 / 2,266 | 2,313 / 2,266 | 3,633 / 3,566 | 3,633 / 3,566 | 6,273 / 6,166 | 6,273 / 6,166 |
| `unit_e32_off1` | 3,559 / 3,523 | 1,369 / 1,348 | 3,930 / 3,869 | 2,406 / 2,330 | 4,730 / 4,629 | 3,916 / 3,799 | 8,023 / 7,827 | 7,150 / 6,953 |
| `unit_e32_off2` | 3,546 / 3,523 | 1,359 / 1,351 | 3,865 / 3,857 | 2,345 / 2,321 | 4,605 / 4,597 | 3,816 / 3,792 | 7,933 / 7,909 | 7,027 / 7,003 |
| `unit_e32_off3` | 3,556 / 3,523 | 1,365 / 1,347 | 3,891 / 3,853 | 2,371 / 2,317 | 4,651 / 4,593 | 3,862 / 3,788 | 8,019 / 7,905 | 7,113 / 6,999 |
| `unit_e32_off4` | 2,418 / 2,396 | 1,370 / 1,348 | 2,892 / 2,830 | 2,407 / 2,330 | 4,316 / 4,199 | 3,917 / 3,799 | 9,888 / 9,690 | 7,151 / 6,953 |
| `unit_e8_off1` | 10,006 / 9,974 | 1,367 / 1,350 | 10,025 / 9,973 | 2,397 / 2,332 | 10,120 / 10,048 | 3,896 / 3,801 | 10,903 / 10,806 | 7,091 / 6,955 |
| `unit_e8_off2` | 9,980 / 9,957 | 1,359 / 1,351 | 9,995 / 9,972 | 2,345 / 2,321 | 10,056 / 10,033 | 3,816 / 3,792 | 10,723 / 10,715 | 7,027 / 7,003 |
| `unit_e8_off3` | 10,007 / 9,970 | 1,365 / 1,343 | 10,062 / 9,985 | 2,371 / 2,293 | 10,131 / 10,014 | 3,862 / 3,744 | 10,798 / 10,601 | 7,113 / 6,915 |
| `unit_e8_off4` | 9,986 / 9,953 | 1,368 / 1,350 | 10,036 / 9,983 | 2,399 / 2,332 | 10,116 / 10,043 | 3,898 / 3,801 | 10,829 / 10,716 | 7,093 / 6,955 |
| `mask_e32_100` | 2,476 / 2,442 | 1,330 / 1,310 | 2,690 / 2,651 | 2,355 / 2,301 | 3,707 / 3,648 | 3,688 / 3,593 | 6,346 / 6,203 | 6,408 / 6,233 |
| `mask_e32_50` | 1,861 / 1,842 | 1,480 / 1,461 | 2,431 / 2,391 | 2,399 / 2,344 | 3,689 / 3,614 | 3,653 / 3,578 | 6,203 / 6,088 | 6,293 / 6,178 |
| `mask_e32_12` | 1,635 / 1,616 | 1,228 / 1,209 | 2,142 / 2,088 | 2,022 / 1,967 | 3,417 / 3,342 | 3,341 / 3,266 | 6,057 / 5,942 | 5,981 / 5,866 |
| `mask_e32_0` | 1,186 / 1,166 | 642 / 622 | 1,206 / 1,166 | 662 / 622 | 1,226 / 1,166 | 682 / 622 | 1,266 / 1,166 | 722 / 622 |

### Short vectors: cycles per `vle32.v` + `vse32.v` iteration (`mcycle` / 64)

| Region | 4A L0 | 4B L0 | 4A L20 | 4B L20 | 4A L40 | 4B L40 | 4A L80 | 4B L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `short_vl1_m1` | 15.5 | 11.6 | 17.1 | 12.8 | 18.4 | 14.0 | 20.9 | 16.5 |
| `short_vl2_m1` | 17.5 | 11.5 | 18.3 | 12.4 | 19.2 | 13.3 | 21.1 | 15.2 |
| `short_vl4_m1` | 22.4 | 13.5 | 23.3 | 14.4 | 24.2 | 15.4 | 26.1 | 17.2 |
| `short_vl8_m1` | 32.4 | 17.5 | 33.2 | 18.3 | 34.2 | 19.3 | 36.0 | 21.2 |
| `short_vl16_m1` | 52.3 | 25.4 | 55.8 | 39.9 | 76.1 | 60.2 | 116.8 | 100.8 |
| `short_vl16_m4` | 52.3 | 25.4 | 55.8 | 39.8 | 76.1 | 60.1 | 116.7 | 100.7 |
| `short_vl32_m2` | 92.4 | 41.5 | 93.3 | 47.6 | 94.6 | 82.4 | 164.2 | 163.7 |
| `short_vl64_m4` | 172.4 | 73.5 | 173.7 | 82.1 | 175.5 | 162.7 | 324.5 | 324.0 |

Hockney fit t(n) = t0 + n / r_inf over those eight points, n = bytes read + written per iteration:

| RTL | r_inf (B/cycle) | t0 (cycles) | n_1/2 in B (in 64-bit words) | R^2 |
|---|---:|---:|---:|---:|
| 4A L0 | 3.21 | 12.53 | 40.2 (5.02) | 1.0000 |
| 4B L0 | 8.05 | 9.70 | 78.0 (9.76) | 0.9997 |
| 4A L20 | 3.21 | 14.20 | 45.5 (5.69) | 0.9996 |
| 4B L20 | 7.19 | 13.53 | 97.3 (12.16) | 0.9518 |
| 4A L40 | 3.22 | 20.35 | 65.5 (8.19) | 0.9661 |
| 4B L40 | 3.33 | 10.49 | 34.9 (4.37) | 0.9778 |
| 4A L80 | 1.64 | 15.95 | 26.1 (3.27) | 0.9795 |
| 4B L80 | 1.59 | 4.95 | 7.9 (0.98) | 0.9857 |
| Ara L0 (reference) | 8.00 | 19.13 | 153.0 (19.13) | - |

### Ping-pong: cycles per iteration (`mcycle` / 64)

| Region | 4A L0 | 4B L0 | 4A L20 | 4B L20 | 4A L40 | 4B L40 | 4A L80 | 4B L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `v2s_vl1` | 30.5 | 30.5 | 70.8 | 70.8 | 111.1 | 111.1 | 191.7 | 191.7 |
| `v2s_vl16` | 57.5 | 41.5 | 98.1 | 82.1 | 138.8 | 123.0 | 220.6 | 204.9 |
| `s2v_vl1` | 28.5 | 28.5 | 68.8 | 68.8 | 109.1 | 109.1 | 189.7 | 189.7 |
| `s2v_vl16` | 35.4 | 35.4 | 75.8 | 75.8 | 116.4 | 116.4 | 197.7 | 197.7 |

### Applications: whole-program cycles, serial latency

| Region | 4A L0 | 4B L0 | 4A L20 | 4B L20 | 4A L40 | 4B L40 | 4A L80 | 4B L80 | Ara L0 | Ara L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `bench_rvv_iaxpy` | 9,731 | 8,565 | 16,942 | 16,099 | 24,869 | 24,711 | 42,007 | 41,951 | 1,919 | - |
| `bench_rvv_rgb2gray` | 9,092 | 8,903 | 12,457 | 12,251 | 15,954 | 15,873 | 23,934 | 23,958 | - | 124,539 |
| `bench_rvv_sparse_gcs` | 13,817 | 13,514 | 26,825 | 26,812 | 43,959 | 43,943 | 78,380 | 78,385 | - | - |
| `bench_rvv_spmv` | 14,338 | 12,326 | 20,282 | 19,689 | 29,820 | 29,436 | 50,220 | 49,836 | - | 209,521 |
| `bench_rvv_thrash_mix_modeA` | 16,008 | 16,008 | 26,963 | 26,963 | 37,923 | 37,923 | 59,843 | 59,843 | - | - |
| `bench_rvv_thrash_mix_modeB` | 90,690 | 55,273 | 105,160 | 96,424 | 144,540 | 146,337 | 243,482 | 246,177 | - | - |
| `bench_rvv_transpose` | 17,677 | 16,296 | 24,252 | 22,903 | 30,960 | 29,603 | 44,211 | 43,862 | - | 83,459 |

### Applications: `vlsu_busy` cycles, serial latency

| Region | 4A L0 | 4B L0 | 4A L20 | 4B L20 | 4A L40 | 4B L40 | 4A L80 | 4B L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `bench_rvv_iaxpy` | 3,403 | 2,251 | 4,741 | 3,839 | 6,770 | 6,539 | 12,027 | 11,939 |
| `bench_rvv_rgb2gray` | 1,811 | 1,617 | 1,841 | 1,617 | 1,950 | 1,719 | 2,998 | 2,807 |
| `bench_rvv_sparse_gcs` | 4,160 | 3,837 | 7,422 | 7,410 | 13,502 | 13,481 | 25,797 | 25,802 |
| `bench_rvv_spmv` | 9,038 | 7,057 | 12,369 | 11,744 | 19,087 | 18,671 | 33,847 | 33,431 |
| `bench_rvv_thrash_mix_modeA` | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `bench_rvv_thrash_mix_modeB` | 73,560 | 38,924 | 77,516 | 66,806 | 105,449 | 105,227 | 179,508 | 182,107 |
| `bench_rvv_transpose` | 2,894 | 1,512 | 3,555 | 2,173 | 4,295 | 2,913 | 5,694 | 5,344 |

### Serial against pipelined latency model

| Region / program | 4A L40 ser. | 4A L40 pipe. | 4B L40 ser. | 4B L40 pipe. | 4A L80 ser. | 4A L80 pipe. | 4B L80 ser. | 4B L80 pipe. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `micro_unit` | 3,768 | 3,085 | 3,791 | 2,706 | 6,492 | 4,460 | 6,591 | 4,146 |
| `micro_strided_8B` | 4,356 | 3,042 | 4,272 | 2,958 | 7,231 | 4,435 | 7,152 | 4,360 |
| `micro_strided_64B` | 42,805 | 12,224 | 42,925 | 12,359 | 81,445 | 18,439 | 81,565 | 18,559 |
| `micro_gather_clustered` | 3,966 | 3,000 | 4,042 | 2,893 | 6,724 | 4,396 | 6,802 | 4,293 |
| `micro_gather_sparse` | 16,469 | 5,323 | 16,562 | 5,154 | 29,909 | 7,235 | 30,002 | 7,114 |
| `reuse_8K_x8` | 21,903 | 20,195 | 14,101 | 11,680 | 27,183 | 22,915 | 19,381 | 14,400 |
| `reuse_16K_x8` | 43,579 | 40,220 | 27,941 | 23,091 | 53,979 | 45,500 | 38,341 | 28,371 |
| `v2s_vl1` | 7,210 | 7,210 | 7,210 | 7,210 | 12,450 | 12,450 | 12,450 | 12,450 |
| `v2s_vl16` | 8,933 | 8,933 | 7,924 | 7,909 | 14,212 | 14,173 | 13,204 | 13,149 |
| `s2v_vl1` | 7,081 | 7,081 | 7,081 | 7,081 | 12,321 | 12,321 | 12,321 | 12,321 |
| `s2v_vl16` | 7,553 | 7,525 | 7,553 | 7,525 | 12,833 | 12,765 | 12,833 | 12,765 |
| `scatter_clustered_512` | 4,126 | 2,929 | 4,123 | 2,893 | 6,926 | 4,369 | 6,922 | 4,333 |
| `scatter_sparse_512` | 21,857 | 9,022 | 21,797 | 8,929 | 42,577 | 14,902 | 42,517 | 14,809 |
| `vsse8_s2` | 1,656 | 1,609 | 1,609 | 1,581 | 2,133 | 2,056 | 2,112 | 2,024 |
| `vsse8_s3` | 1,655 | 1,604 | 1,615 | 1,564 | 2,326 | 2,062 | 2,386 | 2,034 |
| `vsse8_s8` | 2,757 | 1,736 | 2,744 | 1,642 | 5,396 | 2,519 | 5,384 | 2,341 |
| `vsse16_s4` | 2,233 | 2,229 | 2,104 | 2,051 | 3,095 | 2,976 | 3,007 | 2,796 |
| `vsse16_s8` | 2,766 | 1,964 | 2,747 | 1,883 | 5,403 | 2,665 | 5,384 | 2,586 |
| `vsse16_s64` | 20,671 | 7,876 | 20,671 | 7,831 | 41,271 | 13,116 | 41,271 | 13,071 |
| `unit_e8` | 10,352 | 10,345 | 3,839 | 2,712 | 10,855 | 10,600 | 6,679 | 4,215 |
| `unit_e16` | 5,360 | 5,275 | 3,771 | 2,693 | 6,990 | 5,930 | 6,571 | 4,093 |
| `unit_e32` | 3,867 | 3,141 | 3,818 | 2,698 | 6,664 | 4,546 | 6,658 | 4,161 |
| `unit_e64` | 3,737 | 2,701 | 3,737 | 2,675 | 6,457 | 4,101 | 6,457 | 4,075 |
| `unit_e32_off1` | 4,858 | 4,333 | 4,092 | 2,714 | 8,337 | 5,243 | 7,473 | 4,233 |
| `unit_e32_off2` | 4,733 | 4,223 | 3,979 | 2,627 | 8,247 | 5,149 | 7,350 | 4,066 |
| `unit_e32_off3` | 4,779 | 4,289 | 4,038 | 2,672 | 8,333 | 5,155 | 7,436 | 4,151 |
| `unit_e32_off4` | 4,475 | 3,355 | 4,081 | 2,717 | 10,155 | 6,070 | 7,475 | 4,236 |
| `unit_e8_off1` | 10,218 | 10,190 | 4,049 | 2,671 | 11,081 | 10,432 | 7,391 | 4,150 |
| `unit_e8_off2` | 10,152 | 10,122 | 3,992 | 2,626 | 10,899 | 10,372 | 7,350 | 4,065 |
| `unit_e8_off3` | 10,225 | 10,197 | 4,025 | 2,673 | 10,972 | 10,453 | 7,436 | 4,152 |
| `unit_e8_off4` | 10,209 | 10,180 | 4,052 | 2,674 | 11,002 | 10,429 | 7,393 | 4,153 |
| `mask_e32_100` | 3,812 | 3,134 | 3,817 | 2,737 | 6,579 | 4,541 | 6,657 | 4,177 |
| `mask_e32_50` | 3,862 | 2,939 | 3,841 | 2,765 | 6,535 | 4,302 | 6,641 | 4,150 |
| `mask_e32_12` | 3,550 | 2,163 | 3,488 | 2,102 | 6,301 | 2,909 | 6,250 | 2,626 |
| `mask_e32_0` | 1,301 | 1,301 | 773 | 773 | 1,421 | 1,421 | 893 | 893 |
| `bench_rvv_iaxpy` | 24,869 | 23,065 | 24,711 | 22,030 | 42,007 | 37,287 | 41,951 | 35,440 |
| `bench_rvv_rgb2gray` | 15,954 | 15,744 | 15,873 | 15,555 | 23,934 | 22,639 | 23,958 | 22,630 |
| `bench_rvv_sparse_gcs` | 43,959 | 32,717 | 43,943 | 32,665 | 78,380 | 53,099 | 78,385 | 53,168 |
| `bench_rvv_spmv` | 29,820 | 25,709 | 29,436 | 25,321 | 50,220 | 39,469 | 49,836 | 39,081 |
| `bench_rvv_thrash_mix_modeA` | 37,923 | 37,888 | 37,923 | 37,888 | 59,843 | 59,768 | 59,843 | 59,768 |
| `bench_rvv_thrash_mix_modeB` | 144,540 | 126,781 | 146,337 | 114,611 | 243,482 | 187,748 | 246,177 | 175,615 |
| `bench_rvv_transpose` | 30,960 | 29,567 | 29,603 | 28,210 | 44,211 | 41,467 | 43,862 | 40,178 |

