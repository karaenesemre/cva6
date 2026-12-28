# Phase 4A Report: `mem_req` Skid, Same-Cycle Store Release, and Ara-Matched Baseline

**Branch:** `exp/vlsu-portable-vl1d`, `MEM_BACKEND=1`, target `profile_perf64_cvxif_axi`
**HEAD:** `6c0fc28d0` (before the skid). **4A:** `9619f5716`. **Harness and benchmarks:** `e3ff106e9`.
**Raw data:** [`roi.csv`](../verif/tb/vlsu_bench/results/phase4a/roi.csv), [`app.csv`](../verif/tb/vlsu_bench/results/phase4a/app.csv)

## 1. Summary

- **The change is functionally clean.** All suites in section 3 pass.
- **It costs cycles, and its timing benefit is not measured yet.** At latency 0 it adds 6.7% on `micro_unit`, 6.6% on `thrash_mix` mode B, 2.8% on `spmv` and 1.4% on `iaxpy`. At latency 80 every application is within 0.7% of HEAD. Whether this pays off depends on the Vivado run in section 6.
- **Ara is about 2x faster on unit-stride streams without memory latency** (`micro_unit`: 1,206 against 2,496 cycles). We move roughly one element per cycle whatever its width, so e8 takes 10,075 cycles and e64 takes 1,375 for the same 8 KiB. This is the main target for Phase 4B.
- **We are far less sensitive to memory latency on irregular accesses.** At latency 80, `strided_8B` takes 7,231 cycles against Ara's 73,683, and clustered scatter 6,926 against 40,935.

## 2. What changed

| Change | File |
|---|---|
| 2-entry skid with registered `ready` at the adapter input (`REQ_SKID=1`) | `core/vlsu/vlsu_vl1d_axi_adapter.sv` |
| A store TID and its same-word block are released in the cycle the response arrives | `core/vlsu/vlsu_core.sv` |
| Assertions: FIFO order, payload stability, no spill without head | adapter |
| Assertion: store in skid implies `vlsu_st_pending` | testharness, stress and coherence wrappers |
| `+dram_latency_mode=pipelined`, `+dram_latency_roi=1`, region monitor | `corev_apu/tb/ariane_testharness.sv` |

The fallback of a third or fourth store TID was not used.

## 3. Verification

| Suite | Result |
|---|---|
| Stress S1-S12, 4 seeds, `vl1d_axi` and `direct`, assertions on | 48/48 and 48/48 |
| Coherence C1-C8 | 8/8 |
| `--neg-no-snoop` (must fail) | C1, C4 and C7 fail, as intended |
| `--neg-no-host-inval` (must fail) | C2, C5, C6 and C8 fail, as intended |
| Order-sync | pass |
| Mutation | 17/17 killed, including 3 new skid and store-release mutants |
| 10 SoC tests, latency 0, HEAD, 4A and shared HPDCache backend | 30/30 |
| 10 SoC tests, latency 40, 4A and shared HPDCache backend | 20/20 |
| Benchmark self-checks, all sweeps | 144/144 |

New directed cases:

- **C7:** two loads wait in a full skid while scalar stores snoop both lines. Both loads must miss and return the new data.
- **C8:** the WCB is drained while the skid is full of stores, first with direct requests and then with RVV stores under the same drain condition as `ariane.sv`.

With the skid, the random case C5 no longer detects `--neg-no-snoop`. C1, C4 and C7 do.

**Testbench hazard found during this work.** `ariane_tb` prints `*** SUCCESS *** (tohost = 0)` and exits 0 when SIGTERM or SIGINT stops it in the middle of a program. During these runs a sender outside the container terminated 16 simulations this way. All of them were discarded and repeated. `run_vlsu_bench.py` now rejects any run that retires fewer instructions than its peers, and every result here passed that check. Other scripts that rely on the `SUCCESS` line are still exposed.

## 4. Method

- **Regions.** `mcycle` runs to the last vector instruction's retirement. `mcycle_drained` runs until a scalar load has seen all stores drain. Our vector stores retire when the WCB accepts them, so `mcycle_drained` is the fairer figure against Ara.
- **Cold start.** Scalar stores rewrite every source line first, which invalidates it in the vL1D. A drain and fence follow. The code itself is warmed by one short call.
- **No VALU work** in the timed memory loops. The ping-pong loops need `vmv.s.x` or `vmv.x.s`.
- **Serial latency (default)** charges queued bursts one after another, like Ara's `+l2_lat`. **Pipelined latency** lets outstanding bursts overlap.
- **Latency scope.** For microbenchmarks the latency applies only inside timed regions, to shorten setup. Rerunning `vlsu_micro` and `vlsu_reuse_coherence` at latency 80 with the latency applied everywhere moved `mcycle_drained` by at most 1.3%, except `reuse_16K_x8` on 4A, which rose 2.2%. That working set exactly fills the 16 KiB vL1D, so it is probably sensitive to the replacement state left by setup; this was not confirmed. Treat HEAD/4A differences of 1-2% at nonzero latency as noise in microbenchmarks.
- **Continuity.** The application images match the Phase 3B ELFs byte for byte, and HEAD reproduces the earlier cycle counts exactly.

### Limits of the Ara comparison

- Ara figures are the targets supplied with the request. They were not re-measured.
- Application figures here cover the whole program, including setup and self-check. If the Ara figures cover only the kernel, they are not directly comparable. That matters most for `iaxpy` (1,919), where our `vlsu_busy` is 3,403.
- The request did not give the element count of `strided_8B` or the stride of `vsse8`. We use 512 loads plus 512 stores, and list the same `vsse8` target against strides 2, 3 and 8.
- `scatter_sparse_512` wraps its 148 B spacing at 16 KiB, because 512 x 148 B does not fit. All indices stay unique.
- The Hockney fit is a straight line over eight points. It fits well at latency 0 (R^2 = 1.0000) and poorly at 40 and 80, where the store path introduces a step at vl=16.

## 5. Results

### Microbenchmarks: cycles to all stores visible (`mcycle_drained`), serial latency

| Region | HEAD L0 | 4A L0 | HEAD L20 | 4A L20 | HEAD L40 | 4A L40 | HEAD L80 | 4A L80 | Ara L0 | Ara L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `micro_unit` | 2,340 | 2,496 | 2,691 | 2,708 | 3,751 | 3,768 | 6,524 | 6,492 | 1,206 | - |
| `micro_strided_8B` | 1,789 | 1,806 | 2,920 | 2,936 | 4,340 | 4,356 | 7,215 | 7,231 | - | 73,683 |
| `micro_strided_64B` | 9,793 | 9,795 | 23,453 | 23,485 | 42,773 | 42,805 | 81,413 | 81,445 | - | - |
| `micro_gather_clustered` | 1,761 | 1,900 | 2,567 | 2,598 | 3,934 | 3,966 | 6,692 | 6,724 | - | 44,098 |
| `micro_gather_sparse` | 3,992 | 4,096 | 9,711 | 9,750 | 16,430 | 16,469 | 29,870 | 29,909 | - | - |
| `reuse_8K_x8` | 17,777 | 17,933 | 19,022 | 19,293 | 21,659 | 21,903 | 26,939 | 27,183 | - | 49,174 |
| `reuse_16K_x8` | 35,488 | 36,285 | 37,953 | 38,409 | 43,150 | 43,579 | 53,550 | 53,979 | - | 97,302 |
| `v2s_vl1` | 1,906 | 1,970 | 4,526 | 4,590 | 7,146 | 7,210 | 12,386 | 12,450 | - | - |
| `v2s_vl16` | 3,629 | 3,693 | 6,249 | 6,313 | 8,869 | 8,933 | 14,149 | 14,212 | - | - |
| `s2v_vl1` | 1,777 | 1,841 | 4,397 | 4,461 | 7,017 | 7,081 | 12,257 | 12,321 | - | - |
| `s2v_vl16` | 2,221 | 2,285 | 4,849 | 4,913 | 7,489 | 7,553 | 12,769 | 12,833 | - | - |
| `scatter_clustered_512` | 1,798 | 1,846 | 2,727 | 2,743 | 4,110 | 4,126 | 6,910 | 6,926 | - | 40,935 |
| `scatter_sparse_512` | 5,950 | 6,058 | 11,465 | 11,497 | 21,825 | 21,857 | 42,545 | 42,577 | - | - |
| `vsse8_s2` | 1,545 | 1,521 | 1,585 | 1,609 | 1,641 | 1,656 | 2,119 | 2,133 | - | 40,576 |
| `vsse8_s3` | 1,482 | 1,458 | 1,547 | 1,569 | 1,639 | 1,655 | 2,323 | 2,326 | - | 40,576 |
| `vsse8_s8` | 1,365 | 1,341 | 1,809 | 1,833 | 2,755 | 2,757 | 5,394 | 5,396 | - | 40,576 |
| `vsse16_s4` | 1,489 | 1,506 | 1,825 | 1,841 | 2,217 | 2,233 | 3,080 | 3,095 | - | - |
| `vsse16_s8` | 1,264 | 1,280 | 1,691 | 1,681 | 2,764 | 2,766 | 5,401 | 5,403 | - | - |
| `vsse16_s64` | 5,350 | 5,352 | 10,369 | 10,371 | 20,669 | 20,671 | 41,269 | 41,271 | - | - |
| `unit_e8` | 10,046 | 10,075 | 10,138 | 10,165 | 10,323 | 10,352 | 10,838 | 10,855 | - | - |
| `unit_e16` | 4,891 | 4,933 | 5,146 | 5,181 | 5,380 | 5,360 | 6,997 | 6,990 | - | - |
| `unit_e32` | 2,352 | 2,509 | 2,763 | 2,780 | 3,851 | 3,867 | 6,648 | 6,664 | 1,206 | - |
| `unit_e64` | 1,391 | 1,375 | 2,361 | 2,377 | 3,721 | 3,737 | 6,441 | 6,457 | - | - |
| `unit_e32_off1` | 3,526 | 3,589 | 3,939 | 3,988 | 4,820 | 4,858 | 8,414 | 8,337 | trap | - |
| `unit_e32_off2` | 3,513 | 3,576 | 3,904 | 3,923 | 4,765 | 4,733 | 8,165 | 8,247 | trap | - |
| `unit_e32_off3` | 3,523 | 3,586 | 3,930 | 3,949 | 4,811 | 4,779 | 8,251 | 8,333 | trap | - |
| `unit_e32_off4` | 2,413 | 2,449 | 2,914 | 2,963 | 4,438 | 4,475 | 10,070 | 10,155 | 1,940 | - |
| `unit_e8_off1` | 10,003 | 10,036 | 10,051 | 10,083 | 10,186 | 10,218 | 11,000 | 11,081 | 5,013 | - |
| `unit_e8_off2` | 9,975 | 10,008 | 10,017 | 10,051 | 10,119 | 10,152 | 10,957 | 10,899 | - | - |
| `unit_e8_off3` | 10,000 | 10,033 | 10,082 | 10,116 | 10,193 | 10,225 | 10,938 | 10,972 | 5,013 | - |
| `unit_e8_off4` | 9,979 | 10,011 | 10,062 | 10,089 | 10,182 | 10,209 | 10,912 | 11,002 | - | - |
| `mask_e32_100` | 2,348 | 2,504 | 2,721 | 2,738 | 3,796 | 3,812 | 6,611 | 6,579 | 1,505 | - |
| `mask_e32_50` | 1,830 | 1,910 | 2,371 | 2,525 | 3,687 | 3,862 | 6,486 | 6,535 | 1,505 | - |
| `mask_e32_12` | 1,670 | 1,671 | 2,203 | 2,220 | 3,534 | 3,550 | 6,285 | 6,301 | 1,505 | - |
| `mask_e32_0` | 1,196 | 1,196 | 1,241 | 1,241 | 1,301 | 1,301 | 1,421 | 1,421 | 1,505 | - |

### Microbenchmarks: `mcycle` to last vector retire / `vlsu_busy`, serial latency

| Region | HEAD L0 | 4A L0 | HEAD L20 | 4A L20 | HEAD L40 | 4A L40 | HEAD L80 | 4A L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `micro_unit` | 2,316 / 2,301 | 2,472 / 2,442 | 2,647 / 2,632 | 2,664 / 2,649 | 3,644 / 3,629 | 3,661 / 3,646 | 6,291 / 6,231 | 6,260 / 6,201 |
| `micro_strided_8B` | 1,723 / 1,667 | 1,740 / 1,684 | 2,810 / 2,734 | 2,826 / 2,750 | 4,150 / 4,050 | 4,166 / 4,067 | 6,865 / 6,685 | 6,881 / 6,702 |
| `micro_strided_64B` | 9,744 / 9,692 | 9,746 / 9,694 | 23,367 / 23,295 | 23,399 / 23,327 | 42,607 / 42,515 | 42,639 / 42,547 | 81,087 / 80,955 | 81,119 / 80,987 |
| `micro_gather_clustered` | 1,735 / 1,684 | 1,874 / 1,823 | 2,518 / 2,471 | 2,550 / 2,503 | 3,850 / 3,803 | 3,882 / 3,835 | 6,528 / 6,452 | 6,560 / 6,485 |
| `micro_gather_sparse` | 3,963 / 3,911 | 4,067 / 4,015 | 9,661 / 9,589 | 9,701 / 9,629 | 16,321 / 16,229 | 16,361 / 16,269 | 29,641 / 29,509 | 29,681 / 29,549 |
| `reuse_8K_x8` | 17,766 / 17,721 | 17,922 / 17,877 | 19,013 / 18,948 | 19,258 / 19,192 | 21,613 / 21,528 | 21,858 / 21,772 | 26,813 / 26,688 | 27,058 / 26,932 |
| `reuse_16K_x8` | 35,476 / 35,433 | 36,273 / 36,167 | 37,943 / 37,879 | 38,373 / 38,310 | 43,103 / 43,019 | 43,533 / 43,450 | 53,423 / 53,299 | 53,853 / 53,730 |
| `v2s_vl1` | 1,886 / 192 | 1,950 / 256 | 4,466 / 192 | 4,530 / 256 | 7,046 / 192 | 7,110 / 256 | 12,206 / 192 | 12,270 / 256 |
| `v2s_vl16` | 3,616 / 1,664 | 3,680 / 1,728 | 6,216 / 1,664 | 6,280 / 1,728 | 8,816 / 1,664 | 8,880 / 1,728 | 14,056 / 1,664 | 14,119 / 1,728 |
| `s2v_vl1` | 1,757 / 1,408 | 1,821 / 1,472 | 4,337 / 3,968 | 4,401 / 4,032 | 6,917 / 6,528 | 6,981 / 6,592 | 12,077 / 11,648 | 12,141 / 11,712 |
| `s2v_vl16` | 2,200 / 1,856 | 2,264 / 1,920 | 4,788 / 4,424 | 4,852 / 4,488 | 7,388 / 7,004 | 7,452 / 7,068 | 12,588 / 12,164 | 12,652 / 12,228 |
| `scatter_clustered_512` | 1,774 / 1,728 | 1,822 / 1,776 | 2,658 / 2,612 | 2,675 / 2,629 | 3,981 / 3,931 | 3,998 / 3,949 | 6,661 / 6,571 | 6,678 / 6,589 |
| `scatter_sparse_512` | 5,905 / 5,854 | 6,013 / 5,962 | 11,380 / 11,309 | 11,412 / 11,341 | 21,660 / 21,569 | 21,692 / 21,601 | 42,220 / 42,089 | 42,252 / 42,121 |
| `vsse8_s2` | 1,512 / 1,472 | 1,488 / 1,448 | 1,532 / 1,472 | 1,556 / 1,496 | 1,557 / 1,477 | 1,572 / 1,492 | 1,950 / 1,830 | 1,965 / 1,845 |
| `vsse8_s3` | 1,444 / 1,408 | 1,420 / 1,384 | 1,465 / 1,409 | 1,488 / 1,432 | 1,483 / 1,407 | 1,499 / 1,423 | 1,998 / 1,882 | 2,000 / 1,884 |
| `vsse8_s8` | 1,310 / 1,270 | 1,286 / 1,246 | 1,724 / 1,664 | 1,748 / 1,688 | 2,590 / 2,510 | 2,592 / 2,512 | 5,069 / 4,949 | 5,071 / 4,951 |
| `vsse16_s4` | 1,443 / 1,391 | 1,460 / 1,408 | 1,744 / 1,672 | 1,760 / 1,688 | 2,104 / 2,012 | 2,120 / 2,028 | 2,848 / 2,688 | 2,864 / 2,705 |
| `vsse16_s8` | 1,191 / 1,135 | 1,208 / 1,152 | 1,580 / 1,504 | 1,596 / 1,520 | 2,596 / 2,500 | 2,598 / 2,502 | 5,076 / 4,940 | 5,078 / 4,942 |
| `vsse16_s64` | 5,302 / 5,246 | 5,304 / 5,248 | 10,284 / 10,208 | 10,286 / 10,210 | 20,504 / 20,408 | 20,506 / 20,410 | 40,944 / 40,808 | 40,946 / 40,810 |
| `unit_e8` | 10,022 / 9,985 | 10,051 / 10,014 | 10,094 / 10,016 | 10,121 / 10,044 | 10,259 / 10,142 | 10,288 / 10,171 | 10,734 / 10,536 | 10,751 / 10,553 |
| `unit_e16` | 4,863 / 4,832 | 4,905 / 4,875 | 5,098 / 5,068 | 5,133 / 5,103 | 5,312 / 5,281 | 5,292 / 5,262 | 6,827 / 6,811 | 6,821 / 6,806 |
| `unit_e32` | 2,324 / 2,302 | 2,481 / 2,443 | 2,715 / 2,652 | 2,732 / 2,669 | 3,745 / 3,642 | 3,762 / 3,659 | 6,414 / 6,216 | 6,431 / 6,233 |
| `unit_e64` | 1,349 / 1,332 | 1,334 / 1,317 | 2,297 / 2,249 | 2,313 / 2,266 | 3,617 / 3,549 | 3,633 / 3,566 | 6,257 / 6,149 | 6,273 / 6,166 |
| `unit_e32_off1` | 3,496 / 3,460 | 3,559 / 3,523 | 3,881 / 3,820 | 3,930 / 3,869 | 4,691 / 4,590 | 4,730 / 4,629 | 8,099 / 7,902 | 8,023 / 7,827 |
| `unit_e32_off2` | 3,483 / 3,460 | 3,546 / 3,523 | 3,846 / 3,838 | 3,865 / 3,857 | 4,636 / 4,628 | 4,605 / 4,597 | 7,850 / 7,827 | 7,933 / 7,909 |
| `unit_e32_off3` | 3,493 / 3,460 | 3,556 / 3,523 | 3,872 / 3,834 | 3,891 / 3,853 | 4,682 / 4,624 | 4,651 / 4,593 | 7,936 / 7,823 | 8,019 / 7,905 |
| `unit_e32_off4` | 2,382 / 2,360 | 2,418 / 2,396 | 2,844 / 2,782 | 2,892 / 2,830 | 4,278 / 4,160 | 4,316 / 4,199 | 9,803 / 9,605 | 9,888 / 9,690 |
| `unit_e8_off1` | 9,973 / 9,941 | 10,006 / 9,974 | 9,993 / 9,941 | 10,025 / 9,973 | 10,088 / 10,016 | 10,120 / 10,048 | 10,822 / 10,725 | 10,903 / 10,806 |
| `unit_e8_off2` | 9,947 / 9,924 | 9,980 / 9,957 | 9,961 / 9,938 | 9,995 / 9,972 | 10,023 / 10,000 | 10,056 / 10,033 | 10,781 / 10,773 | 10,723 / 10,715 |
| `unit_e8_off3` | 9,974 / 9,937 | 10,007 / 9,970 | 10,028 / 9,951 | 10,062 / 9,985 | 10,099 / 9,982 | 10,131 / 10,014 | 10,764 / 10,567 | 10,798 / 10,601 |
| `unit_e8_off4` | 9,954 / 9,921 | 9,986 / 9,953 | 10,009 / 9,956 | 10,036 / 9,983 | 10,089 / 10,016 | 10,116 / 10,043 | 10,739 / 10,626 | 10,829 / 10,716 |
| `mask_e32_100` | 2,320 / 2,301 | 2,476 / 2,442 | 2,673 / 2,634 | 2,690 / 2,651 | 3,690 / 3,631 | 3,707 / 3,648 | 6,377 / 6,233 | 6,346 / 6,203 |
| `mask_e32_50` | 1,780 / 1,761 | 1,861 / 1,842 | 2,276 / 2,237 | 2,431 / 2,391 | 3,514 / 3,439 | 3,689 / 3,614 | 6,153 / 6,038 | 6,203 / 6,088 |
| `mask_e32_12` | 1,635 / 1,616 | 1,635 / 1,616 | 2,126 / 2,072 | 2,142 / 2,088 | 3,401 / 3,326 | 3,417 / 3,342 | 6,041 / 5,926 | 6,057 / 5,942 |
| `mask_e32_0` | 1,186 / 1,166 | 1,186 / 1,166 | 1,206 / 1,166 | 1,206 / 1,166 | 1,226 / 1,166 | 1,226 / 1,166 | 1,266 / 1,166 | 1,266 / 1,166 |

### Short vectors: cycles per `vle32.v` + `vse32.v` iteration (`mcycle` / 64)

| Region | HEAD L0 | 4A L0 | HEAD L20 | 4A L20 | HEAD L40 | 4A L40 | HEAD L80 | 4A L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `short_vl1_m1` | 13.6 | 15.5 | 15.2 | 17.1 | 16.5 | 18.4 | 19.0 | 20.9 |
| `short_vl2_m1` | 15.5 | 17.5 | 16.3 | 18.3 | 17.2 | 19.2 | 19.1 | 21.1 |
| `short_vl4_m1` | 20.4 | 22.4 | 21.3 | 23.3 | 22.2 | 24.2 | 24.1 | 26.1 |
| `short_vl8_m1` | 30.4 | 32.4 | 31.2 | 33.2 | 32.2 | 34.2 | 34.0 | 36.0 |
| `short_vl16_m1` | 50.3 | 52.3 | 55.8 | 55.8 | 76.1 | 76.1 | 116.7 | 116.8 |
| `short_vl16_m4` | 50.3 | 52.3 | 55.7 | 55.8 | 76.0 | 76.1 | 116.7 | 116.7 |
| `short_vl32_m2` | 90.4 | 92.4 | 91.3 | 93.3 | 93.1 | 94.6 | 164.1 | 164.2 |
| `short_vl64_m4` | 170.4 | 172.4 | 171.7 | 173.7 | 173.5 | 175.5 | 324.4 | 324.5 |

Hockney fit t(n) = t0 + n / r_inf over those eight points, n = bytes read + written per iteration:

| RTL | r_inf (B/cycle) | t0 (cycles) | n_1/2 in B (in 64-bit words) | R^2 |
|---|---:|---:|---:|---:|
| HEAD L0 | 3.21 | 10.55 | 33.8 (4.23) | 1.0000 |
| 4A L0 | 3.21 | 12.53 | 40.2 (5.02) | 1.0000 |
| HEAD L20 | 3.21 | 12.76 | 40.9 (5.12) | 0.9986 |
| 4A L20 | 3.21 | 14.20 | 45.5 (5.69) | 0.9996 |
| HEAD L40 | 3.22 | 18.93 | 60.9 (7.62) | 0.9602 |
| 4A L40 | 3.22 | 20.35 | 65.5 (8.19) | 0.9661 |
| HEAD L80 | 1.63 | 14.33 | 23.3 (2.91) | 0.9782 |
| 4A L80 | 1.64 | 15.95 | 26.1 (3.27) | 0.9795 |
| Ara L0 (reference) | 8.00 | 19.13 | 153.0 (19.13) | - |

### Ping-pong: cycles per iteration (`mcycle` / 64)

| Region | HEAD L0 | 4A L0 | HEAD L20 | 4A L20 | HEAD L40 | 4A L40 | HEAD L80 | 4A L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `v2s_vl1` | 29.5 | 30.5 | 69.8 | 70.8 | 110.1 | 111.1 | 190.7 | 191.7 |
| `v2s_vl16` | 56.5 | 57.5 | 97.1 | 98.1 | 137.8 | 138.8 | 219.6 | 220.6 |
| `s2v_vl1` | 27.5 | 28.5 | 67.8 | 68.8 | 108.1 | 109.1 | 188.7 | 189.7 |
| `s2v_vl16` | 34.4 | 35.4 | 74.8 | 75.8 | 115.4 | 116.4 | 196.7 | 197.7 |

### Applications: whole-program cycles, serial latency

| Region | HEAD L0 | 4A L0 | HEAD L20 | 4A L20 | HEAD L40 | 4A L40 | HEAD L80 | 4A L80 | Ara L0 | Ara L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `bench_rvv_iaxpy` | 9,598 | 9,731 | 16,913 | 16,942 | 24,868 | 24,869 | 41,993 | 42,007 | 1,919 | - |
| `bench_rvv_rgb2gray` | 9,114 | 9,092 | 12,449 | 12,457 | 15,950 | 15,954 | 23,930 | 23,934 | - | 124,539 |
| `bench_rvv_sparse_gcs` | 13,788 | 13,817 | 27,001 | 26,825 | 44,245 | 43,959 | 78,874 | 78,380 | - | - |
| `bench_rvv_spmv` | 13,954 | 14,338 | 19,881 | 20,282 | 29,629 | 29,820 | 50,029 | 50,220 | - | 209,521 |
| `bench_rvv_thrash_mix_modeA` | 16,008 | 16,008 | 26,963 | 26,963 | 37,923 | 37,923 | 59,843 | 59,843 | - | - |
| `bench_rvv_thrash_mix_modeB` | 85,106 | 90,690 | 104,552 | 105,160 | 144,136 | 144,540 | 243,042 | 243,482 | - | - |
| `bench_rvv_transpose` | 17,644 | 17,677 | 24,222 | 24,252 | 30,928 | 30,960 | 44,181 | 44,211 | - | 83,459 |

### Applications: `vlsu_busy` cycles, serial latency

| Region | HEAD L0 | 4A L0 | HEAD L20 | 4A L20 | HEAD L40 | 4A L40 | HEAD L80 | 4A L80 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `bench_rvv_iaxpy` | 3,271 | 3,403 | 4,712 | 4,741 | 6,769 | 6,770 | 12,012 | 12,027 |
| `bench_rvv_rgb2gray` | 1,833 | 1,811 | 1,833 | 1,841 | 1,945 | 1,950 | 2,993 | 2,998 |
| `bench_rvv_sparse_gcs` | 4,161 | 4,160 | 7,587 | 7,422 | 13,772 | 13,502 | 26,279 | 25,797 |
| `bench_rvv_spmv` | 8,686 | 9,038 | 11,968 | 12,369 | 18,896 | 19,087 | 33,656 | 33,847 |
| `bench_rvv_thrash_mix_modeA` | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `bench_rvv_thrash_mix_modeB` | 68,616 | 73,560 | 76,900 | 77,516 | 105,034 | 105,449 | 179,064 | 179,508 |
| `bench_rvv_transpose` | 2,861 | 2,894 | 3,523 | 3,555 | 4,263 | 4,295 | 5,662 | 5,694 |

### Serial against pipelined latency model

| Region / program | HEAD L40 ser. | HEAD L40 pipe. | 4A L40 ser. | 4A L40 pipe. | HEAD L80 ser. | HEAD L80 pipe. | 4A L80 ser. | 4A L80 pipe. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `micro_unit` | 3,751 | 3,055 | 3,768 | 3,085 | 6,524 | 4,431 | 6,492 | 4,460 |
| `micro_strided_8B` | 4,340 | 3,009 | 4,356 | 3,042 | 7,215 | 4,403 | 7,231 | 4,435 |
| `micro_strided_64B` | 42,773 | 12,192 | 42,805 | 12,224 | 81,413 | 18,407 | 81,445 | 18,439 |
| `micro_gather_clustered` | 3,934 | 2,966 | 3,966 | 3,000 | 6,692 | 4,363 | 6,724 | 4,396 |
| `micro_gather_sparse` | 16,430 | 5,290 | 16,469 | 5,323 | 29,870 | 7,210 | 29,909 | 7,235 |
| `reuse_8K_x8` | 21,659 | 19,548 | 21,903 | 20,195 | 26,939 | 22,268 | 27,183 | 22,915 |
| `reuse_16K_x8` | 43,150 | 38,922 | 43,579 | 40,220 | 53,550 | 44,202 | 53,979 | 45,500 |
| `v2s_vl1` | 7,146 | 7,146 | 7,210 | 7,210 | 12,386 | 12,386 | 12,450 | 12,450 |
| `v2s_vl16` | 8,869 | 8,869 | 8,933 | 8,933 | 14,149 | 14,109 | 14,212 | 14,173 |
| `s2v_vl1` | 7,017 | 7,017 | 7,081 | 7,081 | 12,257 | 12,257 | 12,321 | 12,321 |
| `s2v_vl16` | 7,489 | 7,461 | 7,553 | 7,525 | 12,769 | 12,701 | 12,833 | 12,765 |
| `scatter_clustered_512` | 4,110 | 2,897 | 4,126 | 2,929 | 6,910 | 4,337 | 6,926 | 4,369 |
| `scatter_sparse_512` | 21,825 | 8,974 | 21,857 | 9,022 | 42,545 | 14,854 | 42,577 | 14,902 |
| `vsse8_s2` | 1,641 | 1,593 | 1,656 | 1,609 | 2,119 | 2,041 | 2,133 | 2,056 |
| `vsse8_s3` | 1,639 | 1,588 | 1,655 | 1,604 | 2,323 | 2,047 | 2,326 | 2,062 |
| `vsse8_s8` | 2,755 | 1,720 | 2,757 | 1,736 | 5,394 | 2,504 | 5,396 | 2,519 |
| `vsse16_s4` | 2,217 | 2,212 | 2,233 | 2,229 | 3,080 | 2,960 | 3,095 | 2,976 |
| `vsse16_s8` | 2,764 | 1,947 | 2,766 | 1,964 | 5,401 | 2,649 | 5,403 | 2,665 |
| `vsse16_s64` | 20,669 | 7,844 | 20,671 | 7,876 | 41,269 | 13,084 | 41,271 | 13,116 |
| `unit_e8` | 10,323 | 10,316 | 10,352 | 10,345 | 10,838 | 10,571 | 10,855 | 10,600 |
| `unit_e16` | 5,380 | 5,242 | 5,360 | 5,275 | 6,997 | 5,897 | 6,990 | 5,930 |
| `unit_e32` | 3,851 | 3,108 | 3,867 | 3,141 | 6,648 | 4,518 | 6,664 | 4,546 |
| `unit_e64` | 3,721 | 2,626 | 3,737 | 2,701 | 6,441 | 4,026 | 6,457 | 4,101 |
| `unit_e32_off1` | 4,820 | 4,329 | 4,858 | 4,333 | 8,414 | 5,220 | 8,337 | 5,243 |
| `unit_e32_off2` | 4,765 | 4,203 | 4,733 | 4,223 | 8,165 | 5,043 | 8,247 | 5,149 |
| `unit_e32_off3` | 4,811 | 4,284 | 4,779 | 4,289 | 8,251 | 5,136 | 8,333 | 5,155 |
| `unit_e32_off4` | 4,438 | 3,338 | 4,475 | 3,355 | 10,070 | 6,053 | 10,155 | 6,070 |
| `unit_e8_off1` | 10,186 | 10,159 | 10,218 | 10,190 | 11,000 | 10,399 | 11,081 | 10,432 |
| `unit_e8_off2` | 10,119 | 10,091 | 10,152 | 10,122 | 10,957 | 10,339 | 10,899 | 10,372 |
| `unit_e8_off3` | 10,193 | 10,166 | 10,225 | 10,197 | 10,938 | 10,420 | 10,972 | 10,453 |
| `unit_e8_off4` | 10,182 | 10,149 | 10,209 | 10,180 | 10,912 | 10,394 | 11,002 | 10,429 |
| `mask_e32_100` | 3,796 | 3,098 | 3,812 | 3,134 | 6,611 | 4,545 | 6,579 | 4,541 |
| `mask_e32_50` | 3,687 | 2,900 | 3,862 | 2,939 | 6,486 | 4,255 | 6,535 | 4,302 |
| `mask_e32_12` | 3,534 | 2,146 | 3,550 | 2,163 | 6,285 | 2,892 | 6,301 | 2,909 |
| `mask_e32_0` | 1,301 | 1,301 | 1,301 | 1,301 | 1,421 | 1,421 | 1,421 | 1,421 |
| `bench_rvv_iaxpy` | 24,868 | 22,971 | 24,869 | 23,065 | 41,993 | 37,197 | 42,007 | 37,287 |
| `bench_rvv_rgb2gray` | 15,950 | 15,743 | 15,954 | 15,744 | 23,930 | 22,639 | 23,934 | 22,639 |
| `bench_rvv_sparse_gcs` | 44,245 | 32,605 | 43,959 | 32,717 | 78,874 | 53,097 | 78,380 | 53,099 |
| `bench_rvv_spmv` | 29,629 | 25,389 | 29,820 | 25,709 | 50,029 | 39,149 | 50,220 | 39,469 |
| `bench_rvv_thrash_mix_modeA` | 37,923 | 37,888 | 37,923 | 37,888 | 59,843 | 59,768 | 59,843 | 59,768 |
| `bench_rvv_thrash_mix_modeB` | 144,136 | 125,828 | 144,540 | 126,781 | 243,042 | 186,797 | 243,482 | 187,748 |
| `bench_rvv_transpose` | 30,928 | 29,534 | 30,960 | 29,567 | 44,181 | 41,436 | 44,211 | 41,467 |

## 6. Vivado bundle (timing not yet measured)

`verif/synth_vivado_ooc/` is self-contained and its RTL matches `core/vlsu/`. It targets `xc7a100tcsg324-1` at 20.0 ns with `-flatten_hierarchy rebuilt`, and synthesizes `vlsu_subsys_ooc_top` and then standalone `vlsu_core`:

```powershell
vivado -mode batch -nojournal -nolog -source synth_ooc.tcl
```

Vivado is not available in this environment. The script was only dry-run with stubbed commands, and both tops were linted with Verilator. Check two things first:

1. `reports/summary.txt`: WNS and failing endpoints for each top.
2. `reports/vlsu_subsys_ooc_top/timing_skid_paths.rpt`: the group `adapter -> skid (mem_rsp store release -> mem_req)`. This is the path the same-cycle release adds. If it fails, the agreed fallback is a third or fourth store TID.

`core/Flist.cva6_synth` does not list `vlsu_vl1d_axi_adapter.sv` or `vlsu_axi_2to1_mux.sv`. That predates this work and does not affect the bundle.

## 7. Deferred to Phase 4B, Step 1

1. **vL1D hit throughput.** The adapter accepts one hit every two cycles because of the `!hit_rsp_valid_q` gate, which caps hits at 4 B/cycle. The `reuse_*` results show it: about 3.7 B/cycle with nearly every access hitting.
2. **64-bit unit-stride fast path.** `vlsu_core` expands about one element per cycle. Moving whole 64-bit words would remove the SEW dependence seen in `unit_e8` to `unit_e64`.

The two need to land together: a faster core would otherwise run into the hit limit.

## 8. Reproduce

```bash
verif/tb/vlsu_bench/build_sim.sh build/sim_new
# HEAD: a copy of this tree with core/vlsu from 6c0fc28d0
VFLAGS=-DVLSU_PRE_SKID_RTL <copy>/verif/tb/vlsu_bench/build_sim.sh build/sim_head
verif/tb/vlsu_bench/run_vlsu_bench.py --sim head=build/sim_head/Variane_testharness \
    --sim new=build/sim_new/Variane_testharness --out build/sweep -j 2
verif/tb/vlsu_bench/run_vlsu_bench.py --sim head=... --sim new=... --lat 40,80 --mode pipelined --out build/sweep_pipe -j 2
verif/tb/vlsu_bench/summarize.py verif/tb/vlsu_bench/results/phase4a
```
