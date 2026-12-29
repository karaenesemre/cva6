# Memory Ordering Report: Scalar and Vector Accesses in the CVA6 + VLSU SoC

**Branch:** `exp/vlsu-portable-vl1d`, both backends (`MEM_BACKEND=0` shared HPDCache, `MEM_BACKEND=1` private vL1D), target `profile_perf64_cvxif_axi`
**Base:** Phase 4B, `8a3124106`. **Final RTL:** `94cf1f398`.

## 1. Summary

- Ara's `rv64uv` load/store tests failed on the Phase 4B SoC. The causes were ordering errors between the scalar core and the VLSU, not errors in the VLSU data path.
- Seven RTL bugs are fixed, each in its own commit. Two of them were found later, by random ordering programs.
- No fix uses a fixed delay or a condition on an instruction pattern, and scalar and vector traffic is not serialized as a whole.
- All test suites pass on both backends at latency 0 to 80. In the Ara tests only checks that need a longer vector register remain, plus one faulty check; Spike with the same vector length gives the same results.
- The `hpdcache` submodule is unchanged.

## 2. What changed

| Commit | Bug | Fix |
|---|---|---|
| `1c775b920` | Testbench: the DRAM latency model lost its read credits after the first AMO | Count the read beats of atomic writes |
| `a58193433` | An offloaded instruction was issued several times while a register field it does not read (rs1 or rs2) was pending | The CV-X-IF handshake is the issue |
| `c175789a2` (P1) | Instructions were committed at issue and never killed, so they survived a flush | Commit once no older instruction can flush; kill the others |
| `9b1ff39d7` (P2) | A vector store could overtake an older scalar store | Vector stores use the same gate as vector loads |
| `eb6495120` (P3) | A scalar store reached memory before older vector data in the write buffer (WCB) and was overwritten | A retired store or AMO waits while its line is in the WCB, until the AXI B response. Fences wait for an empty WCB |
| `c8f514370` (P4) | `vstart`, `vl`, `vtype` and `vlenb` were illegal CSRs | They are offloaded |
| `b28ed768f` | A result that arrived together with a rejected instruction was lost, the core hung | The result waits one cycle |
| `94cf1f398` | A scalar load that was withdrawn before its grant was still answered, and the response completed another instruction | The adapter aborts the withdrawn request |

**rs1 and rs2.** The issue-once bug existed in both register fields. T96 (`vs1`) and T97 (`vs2`) of `test_rvv_ordering` fail on the old RTL and pass on the new one, on both backends. One change covers all fields.

**Withdrawn load.** The HPDcache arbiter keeps a request it has seen and accepts it later. With the private vL1D, a scalar load starts to wait when a vector store is offloaded and withdrew its request in that window. The bug came with the private vL1D (`44a36e09c`).

**Deadlock.** Waiting for a WCB line flushes that line only and holds no other store. The coherence invalidations to HPDCache port 4 keep running (coherence scenario C12).

## 3. Verification

All on the final RTL.

| Suite | Result |
|---|---|
| SoC tests and random ordering programs, latency 0, 20, 40, 80, both backends | 192/192 |
| Stress, `vl1d_axi` and `direct` | 84/84 and 84/84 |
| Coherence C1-C12, order-sync | pass |
| `--neg-no-snoop`, `--neg-no-host-inval` (must fail) | fail, as intended |
| Unit mutants M1-M29, M35, M36 | 31/31 killed |
| SoC mutants M30-M34, M37 | 6/6 killed; the unmodified RTL passes |
| Ara `rv64uv` load/store, 23 programs, latency 0 | Both backends: 454 checks pass, 49 fail, identical to Spike with VLEN = 512 (see below) |
| Benchmark self-checks, latency 0, 20, 40, 80, both backends | 96/96 |

**Ara tests.** 454 checks pass and 49 fail on the RTL. The same programs give the same counts and the same first failing check in every one of the 23 programs on Spike with VLEN = 512. With VLEN = 1024 six checks fail on Spike, with VLEN = 2048 one. So 48 of the 49 assume a longer vector register. The last one (check 16 of `vle32`, disabled by Ara) stores 15 elements and compares 16. On Phase 4B (private vL1D), 385 checks passed, and `vle64` and `vse64` crashed. The simulator prints `FAILED` for these programs because their exit code holds the number of passed and failed checks.

New tests: `test_rvv_ordering`, `test_rvv_irq`, `test_rvv_csr`, `test_rvv_reject_collision`, random ordering programs (`gen_random_ordering.py`), coherence scenario C12, mutants M30-M37.

`run_soc_mutants.py` runs M30-M34 and M37 on the full SoC, `run_mutation_test.py` runs the others at unit level.

## 4. Performance against Phase 4B

Cycles of all regions and programs at serial latency 0, 20, 40 and 80. Raw data: [`roi.csv`](../verif/tb/vlsu_bench/results/ordering/roi.csv), [`app.csv`](../verif/tb/vlsu_bench/results/ordering/app.csv) (`shared_4b` is Phase 4B with the testbench fix; the Phase 4B data of the private vL1D is in `results/phase4b`).

| Backend | Values compared | More than 2% slower | Worst |
|---|---:|---:|---|
| Private vL1D | 372 | 0 | `transpose` L80, +0.82% |
| Shared HPDCache | 372 | 16, all `s2v` | `s2v_vl1` L0, +8.7% |

**Accepted slowdown:** `s2v` on the shared backend takes 64 cycles more (one per iteration): `s2v_vl1` 733 to 797 (+8.7%), `s2v_vl16` 1,176 to 1,240 (+5.4%) at latency 0. At latency 20 to 80 the loss is the same 64 cycles. It comes from P1: the vector instruction waits until the older scalar store can no longer fault. Avoiding it (P1b, speculative queue allocation) would add logic to the critical path of `vlsu_core` and was rejected.

## 5. Measuring the shared backend

The region monitor in `ariane_testharness.sv` exists only with the private vL1D. On a shared model the micro benchmarks therefore had no region times and, because the latency is applied inside the regions, no DRAM latency either. This was a limit of the test setup, not of the RTL. `run_vlsu_bench.py` now takes the region times from the instruction trace (all 172 regions match the monitor on the private model) and asks for `--full-latency`. Older latency 20-80 micro results of the shared backend are not valid.

Mode A of `thrash_mix` has no vector memory accesses. It takes 16,008 cycles before and after the changes.

## 6. Vivado bundle and timing

`verif/synth_vivado_ooc/` is synced with `core/vlsu/`. The new RTL has not been synthesized. The timing cuts stay deferred, and the conclusions of the Phase 4B report still apply.

## 7. How to run

```bash
python3 verif/tb/vlsu_bench/run_vlsu_bench.py --sim vl1d=<sim>/Variane_testharness --out build/tests --lat 0 --set tests,random --seeds 10
python3 verif/tb/vlsu_bench/run_soc_mutants.py            # M30-M34, M37
python3 verif/tb/vlsu_stress/run_mutation_test.py         # M1-M29, M35, M36
```
