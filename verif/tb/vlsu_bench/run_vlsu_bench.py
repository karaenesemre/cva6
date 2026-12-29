#!/usr/bin/env python3
# Copyright 2026
# SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
"""Compile and run the VLSU benchmarks on full-SoC Verilator models.

  build_sim.sh <mdir>                                   # once per RTL version
  run_vlsu_bench.py --sim head=<exe> --sim new=<exe> --out <dir>

Writes <out>/roi.csv (one row per timed region of the microbenchmarks) and <out>/app.csv
(whole-run counters of the application benchmarks). Exits non-zero if any run fails its
self-check, trips an RTL assertion, times out, or reports an unexpected set of regions.
"""
import argparse
import csv
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
CUSTOM = REPO / "verif/tests/custom"
SUITES = ["vlsu_micro", "vlsu_unit_sweep", "vlsu_short_vec", "vlsu_reuse_coherence", "vlsu_scatter_store"]
APPS = ["iaxpy", "rgb2gray", "sparse_gcs", "transpose", "spmv"]
TESTS = ["cva6_rvv_ls_basic", "cva6_rvv_ls_indexed_ff", "cva6_rvv_ls_segmented", "cva6_rvv_valu_basic",
         "cva6_rvv_valu_redsum", "cva6_vlsu_load_store", "cva6_vlsu_stream_write", "cva6_vlsu_strided_indexed",
         "cva6_vlsu_vld64", "test_rvv_coherence", "test_rvv_csr", "test_rvv_irq", "test_rvv_ordering",
         "test_rvv_reject_collision"]


def compile_elf(src: Path, elf: Path, defs=()):
    # The .S programs are built without RVC, like the Phase 3B ELFs, so their cycles stay comparable
    march = "rv64gv" if src.suffix == ".S" else "rv64gcv"
    cmd = ["riscv64-unknown-elf-gcc", f"-march={march}", "-mabi=lp64d", "-mcmodel=medany", "-O2", "-Wall",
           "-fno-tree-vectorize", "-fno-builtin", "-ffreestanding", "-nostdlib", "-nostartfiles", "-Wl,--no-warn-rwx-segments",
           f"-I{CUSTOM / 'env'}", f"-I{HERE}", *defs, "-T", str(REPO / "config/target/profile_perf64_cvxif_axi/link.ld"),
           str(CUSTOM / "common/crt.S"), str(src), "-o", str(elf)]
    subprocess.run(cmd, check=True)


def region_names(suite: str) -> dict:
    enum = re.search(r"enum \{(.*?)\};", (HERE / f"{suite}.c").read_text(), re.S).group(1)
    return {int(v): k for k, v in re.findall(r"(\w+)\s*=\s*(\d+)", enum)}


def tohost(elf: Path) -> str:
    out = subprocess.run(["riscv64-unknown-elf-nm", str(elf)], check=True, capture_output=True, text=True).stdout
    return re.search(r"^(\w+) \w tohost$", out, re.M).group(1)


def run(job):
    sim, exe, name, elf, lat, mode, roi, out = job
    d = out / "logs" / f"{sim}-{name}-L{lat}-{mode}"
    d.mkdir(parents=True, exist_ok=True)
    # The ELF comes first: ariane_tb stops option parsing there and forwards the plusargs
    cmd = ["nice", "-n", "10", exe, str(elf), "+tb_performance_mode", "+debug_disable=1", f"+elf_file={elf}",
           f"+tohost_addr={tohost(elf)}", "+time_out=50000000", f"+dram_latency={lat}", f"+dram_latency_mode={mode}",
           f"+dram_latency_roi={int(roi)}"]
    with open(d / "log", "w") as f:
        rc = subprocess.run(cmd, cwd=d, stdout=f, stderr=subprocess.STDOUT).returncode
    log = (d / "log").read_text()
    ok = rc == 0 and "*** SUCCESS ***" in log and "%Error" not in log
    return job, ok, log


def instret(log: str) -> int:
    m = re.search(r"\binstret=(\d+)", log)
    return int(m.group(1)) if m else 0


def regions_from_trace(trace: Path) -> list:
    """Region cycles from the commit trace. The testharness has its region monitor for the private
    backend only. The time between the csrr mcycle instructions of bench.h is what they read."""
    regions, csrr = [], []
    with open(trace) as f:
        for line in f:
            m = re.match(r"\s*(\d+) 0x[0-9a-f]+ \S+ \(0x([0-9a-f]{8})\)", line)
            if not m:
                continue
            cycle, insn = int(m[1]), int(m[2], 16)
            if insn & 0xFFFFF07F == 0xB0002073:  # csrr rd, mcycle
                csrr = csrr[-2:] + [cycle]
            elif insn & 0x7FFF == 0x3013 and insn >> 20 >= 1024 and len(csrr) == 3:
                regions.append({"id": (insn >> 20) - 1024, "mcycle": csrr[1] - csrr[0], "mcycle_drained": csrr[2] - csrr[0]})
    return regions


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="append", required=True, metavar="NAME=EXE")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--lat", default="0,20,40,80")
    ap.add_argument("--mode", default="serial", choices=["serial", "pipelined"])
    ap.add_argument("--set", default="micro,apps", help="comma list of micro, apps, tests, random")
    ap.add_argument("--seed", type=int, default=1, help="first seed of the random ordering programs")
    ap.add_argument("--seeds", type=int, default=10, help="number of random ordering programs")
    ap.add_argument("--only", default="", help="regex on program names")
    ap.add_argument("--full-latency", action="store_true",
                    help="apply the latency to setup and checks too, not only to the timed regions")
    ap.add_argument("-j", type=int, default=4)
    a = ap.parse_args()
    out = a.out.resolve()
    (out / "elf").mkdir(parents=True, exist_ok=True)

    progs = []  # (name, kind, elf)
    sets = a.set.split(",")
    if "micro" in sets:
        progs += [(s, "micro", HERE / f"{s}.c", ()) for s in SUITES]
    if "apps" in sets:
        progs += [(f"bench_rvv_{s}", "app", CUSTOM / f"cvxif/bench_rvv_{s}.S", ()) for s in APPS]
        progs += [(f"bench_rvv_thrash_mix_mode{'AB'[m]}", "app", CUSTOM / "cvxif/bench_rvv_thrash_mix.S",
                   (f"-DTHRASH_MODE={m}",)) for m in (0, 1)]
    if "tests" in sets:
        progs += [(s, "test", next((CUSTOM / "cvxif").glob(f"{s}.[cS]")), ()) for s in TESTS]
    if "random" in sets:
        # Even seeds run under timer interrupts
        for seed in range(a.seed, a.seed + a.seeds):
            src = out / "elf" / f"random_{seed}.c"
            subprocess.run([sys.executable, str(HERE / "gen_random_ordering.py"), "--seed", str(seed), "-o", str(src),
                            *(["--irq"] if seed % 2 == 0 else [])], check=True)
            progs.append((src.stem, "test", src, ()))
    progs = [p for p in progs if re.search(a.only, p[0])]
    kinds = {}
    for name, kind, src, defs in progs:
        compile_elf(src, out / "elf" / f"{name}.elf", defs)
        kinds[name] = kind

    sims = [s.split("=", 1) for s in a.sim]
    jobs = [(sn, str(Path(exe).resolve()), n, out / "elf" / f"{n}.elf", lat, a.mode,
             k == "micro" and not a.full_latency, out)
            for lat in sorted(map(int, a.lat.split(",")), reverse=True) for n, k in kinds.items() for sn, exe in sims]
    roi_rows, app_rows, bad = [], [], 0
    with ThreadPoolExecutor(a.j) as ex:
        results = list(ex.map(run, jobs))
    # ariane_tb also prints SUCCESS and exits 0 when SIGTERM/SIGINT stops it mid-program. The
    # programs are deterministic, so a truncated run shows up as a lower retired-instruction count.
    # (+-2: up to two instructions can retire in the final cycle.)
    full = {n: max([instret(lg) for j, _, lg in results if j[2] == n]) for n in kinds}
    alone = [n for n in kinds if sum(j[2] == n for j in jobs) < 2]
    if alone:
        print("note: only one run each, truncation cannot be detected for: " + ", ".join(alone))
    if results:
        for job, ok, log in results:
            sim, _, name, _, lat, mode, _, _ = job
            if instret(log) < full[name] - 2:
                ok = False
                print(f"TRUNCATED {sim} {name} lat={lat} mode={mode}: instret {instret(log)} of {full[name]}")
            if kinds[name] == "micro":
                names = region_names(name)
                got = [dict(re.findall(r"(\w+)=(\d+)", ln)) for ln in re.findall(r"^\[roi\].*$", log, re.M)]
                if not got:
                    got = regions_from_trace(out / "logs" / f"{sim}-{name}-L{lat}-{mode}" / "trace_hart_0.dasm")
                    if lat and not a.full_latency:
                        ok = False
                        print("no region monitor in this simulator: the latency was not applied, use --full-latency")
                if sorted(int(g["id"]) for g in got) != sorted(names):
                    ok = False
                for g in got:
                    rid = int(g.pop("id"))
                    ok &= 0 < int(g["mcycle"]) < int(g["mcycle_drained"])
                    roi_rows.append({"rtl": sim, "lat": lat, "mode": mode, "suite": name, "region": names.get(rid, rid), **g})
            else:
                c = dict(re.findall(r"\b(rd_hit|rd_miss|rd_merge|wcb_flush|vlsu_busy_cycles|instret|mst_ar|mst_aw)=(\d+)", log))
                m = re.search(r"\[perf_cpi\] cycles=(\d+)", log)
                app_rows.append({"rtl": sim, "lat": lat, "mode": mode, "program": name, "pass": int(ok),
                                 "cycles": m.group(1) if m else "", **c})
            bad += not ok
            if not ok:
                print(f"FAIL {sim} {name} lat={lat} mode={mode}: see {out / 'logs'}", flush=True)
    for fn, rows in (("roi.csv", roi_rows), ("app.csv", app_rows)):
        if rows:
            rows.sort(key=lambda r: (r.get("suite", r.get("program")), r["lat"], r["rtl"]))
            with open(out / fn, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)), restval="", lineterminator="\n")
                w.writeheader()
                w.writerows(rows)
    print(f"{len(jobs) - bad}/{len(jobs)} runs passed; results in {out}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
