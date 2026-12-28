#!/usr/bin/env python3
# Copyright 2026
# SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
"""Render the measured tables of results directories (roi.csv, app.csv) as Markdown on stdout.

  summarize.py <dir>                              # Phase 4A layout: columns HEAD and 4A
  summarize.py 4A=<dir>:new 4B=<dir>:4b           # any two RTL versions, LABEL=<dir>:<rtl column>

Ara numbers are the reference targets supplied with the Phase 4A request, not measured here.
"""
import csv
import re
import sys
from collections import defaultdict
from pathlib import Path

LATS = (0, 20, 40, 80)
# region/program -> {lat: cycles}
ARA = {
    "micro_unit": {0: 1206}, "unit_e32": {0: 1206}, "unit_e32_off4": {0: 1940},
    "unit_e8_off1": {0: 5013}, "unit_e8_off3": {0: 5013},
    "mask_e32_100": {0: 1505}, "mask_e32_50": {0: 1505}, "mask_e32_12": {0: 1505}, "mask_e32_0": {0: 1505},
    "micro_strided_8B": {80: 73683}, "micro_gather_clustered": {80: 44098}, "scatter_clustered_512": {80: 40935},
    "vsse8_s2": {80: 40576}, "vsse8_s3": {80: 40576}, "vsse8_s8": {80: 40576},
    "reuse_8K_x8": {80: 49174}, "reuse_16K_x8": {80: 97302},
    "bench_rvv_iaxpy": {0: 1919}, "bench_rvv_transpose": {80: 83459}, "bench_rvv_rgb2gray": {80: 124539},
    "bench_rvv_spmv": {80: 209521},
}
ARA_TRAP = {"unit_e32_off1", "unit_e32_off2", "unit_e32_off3"}
SHORT = {"short_vl1_m1": 1, "short_vl2_m1": 2, "short_vl4_m1": 4, "short_vl8_m1": 8, "short_vl16_m1": 16,
         "short_vl16_m4": 16, "short_vl32_m2": 32, "short_vl64_m4": 64}


def load(cols, fn, key):
    d = defaultdict(dict)
    for label, path, rtl in cols:
        for r in csv.DictReader(open(Path(path) / fn)):
            if r["rtl"] == rtl:
                d[(r["mode"], r[key])][(label, int(r["lat"]))] = {k: int(v) for k, v in r.items() if v.isdigit()}
    return d


def table(head, rows):
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" + "---:|" * (len(head) - 1))
    for r in rows:
        print("| " + " | ".join(str(x) for x in r) + " |")
    print()


def num(d, k, f):
    return f"{d[k][f]:,}" if k in d and f in d[k] else "-"


def main():
    if "=" in sys.argv[1]:
        cols = [re.fullmatch(r"(\w+)=(.+):(\w+)", a).groups() for a in sys.argv[1:]]
    else:
        cols = [("HEAD", sys.argv[1], "head"), ("4A", sys.argv[1], "new")]
    labels = [c[0] for c in cols]
    roi, app = load(cols, "roi.csv", "region"), load(cols, "app.csv", "program")

    def ara(name, lat):
        if name in ARA_TRAP:
            return "trap" if lat == 0 else "-"
        v = ARA.get(name, {}).get(lat)
        return f"{v:,}" if v else "-"

    print("### Microbenchmarks: cycles to all stores visible (`mcycle_drained`), serial latency\n")
    head = ["Region"] + [f"{r} L{l}" for l in LATS for r in labels] + ["Ara L0", "Ara L80"]
    names = [n for (m, n) in roi if m == "serial" and n not in SHORT]
    table(head, [[f"`{n}`"] + [num(roi[("serial", n)], (r, l), "mcycle_drained") for l in LATS for r in labels]
                 + [ara(n, 0), ara(n, 80)] for n in names])

    print("### Microbenchmarks: `mcycle` to last vector retire / `vlsu_busy`, serial latency\n")
    table(head[:-2], [[f"`{n}`"] + [num(roi[("serial", n)], (r, l), "mcycle") + " / " + num(roi[("serial", n)], (r, l), "vlsu_busy")
                                   for l in LATS for r in labels] for n in names])

    print("### Short vectors: cycles per `vle32.v` + `vse32.v` iteration (`mcycle` / 64)\n")
    table(head[:-2], [[f"`{n}`"] + [f"{roi[('serial', n)][(r, l)]['mcycle'] / 64:.1f}" for l in LATS for r in labels]
                      for n in SHORT])
    print("Hockney fit t(n) = t0 + n / r_inf over those eight points, n = bytes read + written per iteration:\n")
    rows = []
    for l in LATS:
        for r in labels:
            x = [8 * v for v in SHORT.values()]
            y = [roi[("serial", n)][(r, l)]["mcycle"] / 64 for n in SHORT]
            mx, my = sum(x) / len(x), sum(y) / len(y)
            slope = sum((a - mx) * (b - my) for a, b in zip(x, y)) / sum((a - mx) ** 2 for a in x)
            t0 = my - slope * mx
            sse = sum((b - t0 - slope * a) ** 2 for a, b in zip(x, y))
            r2 = 1 - sse / sum((b - my) ** 2 for b in y)
            rows.append([f"{r} L{l}", f"{1 / slope:.2f}", f"{t0:.2f}", f"{t0 / slope:.1f} ({t0 / slope / 8:.2f})", f"{r2:.4f}"])
    rows.append(["Ara L0 (reference)", "8.00", "19.13", "153.0 (19.13)", "-"])
    table(["RTL", "r_inf (B/cycle)", "t0 (cycles)", "n_1/2 in B (in 64-bit words)", "R^2"], rows)

    print("### Ping-pong: cycles per iteration (`mcycle` / 64)\n")
    table(head[:-2], [[f"`{n}`"] + [f"{roi[('serial', n)][(r, l)]['mcycle'] / 64:.1f}" for l in LATS for r in labels]
                      for n in ("v2s_vl1", "v2s_vl16", "s2v_vl1", "s2v_vl16")])

    print("### Applications: whole-program cycles, serial latency\n")
    apps = [n for (m, n) in app if m == "serial"]
    table(head, [[f"`{n}`"] + [num(app[("serial", n)], (r, l), "cycles") for l in LATS for r in labels]
                 + [ara(n, 0), ara(n, 80)] for n in apps])
    print("### Applications: `vlsu_busy` cycles, serial latency\n")
    table(head[:-2], [[f"`{n}`"] + [num(app[("serial", n)], (r, l), "vlsu_busy_cycles") for l in LATS for r in labels]
                      for n in apps])

    print("### Serial against pipelined latency model\n")
    ph = ["Region / program"] + [f"{r} L{l} {m}" for l in (40, 80) for r in labels for m in ("ser.", "pipe.")]
    rows = []
    for d, ns, f in ((roi, names, "mcycle_drained"), (app, apps, "cycles")):
        rows += [[f"`{n}`"] + [num(d[(m, n)], (r, l), f) for l in (40, 80) for r in labels for m in ("serial", "pipelined")]
                 for n in ns]
    table(ph, rows)


if __name__ == "__main__":
    main()
