#!/usr/bin/env python3
# Copyright 2026
# SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
"""Unit tests of the VPU datapath, less than a minute:
  - vpu_valu against the behavioral VALU: random programs with and without VRF port stalls, for DLEN = 64 (the design)
    and 128 (shows that the datapath width is really a parameter)
  - vpu_vrf against a plain array: random traffic with bank conflicts on all ports"""
import argparse
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

TB = Path(__file__).resolve().parent
REPO = TB.parents[2]
RTL = REPO / "core" / "vlsu"


def compile_tb(mdir: Path, top: str, src: list) -> Path:
    cmd = ["verilator", "--binary", "--timing", "--assert", "-j", "4", "-O3", "--Mdir", str(mdir), "--top-module", top,
           "-Wno-fatal", "-Wno-WIDTH", "-Wno-BLKSEQ", "-CFLAGS", "-O1", *map(str, src)]
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (mdir / "build.log").write_text(r.stdout)
    if r.returncode:
        sys.exit("\n".join(x for x in r.stdout.splitlines() if "%Error" in x or "error:" in x)[:3000])
    return mdir / f"V{top}"


def build(job) -> Path:
    mdir, dlen, rtl = job
    mdir.mkdir(parents=True, exist_ok=True)
    if not dlen:
        return compile_tb(mdir, "tb_vpu_vrf", [RTL / "vpu_pkg.sv", rtl / "vpu_vrf.sv", TB / "tb_vpu_vrf.sv"])
    pkg, n = re.subn(r"(localparam int unsigned DLEN\s*=\s*)\d+;", rf"\g<1>{dlen};", (RTL / "vpu_pkg.sv").read_text())
    assert n == 1, "DLEN not found in vpu_pkg.sv"
    (mdir / "vpu_pkg.sv").write_text(pkg)
    return compile_tb(mdir, "tb_vpu_valu", [mdir / "vpu_pkg.sv", RTL / "vpu_mul64.sv", rtl / "vpu_valu.sv",
                                            TB / "vpu_valu_behav.sv", TB / "tb_vpu_valu.sv"])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=REPO / "build" / "valu_test")
    ap.add_argument("--ops", type=int, default=4000, help="ops per run")
    ap.add_argument("--rtl", type=Path, default=RTL, help="directory with the vpu_valu.sv and vpu_vrf.sv to test")
    a = ap.parse_args()
    with ThreadPoolExecutor(4) as ex:
        e64, e128, vrf = ex.map(build, ((a.out / "dlen64", 64, a.rtl), (a.out / "dlen128", 128, a.rtl), (a.out / "vrf", 0, a.rtl)))
        runs = [("VALU", [e, f"+seed={seed}", f"+stall={stall}", f"+ops={a.ops}"]) for e in (e64, e128) for seed in (1, 2, 3) for stall in (0, 1)]
        runs += [("VRF", [vrf, f"+seed={seed}", f"+dense={dense}"]) for seed in (1, 2) for dense in (0, 1)]
        res = list(ex.map(lambda r: subprocess.run(["timeout", "60", *map(str, r[1])], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True), runs))
    ok = {"VALU": 0, "VRF": 0}
    for (unit, _), r in zip(runs, res):
        good = r.returncode == 0 and "result=PASS" in r.stdout and "%Error" not in r.stdout
        ok[unit] += good
        print("\n".join(x for x in r.stdout.splitlines() if x.startswith(("FAIL", "[")) and (not good or "_TEST]" in x))[:2500])
    for unit, n in ok.items():
        print(f"{unit} unit test: {n}/{sum(u == unit for u, _ in runs)} runs passed")
    return 0 if sum(ok.values()) == len(runs) else 1


if __name__ == "__main__":
    sys.exit(main())
