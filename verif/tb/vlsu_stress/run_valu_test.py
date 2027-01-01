#!/usr/bin/env python3
# Copyright 2026
# SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
"""Unit test of vpu_valu against the behavioral VALU: random programs with and without VRF port stalls, for DLEN = 64
(the design) and 128 (shows that the datapath width is really a parameter). Takes less than a minute."""
import argparse
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

TB = Path(__file__).resolve().parent
REPO = TB.parents[2]
RTL = REPO / "core" / "vlsu"


def build(out: Path, dlen: int) -> Path:
    mdir = out / f"dlen{dlen}"
    mdir.mkdir(parents=True, exist_ok=True)
    pkg, n = re.subn(r"(localparam int unsigned DLEN\s*=\s*)\d+;", rf"\g<1>{dlen};", (RTL / "vpu_pkg.sv").read_text())
    assert n == 1, "DLEN not found in vpu_pkg.sv"
    (mdir / "vpu_pkg.sv").write_text(pkg)
    cmd = ["verilator", "--binary", "--timing", "--assert", "-j", "4", "-O3", "--Mdir", str(mdir), "--top-module", "tb_vpu_valu",
           "-Wno-fatal", "-Wno-WIDTH", "-Wno-BLKSEQ", "-CFLAGS", "-O1", str(mdir / "vpu_pkg.sv"), str(RTL / "vpu_mul64.sv"),
           str(RTL / "vpu_valu.sv"), str(TB / "vpu_valu_behav.sv"), str(TB / "tb_vpu_valu.sv")]
    r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    (mdir / "build.log").write_text(r.stdout)
    if r.returncode:
        sys.exit("\n".join(x for x in r.stdout.splitlines() if "%Error" in x or "error:" in x)[:3000])
    return mdir / "Vtb_vpu_valu"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=REPO / "build" / "valu_test")
    ap.add_argument("--ops", type=int, default=4000, help="ops per run")
    a = ap.parse_args()
    with ThreadPoolExecutor(4) as ex:
        exes = list(ex.map(lambda d: build(a.out, d), (64, 128)))
        runs = [(e, seed, stall) for e in exes for seed in (1, 2, 3) for stall in (0, 1)]
        res = list(ex.map(lambda r: subprocess.run(["timeout", "60", str(r[0]), f"+seed={r[1]}", f"+stall={r[2]}", f"+ops={a.ops}"],
                                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True), runs))
    ok = 0
    for r in res:
        good = r.returncode == 0 and "result=PASS" in r.stdout and "%Error" not in r.stdout
        ok += good
        print("\n".join(x for x in r.stdout.splitlines() if x.startswith(("[VALU_TEST]", "FAIL", "[")) and (not good or "VALU_TEST" in x))[:2500])
    print(f"VALU unit test: {ok}/{len(res)} runs passed")
    return 0 if ok == len(res) else 1


if __name__ == "__main__":
    sys.exit(main())
