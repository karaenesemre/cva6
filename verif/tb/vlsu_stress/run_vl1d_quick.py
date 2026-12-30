#!/usr/bin/env python3
"""
Quick checks of the private vL1D: coherence C1-C12, replacement P1-P4 (1, 2, 4 and 8 ways), vl1d_wcb_core
alone and, in lockstep only, random traffic with a fixed seed. No mutants.

By default every bench but the standalone one also runs in lockstep with the adapter of LOCKSTEP_REF: one output bit that differs
in one cycle fails the run. After an intended change of the adapter's timing use --no-lockstep, or --ref
with a newer commit.
"""

from __future__ import annotations

import argparse
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import run_mutation_test as mut  # noqa: E402
import run_vlsu_stress as stress  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", default=stress.LOCKSTEP_REF, help="commit of the reference adapter (default: %(default)s)")
    ap.add_argument("--no-lockstep", action="store_true", help="run the benches without the reference adapter")
    ap.add_argument("-j", type=int, default=4, help="benches built and run at the same time")
    ap.add_argument("--timeout", type=int, default=120, help="seconds per simulation")
    a = ap.parse_args()

    out = stress.REPO_DIR / "build" / "vl1d_quick"
    out.mkdir(parents=True, exist_ok=True)
    extra = [] if a.no_lockstep else stress.lockstep_files(out, a.ref)

    def bench(item):
        name, cpp, ways = item
        t0 = time.time()
        if name == "core":
            ok, exe, log = mut.build_core_tb(mut.VLSU_SRC_DIR, out / "obj_core", 4, "-O1")
        else:
            ok, exe, log = mut.build_coherence_tb(mut.VLSU_SRC_DIR, out / f"obj_{name}", 4, cpp, ways, extra, "-O1")
        (out / f"{name}.build.log").write_text(log, encoding="utf-8")
        if not ok:
            errors = [ln for ln in log.splitlines() if "%Error" in ln or "error:" in ln]
            return name, False, "build failed: " + " | ".join(errors[:4]), 0.0
        ok, fail, log = mut.run_coherence_check(exe, a.timeout, name)
        (out / f"{name}.log").write_text(log, encoding="utf-8")
        steps = [ln for ln in log.splitlines() if "[vl1d_lockstep] 0 differences" in ln]
        if name == "core":
            steps = [ln for ln in log.splitlines() if "result=PASS" in ln]
            ok = ok and bool(steps)
        elif ok and extra and not steps:
            return name, False, "the lockstep checker did not report", time.time() - t0
        return name, ok, (steps[-1] if steps else "") if ok else fail["signature"], time.time() - t0

    items = [("coherence", "tb_vlsu_vl1d_coherence.cpp", 4)]
    items.append(("core", "tb_vl1d_wcb_core.cpp", 4))
    items += [(f"plru_w{w}", "tb_vlsu_vl1d_plru.cpp", w) for w in mut.PLRU_WAYS]
    if extra:
        items.append(("fuzz", "tb_vlsu_vl1d_fuzz.cpp", 4))
    failed = False
    with ThreadPoolExecutor(a.j) as pool:
        for name, ok, note, dt in pool.map(bench, items):
            failed |= not ok
            print(f"{name:<10} {'PASS' if ok else 'FAIL'}  {dt:5.1f}s  {note}", flush=True)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
