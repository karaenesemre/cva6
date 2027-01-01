#!/usr/bin/env python3
"""
Quick checks of the private vL1D: coherence C1-C13, replacement P1-P4 (1, 2, 4 and 8 ways), vl1d_wcb_core
alone, and random traffic at the AXI4 port with a fixed seed. No mutants. *_pf: the same bench with PREFETCH=1.

The rules in vl1d_sva.sv are bound in every bench. The random traffic is repeated with spoiled read data, write
data and snoops; each of these runs has to fail, which shows that its checks work.

By default every bench but the standalone one and *_pf also runs in lockstep with the adapter of LOCKSTEP_REF: one output
bit that differs in one cycle fails the run. After an intended change of the adapter's timing use --no-lockstep,
or --ref with a newer commit; all other checks stay on.
"""

from __future__ import annotations

import argparse
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
SVA = SCRIPT_DIR / "vl1d_sva.sv"
# What the random traffic can be told to spoil, and the message that must follow
SPOILED = {"rdata": "returned stale or wrong data", "wdata": "is not the merge of the accepted stores",
           "snoop": "returned stale or wrong data"}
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
    lockstep = [] if a.no_lockstep else stress.lockstep_files(out, a.ref)

    def bench(item):
        name, cpp, ways = item
        t0 = time.time()
        prefetch = name.endswith("_pf")
        ref = [] if prefetch or name == "core" else lockstep  # the reference has no prefetcher
        if name.startswith("core"):
            ok, exe, log = mut.build_core_tb(mut.VLSU_SRC_DIR, out / f"obj_{name}", 4, "-O1", [SVA], prefetch)
        else:
            ok, exe, log = mut.build_coherence_tb(mut.VLSU_SRC_DIR, out / f"obj_{name}", 4, cpp, ways, [SVA, *ref], "-O1", prefetch)
        (out / f"{name}.build.log").write_text(log, encoding="utf-8")
        if not ok:
            errors = [ln for ln in log.splitlines() if "%Error" in ln or "error:" in ln]
            return name, False, "build failed: " + " | ".join(errors[:4]), 0.0
        ok, fail, log = mut.run_coherence_check(exe, a.timeout, name)
        (out / f"{name}.log").write_text(log, encoding="utf-8")
        if not ok:
            return name, False, fail["signature"], time.time() - t0
        # A checker that was not bound says nothing
        for tag in ["[vl1d_sva]"] + (["[vl1d_lockstep] 0 differences"] if ref else []):
            if tag not in log:
                return name, False, f"{tag} did not report", time.time() - t0
        note = ([""] + [ln for ln in log.splitlines() if any(m in ln for m in ("[vl1d_lockstep] 0 differences", "result=PASS", "Result: "))])[-1]
        if name.startswith("fuzz"):
            for what, message in SPOILED.items():
                passed, _, log = mut.run_coherence_check(exe, a.timeout, name, [f"corrupt={what}"])
                (out / f"{name}_{what}.log").write_text(log, encoding="utf-8")
                if passed or message not in log:
                    return name, False, f"spoiled {what} was not noticed", time.time() - t0
            note += "; spoiled " + ", ".join(SPOILED) + " noticed"
        return name, True, note, time.time() - t0

    items = [(name, "tb_vlsu_vl1d_coherence.cpp", 4) for name in ("coherence", "coherence_pf")]
    items += [(name, "tb_vl1d_wcb_core.cpp", 4) for name in ("core", "core_pf")]
    items += [(f"plru_w{w}", "tb_vlsu_vl1d_plru.cpp", w) for w in mut.PLRU_WAYS]
    items += [(name, "tb_vlsu_vl1d_fuzz.cpp", 4) for name in ("fuzz", "fuzz_pf")]
    failed = False
    with ThreadPoolExecutor(a.j) as pool:
        for name, ok, note, dt in pool.map(bench, items):
            failed |= not ok
            print(f"{name:<12} {'PASS' if ok else 'FAIL'}  {dt:5.1f}s  {note}", flush=True)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
