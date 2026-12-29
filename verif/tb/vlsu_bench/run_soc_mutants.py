#!/usr/bin/env python3
"""
Mutation test of the commit/kill logic between the scoreboard and the coprocessor (CV-X-IF), and of
the abort of withdrawn scalar loads.

The logic needs a real pipeline around it, so every mutant is a full-SoC model. No file of the
repository is modified: the RTL is copied to build/vlsu_soc_mutants/src, the mutants are built there one
after another in one Verilator directory (only the changed parts are compiled again) and run the
self-checking ordering, interrupt and random programs. The unmodified RTL must pass all of them first.

A mutant counts as killed if a program returns an error, an assertion fires or the program hangs.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))
from run_vlsu_bench import CUSTOM, compile_elf, tohost  # noqa: E402

DRIVER = "core/cvxif_issue_register_commit_if_driver.sv"
ADAPTER = "core/cache_subsystem/cva6_hpdcache_if_adapter.sv"
UNSAFE = "        // Can fault until it has written back\n"
LOAD = "        ariane_pkg::LOAD:  sb_unsafe[i] = !sb_entry_i[i].valid;\n"
MUTANTS = {  # name: (description, old text, new text)
    "M30_commit_at_issue": ("Every instruction is committed with its issue handshake",
                            "(pend_cnt_q == '0) && !(|sb_unsafe);", "(pend_cnt_q == '0);"),
    "M31_no_kill_on_flush": ("A flush does not kill the waiting instructions",
                             "assign kill_d = (kill_q || flush_sb_i) && (pend_cnt_d != '0);", "assign kill_d = 1'b0;"),
    "M32_store_safe_in_buffer": ("A scalar store is safe once it is in the store buffer, not once it retires",
                                 UNSAFE, "        ariane_pkg::STORE: sb_unsafe[i] = !sb_entry_i[i].valid;\n" + UNSAFE),
    "M33_load_safe_at_issue": ("A scalar load is safe although it can still fault", LOAD,
                               "        ariane_pkg::LOAD:  sb_unsafe[i] = 1'b0;\n"),
    "M34_wait_for_younger": ("The wait mask also collects instructions that are younger",
                             "pend_wait_d[e] = pend_wait_q[e] & sb_unsafe;", "pend_wait_d[e] = sb_unsafe;"),
    "M37_withdrawn_load": ("A load request withdrawn before its grant is not aborted",
                           "ypb_load_req_i.kill_req || withdrawn_q;", "ypb_load_req_i.kill_req;"),
}


def build(src: Path, mdir: Path, backend: str) -> Path:
    env = {"SPIKE": str(REPO / "build/spike_install"), **os.environ}
    r = subprocess.run(["bash", str(src / "verif/tb/vlsu_bench/build_sim.sh"), str(mdir), backend],
                       capture_output=True, text=True, env=env)
    if r.returncode:
        sys.exit(f"build failed:\n{r.stdout}{r.stderr}")
    return mdir / "Variane_testharness"


def run(exe: Path, elf: Path, lat: int, timeout: int, cwd: Path) -> str:
    """'' if the program passes, else the reason"""
    cwd.mkdir(parents=True, exist_ok=True)
    cmd = ["nice", "-n", "10", str(exe), str(elf), "+tb_performance_mode", "+debug_disable=1", f"+elf_file={elf}",
           f"+tohost_addr={tohost(elf)}", "+time_out=50000000", f"+dram_latency={lat}", "+dram_latency_mode=serial",
           "+dram_latency_roi=0"]
    try:
        with open(cwd / "log", "w") as f:
            rc = subprocess.run(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, timeout=timeout).returncode
    except subprocess.TimeoutExpired:
        return f"hang (> {timeout} s)"
    log = (cwd / "log").read_text(errors="replace")
    m = re.search(r"Assertion failed in \S*?([\w.]+): *(.*)|%Error: (.*)", log)
    if m:
        return "assertion: " + (m[2] or m[3] or m[1]).strip()[:80]
    return "" if rc == 0 and "*** SUCCESS ***" in log else f"exit code {rc}"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", default="vl1d", choices=["vl1d", "shared"])
    ap.add_argument("--only", default="", help="regex on mutant names")
    ap.add_argument("--timeout", type=int, default=240, help="seconds per program")
    a = ap.parse_args()
    out = REPO / "build/vlsu_soc_mutants"
    src, mdir = out / "src", out / f"obj_{a.backend}"
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run(["rsync", "-a", "--delete", "--exclude=.git", "--exclude=/build", f"{REPO}/", f"{src}/"], check=True)

    progs = []
    for name in ("test_rvv_ordering", "test_rvv_irq"):
        compile_elf(CUSTOM / f"cvxif/{name}.c", out / f"{name}.elf")
        progs.append(out / f"{name}.elf")
    subprocess.run([sys.executable, str(HERE / "gen_random_ordering.py"), "--seed", "1", "--irq",
                    "-o", str(out / "random.c")], check=True)
    compile_elf(out / "random.c", out / "random.elf")
    progs.append(out / "random.elf")

    golden = {f: (src / f).read_text() for f in (DRIVER, ADAPTER)}
    survivors = 0
    for name, (desc, old, new) in [("baseline", ("unmodified RTL", "", "")), *MUTANTS.items()]:
        if name != "baseline" and not re.search(a.only, name):
            continue
        hits = [f for f in golden if old and golden[f].count(old) == 1]
        assert name == "baseline" or len(hits) == 1, name
        for f, text in golden.items():
            changed = text.replace(old, new) if f in hits else text
            if (src / f).read_text() != changed:  # keeps the time stamp of an unchanged file
                (src / f).write_text(changed)
        exe = build(src, mdir, a.backend)
        why = ""
        for elf in progs:
            why = run(exe, elf, 0, a.timeout, out / "logs" / f"{name}-{elf.stem}")
            if why:
                why = f"{elf.stem}: {why}"
                break
        print(f"{name:<26} {'KILLED' if why else 'passed':<7} {why or desc}", flush=True)
        if name == "baseline" and why:
            return 1
        survivors += name != "baseline" and not why
    shutil.rmtree(src)
    print(f"{survivors} survived")
    return 1 if survivors else 0


if __name__ == "__main__":
    sys.exit(main())
