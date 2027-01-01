#!/usr/bin/env python3
"""
End-to-end build & execution runner for the RVV 1.0 VLSU Stress Verification Suite.

1. Compiles RVV 1.0 assembly stress tests with riscv64-unknown-elf-gcc (-march=rv64gcv).
2. Runs the standalone pure-Python RVV 1.0 Golden Reference Model to generate
   independent expected memory (including 64B pre/post guard bands) and full 32x64B VRF state.
3. Verilates tb_vlsu_stress_wrap.sv + core/vlsu/* + core/cvxif_example/* (ZERO RTL edits).
4. Executes every scenario across multiple deterministic memory-latency/backpressure seeds.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Dict, List, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_DIR = SCRIPT_DIR.parents[2]
TESTS_DIR = SCRIPT_DIR / "tests"
BUILD_DIR = REPO_DIR / "build" / "vlsu_stress"

sys.path.insert(0, str(SCRIPT_DIR))
from gen_beat_tests import WORK, LOG_END, write_programs  # noqa: E402
from rvv_golden_model import RVV10GoldenModel, parse_elf64_sections  # noqa: E402

MEM_BASE = 0x80010000
MEM_SIZE = 0x4000  # 16 KiB
FAULT_BASE = MEM_BASE + 0x3800  # 0x80013800..0x80013BFF deterministic fault window for S11
FAULT_SIZE = 0x400

# Sources of the private vL1D backend, in compile order
VL1D_SRCS = ["vl1d_wcb_core.sv", "vl1d_axi4_bridge.sv", "vlsu_vl1d_axi_adapter.sv"]
# Last commit in which the adapter was a single module: reference of the lockstep check
LOCKSTEP_REF = "2ab40bc95"

# Memory layout: 64-byte guard bands immediately before and after every data buffer
DATA_BUFFERS = [
    ("Buf_A", 0x0040, 0x0140),  # 256 B (Pre-guard: 0x0000..0x003F, Post-guard: 0x0140..0x017F)
    ("Buf_B", 0x0180, 0x0280),  # 256 B (Pre-guard: 0x0140..0x017F, Post-guard: 0x0280..0x02BF)
    ("Buf_C", 0x02C0, 0x03C0),  # 256 B (Pre-guard: 0x0280..0x02BF, Post-guard: 0x03C0..0x03FF)
    ("Buf_D", 0x0400, 0x0600),  # 512 B (Pre-guard: 0x03C0..0x03FF, Post-guard: 0x0600..0x063F)
    ("Buf_E", 0x0640, 0x0740),  # 256 B (Pre-guard: 0x0600..0x063F, Post-guard: 0x0740..0x077F)
]

TEST_LIST = [
    ("S1_unaligned_alias_rmw", "t1_unaligned_alias_rmw.S"),
    ("S2_lmul_subreg_overlap", "t2_lmul_subreg_overlap.S"),
    ("S3_tu_and_vl0_safety", "t3_tu_and_vl0_safety.S"),
    ("S4_waw_race", "t4_waw_race.S"),
    ("S5_guard_fullstate_stress", "t5_guard_fullstate_stress.S"),
    ("S6_deep_torture_edge_cases", "t6_deep_torture_edge_cases.S"),
    ("S7_masked_v0_dest_hazard", "t7_masked_v0_dest_hazard.S"),
    ("S8_legal_v0_mask_hazards", "t8_legal_v0_mask_hazards.S"),
    ("S9_ordered_indexed_ordering", "t9_ordered_indexed.S"),
    ("S10_speculative_commit_kill", "t10_speculative_kill.S"),
    ("S11_fault_only_first_errors", "t11_fault_only_first.S"),
    ("S12_vstart_resume_and_bounds", "t12_vstart_semantics.S"),
] + write_programs(BUILD_DIR / "gen")

# (seed, profile, commit_delay, label)
SEED_CONFIGS = [
    (101, 0, 0, "seed101_uni1to25_bp35"),
    (202, 1, 0, "seed202_bimodal_bp50"),
    (303, 2, 0, "seed303_inverted_bp40"),
    (404, 1, 5, "seed404_bimodal_defcom"),
]


def make_initial_memory() -> bytes:
    """Create 16 KiB initial memory with distinct non-zero 64B guard bands and data patterns."""
    mem = bytearray(MEM_SIZE)
    # Fill entire memory with unique non-zero guard-byte pattern first
    for off in range(MEM_SIZE):
        mem[off] = (0xA5 ^ ((off * 37 + 13) & 0xFF)) | 0x01
    # Populate data buffers with deterministic non-zero pseudo-random bytes
    for _name, start, end in DATA_BUFFERS:
        for off in range(start, end):
            val = ((off * 73 + 0x5B) ^ ((off >> 4) * 19)) & 0xFF
            mem[off] = val if val != 0 else 0xC3
    return bytes(mem)


def run_cmd(cmd: List[str], cwd: Path = REPO_DIR) -> str:
    res = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if res.returncode != 0:
        print(f"COMMAND FAILED ({res.returncode}): {' '.join(cmd)}")
        print(res.stdout)
        sys.exit(res.returncode)
    return res.stdout


def assemble_and_disasm(asm_path: Path, out_dir: Path) -> Tuple[Path, Dict[int, str]]:
    elf_path = out_dir / (asm_path.stem + ".elf")
    run_cmd([
        "riscv64-unknown-elf-gcc",
        "-march=rv64imafdv",
        "-mabi=lp64d",
        "-nostdlib",
        "-nostartfiles",
        "-Wl,-Ttext=0x80000000",
        "-o",
        str(elf_path),
        str(asm_path),
    ])
    dasm_out = run_cmd(["riscv64-unknown-elf-objdump", "-d", str(elf_path)])
    disasm_map: Dict[int, str] = {}
    line_re = re.compile(r"^\s*([0-9a-fA-F]+):\s+[0-9a-fA-F]+\s+(.+)$")
    for line in dasm_out.splitlines():
        m = line_re.match(line)
        if m:
            pc = int(m.group(1), 16)
            mnemonic = " ".join(m.group(2).split())
            disasm_map[pc] = mnemonic
    return elf_path, disasm_map


def lockstep_files(out_dir: Path, ref: str = LOCKSTEP_REF) -> List[Path]:
    """Write the adapter of commit `ref`, renamed, and return it with the checker that binds it to every adapter."""
    top = "vlsu_vl1d_axi_adapter"
    show = [subprocess.run(["git", "show", f"{ref}:core/vlsu/{f}"], cwd=REPO_DIR, stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, text=True) for f in VL1D_SRCS]
    src = "\n".join(r.stdout for r in show if r.returncode == 0)  # older commits have fewer files
    modules = re.findall(r"^module (\w+)", src, re.M)
    if top not in modules:
        sys.exit(f"{top}.sv not found in {ref}, so it cannot serve as the lockstep reference")
    src = re.sub(r"\b(" + "|".join(modules) + r")\b", r"\1_ref", src)
    out_dir.mkdir(parents=True, exist_ok=True)
    ref_path = out_dir / f"{top}_ref.sv"
    ref_path.write_text(src, encoding="utf-8")
    return [ref_path, SCRIPT_DIR / "vl1d_lockstep.sv"]


def vrf_source(obj_dir: Path, stall: bool) -> Path:
    """vpu_vrf.sv, or a copy in which a quarter of all requests loses its bank at random. Bank conflicts are rare in
    the programs, so only the copy reaches all combinations of a waiting port with what the VLSU does in that cycle."""
    src = REPO_DIR / "core" / "vlsu" / "vpu_vrf.sv"
    if not stall:
        return src
    text = src.read_text(encoding="utf-8")
    edits = [("vlsu_gnt        = vlsu_hit & ", "~tb_refuse_q[1:0] & "),
             ("wr_valu_gnt[b]  = valu_hit && ", "(!tb_refuse_q[2] || valu_first_q) && ")]  # the VALU never loses twice
    edits += [(f"assign {g:7s} = ", f"!tb_refuse_q[{i}] && ") for i, g in
              enumerate(("vs2_gnt", "sd_gnt", "vd_gnt", "vs1_gnt", "li_gnt", "si_gnt"), start=3)]
    edits += [("  localparam int unsigned N_COPY = 3;\n", "  logic [8:0] tb_refuse_q = '0;\n"
               "  always_ff @(posedge clk_i) tb_refuse_q <= 9'($urandom) & 9'($urandom);\n")]
    for anchor, new in edits:
        assert text.count(anchor) == 1, f"{anchor!r} not found in vpu_vrf.sv"
        text = text.replace(anchor, anchor + new)
    obj_dir.mkdir(parents=True, exist_ok=True)
    dst = obj_dir / "vpu_vrf_stall.sv"
    dst.write_text(text, encoding="utf-8")
    return dst


def build_verilator(build_dir: Path, rebuild: bool = False, st_tids: int = 2, vrf_stall: bool = False) -> Path:
    obj_dir = build_dir / ("obj_dir" + (f"_st{st_tids}" if st_tids != 2 else "") + ("_vrfstall" if vrf_stall else ""))
    exe = obj_dir / "Vtb_vlsu_stress_wrap"
    if exe.exists() and not rebuild:
        return exe

    sv_files = [
        REPO_DIR / "core" / "cvxif_example" / "include" / "cvxif_instr_pkg.sv",
        REPO_DIR / "core" / "cvxif_example" / "compressed_instr_decoder.sv",
        REPO_DIR / "core" / "cvxif_example" / "instr_decoder.sv",
        REPO_DIR / "core" / "cvxif_example" / "copro_alu.sv",
        REPO_DIR / "core" / "cvxif_example" / "cvxif_example_coprocessor.sv",
        REPO_DIR / "core" / "vlsu" / "vpu_pkg.sv",
        REPO_DIR / "core" / "vlsu" / "vlsu_if_pkg.sv",
        vrf_source(obj_dir, vrf_stall),
        REPO_DIR / "core" / "vlsu" / "vpu_mul64.sv",
        REPO_DIR / "core" / "vlsu" / "vpu_valu.sv",
        REPO_DIR / "core" / "vlsu" / "vlsu_core.sv",
        REPO_DIR / "core" / "vlsu" / "vpu_sequencer.sv",
        REPO_DIR / "core" / "vlsu" / "vpu_portable_top.sv",
        REPO_DIR / "core" / "vlsu" / "vlsu_cvxif_adapter.sv",
        REPO_DIR / "core" / "vlsu" / "vlsu_hpdcache_adapter.sv",
        *[REPO_DIR / "core" / "vlsu" / f for f in VL1D_SRCS],
        REPO_DIR / "core" / "vlsu" / "vlsu_top.sv",
        SCRIPT_DIR / "tb_vlsu_stress_wrap.sv",
    ]
    cpp_file = SCRIPT_DIR / "tb_vlsu_stress.cpp"

    cmd = [
        "verilator",
        "--cc",
        "--exe",
        "--build",
        "--assert",
        f"-GVLSU_ST_TIDS={st_tids}",
        "-j",
        str(min(4, os.cpu_count() or 4)),
        "--Mdir",
        str(obj_dir),
        "--top-module",
        "tb_vlsu_stress_wrap",
        f"-I{REPO_DIR / 'core' / 'include'}",
        "-Wno-WIDTH",
        "-Wno-WIDTHEXPAND",
        "-Wno-WIDTHTRUNC",
        "-Wno-UNUSEDSIGNAL",
        "-Wno-UNUSEDPARAM",
        "-Wno-PINCONNECTEMPTY",
        "-Wno-CASEINCOMPLETE",
        "-Wno-UNSIGNED",
        "-Wno-SELRANGE",
        "-Wno-UNOPTFLAT",
        "-CFLAGS",
        "-O2 -std=c++17",
    ] + [str(f) for f in sv_files] + [str(cpp_file)]

    print("[BUILD] Compiling Verilator testbench Vtb_vlsu_stress_wrap ...")
    run_cmd(cmd)
    return exe


def build_verilator_vl1d(build_dir: Path, rebuild: bool = False, st_tids: int = 2, lockstep: str = "",
                         prefetch: bool = True, vrf_stall: bool = False) -> Path:
    obj_dir = build_dir / ("obj_vl1d" + (f"_st{st_tids}" if st_tids != 2 else "") + ("_lockstep" if lockstep else "") + ("" if prefetch else "_nopf")
                           + ("_vrfstall" if vrf_stall else ""))
    exe = obj_dir / "Vtb_vlsu_vl1d_stress_wrap"
    if exe.exists() and not rebuild:
        return exe

    sv_files = [
        REPO_DIR / "core" / "vlsu" / "vpu_pkg.sv",
        REPO_DIR / "core" / "vlsu" / "vlsu_if_pkg.sv",
        vrf_source(obj_dir, vrf_stall),
        REPO_DIR / "core" / "vlsu" / "vpu_mul64.sv",
        REPO_DIR / "core" / "vlsu" / "vpu_valu.sv",
        REPO_DIR / "core" / "vlsu" / "vlsu_core.sv",
        REPO_DIR / "core" / "vlsu" / "vpu_sequencer.sv",
        REPO_DIR / "core" / "vlsu" / "vpu_portable_top.sv",
        *[REPO_DIR / "core" / "vlsu" / f for f in VL1D_SRCS],
        SCRIPT_DIR / "tb_vlsu_vl1d_stress_wrap.sv",
        SCRIPT_DIR / "vl1d_sva.sv",
        *(lockstep_files(build_dir, lockstep) if lockstep else []),
    ]
    cpp_file = SCRIPT_DIR / "tb_vlsu_vl1d_stress.cpp"

    cmd = [
        "verilator",
        "--cc",
        "--exe",
        "--build",
        "--assert",
        f"-GVLSU_ST_TIDS={st_tids}",
        "-j",
        str(min(4, os.cpu_count() or 4)),
        "--Mdir",
        str(obj_dir),
        "--top-module",
        "tb_vlsu_vl1d_stress_wrap",
        f"-GPREFETCH={int(prefetch)}",
        "-Wno-WIDTH",
        "-Wno-WIDTHEXPAND",
        "-Wno-WIDTHTRUNC",
        "-Wno-UNUSEDSIGNAL",
        "-Wno-UNUSEDPARAM",
        "-Wno-PINCONNECTEMPTY",
        "-Wno-CASEINCOMPLETE",
        "-Wno-UNSIGNED",
        "-Wno-SELRANGE",
        "-Wno-UNOPTFLAT",
        "-CFLAGS",
        "-O2 -std=c++17",
    ] + [str(f) for f in sv_files] + [str(cpp_file)]

    print("[BUILD] Compiling Verilator testbench Vtb_vlsu_vl1d_stress_wrap ...")
    run_cmd(cmd)
    return exe


def generate_golden_artifacts(
    test_label: str, asm_file: str, init_mem: bytes, out_dir: Path
) -> Tuple[Path, Path, Path, Path, Dict[str, int]]:
    asm_path = TESTS_DIR / asm_file
    elf_path, disasm_map = assemble_and_disasm(asm_path, out_dir)
    text_addr, instrs, syms = parse_elf64_sections(str(elf_path))

    # Parse speculative kill label directives: kill_d<delay>_<tag> -> {pc: delay}
    kill_pc_map: Dict[int, int] = {}
    kill_re = re.compile(r"^kill_d(\d+)_")
    for sname, spc in syms.items():
        m = kill_re.match(sname)
        if m:
            kill_pc_map[spc] = int(m.group(1))

    use_fault_win = "fault_only_first" in test_label
    model = RVV10GoldenModel(
        MEM_BASE,
        MEM_SIZE,
        init_mem=init_mem,
        fault_base=(FAULT_BASE if use_fault_win else None),
        fault_size=FAULT_SIZE,
    )
    vec_ops = model.step_program(text_addr, instrs, disasm_map=disasm_map, kill_pc_map=kill_pc_map)

    # Assert golden model itself never touched any guard band
    init_bytes = init_mem
    for off in range(MEM_SIZE):
        in_data = any(s <= off < e for _n, s, e in DATA_BUFFERS) or ("_beat_" in test_label and WORK <= off < LOG_END)
        if not in_data and model.mem[off] != init_bytes[off]:
            raise RuntimeError(
                f"Test bug: golden model modified guard byte at 0x{MEM_BASE + off:08x} in {test_label}"
            )

    ops_path = out_dir / f"{test_label}.ops.txt"
    init_path = out_dir / f"{test_label}.init_mem.bin"
    gold_mem_path = out_dir / f"{test_label}.gold_mem.bin"
    gold_vrf_path = out_dir / f"{test_label}.gold_vrf.bin"

    init_path.write_bytes(init_mem)
    gold_mem_path.write_bytes(bytes(model.mem))
    gold_vrf_path.write_bytes(model.dump_vrf_bytes())

    with open(ops_path, "w", encoding="utf-8") as f:
        f.write(
            "# seq pc instr rs1 rs2 rs1_v rs2_v exp_wb rd exp_rd zero_mem exp_ill "
            "exp_ord is_st exp_kill kill_del exp_ff_exc exp_ff_trunc post_vl post_vstart desc\n"
        )
        for op in vec_ops:
            f.write(
                f"{op.seq_idx} {op.pc:08x} {op.instr:08x} {op.rs1_val:016x} {op.rs2_val:016x} "
                f"{op.rs1_valid} {op.rs2_valid} {op.expect_rd_wb} {op.rd_idx} "
                f"{op.expect_rd_val:016x} {op.expect_zero_mem_txns} {op.expect_illegal} "
                f"{op.expect_ordered} {op.is_store} {op.expect_kill} {op.kill_delay} "
                f"{op.expect_ff_exc} {op.expect_ff_trunc} {op.post_vl} {op.post_vstart} {op.desc}\n"
            )
            if (op.is_store or op.expect_ordered) and op.exp_beats:
                for elem_idx, paddr, *be in op.exp_beats:
                    f.write(f"B {op.seq_idx} {elem_idx} {paddr:016x} {be[0] if be else 0}\n")

    meta = {
        "use_fault_win": 1 if use_fault_win else 0,
        "exp_ff_trunc": model.ff_trunc_cnt,
        "exp_ff_exc": model.ff_exc_cnt,
        "check_vstart": 1 if "vstart" in test_label else 0,
        "check_vl_final": 1 if ("commit_kill" in test_label or "fault_only_first" in test_label) else 0,
    }
    return ops_path, init_path, gold_mem_path, gold_vrf_path, meta


def main() -> int:
    parser = argparse.ArgumentParser(description="Run RVV 1.0 VLSU Stress Verification Suite")
    parser.add_argument("--rebuild", action="store_true", help="Force Verilator rebuild")
    parser.add_argument("--only", type=str, default="", help="Filter test label substring")
    parser.add_argument(
        "--backend",
        choices=["direct", "vl1d_axi"],
        default="direct",
        help="Memory backend under test (direct = vlsu_top direct mem; vl1d_axi = vpu_portable_top + vlsu_vl1d_axi_adapter)",
    )
    parser.add_argument("--st-tids", type=int, default=2, choices=[2, 3, 4], help="In-flight store TIDs (VLSU_ST_TIDS)")
    parser.add_argument("--lockstep", nargs="?", const=LOCKSTEP_REF, default="", metavar="COMMIT",
                        help="vl1d_axi only: compare the adapter in every cycle with the one of COMMIT (default %(const)s), "
                             "which has no prefetcher, so this implies --no-prefetch")
    parser.add_argument("--no-prefetch", action="store_true", help="vl1d_axi only: build the adapter with PREFETCH=0")
    parser.add_argument("--vrf-stall", action="store_true", help="test copy of vpu_vrf that refuses requests at random")
    args = parser.parse_args()
    if args.no_prefetch and args.backend != "vl1d_axi":
        parser.error("--no-prefetch needs --backend vl1d_axi")
    if args.lockstep and args.backend != "vl1d_axi":
        parser.error("--lockstep needs --backend vl1d_axi")

    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    if args.backend == "vl1d_axi":
        exe = build_verilator_vl1d(BUILD_DIR, rebuild=args.rebuild, st_tids=args.st_tids, lockstep=args.lockstep,
                                   prefetch=not (args.no_prefetch or args.lockstep), vrf_stall=args.vrf_stall)
    else:
        exe = build_verilator(BUILD_DIR, rebuild=args.rebuild, st_tids=args.st_tids, vrf_stall=args.vrf_stall)
    init_mem = make_initial_memory()
    # Private to this configuration, so runners started side by side never read a half-written file
    art_dir = BUILD_DIR / f"artifacts_{args.backend}_st{args.st_tids}{'_vrfstall' if args.vrf_stall else ''}"
    art_dir.mkdir(exist_ok=True)

    results: List[Tuple[str, str, str, str]] = []
    any_fail = False
    jobs = []

    for test_label, asm_file in TEST_LIST:
        if args.only and args.only not in test_label:
            continue
        ops_p, init_p, gmem_p, gvrf_p, meta = generate_golden_artifacts(
            test_label, asm_file, init_mem, art_dir
        )
        for seed, profile, commit_delay, seed_lbl in SEED_CONFIGS:
            cmd = [
                str(exe),
                "--name",
                test_label,
                "--ops",
                str(ops_p),
                "--init-mem",
                str(init_p),
                "--gold-mem",
                str(gmem_p),
                "--gold-vrf",
                str(gvrf_p),
                "--mem-base",
                hex(MEM_BASE),
                "--seed",
                str(seed),
                "--profile",
                str(profile),
                "--commit-delay",
                str(commit_delay),
            ]
            if meta["use_fault_win"]:
                cmd += [
                    "--fault-base",
                    hex(FAULT_BASE),
                    "--fault-size",
                    hex(FAULT_SIZE),
                    "--exp-ff-trunc",
                    str(meta["exp_ff_trunc"]),
                    "--exp-ff-exc",
                    str(meta["exp_ff_exc"]),
                ]
            if meta["check_vstart"]:
                cmd.append("--check-vstart")
            if meta["check_vl_final"]:
                cmd.append("--check-vl-final")
            jobs.append((test_label, seed_lbl, cmd))

    def run_job(job):
        return subprocess.run(job[2], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    with ThreadPoolExecutor(min(4, os.cpu_count() or 4)) as pool:
        for (test_label, seed_lbl, _cmd), res in zip(jobs, pool.map(run_job, jobs)):
            print(res.stdout, end="")
            verdict = "PASS" if res.returncode == 0 else "FAIL"
            if verdict == "FAIL":
                any_fail = True
            results.append((test_label, seed_lbl, verdict, res.stdout.strip()))

    print("\n================ VLSU STRESS SUMMARY TABLE ================")
    print(f"{'Scenario':<28} | {'Seed / Profile':<24} | {'Verdict'}")
    print("-" * 65)
    for t_lbl, s_lbl, verdict, _out in results:
        print(f"{t_lbl:<28} | {s_lbl:<24} | {verdict}")
    print("===========================================================")

    return 1 if any_fail else 0


if __name__ == "__main__":
    sys.exit(main())
