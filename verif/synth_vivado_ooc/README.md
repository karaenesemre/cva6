# Vivado Out-of-Context (OOC) Synthesis Sandbox (`vlsu_ooc_top`)

Self-contained Vivado OOC synthesis package for the host- and cache-agnostic RVV 1.0 VPU/VLSU core (`vpu_portable_top`) coupled to the 16 KiB Private Read-Only vL1D + 64 B WCB + AXI4 backend (`vlsu_vl1d_axi_adapter`, which wires `vl1d_wcb_core` to `vl1d_axi4_bridge`).

No external CVA6, HPDCache, or CV-X-IF files are required—you can copy the entire `verif/synth_vivado_ooc/` folder anywhere on Windows or Linux and run Vivado directly.

## Contents

- `rtl/` — Standalone portable VLSU + Private RO-vL1D RTL + flattened `vlsu_ooc_top.sv` wrapper; every file except the two `*_ooc_top.sv` wrappers is an identical copy of the one in `core/vlsu/`
- `constraints/vlsu_ooc.xdc` — 50 MHz (`20.000 ns`) OOC clock and I/O boundary constraints
- `synth_ooc.tcl` — Relocatable in-memory Vivado OOC synthesis & signoff report script
- `reports/<top>/` — Auto-created on run (`timing_skid_paths.rpt`, `utilization.rpt`, `utilization_hier.rpt`, `timing_summary.rpt`, `latches.rpt`, `drc_methodology.rpt`)

## Running in Vivado (Windows)

### Option 1: Windows PowerShell / CMD (Batch Mode — Recommended)

From inside the `verif\synth_vivado_ooc` folder (default Artix-7 `xc7a100tcsg324-1`, synthesizing `vlsu_subsys_ooc_top` and then standalone `vlsu_core`):

```powershell
vivado -mode batch -nojournal -nolog -source synth_ooc.tcl
```

One line per top is printed at the end and saved to `reports/summary.txt`. For the subsystem, `timing_skid_paths.rpt` lists the paths into, out of and around the `mem_req` skid, including the store-release path (`mem_rsp` -> `mem_req`).

Override the FPGA part or top modules (comma-separated) (e.g., pure VLSU+vL1D subsystem `vlsu_subsys_ooc_top` or full VPU+vL1D `vlsu_ooc_top` on Artix-7 `xc7a200tfbg676-2`):

```powershell
vivado -mode batch -nojournal -nolog -source synth_ooc.tcl -tclargs xc7a200tfbg676-2 vlsu_subsys_ooc_top
vivado -mode batch -nojournal -nolog -source synth_ooc.tcl -tclargs xc7a200tfbg676-2 vlsu_ooc_top
```

The next-line prefetcher of the vL1D is on by default; a third argument of 0 switches it off (`PREFETCH`). Reports always go to `reports/<top>/`, so copy the package to a new folder for each run that should be kept:

```powershell
vivado -mode batch -nojournal -nolog -source synth_ooc.tcl -tclargs xc7a100tcsg324-1 vlsu_subsys_ooc_top 0
```

### Option 2: Vivado GUI Tcl Console

```tcl
source C:/path/to/cva6/verif/synth_vivado_ooc/synth_ooc.tcl
```

To override the target FPGA part from the GUI Tcl Console before sourcing:

```tcl
set argv [list xc7a200tfbg676-2 vlsu_ooc_top]; set argc 2; source C:/path/to/cva6/verif/synth_vivado_ooc/synth_ooc.tcl
```

## Running on Linux

```bash
vivado -mode batch -nojournal -nolog -source verif/synth_vivado_ooc/synth_ooc.tcl
```
