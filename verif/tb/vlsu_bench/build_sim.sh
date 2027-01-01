#!/usr/bin/env bash
# Copyright 2026
# SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
#
# Build the full-SoC Verilator model used by run_vlsu_bench.py.
#   build_sim.sh <mdir> [vl1d|shared]     (JOBS=4 by default; SPIKE=<spike install prefix>;
#   VFLAGS=-DVLSU_PRE_SKID_RTL when core/vlsu is checked out from before the mem_req skid;
#   VFLAGS=-DVLSU_VL1D_NO_PREFETCH for a vL1D without its next-line prefetcher)
set -euo pipefail
R=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
MDIR=${1:?usage: build_sim.sh <mdir> [vl1d|shared]}
BACKEND=${2:-vl1d}
export CVA6_REPO_DIR=$R TARGET_CFG=profile_perf64_cvxif_axi HPDCACHE_DIR=$R/core/cache_subsystem/hpdcache
export SPIKE_INSTALL_DIR=${SPIKE:-$R/build/spike_install}
DEF=(); [ "$BACKEND" = vl1d ] && DEF=(-DVLSU_MEM_BACKEND_VL1D)
mkdir -p "$MDIR"; MDIR=$(cd "$MDIR" && pwd); cd "$R"
nice -n 10 verilator --cc --exe --build -j "${JOBS:-4}" --assert --no-timing verilator_config.vlt \
  -f config/target/$TARGET_CFG/Flist.cva6 -f verif/tb/core/Flist.testharness -DPRELOAD=1 "${DEF[@]}" ${VFLAGS:-} \
  --unroll-count 256 -Wall -Werror-PINMISSING -Werror-IMPLICIT -Wno-fatal -Werror-USERFATAL -Wno-PINCONNECTEMPTY \
  -Wno-ASSIGNDLY -Wno-DECLFILENAME -Wno-UNUSED -Wno-UNOPTFLAT -Wno-BLKANDNBLK -Wno-style --vpi -O3 \
  -CFLAGS "-I$R -I$SPIKE_INSTALL_DIR/include -I$R/corev_apu/tb/dpi -std=c++17 -O3" \
  -LDFLAGS "-L$SPIKE_INSTALL_DIR/lib -Wl,-rpath,$SPIKE_INSTALL_DIR/lib -lfesvr -lpthread" \
  --top-module ariane_testharness --threads-dpi none --Mdir "$MDIR" \
  "$R"/corev_apu/tb/ariane_tb.cpp "$R"/corev_apu/tb/dpi/{SimDTM,SimJTAG,remote_bitbang,msim_helper}.cc > "$MDIR/build.log" 2>&1 \
  || { grep -E '%Error|error:' "$MDIR/build.log" | head -20; exit 1; }
echo "$MDIR/Variane_testharness"
