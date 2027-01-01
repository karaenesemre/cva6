#!/usr/bin/env python3
"""
Non-destructive RTL Mutation Testing Suite for the Portable RVV 1.0 VLSU.

- NEVER modifies any real RTL file under core/vlsu/ or core/cache_subsystem/hpdcache.
- Copies core/vlsu/ into build/vlsu_mutation/<m_id>/rtl/ for every baseline/mutant.
- Runs M0_baseline first (all stress programs x 4 seeds + tb_vlsu_order_sync) to verify 100% PASS.
- Compiles each mutant cleanly with Verilator (compile error => INVALID, never KILLED).
- Runs tests in fail-fast mode across all 4 deterministic seeds (or tb_vlsu_order_sync
  for M10) with a hard per-simulation timeout (default 30s).
"""

from __future__ import annotations

import argparse
import contextlib
import dataclasses
import difflib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_DIR = SCRIPT_DIR.parents[2]
VLSU_SRC_DIR = REPO_DIR / "core" / "vlsu"
MUT_BUILD_DIR = REPO_DIR / "build" / "vlsu_mutation"

sys.path.insert(0, str(SCRIPT_DIR))
import run_vlsu_stress as stress  # noqa: E402


@dataclasses.dataclass(frozen=True)
class EditSpec:
    old: str
    new: str
    count: int = 1  # expected number of exact occurrences


@dataclasses.dataclass(frozen=True)
class MutantSpec:
    mutant_id: str
    target_file: str          # relative to core/vlsu/
    target_line_hint: str     # human-readable File:Line summary
    suite: str                # "stress", "order_sync", "coherence", "plru" or "core_pf"
    description: str
    edits: Tuple[EditSpec, ...]


MUTANT_CATALOG: List[MutantSpec] = [
    MutantSpec(
        mutant_id="M1_mask_v0_decode_exempt",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:580-581",
        suite="stress",
        description="Re-introduce RVV 1.0 Sec 5.3 single-register vd=v0 exemption in mask_overlap_ok / idx_mask_overlap_ok",
        edits=(
            EditSpec(
                old=(
                    "    mask_overlap_ok     = vm_bit || (rd_idx != 5'd0);\n"
                    "    idx_mask_overlap_ok = vm_bit || (rd_idx != 5'd0);"
                ),
                new=(
                    "    mask_overlap_ok     = vm_bit || (rd_idx != 5'd0) || (seg_total_nregs == 7'd1);\n"
                    "    idx_mask_overlap_ok = vm_bit || (rd_idx != 5'd0) || (idx_seg_total_nregs == 7'd1);"
                ),
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M2_mask_war_sb_drop",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:828,830,856,858,889,891",
        suite="stress",
        description="Omit v0 (bit 0) from dec_vrf_rd_mask on masked VLSU loads/stores",
        edits=(
            EditSpec(
                old="                dec_vrf_rd_mask = vm_bit ? 32'd0 : 32'h0000_0001; // v0 mask RAW",
                new="                dec_vrf_rd_mask = 32'd0; // MUTANT: dropped v0 mask RAW",
                count=1,
            ),
            EditSpec(
                old="                dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask | (vm_bit ? 32'd0 : 32'h0000_0001);",
                new="                dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask;",
                count=1,
            ),
            EditSpec(
                old="              dec_vrf_rd_mask = vm_bit ? 32'd0 : 32'h0000_0001;",
                new="              dec_vrf_rd_mask = 32'd0;",
                count=1,
            ),
            EditSpec(
                old="              dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask | (vm_bit ? 32'd0 : 32'h0000_0001);",
                new="              dec_vrf_rd_mask = dec_vlsu_uop.vreg_mask;",
                count=1,
            ),
            EditSpec(
                old="              dec_vrf_rd_mask = idx_vs2_mask | (vm_bit ? 32'd0 : 32'h0000_0001);",
                new="              dec_vrf_rd_mask = idx_vs2_mask;",
                count=1,
            ),
            EditSpec(
                old="              dec_vrf_rd_mask = idx_data_mask | idx_vs2_mask | (vm_bit ? 32'd0 : 32'h0000_0001);",
                new="              dec_vrf_rd_mask = idx_data_mask | idx_vs2_mask;",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M3_waw_hazard_drop",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:1004",
        suite="stress",
        description="Remove ONLY the WAW check (vrf_waw_hazard) from vrf_hazard",
        edits=(
            EditSpec(
                old="  assign vrf_hazard     = vrf_raw_hazard || vrf_waw_hazard || vrf_war_hazard;",
                new="  assign vrf_hazard     = vrf_raw_hazard || vrf_war_hazard;",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M4_lmul_base_reg_only",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:269",
        suite="stress",
        description="Break make_vreg_mask to mark only base vector register (32'h1 << base_reg)",
        edits=(
            EditSpec(
                old="    return base_mask << base_reg;",
                new="    return 32'h0000_0001 << base_reg;",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M5_vl0_mem_guard_drop",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:812,821",
        suite="stress",
        description="Break vl == 0 zero-transaction guard on unit-stride loads/stores so vl == 0 dispatches element 0",
        edits=(
            EditSpec(
                old=(
                    "            if ((vl_q == 10'd0) || (vstart_q >= vl_q)) begin\n"
                    "              dec_is_local = 1'b1; // vl == 0 no-op\n"
                    "            end else begin\n"
                    "              dec_is_vlsu                 = 1'b1;\n"
                    "              dec_vlsu_uop.is_store       = is_rvv_store_op;\n"
                    "              dec_vlsu_uop.mode           = VLSU_UNIT;\n"
                    "              dec_vlsu_uop.eew            = ls_eew;\n"
                    "              dec_vlsu_uop.nf             = nf_field;\n"
                    "              dec_vlsu_uop.regs_per_field = nregs;\n"
                    "              dec_vlsu_uop.vl             = vl_q;"
                ),
                new=(
                    "            if (vstart_q > vl_q) begin\n"
                    "              dec_is_local = 1'b1; // vl == 0 no-op\n"
                    "            end else begin\n"
                    "              dec_is_vlsu                 = 1'b1;\n"
                    "              dec_vlsu_uop.is_store       = is_rvv_store_op;\n"
                    "              dec_vlsu_uop.mode           = VLSU_UNIT;\n"
                    "              dec_vlsu_uop.eew            = ls_eew;\n"
                    "              dec_vlsu_uop.nf             = nf_field;\n"
                    "              dec_vlsu_uop.regs_per_field = nregs;\n"
                    "              dec_vlsu_uop.vl             = (vl_q == 10'd0) ? 10'd1 : vl_q;"
                ),
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M6_unaligned_be_shift_bug",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:793",
        suite="stress",
        description="Drop LSB of byte-offset when shifting unaligned store byte-enable (aligned accesses unaffected)",
        edits=(
            EditSpec(
                old="    st_be    = nbytes_to_mask(st_sub_nbytes) << st_sub_mem_boff;",
                new="    st_be    = nbytes_to_mask(st_sub_nbytes) << {st_sub_mem_boff[2:1], 1'b0};",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M7_coalescer_match_bug",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:698",
        suite="stress",
        description="Drop bit 0 of word_addr in CQ CAM match (matches 16B line instead of 8B word)",
        edits=(
            EditSpec(
                old="          (cq_q[i].word_addr == exp_word_addr) &&",
                new="          (cq_q[i].word_addr[WORD_W-1:1] == exp_word_addr[WORD_W-1:1]) &&",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M8_ordered_idx_relax",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:848-849",
        suite="stress",
        description="Disable strict single-inflight ordering on indexed-ordered stores (vsoxei*)",
        edits=(
            EditSpec(
                old=(
                    "                   && st_has_free_tid && !st_war_blocked && !st_waw_inflight\n"
                    "                   && (!sc.is_ordered || (sc.inflight_cnt == '0));"
                ),
                new="                   && st_has_free_tid && !st_war_blocked && !st_waw_inflight;",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M9_tail_or_mask_write_leak",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:532",
        suite="stress",
        description="Drop mask-skip on element 0 so an inactive masked-off element 0 issues and writes through to VRF",
        edits=(
            EditSpec(
                old="                          !ce.vm && !v0_mask_i[cand_elem_idx[8:0]];",
                new="                          !ce.vm && !v0_mask_i[cand_elem_idx[8:0]] && (cand_elem_idx != 10'd0);",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M10_order_sync_gate_drop",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:928",
        suite="order_sync",
        description="Ignore host_stbuf_empty_i when ENABLE_HOST_ORDER_SYNC==1",
        edits=(
            EditSpec(
                old="  assign host_order_stall = ENABLE_HOST_ORDER_SYNC && !host_stbuf_empty_i;",
                new="  assign host_order_stall = 1'b0;",
                count=1,
            ),
            EditSpec(
                old="st_head_active && (!ENABLE_HOST_ORDER_SYNC || host_stbuf_empty_i)\n",
                new="st_head_active\n",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M11_ordered_load_relax",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:1308",
        suite="stress",
        description="Disable is_ordered serialization and CQ coalescing bypass on indexed-ordered loads (vloxei*) only",
        edits=(
            EditSpec(
                old="          iq_q[iq_free_idx].is_ordered     <= vlsu_disp_uop_i.is_ordered;",
                new="          iq_q[iq_free_idx].is_ordered     <= 1'b0;",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M12_ff_exc_host_drop",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:1289",
        suite="stress",
        description="Drop host result exc propagation on vlsu_ff_exc_i (while keeping vl_q and vlsu_ff_exc_cnt intact)",
        edits=(
            EditSpec(
                old="          sb_q[lidx].exc         <= vlsu_ff_exc_i;",
                new="          sb_q[lidx].exc         <= 1'b0;",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M13_vstart_whole_reg_zero",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:774",
        suite="stress",
        description="Hardcode dec_vlsu_uop.vstart = 10'd0 on whole-register loads/stores (vl*r/vs*r)",
        edits=(
            EditSpec(
                old="                dec_vlsu_uop.vstart = vstart_q;",
                new="                dec_vlsu_uop.vstart = 10'd0;",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M14_spec_load_commit_gate_drop",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:452",
        suite="stress",
        description="Bypass committed gate on iq_q loads so speculative loads issue/write VRF before deferred commit",
        edits=(
            EditSpec(
                old="      iq_exp_active[i] = iq_q[i].valid && iq_q[i].committed && !iq_q[i].killed &&",
                new="      iq_exp_active[i] = iq_q[i].valid && !iq_q[i].killed &&",
                count=1,
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M15_skid_spill_drop",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:gen_req_skid",
        suite="coherence",
        description="Skid advertises ready while the spill entry is occupied, dropping a request",
        edits=(
            EditSpec(
                old="    assign mem_req_ready_o = !spill_valid_q;",
                new="    assign mem_req_ready_o = 1'b1;",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M16_skid_reorder",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:gen_req_skid",
        suite="coherence",
        description="Skid refills its head from the input instead of the older spill entry",
        edits=(
            EditSpec(
                old="head_q <= spill_valid_q ? spill_q : mem_req_i;",
                new="head_q <= mem_req_i;",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M17_st_release_wrong_slot",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:st_inflight_live",
        suite="coherence",
        description="Same-cycle store release frees the other TID, so a live TID is reused",
        edits=(
            EditSpec(
                old="!(st_rsp_fire && (st_rsp_slot == ST_SLOT_W'(t)));",
                new="!(st_rsp_fire && (st_rsp_slot != ST_SLOT_W'(t)));",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M18_hit_overwrite_while_stalled",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:hit_slot_ready",
        suite="coherence",
        description="Accept a new hit although the pending hit response lost arbitration",
        edits=(
            EditSpec(
                old='  assign hit_slot_ready = !hit_rsp_valid_q || (rsp_sel_hit && mem_rsp_ready_i);',
                new="  assign hit_slot_ready = 1'b1;",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M19_hit_snoop_check_drop",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:load acceptance",
        suite="coherence",
        description="Allow a hit on a line that is being snooped in the same cycle",
        edits=(
            EditSpec(
                old='if (!wcb_any_hit && !uc_st_line_hit && !snoop_req_same_line && !mshr_line_hazard) begin',
                new='if (!wcb_any_hit && !uc_st_line_hit && !mshr_line_hazard) begin',
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M20_beat_residue_skip_drop",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:st_advance",
        suite="stress",
        description="Do not reload the store residue when a beat is skipped by the mask",
        edits=(
            EditSpec(
                old='  assign st_advance     = st_prime || st_head_mask_skip || store_req_fire;',
                new='  assign st_advance     = st_prime || store_req_fire;',
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M21_beat_register_split_drop",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:b_reg",
        suite="stress",
        description="Load beats ignore the VRF register boundary, so bytes past byte 63 are lost",
        edits=(
            EditSpec(
                old='    exp_beat_bytes = (b_mem < b_reg) ? b_mem : b_reg;',
                new='    exp_beat_bytes = b_mem;',
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M22_beat_mask_index_off",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:beat_mask_lanes",
        suite="stress",
        description="Beat mask window ignores the lowest element index bit",
        edits=(
            EditSpec(
                old="{v0[{q1, 3'b000} +: 8], v0[{q0, 3'b000} +: 8]} >> e0[2:0]);",
                new="{v0[{q1, 3'b000} +: 8], v0[{q0, 3'b000} +: 8]} >> {e0[2:1], 1'b0});",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M23_beat_vstart_unscaled_load",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:iq expand_cnt",
        suite="stress",
        description="Beat loads treat vstart as a byte index instead of an element index",
        edits=(
            EditSpec(
                old='expand_cnt     <= disp_beat ? (vlsu_disp_uop_i.vstart << vlsu_disp_uop_i.eew)',
                new='expand_cnt     <= disp_beat ? vlsu_disp_uop_i.vstart',
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M24_beat_tail_byte_leak",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:beat_bytes_left",
        suite="stress",
        description="A tail beat of 7 bytes is treated as a full word",
        edits=(
            EditSpec(
                old="    return (|rem[VL_W-1:3]) ? 4'd8 : {1'b0, rem[2:0]};",
                new="    return ((|rem[VL_W-1:3]) || (&rem[2:0])) ? 4'd8 : {1'b0, rem[2:0]};",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M25_beat_store_no_prime",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:st_prime",
        suite="stress",
        description="A resumed store whose first beat spans two source words skips the priming cycle",
        edits=(
            EditSpec(
                old='    st_prime      = st_head_valid && st_beat_span && !st_res_valid_q;',
                new="    st_prime      = 1'b0;",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M26_beat_store_be_unmasked",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:b_be (store)",
        suite="stress",
        description="Store beats drop v0.t from the byte enables of a partly active word",
        edits=(
            EditSpec(
                old='      st_be             = b_be << sc.cur_addr[2:0];',
                new='      st_be             = nbytes_to_mask(st_beat_bytes) << sc.cur_addr[2:0];',
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M27_beat_residue_stale_op",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:st_res_valid_q clear",
        suite="stress",
        description="The residue of a finished store stays valid for the next one",
        edits=(
            EditSpec(
                old="        st_res_valid_q            <= 1'b0;\n",
                new='',
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M28_whole_store_vstart_sew",
        target_file="vpu_sequencer.sv",
        target_line_hint="vpu_sequencer.sv:vs<n>r decode",
        suite="stress",
        description="Resumed whole-register stores scale vstart with vtype.vsew instead of EEW=8",
        edits=(
            EditSpec(
                old='                dec_vlsu_uop.eew    = ls_eew;\n                dec_vlsu_uop.vl     = w_evl;',
                new="                dec_vlsu_uop.eew    = is_rvv_store_op ? eew_e'(vtype_q.vsew[1:0]) : ls_eew;\n                dec_vlsu_uop.vl     = w_evl >> (is_rvv_store_op ? vtype_q.vsew[1:0] : 2'd0);",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M29_wcb_full_flush_drop",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:idle_hit",
        suite="coherence",
        description="Ignore the short idle threshold when no WCB entry is free",
        edits=(
            EditSpec(
                old="(!wcb_has_free && (wcb_q[idx].idle_cnt >= 8'(WCB_FULL_FLUSH_CYC)));",
                new="1'b0;",
            ),
        ),
    ),
    # M30-M34 are in the commit/kill logic of the core: verif/tb/vlsu_bench/run_soc_mutants.py
    MutantSpec(
        mutant_id="M35_store_ignores_host_stbuf",
        target_file="vlsu_core.sv",
        target_line_hint="vlsu_core.sv:req_store_valid",
        suite="order_sync",
        description="Vector stores do not wait for older scalar stores to leave the store buffer",
        edits=(
            EditSpec(
                old="st_head_active && (!ENABLE_HOST_ORDER_SYNC || host_stbuf_empty_i)\n",
                new="st_head_active\n",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M36_wcb_conflict_released_early",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:ext_st_wcb_match",
        suite="coherence",
        description="A scalar store to a WCB line is released before the B response of the line",
        edits=(
            EditSpec(
                old="ext_st_wcb_match[i] = (wcb_q[i].state inside {WCB_OPEN, WCB_DRAIN, WCB_WAIT_CMPL})",
                new="ext_st_wcb_match[i] = (wcb_q[i].state inside {WCB_OPEN, WCB_DRAIN})",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M38_plru_hit_update_drop",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:gen_plru",
        suite="plru",
        description="A read hit does not update the replacement tree",
        edits=(
            EditSpec(
                old="          if (load_hit_fire && hit_node[n])      plru_q[req_set][n]          <= hit_dir[n];\n",
                new="",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M39_pf_wcb_ignored",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_in_wcb",
        suite="core_pf",
        description="A line with own stores in the WCB is prefetched: memory still has the old data",
        edits=(
            EditSpec(
                old="(!pf_in_region || pf_present || pf_in_wcb);",
                new="(!pf_in_region || pf_present);",
            ),
            EditSpec(
                old="!pf_present && !pf_in_wcb && pf_allow_i",
                new="!pf_present && pf_allow_i",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M40_pf_store_race",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_alloc",
        suite="core_pf",
        description="A store to the line is accepted in the cycle in which the prefetch takes its MSHR",
        edits=(
            EditSpec(
                old=" &&\n                        !((store_wcb_fire || store_uc_fire) && (req_line == pf_line_q));",
                new=";",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M41_pf_page_cross",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_trigger",
        suite="core_pf",
        description="The prefetch runs on into the next 4 KiB page",
        edits=(
            EditSpec(
                old="(load_miss_fire || stream_use) && !(&req_line[PAGE_LINE_W-1:0]);",
                new="(load_miss_fire || stream_use);",
            ),
            EditSpec(
                old="{req_line[LINE_ADDR_W-1:PAGE_LINE_W], req_line[PAGE_LINE_W-1:0] + 1'b1};",
                new="req_line + 1'b1;",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M42_pf_mshr_leak",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:section 8D",
        suite="core_pf",
        description="A refused prefetch keeps its MSHR after the last beat",
        edits=(
            EditSpec(
                old="if (PREFETCH && (mshr_q[rd_rsp_id_i].waiter_mask == '0) &&",
                new="if (PREFETCH && (mshr_q[rd_rsp_id_i].waiter_mask == '0) && !mshr_q[rd_rsp_id_i].no_install &&",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M43_pf_gate_ignored",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_alloc",
        suite="core_pf",
        description="Prefetch while a scalar store that has sent its snoop is still on its way to memory",
        edits=(
            EditSpec(
                old="!pf_in_wcb && pf_allow_i &&",
                new="!pf_in_wcb &&",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M44_pf_mshr_ignored",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_present",
        suite="core_pf",
        description="A line that an MSHR reads already is prefetched as well",
        edits=(
            EditSpec(
                old="        else if (!mshr_q[m].is_uncached && (mshr_q[m].line_addr == pf_line_q)) pf_present = 1'b1;\n",
                new="",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M45_pf_region_ignored",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_in_region",
        suite="core_pf",
        description="Prefetch outside ordinary memory",
        edits=(
            EditSpec(
                old="(pf_addr >= PF_REGION_BASE) && ((pf_addr - PF_REGION_BASE) < PF_REGION_LENGTH);",
                new="1'b1;",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M46_pf_join_lost",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:section 8D",
        suite="core_pf",
        description="A load that joins a prefetch in its last beat is never answered",
        edits=(
            EditSpec(
                old="(mshr_q[rd_rsp_id_i].waiter_mask == '0) &&\n              !(load_merge_fire && (mshr_merge_idx == rd_rsp_id_i))) begin",
                new="(mshr_q[rd_rsp_id_i].waiter_mask == '0)) begin",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M47_pf_cache_ignored",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_present",
        suite="core_pf",
        description="A line that is in the cache already is prefetched again",
        edits=(
            EditSpec(
                old="      pf_present    = probe_hit;\n",
                new="      pf_present    = 1'b0;\n",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M48_pf_snoop_port",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:probe_line",
        suite="core_pf",
        description="A waiting prefetch takes the tag port from a snoop",
        edits=(
            EditSpec(
                old="(PREFETCH && !snp_req_valid_i) ?",
                new="(PREFETCH && pf_req_q) ?",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M49_pf_no_reserve",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_alloc",
        suite="core_pf",
        description="Prefetches take the last free MSHRs",
        edits=(
            EditSpec(
                old="(mshr_free_cnt > (MSHR_IDX_W+1)'(PF_RESERVE))",
                new="(mshr_free_cnt != '0)",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M50_pf_gate_unconnected",
        target_file="vlsu_vl1d_axi_adapter.sv",
        target_line_hint="vlsu_vl1d_axi_adapter.sv:i_core.pf_allow_i",
        suite="fuzz_pf",
        description="The adapter does not pass the scalar store gate on to the prefetcher",
        edits=(
            EditSpec(
                old=".pf_allow_i          (host_stbuf_empty_i),",
                new=".pf_allow_i          (1'b1),",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M51_pf_stream_dead",
        target_file="vl1d_wcb_core.sv",
        target_line_hint="vl1d_wcb_core.sv:pf_trigger",
        suite="coherence_pf",
        description="The first use of a prefetched line does not prefetch the next one",
        edits=(
            EditSpec(
                old="(load_miss_fire || stream_use) && !(",
                new="load_miss_fire && !(",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M52_bridge_done_without_aw",
        target_file="vl1d_axi4_bridge.sv",
        target_line_hint="vl1d_axi4_bridge.sv:wr_data_done_o",
        suite="fuzz",
        description="A write whose data goes first ends before its address is taken",
        edits=(
            EditSpec(
                old="wr_active_q && (wr_aw_done_q || aw_hs) && (wr_w_done_q",
                new="wr_active_q && (wr_w_done_q",
            ),
        ),
    ),
    MutantSpec(
        mutant_id="M53_bridge_inval_queue_overflow",
        target_file="vl1d_axi4_bridge.sv",
        target_line_hint="vl1d_axi4_bridge.sv:push",
        suite="fuzz",
        description="Host invalidations are queued although the queue is full",
        edits=(
            EditSpec(
                old="(push_uc || push_line) && !q_full;",
                new="(push_uc || push_line);",
            ),
        ),
    ),
]


def copy_vlsu_rtl(dst_rtl_dir: Path) -> None:
    if dst_rtl_dir.exists():
        shutil.rmtree(dst_rtl_dir)
    shutil.copytree(VLSU_SRC_DIR, dst_rtl_dir)


def apply_mutant(rtl_dir: Path, spec: MutantSpec) -> str:
    """Apply mutant edits to isolated copy and return unified diff. Asserts >=1 non-comment RTL line changed."""
    target_path = rtl_dir / spec.target_file
    if not target_path.exists():
        raise FileNotFoundError(f"Mutant target missing in copy: {target_path}")

    orig_text = target_path.read_text(encoding="utf-8")
    new_text = orig_text

    for idx, edit in enumerate(spec.edits):
        occ = new_text.count(edit.old)
        if occ != edit.count:
            raise RuntimeError(
                f"Mutant {spec.mutant_id} edit #{idx} matched {occ} times (expected {edit.count}) in {spec.target_file}"
            )
        new_text = new_text.replace(edit.old, edit.new, edit.count)

    diff_lines = list(
        difflib.unified_diff(
            orig_text.splitlines(keepends=True),
            new_text.splitlines(keepends=True),
            fromfile=f"a/core/vlsu/{spec.target_file}",
            tofile=f"b/core/vlsu/{spec.target_file}",
            n=1,
        )
    )
    if not diff_lines:
        raise RuntimeError(f"Mutant {spec.mutant_id} produced an empty diff!")

    # Verify at least one non-comment RTL line changed
    non_comment_changes = 0
    for dl in diff_lines:
        if dl.startswith(("+++", "---", "@@")):
            continue
        if dl.startswith(("+", "-")):
            stripped = dl[1:].strip()
            if stripped and not stripped.startswith("//"):
                non_comment_changes += 1
    if non_comment_changes < 1:
        raise RuntimeError(f"Mutant {spec.mutant_id} did not modify any non-comment RTL line!")

    target_path.write_text(new_text, encoding="utf-8")
    return "".join(diff_lines)


VERILATOR_COMMON_FLAGS = [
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
]


def build_stress_tb(rtl_dir: Path, obj_dir: Path, jobs: int) -> Tuple[bool, Optional[Path], str]:
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    sv_files = [
        REPO_DIR / "core" / "cvxif_example" / "include" / "cvxif_instr_pkg.sv",
        REPO_DIR / "core" / "cvxif_example" / "compressed_instr_decoder.sv",
        REPO_DIR / "core" / "cvxif_example" / "instr_decoder.sv",
        REPO_DIR / "core" / "cvxif_example" / "copro_alu.sv",
        REPO_DIR / "core" / "cvxif_example" / "cvxif_example_coprocessor.sv",
        rtl_dir / "vpu_pkg.sv",
        rtl_dir / "vlsu_if_pkg.sv",
        rtl_dir / "vpu_vrf.sv",
        rtl_dir / "vpu_mul64.sv",
        rtl_dir / "vpu_valu.sv",
        rtl_dir / "vlsu_core.sv",
        rtl_dir / "vpu_sequencer.sv",
        rtl_dir / "vpu_portable_top.sv",
        rtl_dir / "vlsu_cvxif_adapter.sv",
        rtl_dir / "vlsu_hpdcache_adapter.sv",
        rtl_dir / "vlsu_top.sv",
        SCRIPT_DIR / "tb_vlsu_stress_wrap.sv",
    ]
    cpp_file = SCRIPT_DIR / "tb_vlsu_stress.cpp"
    cmd = (
        [
            "verilator",
            "--cc",
            "--exe",
            "--build",
            "-j",
            str(jobs),
            "--Mdir",
            str(obj_dir),
            "--top-module",
            "tb_vlsu_stress_wrap",
            f"-I{REPO_DIR / 'core' / 'include'}",
        ]
        + VERILATOR_COMMON_FLAGS
        + ["-CFLAGS", "-O2 -std=c++17"]
        + [str(f) for f in sv_files]
        + [str(cpp_file)]
    )
    res = subprocess.run(cmd, cwd=REPO_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    exe = obj_dir / "Vtb_vlsu_stress_wrap"
    ok = (res.returncode == 0) and exe.exists()
    return ok, (exe if ok else None), res.stdout


def build_order_sync_tb(rtl_dir: Path, obj_dir: Path, jobs: int) -> Tuple[bool, Optional[Path], str]:
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    sv_files = [
        rtl_dir / "vpu_pkg.sv",
        rtl_dir / "vlsu_if_pkg.sv",
        rtl_dir / "vpu_vrf.sv",
        rtl_dir / "vpu_mul64.sv",
        rtl_dir / "vpu_valu.sv",
        rtl_dir / "vlsu_core.sv",
        rtl_dir / "vpu_sequencer.sv",
        rtl_dir / "vpu_portable_top.sv",
        SCRIPT_DIR / "tb_vlsu_order_sync.sv",
    ]
    cpp_file = SCRIPT_DIR / "tb_vlsu_order_sync.cpp"
    cmd = (
        [
            "verilator",
            "--cc",
            "--exe",
            "--build",
            "-j",
            str(jobs),
            "--Mdir",
            str(obj_dir),
            "--top-module",
            "tb_vlsu_order_sync",
        ]
        + VERILATOR_COMMON_FLAGS
        + ["-CFLAGS", "-O2 -std=c++17"]
        + [str(f) for f in sv_files]
        + [str(cpp_file)]
    )
    res = subprocess.run(cmd, cwd=REPO_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    exe = obj_dir / "Vtb_vlsu_order_sync"
    ok = (res.returncode == 0) and exe.exists()
    return ok, (exe if ok else None), res.stdout


def build_coherence_tb(rtl_dir: Path, obj_dir: Path, jobs: int, cpp: str = "tb_vlsu_vl1d_coherence.cpp",
                       ways: int = 4, extra: List[Path] = (), opt: str = "-O2",
                       prefetch: bool = False) -> Tuple[bool, Optional[Path], str]:
    """Bench on vpu_portable_top + vlsu_vl1d_axi_adapter, with the skid assertions enabled."""
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    top = "tb_vlsu_vl1d_coherence_wrap"
    names = ["vpu_pkg", "vlsu_if_pkg", "vpu_vrf", "vpu_mul64", "vpu_valu", "vlsu_core", "vpu_sequencer",
             "vpu_portable_top"]
    cmd = (
        ["verilator", "--cc", "--exe", "--build", "--assert", "-j", str(jobs), "--Mdir", str(obj_dir), "--top-module", top,
         f"-GVL1D_WAYS={ways}", f"-GPREFETCH={int(prefetch)}"]
        + (["-DTB_NO_VPU"] if cpp in ("tb_vlsu_vl1d_plru.cpp", "tb_vlsu_vl1d_fuzz.cpp") else [])
        + VERILATOR_COMMON_FLAGS
        + ["-CFLAGS", f"{opt} -std=c++17 -DVL1D_WAYS={ways} -DPREFETCH={int(prefetch)}"]
        + [str(rtl_dir / f"{n}.sv") for n in names]
        + [str(rtl_dir / f) for f in stress.VL1D_SRCS]
        + [str(SCRIPT_DIR / f"{top}.sv"), *map(str, extra), str(SCRIPT_DIR / cpp)]
    )
    res = subprocess.run(cmd, cwd=REPO_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    exe = obj_dir / f"V{top}"
    ok = (res.returncode == 0) and exe.exists()
    return ok, (exe if ok else None), res.stdout


def build_plru_tb(rtl_dir: Path, obj_dir: Path, jobs: int, ways: int = 4) -> Tuple[bool, Optional[Path], str]:
    """Replacement bench P1-P4 for one way count."""
    return build_coherence_tb(rtl_dir, obj_dir, jobs, "tb_vlsu_vl1d_plru.cpp", ways)


def build_core_tb(rtl_dir: Path, obj_dir: Path, jobs: int, opt: str = "-O2",
                  extra: List[Path] = (), prefetch: bool = False) -> Tuple[bool, Optional[Path], str]:
    """vl1d_wcb_core alone at its own interface."""
    if obj_dir.exists():
        shutil.rmtree(obj_dir)
    top = "tb_vl1d_wcb_core_wrap"
    cmd = (
        ["verilator", "--cc", "--exe", "--build", "--assert", "-j", str(jobs), "--Mdir", str(obj_dir), "--top-module", top,
         f"-GPREFETCH={int(prefetch)}"]
        + VERILATOR_COMMON_FLAGS
        + ["-CFLAGS", f"{opt} -std=c++17 -DPREFETCH={int(prefetch)}"]
        + [str(rtl_dir / "vlsu_if_pkg.sv"), str(rtl_dir / "vl1d_wcb_core.sv")]
        + [str(SCRIPT_DIR / f"{top}.sv"), *map(str, extra), str(SCRIPT_DIR / "tb_vl1d_wcb_core.cpp")]
    )
    res = subprocess.run(cmd, cwd=REPO_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    exe = obj_dir / f"V{top}"
    ok = (res.returncode == 0) and exe.exists()
    return ok, (exe if ok else None), res.stdout


def run_coherence_check(exe: Path, timeout_s: int, name: str = "coherence C1-C13",
                        args: List[str] = ()) -> Tuple[bool, Optional[dict], str]:
    timed_out = False
    try:
        res = subprocess.run([str(exe), *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout_s)
        out, rc = res.stdout, res.returncode
    except subprocess.TimeoutExpired as e:
        out = e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or "")
        rc, timed_out = -1, True
    if rc == 0 and not timed_out:
        return True, None, out
    kind, cyc, sig = classify_failure(out, timed_out)
    for line in out.splitlines():
        if "%Error" in line or "] FAIL" in line or "FAIL [" in line:
            sig = line.strip()
            break
    return False, {"status": kind, "test": name, "seed": "-", "cycle": cyc, "signature": sig}, out


PLRU_WAYS = (1, 2, 4, 8)

# Benches of the vL1D with the rules of vl1d_sva.sv bound: suite -> (source, PREFETCH)
SVA_SUITES = {
    "core_pf": ("tb_vl1d_wcb_core.cpp", True),
    "coherence_pf": ("tb_vlsu_vl1d_coherence.cpp", True),
    "fuzz": ("tb_vlsu_vl1d_fuzz.cpp", False),
    "fuzz_pf": ("tb_vlsu_vl1d_fuzz.cpp", True),
}


def build_sva_suite(suite: str, rtl_dir: Path, mdir: Path, jobs: int) -> Tuple[bool, Optional[Path], str]:
    cpp, prefetch = SVA_SUITES[suite]
    sva = [SCRIPT_DIR / "vl1d_sva.sv"]
    if cpp == "tb_vl1d_wcb_core.cpp":
        return build_core_tb(rtl_dir, mdir / f"obj_{suite}", jobs, "-O1", sva, prefetch)
    return build_coherence_tb(rtl_dir, mdir / f"obj_{suite}", jobs, cpp, 4, sva, "-O1", prefetch)


def classify_failure(stdout: str, timed_out: bool) -> Tuple[str, str, str]:
    """Return (kill_kind, cycle_str, signature_line)."""
    if timed_out:
        return "KILLED (TIMEOUT)", "wall-timeout", "Simulation exceeded per-run timeout (deadlock/livelock)"

    sig_line = ""
    # Prefer specific checker/protocol FAIL [...] diagnostics over the top-level summary line
    for line in stdout.splitlines():
        s = line.strip()
        if "FAIL [" in s:
            sig_line = s
            break
    if not sig_line:
        for line in stdout.splitlines():
            s = line.strip()
            if "ERROR:" in s or "FAIL:" in s or "result=FAIL" in s or "ERROR" in s:
                sig_line = s
                break
    if not sig_line:
        lines = [ln.strip() for ln in stdout.splitlines() if ln.strip()]
        sig_line = lines[-1] if lines else "Non-zero exit code with empty output"

    cyc_m = re.search(r"cycle=(\d+)", sig_line)
    if not cyc_m:
        cyc_m = re.search(r"cycles=(\d+)", stdout)
    cyc_str = f"cyc {cyc_m.group(1)}" if cyc_m else "cyc ?"

    if "TIMEOUT_OR_DEADLOCK" in sig_line:
        kind = "KILLED (TIMEOUT)"
    elif "EXPECTED_ILLEGAL_ACCEPTED" in sig_line or "ILLEGAL_INSTR_REJECT" in sig_line:
        kind = "KILLED (ILLEGAL)"
    elif any(
        tok in sig_line
        for tok in ("MEM_MISMATCH", "VRF_MISMATCH", "XIF_SCALAR_WB_MISMATCH", "UNALIGNED_BE")
    ):
        kind = "KILLED (MISMATCH)"
    else:
        kind = "KILLED (ASSERT)"

    return kind, cyc_str, sig_line


def prepare_golden_artifacts(golden_dir: Path) -> Dict[str, Tuple[Path, Path, Path, Path, Dict[str, int]]]:
    golden_dir.mkdir(parents=True, exist_ok=True)
    init_mem = stress.make_initial_memory()
    artifacts: Dict[str, Tuple[Path, Path, Path, Path, Dict[str, int]]] = {}
    for test_label, asm_file in stress.TEST_LIST:
        artifacts[test_label] = stress.generate_golden_artifacts(
            test_label, asm_file, init_mem, golden_dir
        )
    return artifacts


def run_stress_suite(
    exe: Path,
    golden: Dict[str, Tuple[Path, Path, Path, Path, Dict[str, int]]],
    timeout_s: int,
    fail_fast: bool,
) -> Tuple[bool, int, int, Optional[dict]]:
    """Run every stress program x 4 seeds. Returns (all_passed, passed_cnt, total_cnt, first_fail_info)."""
    passed = 0
    total = len(stress.TEST_LIST) * len(stress.SEED_CONFIGS)
    first_fail: Optional[dict] = None

    for test_label, _asm_file in stress.TEST_LIST:
        ops_p, init_p, gmem_p, gvrf_p, meta = golden[test_label]
        for seed, profile, commit_delay, seed_lbl in stress.SEED_CONFIGS:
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
                hex(stress.MEM_BASE),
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
                    hex(stress.FAULT_BASE),
                    "--fault-size",
                    hex(stress.FAULT_SIZE),
                    "--exp-ff-trunc",
                    str(meta["exp_ff_trunc"]),
                    "--exp-ff-exc",
                    str(meta["exp_ff_exc"]),
                ]
            if meta["check_vstart"]:
                cmd.append("--check-vstart")
            if meta["check_vl_final"]:
                cmd.append("--check-vl-final")
            timed_out = False
            try:
                res = subprocess.run(
                    cmd,
                    cwd=REPO_DIR,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    timeout=timeout_s,
                )
                rc = res.returncode
                out = res.stdout
            except subprocess.TimeoutExpired as exc:
                timed_out = True
                rc = -1
                out = (exc.stdout.decode("utf-8", errors="replace") if isinstance(exc.stdout, bytes) else (exc.stdout or ""))

            ok = (not timed_out) and (rc == 0) and ("result=PASS" in out)
            if ok:
                passed += 1
            else:
                kind, cyc_str, sig_line = classify_failure(out, timed_out)
                if first_fail is None:
                    first_fail = {
                        "status": kind,
                        "test": test_label,
                        "seed": seed_lbl,
                        "cycle": cyc_str,
                        "signature": sig_line,
                        "raw_output": out,
                    }
                if fail_fast:
                    return False, passed, total, first_fail

    return (first_fail is None), passed, total, first_fail


def run_order_sync_check(exe: Path, timeout_s: int) -> Tuple[bool, Optional[dict], str]:
    timed_out = False
    try:
        res = subprocess.run(
            [str(exe)],
            cwd=REPO_DIR,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout_s,
        )
        rc = res.returncode
        out = res.stdout
    except subprocess.TimeoutExpired as exc:
        timed_out = True
        rc = -1
        out = (exc.stdout.decode("utf-8", errors="replace") if isinstance(exc.stdout, bytes) else (exc.stdout or ""))

    ok = (not timed_out) and (rc == 0) and ("result=PASS" in out)
    if ok:
        return True, None, out

    kind, cyc_str, sig_line = classify_failure(out, timed_out)
    fail_info = {
        "status": kind,
        "test": "tb_vlsu_order_sync",
        "seed": "deterministic",
        "cycle": cyc_str,
        "signature": sig_line,
        "raw_output": out,
    }
    return False, fail_info, out


def run_baseline(golden: Dict[str, Tuple[Path, Path, Path, Path, Dict[str, int]]], jobs: int, timeout_s: int) -> dict:
    print("\n" + "=" * 78)
    print("[M0_baseline] Verifying unmutated copy of core/vlsu/ (stress + coherence + replacement + vL1D with SVA + order_sync)")
    print("=" * 78)
    mdir = MUT_BUILD_DIR / "M0_baseline"
    rtl_dir = mdir / "rtl"
    copy_vlsu_rtl(rtl_dir)

    t0 = time.time()
    ok_s, exe_s, log_s = build_stress_tb(rtl_dir, mdir / "obj_stress", jobs)
    (mdir / "build_stress.log").write_text(log_s, encoding="utf-8")
    if not ok_s or exe_s is None:
        print("[M0_baseline] ERROR: Stress TB failed to compile!")
        print(log_s[-1500:])
        return {"passed": False, "compile_stress": False}

    ok_o, exe_o, log_o = build_order_sync_tb(rtl_dir, mdir / "obj_order_sync", jobs)
    (mdir / "build_order_sync.log").write_text(log_o, encoding="utf-8")
    if not ok_o or exe_o is None:
        print("[M0_baseline] ERROR: Order-sync TB failed to compile!")
        print(log_o[-1500:])
        return {"passed": False, "compile_order_sync": False}

    ok_c, exe_c, log_c = build_coherence_tb(rtl_dir, mdir / "obj_coherence", jobs)
    (mdir / "build_coherence.log").write_text(log_c, encoding="utf-8")
    if not ok_c or exe_c is None:
        print("[M0_baseline] ERROR: Coherence TB failed to compile!")
        print(log_c[-1500:])
        return {"passed": False, "compile_coherence": False}
    c_ok, c_fail, _c_out = run_coherence_check(exe_c, timeout_s)
    print(f"[M0_baseline] Coherence TB : {'PASS' if c_ok else 'FAIL: ' + c_fail['signature']}")

    p_ok = True
    for ways in PLRU_WAYS:
        built, exe_p, log_p = build_plru_tb(rtl_dir, mdir / f"obj_plru_w{ways}", jobs, ways)
        (mdir / f"build_plru_w{ways}.log").write_text(log_p, encoding="utf-8")
        if not built or exe_p is None:
            print(f"[M0_baseline] ERROR: Replacement TB failed to compile for {ways} ways!")
            print(log_p[-1500:])
            return {"passed": False, "compile_plru": False}
        ok, fail, _out = run_coherence_check(exe_p, timeout_s, "vl1d_plru P1-P4")
        print(f"[M0_baseline] Replacement TB, {ways} ways: {'PASS' if ok else 'FAIL: ' + fail['signature']}")
        p_ok &= ok

    for suite in SVA_SUITES:
        built, exe_v, log_v = build_sva_suite(suite, rtl_dir, mdir, jobs)
        (mdir / f"build_{suite}.log").write_text(log_v, encoding="utf-8")
        if not built or exe_v is None:
            print(f"[M0_baseline] ERROR: {suite} failed to compile!")
            print(log_v[-1500:])
            return {"passed": False, f"compile_{suite}": False}
        ok, fail, out = run_coherence_check(exe_v, timeout_s, suite)
        ok &= "[vl1d_sva]" in out  # rules that were not bound say nothing
        print(f"[M0_baseline] {suite:<13}: {'PASS' if ok else 'FAIL: ' + (fail['signature'] if fail else 'vl1d_sva did not report')}")
        p_ok &= ok

    s_ok, s_pass, s_tot, s_fail = run_stress_suite(exe_s, golden, timeout_s, fail_fast=False)
    o_ok, o_fail, o_out = run_order_sync_check(exe_o, timeout_s)
    dt = time.time() - t0

    print(f"[M0_baseline] Stress Suite : {s_pass}/{s_tot} {'PASS' if s_ok else 'FAIL'}")
    print(f"[M0_baseline] Order-Sync TB: {'PASS' if o_ok else 'FAIL'} | {o_out.strip().splitlines()[0] if o_out.strip() else ''}")
    print(f"[M0_baseline] Elapsed      : {dt:.1f}s")
    if not s_ok and s_fail:
        print(f"[M0_baseline] First stress failure: {s_fail['test']} ({s_fail['seed']}): {s_fail['signature']}")
    if not o_ok and o_fail:
        print(f"[M0_baseline] Order-sync failure: {o_fail['signature']}")

    return {
        "passed": s_ok and o_ok and c_ok and p_ok,
        "stress_passed": s_pass,
        "stress_total": s_tot,
        "order_sync_passed": o_ok,
        "order_sync_line": o_out.strip().splitlines()[0] if o_out.strip() else "",
        "elapsed_s": round(dt, 2),
    }


def run_single_mutant(
    spec: MutantSpec,
    golden: Dict[str, Tuple[Path, Path, Path, Path, Dict[str, int]]],
    jobs: int,
    timeout_s: int,
) -> dict:
    print("\n" + "-" * 78)
    print(f"[{spec.mutant_id}] Target: {spec.target_line_hint} | Suite: {spec.suite}")
    print(f"  Desc: {spec.description}")

    mdir = MUT_BUILD_DIR / spec.mutant_id
    rtl_dir = mdir / "rtl"
    copy_vlsu_rtl(rtl_dir)
    diff_text = apply_mutant(rtl_dir, spec)
    (mdir / "patch.diff").write_text(diff_text, encoding="utf-8")

    print("  Unified Diff:")
    for dl in diff_text.splitlines():
        print(f"    {dl}")

    t0 = time.time()
    if spec.suite == "stress":
        c_ok, exe, clog = build_stress_tb(rtl_dir, mdir / "obj_stress", jobs)
    elif spec.suite == "order_sync":
        c_ok, exe, clog = build_order_sync_tb(rtl_dir, mdir / "obj_order_sync", jobs)
    elif spec.suite == "coherence":
        c_ok, exe, clog = build_coherence_tb(rtl_dir, mdir / "obj_coherence", jobs)
    elif spec.suite == "plru":
        c_ok, exe, clog = build_plru_tb(rtl_dir, mdir / "obj_plru", jobs)
    elif spec.suite in SVA_SUITES:
        c_ok, exe, clog = build_sva_suite(spec.suite, rtl_dir, mdir, jobs)
    else:
        raise ValueError(f"Unknown suite {spec.suite}")
    (mdir / "compile.log").write_text(clog, encoding="utf-8")

    if not c_ok or exe is None:
        print(f"  Compile: FAIL (INVALID MUTANT - never counted as KILLED!)")
        print(clog[-1500:])
        return {
            "mutant_id": spec.mutant_id,
            "target": spec.target_line_hint,
            "suite": spec.suite,
            "compile": "FAIL",
            "status": "INVALID (COMPILE_ERROR)",
            "first_killer": "-",
            "signature": "Verilator compilation failed (see compile.log)",
            "diff": diff_text,
            "elapsed_s": round(time.time() - t0, 2),
        }

    print("  Compile: PASS (exit 0)")
    if spec.suite == "stress":
        all_pass, p_cnt, t_cnt, first_fail = run_stress_suite(exe, golden, timeout_s, fail_fast=True)
        if all_pass:
            status = "SURVIVED"
            first_killer = f"None ({p_cnt}/{t_cnt} passed)"
            signature = f"All {p_cnt}/{t_cnt} stress runs passed"
        else:
            assert first_fail is not None
            status = first_fail["status"]
            first_killer = f"{first_fail['test']} + {first_fail['seed']} + {first_fail['cycle']}"
            signature = first_fail["signature"]
            (mdir / "first_failure.log").write_text(first_fail["raw_output"], encoding="utf-8")
    else:
        if spec.suite == "order_sync":
            o_ok, o_fail, o_out = run_order_sync_check(exe, timeout_s)
        elif spec.suite == "plru":
            o_ok, o_fail, o_out = run_coherence_check(exe, timeout_s, "vl1d_plru P1-P4")
        elif spec.suite in SVA_SUITES:
            o_ok, o_fail, o_out = run_coherence_check(exe, timeout_s, spec.suite)
        else:
            o_ok, o_fail, o_out = run_coherence_check(exe, timeout_s)
        (mdir / f"{spec.suite}.log").write_text(o_out, encoding="utf-8")
        if o_ok:
            status = "SURVIVED"
            first_killer = f"None ({spec.suite} passed)"
            signature = o_out.strip().splitlines()[0] if o_out.strip() else "PASS"
        else:
            assert o_fail is not None
            status = o_fail["status"]
            first_killer = f"{o_fail['test']} + {o_fail['seed']} + {o_fail['cycle']}"
            signature = o_fail["signature"]

    dt = time.time() - t0
    print(f"  Result : {status} ({dt:.1f}s)")
    print(f"  Killer : {first_killer}")
    print(f"  Sig    : {signature}")

    return {
        "mutant_id": spec.mutant_id,
        "target": spec.target_line_hint,
        "suite": spec.suite,
        "compile": "PASS",
        "status": status,
        "first_killer": first_killer,
        "signature": signature,
        "diff": diff_text,
        "elapsed_s": round(dt, 2),
    }


def run_mutant_captured(job) -> Tuple[dict, str]:
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        res = run_single_mutant(*job)
    return res, buf.getvalue()


def main() -> int:
    parser = argparse.ArgumentParser(description="Non-destructive RTL Mutation Testing Suite for Portable VLSU")
    parser.add_argument("--mutant", type=str, default="", help="Run a specific mutant ID (or substring), or M0_baseline")
    parser.add_argument("--skip-baseline", action="store_true", help="Skip M0_baseline when re-running a single --mutant")
    parser.add_argument("--timeout", type=int, default=30, help="Hard per-simulation timeout in seconds (default: 30)")
    parser.add_argument("--jobs", type=int, default=min(4, os.cpu_count() or 4), help="Parallel compile jobs for Verilator --build")
    parser.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 4), help="Mutants built and run in parallel")
    args = parser.parse_args()

    MUT_BUILD_DIR.mkdir(parents=True, exist_ok=True)
    golden = prepare_golden_artifacts(MUT_BUILD_DIR / "golden")

    if args.mutant == "M0_baseline":
        base = run_baseline(golden, args.jobs, args.timeout)
        return 0 if base["passed"] else 1

    baseline_res: Optional[dict] = None
    if not (args.mutant and args.skip_baseline):
        baseline_res = run_baseline(golden, args.jobs, args.timeout)
        if not baseline_res["passed"]:
            print("\nABORTING: M0_baseline did not achieve 100% PASS! Fix baseline before mutation testing.")
            return 1

    selected = [
        m for m in MUTANT_CATALOG
        if (not args.mutant) or (args.mutant in m.mutant_id)
    ]
    if not selected:
        print(f"ERROR: No mutant matched '--mutant {args.mutant}'. Available:")
        for m in MUTANT_CATALOG:
            print(f"  - {m.mutant_id}")
        return 2

    # Mutants are independent (own RTL copy and build folder), so they run side by side
    results: List[dict] = []
    with ProcessPoolExecutor(args.workers) as pool:
        for res, text in pool.map(run_mutant_captured, [(spec, golden, 1, args.timeout) for spec in selected]):
            print(text, end="", flush=True)
            results.append(res)

    killed = sum(1 for r in results if r["status"].startswith("KILLED"))
    survived = sum(1 for r in results if r["status"] == "SURVIVED")
    invalid = sum(1 for r in results if r["status"].startswith("INVALID"))
    valid_total = len(results) - invalid
    score_pct = (100.0 * killed / valid_total) if valid_total > 0 else 0.0

    print("\n" + "=" * 110)
    print("VLSU RTL MUTATION TESTING SUMMARY")
    print("=" * 110)
    print(f"{'Mutant ID':<28} | {'Target File:Line':<34} | {'Compile':<7} | {'Status':<18} | {'First Killer'}")
    print("-" * 110)
    for r in results:
        print(
            f"{r['mutant_id']:<28} | {r['target']:<34} | {r['compile']:<7} | "
            f"{r['status']:<18} | {r['first_killer']}"
        )
    print("=" * 110)
    print(
        f"Overall Mutation Score: {killed} / {len(results)} KILLED "
        f"({score_pct:.1f}%), {survived} SURVIVED, {invalid} INVALID"
    )

    report_path = MUT_BUILD_DIR / "mutation_report.json"
    report_data = {
        "baseline": baseline_res,
        "results": results,
        "summary": {
            "killed": killed,
            "survived": survived,
            "invalid": invalid,
            "total": len(results),
            "score_pct": round(score_pct, 2),
        },
    }
    report_path.write_text(json.dumps(report_data, indent=2), encoding="utf-8")
    print(f"Report written to: {report_path}")

    return 2 if invalid > 0 else 0


if __name__ == "__main__":
    sys.exit(main())
