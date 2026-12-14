#!/usr/bin/env python3
"""Generate publication-quality Phase 3B benchmark figures from docs/vlsu_phase3b_benchmarks.md.

Reads both raw CSV datasets (+dram_latency=0 and +dram_latency=40, including
HPDcache L1D hit/miss/MPKI and VLSU Port 4 counters) directly from
docs/vlsu_phase3b_benchmarks.md and renders 4 figures as 300-DPI PNG + vector PDF
under docs/figures/.
"""

from __future__ import annotations

import csv
import io
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.lines import Line2D
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
MD_PATH = REPO_ROOT / "docs" / "vlsu_phase3b_benchmarks.md"
OUT_DIR = REPO_ROOT / "docs" / "figures"

BENCHMARKS = [
    ("bench_rvv_iaxpy", "iaxpy\n(Unit-Stride)"),
    ("bench_rvv_rgb2gray", "rgb2gray\n(Seg3 AoS)"),
    ("bench_rvv_sparse_gcs", "sparse_gcs\n(Indexed G/S)"),
    ("bench_rvv_transpose", "transpose\n(Strided 64B)"),
]

# Okabe-Ito colorblind-safe palette
PALETTE = {
    "blue": "#0072B2",
    "sky": "#56B4E9",
    "orange": "#E69F00",
    "vermilion": "#D55E00",
    "green": "#009E73",
    "purple": "#CC79A7",
    "slate": "#6E7781",
    "light_slate": "#B8C0C8",
    "charcoal": "#222222",
}


def setup_style() -> None:
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
        "font.size": 9.5,
        "axes.titlesize": 10.4,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.5,
        "axes.labelweight": "bold",
        "xtick.labelsize": 8.8,
        "ytick.labelsize": 8.8,
        "legend.fontsize": 8.4,
        "figure.titlesize": 11.4,
        "figure.titleweight": "bold",
        "axes.edgecolor": "#333333",
        "axes.linewidth": 0.8,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "grid.color": "#CCCCCC",
        "grid.linestyle": "--",
        "grid.linewidth": 0.6,
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
        "savefig.dpi": 300,
    })


def parse_csv_blocks(md_path: Path) -> tuple[dict[tuple[str, str], dict], dict[tuple[str, str], dict]]:
    text = md_path.read_text(encoding="utf-8")
    blocks = re.findall(r"```csv\s*\n(.*?)\n```", text, flags=re.DOTALL)
    if len(blocks) < 2:
        raise RuntimeError(f"Expected >=2 CSV code blocks in {md_path}, found {len(blocks)}")

    def to_dict(block: str) -> dict[tuple[str, str], dict]:
        rows: dict[tuple[str, str], dict] = {}
        reader = csv.DictReader(io.StringIO(block.strip()))
        for r in reader:
            parsed = {}
            for k, v in r.items():
                if k in ("benchmark", "config"):
                    parsed[k] = v.strip()
                elif k in ("cpi", "speedup_pct", "mpki"):
                    parsed[k] = float(v)
                else:
                    parsed[k] = int(v)
            rows[(parsed["benchmark"], parsed["config"])] = parsed
        return rows

    return to_dict(blocks[0]), to_dict(blocks[1])


def save_fig(fig: plt.Figure, stem: str) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "pdf"):
        out = OUT_DIR / f"{stem}.{ext}"
        fig.savefig(out, dpi=300, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)


def plot_fig1_speedup(lat0: dict, lat40: dict) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(11.6, 4.55), sharey=True)
    x = np.arange(len(BENCHMARKS))
    width = 0.27
    configs = [
        ("VLSU-Only", PALETTE["sky"]),
        ("AXI-Only", PALETTE["orange"]),
        ("Full 3-Tier", PALETTE["blue"]),
    ]

    panels = [
        (axes[0], lat0, "(a) 0-Cycle Ideal SRAM (+dram_latency=0)",
         "3-cycle AR watchdog adds minor overhead\nwhen DRAM latency = 0 cycles", (0.98, 0.97)),
        (axes[1], lat40, "(b) 40-Cycle Realistic DRAM (+dram_latency=40)",
         "Full 3-Tier wins 4/4 workloads (+5.5% to +20.2%)\nBeats VLSU-Only by +5.4% to +9.1%", (0.98, 0.97)),
    ]

    for ax, data, title, note, note_pos in panels:
        ax.grid(axis="y", zorder=0)
        ax.axhline(0.0, color="#222222", linewidth=0.95, zorder=2)

        for idx, (cfg, color) in enumerate(configs):
            vals = [data[(b, cfg)]["speedup_pct"] for b, _ in BENCHMARKS]
            offset = (idx - 1) * width
            edge_lw = 1.0 if cfg == "Full 3-Tier" else 0.6
            bars = ax.bar(
                x + offset, vals, width=width * 0.90, color=color,
                edgecolor="#222222", linewidth=edge_lw, label=cfg, zorder=3,
            )
            for b_i, (bar, v) in enumerate(zip(bars, vals)):
                va = "bottom" if v >= 0 else "top"
                dy = 0.45 if v >= 0 else -0.55
                dx_nudge = 0.0
                if data is lat40 and b_i == 3 and cfg == "AXI-Only":
                    dx_nudge = -0.025
                elif data is lat40 and b_i == 3 and cfg == "Full 3-Tier":
                    dx_nudge = 0.025
                weight = "bold" if (cfg == "Full 3-Tier" and data is lat40) else "normal"
                txt_color = "#004B7A" if (cfg == "Full 3-Tier" and data is lat40) else "#222222"
                ax.text(
                    bar.get_x() + bar.get_width() / 2.0 + dx_nudge,
                    v + dy,
                    f"{v:+.1f}%",
                    ha="center", va=va, fontsize=7.3, fontweight=weight, color=txt_color,
                )

        ax.set_title(title, pad=8)
        ax.set_xticks(x)
        ax.set_xticklabels([lbl for _, lbl in BENCHMARKS])
        ax.set_ylim(-8.8, 27.5)
        ax.text(
            note_pos[0], note_pos[1], note,
            transform=ax.transAxes, ha="right", va="top", fontsize=7.6,
            color="#333333",
            bbox=dict(boxstyle="round,pad=0.30", facecolor="#F7F9FB", edgecolor="#CCCCCC", linewidth=0.7),
        )

    axes[0].set_ylabel("Speedup vs. Baseline (%)")

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(
        handles, labels, loc="upper center", ncol=3, frameon=True,
        facecolor="white", edgecolor="#CCCCCC", bbox_to_anchor=(0.5, 0.945),
    )
    fig.suptitle(
        "Phase 3B End-to-End Speedup: 0-Cycle SRAM vs. 40-Cycle Main-Memory Latency",
        y=0.995,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.87])
    save_fig(fig, "fig1_speedup_0vs40")


def plot_fig2_l1d_hit_filter(lat40: dict) -> None:
    fig, ax = plt.subplots(figsize=(10.2, 4.9))
    ax.grid(axis="y", zorder=0)

    x = np.arange(len(BENCHMARKS))
    bar_w = 0.34
    gap = 0.04

    base_miss = np.array([lat40[(b, "Baseline")]["vlsu_rd_misses"] for b, _ in BENCHMARKS])
    base_hit = np.array([lat40[(b, "Baseline")]["vlsu_rd_hits"] for b, _ in BENCHMARKS])
    tier3_miss = np.array([lat40[(b, "Full 3-Tier")]["vlsu_rd_misses"] for b, _ in BENCHMARKS])
    tier3_hit = np.array([lat40[(b, "Full 3-Tier")]["vlsu_rd_hits"] for b, _ in BENCHMARKS])
    filtered_hit = base_hit - tier3_hit
    mpki_vals = [lat40[(b, "Full 3-Tier")]["mpki"] for b, _ in BENCHMARKS]

    pos_base = x - (bar_w / 2.0 + gap / 2.0)
    pos_3t = x + (bar_w / 2.0 + gap / 2.0)

    ax.bar(
        pos_base, base_miss, width=bar_w, color=PALETTE["vermilion"],
        edgecolor="#222222", linewidth=0.65, label="Compulsory L1D Read Misses (Invariant)", zorder=3,
    )
    ax.bar(
        pos_base, base_hit, bottom=base_miss, width=bar_w, color=PALETTE["blue"],
        edgecolor="#222222", linewidth=0.65, label="Served L1D Read Hits", zorder=3,
    )

    ax.bar(
        pos_3t, tier3_miss, width=bar_w, color=PALETTE["vermilion"],
        edgecolor="#222222", linewidth=0.65, zorder=3,
    )
    ax.bar(
        pos_3t, tier3_hit, bottom=tier3_miss, width=bar_w, color=PALETTE["blue"],
        edgecolor="#222222", linewidth=0.65, zorder=3,
    )
    ax.bar(
        pos_3t, filtered_hit, bottom=tier3_miss + tier3_hit, width=bar_w,
        color="#E6F5F0", edgecolor=PALETTE["green"], linewidth=1.1,
        linestyle="--", hatch="///", label="Filtered Redundant L1D Read Hits (Coalesced)", zorder=3,
    )

    for i in range(len(BENCHMARKS)):
        tot_base = base_miss[i] + base_hit[i]
        tot_3t = tier3_miss[i] + tier3_hit[i]
        red_pct = (filtered_hit[i] / base_hit[i]) * 100.0

        ax.text(pos_base[i], -62, "Base", ha="center", va="top", fontsize=7.6, color="#444444")
        ax.text(pos_3t[i], -62, "3-Tier", ha="center", va="top", fontsize=7.6, fontweight="bold", color="#004B7A")

        ax.text(
            pos_base[i], tot_base + 32, f"{tot_base:,}",
            ha="center", va="bottom", fontsize=8.0, color="#222222",
        )

        # Miss counts inside vermilion segments
        miss_fs = 7.5 if base_miss[i] >= 120 else 7.0
        ax.text(pos_base[i], base_miss[i] / 2.0, f"{base_miss[i]}", ha="center", va="center", fontsize=miss_fs, color="white", fontweight="bold", zorder=4)
        ax.text(pos_3t[i], tier3_miss[i] / 2.0, f"{tier3_miss[i]}", ha="center", va="center", fontsize=miss_fs, color="white", fontweight="bold", zorder=4)

        # Served read hit counts inside blue segments (both Base and 3-Tier)
        ax.text(
            pos_base[i], base_miss[i] + base_hit[i] / 2.0, f"{base_hit[i]:,}",
            ha="center", va="center", fontsize=7.8, color="white", fontweight="bold", zorder=4,
        )
        hit3_fs = 7.6 if tier3_hit[i] >= 180 else 6.8
        ax.text(
            pos_3t[i], tier3_miss[i] + tier3_hit[i] / 2.0, f"{tier3_hit[i]}",
            ha="center", va="center", fontsize=hit3_fs, color="white", fontweight="bold", zorder=4,
        )

        # Filtered hits reduction callout inside dashed green region
        mid_filt = tot_3t + filtered_hit[i] / 2.0
        ax.text(
            pos_3t[i], mid_filt, f"−{filtered_hit[i]:,}\n(−{red_pct:.1f}%)",
            ha="center", va="center", fontsize=7.6, fontweight="bold", color="#00664B",
            bbox=dict(boxstyle="round,pad=0.18", facecolor="white", edgecolor="none", alpha=0.84),
            zorder=5,
        )

        # Invariant MPKI badge
        ax.text(
            x[i], tot_base + 175, f"MPKI = {mpki_vals[i]:.2f} (invariant)",
            ha="center", va="bottom", fontsize=7.8, fontweight="bold", color="#5C2D0C",
            bbox=dict(boxstyle="round,pad=0.22", facecolor="#FFF4E8", edgecolor="#E6B89C", linewidth=0.7),
            zorder=5,
        )

    ax.set_ylabel("VLSU Port 4 L1D Load Accesses")
    ax.set_xticks(x)
    ax.set_xticklabels([lbl for _, lbl in BENCHMARKS])
    ax.tick_params(axis="x", pad=15)
    ax.set_ylim(0, 2480)
    ax.legend(loc="upper right", frameon=True, facecolor="white", edgecolor="#CCCCCC")
    ax.set_title(
        "VLSU Port 4 L1D Hit Filtering: Compulsory Misses & MPKI Stay Constant While Redundant Hits Drop 61.7%–93.3%",
        pad=11,
    )
    fig.tight_layout()
    save_fig(fig, "fig2_l1d_hit_filter")


def plot_fig3_axi_synergy(lat0: dict, lat40: dict) -> None:
    fig, (ax_ar, ax_aw) = plt.subplots(1, 2, figsize=(11.6, 4.75))
    x = np.arange(len(BENCHMARKS))
    w = 0.35

    # --- Panel (a): AXI4 AR bursts merged (AXI-Only vs Full 3-Tier at +dram_latency=40) ---
    ax_ar.grid(axis="y", zorder=0)
    ar_axi = [lat40[(b, "AXI-Only")]["merged_ar"] for b, _ in BENCHMARKS]
    ar_3t = [lat40[(b, "Full 3-Tier")]["merged_ar"] for b, _ in BENCHMARKS]
    ar_slv = [lat40[(b, "Full 3-Tier")]["slv_ar"] for b, _ in BENCHMARKS]

    b1 = ax_ar.bar(
        x - w / 2, ar_axi, width=w * 0.90, color=PALETTE["orange"],
        edgecolor="#222222", linewidth=0.65, label="AXI-Only", zorder=3,
    )
    b2 = ax_ar.bar(
        x + w / 2, ar_3t, width=w * 0.90, color=PALETTE["blue"],
        edgecolor="#222222", linewidth=0.85, label="Full 3-Tier (VLSU + AXI)", zorder=3,
    )

    badges = ["3.3×", "Unlocked\n(0→13)", "13.0×", "64B stride\n(non-contig.)"]
    for i, (bar1, bar2, v1, v2, slv, badge) in enumerate(zip(b1, b2, ar_axi, ar_3t, ar_slv, badges)):
        ax_ar.text(
            bar1.get_x() + bar1.get_width() / 2, v1 + 1.0, f"{v1}",
            ha="center", va="bottom", fontsize=8.0, color="#333333",
        )
        pct = (v2 / slv) * 100.0
        lbl2 = f"{v2}\n(−{pct:.1f}%)" if v2 > 0 else "0"
        ax_ar.text(
            bar2.get_x() + bar2.get_width() / 2, v2 + 1.0, lbl2,
            ha="center", va="bottom", fontsize=7.9, fontweight="bold",
            color="#004B7A" if v2 > 0 else "#666666",
        )
        top_y = max(v1, v2) + (8.4 if v2 > 0 else 4.2)
        if i < 3:
            ax_ar.text(
                x[i], top_y, badge,
                ha="center", va="bottom", fontsize=7.9, fontweight="bold", color="#00664B",
                bbox=dict(boxstyle="round,pad=0.22", facecolor="#E6F5F0", edgecolor=PALETTE["green"], linewidth=0.8),
                zorder=5,
            )
        else:
            ax_ar.text(
                x[i], top_y, badge,
                ha="center", va="bottom", fontsize=7.3, color="#666666",
                bbox=dict(boxstyle="round,pad=0.20", facecolor="#F4F4F4", edgecolor="#CCCCCC", linewidth=0.6),
                zorder=5,
            )

    ax_ar.set_title("(a) AXI4 AR Bursts Merged (+dram_latency=40)", pad=10)
    ax_ar.set_ylabel("Merged AXI4 Read Bursts (Count)")
    ax_ar.set_xticks(x)
    ax_ar.set_xticklabels([lbl for _, lbl in BENCHMARKS])
    ax_ar.set_ylim(0, 67)
    ax_ar.legend(loc="upper right", frameon=True, facecolor="white", edgecolor="#CCCCCC")

    # --- Panel (b): AXI4 AW writeback reduction (%) at 0-cycle vs 40-cycle DRAM ---
    ax_aw.grid(axis="y", zorder=0)
    aw_red0 = [lat0[(b, "Full 3-Tier")]["merged_aw"] / lat0[(b, "Full 3-Tier")]["slv_aw"] * 100.0 for b, _ in BENCHMARKS]
    aw_red40 = [lat40[(b, "Full 3-Tier")]["merged_aw"] / lat40[(b, "Full 3-Tier")]["slv_aw"] * 100.0 for b, _ in BENCHMARKS]
    aw_slv0 = [lat0[(b, "Full 3-Tier")]["slv_aw"] for b, _ in BENCHMARKS]
    aw_mst0 = [lat0[(b, "Full 3-Tier")]["mst_aw"] for b, _ in BENCHMARKS]
    aw_slv40 = [lat40[(b, "Full 3-Tier")]["slv_aw"] for b, _ in BENCHMARKS]
    aw_mst40 = [lat40[(b, "Full 3-Tier")]["mst_aw"] for b, _ in BENCHMARKS]

    ax_aw.axhline(50.0, color=PALETTE["vermilion"], linestyle=":", linewidth=1.3, zorder=2)

    ba = ax_aw.bar(
        x - w / 2, aw_red0, width=w * 0.88, color=PALETTE["green"],
        edgecolor="#222222", linewidth=0.65, label="0-Cycle SRAM (+dram_latency=0)", zorder=3,
    )
    bb = ax_aw.bar(
        x + w / 2, aw_red40, width=w * 0.88, color=PALETTE["purple"],
        edgecolor="#222222", linewidth=0.65, label="40-Cycle DRAM (+dram_latency=40)", zorder=3,
    )

    for bar, pct, s, m in zip(ba, aw_red0, aw_slv0, aw_mst0):
        cx = bar.get_x() + bar.get_width() / 2
        ax_aw.text(cx, pct + 1.1, f"−{pct:.1f}%", ha="center", va="bottom", fontsize=7.6, color="#005740", fontweight="bold")
        ax_aw.text(cx, pct / 2.0, f"{s}→{m}", ha="center", va="center", fontsize=7.2, color="white", fontweight="bold", rotation=90, zorder=4)

    for bar, pct, s, m in zip(bb, aw_red40, aw_slv40, aw_mst40):
        cx = bar.get_x() + bar.get_width() / 2
        if pct >= 22.0:
            ax_aw.text(cx, pct + 1.1, f"−{pct:.1f}%", ha="center", va="bottom", fontsize=7.6, color="#6B2B50", fontweight="bold")
            ax_aw.text(cx, pct / 2.0, f"{s}→{m}", ha="center", va="center", fontsize=7.2, color="white", fontweight="bold", rotation=90, zorder=4)
        else:
            ax_aw.text(cx, pct + 1.1, f"−{pct:.1f}%\n({s}→{m})", ha="center", va="bottom", fontsize=7.2, color="#6B2B50", fontweight="bold")

    ax_aw.set_title("(b) AXI4 AW Writeback Reduction (Full 3-Tier)", pad=10)
    ax_aw.set_ylabel("AW Writeback Transactions Reduced (%)")
    ax_aw.set_xticks(x)
    ax_aw.set_xticklabels([lbl for _, lbl in BENCHMARKS])
    ax_aw.set_ylim(0, 69)

    handles_aw, labels_aw = ax_aw.get_legend_handles_labels()
    max_line = Line2D([0], [0], color=PALETTE["vermilion"], linestyle=":", linewidth=1.5, label="2-Burst Merger Max (50%)")
    ax_aw.legend(
        handles_aw + [max_line], labels_aw + ["2-Burst Merger Max (50%)"],
        loc="upper right", frameon=True, facecolor="white", edgecolor="#CCCCCC", fontsize=7.8,
    )

    fig.suptitle(
        "Cross-Tier AXI4 Burst Merging: VLSU Coalescing Amplifies AR Merges 3.3×–13× & Halves Writebacks",
        y=1.00,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    save_fig(fig, "fig3_axi_cross_tier_synergy")


def plot_fig4_vlsu_valu_overlap(lat0: dict, lat40: dict) -> None:
    fig, (ax_busy, ax_ov) = plt.subplots(1, 2, figsize=(11.6, 4.75))
    x = np.arange(len(BENCHMARKS))

    # --- Panel (a): VLSU Busy Cycles (Baseline vs Full 3-Tier at lat=0 and lat=40) ---
    ax_busy.grid(axis="y", zorder=0)
    w4 = 0.20
    v_b0 = [lat0[(b, "Baseline")]["vlsu_busy_cycles"] / 1000.0 for b, _ in BENCHMARKS]
    v_30 = [lat0[(b, "Full 3-Tier")]["vlsu_busy_cycles"] / 1000.0 for b, _ in BENCHMARKS]
    v_b40 = [lat40[(b, "Baseline")]["vlsu_busy_cycles"] / 1000.0 for b, _ in BENCHMARKS]
    v_340 = [lat40[(b, "Full 3-Tier")]["vlsu_busy_cycles"] / 1000.0 for b, _ in BENCHMARKS]

    series = [
        (-1.5 * w4, v_b0, PALETTE["light_slate"], "", "Baseline (0-lat)"),
        (-0.5 * w4, v_30, PALETTE["sky"], "", "Full 3-Tier (0-lat)"),
        (0.5 * w4, v_b40, PALETTE["slate"], "//", "Baseline (40-lat)"),
        (1.5 * w4, v_340, PALETTE["blue"], "", "Full 3-Tier (40-lat)"),
    ]
    for dx, vals, color, hatch, label in series:
        bars = ax_busy.bar(
            x + dx, vals, width=w4 * 0.90, color=color,
            edgecolor="#222222", linewidth=0.6, hatch=hatch, label=label, zorder=3,
        )
        for bar, v in zip(bars, vals):
            ax_busy.text(
                bar.get_x() + bar.get_width() / 2, v + 0.45, f"{v:.1f}k",
                ha="center", va="bottom", fontsize=6.9, rotation=90, color="#222222",
            )

    ax_busy.set_title("(a) VLSU Engine Busy Time (kCycles)", pad=10)
    ax_busy.set_ylabel("VLSU Busy Cycles (×1,000)")
    ax_busy.set_xticks(x)
    ax_busy.set_xticklabels([lbl for _, lbl in BENCHMARKS])
    ax_busy.set_ylim(0, 32.5)
    ax_busy.legend(loc="upper center", ncol=2, frameon=True, facecolor="white", edgecolor="#CCCCCC", fontsize=7.8)

    # --- Panel (b): VALU Busy Cycles split into Concurrent Overlap vs Exposed VALU ---
    ax_ov.grid(axis="y", zorder=0)
    w2 = 0.34
    valu0 = np.array([lat0[(b, "Full 3-Tier")]["valu_busy_cycles"] for b, _ in BENCHMARKS])
    ov0 = np.array([lat0[(b, "Full 3-Tier")]["overlap_cycles"] for b, _ in BENCHMARKS])
    exp0 = valu0 - ov0

    valu40 = np.array([lat40[(b, "Full 3-Tier")]["valu_busy_cycles"] for b, _ in BENCHMARKS])
    ov40 = np.array([lat40[(b, "Full 3-Tier")]["overlap_cycles"] for b, _ in BENCHMARKS])
    exp40 = valu40 - ov40

    pos0 = x - 0.195
    pos40 = x + 0.195

    ax_ov.bar(
        pos0, ov0, width=w2 * 0.90, color=PALETTE["green"],
        edgecolor="#222222", linewidth=0.65, label="Concurrent VLSU ∩ VALU Overlap", zorder=3,
    )
    ax_ov.bar(
        pos0, exp0, bottom=ov0, width=w2 * 0.90, color=PALETTE["orange"],
        edgecolor="#222222", linewidth=0.65, label="Exposed (Non-Overlapped) VALU", zorder=3,
    )
    ax_ov.bar(
        pos40, ov40, width=w2 * 0.90, color=PALETTE["green"],
        edgecolor="#222222", linewidth=0.65, hatch="..", zorder=3,
    )
    ax_ov.bar(
        pos40, exp40, bottom=ov40, width=w2 * 0.90, color=PALETTE["orange"],
        edgecolor="#222222", linewidth=0.65, hatch="..", zorder=3,
    )

    for i in range(len(BENCHMARKS)):
        pct0 = ov0[i] / valu0[i] * 100.0
        pct40 = ov40[i] / valu40[i] * 100.0
        ax_ov.text(pos0[i], -2.6, "0-lat", ha="center", va="top", fontsize=7.4, color="#444444")
        ax_ov.text(pos40[i], -2.6, "40-lat", ha="center", va="top", fontsize=7.4, fontweight="bold", color="#222222")

        ax_ov.text(
            pos0[i] - 0.015, valu0[i] + 1.5, f"{ov0[i]}/{valu0[i]}\n({pct0:.1f}%)",
            ha="center", va="bottom", fontsize=7.2, fontweight="bold", color="#005740",
        )
        ax_ov.text(
            pos40[i] + 0.015, valu40[i] + 1.5, f"{ov40[i]}/{valu40[i]}\n({pct40:.1f}%)",
            ha="center", va="bottom", fontsize=7.2, fontweight="bold", color="#004B36",
        )

    ax_ov.set_title("(b) VALU Busy Cycles Hidden Behind VLSU (Full 3-Tier)", pad=10)
    ax_ov.set_ylabel("VALU Execution Cycles")
    ax_ov.set_xticks(x)
    ax_ov.set_xticklabels([lbl for _, lbl in BENCHMARKS])
    ax_ov.tick_params(axis="x", pad=14)
    ax_ov.set_ylim(0, 96)

    handles, labels = ax_ov.get_legend_handles_labels()
    hatch_patch = mpatches.Patch(facecolor="#EEEEEE", edgecolor="#222222", hatch="..", label="Dotted = 40-Cycle DRAM")
    ax_ov.legend(
        handles + [hatch_patch], labels + ["Dotted = 40-Cycle DRAM"],
        loc="upper center", ncol=1, frameon=True, facecolor="white", edgecolor="#CCCCCC", fontsize=7.7,
    )

    fig.suptitle(
        "Vector Engine Execution Breakdown: VLSU Busy Time & VLSU ∩ VALU Concurrency (50%–100% Overlap)",
        y=1.00,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    save_fig(fig, "fig4_vlsu_valu_overlap")


def main() -> None:
    setup_style()
    lat0, lat40 = parse_csv_blocks(MD_PATH)
    plot_fig1_speedup(lat0, lat40)
    plot_fig2_l1d_hit_filter(lat40)
    plot_fig3_axi_synergy(lat0, lat40)
    plot_fig4_vlsu_valu_overlap(lat0, lat40)
    print(f"Generated 4 figures (PNG + PDF) in {OUT_DIR}")


if __name__ == "__main__":
    main()
