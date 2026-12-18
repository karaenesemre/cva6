#!/usr/bin/env python3
"""
Clean Publication/Presentation-Grade Draw.io (.drawio) Microarchitecture
Diagram Generator for the Portable RVV 1.0 VPU / VLSU (`core/vlsu/`).

Generates `docs/vlsu_microarch_clean.drawio` optimized for papers and 16:9
slides:
  - Crisp 2-line architectural block labels (min 10 pt everywhere)
  - 90 px clear top routing corridor + left-aligned `vpu_portable_top` badge
    with ZERO wires passing through it
  - >= 100 px inter-lane channels (140 px between Lane 3 and Generic Memory IF)
  - Dedicated 170 px bottom feedback corridor strictly below all 4 swimlanes
    with 3 cleanly separated feedback tracks (40 px pitch)
  - Slim single-row parameter/legend footer strip

Built-in Programmatic Validation:
  1. Valid XML parse (xml.etree.ElementTree)
  2. 0 duplicate mxCell IDs
  3. 0 dangling edge source/target references
  4. 0 bounding-box overlaps across ALL foreground boxes & title banners
  5. 0 wire-vs-box interior intersections against any non-endpoint foreground
     box or title banner
  6. Minimum typography check (>= 10 pt everywhere)
"""

from __future__ import annotations

import re
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# ---------------------------------------------------------------------------
# Color Palette (Classic CVA6 Microarchitecture Style)
# ---------------------------------------------------------------------------
COL_TITLE_BG     = "#1A365D"
COL_BAND_BG      = "#FFFDE0"  # Soft yellow top vlsu_top adapter band
COL_BAND_STROKE  = "#B59B2A"
COL_CORE_BG      = "#FCFCFC"  # Portable core dashed outer container
COL_CORE_STROKE  = "#1A365D"

COL_LANE1_BG     = "#E6F7D9"  # Soft green: Decode, CSR & Legality
COL_LANE1_STROKE = "#4F8A32"

COL_LANE2_BG     = "#EBEBEB"  # Soft gray: Dispatch & Execution Queues
COL_LANE2_STROKE = "#666666"

COL_LANE3_BG     = "#D4E8FC"  # Soft blue: Coalescing, Unaligned & Arbiter
COL_LANE3_STROKE = "#326CA8"

COL_LANE4_BG     = "#FADAD8"  # Soft pink: VRF Writeback & Commit
COL_LANE4_STROKE = "#B84A47"

COL_SEP_BG       = "#FFFFFF"  # Vertical white separator bars
COL_SEP_STROKE   = "#2D3748"

COL_BOX_BG       = "#FFFFFF"
COL_BOX_STROKE   = "#2B3A4A"
COL_SLOT_BG      = "#F4F7FA"
COL_SLOT_STROKE  = "#64748B"
COL_BADGE_BG     = "#FFF5B8"
COL_BADGE_STROKE = "#9C7A00"

COL_WIRE_CTRL    = "#1F3A5F"  # Control / dispatch / scoreboard
COL_WIRE_DATA    = "#1B6E3A"  # Datapath / memory / VRF
COL_WIRE_MASK    = "#8E24AA"  # v0_mask [511:0]
COL_WIRE_EXC     = "#C62828"  # Completion / FF trunc / FF exc
COL_WIRE_ORDER   = "#C45B00"  # Ordering sync


@dataclass
class BoxRecord:
    cell_id: str
    label: str
    x: float
    y: float
    w: float
    h: float
    is_container: bool


class CleanDrawioBuilder:
    """Deterministic Draw.io XML builder with strict layout tracking."""

    def __init__(self, width: int = 2600, height: int = 1460, grid: int = 20) -> None:
        self.width = width
        self.height = height
        self.grid = grid

        self.mxfile = ET.Element(
            "mxfile",
            {
                "host": "Electron",
                "modified": "2026-12-18T00:00:00.000Z",
                "agent": "gen_vlsu_drawio_clean.py",
                "version": "24.7.17",
                "type": "device",
            },
        )
        diagram = ET.SubElement(
            self.mxfile,
            "diagram",
            {"id": "vlsu_microarch_clean_v1", "name": "Portable RVV 1.0 VPU / VLSU (Clean)"},
        )
        model = ET.SubElement(
            diagram,
            "mxGraphModel",
            {
                "dx": "1520",
                "dy": "880",
                "grid": "1",
                "gridSize": str(grid),
                "guides": "1",
                "tooltips": "1",
                "connect": "1",
                "arrows": "1",
                "fold": "1",
                "page": "1",
                "pageScale": "1",
                "pageWidth": str(width),
                "pageHeight": str(height),
                "math": "0",
                "shadow": "0",
                "background": "#FFFFFF",
            },
        )
        self.root = ET.SubElement(model, "root")
        ET.SubElement(self.root, "mxCell", {"id": "0"})
        ET.SubElement(self.root, "mxCell", {"id": "1", "parent": "0"})

        self._ids: set[str] = {"0", "1"}
        self.boxes: Dict[str, BoxRecord] = {}

    def _register_id(self, cell_id: str) -> None:
        if cell_id in self._ids:
            raise ValueError(f"Duplicate mxCell id: {cell_id}")
        self._ids.add(cell_id)

    def add_container(
        self,
        cell_id: str,
        label: str,
        x: float,
        y: float,
        w: float,
        h: float,
        fill: str,
        stroke: str,
        *,
        dashed: bool = False,
        stroke_width: float = 2.0,
        font_size: int = 12,
        align: str = "center",
        rounded: int = 1,
        extra_style: str = "",
    ) -> str:
        self._register_id(cell_id)
        dash_str = "dashed=1;dashPattern=8 4;" if dashed else "dashed=0;"
        style = (
            f"rounded={rounded};whiteSpace=wrap;html=1;container=0;collapsible=0;"
            f"fillColor={fill};strokeColor={stroke};strokeWidth={stroke_width};{dash_str}"
            f"verticalAlign=top;align={align};spacingTop=8;spacingLeft=12;spacingRight=12;"
            f"fontFamily=Helvetica;fontSize={font_size};fontStyle=1;fontColor=#1A202C;"
            f"{extra_style}"
        )
        cell = ET.SubElement(
            self.root,
            "mxCell",
            {"id": cell_id, "value": label, "style": style, "vertex": "1", "parent": "1"},
        )
        ET.SubElement(
            cell,
            "mxGeometry",
            {"x": str(x), "y": str(y), "width": str(w), "height": str(h), "as": "geometry"},
        )
        self.boxes[cell_id] = BoxRecord(cell_id, label, x, y, w, h, is_container=True)
        return cell_id

    def add_box(
        self,
        cell_id: str,
        title: str,
        subtitle: str = "",
        *,
        x: float,
        y: float,
        w: float,
        h: float,
        fill: str = COL_BOX_BG,
        stroke: str = COL_BOX_STROKE,
        stroke_width: float = 1.6,
        title_pt: int = 12,
        sub_pt: int = 10,
        align: str = "center",
        valign: str = "middle",
        rounded: int = 1,
        dashed: bool = False,
        font_color: str = "#1A202C",
        extra_style: str = "",
    ) -> str:
        self._register_id(cell_id)
        dash_str = "dashed=1;dashPattern=5 3;" if dashed else "dashed=0;"
        if subtitle:
            label = (
                f"<b style='font-size:{title_pt}px'>{title}</b><br/>"
                f"<span style='font-size:{sub_pt}px;color:#334155'>{subtitle}</span>"
            )
        else:
            label = f"<b style='font-size:{title_pt}px'>{title}</b>"
        style = (
            f"rounded={rounded};whiteSpace=wrap;html=1;"
            f"fillColor={fill};strokeColor={stroke};strokeWidth={stroke_width};{dash_str}"
            f"verticalAlign={valign};align={align};spacing=8;"
            f"fontFamily=Helvetica;fontSize={sub_pt};fontColor={font_color};"
            f"{extra_style}"
        )
        cell = ET.SubElement(
            self.root,
            "mxCell",
            {"id": cell_id, "value": label, "style": style, "vertex": "1", "parent": "1"},
        )
        ET.SubElement(
            cell,
            "mxGeometry",
            {"x": str(x), "y": str(y), "width": str(w), "height": str(h), "as": "geometry"},
        )
        self.boxes[cell_id] = BoxRecord(cell_id, label, x, y, w, h, is_container=False)
        return cell_id

    def add_queue_block(
        self,
        group_id: str,
        title: str,
        subtitle: str,
        slot_labels: List[str],
        *,
        x: float,
        y: float,
        w: float,
        h: float,
        stroke: str = COL_BOX_STROKE,
        slot_fill: str = COL_SLOT_BG,
    ) -> str:
        """
        Clean CVA6-style queue block: outer frame + crisp 2-line header +
        compact visual slot bars (zero Verilog dumps, min 10 pt).
        """
        self.add_container(
            group_id,
            "",
            x,
            y,
            w,
            h,
            fill=COL_BOX_BG,
            stroke=stroke,
            stroke_width=1.8,
            font_size=12,
        )
        hdr_h = 56
        self.add_box(
            f"{group_id}_hdr",
            title,
            subtitle,
            x=x + 8,
            y=y + 8,
            w=w - 16,
            h=hdr_h,
            fill=COL_BOX_BG,
            stroke="none",
            stroke_width=0,
            title_pt=12,
            sub_pt=10,
            extra_style="spacing=2;",
        )
        n = len(slot_labels)
        gap = 5
        top_y = y + 8 + hdr_h + 6
        avail_h = (y + h - 10) - top_y
        slot_h = max(20, int((avail_h - gap * (n - 1)) // n))
        for idx, slabel in enumerate(slot_labels):
            sy = top_y + idx * (slot_h + gap)
            self.add_box(
                f"{group_id}_s{idx}",
                slabel,
                x=x + 14,
                y=sy,
                w=w - 28,
                h=slot_h,
                fill=slot_fill,
                stroke=COL_SLOT_STROKE,
                stroke_width=1.0,
                title_pt=10,
                sub_pt=10,
                rounded=0,
                extra_style="fontStyle=0;spacing=2;",
            )
        return group_id

    def add_vr_badge(self, cell_id: str, x: float, y: float) -> str:
        """Compact 10 pt [V/R] valid/ready handshake badge."""
        return self.add_box(
            cell_id,
            "[V/R]",
            x=x,
            y=y,
            w=44,
            h=22,
            fill=COL_BADGE_BG,
            stroke=COL_BADGE_STROKE,
            stroke_width=1.2,
            title_pt=10,
            sub_pt=10,
            font_color="#664D00",
            extra_style="spacing=1;",
        )

    def add_edge(
        self,
        edge_id: str,
        source: str,
        target: str,
        label: str = "",
        *,
        waypoints: Optional[List[Tuple[float, float]]] = None,
        color: str = COL_WIRE_CTRL,
        stroke_width: float = 1.8,
        dashed: bool = False,
        bidirectional: bool = False,
        exit_xy: Tuple[float, float] = (1.0, 0.5),
        entry_xy: Tuple[float, float] = (0.0, 0.5),
        label_pos: float = 0.0,
        label_offset: Tuple[float, float] = (0, 0),
        font_size: int = 10,
    ) -> str:
        self._register_id(edge_id)
        style_parts = [
            "edgeStyle=orthogonalEdgeStyle",
            "rounded=0",
            "jettySize=auto",
            "html=1",
            f"strokeColor={color}",
            f"strokeWidth={stroke_width}",
            "endArrow=block",
            "endFill=1",
            f"startArrow={'block' if bidirectional else 'none'}",
            f"startFill={'1' if bidirectional else '0'}",
            "fontFamily=Helvetica",
            f"fontSize={font_size}",
            f"fontColor={color}",
            "labelBackgroundColor=#FFFFFF",
            "labelBorderColor=#E2E8F0",
            f"exitX={exit_xy[0]};exitY={exit_xy[1]};exitDx=0;exitDy=0",
            f"entryX={entry_xy[0]};entryY={entry_xy[1]};entryDx=0;entryDy=0",
        ]
        if dashed:
            style_parts.append("dashed=1;dashPattern=6 3")

        cell = ET.SubElement(
            self.root,
            "mxCell",
            {
                "id": edge_id,
                "value": label,
                "style": ";".join(style_parts) + ";",
                "edge": "1",
                "parent": "1",
                "source": source,
                "target": target,
            },
        )
        geom = ET.SubElement(cell, "mxGeometry", {"relative": "1", "as": "geometry"})
        if waypoints:
            arr = ET.SubElement(geom, "Array", {"as": "points"})
            for px, py in waypoints:
                ET.SubElement(arr, "mxPoint", {"x": str(px), "y": str(py)})
        if label and (label_pos != 0.0 or label_offset != (0, 0)):
            geom.set("x", str(label_pos))
            if label_offset != (0, 0):
                ET.SubElement(
                    geom,
                    "mxPoint",
                    {"x": str(label_offset[0]), "y": str(label_offset[1]), "as": "offset"},
                )
        return edge_id

    def to_xml_string(self) -> str:
        ET.indent(self.mxfile, space="  ")
        return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(
            self.mxfile, encoding="unicode"
        ) + "\n"


def build_clean_diagram() -> CleanDrawioBuilder:
    b = CleanDrawioBuilder(width=2600, height=1460, grid=20)

    # =========================================================================
    # MAIN TITLE BANNER (y = 10..50)
    # =========================================================================
    b.add_box(
        "title_banner",
        "Portable RVV 1.0 VPU / VLSU Microarchitecture (core/vlsu/) — Decoupled 0-Cycle Adapter Architecture",
        x=40,
        y=10,
        w=2520,
        h=40,
        fill=COL_TITLE_BG,
        stroke=COL_TITLE_BG,
        title_pt=15,
        sub_pt=12,
        font_color="#FFFFFF",
    )

    # =========================================================================
    # TOP YELLOW SUBSYSTEM BAND: vlsu_top Shell (y = 60..210)
    # =========================================================================
    b.add_container(
        "band_vlsu_top",
        "vlsu_top — CVA6 Integration Shell (0-Cycle Combinational Host &amp; Memory Adapters)",
        40,
        60,
        2520,
        150,
        fill=COL_BAND_BG,
        stroke=COL_BAND_STROKE,
        dashed=True,
        stroke_width=2.0,
        font_size=12,
        align="left",
    )

    b.add_box(
        "cva6_host",
        "CVA6 Host (CV-X-IF)",
        "issue · commit · result (exc)",
        x=60,
        y=100,
        w=280,
        h=90,
        fill="#FFF9C4",
        stroke="#8C6D1F",
        stroke_width=1.8,
        title_pt=13,
        sub_pt=10,
    )
    b.add_box(
        "cvxif_adapter",
        "vlsu_cvxif_adapter (0-cyc)",
        "CV-X-IF ↔ vlsu_host_* · exc passthrough",
        x=460,
        y=100,
        w=310,
        h=90,
        fill=COL_BOX_BG,
        stroke="#8C6D1F",
        stroke_width=1.8,
        title_pt=13,
        sub_pt=10,
    )
    b.add_box(
        "cvxif_copro",
        "cvxif_example_coprocessor",
        "non-VPU bypass (CUS_ADD / NOP)",
        x=890,
        y=100,
        w=270,
        h=90,
        fill="#F8FAFC",
        stroke="#718096",
        stroke_width=1.5,
        dashed=True,
        title_pt=12,
        sub_pt=10,
    )
    b.add_box(
        "order_sync_bundle",
        "Ordering Sync Bundle",
        "stbuf_empty · st_pending · st_addr",
        x=1280,
        y=100,
        w=320,
        h=90,
        fill="#FFF3E0",
        stroke=COL_WIRE_ORDER,
        stroke_width=1.8,
        title_pt=13,
        sub_pt=10,
    )
    b.add_box(
        "hpdcache_adapter",
        "vlsu_hpdcache_adapter (0-cyc)",
        "vlsu_mem_req/rsp ↔ HPDcache port",
        x=1720,
        y=100,
        w=330,
        h=90,
        fill=COL_BOX_BG,
        stroke="#326CA8",
        stroke_width=1.8,
        title_pt=13,
        sub_pt=10,
    )
    b.add_box(
        "hpdcache_mem",
        "HPDcache L1D + AXI4 Burst Merger",
        "PLEN=56 · 64b · 16 TIDs · burst merge",
        x=2170,
        y=100,
        w=370,
        h=90,
        fill="#E3F2FD",
        stroke="#1E5A99",
        stroke_width=1.8,
        title_pt=13,
        sub_pt=10,
    )

    # Top Band [V/R] badges (strictly clear of wire y=145)
    b.add_vr_badge("vr_cvxif", 378, 110)
    b.add_vr_badge("vr_hpd", 2088, 110)

    # =========================================================================
    # TOP ROUTING CORRIDOR: y = 210..300 (90 px completely clear whitespace)
    # =========================================================================

    # =========================================================================
    # BOLD DASHED PORTABLE BOUNDARY: vpu_portable_top (y = 300..1370)
    # =========================================================================
    b.add_container(
        "core_portable_top",
        "",
        40,
        300,
        2520,
        1070,
        fill=COL_CORE_BG,
        stroke=COL_CORE_STROKE,
        dashed=True,
        stroke_width=3.0,
    )

    # Dedicated Left-Aligned Header Badge (ZERO vertical wires pass through x=60..420, y=312..348)
    b.add_box(
        "portable_title_badge",
        "vpu_portable_top — Host- &amp; Cache-Agnostic Core",
        x=60,
        y=312,
        w=360,
        h=36,
        fill="#EBF2FA",
        stroke=COL_CORE_STROKE,
        stroke_width=1.8,
        title_pt=12,
        sub_pt=10,
        align="left",
        font_color=COL_CORE_STROKE,
        extra_style="spacingLeft=10;",
    )

    # =========================================================================
    # LANE 1 (Soft Green): Decode, CSR & Legality (x = 60..410, y = 390..1170)
    # =========================================================================
    b.add_container(
        "lane1_frontend",
        "Decode, CSR &amp; Legality",
        60,
        390,
        350,
        780,
        fill=COL_LANE1_BG,
        stroke=COL_LANE1_STROKE,
        stroke_width=2.0,
        font_size=12,
    )

    b.add_box(
        "rvv_decoder",
        "RVV 1.0 Decoder &amp; Legality",
        "Sec 5.3 vd≠v0 · EMUL · vstart 0x008",
        x=80,
        y=450,
        w=310,
        h=140,
        stroke=COL_LANE1_STROKE,
        title_pt=12,
        sub_pt=10,
    )
    b.add_box(
        "csr_state",
        "CSR State",
        "vtype · vl [9:0] · vstart [9:0]",
        x=80,
        y=680,
        w=310,
        h=130,
        stroke=COL_LANE1_STROKE,
        title_pt=12,
        sub_pt=10,
    )
    b.add_box(
        "local_staging",
        "Local Op Staging",
        "same-cyc fast · deferred commit / kill",
        x=80,
        y=910,
        w=310,
        h=140,
        stroke=COL_LANE1_STROKE,
        title_pt=12,
        sub_pt=10,
    )

    # =========================================================================
    # WHITE SEPARATOR BAR 1: Scoreboard (x = 510..740, y = 390..1170)
    # =========================================================================
    b.add_container(
        "sep1_scoreboard",
        "Scoreboard (sb_q[0..7])",
        510,
        390,
        230,
        780,
        fill=COL_SEP_BG,
        stroke=COL_SEP_STROKE,
        stroke_width=2.2,
        font_size=12,
    )

    b.add_queue_block(
        "sb_slots",
        "sb_q [0..7]",
        "8 entries · cmd_id · exc",
        ["sb[0]  cmd_id=0", "sb[1]  cmd_id=1", "sb[2..6]  active", "sb[7]  cmd_id=7"],
        x=525,
        y=450,
        w=200,
        h=220,
        stroke=COL_SEP_STROKE,
    )
    b.add_box(
        "sb_hazards",
        "VRF Hazard Check",
        "RAW / WAR / WAW · v0 lock",
        x=525,
        y=720,
        w=200,
        h=140,
        fill="#F8FAFC",
        stroke=COL_SEP_STROKE,
        title_pt=12,
        sub_pt=10,
    )
    b.add_box(
        "sb_commit",
        "Commit &amp; Result Arb",
        "commit / kill · seq &gt; sb",
        x=525,
        y=910,
        w=200,
        h=160,
        fill="#F8FAFC",
        stroke=COL_SEP_STROKE,
        title_pt=12,
        sub_pt=10,
    )

    # =========================================================================
    # LANE 2 (Soft Gray): Dispatch & Execution Queues (x = 850..1190, y = 390..1170)
    # =========================================================================
    b.add_container(
        "lane2_queues",
        "Dispatch &amp; Execution Queues",
        850,
        390,
        340,
        780,
        fill=COL_LANE2_BG,
        stroke=COL_LANE2_STROKE,
        stroke_width=2.0,
        font_size=12,
    )

    b.add_queue_block(
        "iq_group",
        "Load Issue Queue (iq_q[0..3])",
        "4 entries · committed / ordered / FF",
        ["IQ[0]", "IQ[1]", "IQ[2]", "IQ[3]"],
        x=870,
        y=450,
        w=300,
        h=190,
        stroke=COL_LANE2_STROKE,
    )
    b.add_queue_block(
        "sq_group",
        "Store Queue (sq_q[0..3])",
        "4 entries · 2 ST TIDs · WAR / WAW",
        ["SQ[0]", "SQ[1]", "SQ[2]", "SQ[3]"],
        x=870,
        y=700,
        w=300,
        h=190,
        stroke=COL_LANE2_STROKE,
    )
    b.add_box(
        "valu_unit",
        "Integer VALU (vpu_valu_behav)",
        "VALU_LATENCY=1 · committed · vstart",
        x=870,
        y=950,
        w=300,
        h=140,
        stroke=COL_LANE2_STROKE,
        title_pt=12,
        sub_pt=10,
    )

    # =========================================================================
    # LANE 3 (Soft Blue): vlsu_core (x = 1300..1660, y = 390..1170)
    # =========================================================================
    b.add_container(
        "lane3_vlsu_core",
        "Coalescing, Datapath &amp; Arbiter (vlsu_core)",
        1300,
        390,
        360,
        780,
        fill=COL_LANE3_BG,
        stroke=COL_LANE3_STROKE,
        stroke_width=2.0,
        font_size=12,
    )

    b.add_queue_block(
        "cq_group",
        "Coalescing Queue (cq_q[0..13])",
        "14 TIDs · 8 waiters/word · ordered/FF bypass",
        ["CQ[0]   TID 0", "CQ[1]   TID 1", "CQ[2..12]  CAM match", "CQ[13]  TID 13"],
        x=1320,
        y=450,
        w=320,
        h=195,
        stroke=COL_LANE3_STROKE,
        slot_fill="#EFF6FF",
    )
    b.add_box(
        "unaligned_ff_unit",
        "Split-Beat / BE &amp; FF Rollback",
        "8B gearbox · st_be · atomic FF hold/seg",
        x=1320,
        y=710,
        w=320,
        h=150,
        stroke=COL_LANE3_STROKE,
        title_pt=12,
        sub_pt=10,
    )
    b.add_box(
        "mem_arbiter",
        "Mem Arbiter &amp; Order-Sync Gate",
        "ST &gt; WAR &gt; burst · load_order_stall",
        x=1320,
        y=930,
        w=320,
        h=160,
        stroke=COL_LANE3_STROKE,
        title_pt=12,
        sub_pt=10,
    )

    # =========================================================================
    # WHITE SEPARATOR BAR 2: Generic Memory IF (x = 1800..2020, y = 390..1170)
    # (140 px clear corridor between Lane 3 x=1660 and Bar 2 x=1800!)
    # =========================================================================
    b.add_container(
        "sep2_mem_if",
        "Generic Memory IF",
        1800,
        390,
        220,
        780,
        fill=COL_SEP_BG,
        stroke=COL_SEP_STROKE,
        stroke_width=2.2,
        font_size=12,
    )

    b.add_box(
        "mem_req_box",
        "vlsu_mem_req_t",
        "56b addr · 64b data · 4b tid<br/>op · size · be · cache/buf",
        x=1815,
        y=480,
        w=190,
        h=190,
        fill="#EBF8FF",
        stroke="#2B6CB0",
        title_pt=12,
        sub_pt=10,
    )
    b.add_box(
        "mem_rsp_box",
        "vlsu_mem_rsp_t",
        "64b rdata · 4b tid<br/>error · aborted",
        x=1815,
        y=800,
        w=190,
        h=180,
        fill="#E6FFFA",
        stroke="#2C7A7B",
        title_pt=12,
        sub_pt=10,
    )

    # =========================================================================
    # LANE 4 (Soft Pink): VRF Writeback & Commit (x = 2130..2520, y = 390..1170)
    # =========================================================================
    b.add_container(
        "lane4_vrf_commit",
        "VRF Writeback &amp; Commit",
        2130,
        390,
        390,
        780,
        fill=COL_LANE4_BG,
        stroke=COL_LANE4_STROKE,
        stroke_width=2.0,
        font_size=12,
    )

    b.add_box(
        "vpu_vrf_unit",
        "Shared VRF (vpu_vrf)",
        "32 × 512b · 8× scatter + VALU + local WB<br/>7 read ports · dedicated v0_mask [511:0]",
        x=2150,
        y=460,
        w=350,
        h=270,
        stroke=COL_LANE4_STROKE,
        title_pt=13,
        sub_pt=10,
    )
    b.add_box(
        "completion_unit",
        "Completion &amp; Exception Logic",
        "ld / st / valu done · FF trunc → vl_q<br/>FF elem-0 fault → exc=1, exccode=5",
        x=2150,
        y=840,
        w=350,
        h=230,
        stroke=COL_LANE4_STROKE,
        title_pt=13,
        sub_pt=10,
    )

    # =========================================================================
    # COMPACT [V/R] HANDSHAKE BADGES (strictly clear of all wire segments!)
    # =========================================================================
    b.add_vr_badge("vr_host_issue", 458, 222)
    b.add_vr_badge("vr_host_res", 748, 232)
    b.add_vr_badge("vr_iq_disp", 776, 492)
    b.add_vr_badge("vr_sq_disp", 776, 755)
    b.add_vr_badge("vr_valu_disp", 776, 972)
    b.add_vr_badge("vr_mem_req_in", 1744, 596)
    b.add_vr_badge("vr_mem_req_up", 1848, 250)

    # =========================================================================
    # SLIM SINGLE-ROW FOOTER STRIP (y = 1390..1430)
    # =========================================================================
    b.add_box(
        "footer_strip",
        (
            "VLEN=512 · ELEN=64 · PLEN=56 · SB=8 · IQ=4 · SQ=4 · CQ=14 · 0-Cycle Adapters · [V/R] = Valid/Ready"
            "   |   Zones: Yellow=vlsu_top · Green=Frontend · Gray=Queues/VALU · Blue=vlsu_core · Pink=VRF/Commit"
        ),
        x=40,
        y=1390,
        w=2520,
        h=40,
        fill="#F1F5F9",
        stroke="#94A3B8",
        stroke_width=1.2,
        title_pt=11,
        sub_pt=10,
        font_color="#1E293B",
        extra_style="fontStyle=0;",
    )

    # =========================================================================
    # STRICTLY ORTHOGONAL EDGES WITH EXPLICIT CORRIDOR WAYPOINTS
    # =========================================================================

    # 1. Top Band horizontal connections (y = 145)
    b.add_edge(
        "e_cva6_cvxif",
        "cva6_host",
        "cvxif_adapter",
        "CV-X-IF",
        bidirectional=True,
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_CTRL,
        stroke_width=2.0,
        label_offset=(0, 14),
    )
    b.add_edge(
        "e_cvxif_copro",
        "cvxif_adapter",
        "cvxif_copro",
        "non-VPU bypass",
        bidirectional=True,
        dashed=True,
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.5),
        color="#64748B",
        stroke_width=1.5,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_hpd_l1d",
        "hpdcache_adapter",
        "hpdcache_mem",
        "HPDcache",
        bidirectional=True,
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_offset=(0, 14),
    )

    # 2. Top Corridor (y = 210..300) — ZERO crossings over portable_title_badge (x=60..420, y=312..348)!
    # host_issue routes down Corridor 1 (x=450), turns left BELOW badge at y=368, enters rvv_decoder top (x=235)
    b.add_edge(
        "e_host_issue",
        "cvxif_adapter",
        "rvv_decoder",
        "host_issue",
        waypoints=[(522, 255), (450, 255), (450, 368), (235, 368)],
        exit_xy=(0.2, 1.0),
        entry_xy=(0.5, 0.0),
        color=COL_WIRE_CTRL,
        stroke_width=2.0,
        label_pos=-0.45,
        label_offset=(0, -12),
    )
    # host_commit descends straight at x=625 into sb_slots top
    b.add_edge(
        "e_host_commit",
        "cvxif_adapter",
        "sb_slots",
        "host_commit (kill)",
        waypoints=[(625, 255), (625, 450)],
        exit_xy=(0.53, 1.0),
        entry_xy=(0.5, 0.0),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_pos=-0.35,
        label_offset=(0, -10),
    )
    # host_result exits sb_commit left -> up Corridor 1 (x=485) -> right at y=280 -> cvxif_adapter bottom-right (710, 190)
    b.add_edge(
        "e_host_result",
        "sb_commit",
        "cvxif_adapter",
        "host_result (exc)",
        waypoints=[(485, 990), (485, 280), (710, 280)],
        exit_xy=(0.0, 0.5),
        entry_xy=(0.81, 1.0),
        color=COL_WIRE_EXC,
        stroke_width=2.0,
        label_pos=0.72,
        label_offset=(28, -12),
    )

    # order_sync: order_sync_bundle -> Corridor 4 left track (x=1688) -> mem_arbiter right (y=1050)
    b.add_edge(
        "e_order_sync",
        "order_sync_bundle",
        "mem_arbiter",
        "order_sync (stbuf_empty / st_pending / st_addr)",
        bidirectional=True,
        waypoints=[(1440, 255), (1688, 255), (1688, 1050)],
        exit_xy=(0.5, 1.0),
        entry_xy=(1.0, 0.75),
        color=COL_WIRE_ORDER,
        stroke_width=1.8,
        label_pos=-0.52,
        label_offset=(-15, -13),
    )

    # mem_req_box -> hpdcache_adapter (straight vertical up x=1910)
    b.add_edge(
        "e_mem_req_up",
        "mem_req_box",
        "hpdcache_adapter",
        "mem_req [56b addr, 64b data]",
        waypoints=[(1910, 275), (1910, 190)],
        exit_xy=(0.5, 0.0),
        entry_xy=(0.58, 1.0),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=-0.1,
        label_offset=(95, 0),
    )
    # hpdcache_adapter -> mem_rsp_box (via Corridor 5 x=2055)
    b.add_edge(
        "e_mem_rsp_dn",
        "hpdcache_adapter",
        "mem_rsp_box",
        "mem_rsp [64b, err]",
        waypoints=[(2000, 255), (2055, 255), (2055, 920)],
        exit_xy=(0.85, 1.0),
        entry_xy=(1.0, 0.67),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=-0.55,
        label_offset=(58, 0),
    )

    # 3. Lane 1 internal & Lane 1 <-> Scoreboard Bar (Corridor 1 x=410..510)
    b.add_edge(
        "e_csr_dec",
        "csr_state",
        "rvv_decoder",
        "vtype / vl / vstart",
        exit_xy=(0.5, 0.0),
        entry_xy=(0.5, 1.0),
        color=COL_WIRE_CTRL,
        label_offset=(58, 0),
    )
    b.add_edge(
        "e_local_csr",
        "local_staging",
        "csr_state",
        "CSR commit",
        exit_xy=(0.5, 0.0),
        entry_xy=(0.5, 1.0),
        color=COL_WIRE_CTRL,
        label_offset=(48, 0),
    )
    b.add_edge(
        "e_dec_sb",
        "rvv_decoder",
        "sb_slots",
        "rd / wr masks",
        waypoints=[(450, 520), (525, 520)],
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.32),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_offset=(0, -12),
    )
    b.add_edge(
        "e_sb_haz_dec",
        "sb_hazards",
        "rvv_decoder",
        "vrf_hazard",
        waypoints=[(430, 770), (430, 565)],
        exit_xy=(0.0, 0.36),
        entry_xy=(1.0, 0.82),
        color=COL_WIRE_EXC,
        dashed=True,
        label_pos=-0.1,
        label_offset=(-35, 0),
    )

    # 4. Scoreboard Bar -> Lane 2 (Corridor 2 x=740..850)
    b.add_edge(
        "e_sb_iq",
        "sb_slots",
        "iq_group",
        "vlsu_uop (LD)",
        waypoints=[(795, 540), (870, 540)],
        exit_xy=(1.0, 0.41),
        entry_xy=(0.0, 0.47),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_sb_sq",
        "sb_slots",
        "sq_group",
        "vlsu_uop (ST)",
        waypoints=[(765, 625), (765, 795)],
        exit_xy=(1.0, 0.8),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_pos=0.45,
        label_offset=(4, -14),
    )
    b.add_edge(
        "e_sb_valu",
        "sb_commit",
        "valu_unit",
        "valu_uop + kill",
        waypoints=[(795, 1020), (870, 1020)],
        exit_xy=(1.0, 0.69),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_offset=(0, -14),
    )

    # 5. Lane 2 -> Lane 3 (Corridor 3 x=1190..1300)
    b.add_edge(
        "e_iq_cq",
        "iq_group",
        "cq_group",
        "word_addr + waiter",
        waypoints=[(1245, 545), (1320, 545)],
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.49),
        color=COL_WIRE_DATA,
        stroke_width=1.8,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_sq_align",
        "sq_group",
        "unaligned_ff_unit",
        "st_addr / wdata",
        waypoints=[(1245, 785), (1320, 785)],
        exit_xy=(1.0, 0.45),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_DATA,
        stroke_width=1.8,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_sq_arb",
        "sq_group",
        "mem_arbiter",
        "store bypass",
        waypoints=[(1230, 855), (1230, 995)],
        exit_xy=(1.0, 0.82),
        entry_xy=(0.0, 0.41),
        color=COL_WIRE_CTRL,
        stroke_width=1.6,
        label_pos=0.4,
        label_offset=(0, 14),
    )

    # 6. Lane 3 internal & Lane 3 <-> Generic Memory IF (Corridor 4 x=1660..1800, 140 px wide!)
    # cq_group -> mem_arbiter along Corridor 3 right track x=1278 (clear of store bypass at x=1230)
    b.add_edge(
        "e_cq_arb",
        "cq_group",
        "mem_arbiter",
        "cq_eligible",
        waypoints=[(1278, 610), (1278, 1055)],
        exit_xy=(0.0, 0.82),
        entry_xy=(0.0, 0.78),
        color=COL_WIRE_CTRL,
        stroke_width=1.6,
        label_pos=-0.05,
        label_offset=(-40, 0),
    )
    b.add_edge(
        "e_align_arb",
        "unaligned_ff_unit",
        "mem_arbiter",
        "st_be / st_wdata",
        exit_xy=(0.5, 1.0),
        entry_xy=(0.5, 0.0),
        color=COL_WIRE_DATA,
        stroke_width=1.6,
        label_offset=(58, 0),
    )
    # Separated horizontal y-tracks across Corridor 4 (y=575 vs y=830 vs y=1050 — >= 200 px apart!)
    b.add_edge(
        "e_arb_memreq",
        "mem_arbiter",
        "mem_req_box",
        "mem_req [56b, 64b]",
        waypoints=[(1732, 990), (1732, 575)],
        exit_xy=(1.0, 0.38),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=-0.08,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_memrsp_ff",
        "mem_rsp_box",
        "unaligned_ff_unit",
        "rsp.error (FF rollback)",
        waypoints=[(1732, 830), (1640, 830)],
        exit_xy=(0.0, 0.17),
        entry_xy=(1.0, 0.8),
        color=COL_WIRE_EXC,
        stroke_width=1.8,
        label_pos=-0.1,
        label_offset=(0, -14),
    )

    # 7. Generic Memory IF -> Lane 4 (Corridor 5 x=2020..2130)
    b.add_edge(
        "e_memrsp_vrf",
        "mem_rsp_box",
        "vpu_vrf_unit",
        "8× scatter WB",
        waypoints=[(2095, 860), (2095, 580)],
        exit_xy=(1.0, 0.33),
        entry_xy=(0.0, 0.44),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=0.05,
        label_offset=(-5, -14),
    )
    b.add_edge(
        "e_memrsp_comp",
        "mem_rsp_box",
        "completion_unit",
        "ld / st retire",
        waypoints=[(2080, 950), (2150, 950)],
        exit_xy=(1.0, 0.83),
        entry_xy=(0.0, 0.48),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_offset=(0, -14),
    )

    # 8. Dedicated Bottom Feedback Corridor (strictly below swimlanes y=1170!)
    # VALU <-> VRF datapath on y = 1210
    b.add_edge(
        "e_valu_vrf",
        "valu_unit",
        "vpu_vrf_unit",
        "512b VALU WB / rd",
        bidirectional=True,
        waypoints=[(1020, 1210), (2095, 1210), (2095, 675)],
        exit_xy=(0.5, 1.0),
        entry_xy=(0.0, 0.8),
        color=COL_WIRE_DATA,
        stroke_width=1.8,
        label_pos=-0.15,
        label_offset=(0, -12),
    )

    # Track 1 (y = 1250): v0_mask [511:0] (VRF -> iq_q / sq_q / valu)
    b.add_edge(
        "e_v0_mask_iq",
        "vpu_vrf_unit",
        "iq_group",
        "v0_mask [511:0]",
        waypoints=[(2540, 620), (2540, 1250), (834, 1250), (834, 600)],
        exit_xy=(1.0, 0.59),
        entry_xy=(0.0, 0.79),
        color=COL_WIRE_MASK,
        stroke_width=2.0,
        label_pos=-0.05,
        label_offset=(0, -12),
    )
    b.add_edge(
        "e_v0_mask_sq",
        "vpu_vrf_unit",
        "sq_group",
        "",
        waypoints=[(2540, 620), (2540, 1250), (834, 1250), (834, 845)],
        exit_xy=(1.0, 0.59),
        entry_xy=(0.0, 0.76),
        color=COL_WIRE_MASK,
        stroke_width=1.5,
    )
    b.add_edge(
        "e_v0_mask_valu",
        "vpu_vrf_unit",
        "valu_unit",
        "",
        waypoints=[(2540, 620), (2540, 1250), (834, 1250), (834, 1060)],
        exit_xy=(1.0, 0.59),
        entry_xy=(0.0, 0.79),
        color=COL_WIRE_MASK,
        stroke_width=1.5,
    )

    # Track 2 (y = 1290): ld / st / valu done + exc (Completion -> Scoreboard)
    b.add_edge(
        "e_comp_sb",
        "completion_unit",
        "sb_commit",
        "ld / st / valu done + exc",
        waypoints=[(2360, 1290), (625, 1290)],
        exit_xy=(0.6, 1.0),
        entry_xy=(0.5, 1.0),
        color=COL_WIRE_EXC,
        stroke_width=2.0,
        label_pos=0.0,
        label_offset=(0, -12),
    )

    # Track 3 (y = 1330): ff_vl_trunc [9:0] (Completion -> CSR vl_q)
    b.add_edge(
        "e_comp_vl",
        "completion_unit",
        "csr_state",
        "ff_vl_trunc [9:0]",
        waypoints=[(2255, 1330), (455, 1330), (455, 745)],
        exit_xy=(0.3, 1.0),
        entry_xy=(1.0, 0.5),
        color=COL_WIRE_EXC,
        dashed=True,
        stroke_width=1.8,
        label_pos=-0.25,
        label_offset=(0, -12),
    )

    return b


# ---------------------------------------------------------------------------
# Programmatic Layout & Topology Validation
# ---------------------------------------------------------------------------
def validate_clean_drawio(xml_path: Path, builder: CleanDrawioBuilder) -> Dict[str, object]:
    tree = ET.parse(xml_path)
    root = tree.getroot()

    seen_ids: Dict[str, int] = {}
    dup_ids: List[str] = []
    vertex_ids: set[str] = set()
    dangling_edges: List[Tuple[str, str, str]] = []
    min_font_pt: Optional[int] = None
    edge_count = 0

    font_re = re.compile(r"fontSize=(\d+)|font-size:(\d+(?:\.\d+)?)px")

    for cell in root.iter("mxCell"):
        cid = cell.attrib.get("id")
        if cid is not None:
            seen_ids[cid] = seen_ids.get(cid, 0) + 1
            if seen_ids[cid] == 2:
                dup_ids.append(cid)
            if cell.attrib.get("vertex") == "1":
                vertex_ids.add(cid)

        for blob in (cell.attrib.get("style", ""), cell.attrib.get("value", "")):
            for m in font_re.finditer(blob):
                sz = int(float(m.group(1) or m.group(2)))
                if min_font_pt is None or sz < min_font_pt:
                    min_font_pt = sz

    for cell in root.iter("mxCell"):
        if cell.attrib.get("edge") == "1":
            edge_count += 1
            eid = cell.attrib.get("id", "<no-id>")
            src = cell.attrib.get("source", "")
            tgt = cell.attrib.get("target", "")
            if src not in vertex_ids or tgt not in vertex_ids:
                dangling_edges.append((eid, src, tgt))

    # 1. Pairwise bounding-box overlap check across ALL non-container foreground boxes & title banners
    fg_boxes = [bx for bx in builder.boxes.values() if not bx.is_container]
    overlaps: List[Tuple[str, str, float, float]] = []
    for i in range(len(fg_boxes)):
        a = fg_boxes[i]
        for j in range(i + 1, len(fg_boxes)):
            c = fg_boxes[j]
            ox = min(a.x + a.w, c.x + c.w) - max(a.x, c.x)
            oy = min(a.y + a.h, c.y + c.h) - max(a.y, c.y)
            if ox > 0 and oy > 0:
                overlaps.append((a.cell_id, c.cell_id, ox, oy))

    # 2. Orthogonal wire-vs-box intersection check (checks EVERY segment including implied L-bends!)
    def _anchor(bid: str, style: str, prefix: str) -> Tuple[float, float]:
        bx = builder.boxes[bid]
        ax, ay = 0.5, 0.5
        for part in style.split(";"):
            if part.startswith(prefix + "X="):
                ax = float(part.split("=")[1])
            elif part.startswith(prefix + "Y="):
                ay = float(part.split("=")[1])
        return (bx.x + ax * bx.w, bx.y + ay * bx.h)

    def _expand_orthogonal(pts: List[Tuple[float, float]]) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        segs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
        for k in range(len(pts) - 1):
            p1, p2 = pts[k], pts[k + 1]
            if abs(p1[0] - p2[0]) < 1e-6 or abs(p1[1] - p2[1]) < 1e-6:
                segs.append((p1, p2))
            else:
                # Implied orthogonal elbow: test horizontal-first corner
                mid = (p2[0], p1[1])
                segs.append((p1, mid))
                segs.append((mid, p2))
        return segs

    def _seg_hits_box(p1: Tuple[float, float], p2: Tuple[float, float], bx: BoxRecord) -> bool:
        x1, y1, x2, y2 = bx.x + 1.0, bx.y + 1.0, bx.x + bx.w - 1.0, bx.y + bx.h - 1.0
        if abs(p1[0] - p2[0]) < 1e-6:
            vx = p1[0]
            if x1 < vx < x2:
                return max(min(p1[1], p2[1]), y1) < min(max(p1[1], p2[1]), y2)
        elif abs(p1[1] - p2[1]) < 1e-6:
            hy = p1[1]
            if y1 < hy < y2:
                return max(min(p1[0], p2[0]), x1) < min(max(p1[0], p2[0]), x2)
        return False

    wire_intersections: List[Tuple[str, str, Tuple[float, float], Tuple[float, float]]] = []
    for cell in root.iter("mxCell"):
        if cell.attrib.get("edge") != "1":
            continue
        eid = cell.attrib.get("id", "")
        src = cell.attrib.get("source", "")
        tgt = cell.attrib.get("target", "")
        st = cell.attrib.get("style", "")
        if src not in builder.boxes or tgt not in builder.boxes:
            continue
        pts = [_anchor(src, st, "exit")]
        geom = cell.find("mxGeometry")
        arr = geom.find("Array") if geom is not None else None
        if arr is not None:
            for mp in arr.findall("mxPoint"):
                pts.append((float(mp.attrib["x"]), float(mp.attrib["y"])))
        pts.append(_anchor(tgt, st, "entry"))
        for p1, p2 in _expand_orthogonal(pts):
            for bx in fg_boxes:
                if (
                    bx.cell_id in (src, tgt)
                    or bx.cell_id.startswith(src + "_")
                    or bx.cell_id.startswith(tgt + "_")
                ):
                    continue
                if _seg_hits_box(p1, p2, bx):
                    wire_intersections.append((eid, bx.cell_id, p1, p2))

    return {
        "xml_valid": True,
        "total_cells": len(seen_ids),
        "container_count": sum(1 for bx in builder.boxes.values() if bx.is_container),
        "foreground_box_count": len(fg_boxes),
        "edge_count": edge_count,
        "min_font_pt": min_font_pt,
        "duplicate_ids": dup_ids,
        "dangling_edges": dangling_edges,
        "overlaps": overlaps,
        "wire_intersections": wire_intersections,
    }


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    out_path = repo_root / "docs" / "vlsu_microarch_clean.drawio"

    builder = build_clean_diagram()
    out_path.write_text(builder.to_xml_string(), encoding="utf-8")

    report = validate_clean_drawio(out_path, builder)

    print("=== Clean Draw.io Generation & Programmatic Validation Report ===")
    print(f"Output file                  : {out_path}")
    print(f"XML parse                    : {'PASS' if report['xml_valid'] else 'FAIL'}")
    print(
        f"Total mxCells                : {report['total_cells']} "
        f"(containers={report['container_count']}, foreground_boxes={report['foreground_box_count']}, "
        f"edges={report['edge_count']})"
    )
    print(f"Minimum font size            : {report['min_font_pt']} pt (req >= 10 pt)")
    print(f"Duplicate IDs                : {len(report['duplicate_ids'])}")
    print(f"Dangling edge refs           : {len(report['dangling_edges'])}")
    print(f"Foreground box overlaps      : {len(report['overlaps'])}")
    print(f"Wire-vs-box intersections    : {len(report['wire_intersections'])}")

    if report["duplicate_ids"]:
        print("ERROR Duplicate IDs:", report["duplicate_ids"], file=sys.stderr)
    if report["dangling_edges"]:
        print("ERROR Dangling edges:", report["dangling_edges"], file=sys.stderr)
    if report["overlaps"]:
        for a_id, b_id, ox, oy in report["overlaps"]:
            print(f"ERROR Overlap: {a_id} <-> {b_id} ({ox:.1f} x {oy:.1f} px)", file=sys.stderr)
    if report["wire_intersections"]:
        for eid, bid, p1, p2 in report["wire_intersections"]:
            print(f"ERROR Wire intersection: {eid} seg {p1}->{p2} cuts {bid}", file=sys.stderr)

    ok = (
        report["xml_valid"]
        and len(report["duplicate_ids"]) == 0
        and len(report["dangling_edges"]) == 0
        and len(report["overlaps"]) == 0
        and len(report["wire_intersections"]) == 0
        and (report["min_font_pt"] is not None and report["min_font_pt"] >= 10)
    )
    print(f"VALIDATION VERDICT           : {'PASS (0 errors)' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
