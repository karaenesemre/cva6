#!/usr/bin/env python3
"""
Deterministic Draw.io (.drawio) Microarchitecture Diagram Generator for
the Portable RVV 1.0 VPU / VLSU (`core/vlsu/`).

Every module name, queue depth, VRF geometry, parameter default, struct name,
signal name, and bit width is extracted directly from the post-Phase-2 RTL
files under `core/vlsu/`:
  - vlsu_if_pkg.sv, vpu_pkg.sv
  - vlsu_top.sv, vlsu_cvxif_adapter.sv, vlsu_hpdcache_adapter.sv
  - vpu_portable_top.sv, vpu_sequencer.sv, vlsu_core.sv,
    vpu_vrf.sv, vpu_valu_behav.sv

Outputs:
  - docs/vlsu_microarch.drawio (editable Draw.io XML)

Built-in Programmatic Validation:
  1. XML parse check (xml.etree.ElementTree)
  2. Unique mxCell ID check (0 duplicates)
  3. Edge source/target referential integrity (0 dangling refs)
  4. Pairwise bounding-box overlap check across ALL non-container
     foreground component boxes (must equal 0)
"""

from __future__ import annotations

import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# ---------------------------------------------------------------------------
# Exact RTL Parameters & Constants (extracted verbatim from core/vlsu/*.sv)
# ---------------------------------------------------------------------------
RTL_PARAMS = {
    "VLEN": 512,
    "ELEN": 64,
    "VLENB": 64,
    "NUM_VREGS": 32,
    "VL_W": 10,
    "VLSU_CMD_ID_W": 4,
    "VLSU_WR_PORTS": 8,
    "VLSU_HOST_XLEN": 64,
    "VLSU_HOST_ID_W": 8,
    "VLSU_HOST_HART_W": 64,
    "VLSU_ADDR_W": 56,
    "VLSU_DATA_W": 64,
    "VLSU_BE_W": 8,
    "VLSU_TID_W": 4,
    "SB_DEPTH": 8,
    "IQ_DEPTH": 4,
    "SQ_DEPTH": 4,
    "CQ_DEPTH": 14,
    "ST_TID_BASE": 14,
    "ST_MAX_INFLIGHT": 2,
    "MAX_WAITERS": 8,
    "ENABLE_VLSU_COALESCE": 1,
    "VLSU_COALESCE_WAIT": 4,
    "VALU_LATENCY": 1,
    "ENABLE_HOST_ORDER_SYNC": 0,
}


# ---------------------------------------------------------------------------
# Color Palette (Classic CVA6 Microarchitecture Diagram Style)
# ---------------------------------------------------------------------------
COL_BAND_BG      = "#FFFDE0"  # Soft yellow top adapter band
COL_BAND_STROKE  = "#B59B2A"
COL_CORE_BG      = "#FCFCFC"  # Portable core outer container
COL_CORE_STROKE  = "#1A365D"  # Bold navy dashed border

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
COL_SLOT_BG      = "#F7FAFC"
COL_SLOT_STROKE  = "#4A5568"
COL_BADGE_BG     = "#FFF5B8"
COL_BADGE_STROKE = "#9C7A00"

COL_WIRE_CTRL    = "#1F3A5F"  # Control / dispatch / scoreboard wires
COL_WIRE_DATA    = "#1B6E3A"  # Datapath / memory / VRF data wires
COL_WIRE_MASK    = "#8E24AA"  # v0_mask_o feedback bus
COL_WIRE_EXC     = "#C62828"  # Completion / FF-trunc / FF-exc return bus
COL_WIRE_ORDER   = "#C45B00"  # Host order-sync handshake wires


@dataclass
class BoxRecord:
    cell_id: str
    label: str
    x: float
    y: float
    w: float
    h: float
    is_container: bool


class DrawioBuilder:
    """Clean, deterministic builder for mxfile / mxGraphModel XML."""

    def __init__(self, width: int = 2480, height: int = 1460, grid: int = 20) -> None:
        self.width = width
        self.height = height
        self.grid = grid
        self.mxfile = ET.Element(
            "mxfile",
            {
                "host": "Electron",
                "modified": "2026-12-18T00:00:00.000Z",
                "agent": "gen_vlsu_drawio.py",
                "version": "24.7.17",
                "type": "device",
            },
        )
        diagram = ET.SubElement(
            self.mxfile,
            "diagram",
            {"id": "vlsu_microarch_v2", "name": "Portable RVV 1.0 VPU / VLSU Microarchitecture"},
        )
        model = ET.SubElement(
            diagram,
            "mxGraphModel",
            {
                "dx": "1422",
                "dy": "840",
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
        self.edges: List[Tuple[str, str, str]] = []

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
        stroke_width: int = 2,
        font_size: int = 14,
        align: str = "left",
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
        label: str,
        x: float,
        y: float,
        w: float,
        h: float,
        *,
        fill: str = COL_BOX_BG,
        stroke: str = COL_BOX_STROKE,
        stroke_width: int = 1.5,
        font_size: int = 11,
        align: str = "center",
        valign: str = "middle",
        rounded: int = 1,
        dashed: bool = False,
        extra_style: str = "",
    ) -> str:
        self._register_id(cell_id)
        dash_str = "dashed=1;dashPattern=4 3;" if dashed else "dashed=0;"
        style = (
            f"rounded={rounded};whiteSpace=wrap;html=1;"
            f"fillColor={fill};strokeColor={stroke};strokeWidth={stroke_width};{dash_str}"
            f"verticalAlign={valign};align={align};spacing=6;"
            f"fontFamily=Helvetica;fontSize={font_size};fontColor=#1A202C;"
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

    def add_vr_badge(self, cell_id: str, x: float, y: float, text: str = "V/R") -> str:
        """Compact CVA6-style [V/R] valid/ready handshake badge."""
        return self.add_box(
            cell_id,
            f"<b>[{text}]</b>",
            x,
            y,
            38,
            20,
            fill=COL_BADGE_BG,
            stroke=COL_BADGE_STROKE,
            stroke_width=1,
            font_size=9,
            rounded=1,
            extra_style="spacing=1;fontColor=#664D00;",
        )

    def add_stacked_queue(
        self,
        group_id: str,
        title: str,
        slots: List[str],
        footer: str,
        x: float,
        y: float,
        w: float,
        h: float,
        *,
        stroke: str = COL_BOX_STROKE,
        header_fill: str = "#EDF2F7",
        slot_fill: str = COL_SLOT_BG,
    ) -> str:
        """
        Draws a queue as an outer container box framing strictly non-overlapping
        stacked slot rectangles + metadata footer box.
        """
        self.add_container(
            group_id,
            title,
            x,
            y,
            w,
            h,
            fill=COL_BOX_BG,
            stroke=stroke,
            stroke_width=1.8,
            font_size=11,
            align="center",
            rounded=1,
            extra_style=f"spacingTop=5;fillColor={COL_BOX_BG};",
        )
        pad_x = 12
        top_offset = 32
        footer_h = 54 if footer else 0
        gap = 4
        avail_h = h - top_offset - footer_h - (12 if footer else 8)
        n = len(slots)
        slot_h = max(18, int((avail_h - gap * (n - 1)) // n))
        cur_y = y + top_offset
        for idx, stext in enumerate(slots):
            self.add_box(
                f"{group_id}_slot{idx}",
                stext,
                x + pad_x,
                cur_y,
                w - 2 * pad_x,
                slot_h,
                fill=slot_fill,
                stroke=COL_SLOT_STROKE,
                stroke_width=1,
                font_size=9,
                align="left",
                valign="middle",
                rounded=0,
                extra_style="spacingLeft=6;spacingRight=4;spacingTop=1;spacingBottom=1;",
            )
            cur_y += slot_h + gap

        if footer:
            foot_y = y + h - footer_h - 6
            self.add_box(
                f"{group_id}_meta",
                footer,
                x + pad_x,
                foot_y,
                w - 2 * pad_x,
                footer_h,
                fill=header_fill,
                stroke=COL_SLOT_STROKE,
                stroke_width=1,
                font_size=9,
                align="left",
                valign="middle",
                rounded=1,
                extra_style="spacingLeft=6;spacingRight=4;spacingTop=2;spacingBottom=2;",
            )
        return group_id

    def add_edge(
        self,
        edge_id: str,
        source: str,
        target: str,
        label: str = "",
        *,
        waypoints: Optional[List[Tuple[float, float]]] = None,
        color: str = COL_WIRE_CTRL,
        stroke_width: float = 1.6,
        dashed: bool = False,
        bidirectional: bool = False,
        exit_xy: Optional[Tuple[float, float]] = None,
        entry_xy: Optional[Tuple[float, float]] = None,
        label_pos: float = 0.0,
        label_offset: Tuple[float, float] = (0, 0),
        font_size: int = 9,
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
        ]
        if dashed:
            style_parts.append("dashed=1;dashPattern=6 3")
        if exit_xy is not None:
            style_parts.append(f"exitX={exit_xy[0]};exitY={exit_xy[1]};exitDx=0;exitDy=0")
        if entry_xy is not None:
            style_parts.append(f"entryX={entry_xy[0]};entryY={entry_xy[1]};entryDx=0;entryDy=0")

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
        self.edges.append((edge_id, source, target))
        return edge_id

    def to_xml_string(self) -> str:
        ET.indent(self.mxfile, space="  ")
        return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(
            self.mxfile, encoding="unicode"
        ) + "\n"


def build_diagram() -> DrawioBuilder:
    b = DrawioBuilder(width=2480, height=1460, grid=20)

    # =========================================================================
    # TITLE BANNER
    # =========================================================================
    b.add_box(
        "title_banner",
        (
            "<b>Portable RVV 1.0 VPU / VLSU Microarchitecture (core/vlsu/)</b>"
            " &nbsp;—&nbsp; Post-Phase-2 Host- &amp; Memory-Backend-Agnostic Architecture "
            "(VLEN=512, ELEN=64, PLEN=56, 0-Cycle Adapters)"
        ),
        40,
        10,
        2400,
        36,
        fill="#1A365D",
        stroke="#1A365D",
        font_size=15,
        extra_style="fontColor=#FFFFFF;spacing=4;",
    )

    # =========================================================================
    # TOP HORIZONTAL SUBSYSTEM BAND: vlsu_top Shell (Soft Yellow #FFFDE0)
    # =========================================================================
    b.add_container(
        "band_vlsu_top",
        "vlsu_top — CVA6 Integration Shell (Zero-Cycle Combinational Host &amp; Cache Adapters + Companion Coprocessor Bypass)",
        40,
        60,
        2400,
        200,
        fill=COL_BAND_BG,
        stroke=COL_BAND_STROKE,
        dashed=True,
        stroke_width=2,
        font_size=13,
    )

    b.add_box(
        "cva6_host",
        (
            "<b>CVA6 Host Core (CV-X-IF)</b><br/>"
            "<font style='font-size:10px'>cvxif_fu.sv / issue_commit_driver<br/>"
            "• issue / register (NrRgprPorts=2)<br/>"
            "• commit (same-cyc or deferred kill)<br/>"
            "• result + <b>exc / exccode[5:0]</b></font>"
        ),
        80,
        105,
        270,
        130,
        fill="#FFF9C4",
        stroke="#8C6D1F",
        stroke_width=1.8,
        font_size=12,
    )

    b.add_box(
        "cvxif_adapter",
        (
            "<b>vlsu_cvxif_adapter</b> (0-cyc comb)<br/>"
            "<font style='font-size:10px'>CV-X-IF ↔ vlsu_host_* (vlsu_if_pkg)<br/>"
            "• XLEN=64, ID_W=8, HART_W=64<br/>"
            "• claimed==0 → copro bypass<br/>"
            "• result.exc/exccode[5:0] pass-thru</font>"
        ),
        460,
        105,
        310,
        130,
        fill=COL_BOX_BG,
        stroke="#8C6D1F",
        stroke_width=1.8,
        font_size=12,
    )

    b.add_box(
        "cvxif_copro",
        (
            "<b>cvxif_example_coprocessor</b><br/>"
            "<font style='font-size:10px'>Non-VPU Bypass Path<br/>"
            "• CUS_ADD / CUS_NOP<br/>"
            "• Compressed instr decode<br/>"
            "• Result prio: copro &gt; VPU</font>"
        ),
        880,
        105,
        250,
        130,
        fill="#F7FAFC",
        stroke="#718096",
        stroke_width=1.4,
        dashed=True,
        font_size=11,
    )

    b.add_box(
        "order_sync_bundle",
        (
            "<b>Ordering Sync Port Bundle</b><br/>"
            "<font style='font-size:10px'>vlsu_order_sync_t (explicit scalar ports)<br/>"
            "• host_stbuf_empty_i (1b)<br/>"
            "• vlsu_st_pending_o (1b)<br/>"
            "• vlsu_st_addr_valid_o, vlsu_st_addr_o[55:0]</font>"
        ),
        1210,
        105,
        350,
        130,
        fill="#FFF3E0",
        stroke=COL_WIRE_ORDER,
        stroke_width=1.8,
        font_size=11,
    )

    b.add_box(
        "hpdcache_adapter",
        (
            "<b>vlsu_hpdcache_adapter</b> (0-cyc comb)<br/>"
            "<font style='font-size:10px'>vlsu_mem_req_t/rsp_t ↔ HPDcache Port<br/>"
            "• ADDR_W=56, DATA_W=64, TID_W=4<br/>"
            "• op→we, addr→paddr, be[7:0], size[2:0]<br/>"
            "• cacheable=1, bufferable=1, rsp.error</font>"
        ),
        1660,
        105,
        330,
        130,
        fill=COL_BOX_BG,
        stroke="#326CA8",
        stroke_width=1.8,
        font_size=12,
    )

    b.add_box(
        "hpdcache_mem",
        (
            "<b>HPDcache L1D + AXI4 Burst Merger</b><br/>"
            "<font style='font-size:10px'>Physically-Indexed Requester Port<br/>"
            "• Direct L1D access (PLEN=56, 64b)<br/>"
            "• 16 TIDs (0..13 LD, 14..15 ST)<br/>"
            "• AXI4 downstream burst coalescing</font>"
        ),
        2100,
        105,
        300,
        130,
        fill="#E3F2FD",
        stroke="#1E5A99",
        stroke_width=1.8,
        font_size=12,
    )

    # Top Band [V/R] badges
    b.add_vr_badge("vr_cvxif", 386, 130)
    b.add_vr_badge("vr_hpd", 2026, 130)

    # =========================================================================
    # BOLD DASHED OUTER CONTAINER: vpu_portable_top
    # =========================================================================
    b.add_container(
        "core_portable_top",
        "vpu_portable_top — 100% Host- &amp; Cache-Agnostic Portable VPU / VLSU Core  (imports ONLY vlsu_if_pkg + vpu_pkg; 0 CV-X-IF / HPDcache refs)",
        40,
        350,
        2400,
        1060,
        fill=COL_CORE_BG,
        stroke=COL_CORE_STROKE,
        dashed=True,
        stroke_width=3,
        font_size=14,
    )

    # =========================================================================
    # LANE 1 (Soft Green): Decode, CSR & Legality (vpu_sequencer Frontend)
    # =========================================================================
    b.add_container(
        "lane1_frontend",
        "Decode, CSR &amp; Legality (vpu_sequencer)",
        60,
        400,
        360,
        640,
        fill=COL_LANE1_BG,
        stroke=COL_LANE1_STROKE,
        stroke_width=2,
        font_size=12,
        align="center",
    )

    b.add_box(
        "rvv_decoder",
        (
            "<b>RVV 1.0 Decoder &amp; Legality Checker</b><br/>"
            "<font style='font-size:10px'>• LOAD-FP (0x07), STORE-FP (0x27), OP-V (0x57)<br/>"
            "• OPCODE_SYSTEM (0x73) Zicsr <b>vstart (0x008)</b><br/>"
            "• Legacy CUSTOM0 (0x0b) compat<br/>"
            "• Sec 5.3 masked <b>vd != v0</b> (mask_overlap_ok)<br/>"
            "• EMUL / reg-align / vd-vs2 overlap check<br/>"
            "• Illegal → accept=0, ready=1 (preserves vstart)</font>"
        ),
        80,
        445,
        320,
        175,
        stroke=COL_LANE1_STROKE,
        font_size=11,
    )

    b.add_box(
        "csr_state",
        (
            "<b>Architectural CSR State</b><br/>"
            "<font style='font-size:10px'>• <b>vtype_q</b>: {vill, vma, vta, vsew[2:0], vlmul[2:0]}<br/>"
            "• <b>vl_q[9:0]</b> (0..512, VLMAX for e8,m8)<br/>"
            "• <b>vstart_q[9:0]</b> (masked to 9b, commit-gated reset)<br/>"
            "• <b>ff_exc_cnt_q[63:0]</b> (elem-0 FF fault counter)</font>"
        ),
        80,
        655,
        320,
        145,
        stroke=COL_LANE1_STROKE,
        font_size=11,
    )

    b.add_box(
        "local_staging",
        (
            "<b>Local Op Deferred-Commit Staging</b><br/>"
            "<font style='font-size:10px'>• vsetvli / vsetivli / vsetvl / vstart CSR / vmv.s.x / vmv.x.s<br/>"
            "• Fast path (same_cyc_commit): 0-cyc update &amp; seq_res_valid_q<br/>"
            "• Deferred path: <b>loc_pend_valid_q</b> stages CSR/VRF update<br/>"
            "  until host_commit_i; commit_kill=1 cleanly rolls back<br/>"
            "• Stalls next decode while loc_pend_valid_q==1</font>"
        ),
        80,
        835,
        320,
        180,
        stroke=COL_LANE1_STROKE,
        font_size=11,
    )

    # =========================================================================
    # LEGEND BOX (Bottom-Left Corner under Lane 1)
    # =========================================================================
    b.add_box(
        "legend_box",
        (
            "<b>Legend &amp; Verified RTL Parameters</b><br/>"
            "<font style='font-size:9.5px'>"
            "<b>Color Zones:</b> Yellow=vlsu_top Adapters | Green=Frontend/CSR | "
            "Gray=Queues/VALU | Blue=vlsu_core Datapath | Pink=VRF/Commit | White=Sep Bars<br/>"
            "<b>Badges:</b> <font color='#9C7A00'><b>[V/R]</b></font> Valid/Ready Handshake &nbsp;|&nbsp; "
            "<b>Wire Colors:</b> <font color='#1F3A5F'>Ctrl</font>, <font color='#1B6E3A'>Data/Mem</font>, "
            "<font color='#8E24AA'>v0_mask</font>, <font color='#C62828'>Done/FF-Exc</font>, <font color='#C45B00'>OrderSync</font><br/>"
            "<b>RTL Params:</b> VLEN=512, ELEN=64, VLENB=64, VRF=32×512b | "
            "sb_q=8, iq_q=4, sq_q=4 (+2 ST TIDs), cq_q=14 (8 waiters) | "
            "ENABLE_VLSU_COALESCE=1 (WAIT=4), VALU_LATENCY=1, ENABLE_HOST_ORDER_SYNC=0</font>"
        ),
        60,
        1075,
        360,
        185,
        fill="#F8FAFC",
        stroke="#4A5568",
        stroke_width=1.5,
        font_size=10,
        align="left",
        valign="top",
        extra_style="spacing=8;",
    )

    # =========================================================================
    # VERTICAL WHITE SEPARATOR BAR 1: Scoreboard (sb_q[0..7])
    # =========================================================================
    b.add_container(
        "sep1_scoreboard",
        "Scoreboard (sb_q[0..7])",
        480,
        400,
        220,
        860,
        fill=COL_SEP_BG,
        stroke=COL_SEP_STROKE,
        stroke_width=2.2,
        font_size=12,
        align="center",
    )

    b.add_stacked_queue(
        "sb_slots",
        "<b>sb_q[0..7] (SB_DEPTH=8)</b>",
        [
            "Slot 0 (cmd_id=0): valid | comm | clr_vst",
            "Slot 1 (cmd_id=1): is_st | is_ff | res_pnd",
            "Slot 2..6: wr_mask[31:0] | rd_mask[31:0]",
            "Slot 7 (cmd_id=7): host_id[7:0] | exc/code",
        ],
        "Tracks in-flight LD(4)+ST(4)/VALU;<br/>holds exc &amp; exccode[5:0] per cmd_id",
        495,
        445,
        190,
        255,
        stroke=COL_SEP_STROKE,
    )

    b.add_box(
        "sb_hazards",
        (
            "<b>VRF Hazard Masks</b><br/>"
            "<font style='font-size:9.5px'>• <b>vreg_busy_read[31:0]</b><br/>"
            "• <b>vreg_busy_write[31:0]</b><br/>"
            "• <b>v0</b> mask RAW/WAR lock<br/>"
            "  (bit 0 on masked ops)<br/>"
            "• vrf_raw / waw / war_hazard<br/>"
            "• sb_has_ff_inflight stall<br/>"
            "• sb_has_uncomm_vstart stall</font>"
        ),
        495,
        740,
        190,
        220,
        fill="#F7FAFC",
        stroke=COL_SEP_STROKE,
        font_size=10,
    )

    b.add_box(
        "sb_commit",
        (
            "<b>Commit/Kill &amp; Result Arb</b><br/>"
            "<font style='font-size:9.5px'>• same_cyc_commit / kill<br/>"
            "• def_commit_hit gated by<br/>"
            "  !committed &amp;&amp; !res_pending<br/>"
            "• Clears vstart_q on commit<br/>"
            "• Result arb: seq_res &gt; sb_res<br/>"
            "• Drives host_result_o (exc/5)</font>"
        ),
        495,
        1000,
        190,
        220,
        fill="#F7FAFC",
        stroke=COL_SEP_STROKE,
        font_size=10,
    )

    # =========================================================================
    # LANE 2 (Soft Gray): In-Order Dispatch & Execution Queues
    # =========================================================================
    b.add_container(
        "lane2_queues",
        "In-Order Dispatch &amp; Execution Queues",
        780,
        400,
        360,
        860,
        fill=COL_LANE2_BG,
        stroke=COL_LANE2_STROKE,
        stroke_width=2,
        font_size=12,
        align="center",
    )

    b.add_stacked_queue(
        "iq_group",
        "<b>Load Issue Queue — iq_q[0..3] (IQ_DEPTH=4)</b>",
        [
            "IQ[0]: valid | committed | killed | is_ordered | is_ff",
            "IQ[1]: mode | eew/idx_eew | nf[2:0] | vstart/expand_cnt",
            "IQ[2]: vl[9:0] | pending_cnt[9:0] | older_sq_mask[3:0]",
            "IQ[3]: v0_mask_i skip (iq_mask_skip) | cmd_id[3:0]",
        ],
        "Commit-gated load expansion (!killed &amp; committed);<br/>ordered loads serialize (pending_cnt==0); RAW vs sq_q",
        800,
        445,
        320,
        255,
        stroke=COL_LANE2_STROKE,
    )

    b.add_stacked_queue(
        "sq_group",
        "<b>Store Queue — sq_q[0..3] (SQ_DEPTH=4)</b>",
        [
            "SQ[0]: valid | committed | killed | is_ordered",
            "SQ[1]: st_war_blocked (vs older_iq_mask[3:0])",
            "SQ[2]: st_waw_inflight (vs st_inflight_q[0..1])",
            "SQ[3]: min_word/max_word | v0_mask_i | cmd_id[3:0]",
        ],
        "Bypasses Load CQ directly to Mem Arbiter; TIDs 14..15<br/>(ST_MAX_INFLIGHT=2); ordered stores serialize 1-in-flight",
        800,
        740,
        320,
        235,
        stroke=COL_LANE2_STROKE,
    )

    b.add_box(
        "valu_unit",
        (
            "<b>vpu_valu_behav</b> (Phase 3A Integer VALU)<br/>"
            "<font style='font-size:10px'>• VALU_LATENCY=1 + 1 reg/cyc (LMUL m1..m8)<br/>"
            "• <b>committed_q</b> gate (0-cyc fast path / deferred wait)<br/>"
            "• Prestart (<b>elem &gt;= vstart</b>), tail &amp; <b>v0_mask_i</b> gating<br/>"
            "• SEW=8/16/32/64: vadd/vsub/vmul/vmacc/vsrl/vsll/vand/vor/vmv<br/>"
            "• Reads VRF rd0/rd1/rd2; byte-granular write vd</font>"
        ),
        800,
        1015,
        320,
        205,
        stroke=COL_LANE2_STROKE,
        font_size=11,
    )

    # =========================================================================
    # LANE 3 (Soft Blue): Coalescing, Unaligned Datapath & Memory Arbiter
    # =========================================================================
    b.add_container(
        "lane3_vlsu_core",
        "Coalescing, Unaligned Datapath &amp; Arbiter (vlsu_core)",
        1220,
        400,
        400,
        860,
        fill=COL_LANE3_BG,
        stroke=COL_LANE3_STROKE,
        stroke_width=2,
        font_size=12,
        align="center",
    )

    b.add_stacked_queue(
        "cq_group",
        "<b>Coalescing Queue — cq_q[0..13] (CQ_DEPTH=14, TIDs 0..13)</b>",
        [
            "CQ[0]  (TID 0):  state(OPEN/INFLIGHT) | word_addr[52:0] | waiters[0..7]",
            "CQ[1]  (TID 1):  wait_cnt[3:0] &lt; VLSU_COALESCE_WAIT(4) | no_wait",
            "CQ[2..12]:       ENABLE_VLSU_COALESCE=1 CAM match (intra/inter-IQ)",
            "CQ[13] (TID 13): is_ordered / is_ff bypass (no cross-elem merge)",
        ],
        "Up to MAX_WAITERS=8 scatter waiters per 8 B word (VLSU_WR_PORTS=8);<br/>EARTH fan-out writes up to 8 narrow VRF slices on 1 response",
        1240,
        445,
        360,
        265,
        stroke=COL_LANE3_STROKE,
        header_fill="#EBF8FF",
    )

    b.add_box(
        "unaligned_ff_unit",
        (
            "<b>Unaligned Split-Beat, Byte-Enable &amp; FF Rollback</b><br/>"
            "<font style='font-size:10px'>• EARTH Gearbox: 8 B word splitter, <b>st_be[7:0]</b>, sub-word align/shift<br/>"
            "• <b>Fault-Only-First Rollback (vle*ff / vlseg*ff)</b>:<br/>"
            "  - <b>ff_hold_valid_q</b> / ff_hold_{vreg,boff,be,data}_q (split-beat atomic)<br/>"
            "  - <b>ff_seg_buf_q[0..7]</b> + ff_seg_commit_q (multi-field atomic)<br/>"
            "  - elem&gt;0 err → <b>vlsu_ff_vl_valid / vlsu_ff_vl[9:0]</b> (trunc)<br/>"
            "  - elem==0 err → <b>vlsu_ff_exc</b> (no VRF/vl write, cause=5)</font>"
        ),
        1240,
        745,
        360,
        225,
        stroke=COL_LANE3_STROKE,
        font_size=11,
    )

    b.add_box(
        "mem_arbiter",
        (
            "<b>Memory Arbiter &amp; Order-Sync Gate</b><br/>"
            "<font style='font-size:10px'>• Priority: Store (sq_q) &gt; WAR-flush CQ &gt; next-16B-even<br/>"
            "  &gt; even 8 B word &gt; odd 8 B word (burst-friendly)<br/>"
            "• <b>load_order_stall = ENABLE_HOST_ORDER_SYNC &amp;&amp; !host_stbuf_empty_i</b><br/>"
            "  (0-cyc bypassed when ENABLE_HOST_ORDER_SYNC==0)<br/>"
            "• Drives vlsu_st_pending_o, vlsu_st_addr_valid_o, vlsu_st_addr_o[55:0]</font>"
        ),
        1240,
        1010,
        360,
        210,
        stroke=COL_LANE3_STROKE,
        font_size=11,
    )

    # =========================================================================
    # VERTICAL WHITE SEPARATOR BAR 2: Generic Memory Interface
    # =========================================================================
    b.add_container(
        "sep2_mem_if",
        "Generic Memory I/F (vlsu_if_pkg)",
        1680,
        400,
        220,
        860,
        fill=COL_SEP_BG,
        stroke=COL_SEP_STROKE,
        stroke_width=2.2,
        font_size=12,
        align="center",
    )

    b.add_box(
        "mem_req_box",
        (
            "<b>vlsu_mem_req_t</b><br/>"
            "<font style='font-size:9.5px'>mem_req_valid_o / ready_i<br/>"
            "• op[1:0] (LOAD=0, STORE=1)<br/>"
            "• addr[55:0] (ADDR_W=56)<br/>"
            "• size[2:0], be[7:0]<br/>"
            "• wdata[63:0] (DATA_W=64)<br/>"
            "• tid[3:0] (0..13 LD, 14..15 ST)<br/>"
            "• cacheable, bufferable,<br/>"
            "  idempotent</font>"
        ),
        1695,
        480,
        190,
        280,
        fill="#EBF8FF",
        stroke="#2B6CB0",
        font_size=10,
    )

    b.add_box(
        "mem_rsp_box",
        (
            "<b>vlsu_mem_rsp_t</b><br/>"
            "<font style='font-size:9.5px'>mem_rsp_valid_i / ready_o=1<br/>"
            "• rdata[63:0] (DATA_W=64)<br/>"
            "• tid[3:0] (TID_W=4)<br/>"
            "• error (1b → FF/exc)<br/>"
            "• aborted (1b)</font>"
        ),
        1695,
        840,
        190,
        200,
        fill="#E6FFFA",
        stroke="#2C7A7B",
        font_size=10,
    )

    # =========================================================================
    # LANE 4 (Soft Pink): VRF Writeback & Architectural Commit
    # =========================================================================
    b.add_container(
        "lane4_vrf_commit",
        "VRF Writeback &amp; Architectural Commit",
        1980,
        400,
        420,
        860,
        fill=COL_LANE4_BG,
        stroke=COL_LANE4_STROKE,
        stroke_width=2,
        font_size=12,
        align="center",
    )

    b.add_box(
        "vpu_vrf_unit",
        (
            "<b>vpu_vrf — Shared Vector Register File</b><br/>"
            "<font style='font-size:10px'><b>Geometry: 32 × 512-bit (v0..v31, VLENB=64 B)</b><br/><br/>"
            "<b>Write Ports (byte-granular):</b><br/>"
            "• <b>8× VLSU EARTH Scatter</b>: vlsu_wr_{en,vreg,boff,be,data}[7:0]<br/>"
            "• <b>1× VALU Wide WB</b>: valu_wr_{en,vreg[4:0],be[63:0],data[511:0]}<br/>"
            "• <b>1× Sequencer Local</b>: seq_wr_* (vmv.s.x / legacy zeroing)<br/><br/>"
            "<b>Combinational Read Ports (512-bit):</b><br/>"
            "• 3× VLSU (rd0=vs3 store data, rd1/rd2=vs2 load/store idx)<br/>"
            "• 3× VALU (rd0=vs2, rd1=vs1, rd2=vd vmacc acc) + 1× Seq (vmv.x.s)<br/>"
            "• Dedicated mask output: <b>v0_mask_o[511:0] = vrf_q[0]</b></font>"
        ),
        2000,
        445,
        380,
        385,
        stroke=COL_LANE4_STROKE,
        font_size=11,
    )

    b.add_box(
        "completion_unit",
        (
            "<b>Completion, FF Truncation &amp; Exception Logic</b><br/>"
            "<font style='font-size:10px'>• <b>vlsu_ld_done_valid / cmd_id[3:0]</b> (IQ pending_cnt==0)<br/>"
            "• <b>vlsu_st_done_valid / cmd_id[3:0]</b> (SQ inflight==0)<br/>"
            "• <b>valu_done_valid / cmd_id[3:0]</b> (last LMUL slice)<br/>"
            "• <b>vlsu_ff_vl_valid / vlsu_ff_vl[9:0]</b> → updates <b>vl_q</b><br/>"
            "• <b>vlsu_ff_exc</b> → sets <b>sb_q.exc=1, exccode=6'd5</b><br/>"
            "  (Load Access Fault) → <b>vlsu_host_result_t</b><br/>"
            "• Releases sb_q wr_mask/rd_mask locks on retirement</font>"
        ),
        2000,
        885,
        380,
        335,
        stroke=COL_LANE4_STROKE,
        font_size=11,
    )

    # =========================================================================
    # INTER-LANE [V/R] HANDSHAKE BADGES (placed in clear corridors, 0 overlaps)
    # =========================================================================
    b.add_vr_badge("vr_host_issue", 260, 290)
    b.add_vr_badge("vr_host_res", 730, 290)
    b.add_vr_badge("vr_vlsu_disp", 720, 505)
    b.add_vr_badge("vr_sq_disp", 704, 795)
    b.add_vr_badge("vr_valu_disp", 720, 1065)
    b.add_vr_badge("vr_mem_req_in", 1624, 570)
    b.add_vr_badge("vr_mem_req_up", 1730, 290)

    # =========================================================================
    # ORTHOGONAL EDGES WITH EXPLICIT CORRIDOR WAYPOINTS (ZERO CROSSINGS)
    # =========================================================================

    # 1. Top Band horizontal edges
    b.add_edge(
        "e_cva6_cvxif",
        "cva6_host",
        "cvxif_adapter",
        "cvxif_req_i / resp_o",
        bidirectional=True,
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_CTRL,
        stroke_width=2.0,
        label_offset=(0, 16),
    )
    b.add_edge(
        "e_cvxif_copro",
        "cvxif_adapter",
        "cvxif_copro",
        "claimed==0 bypass",
        bidirectional=True,
        dashed=True,
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.5),
        color="#718096",
        stroke_width=1.4,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_hpd_l1d",
        "hpdcache_adapter",
        "hpdcache_mem",
        "hpdcache_req / rsp",
        bidirectional=True,
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_offset=(0, 16),
    )

    # 2. Top Band <-> vpu_portable_top (y = 260..350 corridor)
    b.add_edge(
        "e_host_issue",
        "cvxif_adapter",
        "rvv_decoder",
        "host_issue_req_i / resp_o -->",
        waypoints=[(520, 320), (240, 320)],
        exit_xy=(0.2, 1.0),
        entry_xy=(0.5, 0.0),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_pos=-0.1,
        label_offset=(0, -10),
    )
    b.add_edge(
        "e_host_commit",
        "cvxif_adapter",
        "sb_slots",
        "host_commit_i {id[7:0], kill}",
        waypoints=[(590, 295), (590, 445)],
        exit_xy=(0.42, 1.0),
        entry_xy=(0.5, 0.0),
        color=COL_WIRE_CTRL,
        stroke_width=1.6,
        label_pos=-0.4,
        label_offset=(-58, 0),
    )
    b.add_edge(
        "e_host_result",
        "sb_commit",
        "cvxif_adapter",
        "<-- host_result_o {data[63:0], exc, exccode[5:0]}",
        waypoints=[(455, 1110), (455, 295), (710, 295)],
        exit_xy=(0.0, 0.5),
        entry_xy=(0.8, 1.0),
        color=COL_WIRE_EXC,
        stroke_width=1.8,
        label_pos=-0.35,
        label_offset=(95, -12),
    )

    # Ordering Sync Bundle <-> Memory Arbiter (via Corridor 4 x=1668, clear of vr_mem_req_in)
    b.add_edge(
        "e_order_sync",
        "order_sync_bundle",
        "mem_arbiter",
        "host_stbuf_empty_i / vlsu_st_pending / st_addr[55:0]",
        bidirectional=True,
        waypoints=[(1480, 305), (1668, 305), (1668, 1150)],
        exit_xy=(0.77, 1.0),
        entry_xy=(1.0, 0.67),
        color=COL_WIRE_ORDER,
        stroke_width=1.8,
        label_pos=-0.55,
        label_offset=(0, -12),
    )

    # Generic Memory I/F <-> vlsu_hpdcache_adapter
    b.add_edge(
        "e_mem_req_up",
        "mem_req_box",
        "hpdcache_adapter",
        "mem_req_o (56b addr, 64b data, 4b tid)",
        waypoints=[(1790, 320), (1790, 235)],
        exit_xy=(0.5, 0.0),
        entry_xy=(0.39, 1.0),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=0.1,
        label_offset=(95, 0),
    )
    b.add_edge(
        "e_mem_rsp_dn",
        "hpdcache_adapter",
        "mem_rsp_box",
        "mem_rsp_i {rdata[63:0], tid[3:0], error}",
        waypoints=[(1935, 235), (1935, 900)],
        exit_xy=(0.83, 1.0),
        entry_xy=(1.0, 0.3),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=-0.55,
        label_offset=(75, 0),
    )

    # 3. Lane 1 internal & Lane 1 <-> Separator Bar 1
    b.add_edge(
        "e_csr_dec",
        "csr_state",
        "rvv_decoder",
        "vtype_q, vl_q[9:0], vstart_q[9:0]",
        exit_xy=(0.5, 0.0),
        entry_xy=(0.5, 1.0),
        color=COL_WIRE_CTRL,
        label_offset=(75, 0),
    )
    b.add_edge(
        "e_dec_local",
        "rvv_decoder",
        "local_staging",
        "local op (vset*/vstart/vmv)",
        waypoints=[(70, 560), (70, 920)],
        exit_xy=(0.0, 0.65),
        entry_xy=(0.0, 0.47),
        color=COL_WIRE_CTRL,
        label_pos=0.0,
        label_offset=(62, 0),
    )
    b.add_edge(
        "e_local_csr",
        "local_staging",
        "csr_state",
        "committed CSR update",
        exit_xy=(0.5, 0.0),
        entry_xy=(0.5, 1.0),
        color=COL_WIRE_CTRL,
        label_offset=(60, 0),
    )
    b.add_edge(
        "e_dec_sb",
        "rvv_decoder",
        "sb_slots",
        "rd/wr_mask[31:0] -->",
        waypoints=[(440, 530), (495, 530)],
        exit_xy=(1.0, 0.49),
        entry_xy=(0.0, 0.33),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_offset=(0, -12),
    )
    b.add_edge(
        "e_sb_haz_dec",
        "sb_hazards",
        "rvv_decoder",
        "<-- vrf_hazard",
        waypoints=[(435, 810), (435, 595)],
        exit_xy=(0.0, 0.32),
        entry_xy=(1.0, 0.86),
        color=COL_WIRE_EXC,
        dashed=True,
        label_pos=-0.25,
        label_offset=(-5, 0),
    )

    # 4. Separator Bar 1 -> Lane 2 (Corridor 2 x=700..780)
    b.add_edge(
        "e_sb_iq",
        "sb_slots",
        "iq_group",
        "vlsu_disp_uop (LD) -->",
        waypoints=[(740, 555), (800, 555)],
        exit_xy=(1.0, 0.43),
        entry_xy=(0.0, 0.43),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_sb_sq",
        "sb_slots",
        "sq_group",
        "vlsu_disp_uop (ST) -->",
        waypoints=[(756, 650), (756, 825)],
        exit_xy=(1.0, 0.8),
        entry_xy=(0.0, 0.36),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_pos=0.45,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_sb_valu",
        "sb_commit",
        "valu_unit",
        "valu_disp_uop + commit/kill -->",
        waypoints=[(745, 1110), (800, 1110)],
        exit_xy=(1.0, 0.5),
        entry_xy=(0.0, 0.46),
        color=COL_WIRE_CTRL,
        stroke_width=1.8,
        label_offset=(0, -14),
    )

    # 5. Lane 2 -> Lane 3 (Corridor 3 x=1140..1220)
    b.add_edge(
        "e_iq_cq",
        "iq_group",
        "cq_group",
        "word_addr[52:0] + waiter -->",
        waypoints=[(1180, 565), (1240, 565)],
        exit_xy=(1.0, 0.47),
        entry_xy=(0.0, 0.45),
        color=COL_WIRE_DATA,
        stroke_width=1.8,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_sq_align",
        "sq_group",
        "unaligned_ff_unit",
        "st_paddr / wdata -->",
        waypoints=[(1180, 855), (1240, 855)],
        exit_xy=(1.0, 0.49),
        entry_xy=(0.0, 0.49),
        color=COL_WIRE_DATA,
        stroke_width=1.8,
        label_offset=(0, -14),
    )
    b.add_edge(
        "e_sq_arb",
        "sq_group",
        "mem_arbiter",
        "req_store_valid (CQ bypass)",
        waypoints=[(1180, 940), (1180, 1085)],
        exit_xy=(1.0, 0.85),
        entry_xy=(0.0, 0.36),
        color=COL_WIRE_CTRL,
        stroke_width=1.6,
        label_pos=0.25,
        label_offset=(0, 14),
    )

    # 6. Lane 3 internal & Lane 3 <-> Separator Bar 2
    b.add_edge(
        "e_cq_arb",
        "cq_group",
        "mem_arbiter",
        "cq_issue_eligible[13:0]",
        waypoints=[(1612, 620), (1612, 1055)],
        exit_xy=(1.0, 0.66),
        entry_xy=(1.0, 0.21),
        color=COL_WIRE_CTRL,
        stroke_width=1.6,
        label_pos=0.0,
        label_offset=(-55, 0),
    )
    b.add_edge(
        "e_align_arb",
        "unaligned_ff_unit",
        "mem_arbiter",
        "st_be[7:0], st_wdata[63:0]",
        exit_xy=(0.5, 1.0),
        entry_xy=(0.5, 0.0),
        color=COL_WIRE_DATA,
        stroke_width=1.6,
        label_offset=(68, 0),
    )
    b.add_edge(
        "e_arb_memreq",
        "mem_arbiter",
        "mem_req_box",
        "mem_req_o (TID 0..15) -->",
        waypoints=[(1645, 1095), (1645, 620)],
        exit_xy=(1.0, 0.4),
        entry_xy=(0.0, 0.5),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=-0.05,
        label_offset=(-12, 0),
    )
    b.add_edge(
        "e_memrsp_ff",
        "mem_rsp_box",
        "unaligned_ff_unit",
        "<-- rsp.error (FF rollback)",
        waypoints=[(1635, 920), (1635, 860)],
        exit_xy=(0.0, 0.4),
        entry_xy=(1.0, 0.51),
        color=COL_WIRE_EXC,
        stroke_width=1.6,
        label_offset=(0, -14),
    )

    # 7. Separator Bar 2 -> Lane 4 (Corridor 5 x=1900..1980)
    b.add_edge(
        "e_memrsp_vrf",
        "mem_rsp_box",
        "vpu_vrf_unit",
        "8× EARTH scatter WB (vlsu_wr_*[7:0])",
        waypoints=[(1955, 880), (1955, 610)],
        exit_xy=(1.0, 0.2),
        entry_xy=(0.0, 0.43),
        color=COL_WIRE_DATA,
        stroke_width=2.0,
        label_pos=-0.1,
        label_offset=(-15, 0),
    )
    b.add_edge(
        "e_memrsp_comp",
        "mem_rsp_box",
        "completion_unit",
        "ld/st rsp retire -->",
        waypoints=[(1940, 995), (2000, 995)],
        exit_xy=(1.0, 0.78),
        entry_xy=(0.0, 0.33),
        color=COL_WIRE_CTRL,
        stroke_width=1.6,
        label_offset=(0, -14),
    )

    # 8. Bottom Feedback Corridor (y = 1280..1390): 3 strictly separated parallel tracks
    # Track 1 (y = 1295): VALU <-> VRF read/write datapath
    b.add_edge(
        "e_valu_vrf",
        "valu_unit",
        "vpu_vrf_unit",
        "valu_wr_* / rd0..2 (512-bit VRF port) -->",
        bidirectional=True,
        waypoints=[(960, 1295), (1960, 1295), (1960, 760)],
        exit_xy=(0.5, 1.0),
        entry_xy=(0.0, 0.82),
        color=COL_WIRE_DATA,
        stroke_width=1.8,
        label_pos=-0.25,
        label_offset=(0, -10),
    )

    # Track 2 (y = 1335): Completion, FF vl truncation & FF exc -> Scoreboard & CSR
    b.add_edge(
        "e_comp_sb",
        "completion_unit",
        "sb_commit",
        "<-- vlsu_ld/st_done, valu_done, vlsu_ff_exc (exccode=5)",
        waypoints=[(2190, 1335), (590, 1335)],
        exit_xy=(0.5, 1.0),
        entry_xy=(0.5, 1.0),
        color=COL_WIRE_EXC,
        stroke_width=1.8,
        label_pos=0.05,
        label_offset=(0, -11),
    )
    b.add_edge(
        "e_comp_vl",
        "completion_unit",
        "csr_state",
        "<-- vlsu_ff_vl_valid / vlsu_ff_vl[9:0] (vl_q trunc)",
        waypoints=[(2120, 1335), (445, 1335), (445, 725)],
        exit_xy=(0.32, 1.0),
        entry_xy=(1.0, 0.48),
        color=COL_WIRE_EXC,
        dashed=True,
        stroke_width=1.5,
        label_pos=-0.72,
        label_offset=(120, -11),
    )

    # Track 3 (y = 1375): Dedicated v0_mask_o[511:0] feedback from VRF -> IQ / SQ / VALU
    b.add_edge(
        "e_v0_mask_iq",
        "vpu_vrf_unit",
        "iq_group",
        "<-- v0_mask_o[511:0] (dedicated vrf_q[0] mask feedback to iq_q / sq_q / valu)",
        waypoints=[(2418, 700), (2418, 1375), (762, 1375), (762, 645)],
        exit_xy=(1.0, 0.66),
        entry_xy=(0.0, 0.78),
        color=COL_WIRE_MASK,
        stroke_width=1.8,
        label_pos=-0.1,
        label_offset=(0, -11),
    )
    b.add_edge(
        "e_v0_mask_sq",
        "vpu_vrf_unit",
        "sq_group",
        "",
        waypoints=[(2418, 700), (2418, 1375), (762, 1375), (762, 905)],
        exit_xy=(1.0, 0.66),
        entry_xy=(0.0, 0.70),
        color=COL_WIRE_MASK,
        stroke_width=1.5,
    )
    b.add_edge(
        "e_v0_mask_valu",
        "vpu_vrf_unit",
        "valu_unit",
        "",
        waypoints=[(2418, 700), (2418, 1375), (762, 1375), (762, 1175)],
        exit_xy=(1.0, 0.66),
        entry_xy=(0.0, 0.78),
        color=COL_WIRE_MASK,
        stroke_width=1.5,
    )

    # Local sequencer VRF write/read hook (vmv.s.x / vmv.x.s) via bottom-top safe rail
    b.add_edge(
        "e_local_vrf",
        "local_staging",
        "vpu_vrf_unit",
        "seq_wr_* / seq_rd_* (vmv.s.x / vmv.x.s)",
        bidirectional=True,
        dashed=True,
        waypoints=[(428, 960), (428, 378), (2190, 378)],
        exit_xy=(1.0, 0.7),
        entry_xy=(0.5, 0.0),
        color="#2B6CB0",
        stroke_width=1.3,
        label_pos=0.05,
        label_offset=(0, -9),
    )

    return b


# ---------------------------------------------------------------------------
# Mandatory Programmatic Validation
# ---------------------------------------------------------------------------
def validate_drawio_xml(xml_path: Path, builder: DrawioBuilder) -> Dict[str, object]:
    """
    Validates generated .drawio file directly from disk:
      1. Valid XML parse (xml.etree.ElementTree)
      2. 0 duplicate id attributes
      3. 0 dangling source / target references on edges
      4. 0 bounding-box overlaps among ALL non-container foreground component boxes
    """
    tree = ET.parse(xml_path)
    root = tree.getroot()

    seen_ids: Dict[str, int] = {}
    dup_ids: List[str] = []
    vertex_ids: set[str] = set()
    dangling_edges: List[Tuple[str, str, str]] = []
    edge_count = 0

    for cell in root.iter("mxCell"):
        cid = cell.attrib.get("id")
        if cid is not None:
            seen_ids[cid] = seen_ids.get(cid, 0) + 1
            if seen_ids[cid] == 2:
                dup_ids.append(cid)
            if cell.attrib.get("vertex") == "1":
                vertex_ids.add(cid)

    for cell in root.iter("mxCell"):
        if cell.attrib.get("edge") == "1":
            edge_count += 1
            eid = cell.attrib.get("id", "<no-id>")
            src = cell.attrib.get("source", "")
            tgt = cell.attrib.get("target", "")
            if src not in vertex_ids or tgt not in vertex_ids:
                dangling_edges.append((eid, src, tgt))

    # Pairwise bounding-box overlap check among ALL non-container foreground boxes
    fg_boxes = [box for box in builder.boxes.values() if not box.is_container]
    overlaps: List[Tuple[str, str, float, float]] = []
    for i in range(len(fg_boxes)):
        a = fg_boxes[i]
        for j in range(i + 1, len(fg_boxes)):
            c = fg_boxes[j]
            ox = min(a.x + a.w, c.x + c.w) - max(a.x, c.x)
            oy = min(a.y + a.h, c.y + c.h) - max(a.y, c.y)
            if ox > 0 and oy > 0:
                overlaps.append((a.cell_id, c.cell_id, ox, oy))

    # Orthogonal wire segment vs unrelated foreground box crossing check
    def _anchor(bid: str, style: str, prefix: str) -> Tuple[float, float]:
        bx = builder.boxes[bid]
        ax, ay = 0.5, 0.5
        for part in style.split(";"):
            if part.startswith(prefix + "X="):
                ax = float(part.split("=")[1])
            elif part.startswith(prefix + "Y="):
                ay = float(part.split("=")[1])
        return (bx.x + ax * bx.w, bx.y + ay * bx.h)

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

    wire_crossings: List[Tuple[str, str]] = []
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
        for k in range(len(pts) - 1):
            for bx in fg_boxes:
                if bx.cell_id in (src, tgt) or bx.cell_id.startswith(src + "_") or bx.cell_id.startswith(tgt + "_"):
                    continue
                if _seg_hits_box(pts[k], pts[k + 1], bx):
                    wire_crossings.append((eid, bx.cell_id))

    return {
        "xml_valid": True,
        "total_cells": len(seen_ids),
        "vertex_count": len(vertex_ids),
        "foreground_box_count": len(fg_boxes),
        "container_count": sum(1 for bx in builder.boxes.values() if bx.is_container),
        "edge_count": edge_count,
        "duplicate_ids": dup_ids,
        "dangling_edges": dangling_edges,
        "overlaps": overlaps,
        "wire_crossings": wire_crossings,
    }


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    out_path = repo_root / "docs" / "vlsu_microarch.drawio"

    builder = build_diagram()
    xml_text = builder.to_xml_string()
    out_path.write_text(xml_text, encoding="utf-8")

    report = validate_drawio_xml(out_path, builder)

    print("=== Draw.io Generation & Programmatic Validation Report ===")
    print(f"Output file           : {out_path}")
    print(f"XML parse             : {'PASS' if report['xml_valid'] else 'FAIL'}")
    print(f"Total mxCells         : {report['total_cells']} "
          f"(containers={report['container_count']}, foreground_boxes={report['foreground_box_count']}, "
          f"edges={report['edge_count']})")
    print(f"Duplicate IDs         : {len(report['duplicate_ids'])}")
    print(f"Dangling edge refs    : {len(report['dangling_edges'])}")
    print(f"Foreground box overlaps: {len(report['overlaps'])}")
    print(f"Wire-vs-box crossings : {len(report['wire_crossings'])}")

    if report["duplicate_ids"]:
        print("ERROR Duplicate IDs:", report["duplicate_ids"], file=sys.stderr)
    if report["dangling_edges"]:
        print("ERROR Dangling edges:", report["dangling_edges"], file=sys.stderr)
    if report["overlaps"]:
        for a_id, b_id, ox, oy in report["overlaps"]:
            print(f"ERROR Overlap: {a_id} <-> {b_id} ({ox:.1f} x {oy:.1f} px)", file=sys.stderr)
    if report["wire_crossings"]:
        for eid, bid in report["wire_crossings"]:
            print(f"ERROR Wire crossing: {eid} hits {bid}", file=sys.stderr)

    ok = (
        report["xml_valid"]
        and len(report["duplicate_ids"]) == 0
        and len(report["dangling_edges"]) == 0
        and len(report["overlaps"]) == 0
        and len(report["wire_crossings"]) == 0
    )
    print(f"VALIDATION VERDICT    : {'PASS (0 errors)' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
