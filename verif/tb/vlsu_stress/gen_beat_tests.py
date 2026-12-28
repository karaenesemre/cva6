#!/usr/bin/env python3
# Copyright 2026
# SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
"""Generate deterministic RVV programs for the 8 B beat path of vlsu_core (S13-S18).

  S13  every EEW x base offset 0..7, loads then stores, whole groups and vstart resumes
  S14  masked stores and loads whose masks leave runs of empty 8 B words, across LMUL registers
  S15  vstart scaling of vs<n>r, vl<n>re<eew>, vlm and vsm under unrelated vtype.vsew settings
  S16+ random mix: any EEW/EMUL/vl/vstart/mask/offset, overlapping RAW/WAR/WAW streams, slow-path
       strided ops, VALU producers and speculative kills

Each loaded register group is dumped with vs<n>r into a log area, so a wrong byte is visible even
if a later instruction overwrites the register.
"""
import os
import random
from pathlib import Path

BASE = 0x80010000
WORK, WORK_END = 0x0800, 0x1800   # sources and store targets
LOG, LOG_END = 0x1800, 0x3780     # register dumps (ends below the S11 fault window)
SEW_ENC = {1: "e8", 2: "e16", 4: "e32", 8: "e64"}
VLENB = 64


class Prog:
    def __init__(self, seed):
        self.r = random.Random(seed)
        self.o = ["  .section .text", "  .globl _start", "_start:"]
        self.log = LOG
        self.n = 0
        self.last = WORK + 256
        self.vtype(1, 0)
        self.p("vmv.v.i v0, -1")
        # Registers start with distinct non-zero contents: prestart, tail and masked-off bytes stay visible
        self.p(f"li a0, {BASE + 0x40:#x}")
        for g in (8, 16, 24):
            self.p(f"vl8re8.v v{g}, (a0)")
            self.p("addi a0, a0, 128")

    def p(self, s):
        self.o.append("  " + s)

    def vtype(self, sew, lm, avl=None):
        """sew in bytes, lm = log2(LMUL). avl None = VLMAX. Returns vl."""
        vlmax = (VLENB << lm) // sew if lm >= 0 else (VLENB >> -lm) // sew
        vl = vlmax if avl is None else min(avl, vlmax)
        lmul = f"m{1 << lm}" if lm >= 0 else f"mf{1 << -lm}"
        self.p(f"li t0, {vl}")
        self.p(f"vsetvli t1, t0, {SEW_ENC[sew]}, {lmul}, {self.r.choice(['ta', 'tu'])}, {self.r.choice(['ma', 'mu'])}")
        self.sew, self.lm, self.vl, self.vlmax = sew, lm, vl, vlmax
        return vl

    def vstart(self, v):
        if v:
            self.p(f"li t2, {v}")
            self.p("csrw vstart, t2")

    def mask(self, pat):
        """Fill v0 with a repeated 64-bit pattern without disturbing the current vtype setting."""
        sew, lm, vl = self.sew, self.lm, self.vl
        self.vtype(8, 0)
        self.p(f"li t3, {pat:#x}")
        self.p("vmv.v.x v0, t3")
        self.vtype(sew, lm, vl)

    def rand_mask(self):
        r = self.r
        k = r.randrange(6)
        if k == 0:
            pat = 0
        elif k == 1:
            pat = (1 << 64) - 1
        elif k == 2:
            pat = r.getrandbits(64)
        elif k == 3:                       # long empty runs with a few active elements
            pat = (1 << r.randrange(64)) | (1 << r.randrange(64))
        elif k == 4:
            pat = 0xFF << (8 * r.randrange(8))
        else:
            pat = r.getrandbits(64) & r.getrandbits(64) & r.getrandbits(64)
        self.mask(pat)

    def dump(self, vreg, n):
        if self.log + n * VLENB > LOG_END:
            self.log = LOG
        self.p(f"li a7, {BASE + self.log:#x}")
        self.p(f"vs{n}r.v v{vreg}, (a7)")
        self.log += n * VLENB

    def label(self, kill):
        self.n += 1
        if kill:
            self.o.append(f"kill_d{kill - 1}_g{self.n}:")

    def ls(self, store, eew, vreg, addr, vm=True, kill=0):
        self.p(f"li a1, {BASE + addr:#x}")
        self.label(kill)
        self.p(f"v{'s' if store else 'l'}e{eew * 8}.v v{vreg}, (a1){'' if vm else ', v0.t'}")

    def text(self):
        return "\n".join(self.o + ["  ecall", ""])


def matrix(seed):                                                     # S13
    g = Prog(seed)
    for eew in (1, 2, 4, 8):
        for off in range(8):
            vs = [0, g.r.randrange(1, 2 * VLENB // eew), 0][off % 3]
            g.vtype(eew, 1)
            g.vstart(vs)
            g.ls(False, eew, 8 + 4 * (off & 1), WORK + 0x40 * eew + off)
            g.dump(8 + 4 * (off & 1), 2)
            avl = g.r.choice([1, 2, 3, VLENB // eew - 1, VLENB // eew + 1, 2 * VLENB // eew])
            vl = g.vtype(eew, 1, avl)
            g.vstart(g.r.randrange(vl) if off & 1 else 0)
            g.ls(True, eew, 16 + 2 * off, WORK + 0x400 + 0x88 * off + off)
    return g


def masked(seed):                                                     # S14
    g = Prog(seed)
    pats = [0x0000000000000001, 0x8000000000000000, 0x0000FFFF00000000, 0xFF000000000000FF, 0,
            0x0000000100000080, 0x00000000FF000000]
    for k, pat in enumerate(pats):
        for eew in (1, 2, 4, 8):
            lm = (3, 1, 2)[(k + eew) % 3]
            off = (3 * k + eew) % 8
            g.vtype(eew, lm)
            g.mask(pat)
            vs = g.r.randrange(g.vl // 2) if k & 1 else 0
            g.vstart(vs)
            g.ls(True, eew, 16, WORK + 0x100 + off, vm=False)
            g.vstart(vs)
            g.ls(False, eew, 8, WORK + 0x100 + (off ^ 5), vm=False)   # RAW over the holes
            g.dump(8, 1 << lm)
    return g


def scaling(seed):                                                    # S15
    g = Prog(seed)
    for sew in (1, 2, 4, 8):
        for n in (1, 2, 4, 8):
            g.vtype(sew, 0, 3)
            off = g.r.randrange(8)
            g.vstart(g.r.randrange(1, n * VLENB))                     # byte units
            g.p(f"li a1, {BASE + WORK + 0x200 + off:#x}")
            g.p(f"vs{n}r.v v16, (a1)")
            eew = g.r.choice([1, 2, 4, 8])
            g.vstart(g.r.randrange(1, n * VLENB // eew))              # units of the encoded EEW
            g.p(f"li a1, {BASE + WORK + 0x200 + g.r.randrange(8):#x}")
            g.p(f"vl{n}re{eew * 8}.v v8, (a1)")
            g.dump(8, n)
        g.vtype(sew, 3)
        evl = (g.vl + 7) // 8
        for k in range(3):
            g.vstart(min(k * 3, evl - 1))                             # byte units
            g.p(f"li a1, {BASE + WORK + 0x33 + 0x51 * k + sew:#x}")
            g.p("vsm.v v17, (a1)")
            g.vstart(min(k * 2 + 1, evl - 1))
            g.p("vlm.v v9, (a1)")
            g.dump(9, 1)
    return g


def rand_mix(seed, cases=110):                                        # S16+
    g = Prog(seed)
    r = g.r
    for _ in range(cases):
        eew = r.choice([1, 2, 4, 8])
        sew = r.choice([1, 2, 4, 8]) if r.random() < 0.3 else eew
        lo = {1: -3, 2: -2, 4: -1, 8: 0}[sew]
        d = {1: 0, 2: 1, 4: 2, 8: 3}[eew] - {1: 0, 2: 1, 4: 2, 8: 3}[sew]
        lm = r.choice([x for x in range(lo, 4) if -3 <= x + d <= 3])
        emul = max(lm + d, 0)
        vlmax = (VLENB << lm) // sew if lm >= 0 else (VLENB >> -lm) // sew
        per = VLENB // eew
        avl = r.choice([1, 2, 3, vlmax, vlmax, vlmax - 1, per - 1, per, per + 1, r.randint(1, vlmax)])
        vl = g.vtype(sew, lm, max(1, avl))
        vm = r.random() < 0.55
        if not vm and r.random() < 0.6:
            g.rand_mask()
        n = 1 << emul
        vd = r.randrange(max(1, 8 // n), 32 // n) * n                 # v8..v31
        nbytes = vl * eew
        hi = WORK_END - nbytes
        addr = min(max(WORK, g.last + r.randint(-72, 72)), hi) if r.random() < 0.6 else r.randint(WORK, hi)
        if r.random() < 0.3:
            addr &= ~7
        g.last = addr
        if r.random() < 0.35:
            g.vstart(r.randrange(vl) if r.random() < 0.9 else vl)
        kill = r.choice([1, 2, 6, 16]) if r.random() < 0.08 else 0
        kind = r.random()
        if kind < 0.08:                                               # element path next to the beat path
            st = r.choice([eew, 2 * eew, 3 * eew + 1])
            if nbytes // eew * st <= 0x700:
                addr = min(addr, WORK_END - nbytes // eew * st - 8)
                g.p(f"li a1, {BASE + addr:#x}")
                g.p(f"li a2, {st}")
                g.label(0)
                op = r.choice(["vlse", "vsse"])
                g.p(f"{op}{eew * 8}.v v{vd}, (a1), a2{'' if vm else ', v0.t'}")
                continue
        store = kind < 0.55
        g.ls(store, eew, vd, addr, vm, kill)
        if not store and r.random() < 0.7:
            g.dump(vd, n)
        elif sew == eew and lm >= 0 and r.random() < 0.3:             # VALU result feeds a later store
            g.p(f"vadd.vi v{vd}, v{vd}, {r.randint(1, 15)}")
    return g


PROGRAMS = [("S13_beat_matrix", matrix, 13), ("S14_beat_masked_holes", masked, 14),
            ("S15_beat_vstart_scaling", scaling, 15)] + \
           [(f"S{16 + k}_beat_random{k}", rand_mix, 1600 + k) for k in range(6)]


def write_programs(out: Path):
    """Write the programs (only when changed, so parallel runners can share the folder)."""
    out.mkdir(parents=True, exist_ok=True)
    res = []
    for label, fn, seed in PROGRAMS:
        path, text = out / f"{label}.S", fn(seed).text()
        if not path.exists() or path.read_text() != text:
            tmp = path.with_suffix(f".{os.getpid()}.tmp")
            tmp.write_text(text)
            tmp.replace(path)
        res.append((label, str(path)))
    return res
