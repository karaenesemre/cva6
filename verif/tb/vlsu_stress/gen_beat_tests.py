#!/usr/bin/env python3
# Copyright 2026
# SPDX-License-Identifier: Apache-2.0 WITH SHL-2.0
"""Generate deterministic RVV programs for the 8 B beat path of vlsu_core (S13-S21), its two VRF write ports (S22-S23)
and its operand reads (S24), for the VRF accesses of the sequencer (S25), and for deadlocks (S26).

  S13  every EEW x base offset 0..7, loads then stores, whole groups and vstart resumes
  S14  masked stores and loads whose masks leave runs of empty 8 B words, across LMUL registers
  S15  vstart scaling of vs<n>r, vl<n>re<eew>, vlm and vsm under unrelated vtype.vsew settings
  S16+ random mix: any EEW/EMUL/vl/vstart/mask/offset, overlapping RAW/WAR/WAW streams, slow-path
       strided ops, VALU producers and speculative kills
  S22  fault-only-first loads at every base offset, with and without segments (2-8 fields, EMUL 1-4), masks and
       faults in the middle of an element; an older strided load is often still in flight
  S23  responses that need several write cycles: segmented loads (unit, strided, indexed), gathers that read the same
       memory bytes more than once, and load pairs that share their memory words; stores to the same words follow
  S24  bursts of stores of every kind (unit, strided, indexed, 1-8 fields, EMUL 1/8-8, whole registers) with masks, vstart
       and kills, next to VALU work that reads the same banks; no two index words of a register are alike
  S25  vmv.x.s and vmv.s.x back to back with loads, stores and VALU work on the same few registers, with kills and
       vl = 0. The testbench compares the scalar result of every vmv.x.s
  S26  chains of loads and stores in which every access overlaps the one before and so waits for it, with up to four
       loads and four stores at once and no register in common. Many responses need several write cycles. A cycle in
       the waiting ends in the deadlock timeout of the testbench

Each loaded register group is dumped with vs<n>r into a log area, so a wrong byte is visible even
if a later instruction overwrites the register.
"""
import os
import random
from pathlib import Path

BASE = 0x80010000
WORK, WORK_END = 0x0800, 0x1800   # sources and store targets
LOG, LOG_END = 0x1800, 0x3780     # register dumps (ends below the fault window)
FAULT = 0x3800                    # start of the fault window, used by programs with "fault_only_first" in their name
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


def field_regs(g, nf, lm):
    """Random register group v8..v31 for nf fields of EMUL = 2**lm."""
    n = 1 << lm
    return g.r.randrange(8, 32 - nf * n + 1, n)


def dump_all(g, vd, n):
    for v in range(vd, vd + n):
        g.dump(v, 1)


def maybe_mask(g, prob=0.35):
    vm = g.r.random() >= prob
    if not vm:
        g.rand_mask()
    return vm


def fault_only_first(seed, cases=120):                                # S22
    g = Prog(seed)
    r = g.r
    for k in range(cases):
        eew = (1, 2, 4, 8)[k % 4]
        nf = 1 if k % 3 == 0 else r.randint(2, 8)
        lm = r.choice([x for x in range(3) if nf << x <= 8])
        vlmax = (VLENB << lm) // eew
        vl = g.vtype(eew, lm, min(r.randint(1, vlmax) if nf == 1 else r.randint(1, 9), 320 // (nf * eew)))
        vm = maybe_mask(g)
        size = vl * nf * eew
        if r.random() < 0.5:                                          # the fault window starts inside the access
            addr = FAULT - r.randint(0, min(size, 255))
        else:
            addr = r.randint(WORK, WORK_END - size)
        vd = field_regs(g, nf, lm)
        if r.random() < 0.5:                                          # its responses compete for the write ports
            g.p(f"li a1, {BASE + r.randint(WORK, WORK_END - 0x808):#x}")
            g.p(f"li a2, {r.choice([x for x in (eew, 3 * eew, 24, 72) if x * vl <= 0x800])}")
            g.p(f"vlse{eew * 8}.v v{r.randrange(1 << lm, 8, 1 << lm)}, (a1), a2")
        g.p(f"li a1, {BASE + addr:#x}")
        g.label(0)
        g.p(f"vl{'e' if nf == 1 else f'seg{nf}e'}{eew * 8}ff.v v{vd}, (a1){'' if vm else ', v0.t'}")
        dump_all(g, vd, nf << lm)
    return g


def write_ports(seed, cases=130):                                     # S23
    g = Prog(seed)
    r = g.r
    for k in range(cases):
        eew = r.choice([1, 1, 2, 4, 8])
        kind = k % 4
        nf = r.randint(2, 8) if kind < 3 else 1
        lm = r.choice([x for x in range(3) if nf << x <= 8])
        vl = g.vtype(eew, lm, min((VLENB << lm) // eew, r.randint(1, 24)))
        g.p(f"li a1, {BASE + WORK + r.randrange(0x400):#x}")
        vd = field_regs(g, nf, lm)
        seg = f"seg{nf}" if nf > 1 else ""
        if kind == 0:                                                 # unit-stride segments
            g.p(f"vl{seg}e{eew * 8}.v v{vd}, (a1){'' if maybe_mask(g) else ', v0.t'}")
        elif kind == 1:                                               # strided segments, stride 0 and overlap included
            g.p(f"li a2, {r.choice([0, 1, nf * eew, nf * eew + 1, 8, 24])}")
            g.p(f"vls{seg}e{eew * 8}.v v{vd}, (a1), a2{'' if maybe_mask(g) else ', v0.t'}")
        else:                                                         # indexed: few distinct indices, any order
            g.p(f"li t3, {sum(r.randrange(16) << (8 * i) for i in range(8)):#x}")
            g.vtype(8, 0)
            g.p("vmv.v.x v4, t3")
            g.vtype(eew, lm, vl)
            vm = maybe_mask(g)
            g.p(f"v{r.choice(['lux', 'lox'])}{seg}ei8.v v{vd}, (a1), v4{'' if vm else ', v0.t'}")
        if r.random() < 0.5:                                          # a store to the words the load has just read
            g.ls(True, eew, 4, WORK + r.randrange(0x400))
        dump_all(g, vd, nf << lm)
        if r.random() < 0.5:                                          # two misaligned loads share every memory word
            a = WORK + r.randrange(0x400)
            vl = g.vtype(1, 1, r.randint(1, 128))
            g.ls(False, 1, 8, a)
            g.ls(False, 1, 12, a + r.choice([0, 0, 1, 3]))
            g.p(f"li a1, {BASE + a:#x}")
            g.p("vse8.v v16, (a1)")                                   # WAR
            dump_all(g, 8, 6)
    return g


def store_operands(seed, cases=90):                                   # S24
    g = Prog(seed)
    r = g.r
    # Tables with 24 index words each, one for EEW 1 and 2, one for 4 and one for 8. Offsets stay below 1 KiB.
    words = 24
    g.vtype(8, 0, 1)
    for t, step in enumerate((16, 32, 64)):
        for w in range(words):
            g.p(f"li t3, {sum(r.randrange(0x400) << s for s in range(0, 64, step)):#x}")
            g.p("vmv.v.x v4, t3")
            g.p(f"li a1, {BASE + WORK + 8 * (words * t + w):#x}")
            g.p("vse64.v v4, (a1)")
    lo, hi = WORK + 8 * words * 3, LOG_END
    log2 = {1: 0, 2: 1, 4: 2, 8: 3}
    for _ in range(cases):
        sew, idx = r.choice([1, 2, 4, 8]), r.choice([1, 2, 4, 8])
        d = log2[idx] - log2[sew]
        lm = r.choice([x for x in range(log2[sew] - 3, 4) if -3 <= x + d <= 3])
        n_idx = 1 << max(lm + d, 0)
        vs2 = r.randrange(n_idx, 16, n_idx)
        table = BASE + WORK + 8 * words * max(log2[idx] - 1, 0)
        g.vtype(8, 0)
        for v in range(vs2, vs2 + n_idx):
            g.p(f"li a1, {table + 8 * r.randrange(words - 7):#x}")
            g.p(f"vle64.v v{v}, (a1)")
        vlmax = (VLENB << lm) // sew if lm >= 0 else (VLENB >> -lm) // sew
        vl = g.vtype(sew, lm, r.choice([1, 2, vlmax, max(1, vlmax - 1), r.randint(1, vlmax), r.randint(1, vlmax)]))
        n = 1 << max(lm, 0)
        g.rand_mask()
        for _ in range(r.randint(2, 5)):
            nf = r.randint(2, 8 // n) if n <= 4 and r.random() < 0.5 else 1
            vs3 = r.randrange(16, 32 - nf * n + 1, n)
            vm = "" if r.random() < 0.5 else ", v0.t"
            seg = f"seg{nf}" if nf > 1 else ""
            kind = r.randrange(7)
            if r.random() < 0.2:
                g.p(f"vadd.vi v{r.randrange(16, 32, n)}, v{r.randrange(16, 32, n)}, {r.randint(1, 15)}")
            if r.random() < 0.2:
                g.vstart(r.randrange(vl))
            if kind < 2:                                              # unit stride
                g.p(f"li a1, {BASE + r.randint(lo, hi - vl * nf * sew):#x}")
                op = f"vs{seg}e{sew * 8}.v v{vs3}, (a1){vm}"
            elif kind < 4:                                            # strided, overlap and a negative stride included
                st = r.choice([0, nf * sew, nf * sew + 1, 3 * sew, 24, -nf * sew - 1])
                span = abs(st) * (vl - 1) + nf * sew
                g.p(f"li a1, {BASE + r.randint(lo, hi - span) + (span - nf * sew if st < 0 else 0):#x}")
                g.p(f"li a2, {st}")
                op = f"vss{seg}e{sew * 8}.v v{vs3}, (a1), a2{vm}"
            elif kind < 6:                                            # indexed
                g.p(f"li a1, {BASE + r.randint(lo, hi - 0x400 - 64):#x}")
                op = f"vs{r.choice(['ux', 'ox'])}{seg}ei{idx * 8}.v v{vs3}, (a1), v{vs2}{vm}"
            else:
                k = r.choice([1, 2, 4])
                g.p(f"li a1, {BASE + r.randint(lo, hi - k * VLENB):#x}")
                op = f"vs{k}r.v v{r.randrange(16, 32, k)}, (a1)"
            g.label(r.choice([1, 2, 6, 16]) if r.random() < 0.1 else 0)
            g.p(op)
    return g


def scalar_moves(seed, cases=120):                                    # S25
    g = Prog(seed)
    r = g.r
    regs = (8, 9, 16, 17)
    for _ in range(cases):
        sew = r.choice([1, 2, 4, 8])
        vl = g.vtype(sew, 0, r.choice([0, 1, VLENB // sew, VLENB // sew, r.randint(1, VLENB // sew)]))
        v = r.choice(regs)
        for _ in range(r.randint(3, 8)):
            if r.random() < 0.4:
                v = r.choice(regs)
            k = r.randrange(10)
            if k < 4:
                op = f"vmv.x.s a{r.randint(3, 6)}, v{v}"
            elif k < 7:
                g.p(f"li t3, {r.getrandbits(64):#x}")
                op = f"vmv.s.x v{v}, t3"
            elif k == 7:
                op = f"vadd.vi v{v}, v{r.choice(regs)}, {r.randint(1, 15)}"
            else:
                g.p(f"li a1, {BASE + r.randint(WORK, LOG_END - VLENB):#x}")
                op = f"v{'l' if k == 8 else 's'}e{sew * 8}.v v{v}, (a1)"
            g.label(r.choice([1, 2, 3, 6]) if vl and r.random() < 0.1 else 0)
            g.p(op)
    for v in regs:
        g.dump(v, 1)
    return g


def wait_chains(seed, cases=20):                                      # S26
    g = Prog(seed)
    r = g.r
    # Table of byte offsets for the gathers and scatters, close together so that elements share their memory words
    words = 24
    g.vtype(8, 0, 1)
    for w in range(words):
        g.p(f"li t3, {sum(r.randrange(r.choice([4, 16, 48])) << k for k in range(0, 64, 8)):#x}")
        g.p("vmv.v.x v4, t3")
        g.p(f"li a1, {BASE + WORK + 8 * w:#x}")
        g.p("vse64.v v4, (a1)")
    for _ in range(cases):
        g.vtype(8, 0)
        g.p(f"li a1, {BASE + WORK + 8 * r.randrange(words - 7):#x}")
        g.p("vle64.v v4, (a1)")
        sew = r.choice([1, 1, 2, 4, 8])
        vl = g.vtype(sew, 0, r.choice([VLENB // sew, VLENB // sew, r.randint(1, VLENB // sew)]))
        if r.random() < 0.3:
            g.rand_mask()
        pos = r.randint(WORK + 0x200, WORK_END - 0x400)
        n = r.randint(6, 12)
        # The testbench follows an ordered load by its addresses only, so it must be the only load of its chain
        ordered = r.randrange(n) if r.random() < 0.25 else None
        for k in range(n):
            load = (k % 2 == 0) if r.random() < 0.85 else r.random() < 0.5
            if ordered is not None:
                load = k == ordered
            nf = r.choice([1, 2, 3, 4])
            vreg = 8 + 4 * (k // 2 % 4) if load else 24 + r.randint(0, 8 - nf)
            vm = "" if r.random() < 0.75 else ", v0.t"
            seg = f"seg{nf}" if nf > 1 else ""
            g.p(f"li a1, {BASE + pos:#x}")
            kind = 6 if k == ordered else r.randrange(8)
            if kind < 3:
                ff = "ff" if load and r.random() < 0.4 else ""
                op = f"v{'l' if load else 's'}{seg}e{sew * 8}{ff}.v v{vreg}, (a1){vm}"
                span = nf * sew * vl
            elif kind < 6:
                st = r.choice([0, 1, sew, nf * sew, nf * sew + 1]) if load else r.choice([nf * sew, nf * sew + 1])
                g.p(f"li a2, {st}")
                op = f"v{'l' if load else 's'}s{seg}e{sew * 8}.v v{vreg}, (a1), a2{vm}"
                span = st * (vl - 1) + nf * sew
            else:
                order = "ox" if k == ordered or not load and r.random() < 0.5 else "ux"
                op = f"v{'l' if load else 's'}{order}{seg}ei8.v v{vreg}, (a1), v4{vm}"
                span = 128
            g.label(r.choice([1, 2, 6]) if r.random() < 0.05 else 0)
            g.p(op)
            pos = max(WORK + 8 * words, min(WORK_END - 0x240, pos + r.randint(-16, max(1, min(span, 64)))))
        for v in (8, 12, 16, 20):
            g.dump(v, 4)
    return g


PROGRAMS = [("S13_beat_matrix", matrix, 13), ("S14_beat_masked_holes", masked, 14),
            ("S15_beat_vstart_scaling", scaling, 15)] + \
           [(f"S{16 + k}_beat_random{k}", rand_mix, 1600 + k) for k in range(6)] + \
           [("S22_beat_fault_only_first", fault_only_first, 22), ("S23_beat_write_ports", write_ports, 23),
            ("S24_beat_store_operands", store_operands, 24), ("S25_beat_scalar_moves", scalar_moves, 25),
            ("S26_beat_wait_chains", wait_chains, 26)]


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
