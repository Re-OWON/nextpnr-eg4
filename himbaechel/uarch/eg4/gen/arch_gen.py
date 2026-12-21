#!/usr/bin/env python3
#
#  nextpnr -- Next Generation Place and Route
#
#  Copyright (C) 2026  spolack <spolack+git@mailbox.org>
#
#  Permission to use, copy, modify, and/or distribute this software for any
#  purpose with or without fee is hereby granted, provided that the above
#  copyright notice and this permission notice appear in all copies.
#
#  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
#  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
#  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
#  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
#  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
#  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
#  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
#
"""Generate the nextpnr-himbaechel chip database (.bba) of the Anlogic EG4X20 / EG4S20 ("eagle_20").

Source: a Project Eagle chip database directory (python -m prjeagle.importer; format in prjeagle docs/db-format.md),
read with the prjeagle modules routing / netlist / padtable / timing / delaymodel. Files used:

  arch.txt                 routing mux table, block ports, pad table (prjeagle.routing.Arch, prjeagle.padtable)
  tilegrid.json            tile names, types and positions
  bits/<tile type>.json    config-bit terms: routing arcs (plb), clock-tile and IO-tile pips
  macros/eagle_macro.v     ports of the hard-block primitives (site bel pins)
  timing/timinglib.json    speed model: pip timing classes (prjeagle.timing) and cell / pip delays
                           (prjeagle.delaymodel, unweighted; or --delays FILE)

Model:

  grid        41 x 72; every (x, y) has one routing tile (plb or pib, same wire set and pip set)
  wires       every wire name of the routing mux table, per tile; plus ffd0..7 (flip-flop D select) in plb
  pips        every ARCVAL(dst,src) of the bit database (plb.json == pib.json) that is also in the routing mux
              table (3,168 of 3,182), pip_type ARC;
              the 8 single-source muxes clk_s*<-clk*, ce_s*<-ce* (no config bits) as pip_type FIXED;
              global clock network, IO clocks and bank clocks as clock-tile pips
  nodes       <dir><len>BEG/MID/END taps joined with the span rule of prjeagle.netlist.rnode (edge mirroring)
  bels        plb: per slice s (0,1 = MSLICE, 2,3 = LSLICE) and half k: LUT4 (a,b,c,d -> I0..I3, f) and
              DFF (D on ffd<n>, CLK clk_s<s>, CE ce_s<s>, SR sr<s>, Q q<n>), n = 2s+k, z = 2n / 2n+1;
              pips f<n> -> ffd<n> (pip_type FFD_F = REG<k>_SD F) and mi<n> -> ffd<n> (FFD_MI, default)
              pib with IO: IOB bels (I = do_0, O = di, T = ts) per IOL site whose pins land in this tile
  constants   wire gnd in every tile has const_value GND; a GND_DRV bel at (0, 0) drives the GND net
              (there is no VCC wire: unconnected LUT/mi/ce inputs read 1, handled in the packer)

Writes the .bba and optionally a sidecar JSON (tile names, IOB -> vendor tile/site/pad, pip timing class index)
for the bitstream generator (prjeagle.bitgen).

Usage:
  arch_gen.py --db DB_DIR --bba OUT.bba [--meta OUT_meta.json] [--prjeagle PATH] [--macros FILE]
              [--delays FILE] [--lutperm] [--expect-sha1 SHA1] [--validate DECODED.json ...] [--no-write]
"""

import argparse
import collections
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(HERE, "..", "..", ".."))  # himbaechel_dbgen

# prjeagle modules, imported by load_prjeagle() (the package may come from --prjeagle)
routing = padtable = NL = ET = None
W, H = 41, 72
# LUT input permutation (--lutperm, separate chip database): in plb tiles the LUT inputs of the
# LUT4 bels and of the whole-slice bels sit on logical pseudo-wires lp_<a..d><n>, reached from each of the four
# physical inputs a<n>..d<n> by bit-less pips of type PERM; the bitstream generator permutes the LUT INITs to match the
# physical pins the router chose (the uarch allows only the identity pips for RIPPLE / DPRAM / RAMW slices).
LUTPERM = False  # --lutperm
LUT_IN = re.compile(r"^[abcd][0-7]$")
MACROS = None  # --macros (default DB_DIR/macros/eagle_macro.v)
IOL_BLOCK = {
    "iol_quad_t": "iol_tb",
    "iol_quad_b": "iol_tb",
    "iol_quad_l": "iol_lr",
    "iol_quad_r": "iol_lr",
    "iol_pair_t": "iol_pair_t",
    "iol_pair_b": "iol_pair_b",
    "iol_pair01_l": "iol_pair_lr_01",
    "iol_pair01_r": "iol_pair_lr_01",
    "iol_pair23_r": "iol_pair_lr_23",
    "iol_pair23_b": "iol_pair_tb_23",
}
FIXED_EXTRA = {
    "clk_s0": "clk0",
    "clk_s1": "clk0",
    "clk_s2": "clk1",
    "clk_s3": "clk1",
    "ce_s0": "ce0",
    "ce_s1": "ce1",
    "ce_s2": "ce2",
    "ce_s3": "ce3",
}


def wire_class(w):
    m = NL.SPAN_RE.match(w)
    if m:
        return "SPAN%s" % m.group(2)
    for p, c in (
        ("local", "LOCAL"),
        ("gclk", "GCLK"),
        ("clk", "CLK"),
        ("ce", "CTRL"),
        ("sr", "CTRL"),
        ("fx", "LUT_OUT"),
        ("f", "LUT_OUT"),
        ("q", "FF_OUT"),
        ("mi", "FF_IN"),
        ("ffd", "FF_IN"),
    ):
        if w.startswith(p):
            return c
    if w == "gnd":
        return "GND"
    return "LUT_IN"


def pip_class(dst):
    m = NL.SPAN_RE.match(dst)
    return "SPAN%s" % m.group(2) if m else "LOCAL"


class Model:
    """Architecture model independent of himbaechel (also used for validation)."""

    def __init__(self, db_dir):
        t0 = time.time()
        self.arch_path = os.path.join(db_dir, "arch.txt")
        self.arch = routing.Arch(self.arch_path)
        self.tg = json.load(open(os.path.join(db_dir, "tilegrid.json")))
        self.at = collections.defaultdict(dict)
        for n, t in self.tg.items():
            self.at[(t["x"], t["y"])][t["type"]] = n
        arcs = set()
        for e in json.load(open(os.path.join(db_dir, "bits", "plb.json"))):
            for v in e["data"].values():
                for m in re.finditer(r"ARCVAL\((\w+),(\w+)\)", v):
                    arcs.add((m.group(1).lower(), m.group(2).lower()))
        # only arcs that are also in the routing mux table (pip group 0): the bit db has 14 more (clk/ce/sr ->
        # span / e inputs, e.g. N1BEG1<-CLK1); one of them hits an "UNUSED" bit and routes using them failed the
        # decode/simulation check, so they are left out
        table = {(d, s_) for d, ss in self.arch.route.items() for s_ in ss}
        self.extra_bit_arcs = sorted(arcs - table)
        self.arcs = sorted(arcs & table)  # (dst, src) with config bits
        self.fixed = sorted(FIXED_EXTRA.items())  # (dst, src) without config bits
        names = set()
        for d, s in self.arcs + self.fixed:
            names.add(d)
            names.add(s)
        self.route_wires = sorted(names)
        self.routing_type = {}
        for (x, y), d in self.at.items():
            rt = [t for t in d if t in ("plb", "pib")]
            assert len(rt) == 1, (x, y, d)
            self.routing_type[(x, y)] = rt[0]
        assert len(self.routing_type) == W * H
        self._iobs()
        self._clocks(db_dir)
        self._io_clocks()
        self._bank_clocks(db_dir)
        self.db_dir = db_dir
        self._sites()
        print(
            "model: %d wires/tile, %d arcs + %d fixed, %d IOB sites, %.1f s"
            % (
                len(self.route_wires),
                len(self.arcs),
                len(self.fixed),
                sum(len(v) for v in self.iobs.values()),
                time.time() - t0,
            )
        )

    def _iobs(self):
        """IOB sites per routing tile: [(belname, td_tile, site, {pin: wire}, pad info)]."""
        self.iobs = collections.defaultdict(list)
        for n, t in sorted(self.tg.items()):
            blk = IOL_BLOCK.get(t["type"])
            if not blk:
                continue
            bid = self.arch.block_id[blk]
            for site, ports in sorted(self.arch.ports[bid].items()):
                locs = {p: ports[p][0] for p in ("do_0", "di", "ts")}
                dxy = {(dx, dy) for _, dx, dy in locs.values()}
                assert len(dxy) == 1, (n, site, locs)
                dx, dy = dxy.pop()
                px, py = t["x"] + dx, t["y"] + dy
                self.iobs[(px, py)].append(
                    {
                        "td_tile": n,
                        "td_type": t["type"],
                        "site": site,
                        "pins": {"I": locs["do_0"][0], "O": locs["di"][0], "T": locs["ts"][0]},
                    }
                )
        for k, v in self.iobs.items():
            used = [w for io in v for w in io["pins"].values()]
            assert len(used) == len(set(used)), (k, v)

    # ------------------------------------------------------------------ global clock network
    GLOB = re.compile(
        r"^(hpmx\d[lr]|vpmx\d[tb]|vtk\d+|pll\d_clkc\d|gckio[lrtb]_\d|gclkio[lrtb]_\d|gpll\d_clkin\d|"
        r"dpclkio_\d|osc_clk|fclk[lrtb]_\d|fclkct_\d|"
        r"ioclk\d_clko\d|clkdiv\d_div[1x])$"
    )  # chip-wide wires (prjeagle.netlist); bank clocks
    CLOCK_TYPES = ("gclk_premux_", "gclk_csb", "gclk_ctmux_", "gclk_fclk")  # + fast clocks (group 8)

    def _bits_terms(self, db_dir, ty):
        arcs, wires = set(), set()
        p = os.path.join(db_dir, "bits", ty + ".json")
        if os.path.exists(p):
            for e in json.load(open(p)):
                for v in e["data"].values():
                    for m in re.finditer(r"ARCVAL\((\w+),(\w+)\)", v):
                        arcs.add((m.group(1).lower(), m.group(2).lower()))
                    for m in re.finditer(r"WIRE\((\w+)\)", v):
                        wires.add(m.group(1).lower())
        return arcs, wires

    def _clocks(self, db_dir):
        """Global clock network: premux (pad / fabric / PLL clocks -> hpmx/vpmx), csb (-> vtk), centre muxes
        (vtk -> hpspx -> horizontal spines hspx<n>l/r), spine tiles (column branches vpbx<n>t/b, enabled by
        WIRE terms) and the gclk<n> wires of the routing tiles. Rules as in prjeagle.netlist.Netlist (gclk_node,
        add_clock_tiles, clock_tile_ports, add_pad_clocks), which decode the stock design consistently."""
        self.clk_wires = collections.defaultdict(list)  # (x, y) -> [wire]
        self.clk_pips = collections.defaultdict(list)  # (x, y) -> [(src, dst, kind)]
        self.unions = []  # (key, key); key = (x, y, wire) or ("G", name)
        self.clock_tiles = {}  # td tile -> td type
        self.with_gclk = True
        groups = self.arch.groups

        def cover(arcs):
            need, chosen = set(arcs), []
            while need:
                best = max(
                    range(1, len(groups)), key=lambda g: sum(1 for d, s_ in need if s_ in groups[g]["mux"].get(d, ()))
                )
                got = {(d, s_) for d, s_ in need if s_ in groups[best]["mux"].get(d, ())}
                if not got:
                    raise AssertionError("arcs not in any pip group: %s" % sorted(need)[:5])
                chosen.append(best)
                need -= got
            return chosen

        type_groups = {}
        for n, t in sorted(self.tg.items()):
            ty = t["type"]
            if not ty.startswith(self.CLOCK_TYPES):
                continue
            if ty not in type_groups:
                arcs, wires = self._bits_terms(db_dir, ty)
                type_groups[ty] = (cover(arcs), arcs)
            gs, arcs = type_groups[ty]
            x, y = t["x"], t["y"]
            self.clock_tiles[n] = ty
            names = set()
            for g in gs:
                for d, srcs in groups[g]["mux"].items():
                    for s_ in srcs:
                        if s_ in ("gnd", "vdd", "vcc"):
                            continue
                        kind = "ARC" if (d, s_) in arcs else ("FIXED" if len(srcs) == 1 else "ZERO")
                        # a mux choice without bits (all-zero encoding) is only used where the decoder confirms
                        # it (centre mux HPSPXn <- VTK0, prjeagle.netlist); e.g. premux GCKIOL_3 <- GCLKIOL_3 is left
                        # out: unverified, and the decoded netlist lost such a route (t_fx)
                        # premux gckio<s>_<k> <- gclkio<s>_<k> (k < 4): decoder rule + oracle t_gckpad
                        zero_ok = (d.startswith("hpspx") and s_ == "vtk0") or (
                            re.match(r"gckio[lrtb]_[0-3]$", d) and s_ == "gcl" + d[2:]
                        )
                        if kind == "ZERO" and not zero_ok:
                            continue
                        self.clk_pips[(x, y)].append(("%s.%s" % (n, s_), "%s.%s" % (n, d), kind))
                        names.update((d, s_))
            for w in sorted(names):
                self.clk_wires[(x, y)].append("%s.%s" % (n, w))
                if self.GLOB.match(w):
                    self.unions.append(((x, y, "%s.%s" % (n, w)), ("G", w)))
            # fabric clock inputs (block ports pibclk_<i> -> routing wire)
            if ty.startswith("gclk_premux"):
                bid = self.arch.block_id["gclk_premux_lr" if ty[-1] in "lr" else "gclk_premux_tb"]
                ports = [("pibclk%d" % i, self.arch.ports[bid][0]["pibclk_%d" % i][0]) for i in range(4)]
            elif ty.startswith("gclk_ctmux"):
                bid = self.arch.block_id["gclk_ctmux"]
                ports = [
                    ("pibclk%s%d" % (hb, i), self.arch.ports[bid][0]["pibclk_%d" % i][0])
                    for i in range(2)
                    for hb in "bt"
                ]
            else:
                ports = []
            for local, (wire, dx, dy) in ports:
                if local in names:
                    self.unions.append(((x, y, "%s.%s" % (n, local)), NL.rnode(x + dx, y + dy, wire)))
        # spines: column branch per (x, half, sub, n) = gclk<n> of the routing tiles in that branch
        ctmux = {
            "ll": "gclk_ctmux_x16y18",
            "lu": "gclk_ctmux_x16y19",
            "ul": "gclk_ctmux_x16y54",
            "uu": "gclk_ctmux_x16y55",
        }
        io_cols = {t["x"] for t in self.tg.values() if t["type"].startswith("gclk_iospine_")}
        assert 16 not in io_cols
        for sy, rows in ((18, (range(0, 18), range(18, 36))), (54, (range(36, 54), range(54, 72)))):
            for x in range(W):
                sp = "spine_x%dy%d" % (x, sy)
                assert self.tg[sp]["type"] == "gclk_spine_x%dy%d" % (x, sy)
                self.clock_tiles[sp] = self.tg[sp]["type"]
                for n in range(16):
                    half = ("u" if sy == 54 else "l") + ("l" if n < 8 else "u")
                    ct = ctmux[half]
                    cx, cy = self.tg[ct]["x"], self.tg[ct]["y"]
                    src = "%s.hsp%d" % (sp, n)
                    self.clk_wires[(x, sy)].append(src)
                    for sub, yr in zip("bt", rows):
                        seg = "%s.vpbx%d%s" % (sp, n, sub)
                        self.clk_wires[(x, sy)].append(seg)
                        col = seg
                        if x in io_cols:
                            # HOLD-IOL: vpbx also feeds the iospine iovpbx (left / right IOL iogclk) without
                            # TD's vpbx_gclk hop (SDF iogclk rule): hsp -> vpbx = hspx_vpbx only, and a
                            # bit-less vpbx -> vpbxg pip carries vpbx_gclk to the column's gclk wires
                            col = "%s.vpbxg%d%s" % (sp, n, sub)
                            self.clk_wires[(x, sy)].append(col)
                            self.clk_pips[(x, sy)].append((src, seg, "SPINE_IO"))
                            self.clk_pips[(x, sy)].append((seg, col, "SPINE_G"))
                        else:
                            self.clk_pips[(x, sy)].append(
                                (src if x != 16 else "%s.hsp%d%s" % (sp, n, sub), seg, "SPINE")
                            )
                        for yy in yr:
                            self.unions.append(((x, sy, col), (x, yy, "gclk%d" % n)))
                        if x == 16:
                            self.clk_wires[(x, sy)].append("%s.hsp%d%s" % (sp, n, sub))
                            self.unions.append(
                                ((x, sy, "%s.hsp%d%s" % (sp, n, sub)), (cx, cy, "%s.vpbx%d%s" % (ct, n, sub)))
                            )
                    if x != 16:
                        self.unions.append(((x, sy, src), (cx, cy, "%s.hspx%d%s" % (ct, n, "l" if x < 16 else "r"))))
        # clock-capable pads: the pad input (IOB O wire) is the chip-wide wire named by its config function
        self.pad_clock = {}
        pads = padtable.load_pads(self.arch_path, "bga256x")
        site_of = {(io["td_tile"], io["site"]): (xy, io) for xy, v in self.iobs.items() for io in v}
        for p in pads:
            m = re.match(r"p([lrtb])(\d+)([a-d])$", p["pad"])
            if not m:
                continue
            nn = int(m.group(2))
            xy = {"l": (0, nn), "r": (40, nn), "t": (nn, 71), "b": (nn, 0)}[m.group(1)]
            iol = [t for ty, t in self.at[xy].items() if ty.startswith("iol_")]
            hit = site_of.get((iol[0], "abcd".index(m.group(3)))) if iol else None
            if not hit:
                continue
            for f in re.split(r"[/,]", p["cfg"]):
                if re.match(r"^(gclkio[lrtb]_\d|gpll\d_clkin\d|dpclkio_\d)$", f):
                    (px, py), io = hit
                    # a config-free pip from the pad input into the chip-wide clock wire (not a node join: a
                    # join would make every net from such a pad start in a chip-wide node, slowing the router)
                    gw = "%s.%s" % (io["td_tile"], f)
                    self.clk_wires[(px, py)].append(gw)
                    self.clk_pips[(px, py)].append((io["pins"]["O"], gw, "FIXED"))
                    self.unions.append(((px, py, gw), ("G", f)))
                    self.pad_clock[p["ball"]] = f
        print(
            "clock network: %d clock tiles, %d wires, %d pips, %d clock-capable pads"
            % (
                len(self.clock_tiles),
                sum(len(v) for v in self.clk_wires.values()),
                sum(len(v) for v in self.clk_pips.values()),
                len(self.pad_clock),
            )
        )

    # ------------------------------------------------------------------ IO clocks from the global network
    # IOL clock muxes read iogclk<m> (m < 4). TD's builds (oracles t_io, t_iogclk, t_iogclk2, mb_*, t_dinit) show:
    #  bottom / top: iogclk<m> of the IOL at column c comes from the gclk_to_io tile at column X (pip group 31
    #    iogclk<m> <- gclk<m> of routing tile (X, y), i.e. column X's branch), enabled by WIRE(IOGCLK<m>) in that
    #    tile; columns served (C, 4 TD builds): 4 <- 5, 12 <- 13, 20/22 <- 21, 28/30 <- 29, 33/36 <- 34 (top 36 by
    #    symmetry). The IOLs at 1, 6, 8, 9, 14, 17, 25, 32 never used iogclk in any TD build: not offered.
    #  left / right: iogclk<m> = iovpbx<m><b|t> of the iospine tile (x, 18 | 54) by the IOL's quarter (group 33),
    #    iovpbx <- vpbx of spine column 0 / 40 (group 32), enabled by WIRE(IOVPBX<m><B|T>) there.
    GCLK_TO_IO_COVER = {4: 5, 12: 13, 20: 21, 22: 21, 28: 29, 30: 29, 33: 34, 36: 34}

    def _io_clocks(self):
        self.iogclk_wire = {}  # (td gclk_to_io / iospine tile, m, sub) -> key
        for n, t in sorted(self.tg.items()):
            ty, x, y = t["type"], t["x"], t["y"]
            if ty.startswith("gclk_to_io_"):
                self.clock_tiles[n] = ty
                for m in range(4):
                    w = "%s.iogclk%d" % (n, m)
                    self.clk_wires[(x, y)].append(w)
                    self.clk_pips[(x, y)].append(("gclk%d" % m, w, "ARC"))
                    self.iogclk_wire[(n, m, "")] = (x, y, w)
            elif ty.startswith("gclk_iospine_"):
                self.clock_tiles[n] = ty
                sp = "spine_x%dy%d" % (x, y)
                for m in range(4):
                    for sub in "bt":
                        src, dst = "%s.vpbx%d%s" % (n, m, sub), "%s.iovpbx%d%s" % (n, m, sub)
                        self.clk_wires[(x, y)] += [src, dst]
                        self.unions.append(((x, y, src), (x, y, "%s.vpbx%d%s" % (sp, m, sub))))
                        self.clk_pips[(x, y)].append((src, dst, "ARC"))
                        self.iogclk_wire[(n, m, sub)] = (x, y, dst)
        print("io clocks: %d gclk_to_io / iospine feeds" % len(self.iogclk_wire))

    def iogclk_feed(self, iol_tile, m):
        """Node key of the global feed of iogclk<m> in an IOL tile, or None where TD never uses it."""
        t = self.tg[iol_tile]
        x, y = t["x"], t["y"]
        if y in (0, 71):
            gx = self.GCLK_TO_IO_COVER.get(x)
            return self.iogclk_wire.get(("gclk_to_io_x%dy%d" % (gx, y), m, "")) if gx is not None else None
        sy = 18 if y < 36 else 54
        return self.iogclk_wire.get(("iospine_x%dy%d" % (x, sy), m, "b" if y < sy else "t"))

    # ------------------------------------------------------------------ bank IO clocks, dividers, CSB
    def _bank_clocks(self, db_dir):
        """IOCLK (2 per bank, ioclk_bk<b> tile, pip group 16 + b), CLKDIV (1 per bank, clkdiv_bk<b> tile) and the
        two CSB sites (gclk_csb) as bels; their muxes as pips (rules as prjeagle.netlist.add_clk_cells):
          ioclk clki<k> <- the 8 sources with bits (pclkio0/1 = clock pads of the bank, pll*clk*, fclk0/1 = fast
            clocks from the fclk tile); bridge<k> (neighbour bank) and pibclkswi<k> (fabric) have no bits: left out
          IOCLK<k>.clko = ioclk<b>_clko<k> (-> IOL ioclkbkclko<k> of the bank's pads, CLKDIV input)
          CLKDIV.clki = clkdivmux<b>out <- in0 = ioclk<b>_clko0 (bit-less default) | in1 = clko1 (MC1_DIV_SRC)
          CLKDIV.clkdiv1 / clkdivx = clkdiv<b>_div1 / _divx (-> premux ioclk<k>div<m>, fixed)"""
        self.bank_bels = collections.defaultdict(list)  # (x, y) -> [bel dicts], merged into site_bels
        self.bank_sites = {}
        self.bank_wires = collections.defaultdict(list)  # site-pin wires, merged into site_wires by _sites
        self.iol_bank = {}
        at = {(t["x"], t["y"]): n for n, t in self.tg.items() if t["type"].startswith("iol_")}
        for p in padtable.load_pads(self.arch_path, "bga256x"):
            m = re.match(r"p([lrtb])(\d+)([a-d])$", p["pad"])
            if m and p["bank"].isdigit():
                k = int(m.group(2))
                xy = {"l": (0, k), "r": (40, k), "t": (k, 71), "b": (k, 0)}[m.group(1)]
                if xy in at:
                    self.iol_bank[at[xy]] = int(p["bank"])
        groups = self.arch.groups
        ioports = self.arch.ports[self.arch.block_id["ioclk"]]

        def site_pin(x, y, bel, port, ports):
            wire, dx, dy = ports[port][0]
            lw = "%s.%s" % (bel, port)
            self.bank_wires[(x, y)].append(lw)
            self.unions.append(((x, y, lw), NL.rnode(x + dx, y + dy, wire)))
            return lw

        for n, t in sorted(self.tg.items()):
            ty, x, y = t["type"], t["x"], t["y"]
            if ty.startswith("ioclk_bk"):
                b = int(ty[8:])
                self.clock_tiles[n] = ty
                arcs, _ = self._bits_terms(db_dir, ty)
                g = groups[16 + b]["mux"]
                assert g["bridge0"] == ["ioclk%d_clko0" % (b + 1 if b % 2 else b - 1)], (n, g["bridge0"])
                names = set()
                for d, srcs in g.items():
                    for s_ in srcs:
                        if d.startswith("clki") and (d, s_) in arcs:
                            kind = "ARC"
                        elif len(srcs) == 1 and self.GLOB.match(s_) and not d.startswith("bridge"):
                            kind = "FIXED"
                        else:
                            continue
                        self.clk_pips[(x, y)].append(("%s.%s" % (n, s_), "%s.%s" % (n, d), kind))
                        names.update((d, s_))
                for k in (0, 1):
                    names.add("clko%d" % k)
                    self.unions.append(((x, y, "%s.clko%d" % (n, k)), ("G", "ioclk%d_clko%d" % (b, k))))
                for w in sorted(names):
                    self.clk_wires[(x, y)].append("%s.%s" % (n, w))
                    if self.GLOB.match(w):
                        self.unions.append(((x, y, "%s.%s" % (n, w)), ("G", w)))
                for k in (0, 1):
                    bel = "IOCLK%d" % k
                    pins = [
                        ("clki", "%s.clki%d" % (n, k), "in"),
                        ("clko", "%s.clko%d" % (n, k), "out"),
                        ("stop", site_pin(x, y, bel, "stop", ioports[k]), "in"),
                    ]
                    self.bank_bels[(x, y)].append({"name": bel, "type": "EG_PHY_IOCLK", "z": 40 + k, "pins": pins})
                    self.bank_sites["X%dY%d/%s" % (x, y, bel)] = {
                        "td_tile": n,
                        "token": "IOCLK",
                        "site": k,
                        "prim": "EG_PHY_IOCLK",
                        "bank": b,
                    }
            elif ty.startswith("clkdiv_bk"):
                b = int(ty[9:])
                self.clock_tiles[n] = ty
                io = [m for m, v in self.tg.items() if v["type"] == "ioclk_bk%d" % b][0]
                out, i0, i1 = ("%s.clkdivmux%d%s" % (n, b, s_) for s_ in ("out", "in0", "in1"))
                self.clk_wires[(x, y)] += [out, i0, i1, "%s.div1" % n, "%s.divx" % n]
                self.unions.append(((x, y, i0), (x, y, "%s.clko0" % io)))
                self.unions.append(((x, y, i1), (x, y, "%s.clko1" % io)))
                self.clk_pips[(x, y)].append((i0, out, "ZERO"))
                self.clk_pips[(x, y)].append((i1, out, "ARC"))
                for k in ("1", "x"):
                    self.unions.append(((x, y, "%s.div%s" % (n, k)), ("G", "clkdiv%d_div%s" % (b, k))))
                bel = "CLKDIV"
                pins = [
                    ("clki", out, "in"),
                    ("clkdiv1", "%s.div1" % n, "out"),
                    ("clkdivx", "%s.divx" % n, "out"),
                    ("rst", site_pin(x, y, bel, "rst", ioports[0]), "in"),
                    ("rls", site_pin(x, y, bel, "rls", ioports[0]), "in"),
                ]
                self.bank_bels[(x, y)].append({"name": bel, "type": "EG_PHY_CLKDIV", "z": 42, "pins": pins})
                self.bank_sites["X%dY%d/%s" % (x, y, bel)] = {
                    "td_tile": n,
                    "token": "CLKDIV",
                    "prim": "EG_PHY_CLKDIV",
                    "bank": b,
                }
            elif ty == "gclk_csb":
                ports = self.arch.ports[self.arch.block_id["gclk_csb"]]
                for k in (0, 1):
                    bel = "CSB%d" % k
                    pins = [
                        ("clki[0]", "%s.csb%din0" % (n, k), "in"),
                        ("clki[1]", "%s.csb%din1" % (n, k), "in"),
                        ("clko", "%s.csb%dout" % (n, k), "out"),
                    ]
                    for p in ("ce", "sel", "ignr"):
                        for i in (0, 1):
                            pins.append(("%s[%d]" % (p, i), site_pin(x, y, bel, "%s_%d" % (p, i), ports[k]), "in"))
                    self.bank_bels[(x, y)].append({"name": bel, "type": "EG_PHY_CSB", "z": 44 + k, "pins": pins})
                    self.bank_sites["X%dY%d/%s" % (x, y, bel)] = {
                        "td_tile": n,
                        "token": "CSB_%d" % k,
                        "prim": "EG_PHY_CSB",
                    }
        print("bank clocks: %d bels (IOCLK / CLKDIV / CSB)" % len(self.bank_sites))

    # ------------------------------------------------------------------ site bels (EG_PHY_* primitives)
    BLOCKS = (  # TD tile type, block name, primitive, bel name prefix, site token, output-port rule
        ("emb_slice", "emb", "EG_PHY_BRAM", "EMB", "EMB", ("do",)),
        ("emb_slice", "fifo", "EG_PHY_FIFO", "FIFO", "EMB", ("do", "full", "empty", "afull", "aempty")),
        ("emb_32k", "emb_32k", "EG_PHY_BRAM32K", "EMB32K", "EMB32K", ("do",)),
        ("dsp", "dsp", "EG_PHY_MULT18", "MULT18_", "MULT18_", ("p_", "acout", "bcout")),
        (
            "pll_matrix",
            None,
            "EG_PHY_PLL",
            "PLL",
            "PLL",
            ("clkc_", "extlock", "do_", "int_lock", "psdone", "dyn_status", "mfgout", "refmuxclk"),
        ),
        ("config", "config", "EG_LOGIC_MBOOT", "MBOOT", "CFG", ()),
        ("osc", "osc", "EG_PHY_OSC", "OSC", "OSC", ()),  # osc_dis (a6); osc_clk added below
    )

    def pin_name(self, prim, port):
        """Block port of the chip db (e.g. a_0, refclk_11) -> cell pin name as nextpnr sees it (a[0], refclk)."""
        ports = self.macros.get(prim, {}).get("ports", {})
        if prim == "EG_PHY_PLL" and port in ("refclk_11", "fbclk_8"):
            return port.split("_")[0]
        if prim == "EG_LOGIC_MBOOT" and port.startswith("mboot_"):
            port = port[len("mboot_") :]
        m = re.match(r"^(\w+?)_(\d+)$", port)
        if m and ports.get(m.group(1), ("", 1))[1] > 1:
            return "%s[%s]" % (m.group(1), m.group(2))
        return port

    def _sites(self):
        self.macros = parse_macros(MACROS)
        self.site_bels = collections.defaultdict(list)  # (x, y) -> [{name, type, z, pins: [(pin, wire, dir)]}]
        self.route_drop = {}  # (x, y) -> {(dst, src)} routing arcs not offered there
        self.site_wires = collections.defaultdict(list)  # (x, y) -> [local wire]
        self.sites = {}  # "X<x>Y<y>/<bel>" -> {td_tile, token, prim, ...}
        rw = set(self.route_wires)
        # slices: whole-slice bels on the routing wires; carry and distributed-RAM links are tile-local nodes
        for (x, y), rt in self.routing_type.items():
            if rt != "plb":
                continue
            tdn = self.at[(x, y)]["plb"]
            loc = (
                ["fci%d" % i for i in range(4)]
                + ["fco%d" % i for i in range(4)]
                + ["dpram_di%d" % i for i in range(12)]
                + ["dpram_waddr%d" % i for i in range(16)]
                + ["dpram_%s%d" % (k, i) for k in ("we", "wclk", "mode") for i in range(4)]
            )
            self.site_wires[(x, y)] += loc
            for s in range(4):
                kind = "mslice" if s < 2 else "lslice"
                prim = "EG_PHY_MSLICE" if s < 2 else "EG_PHY_LSLICE"
                pins = []
                for port, locs in sorted(self.arch.ports[self.arch.block_id[kind]][s].items()):
                    wire, dx, dy = locs[0]
                    assert (dx, dy) == (0, 0)
                    out = port.startswith(("f_", "fx_", "q_", "fco")) or (kind == "lslice" and port.startswith("dpram"))
                    pins.append((self.pin_name(prim, port), wire, "out" if out else "in"))
                self.site_bels[(x, y)].append({"name": "SLICE%d" % s, "type": prim, "z": 16 + s, "pins": pins})
                self.sites["X%dY%d/SLICE%d" % (x, y, s)] = {"td_tile": tdn, "token": "SLICE%d" % s, "prim": prim}
            if self.routing_type.get((x, y - 1)) == "plb":  # carry from the slice below
                self.unions.append(((x, y, "fci0"), (x, y - 1, "fco1")))
                self.unions.append(((x, y, "fci2"), (x, y - 1, "fco3")))
            self.unions.append(((x, y, "fci1"), (x, y, "fco0")))
            self.unions.append(((x, y, "fci3"), (x, y, "fco2")))
            for i in range(4):
                self.unions.append(((x, y, "dpram_di%d" % i), (x, y, "dpram_di%d" % (i + 4))))
                self.unions.append(((x, y, "dpram_waddr%d" % i), (x, y, "dpram_waddr%d" % (i + 8))))
                self.unions.append(((x, y, "dpram_waddr%d" % (i + 4)), (x, y, "dpram_waddr%d" % (i + 8))))
            for k in ("wclk", "we", "mode"):
                for s in (0, 1):
                    self.unions.append(((x, y, "dpram_%s%d" % (k, s)), (x, y, "dpram_%s2" % k)))
        # pads: full EG_PHY_PAD bel next to the simple IOB bel (pins whose wire is a routing-tile wire)
        for (x, y), ios in self.iobs.items():
            for k, io in enumerate(ios):
                t = self.tg[io["td_tile"]]
                blk = self.arch.block_id[IOL_BLOCK[io["td_type"]]]
                pins, skipped = [], []
                for port, locs in sorted(self.arch.ports[blk][io["site"]].items()):
                    wire, dx, dy = locs[0]
                    if (t["x"] + dx, t["y"] + dy) != (x, y) or wire not in rw:
                        skipped.append(port)
                        continue
                    out = port == "di" or port.startswith("diq")
                    pins.append((self.pin_name("EG_PHY_PAD", port), wire, "out" if out else "in"))
                # IO register clock muxes [io][sp]clkswi<site> (configured in the iol tile): from the site's local
                # clock pin (routing clk0/1 of this pib) or iogclk<m> (= gclk<m> of the iol tile's column branch)
                n = io["td_tile"]
                arcs, _ = self._bits_terms(self.db_dir, io["td_type"])
                if n not in self.clock_tiles:
                    self.clock_tiles[n] = io["td_type"]
                made = set(self.clk_wires.get((x, y), []))
                for kind in ("is", "os", "ip", "op"):
                    dst = "%sclkswi%d" % (kind, io["site"])
                    srcs = sorted(s_ for d, s_ in arcs if d == dst)  # arcs is a set: sorted for a reproducible .bba
                    if not srcs:
                        continue
                    dw = "%s.%s" % (n, dst)
                    if dw not in made:
                        self.clk_wires[(x, y)].append(dw)
                        made.add(dw)
                    pins.append(("%sclk" % kind, dw, "in"))
                    if kind in ("ip", "op"):
                        # ipclkswi / opclkswi <- the site's local clk is the bit-less default (the stock
                        # design's right-side IDDR inputs: no clkswi arc, tile clk <- GCLK10; silicon 2026-11-09:
                        # moving them to iogclk broke the LCD). Offered as a ZERO pip from the PAD's clk pin.
                        lc = [w for pn, w, d in pins if pn == "clk"]
                        if lc:
                            self.clk_pips[(x, y)].append((lc[0], dw, "ZERO"))
                    for s_ in srcs:
                        if s_.startswith("clk") and s_ in rw:
                            self.clk_pips[(x, y)].append((s_, dw, "ARC"))
                        elif s_.startswith("ioclkbkclko") and self.iol_bank.get(n):  # bank IO clock
                            aw = "%s.%s" % (n, s_)
                            if aw not in made:
                                self.clk_wires[(x, y)].append(aw)
                                made.add(aw)
                                self.unions.append(((x, y, aw), ("G", "ioclk%d_clko%s" % (self.iol_bank[n], s_[-1]))))
                            self.clk_pips[(x, y)].append((aw, dw, "ARC"))
                        elif s_.startswith("iogclk"):
                            feed = self.iogclk_feed(n, int(s_[6:]))  # gclk_to_io / iospine wire, or None
                            if feed is None:
                                continue
                            aw = "%s.%s" % (n, s_)
                            if aw not in made:
                                self.clk_wires[(x, y)].append(aw)
                                made.add(aw)
                                self.unions.append(((x, y, aw), feed))
                            self.clk_pips[(x, y)].append((aw, dw, "ARC"))
                self.site_bels[(x, y)].append({"name": "PAD%d" % k, "type": "EG_PHY_PAD", "z": 8 + k, "pins": pins})
                self.sites["X%dY%d/PAD%d" % (x, y, k)] = {
                    "td_tile": io["td_tile"],
                    "token": "IOL%d" % io["site"],
                    "prim": "EG_PHY_PAD",
                    "iob": "X%dY%d/IOB%d" % (x, y, k),
                    "skipped_pins": skipped,
                }
        # other blocks: bel in the block's grid tile, each pin a local wire joined to its routing wire
        for tty, blkname, prim, pre, tok, outs in self.BLOCKS:
            for n, t in sorted(self.tg.items()):
                if t["type"] != tty:
                    continue
                x, y = t["x"], t["y"]
                if blkname is None:  # PLL: left or right block by column
                    bname = "pll_l" if x == 0 else "pll_r"
                    pll = [ty for ty in self.at[(x, y)] if re.match(r"pll\d$", ty)][0]
                else:
                    bname, pll = blkname, None
                bid = self.arch.block_id[bname]
                for site, ports in sorted(self.arch.ports[bid].items()):
                    if prim == "EG_LOGIC_MBOOT":
                        ports = {p: v for p, v in ports.items() if p.startswith("mboot_")}
                    bel = pre + (str(site) if tok not in ("PLL", "CFG", "OSC") else "")
                    stoken = tok + (str(site) if tok not in ("PLL", "CFG", "OSC") else "")
                    pins = []
                    for port, locs in sorted(ports.items()):
                        wire, dx, dy = locs[0]
                        lw = "%s.%s" % (bel, port)
                        self.site_wires[(x, y)].append(lw)
                        self.unions.append(((x, y, lw), NL.rnode(x + dx, y + dy, wire)))
                        out = port.startswith(outs) if outs else False
                        if pll and port == "refclk_10":
                            # second fabric input (wire a0 of this tile) -> <bel>.refclk; TD takes it for
                            # a pad reference with an explicit EG_PHY_GCLK (g1_gin/gboth, t_casc2) and for a gpll pad
                            # with fabric loads into a foreign PLL / pll2 (g4 26/26); the router allows it for those
                            # classes only (uarch pll_ref_refused)
                            self.clk_pips[(x, y)].append((lw, "%s.refclk" % bel, "PLLREF"))
                        if pll and port == "refclk_11":
                            # the refclk pin has its own wire; sources = the fabric input refclk_11
                            # (= clk0 of this tile) and, where TD showed it, the dedicated pad route (PIO2PLL);
                            # eg4_bitgen writes the terms of the pip the router took
                            rw = "%s.refclk" % bel
                            self.site_wires[(x, y)].append(rw)
                            self.clk_pips[(x, y)].append((lw, rw, "PLLREF"))
                            # G4: one pip per PIO2PLL_n from its global source (premux output gckio<s>_k: a pad
                            # gclkio<s>_k+4 routes over the premux pip, the router claims it; gpll<k>_clkin0/1)
                            for k, (src, _) in sorted(NL.PIO2PLL.get(pll, {}).items()):
                                gw = "%s.G.pio2pll%d" % (bel, k)
                                self.clk_wires[(x, y)].append(gw)
                                self.unions.append(((x, y, gw), ("G", src)))
                                self.clk_pips[(x, y)].append((gw, rw, "PLLREF"))
                            if pll == NL.OSC_PLL:  # G5: internal oscillator (bel OSC below), TD g5_ref_osc
                                gw = "%s.G.osc" % bel
                                self.clk_wires[(x, y)].append(gw)
                                self.unions.append(((x, y, gw), ("G", "osc_clk")))
                                self.clk_pips[(x, y)].append((gw, rw, "PLLREF"))
                            # (no y71 gclk -> clk0 / clk1 drop: TD t_casc_x*y71 routes PLL-output globals into
                            # refclk_11 / fbclk_8 of top PLLs over pib CLK0/CLK1 <- GCLKn; a pad clock into a top
                            # PLL refclk_11 is not TD-seen -> refused in the router (uarch pll_ref_refused)
                            # and checked post-route)
                            lw = rw
                        pins.append((self.pin_name(prim, port), lw, "out" if out else "in"))
                        if pll and port.startswith("clkc_"):
                            gw = "%s.G.clkc%s" % (bel, port[5:])
                            self.clk_wires[(x, y)].append(gw)
                            self.clk_pips[(x, y)].append((lw, gw, "FIXED"))
                            self.unions.append(((x, y, gw), ("G", "%s_clkc%s" % (pll, port[5:]))))
                    if prim == "EG_PHY_OSC":
                        # G5: the oscillator output is no block port of the chip db: the chip-wide wire osc_clk, which
                        # reaches only the REFCLK mux of NL.OSC_PLL (PLLREF pip above)
                        lw, gw = "%s.osc_clk" % bel, "%s.G.osc" % bel
                        self.site_wires[(x, y)].append(lw)
                        self.clk_wires[(x, y)].append(gw)
                        self.clk_pips[(x, y)].append((lw, gw, "FIXED"))
                        self.unions.append(((x, y, gw), ("G", "osc_clk")))
                        pins.append(("osc_clk", lw, "out"))
                    self.site_bels[(x, y)].append(
                        {"name": bel, "type": prim, "z": 24 + site + (4 if bname == "fifo" else 0), "pins": pins}
                    )
                    self.sites["X%dY%d/%s" % (x, y, bel)] = {"td_tile": n, "token": stoken, "prim": prim, "pll": pll}
        for xy, bels in self.bank_bels.items():
            self.site_bels[xy] += bels
        for xy, ws in self.bank_wires.items():
            self.site_wires[xy] += ws
        self.sites.update(self.bank_sites)
        print(
            "site bels: %d (%s)" % (len(self.sites), dict(collections.Counter(v["prim"] for v in self.sites.values())))
        )

    def nodes(self):
        """Groups of (x, y, wire) that form one electrical node (only groups of size > 1), root first."""
        uf = NL.UF()
        for x, y in self.routing_type:
            for w in self.route_wires:
                if NL.SPAN_RE.match(w):
                    uf.union((x, y, w), NL.rnode(x, y, w))
        for a_, b_ in self.unions:
            uf.union(a_, b_)
        groups = collections.defaultdict(list)
        for k in list(uf.p):
            if k[0] != "G":
                groups[uf.find(k)].append(k)
        out = []
        for root, mem in groups.items():
            beg = [m for m in mem if NL.SPAN_RE.match(m[2]) and NL.rnode(*m) == m]
            # wires of the IO-clock / bank-clock tiles never name a node (keeps the node names of the
            # global network as before; uarch's preroute search recognises clock nodes by their names)
            mem.sort(key=lambda m: (m not in beg, m[2].startswith(NEW_CLK_PREFIX), m))
            if len(mem) > 1:
                out.append(mem)
        return out


def validate(model, decoded_path):
    """Check that every routing arc of a decoded design is a pip of the model."""
    dec = json.load(open(decoded_path))
    arcset = set(model.arcs) | set(model.fixed)
    n = miss = 0
    missing = collections.Counter()
    for tile, d in dec.items():
        if d["type"] not in ("plb", "pib"):
            continue
        for t in d["terms"]:
            m = NL.ARC_RE.match(t)
            if m:
                n += 1
                k = (m.group(1).lower(), m.group(2).lower())
                if k not in arcset:
                    miss += 1
                    missing[k] += 1
    gclk = sum(v for k, v in missing.items() if k[1].startswith("gclk"))
    print(
        "validate %s: %d routing arcs, %d not pips (%d of them from gclk*), other: %s"
        % (decoded_path, n, miss, gclk, [k for k in missing if not k[1].startswith("gclk")][:10])
    )


def add_cell_timing(ch, nx, TV, CE):
    """Cell timing from the delay table (prjeagle.delaymodel, [min, max] ps)."""
    C = nx["cells"]
    t = lambda v: TV(v[0], v[1])
    for var, key in (("LUT4", "LUT4_LSLICE"), ("LUT4_M", "LUT4_MSLICE"), ("LUT4_L", "LUT4_LSLICE")):
        c = ch.timing.add_cell_variant("DEFAULT", var)
        for i in range(4):
            c.add_comb_arc("I%d" % i, "F", t(C[key]["I%d" % i]))
    ck = C["DFF_sdf_checks"]
    d = ch.timing.add_cell_variant("DEFAULT", "DFF")
    d.add_setup_hold(
        "CLK",
        "D",
        CE.RISING,
        TV(ck["D (after the ffd pip): setup / hold"][0]),
        TV(ck["D (after the ffd pip): setup / hold"][1]),
    )
    d.add_setup_hold("CLK", "CE", CE.RISING, TV(ck["CE (CEMUX buf)"][0]), TV(ck["CE (CEMUX buf)"][1]))
    d.add_setup_hold("CLK", "SR", CE.RISING, TV(ck["SR sync (SRMUX buf)"][0]), TV(ck["SR sync (SRMUX buf)"][1]))
    d.add_clock_out("CLK", "Q", CE.RISING, t(C["DFF"]["clk2q"]))
    # whole-slice cells (decoded EG_PHY netlists): LUT arcs per half, flip-flops on every input (pessimistic:
    # LUT + ffd mux + setup), carry/sum arcs from the adder tables
    setup = ck["D (after the ffd pip): setup / hold"]
    for prim, lut, carry in (
        ("EG_PHY_MSLICE", "LUT4_MSLICE", "carry_mslice"),
        ("EG_PHY_LSLICE", "LUT4_LSLICE", "carry_lslice"),
    ):
        c = ch.timing.add_cell_variant("DEFAULT", prim)
        cy = C[carry]
        hv = {n.split(":", 1)[1]: vv for n, vv in cy.items()}  # "a0:sum0" -> [min, max]
        cat = lambda x, y: [x[0] + y[0], x[1] + y[1]]
        ls = prim == "EG_PHY_LSLICE"
        fxs, cross = {}, {}  # (pin, half) -> fx[half] sum; (pin, to) -> arc
        if ls:  # [ripls] TD lslice_adder2 = ONE half (F bit -> sum0 on f, G bit -> sum1 on fx, fco1 = half carry-out);
            # the slice chains half 0 -> half 1 (c2 = half 0 fco1): keys rewritten per half as ":<pin><k>:sum" / ":<pin><k>:co"
            cy = {":fci:co": cat(hv["fci:fco1"], hv["fci:fco1"])}
            for p in "abcde":
                for k in (0, 1):
                    if p + "0:sum0" in hv:
                        cy[":%s%d:sum" % (p, k)] = hv[p + "0:sum0"]
                    if p + "0:sum1" in hv:
                        fxs[(p, k)] = hv[p + "0:sum1"]
                    if p + "0:fco1" in hv:
                        cy[":%s%d:co" % (p, k)] = hv[p + "0:fco1"] if k else cat(hv[p + "0:fco1"], hv["fci:fco1"])
                if p + "0:fco1" in hv:
                    cross[(p, "f[1]")] = cat(hv[p + "0:fco1"], hv["fci:sum0"])
                    cross[(p, "fx[1]")] = cat(hv[p + "0:fco1"], hv["fci:sum1"])
        else:  # [ripls] MSLICE half 0 operand -> sum of half 1 (adder2 a0:sum1)
            cross = {(p, "f[1]"): hv[p + "0:sum1"] for p in "abcd" if p + "0:sum1" in hv}
        worst = lambda frag: [max(v[0] for k, v in cy.items() if frag(k)), max(v[1] for k, v in cy.items() if frag(k))]
        for k in (0, 1):
            pins = "abcd" + ("e" if prim == "EG_PHY_LSLICE" else "")
            for i, p in enumerate(pins):
                v = C[lut]["I%d" % i] if p != "e" else C["LUT5_LSLICE_e"]
                sumv = (
                    worst(lambda n, p=p: (":%s%d:" % (p, k)) in n and ("sum" in n or ":s" in n))
                    if any((":%s%d:" % (p, k)) in n and ("sum" in n or ":s" in n) for n in cy)
                    else v
                )
                c.add_comb_arc("%s[%d]" % (p, k), "f[%d]" % k, TV(min(v[0], sumv[0]), max(v[1], sumv[1])))
                fv = fxs.get((p, k), v)
                c.add_comb_arc("%s[%d]" % (p, k), "fx[%d]" % k, TV(min(v[0], fv[0]), max(v[1], fv[1])))
                co = [vv for n, vv in cy.items() if (":%s%d:" % (p, k)) in n and ("co" in n.split(":")[-1])]
                if co:
                    c.add_comb_arc("%s[%d]" % (p, k), "fco", TV(min(x[0] for x in co), max(x[1] for x in co)))
                c.add_setup_hold("clk", "%s[%d]" % (p, k), CE.RISING, TV(v[1] + 118 + setup[0]), TV(setup[1]))
            c.add_setup_hold("clk", "mi[%d]" % k, CE.RISING, TV(143 + setup[0]), TV(setup[1]))
            c.add_clock_out("clk", "q[%d]" % k, CE.RISING, t(C["DFF"]["clk2q"]))
        for (p, to), vv in sorted(cross.items()):
            c.add_comb_arc("%s[0]" % p, to, TV(vv[0], vv[1]))
        if ls:
            fh = hv["fci:fco1"]
            for to, vv in (
                ("fco", cy[":fci:co"]),
                ("f[0]", hv["fci:sum0"]),
                ("fx[0]", hv["fci:sum1"]),
                ("f[1]", cat(fh, hv["fci:sum0"])),
                ("fx[1]", cat(fh, hv["fci:sum1"])),
            ):
                c.add_comb_arc("fci", to, TV(vv[0], vv[1]))
        else:
            fc = [vv for n, vv in cy.items() if ":fci:" in n]
            c.add_comb_arc("fci", "fco", TV(min(x[0] for x in fc), max(x[1] for x in fc)))
            for k in (0, 1):
                c.add_comb_arc("fci", "f[%d]" % k, TV(min(x[0] for x in fc), max(x[1] for x in fc)))
        c.add_setup_hold("clk", "ce", CE.RISING, TV(ck["CE (CEMUX buf)"][0]), TV(ck["CE (CEMUX buf)"][1]))
        c.add_setup_hold("clk", "sr", CE.RISING, TV(ck["SR sync (SRMUX buf)"][0]), TV(ck["SR sync (SRMUX buf)"][1]))
    # blocks: constant clock-to-out and setup/hold as in the vendor tool's SDF of routed designs
    B = C["blocks_sdf"]
    blk = {
        "EG_PHY_BRAM": (("clka", "clkb"), "BRAM9K clk->do (no outreg)", "BRAM9K setup/hold (addr, di, we, cs, ce)"),
        "EG_PHY_BRAM32K": (("clka", "clkb"), "BRAM32K clk->do (no outreg)", "BRAM32K setup/hold"),
        "EG_PHY_FIFO": (("clkr", "clkw"), "FIFO clkr->dob", "FIFO setup/hold"),
    }
    for prim, (clks, co, su) in blk.items():
        c = ch.timing.add_cell_variant("DEFAULT", prim)
        for port, (dr, w) in MACRO_PORTS[prim]["ports"].items():
            if port in clks or port in ("ipad", "opad", "bpad"):
                continue
            side = (
                clks[1]
                if (
                    port.endswith("b")
                    or port in ("re", "orea", "rprst", "clkr")
                    or port.startswith(("dob", "addrb", "dib", "ceb", "oceb", "rstb", "web", "csb"))
                )
                else clks[0]
            )
            if prim == "EG_PHY_FIFO":
                side = clks[0] if port.startswith(("do", "empty", "aempty", "re", "orea", "oreb", "rprst")) else clks[1]
            names = ["%s[%d]" % (port, i) for i in range(w)] if w > 1 else [port]
            for n in names:
                if dr == "output":
                    c.add_clock_out(side, n, CE.RISING, TV(B[co][0], B[co][1]))
                else:
                    c.add_setup_hold(side, n, CE.RISING, TV(B[su][0]), TV(B[su][1]))
    return blk


CLK_KIND_CLASS = {"SPINE_IO": "gclk:hspx_vpbx", "SPINE_G": "gclk:vpbx_gclk"}  # HOLD-IOL iospine columns
NEW_CLK_PREFIX = ("ioclk_", "clkdiv_", "iospine_", "gclk_to_io_", "iol")  # see Model.nodes


def generator_stamp():
    """sha1 of this generator (meta json 'generator'): tells which generator version wrote a chip database."""
    return hashlib.sha1(open(os.path.abspath(__file__), "rb").read()).hexdigest()


def parse_macros(path):
    """Verilog primitive library -> {module: {'params': {name: default}, 'ports': {name: (dir, width)}}}."""
    txt = open(path).read()
    mods = {}
    for m in re.finditer(r"^module\s+(\w+)\s*(.*?)^endmodule", txt, re.S | re.M):
        name, body = m.group(1), m.group(2)
        body = re.sub(r"//[^\n]*", "", body)
        params = {}
        for pm in re.finditer(r"parameter\s+(?:\[[^\]]*\]\s*)?(\w+)\s*=\s*([^;]+);", body):
            params[pm.group(1)] = pm.group(2).strip()
        ports = {}
        for pm in re.finditer(r"\b(input|output|inout)\s+(?:wire\s+|reg\s+)?(\[(\d+)\s*:\s*(\d+)\]\s*)?([^;]+);", body):
            w = int(pm.group(3)) - int(pm.group(4)) + 1 if pm.group(2) else 1
            for n in pm.group(5).split(","):
                n = n.strip()
                if re.match(r"^\w+$", n):
                    ports[n] = (pm.group(1), w)
        mods[name] = {"params": params, "ports": ports}
    return mods


def build(model, out_bba, out_meta, delays, with_gclk=True):
    from himbaechel_dbgen.chip import Chip, PinType, TimingValue, ClockEdge

    t0 = time.time()
    ch = Chip("eg4", "EG4X20", W, H)
    ch.strs.read_constids(os.path.join(HERE, "..", "constids.inc"))
    ch.read_gfxids(os.path.join(HERE, "..", "gfxids.inc"))
    tmg = ch.set_speed_grades(["DEFAULT"])

    def routing(tt, x, y):
        for w in model.route_wires:
            if w == "gnd":
                tt.create_wire(w, "GND", const_value="GND")
            else:
                tt.create_wire(w, wire_class(w))
        drop = model.route_drop.get((x, y), ())
        for d, s in model.arcs:
            if s.startswith("gclk") and not with_gclk or (d, s) in drop:
                continue
            p = tt.create_pip(s, d, ET.chipdb_pip_class(s, d, x, 10))  # TD timing class (md split by column)
            p.pip_type = ch.strs.id("ARC")
        for d, s in model.fixed:
            p = tt.create_pip(s, d, ET.chipdb_pip_class(s, d, x, 10))
            p.pip_type = ch.strs.id("FIXED")

    def bare(w):
        return w.split(".")[-1]

    def plb_bels(tt):
        for n in range(8):
            tt.create_wire("ffd%d" % n, "FF_IN")
        if LUTPERM:
            for n in range(8):
                for lg in "abcd":
                    tt.create_wire("lp_%s%d" % (lg, n), "LUT_PERM")
                    for ph in "abcd":
                        p = tt.create_pip("%s%d" % (ph, n), "lp_%s%d" % (lg, n), "ZERO")
                        p.pip_type = ch.strs.id("PERM")
        for n in range(8):
            s = n // 2
            lut = tt.create_bel("LUT%d" % n, "LUT4", z=2 * n)
            for i, p in enumerate("abcd"):
                tt.add_bel_pin(lut, "I%d" % i, ("lp_%s%d" if LUTPERM else "%s%d") % (p, n), PinType.INPUT)
            tt.add_bel_pin(lut, "F", "f%d" % n, PinType.OUTPUT)
            ff = tt.create_bel("FF%d" % n, "DFF", z=2 * n + 1)
            tt.add_bel_pin(ff, "D", "ffd%d" % n, PinType.INPUT)
            tt.add_bel_pin(ff, "CLK", "clk_s%d" % s, PinType.INPUT)
            tt.add_bel_pin(ff, "CE", "ce_s%d" % s, PinType.INPUT)
            tt.add_bel_pin(ff, "SR", "sr%d" % s, PinType.INPUT)
            tt.add_bel_pin(ff, "Q", "q%d" % n, PinType.OUTPUT)
            p = tt.create_pip("f%d" % n, "ffd%d" % n, ET.chipdb_pip_class("f%d" % n, "ffd%d" % n))
            p.pip_type = ch.strs.id("FFD_F")
            p = tt.create_pip("mi%d" % n, "ffd%d" % n, ET.chipdb_pip_class("mi%d" % n, "ffd%d" % n))
            p.pip_type = ch.strs.id("FFD_MI")

    # one tile type per distinct (routing tile kind, IOB sites, GND driver, clock-tile extras)
    types = {}
    meta = {
        "tiles": {},
        "iob": {},
        "width": W,
        "height": H,
        "clock_tiles": model.clock_tiles,
        "sites": model.sites,
        "generator": generator_stamp(),
    }

    def tile_type(x, y):
        rt = model.routing_type[(x, y)]
        ios = model.iobs.get((x, y), [])
        gnd = (x, y) == (0, 0)
        clk = bool(model.clk_wires.get((x, y)))
        blocks = any(not b["name"].startswith(("SLICE", "PAD")) for b in model.site_bels.get((x, y), []))
        mdk = ET.md_column_key(x)
        key = (
            rt,
            mdk,
            tuple(tuple(sorted(io["pins"].items())) for io in ios),
            gnd,
            (x, y) if (clk or blocks) else None,
        )
        if key in types:
            return types[key]
        if rt == "plb" and not (ios or gnd or clk or blocks):
            name = "PLB" + ("_" + mdk if mdk else "")
        elif rt == "pib" and not (ios or gnd or clk or blocks):
            name = "PIB" + ("_" + mdk if mdk else "")
        else:
            name = "%s_X%dY%d" % (rt.upper(), x, y) if (clk or blocks) else "%s_%d" % (rt.upper(), len(types))
        tt = ch.create_tile_type(name)
        routing(tt, x, y)
        if rt == "plb":
            plb_bels(tt)
        for k, io in enumerate(ios):
            b = tt.create_bel("IOB%d" % k, "IOB", z=k)
            tt.add_bel_pin(b, "I", io["pins"]["I"], PinType.INPUT)
            tt.add_bel_pin(b, "T", io["pins"]["T"], PinType.INPUT)
            tt.add_bel_pin(b, "O", io["pins"]["O"], PinType.OUTPUT)
        if gnd:
            b = tt.create_bel("GND_DRV", "GND_DRV", z=16)
            tt.add_bel_pin(b, "GND", "gnd", PinType.OUTPUT)
        for w in model.site_wires.get((x, y), []):
            tt.create_wire(w, "SITE_PIN")
        if clk:
            for w in model.clk_wires[(x, y)]:
                tt.create_wire(w, "GCLK_NET")
            for src, dst, kind in model.clk_pips[(x, y)]:
                p = tt.create_pip(src, dst, CLK_KIND_CLASS.get(kind) or ET.chipdb_pip_class(bare(src), bare(dst)))
                p.pip_type = ch.strs.id(kind)
        for b in model.site_bels.get((x, y), []):
            bel = tt.create_bel(b["name"], b["type"], z=b["z"])
            for pin, wire, d in b["pins"]:
                if LUTPERM and rt == "plb" and b["type"] in ("EG_PHY_MSLICE", "EG_PHY_LSLICE") and LUT_IN.match(wire):
                    wire = "lp_" + wire
                tt.add_bel_pin(bel, pin, wire, PinType.OUTPUT if d == "out" else PinType.INPUT)
        types[key] = name
        return name

    for (x, y), rt in sorted(model.routing_type.items()):
        tname = tile_type(x, y)
        ch.set_tile_type(x, y, tname)
        meta["tiles"]["X%dY%d" % (x, y)] = {"routing": model.at[(x, y)][rt], "type": tname}
        for k, io in enumerate(model.iobs.get((x, y), [])):
            meta["iob"]["X%dY%d/IOB%d" % (x, y, k)] = {
                "td_tile": io["td_tile"],
                "td_type": io["td_type"],
                "site": io["site"],
                "pins": io["pins"],
            }
    pib_types = types
    print("tile types: %d" % len(ch.tile_types))

    nodes = model.nodes()
    for mem in nodes:
        from himbaechel_dbgen.chip import NodeWire

        ch.add_node([NodeWire(x, y, w) for x, y, w in mem], timing_class=wire_class(mem[0][2]))
    print("nodes: %d (%d wires)" % (len(nodes), sum(len(m) for m in nodes)))

    # package: bga256 balls of fio pads
    pkg = ch.create_package("BGA256")
    iob_by_site = {(v["td_tile"], v["site"]): k for k, v in meta["iob"].items()}
    meta["pads"] = {}
    pads = padtable.load_pads(model.arch_path, "bga256x")
    for p in pads:
        m = re.match(r"p([lrtb])(\d+)([a-d])$", p["pad"])
        if not m or p["type"] != "fio" or p["ball"] in ("-", ""):
            continue
        nn = int(m.group(2))
        xy = {"l": (0, nn), "r": (40, nn), "t": (nn, 71), "b": (nn, 0)}[m.group(1)]
        iol = [t for ty, t in model.at[xy].items() if ty.startswith("iol_")]
        site = "abcd".index(m.group(3))
        key = iob_by_site.get((iol[0], site)) if iol else None
        if key is None:
            print("  pad %s (%s): no IOB" % (p["pad"], p["ball"]))
            continue
        tile, bel = key.split("/")
        pkg.create_pad(p["ball"], tile, bel, p["cfg"], int(p["bank"]) if p["bank"].isdigit() else 0)
        meta["pads"][p["ball"]] = {"bel": key, "pad": p["pad"], "cfg": p["cfg"], "bank": p["bank"]}
        meta["iob"][key]["ball"] = p["ball"]
        meta["iob"][key]["pad"] = p["pad"]
    print("package BGA256: %d pads" % len(meta["pads"]))

    # timing: the vendor speed model (timing/timinglib.json), fanout <= 2 bucket per pip class
    nx = delays
    for name, v in ET.chipdb_pip_classes(nx).items():
        tmg.set_pip_class(
            grade="DEFAULT", name=name, delay=TimingValue(v[0], v[1]), in_cap=TimingValue(0), out_res=TimingValue(0)
        )
    global MACRO_PORTS
    MACRO_PORTS = model.macros
    add_cell_timing(ch, nx, TimingValue, ClockEdge)

    ch.write_bba(out_bba)
    # pip timing class index -> name (the uarch's exact TD delay model looks classes up by index)
    meta["pip_class_idx"] = dict(getattr(tmg, "pip_classes", {}))
    if out_meta:
        json.dump(meta, open(out_meta, "w"), indent=0)
    print(
        "wrote %s (%.1f MB)%s in %.1f s"
        % (out_bba, os.path.getsize(out_bba) / 1e6, " and " + out_meta if out_meta else "", time.time() - t0)
    )


def load_prjeagle(path, db_dir):
    """Import the prjeagle modules (from PATH if given, else the installed package) and point the timing
    library at DB_DIR."""
    global routing, padtable, NL, ET
    if path:
        sys.path.insert(0, os.path.abspath(path))
    from prjeagle import netlist, padtable as pt, routing as rt, timing

    routing, padtable, NL, ET = rt, pt, netlist, timing
    assert (W, H) == (NL.MAXX + 1, NL.MAXY + 1), (W, H, NL.MAXX, NL.MAXY)
    ET.use_db(db_dir)


def load_delays(db_dir, delays_path, prjeagle_path):
    """Delay table of the chip database: DELAYS_PATH (a delays.json written by prjeagle.delaymodel, e.g. one with a
    fanout fit), else computed from DB_DIR/timing/timinglib.json by prjeagle.delaymodel without a fit. The chip
    database uses only the fanout <= 2 bucket, the clock tree and the cell arcs, which the fit does not change."""
    if delays_path:
        return json.load(open(delays_path))
    env = dict(os.environ)
    if prjeagle_path:
        env["PYTHONPATH"] = os.pathsep.join(p for p in (os.path.abspath(prjeagle_path), env.get("PYTHONPATH")) if p)
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, "delays.json")
        subprocess.run(
            [sys.executable, "-m", "prjeagle.delaymodel", db_dir, "-o", out],
            check=True,
            env=env,
            stdout=subprocess.DEVNULL,
        )
        return json.load(open(out))


def main():
    global LUTPERM, MACROS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--db", required=True, help="Project Eagle chip database directory (eagle_20)")
    ap.add_argument("--bba", required=True, help="output chip database (.bba)")
    ap.add_argument("--meta", help="output sidecar JSON for the bitstream generator")
    ap.add_argument("--prjeagle", help="prjeagle checkout (directory holding the prjeagle package), if not installed")
    ap.add_argument("--macros", help="primitive library (default: DB_DIR/macros/eagle_macro.v)")
    ap.add_argument("--delays", help="delay table (prjeagle.delaymodel output; default: computed from DB_DIR)")
    ap.add_argument("--lutperm", action="store_true", help="LUT input permutation pips (separate chip database)")
    ap.add_argument("--expect-sha1", help="fail unless the written .bba has this sha1")
    ap.add_argument("--validate", nargs="*", default=[], help="check the model against decoded designs")
    ap.add_argument("--no-write", action="store_true")
    a = ap.parse_args()
    LUTPERM = a.lutperm
    MACROS = a.macros or os.path.join(a.db, "macros", "eagle_macro.v")
    load_prjeagle(a.prjeagle, a.db)
    m = Model(a.db)
    for v in a.validate:
        validate(m, v)
    if a.no_write:
        return 0
    build(m, a.bba, a.meta, load_delays(a.db, a.delays, a.prjeagle))
    if a.expect_sha1:
        got = hashlib.sha1(open(a.bba, "rb").read()).hexdigest()
        if got != a.expect_sha1.lower():
            sys.exit(
                "ERROR: %s has sha1 %s, expected %s (database or generator changed: check the chip database, "
                "then update the pinned sha1)" % (a.bba, got, a.expect_sha1)
            )
        print("sha1 %s as expected" % got)
    return 0


if __name__ == "__main__":
    sys.exit(main())
