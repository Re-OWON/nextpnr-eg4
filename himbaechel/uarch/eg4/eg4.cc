/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2026  spolack <spolack+git@mailbox.org>
 *
 *  Permission to use, copy, modify, and/or distribute this software for any
 *  purpose with or without fee is hereby granted, provided that the above
 *  copyright notice and this permission notice appear in all copies.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 */

// Anlogic EG4 microarchitecture: options, database and design initialisation, netlist design rule checks, registration

#define GEN_INIT_CONSTIDS
#include "eg4.h"

#define HIMBAECHEL_GFXIDS "uarch/eg4/gfxids.inc"
#define HIMBAECHEL_UARCH eg4
#include "himbaechel_gfxids.h"

NEXTPNR_NAMESPACE_BEGIN

bool EG4Impl::opt_is(const char *name, const char *val) const
{
    return opt_has(name) && ctx->args.options.at(name).as<std::string>() == val;
}

std::string EG4Impl::opt_str(const char *name, const char *def) const
{
    return opt_has(name) ? ctx->args.options.at(name).as<std::string>() : std::string(def);
}

po::options_description EG4Impl::getUArchOptions()
{
    po::options_description specific("EG4 specific options");
    specific.add_options()("pins", po::value<std::string>(), "pin constraints: lines '<port> <ball>'");
    specific.add_options()("bels", po::value<std::string>(), "fixed placement: lines '<cell> <bel>' (eg4_bels.py)");
    // [timing]
    specific.add_options()("td_timing", po::value<std::string>(),
                           "exact TD speed model tables (generated from the TD timing database): fanout-"
                           "bucket pip delays with separate rise / fall sums and TD's cell IOPATH values");
    specific.add_options()("td_keys", po::value<std::string>(),
                           "after routing: write one line 'type<TAB>key<TAB>cell<TAB>bel<TAB>chk_key' per DSP / FIFO / "
                           "EMB_32K / BRAM cell to this file, the keys of the timing lookup (compared with the decoder "
                           "by toolchain/nextpnr_eg4/td_keys_cmp.py); no other effect");
    specific.add_options()("use_stock_halves", po::value<std::string>(), // [halves]
                           "1 (default): new LUT4 / DFF cells may use the unused LUT / FF halves of fixed whole-slice "
                           "cells (shared slice settings must agree); 0: damaged check / old behaviour");
    specific.add_options()(
            "pack", po::value<std::string>(), // [pack]
            "denser LUT packing, letters (chip database built with EG4_PACKBELS=1): 5 = LUT5 cells on any "
            "LSLICE half (FUNC5), g = LUT4 pairs with <= 4 input nets (>= 1 shared) in LUTF + LUTG of one "
            "LSLICE half, G = also pairs without a shared input; default off");
    // [legalize]
    specific.add_options()("legalize", po::value<std::string>(),
                           "auto (default): map AL_MAP_ADDER chains and $lut cells to slices first in pack(); "
                           "0: off (netlist already legalized)");
    specific.add_options()("ripple_slice", po::value<std::string>(),
                           "carry chains: m (default) MSLICE ripples, l LSLICE ripples, mix[:N] chains of >= N "
                           "(16) adder bits as LSLICE");
    specific.add_options()("ripple_ff", po::value<std::string>(),
                           "1 (default): sum flip-flops into the ripple slice FFs; 0: off");
    specific.add_options()("ripple_ff_classes", po::value<std::string>(),
                           "LSLICE ripple FF folds only for these slice FF classes, ';' list of "
                           "FFs,CLKINV,CE,CEINV,SR,SRINV,SYNC,REGSETS (e.g. 2,0,1,0,0,0,0,RR); default all");
    specific.add_options()("lutg_pairs", po::value<std::string>(),
                           "1: LUT4 pairs with the same inputs -> one LSLICE half (legalizer); default 0");
    specific.add_options()("debug", po::value<std::string>(),
                           "test / diagnosis switches, comma list (the only debug entry point, no environment hooks): "
                           "halves_damage = the [halves] control-set check compares only the clock (damaged check, "
                           "bitgen must refuse the result)");
    specific.add_options()("pack_budget", po::value<std::string>(), // [pack]
                           "-o pack=g: at most N LUT4 pairs (default: free LSLICE halves - LUT5 cells - 3 %)");
    specific.add_options()("clk_reentry", po::value<std::string>(), // [pnr]
                           "1: allow clk0 / clk1 -> fabric pips for fabric-driven nets (global re-entry, si13: "
                           "no clock on silicon); default refused");
    specific.add_options()("estimate", po::value<std::string>(), // [upstream]
                           "router A* estimate 'C,K1,K2,B[,ends]' ps: C + per axis K1*min(d,B) + K2*max(d-B,0) "
                           "(gowin / ecp5 shape); ends=1: a wire's position = box of its downhill pips (xilinx / "
                           "ecp5 wire end location). Default: himbaechel's 100*(dx+dy+2)");
    specific.add_options()(
            "heapcfg", po::value<std::string>(), // [upstream]
            "HeAP config letters: g = LUT4+DFF one cell group (ecp5/nexus COMB+FF), s = MSLICE+LSLICE one group, c = FF "
            "control-set legaliser (xilinx ff_control_set_groups), a = placeAllAtOnce; default gsac (K3), "
            "-o heapcfg= (empty) = none");
    specific.add_options()(
            "predict", po::value<std::string>(), // [timing3]
            "placer delay estimate per connection 'C,KX,KY[,B,K2X,K2Y]' ps (C + KX*|dx| + KY*|dy|, "
            "per axis slope K2 after B tiles) or 'fit' "
            "(TD least-squares 371,77,71) or 'base' (himbaechel's 100 ps per tile); default: fit (PREDICT-FIT)");
    // [route]
    specific.add_options()("pad_clk", po::value<std::string>(),
                           "[route] clock stubs on unregistered output pads (as stock): lines '<port> <net>|=I' -> "
                           "the pad's clk pin joins that net (=I: the pad's own data net)");
    specific.add_options()(
            "clk_estimate", po::value<std::string>(),
            "[route] 0 = no zero A* estimate on clock-network wires towards clock sinks (old behaviour)");
    specific.add_options()("router2_set", po::value<std::string>(),
                           "router2 settings 'name=value,...' (router2/<name>: maxIter, histCongWeight, "
                           "initCurrCongWeight, currCongWeightMult, estimateWeight, bbMargin/x, bbMargin/y, ...)");
    // [clk]
    specific.add_options()(
            "clk_constraints", po::value<std::string>(),
            "clock-network choices per net: 'net <name|src:X<x>Y<y>/<wire>> gclk <n,..> | vtk <k,..|pibclk> "
            "| iolclk tileclk|iogclk|ioclkbk' (eg4_clkcons.py)");
    specific.add_options()("clk_dedicated", po::value<std::string>(),
                           "1 (default): clocks from clock-capable pads use their dedicated premux path (no "
                           "fabric entry into the global network, as TD); 0: router's choice");
    // [clean]
    specific.add_options()("open1_vcc_lut", po::value<std::string>(),
                           "1: legacy, VCC on block inputs that read 1 when open (open1_pins.inc) gets a constant-1 "
                           "LUT instead of being left unrouted (slices / FIFO cs are always left open)");
    // [ch2]
    specific.add_options()("dpram_legal", po::value<std::string>(),
                           "0: damaged check, allow logic in the other MSLICE of a DPRAM tile (default 1)");
    // [drc]
    specific.add_options()("drc", po::value<std::string>(),
                           "design-rule check after routing: error (default) | warn | off (x9 BRAM addr[0] on GND, "
                           "logic in DPRAM tiles, clock-constraint violations)");
    return specific;
}

void EG4Impl::init_database(Arch *arch)
{
    init_uarch_constids(arch);
    arch->load_partnumber();
}

void EG4Impl::init(Context *ctx)
{
    h.init(ctx);
    HimbaechelAPI::init(ctx);
    // batch 6 review 11: option values checked before any stage (the static placer never calls configurePlacerHeap)
    if (opt_has("heapcfg")) {
        std::string v = opt_str("heapcfg", "");
        if (v.find_first_not_of("gsac") != std::string::npos)
            log_error("heapcfg '%s': unknown letter (g s a c)\n", v.c_str());
    }
    if (opt_has("debug")) { // one -o debug=name,name entry point (replaces the EG4_* environment hooks)
        std::stringstream ss(opt_str("debug", ""));
        for (std::string t; std::getline(ss, t, ',');) {
            if (t == "halves_damage")
                halves_damage = true;
            else
                log_error("-o debug=%s: unknown switch (halves_damage)\n", t.c_str());
        }
    }
    if (opt_has("pack_budget")) {
        std::string v = opt_str("pack_budget", "");
        char *end = nullptr;
        long n = strtol(v.c_str(), &end, 10);
        if (v.empty() || *end || n < 0 || n > 1000000)
            log_error("-o pack_budget=N (0..1000000), got '%s'\n", v.c_str());
        pack_budget = int(n);
    }
    if (opt_has("td_timing")) // [timing]
        td_load(opt_str("td_timing", ""));
    if (opt_has("estimate")) { // [upstream]
        std::string v = opt_str("estimate", "");
        int ends = 0;
        if (sscanf(v.c_str(), "%d,%d,%d,%d,%d", &est_c, &est_k1, &est_k2, &est_b, &ends) < 4)
            log_error("-o estimate=C,K1,K2,B[,ends], got '%s'\n", v.c_str());
        est_ends = ends != 0;
        log_info("[upstream] router estimate %d + K1 %d (d<=%d) + K2 %d, wire ends %d\n", est_c, est_k1, est_b, est_k2,
                 int(est_ends));
    }
    if (opt_has("predict")) { // [timing3]
        std::string v = opt_str("predict", "");
        if (v == "fit")
            v = "371,77,71";
        if (v == "base")
            pred_c = -1;
        else {
            // whole string consumed (no trailing junk / 7th value), every term >= 0
            int end = -1, n3 = -1;
            int n = sscanf(v.c_str(), "%d,%d,%d%n,%d,%d,%d%n", &pred_c, &pred_kx, &pred_ky, &n3, &pred_b, &pred_k2x,
                           &pred_k2y, &end);
            if (n == 3 && n3 == int(v.size()))
                pred_b = pred_k2x = pred_k2y = 0;
            else if (n != 6 || end != int(v.size()) || pred_b < 1 || pred_k2x < 0 || pred_k2y < 0)
                log_error("-o predict=C,KX,KY[,B,K2X,K2Y]|fit|base, got '%s'\n", v.c_str());
            if (pred_c < 0 || pred_kx < 0 || pred_ky < 0)
                log_error("-o predict=C,KX,KY[,B,K2X,K2Y]|fit|base, got '%s' (negative)\n", v.c_str());
        }
    }
    if (pred_c < 0)
        log_info("[timing3] placer delay estimate base (himbaechel 100 ps per tile)\n");
    else if (pred_b == 0)
        log_info("[timing3] placer delay estimate %d + %d*|dx| + %d*|dy| ps\n", pred_c, pred_kx, pred_ky);
    else
        log_info("[timing3] placer delay estimate %d + %d|%d*|dx| + %d|%d*|dy| ps (slope after %d tiles per axis)\n",
                 pred_c, pred_kx, pred_k2x, pred_ky, pred_k2y, pred_b);
}

// LUT delays differ between MSLICE (slices 0/1) and LSLICE (2/3): pick the cell timing variant by site
void EG4Impl::postPlace()
{
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_LUT4 || ci->bel == BelId())
            continue;
        int z = ctx->getBelLocation(ci->bel).z;
        ci->timing_index = ctx->get_cell_timing_idx(ctx->id(z < 8 ? "LUT4_M" : "LUT4_L"));
    }
}

// [drc] design-rule check after routing, -o drc=error|warn|off (default error): configurations known NOT to work
// on the silicon. The full rule set runs on the written bitstream (bitstream-level DRC of the bitstream
// generator); here the netlist-level ones, with design names:
//  R1 BRAM9K port in x9 mode that can write, with addr[0] on GND: x9 writes iff addr[0] = 1 (silicon si3);
//  R3 LUT / FF / non-DPRAM cells in the MSLICE pair of a DPRAM tile (MODE DPRAM = one bit, [ch2]; safety net
//     behind the placement rule, which -o dpram_legal=0 switches off);
//  R7 routed clock pips outside -o clk_constraints (preserved clocks moved).
bool EG4Impl::drc_is_gnd(const NetInfo *n) const
{
    return n && n->driver.cell && n->driver.cell->type == ctx->id("GND_DRV");
}

void EG4Impl::drc_check()
{
    std::string mode = opt_str("drc", "error");
    if (mode == "off")
        return;
    std::vector<std::string> err;
    for (auto &cell : ctx->cells) { // R1
        const CellInfo *ci = cell.second.get();
        if (ci->type != ctx->id("EG_PHY_BRAM"))
            continue;
        std::string m = trim_s(str_or_default(ci->params, ctx->id("MODE"), "DP8K"));
        if (m.rfind("PDPW", 0) == 0 || m.rfind("FIFO", 0) == 0)
            continue;
        for (const char *p : {"a", "b"}) {
            std::string P = p[0] == 'a' ? "A" : "B";
            if (trim_s(str_or_default(ci->params, ctx->id("DATA_WIDTH_" + P), "9")) != "9")
                continue;
            std::string wm = trim_s(str_or_default(ci->params, ctx->id("WE" + P + "MUX"), "SIG"));
            const NetInfo *we = ci->getPort(ctx->id(std::string("we") + p));
            if (wm == "0" || (wm != "1" && wm != "INV" && drc_is_gnd(we)))
                continue; // this port never writes
            const NetInfo *a0 = ci->getPort(ctx->id(std::string("addr") + p + "[0]"));
            if (drc_is_gnd(a0))
                err.push_back(stringf("R1 %s: x9 port %s writes, addr%s[0] on GND (x9 writes only when addr[0] = 1: "
                                      "leave it open)",
                                      ctx->nameOf(ci), P.c_str(), p));
        }
    }
    pool<std::pair<int, int>> dtiles; // R3
    for (auto &cell : ctx->cells) {
        const CellInfo *ci = cell.second.get();
        if (ci->bel != BelId() && is_dpram(ci))
            dtiles.insert({ctx->getBelLocation(ci->bel).x, ctx->getBelLocation(ci->bel).y});
    }
    for (auto &t : dtiles) {
        const CellInfo *s0 = cell_at(t.first, t.second, 16), *s1 = cell_at(t.first, t.second, 17);
        bool bad = s0 && s1 && is_dpram(s0) != is_dpram(s1);
        for (int z = 0; z < 8; z++) // LUT/FF bels of MSLICE 0 and 1
            bad = bad || cell_at(t.first, t.second, z);
        if (bad)
            err.push_back(stringf("R3 X%dY%d: LUT / FF / non-DPRAM cell in the MSLICE pair of a DPRAM tile (it "
                                  "becomes RAM)",
                                  t.first, t.second));
    }
    int nhalf = 0;
    for (auto &cell : ctx->cells) { // R8 [halves]: new LUT4 / DFF in a whole-slice cell's slice
        const CellInfo *ci = cell.second.get();
        if (ci->bel == BelId() || !(ci->type.in(id_LUT4, id_DFF) || (pack_db && ci->type == id_LUT5_))) // [pack] LUT5
            continue;
        Loc l = ctx->getBelLocation(ci->bel);
        const CellInfo *w = cell_at(l.x, l.y, 16 + l.z / 4);
        if (!w)
            continue;
        nhalf++;
        if (!half_ok(w, l.z, ci))
            err.push_back(stringf("R8 %s at %s: shares slice with %s but the half is not free / settings differ",
                                  ctx->nameOf(ci), ctx->nameOfBel(ci->bel), ctx->nameOf(w)));
    }
    if (nhalf)
        log_info("[halves] %d LUT4 / DFF cells in unused halves of whole-slice cells\n", nhalf);
    if (pack_db) { // [pack] RP1: LSLICE half with LUTF + LUTG cells: no LUT5 next to a LUTG cell, one net per pin
        int nchk = 0;
        for (auto &cell : ctx->cells) {
            const CellInfo *g = cell.second.get();
            if (g->bel == BelId() || g->type != id_LUT4G_)
                continue;
            Loc l = ctx->getBelLocation(g->bel);
            int n = (l.z - 32) / 2;
            if (const CellInfo *w = cell_at(l.x, l.y, 16 + n / 2))
                if (!half_ok(w, l.z, g))
                    err.push_back(stringf("R8 %s at %s: LUTG of a whole-slice cell's half that is not free",
                                          ctx->nameOf(g), ctx->nameOfBel(g->bel)));
            const CellInfo *f = cell_at(l.x, l.y, 2 * n);
            if (!f)
                continue;
            nchk++;
            if (f->type == id_LUT5_)
                err.push_back(stringf("RP1 %s at %s: LUTG cell next to LUT5 %s", ctx->nameOf(g), ctx->nameOfBel(g->bel),
                                      ctx->nameOf(f)));
            for (auto p : {id_I0, id_I1, id_I2, id_I3}) {
                const NetInfo *a = f->getPort(p), *b = g->getPort(p);
                if (a && b && a != b)
                    err.push_back(stringf("RP1 %s / %s at %s: pin %s has two nets (%s, %s)", ctx->nameOf(f),
                                          ctx->nameOf(g), ctx->nameOfBel(g->bel), p.c_str(ctx), ctx->nameOf(a),
                                          ctx->nameOf(b)));
            }
        }
        log_info("[pack] DRC RP1: %d LUTF + LUTG halves checked\n", nchk);
    }
    for (auto &c : clk_cons) { // R7
        auto it = ctx->nets.find(c.first);
        if (it == ctx->nets.end())
            continue;
        const NetInfo *ni = it->second.get();
        int bad = 0;
        for (auto &w : ni->wires)
            if (w.second.pip != PipId() && !clk_cons_ok(w.second.pip, ni))
                bad++;
        if (bad)
            err.push_back(stringf("R7 %s: %d routed clock pip(s) outside -o clk_constraints", ctx->nameOf(ni), bad));
    }
    for (size_t i = 0; i < err.size() && i < 50; i++)
        log_warning("[drc] %s\n", err[i].c_str());
    if (err.empty())
        log_info("[drc] netlist rules R1 / R3 / R7 / R8 / RP1: no violation\n");
    else if (mode == "error")
        log_error("[drc] %d design-rule violation(s) (see the warnings above; -o drc=warn to continue)\n",
                  int(err.size()));
}

void EG4Impl::postRoute()
{
    hold_repair(); // [hold] before the DRC: the DRC sees the final routes
    drc_check();   // [drc]
    if (opt_has("td_keys"))
        td_keys_dump(opt_str("td_keys", ""));
}

namespace {
struct EG4Arch : HimbaechelArch
{
    EG4Arch() : HimbaechelArch("eg4") {};
    bool match_device(const std::string &device) override { return device == "EG4X20" || device == "EG4S20"; }
    std::unique_ptr<HimbaechelAPI> create(const std::string &device) override { return std::make_unique<EG4Impl>(); }
} eg4Arch;
} // namespace

NEXTPNR_NAMESPACE_END
