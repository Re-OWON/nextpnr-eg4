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

// EG4 placement: slice site legality (control sets, half slices, DPRAM tiles, IO clocks) and placer configuration

#include "eg4.h"
#include "placer_heap.h"
#include "placer_static.h"

NEXTPNR_NAMESPACE_BEGIN

void EG4Impl::prePlace()
{
    dpram_check = !opt_is("dpram_legal", "0"); // [ch2]
    // [pnr] FD3: HeAP legaliser divisor = upstream default 8 (the former fork default 100 / pnr.sh 25 lost
    // placement quality: s7_pnr154 div 8 cap125 conservative median +0.311 vs +0.070 ns at 25)
    fix_gpll_single_load(); // [clk] F92 G2
    ff_ctrl.clear();
    ff_ctrl.resize(ctx->cells.size());
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_DFF)
            ff_ctrl.at(ci->flat_index) = ctrl_norm(ci, false);
    }
    halves_init(); // [halves]
}

// the one trim: spaces at both ends; lead = false keeps leading spaces (TD-form netlists pad values at the end only)
std::string EG4Impl::trim_s(const std::string &v, bool lead)
{
    size_t b = lead ? v.find_first_not_of(' ') : 0, e = v.find_last_not_of(' ');
    return e == std::string::npos ? std::string() : v.substr(b, e - b + 1);
}

std::string EG4Impl::par_s(const CellInfo *c, const char *k) const
{
    auto it = c->params.find(ctx->id(k));
    return it == c->params.end() ? std::string() : trim_s(it->second.as_string());
}

bool EG4Impl::init_nonzero(const CellInfo *c, const std::string &k) const
{
    auto it = c->params.find(ctx->id(k));
    if (it == c->params.end())
        return false;
    const Property &v = it->second;
    if (v.is_string) {
        std::string t = trim_s(v.as_string());
        size_t q = t.find('\'');
        if (q != std::string::npos) {
            if (q + 2 >= t.size())
                log_error("cell %s: malformed INIT parameter %s='%s' (no digits after the quote)\n", c->name.c_str(ctx),
                          k.c_str(), t.c_str());
            t = t.substr(q + 2); // digits after 16'h / 16'b
        }
        return t.find_first_not_of("0_") != std::string::npos;
    }
    for (auto b : v.as_bits())
        if (b == Property::S1)
            return true;
    return false;
}

void EG4Impl::halves_init()
{
    halves_on = !opt_is("use_stock_halves", "0");
    half_info.clear();
    if (!halves_on)
        return;
    const IdString ms = ctx->id("EG_PHY_MSLICE"), ls = ctx->id("EG_PHY_LSLICE");
    int nl = 0, nf = 0;
    for (auto &cell : ctx->cells) {
        const CellInfo *c = cell.second.get();
        if (!c->type.in(ms, ls))
            continue;
        HalfInfo h;
        std::string mode = par_s(c, "MODE");
        bool bad = mode == "RIPPLE" || mode == "RAMW" || mode == "DPRAM";
        for (auto &p : c->ports) {
            std::string pn = p.first.str(ctx);
            if (p.second.net && (pn.rfind("fci", 0) == 0 || pn.rfind("fco", 0) == 0 || pn.rfind("dpram", 0) == 0))
                bad = true;
        }
        if (!bad) {
            auto pin = [&](const char *b, int k) -> const NetInfo * { return c->getPort(ctx->idf("%s[%d]", b, k)); };
            auto out_used = [&](const char *b, int k) {
                const NetInfo *n = pin(b, k);
                return n && n->users.entries() > 0;
            };
            // fx outputs combine both halves (MSLICE LUT5 / LSLICE LUT6 mux, selected by mi): a used fx keeps the
            // other half's LUTs as a constant-0 input of that mux (decode STA of the first build: b[1] -> fx[0])
            bool msfx = (c->type == ms && !par_s(c, "MSFXMUX").empty()) || out_used("fx", 0) || out_used("fx", 1);
            bool ffany = out_used("q", 0) || out_used("q", 1);
            for (int k = 0; k < 2; k++) {
                bool sd = !par_s(c, ("REG" + std::to_string(k) + "_SD").c_str()).empty();
                bool lu = msfx || sd || out_used("f", k) || out_used("fx", k);
                for (const char *b : {"a", "b", "c", "d", "e"})
                    lu = lu || pin(b, k);
                for (const char *ik : {"INIT_LUT", "INIT_LUTF", "INIT_LUTG"})
                    lu = lu || init_nonzero(c, ik + std::to_string(k));
                if (c->type == ls)
                    lu = lu || !par_s(c, ("LSFMUX" + std::to_string(k)).c_str()).empty() ||
                         !par_s(c, ("LSFXMUX" + std::to_string(k)).c_str()).empty();
                h.lut_free[k] = !lu;
                // mi is the select of the fx mux (an open / constant-1 mi included): no FF sharing there either
                h.ff_free[k] = !msfx && !sd && !out_used("q", k) && !pin("mi", k);
                std::string rs = par_s(c, ("REG" + std::to_string(k) + "_REGSET").c_str());
                if (!rs.empty())
                    h.regset[k] = ctx->id(rs);
                nl += h.lut_free[k];
                nf += h.ff_free[k];
            }
            h.ctrl = ctrl_norm(c, ffany);
            h.ctrl_free = !ffany && !h.ctrl.clk && !h.ctrl.ce && !h.ctrl.sr && par_s(c, "CEMUX").empty() &&
                          par_s(c, "SRMUX").empty() && par_s(c, "SRMODE").empty() && par_s(c, "CLKMUX").empty() &&
                          par_s(c, "DFFMODE").empty();
        }
        half_info[c->name] = h;
    }
    log_info("[halves] %d free LUT halves, %d free FF halves in %d whole-slice cells\n", nl, nf, int(half_info.size()));
}

// may cell c (LUT4 / DFF) use bel z (LUT 2n / FF 2n+1) of the slice held by whole cell w?
bool EG4Impl::half_ok(const CellInfo *w, int z, const CellInfo *c) const
{
    if (pack_db && c && c->type.in(id_LUT5_, id_LUT4G_)) { // [pack] LUTF + LUTG (LUT5) or LUTG of a free LSLICE half
        auto it = half_info.find(w->name);
        int n = z >= 32 ? (z - 32) / 2 : z / 2;
        return halves_on && it != half_info.end() && w->type == ctx->id("EG_PHY_LSLICE") && n >= 4 &&
               it->second.lut_free[n % 2];
    }
    if (!halves_on || !c || !c->type.in(id_LUT4, id_DFF))
        return false;
    auto it = half_info.find(w->name);
    if (it == half_info.end())
        return false;
    const HalfInfo &h = it->second;
    int k = (z / 2) % 2;
    if (c->type == id_LUT4)
        return (z % 2 == 0) && h.lut_free[k];
    if (z % 2 != 1 || !h.ff_free[k])
        return false;
    IdString rs = ctx->id(str_or_default(c->params, ctx->id("REGSET"), "RESET") == "RESET" ? "RESET" : "SET");
    if (h.regset[k] != IdString() && h.regset[k] != rs)
        return false;
    if (h.ctrl_free)
        return true;
    const CtrlSet &a = ff_ctrl.at(c->flat_index), &b = h.ctrl; // a = the DFF, b = the whole cell
    if (halves_damage) // damaged check (-o debug=halves_damage): only the clock compared -> bitgen must refuse
        return a.clk == b.clk;
    return a.clk == b.clk && a.cemode == b.cemode && (a.ce == b.ce || !a.ce) && a.srmode_ == b.srmode_ &&
           (a.sr == b.sr || !a.sr) && a.srmode == b.srmode && a.clkmux == b.clkmux && a.dffmode == b.dffmode;
}

const CellInfo *EG4Impl::ff_at(int x, int y, int n) const
{
    return ctx->getBoundBelCell(ctx->getBelByLocation(Loc(x, y, 2 * n + 1)));
}

const CellInfo *EG4Impl::cell_at(int x, int y, int z) const
{
    BelId b = ctx->getBelByLocation(Loc(x, y, z));
    return b == BelId() ? nullptr : ctx->getBoundBelCell(b);
}

// [halves] the tile clock claimed by whole-slice cell c: true with its clk net when connected; true with an open
// clock (nullptr) when one of its FFs drives a user (that FF is clocked by whatever drives the tile clock); false
// when nothing in the cell is clocked (no clk net, no used FF).
bool EG4Impl::cell_clk(const CellInfo *c, const NetInfo *&clk) const
{
    clk = c->getPort(id_CLK) ? c->getPort(id_CLK) : c->getPort(ctx->id("clk"));
    if (clk)
        return true;
    for (const char *q : {"q[0]", "q[1]"})
        if (const NetInfo *n = c->getPort(ctx->id(q)))
            if (n->users.entries() > 0)
                return true;
    return false;
}

// [halves] the one tile-clock rule (T1R-27, T1R-CLK-OPEN): clk0 feeds slices 0/1 and clk1 slices 2/3 over fixed
// wires (eg4_bitgen.py header "FIXED pips": clk_s*<-clk* have no config bits; FIXED_DST), so all four FFs of a
// slice pair see one clock, the same-slice FF and the pair-slice FF alike. Every clocked element of the pair
// (a DFF cell; a whole cell per cell_clk) must claim the same clock net; an open clock of a clocked element is a
// value of its own (it differs from a connected one: that FF would run on the other element's clock in the
// chip); an element without any clocked part claims nothing and agrees with all. The asker (the whole cell on
// slice s, the DFF on FF ff of slice s) only chooses the pair; the rule is the same for both, and it is
// half_ok's own-slice rule (clk equal unless the whole cell is ctrl_free, i.e. claims nothing).
bool EG4Impl::pair_clock_ok(int x, int y, int s) const
{
    bool any = false;
    const NetInfo *net = nullptr;
    auto agree = [&](const NetInfo *c) {
        if (any && c != net)
            return false;
        any = true;
        net = c;
        return true;
    };
    int first = (s / 2) * 2;
    for (int t = first; t < first + 2; t++) {
        const NetInfo *c = nullptr;
        if (const CellInfo *w = cell_at(x, y, 16 + t))
            if (cell_clk(w, c) && !agree(c))
                return false;
        for (int m = 2 * t; m < 2 * t + 2; m++)
            if (const CellInfo *o = ff_at(x, y, m))
                if (!agree(ff_ctrl.at(o->flat_index).clk))
                    return false;
    }
    return true;
}

// a movable cell must not land on pins (or the shared tile clock) taken by a pre-routed net
bool EG4Impl::wires_free(BelId bel, const CellInfo *ci) const
{
    if (ci->belStrength >= STRENGTH_FIXED || ci->attrs.count(ctx->id("BEL")))
        return true;
    for (auto &p : ci->ports) {
        if (!p.second.net)
            continue;
        WireId w = ctx->getBelPinWire(bel, p.first);
        if (w == WireId())
            continue;
        NetInfo *b = ctx->getBoundWireNet(w);
        if (b && b != p.second.net)
            return false;
        if (p.first == id_CLK) { // clk_s<n> <- clk0/1 of the tile
            Loc l = ctx->getBelLocation(bel);
            WireId cw = ctx->getWireByName(
                    IdStringList::concat(ctx->getBelName(bel)[0], ctx->id((l.z / 2) / 2 < 2 ? "clk0" : "clk1")));
            NetInfo *cb = cw == WireId() ? nullptr : ctx->getBoundWireNet(cw);
            if (cb && cb != p.second.net)
                return false;
        }
    }
    return true;
}

bool EG4Impl::is_dpram(const CellInfo *c) const
{
    return c && c->type == ctx->id("EG_PHY_MSLICE") && str_or_default(c->params, ctx->id("MODE"), "") == "DPRAM";
}

bool EG4Impl::dpram_pair_ok(int x, int y, int s) const
{
    if (s > 1)
        return true;
    const CellInfo *me = cell_at(x, y, 16 + s), *other = cell_at(x, y, 16 + (s ^ 1));
    if (!is_dpram(me) && !is_dpram(other))
        return true;
    if (other && is_dpram(me) != is_dpram(other))
        return false;
    for (int z = 0; z < 8; z++) // LUT/FF bels of MSLICE 0 and 1
        if (cell_at(x, y, z))
            return false;
    return true;
}

// [clk] a wire name (full, or tile-prefixed as '<tile>.<wire>') starting with a global / IO clock network prefix;
// shared by ioclk_reach (placement) and clk_est_init (routing estimate)
bool EG4Impl::clock_net_wire(const std::string &n)
{
    static const char *glob[] = {"gclk", "spine_", "iospine_", "ioclk",  "clkdiv_", "hpspx", "vpspx",  "hspx",   "vpbx",
                                 "vtk",  "iogclk", "gckio",    "gclkio", "vpmx",    "hpmx",  "PLL.G.", "dpclkio"};
    const std::string b = n.substr(n.find('.') == std::string::npos ? 0 : n.find('.') + 1);
    for (auto g : glob)
        if (n.rfind(g, 0) == 0 || b.rfind(g, 0) == 0)
            return true;
    return false;
}

const pool<WireId> &EG4Impl::ioclk_reach(BelId bel) const
{
    auto it = ioclk_reach_cache.find(bel);
    if (it != ioclk_reach_cache.end())
        return it->second;
    auto clock_wire = [&](WireId w) {
        const std::string n = ctx->getWireName(w)[1].str(ctx);
        return n.find("clkswi") != std::string::npos || clock_net_wire(n);
    };
    pool<WireId> &r = ioclk_reach_cache[bel];
    std::vector<WireId> q;
    WireId s = ctx->getBelPinWire(bel, ctx->id("clko"));
    if (s != WireId()) {
        r.insert(s);
        q.push_back(s);
    }
    while (!q.empty()) {
        WireId w = q.back();
        q.pop_back();
        for (PipId p : ctx->getPipsDownhill(w)) {
            WireId d = ctx->getPipDstWire(p);
            if (!r.count(d) && clock_wire(d)) {
                // a truncated set would make site_valid refuse a valid IOCLK site
                if (r.size() >= 50000)
                    log_error("IOCLK reach set of bel %s exceeds the 50000-wire cap\n", ctx->nameOfBel(bel));
                r.insert(d);
                q.push_back(d);
            }
        }
    }
    return r;
}

bool EG4Impl::site_valid(BelId bel) const
{
    const CellInfo *bound = ctx->getBoundBelCell(bel);
    if (!bound)
        return true;
    if (!wires_free(bel, bound))
        return false;
    Loc l = ctx->getBelLocation(bel);
    IdString t = ctx->getBelType(bel);
    // G1 LIFT: a PLL fed by a pad T7 -> GCLK net (REFCLK_10, a0) is valid only at X40Y71 (silicon read)
    if (t == ctx->id("EG_PHY_PLL")) {
        const NetInfo *r = bound->getPort(ctx->id("refclk"));
        return !(r && g1_t7_nets.count(r->name)) || g1_t7_site(l);
    }
    // [clk] FD7-GSA (TD t_p15csbio2: IOCLK at X0Y36/IOCLK1): an IOCLK whose clko cannot reach the IO-register
    // clock mux ([io][sp]clkswi) of a placed sink over the clock network is invalid (gsa placed it on a bank-clock
    // output that does not reach the sink's bank: 'Failed to route arc .. osclkswi2')
    if (t == ctx->id("EG_PHY_IOCLK")) {
        const NetInfo *o = bound->getPort(ctx->id("clko"));
        if (!o)
            return true;
        const pool<WireId> &r = ioclk_reach(bel);
        for (auto &u : o->users) {
            if (u.cell->bel == BelId())
                continue;
            WireId w = ctx->getNetinfoSinkWire(o, u, 0);
            if (w != WireId() && ctx->getWireName(w)[1].str(ctx).find("clkswi") != std::string::npos && !r.count(w))
                return false;
        }
        return true;
    }
    if (t.in(ctx->id("EG_PHY_MSLICE"), ctx->id("EG_PHY_LSLICE"))) {
        int s = l.z - 16;
        for (int z = 4 * s; z < 4 * s + 4; z++) // LUT/FF bels of this slice
            if (const CellInfo *o = cell_at(l.x, l.y, z))
                if (!half_ok(bound, z, o)) // [halves]
                    return false;
        if (pack_db && s >= 2) // [pack] LUTG bels of this slice
            for (int z = 32 + 4 * s; z < 32 + 4 * s + 4; z += 2)
                if (const CellInfo *o = cell_at(l.x, l.y, z))
                    if (!half_ok(bound, z, o))
                        return false;
        if (dpram_check && !dpram_pair_ok(l.x, l.y, s)) // [ch2]
            return false;
        return pair_clock_ok(l.x, l.y, s); // tile clock shared by the slice pair
    }
    if (!pack_monly.empty() && t == id_LUT4 && l.z / 2 >= 4 && pack_monly.count(bound->name)) // [pack] LSLICE pressure
        return false;
    if (pack_db && (t == id_LUT4 || t == id_LUT4G_)) { // [pack] LUT5 (LUTF + LUTG) vs a LUTG cell of the same half
        int n = t == id_LUT4 ? l.z / 2 : (l.z - 32) / 2;
        if (n >= 4) {
            const CellInfo *f = cell_at(l.x, l.y, 2 * n), *g = cell_at(l.x, l.y, 2 * n + 32);
            if (f && g && f->type == id_LUT5_)
                return false;
            if (t == id_LUT4G_)
                if (const CellInfo *w = cell_at(l.x, l.y, 16 + n / 2))
                    if (!half_ok(w, l.z, bound))
                        return false;
        }
    }
    if (t == id_LUT4 || t == id_DFF) {
        if (const CellInfo *w = cell_at(l.x, l.y, 16 + l.z / 4))
            if (!half_ok(w, l.z, bound)) // [halves]
                return false;
        if (dpram_check && l.z / 4 < 2 && dpram_tile(l.x, l.y)) // [ch2]
            return false;
    }
    if (t == ctx->id("EG_PHY_PAD"))
        return !cell_at(l.x, l.y, l.z - 8);
    if (t == id_IOB)
        return !cell_at(l.x, l.y, l.z + 8);
    if (t == ctx->id("EG_PHY_BRAM"))
        return !cell_at(l.x, l.y, l.z + 4);
    if (t == ctx->id("EG_PHY_FIFO"))
        return !cell_at(l.x, l.y, l.z - 4);
    return true;
}

bool EG4Impl::isBelLocationValid(BelId bel, bool explain_invalid) const
{
    if (!site_valid(bel))
        return false;
    if (ctx->getBelType(bel) != id_DFF)
        return true;
    Loc l = ctx->getBelLocation(bel);
    int n = l.z / 2, s = n / 2;
    // flip-flops of one slice share ce/sr and the slice-wide settings; slices 0/1 and 2/3 share the tile clock
    const CellInfo *mine = ff_at(l.x, l.y, n);
    if (!mine)
        return true;
    if (!pair_clock_ok(l.x, l.y, s))
        return false;
    const CellInfo *o = ff_at(l.x, l.y, n ^ 1); // the other DFF of the slice: same control set (normalised)
    return !o || ctrl_eq(ff_ctrl.at(mine->flat_index), ff_ctrl.at(o->flat_index));
}

IdString EG4Impl::getBelBucketForCellType(IdString cell_type) const
{
    return (pack_db && cell_type == id_LUT5_) ? id_LUT4 : cell_type; // [pack] LUT5 cells on LUT4 bels
}

bool EG4Impl::isValidBelForCellType(IdString cell_type, BelId bel) const
{
    if (pack_db && cell_type == id_LUT5_) // [pack] LSLICE halves only (bel pin I4 = e)
        return ctx->getBelType(bel) == id_LUT4 && ctx->getBelLocation(bel).z / 2 >= 4;
    if (ctx->getBelType(bel) != cell_type)
        return false;
    if (cell_type == ctx->id("EG_PHY_MULT18") && dsp_phantom(bel))
        return false;
    return true;
}

// [si] The EG4X20 has 29 DSPs, but TD's tile grid has 8 dsp tiles x 4 MULT18 sites. TD never places on
// MULT18_0 of the dsp tiles at X16Y18 / X16Y36 / X16Y54 (t_dsp30: "29 out of 29"). Silicon (si6b) reads p = all
// ones from X16Y18/MULT18_0 and X16Y36/MULT18_0, so the three sites do not exist.
bool EG4Impl::dsp_phantom(BelId bel) const
{
    Loc l = ctx->getBelLocation(bel);
    if (l.x != 16 || (l.y != 18 && l.y != 36 && l.y != 54))
        return false;
    return ctx->getBelName(bel)[1] == ctx->id("MULT18_0");
}

// [pnr] --placer static (electrostatic placer), config by the [upstream] agent: one logic group, area per tile 1.0
// = 4 slice bels; whole slice cell 0.25, LUT4 0.125, DFF 0.0625; LUT4 / DFF bels have no area of their own (they
// overlap the slice bels). Distance estimate: TD fit 371 + 77 |dx| + 71 |dy|.
void EG4Impl::configurePlacerStatic(PlacerStaticCfg &cfg)
{
    cfg.cell_groups.emplace_back();
    auto &comb = cfg.cell_groups.back();
    comb.name = ctx->id("COMB");
    for (auto t : {"EG_PHY_MSLICE", "EG_PHY_LSLICE"}) {
        comb.bel_area[ctx->id(t)] = StaticRect(1.0f, 0.25f);
        comb.cell_area[ctx->id(t)] = StaticRect(1.0f, 0.25f);
    }
    comb.bel_area[id_LUT4] = StaticRect(0.0f, 0.0f);
    comb.bel_area[id_DFF] = StaticRect(0.0f, 0.0f);
    comb.cell_area[id_LUT4] = StaticRect(1.0f, 0.125f);
    comb.cell_area[id_DFF] = StaticRect(1.0f, 0.0625f);
    if (pack_db) { // [pack]
        comb.cell_area[id_LUT5_] = StaticRect(1.0f, 0.125f);
        comb.bel_area[id_LUT4G_] = StaticRect(0.0f, 0.0f);
        comb.cell_area[id_LUT4G_] = StaticRect(1.0f, 0.0625f);
    }
    comb.spacer_rect = StaticRect(1.0f, 0.125f);
    cfg.logic_groups = 1;
}

// [upstream] HeAP configuration (upstream: ecp5 arch.cc place() / nexus: COMB+FF cell group, placeAllAtOnce;
// xilinx.cc configurePlacerHeap: control-set aware FF legalisation). FD7 (RULES T-UPSTREAM): default gsa (the
// newfpga flow setting since s7_pnr132; uarch default as xilinx sets its own), -o heapcfg= (empty) = none.
// K3-NOTES (fd34n): default gsac = the measured flow config (K3 flip), so the flow passes no
// off-default option (rule 4); legality stays isBelLocationValid + DRC, 'c' only steers legalisation.
void EG4Impl::configurePlacerHeap(PlacerHeapCfg &cfg)
{
    std::string v = opt_str("heapcfg", "gsac");
    if (v.find_first_not_of("gsac") != std::string::npos) // review batch4 9: a typo / unsupported letter fails loudly
        log_error("heapcfg '%s': unknown letter (g s a c)\n", v.c_str());
    if (v.find('g') != std::string::npos) {
        cfg.cellGroups.emplace_back();
        for (auto t : {"LUT4", "DFF"})
            cfg.cellGroups.back().insert(ctx->getBelBucketForCellType(ctx->id(t)));
    }
    if (v.find('s') != std::string::npos) { // whole slices (decoded stock netlists) spread as one group
        cfg.cellGroups.emplace_back();
        for (auto t : {"EG_PHY_MSLICE", "EG_PHY_LSLICE"})
            cfg.cellGroups.back().insert(ctx->getBelBucketForCellType(ctx->id(t)));
    }
    if (v.find('a') != std::string::npos)
        cfg.placeAllAtOnce = true;
    if (v.find('c') != std::string::npos) {
        // one group per slice (FF bels z = 2n+1, slice s = n/2 holds n = 2s, 2s+1); the shared tile clock of a
        // slice pair is left to isBelLocationValid (the API knows one shared set per group)
        cfg.ff_bel_bucket = ctx->getBelBucketForCellType(id_DFF);
        cfg.ff_control_set_groups.assign(4, {});
        for (int s = 0; s < 4; s++)
            for (int n = 2 * s; n < 2 * s + 2; n++)
                cfg.ff_control_set_groups[s].push_back(2 * n + 1);
        cfg.ctrl_set_max_radius = std::vector<int>{18, 15, 12, 9, 6, 3};
        ff_ctrl_id.assign(ctx->cells.size(), -1);
        std::map<std::vector<intptr_t>, int> ids;
        for (auto &cell : ctx->cells) {
            CellInfo *ci = cell.second.get();
            if (ci->type != id_DFF)
                continue;
            const CtrlSet &f = ff_ctrl.at(ci->flat_index); // T1R-DFF-RAW: the normalised set, as ctrl_eq
            std::vector<intptr_t> key{intptr_t(f.clk), intptr_t(f.ce), intptr_t(f.sr),  f.srmode.index,
                                      f.clkmux.index,  f.cemode.index, f.srmode_.index, f.dffmode.index};
            auto it = ids.emplace(key, int(ids.size())).first;
            ff_ctrl_id[ci->flat_index] = it->second;
        }
        log_info("[upstream] HeAP control sets: %d\n", int(ids.size()));
        cfg.get_cell_control_set = [this](Context *, const CellInfo *ci) {
            return ci->type == id_DFF ? ff_ctrl_id.at(ci->flat_index) : -1;
        };
    }
    log_info("[upstream] HeAP config '%s'\n", v.c_str());
}

NEXTPNR_NAMESPACE_END
