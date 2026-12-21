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

// EG4 routing: dedicated clock network rules (PLL reference inputs, clock constraints, re-entry, permutations) and
// router settings

#include "eg4.h"
#include "router2.h"

NEXTPNR_NAMESPACE_BEGIN

// G1 LIFT: the PLL site of the silicon-validated a0 read (TD type pll2; PLL tile X40Y71)
// PLL site geometry, once: the four PLL tiles (G4 review 3: pll0 x0y0, pll1 x0y71, pll2 x40y71, pll3 x40y0) and the
// PLL index of a tile location (tiles of the PLL's neighbourhood map to the nearest corner)
Loc EG4Impl::pll_loc(int k)
{
    static const int px[4] = {0, 0, 40, 40}, py[4] = {0, 71, 71, 0};
    return Loc(px[k], py[k], 0);
}

bool EG4Impl::g1_t7_site(Loc l)
{
    Loc t7 = pll_loc(2);
    return l.x == t7.x && l.y == t7.y;
}

// is a user of net an EG_PHY_PLL placed in tile l (port = that user port, empty IdString = any)
bool EG4Impl::pll_user_in_tile(const NetInfo *net, Loc l, IdString port) const
{
    for (auto &u : net->users)
        if (u.cell->type == ctx->id("EG_PHY_PLL") && (port == IdString() || u.port == port) && u.cell->bel != BelId() &&
            ctx->getBelLocation(u.cell->bel).x == l.x && ctx->getBelLocation(u.cell->bel).y == l.y)
            return true;
    return false;
}

// tile-local name of a pip's destination wire: a pad's clock-function wire <td_tile>.<function> is joined into the
// chip-wide node, whose getWireName is another tile's wire (G4 f92_g4e: gpll pads not seen by name)
std::string EG4Impl::pip_dst_local(PipId p) const
{
    const auto &tt = ctx->chip_info->tile_types[ctx->chip_info->tile_insts[p.tile].type];
    return IdString(tt.wires[tt.pips[p.index].dst_wire].name).str(ctx);
}

// batch 6 review 9: the one pad clock classifier (fix_gpll_single_load before placement, pll_src_init after it):
// the first downhill pip of the pad's source wire into gclkio<s>_<n> -> {s, n}, into gpll<k>_clkin<i> -> {'g', k};
// neither -> {0, -1}
std::pair<char, int> EG4Impl::pad_clock_func(WireId src) const
{
    if (src != WireId())
        for (PipId p : ctx->getPipsDownhill(src)) {
            std::string dn = pip_dst_local(p);
            size_t g = dn.find("gclkio"), q = dn.find("gpll");
            if (g != std::string::npos && g + 8 < dn.size() && dn[g + 7] == '_')
                return {dn[g + 6], atoi(dn.c_str() + g + 8)};
            if (q != std::string::npos && q + 4 < dn.size() && isdigit((unsigned char)dn[q + 4]))
                return {'g', dn[q + 4] - '0'};
        }
    return {0, -1};
}

// 2 = from the own gpll pad (PIO2PLL_8/9, G4), 3 = from refclk_10 (G1),
// 4 = PIO2PLL_0..7 (G1: refused for gclk_pad_nets)
void EG4Impl::pll_src_init()
{
    IdString t_pll = ctx->id("EG_PHY_PLL");
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != t_pll)
            continue;
        const NetInfo *ref = ci->getPort(ctx->id("refclk"));
        const CellInfo *d = ref ? ref->driver.cell : nullptr;
        if (d && d->type.in(id_IOB, ctx->id("EG_PHY_PAD"))) {
            // G4 review 3c: one pad into two PLLs (sides shared or not) has no TD oracle -> refused
            if (pad_ref_nets.count(ref->name))
                log_error("PLL %s: pad reference %s already feeds another PLL: not TD-seen (F92 G4 review 3c)\n",
                          ci->name.c_str(ctx), ref->name.c_str(ctx));
            pad_ref_nets.insert(ref->name);
            auto pf = pad_clock_func(ctx->getNetinfoSourceWire(ref));
            if (pf.first)
                pad_ref_func[ref->name] = pf;
            // G4 review g4b 7: TD refs oracle only gclkio<s>_<n> / gpll<k>_clkin pads into a PLL reference
            if (!pad_ref_func.count(ref->name))
                log_error("PLL %s: pad reference %s has no gclkio / gpll clock function: no TD oracle (F92 G4)\n",
                          ci->name.c_str(ctx), ref->name.c_str(ctx));
            // G1-REF + G1 LIFT: TD a0 classes are TD-only (no silicon read) except pad T7 ->
            // GCLK -> PLL at X40Y71 (g1_t7_nets, pack_gclk); the gpll pad with fabric loads into another PLL / its
            // own at pll2 (g4 REFCLK_10) and the T7 class at any other site are refused
            // batch13 FIX 6: hunk tag [pll_src_init]; the allowed T7 arm prints its placed BEL (POS grep)
            if (ci->bel != BelId() && pll_ref_a0_at(ctx->getBelLocation(ci->bel), ref)) {
                if (!(g1_t7_nets.count(ref->name) && g1_t7_site(ctx->getBelLocation(ci->bel))))
                    log_error("PLL %s on %s: [pll_src_init] pad reference %s needs REFCLK_10 (a0): TD-only, no "
                              "silicon read (confounded; validated only pad T7 into X40Y71)\n",
                              ci->name.c_str(ctx), ctx->nameOfBel(ci->bel), ref->name.c_str(ctx));
                log_info("PLL %s on %s: pad reference %s REFCLK_10 (a0) = G1 LIFT T7 arm\n", ci->name.c_str(ctx),
                         ctx->nameOfBel(ci->bel), ref->name.c_str(ctx));
            }
        }
        const NetInfo *fb = ci->getPort(ctx->id("fbclk"));
        // a tied fbclk ($PACKER_GND) = internal feedback (G5 oracle fb_c0int), no feedback net;
        // with an external FEEDBK_PATH it has no TD oracle -> refused
        // s7_m1b: pack_constants (before this) turns a VCC tie into a $eg4_const1_* LUT4 net (no VCC in the fabric)
        bool fb_gen1 = fb && fb->driver.cell && fb->driver.cell->type == id_LUT4 &&
                       fb->driver.cell->name.str(ctx).rfind("$eg4_const1_", 0) == 0;
        bool fb_const =
                fb && fb->driver.cell &&
                (fb->constant_value != IdString() || fb_gen1 || fb->driver.cell->type.in(id_GND, id_VCC, id_GND_DRV));
        std::string fb_path = par_s(ci, "FEEDBK_PATH");
        if (fb_path.empty())
            fb_path = "VCO_PHASE_0"; // batch 6 review 10: primitive default (eg4_cells_bb.v, bitgen)
        // review batch4 10: TD-seen tie = GND with CLKC0_INT (fb_c0int) / VCO_PHASE_0 (bitgen PLL_FB_INT_ARCS);
        // any other path or a VCC tie is refused here instead of at bitgen
        bool fb_vcc = fb_const && (fb->constant_value == id_VCC || fb->driver.cell->type == id_VCC || fb_gen1);
        if (fb_const && (fb_vcc || (fb_path != "CLKC0_INT" && fb_path != "VCO_PHASE_0")))
            log_error("PLL %s: FEEDBK_PATH %s with fbclk tied to %s: not TD-seen (F92 G5)\n", ci->name.c_str(ctx),
                      fb_path.c_str(), fb_vcc ? "VCC" : "a constant");
        // (s7_pnr72 bitgen 'CLKC0_INT with fbclk connected'): TD leaves the tied fbclk open -> no GND route
        if (fb_const) {
            log_info("PLL %s: tied fbclk %s left open (internal feedback %s)\n", ci->name.c_str(ctx),
                     fb->name.c_str(ctx), fb_path.c_str());
            ci->disconnectPort(ctx->id("fbclk"));
            fb = nullptr;
        }
        if (fb && fb->driver.cell && !fb_const) {
            // F92 G5: TD oracles g5_fb_c<k>ext (FEEDBK_PATH CLKC<k>_EXT, all 4 sites): feedback = any own clkc[k]
            // review 2026-11-17-g5 2: FEEDBK_PATH must name the wired output (sim model / catalogue follow the param)
            std::string own;
            for (auto &p : ci->ports) {
                std::string pn = p.first.str(ctx);
                if (p.second.type == PORT_OUT && p.second.net == fb && pn.size() == 7 && pn.compare(0, 5, "clkc[") == 0)
                    own = pn.substr(5, 1);
            }
            if (own.empty())
                log_error("PLL %s: feedback clock %s is not one of its own clkc[0..4]: not TD-seen (F92 G2/G5)\n",
                          ci->name.c_str(ctx), fb->name.c_str(ctx));
            if (fb_path != "CLKC" + own + "_EXT")
                log_error("PLL %s: fbclk = clkc[%s] but FEEDBK_PATH %s (needs CLKC%s_EXT, F92 G5)\n",
                          ci->name.c_str(ctx), own.c_str(), fb_path.c_str(), own.c_str());
        }
    }
    IdString t_ref = ctx->id("PLLREF"), w_r11 = ctx->id("PLL.refclk_11"), w_r10 = ctx->id("PLL.refclk_10");
    IdString w_pio8 = ctx->id("PLL.G.pio2pll8"), w_pio9 = ctx->id("PLL.G.pio2pll9");
    pllref_kind.assign(ctx->chip_info->tile_types.ssize(), {});
    for (int t = 0; t < ctx->chip_info->tile_types.ssize(); t++) {
        const auto &tt = ctx->chip_info->tile_types[t];
        for (int i = 0; i < tt.pips.ssize(); i++) {
            const auto &pd = tt.pips[i];
            if (IdString(pd.type) != t_ref)
                continue;
            IdString sw(tt.wires[pd.src_wire].name);
            int8_t kind = sw == w_r11                                  ? 1
                          : (sw == w_pio8 || sw == w_pio9)             ? 2
                          : sw == w_r10                                ? 3
                          : sw.str(ctx).rfind("PLL.G.pio2pll", 0) == 0 ? 4
                                                                       : 0;
            if (!kind)
                continue;
            pllref_kind[t].resize(tt.pips.ssize(), 0);
            pllref_kind[t][i] = kind;
        }
    }
    log_info("F92 PLL sources: %d pad reference nets\n", int(pad_ref_nets.size()));
}

bool EG4Impl::pll_ref_refused(PipId pip, const NetInfo *net) const
{
    if (pllref_kind.empty())
        return false; // before preRoute (pll_src_init)
    const auto &k = pllref_kind[ctx->chip_info->tile_insts[pip.tile].type];
    if (k.empty() || !k[pip.index])
        return false;
    // G4 (TD refs f92_refs): a gpll<k>_clkin pad reaches its PLL over PIO2PLL_8/9 only as the pad's single
    // load (g4p); with fabric loads TD routes it over REFCLK_11 / REFCLK_10 instead (g4 own-site runs:
    // 6 REFCLK_11 + 2 REFCLK_10)
    if (k[pip.index] == 2)
        return net->users.entries() > 1;
    if (k[pip.index] == 3) // G1 LIFT: a0 only for pad T7 -> GCLK -> PLL at X40Y71 (TD class pll_ref_a0)
        return !(g1_t7_nets.count(net->name) && g1_t7_site(ctx->getPipLocation(pip)) && pll_ref_a0(pip, net));
    if (k[pip.index] == 4) // G1: a gclkio pad with an explicit GCLK never takes PIO2PLL (g1g 128/128)
        return gclk_pad_nets.count(net->name) > 0;
    if (!pad_ref_nets.count(net->name))
        return false;
    auto f = pad_ref_func.find(net->name);
    if (f == pad_ref_func.end())
        return true; // pll_src_init refuses such a design; never route it
    // G4 review 3 + 2 (TD refs f92_refs, f92_g4y71_scan.py, same rule at every site): PIO2PLL sides pll0 (x0y0)
    // b l, pll1 (x0y71) l t, pll2 (x40y71) t r, pll3 (x40y0) r b
    Loc l = ctx->getPipLocation(pip);
    int pll = pll_index(l);
    static const char *const sides[4] = {"bl", "lt", "tr", "rb"};
    if (f->second.first == 'g') // 3b: a gpll pad into a foreign PLL: TD_ERROR (single load) / REFCLK_10 (with
        return f->second.second != pll || net->users.entries() == 1 || // loads); own single load = PIO2PLL_8/9;
               pll == 2; // own with loads: REFCLK_11 over LOCALn, at pll2 REFCLK_10 (a0, G1)
    if (gclk_pad_nets.count(net->name))
        return true; // G1: a gclkio pad with an explicit GCLK takes a0 (g1g 128/128, every site)
    // 3a: a gclk pad on the PLL's own PIO2PLL sides: TD 16/16 PIO2PLL per site, never refclk_11; off the sides
    // TD 16/16 per site REFCLK_11 with CLK0 <- GCLKn (review 2)
    return strchr(sides[pll], f->second.first) != nullptr;
}

bool EG4Impl::pll_ref_a0_at(Loc l, const NetInfo *net) const
{
    if (!pad_ref_nets.count(net->name))
        return false;
    auto f = pad_ref_func.find(net->name);
    if (f == pad_ref_func.end())
        return false;
    if (f->second.first != 'g')
        return gclk_pad_nets.count(net->name) > 0;
    int pll = pll_index(l);
    return net->users.entries() > 1 && (f->second.second != pll || pll == 2);
}

// F92 G1 (s7_g1rtl1 g1g_A10_x0y71: ours CLK0 <- GCLK6 + A0 <- E1END1, TD A0 <- W6MID6 and no CLK0 term): a net
// that enters a PLL over a0 takes no clk0/1 pip at that PLL's tile. True for pips in the tile of a PLL whose
// refclk is this net and that takes a0 there (pll_ref_a0).
bool EG4Impl::a0_ref_at_tile(PipId pip, const NetInfo *net) const
{
    if (!pad_ref_nets.count(net->name))
        return false;
    Loc l = ctx->getPipLocation(pip);
    return pll_user_in_tile(net, l, ctx->id("refclk")) && pll_ref_a0(pip, net);
}

// F92 G1 FIX 1 (review batch3 1/3, s7_g1rtl2: 96/208 a0 routes left a global at the neighbour tile, e.g. X0Y70
// clk1 -> w1beg1 -> n2beg6 -> X0Y71 a0): TD reaches a0 from <pad>.di over the fabric only, so a net that enters a
// placed PLL over a0 takes no clk0/1 -> fabric exit anywhere (clk_exit pips).
bool EG4Impl::a0_ref_net(const NetInfo *net) const
{
    if (!pad_ref_nets.count(net->name))
        return false;
    for (auto &u : net->users)
        if (u.cell->type == ctx->id("EG_PHY_PLL") && u.port == ctx->id("refclk") && u.cell->bel != BelId() &&
            pll_ref_a0_at(ctx->getBelLocation(u.cell->bel), net))
            return true;
    return false;
}

// G4 (TD refs, f92_gpll_scan.py): an own gpll<k>_clkin pad with fabric loads reaches PLL k's refclk_11 over the
// fabric into clk0 at the PLL tile (TD g4 own: REFCLK_11 runs CLK0 <- LOCALn 6/6), never CLK0 <- GCLKn (review g4b
// 1: the net is on a global for its loads). True for clk0 pips of the tile of a PLL user of the net placed on site k.
bool EG4Impl::own_gpll_fabric_ref(PipId pip, const NetInfo *net) const
{
    auto f = pad_ref_func.find(net->name);
    if (f == pad_ref_func.end() || f->second.first != 'g' || net->users.entries() < 2)
        return false;
    Loc l = ctx->getPipLocation(pip);
    int k = f->second.second;
    if (k < 0 || k > 3 || l.x != pll_loc(k).x || l.y != pll_loc(k).y)
        return false;
    return pll_user_in_tile(net, l); // review g4b 8: only where the net's PLL sits
}

void EG4Impl::clk_dedicated_init()
{
    // [pnr] default ON since 2026-11-09 ([c34] t_io: hsp12-15 through 10 s6 hops into gclk_ctmux pibclkt0 =
    // 1.78 ns skew where the pad has a dedicated path); -o clk_dedicated=0 = router's choice (old default)
    if (opt_is("clk_dedicated", "0"))
        return;
    for (int t = 0; t < ctx->chip_info->tile_types.ssize(); t++)
        for (auto &w : ctx->chip_info->tile_types[t].wires) {
            const std::string &n = IdString(w.name).str(ctx);
            size_t dot = n.find('.');
            if (dot != std::string::npos && n.compare(dot + 1, 6, "pibclk") == 0 &&
                (n.rfind("gclk_premux", 0) == 0 || n.rfind("gclk_ctmux", 0) == 0 || n.rfind("gclk_csb", 0) == 0))
                w_pibclk_entry.insert(IdString(w.name));
        }
    int n_pll = 0;
    for (auto nn : clock_nets) {
        NetInfo *ni = ctx->nets.at(nn).get();
        // R11-PLLX40Y0 (TD oracle t_r11c4_x40y0): a PLL output with a premux input of its own
        // (pll<k>clk<n> -> vpmx* / hpmx*) enters the global network there as TD does; its fabric entries are
        // refused, so a premux taken by another PLL output is negotiated (clkc_4 has only VPMX0/7, clkc_0 all 8)
        // (routed chain: PLL.clkc_<n> -> PLL.G.clkc<n> -> gclk_premux pll<k>_clkc<n> -> pll0clk<n> -> vpmx*, s7_pnr197
        // s6)
        if (ni->driver.cell && ni->driver.cell->type == ctx->id("EG_PHY_PLL")) {
            std::vector<WireId> front, next;
            if (ctx->getNetinfoSourceWire(ni) != WireId())
                front.push_back(ctx->getNetinfoSourceWire(ni));
            bool own_premux = false;
            for (int hop = 0; hop < 4 && !own_premux && !front.empty(); hop++, front.swap(next), next.clear())
                for (WireId w : front)
                    for (PipId p : ctx->getPipsDownhill(w)) {
                        std::string d = pip_dst_local(p);
                        if (d.rfind("gclk_premux", 0) == 0 &&
                            (d.find(".vpmx") != std::string::npos || d.find(".hpmx") != std::string::npos))
                            own_premux = true;
                        else if (d.rfind("PLL.G.", 0) == 0 || d.rfind("gclk_premux", 0) == 0)
                            next.push_back(ctx->getPipDstWire(p));
                    }
            if (own_premux) {
                dedicated_clk_nets.insert(nn);
                n_pll++;
            }
            continue;
        }
        if (!ni->driver.cell || !ni->driver.cell->type.in(id_IOB, ctx->id("EG_PHY_PAD")))
            continue;
        WireId src = ctx->getNetinfoSourceWire(ni);
        if (src == WireId())
            continue;
        for (PipId p : ctx->getPipsDownhill(src)) {
            std::string d = pip_dst_local(p); // G4 f92_g4e: not the joined node's name
            size_t dot = d.find('.');
            std::string b = dot == std::string::npos ? d : d.substr(dot + 1);
            // gpll<k>_clkin is no premux path into the global network (only PIO2PLL_8/9): a gpll pad clock
            // keeps the fabric entries (TD g4_B14_x0y0; was inert before by the joined-node name, G4 f92_g4g)
            if (b.rfind("gclkio", 0) == 0 || b.rfind("dpclkio", 0) == 0) {
                dedicated_clk_nets.insert(nn);
                break;
            }
        }
    }
    log_info(
            "clk_dedicated: %d pad clocks + %d PLL outputs on their dedicated premux path (%d fabric entries refused)\n",
            int(dedicated_clk_nets.size()) - n_pll, n_pll, int(w_pibclk_entry.size()));
}

// [clk] [td] input-file token: the whole token must be a decimal integer, else log_error with file and line
int EG4Impl::parse_int_tok(const std::string &fn, int lineno, const std::string &tok)
{
    size_t used = 0;
    int v = 0;
    try {
        v = std::stoi(tok, &used);
    } catch (const std::exception &) {
        used = 0;
    }
    if (tok.empty() || used != tok.size())
        log_error("%s:%d: '%s' is not an integer\n", fn.c_str(), lineno, tok.c_str());
    return v;
}

int EG4Impl::trailing_index(const std::string &b, const char *pre, size_t &end)
{
    size_t n = strlen(pre);
    if (b.compare(0, n, pre) != 0)
        return -1;
    size_t i = n;
    while (i < b.size() && isdigit((unsigned char)b[i]))
        i++;
    if (i == n)
        return -1;
    end = i;
    return atoi(b.c_str() + n);
}

std::string EG4Impl::wire_base(const std::string &n)
{
    size_t d = n.rfind('.');
    return d == std::string::npos ? n : n.substr(d + 1);
}

int EG4Impl::track_of(const std::string &b)
{
    size_t e;
    int k;
    if ((k = trailing_index(b, "gclk", e)) >= 0 && e == b.size())
        return k;
    if ((k = trailing_index(b, "hpspx", e)) >= 0 && e == b.size())
        return k;
    for (const char *pre : {"hspx", "vpbx", "hsp", "iovpbx"})
        if ((k = trailing_index(b, pre, e)) >= 0 && e + 1 >= b.size())
            return k;
    if ((k = trailing_index(b, "iogclk", e)) >= 0 && e == b.size())
        return k;
    return -1;
}

bool EG4Impl::clk_cons_ok(PipId pip, const NetInfo *net) const
{
    auto it = clk_cons.find(net->name);
    if (it == clk_cons.end())
        return true;
    const ClkCons &c = it->second;
    const auto &td = chip_tile_info(ctx->chip_info, pip.tile);
    const auto &pd = td.pips[pip.index];
    std::string d = wire_base(IdString(td.wires[pd.dst_wire].name).str(ctx));
    std::string sr = wire_base(IdString(td.wires[pd.src_wire].name).str(ctx));
    if (!c.tracks.empty()) {
        int kd = track_of(d), ks = track_of(sr);
        if ((kd >= 0 && !c.tracks.count(kd)) || (ks >= 0 && !c.tracks.count(ks)))
            return false;
    }
    size_t e;
    if ((!c.vtks.empty() || c.pibclk) && trailing_index(d, "hpspx", e) >= 0) {
        int v = trailing_index(sr, "vtk", e);
        if (v >= 0 ? !c.vtks.count(v) : !(c.pibclk && sr.rfind("pibclk", 0) == 0))
            return false;
    }
    if (!c.iolclk.empty() && d.find("clkswi") != std::string::npos) {
        std::string kind = sr.rfind("iogclk", 0) == 0    ? "iogclk"
                           : sr.rfind("ioclkbk", 0) == 0 ? "ioclkbk"
                           : sr.rfind("clk", 0) == 0     ? "tileclk"
                                                         : "other";
        if (kind != c.iolclk)
            return false;
    }
    return true;
}

void EG4Impl::clk_cons_init()
{
    if (!opt_has("clk_constraints"))
        return;
    std::string fn = opt_str("clk_constraints", "");
    std::ifstream in(fn);
    if (!in)
        log_error("cannot open clock constraints %s\n", fn.c_str());
    dict<WireId, IdString> by_src;
    for (auto &n : ctx->nets) {
        WireId w = ctx->getNetinfoSourceWire(n.second.get());
        if (w != WireId())
            by_src[w] = n.first;
    }
    std::string line;
    int k = 0, lineno = 0;
    std::vector<std::string> missing;
    while (std::getline(in, line)) {
        lineno++;
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        std::istringstream ls(line);
        std::string kw, name, what, val;
        if (!(ls >> kw) || kw[0] == '#')
            continue; // blank line / comment
        if (kw != "net")
            log_error("%s:%d: unknown keyword '%s' (expected 'net')\n", fn.c_str(), lineno, kw.c_str());
        if (!(ls >> name >> what >> val))
            log_error("%s:%d: short line, expected 'net <name|src:wire> gclk|vtk|iolclk <value>'\n", fn.c_str(),
                      lineno);
        if (what != "gclk" && what != "vtk" && what != "iolclk")
            log_error("%s:%d: unknown constraint kind '%s' (expected gclk, vtk or iolclk)\n", fn.c_str(), lineno,
                      what.c_str());
        // parse the value before the net lookup: a malformed line fails even for a net that is not in this design
        ClkCons parsed;
        std::istringstream vs(val);
        std::string tok;
        if (what == "iolclk") {
            if (val != "tileclk" && val != "iogclk" && val != "ioclkbk" && val != "other")
                log_error("%s:%d: unknown iolclk kind '%s' (expected tileclk, iogclk, ioclkbk or other)\n", fn.c_str(),
                          lineno, val.c_str());
            parsed.iolclk = val;
        } else
            while (std::getline(vs, tok, ',')) {
                if (what == "vtk" && tok == "pibclk")
                    parsed.pibclk = true;
                else if (what == "gclk")
                    parsed.tracks.insert(parse_int_tok(fn, lineno, tok));
                else
                    parsed.vtks.insert(parse_int_tok(fn, lineno, tok));
            }
        IdString nn;
        if (name.rfind("src:", 0) == 0) {
            WireId w = ctx->getWireByName(IdStringList::parse(ctx, name.substr(4)));
            if (by_src.count(w))
                nn = by_src.at(w);
        } else if (ctx->nets.count(ctx->id(name)))
            nn = ctx->id(name);
        if (nn == IdString()) {
            missing.push_back(name);
            log_info("clock constraints %s:%d: net %s not found in this design\n", fn.c_str(), lineno, name.c_str());
            continue;
        }
        ClkCons &c = clk_cons[nn];
        c.tracks.insert(parsed.tracks.begin(), parsed.tracks.end());
        c.vtks.insert(parsed.vtks.begin(), parsed.vtks.end());
        c.pibclk = c.pibclk || parsed.pibclk;
        if (!parsed.iolclk.empty())
            c.iolclk = parsed.iolclk;
        k++;
    }
    log_info("clock constraints: %d lines for %d nets from %s (%d nets not found)\n", k, int(clk_cons.size()),
             fn.c_str(), int(missing.size()));
}

void EG4Impl::padclk_thru_init()
{
    padclk_thru_on = opt_has("pad_clk");
    if (!padclk_thru_on)
        return;
    IdString c0 = ctx->id("clk0"), c1 = ctx->id("clk1"), t_iob = ctx->id("IOB");
    padclk_thru.assign(ctx->chip_info->tile_types.ssize(), {});
    int n = 0;
    for (int t = 0; t < ctx->chip_info->tile_types.ssize(); t++) {
        const auto &tt = ctx->chip_info->tile_types[t];
        bool io = false;
        for (const auto &bd : tt.bels)
            if (IdString(bd.bel_type) == t_iob)
                io = true;
        if (!io)
            continue;
        auto &v = padclk_thru[t];
        v.assign(tt.pips.ssize(), 0);
        for (int i = 0; i < tt.pips.ssize(); i++) {
            const auto &pd = tt.pips[i];
            IdString s(tt.wires[pd.src_wire].name);
            if ((s == c0 || s == c1) &&
                IdString(tt.wires[pd.dst_wire].name).str(ctx).find("clkswi") == std::string::npos) {
                v[i] = 1;
                n++;
            }
        }
    }
    log_info("pad_clk: %d IO-tile pips out of clk0 / clk1 blocked as route-throughs\n", n);
}

void EG4Impl::clk_exit_init()
{
    clk_exit_on = !opt_is("clk_reentry", "1");
    if (!clk_exit_on)
        return;
    IdString c0 = ctx->id("clk0"), c1 = ctx->id("clk1");
    clk_exit.assign(ctx->chip_info->tile_types.ssize(), {});
    int n = 0;
    for (int t = 0; t < ctx->chip_info->tile_types.ssize(); t++) {
        const auto &tt = ctx->chip_info->tile_types[t];
        auto &v = clk_exit[t];
        for (int i = 0; i < tt.pips.ssize(); i++) {
            const auto &pd = tt.pips[i];
            IdString sw(tt.wires[pd.src_wire].name);
            if (sw != c0 && sw != c1)
                continue;
            const std::string &d = IdString(tt.wires[pd.dst_wire].name).str(ctx);
            if (d.rfind("clk_s", 0) == 0 || d.find("clkswi") != std::string::npos)
                continue;
            if (v.empty())
                v.assign(tt.pips.ssize(), 0);
            v[i] = 1;
            n++;
        }
    }
    log_info("[pnr] clock exits: %d tile-type pips clk0 / clk1 -> fabric refused for fabric-driven nets\n", n);
}

void EG4Impl::clk_reentry_init()
{
    if (!clk_exit_on)
        return;
    reentry_tile.assign(ctx->chip_info->tile_insts.ssize(), 0);
    for (int t = 0; t < ctx->chip_info->tile_insts.ssize(); t++) {
        const auto &tt = chip_tile_info(ctx->chip_info, t);
        for (int i = 0; i < tt.wires.ssize(); i++) {
            const std::string &n = IdString(tt.wires[i].name).str(ctx);
            size_t dot = n.find('.');
            if (dot == std::string::npos || n.compare(dot + 1, 6, "pibclk") != 0 ||
                !(n.rfind("gclk_premux", 0) == 0 || n.rfind("gclk_ctmux", 0) == 0))
                continue;
            for (PipId p : ctx->getPipsUphill(ctx->normalise_wire(t, i))) {
                const auto &pt = chip_tile_info(ctx->chip_info, p.tile);
                const std::string &s = IdString(pt.wires[pt.pips[p.index].src_wire].name).str(ctx);
                const std::string &d = IdString(pt.wires[pt.pips[p.index].dst_wire].name).str(ctx);
                if (d != "clk0" && d != "clk1")
                    continue;
                if (s.rfind("gclk", 0) == 0 && s.find('.') == std::string::npos) {
                    reentry_pips.insert(p);
                    reentry_tile[p.tile] = 1;
                } else if (s.rfind("local", 0) == 0) {
                    entry_local_pips.insert(p); // fabric -> clk0/1 = pibclk: the entry itself (si11 k9 works)
                }
            }
        }
    }
    log_info("[pnr2] clock re-entry: %d pips gclk -> clk0/1 of a pibclk node refused (unless a sink is in that tile), "
             "%d fabric entries local -> clk0/1 of such a node allowed for clock nets\n",
             int(reentry_pips.size()), int(entry_local_pips.size()));
}

bool EG4Impl::reentry_refused(PipId pip, const NetInfo *net) const
{
    if (reentry_tile.empty() || !reentry_tile[pip.tile] || !reentry_pips.count(pip))
        return false;
    for (auto &u : net->users)
        if (u.cell && u.cell->bel != BelId() && u.cell->bel.tile == pip.tile)
            return false;
    return true;
}

bool EG4Impl::fabric_driven(const NetInfo *net) const
{
    // driver in the logic fabric (slice / LUT / FF / block RAM / DSP outputs); clock buffers, pads, PLLs and
    // constants are not (smoke t_cov / t_regset / t_bram2: a GCLK-buffer net reaches its data loads only via clk0/1)
    const CellInfo *d = net->driver.cell;
    return d && d->type.in(id_LUT4, id_DFF, ctx->id("EG_PHY_MSLICE"), ctx->id("EG_PHY_LSLICE"), ctx->id("EG_PHY_BRAM"),
                           ctx->id("EG_PHY_BRAM32K"), ctx->id("EG_PHY_FIFO"), ctx->id("EG_PHY_MULT18"));
}

void EG4Impl::perm_init()
{
    IdString t_perm = ctx->id("PERM");
    perm_kind.assign(ctx->chip_info->tile_types.ssize(), {});
    for (int t = 0; t < ctx->chip_info->tile_types.ssize(); t++) {
        const auto &tt = ctx->chip_info->tile_types[t];
        auto &v = perm_kind[t];
        v.assign(tt.pips.ssize(), 0);
        for (int i = 0; i < tt.pips.ssize(); i++) {
            const auto &pd = tt.pips[i];
            if (IdString(pd.type) != t_perm)
                continue;
            const std::string &d = IdString(tt.wires[pd.dst_wire].name).str(ctx);  // lp_<l><n>
            const std::string &sr = IdString(tt.wires[pd.src_wire].name).str(ctx); // <p><n>
            v[i] = d[3] == sr[0] ? 1 : 2 + (d[4] - '0');
            perm_db = true;
        }
    }
    perm_ok.assign(size_t(ctx->chip_info->tile_insts.ssize()) * 8, 1);
    if (!perm_db)
        return;
    int blocked = 0;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->bel == BelId() || !ci->type.in(ctx->id("EG_PHY_MSLICE"), ctx->id("EG_PHY_LSLICE")))
            continue;
        std::string mode = str_or_default(ci->params, ctx->id("MODE"), "LOGIC");
        bool carry = false;
        for (auto &p : ci->ports)
            if (p.second.net && (p.first.str(ctx).rfind("fci", 0) == 0 || p.first.str(ctx).rfind("fco", 0) == 0))
                carry = true;
        if (mode == "LOGIC" && !carry)
            continue;
        int s = ctx->getBelLocation(ci->bel).z - 16;
        perm_ok[size_t(ci->bel.tile) * 8 + 2 * s] = perm_ok[size_t(ci->bel.tile) * 8 + 2 * s + 1] = 0;
        blocked++;
    }
    log_info("LUT input permutation: on (%d slices fixed to identity: RIPPLE / DPRAM / RAMW / carry)\n", blocked);
}

bool EG4Impl::checkPipAvailForNet(PipId pip, const NetInfo *net) const
{
    if (perm_db) { // [route]
        int8_t k = perm_kind[ctx->chip_info->tile_insts[pip.tile].type][pip.index];
        if (k >= 2 && !perm_ok[size_t(pip.tile) * 8 + (k - 2)])
            return false;
    }
    if (padclk_thru_on) { // [route]
        const auto &pt = padclk_thru[ctx->chip_info->tile_insts[pip.tile].type];
        if (!pt.empty() && pt[pip.index])
            return false;
    }
    if (clk_exit_on && net) { // [pnr] no global -> clk0/1 -> fabric for fabric-driven nets (re-entry, si13)
        const auto &ce = clk_exit[ctx->chip_info->tile_insts[pip.tile].type];
        if (!ce.empty() && ce[pip.index] && fabric_driven(net) && clock_nets.count(net->name))
            return false;
        if (!ce.empty() && ce[pip.index] && a0_ref_net(net)) // [clk] F92 G1 FIX 1
            return false;
        if (clock_nets.count(net->name) && reentry_refused(pip, net)) // [pnr2] clock nets (data: smoke t_cov
            return false;                                             // pib CEMUX terms change)
    }
    if (net && pll_ref_refused(pip, net)) // [clk] F92 G2 (G1: refclk_10 refused for every net outside its classes)
        return false;
    if (net && !clk_cons.empty() && !clk_cons_ok(pip, net)) // [clk]
        return false;
    if (!net)
        return true;
    const auto &td = chip_tile_info(ctx->chip_info, pip.tile);
    const auto &pd = td.pips[pip.index];
    IdString dst(td.wires[pd.dst_wire].name);
    if ((dst == w_clk0 || dst == w_clk1) && a0_ref_at_tile(pip, net)) // [clk] F92 G1: TD g1g A0 from the fabric,
        return false;                                                 // never clk0/1 at the PLL tile
    if (!clock_nets.count(net->name))
        return true;
    if (dedicated_clk_nets.count(net->name) && w_pibclk_entry.count(IdString(td.wires[pd.src_wire].name))) // [clk]
        return false;
    if (dst != w_clk0 && dst != w_clk1)
        return true;
    if (entry_local_pips.count(pip)) // [pnr2] fabric entry into a premux / centre-mux pibclk node
        return true;
    if (dst == w_clk0 && own_gpll_fabric_ref(pip, net)) // [clk] F92 G4: CLK0 <- LOCALn only (review g4b 1)
        return w_local.count(IdString(td.wires[pd.src_wire].name)) > 0;
    return !w_local.count(IdString(td.wires[pd.src_wire].name));
}

// [route] -o router2_set=name=value,... -> ctx->settings["router2/<name>"] (read by Router2Cfg after preRoute)
void EG4Impl::route_settings()
{
    // [route] default hard caps so a stalled router fails instead of running forever (override with
    // -o router2_set=maxIter=N,maxTime=S; 0 = none)
    if (!ctx->settings.count(ctx->id("router2/maxIter")))
        ctx->settings[ctx->id("router2/maxIter")] = std::string("1000");
    if (!ctx->settings.count(ctx->id("router2/maxTime")))
        ctx->settings[ctx->id("router2/maxTime")] = std::string("3600");
    if (!opt_has("router2_set"))
        return;
    std::stringstream ss(opt_str("router2_set", ""));
    std::string kv;
    while (std::getline(ss, kv, ',')) {
        auto eq = kv.find('=');
        if (eq == std::string::npos)
            log_error("router2_set: '%s' is not name=value\n", kv.c_str());
        ctx->settings[ctx->id("router2/" + kv.substr(0, eq))] = kv.substr(eq + 1);
        log_info("router2/%s = %s\n", kv.substr(0, eq).c_str(), kv.substr(eq + 1).c_str());
    }
}

// [route] The EG4 routing graph has many zero-delay pips (switch-box hops without a timing class), so with the
// default base cost a critical net sees almost no cost difference between a short and a long detour and keeps
// fighting for the same congested wires. As in the ecp5 arch (937c770), every wire costs an extra
// M * delayEpsilon * crit_weight; M = router2/critEpsMult (default 40, 0 = upstream cost). Measured with
// timing-driven rip-up on a congested design (endpoints failing that the vendor router meets): M = 0 -> 81,
// 5 -> 39, 20 -> 14, 40 -> 11, 80 -> 12.
void EG4Impl::configureRouter2(Router2Cfg &cfg)
{
    const float eps_cost = ctx->getDelayNS(ctx->getDelayEpsilon()) * ctx->setting<float>("router2/critEpsMult", 40.0f);
    if (eps_cost <= 0)
        return;
    cfg.get_base_cost = [eps_cost](Context *ctx, WireId wire, PipId pip, float crit_weight) {
        return default_base_cost(ctx, wire, pip, crit_weight) + eps_cost * crit_weight;
    };
}

void EG4Impl::preRoute()
{
    route_settings();   // [route]
    perm_init();        // [route]
    padclk_thru_init(); // [route]
    clk_exit_init();    // [pnr]
    clk_reentry_init(); // [pnr2]
    clk_est_init();     // [route]
    est_init();         // [upstream]
    w_clk0 = ctx->id("clk0");
    w_clk1 = ctx->id("clk1");
    for (int i = 0; i < 8; i++)
        w_local.insert(ctx->idf("local%d", i));
    int k = 0;
    for (auto &net : ctx->nets) {
        NetInfo *ni = net.second.get();
        int nclk = 0;
        bool bram32k_clk = false; // [pnr]
        bool pll_ref = false;     // [clk] F92 G1 FIX 4
        for (auto &u : ni->users) {
            std::string p = u.port.str(ctx);
            if (pad_clk_cells.count(u.cell->name) && p == "clk")
                continue; // [route] stub on an unregistered pad (-o pad_clk): not a clock load
            if (p == "CLK" || p == "clk" || p == "clka" || p == "clkb" || p == "clkr" || p == "clkw" || p == "isclk" ||
                p == "osclk" || p == "ipclk" || p == "opclk")
                nclk++;
            else if ((p == "refclk" || p == "fbclk") && u.cell->type == ctx->id("EG_PHY_PLL")) {
                nclk++; // [clk] F92 G2: PLL reference / feedback = clock loads (no fabric route)
                pll_ref |= p == "refclk";
            }
            // [pnr] an EMB32K clka / clkb must be fed from the global network (silicon si8 / si10 vs si11: by
            // local routing clk0/1 <- local* writes and OUTREG clock but the read latch never loads); a clock
            // net never takes that fabric entry (checkPipAvailForNet). DRC R9 in eg4_drc.py checks the decode.
            if ((p == "clka" || p == "clkb") && u.cell->type == ctx->id("EG_PHY_BRAM32K"))
                bram32k_clk = true;
        }
        // pad / PLL clocks and big fabric clocks; a LUT driving a few latch enables may use the fabric
        bool from_clk_src = ni->driver.cell && ni->driver.cell->type.in(id_IOB, ctx->id("EG_PHY_PAD"),
                                                                        ctx->id("EG_PHY_PLL"), ctx->id("EG_PHY_OSC"));
        // [clk] F92 G1 FIX 4 (TD t_pllfab_x0y0/x0y71/x40y71, s7_g1cascrtl2): a fabric-driven PLL refclk reaches the PLL
        // over a global (CLK0 <- GCLKn), never CLK0 <- LOCALn -> such a net is a clock net whatever its driver
        if (nclk > 0 && (from_clk_src || nclk >= 16 || bram32k_clk || pll_ref)) {
            clock_nets.insert(ni->name);
            k++;
        }
    }
    log_info("%d clock nets kept on the global network\n", k);
    clk_dedicated_init(); // [clk]
    clk_cons_init();      // [clk]
    pll_src_init();       // [clk] F92 G2

    BelId b = ctx->getBelByLocation(Loc(0, 0, 16));
    if (b != BelId())
        gnd_root = ctx->getBelPinWire(b, id_GND);
}

// Clock sinks (slice clk_s<n>): allow the whole chip, so the router can reach the centre muxes and spines of the
// global network (the fabric path clk0/1 <- local<n> has a high delay class in the chipdb).
BoundingBox EG4Impl::getRouteBoundingBox(WireId src, WireId dst) const
{
    BoundingBox bb = HimbaechelAPI::getRouteBoundingBox(src, dst);
    const std::string &dn = IdString(chip_wire_info(ctx->chip_info, dst).name).str(ctx);
    // block pins (BRAM/FIFO/DSP/PLL: bel-local wire in the block tile, joined to a routing wire up to 8 rows
    // above / 1 column beside it): the entry pip lies outside the plain box
    const std::string &sn = IdString(chip_wire_info(ctx->chip_info, src).name).str(ctx);
    if (dn.find('.') != std::string::npos || sn.find('.') != std::string::npos) {
        bb.x0 = std::max(0, bb.x0 - 1);
        bb.x1 = std::min(ctx->getGridDimX() - 1, bb.x1 + 1);
        bb.y1 = std::min(ctx->getGridDimY() - 1, bb.y1 + 9);
    }
    // clock inputs: slice clk_s<n>, tile clk0/1 (block clock pins land there), IO register clock muxes
    if (dn.rfind("clk", 0) == 0 || dn.find("clkswi") != std::string::npos || dn.find(".clk") != std::string::npos) {
        bb.x0 = 0;
        bb.y0 = 0;
        bb.x1 = ctx->getGridDimX() - 1;
        bb.y1 = ctx->getGridDimY() - 1;
    }
    return bb;
}

NEXTPNR_NAMESPACE_END
