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

// EG4 timing: placer / router delay estimates, the speed-model cell and routing delays, hold repair

#include "eg4.h"

NEXTPNR_NAMESPACE_BEGIN

delay_t EG4Impl::predictDelay(Loc s, IdString src_pin, Loc d, IdString dst_pin) const
{
    if (pred_c < 0)
        return HimbaechelAPI::predictDelay(s, src_pin, d, dst_pin);
    return pred_c + knee_axis(std::abs(d.x - s.x), pred_kx, pred_k2x, pred_b) +
           knee_axis(std::abs(d.y - s.y), pred_ky, pred_k2y, pred_b);
}

delay_t EG4Impl::estimateDelay(WireId src, WireId dst) const
{
    if (src == gnd_root || dst == gnd_root)
        return 0;
    // [route] towards a clock sink, wires of the global / IO clock network cost no estimate: the A* search then
    // follows the clock network (centre muxes, spines, iospines) instead of flooding the fabric first. Without
    // it an IO-register clock arc (pad gclk -> iogclk -> [io][sp]clkswi) explored 2.8M wires in its whole-chip
    // box and failed (t_iogclk / t_iogclk2: router2 985 s, looked like a hang)
    if (!clk_est_glob.empty() && clk_wire_flag(dst, 2) && clk_wire_flag(src, 1))
        return 0;
    if (est_c >= 0)
        return est_delay(src, dst); // [upstream]
    return HimbaechelAPI::estimateDelay(src, dst);
}

delay_t EG4Impl::est_delay(WireId src, WireId dst) const
{
    int sx, sy, dx, dy;
    tile_xy(ctx->chip_info, src.tile, sx, sy);
    tile_xy(ctx->chip_info, dst.tile, dx, dy);
    int ddx = std::abs(dx - sx), ddy = std::abs(dy - sy);
    if (est_ends) {
        auto it = est_box.find(src);
        if (it != est_box.end()) {
            const auto &b = it->second;
            ddx = dx < b[0] ? b[0] - dx : (dx > b[2] ? dx - b[2] : 0);
            ddy = dy < b[1] ? b[1] - dy : (dy > b[3] ? dy - b[3] : 0);
        }
    }
    return est_c + est_axis(ddx) + est_axis(ddy);
}

void EG4Impl::est_init()
{
    if (!est_ends || !est_box.empty())
        return;
    for (WireId w : ctx->getWires()) {
        int wx, wy;
        tile_xy(ctx->chip_info, w.tile, wx, wy);
        std::array<int16_t, 4> b{int16_t(wx), int16_t(wy), int16_t(wx), int16_t(wy)};
        bool any = false;
        for (PipId p : ctx->getPipsDownhill(w)) {
            Loc l = ctx->getPipLocation(p);
            if (!any)
                b = {int16_t(l.x), int16_t(l.y), int16_t(l.x), int16_t(l.y)};
            any = true;
            b[0] = std::min<int16_t>(b[0], l.x), b[1] = std::min<int16_t>(b[1], l.y);
            b[2] = std::max<int16_t>(b[2], l.x), b[3] = std::max<int16_t>(b[3], l.y);
        }
        if (any && (b[0] != wx || b[1] != wy || b[2] != wx || b[3] != wy))
            est_box[w] = b;
    }
    log_info("[upstream] estimate wire ends: %d wires with pips outside their own tile\n", int(est_box.size()));
}

bool EG4Impl::clk_wire_flag(WireId w, uint8_t bit) const
{
    if (w == WireId())
        return false;
    const auto &v = clk_est_glob[ctx->chip_info->tile_insts[w.tile].type];
    return w.index < int(v.size()) && (v[w.index] & bit);
}

void EG4Impl::clk_est_init()
{
    if (opt_is("clk_estimate", "0"))
        return; // damaged / old behaviour
    int ng = 0, ns = 0;
    clk_est_glob.assign(ctx->chip_info->tile_types.ssize(), {});
    for (int t = 0; t < ctx->chip_info->tile_types.ssize(); t++) {
        auto &v = clk_est_glob[t];
        const auto &tt = ctx->chip_info->tile_types[t];
        v.assign(tt.wires.ssize(), 0);
        for (int i = 0; i < tt.wires.ssize(); i++) {
            const std::string &n = IdString(tt.wires[i].name).str(ctx);
            if (clock_net_wire(n)) {
                v[i] |= 1;
                ng++;
            }
            if (n.rfind("clk", 0) == 0 || n.find("clkswi") != std::string::npos ||
                n.find(".clk") != std::string::npos) {
                v[i] |= 2;
                ns++;
            }
        }
    }
    log_info("clock estimate: %d clock-network and %d clock-sink tile-type wires\n", ng, ns);
}

// [timing4] the one per-pip delay lookup: TD's (rise min, rise max, fall min, fall max) of pip p when its source
// node drives fo routed pips = the first bucket of the pip's class whose breakpoint covers fo (bp < 0 = any);
// no class / no bucket = all 0
std::array<long, 4> EG4Impl::pip_td4(PipId p, int fo) const
{
    std::array<long, 4> v{0, 0, 0, 0};
    int idx = chip_pip_info(ctx->chip_info, p).timing_idx;
    if (idx >= 0 && idx < int(td_pip.size()))
        for (auto &b : td_pip[idx])
            if (b.bp < 0 || fo <= b.bp) {
                for (int k = 0; k < 4; k++)
                    v[k] = b.r[k];
                break;
            }
    return v;
}

// route min / max of one pip (min over the edges of the min, max over the edges of the max)
void EG4Impl::pip_td(PipId p, int fo, int &mn, int &mx) const
{
    auto v = pip_td4(p, fo);
    mn = int(std::min(v[0], v[2]));
    mx = int(std::max(v[1], v[3]));
}

int EG4Impl::net_fanout(WireId w, const NetInfo *ni) const
{
    int fo = 0;
    for (PipId d : ctx->getPipsDownhill(w))
        if (ctx->getBoundPipNet(d) == ni)
            fo++;
    return fo;
}

// [timing4] TD delay of one sink arc: over the sink's wires (getNetinfoSinkWires order) the first one with the
// largest max(rise max, fall max) whose walk reaches the source; sum = its per-pip sums, path (if given) = its pips
// as (dst wire, delays), sink first. false = not td_exact, unrouted, or no sink wire reaches the source.
bool EG4Impl::td_sink_route(const NetInfo *ni, const PortRef &sink, std::array<long, 4> &sum,
                            std::vector<std::pair<WireId, std::array<long, 4>>> *path) const
{
    if (path)
        path->clear();
    if (!td_exact || ni->wires.empty())
        return false;
    WireId src = ctx->getNetinfoSourceWire(ni);
    if (src == WireId())
        return false;
    bool found = false;
    for (WireId dst : ctx->getNetinfoSinkWires(ni, sink)) {
        std::array<long, 4> s{0, 0, 0, 0};
        std::vector<std::pair<WireId, std::array<long, 4>>> pth;
        bool ok = td_walk_up(ni, dst, src, [&](WireId w, const std::array<long, 4> &v) {
            for (int k = 0; k < 4; k++)
                s[k] += v[k];
            if (path)
                pth.emplace_back(w, v);
        });
        if (!ok)
            continue;
        if (!found || std::max(s[1], s[3]) > std::max(sum[1], sum[3])) {
            sum = s;
            if (path)
                *path = std::move(pth);
        }
        found = true;
    }
    return found;
}

// hold slack (ps) of a direct register -> register arc with the given route min; false = not such an arc / not timed
bool EG4Impl::hold_arc_slack(const NetInfo *ni, const PortRef &usr, int route_min, int &slack, bool &untimed) const
{
    CellInfo *dc = ni->driver.cell, *uc = usr.cell;
    untimed = false;
    int nd = 0, nu = 0;
    if (!dc || !uc || ctx->getPortTimingClass(dc, ni->driver.port, nd) != TMG_REGISTER_OUTPUT || nd < 1 ||
        ctx->getPortTimingClass(uc, usr.port, nu) != TMG_REGISTER_INPUT || nu < 1)
        return false;
    bool bram = dc->type.str(ctx).find("BRAM") != std::string::npos;
    bool found = false;
    slack = std::numeric_limits<int>::max();
    for (int i = 0; i < nd; i++) {
        TimingClockingInfo li = ctx->getPortClockingInfo(dc, ni->driver.port, i);
        const NetInfo *lclk = dc->getPort(li.clock_port);
        int cq = bram ? li.clockToQ.maxDelay() : li.clockToQ.minDelay();
        for (int j = 0; j < nu; j++) {
            TimingClockingInfo ci = ctx->getPortClockingInfo(uc, usr.port, j);
            if (!lclk || uc->getPort(ci.clock_port) != lclk || ci.edge != li.edge) {
                untimed = true; // other clock net / opposite edge: sta_dec judges it (no CRPR, + half period)
                continue;
            }
            PortRef lr, cr;
            lr.cell = dc, lr.port = li.clock_port, cr.cell = uc, cr.port = ci.clock_port;
            DelayPair ll, cl;
            if (!ctx->getClockPairLatency(lclk, lr, li.edge == FALLING_EDGE, cr, ci.edge == FALLING_EDGE, ll, cl)) {
                untimed = true;
                continue;
            }
            double skew = std::max({0.5 * (1.05 * cl.minDelay() - 0.95 * ll.minDelay()),
                                    1.05 * cl.minDelay() - 0.95 * ll.minDelay(),
                                    1.05 * cl.maxDelay() - 0.95 * ll.maxDelay()});
            double s = 0.5 * (cq + route_min) - skew - ci.hold.maxDelay();
            slack = std::min(slack, int(std::floor(s)));
            found = true;
        }
    }
    return found;
}

// rip up the sink's branch back to its branch point, re-route it with route min >= need (ps); false = old route kept
bool EG4Impl::hold_reroute(NetInfo *ni, const PortRef &usr, int need, std::string &why)
{
    WireId src = ctx->getNetinfoSourceWire(ni), sw;
    for (WireId w : ctx->getNetinfoSinkWires(ni, usr))
        if (ni->wires.count(w)) {
            sw = w;
            break;
        }
    if (sw == WireId() || src == WireId() || net_fanout(sw, ni) != 0) {
        why = "sink wire missing or shared";
        return false;
    }
    pool<WireId> other_sinks;
    for (auto &u : ni->users)
        if (u.cell != usr.cell || u.port != usr.port)
            for (WireId w : ctx->getNetinfoSinkWires(ni, u))
                other_sinks.insert(w);
    std::vector<WireId> branch; // sink wire up to (excl.) the branch point
    std::vector<PipId> old;     // their pips, sink first
    WireId cur = sw;
    while (true) {
        auto it = ni->wires.find(cur);
        if (it == ni->wires.end() || it->second.pip == PipId() || other_sinks.count(cur) || branch.size() > 200) {
            why = "branch walk failed";
            return false;
        }
        branch.push_back(cur);
        old.push_back(it->second.pip);
        WireId ps = ctx->getPipSrcWire(it->second.pip);
        if (ps == src || net_fanout(ps, ni) > 1 || other_sinks.count(ps))
            break;
        cur = ps;
    }
    int x0 = std::numeric_limits<int>::max(), y0 = x0, x1 = -1, y1 = -1;
    for (PipId p : old) {
        Loc l = ctx->getPipLocation(p);
        x0 = std::min(x0, l.x), y0 = std::min(y0, l.y), x1 = std::max(x1, l.x), y1 = std::max(y1, l.y);
    }
    x0 -= 4, y0 -= 4, x1 += 4, y1 += 4;
    for (WireId w : branch)
        ctx->unbindWire(w);
    // start set: the remaining tree, route min / max from the source (fanout bins as routed now)
    struct Node
    {
        WireId w;
        int mn, mx, parent;
        PipId pip;
    };
    std::vector<Node> nodes;
    std::priority_queue<std::pair<int, int>, std::vector<std::pair<int, int>>, std::greater<std::pair<int, int>>> q;
    // [hold] dedupe per (wire, 5 ps bucket of route min); route min >= need = its own bucket (any such path meets
    // the goal), a bucket below need re-expands for a strictly larger min (495 ps shared bucket 99 with 550..1030
    // ps -> no goal)
    dict<std::pair<WireId, int>, int> seen;
    for (auto &tw : ni->wires) {
        // a walk stopped early (wire without a pip) keeps the partial sums
        int mn = 0, mx = 0;
        td_walk_up(ni, tw.first, src, [&](WireId, const std::array<long, 4> &v) {
            mn += int(std::min(v[0], v[2]));
            mx += int(std::max(v[1], v[3]));
        });
        nodes.push_back({tw.first, mn, mx, -1, PipId()});
        q.emplace(mx, int(nodes.size()) - 1);
    }
    int goal = -1, pops = 0;
    while (!q.empty() && goal < 0 && pops++ < 300000) {
        int id = q.top().second;
        q.pop();
        Node n = nodes[id];
        std::pair<WireId, int> sk(n.w, n.mn >= need ? need / 5 + 1 : n.mn / 5);
        auto si = seen.find(sk);
        if (si != seen.end() && (n.mn >= need || n.mn <= si->second))
            continue;
        seen[sk] = n.mn;
        int fo = n.parent < 0 ? net_fanout(n.w, ni) + 1 : 1;
        for (PipId p : ctx->getPipsDownhill(n.w)) {
            WireId d = ctx->getPipDstWire(p);
            Loc l = ctx->getPipLocation(p);
            if (l.x < x0 || l.x > x1 || l.y < y0 || l.y > y1 || !ctx->checkPipAvailForNet(p, ni) ||
                !ctx->checkWireAvail(d))
                continue;
            bool loop = false;
            int depth = 0;
            for (int a = id; a >= 0 && !loop; a = nodes[a].parent, depth++)
                loop = nodes[a].w == d;
            if (loop || depth > 40)
                continue;
            int a, b;
            pip_td(p, fo, a, b);
            nodes.push_back({d, n.mn + a, n.mx + b, id, p});
            if (d == sw && n.mn + a >= need) {
                goal = int(nodes.size()) - 1;
                break;
            }
            if (d != sw && !other_sinks.count(d))
                q.emplace(n.mx + b, int(nodes.size()) - 1);
        }
    }
    if (goal < 0) {
        for (auto it = old.rbegin(); it != old.rend(); ++it)
            ctx->bindPip(*it, ni, STRENGTH_WEAK);
        why = stringf("no path with route min >= %.3f ns (%d expansions)", ctx->getDelayNS(need), pops);
        return false;
    }
    std::vector<PipId> path;
    for (int a = goal; nodes[a].parent >= 0; a = nodes[a].parent)
        path.push_back(nodes[a].pip);
    for (auto it = path.rbegin(); it != path.rend(); ++it)
        ctx->bindPip(*it, ni, STRENGTH_WEAK);
    why = stringf("%d -> %d pips", int(old.size()), int(path.size()));
    return true;
}

void EG4Impl::hold_repair()
{
    if (!td_exact || !ctx->setting<bool>("eg4/hold_repair", true))
        return;
    struct Arc
    {
        NetInfo *ni;
        PortRef usr;
        int slack, rmin;
    };
    int checked = 0, untimed = 0, repaired = 0, failed = 0;
    pool<std::pair<IdString, IdString>> tried; // (cell, port): one rip-up per sink
    for (int pass = 0; pass < 3; pass++) {
        std::vector<Arc> bad;
        checked = untimed = 0;
        int worst = std::numeric_limits<int>::max();
        std::string worst_at;
        for (auto &net : ctx->nets) {
            NetInfo *ni = net.second.get();
            if (ni->wires.empty() || clock_nets.count(ni->name))
                continue;
            for (auto &u : ni->users) {
                DelayQuad dq;
                int slack;
                bool unt;
                if (!getArcDelayOverride(ni, u, dq) || !hold_arc_slack(ni, u, dq.minDelay(), slack, unt)) {
                    untimed += unt;
                    continue;
                }
                checked++;
                untimed += unt;
                if (slack < worst)
                    worst = slack, worst_at = std::string(u.cell->name.c_str(ctx)) + "." + u.port.c_str(ctx);
                if (slack < HOLD_TARGET_PS)
                    bad.push_back({ni, u, slack, dq.minDelay()});
            }
        }
        log_info("[hold] pass %d: %d register arcs, %d below +%.3f ns, worst %.3f ns at %s; %d pairs not timed here "
                 "(other clock net / edge)\n",
                 pass, checked, int(bad.size()), ctx->getDelayNS(HOLD_TARGET_PS),
                 worst_at.empty() ? 0.0 : ctx->getDelayNS(worst), worst_at.c_str(), untimed);
        if (bad.empty() || pass == 2)
            break;
        for (auto &a : bad) {
            if (!tried.insert({a.usr.cell->name, a.usr.port}).second)
                continue;
            // derated data: 0.5 x route min -> the route min needs 2 x the deficit
            int need = a.rmin + 2 * (HOLD_TARGET_PS - a.slack);
            std::string why;
            bool ok = hold_reroute(a.ni, a.usr, need, why);
            DelayQuad dq;
            int s2 = a.slack;
            bool unt;
            if (ok && getArcDelayOverride(a.ni, a.usr, dq))
                hold_arc_slack(a.ni, a.usr, dq.minDelay(), s2, unt);
            (ok ? repaired : failed)++;
            log_info("[hold] %s %s -> %s.%s slack %.3f -> %.3f ns, route min %.3f -> %.3f / max -> %.3f ns (%s)\n",
                     ok ? "repaired" : "NOT repaired", a.ni->name.c_str(ctx), a.usr.cell->name.c_str(ctx),
                     a.usr.port.c_str(ctx), ctx->getDelayNS(a.slack), ctx->getDelayNS(s2), ctx->getDelayNS(a.rmin),
                     ok ? ctx->getDelayNS(dq.minDelay()) : ctx->getDelayNS(a.rmin),
                     ok ? ctx->getDelayNS(dq.maxDelay()) : 0.0, why.c_str());
        }
    }
    log_info("[hold] repair: %d arcs re-routed, %d not repairable (design fix: delay / retime / IOL register)\n",
             repaired, failed);
}

void EG4Impl::td_widen(std::array<int, 3> &acc, const std::array<int, 3> &v)
{
    acc = {std::min(acc[0], v[0]), std::max(acc[1], v[1]), std::max(acc[2], v[2])};
}

// [timing] a setting no learned TD configuration of the type shows is a decode default (the decode omits it:
// MODE=LOGIC, SRMODE=SYNC, ...): left out of the signatures, as dec_sdf.py sees the cell. Not for hard blocks: there
// it would also leave out a setting that was never learned (BRAM REGMODE_A=OUTREG), see td_hard_config
bool EG4Impl::td_kv_default(const CellInfo *ci, const std::string &k, const std::string &val) const
{
    const char *ty = td_type(ci->type, ctx);
    return ty && !td_kv_seen.empty() && !td_kv_seen.count(std::string(ty) + "\t" + k + "=" + val);
}

// [timing] a setting whose bits do not tell two values apart has both names in the learned keys, as the decoder shows it
// ("IOTYPE=LVDS25|LVDS33"); a cell has one of them. Returns the value of the key that holds the name, else the name.
const std::string &EG4Impl::td_key_value(const std::string &ty, const std::string &k, const std::string &val) const
{
    auto it = td_kv_shared.find(ty + "\t" + k + "=" + val);
    return it == td_kv_shared.end() ? val : it->second;
}

void EG4Impl::td_kv_learn(const std::string &ty, const std::string &kv)
{
    if (!td_kv_seen.insert(ty + "\t" + kv).second)
        return;
    const size_t eq = kv.find('=');
    if (eq == std::string::npos || kv.find('|', eq) == std::string::npos)
        return;
    const std::string key = ty + "\t" + kv.substr(0, eq + 1), all = kv.substr(eq + 1);
    std::istringstream names(all);
    for (std::string name; std::getline(names, name, '|');) {
        auto e = td_kv_shared.emplace(key + name, all);
        if (!e.second && e.first->second != all)
            log_error("td_timing: %s%s is in the keys of '%s' and of '%s'\n", key.c_str(), name.c_str(),
                      e.first->second.c_str(), all.c_str());
    }
}

// RELKEY RULE (one rule, two implementations: = timing/dec_sdf.py relkey, = td_fallback_order_test.py relkey): the bit
// index k of "pin[k]" is the whole decimal number between '[' and ']' (DSP a[11] -> 11, never the first digit 1);
// no index -> 0. mi / a..e use k for REGk_SD / LSFMUXk; a slice has k = 0 / 1 only, so a DSP bit (k >= 2) finds no
// such setting and keys on the empty values (same on both sides).
std::string EG4Impl::td_relkey(const std::string &pin, const std::string &sig)
{
    auto get = [&](const std::string &k) {
        size_t p = (";" + sig).find(";" + k + "=");
        if (p == std::string::npos)
            return std::string();
        size_t b = p + k.size() + 1, e = sig.find(';', b);
        return sig.substr(b, e == std::string::npos ? std::string::npos : e - b);
    };
    size_t br = pin.find('[');
    std::string base = br == std::string::npos ? pin : pin.substr(0, br);
    size_t brc = pin.find(']', br == std::string::npos ? 0 : br);
    std::string k = br == std::string::npos    ? "0"
                    : brc == std::string::npos ? pin.substr(br + 1)
                                               : pin.substr(br + 1, brc - br - 1);
    if (base == "mi" || (base.size() == 1 && base[0] >= 'a' && base[0] <= 'e'))
        return "REG" + k + "_SD=" + get("REG" + k + "_SD") + ";LSFMUX" + k + "=" + get("LSFMUX" + k) +
               ";MSFXMUX=" + get("MSFXMUX");
    if (base == "sr")
        // learned + t_unl: CEMUX=1 -> 273 / -55, ce routed (CE / INV) -> 202 / 9 (SYNC and ASYNC alike); SRMUX INV
        return "SRMUX=" + get("SRMUX") + ";CE1=" + std::string(get("CEMUX") == "1" ? "1" : "0");
    if (base == "ce")
        return "CEMUX=" + get("CEMUX");
    if (base == "fci")
        // learned MSLICE RIPPLE: REG0 used -> 260 / -14, REG1 only -> 471 / -245 (PNR-QOR (c); = dec_sdf relkey)
        return std::string("REG0=") + ((";" + sig).find(";REG0_SD=") != std::string::npos ? "1" : "0");
    return std::string();
}

// every parameter but LUT / memory contents (= dec_sdf.signature_checks)
const std::string &EG4Impl::td_signature_full(const CellInfo *ci) const
{
    auto it = td_sigfull_cache.find(ci->name);
    if (it != td_sigfull_cache.end())
        return it->second;
    return td_sigfull_cache[ci->name] = td_sig_build(ci, [](const std::string &k) { return k.rfind("INIT", 0) == 0; });
}

// [P14] the full signature without LSFXMUXk=LUTG (default fx mux bits) = dec_sdf.signature_checks / eg4_checks.json
// keys; IOPATH lookups keep td_signature_full (fx output arcs depend on it)
const std::string &EG4Impl::td_signature_chk(const CellInfo *ci) const
{
    auto it = td_sigchk_cache.find(ci->name);
    if (it != td_sigchk_cache.end())
        return it->second;
    std::string sig;
    const std::string &full = td_signature_full(ci);
    for (size_t a = 0; a < full.size();) {
        size_t b = full.find(';', a);
        if (b == std::string::npos)
            b = full.size();
        const std::string kv = full.substr(a, b - a);
        if (kv != "LSFXMUX0=LUTG" && kv != "LSFXMUX1=LUTG")
            sig += (sig.empty() ? "" : ";") + kv;
        a = b + 1;
    }
    return td_sigchk_cache[ci->name] = sig;
}

// "K=V;K=V" -> the non-empty "K=V" items
std::vector<std::string> EG4Impl::split_sig(const std::string &sig)
{
    std::vector<std::string> kvs;
    std::istringstream ss(sig);
    std::string kv;
    while (std::getline(ss, kv, ';'))
        if (!kv.empty())
            kvs.push_back(kv);
    return kvs;
}

std::string EG4Impl::td_pin_generic(const std::string &p)
{
    auto b = p.find('[');
    return b == std::string::npos ? p : p.substr(0, b) + "[*]";
}

void EG4Impl::td_load(const std::string &fn)
{
    std::ifstream in(fn);
    if (!in)
        log_error("cannot open td_timing file %s\n", fn.c_str());
    std::string line;
    int lineno = 0;
    // a short line or a non-numeric field leaves the stream failed: stop with file:line instead of storing garbage
    auto bad_line = [&](const char *tag) {
        log_error("%s:%d: short or non-numeric '%s' line in td_timing file\n", fn.c_str(), lineno, tag);
    };
    // a token after the last field of a P / I / C line is a malformed line, not something to ignore
    auto no_extra = [&](std::istringstream &st, const char *tag) {
        std::string extra;
        if (st >> extra)
            log_error("%s:%d: extra token '%s' after the '%s' line fields in td_timing file\n", fn.c_str(), lineno,
                      extra.c_str(), tag);
    };
    while (std::getline(in, line)) {
        lineno++;
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        std::istringstream ls(line);
        std::string tag;
        if (!(ls >> tag) || tag[0] == '#')
            continue; // blank line / comment
        if (tag == "P") {
            int idx = 0, n = 0;
            std::string name;
            if (!(ls >> idx >> name >> n) || idx < 0 || n < 0)
                bad_line("P");
            if (idx >= int(td_pip.size()))
                td_pip.resize(idx + 1);
            for (int i = 0; i < n; i++) {
                TdBucket b;
                if (!(ls >> b.bp >> b.r[0] >> b.r[1] >> b.r[2] >> b.r[3]))
                    bad_line("P");
                td_pip[idx].push_back(b);
            }
            no_extra(ls, "P");
        } else if (tag == "I") {
            std::string ty, sig, pi, po;
            std::array<int, 3> v;
            if (!(ls >> ty >> sig >> pi >> po >> v[0] >> v[1] >> v[2]))
                bad_line("I");
            no_extra(ls, "I");
            if (sig == "-")
                sig = "";
            td_iop[ty + "\t" + sig + "\t" + pi + "\t" + po] = v;
            // for the subset fallback: configuration as a list of "K=V"
            td_iop_list[ty + "\t" + pi + "\t" + po].emplace_back(split_sig(sig), v);
            td_sig_known.insert(ty + "\t" + sig);
            for (const auto &kv : split_sig(sig)) // [timing] settings seen
                td_kv_learn(ty, kv);
            // fallback without configuration (same pins): the envelope of all lines of the key, so the value does not
            // depend on line order. prjeagle.sta.sdf gen_worst applies the same rule to the SDF it writes.
            td_widen(td_iop_generic.emplace(ty + "\t" + pi + "\t" + po, v).first->second, v);
        } else if (tag == "C") {
            std::string ty, sig, kind, pin, clk;
            int v;
            if (!(ls >> ty >> sig >> kind >> pin >> clk >> v))
                bad_line("C");
            no_extra(ls, "C");
            if (kind != "SETUP" && kind != "HOLD")
                log_error("%s:%d: 'C' line kind '%s' is neither SETUP nor HOLD\n", fn.c_str(), lineno, kind.c_str());
            if (sig == "-")
                sig = "";
            td_chk[ty + "\t" + sig + "\t" + kind + "\t" + pin + "\t" + clk] = v;
            for (const auto &kv : split_sig(sig)) // [timing] settings seen
                td_kv_learn(ty, kv);
            auto &lst = td_chkin[ty + "\t" + sig + "\t" + pin];
            auto &glst = td_chkin_gen[ty + "\t" + pin];
            auto &g2lst = td_chkin_gen2[ty + "\t" + pin + "\t" + td_relkey(pin, sig)]; // [timing3]
            for (auto *L : {&lst, &glst, &g2lst}) {
                auto f = std::find_if(L->begin(), L->end(), [&](const TdChk &c) { return c.clk == clk; });
                if (f == L->end()) {
                    L->push_back(TdChk{clk, 0, 0});
                    f = L->end() - 1;
                }
                // fallback lists: worst case = the largest value (max setup, max hold) over all lines of the key,
                // independent of line order; a learned 0 counts (EMB_32K: every hold is 0) and is larger than a
                // negative hold. prjeagle.sta.sdf check_worst applies the same rule.
                int &cur = kind == "SETUP" ? f->setup : f->hold;
                bool &has = kind == "SETUP" ? f->has_setup : f->has_hold;
                if ((L == &glst || L == &g2lst) && has && v <= cur)
                    continue;
                cur = v;
                has = true;
            }
        } else
            log_error("%s:%d: unknown tag '%s' in td_timing file (expected P, I or C)\n", fn.c_str(), lineno,
                      tag.c_str());
    }
    if (in.bad())
        log_error("%s: read error in td_timing file after line %d\n", fn.c_str(), lineno);
    // [timing] port roles from the IOPATH table (register outputs, combinational in / out)
    for (auto &e : td_iop) {
        std::vector<std::string> f;
        std::string x;
        std::istringstream ks(e.first);
        while (std::getline(ks, x, '\t'))
            f.push_back(x);
        if (f.size() != 4)
            continue;
        td_iop_sigs.insert(f[0] + "\t" + f[1]);
        bool clk = f[2] == "clk" || f[2] == "clka" || f[2] == "clkb" || f[2] == "clkr" || f[2] == "clkw" ||
                   f[2].size() > 3 && f[2].substr(f[2].size() - 3) == "clk";
        if (clk) {
            // [timing] every clock with an arc to the output launches it (BRAM PDPW8K doa: clka and clkb)
            for (auto key : {f[0] + "\t" + f[1] + "\t" + f[3], f[0] + "\t*\t" + f[3]}) {
                auto &l = td_regout[key];
                if (std::find(l.begin(), l.end(), f[2]) == l.end()) {
                    l.push_back(f[2]);
                    std::sort(l.begin(), l.end());
                }
            }
        } else {
            td_combout.insert(f[0] + "\t" + f[1] + "\t" + f[3]);
            td_combout.insert(f[0] + "\t*\t" + f[3]);
            td_combin.insert(f[0] + "\t" + f[1] + "\t" + f[2]);
            td_combin.insert(f[0] + "\t*\t" + f[2]);
        }
    }
    td_exact = true;
    ctx->settings[ctx->id("eg4/hold_report")] = std::string("1"); // [timing4] TD-style setup / hold summary
    log_info("td_timing: %d pip classes, %d cell IOPATH entries\n", int(td_pip.size()), int(td_iop.size()));
}

const char *EG4Impl::td_type(IdString t, const Context *ctx)
{
    const std::string &s = t.str(ctx);
    if (s == "EG_PHY_MSLICE")
        return "MSLICE";
    if (s == "EG_PHY_LSLICE")
        return "LSLICE";
    if (s == "EG_PHY_PAD")
        return "PAD";
    if (s == "EG_PHY_BRAM")
        return "BRAM";
    if (s == "EG_PHY_BRAM32K")
        return "EMB_32K";
    if (s == "EG_PHY_FIFO")
        return "FIFO";
    if (s == "EG_PHY_MULT18")
        return "DSP";
    return nullptr;
}

// decoded-configuration signature of a site cell (= dec_sdf.signature: parameters without register / mux /
// init settings, sorted, "K=V;K=V")
const std::string &EG4Impl::td_signature(const CellInfo *ci) const
{
    auto it = td_sig_cache.find(ci->name);
    if (it != td_sig_cache.end())
        return it->second;
    return td_sig_cache[ci->name] = td_sig_build(ci, [](const std::string &k) {
               static const char *skip[] = {"REG", "SRMUX", "CEMUX", "CLKMUX", "GSR", "INIT", "DFFMODE"};
               for (auto pre : skip)
                   if (k.rfind(pre, 0) == 0 &&
                       (std::string(pre) != "REG" || (k.size() > 3 && (isdigit(k[3]) || k[3] == '_'))))
                       return true;
               return false;
           });
}

// -o td_keys=FILE (after routing): one line per DSP / FIFO / EMB_32K / BRAM cell, tab separated: type, key, cell, bel,
// chk_key. key = td_signature (IOPATH, roles, register outputs; = prjeagle.sta.sdf signature), chk_key = td_signature_chk
// (SETUP / HOLD; = sdf signature_checks). Sorted by cell name. The lookups are not touched.
void EG4Impl::td_keys_dump(const std::string &fn) const
{
    std::map<std::string, std::string> lines; // cell name -> line
    for (auto &c : ctx->cells) {
        const CellInfo *ci = c.second.get();
        const char *ty = td_type(ci->type, ctx);
        if (!ty || !td_hard_block(ty))
            continue;
        lines[ci->name.str(ctx)] = std::string(ty) + "\t" + td_signature(ci) + "\t" + ci->name.str(ctx) + "\t" +
                                   (ci->bel == BelId() ? std::string("-") : ctx->nameOfBel(ci->bel)) + "\t" +
                                   td_signature_chk(ci) + "\n";
    }
    std::ofstream out(fn);
    if (!out)
        log_error("cannot open td_keys file %s\n", fn.c_str());
    for (auto &l : lines)
        out << l.second;
    out.close();
    if (!out)
        log_error("cannot write td_keys file %s\n", fn.c_str());
    log_info("td_keys: %d hard block cells written to %s\n", int(lines.size()), fn.c_str());
}

bool EG4Impl::td_hard_block(const std::string &ty)
{
    return ty == "DSP" || ty == "FIFO" || ty == "EMB_32K" || ty == "BRAM";
}

// HARD KEY RULE. The learned keys come from decoded bitstreams, the cell parameters from the netlist. par = the cell's
// parameters, changed in place to what the decoder shows for the same cell. Only settings listed here are left out: any
// other setting stays in the key, so a configuration that was never learned finds no entry and is reported.
void EG4Impl::td_hard_config(const std::string &ty, std::map<std::string, std::string> &par)
{
    // parameters the bitstream writer fills when the netlist leaves them out (= prjeagle.bitgen TD_DEFAULTS)
    static const std::map<std::string, std::map<std::string, std::string>> fill = {
            {"BRAM", {{"MODE", "DP8K"}, {"RESETMODE", "SYNC"}, {"READBACK", "OFF"}}},
            {"EMB_32K", {{"SRMODE", "SYNC"}, {"READBACK", "OFF"}}},
            {"FIFO", {{"MODE", "FIFO8K"}, {"READBACK", "OFF"}}},
            {"DSP",
             {{"INPUTREGA", "ENABLE"},
              {"INPUTREGB", "ENABLE"},
              {"OUTPUTREG", "ENABLE"},
              {"MODE", "MULT18X18C"},
              {"SRMODE", "ASYNC"}}}};
    // values without a configuration bit: the decoder cannot show them (= the bit-less values of prjeagle.verilog)
    static const std::map<std::string, std::set<std::string>> bitless = {
            {"BRAM",
             {"MODE=DP8K", "DATA_WIDTH_A=9", "DATA_WIDTH_B=9", "REGMODE_A=NOREG", "REGMODE_B=NOREG",
              "WRITEMODE_A=NORMAL", "WRITEMODE_B=NORMAL", "GSR=ENABLE", "RESETMODE=ASYNC",
              "ASYNC_RESET_RELEASE=SYNC"}},
            {"EMB_32K",
             {"MODE=DP16K", "DATA_WIDTH_A=16", "DATA_WIDTH_B=16", "REGMODE_A=NOREG", "REGMODE_B=NOREG",
              "WRITEMODE_A=NORMAL", "WRITEMODE_B=NORMAL"}},
            // READBACK=OFF: FIFO8K shares its bit, as PDPW8K below. A 9-bit FIFO decodes without a width, 18 does not
            {"FIFO",
             {"DATA_WIDTH_A=9", "DATA_WIDTH_B=9", "REGMODE_A=NOREG", "REGMODE_B=NOREG", "GSR=ENABLE",
              "RESETMODE=ASYNC", "ASYNC_RESET_RELEASE=SYNC", "READBACK=OFF"}},
            {"DSP", {"INPUTREGA=DISABLE", "INPUTREGB=DISABLE", "OUTPUTREG=DISABLE", "MODE=MULT9X9C", "SRMODE=SYNC"}}};
    // numbers the decoder keeps apart from the settings (cascade / init ids, FIFO flag thresholds)
    static const std::set<std::string> fields = {"RID", "WID"};
    static const std::set<std::string> fifo_fields = {"AE", "AF", "F", "AEP1", "AFM1", "FM1", "E", "EP1"};
    auto fl = fill.find(ty);
    if (fl != fill.end())
        par.insert(fl->second.begin(), fl->second.end()); // keeps what the cell sets
    auto mode = par.find("MODE");
    const bool pdpw = ty == "BRAM" && mode != par.end() && mode->second == "PDPW8K";
    auto bl = bitless.find(ty);
    for (auto it = par.begin(); it != par.end();) {
        const std::string kv = it->first + "=" + it->second;
        // SIG = the pin itself, no bit. PDPW8K: the READBACK=OFF bit is one of the mode's own bits (prjeagle.verilog:
        // "PDPW8K absorbs it"), so the decoder shows the mode only. READBACK=ON is not learned and stays in the key.
        bool drop = it->second == "SIG" || fields.count(it->first) || (ty == "FIFO" && fifo_fields.count(it->first)) ||
                    (bl != bitless.end() && bl->second.count(kv)) || (pdpw && kv == "READBACK=OFF");
        it = drop ? par.erase(it) : std::next(it);
    }
}

// the configuration parameter that selects what a control pin does: cea -> CEAMUX, csa[1] -> CSA1
std::vector<std::string> EG4Impl::td_pin_mux(const std::string &pin)
{
    std::string up;
    for (char c : pin)
        if (c != '[' && c != ']')
            up += char(toupper((unsigned char)c));
    std::vector<std::string> names{up + "MUX"};
    if (up.rfind("CS", 0) == 0) // the BRAM chip selects have no MUX in the name
        names.push_back(up);
    return names;
}
// (end of HARD KEY RULE)

// true = no path enters the cell at this input: nothing drives it, it is tied to GND, or its mux is set to a constant
// (CEAMUX=1), which makes the block ignore the pin. The decoded netlist shows no route there and the STA asks for no
// check. A pin that is in use has SIG / INV there and is still looked up and reported.
bool EG4Impl::td_hard_pin_idle(const CellInfo *cell, IdString pin) const
{
    const NetInfo *ni = cell->getPort(pin);
    if (!ni || !ni->driver.cell || drc_is_gnd(ni))
        return true;
    for (const std::string &m : td_pin_mux(pin.str(ctx))) {
        const std::string val = par_s(cell, m.c_str());
        if (val == "0" || val == "1")
            return true;
    }
    return false;
}

// warns once per signature and arc / pin when both ports are in use
void EG4Impl::td_hard_refuse(const CellInfo *cell, const std::string &sig, const std::string &what, IdString p1,
                             IdString p2) const
{
    for (IdString p : {p1, p2}) {
        const NetInfo *ni = cell->getPort(p);
        if (!ni || (cell->ports.at(p).type == PORT_OUT ? ni->users.entries() == 0 : td_hard_pin_idle(cell, p)))
            return;
    }
    const std::string ty = td_type(cell->type, ctx);
    if (td_hard_nodata.insert(ty + "\t" + sig + "\t" + what).second)
        log_warning("td_hard_nodata: %s %s, configuration '%s' has no TD data (cell %s)\n", ty.c_str(), what.c_str(),
                    sig.c_str(), cell->name.c_str(ctx));
}

bool EG4Impl::td_cell_arc(const CellInfo *cell, IdString from, IdString to, std::array<int, 3> &v) const
{
    const char *ty = td_type(cell->type, ctx);
    if (!ty)
        return false;
    const std::string &sig = td_signature(cell);
    const std::string f = from.str(ctx), t = to.str(ctx);
    auto it = td_iop.find(std::string(ty) + "\t" + sig + "\t" + f + "\t" + t);
    if (it != td_iop.end()) {
        v = it->second;
        return true;
    }
    // [timing] a configuration TD's SDFs list: its arc set is exact (as dec_sdf.py); no arc from the fallbacks
    // (they invented e.g. a[0] -> f[1] of a two-LUT4 slice from LUT5 configurations: 26 ns false latch chains)
    if (td_sig_known.count(std::string(ty) + "\t" + sig))
        return false;
    // HARD BLOCK RULE: exact key or no arc; an arc the type has under another configuration is reported
    if (td_hard_block(ty)) {
        if (td_iop_generic.count(std::string(ty) + "\t" + f + "\t" + t))
            td_hard_refuse(cell, sig, "IOPATH " + f + " -> " + t, from, to);
        return false;
    }
    // configuration not seen exactly (e.g. a parameter the TD-form netlist sets to its default and the decode
    // omits, SRMODE=SYNC): the envelope of the learned configurations whose settings are all present in this cell
    auto l = td_iop_list.find(std::string(ty) + "\t" + f + "\t" + t);
    if (l != td_iop_list.end()) {
        const std::string full = ";" + td_signature_full(cell) + ";";
        bool found = false;
        for (auto &e : l->second) {
            bool sub = true;
            for (auto &kv : e.first)
                if (full.find(";" + kv + ";") == std::string::npos) {
                    sub = false;
                    break;
                }
            if (!sub)
                continue;
            if (!found)
                v = e.second;
            td_widen(v, e.second);
            found = true;
        }
        if (found)
            return true;
    }
    // [P14f] PAD: no generic fallback (review batch 21 MED 3: an own output register on an LVCMOS18/4 pad took the
    // any-configuration value 3216 ps vs TD 4491); a PAD configuration without TD data = no arc, one warning per
    // signature + arc (pnr.sh counts 'td_pad_nodata' and fails the run: oracle the configuration first)
    if (!strcmp(ty, "PAD")) {
        if (td_pad_nodata.insert(sig + "\t" + f + "\t" + t).second)
            log_warning("td_pad_nodata: PAD %s -> %s, configuration '%s' has no TD IOPATH (cell %s)\n", f.c_str(),
                        t.c_str(), sig.c_str(), cell->name.c_str(ctx));
        return false;
    }
    auto g = td_iop_generic.find(std::string(ty) + "\t" + f + "\t" + t);
    if (g != td_iop_generic.end()) {
        v = g->second;
        return true;
    }
    return false;
}

bool EG4Impl::getCellDelay(const CellInfo *cell, IdString fromPort, IdString toPort, DelayQuad &delay) const
{
    std::array<int, 3> v;
    if (td_exact && td_cell_arc(cell, fromPort, toPort, v)) {
        delay = DelayQuad(v[0], v[2]);
        return true;
    }
    // [timing] TD site cells: TD's arc set is authoritative (no chipdb-model arc TD's SDF does not have, e.g.
    // a[1] -> fx[1] with LSFXMUX1=LUTG: TD times no path through it, nor does dec_sdf.py / sta_dec.py)
    if (td_exact && td_type(cell->type, ctx))
        return false;
    // [ripls] FD1d cross-half arcs (half 0 operand -> half 1 sum f[1] / fx[1], chipdb fd1d) exist only in MODE
    // RIPPLE; in LUT / RAM mode f[1] / fx[1] depend on half 1 pins only, the false arc closes a false loop
    // (s7_fd34b1 t_dinit / t_dram_big: 'combinational loops' on db-f92h2 without td_timing)
    static const IdString ms = ctx->id("EG_PHY_MSLICE"), ls = ctx->id("EG_PHY_LSLICE"), f1 = ctx->id("f[1]"),
                          fx1 = ctx->id("fx[1]");
    static const pool<IdString> half0 = {ctx->id("a[0]"), ctx->id("b[0]"), ctx->id("c[0]"), ctx->id("d[0]"),
                                         ctx->id("e[0]")};
    if (cell->type.in(ms, ls) && toPort.in(f1, fx1) && half0.count(fromPort) && par_s(cell, "MODE") != "RIPPLE")
        return false;
    return HimbaechelAPI::getCellDelay(cell, fromPort, toPort, delay);
}

// [timing] site cells (whole-slice / block cells of decoded netlists): port roles and clocking from TD's own
// IOPATH and SETUP / HOLD values for the cell's configuration (fallback: same type and pin, any configuration)
const std::vector<EG4Impl::TdChk> *EG4Impl::td_checks(const CellInfo *cell, const char *ty, const std::string &pn) const
{
    auto it = td_chkin.find(std::string(ty) + "\t" + td_signature_chk(cell) + "\t" + pn);
    if (it != td_chkin.end())
        return &it->second;
    // [timing4] a latch has the checks of the same configuration as a flip-flop (TD SDF of t_unl / t_lh: c / d /
    // mi / fci of latches = the FF values); its own configuration is rarely learned (t_lh: adder -> latch fci
    // took the plain fallback 260 / -14 instead of 471 / -245)
    {
        const std::string &sig = td_signature_chk(cell);
        size_t p = (";" + sig + ";").find(";DFFMODE=LATCH;");
        if (p != std::string::npos) {
            std::string pre = sig.substr(0, p), post = sig.substr(std::min(sig.size(), p + 14));
            for (const std::string &v :
                 {pre + "DFFMODE=FF" + (post.empty() ? "" : ";" + post),
                  pre.empty() ? post : (post.empty() ? pre.substr(0, pre.size() - 1) : pre + post)}) {
                auto il = td_chkin.find(std::string(ty) + "\t" + v + "\t" + pn);
                if (il != td_chkin.end())
                    return &il->second;
            }
        }
    }
    if (!td_fallback_ok(cell, ty, pn))
        return nullptr;
    if (td_hard_block(ty)) {
        // an input with an arc to an output in the learned key is combinational there: TD asks for no check (DSP with
        // INPUTREGA only: b -> p)
        if (td_chkin_gen.count(std::string(ty) + "\t" + pn) &&
            !td_combin.count(std::string(ty) + "\t" + td_signature(cell) + "\t" + pn))
            td_hard_refuse(cell, td_signature_chk(cell), "SETUP / HOLD " + pn, ctx->id(pn), ctx->id(pn));
        return nullptr;
    }
    auto g2 = td_chkin_gen2.find(std::string(ty) + "\t" + pn + "\t" + td_relkey(pn, td_signature_chk(cell)));
    if (g2 != td_chkin_gen2.end())
        return &g2->second;
    auto g = td_chkin_gen.find(std::string(ty) + "\t" + pn);
    return g != td_chkin_gen.end() ? &g->second : nullptr;
}

// [timing3] the configuration-free check fallback only where a register can capture that pin: a slice LUT input
// a..e[k] needs FF k used with D from F / FX (REGk_SD; an FX register takes both halves), mi[k] needs FF k used
// with D from MI (no REGk_SD) or an FX register. (Merged slices of -o use_stock_halves are unlearned
// configurations: the plain fallback gave the stock FF a setup check on our LUT's inputs.) Same rule in
// dec_sdf.py (fallback_ok).
bool EG4Impl::td_fallback_ok(const CellInfo *cell, const char *ty, const std::string &pn) const
{
    std::string t(ty);
    if ((t == "MSLICE" || t == "LSLICE") && pn == "fci") { // [P14] no fci check without a register (TD)
        for (int j : {0, 1}) {
            const NetInfo *qj = cell->getPort(ctx->idf("q[%d]", j));
            if (qj && qj->users.entries() > 0)
                return true;
        }
        return false;
    }
    size_t br = pn.find('[');
    if ((t != "MSLICE" && t != "LSLICE") || br == std::string::npos || br + 2 >= pn.size())
        return true;
    std::string base = pn.substr(0, br);
    int k = pn[br + 1] - '0';
    if (k < 0 || k > 1)
        return true;
    bool lut = base.size() == 1 && base[0] >= 'a' && base[0] <= 'e';
    if (!lut && base != "mi")
        return true;
    auto md = cell->params.find(ctx->id("MODE")); // RAM write port: inputs are RAM address / data ([P14] DPRAM
    if (md != cell->params.end() && trim_s(md->second.as_string()) == "RAMW") // a..d = async read: register rule)
        return true;
    const NetInfo *q = cell->getPort(ctx->idf("q[%d]", k));
    if (!q || q->users.entries() == 0)
        return false;
    auto sd = [&](int j) {
        auto it = cell->params.find(ctx->idf("REG%d_SD", j));
        return it == cell->params.end() ? std::string() : trim_s(it->second.as_string());
    };
    bool fx = sd(0) == "FX" || sd(1) == "FX";
    return lut ? (sd(k) == "F" || sd(k) == "FX" || fx) : (sd(k).empty() || fx);
}

// [timing] A hard block whose configuration is learned has exactly the arcs of that configuration. The union over all
// configurations of the type ("*") would give a combinational DSP the clocks of a registered one: output class
// TMG_IGNORE (clock open) or clock-to-output 0 ps (clock connected).
bool EG4Impl::td_role_exact(const char *ty, const std::string &sig) const
{
    return td_hard_block(ty) && td_iop_sigs.count(std::string(ty) + "\t" + sig);
}

// [timing] the clock pins launching a register output (connected ones only; nullptr: not a register output)
bool EG4Impl::td_out_clocks(const CellInfo *cell, const char *ty, const std::string &pn,
                            std::vector<std::string> &out) const
{
    out.clear();
    auto it = td_regout.find(std::string(ty) + "\t" + td_signature(cell) + "\t" + pn);
    if (it == td_regout.end() && !td_role_exact(ty, td_signature(cell)))
        it = td_regout.find(std::string(ty) + "\t*\t" + pn);
    if (it == td_regout.end())
        return false;
    for (auto &c : it->second) {
        auto p = cell->ports.find(ctx->id(c));
        if (p != cell->ports.end() && p->second.net != nullptr)
            out.push_back(c);
    }
    return true;
}

bool EG4Impl::td_is_clock_pin(const std::string &pn)
{
    return pn == "clk" || pn == "clka" || pn == "clkb" || pn == "clkr" || pn == "clkw";
}

TimingPortClass EG4Impl::getPortTimingClass(const CellInfo *cell, IdString port, int &clockInfoCount) const
{
    return td_port_class(cell, port, clockInfoCount);
}

TimingPortClass EG4Impl::td_port_class(const CellInfo *cell, IdString port, int &clockInfoCount) const
{
    const char *ty = td_exact ? td_type(cell->type, ctx) : nullptr;
    if (ty && cell->ports.count(port)) {
        const std::string pn = port.str(ctx);
        clockInfoCount = 0;
        auto connected = [&](const std::string &cp) {
            auto it = cell->ports.find(ctx->id(cp));
            return it != cell->ports.end() && it->second.net != nullptr;
        };
        if (cell->ports.at(port).type == PORT_OUT) {
            std::vector<std::string> clks;
            if (td_out_clocks(cell, ty, pn, clks)) {
                if (clks.empty())
                    return TMG_IGNORE; // register output without a clock
                clockInfoCount = int(clks.size());
                return TMG_REGISTER_OUTPUT;
            }
            if (td_combout.count(std::string(ty) + "\t" + td_signature(cell) + "\t" + pn) ||
                (!td_role_exact(ty, td_signature(cell)) && td_combout.count(std::string(ty) + "\t*\t" + pn)))
                return TMG_COMB_OUTPUT;
        } else {
            if (td_is_clock_pin(pn))
                return TMG_CLOCK_INPUT;
            if (auto c = td_checks(cell, ty, pn)) {
                bool ok = !c->empty();
                for (auto &k : *c)
                    ok = ok && connected(k.clk);
                if (ok) {
                    clockInfoCount = int(c->size());
                    return TMG_REGISTER_INPUT;
                }
            }
            if (td_combin.count(std::string(ty) + "\t" + td_signature(cell) + "\t" + pn) ||
                (!td_role_exact(ty, td_signature(cell)) && td_combin.count(std::string(ty) + "\t*\t" + pn)))
                return TMG_COMB_INPUT;
        }
        // TD lists the outputs its learn design used: a used one without a line has no timing (EMB_32K dob[9])
        if (td_hard_block(ty) && cell->ports.at(port).type == PORT_OUT)
            td_hard_refuse(cell, td_signature(cell), "IOPATH * -> " + pn, port, port);
        // [P14f] rework: a connected PAD output whose (type, port) has no TD class falls to the chipdb
        // default class before any td_cell_arc lookup (silent: the PAD guard there is never asked) -> same warning.
        // A net without users has no timing path (s7_pnr108: IDDR q1 on a load-free net) -> no warning
        const NetInfo *on = cell->ports.at(port).net;
        if (!strcmp(ty, "PAD") && cell->ports.at(port).type == PORT_OUT && on && on->users.entries() > 0 &&
            td_pad_nodata.insert(td_signature(cell) + "\t*\t" + pn).second)
            log_warning("td_pad_nodata: PAD output %s, configuration '%s' has no TD class (cell %s)\n", pn.c_str(),
                        td_signature(cell).c_str(), cell->name.c_str(ctx));
    }
    return HimbaechelAPI::getPortTimingClass(cell, port, clockInfoCount);
}

TimingClockingInfo EG4Impl::getPortClockingInfo(const CellInfo *cell, IdString port, int index) const
{
    const char *ty = td_exact ? td_type(cell->type, ctx) : nullptr;
    if (ty && cell->ports.count(port)) {
        const std::string pn = port.str(ctx);
        TimingClockingInfo info;
        info.edge = RISING_EDGE;
        { // [timing3] CLKMUX=INV registers launch / capture on the falling edge (TD: (negedge clk), oracle t_unl).
            // [timing4] latches too: TD times a slice latch exactly like a flip-flop on the edge its CLKMUX names
            // (the closing edge: CLKMUX=INV latch = transparent while clk is high, launch / capture at the falling
            // edge), no D -> Q arc, no time borrowing (oracle t_lh / t_lhg)
            auto cm = cell->params.find(ctx->id("CLKMUX"));
            if (cm != cell->params.end() && trim_s(cm->second.as_string()) == "INV")
                info.edge = FALLING_EDGE;
        }
        if (cell->ports.at(port).type == PORT_OUT) {
            std::vector<std::string> clks;
            if (td_out_clocks(cell, ty, pn, clks) && !clks.empty()) {
                std::array<int, 3> v{0, 0, 0};
                info.clock_port = ctx->id(clks[std::min<size_t>(index, clks.size() - 1)]);
                td_cell_arc(cell, info.clock_port, port, v);
                info.clockToQ = DelayQuad(v[0], v[2]);
                info.setup = DelayPair(0);
                info.hold = DelayPair(0);
                return info;
            }
        } else if (auto c = td_checks(cell, ty, pn)) {
            const TdChk &k = (*c)[std::min<size_t>(index, c->size() - 1)];
            info.clock_port = ctx->id(k.clk);
            info.setup = DelayPair(k.setup);
            info.hold = DelayPair(k.hold);
            info.clockToQ = DelayQuad(0);
            return info;
        }
    }
    return HimbaechelAPI::getPortClockingInfo(cell, port, index);
}

bool EG4Impl::getArcDelayOverride(const NetInfo *ni, const PortRef &sink, DelayQuad &delay) const
{
    std::array<long, 4> s{0, 0, 0, 0};
    if (!td_sink_route(ni, sink, s, nullptr))
        return false;
    delay = DelayQuad(DelayPair(s[0], s[1]), DelayPair(s[2], s[3]));
    return true;
}

// [timing4] the routed pips from a sink back to the net's source with TD's per-pip delays (rise min / max, fall
// min / max; same walk and sink-wire choice as getArcDelayOverride: td_sink_route). path[i] = (pip's dst wire, delays).
bool EG4Impl::td_route_path(const NetInfo *ni, const PortRef &sink,
                            std::vector<std::pair<WireId, std::array<long, 4>>> &path) const
{
    std::array<long, 4> s{0, 0, 0, 0};
    return td_sink_route(ni, sink, s, &path);
}

// [timing4] TD's report times both clock pins of a register-to-register path from the point where their clock
// routes diverge (its "clock recovergence pessimism" line gives back the common part's max - min, incl. the pad
// and global buffer: same edge and opposite edges alike, oracle t_lhg / t_lh), with the transition of each edge
// (rising: rise min / max, falling: fall min / max). Only sinks of the same routed net here.
bool EG4Impl::getClockPairLatency(const NetInfo *ni, const PortRef &launch, bool launch_fall, const PortRef &capture,
                                  bool capture_fall, DelayPair &launch_lat, DelayPair &capture_lat) const
{
    std::vector<std::pair<WireId, std::array<long, 4>>> lp, cp;
    if (!td_route_path(ni, launch, lp) || !td_route_path(ni, capture, cp))
        return false;
    pool<WireId> lw;
    for (auto &e : lp)
        lw.insert(e.first);
    // the divergence wire: the first wire of the capture path (from its sink up) that the launch path uses too;
    // none -> they share only the source wire
    WireId div;
    for (auto &e : cp)
        if (lw.count(e.first)) {
            div = e.first;
            break;
        }
    auto below = [&](const std::vector<std::pair<WireId, std::array<long, 4>>> &pth, bool fall) {
        long mn = 0, mx = 0;
        for (auto &e : pth) {
            if (div != WireId() && e.first == div)
                break;
            mn += e.second[fall ? 2 : 0];
            mx += e.second[fall ? 3 : 1];
        }
        return DelayPair(mn, mx);
    };
    launch_lat = below(lp, launch_fall);
    capture_lat = below(cp, capture_fall);
    return true;
}

NEXTPNR_NAMESPACE_END
