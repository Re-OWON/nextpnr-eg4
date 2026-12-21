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

// EG4 packer: IO, constants, LUT / flip-flop slices, carry chains, clocks and PLLs

#include "eg4.h"

// {cell type, port base} of the inputs that read 1 when left unconnected
#include "open1_pins.inc"

NEXTPNR_NAMESPACE_BEGIN

// ------------------------------------------------------------------ packing
int EG4Impl::get_init(const CellInfo *ci) const
{
    auto it = ci->params.find(id_INIT);
    if (it == ci->params.end())
        return 0;
    return int(it->second.as_int64() & 0xFFFF);
}

void EG4Impl::pad_clk_stub(CellInfo *ci)
{
    if (!opt_has("pad_clk"))
        return;
    if (!pad_clk_read) {
        pad_clk_read = true;
        std::string fn = opt_str("pad_clk", "");
        std::ifstream in(fn);
        if (!in)
            log_error("pad_clk: cannot open %s\n", fn.c_str());
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream ls(line);
            std::string port, net;
            if ((ls >> port >> net) && port[0] != '#')
                pad_clk_map[port] = net;
        }
    }
    auto it = pad_clk_map.find(ci->name.str(ctx));
    if (it == pad_clk_map.end())
        return;
    // OUT: I -> do[0]; BIDIR (e.g. exmc_d0, whose stub is its own input, '=O'): also OE/T -> ts, O -> di
    std::string mode = str_or_default(ci->params, ctx->id("MODE"), "");
    IdString t_port = ci->ports.count(ctx->id("OE")) ? ctx->id("OE") : id_T;
    if (mode == "OUT" ? (ci->ports.count(t_port) && ci->getPort(t_port)) : mode != "BIDIR")
        log_error("pad_clk: %s is neither a plain output nor a bidirectional pad\n", ctx->nameOf(ci));
    if (ci->params.count(ctx->id("INDELMUX")) || ci->params.count(ctx->id("OUTDELMUX"))) // [Fable 29+30 FIX B]
        log_error("pad_clk: %s carries an IDELAY/ODELAY (not TD-seen on a clock-stub pad, oracle t_s7idel)\n",
                  ctx->nameOf(ci));
    NetInfo *d = ci->getPort(ctx->id("I"));
    NetInfo *o = ci->getPort(ctx->id("O"));
    NetInfo *t = ci->ports.count(t_port) ? ci->getPort(t_port) : nullptr;
    NetInfo *n = nullptr;
    if (it->second == "=I")
        n = d;
    else if (it->second == "=O")
        n = o;
    else if (ctx->nets.count(ctx->id(it->second)))
        n = ctx->nets.at(ctx->id(it->second)).get();
    if (!n)
        log_error("pad_clk: %s: net %s not found\n", ctx->nameOf(ci), it->second.c_str());
    ci->disconnectPort(ctx->id("I"));
    if (mode == "BIDIR") {
        ci->disconnectPort(ctx->id("O"));
        if (ci->ports.count(t_port))
            ci->disconnectPort(t_port);
        ci->params[ctx->id("MODE")] = Property("BI");
    }
    ci->type = ctx->id("EG_PHY_PAD");
    ci->addInput(ctx->id("do[0]"));
    if (d)
        ci->connectPort(ctx->id("do[0]"), d);
    if (mode == "BIDIR") {
        ci->addInput(ctx->id("ts"));
        if (t)
            ci->connectPort(ctx->id("ts"), t);
        ci->addOutput(ctx->id("di"));
        if (o)
            ci->connectPort(ctx->id("di"), o);
    }
    ci->addInput(ctx->id("clk"));
    ci->connectPort(ctx->id("clk"), n);
    pad_clk_cells.insert(ci->name);
    log_info("pad_clk: %s (%s): clk stub from %s\n", ctx->nameOf(ci), mode.c_str(), ctx->nameOf(n));
}

void EG4Impl::pack_io()
{
    dict<std::string, std::string> pins;
    dict<std::string, std::vector<std::pair<std::string, std::string>>> pin_settings; // [clean]
    if (opt_has("pins")) {
        std::string fn = opt_str("pins", "");
        std::ifstream in(fn);
        if (!in)
            log_error("cannot open pin file %s\n", fn.c_str());
        std::string line;
        while (std::getline(in, line)) {
            std::istringstream ls(line);
            std::string port, ball;
            if (!(ls >> port >> ball) || port[0] == '#')
                continue;
            pins[port] = ball;
            // [clean] optional IO settings after the ball: "o[3] F15 IOTYPE=LVCMOS18 DRIVE=8 PULLMODE=NONE"
            std::string kv;
            while (ls >> kv) {
                size_t eq = kv.find('=');
                if (kv[0] == '#')
                    break;
                if (eq == std::string::npos || eq == 0)
                    log_error("pin file %s: bad setting '%s' for %s (KEY=VALUE)\n", fn.c_str(), kv.c_str(),
                              port.c_str());
                pin_settings[port].emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
            }
        }
    }
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (!ci->type.in(ctx->id("$nextpnr_ibuf"), ctx->id("$nextpnr_obuf"), ctx->id("$nextpnr_iobuf")))
            continue;
        // a yosys tristate buffer on the port: data -> I, enable -> T (pad drives while T = 1)
        {
            NetInfo *in = ci->getPort(ctx->id("I"));
            if (in && in->driver.cell && in->driver.cell->type == ctx->id("$_TBUF_")) {
                CellInfo *tb = in->driver.cell;
                NetInfo *a = tb->getPort(ctx->id("A")), *e = tb->getPort(ctx->id("E"));
                ci->disconnectPort(ctx->id("I"));
                tb->disconnectPort(ctx->id("Y"));
                tb->disconnectPort(ctx->id("A"));
                tb->disconnectPort(ctx->id("E"));
                if (a)
                    ci->connectPort(ctx->id("I"), a);
                if (e) {
                    if (!ci->ports.count(id_T))
                        ci->addInput(id_T);
                    ci->connectPort(id_T, e);
                }
                ddr_rm.push_back(tb->name);
                if (ci->type == ctx->id("$nextpnr_obuf"))
                    ci->type = ctx->id("$nextpnr_iobuf");
            }
        }
        std::string mode = ci->type == ctx->id("$nextpnr_ibuf")   ? "IN"
                           : ci->type == ctx->id("$nextpnr_obuf") ? "OUT"
                                                                  : "BIDIR";
        ci->params[ctx->id("MODE")] = Property(mode);
        ci->type = id_IOB;
        // [P16] static pad delays: EG_LOGIC_IDELAY as the only user of the pad output / EG_LOGIC_ODELAY as the driver
        // of the pad input -> pad params INDELMUX / OUTDELMUX FIXDEL + INDEL 1..31 / OUTDEL 1..3 (TD oracle t_s7idel:
        // field bits = value - 1; value 0 unseen -> refused). Runs before the DDR folds: IDELAY -> IDDR / ODDR ->
        // ODELAY chains.
        for (bool in_side : {true, false}) {
            NetInfo *pn = ci->getPort(ctx->id(in_side ? "O" : "I"));
            CellInfo *dl = nullptr;
            if (in_side && pn && pn->users.entries() == 1 &&
                (*pn->users.begin()).cell->type == ctx->id("EG_LOGIC_IDELAY"))
                dl = (*pn->users.begin()).cell;
            if (!in_side && pn && pn->driver.cell && pn->driver.cell->type == ctx->id("EG_LOGIC_ODELAY") &&
                pn->users.entries() == 1)
                dl = pn->driver.cell;
            if (!dl)
                continue;
            if (mode == "BIDIR" ||
                (!in_side && ci->getPort(id_T))) // [Fable 29+30 FIX B] t_s7idel: plain IN / OUT pads only
                log_error("%s: delay on a bidirectional / tristate pad %s (not TD-seen, oracle t_s7idel)\n",
                          ctx->nameOf(dl), ctx->nameOf(ci));
            std::string key = in_side ? "INDEL" : "OUTDEL";
            int val = int_or_default(dl->params, ctx->id(key), 0), max_val = in_side ? 31 : 3;
            if (val < 1 || val > max_val)
                log_error("%s: %s %d outside 1..%d (TD oracle t_s7idel: field bits = value - 1; %s 0 not TD-seen)\n",
                          ctx->nameOf(dl), key.c_str(), val, max_val, key.c_str());
            NetInfo *far = dl->getPort(ctx->id(in_side ? "o" : "i"));
            ci->disconnectPort(ctx->id(in_side ? "O" : "I"));
            dl->disconnectPort(ctx->id("i"));
            dl->disconnectPort(ctx->id("o"));
            if (far)
                ci->connectPort(ctx->id(in_side ? "O" : "I"), far);
            ci->params[ctx->id(key + "MUX")] = Property("FIXDEL");
            ci->params[ctx->id(key)] = Property(val);
            ddr_rm.push_back(dl->name);
        }
        // DDR registers of the pad (EG_LOGIC_ODDR / EG_LOGIC_IDDR on the port) -> full EG_PHY_PAD site cell
        bool ddr = false;
        NetInfo *pi = ci->getPort(ctx->id("I"));
        if (pi && pi->driver.cell && pi->driver.cell->type == ctx->id("EG_LOGIC_ODDR") && pi->users.entries() == 1) {
            CellInfo *dd = pi->driver.cell;
            ci->disconnectPort(ctx->id("I"));
            ci->type = ctx->id("EG_PHY_PAD");
            ci->params[ctx->id("MODE")] = Property("OUT");
            ci->params[ctx->id("ODDRMODE")] = Property("DDRX1");
            ci->params[ctx->id("DO_DFFMODE")] = Property("FF");
            ci->params[ctx->id("TSMUX")] = Property("0");
            // [P14d6b] TD writes SRMODE ASYNC on IDDR / ODDR pads for ASYNCRST DISABLE too (oracle t_p14iorst2)
            if (str_or_default(dd->params, ctx->id("ASYNCRST"), "ENABLE") != "ENABLE")
                log_warning("%s: ASYNCRST DISABLE -> SRMODE ASYNC (as TD; the IOL reset stays asynchronous)\n",
                            ctx->nameOf(dd));
            ci->params[ctx->id("SRMODE")] = Property("ASYNC");
            for (auto pm : {std::make_pair("d0", "do[0]"), std::make_pair("d1", "do[1]"),
                            std::make_pair("clk", "osclk"), std::make_pair("rst", "rst")})
                if (NetInfo *n = dd->getPort(ctx->id(pm.first))) {
                    if (std::string(pm.first) == "rst")
                        ci->params[ctx->id("OUTRSTMUX")] = Property("RST");
                    dd->disconnectPort(ctx->id(pm.first));
                    ci->addInput(ctx->id(pm.second));
                    ci->connectPort(ctx->id(pm.second), n);
                }
            dd->disconnectPort(ctx->id("q"));
            ddr_rm.push_back(dd->name);
            ddr = true;
        }
        NetInfo *po = ci->getPort(ctx->id("O"));
        if (!ddr && po && po->users.entries() == 1 && (*po->users.begin()).cell->type == ctx->id("EG_LOGIC_IDDR")) {
            CellInfo *dd = (*po->users.begin()).cell;
            ci->disconnectPort(ctx->id("O"));
            ci->type = ctx->id("EG_PHY_PAD");
            ci->params[ctx->id("MODE")] = Property("IN");
            ci->params[ctx->id("IDDRMODE")] = Property("DDRX1");
            ci->params[ctx->id("IN_DFFMODE")] = Property("FF");
            ci->params[ctx->id("INCEMUX")] = Property("1");
            if (str_or_default(dd->params, ctx->id("PIPEMODE"), "PIPED") == "NONE")
                ci->params[ctx->id("IDDRPIPEMODE")] = Property("NONE");
            // [P14d6b] TD writes SRMODE ASYNC on IDDR / ODDR pads for ASYNCRST DISABLE too (oracle t_p14iorst2)
            if (str_or_default(dd->params, ctx->id("ASYNCRST"), "ENABLE") != "ENABLE")
                log_warning("%s: ASYNCRST DISABLE -> SRMODE ASYNC (as TD; the IOL reset stays asynchronous)\n",
                            ctx->nameOf(dd));
            ci->params[ctx->id("SRMODE")] = Property("ASYNC");
            for (auto pm : {std::make_pair("q0", "diq[0]"), std::make_pair("q1", "diq[1]")})
                if (NetInfo *n = dd->getPort(ctx->id(pm.first))) {
                    dd->disconnectPort(ctx->id(pm.first));
                    ci->addOutput(ctx->id(pm.second));
                    ci->connectPort(ctx->id(pm.second), n);
                }
            // input register clock on the global ipclk (IPCLKSWI <- IOGCLK), as the stock ADC inputs; the
            // decoder / sim model takes isclk only through the pad's local clk pin
            for (auto pm : {std::make_pair("clk", "ipclk"), std::make_pair("rst", "rst")})
                if (NetInfo *n = dd->getPort(ctx->id(pm.first))) {
                    if (std::string(pm.first) == "rst")
                        ci->params[ctx->id("INRSTMUX")] = Property("RST");
                    dd->disconnectPort(ctx->id(pm.first));
                    ci->addInput(ctx->id(pm.second));
                    ci->connectPort(ctx->id(pm.second), n);
                }
            dd->disconnectPort(ctx->id("d"));
            ddr_rm.push_back(dd->name);
            ddr = true;
        }
        if (!ddr)
            pad_clk_stub(ci); // [route]
        // $nextpnr_ibuf: O drives the fabric; $nextpnr_obuf: I from the fabric; iobuf: I, O, OE
        if (ci->ports.count(ctx->id("OE")))
            ci->renamePort(ctx->id("OE"), id_T);
        std::string port = ci->name.str(ctx);
        std::string ball;
        if (pins.count(port))
            ball = pins.at(port);
        else if (ci->attrs.count(ctx->id("LOC")))
            ball = ci->attrs.at(ctx->id("LOC")).as_string();
        if (ball.empty()) {
            log_warning("IO %s has no pin constraint\n", port.c_str());
            continue;
        }
        BelId bel = ctx->get_package_pin_bel(ctx->id(ball));
        if (bel == BelId())
            log_error("IO %s: ball %s is not a bonded user pad\n", port.c_str(), ball.c_str());
        if (ci->type == ctx->id("EG_PHY_PAD")) {
            Loc l = ctx->getBelLocation(bel);
            bel = ctx->getBelByLocation(Loc(l.x, l.y, l.z + 8));
        }
        ci->attrs[ctx->id("BEL")] = ctx->getBelName(bel).str(ctx);
        ci->params[ctx->id("BALL")] = Property(ball);
        // [clean] IO standard settings: pin-file KEY=VALUE, else attributes/parameters already on the cell (top-port
        // attributes, e.g. (* IOTYPE="LVCMOS18" *)); eg4_bitgen.py merges them over its IOB template
        for (const char *k : {"IOTYPE", "DRIVE", "PULLMODE", "SLEWRATE", "OPENDRAIN", "HYSTERESIS", "PCICLAMP"}) {
            IdString kid = ctx->id(k);
            if (!ci->params.count(kid) && ci->attrs.count(kid))
                ci->params[kid] = ci->attrs.at(kid);
        }
        if (pin_settings.count(port))
            for (auto &kv : pin_settings.at(port))
                ci->params[ctx->id(kv.first)] = Property(kv.second);
        log_info("IO %s (%s) -> %s\n", port.c_str(), mode.c_str(), ctx->nameOfBel(bel));
    }
    for (auto n : ddr_rm)
        ctx->cells.erase(n);
    if (!ddr_rm.empty())
        log_info("%d DDR registers merged into their pads\n", int(ddr_rm.size()));
}

// [clean] input pin of a cell that reads 1 when nothing drives it (open1_pins.inc); port "addra[3]" -> "addra"
bool EG4Impl::clean_open1(const CellInfo *uc, IdString port)
{
    std::string ty = uc->type.str(ctx), p = port.str(ctx);
    size_t br = p.find('[');
    std::string base = br == std::string::npos ? p : p.substr(0, br);
    bool legacy = opt_is("open1_vcc_lut", "1");
    if (legacy) // old rule: slices (every pin) and FIFO csr/csw only
        return ty == "EG_PHY_MSLICE" || ty == "EG_PHY_LSLICE" ||
               (ty == "EG_PHY_FIFO" && (base == "csr" || base == "csw"));
    for (auto &e : EG4_OPEN1_PINS)
        if (ty == e[0] && base == e[1])
            return true;
    return false;
}

// the constant a DFF CE / SR pin may be tied to and left open: after the mux CE must read 1 (always enabled) and SR 0
// (no reset); CEMUX / SRMUX INV flips the pin, so INV CE needs 0 and INV SR needs 1
int EG4Impl::dff_noop_const(const CellInfo *uc, IdString port) const
{
    bool ce = port == id_CE;
    bool inv = dff_par(uc, ce ? "CEMUX" : "SRMUX") == ctx->id("INV");
    return (ce ? 1 : 0) ^ (inv ? 1 : 0);
}

void EG4Impl::pack_constants()
{
    std::vector<IdString> trim_cells, trim_nets;
    int folded = 0, gens = 0, dropped = 0, gnd_users = 0;
    NetInfo *gnd_net = nullptr;
    std::vector<std::pair<NetInfo *, int>> const_nets;
    for (auto &net : ctx->nets) {
        NetInfo *ni = net.second.get();
        if (ni->driver.cell && ni->driver.cell->type.in(id_GND, id_VCC))
            const_nets.emplace_back(ni, ni->driver.cell->type == id_VCC ? 1 : 0);
    }
    std::vector<CellInfo *> new_luts;
    for (auto &cn : const_nets) {
        NetInfo *ni = cn.first;
        int value = cn.second;
        std::vector<PortRef> users(ni->users.begin(), ni->users.end());
        NetInfo *gen_net = nullptr;
        for (auto &usr : users) {
            CellInfo *uc = usr.cell;
            IdString p = usr.port;
            if (uc->type == id_LUT4 && p.in(id_I0, id_I1, id_I2, id_I3)) {
                int input = lut_input_index(p);
                uc->params[id_INIT] = Property(int64_t(lut_fold_n(uint64_t(get_init(uc)), input, value, 4)), 16);
                uc->disconnectPort(p);
                folded++;
            } else if (pack_db && uc->type == id_LUT5_ && p.in(id_I0, id_I1, id_I2, id_I3, id_I4_)) { // [pack]
                int input = lut_input_index(p);
                uc->params[id_INIT] =
                        Property(int64_t(lut_fold_n(pack_bits(uc->params[id_INIT]), input, value, 5)), 32);
                uc->disconnectPort(p);
                folded++;
            } else if (value == 1 && clean_open1(uc, p)) {
                // [clean] no VCC source in the fabric: a pin that reads 1 when open is left unrouted, as TD and
                // the stock design do (tools/eg4_chipfacts.py; oracle t_const1, unit 2026-11-09)
                uc->disconnectPort(p);
                dropped++;
            } else if (uc->type == id_DFF && p.in(id_CE, id_SR) && value == dff_noop_const(uc, p)) {
                // the no-op constant after the mux: SIG CE=1 / SR=0, INV CE=0 / SR=1. An open CE writes CEMUX 1 and
                // an open SR SRMUX 0 whatever CEMUX / SRMUX the cell names (eg4_bitgen.py DFF branch: "CE" not in
                // conn -> CEMUX,1; "SR" not in conn -> SRMUX,0). The other constant (INV CE=1 never enabled, INV
                // SR=0 reset held) stays connected and is routed as a constant net below.
                uc->disconnectPort(p);
                dropped++;
            } else if (value == 0) {
                // GND: every routing tile has a gnd source wire (ARCVAL(x,GND)); routed as a dedicated
                // constant net from the GND_DRV bel at X0Y0
                if (!gnd_net) {
                    CellInfo *drv = ctx->createCell(ctx->id("$PACKER_GND_DRV"), id_GND_DRV);
                    drv->addOutput(id_GND);
                    BelId bel = ctx->getBelByLocation(Loc(0, 0, 16));
                    NPNR_ASSERT(bel != BelId() && ctx->getBelType(bel) == id_GND_DRV);
                    drv->attrs[ctx->id("BEL")] = ctx->getBelName(bel).str(ctx);
                    gnd_net = ctx->createNet(ctx->id("$PACKER_GND"));
                    gnd_net->constant_value = id_GND;
                    drv->connectPort(id_GND, gnd_net);
                }
                uc->disconnectPort(p);
                uc->connectPort(p, gnd_net);
                gnd_users++;
            } else {
                if (!gen_net) {
                    CellInfo *lut = ctx->createCell(ctx->idf("$eg4_const%d_%s", value, ni->name.c_str(ctx)), id_LUT4);
                    lut->addOutput(id_F);
                    lut->params[id_INIT] = Property(value ? 0xFFFF : 0x0000, 16);
                    gen_net = ctx->createNet(ctx->idf("$eg4_const%d_%s_net", value, ni->name.c_str(ctx)));
                    lut->connectPort(id_F, gen_net);
                    gens++;
                }
                uc->disconnectPort(p);
                uc->connectPort(p, gen_net);
            }
        }
        trim_cells.push_back(ni->driver.cell->name);
        trim_nets.push_back(ni->name);
    }
    for (auto n : trim_nets) {
        NetInfo *ni = ctx->nets.at(n).get();
        if (ni->driver.cell)
            ni->driver.cell->disconnectPort(ni->driver.port);
        ctx->nets.erase(n);
    }
    for (auto c : trim_cells)
        ctx->cells.erase(c);
    log_info("constants: %d LUT inputs folded, %d FF CE/SR ties dropped, %d GND-routed pins, %d VCC LUTs\n", folded,
             dropped, gnd_users, gens);
}

void EG4Impl::pack_luts()
{
    // unconnected inputs read 1 on the chip: make INIT independent of them
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_LUT4)
            continue;
        int init = get_init(ci);
        const IdString ins[4] = {id_I0, id_I1, id_I2, id_I3};
        int mask = 0;
        for (int i = 0; i < 4; i++)
            if (ci->getPort(ins[i]))
                mask |= 1 << i;
        int out = 0;
        for (int idx = 0; idx < 16; idx++)
            if ((init >> (idx & mask)) & 1)
                out |= 1 << idx;
        ci->params[id_INIT] = Property(out, 16);
    }
    pack_luts5(); // [pack]
}

// ------------------------------------------------------------------ site cells (EG_PHY_* primitives)
bool EG4Impl::is_site_cell(const CellInfo *ci) const
{
    const std::string &t = ci->type.str(ctx);
    return t.rfind("EG_PHY_", 0) == 0 || t == "EG_LOGIC_MBOOT";
}

void EG4Impl::read_bels()
{
    if (!opt_has("bels"))
        return;
    std::string fn = opt_str("bels", "");
    std::ifstream in(fn);
    if (!in)
        log_error("cannot open bel file %s\n", fn.c_str());
    std::string line;
    int n = 0, missing = 0;
    while (std::getline(in, line)) {
        std::istringstream ls(line);
        std::string cell, bel;
        if (!(ls >> cell >> bel) || cell[0] == '#')
            continue;
        auto it = ctx->cells.find(ctx->id(cell));
        if (it == ctx->cells.end()) {
            missing++;
            continue;
        }
        if (ctx->getBelByNameStr(bel) == BelId())
            log_error("bel file: %s has no bel %s\n", cell.c_str(), bel.c_str());
        it->second->attrs[ctx->id("BEL")] = bel;
        n++;
    }
    log_info("fixed placement: %d cells from %s (%d names not in the netlist)\n", n, fn.c_str(), missing);
}

void EG4Impl::pack_site_io()
{
    // top-level ports on EG_PHY_PAD ipad/opad/bpad: the pad cell is the IO; drop nextpnr's buffers and the
    // pad-side pins (no wire); the pad is placed by its BEL constraint
    const IdString ipad = ctx->id("ipad"), opad = ctx->id("opad"), bpad = ctx->id("bpad");
    std::vector<IdString> rm;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (!ci->type.in(ctx->id("$nextpnr_ibuf"), ctx->id("$nextpnr_obuf"), ctx->id("$nextpnr_iobuf")))
            continue;
        bool to_pad = false;
        for (IdString p : {ctx->id("I"), ctx->id("O")}) {
            NetInfo *n = ci->getPort(p);
            if (!n)
                continue;
            if (n->driver.cell && n->driver.cell->type == ctx->id("EG_PHY_PAD"))
                to_pad = true;
            for (auto &u : n->users)
                if (u.cell->type == ctx->id("EG_PHY_PAD") && u.port.in(ipad, opad, bpad))
                    to_pad = true;
        }
        if (!to_pad)
            continue;
        ci->disconnectPort(ctx->id("I"));
        ci->disconnectPort(ctx->id("O"));
        rm.push_back(ci->name);
    }
    for (auto n : rm)
        ctx->cells.erase(n);
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != ctx->id("EG_PHY_PAD"))
            continue;
        for (IdString p : {ipad, opad, bpad})
            if (ci->ports.count(p)) {
                ci->disconnectPort(p);
                ci->ports.erase(p);
            }
        if (!ci->attrs.count(ctx->id("BEL")))
            log_error("pad %s has no BEL constraint\n", ctx->nameOf(ci));
    }
}

void EG4Impl::pack_gclk()
{
    // EG_PHY_GCLK (global buffer): the router puts clock sinks on the global network anyway -> merge the nets
    std::vector<IdString> rm;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != ctx->id("EG_PHY_GCLK"))
            continue;
        NetInfo *ni = ci->getPort(ctx->id("clki")), *no = ci->getPort(ctx->id("clko"));
        if (ni && ni->driver.cell && ni->driver.cell->type.in(id_IOB, ctx->id("EG_PHY_PAD"))) {
            // [clk] F92 G1: a PLL reference from this pad takes TD's a0. FINAL review 1: every TD a0 oracle (g1g gin,
            // t_casc, t_casc2) has a load on the GCLK besides PLL refclks; PLL refclks as its only loads = no oracle
            bool pll_ref = false, other = false;
            if (no)
                for (auto &u : no->users)
                    (u.cell->type == ctx->id("EG_PHY_PLL") && u.port == ctx->id("refclk") ? pll_ref : other) = true;
            if (pll_ref && !other)
                log_error("GCLK %s: pad %s -> GCLK -> PLL refclk as its only load: not TD-seen (every a0 oracle has a "
                          "fabric load on the GCLK; FINAL review 1)\n",
                          ctx->nameOf(ci), ctx->nameOf(ni->driver.cell));
            // G1 LIFT (Fable unit3d Q2): TD's only route for this shape is a0 (REFCLK_10); silicon-validated
            // only for pad T7 into the PLL at X40Y71 (i3du1 lock, upp 256050f3). Other pads / sites: TD-only, no
            // silicon read (confounded) -> refused; the X40Y71 site is a placement validity rule (site_valid)
            // (the PLL on the pad net itself next to the GCLK = the same net after this pass: g1_t7_nets marks it too)
            auto ball = ni->driver.cell->params.find(ctx->id("BALL"));
            bool t7 = ball != ni->driver.cell->params.end() && ball->second.as_string() == "T7";
            // batch 9 review 5: a gpll pad into its own PLL may take TD's REFCLK_11 instead; no silicon read either way
            if (pll_ref && !t7)
                log_error("GCLK %s: pad %s -> GCLK + PLL refclk: TD routes REFCLK_10 (a0), or REFCLK_11 for the PLL's "
                          "own gpll pad; no silicon read through a GCLK (confounded; validated only pad T7 into "
                          "X40Y71); feed the PLL from its pad without an EG_PHY_GCLK\n",
                          ctx->nameOf(ci), ctx->nameOf(ni->driver.cell));
            // Fable batch13 FIX 3: the pad T7 shape has a fabric load on the GCLK; a T7 GCLK without one would still
            // mark the pad net (a0 for a PLL on the pad net itself) -> named refusal
            if (t7 && !other)
                log_error("GCLK %s: pad T7 %s -> GCLK without a fabric load: not the pad T7 a0 shape (G1 LIFT needs a "
                          "fabric load on the GCLK; batch13 FIX 3)\n",
                          ctx->nameOf(ci), ctx->nameOf(ni->driver.cell));
            if (t7)
                g1_t7_nets.insert(ni->name);
            gclk_pad_nets.insert(ni->name);
        }
        ci->disconnectPort(ctx->id("clki"));
        ci->disconnectPort(ctx->id("clko"));
        if (ni && no) {
            std::vector<PortRef> users(no->users.begin(), no->users.end());
            for (auto &u : users) {
                u.cell->disconnectPort(u.port);
                u.cell->connectPort(u.port, ni);
            }
        }
        rm.push_back(ci->name);
    }
    for (auto n : rm)
        ctx->cells.erase(n);
    if (!rm.empty())
        log_info("%d EG_PHY_GCLK buffers merged\n", int(rm.size()));
}

// carry chains (fci <- fco of the slice below / the other slice of the tile) and distributed RAM
// (DPRAM MSLICEs fed by the RAMW LSLICE2 of the same tile) as placement clusters
void EG4Impl::pack_clusters()
{
    const IdString fci = ctx->id("fci"), fco = ctx->id("fco");
    const IdString ms = ctx->id("EG_PHY_MSLICE"), ls = ctx->id("EG_PHY_LSLICE");
    int chains = 0, longest = 0, rams = 0;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (!ci->type.in(ms, ls))
            continue;
        NetInfo *in = ci->getPort(fci);
        if (in && in->driver.cell && in->driver.port == fco)
            continue; // not a chain start
        NetInfo *out = ci->getPort(fco);
        if (!out || out->users.empty())
            continue;
        // walk up
        std::vector<CellInfo *> chain{ci};
        CellInfo *cur = ci;
        while (true) {
            NetInfo *o = cur->getPort(fco);
            CellInfo *nxt = nullptr;
            if (o)
                for (auto &u : o->users)
                    if (u.port == fci && u.cell->type.in(ms, ls))
                        nxt = u.cell;
            if (!nxt)
                break;
            if (nxt->type != ci->type)
                log_error("carry chain mixes MSLICE and LSLICE at %s\n", ctx->nameOf(nxt));
            chain.push_back(nxt);
            cur = nxt;
        }
        int z0 = ci->type == ms ? 16 : 18;
        ci->cluster = ci->name;
        ci->constr_abs_z = true;
        ci->constr_z = z0;
        for (size_t i = 1; i < chain.size(); i++) {
            CellInfo *c = chain[i];
            c->cluster = ci->name;
            c->constr_x = 0;
            c->constr_y = int(i / 2);
            c->constr_abs_z = true;
            c->constr_z = z0 + int(i % 2);
            ci->constr_children.push_back(c);
        }
        chains++;
        longest = std::max(longest, int(chain.size()));
    }
    // DPRAM: MSLICE dpram_di[k] driven by LSLICE dpram_di[j]: j < 2 -> slice 0, else slice 1
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != ms)
            continue;
        int which = -1;
        CellInfo *w = nullptr;
        for (auto &p : ci->ports) {
            if (p.first.str(ctx).rfind("dpram_", 0) != 0 || !p.second.net || !p.second.net->driver.cell)
                continue;
            const auto &drv = p.second.net->driver;
            if (drv.cell->type != ls)
                continue;
            w = drv.cell;
            std::string dp = drv.port.str(ctx);
            if (dp.rfind("dpram_di[", 0) == 0)
                which = (dp[9] - '0') < 2 ? 0 : 1;
        }
        if (!w)
            continue;
        if (which < 0)
            which = 0;
        if (ci->cluster != ClusterId())
            log_error("DPRAM slice %s is also in a carry chain\n", ctx->nameOf(ci));
        if (w->cluster == ClusterId()) {
            w->cluster = w->name;
            w->constr_abs_z = true;
            w->constr_z = 18;
        } else if (w->cluster != w->name)
            log_error("RAMW slice %s is part of another cluster\n", ctx->nameOf(w));
        ci->cluster = w->name;
        ci->constr_x = 0;
        ci->constr_y = 0;
        ci->constr_abs_z = true;
        ci->constr_z = 16 + which;
        w->constr_children.push_back(ci);
        rams++;
    }
    if (chains || rams)
        log_info("clusters: %d carry chains (longest %d slices), %d DPRAM slices\n", chains, longest, rams);
}

// [clk] F92 G5: the internal oscillator reaches only the REFCLK mux of the PLL at X0Y71 (chip routing database;
// TD oracle g5_ref_osc built there only). Its PLL loads are fixed to that site; anything TD did not show is refused:
// STDBY ENABLE (osc_dis honoured, no oracle) and an osc_clk load other than a PLL refclk (no route in the chip db).
void EG4Impl::pack_osc()
{
    IdString t_osc = ctx->id("EG_PHY_OSC"), t_pll = ctx->id("EG_PHY_PLL"), p_ref = ctx->id("refclk");
    int n = 0;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != t_osc)
            continue;
        if (++n > 1)
            log_error("OSC %s: second EG_PHY_OSC (the chip has one)\n", ctx->nameOf(ci));
        if (par_s(ci, "STDBY") == "ENABLE")
            log_error("OSC %s: STDBY ENABLE has no TD oracle (F92 G5)\n", ctx->nameOf(ci));
        // batch-1 review 9: TD oracle g5_ref_osc ties osc_dis to GND; a driven / open osc_dis has none
        const NetInfo *dis = ci->getPort(ctx->id("osc_dis"));
        if (!dis || !dis->driver.cell || dis->driver.cell->type != id_GND)
            log_error("OSC %s: osc_dis not tied to 0 (no TD oracle, F92 G5)\n", ctx->nameOf(ci));
        const NetInfo *o = ci->getPort(ctx->id("osc_clk"));
        if (!o)
            continue;
        for (auto &u : o->users) {
            if (u.cell->type != t_pll || u.port != p_ref)
                log_error("OSC %s: osc_clk drives %s.%s: only a PLL refclk at X0Y71 is reachable (F92 G5)\n",
                          ctx->nameOf(ci), ctx->nameOf(u.cell), u.port.c_str(ctx));
            auto b = u.cell->attrs.find(ctx->id("BEL"));
            if (b != u.cell->attrs.end() && b->second.as_string() != "X0Y71/PLL")
                log_error("PLL %s: reference from the OSC but fixed to %s (only X0Y71/PLL, F92 G5)\n",
                          ctx->nameOf(u.cell), b->second.as_string().c_str());
            u.cell->attrs[ctx->id("BEL")] = std::string("X0Y71/PLL");
        }
    }
    // FINAL review 5: one PLL site at X0Y71; a second PLL there (OSC load or user BEL) = named refusal, not an
    // unnamed placer BEL clash
    if (n == 0)
        return;
    std::vector<const CellInfo *> at;
    for (auto &cell : ctx->cells) {
        auto b = cell.second->attrs.find(ctx->id("BEL"));
        if (cell.second->type == t_pll && b != cell.second->attrs.end() && b->second.as_string() == "X0Y71/PLL")
            at.push_back(cell.second.get());
    }
    if (at.size() > 1)
        log_error("PLL %s and %s both on X0Y71/PLL (OSC reference reaches only that site, F92 G5; FINAL review 5)\n",
                  ctx->nameOf(at[0]), ctx->nameOf(at[1]));
}

// [clk] F92 G2 (no lost seeds): a gpll<k>_clkin pad whose only load is a PLL refclk reaches PLL k alone (PIO2PLL_8/9);
// TD refs f92refs.tsv: g4p_* on the 3 foreign sites TD_ERROR 24/24 (8 pads), so free placement on a foreign site was
// a route failure ('Failed to route ... PLL.refclk', H3/F2). That PLL is fixed to site k before placement; a BEL
// attribute on another site is refused. Called from prePlace (pad BEL attributes from the pin constraints are set).
void EG4Impl::fix_gpll_single_load()
{
    static const char *const site[4] = {"X0Y0/PLL", "X0Y71/PLL", "X40Y71/PLL", "X40Y0/PLL"};
    IdString t_pll = ctx->id("EG_PHY_PLL"), a_bel = ctx->id("BEL");
    const CellInfo *taken[4] = {};
    // batch 7 review 7: a PLL already fixed to a site (user BEL, DYNCFG -> X0Y0 in pack) takes it too: named refusal
    // below instead of an unnamed BEL clash in the placer
    for (auto &cell : ctx->cells) {
        const CellInfo *ci = cell.second.get();
        auto b = ci->attrs.find(a_bel);
        if (ci->type == t_pll && b != ci->attrs.end())
            for (int k = 0; k < 4; k++)
                if (b->second.as_string() == site[k])
                    taken[k] = ci;
    }
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != t_pll)
            continue;
        const NetInfo *ref = ci->getPort(ctx->id("refclk"));
        const CellInfo *d = ref ? ref->driver.cell : nullptr;
        if (!d || !d->type.in(id_IOB, ctx->id("EG_PHY_PAD")) || ref->users.entries() != 1)
            continue;
        BelId pb = d->bel;
        auto pa = d->attrs.find(a_bel);
        if (pb == BelId() && pa != d->attrs.end())
            pb = ctx->getBelByNameStr(pa->second.as_string());
        if (pb == BelId())
            continue; // unconstrained pad: pll_src_init / the router decide after placement
        // the pad's source wire = the bel pin of the driving port (what getNetinfoSourceWire gives after placement)
        // (before assignArchInfo the map may be empty: default 1:1 cell:bel pin, as Arch::assignArchInfo)
        auto bp = d->cell_bel_pins.find(ref->driver.port);
        IdString pin = bp != d->cell_bel_pins.end() && !bp->second.empty() ? bp->second.front() : ref->driver.port;
        WireId src = ctx->getBelPinWire(pb, pin);
        if (src == WireId())
            log_error("PLL %s: refclk pad %s has no bel pin %s (pad classifier, batch 6 review 9)\n", ctx->nameOf(ci),
                      ctx->nameOf(d), pin.c_str(ctx));
        auto pf = pad_clock_func(src);
        int k = pf.second;
        if (pf.first != 'g' || k < 0 || k > 3)
            continue; // not a gpll pad
        auto b = ci->attrs.find(a_bel);
        if (b != ci->attrs.end() && b->second.as_string() != site[k])
            log_error("PLL %s: refclk %s = gpll%d pad as its only load, but fixed to %s (TD_ERROR off %s, F92 G2)\n",
                      ctx->nameOf(ci), ref->name.c_str(ctx), k, b->second.as_string().c_str(), site[k]);
        // batch 6 review 8: two PLLs from gpll<k>_clkin0 / clkin1 single loads both need site k
        if (taken[k] && taken[k] != ci)
            log_error("PLL %s: refclk %s = gpll%d pad as its only load, but PLL %s already takes %s: not TD-seen "
                      "(batch 6 review 8)\n",
                      ctx->nameOf(ci), ref->name.c_str(ctx), k, ctx->nameOf(taken[k]), site[k]);
        taken[k] = ci;
        ci->attrs[a_bel] = std::string(site[k]);
        log_info("PLL %s: gpll%d pad single load -> %s (F92 G2)\n", ctx->nameOf(ci), k, site[k]);
    }
}

// [clk] F92 G5: TD refuses a PLL whose refclk is a constant (SYN-8702 'PLL has const refclk', oracle g5_ref_gnd at all
// 4 sites); checked before pack_constants turns the tie into a GND-routed pin
// [clk] F92 G6: DYNCFG ENABLE (DRP) has a TD oracle only
// at X0Y0 (t_plldyn) -> such a PLL is fixed to that site; a BEL elsewhere has no oracle =
// refused
void EG4Impl::pack_pll_dyncfg()
{
    const CellInfo *first = nullptr;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != ctx->id("EG_PHY_PLL") || par_s(ci, "DYNCFG") != "ENABLE")
            continue;
        if (first) // review batch4 5: one oracle site -> a second DYNCFG PLL is refused here, not as a BEL clash
            log_error("PLL %s: second DYNCFG ENABLE PLL (first %s; TD oracle only X0Y0/PLL, F92 G6)\n", ctx->nameOf(ci),
                      ctx->nameOf(first));
        first = ci;
        auto b = ci->attrs.find(ctx->id("BEL"));
        if (b != ci->attrs.end() && b->second.as_string() != "X0Y0/PLL")
            log_error("PLL %s: DYNCFG ENABLE fixed to %s (TD oracle only X0Y0/PLL, F92 G6)\n", ctx->nameOf(ci),
                      b->second.as_string().c_str());
        ci->attrs[ctx->id("BEL")] = std::string("X0Y0/PLL");
    }
}

void EG4Impl::pack_pll_const_ref()
{
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        const NetInfo *r = ci->type == ctx->id("EG_PHY_PLL") ? ci->getPort(ctx->id("refclk")) : nullptr;
        if (r && r->driver.cell && r->driver.cell->type.in(id_GND, id_VCC))
            log_error("PLL %s: refclk tied to a constant (TD SYN-8702 refuses it, F92 G5)\n", ctx->nameOf(ci));
        if (ci->type == ctx->id("EG_PHY_PLL") && (!r || !r->driver.cell)) // batch-1 review 2 (REF_SEL 0000 = PIO2PLL_0)
            log_error("PLL %s: refclk open (no TD oracle, F92 G5)\n", ctx->nameOf(ci));
    }
}

void EG4Impl::pack()
{
    read_bels();
    pack_site_io();
    pack_io();
    pack_gclk();
    // G1 LIFT (s7_m1l: a BEL-pinned PLL on a T7 net off X40Y71 failed in the placer, unnamed): named refusal here
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        const NetInfo *r = ci->type == ctx->id("EG_PHY_PLL") ? ci->getPort(ctx->id("refclk")) : nullptr;
        auto b = ci->attrs.find(ctx->id("BEL"));
        if (r && g1_t7_nets.count(r->name) && b != ci->attrs.end()) {
            BelId bel = ctx->getBelByNameStr(b->second.as_string());
            if (bel == BelId() || !g1_t7_site(ctx->getBelLocation(bel)))
                // batch13 FIX 6: hunk tag [pack pin] (pll_src_init has its own tag)
                log_error("PLL %s on %s: [pack pin] pad reference %s needs REFCLK_10 (a0): TD-only, no silicon read "
                          "(confounded; validated only pad T7 into X40Y71)\n",
                          ci->name.c_str(ctx), b->second.as_string().c_str(), r->name.c_str(ctx));
        }
    }
    pack_osc();           // [clk] F92 G5
    pack_pll_const_ref(); // [clk] F92 G5
    pack_pll_dyncfg();    // [clk] F92 G6
    pack_init();          // [pack]
    if (pack_on('5'))
        pack_lut5(); // [pack]
    pack_constants();
    pack_luts();
    pack_clusters();
    if (pack_on('g') || pack_on('G'))
        pack_lutg(); // [pack]
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (!ci->type.in(id_LUT4, id_DFF, id_IOB, id_GND_DRV) && !is_site_cell(ci) &&
            !(pack_db && ci->type.in(id_LUT5_, id_LUT4G_))) // [pack]
            log_error("cell %s has unsupported type %s\n", ctx->nameOf(ci), ci->type.c_str(ctx));
    }
    int pairs = h.constrain_cell_pairs(pool<CellTypePort>{{id_LUT4, id_F}, {id_LUT5_, id_F}}, // [pack] LUT5 too
                                       pool<CellTypePort>{{id_DFF, id_D}}, 1);
    if (pack_db)
        pack_mpref(); // [pack]
    log_info("constrained %d LUT-FF pairs\n", pairs);
}

void EG4Impl::pack_init()
{
    id_LUT5_ = ctx->id("LUT5");
    id_LUT4G_ = ctx->id("LUT4G");
    id_I4_ = ctx->id("I4");
    pack_opt = opt_str("pack", "");
    if (pack_opt.empty() || pack_opt == "0")
        return;
    for (auto bel : ctx->getBels())
        if (ctx->getBelType(bel) == id_LUT4G_) {
            pack_db = true;
            break;
        }
    if (!pack_db)
        log_error("[pack] -o pack=%s needs a chip database built with EG4_PACKBELS=1 (no LUT4G bels)\n",
                  pack_opt.c_str());
    log_info("[pack] modes '%s'\n", pack_opt.c_str());
}

// parameter value as bits: nextpnr bit vector, "16'hXXXX" / "32'b..." string or plain binary digits
uint64_t EG4Impl::pack_bits(const Property &p) const
{
    if (!p.is_string) {
        uint64_t v = 0;
        for (size_t i = 0; i < p.str.size() && i < 64; i++)
            if (p.str[i] == Property::S1)
                v |= uint64_t(1) << i;
        return v;
    }
    std::string t = trim_s(p.as_string());
    size_t q = t.find('\'');
    if (q != std::string::npos && q + 1 < t.size()) {
        char b = char(std::tolower(t[q + 1]));
        return strtoull(t.substr(q + 2).c_str(), nullptr, b == 'h' ? 16 : b == 'b' ? 2 : b == 'o' ? 8 : 10);
    }
    uint64_t v = 0;
    for (char ch : t)
        if (ch == '0' || ch == '1')
            v = (v << 1) | uint64_t(ch == '1');
    return v;
}

// LUT data input I0..I3 / I4_ -> truth-table index bit 0..4 (callers pass only those ports)
int EG4Impl::lut_input_index(IdString p)
{
    return p == id_I0 ? 0 : p == id_I1 ? 1 : p == id_I2 ? 2 : p == id_I3 ? 3 : 4;
}

// fold the constant `value` into input bit `input` of a k-input LUT truth table (k = 4: LUT4, 5: LUT5)
uint64_t EG4Impl::lut_fold_n(uint64_t init, int input, int value, int k)
{
    uint64_t out = 0;
    for (int idx = 0; idx < (1 << k); idx++) {
        int src = (idx & ~(1 << input)) | (value << input);
        if ((init >> src) & 1)
            out |= uint64_t(1) << idx;
    }
    return out;
}

void EG4Impl::pack_lut5()
{
    const IdString ls = ctx->id("EG_PHY_LSLICE");
    static const char *pins[5] = {"a[0]", "b[0]", "c[0]", "d[0]", "e[0]"};
    std::vector<IdString> cand;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != ls || ci->attrs.count(ctx->id("BEL")) || ci->cluster != ClusterId() ||
            par_s(ci, "LSFMUX0") != "FUNC5")
            continue;
        bool ok = true;
        for (auto &pp : ci->params) {
            std::string k = pp.first.str(ctx);
            ok = ok && (k == "LSFMUX0" || k == "INIT_LUTF0" || k == "INIT_LUTG0");
        }
        for (auto &pt : ci->ports) {
            const NetInfo *n = pt.second.net; // yosys 'z' bits: an undriven input net / an output net nobody reads
            if (!n || (pt.second.type == PORT_IN ? !n->driver.cell : n->users.entries() == 0))
                continue;
            std::string k = pt.first.str(ctx);
            ok = ok && (k == "f[0]" || (k.size() == 4 && k.compare(1, 3, "[0]") == 0 && k[0] >= 'a' && k[0] <= 'e'));
        }
        if (ok)
            cand.push_back(ci->name);
    }
    const IdString ins[5] = {id_I0, id_I1, id_I2, id_I3, id_I4_};
    for (IdString nm : cand) {
        CellInfo *ci = ctx->cells.at(nm).get();
        uint64_t F = ci->params.count(ctx->id("INIT_LUTF0")) ? pack_bits(ci->params.at(ctx->id("INIT_LUTF0"))) : 0;
        uint64_t G = ci->params.count(ctx->id("INIT_LUTG0")) ? pack_bits(ci->params.at(ctx->id("INIT_LUTG0"))) : 0;
        CellInfo *l5 = ctx->createCell(ctx->idf("%s$lut5", nm.c_str(ctx)), id_LUT5_);
        for (int i = 0; i < 5; i++) {
            l5->addInput(ins[i]);
            ci->movePortTo(ctx->id(pins[i]), l5, ins[i]);
            if (l5->getPort(ins[i]) && !l5->getPort(ins[i])->driver.cell)
                l5->disconnectPort(ins[i]); // undriven ('z'): open pin, reads 1 (INIT normalised in pack_luts)
        }
        l5->addOutput(id_F);
        ci->movePortTo(ctx->id("f[0]"), l5, id_F);
        l5->params[id_INIT] = Property(int64_t(((G & 0xFFFF) << 16) | (F & 0xFFFF)), 32);
        for (auto &a : ci->attrs)
            l5->attrs[a.first] = a.second;
        for (auto &pt : ci->ports)
            ci->disconnectPort(pt.first);
        ctx->cells.erase(nm);
    }
    log_info("[pack] %d one-LUT5 LSLICE cells -> LUT5 cells\n", int(cand.size()));
}

// LUT5 INIT independent of unconnected inputs (they read 1, as pack_luts for LUT4)
void EG4Impl::pack_luts5()
{
    if (!pack_db)
        return;
    const IdString ins[5] = {id_I0, id_I1, id_I2, id_I3, id_I4_};
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_LUT5_)
            continue;
        uint64_t init = pack_bits(ci->params[id_INIT]);
        int mask = 0;
        for (int i = 0; i < 5; i++)
            if (ci->getPort(ins[i]))
                mask |= 1 << i;
        uint64_t out = 0;
        for (int idx = 0; idx < 32; idx++)
            if ((init >> (idx | (~mask & 31))) & 1)
                out |= uint64_t(1) << idx;
        ci->params[id_INIT] = Property(int64_t(out), 32);
    }
}

EG4Impl::SliceBudget EG4Impl::slice_budget()
{
    const IdString ls = ctx->id("EG_PHY_LSLICE"), ms = ctx->id("EG_PHY_MSLICE");
    SliceBudget sb;
    for (auto bel : ctx->getBels()) {
        IdString t = ctx->getBelType(bel);
        sb.lsites += t == ls;
        sb.msites += t == ms;
    }
    for (auto &cell : ctx->cells) {
        IdString t = cell.second->type;
        sb.lwhole += t == ls;
        sb.mwhole += t == ms;
        sb.n5 += t == id_LUT5_;
        sb.ng += t == id_LUT4G_;
    }
    return sb;
}

void EG4Impl::pack_mpref()
{
    const SliceBudget sb = slice_budget();
    const int lsites = sb.lsites, msites = sb.msites, lwhole = sb.lwhole, mwhole = sb.mwhole, n5 = sb.n5, ng = sb.ng;
    std::vector<CellInfo *> singles;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_LUT4 && !ci->attrs.count(ctx->id("BEL")))
            singles.push_back(ci);
    }
    int lhalves = 2 * (lsites - lwhole), mhalves = 2 * (msites - mwhole);
    int demand = n5 + 2 * ng + (int(singles.size()) - ng); // pair roots are LUT4 cells too
    int lfree = lhalves - n5 - ng;
    if (demand <= (lhalves + mhalves) * 85 / 100 || n5 + ng == 0)
        return;
    int want = int(singles.size()) - ng - std::max(0, lfree * 90 / 100);
    want = std::min(want, mhalves * 97 / 100);
    for (auto ci : singles) {
        if (int(pack_monly.size()) >= want)
            break;
        bool pair_root = false;
        for (auto ch : ci->constr_children)
            pair_root = pair_root || ch->type == id_LUT4G_;
        if (!pair_root)
            pack_monly.insert(ci->name);
    }
    log_info("[pack] LSLICE pressure: LUT demand %d of %d halves (%d LSLICE, %d MSLICE free); %d LUT5, %d pairs -> "
             "%d plain LUT4 cells kept to MSLICE halves\n",
             demand, lhalves + mhalves, lhalves, mhalves, n5, ng, int(pack_monly.size()));
}

// remap a LUT4's inputs onto the common pin order U (INIT rewritten; pins it does not use stay open for it)
void EG4Impl::lut_remap(CellInfo *c, const std::vector<NetInfo *> &U)
{
    const IdString ins[4] = {id_I0, id_I1, id_I2, id_I3};
    int init = get_init(c);
    NetInfo *old[4];
    for (int i = 0; i < 4; i++)
        old[i] = c->getPort(ins[i]);
    auto pos = [&](NetInfo *n) { return int(std::find(U.begin(), U.end(), n) - U.begin()); };
    int ni = 0;
    for (int idx = 0; idx < 16; idx++) {
        int oi = 0;
        for (int i = 0; i < 4; i++)
            oi |= (old[i] ? (idx >> pos(old[i])) & 1 : 1) << i;
        if ((init >> oi) & 1)
            ni |= 1 << idx;
    }
    for (int i = 0; i < 4; i++)
        if (old[i])
            c->disconnectPort(ins[i]);
    for (int j = 0; j < int(U.size()); j++)
        if (std::find(old, old + 4, U[j]) != old + 4) {
            if (!c->ports.count(ins[j]))
                c->addInput(ins[j]);
            c->connectPort(ins[j], U[j]);
        }
    c->params[id_INIT] = Property(ni, 16);
}

void EG4Impl::pack_lutg()
{
    const IdString ins[4] = {id_I0, id_I1, id_I2, id_I3};
    const IdString bel_attr = ctx->id("BEL");
    bool conn_only = pack_on('G');
    std::vector<CellInfo *> cand;
    std::vector<std::vector<NetInfo *>> nets;
    dict<IdString, int> cidx;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_LUT4 || ci->attrs.count(bel_attr) || ci->cluster != ClusterId() || !ci->getPort(id_F))
            continue;
        std::vector<NetInfo *> s;
        for (auto p : ins)
            if (NetInfo *n = ci->getPort(p))
                if (std::find(s.begin(), s.end(), n) == s.end())
                    s.push_back(n);
        if (s.empty())
            continue;
        cidx[ci->name] = int(cand.size());
        cand.push_back(ci);
        nets.push_back(s);
    }
    auto feeds_ff = [&](const CellInfo *c) {
        for (auto &u : c->getPort(id_F)->users)
            if (u.cell->type == id_DFF && u.port == id_D)
                return true;
        return false;
    };
    std::vector<bool> ff(cand.size());
    for (size_t i = 0; i < cand.size(); i++)
        ff[i] = feeds_ff(cand[i]);
    dict<IdString, std::vector<int>> users; // net -> candidate LUTs reading it
    for (size_t i = 0; i < cand.size(); i++)
        for (auto n : nets[i])
            users[n->name].push_back(int(i));
    std::set<std::pair<int, int>> seen;
    std::vector<std::array<int, 3>> pairs; // -score, a, b
    auto consider = [&](int a, int b) {
        if (a == b)
            return;
        if (a > b)
            std::swap(a, b);
        if (!seen.insert({a, b}).second)
            return;
        if (ff[a] && ff[b])
            return; // only one LUT of the half can feed its FF directly (no fx -> ffd pip in an LSLICE)
        std::vector<NetInfo *> u = nets[a];
        int shared = 0;
        for (auto n : nets[b]) {
            if (std::find(u.begin(), u.end(), n) != u.end())
                shared++;
            else
                u.push_back(n);
        }
        if (u.size() > 4)
            return;
        bool conn = std::find(nets[b].begin(), nets[b].end(), cand[a]->getPort(id_F)) != nets[b].end() ||
                    std::find(nets[a].begin(), nets[a].end(), cand[b]->getPort(id_F)) != nets[a].end();
        if (shared == 0 && !(conn_only && conn))
            return;
        pairs.push_back({-(2 * shared + int(conn)), a, b});
    };
    for (auto &u : users)
        if (u.second.size() <= 32)
            for (size_t i = 0; i < u.second.size(); i++)
                for (size_t j = i + 1; j < u.second.size(); j++)
                    consider(u.second[i], u.second[j]);
    if (conn_only)
        for (size_t a = 0; a < cand.size(); a++)
            for (auto &u : cand[a]->getPort(id_F)->users)
                if (cidx.count(u.cell->name))
                    consider(int(a), cidx.at(u.cell->name));
    std::sort(pairs.begin(), pairs.end());
    // LSLICE half budget: a pair needs an LSLICE half (a single LUT4 could also use an MSLICE half), so on a full
    // chip pairs must not crowd out the LUT5 cells and whole LSLICE cells: pairs <= 2 * (LSLICE sites - whole
    // LSLICE cells) - LUT5 cells - 3 % margin (-o pack_budget=N overrides)
    const SliceBudget sb = slice_budget();
    const int lsites = sb.lsites, lwhole = sb.lwhole, n5 = sb.n5;
    int budget = 2 * (lsites - lwhole) - n5;
    budget -= std::max(budget, 0) * 3 / 100;
    if (opt_has("pack_budget"))
        budget = pack_budget; // validated in init() (batch 6 review 11)
    std::vector<bool> used(cand.size());
    int npair = 0, nff = 0;
    for (auto &p : pairs) {
        int a = p[1], b = p[2];
        if (used[a] || used[b])
            continue;
        if (npair >= budget)
            break;
        used[a] = used[b] = true;
        if (ff[b])
            std::swap(a, b); // the LUT feeding a flip-flop takes LUTF (f -> ffd pip)
        CellInfo *f = cand[a], *g = cand[b];
        std::vector<NetInfo *> U = nets[a];
        for (auto n : nets[b])
            if (std::find(U.begin(), U.end(), n) == U.end())
                U.push_back(n);
        lut_remap(f, U);
        lut_remap(g, U);
        g->type = id_LUT4G_;
        f->cluster = f->name;
        f->constr_abs_z = false;
        g->cluster = f->name;
        g->constr_x = g->constr_y = 0;
        g->constr_z = 32;
        g->constr_abs_z = false;
        f->constr_children.push_back(g);
        for (auto &u : f->getPort(id_F)->users)
            if (u.cell->type == id_DFF && u.port == id_D && u.cell->cluster == ClusterId() &&
                !u.cell->attrs.count(bel_attr)) {
                u.cell->cluster = f->name;
                u.cell->constr_x = u.cell->constr_y = 0;
                u.cell->constr_z = 1;
                u.cell->constr_abs_z = false;
                f->constr_children.push_back(u.cell);
                nff++;
                break;
            }
        npair++;
    }
    log_info("[pack] %d LUT4 pairs -> LUTF + LUTG of one LSLICE half (%d with the LUTF's flip-flop), %d of %d LUT4 "
             "left single; %d candidate pairs, LSLICE half budget %d (%d sites, %d whole LSLICE cells, %d LUT5)\n",
             npair, nff, int(cand.size()) - 2 * npair, int(cand.size()), int(pairs.size()), budget, lsites, lwhole, n5);
}

// a DFF cell's control parameter with the cells_map.v default (CEMUX CE, SRMUX SR, SRMODE ASYNC, CLKMUX CLK, DFFMODE
// FF)
IdString EG4Impl::dff_par(const CellInfo *c, const char *k) const
{
    static const dict<std::string, std::string> dflt{
            {"CEMUX", "CE"}, {"SRMUX", "SR"}, {"SRMODE", "ASYNC"}, {"CLKMUX", "CLK"}, {"DFFMODE", "FF"}};
    return ctx->id(str_or_default(c->params, ctx->id(k), dflt.at(k)));
}

EG4Impl::CtrlSet EG4Impl::ctrl_norm(const CellInfo *c, bool ffused) const
{
    CtrlSet k;
    if (c->type == id_DFF) {
        k.clk = c->getPort(id_CLK);
        k.ce = c->getPort(id_CE);
        k.sr = c->getPort(id_SR);
        k.cemode = ctx->id(!k.ce ? "1" : dff_par(c, "CEMUX") == ctx->id("INV") ? "INV" : "CE");
        k.srmode_ = ctx->id(!k.sr ? "0" : dff_par(c, "SRMUX") == ctx->id("INV") ? "INV" : "SR");
        k.srmode = dff_par(c, "SRMODE");
        k.clkmux = dff_par(c, "CLKMUX");
        k.dffmode = dff_par(c, "DFFMODE");
        return k;
    }
    k.clk = c->getPort(ctx->id("clk"));
    k.ce = c->getPort(ctx->id("ce"));
    k.sr = c->getPort(ctx->id("sr"));
    std::string cm = par_s(c, "CEMUX"), sm = par_s(c, "SRMUX");
    k.cemode = ctx->id(cm == "1" ? "1" : cm == "INV" ? "INV" : (!k.ce && ffused) ? "OPEN" : "CE");
    k.srmode_ = ctx->id(sm == "0" ? "0" : sm == "INV" ? "INV" : (!k.sr && ffused) ? "0" : "SR");
    k.srmode = ctx->id(par_s(c, "SRMODE") == "SYNC" ? "SYNC" : "ASYNC");
    k.clkmux = ctx->id(par_s(c, "CLKMUX") == "INV" ? "INV" : "CLK");
    k.dffmode = ctx->id(par_s(c, "DFFMODE") == "LATCH" ? "LATCH" : "FF");
    return k;
}

// the same slice's two FFs share every slice-wide term: equal ce / sr nets and normalised settings (T1R-DFF-RAW:
// an open CE writes CEMUX 1 whatever CEMUX the DFF names, an open SR SRMUX 0); the clock is pair_clock_ok's
bool EG4Impl::ctrl_eq(const CtrlSet &a, const CtrlSet &b)
{
    return a.ce == b.ce && a.sr == b.sr && a.cemode == b.cemode && a.srmode_ == b.srmode_ && a.srmode == b.srmode &&
           a.clkmux == b.clkmux && a.dffmode == b.dffmode;
}

NEXTPNR_NAMESPACE_END
