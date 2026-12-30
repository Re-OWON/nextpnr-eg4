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

#ifndef HIMBAECHEL_EG4_H
#define HIMBAECHEL_EG4_H

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <tuple>

#include "himbaechel_api.h"
#include "himbaechel_helpers.h"
#include "log.h"
#include "nextpnr.h"
#include "util.h"

#ifndef HIMBAECHEL_CONSTIDS
#define HIMBAECHEL_CONSTIDS "uarch/eg4/constids.inc"
#endif
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

// ------------------------------------------------------------------ [legalize] netlist model
// The legalizer (pack.cc, EG4Impl::legalize_netlist) works on a context-free view of the top module as the yosys
// JSON writes it: cells with string parameters (bit vectors as binary text, MSB first) and bus ports of bits. A bit is
// a signal (net >= 0) or a constant '0' / '1' / 'x' (unconnected) / 'z' (open). EG4Impl::legalize() converts the
// context into this view and applies the result the way the JSON frontend would have imported the legalized netlist.
struct LgBit
{
    int net = -1;
    char c = 'x';
    static LgBit sig(int n)
    {
        LgBit b;
        b.net = n;
        b.c = 0;
        return b;
    }
    static LgBit k(char v)
    {
        LgBit b;
        b.c = v;
        return b;
    }
    bool is_sig() const { return net >= 0; }
    bool operator==(const LgBit &o) const { return net == o.net && c == o.c; }
    bool operator!=(const LgBit &o) const { return !(*this == o); }
    bool operator<(const LgBit &o) const { return net != o.net ? net < o.net : c < o.c; }
};

struct LgCell
{
    std::string name, type;
    std::map<std::string, std::string> params;
    std::map<std::string, std::vector<LgBit>> conn; // port base name -> bits (index 0 first)
    std::map<std::string, char> dirs;               // 'i' input, 'o' output, 'b' inout
    bool removed = false, added = false;
    // the parameter as text with surrounding blanks removed (yosys pads string values that look binary), else dflt
    std::string param(const std::string &key, const std::string &dflt) const;
    LgBit bit(const std::string &port, int i = 0) const; // 'x' when the port or the bit is missing
    bool is_output(const std::string &port) const;
};

struct LgDesign
{
    std::vector<LgCell> cells;   // in context order; added cells are appended
    std::set<int> top_bits;      // bits of top-level ports
    std::set<int> keep_bits;     // bits of nets with a keep attribute
    int n_nets = 0;              // signals 0 .. n_nets-1 exist; new signals are numbered from here (newbit order)
};

struct LgOptions
{
    std::string ripple_slice = "m"; // m: MSLICE ripples, l: LSLICE ripples, mix[:N]: chains of >= N bits as LSLICE
    bool ripple_ff = true;          // sum flip-flops into the ripple slice FFs
    bool lutg_pairs = false;        // LUT4 pairs with the same inputs -> one LSLICE half (LUTF + LUTG)
    bool ff_class_filter = false;   // LSLICE ripple FF folds only for the classes in ff_classes
    std::set<std::string> ff_classes;
};

struct LgStats
{
    int chains = 0, bits = 0, taps = 0, lslice_chains = 0, lut5 = 0, lut6 = 0, lutg_pairs = 0, inv_dropped = 0,
        ripple_ffs = 0, new_nets = 0;
    std::string error; // non-empty: the netlist has cell types the packer does not map
};

/*
 *  nextpnr himbaechel micro-architecture "eg4": Anlogic EG4X20 / EG4S20 (TangDynasty "eagle_20").
 *  The chip database is built outside nextpnr from the TD device database and passed with --chipdb (or compiled in,
 *  see CMakeLists.txt).
 *
 *  Cells understood by the packer (yosys EG4 synthesis script + its cell library):
 *    LUT4  (I0..I3, F, INIT[15:0])          -> slice LUT (MSLICE LUT0/1, LSLICE LUTF0/1)
 *    DFF   (D, CLK, CE?, SR?, Q)            -> slice flip-flop / latch; params DFFMODE, CLKMUX, CEMUX, SRMUX, SRMODE,
 *          REGSET (see cells_sim.v); all but REGSET are shared by the 2 registers of a slice
 *    $nextpnr_ibuf / $nextpnr_obuf / $nextpnr_iobuf (top ports) -> IOB (pin constraints: -o pins=FILE,
 *          lines "<port> <ball>", e.g. "clk T7" / "o[3] F15"; or LOC attribute on the port)
 *  Constants: LUT inputs on GND/VCC are folded into INIT; an unconnected LUT input reads 1 on the chip, so INIT
 *  is made independent of unconnected inputs. Other GND users are routed from the per-tile gnd wires (dedicated
 *  constant net); other VCC users get a LUT4 with INIT FFFF.
 */
struct EG4Impl : HimbaechelAPI
{
    ~EG4Impl() {};

    // -o option facade: every "set and equal to X" / "set, else default" read of ctx->args.options goes through these
    bool opt_has(const char *name) const { return ctx->args.options.count(name) > 0; }
    bool opt_is(const char *name, const char *val) const;
    std::string opt_str(const char *name, const char *def) const;
    po::options_description getUArchOptions() override;
    void init_database(Arch *arch) override;
    void init(Context *ctx) override;
    int get_init(const CellInfo *ci) const;
    std::vector<IdString> ddr_rm;
    // [route] -o pad_clk=FILE: stock (TD) routes a clock stub into the clk pin of some unregistered output pads
    // (e.g. an LCD pixel clock pad <- its own PLL net, another pad <- a LUT net; no function: the pin only feeds the
    // unused output register). Such a pad becomes the full EG_PHY_PAD cell (data on do[0]) whose clk pin joins the
    // named net, so a from-scratch build routes the same stub. Lines '<port> <net>' or '<port> =I' (the pad's own data
    // net).
    dict<std::string, std::string> pad_clk_map;
    pool<IdString> pad_clk_cells;
    bool pad_clk_read = false;
    void pad_clk_stub(CellInfo *ci);
    static const std::vector<std::pair<const char *, const char *>> iddrx2_params, iddrx2_inputs, iddrx2_outputs;
    static std::string iddrx2_refusal(const std::string &pad_mode, const std::string &input_delay,
                                      const std::string &asyncrst, const std::set<std::string> &connected);
    void pack_iddrx2(CellInfo *pad, CellInfo *reg);
    void pack_io();
    bool clean_open1(const CellInfo *uc, IdString port);
    int dff_noop_const(const CellInfo *uc, IdString port) const;
    void pack_constants();
    void pack_luts();
    bool is_site_cell(const CellInfo *ci) const;
    void read_bels();
    void pack_site_io();
    void pack_gclk();
    void pack_clusters();
    void pack_osc();
    void fix_gpll_single_load();
    void pack_pll_dyncfg();
    void pack_pll_const_ref();
    void pack() override;

    // ------------------------------------------------------------------ [legalize] yosys arith / wide LUTs -> slices
    //  AL_MAP_ADDER chains -> EG_PHY_MSLICE RIPPLE (2 bits per slice, fco -> fci; -o ripple_slice=l|mix[:N]: EG_PHY_LSLICE
    //  RIPPLE, 4 bits per slice), $lut WIDTH 5 -> LSLICE FUNC5, WIDTH 6 -> LSLICE FUNC6, sum flip-flops into the
    //  ripple slice FFs. Runs first in pack(); a netlist without AL_MAP_ADDER / $lut cells is taken as legalized.
    static LgStats legalize_netlist(LgDesign &d, const LgOptions &o);
    // LSLICE ripple FF config class "FFs,CLKMUX INV,ce routed,CEMUX INV,sr routed,SRMUX INV,SRMODE SYNC,REGSETs"
    // (e.g. "2,0,1,0,0,0,0,RR"), the key of -o ripple_ff_classes
    static std::string ripple_ff_class(int n, bool clk_inv, bool ce_routed, bool ce_inv, bool sr_routed, bool sr_inv,
                                       bool sync, const std::string &regsets);
    bool is_frontend_const(const CellInfo *ci) const;
    bool is_top_iobuf(const CellInfo *ci) const;
    void legalize();
    void legalize_reorder();

    // ------------------------------------------------------------------ [pack] denser LUT packing (-o pack=LETTERS)
    // Needs a chip database built with EG4_PACKBELS=1: LSLICE LUT bels (LUT4..7) get pin I4 on the half's e wire and
    // each LSLICE half a LUTG<n> bel (type LUT4G, z = LUT z + 32: the half's LUTG as a LUT4 of its own, same a..d
    // inputs as the LUTF bel, output fx). Default off. Letters:
    //   5  LUT5 cells: the one-LUT5 LSLICE cells of eg4_legalize.py (LSFMUX0 FUNC5 and nothing else) become
    //      fine-grained LUT5 cells (I0..I3 = a..d, I4 = e, INIT[15:0] = LUTF, INIT[31:16] = LUTG; f = e ? G : F) that
    //      the placer puts on any LSLICE half; its LUTG bel stays empty. (Before: one whole LSLICE per LUT5, the other
    //      half only for a LUT4 via [halves].) TD: 2,977 of 3,930 stock LOGIC LSLICEs use FUNC5 in both halves.
    //   g  LUTG pairs: two LUT4 cells with at most 4 distinct input nets and >= 1 shared input -> one LSLICE half:
    //      LUTF (output f, may feed its FF directly) + LUTG (cell type LUT4G, output fx), one common pin order (both
    //      INITs remapped), clustered (LUTG z = LUTF z + 32, the LUTF's FF z + 1). TD: 178 stock LSLICE halves use f
    //      and fx as two LUT4s. G: also pairs where one LUT drives the other but no input is shared.
    std::string pack_opt;
    bool pack_db = false;
    IdString id_LUT5_, id_LUT4G_, id_I4_;
    bool pack_on(char c) const { return pack_opt.find(c) != std::string::npos; }
    void pack_init();
    uint64_t pack_bits(const Property &p) const;
    static int lut_input_index(IdString p);
    static uint64_t lut_fold_n(uint64_t init, int input, int value, int k);
    void pack_lut5();
    void pack_luts5();
    // slice-site and whole-cell census shared by pack_mpref and the pair budget: LSLICE / MSLICE sites of the chip,
    // whole EG_PHY_LSLICE / MSLICE cells, LUT5 cells and LUTG (LUT4G_) cells
    struct SliceBudget
    {
        int lsites = 0, msites = 0, lwhole = 0, mwhole = 0, n5 = 0, ng = 0;
    };
    SliceBudget slice_budget();
    // LSLICE pressure: LUT5 / LUTG-pair cells can only use LSLICE halves, plain LUT4 cells any half. HeAP spreads LUT4
    // and LUT5 as one bucket, so on a nearly full chip LUT4 cells take the LSLICE halves the LUT5 cells need ("no BELs
    // remaining" for LUT5). When LUT demand > 85 % of the LUT halves, enough plain LUT4 cells are kept to MSLICE halves
    // (site_valid) that the rest fit into 90 % of the LSLICE halves left after LUT5 cells and pairs.
    pool<IdString> pack_monly;
    void pack_mpref();
    void lut_remap(CellInfo *c, const std::vector<NetInfo *> &U);
    void pack_lutg();

    // ------------------------------------------------------------------ validity
    // [halves] the one FF control-set normaliser (T1R-10): the slice-shared clk / ce / sr nets and the CE / SR mux,
    // SRMODE, CLKMUX and DFFMODE settings as eg4_bitgen.py writes them into the slice, for a DFF cell and for a whole
    // slice cell alike; half_ok compares the two, ctrl_eq two DFFs. Per kind (eg4_bitgen.py "DFF at FF<n>", [si]):
    //  DFF (params as cells_map.v emits them, defaults dff_par): CE open -> CEMUX 1, else INV if inverted, else CE;
    //    SR open -> SRMUX 0, else INV / SR; SRMODE / CLKMUX / DFFMODE as given (cells_map.v emits only the two words).
    //  whole cell (trimmed params; ffused = one of its FFs drives a user): its own CEMUX 1 / INV wins; else CE open
    //  with
    //    a used FF -> "OPEN" (never matches a DFF: eg4_bitgen.py refuses a new cell setting CEMUX on that slice, its
    //    hbad check "the whole cell's used FF has the default"), else CE; its own SRMUX 0 / INV wins, else SR open with
    //    a used FF -> 0 ([si] slice sr open -> SRMUX 0), else SR; SRMODE SYNC else ASYNC, CLKMUX INV else CLK,
    //    DFFMODE LATCH else FF.
    struct CtrlSet
    {
        const NetInfo *clk = nullptr, *ce = nullptr, *sr = nullptr;
        IdString cemode, srmode_, srmode, clkmux, dffmode;
    };
    IdString dff_par(const CellInfo *c, const char *k) const;
    CtrlSet ctrl_norm(const CellInfo *c, bool ffused) const;
    static bool ctrl_eq(const CtrlSet &a, const CtrlSet &b);
    // ctrl_norm of every DFF cell (by flat index): the same-slice compare in isBelLocationValid, the legaliser key,
    // half_ok and pair_clock_ok all read it
    std::vector<CtrlSet> ff_ctrl;

    void prePlace() override;

    // [halves] Unused halves of fixed whole-slice cells (decoded stock slices EG_PHY_MSLICE / LSLICE) for new LUT4 /
    // DFF cells. The chip is ~95 % full and has no free slice site in rows 28-62 of a deep-memory design, but the stock
    // slices there leave LUT / FF halves unused. Half k (LUT k / FF k of the slice) of a whole cell is free when:
    //  - the cell is not RIPPLE / RAMW / DPRAM (MODE), has no carry / DPRAM pins connected;
    //  LUT k: no a/b/c/d/e[k] input connected (also no constant tie), f[k] without users, no fx output of the cell
    //    used (fx muxes both halves: the unused half is a constant-0 input there), every INIT_LUT*k = 0,
    //    no LSFMUXk / LSFXMUXk (LSLICE), no MSFXMUX (MSLICE: both halves), no REGk_SD (F / FX feed FF k from the LUT);
    //  FF k: q[k] without users, mi[k] not connected, no REGk_SD; a REGk_REGSET of the cell must equal the new DFF's;
    //    the slice-shared clk / ce / sr nets and CEMUX / SRMUX / SRMODE / CLKMUX / DFFMODE must equal the new DFF's
    //    (normalised as the bitstream writes them), unless the cell uses no FF and sets none of them.
    // eg4_bitgen.py writes both cells' terms into the slice (union); its EG4_HALVES check re-verifies the merge.
    struct HalfInfo
    {
        bool lut_free[2] = {false, false}, ff_free[2] = {false, false};
        bool ctrl_free = false; // no FF used and no control setting: a new DFF sets them
        IdString regset[2];     // REGk_REGSET of the cell (empty: none)
        CtrlSet ctrl;           // ctrl_norm of the cell
    };
    bool halves_on = true, halves_damage = false; // halves_damage: -o debug=halves_damage
    dict<IdString, HalfInfo> half_info;
    static std::string trim_s(const std::string &v, bool lead = true);
    std::string par_s(const CellInfo *c, const char *k) const;
    bool init_nonzero(const CellInfo *c, const std::string &k) const;
    void halves_init();
    bool half_ok(const CellInfo *w, int z, const CellInfo *c) const;
    const CellInfo *ff_at(int x, int y, int n) const;
    const CellInfo *cell_at(int x, int y, int z) const;
    bool cell_clk(const CellInfo *c, const NetInfo *&clk) const;
    bool pair_clock_ok(int x, int y, int s) const;
    bool wires_free(BelId bel, const CellInfo *ci) const;

    // [ch2] MODE=DPRAM is one setting for BOTH MSLICEs of a tile (decoded TD builds: slice 1 of a DPRAM tile is
    // always DPRAM too, empty or the upper half of a 16x4 RAM; never logic, never flip-flops): with slice 0 (or 1)
    // a DPRAM, the LUTs of the other MSLICE become RAM cells written by the tile's RAMW port. So no LUT4 / DFF bels
    // and no non-DPRAM slice cell in MSLICE 0/1 of a tile holding a DPRAM cell. (Before: nextpnr put yosys LUT4s of
    // a deep-memory CH2 read mux into MSLICE1 of stock DPRAM tiles -> one CH2 sub-stream lost.)
    bool dpram_check = true;
    bool is_dpram(const CellInfo *c) const;
    bool dpram_tile(int x, int y) const { return is_dpram(cell_at(x, y, 16)) || is_dpram(cell_at(x, y, 17)); }
    bool dpram_pair_ok(int x, int y, int s) const;
    static bool clock_net_wire(const std::string &n);
    // [clk] FD7-GSA: wires an IOCLK bel's clko reaches downhill over clock-network wires (names as clk_est_init, plus
    // the IO-register clock muxes *clkswi*); built once per bel at first use (placement runs before preRoute's
    // clk_est_glob)
    mutable dict<BelId, pool<WireId>> ioclk_reach_cache;
    const pool<WireId> &ioclk_reach(BelId bel) const;
    bool site_valid(BelId bel) const;
    bool isBelLocationValid(BelId bel, bool explain_invalid) const override;
    IdString getBelBucketForCellType(IdString cell_type) const override;
    bool isValidBelForCellType(IdString cell_type, BelId bel) const override;
    bool dsp_phantom(BelId bel) const;
    void configurePlacerStatic(PlacerStaticCfg &cfg) override;
    void configurePlacerHeap(PlacerHeapCfg &cfg) override;
    std::vector<int> ff_ctrl_id;
    std::string getDefaultRouter() const override { return "router2"; }

    // Constant (GND) nets are routed backwards from each sink to the nearest gnd wire of any tile; the A* estimate
    // towards the GND_DRV bel at X0Y0 would drag the search across the chip, so it is 0 for that wire.
    WireId gnd_root;
    // [timing3] -o predict=C,KX,KY|fit: the placer's pre-route connection delay. himbaechel's default (100 ps per
    // tile, no constant) makes every unrouted hop ~370 ps too fast, so multi-level paths look shorter than they are
    // and HeAP / SA criticality is skewed towards long single hops. fit (PREDICT-FIT, default fd34e-g: cap125
    // conservative median +0.40 vs +0.11-0.16 ns over 6 seeds); -o predict=base = himbaechel's.
    // PNR-QOR knee: -o predict=C,KX,KY,B,K2X,K2Y = per-axis slope K2 after B tiles (our router takes long hops
    // on long lines: routed delay ~73 ps/tile to ~12 tiles, ~35 after; the linear fit overestimates >= 24 tiles);
    // B 0 = linear. Default since fd34h (fold): the L1 knee 250,92,91,4,40,38 (pnr.sh PNR_PREDICT default of
    // fd34f); fit = 371,77,71.
    int pred_c = 250, pred_kx = 92, pred_ky = 91, pred_b = 4, pred_k2x = 40, pred_k2y = 38;
    static int knee_axis(int d, int k, int k2, int b)
    {
        return b == 0 ? k * d : k * std::min(d, b) + k2 * std::max(d - b, 0);
    }
    delay_t predictDelay(Loc src_loc, IdString src_pin, Loc dst_loc, IdString dst_pin) const override;
    delay_t estimateDelay(WireId src, WireId dst) const override;
    // [upstream] calibrated A* estimate (upstream: gowin.cc / ecp5 arch.cc estimateDelay piecewise per-axis shape;
    // xilinx.cc / ecp5 use the tile where a long wire really goes, not its canonical tile)
    int est_c = -1, est_k1 = 0, est_k2 = 0, est_b = 0;
    bool est_ends = false;
    int pack_budget = -1;                         // -o pack_budget (batch 6 review 11)
    dict<WireId, std::array<int16_t, 4>> est_box; // wire -> x0,y0,x1,y1 of its downhill pips (only if != own tile)
    delay_t est_axis(int d) const { return est_k1 * std::min(d, est_b) + est_k2 * std::max(d - est_b, 0); }
    delay_t est_delay(WireId src, WireId dst) const;
    void est_init();
    // [route] per tile type and wire: bit 0 = global / IO clock network wire, bit 1 = clock sink (as the bounding box
    // rule in getRouteBoundingBox); built once in preRoute, read-only while routing (thread-safe)
    std::vector<std::vector<uint8_t>> clk_est_glob;
    bool clk_wire_flag(WireId w, uint8_t bit) const;
    void clk_est_init();
    void postPlace() override;
    bool drc_is_gnd(const NetInfo *n) const;
    void drc_check();
    // [hold] P14m2r (RULES F-HOLD): post-route hold repair. Every data sink arc from a register output to a
    // hold-checked input on the same clock net and edge is timed with the PLAN rule: data (clock-to-out min, BRAM 0.5 x
    // max, + route min) x HOLD_DERATE 0.5; clock = non-common branches (getClockPairLatency, CRPR) at ONE corner with
    // CLK_OCV 0.05, worst of 0.5 x min / min / max; HOLD max underated. An arc below +0.05 ns is ripped up back to its
    // branch point and re-routed by a search keeping the route min >= the needed value at the lowest route max (setup).
    // Not handled here (counted in the summary): combinational drivers, other clock net / opposite edge pairs.
    // sta_dec on the decoded dec.sdf stays the only judge; setting eg4/hold_repair=0 turns the pass off.
    static constexpr int HOLD_TARGET_PS = 50;
    std::array<long, 4> pip_td4(PipId p, int fo) const;
    void pip_td(PipId p, int fo, int &mn, int &mx) const;
    int net_fanout(WireId w, const NetInfo *ni) const;
    // [timing4] the one routed-tree walk: from wire `from` up the net's bound pips to `src`, calling
    // per_pip(pip's dst wire, pip_td4 at the pip's source-node fanout as routed now) per pip, sink side first.
    // Loop guard: an acyclic walk visits distinct wires of ni->wires, so more steps than ni->wires.size() = a loop.
    // true = src reached; false = a wire off the net, a wire without a pip, or a loop (per_pip has seen the pips so
    // far)
    template <typename F> bool td_walk_up(const NetInfo *ni, WireId from, WireId src, F &&per_pip) const
    {
        size_t steps = 0;
        for (WireId cur = from; cur != src;) {
            auto it = ni->wires.find(cur);
            if (it == ni->wires.end() || it->second.pip == PipId() || ++steps > ni->wires.size())
                return false;
            PipId p = it->second.pip;
            WireId ps = ctx->getPipSrcWire(p);
            per_pip(cur, pip_td4(p, net_fanout(ps, ni)));
            cur = ps;
        }
        return true;
    }
    bool td_sink_route(const NetInfo *ni, const PortRef &sink, std::array<long, 4> &sum,
                       std::vector<std::pair<WireId, std::array<long, 4>>> *path) const;
    bool hold_arc_slack(const NetInfo *ni, const PortRef &usr, int route_min, int &slack, bool &untimed) const;
    bool hold_reroute(NetInfo *ni, const PortRef &usr, int need, std::string &why);
    void hold_repair();
    void postRoute() override;

    // Clock nets stay on the global network: the fabric entry clk0/1 <- local2..5 is refused for nets that drive
    // clock pins (TD's timing class x0_clk is real, but a partly fabric-routed clock gives skew / hold failures)
    pool<IdString> clock_nets;
    // [clk] F92 G2: PLL reference / feedback sources by net class, TD-seen only (TD oracles t_pll_x*y*, t_pllfab_*,
    // t_casc*_*: a PLL output or a fabric net enters refclk_11 at every site; a pad net enters any PLL over the global
    // network into refclk_11 unless TD takes PIO2PLL (pad on the PLL's PIO2PLL sides, own gpll pad as single load;
    // G4 review 3 + 2, f92_g4y71_scan.py: same at y0 and y71); fbclk = the PLL's own clkc[k] (G5)). Other classes
    // are refused: config error at preRoute or a refused pip, never a silent route. An EG_PHY_GCLK in front of a PLL
    // pin is merged at pack (pack_gclk) before this runs: a pad behind a GCLK is the pad-direct case (g2exit d), and a
    // gclkio pad net that drove a GCLK (gclk_pad_nets) takes TD's fabric input a0 (REFCLK_10) at every site (F92 G1).
    pool<IdString> pad_ref_nets;  // nets from a pad into a PLL refclk
    pool<IdString> gclk_pad_nets; // F92 G1: pad nets that drove an explicit EG_PHY_GCLK (pack_gclk)
    pool<IdString> g1_t7_nets;    // G1 LIFT: pad T7 nets that drove an explicit GCLK (a0 at X40Y71 only)
    static Loc pll_loc(int k);
    static int pll_index(Loc l) { return l.y == 71 ? (l.x < 20 ? 1 : 2) : (l.x < 20 ? 0 : 3); }
    static bool g1_t7_site(Loc l);
    bool pll_user_in_tile(const NetInfo *net, Loc l, IdString port = IdString()) const;
    std::string pip_dst_local(PipId p) const;
    std::pair<char, int> pad_clock_func(WireId src) const;
    dict<IdString, std::pair<char, int>> pad_ref_func; // pad reference net -> clock function: ('s'ide letter of
                                                       // gclkio<s>_<n> | 'g' of gpll<k>_clkin<i>, n | k)
    std::vector<std::vector<int8_t>> pllref_kind;      // per tile type, per pip: 1 = PLLREF pip from refclk_11,
    void pll_src_init();
    bool pll_ref_refused(PipId pip, const NetInfo *net) const;
    // F92 G1 (TD f92_refs REFCLK_10 rows): the fabric input a0 into PLL refclk is TD's route for (a) a gclkio pad
    // reference that also drives an explicit EG_PHY_GCLK (g1g_* 128/128 every site; g1_gfb: a GCLK on the feedback
    // alone does not) and (b) a gpll<k>_clkin pad with fabric loads into another PLL, or into its own PLL at pll2 (g4
    // 26/26; g1g_* gpll with explicit GCLK identical, f92_gpll_scan.py); every other net is refused on a0
    bool pll_ref_a0(PipId pip, const NetInfo *net) const { return pll_ref_a0_at(ctx->getPipLocation(pip), net); }
    bool pll_ref_a0_at(Loc l, const NetInfo *net) const;
    bool a0_ref_at_tile(PipId pip, const NetInfo *net) const;
    bool a0_ref_net(const NetInfo *net) const;
    bool own_gpll_fabric_ref(PipId pip, const NetInfo *net) const;
    // [clk] -o clk_dedicated=1: a clock from a clock-capable pad (pad O wire with a pip into gclkio* / dpclkio*;
    // not gpll*) takes its dedicated premux path as TD does; the fabric entries into the global network
    // (premux / centre-mux / csb pibclk*) are refused for it (default off: router's choice)
    pool<IdString> dedicated_clk_nets, w_pibclk_entry;
    void clk_dedicated_init();
    // [clk] -o clk_constraints=FILE: clock-network choices from outside (no design special cases in the code).
    // Lines (# comments):  net <NAME|src:X<x>Y<y>/<wire>> gclk <n>[,<n>..]   global track(s) of that net
    //                      net <..> vtk <k>[,<k>..]|pibclk                  centre-mux source(s) of its hpspx
    //                      net <..> iolclk tileclk|iogclk|ioclkbk           IO-register clock source ([io][sp]clkswi)
    // The router may use only pips that agree with them (eg4_clkcons.py writes such a file from a decoded design).
    struct ClkCons
    {
        pool<int> tracks, vtks;
        bool pibclk = false;
        std::string iolclk;
    };
    dict<IdString, ClkCons> clk_cons;
    static int parse_int_tok(const std::string &fn, int lineno, const std::string &tok);
    static int trailing_index(const std::string &b, const char *pre, size_t &end);
    static std::string wire_base(const std::string &n);
    static int track_of(const std::string &b);
    bool clk_cons_ok(PipId pip, const NetInfo *net) const;
    void clk_cons_init();
    IdString w_clk0, w_clk1;
    pool<IdString> w_local;
    // [route] LUT input permutation (chip database built with EG4_LUTPERM=1): pips <phys><n> -> lp_<log><n> of type
    // PERM. perm_kind[tile type][pip] = 0 (no PERM pip), 1 (identity), 2 + n (non-identity, LUT half n); a non-identity
    // pip is allowed only if LUT half n of that tile may be permuted (perm_ok, set in perm_init after placement:
    // not RIPPLE / DPRAM / RAMW, no carry pins in use). eg4_bitgen.py permutes the INITs accordingly.
    std::vector<std::vector<int8_t>> perm_kind;
    std::vector<uint8_t> perm_ok; // tile * 8 + n
    bool perm_db = false;
    // [route] with -o pad_clk: the clk0 / clk1 wires of IO tiles (pad clk pins, shared by two IOL sites) are not
    // route-throughs (clk0 -> e1beg2 etc.): a net passing there shows on a pad's clk pin, which stock leaves open
    // (seen: exmc_a19 via X0Y28/clk0 -> pad_iol4_l_x0y29_3.clk). Pips clk0/1 -> *clkswi* (IO register clocks) stay.
    std::vector<std::vector<uint8_t>> padclk_thru; // [tile type][pip] = 1: blocked
    bool padclk_thru_on = false;
    void padclk_thru_init();
    // [pnr] silicon si13 vs si11 ([si] 2026-11-09): a clock that enters the global network, leaves it through a tile
    // clock mux (clk0 / clk1 -> fabric) and re-enters through a premux / centre-mux pibclk delivers no usable edge.
    // A fabric-driven net never needs to leave the global network into the fabric (its data sinks are reachable from
    // the source), so for fabric-driven CLOCK nets (clock_nets) the pips clk0 / clk1 -> fabric (any destination that
    // is not clk_s* / *clkswi*) are refused. Data nets keep global route-throughs (silicon-proven f12s1 exmc_d11;
    // refusing them changed smoke t_cov: CEMUX terms on PIB slices). Pad / PLL clocks may leave (stock: clocks into LUT
    // inputs), and their pibclk re-entry is refused by -o clk_dedicated where a dedicated path exists; DRC R11 checks
    // decodes. -o clk_reentry=1: old behaviour.
    std::vector<std::vector<uint8_t>> clk_exit;
    bool clk_exit_on = false;
    void clk_exit_init();
    // [pnr2] si13 re-entry, second form: a premux / centre-mux fabric entry pibclk<k> IS a routing tile's clk0 / clk1
    // node (eg4_chipdb unions, e.g. premux_x19y0 pibclk0 = X19Y0/clk0, ctmux pibclk*1 = clk0). A net already on the
    // global network that takes that tile's clk0/1 <- gclk<n> pip re-enters the network there: exactly si13's dead
    // clock (global -> X16Y0/clk0 -> premux pibclk2 -> global). TD does it (t_csb2 / t_bufgmux, not silicon-tested);
    // our t_latch did it (DRC R11). The pips gclk* -> such a clk0/1 node are refused unless the net has a cell pin in
    // that tile (then the global feeds the tile's own sinks); clock nets only (data route-throughs of TD's t_cov use
    // such pips: DRC R11 WARNING). Off with -o clk_reentry=1 (as clk_exit).
    // The fabric entry itself (local -> clk0/1 of such a node -> pibclk, si11 k9: works) stays allowed for clock nets
    // (the clock-net rule below otherwise refuses clk0/1 <- local): it is the only fabric path into premux-only
    // inputs such as the CSB / BUFGMUX (TD t_csb2 reaches them by re-entry instead).
    std::vector<uint8_t> reentry_tile; // tile index -> has a refused pip
    pool<PipId> reentry_pips, entry_local_pips;
    void clk_reentry_init();
    bool reentry_refused(PipId pip, const NetInfo *net) const;
    bool fabric_driven(const NetInfo *net) const;
    void perm_init();
    bool checkPipAvailForNet(PipId pip, const NetInfo *net) const override;
    void route_settings();
    void preRoute() override;
    void configureRouter2(Router2Cfg &cfg) override;

    // ------------------------------------------------------------------ [timing] exact TD speed model
    // Routing: per pip the TimingLib table of its chipdb timing class at the fanout of its source node (bound pips
    // of this net leaving it; buckets <= 2, 4, 8, 12, more), rise and fall summed separately (SDF max = max of the
    // two sums, min = min). Cells: TD's IOPATH value for the cell's
    // type + configuration + pin pair (eg4_iopath.json, learned from TD SDFs). Used by STA, --sdf and the router's
    // timing analysis when -o td_timing=FILE is given.
    struct TdBucket
    {
        int bp;
        int r[4];
    };
    std::vector<std::vector<TdBucket>> td_pip;
    dict<std::string, std::array<int, 3>> td_iop, td_iop_generic;
    // ENVELOPE RULE (one rule, two implementations: = prjeagle.sta.sdf widen): an IOPATH value that stands for several
    // learned keys is their smallest min and largest typ / max, never the triple of one key
    static void td_widen(std::array<int, 3> &acc, const std::array<int, 3> &v);
    dict<std::string, std::vector<std::pair<std::vector<std::string>, std::array<int, 3>>>> td_iop_list;
    pool<std::string> td_sig_known;
    pool<std::string> td_kv_seen; // [timing] "TYPE\tK=V" of every learned configuration (I and C lines)
    bool td_kv_default(const CellInfo *ci, const std::string &k, const std::string &val) const;
    dict<std::string, std::string> td_kv_shared; // "TYPE\tK=V1" and "TYPE\tK=V2" -> "V1|V2" of a learned "K=V1|V2"
    void td_kv_learn(const std::string &ty, const std::string &kv);
    const std::string &td_key_value(const std::string &ty, const std::string &k, const std::string &val) const;
    dict<std::string, int> td_chk; // "TYPE\tFULLSIG\tSETUP|HOLD\tpin\tclk" -> ps
    struct TdChk
    {
        std::string clk;
        int setup, hold;
        bool has_setup = false, has_hold = false; // a line gave the value (a learned 0 is a check, not "none")
    };
    dict<std::string, std::vector<TdChk>> td_chkin, td_chkin_gen; // TYPE\tFULLSIG\tpin / TYPE\tpin
    // [timing3] second fallback level: TYPE\tpin\tREL, REL = the settings that change this pin's check (oracle t_unl:
    // async sr 202 / 9 ps vs the SYNC 273 / -55; c / d with an FX register 476 vs 671)
    dict<std::string, std::vector<TdChk>> td_chkin_gen2;
    static std::string td_relkey(const std::string &pin, const std::string &sig);
    dict<std::string, std::vector<std::string>> td_regout; // TYPE\tSIG|*\tout -> clock pins (sorted)
    pool<std::string> td_combout, td_combin;               // TYPE\tSIG|*\tpin
    pool<std::string> td_iop_sigs;                         // TYPE\tSIG with at least one IOPATH line
    bool td_role_exact(const char *ty, const std::string &sig) const; // roles of a learned hard block: its own lines only
    mutable dict<IdString, std::string> td_sigfull_cache;

    // "K=V;K=V" of the cell parameters (sorted; string values without trailing spaces: TD-form netlists pad some;
    // settings that are a decode default dropped) except those skip(key) names; the one loop behind td_signature_full
    // and td_signature
    template <class Skip> std::string td_sig_build(const CellInfo *ci, Skip skip) const
    {
        const char *ty = td_type(ci->type, ctx);
        const bool hard = ty && td_hard_block(ty);
        std::map<std::string, std::string> kv; // sorted by name
        for (auto &p : ci->params) {
            const std::string k = p.first.str(ctx);
            if (k.rfind("INIT", 0) == 0 || (!hard && skip(k)))
                continue;
            std::string val =
                    trim_s(p.second.is_string ? p.second.as_string() : std::to_string(p.second.as_int64()), false);
            if (ty)
                val = td_key_value(ty, k, val);
            if (!hard && td_kv_default(ci, k, val)) // [timing]
                continue;
            kv[k] = val;
        }
        if (hard) {
            td_hard_config(ty, kv); // needs every setting, so skip() comes after it
            for (auto it = kv.begin(); it != kv.end();)
                it = skip(it->first) ? kv.erase(it) : std::next(it);
        }
        std::string sig;
        for (auto &e : kv)
            sig += (sig.empty() ? "" : ";") + e.first + "=" + e.second;
        return sig;
    }
    const std::string &td_signature_full(const CellInfo *ci) const;
    mutable dict<IdString, std::string> td_sigchk_cache;
    const std::string &td_signature_chk(const CellInfo *ci) const;
    bool td_exact = false;
    mutable dict<IdString, std::string> td_sig_cache;
    mutable pool<std::string> td_pad_nodata; // [P14f] PAD signature + arc warned once
    // HARD BLOCK RULE (one rule, two implementations: = prjeagle.sta.sdf HARD_BLOCKS): the worst learned value is no bound
    // for a type whose internal registers move the delay by nanoseconds (DSP a / b SETUP 100 with input registers, 3663
    // without): exact key or no timing, no fallback of any kind. One 'td_hard_nodata' warning per signature + arc or
    // pin, also for a used output a learned key has no line for ("IOPATH * -> out"); none for an input that is
    // combinational in the learned key. The cell is untimed there: a run with such a warning must fail until the
    // configuration is learned.
    static bool td_hard_block(const std::string &ty);
    void td_hard_refuse(const CellInfo *cell, const std::string &sig, const std::string &what, IdString p1,
                        IdString p2) const;
    mutable pool<std::string> td_hard_nodata;
    // HARD KEY RULE: a hard block is looked up under the settings the decoder shows, as the STA does
    static void td_hard_config(const std::string &ty, std::map<std::string, std::string> &par);
    static std::vector<std::string> td_pin_mux(const std::string &pin);
    bool td_hard_pin_idle(const CellInfo *cell, IdString pin) const;

    static std::vector<std::string> split_sig(const std::string &sig);
    static std::string td_pin_generic(const std::string &p);
    void td_load(const std::string &fn);
    static const char *td_type(IdString t, const Context *ctx);
    const std::string &td_signature(const CellInfo *ci) const;
    void td_keys_dump(const std::string &fn) const; // -o td_keys=FILE: the lookup keys of the hard blocks
    bool td_cell_arc(const CellInfo *cell, IdString from, IdString to, std::array<int, 3> &v) const;
    bool getCellDelay(const CellInfo *cell, IdString fromPort, IdString toPort, DelayQuad &delay) const override;
    const std::vector<TdChk> *td_checks(const CellInfo *cell, const char *ty, const std::string &pn) const;
    bool td_fallback_ok(const CellInfo *cell, const char *ty, const std::string &pn) const;
    bool td_out_clocks(const CellInfo *cell, const char *ty, const std::string &pn,
                       std::vector<std::string> &out) const;
    static bool td_is_clock_pin(const std::string &pn);
    TimingPortClass getPortTimingClass(const CellInfo *cell, IdString port, int &clockInfoCount) const override;
    TimingPortClass td_port_class(const CellInfo *cell, IdString port, int &clockInfoCount) const;
    TimingClockingInfo getPortClockingInfo(const CellInfo *cell, IdString port, int index) const override;
    bool getArcDelayOverride(const NetInfo *ni, const PortRef &sink, DelayQuad &delay) const override;
    bool td_route_path(const NetInfo *ni, const PortRef &sink,
                       std::vector<std::pair<WireId, std::array<long, 4>>> &path) const;
    bool getClockPairLatency(const NetInfo *ni, const PortRef &launch, bool launch_fall, const PortRef &capture,
                             bool capture_fall, DelayPair &launch_lat, DelayPair &capture_lat) const override;
    // ------------------------------------------------------------------ [timing] end

    BoundingBox getRouteBoundingBox(WireId src, WireId dst) const override;

  private:
    HimbaechelHelpers h;
};

NEXTPNR_NAMESPACE_END

#endif
