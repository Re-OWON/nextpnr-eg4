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

// Chip-database-free tests of the EG4 uarch's static helpers (LUT constant folding, clock track names, speed-model
// pin keys, placer delay estimate, netlist legalizer on the context-free model).

#include "gtest/gtest.h"
#include "uarch/eg4/eg4.h"

USING_NEXTPNR_NAMESPACE

TEST(EG4Helpers, lut_input_index)
{
    EXPECT_EQ(EG4Impl::lut_input_index(id_I0), 0);
    EXPECT_EQ(EG4Impl::lut_input_index(id_I1), 1);
    EXPECT_EQ(EG4Impl::lut_input_index(id_I2), 2);
    EXPECT_EQ(EG4Impl::lut_input_index(id_I3), 3);
    EXPECT_EQ(EG4Impl::lut_input_index(id_F), 4); // anything else = the LUT5 input
}

TEST(EG4Helpers, lut4_fold)
{
    const uint64_t and2 = 0x8888;                             // F = I0 & I1
    EXPECT_EQ(EG4Impl::lut_fold_n(and2, 1, 1, 4), 0xAAAAULL); // I1 = 1 -> F = I0
    EXPECT_EQ(EG4Impl::lut_fold_n(and2, 1, 0, 4), 0ULL);      // I1 = 0 -> F = 0
    EXPECT_EQ(EG4Impl::lut_fold_n(and2, 0, 1, 4), 0xCCCCULL); // I0 = 1 -> F = I1
    // folding an input the function does not depend on leaves it unchanged
    EXPECT_EQ(EG4Impl::lut_fold_n(and2, 3, 0, 4), and2);
    EXPECT_EQ(EG4Impl::lut_fold_n(and2, 3, 1, 4), and2);
}

TEST(EG4Helpers, lut5_fold)
{
    const uint64_t i4 = 0xFFFF0000ULL; // F = I4
    EXPECT_EQ(EG4Impl::lut_fold_n(i4, 4, 1, 5), 0xFFFFFFFFULL);
    EXPECT_EQ(EG4Impl::lut_fold_n(i4, 4, 0, 5), 0ULL);
    EXPECT_EQ(EG4Impl::lut_fold_n(i4, 0, 1, 5), i4);
}

TEST(EG4Helpers, clock_track_names)
{
    EXPECT_EQ(EG4Impl::wire_base("X1Y2.gclk3"), "gclk3");
    EXPECT_EQ(EG4Impl::wire_base("gclk3"), "gclk3");
    EXPECT_EQ(EG4Impl::track_of("gclk7"), 7);
    EXPECT_EQ(EG4Impl::track_of("hpspx10"), 10);
    EXPECT_EQ(EG4Impl::track_of("hspx3"), 3);
    EXPECT_EQ(EG4Impl::track_of("iogclk2"), 2);
    EXPECT_EQ(EG4Impl::track_of("gclk3x"), -1); // gclk tracks take no suffix
    EXPECT_EQ(EG4Impl::track_of("lut0"), -1);
    size_t end = 0;
    EXPECT_EQ(EG4Impl::trailing_index("vpbx12a", "vpbx", end), 12);
    EXPECT_EQ(end, 6U);
    EXPECT_EQ(EG4Impl::trailing_index("vpbx", "vpbx", end), -1);
}

TEST(EG4Helpers, speed_model_pin_keys)
{
    std::array<int, 3> v{3291, 3888, 3888};
    EG4Impl::td_widen(v, {791, 933, 933}); // the min of the fast key, the max of the slow one
    EXPECT_EQ(v, (std::array<int, 3>{791, 3888, 3888}));
    for (const char *ty : {"DSP", "FIFO", "EMB_32K", "BRAM"})
        EXPECT_TRUE(EG4Impl::td_hard_block(ty));
    EXPECT_FALSE(EG4Impl::td_hard_block("LSLICE"));
}

TEST(EG4Helpers, hard_block_key)
{
    using Par = std::map<std::string, std::string>;
    auto key = [](const char *ty, Par p) {
        EG4Impl::td_hard_config(ty, p);
        return p;
    };
    // PDPW8K shares the READBACK=OFF bit: not in the key; DP8K shows it; ON is another configuration
    EXPECT_EQ(key("BRAM", {{"MODE", "PDPW8K"}, {"READBACK", "OFF"}, {"RESETMODE", "SYNC"}}),
              (Par{{"MODE", "PDPW8K"}, {"RESETMODE", "SYNC"}}));
    EXPECT_EQ(key("BRAM", {{"MODE", "PDPW8K"}, {"READBACK", "ON"}}).count("READBACK"), 1u);
    EXPECT_EQ(key("BRAM", {{"MODE", "DP8K"}, {"DATA_WIDTH_A", "9"}, {"CEAMUX", "SIG"}}),
              (Par{{"READBACK", "OFF"}, {"RESETMODE", "SYNC"}}));
    // a setting nobody learned stays in the key
    EXPECT_EQ(key("BRAM", {{"REGMODE_A", "OUTREG"}}).count("REGMODE_A"), 1u);
    // a register parameter left out is an enabled register; a disabled one has no bit
    EXPECT_EQ(key("DSP", {}).at("INPUTREGA"), "ENABLE");
    EXPECT_EQ(key("DSP", {{"INPUTREGA", "DISABLE"}}).count("INPUTREGA"), 0u);
    EXPECT_EQ(key("FIFO", {{"AE", "96"}, {"READBACK", "OFF"}}), (Par{{"MODE", "FIFO8K"}}));
    EXPECT_EQ(EG4Impl::td_pin_mux("cea"), (std::vector<std::string>{"CEAMUX"}));
    EXPECT_EQ(EG4Impl::td_pin_mux("csa[1]"), (std::vector<std::string>{"CSA1MUX", "CSA1"}));
}

TEST(EG4Helpers, iddrx2_fold)
{
    using Pins = std::vector<std::pair<std::string, std::string>>;
    auto list = [](const std::vector<std::pair<const char *, const char *>> &v) { return Pins(v.begin(), v.end()); };
    // the pad settings of a vendor bitstream with this register; q0 is the first bit of a word
    EXPECT_EQ(
            list(EG4Impl::iddrx2_params),
            (Pins{{"MODE", "IN"}, {"IDDRMODE", "DDRX2"}, {"INCEMUX", "1"}, {"INRSTMUX", "RST"}, {"SRMODE", "ASYNC"}}));
    // the bit clock only on isclk, the word clock on the two other clock pins
    EXPECT_EQ(list(EG4Impl::iddrx2_inputs),
              (Pins{{"sclk", "isclk"}, {"pclk", "clk"}, {"pclk", "ipclk"}, {"rst", "rst"}}));
    EXPECT_EQ(list(EG4Impl::iddrx2_outputs),
              (Pins{{"q0", "diq[0]"}, {"q1", "diq[1]"}, {"q2", "diq[2]"}, {"q3", "diq[3]"}}));
}

TEST(EG4Helpers, iddrx2_refusal)
{
    const std::set<std::string> all{"d", "sclk", "pclk", "rst", "q0"}; // unused outputs are no setting
    EXPECT_EQ(EG4Impl::iddrx2_refusal("IN", "", "ENABLE", all), "");
    EXPECT_NE(EG4Impl::iddrx2_refusal("BIDIR", "", "ENABLE", all), "");
    EXPECT_NE(EG4Impl::iddrx2_refusal("IN", "FIXDEL", "ENABLE", all), "");
    EXPECT_NE(EG4Impl::iddrx2_refusal("IN", "", "DISABLE", all), "");
    for (const char *pin : {"sclk", "pclk", "rst"}) {
        std::set<std::string> open = all;
        open.erase(pin);
        EXPECT_NE(EG4Impl::iddrx2_refusal("IN", "", "ENABLE", open).find(pin), std::string::npos);
    }
}

TEST(EG4Helpers, predict_knee)
{
    EXPECT_EQ(EG4Impl::knee_axis(10, 5, 2, 0), 50);            // B = 0: linear
    EXPECT_EQ(EG4Impl::knee_axis(10, 5, 2, 4), 5 * 4 + 2 * 6); // slope K2 after B tiles
    EXPECT_EQ(EG4Impl::knee_axis(3, 5, 2, 4), 15);             // below the knee
}

// ------------------------------------------------------------------ legalizer (EG4Impl::legalize_netlist)

namespace {

std::string bin(uint64_t v, int width)
{
    std::string s;
    for (int i = width - 1; i >= 0; i--)
        s += ((v >> i) & 1) ? '1' : '0';
    return s;
}

const LgBit K0 = LgBit::k('0'), K1 = LgBit::k('1'), KX = LgBit::k('x'), KZ = LgBit::k('z');

LgBit S(int n) { return LgBit::sig(n); }

// AL_MAP_ADDER of the yosys arith_map.v: a, b, c in, o[0] = sum, o[1] = carry out
LgCell adder(const std::string &name, const char *alutype, LgBit a, LgBit b, LgBit c, LgBit sum, LgBit cout)
{
    LgCell x;
    x.name = name;
    x.type = "AL_MAP_ADDER";
    x.params["ALUTYPE"] = alutype;
    x.conn["a"] = {a};
    x.conn["b"] = {b};
    x.conn["c"] = {c};
    x.conn["o"] = {sum, cout};
    x.dirs = {{"a", 'i'}, {"b", 'i'}, {"c", 'i'}, {"o", 'o'}};
    return x;
}

LgCell lut4(const std::string &name, uint64_t init, std::vector<LgBit> in, LgBit f)
{
    LgCell x;
    x.name = name;
    x.type = "LUT4";
    x.params["INIT"] = bin(init, 16);
    x.dirs["F"] = 'o';
    x.conn["F"] = {f};
    for (size_t i = 0; i < in.size(); i++) {
        x.conn["I" + std::to_string(i)] = {in[i]};
        x.dirs["I" + std::to_string(i)] = 'i';
    }
    return x;
}

LgCell dff(const std::string &name, LgBit d, LgBit clk, LgBit q)
{
    LgCell x;
    x.name = name;
    x.type = "DFF";
    x.conn["D"] = {d};
    x.conn["CLK"] = {clk};
    x.conn["Q"] = {q};
    x.dirs = {{"D", 'i'}, {"CLK", 'i'}, {"Q", 'o'}};
    return x;
}

const LgCell *find(const LgDesign &d, const std::string &name)
{
    for (auto &c : d.cells)
        if (c.name == name && !c.removed)
            return &c;
    return nullptr;
}

int live_cells(const LgDesign &d)
{
    int n = 0;
    for (auto &c : d.cells)
        n += !c.removed;
    return n;
}

} // namespace

// 3 adder bits (ADD_CARRY a = 0, ADD n1 + '1', ADD n2 + n3) -> 2 MSLICE ripples, constants folded into INIT; the
// carry between the slices is the first new signal (= n_nets)
TEST(EG4Legalize, mslice_chain_split_and_init_fold)
{
    LgDesign d;
    d.n_nets = 8; // n1 .. n3 = 0..2, sums 3, 4, carries 5..7
    d.cells.push_back(adder("A0", "ADD_CARRY", K0, K0, K0, KX, S(5)));
    d.cells.push_back(adder("A1", "ADD", S(0), K1, S(5), S(3), S(6)));
    d.cells.push_back(adder("A2", "ADD", S(1), S(2), S(6), S(4), S(7)));
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.chains, 1);
    EXPECT_EQ(st.bits, 3);
    EXPECT_EQ(st.lslice_chains, 0);
    EXPECT_EQ(st.new_nets, 1);
    EXPECT_EQ(live_cells(d), 2);
    EXPECT_EQ(find(d, "A0"), nullptr);
    const LgCell *r0 = find(d, "A0_rip0"), *r1 = find(d, "A0_rip1");
    ASSERT_NE(r0, nullptr);
    ASSERT_NE(r1, nullptr);
    EXPECT_EQ(r0->type, "EG_PHY_MSLICE");
    EXPECT_EQ(r0->param("MODE", ""), "RIPPLE");
    EXPECT_EQ(r0->param("INIT_LUT0", ""), bin(0x0000, 16)); // ADD_CARRY a = '0': p = 0, g = 0
    EXPECT_EQ(r0->param("INIT_LUT1", ""), bin(0x500a, 16)); // n1 + '1': p = ~a, g = a
    EXPECT_EQ(r0->bit("a", 0), KZ);
    EXPECT_EQ(r0->bit("a", 1), S(0));
    EXPECT_EQ(r0->bit("b", 1), KZ); // constant operand: no routing
    EXPECT_EQ(r0->bit("f", 0), KZ);
    EXPECT_EQ(r0->bit("f", 1), S(3));
    EXPECT_EQ(r0->bit("fco"), S(8));
    EXPECT_EQ(r0->bit("fci"), KX); // no port
    EXPECT_TRUE(r0->is_output("fco"));
    EXPECT_TRUE(r0->is_output("f"));
    EXPECT_FALSE(r0->is_output("a"));
    EXPECT_EQ(r1->param("INIT_LUT0", ""), bin(0x6008, 16)); // n2 + n3: p = a ^ b, g = a & b
    EXPECT_EQ(r1->bit("a", 0), S(1));
    EXPECT_EQ(r1->bit("b", 0), S(2));
    EXPECT_EQ(r1->bit("f", 0), S(4));
    EXPECT_EQ(r1->bit("fci"), S(8));
    EXPECT_EQ(r1->bit("fco"), KX); // chain end: no carry out
    EXPECT_EQ(r1->params.count("INIT_LUT1"), 0U);
}

// ADD_CARRY with a = '1' injects the carry-in 1: g = 1 (INIT[3:0] = f)
TEST(EG4Legalize, mslice_carry_in_one)
{
    LgDesign d;
    d.n_nets = 6;
    d.cells.push_back(adder("A0", "ADD_CARRY", K1, K0, K0, KX, S(2)));
    d.cells.push_back(adder("A1", "ADD", S(0), S(1), S(2), S(3), S(4)));
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    const LgCell *r0 = find(d, "A0_rip0");
    ASSERT_NE(r0, nullptr);
    EXPECT_EQ(r0->param("INIT_LUT0", ""), bin(0x000f, 16));
    EXPECT_EQ(r0->param("INIT_LUT1", ""), bin(0x6008, 16));
    EXPECT_EQ(st.new_nets, 0); // one slice: no carry between slices
}

// the carry out of the last bit read by a plain tap adder (a = b = 0): a pass-through half (p = 0, f = cin) whose sum
// is the tap's output; the tap cell is gone
TEST(EG4Legalize, carry_tap_after_chain)
{
    LgDesign d;
    d.n_nets = 7;
    d.cells.push_back(adder("A0", "ADD_CARRY", K0, K0, K0, KX, S(0)));
    d.cells.push_back(adder("A1", "ADD", S(1), S(2), S(0), S(3), S(4)));
    d.cells.push_back(adder("T", "ADD", K0, K0, S(4), S(5), S(6)));
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.chains, 1);
    EXPECT_EQ(st.bits, 3);
    EXPECT_EQ(st.taps, 1);
    EXPECT_EQ(find(d, "T"), nullptr);
    const LgCell *r1 = find(d, "A0_rip1");
    ASSERT_NE(r1, nullptr);
    EXPECT_EQ(r1->param("INIT_LUT0", ""), bin(0x0000, 16));
    EXPECT_EQ(r1->bit("f", 0), S(5));
    EXPECT_EQ(r1->bit("fci"), S(7));
}

// a tap on a carry that no chain makes becomes a LUT4 buffer
TEST(EG4Legalize, lone_carry_tap_is_buffer)
{
    LgDesign d;
    d.n_nets = 3;
    d.cells.push_back(adder("T", "ADD", K0, K0, S(0), S(1), S(2)));
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.chains, 0);
    const LgCell *b = find(d, "T_buf");
    ASSERT_NE(b, nullptr);
    EXPECT_EQ(b->type, "LUT4");
    EXPECT_EQ(b->param("INIT", ""), bin(0xAAAA, 16));
    EXPECT_EQ(b->bit("I0"), S(0));
    EXPECT_EQ(b->bit("F"), S(1));
    EXPECT_EQ(find(d, "T"), nullptr);
}

// -o ripple_slice=l: 2-bit add as one LSLICE ripple; half 0 pins "0r0-r" with LUTF 000a (chain start), half 1 "r-0r-"
TEST(EG4Legalize, lslice_two_bit_add)
{
    LgDesign d;
    d.n_nets = 8;
    d.cells.push_back(adder("A0", "ADD_CARRY", K0, K0, K0, KX, S(4)));
    d.cells.push_back(adder("A1", "ADD", S(0), S(1), S(4), S(5), S(6)));
    d.cells.push_back(adder("A2", "ADD", S(2), S(3), S(6), S(7), KX));
    LgOptions o;
    o.ripple_slice = "l";
    LgStats st = EG4Impl::legalize_netlist(d, o);
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.lslice_chains, 1);
    EXPECT_EQ(live_cells(d), 1);
    const LgCell *r = find(d, "A0_rls0");
    ASSERT_NE(r, nullptr);
    EXPECT_EQ(r->type, "EG_PHY_LSLICE");
    EXPECT_EQ(r->param("MODE", ""), "RIPPLE");
    EXPECT_EQ(r->param("INIT_LUTF0", ""), bin(0x000a, 16));
    EXPECT_EQ(r->param("INIT_LUTG0", ""), bin(0xc33c, 16));
    EXPECT_EQ(r->param("INIT_LUTF1", ""), bin(0xa55a, 16));
    EXPECT_EQ(r->param("LSFXMUX0", ""), "SUM");
    EXPECT_EQ(r->param("LSFXMUX1", ""), "SUM");
    // half 0: a = GND, b = n0, c = GND, d open, e = n1
    EXPECT_EQ(r->bit("a", 0), K0);
    EXPECT_EQ(r->bit("b", 0), S(0));
    EXPECT_EQ(r->bit("c", 0), K0);
    EXPECT_EQ(r->bit("d", 0), KZ);
    EXPECT_EQ(r->bit("e", 0), S(1));
    // half 1: a = n2, d = n3, b and e open
    EXPECT_EQ(r->bit("a", 1), S(2));
    EXPECT_EQ(r->bit("d", 1), S(3));
    EXPECT_EQ(r->bit("b", 1), KZ);
    EXPECT_EQ(r->bit("e", 1), KZ);
    // sums: first bit F of half 0 is the chain start (no sum); G of half 0 -> fx[0]; F of half 1 -> f[1]
    EXPECT_EQ(r->bit("fx", 0), S(5));
    EXPECT_EQ(r->bit("f", 1), S(7));
    EXPECT_EQ(r->bit("f", 0), KZ);
    EXPECT_FALSE(r->conn.count("fco"));
}

// subtract in an LSLICE ripple (carry-in 1, b through the LUT4 inverter 5555): the inverter's input goes on the pin
// un-inverted and the inverter, now unused, is dropped
TEST(EG4Legalize, lslice_subtract_drops_inverter)
{
    LgDesign d;
    d.n_nets = 6; // n0 = a, n1 = b, n2 = ~b, sum 3, carries 4, 5
    d.cells.push_back(lut4("INV", 0x5555, {S(1)}, S(2)));
    d.cells.push_back(adder("A0", "ADD_CARRY", K1, K0, K0, KX, S(4)));
    d.cells.push_back(adder("A1", "ADD", S(0), S(2), S(4), S(3), S(5)));
    LgOptions o;
    o.ripple_slice = "l";
    LgStats st = EG4Impl::legalize_netlist(d, o);
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.lslice_chains, 1);
    EXPECT_EQ(st.inv_dropped, 1);
    EXPECT_EQ(find(d, "INV"), nullptr);
    const LgCell *r = find(d, "A0_rls0");
    ASSERT_NE(r, nullptr);
    EXPECT_EQ(r->param("INIT_LUTF0", ""), bin(0x0005, 16)); // carry-in 1
    EXPECT_EQ(r->bit("c", 0), KZ);                           // c open = subtract
    EXPECT_EQ(r->bit("b", 0), S(0));
    EXPECT_EQ(r->bit("e", 0), S(1)); // b un-inverted
    EXPECT_EQ(r->bit("fx", 0), S(3));
}

// a chain that touches a keep net stays MSLICE even with ripple_slice=l
TEST(EG4Legalize, keep_net_stays_mslice)
{
    LgDesign d;
    d.n_nets = 6;
    d.keep_bits.insert(3);
    d.cells.push_back(adder("A0", "ADD_CARRY", K0, K0, K0, KX, S(4)));
    d.cells.push_back(adder("A1", "ADD", S(0), S(1), S(4), S(3), S(5)));
    LgOptions o;
    o.ripple_slice = "l";
    LgStats st = EG4Impl::legalize_netlist(d, o);
    EXPECT_EQ(st.lslice_chains, 0);
    EXPECT_NE(find(d, "A0_rip0"), nullptr);
    EXPECT_EQ(find(d, "A0_rls0"), nullptr);
}

TEST(EG4Legalize, lut5_split)
{
    LgDesign d;
    d.n_nets = 6;
    LgCell c;
    c.name = "L";
    c.type = "$lut";
    c.params["WIDTH"] = bin(5, 32);
    c.params["LUT"] = bin(0xA5C3'1234ULL, 32);
    c.conn["A"] = {S(0), S(1), S(2), S(3), S(4)};
    c.conn["Y"] = {S(5)};
    c.dirs = {{"A", 'i'}, {"Y", 'o'}};
    d.cells.push_back(c);
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.lut5, 1);
    const LgCell *n = find(d, "L_l5");
    ASSERT_NE(n, nullptr);
    EXPECT_EQ(n->type, "EG_PHY_LSLICE");
    EXPECT_EQ(n->param("LSFMUX0", ""), "FUNC5");
    EXPECT_EQ(n->param("INIT_LUTF0", ""), bin(0x1234, 16));
    EXPECT_EQ(n->param("INIT_LUTG0", ""), bin(0xA5C3, 16));
    EXPECT_EQ(n->bit("a", 0), S(0));
    EXPECT_EQ(n->bit("e", 0), S(4));
    EXPECT_EQ(n->bit("a", 1), KZ); // half 1 unused
    EXPECT_EQ(n->bit("f", 0), S(5));
    EXPECT_TRUE(n->is_output("f"));
}

TEST(EG4Legalize, lut6_split)
{
    LgDesign d;
    d.n_nets = 7;
    LgCell c;
    c.name = "L";
    c.type = "$lut";
    c.params["WIDTH"] = bin(6, 32);
    c.params["LUT"] = bin(0x0123'4567'89AB'CDEFULL, 64);
    c.conn["A"] = {S(0), S(1), S(2), S(3), S(4), S(5)};
    c.conn["Y"] = {S(6)};
    c.dirs = {{"A", 'i'}, {"Y", 'o'}};
    d.cells.push_back(c);
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.lut6, 1);
    const LgCell *n = find(d, "L_l6");
    ASSERT_NE(n, nullptr);
    EXPECT_EQ(n->param("INIT_LUTF0", ""), bin(0xCDEF, 16));
    EXPECT_EQ(n->param("INIT_LUTG0", ""), bin(0x89AB, 16));
    EXPECT_EQ(n->param("INIT_LUTF1", ""), bin(0x4567, 16));
    EXPECT_EQ(n->param("INIT_LUTG1", ""), bin(0x0123, 16));
    EXPECT_EQ(n->param("LSFXMUX0", ""), "FUNC6");
    EXPECT_EQ(n->bit("a", 1), S(0)); // both halves share a..e
    EXPECT_EQ(n->bit("mi", 0), S(5));
    EXPECT_EQ(n->bit("fx", 0), S(6));
}

// a DFF whose D is a MSLICE ripple sum and nothing else reads that sum moves into the slice FF of that half
TEST(EG4Legalize, mslice_ff_fold)
{
    LgDesign d;
    d.n_nets = 8; // 0, 1 operands, 2 carry, 3 sum, 4 carry, 5 clk, 6 q, 7 spare
    d.cells.push_back(adder("A0", "ADD_CARRY", K0, K0, K0, KX, S(2)));
    d.cells.push_back(adder("A1", "ADD", S(0), S(1), S(2), S(3), S(4)));
    d.cells.push_back(dff("R", S(3), S(5), S(6)));
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.ripple_ffs, 1);
    EXPECT_EQ(find(d, "R"), nullptr);
    const LgCell *r = find(d, "A0_rip0");
    ASSERT_NE(r, nullptr);
    EXPECT_EQ(r->bit("f", 1), KZ); // the sum stays inside the slice
    EXPECT_EQ(r->param("REG1_SD", ""), "F");
    EXPECT_EQ(r->param("REG1_REGSET", ""), "RESET");
    EXPECT_EQ(r->bit("q", 1), S(6));
    EXPECT_EQ(r->bit("clk"), S(5));
    EXPECT_EQ(r->param("CEMUX", ""), "1"); // no CE / SR on the DFF
    EXPECT_EQ(r->param("SRMUX", ""), "0");
    EXPECT_TRUE(r->is_output("q"));
}

// not folded: sum also read elsewhere, sum is a top port bit, Q net kept, ripple_ff = false
TEST(EG4Legalize, ff_fold_exclusions)
{
    for (int variant = 0; variant < 4; variant++) {
        LgDesign d;
        d.n_nets = 8;
        d.cells.push_back(adder("A0", "ADD_CARRY", K0, K0, K0, KX, S(2)));
        d.cells.push_back(adder("A1", "ADD", S(0), S(1), S(2), S(3), S(4)));
        d.cells.push_back(dff("R", S(3), S(5), S(6)));
        LgOptions o;
        if (variant == 0)
            d.cells.push_back(lut4("U", 0x2222, {S(3)}, S(7))); // second reader of the sum
        else if (variant == 1)
            d.top_bits.insert(3);
        else if (variant == 2)
            d.keep_bits.insert(6);
        else
            o.ripple_ff = false;
        LgStats st = EG4Impl::legalize_netlist(d, o);
        EXPECT_EQ(st.ripple_ffs, 0) << "variant " << variant;
        EXPECT_NE(find(d, "R"), nullptr) << "variant " << variant;
        const LgCell *r = find(d, "A0_rip0");
        ASSERT_NE(r, nullptr);
        EXPECT_EQ(r->bit("f", 1), S(3)) << "variant " << variant;
    }
}

// LSLICE ripple FF fold with -o ripple_ff_classes: only the listed slice FF classes fold
TEST(EG4Legalize, lslice_ff_class_filter)
{
    // class of one plain DFF (no CE / SR, not inverted, async, REGSET RESET): "1,0,0,0,0,0,0,R"
    EXPECT_EQ(EG4Impl::ripple_ff_class(1, false, false, false, false, false, false, "R"), "1,0,0,0,0,0,0,R");
    for (int variant = 0; variant < 3; variant++) {
        LgDesign d;
        d.n_nets = 10; // 0 .. 3 operands, 4 .. 7 carries / sums, 8 clk, 9 q
        d.cells.push_back(adder("A0", "ADD_CARRY", K0, K0, K0, KX, S(4)));
        d.cells.push_back(adder("A1", "ADD", S(0), S(1), S(4), S(5), S(6)));
        d.cells.push_back(adder("A2", "ADD", S(2), S(3), S(6), S(7), KX));
        d.cells.push_back(dff("R", S(5), S(8), S(9))); // reads fx[0]
        LgOptions o;
        o.ripple_slice = "l";
        if (variant == 0) // no filter
            ;
        else if (variant == 1) { // class listed
            o.ff_class_filter = true;
            o.ff_classes.insert("1,0,0,0,0,0,0,R");
        } else { // filter without this class
            o.ff_class_filter = true;
            o.ff_classes.insert("2,0,0,0,0,0,0,RR");
        }
        LgStats st = EG4Impl::legalize_netlist(d, o);
        EXPECT_EQ(st.error, "");
        const LgCell *r = find(d, "A0_rls0");
        ASSERT_NE(r, nullptr);
        if (variant < 2) {
            EXPECT_EQ(st.ripple_ffs, 1) << "variant " << variant;
            EXPECT_EQ(find(d, "R"), nullptr);
            EXPECT_EQ(r->bit("mi", 0), S(5)); // REG0_SD MI
            EXPECT_EQ(r->bit("q", 0), S(9));
            EXPECT_EQ(r->bit("clk"), S(8));
        } else {
            EXPECT_EQ(st.ripple_ffs, 0);
            EXPECT_NE(find(d, "R"), nullptr);
            EXPECT_EQ(r->bit("fx", 0), S(5));
        }
    }
}

TEST(EG4Legalize, lutg_pairs)
{
    for (int on = 0; on < 2; on++) {
        LgDesign d;
        d.n_nets = 6;
        d.cells.push_back(lut4("L0", 0x8888, {S(0), S(1)}, S(4)));
        d.cells.push_back(lut4("L1", 0x6666, {S(0), S(1)}, S(5)));
        d.cells.push_back(lut4("L2", 0x1111, {S(2), S(3)}, S(6)));
        LgOptions o;
        o.lutg_pairs = on;
        LgStats st = EG4Impl::legalize_netlist(d, o);
        EXPECT_EQ(st.lutg_pairs, on);
        if (on) {
            const LgCell *n = find(d, "$eg4_lutg0");
            ASSERT_NE(n, nullptr);
            EXPECT_EQ(find(d, "L0"), nullptr);
            EXPECT_EQ(find(d, "L1"), nullptr);
            EXPECT_NE(find(d, "L2"), nullptr); // different inputs: alone
            // the later cell of the pair is the LUTF half
            EXPECT_EQ(n->param("INIT_LUTF0", ""), bin(0x6666, 16));
            EXPECT_EQ(n->param("INIT_LUTG0", ""), bin(0x8888, 16));
            EXPECT_EQ(n->bit("f", 0), S(5));
            EXPECT_EQ(n->bit("fx", 0), S(4));
            EXPECT_EQ(n->bit("c", 0), KZ); // I2 / I3 not connected: open
        } else {
            EXPECT_EQ(live_cells(d), 3);
        }
    }
}

// a netlist that is already legalized (LUT4 + DFF + slice cells) is left alone
TEST(EG4Legalize, legalized_noop)
{
    LgDesign d;
    d.n_nets = 4;
    d.cells.push_back(lut4("L", 0x8888, {S(0), S(1)}, S(2)));
    d.cells.push_back(dff("R", S(2), S(3), S(1)));
    LgCell sl;
    sl.name = "S";
    sl.type = "EG_PHY_LSLICE";
    d.cells.push_back(sl);
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "");
    EXPECT_EQ(st.chains, 0);
    EXPECT_EQ(st.lut5 + st.lut6 + st.lutg_pairs + st.inv_dropped + st.ripple_ffs + st.new_nets, 0);
    EXPECT_EQ(live_cells(d), 3);
    EXPECT_EQ(d.cells.size(), 3U);
}

TEST(EG4Legalize, unmapped_cell_type)
{
    LgDesign d;
    d.n_nets = 1;
    LgCell c;
    c.name = "X";
    c.type = "$mystery";
    d.cells.push_back(c);
    LgStats st = EG4Impl::legalize_netlist(d, LgOptions());
    EXPECT_EQ(st.error, "unmapped cell types: $mystery x1");
}
