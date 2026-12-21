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
// pin keys, placer delay estimate).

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
    EXPECT_EQ(EG4Impl::td_outreg_side("doa[3]"), "A");
    EXPECT_EQ(EG4Impl::td_outreg_side("dob"), "B");
    EXPECT_EQ(EG4Impl::td_outreg_side("doax"), "");
    EXPECT_EQ(EG4Impl::td_idx_collapse("dob[3]"), "dob[*]");
    EXPECT_EQ(EG4Impl::td_idx_collapse("clk"), "clk");
}

TEST(EG4Helpers, predict_knee)
{
    EXPECT_EQ(EG4Impl::knee_axis(10, 5, 2, 0), 50);            // B = 0: linear
    EXPECT_EQ(EG4Impl::knee_axis(10, 5, 2, 4), 5 * 4 + 2 * 6); // slope K2 after B tiles
    EXPECT_EQ(EG4Impl::knee_axis(3, 5, 2, 4), 15);             // below the knee
}
