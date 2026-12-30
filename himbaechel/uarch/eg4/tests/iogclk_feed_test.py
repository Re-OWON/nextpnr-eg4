#!/usr/bin/env python3
"""Test of gen/arch_gen.py Model.iogclk_feed: which clock tile feeds the global clock of an IO tile.

The corner tile (40, 71) (balls R1, R2) takes it from the right column spine. Without that, a 1:4 input
register on R2 with a fast clock and a word clock does not route. Needs no chip database. Exit 1 = wrong.
"""

import os
import sys
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "gen"))
import arch_gen  # noqa: E402

CASES = [
    ("corner (40, 71)", 40, 71, ("iospine_x40y54", 0, "t")),
    ("right column", 40, 60, ("iospine_x40y54", 0, "t")),
    ("top row", 33, 71, ("gclk_to_io_x34y71", 0, "")),
]


def main():
    feeds = {(t, 0, s): (t, 0, s) for t in ("iospine_x40y18", "iospine_x40y54") for s in "bt"}
    feeds[("gclk_to_io_x34y71", 0, "")] = ("gclk_to_io_x34y71", 0, "")
    bad = 0
    for label, x, y, want in CASES:
        model = types.SimpleNamespace(
            tg={"iol": {"x": x, "y": y}}, iogclk_wire=feeds, GCLK_TO_IO_COVER=arch_gen.Model.GCLK_TO_IO_COVER
        )
        got = arch_gen.Model.iogclk_feed(model, "iol", 0)
        bad += got != want
        print("%-16s %s (got %s)" % (label, "ok" if got == want else "WRONG", got))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
