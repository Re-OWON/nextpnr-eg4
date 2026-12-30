#!/usr/bin/env python3
"""Test of the TD timing of input pads: a 1:4 input register (EG_LOGIC_IDDRx2) on an LVDS pad finds its learned values.

    lane_pad_timing_test.py NEXTPNR CHIPDB TD_TIMING

Places and routes the register and one flip-flop with the nextpnr-himbaechel binary NEXTPNR, the chip database CHIPDB
(chipdb-eg4x20.bin) and the delay tables TD_TIMING (written by `python -m prjeagle.uarch_timing`). Exit 1 = a case is
wrong.
"""

import json
import os
import re
import subprocess
import sys
import tempfile

from input_register_test import BALLS, IDDRX2, Netlist

LVDS = "IOTYPE=%s PULLMODE=NONE DIFFRESISTOR=130"


def clock_to_output(tables, pin):
    """The largest ipclk -> pin delay in ps of the learned LVDS pads; they all have the same."""
    values = set()
    with open(tables) as f:
        for line in f:
            field = line.split()
            if field[:2] == ["I", "PAD"] and "IOTYPE=LVDS25|LVDS33" in field[2] and field[3:5] == ["ipclk", pin]:
                values.add(int(field[7]))
    if len(values) != 1:
        sys.exit("%s: %d values for ipclk -> %s of an LVDS pad" % (tables, len(values), pin))
    return values.pop()


def route(tools, settings, output):
    """(log, report) of the register on a pad with the settings; a flip-flop on the word clock takes the output."""
    nextpnr, chipdb, tables = tools
    netlist = Netlist(IDDRX2)
    netlist.add("ff", "DFF", {"CLK": "pclk", "D": output}, {"Q": "lane_out"}, CLKMUX="CLK", REGSET="RESET")
    netlist.port("lane_out", "output", "lane_out")
    module = {"attributes": {"top": 1}, "ports": netlist.ports, "cells": netlist.cells, "netnames": {}}
    with tempfile.TemporaryDirectory() as tmp:
        design, pins, report = (os.path.join(tmp, f) for f in ("netlist.json", "pins.txt", "report.json"))
        with open(design, "w") as f:
            json.dump({"creator": "lane_pad_timing_test", "modules": {"top": module}}, f)
        with open(pins, "w") as f:
            for port in netlist.ports:
                print(port, BALLS[port], settings if port == "lane" else "IOTYPE=LVCMOS33", file=f)
        run = subprocess.run(
            [nextpnr, "--device", "EG4X20", "--chipdb", chipdb, "--json", design, "-o", "pins=" + pins]
            + ["-o", "td_timing=" + tables, "--timing-allow-fail", "--report", report],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            universal_newlines=True,
        )
        if run.returncode:
            sys.exit("%snextpnr: exit code %d" % (run.stdout, run.returncode))
        with open(report) as f:
            return run.stdout, json.load(f)


def no_data(log):
    """{(arc or output, configuration)} of the pads that nextpnr has no TD value for."""
    return set(re.findall(r"td_pad_nodata: PAD (.*), configuration '(.*)' has", log))


def learned(settings, number):
    """Output q<number> has the learned delay, and no arc of the pad is without a value."""

    def fault(tools):
        log, report = route(tools, settings, "q%d" % number)
        if no_data(log):
            return "no value for %s" % sorted(no_data(log))
        found = [
            round(1000 * step["delay"])
            for path in report["critical_paths"]
            for step in path["path"]
            if step["type"] == "clk-to-q" and step["from"]["cell"] == "lane"
        ]
        want = clock_to_output(tools[2], "diq[%d]" % number)
        return None if found == [want] else "clock to output %s ps, not %d" % (found, want)

    return fault


def single_ended(tools):
    """TD shows no 1:4 input register on a single-ended pad: it is reported and does not take the LVDS values."""
    found = {config for _, config in no_data(route(tools, "IOTYPE=LVCMOS33 PULLMODE=NONE", "q0")[0])}
    want = {"IDDRMODE=DDRX2;INCEMUX=1;INRSTMUX=RST;IOTYPE=LVCMOS33;MODE=IN;SRMODE=ASYNC"}
    return None if found == want else "configurations without a value: %s" % sorted(found)


CASES = [("LVDS25, q%d" % n, learned(LVDS % "LVDS25", n)) for n in range(4)] + [
    ("LVDS33", learned(LVDS % "LVDS33", 0)),
    ("LVDS25 without a resistor", learned("IOTYPE=LVDS25 PULLMODE=NONE", 0)),
    ("LVCMOS33", single_ended),
]


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    bad = 0
    for label, case in CASES:
        fault = case(sys.argv[1:])
        bad += fault is not None
        print("%-28s %s" % (label, "ok" if fault is None else "WRONG: " + fault))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
