#!/usr/bin/env python3
"""Test of pack_io: which input registers (EG_LOGIC_IDDR, EG_LOGIC_IDDRx2) go into which pad.

    input_register_test.py NEXTPNR CHIPDB

Runs the nextpnr-himbaechel binary NEXTPNR on small netlists (packing only) with the chip database CHIPDB
(chipdb-eg4x20.bin). Exit 1 = a case is wrong.
"""

import json
import os
import subprocess
import sys
import tempfile

BALLS = {"lane": "R2", "sclk": "K3", "pclk": "M2", "rst": "P2", "sclk_out": "B2", "pclk_out": "C1", "lane_out": "D3"}
IDDR = {"type": "EG_LOGIC_IDDR", "ports": {"clk": "sclk", "rst": "rst", "d": "lane"}, "outputs": ["q0", "q1"]}
IDDRX2 = {
    "type": "EG_LOGIC_IDDRx2",
    "ports": {"sclk": "sclk", "pclk": "pclk", "rst": "rst", "d": "lane"},
    "outputs": ["q0", "q1", "q2", "q3"],
}


class Netlist:
    """One input register `reg`. Every net that no cell drives is an input port of the same name."""

    def __init__(self, register):
        self.bits = {}
        self.cells = {}
        self.ports = {}
        self.add("reg", register["type"], register["ports"], {q: q for q in register["outputs"]})
        for net in register["ports"].values():
            self.port(net, "input", net)

    def bit(self, net):
        return self.bits.setdefault(net, len(self.bits) + 2)

    def port(self, name, direction, net):
        self.ports[name] = {"direction": direction, "bits": [self.bit(net)]}

    def add(self, name, cell_type, inputs, outputs, **parameters):
        self.cells[name] = {
            "hide_name": 0,
            "type": cell_type,
            "parameters": parameters,
            "attributes": {},
            "port_directions": dict({p: "input" for p in inputs}, **{p: "output" for p in outputs}),
            "connections": {p: [self.bit(n)] for p, n in list(inputs.items()) + list(outputs.items())},
        }

    def pack(self, nextpnr, chipdb):
        """(log, packed cells); no cells = nextpnr stopped and wrote nothing."""
        module = {"attributes": {"top": 1}, "ports": self.ports, "cells": self.cells, "netnames": {}}
        with tempfile.TemporaryDirectory() as tmp:
            netlist, pins, out = (os.path.join(tmp, f) for f in ("netlist.json", "pins.txt", "packed.json"))
            with open(netlist, "w") as f:
                json.dump({"creator": "input_register_test", "modules": {"top": module}}, f)
            with open(pins, "w") as f:
                f.writelines("%s %s\n" % (port, BALLS[port]) for port in self.ports)
            run = subprocess.run(
                [nextpnr, "--device", "EG4X20", "--chipdb", chipdb, "--json", netlist, "-o", "pins=" + pins]
                + ["--pack-only", "--write", out],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                universal_newlines=True,
            )
            if run.returncode or not os.path.exists(out):
                return run.stdout, None
            with open(out) as f:
                return run.stdout, json.load(f)["modules"]["top"]["cells"]


def reset_from_a_pin(register, mode):
    """The register is the only load of the reset pin and of the data pin: it goes into the pad of d.

    nextpnr takes the pads in the order of their names, `rst` before `lane`.
    """

    def fault(tools):
        netlist = Netlist(register)
        for clock in set(register["ports"].values()) & {"sclk", "pclk"}:
            netlist.port(clock + "_out", "output", clock)
        log, cells = netlist.pack(*tools)
        if cells is None:
            return "refused: " + last_error(log)
        packed = sorted(n for n, c in cells.items() if c["parameters"].get("IDDRMODE") == mode)
        if packed != ["lane"]:
            return "the register is in %s" % packed
        if cells["lane"]["connections"]["rst"] != cells["rst"]["connections"]["O"]:
            return "its reset is not the one of the pin"
        return None

    return fault


def refused(message, change):
    """The 1:4 input register, changed by change(netlist), stops nextpnr with the message."""

    def fault(tools):
        netlist = Netlist(IDDRX2)
        change(netlist)
        log, cells = netlist.pack(*tools)
        if cells is not None:
            return "packed"
        return None if message in last_error(log) else last_error(log)

    return fault


def second_load(netlist):
    netlist.port("lane_out", "output", "lane")


def bidirectional_pad(netlist):
    netlist.port("lane", "inout", "lane")


def delay_before_d(netlist):
    netlist.add("delay", "EG_LOGIC_IDELAY", {"i": "lane"}, {"o": "delayed"}, INDEL="00000000000000000000000000000101")
    netlist.cells["reg"]["connections"]["d"] = [netlist.bit("delayed")]


def synchronous_reset(netlist):
    netlist.cells["reg"]["parameters"]["ASYNCRST"] = "DISABLE"


def last_error(log):
    lines = [line for line in log.splitlines() if "ERROR" in line]
    return lines[-1] if lines else "no message"


CASES = [
    ("IDDR, reset from a pin", reset_from_a_pin(IDDR, "DDRX1")),
    ("IDDRx2, reset from a pin", reset_from_a_pin(IDDRX2, "DDRX2")),
    ("second load on the pad", refused("input d has to be the only load of an input pad", second_load)),
    ("bidirectional pad", refused("its pad is not a plain input", bidirectional_pad)),
    ("input delay", refused("an input delay on its pad is not supported", delay_before_d)),
    ("ASYNCRST DISABLE", refused("ASYNCRST DISABLE is not supported", synchronous_reset)),
]


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    bad = 0
    for label, case in CASES:
        fault = case(sys.argv[1:])
        bad += fault is not None
        print("%-28s %s" % (label, "ok" if fault is None else "WRONG: " + fault))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
