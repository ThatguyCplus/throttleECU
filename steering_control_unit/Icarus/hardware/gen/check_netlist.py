"""Netlist parity: the KiCad netlist export against design.py, pin by pin.

    cd hardware
    kicad-cli sch export netlist --format kicadsexpr -o icarus.net icarus.kicad_sch
    python gen/check_netlist.py            (expects 0 mismatches)

Local labels come out of KiCad as /sheet/NAME; only the last path element is compared.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design  # noqa: E402
from sexpr import parse  # noqa: E402


def design_nets():
    nets = {}
    for p in design.PARTS:
        for pins in p["units"].values():
            for pin, net in pins.items():
                nets.setdefault(net, set()).add((p["ref"], str(pin)))
    return nets


def kicad_nets(path):
    tree = parse(open(path, encoding="utf-8").read())
    nets_node = next(x for x in tree if isinstance(x, list) and x[0] == "nets")
    nets = {}
    for net in nets_node[1:]:
        name = str(next(x for x in net if isinstance(x, list) and x[0] == "name")[1])
        if name.startswith("unconnected-"):      # a no-connect pin: not a net in design.py
            continue
        key = name.rsplit("/", 1)[-1]
        for node in (x for x in net if isinstance(x, list) and x[0] == "node"):
            ref = str(next(x for x in node if isinstance(x, list) and x[0] == "ref")[1])
            pin = str(next(x for x in node if isinstance(x, list) and x[0] == "pin")[1])
            nets.setdefault(key, set()).add((ref, pin))
    return nets


def main():
    net_file = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "icarus.net")
    d, k = design_nets(), kicad_nets(net_file)
    bad = 0
    for name in sorted(set(d) | set(k)):
        a, b = d.get(name, set()), k.get(name, set())
        if a != b:
            bad += 1
            print(f"MISMATCH {name}: design only {sorted(a - b)}  kicad only {sorted(b - a)}")
    same = sum(1 for n in d if d[n] == k.get(n))
    print(f"{same} / {len(d)} design nets identical, {len(k)} nets in the KiCad export, {bad} mismatches")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
