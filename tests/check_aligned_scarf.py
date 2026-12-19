#!/usr/bin/env python3
"""Check Scarf opt-in across all seven seam modes using exported G-code."""
import argparse
import math
import re
import struct
import subprocess
import tempfile
from pathlib import Path

WORD = re.compile(r"([XYZE])([-+]?(?:\d+(?:\.\d*)?|\.\d+))")

def make_cylinder(filename):
    n, radius, height = 180, 15, 3
    bottom = [(radius * math.cos(2 * math.pi * i / n),
               radius * math.sin(2 * math.pi * i / n), 0.) for i in range(n)]
    top = [(x, y, height) for x, y, _ in bottom]
    with filename.open("wb") as stream:
        stream.write(b"\0" * 80 + struct.pack("<I", 4 * n))
        for i in range(n):
            j = (i + 1) % n
            for a, b, c in ((bottom[i], bottom[j], top[j]), (bottom[i], top[j], top[i]),
                            ((0., 0., 0.), bottom[j], bottom[i]),
                            ((0., 0., height), top[i], top[j])):
                stream.write(struct.pack("<12fH", 0., 0., 0., *a, *b, *c, 0))

def count_ramp_moves(lines):
    z, e, relative, role, count = 0., 0., False, "", 0
    for raw in lines:
        if raw.startswith(";TYPE:"):
            role = raw.partition(":")[2].strip().lower()
        cmd = raw.partition(";")[0].strip()
        op = cmd.split(maxsplit=1)[0] if cmd else ""
        if op == "M82":
            relative = False
        elif op == "M83":
            relative = True
        elif op == "G92":
            for axis, val in WORD.findall(cmd):
                if axis == "E":
                    e = float(val)
                elif axis == "Z":
                    z = float(val)
        elif op in ("G0", "G1"):
            values = {axis: float(val) for axis, val in WORD.findall(cmd)}
            next_z = values.get("Z", z)
            if "E" in values:
                change = values["E"] if relative else values["E"] - e
                if ("external perimeter" in role and ("X" in values or "Y" in values)
                        and change > 0 and abs(next_z - z) > 0.0001):
                    count += 1
                e = e + change if relative else values["E"]
            z = next_z
    return count

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("slicer", type=Path, help="Path to prusa-slicer-console.exe or prusa-slicer")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="prusa-scarf-check-") as workdir:
        work = Path(workdir)
        model = work / "Cylinder.stl"
        make_cylinder(model)
        failures = []
        for mode in ("random", "nearest", "aligned", "rear", "edgealigned", "edgerandom", "edgefast"):
            counts = {}
            for scarf in ("nowhere", "contours"):
                out = work / f"{mode}-{scarf}.gcode"
                subprocess.run([str(args.slicer.resolve()), "--datadir", str(work / "data"),
                                "--export-gcode", "--seam-position", mode,
                                "--scarf-seam-placement", scarf, "--scarf-seam-length", "10",
                                "--scarf-seam-start-height", "0%", "--output", str(out), str(model)],
                               check=True)
                with out.open(encoding="utf-8", errors="replace") as stream:
                    counts[scarf] = count_ramp_moves(stream)
            print(f"{mode}: external-perimeter extrusion moves with Z change: {counts}")
            if counts["nowhere"] or not counts["contours"]:
                failures.append(mode)
        if failures:
            raise SystemExit("FAIL: expected ramps with Scarf on, and none with Scarf off: " +
                             ", ".join(failures))

if __name__ == "__main__":
    main()
