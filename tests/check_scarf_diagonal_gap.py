#!/usr/bin/env python3
"""Measure a Scarf gap on the same perimeter, not by clipping its XY endpoint."""
import collections
import math
import subprocess
import sys
import tempfile
from pathlib import Path
from check_aligned_scarf import WORD, make_cylinder

def read_pairs(path):
    x = y = z = e = 0.
    relative = False
    layer = 0
    role = ""
    segments = collections.defaultdict(list)
    for raw in path.read_text(errors="replace").splitlines():
        if raw == ";LAYER_CHANGE":
            layer += 1
        if raw.startswith(";TYPE:"):
            role = raw[6:]
        cmd = raw.partition(";")[0].split()
        if not cmd:
            continue
        op = cmd[0]
        vals = {k: float(v) for k, v in WORD.findall(" ".join(cmd[1:]))}
        if op in ("M82", "M83"):
            relative = op == "M83"
        elif op == "G92":
            e = vals.get("E", e)
        elif op in ("G1", "G0"):
            n = vals.get("X", x), vals.get("Y", y), vals.get("Z", z)
            if "E" in vals:
                delta = vals["E"] if relative else vals["E"] - e
                e = e + delta
                if delta > 0 and math.dist((x, y), n[:2]) > .05:
                    rising = n[2] > z + .0005
                    if rising and role in ("Internal infill", "Solid infill", "Top solid infill", "Perimeter"):
                        raise AssertionError(f"Unexpected ramp on {role}, layer {layer}")
                    if role == "External perimeter":
                        key = (layer, (x, y), n[:2])
                        segments[key].append((rising, delta))
            x, y, z = n
    return {
        key: sum(delta for _, delta in pair)
        for key, pair in segments.items()
        if len(pair) == 2 and sum(rising for rising, _ in pair) == 1
    }

def main():
    slicer = str(Path(sys.argv[1]).resolve())
    with tempfile.TemporaryDirectory(prefix="prusa-diagonal-gap-") as tmp:
        tmp = Path(tmp)
        model = tmp / "Cylinder.stl"
        make_cylinder(model)
        pairs = {}
        for gap in (0, .12):
            out = tmp / f"gap-{gap}.gcode"
            subprocess.run([slicer, "--datadir", str(tmp / "data"), "--export-gcode",
                            "--seam-position", "edgealigned", "--scarf-seam-placement", "contours",
                            "--scarf-seam-length", "3", "--seam-gap-distance", str(gap),
                            "--output", str(out), str(model)], check=True)
            pairs[gap] = read_pairs(out)
        baseline, clearance = pairs[0], pairs[.12]
        shared = baseline.keys() & clearance.keys()
        if len(shared) < 10:
            raise AssertionError("Not enough matching ramp segments")
        if baseline.keys() != clearance.keys():
            raise AssertionError("Gap unexpectedly changed paired XY paths")
        ratios = [clearance[key] / baseline[key] for key in shared]
        if max(ratios) > 1.002 or min(ratios) >= .985:
            raise AssertionError(f"Unexpected extrusion ratio range: {min(ratios):.5f} to {max(ratios):.5f}")
        print(f"{len(shared)} same-XY ramp pairs, extrusion ratios {min(ratios):.5f} to {max(ratios):.5f}")

if __name__ == "__main__":
    main()
