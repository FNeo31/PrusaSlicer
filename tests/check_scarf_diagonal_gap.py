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
        # The default filament override can mask the global seam-gap option on both runs.
        # Test both explicit inheritance and override precedence independently.
        cases = {
            "no-gap": ("0", "nil"),
            "global-gap": ("0.12", "nil"),
            "filament-gap": ("0", "0.12"),
            "filament-zero": ("0.12", "0"),
        }
        for name, (gap, override) in cases.items():
            settings = tmp / f"{name}.ini"
            settings.write_text(f"seam_gap_distance = {gap}\nfilament_seam_gap_distance = {override}\n",
                                encoding="utf-8")
            out = tmp / f"{name}.gcode"
            subprocess.run([slicer, "--datadir", str(tmp / "data"), "--load", str(settings),
                            "--export-gcode", "--seam-position", "edgealigned",
                            "--scarf-seam-placement", "contours", "--scarf-seam-length", "3",
                            "--output", str(out), str(model)], check=True)
            desc = [line for line in out.read_text(errors="replace").splitlines()
                    if line.startswith(("; seam_gap_distance =", "; filament_seam_gap_distance ="))]
            print(f"{name}: {desc}", flush=True)
            pairs[name] = read_pairs(out)
        baseline, clearance = pairs["no-gap"], pairs["global-gap"]
        if pairs["filament-zero"] != baseline:
            raise AssertionError("Zero filament override did not take precedence")
        if pairs["filament-gap"] != clearance:
            raise AssertionError("Filament override did not match equivalent global gap")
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
