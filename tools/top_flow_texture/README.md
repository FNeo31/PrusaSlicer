# Top flow texture (experimental)
This candidate is based on the planar/head-import-only edition. It changes extrusion E,
not the top geometry. Default is off. In Print Settings > Layers and Perimeters >
Fuzzy skin (experimental), controls are Top flow texture, Top flow variation (0–15%,
default 8), and Top flow texture wavelength (1–8 mm, default 2). The settings are
independent of ordinary fuzzy walls and scarf seams. Intensity is not a Z height.

Only eligible straight, ordinary (unit extrusion and height fraction) TopSolidInfill
segments are modulated; first-layer, bridge/overhang, ironing, spiral-vase, arc,
perimeter, internal solid, travel and retract paths are untouched. Ironing and
vase mode disable the UI controls and the generator guards the same restrictions.
Smaller lines that cannot fit a full wave remain unchanged.

The actual wavelength is at least 4x the larger of nozzle diameter and bead width.
Each wave has eight deterministic subdivisions along the original line. A weighted
zero-mean modulation preserves the exact quantized E of the unsplit line, with no
negative increments or sub-nozzle movement spam. If rounding would exceed the
bounded variation plus 0.5 percentage-point quantization tolerance, the original
unsplit extrusion is emitted. The generated top speed respects both configured
volumetric caps using the conservative peak flow factor and filament multiplier.
This is a numerical deposition model, not a measured prediction of printed
surface height, pressure advance, adhesion, or voids. Use a small calibration
coupon and begin with ±8%, not the maximum.

A generic helper accepts true measured path lengths and is reusable with future
certified nonplanar paths. That combination is **not enabled here**. It requires a
fresh deposition-envelope and nozzle-clearance certification at maximum local
extrusion plus peak-speed enforcement. Never apply the planar flow modulation
after nonplanar collision certification as a postprocessor.

## Test status
- Standalone C++ planner test — 1,222 plans / 139,664 emitted segments passed.
  Includes geometry quantization, positive bounded E, exact nominal totals in
  absolute and relative extrusion, true XYZ lengths, seeded repeatability,
  nozzle spacing, and peak volume cap.
- GCode.cpp syntax checked with exact baseline GCode.hpp, passed.
- PrintConfig.cpp GCC syntax pass remains blocked by the same 34 pre-existing
  ambiguous enum initializers found in an unchanged baseline source.
- Native CLI test prepared; run with a built PrusaSlicer console executable.
  Tests cube and unsupported bridge coverage, relative/absolute E, geometry,
  volume, off/on and ironing. The CLI test and physical printing have not run
  against a new executable.

Run standalone:
```
g++ -std=c++17 -O2 -Isrc tests/fff_print/test_top_flow_texture_standalone.cpp -o /tmp/test_top_flow_texture
/tmp/test_top_flow_texture
```
Run executable integration test after building:
```
python tools/top_flow_texture/test_cli.py path/to/prusa-slicer-console
```
