# Actual G-code replay: low-first with whole-row raise-only correction

Public synthetic probe only. No user head/profile data in this branch.
No native production export or physical print validation yet.

Native baseline replay: GitHub Actions run 53067820073, artifact 18371957222, SHA256 10d2acac7ed58b8fd6e3b9088cb5e1cc870c2822322684a7a59d0572b7223e31.
`actual90.txt` / `actual0.txt` are exact rounded centerline/width/height records extracted from the corresponding synthetic proof G-code using `extract_region_baseline.py`. Entry/exit use actual final perimeter seam-hiding travel and final original infill endpoint. No proprietary geometry or G-code included. The generated synthetic source mesh is a closed valley or flat control, x±12.6, y±3.4, actual layer 4 and preceding 3.8.

Commands:
```
g++ -std=c++17 -O2 tools/nonplanar_preview/test_region_order.cpp -o /tmp/test-region
/tmp/test-region tests/data/nonplanar_synthetic_probe.np3
g++ -std=c++17 -O2 tools/nonplanar_preview/replay_region_actual.cpp -o /tmp/test-actual
/tmp/test-actual tests/data/nonplanar_synthetic_probe.np3 tests/data/region_actual90.txt
/tmp/test-actual tests/data/nonplanar_synthetic_probe.np3 tests/data/region_actual0.txt
```

Actual native 90-degree orientation: 14 x 23.696mm original lines, 127 prior-layer bead moves, eight already-deposited perimeter edges. Previous strict sequence failed on symmetric central row because higher neighboring material was already inside nozzle footprint. Correct **whole row**, both monotone valley halves, upward by the minimum tested micrometre increment that passes the complete old collision guard and travel. Never exceed nominal, never accept unknown, never exempt even the nozzle's first band. A final same-nominal-level attempt must actually pass. Every bisection attempt is separately certified; retain only verified clear trial. Existing centerline crossings are rejected even at nominal tip tangency to prevent duplicate extrusion. All accepted rows commit only to a local transaction; if later row/exit/volume/source fails, discard everything.

Result: 3,360 exact source edges, 78 swept traversals, 331.744mm unchanged XY, 63.958mm varying Z (19.28%), 11 corrected rows, max .008mm, 24.3098 mm³ vs nominal 25.2708, E rounding under target by 0.160138%. Independently replayed every travel and extrusion against exact same current inventory, full head, actual preceding-layer supporting beads, generated triangulated roof interpolation, original geometry and Z/E quantization. No negative controls escaped. 0-degree: 66 lines, 349.536mm, all corrected to nominal (0 varying Z); whole-region native should fall back. Analytic positive 20% proof and negative controls continue passing.

The native adapter uses this planner and enforces no varying Z => planar fallback. Full integration build not run yet; requires native 90-degree positive and 0-degree or flat fallback, original XY/E bounds, Scarf/support/importer/flow regressions. Use optional flow modulation only after re-certifying peak actual deposited bead envelope and all motions; do not post-process E.
