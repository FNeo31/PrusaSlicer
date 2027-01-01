# Head import and native Fuzzy Z smoke tests

`tests/data/nonplanar_head_origin.step` and `.stl` are deliberately synthetic, asymmetric CAD fixtures, **not real printer heads**. Do not print any G-code produced with them. Both have nozzle tip at `(0,0,0)`, source X bounds -1..7 mm, Y -5..1 mm, Z 0..6 mm. STEP head import uses the existing OCCT wrapper with 0.005 mm absolute chord deflection / 5 degree angular deflection and 0.02 mm profile expansion, without plate centering, scaling or changing axes. Use **Verificar envolvente**: bands in XZ/YZ and orange nozzle tip. The source orientation and full real physical assembly must still be confirmed before saving a printer profile. The requested physical clearance is additional to the CAD mesh uncertainty. A model below the tip, incomplete STEP mesh, or missing head is rejected.

## GUI check (Windows)
1. Open head setup and import `tests/data/nonplanar_head_origin.step`. Z/X/Y tip fields must be 0; displayed extents must match above. Click Verificar envolvente; bands must show.
2. Repeat with STL; same source extents, zero triangulation padding, no recentring. Set tip Z to 0.1 and verify: reject. Return Z to zero.
3. For the real CAD/physical head, confirm exact orientation and matching nozzle, all hardware/components, and a conservative extra clearance; do not print using synthetic geometry.
4. Fuzzy Skin Z controls are under Print Settings > Layers and Perimeters: enable, inherit wall settings (default), independent depth and spacing. Normal side-wall Fuzzy Skin controls are unchanged. Effective depth is always capped by minimum layer gap, slope, maximum drop and collision checks.

## CLI smoke test (generated G-code only)
Run `python tools/nonplanar_preview/test_fuzzy_cli.py PATH_TO_PRUSA_SLICER_CONSOLE` on a built candidate. Uses disposable cube and synthetic head, checks actual exported G-code and deletes temp files. A rejection/no accepted contour is a failed smoke test, not permission to print.

Linked tests (CMake tests enabled): filter `[HeadImport]`, `[ZFuzzy]`, `[NonPlanar]`. The tests must pass on the target Windows build before claiming working integration. Physical validation on a small shallow slope/cube with the verified real head remains separate.

## Exact head importer CLI (no additional C++ test build)

`prusa-slicer-console.exe --check-nonplanar-head HEAD.step` (or `.stl`) calls the same native helper used in the dialog and reports JSON: original source bounds, padded envelope bounds, units, tip, triangle and band counts, and default nozzle diameter 0.4 mm (override with `--nozzle-diameter 0.6`). It uses 0.15 mm illustrative extra clearance; real clearance is set in the dialog. Success only confirms geometry, never physical safety; `physical_confirmed` is always false. Invalid geometry or below-tip Z exits nonzero. No G-code or profile is written. Do not mix with print/export actions.

CI command: `python tools/nonplanar_preview/test_head_import_cli.py PATH_TO_PRUSA_SLICER_CONSOLE` exercises both native STEP and STL paths, original assembly extents and mesh padding; invalid STEP, missing file and a closed STL shifted below the nozzle are all required to fail. This uses the already built executable with its normal OCCT wrapper DLL and does not require `SLIC3R_BUILD_TESTS=ON`.

## Optional private preloaded Ender head

The Windows portable app may look for `heads/Ender_FN_Head_Simplificada.stl` beside `prusa-slicer.exe`. This file is not bundled by public CI. If supplied privately, first-time opening of the setup imports it with the exact same STL importer; otherwise select it normally or use **Cabeça Ender simplificada...**. The orange tip is still checked at (0,0,0). Physical confirmation is always unchecked after load; independently verify the real assembly, orientation, nozzle and clearance before saving. Removing a model and saving the empty profile does not automatically reimport it next time. Neither copying the file nor the CLI diagnostic certifies printing.
