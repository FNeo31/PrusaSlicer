# Positive-height top texture — separate mathematical checkpoint

Experimental dry-run only. No settings, native emission, print configuration, writer, or workflow changed. Do not treat this as printable. Existing downward Fuzzy Z, baseline-clamp and NP3 candidates remain separate; this is a concept/helper for future atomic top-region planning.

## Why a positive texture needs separate integration

The existing native GCode writer emits XYZ only when either `height_fraction < 1`. Passing a fraction above one into it would incorrectly emit XY while increasing E. More importantly the current contouring safeguards rely on every deposited point being at/below nominal Z. A positive feature can obstruct later nominal-Z travels, wipes, ordinary top/perimeter lines, later layers and printer end routines. A genuine positive mode must transactionally validate all subsequent extrusion and all travel/retraction/wipe/exit transitions (or restrict to a fully known final layer with a verified exit) before enabling the XYZ writer path. It must cap actual volumetric flow and Z kinematics and preserve original XY coverage. Unknowns fallback atomically; no blanket tip exemption. This is not the separately requested fixed-Z/flow-only texture.

## Helper and tests

`plan_positive_top_path` generates original XY samples and bounded positive height using a caller-supplied confirmed-exterior-top rise query and complete swept clearance. Request capped at 25% layer height, width-valid rounded rectangle, configured rise and maximum E ratio; fade endpoints to original nominal, slope checked; Simpson bead-area integration computes actual E ratios. `positive_guarded_travel` rejects falsely reported material bound, requires known actual highest emitted material and machine Z ceiling, validates full head during lift, traverse and descent, and returns candidate motions only without mutating writer. This helper is not a full native travel plan.

Local C++20 linked pure-math test passes: positive Z=4.035mm for layer height=.2mm, maximum flow ratio 1.15042; original nominal endpoints maintained; tighter flow cap rejects. Direct nominal-Z traverse over synthetic raised bead is correctly rejected; complete guarded lift/traverse/descent across it passes; descending onto raised material, Z ceiling, incorrect material bound and unknown inventory reject. No physical printer or user CAD in this test.

Next step: only after clamp/NP3 and user-selected fixed-Z fallback are evaluated, build whole-final-layer atomic workflow and a native proof of guarded writer/flow/travel, then evaluate practical coverage. No CI or release in this checkpoint.
