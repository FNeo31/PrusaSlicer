#!/usr/bin/env python3
"""Native PrusaSlicer CLI smoke test. Synthetic head, NEVER print this G-code."""
import argparse
import pathlib
import re
import shutil
import subprocess
import tempfile

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--diagnostics-dir',help='Optional directory for synthetic CLI fixture artifacts; never use for real printing')
p.add_argument('slicer',help='Path to prusa-slicer-console.exe (Windows) or prusa-slicer binary')
a=p.parse_args()
V=[(0,0,0),(20,0,0),(20,20,0),(0,20,0),(0,0,4),(20,0,4),(20,20,4),(0,20,4)]
F=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
config='''layer_height = 0.2
first_layer_height = 0.2
nozzle_diameter = 0.4
perimeters = 2
fill_density = 100%
fill_pattern = rectilinear
top_fill_pattern = monotoniclines
top_solid_layers = 3
bottom_solid_layers = 3
skirts = 0
brim_width = 0
arc_fitting = disabled
scarf_seam_placement = nowhere
ironing = 0
support_material = 0
raft_layers = 0
complete_objects = 0
wipe_tower = 0
z_offset = 0
before_layer_gcode =
layer_gcode =
start_gcode =
end_gcode =
binary_gcode = 0
nonplanar_top_enabled = 0
nonplanar_z_fuzzy_inherit = 1
fuzzy_skin_point_dist = 0.8
fuzzy_skin_thickness = 0.06
nonplanar_head_envelope = NP1 0.4 0.15 3 -0.18 -0.18 0 0.18 0.18 0.05 -0.15 -0.15 0.1 0.15 0.15 0.25 -0.5 -0.5 2 0.5 0.5 2.1
'''
with tempfile.TemporaryDirectory(prefix='prusa-fuzzy-not-for-printing-') as td:
    d=pathlib.Path(td); stl=d/'synthetic.stl'
    data=['solid synthetic']
    for face in F:
        data+=['facet normal 0 0 0','outer loop']+['vertex %g %g %g'%V[i] for i in face]+['endloop','endfacet']
    stl.write_text('\n'.join(data+['endsolid synthetic'])+'\n')
    for enabled in (0,1):
        ini=d/f'fuzzy{enabled}.ini';out=d/f'fuzzy{enabled}.gcode'
        ini.write_text(config+f'nonplanar_z_fuzzy_enabled = {enabled}\n')
        result=subprocess.run([a.slicer,'--export-gcode','--load',str(ini),'--output',str(out),str(stl)],capture_output=True,text=True)
        if result.returncode or not out.exists():raise RuntimeError(result.stdout+'\n'+result.stderr)
        text=out.read_text(errors='replace');count=text.count('; NONPLANAR_TOP path\n')
        for line in text.splitlines():
            if line.startswith('; NONPLANAR_TOP ready') or line.startswith('; NONPLANAR_TOP accepted') or line.startswith('; NONPLANAR_TOP diagnostics'): print(line)
        if a.diagnostics_dir:
            diag=pathlib.Path(a.diagnostics_dir);diag.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(out,diag/f'synthetic-fuzzy-{enabled}-DO-NOT-PRINT.gcode');shutil.copyfile(ini,diag/f'synthetic-fuzzy-{enabled}.ini')
        if not enabled:assert count==0, count
        else:
            assert '; NONPLANAR_TOP ready' in text, 'engine not ready: inspect diagnostic'
            assert count>0, 'no path passed actual material/head validation'
            xyz_e=sum(1 for line in text.splitlines() if line.startswith('G1 ') and re.search(r'\bZ[-+0-9.]',line) and re.search(r'\bE[-+0-9.]',line) and re.search(r'\b[XY][-+0-9.]',line))
            assert xyz_e>0, 'no XYZ-extrusion command'
            print('Actual accepted native top paths:',count,'XYZ extrusion moves:',xyz_e)
print('CLI checks passed. Synthetic head only; G-code was not retained and must not be printed.')
