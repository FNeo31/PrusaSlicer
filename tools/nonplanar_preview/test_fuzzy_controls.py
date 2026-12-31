#!/usr/bin/env python3
"""Synthetic controls for a retained diagnostic slicer binary. NEVER PRINT outputs."""
import argparse,pathlib,re,subprocess,tempfile
p=argparse.ArgumentParser(description=__doc__);p.add_argument('slicer');p.add_argument('diagnostics');a=p.parse_args()
d=pathlib.Path(a.diagnostics);d.mkdir(parents=True,exist_ok=True)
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
'''
V=[(0,0,0),(20,0,0),(20,20,0),(0,20,0),(0,0,4),(20,0,4),(20,20,4),(0,20,4)]
F=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
# Width=.4 nominal nozzle for extrusion, independent synthetic tool boxes.
# Point model is intentionally NOT physically possible for this nozzle.
wide='NP1 0.4 0.15 3 -0.18 -0.18 0 0.18 0.18 0.05 -0.15 -0.15 0.1 0.15 0.15 0.25 -0.5 -0.5 2 0.5 0.5 2.1'
point='NP1 0.4 0 3 -0.01 -0.01 0 0.01 0.01 0.05 -0.02 -0.02 0.1 0.02 0.02 0.25 -0.5 -0.5 2 0.5 0.5 2.1'
mid='NP1 0.4 0 3 -0.10 -0.10 0 0.10 0.10 0.05 -0.15 -0.15 0.1 0.15 0.15 0.25 -0.5 -0.5 2 0.5 0.5 2.1'
cases=[('disabled',0,wide,45),('negative-wide-diag',1,wide,45),('point-diag',1,point,45),('point-axis',1,point,0),('mid-diag',1,mid,45),('mid-axis',1,mid,0),('wide-axis',1,wide,0)]
results={}
with tempfile.TemporaryDirectory() as td:
 stl=pathlib.Path(td)/'synthetic.stl';data=['solid synthetic']
 for face in F:data+=['facet normal 0 0 0','outer loop']+['vertex %g %g %g'%V[i] for i in face]+['endloop','endfacet']
 stl.write_text('\n'.join(data+['endsolid synthetic'])+'\n')
 for name,on,head,angle in cases:
  ini=d/f'{name}.ini';out=d/f'{name}-DO-NOT-PRINT.gcode'
  ini.write_text(config+f'fill_angle = {angle}\nnonplanar_z_fuzzy_enabled = {on}\nnonplanar_head_envelope = {head}\n')
  r=subprocess.run([a.slicer,'--export-gcode','--load',str(ini),'--output',str(out),str(stl)],capture_output=True,text=True)
  if r.returncode or not out.exists():raise RuntimeError(name+': '+r.stdout+'\n'+r.stderr)
  text=out.read_text(errors='replace');count=text.count('; NONPLANAR_TOP path\n')
  xyz_e=sum(1 for line in text.splitlines() if line.startswith('G1 ') and re.search(r'\bZ[-+0-9.]',line) and re.search(r'\bE[-+0-9.]',line) and re.search(r'\b[XY][-+0-9.]',line))
  diag=' | '.join(line for line in text.splitlines() if line.startswith('; NONPLANAR_TOP ready') or line.startswith('; NONPLANAR_TOP accepted') or line.startswith('; NONPLANAR_TOP diagnostics'))
  print(name, 'accepted',count,'XYZ-E',xyz_e,diag,flush=True);results[name]=(count,xyz_e,diag)
assert results['disabled'][0]==0
assert results['negative-wide-diag'][0]==0 and 'head_current_layer=' in results['negative-wide-diag'][2]
assert any(results[x][0]>0 and results[x][1]>0 for x in ('point-diag','point-axis')), 'No mathematical thin-head control accepted'
print('Synthetic controls passed. No physical head or G-code validated.')
