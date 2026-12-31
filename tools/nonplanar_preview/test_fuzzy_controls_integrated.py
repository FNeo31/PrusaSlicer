#!/usr/bin/env python3
"""Synthetic controls for a retained diagnostic slicer binary. NEVER PRINT outputs."""
import argparse,pathlib,re,subprocess,tempfile,math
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
cases=[('disabled',0,wide,45),('disabled-axis',0,wide,0),('negative-wide-diag',1,wide,45),('point-diag',1,point,45),('point-axis',1,point,0),('mid-diag',1,mid,45),('mid-axis',1,mid,0),('wide-axis',1,wide,0)]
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
# Verify real output coordinates, not only writer markers. Group top surface
# extrusion runs by intervening non-extrusion XY moves, preserving absolute or
# relative extrusion. The synthetic patterns are disconnected straight lines.
def top_runs(path):
 pos=[0.,0.,0.];e=0.;relative_e=False;relative_xyz=False;top=False;run=[];runs=[]
 def flush():
  nonlocal run
  if run:runs.append(run);run=[]
 for line in path.read_text(errors='replace').splitlines():
  if line.startswith(';TYPE:'):
   flush();top=line[6:].strip()=='Top solid infill'
  code=line.split(';',1)[0].strip().upper()
  if not code:continue
  cmd=code.split()[0]
  if cmd=='M82':relative_e=False;continue
  if cmd=='M83':relative_e=True;continue
  if cmd=='G90':relative_xyz=False;continue
  if cmd=='G91':relative_xyz=True;continue
  if cmd not in ('G0','G1','G92'):continue
  v={k:float(x) for k,x in re.findall(r'([XYZE])\s*([-+]?(?:\d*\.\d+|\d+\.?\d*))',code)}
  old=pos.copy();olde=e
  if cmd=='G92':
   for i,k in enumerate('XYZ'):
    if k in v:pos[i]=v[k]
   if 'E' in v:e=v['E']
   continue
  for i,k in enumerate('XYZ'):
   if k in v:pos[i]=pos[i]+v[k] if relative_xyz else v[k]
  if 'E' in v:e=e+v['E'] if relative_e else v['E']
  xy=math.hypot(pos[0]-old[0],pos[1]-old[1])
  if top and xy>1e-8:
   if e-olde>1e-8:run.append((old,pos.copy(),e-olde))
   else:flush()
 flush();return runs

def key(run):
 a=tuple(round(x,3) for x in run[0][0][:2]);b=tuple(round(x,3) for x in run[-1][1][:2]);return tuple(sorted((a,b)))

def check_endpoints(case,baseline):
 refs={key(r):r for r in top_runs(d/f'{baseline}-DO-NOT-PRINT.gcode')}
 runs=top_runs(d/f'{case}-DO-NOT-PRINT.gcode');altered=0
 for run in runs:
  if not any(abs(a[2]-b[2])>1e-8 for a,b,de in run):continue
  altered+=1;k=key(run);assert k in refs,(case,'endpoint mismatch',k)
  assert abs(run[0][0][2]-4)<1e-6 and abs(run[-1][1][2]-4)<1e-6,(case,'nominal endpoint Z lost')
  p,q=k;dx=q[0]-p[0];dy=q[1]-p[1];L=math.hypot(dx,dy);assert L>0
  for a,b,de in run:
   assert de>0 and 3.8<a[2]<=4.000001 and 3.8<b[2]<=4.000001
   for pt in (a,b):
    perpendicular=abs((pt[0]-p[0])*dy-(pt[1]-p[1])*dx)/L
    along=((pt[0]-p[0])*dx+(pt[1]-p[1])*dy)/L
    assert perpendicular<=.002 and -.002<=along<=L+.002,(case,'left original XY line')
  assert sum(x[2] for x in run)<=sum(x[2] for x in refs[k])+.001,(case,'unexpected extra extrusion')
 assert altered>0,(case,'no variable Z extrusion runs')
 print(case,'validated exact endpoint XY/Z for',altered,'actual variable-Z runs')

assert results['disabled'][0]==0 and results['disabled-axis'][0]==0
for control in ('negative-wide-diag','wide-axis'):
 assert results[control][0]==0 and 'head_current_layer=' in results[control][2],(control,'unsafe wide-head clearance regression')
for control,baseline in (('point-diag','disabled'),('point-axis','disabled-axis')):
 assert results[control][0]>3 and results[control][1]>0,(control,'narrow head did not gain eligible paths')
 assert 'endpoint_rounding=' not in results[control][2],(control,'unchanged integer endpoint rejected')
 check_endpoints(control,baseline)
print('All integrated synthetic controls passed. No physical head or G-code validated.')
