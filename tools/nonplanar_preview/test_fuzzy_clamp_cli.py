#!/usr/bin/env python3
"""Synthetic controls for a retained diagnostic slicer binary. NEVER PRINT outputs."""
import argparse,pathlib,re,subprocess,tempfile,math
p=argparse.ArgumentParser(description=__doc__);p.add_argument('slicer');p.add_argument('diagnostics');p.add_argument('--expect-clamp',action='store_true');p.add_argument('--expect-planar',action='store_true');a=p.parse_args()
assert not (a.expect_clamp and a.expect_planar)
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


# T-shaped top: monotonic axis rows switch from short (extension) to long
# (body) on exactly one of mirrored orientations. This yields a partial
# adjacent-material obstruction rather than only the full-width cube case.
Vxy=[(0,0),(20,0),(20,7),(30,7),(30,13),(20,13),(20,20),(0,20),(0,13),(0,7)]
Ttop=[(0,1,2),(0,2,9),(9,2,5),(9,5,8),(8,5,6),(8,6,7),(2,3,4),(2,4,5)]
wide='NP1 0.4 0.15 3 -0.18 -0.18 0 0.18 0.18 0.05 -0.15 -0.15 0.1 0.15 0.15 0.25 -0.5 -0.5 2 0.5 0.5 2.1'

def make_stl(path,mirror=False):
 n=len(Vxy);vertices=[(30-x if mirror else x,y,z) for z in (0,4) for x,y in Vxy]
 faces=[tuple(reversed(f)) for f in Ttop]+[tuple(x+n for x in f) for f in Ttop]
 for i in range(n):j=(i+1)%n;faces.extend(((i,j,j+n),(i,j+n,i+n)))
 if mirror:faces=[tuple(reversed(f)) for f in faces]
 # Validate closed oriented polygon fixture before native CLI.
 from collections import Counter
 edges=Counter();directed=Counter()
 for a,b,c in faces:
  for x,y in ((a,b),(b,c),(c,a)):edges[tuple(sorted((x,y)))]+=1;directed[x,y]+=1
 assert all(v==2 for v in edges.values()) and all(v==directed[y,x] for (x,y),v in directed.items())
 data=['solid T'];
 for face in faces:data+=['facet normal 0 0 0','outer loop']+['vertex %g %g %g'%vertices[i] for i in face]+['endloop','endfacet']
 path.write_text('\n'.join(data+['endsolid T'])+'\n')

results={}
with tempfile.TemporaryDirectory() as td:
 for mirror in (False,True):
  stl=pathlib.Path(td)/f'T-{int(mirror)}.stl';make_stl(stl,mirror)
  for enabled in (0,1):
   name=f'T-{int(mirror)}-{enabled}';ini=d/f'{name}.ini';out=d/f'{name}-DO-NOT-PRINT.gcode'
   ini.write_text(config+f'fill_angle = 0\nnonplanar_z_fuzzy_enabled = {enabled}\nnonplanar_head_envelope = {wide}\n')
   r=subprocess.run([a.slicer,'--export-gcode','--load',str(ini),'--output',str(out),str(stl)],capture_output=True,text=True)
   if r.returncode or not out.exists():raise RuntimeError(name+': '+r.stdout+'\n'+r.stderr)
   text=out.read_text(errors='replace');count=text.count('; NONPLANAR_TOP path\n')
   diag=' | '.join(line for line in text.splitlines() if line.startswith('; NONPLANAR_TOP ready') or line.startswith('; NONPLANAR_TOP accepted') or line.startswith('; NONPLANAR_TOP diagnostics'))
   match=re.search(r'\bclamped=(\d+)',diag);clamped=int(match.group(1)) if match else 0
   results[name]=(count,clamped,diag);print(name,'accepted',count,'clamped',clamped,diag,flush=True)
   if not enabled:assert count==0
  case=f'T-{int(mirror)}-1';baseline=f'T-{int(mirror)}-0'
  if results[case][0]:
   check_endpoints(case,baseline)
   runs=top_runs(d/f'{case}-DO-NOT-PRINT.gcode');zs=[p[2] for run in runs for a0,b0,de in run for p in (a0,b0)]
   assert min(zs)<4.;print(case,'Z range',min(zs),max(zs),flush=True)
if a.expect_clamp:
 assert sum(v[1] for v in results.values())>0,'T fixtures did not exercise a partially clamped path; inspect diagnostics rather than claiming success'
if a.expect_planar:
 assert all(v[0]==0 and v[1]==0 for v in results.values()),'Old sequential T fixture must remain fully planar under strict collision checks'
 assert all('head_current_layer_clamp_no_relief' in results[k][2] for k in ('T-0-1','T-1-1')),'Known no-relief collision diagnostic missing'
 print('Known T sequential no-relief negative regression passed; not a positive clamp result.')
print('Partial-obstruction synthetic diagnostics complete; never print these G-code files.')
