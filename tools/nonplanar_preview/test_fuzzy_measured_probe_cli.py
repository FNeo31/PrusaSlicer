#!/usr/bin/env python3
"""Synthetic controls for a retained diagnostic slicer binary. NEVER PRINT outputs."""
import argparse,pathlib,re,subprocess,tempfile,math
p=argparse.ArgumentParser(description=__doc__);p.add_argument('slicer');p.add_argument('diagnostics');p.add_argument('--legacy-only',action='store_true');p.add_argument('--contact-tolerance',type=float,default=None);p.add_argument('--minimum-coverage',type=float,default=0.);a=p.parse_args()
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


Vxy=[(0,0),(20,0),(20,7),(30,7),(30,13),(20,13),(20,20),(0,20),(0,13),(0,7)]
Ttop=[(0,1,2),(0,2,9),(9,2,5),(9,5,8),(8,5,6),(8,6,7),(2,3,4),(2,4,5)]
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

# The standard-like probe is a synthetic generic frustum, not a practical
# certification of any actual machine. Outer flat face Ø1 / orifice Ø0.4.
fixtures=pathlib.Path(__file__).resolve().parents[2]/'tests'/'data'
probe=fixtures/'nonplanar_synthetic_probe.stl'
probe_check=subprocess.run([a.slicer,'--check-nonplanar-head',str(probe)],capture_output=True,text=True)
assert probe_check.returncode==0,probe_check.stdout+probe_check.stderr
profiles=['np1'] if a.legacy_only else ['np1','np3'];heads={x:(fixtures/f'nonplanar_synthetic_probe.{x}').read_text().strip() for x in profiles}
# Four shapes: planar 20mm square and both partial obstruction T orientations.
# Test nominal width and .60mm top/solid width (a wider-bead control).
Vbox=[(0,0,0),(20,0,0),(20,20,0),(0,20,0),(0,0,4),(20,0,4),(20,20,4),(0,20,4)]
Fbox=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
def cube(path):
 data=['solid cube']
 for face in Fbox:data+=['facet normal 0 0 0','outer loop']+['vertex %g %g %g'%Vbox[i] for i in face]+['endloop','endfacet']
 path.write_text('\n'.join(data+['endsolid cube'])+'\n')
results=[]
with tempfile.TemporaryDirectory() as td:
 for shape in ('cube','T','T-mirror'):
  stl=pathlib.Path(td)/f'{shape}.stl';cube(stl) if shape=='cube' else make_stl(stl,shape=='T-mirror')
  for width in ('auto','wide'):
   width_config='' if width=='auto' else 'top_infill_extrusion_width = 0.6\nsolid_infill_extrusion_width = 0.6\n'
   for fmt,head in heads.items():
    for enabled in (0,1):
     name=f'{shape}-{width}-{fmt}-{enabled}';ini=d/f'{name}.ini';out=d/f'{name}-DO-NOT-PRINT.gcode'
     extra='' if a.contact_tolerance is None else f'nonplanar_flat_tip_contact_tolerance = {a.contact_tolerance}\nnonplanar_flat_tip_radius = 0.5\n'
     ini.write_text(config+width_config+extra+f'fill_angle = 0\nnonplanar_z_fuzzy_enabled = {enabled}\nnonplanar_head_envelope = {head}\n')
     r=subprocess.run([a.slicer,'--export-gcode','--load',str(ini),'--output',str(out),str(stl)],capture_output=True,text=True)
     if r.returncode or not out.exists():raise RuntimeError(name+': '+r.stdout+'\n'+r.stderr)
     text=out.read_text(errors='replace');count=text.count('; NONPLANAR_TOP path\n')
     diag=' | '.join(line for line in text.splitlines() if line.startswith('; NONPLANAR_TOP ready') or line.startswith('; NONPLANAR_TOP accepted') or line.startswith('; NONPLANAR_TOP diagnostics'))
     m=re.search(r'\bseen=(\d+)',diag);seen=int(m.group(1)) if m else len(top_runs(out));m=re.search(r'\bclamped=(\d+)',diag);clamped=int(m.group(1)) if m else 0
     runs=top_runs(out);total_len=sum(math.hypot(b0[0]-a0[0],b0[1]-a0[1]) for run in runs for a0,b0,de in run);alter_len=sum(math.hypot(b0[0]-a0[0],b0[1]-a0[1]) for run in runs for a0,b0,de in run if abs(a0[2]-b0[2])>1e-8)
     coverage=100*alter_len/total_len if total_len else 0.
     print(name,'paths',count,'of',seen,'clamped',clamped,'variable-Z length coverage %',round(coverage,4),diag,flush=True)
     results.append((name,count,seen,coverage,clamped));assert enabled or count==0
    case=f'{shape}-{width}-{fmt}-1';baseline=f'{shape}-{width}-{fmt}-0'
    if results[-1][1]:check_endpoints(case,baseline)
assert max(r[3] for r in results)>=a.minimum_coverage,'Requested variable-Z coverage not reached; do not claim physical compatibility'
print('Generic synthetic probe comparison done. No physical head or G-code validated.')
