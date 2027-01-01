import re,sys,math,pathlib
path=pathlib.Path(sys.argv[1]);pos=[0.,0.,0.];e=0.;layer=-1.;w=0.;h=.2;role='';relative_e=False;relative_xyz=False
prior=[];current=[];top=[];entry=None;end=None;last=None
for line in path.read_text().splitlines():
 if line.startswith(';Z:'):layer=float(line[3:])
 if line.startswith(';HEIGHT:'):h=float(line[8:])
 if line.startswith(';WIDTH:'):w=float(line[7:])
 if line.startswith(';TYPE:'):role=line[6:].strip()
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
 if layer==4. and role!='Top solid infill' and xy>1e-8 and e<=olde+1e-8 and (abs(pos[0]-100)>11.87 and abs(pos[1]-100)>3.0):
  entry=pos.copy() # last perimeter seam-hiding travel, before the next infill travel
 if xy<=1e-8 or e-olde<=1e-8:continue
 a=[round(old[0]-100,3),round(old[1]-100,3),old[2]]
 b=[round(pos[0]-100,3),round(pos[1]-100,3),pos[2]]
 if abs(layer-3.8)<1e-6:prior.append([*a,*b,w,h])
 if abs(layer-4.)<1e-6:
  if role=='Top solid infill':top.append([*a,*b,w,h]);end=pos.copy()
  elif not top:current.append([*a,*b,w,h])
assert entry and end and prior and current and top
print('entry',entry,'exit',end,'prior',len(prior),'current',len(current),'top',len(top),file=sys.stderr)
with open(sys.argv[2],'w') as f:
 print(*[round(entry[0]-100,3),round(entry[1]-100,3),entry[2]],*[round(end[0]-100,3),round(end[1]-100,3),end[2]],file=f)
 for group in (prior,current,top):
  print(len(group),file=f)
  for b in group:print(*b,file=f)
