#!/usr/bin/env python3
"""Actual native exporter regression for experimental region ordering.
Outputs diagnostic G-code only. NEVER PRINT.
Baseline-only can run against the retained old diagnostic binary without rebuild.
"""
import argparse, pathlib, re, subprocess, math
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('slicer');p.add_argument('diagnostics');p.add_argument('--baseline-only',action='store_true');p.add_argument('--flow-repeat',action='store_true');args=p.parse_args()
out=pathlib.Path(args.diagnostics);out.mkdir(parents=True,exist_ok=True)
root=pathlib.Path(__file__).resolve().parents[2]
head=(root/'tests/data/nonplanar_synthetic_probe.np3').read_text().strip()
def height(x,y):return min(4.,3.94+abs(y)/.4*.010+max(0.,abs(x)-2.)*.008)
def model(path,flat=False):
    # Closed heightfield with nominal bottom/perimeters, no private CAD.
    xs=[-12.6+i*.2 for i in range(127)]
    ys=[-3.4+j*.2 for j in range(35)]
    nx,ny=len(xs),len(ys);N=nx*ny
    V=[(round(x,6),round(y,6),0.) for y in ys for x in xs]+[(round(x,6),round(y,6),4. if flat else round(height(x,y),6)) for y in ys for x in xs]
    faces=[]
    for j in range(ny-1):
        for i in range(nx-1):
            a=j*nx+i;b=a+1;c=a+nx+1;d=a+nx
            faces += [(a,c,b),(a,d,c),(N+a,N+b,N+c),(N+a,N+c,N+d)]
    boundary=list(range(nx))+[j*nx+nx-1 for j in range(1,ny)]+[(ny-1)*nx+i for i in range(nx-2,-1,-1)]+[j*nx for j in range(ny-2,0,-1)]
    for a,b in zip(boundary,boundary[1:]+boundary[:1]):faces += [(a,b,b+N),(a,b+N,a+N)]
    from collections import Counter
    edges=Counter();directed=Counter()
    for a,b,c in faces:
        for i,j in ((a,b),(b,c),(c,a)):edges[tuple(sorted((i,j)))]+=1;directed[i,j]+=1
    assert all(n==2 for n in edges.values()) and all(n==directed[j,i] for (i,j),n in directed.items())
    data=['solid valley']
    for f in faces:data+=['facet normal 0 0 0','outer loop']+['vertex %.6f %.6f %.6f'%V[i] for i in f]+['endloop','endfacet']
    path.write_text('\n'.join(data+['endsolid valley'])+'\n')
def top_trace(path):
    pos=[0.,0.,0.];e=0.;relative_e=False;relative_xyz=False;top=False;segments=[]
    for line in path.read_text(errors='replace').splitlines():
        if line.startswith(';TYPE:'):top=line[6:].strip()=='Top solid infill'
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
        if top and math.hypot(pos[0]-old[0],pos[1]-old[1])>1e-8 and e-olde>1e-8:
            segments.append((old,pos.copy(),e-olde))
    return segments
def intervals(segments):
    # Only horizontal or vertical monotonic lines supported by this fixture.
    tracks={}
    for a,b,e in segments:
        if abs(a[1]-b[1])<.00101:ax=0;track=round((a[1]+b[1])/2,3)
        elif abs(a[0]-b[0])<.00101:ax=1;track=round((a[0]+b[0])/2,3)
        else:raise AssertionError(('nonaxis baseline',a,b))
        tracks.setdefault((ax,track),[]).append(tuple(sorted((a[ax],b[ax]))))
    merged={}
    for track,item in tracks.items():
        runs=[]
        for a,b in sorted(item):
            if runs and a-runs[-1][1]<.002:
                assert a>=runs[-1][1]-.002,('double extruded XY',track,a,b,runs[-1])
                runs[-1]=(runs[-1][0],max(runs[-1][1],b))
            else:runs.append((a,b))
        merged[track]=runs
    return merged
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
extrusion_multiplier = 1
retract_restart_extra = 0
nonplanar_z_fuzzy_enabled = 0
nonplanar_max_drop = 0.08
nonplanar_min_height = 0.08
nonplanar_max_slope = 15
'''
cases=[]
for flat in (False,True):
    stl=out/('flat.stl' if flat else 'valley.stl');model(stl,flat)
    for angle in (0,90):
        results={}
        for enabled in ((0,) if args.baseline_only else (0,1)):
            label=f'{stl.stem}-{angle}-{enabled}';ini=out/f'{label}.ini';gcode=out/f'{label}-DO-NOT-PRINT.gcode'
            extra='' if args.baseline_only else f'nonplanar_region_order_enabled = {enabled}\n'
            ini.write_text(config+extra+f'fill_angle = {angle}\nnonplanar_top_enabled = {enabled}\nnonplanar_head_envelope = {head}\n')
            r=subprocess.run([args.slicer,'--export-gcode','--load',str(ini),'--output',str(gcode),str(stl)],capture_output=True,text=True)
            assert r.returncode==0 and gcode.exists(),r.stdout+r.stderr
            text=gcode.read_text(errors='replace');trace=top_trace(gcode)
            assert trace,(label,'no top paths')
            diag=' | '.join(line for line in text.splitlines() if line.startswith('; NONPLANAR'))
            length=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b,e in trace)
            variable=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b,e in trace if abs(b[2]-a[2])>1e-8)
            results[enabled]=(intervals(trace),length,variable,sum(e for a,b,e in trace),diag,trace)
            print(label,'top_xy_mm',length,'variable_Z_mm',variable,'E',results[enabled][3],diag,flush=True)
            if enabled and args.flow_repeat:
                flow_ini=out/f'{label}-flow.ini';flow_gcode=out/f'{label}-flow-DO-NOT-PRINT.gcode'
                flow_ini.write_text(ini.read_text()+'top_flow_texture = 1\ntop_flow_texture_intensity = 8%\ntop_flow_texture_spacing = 2\nmax_volumetric_extrusion_rate_slope_positive = 0\nmax_volumetric_extrusion_rate_slope_negative = 0\n')
                run=subprocess.run([args.slicer,'--export-gcode','--load',str(flow_ini),'--output',str(flow_gcode),str(stl)],capture_output=True,text=True)
                assert run.returncode==0 and flow_gcode.exists(),run.stdout+run.stderr
                flow_text=flow_gcode.read_text(errors='replace');flow_trace=top_trace(flow_gcode)
                assert [(a,b) for a,b,e in trace]==[(a,b) for a,b,e in flow_trace],('flow altered XY/Z',label)
                assert abs(sum(e for _,_,e in trace)-sum(e for _,_,e in flow_trace))<.000011,('flow net E changed',label)
                markers=[l for l in flow_text.splitlines() if l.startswith('; NONPLANAR_REGION_FLOW') or l.startswith('; NONPLANAR_LINE_FLOW')]
                n=sum(int(re.search(r'modified_segments=(\d+)',l)[1]) for l in markers)
                changed=0
                for (a,b,base),(_,_,f) in zip(trace,flow_trace):
                    if abs(base-f)>1e-7:changed+=1
                    assert f>0 and abs(f-base)<=.08*base+.000011,('flow bound',base,f)
                assert n==changed,('flow counter mismatch',n,changed)
                if n==0:
                    assert trace==flow_trace,('zero-capacity fallback altered E',label)
                    def motions(src):return [l.split(';',1)[0].strip() for l in src.splitlines() if re.match(r'^G(?:0|1|92)\b',l)]
                    assert motions(text)==motions(flow_text),('zero-capacity fallback altered travel/F/E',label)
                if 'NONPLANAR_REGION certified' in diag: assert markers,('missing region flow diagnostics',label)
                print(label,'combined texture changed segments',n,'of',len(trace),' | '.join(markers),flush=True)
        if args.baseline_only:continue
        base,after=results[0],results[1]
        assert base[0]==after[0],('changed XY infill intervals',stl.stem,angle)
        assert abs(base[1]-after[1])<.005*base[1] and after[3]<=base[3]+.001
        if flat or angle==0:
            # Known strict fallback: exact baseline top geometry and E, not
            # merely absence of a success marker.
            assert after[2]==0 and 'NONPLANAR_REGION certified' not in after[4],(stl.stem,angle,'unexpected variable Z')
            assert base[5]==after[5],(stl.stem,angle,'fallback changed planar trace')
        else:
            assert after[2]>=50.,('meaningful native valley90 coverage',after[2])
            assert 'NONPLANAR_REGION certified' in after[4], 'no native region certificate'
            assert 0<after[3]<base[3], 'physical thinner region did not reduce E'
            for a,b,e in after[5]:
                assert 3.92-1e-6<=a[2]<=4.000001 and 3.92-1e-6<=b[2]<=4.000001 and e>0
            cases.append(after[2])
if not args.baseline_only:
    assert max(cases)>=50.,'No actual varying-Z region could be certified; do not claim native integration success'
print('Native regression complete; no G-code is authorized for printing.')
