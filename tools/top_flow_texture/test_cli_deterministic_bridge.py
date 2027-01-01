#!/usr/bin/env python3
"""Future executable-level regression for the candidate. Never sends G-code to hardware."""
import argparse, math, re, subprocess, tempfile
from contextlib import nullcontext
from pathlib import Path

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('slicer',help='PrusaSlicer command-line executable')
p.add_argument('--diagnostics-dir',type=Path,help='Keep generated fixtures/G-code for QA')
p.add_argument('--threads',type=int,default=1,help='Deterministic slicing thread count for exact route comparison')
args=p.parse_args()

def make_box(path):
    vertices=[(0,0,0),(30,0,0),(30,20,0),(0,20,0),(0,0,2),(30,0,2),(30,20,2),(0,20,2)]
    faces=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
    with path.open('w') as f:
        f.write('solid cube\n')
        for tri in faces:
            f.write('facet normal 0 0 0\nouter loop\n')
            for i in tri: f.write('vertex %s %s %s\n'%vertices[i])
            f.write('endloop\nendfacet\n')
        f.write('endsolid cube\n')

def make_bridge(path, asym=False):
    # U-section prism, a genuinely unsupported span. The x/z profile is
    # triangulated without overlapping boxes or open edges.
    # Slightly unequal pillar widths and non-integer depth remove the exact mirror tie.
    xz=([(0,0),(5.7,0),(5.7,4),(23.1,4),(23.1,0),(30.7,0),(30.7,6),(23.1,6),(5.7,6),(0,6)] if asym else [(0,0),(6,0),(6,4),(24,4),(24,0),(30,0),(30,6),(24,6),(6,6),(0,6)])
    vertices=[(x,y,z) for y in (0,20.37 if asym else 20) for x,z in xz]
    floor=[(0,1,2),(0,2,8),(0,8,9),(2,3,7),(2,7,8),(3,4,5),(3,5,6),(3,6,7)]
    faces=floor+[(c+10,b+10,a+10) for a,b,c in floor]
    for i in range(len(xz)):
        j=(i+1)%len(xz)
        faces.extend([(j,i,i+10),(j,i+10,j+10)])
    with path.open('w') as f:
        f.write('solid bridge\n')
        for tri in faces:
            f.write('facet normal 0 0 0\nouter loop\n')
            for i in tri: f.write('vertex %s %s %s\n'%vertices[i])
            f.write('endloop\nendfacet\n')
        f.write('endsolid bridge\n')

def gcode_moves(path):
    role='';pos=[0.,0.,0.];e=0.;relative=False;xyz_relative=False;feed=0.
    moves=[]
    for line in path.read_text().splitlines():
        if line.startswith(';TYPE:'): role=line.split(':',1)[1].strip()
        body=line.split(';',1)[0].strip()
        if not body:continue
        command=body.split()[0].upper()
        v={k.upper():float(n) for k,n in re.findall(r'([XYZEF])\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))',body,re.I)}
        if command=='M82':relative=False
        elif command=='M83':relative=True
        elif command=='G90':xyz_relative=False
        elif command=='G91':xyz_relative=True
        elif command=='G92':
            if 'E' in v:e=v['E']
            for i,k in enumerate('XYZ'):
                if k in v:pos[i]=v[k]
        elif command in ('G0','G1'):
            before=tuple(pos)
            for i,k in enumerate('XYZ'):
                if k in v:pos[i]=v[k]+(pos[i] if xyz_relative else 0.)
            de=0.
            if 'E' in v:
                de=v['E'] if relative else v['E']-e
                e+=de
            if 'F' in v:feed=v['F']/60
            if tuple(pos)!=before or abs(de)>1e-8:
                moves.append((role,before,tuple(pos),de,feed))
    return moves

def top(m):return 'top solid infill' in m[0].lower() and m[3]>0 and math.dist(m[1],m[2])>1e-8
def close(a,b,t=.00002):return math.dist(a,b)<t
def along(p,a,b):
    v=[b[i]-a[i] for i in range(3)];w=[p[i]-a[i] for i in range(3)]
    d=sum(x*x for x in v);t=sum(x*y for x,y in zip(v,w))/d
    return t,math.dist(p,[a[i]+t*v[i] for i in range(3)])

def check(base,texture,no_variation=False):
    i=0;changed=0;subdivided=0
    area=math.pi*(1.75/2)**2
    for original in base:
        assert i<len(texture)
        if not top(original):
            actual=texture[i];i+=1
            assert original[0]==actual[0] and close(original[1],actual[1]) and close(original[2],actual[2]),(original,actual)
            assert abs(original[3]-actual[3])<=.00002,(original,actual)
            continue
        _,a,b,e,_=original;j=i;prev=a;total=0.;peak_q=0.
        assert close(texture[i][1],a)
        while i<len(texture):
            actual=texture[i];i+=1
            assert top(actual) and close(actual[1],prev)
            t,error=along(actual[2],a,b)
            assert -.0001<=t<=1.0001 and error<.0016 and abs(actual[2][2]-a[2])<1e-7
            length=math.dist(actual[1],actual[2]);ratio=(actual[3]/length)/(e/math.dist(a,b))
            assert .84<=ratio<=1.16,ratio
            peak_q=max(peak_q,actual[3]/length*area*actual[4])
            changed+=abs(ratio-1)>.02
            total+=actual[3];prev=actual[2]
            if close(prev,b):break
        assert close(prev,b) and abs(total-e)<=.00002,(e,total)
        if i-j>1: assert peak_q<=2.31,peak_q
        subdivided+=i-j>1
    assert i==len(texture)
    if no_variation: assert changed==0 and subdivided==0,(changed,subdivided)
    else: assert changed>20 and subdivided>2,(changed,subdivided)
    return changed,subdivided

if args.diagnostics_dir:
    args.diagnostics_dir.mkdir(parents=True,exist_ok=True)
with (nullcontext(str(args.diagnostics_dir)) if args.diagnostics_dir else tempfile.TemporaryDirectory()) as td:
    d=Path(td);model=d/'fixture.stl';make_box(model)
    parser_sample=d/'parser_sample.gcode'
    parser_sample.write_text('G90\nM83\nG92 E0\n;TYPE:Top solid infill\nG1 X1 E.07666 F600\nG1 E-.25\nG1 E+.25\nM82\nG92 E0\nG1 X2 E.4\nG1 X3 E.425\n')
    assert all(abs(actual[3]-expected)<1e-10 for actual,expected in zip(gcode_moves(parser_sample),(.07666,-.25,.25,.4,.025)))
    assert len(gcode_moves(parser_sample))==5

    settings='''layer_height = 0.2
first_layer_height = 0.2
nozzle_diameter = 0.4
filament_diameter = 1.75
use_volumetric_e = 0
extrusion_multiplier = 1.05
max_volumetric_speed = 3
max_volumetric_extrusion_rate_slope_positive = 0
max_volumetric_extrusion_rate_slope_negative = 0
filament_max_volumetric_speed = 2.3
top_solid_layers = 3
bottom_solid_layers = 3
perimeters = 2
fill_density = 15%
top_fill_pattern = monotoniclines
top_solid_infill_speed = 80
cooling = 0
arc_fitting = disabled
gcode_comments = 1
gcode_flavor = marlin2
'''
    def slice_file(label,relative,enabled,ironing=False,fixture=model,pressure=False):
        ini=d/(label+'.ini');out=d/(label+'.gcode')
        # Marlin relative E is valid only when each layer resets E. The
        # native preamble already emits M82/M83 from use_relative_e_distances;
        # never add G92 E0 to an absolute-E layer (its validator forbids it).
        mode_gcode = 'layer_gcode = G92 E0\n' if relative else 'layer_gcode = \n'
        effective_settings=settings
        if pressure:
            effective_settings=effective_settings.replace('max_volumetric_extrusion_rate_slope_positive = 0','max_volumetric_extrusion_rate_slope_positive = 1.8').replace('max_volumetric_extrusion_rate_slope_negative = 0','max_volumetric_extrusion_rate_slope_negative = 1.8')
        ini.write_text(effective_settings+mode_gcode+f'use_relative_e_distances = {int(relative)}\ntop_flow_texture = {int(enabled)}\ntop_flow_texture_intensity = 15%\ntop_flow_texture_spacing = 2\nironing = {int(ironing)}\n')
        r=subprocess.run([args.slicer,'--threads',str(args.threads),'--load',str(ini),'--export-gcode','--output',str(out),str(fixture)],capture_output=True,text=True)
        assert r.returncode==0 and out.is_file(),(r.stdout,r.stderr)
        return gcode_moves(out)
    for relative in (False,True):
        base=slice_file('base'+str(relative),relative,False)
        texture=slice_file('flow'+str(relative),relative,True)
        print('PASS',('relative' if relative else 'absolute'),'E:',check(base,texture))
        ir0=slice_file('ironing_off'+str(relative),relative,False,True)
        ir1=slice_file('ironing_on'+str(relative),relative,True,True)
        # When disabled by ironing, there is no texture and all geometry/E is unchanged.
        assert len(ir0)==len(ir1)
        for a,b in zip(ir0,ir1):
            assert a[0]==b[0] and close(a[1],b[1]) and close(a[2],b[2]) and abs(a[3]-b[3])<=.00002
        pe0=slice_file('pressure_off_texture'+str(relative),relative,False,pressure=True)
        pe1=slice_file('pressure_on_texture'+str(relative),relative,True,pressure=True)
        assert len(pe0)==len(pe1)
        for a,b in zip(pe0,pe1):
            assert a[0]==b[0] and close(a[1],b[1]) and close(a[2],b[2]) and abs(a[3]-b[3])<=.00002 and abs(a[4]-b[4])<=1e-8
        print('PASS pressure equalizer guard',relative)
    # Original mirrored fixture retains exact equality and all prior checks.
    # Require OFF/OFF baseline exact BEFORE judging ON/OFF. A single thread
    # eliminates the incidental island-order race seen in run 53194559953.
    for asym in (False,True):
        label='asymmetric' if asym else 'symmetric'
        bridge=d/('bridge-'+label+'.stl');make_bridge(bridge,asym)
        b0=slice_file(label+'-bridge-base',True,False,fixture=bridge)
        repeat=slice_file(label+'-bridge-base-repeat',True,False,fixture=bridge)
        b1=slice_file(label+'-bridge-flow',True,True,fixture=bridge)
        assert any('bridge' in m[0].lower() and m[3]>0 for m in b0),'fixture needs real bridge extrusions'
        assert len(b0)==len(repeat),(label,'baseline length',len(b0),len(repeat))
        for a,b in zip(b0,repeat):
            assert a[0]==b[0] and close(a[1],b[1]) and close(a[2],b[2]) and abs(a[3]-b[3])<=.00002 and abs(a[4]-b[4])<=1e-8,(label,'OFF/OFF nondeterminism',a,b)
        print('PASS deterministic OFF/OFF baseline',label)
        print('PASS bridge fixture',label,check(b0,b1))
    print('PASS top-only modulation, fixed XY geometry, unchanged Z, total E, volumetric limit, bridge/ironing compatibility')

