#!/usr/bin/env python3
"""Read the actual starts of exterior toolpaths, not the slicer's UI markers."""
import argparse
import collections
import math
import re
import struct
import subprocess
import tempfile
from pathlib import Path

WORD = re.compile(r"([XYZE])([-+]?(?:\d+(?:\.\d*)?|\.\d+))")

def make_notch(filename, radius):
    # CCW boundary: two straight walls meet the recess floor at narrow rounded
    # inside corners, away from all four visibly convex rectangular corners.
    xy = [(0., 0.), (40., 0.), (40., 40.), (30., 40.)]
    for cx, a0, a1 in ((30-radius, 0, -90), (10+radius, -90, -180)):
        cy=27+radius
        for i in range(13):
            a=math.radians(a0+(a1-a0)*i/12)
            xy.append((cx+radius*math.cos(a),cy+radius*math.sin(a)))
    xy.extend([(10., 40.), (0., 40.)])
    pts=xy[:];top=[];n=len(pts)
    def cross(a,b,c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    def inside(p,a,b,c):
        return min(cross(a,b,p),cross(b,c,p),cross(c,a,p))>=-1e-8
    while len(pts)>3:
        for i,b in enumerate(pts):
            a,c=pts[i-1],pts[(i+1)%len(pts)]
            if cross(a,b,c)>1e-8 and not any(inside(p,a,b,c) for p in pts if p not in (a,b,c)):
                top.append((a,b,c));pts.pop(i);break
        else: raise AssertionError("notch triangulation stalled")
    top.append(tuple(pts))
    facets=[]
    xyz=lambda p,z:(*p,z)
    for i,a in enumerate(xy):
        b=xy[(i+1)%n]
        facets.extend([(xyz(a,0),xyz(b,0),xyz(b,4)),(xyz(a,0),xyz(b,4),xyz(a,4))])
    for a,b,c in top:
        facets.extend([(xyz(c,0),xyz(b,0),xyz(a,0)),(xyz(a,4),xyz(b,4),xyz(c,4))])
    with filename.open('wb') as f:
        f.write(b'\0'*80+struct.pack('<I', len(facets)))
        for a,b,c in facets:f.write(struct.pack('<12fH',0,0,0,*a,*b,*c,0))

def exterior_loops(lines, close=.55):
    relative=False; e,z=0.,0.; xy=None;role='';loop=[];layer_z=0.
    def take():
        if len(loop)<7 or math.dist(loop[0],loop[-1])>close:return None
        perimeter=sum(math.dist(a,b) for a,b in zip(loop,loop[1:]))
        if perimeter<2.:return None
        return layer_z,loop[:]
    for raw in lines:
        if raw.startswith(';TYPE:'):
            t=raw.split(':',1)[1].strip().lower()
            if t!=role:
                item=take()
                if item:yield item
                loop=[]
            role=t
        code=raw.partition(';')[0].strip()
        op=code.split(maxsplit=1)[0] if code else ''
        if op=='M82':relative=False
        elif op=='M83':relative=True
        elif op=='G92':
            d=dict((a,float(v)) for a,v in WORD.findall(code))
            e=d.get('E',e)
        elif op in ('G0','G1'):
            d=dict((a,float(v)) for a,v in WORD.findall(code))
            new_xy=(d.get('X',xy[0] if xy else 0.), d.get('Y',xy[1] if xy else 0.))
            move='X' in d or 'Y' in d
            amount=d['E'] if 'E' in d and relative else d.get('E',e)-e
            if 'E' in d:e=e+amount if relative else d['E']
            if role=='external perimeter' and xy is not None and move and amount>1e-6:
                if not loop:layer_z=d.get('Z',z);loop=[xy]
                loop.append(new_xy)
            elif move or 'Z' in d:
                item=take()
                if item:yield item
                loop=[]
            if move:xy=new_xy
            z=d.get('Z',z)
    item=take()
    if item:yield item

def geometric_recesses(path):
    # Closed exterior polygon, with the extrusion seam (start) as point 0.
    p=path[:-1]
    if len(p)<8:return []
    area=sum(x[0]*y[1]-y[0]*x[1] for x,y in zip(p,p[1:]+p[:1]))
    # Benchy candidate test deliberately uses the outer silhouette, not holes.
    if abs(area)<130:return []
    sign=1 if area>0 else -1
    def step(i,s,dist):
        n=len(p);j=i
        for _ in range(n-1):
            k=(j+s)%n
            delta=math.dist(p[k],p[j])
            if delta>=dist and delta>0:
                return tuple(a+(b-a)*dist/delta for a,b in zip(p[j],p[k]))
            dist-=delta;j=k
        return p[j]
    def turn(i,arm):
        a,b,c=step(i,-1,arm),p[i],step(i,1,arm)
        x,y=b[0]-a[0],b[1]-a[1];u,v=c[0]-b[0],c[1]-b[1]
        return math.degrees(math.atan2(sign*(x*v-y*u),x*u+y*v))
    return [p[i] for i in range(len(p)) if turn(i,.45)<-19 and turn(i,.9)<-32]

def slice_model(slicer,work,model,mode,engine,settings,center='20,20'):
    out=work/f'{model.stem}-{mode}-{engine}.gcode'
    subprocess.run([str(slicer),'--datadir',str(work/'data'),'--load',str(settings),
        '--export-gcode','--center',center,'--perimeter-generator',engine,
        '--seam-position',mode,'--scarf-seam-placement','nowhere','--output',str(out),str(model)],
        check=True)
    if not out.is_file():
        raise AssertionError(f'No G-code for {model.name} at bed center {center} ({engine}/{mode})')
    return list(exterior_loops(out.read_text(errors='replace').splitlines()))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('slicer',type=Path)
    parser.add_argument('benchy',type=Path)
    q=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='prusa-concave-check-') as tmp:
        work=Path(tmp);settings=work/'gap.ini'
        settings.write_text('seam_gap_distance = 0\nfilament_seam_gap_distance = nil\n',encoding='utf-8')
        for radius in (.12,1.35):
            model=work/f'Notch-{radius}.stl';make_notch(model,radius)
            cy=27+radius
            targets=[(30-radius+radius/math.sqrt(2),cy-radius/math.sqrt(2)),(10+radius-radius/math.sqrt(2),cy-radius/math.sqrt(2))]
            for engine in ('arachne','classic'):
                for mode in ('edgealigned','edgerandom','edgefast'):
                    loops=slice_model(q.slicer.resolve(),work,model,mode,engine,settings)
                    walls=[p for z,p in loops if z>.55]
                    d=[min(math.dist(p[0],c) for c in targets) for p in walls]
                    print(f'{radius=} {engine=} {mode=}: {len(d)} seam distances, max {max(d,default=999):.3f} mm',flush=True)
                    assert len(d)>=8 and max(d)<1.70, (radius,engine,mode,d)
        # Exact shape-gallery model shipped by the checkout. Verify that even
        # on the full Benchy at least some multi-layer exterior recesses are
        # selected, and print the measurements for inspection.
        for mode in ('edgealigned','edgerandom','edgefast'):
            # The bundled hull is 60 mm wide and already on Z=0. Centering
            # it at the synthetic fixture's (20, 20) sends it past X=0.
            loops=slice_model(q.slicer.resolve(),work,q.benchy.resolve(),mode,'arachne',settings,center='100,100')
            starts=[]
            for z,p in loops:
                if not 14.0<=z<=33.0:continue
                corners=geometric_recesses(p)
                if corners:starts.append((z,min(math.dist(p[0],c) for c in corners)))
            near=sum(d<=1.4 for _,d in starts)
            layers={round(z,3) for z,d in starts if d<=1.4}
            print(f'Bundled Benchy {mode}: {near}/{len(starts)} exterior loops with seams within 1.4 mm of a recess, {len(layers)} distinct layers',flush=True)
            assert len(starts)>=5 and near*2>=len(starts) and len(layers)>=3, (mode,starts)

if __name__=='__main__':main()
