#!/usr/bin/env python3
"""Verify the exact retained original bridge QA pair independently of artifact replay."""
import argparse, math, re, collections
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__);p.add_argument('diagnostics',type=Path);args=p.parse_args()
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


a=gcode_moves(args.diagnostics/'flow'/'bridge-base.gcode')
b=gcode_moves(args.diagnostics/'flow'/'bridge-flow.gcode')
# Complete directed non-top depositing geometry, including exact E and F.
def deposition(moves):
    return [m for m in moves if m[3]>0 and math.dist(m[1],m[2])>1e-8 and not top(m)]
def layer_blocks(moves):
    # Every unchanged non-top continuous extrusion run remains an ordered block.
    # A travel/retract/role change separates blocks. Actual sequence may differ
    # only by reordering complete blocks at the same Z.
    out=collections.defaultdict(list);block=[]
    def flush():
        if block:
            out[block[0][1][2]].append(tuple(block));block.clear()
    for m in moves:
        if m[3]>0 and math.dist(m[1],m[2])>1e-8 and not top(m):
            if block and (m[0]!=block[-1][0] or m[1]!=block[-1][2] or m[1][2]!=block[0][1][2]):flush()
            block.append(m)
        else:flush()
    flush();return out
da,db=deposition(a),deposition(b)
assert len(da)==len(db)==2246
assert collections.Counter(da)==collections.Counter(db)
assert sum(m[0]=='Bridge infill' for m in da)==222
A,B=layer_blocks(a),layer_blocks(b);assert A.keys()==B.keys()
for z in A:assert collections.Counter(A[z])==collections.Counter(B[z]),(z,A[z],B[z])
changed=[z for z in A if A[z]!=B[z]]
assert changed==[1.8,2.6,3.6],changed
# Same retraction/unretraction magnitudes and feed per layer, no production print.
def retract(moves):
    return collections.Counter((m[1][2],m[3],m[4]) for m in moves if m[1]==m[2] and abs(m[3])>1e-8)
assert retract(a)==retract(b)
print('Observed exact bridge and 2246 non-top directed stroke/E/F blocks equal; only block order changes on layers',changed)
assert check([m for m in a if top(m)],[m for m in b if top(m)])==(5592,87)
print('Observed exact top fixed XYZ/E/volumetric regression passes.')
