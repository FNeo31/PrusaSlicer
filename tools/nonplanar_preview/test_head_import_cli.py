#!/usr/bin/env python3
"""Exercise the exact head importer through the built CLI. No slicing or G-code."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import tempfile

arg=argparse.ArgumentParser(description=__doc__)
arg.add_argument('slicer',help='Path to prusa-slicer-console.exe or prusa-slicer binary')
a=arg.parse_args()
fixtures=Path(__file__).resolve().parents[2]/'tests'/'data'

def check(path,success=True):
    result=subprocess.run([a.slicer,'--check-nonplanar-head',str(path)],capture_output=True,text=True)
    if not success:
        assert result.returncode!=0 and '"valid":true' not in result.stdout, result.stdout+result.stderr
        return None
    if result.returncode:raise RuntimeError(result.stdout+'\n'+result.stderr)
    records=[json.loads(line) for line in result.stdout.splitlines() if line.startswith('{"valid":')]
    assert len(records)==1, result.stdout
    return records[0]

for ext in ('step','stl'):
    data=check(fixtures/f'nonplanar_head_origin.{ext}')
    assert data['valid'] and not data['physical_confirmed'] and data['tip']==[0,0,0] and data['units']=='mm'
    assert data['step']==(ext=='step') and data['bands']>1 and data['triangles']>0
    assert data['profile_format']=='NP3' and data['directional_axes']==32 and data['directional_bands']==data['bands']
    assert abs(data['mesh_padding']-(.02 if ext=='step' else 0.))<1e-8
    for observed,expected in zip(data['source_min']+data['source_max'],[-1,-5,0,7,1,6]):assert abs(observed-expected)<.005,data
    assert data['envelope_min'][2]==0 and data['envelope_max'][2]>=(6.0199 if ext=='step' else 5.9999),data
    if ext=='step':
        assert data['envelope_min'][0]<=-1.0199 and data['envelope_min'][1]<=-5.0199
        assert data['envelope_max'][0]>=7.0199 and data['envelope_max'][1]>=1.0199
    print(ext,data['triangles'],'triangles',data['bands'],'bands',data['envelope_min'],data['envelope_max'])
with tempfile.TemporaryDirectory(prefix='prusa-head-check-') as td:
    d=Path(td);negative=d/'below_tip.stl';buf=bytearray((fixtures/'nonplanar_head_origin.stl').read_bytes())
    count=struct.unpack_from('<I',buf,80)[0];assert len(buf)==84+50*count
    for i in range(count):
        for j in range(3):
            off=84+50*i+12+12*j+8
            v=struct.unpack_from('<f',buf,off)[0];struct.pack_into('<f',buf,off,v-.1)
    negative.write_bytes(buf);check(negative,False)
    malformed=d/'broken.step';malformed.write_text('not a STEP document');check(malformed,False)
    check(d/'missing.stl',False)
print('STEP and STL head import, original placement, padded envelope and rejection checks passed. No G-code generated.')
