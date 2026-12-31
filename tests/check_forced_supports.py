#!/usr/bin/env python3
"""Exercise the actual console slicer with enforcer volumes in a native .3mf.
The two marked regions are under a single roof: one projects to a lower shelf,
the other can reach the plate. A third roof region is deliberately unmarked.
"""
from pathlib import Path
import math, re, subprocess, sys, tempfile, zipfile
from xml.etree import ElementTree as ET

# Grid cell model creates a closed manifold, with no overlapping solids.
def solid(xs, ys, zs, cells):
    vertices, triangles, index = [], [], {}
    faces = [
        ((-1,0,0), [(0,0,0),(0,0,1),(0,1,1),(0,1,0)]),
        ((1,0,0), [(1,0,0),(1,1,0),(1,1,1),(1,0,1)]),
        ((0,-1,0), [(0,0,0),(1,0,0),(1,0,1),(0,0,1)]),
        ((0,1,0), [(0,1,0),(0,1,1),(1,1,1),(1,1,0)]),
        ((0,0,-1), [(0,0,0),(0,1,0),(1,1,0),(1,0,0)]),
        ((0,0,1), [(0,0,1),(1,0,1),(1,1,1),(0,1,1)]),
    ]
    for i,j,k in sorted(cells):
        for (di,dj,dk), corners in faces:
            if (i+di,j+dj,k+dk) in cells:
                continue
            ids=[]
            for a,b,c in corners:
                v=(xs[i+a],ys[j+b],zs[k+c])
                if v not in index:
                    index[v]=len(vertices);vertices.append(v)
                ids.append(index[v])
            triangles += [(ids[0],ids[1],ids[2]),(ids[0],ids[2],ids[3])]
    return vertices, triangles

def fixture(path, marked=True):
    # x=0..6 vertical pillar, x=6..14 shelf at z6..8, x=6..30 roof z18..20.
    xs=[0,6,14,30]; ys=[0,12]; zs=[0,6,8,18,20]
    cells={(0,0,k) for k in range(4)} | {(1,0,1),(1,0,3),(2,0,3)}
    volumes=[("ModelPart",solid(xs,ys,zs,cells))]
    if marked:
        for xx in [(8,12),(21,25)]:
            volumes.append(("SupportEnforcer",solid(xx,[3,9],[17.7,20.2],{(0,0,0)})))
    vtx, tri, ranges=[],[],[]
    for name,(v,t) in volumes:
        off, first=len(vtx), len(tri)
        vtx.extend(v);tri.extend(tuple(a+off for a in tt) for tt in t)
        ranges.append((name,first,len(tri)-1))
    namespace="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    vxml=''.join(f'<vertex x="{x}" y="{y}" z="{z}"/>' for x,y,z in vtx)
    txml=''.join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a,b,c in tri)
    model=f'''<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="{namespace}" xmlns:slic3rpe="http://schemas.slic3r.org/3mf/2017/06">
 <metadata name="slic3rpe:Version3mf">1</metadata>
 <resources><object id="1" type="model"><mesh><vertices>{vxml}</vertices><triangles>{txml}</triangles></mesh></object></resources>
 <build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 85 94 0"/></build>
</model>'''
    volume_xml=''.join(f'<volume firstid="{a}" lastid="{b}"><metadata type="volume" key="name" value="{name}{a}"/><metadata type="volume" key="volume_type" value="{name}"/><metadata type="volume" key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/></volume>' for name,a,b in ranges)
    config=f'<?xml version="1.0" encoding="UTF-8"?><config><object id="1" instances_count="1"><metadata type="object" key="name" value="Roof and shelf"/>{volume_xml}</object></config>'
    types='''<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/><Default Extension="config" ContentType="application/octet-stream"/></Types>'''
    rels='''<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>'''
    with zipfile.ZipFile(path,"w",zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml",types);z.writestr("_rels/.rels",rels)
        z.writestr("3D/3dmodel.model",model);z.writestr("Metadata/Slic3r_PE_model.config",config)

WORD=re.compile(r"([XYZE])([-+]?(?:\d+(?:\.\d*)?|\.\d+))")
def read_support(path):
    x=y=z=e=0.;relative=False;role=""; printed=[]; model_x=[]
    for line in path.read_text(errors="replace").splitlines():
        if line.startswith(";TYPE:"): role=line[6:].lower()
        cmd=line.partition(";")[0].split()
        if not cmd: continue
        op=cmd[0];vals={k:float(v) for k,v in WORD.findall(" ".join(cmd[1:]))}
        if op in ("M82","M83"):relative=op=="M83"
        elif op=="G92":e=vals.get("E",e)
        elif op in ("G0","G1"):
            n=(vals.get("X",x),vals.get("Y",y),vals.get("Z",z))
            if "E" in vals:
                d=vals["E"] if relative else vals["E"]-e;e+=d
                if d>0 and math.dist((x,y),n[:2])>.06:
                    if role=="external perimeter":model_x.extend((x,n[0]))
                    if role.startswith("support material"):
                        printed.append(((x+n[0])/2,(y+n[1])/2,n[2],d))
            x,y,z=n
    assert model_x,"No model perimeter found"
    x0=min(model_x)-.2
    return [(x-x0,y,z,d) for x,y,z,d in printed]

def main():
    slicer=str(Path(sys.argv[1]).resolve())
    with tempfile.TemporaryDirectory(prefix="prusa-forced-supports-") as tmp:
        tmp=Path(tmp); marked=tmp/"marked.3mf";unmarked=tmp/"unmarked.3mf"
        fixture(marked);fixture(unmarked,False)
        def run(style, name, auto, plate, model):
            ini=tmp/f"{style}-{name}.ini";gcode=ini.with_suffix(".gcode")
            ini.write_text(f"support_material = 1\nsupport_material_auto = {auto}\nsupport_material_buildplate_only = {plate}\nsupport_material_style = {style}\nsupport_material_enforce_layers = 0\ndont_support_bridges = 0\nlayer_height = 0.2\nfirst_layer_height = 0.2\nskirts = 0\nbrim_width = 0\n",encoding="utf-8")
            subprocess.run([slicer,"--datadir",str(tmp/"data"),"--load",str(ini),"--export-gcode","--output",str(gcode),str(model)],check=True)
            out=read_support(gcode);print(style,name,len(out),flush=True);return out
        # The grid and snug styles project columns vertically; verify blocked contacts
        # vanish, reachable contacts remain and unmarked sections stay unselected.
        for style in ("grid","snug"):
            legacy=run(style,"legacy",0,0,marked)
            strict=run(style,"strict",0,1,marked)
            none=run(style,"unmarked",0,1,unmarked)
            def raised_blocked(rows):return sum(9<x<11 and z>10 for x,y,z,d in rows)
            def plate_accessible(rows):return sum(20<x<26 and z<1 for x,y,z,d in rows)
            def unpainted_far(rows):return sum(28<x<29 and z>10 for x,y,z,d in rows)
            assert raised_blocked(legacy)>0,(style,"fixture failed to create blocked legacy enforcer")
            assert raised_blocked(strict)==0,(style,"strict mode started on the model")
            assert plate_accessible(strict)>0,(style,"reachable support removed")
            assert unpainted_far(strict)==0,(style,"unmarked roof received support")
            assert not none,(style,"unmarked model received support")
        # Organic branches already implement the build-plate constraint through their
        # path planner, and may bend around the shelf rather than discard the contact.
        organic=run("organic","strict",0,1,marked)
        assert any(z<1 for x,y,z,d in organic),"organic support has no plate-origin path"
        assert not run("organic","unmarked",0,1,unmarked),"organic auto support leaked"
        print("PASS: strict forced-only plate support in Grid, Snug and Organic; existing forced-only mode preserved")
if __name__=="__main__": main()
