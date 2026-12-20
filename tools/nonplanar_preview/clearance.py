"""Offline screening of fixed-orientation linear TCP sweeps (millimetres)."""
from dataclasses import dataclass
from math import isfinite
import struct
import re

def xyz(v):
    v=tuple(v)
    if len(v)!=3 or not all(isinstance(x,(int,float)) and isfinite(x) for x in v):
        raise ValueError("invalid XYZ geometry")
    return v

@dataclass(frozen=True)
class Box:
    lo: tuple
    hi: tuple
    def __post_init__(self):
        a,b=xyz(self.lo),xyz(self.hi)
        if any(x>y for x,y in zip(a,b)): raise ValueError("inverted box")
        object.__setattr__(self,"lo",a)
        object.__setattr__(self,"hi",b)

def stl_box(data,*,tip):
    """Bound one entire binary or ASCII STL part, in its supplied axes, relative to TCP."""
    tip=xyz(tip)
    if not isinstance(data,bytes) or not data or len(data)>30_000_000: raise ValueError("invalid STL size")
    if len(data)>=84 and (n:=struct.unpack_from("<I",data,80)[0])*50+84==len(data):
        if not n: raise ValueError("empty STL")
        points=(v[3+i:6+i] for v in struct.iter_unpack("<12fH",data[84:]) for i in (0,3,6))
    else:
        ascii_stl=data.decode("ascii")
        pattern=r"facet\s+normal\s+[^\n]+\s+outer\s+loop\s+vertex\s+(\S+)\s+(\S+)\s+(\S+)\s+vertex\s+(\S+)\s+(\S+)\s+(\S+)\s+vertex\s+(\S+)\s+(\S+)\s+(\S+)\s+endloop\s+endfacet"
        header=re.fullmatch(r"\s*solid[^\n]*\n(.*?)\n\s*endsolid[^\n]*\s*",ascii_stl,re.S)
        if not header: raise ValueError("invalid ASCII STL")
        body=header[1]; pattern=re.compile(pattern)
        facets=list(pattern.finditer(body))
        if not facets or pattern.sub("",body).strip(): raise ValueError("empty or incomplete STL")
        points=(tuple(map(float,f.groups()[i:i+3])) for f in facets for i in (0,3,6))
    low=[float("inf")]*3;high=[-float("inf")]*3
    for v in points:
        for i,x in enumerate(xyz(v)):
            low[i]=min(low[i],x-tip[i]);high[i]=max(high[i],x-tip[i])
    return Box(low,high)

def _hits(a,b,lo,hi):
    start,end=0.,1.
    for x,y,l,h in zip(a,b,lo,hi):
        d=y-x
        if d==0:
            if x<l or x>h:return False
            continue
        t1,t2=(l-x)/d,(h-x)/d
        start=max(start,min(t1,t2));end=min(end,max(t1,t2))
        if start>end:return False
    return True

def screen_path(path,tool,occupancy,*,margin,inventory_known=False,assembly_known=False):
    """One result per linear segment. Supply conservative occupied boxes and full tool envelope.
    Unknown inventory or tool coverage yields 'unknown', never clearance.
    """
    pts=tuple(xyz(p) for p in path)
    tool=tuple(tool or ()); solids=tuple(occupancy or ())
    if not isfinite(margin) or margin<0: raise ValueError("invalid margin")
    if not (inventory_known and assembly_known and occupancy is not None and tool
            and all(isinstance(b,Box) for b in (*tool,*solids))):
        return ["unknown"]*max(0,len(pts)-1)
    inflated=[(tuple(o.lo[i]-t.hi[i]-margin for i in range(3)),
               tuple(o.hi[i]-t.lo[i]+margin for i in range(3))) for t in tool for o in solids]
    return ["collision" if any(_hits(a,b,l,h) for l,h in inflated) else "clear-in-model"
            for a,b in zip(pts,pts[1:])]
