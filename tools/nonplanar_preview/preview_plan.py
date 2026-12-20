"""Non-printing preview of candidate conformal top passes."""
from dataclasses import dataclass
from pathlib import Path
import math,re,struct
from clearance import Box,stl_box,screen_path
from top_candidates import TopMesh,one_ribbon,sample_round_top

def stl_triangles(path):
    data=Path(path).read_bytes()
    if not data or len(data)>30_000_000:raise ValueError("STL vazio ou acima de 30 MB.")
    if len(data)>=84 and (n:=struct.unpack_from("<I",data,80)[0])*50+84==len(data):
        if not n:raise ValueError("STL vazio.")
        vertices=[tuple(v[i:i+3]) for v in struct.iter_unpack("<12fH",data[84:]) for i in (3,6,9)]
    else:
        text=data.decode('ascii')
        if not re.match(r'^\s*solid\b',text) or not re.search(r'\bendsolid\b',text):raise ValueError("STL ASCII inválido.")
        vertices=[tuple(map(float,m.groups())) for m in re.finditer(r'^\s*vertex\s+(\S+)\s+(\S+)\s+(\S+)\s*$',text,re.M)]
    if not vertices or len(vertices)%3:raise ValueError("STL sem faces completas.")
    return [vertices[i:i+3] for i in range(0,len(vertices),3)]

@dataclass(frozen=True)
class Head:
    shapes: tuple
    margin: float
    confirmed: bool
    @classmethod
    def from_stls(cls,files,tip,margin,confirmed=False):
        if len(files)>32:raise ValueError('Usa até 32 componentes para representar a cabeça.')
        if not all(math.isfinite(v) for v in (*tip,margin)) or margin<0:raise ValueError('TCP ou margem inválidos.')
        return cls(tuple(stl_box(Path(f).read_bytes(),tip=tip) for f in files),margin,confirmed)

def inspect(roof,substrate,area,head,boxes=None,*,inventory=False,slope=24,step=.42,gap=(.12,.34),ys=None):
    """Geometry candidates + clearance screen. No valid inventory means no clearance."""
    x0,y0,x1,y1=area
    if not y1>y0 or not math.isfinite(step) or step<=0 or (y1-y0)/step>150:raise ValueError('Reduz a área ou aumenta o passo da pré-visualização.')
    rows=ys if ys is not None else (y0+(i+.5)*step for i in range(int((y1-y0)/step)))
    spans=list(sample_round_top(roof,substrate,rows,x0,x1,step=step,slope_limit=slope,thickness=gap))
    if len(spans)>30000:raise ValueError('Reduz a área para analisar até 30 000 segmentos.')
    answer=[]
    for p in spans:
        reason=p.status
        if reason=='candidato':
            c=screen_path((p.a,p.b),head.shapes,boxes,margin=head.margin,inventory_known=inventory,assembly_known=head.confirmed)[0]
            reason={'clear-in-model':'Candidato com folga','collision':'Colisão geométrica','unknown':'Folga não confirmada'}[c]
        answer.append((p.a,p.b,reason))
    return answer

def demo():
    points=[(-8,0),(-5,3),(-2,3.8),(0,4),(2,3.8),(5,3),(8,0)]
    a=TopMesh(one_ribbon(points,-2,2))
    b=TopMesh(one_ribbon(points,-2,2,-.22))
    # Simplified synthetic head envelope, not a physical nozzle.
    h=Head((Box((-.3,-.24,.42),(.3,.24,1.3)),Box((-.62,-.52,1.3),(.62,.52,3.8))),.10,True)
    # Underlayer and an already printed raised side feature.
    blocks=[Box((x,-2,-1),(xx,2,max(z,zz)-.22)) for (x,z),(xx,zz) in zip(points,points[1:])]
    blocks.append(Box((2.3,.05,3.35),(3.25,1.45,5.9)))
    return inspect(a,b,(-8,-2,8,2),h,blocks,inventory=True)
