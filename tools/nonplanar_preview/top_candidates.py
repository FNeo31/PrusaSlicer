"""Experimental rounded-top detection. Reports geometric candidates, not printer moves."""
from dataclasses import dataclass
import math

EPS=1e-8

@dataclass(frozen=True)
class Sample:
    x: float
    y: float
    z: float
    slope: float

def _finite(point):
    return len(point)==3 and all(math.isfinite(v) for v in point)

class TopMesh:
    """Triangle surface in part coordinates, in millimetres. Vertical rays select the topmost face."""
    def __init__(self,triangles):
        self.faces=[]
        for triangle in triangles:
            if len(triangle)!=3 or not all(_finite(p) for p in triangle):
                raise ValueError('Triângulo inválido.')
            a,b,c=triangle
            u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
            nx=u[1]*v[2]-u[2]*v[1];ny=u[2]*v[0]-u[0]*v[2];nz=u[0]*v[1]-u[1]*v[0]
            if abs(nz)<=EPS:continue # a vertical wall has no projected area
            self.faces.append((a,b,c,u,v,nz,math.degrees(math.atan2(math.hypot(nx,ny),abs(nz)))))
        if not self.faces:raise ValueError('A malha não contém superfície projetável.')
        points=[p for face in self.faces for p in face[:3]]
        self.x0=min(p[0] for p in points);self.y0=min(p[1] for p in points)
        self.x1=max(p[0] for p in points);self.y1=max(p[1] for p in points)
        k=min(70,max(1,math.ceil(math.sqrt(len(self.faces))/2)))
        self.dx=max((self.x1-self.x0)/k,EPS);self.dy=max((self.y1-self.y0)/k,EPS)
        self.cells={};self.strips={};self.large=[]
        for f in self.faces:
            a,b,c=f[:3]
            xs=[self._gridx(p[0]) for p in (a,b,c)]
            ys=[self._gridy(p[1]) for p in (a,b,c)]
            if (max(xs)-min(xs)+1)*(max(ys)-min(ys)+1)>256:
                self.large.append(f);continue
            for y in range(min(ys),max(ys)+1):
                self.strips.setdefault(y,[]).append(f)
                for x in range(min(xs),max(xs)+1):self.cells.setdefault((x,y),[]).append(f)
    def _gridx(self,x):return math.floor((x-self.x0)/self.dx)
    def _gridy(self,y):return math.floor((y-self.y0)/self.dy)
    def over(self,x,y):
        best=None
        if not (self.x0-EPS<=x<=self.x1+EPS and self.y0-EPS<=y<=self.y1+EPS):return None
        faces=self.cells.get((self._gridx(x),self._gridy(y)),())
        for a,b,c,u,v,nz,slope in (*faces,*self.large):
            dx=x-a[0];dy=y-a[1]
            alpha=(dx*v[1]-dy*v[0])/nz;beta=(u[0]*dy-u[1]*dx)/nz
            if alpha>=-EPS and beta>=-EPS and alpha+beta<=1+EPS:
                z=a[2]+alpha*u[2]+beta*v[2]
                if best is None or z>best.z+EPS or (abs(z-best.z)<=EPS and slope>best.slope):
                    best=Sample(x,y,z,slope)
        return best
    def split_x(self,y,x0,x1):
        """Add projected triangle edge events; do not jump over a small gap."""
        points={x0,x1}
        if not self.y0-EPS<=y<=self.y1+EPS:return [x0,x1]
        for a,b,c,*_ in (*self.strips.get(self._gridy(y),()),*self.large):
            for p,q in ((a,b),(b,c),(c,a)):
                if abs(q[1]-p[1])<=EPS:
                    if abs(y-p[1])<EPS:
                        points.update(x for x in (p[0],q[0]) if x0<x<x1)
                    continue
                t=(y-p[1])/(q[1]-p[1])
                if 0<t<1:
                    x=p[0]+t*(q[0]-p[0])
                    if x0<x<x1:points.add(x)
        return sorted(points)

@dataclass(frozen=True)
class Span:
    a: tuple
    b: tuple
    status: str

def sample_round_top(roof,support,ys,x0,x1,*,step=.42,slope_limit=24.,thickness=(.12,.34),min_relief=.02):
    """Filter one scanline at a time: unknown support, near-flat, steep or discontinuous stays planar.
    support is independent geometry of the planned underlayer, not a copy of the object roof.
    Input coordinate system is fixed XYZ. Output is diagnostic, not collision-cleared.
    """
    if not all(map(math.isfinite,(x0,x1,step,slope_limit,*thickness,min_relief))) or not x1>x0 or not step>0:
        raise ValueError('Área ou parâmetros inválidos.')
    if not 0<=slope_limit<90 or len(thickness)!=2 or not 0<thickness[0]<=thickness[1] or min_relief<0:
        raise ValueError('Limites de acabamento inválidos.')
    if (x1-x0)/step>20000:raise ValueError('Área de diagnóstico demasiado grande.')
    for y in ys:
        if not math.isfinite(y):raise ValueError('Coordenada Y inválida.')
        if support is None:
            yield Span((x0,y,0),(x1,y,0),'sem suporte confirmado');continue
        common=sorted(set(roof.split_x(y,x0,x1))|set(support.split_x(y,x0,x1)))
        regions=[]
        for start,end in zip(common,common[1:]):
            if end-start<EPS:continue
            cnt=max(1,math.ceil((end-start)/step))
            for n in range(cnt):
                xa=start+(end-start)*n/cnt;xb=start+(end-start)*(n+1)/cnt
                dx=min((xb-xa)*.01,1e-7)
                xs=[xa+dx,(xa+xb)/2,xb-dx]
                rr=[roof.over(x,y) for x in xs];ss=[support.over(x,y) for x in xs]
                if not all(rr): status='sem topo'
                elif not all(ss):status='sem suporte confirmado'
                elif any(s.slope>slope_limit for s in rr):status='inclinação excessiva'
                elif any(not thickness[0]-EPS<=r.z-l.z<=thickness[1]+EPS for r,l in zip(rr,ss)):status='folga de extrusão fora dos limites'
                else:status='candidato'
                za=rr[0].z if rr[0] else 0;zb=rr[-1].z if rr[-1] else 0
                regions.append(Span((xa,y,za),(xb,y,zb),status))
        cand=[p for p in regions if p.status=='candidato']
        useful=False
        if cand:
            zs=[q[2] for p in cand for q in (p.a,p.b)]
            useful=max(zs)-min(zs)>=min_relief
        for p in regions:
            yield Span(p.a,p.b,'plano sem ganho') if p.status=='candidato' and not useful else p

def one_ribbon(points,ymin,ymax,offset=0):
    """Synthetic piece fixture."""
    out=[]
    for (x0,z0),(x1,z1) in zip(points,points[1:]):
        a=(x0,ymin,z0+offset);b=(x1,ymin,z1+offset)
        c=(x1,ymax,z1+offset);d=(x0,ymax,z0+offset)
        out.extend(((a,b,c),(a,c,d)))
    return out
