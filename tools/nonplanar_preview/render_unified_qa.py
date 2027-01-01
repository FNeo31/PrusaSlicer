#!/usr/bin/env python3
"""Preview the exact final Windows QA G-code. Synthetic only, NEVER PRINT."""
import argparse, json, math, re
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import Normalize, TwoSlopeNorm
import numpy as np

p=argparse.ArgumentParser()
p.add_argument('qa',type=Path);p.add_argument('out',type=Path)
args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)

def get(name):
    files=list(args.qa.rglob(name))
    assert len(files)==1,(name,files)
    return files[0]

def top_trace(path):
    xyz=[0.,0.,0.];e=0.;relative_e=False;relative_xyz=False;top=False;segments=[]
    for line in path.read_text(errors='replace').splitlines():
        if line.startswith(';TYPE:'):top=line[6:].strip().lower()=='top solid infill'
        code=line.split(';',1)[0].strip().upper()
        if not code:continue
        cmd=code.split()[0]
        if cmd=='M82':relative_e=False;continue
        if cmd=='M83':relative_e=True;continue
        if cmd=='G90':relative_xyz=False;continue
        if cmd=='G91':relative_xyz=True;continue
        if cmd not in ('G0','G1','G92'):continue
        v={k:float(x) for k,x in re.findall(r'([XYZE])\s*([-+]?(?:\d*\.\d+|\d+\.?\d*))',code)}
        old=xyz.copy();olde=e
        if cmd=='G92':
            for i,k in enumerate('XYZ'):
                if k in v:xyz[i]=v[k]
            if 'E' in v:e=v['E']
            continue
        for i,k in enumerate('XYZ'):
            if k in v:xyz[i]=xyz[i]+v[k] if relative_xyz else v[k]
        de=0.
        if 'E' in v:
            de=v['E'] if relative_e else v['E']-olde
            e=olde+de
        if top and math.hypot(xyz[0]-old[0],xyz[1]-old[1])>1e-8 and de>1e-8:
            segments.append((tuple(old),tuple(xyz),de))
    assert segments,path
    return segments

def equal_xyz(a,b):return math.dist(a,b)<.00002
def xy_len(a,b):return math.hypot(b[0]-a[0],b[1]-a[1])
def geo(s):return [(a,b) for a,b,e in s]
def xy_total(s):return sum(xy_len(a,b) for a,b,e in s)
def e_total(s):return sum(e for a,b,e in s)
def variable(s):return sum(xy_len(a,b) for a,b,e in s if abs(b[2]-a[2])>1e-8)
def minmax_z(s):return min(min(a[2],b[2]) for a,b,e in s),max(max(a[2],b[2]) for a,b,e in s)
def planar_ratios(base,tex):
    # Same exact original segments and subdivisions verified by CI.
    i=0;data=[]
    for a,b,e in base:
        assert i<len(tex) and equal_xyz(tex[i][0],a),(a,b,i)
        density=e/math.dist(a,b);total=0.
        while i<len(tex):
            u,v,f=tex[i];i+=1
            r=(f/math.dist(u,v))/density
            assert .84<=r<=1.16,r
            total+=f;data.append((u,v,r*100))
            if equal_xyz(v,b):break
        assert equal_xyz(v,b) and abs(total-e)<=.00002,(a,b,total,e)
    assert i==len(tex),(i,len(tex))
    return data

nominal=top_trace(get('valley-90-0-DO-NOT-PRINT.gcode'))
native=top_trace(get('valley-90-1-DO-NOT-PRINT.gcode'))
native_flow=top_trace(get('valley-90-1-flow-DO-NOT-PRINT.gcode'))
fallback=top_trace(get('valley-0-1-DO-NOT-PRINT.gcode'))
fallback_base=top_trace(get('valley-0-0-DO-NOT-PRINT.gcode'))
pbase=top_trace(get('baseFalse.gcode'));ptex=top_trace(get('flowFalse.gcode'))
assert native==native_flow,'Expected zero-capacity exact fallback on this accepted fixture'
assert fallback==fallback_base,'Expected exact flat fallback'
assert abs(xy_total(native)-xy_total(nominal))<.001
assert abs(variable(native)-63.958)<.001 and len(native)==3360
assert variable(fallback)==0
prat=planar_ratios(pbase,ptex)
top_z=max(max(a[2],b[2]) for a,b,r in prat)
prat=[(a,b,r) for a,b,r in prat if abs(a[2]-top_z)<1e-7 and abs(b[2]-top_z)<1e-7]
assert prat and min(r for a,b,r in prat)<98 and max(r for a,b,r in prat)>102

# Draw only native emitted deposition segments (travels are omitted, not inferred).
plt.rcParams.update({'font.size':10,'axes.titleweight':'bold','axes.labelcolor':'#233044',
                     'axes.edgecolor':'#cbd5e1','axes.titlecolor':'#17263c',
                     'xtick.color':'#42536a','ytick.color':'#42536a','font.family':'DejaVu Sans'})
fig,axs=plt.subplots(2,2,figsize=(15.4,10.3),gridspec_kw={'hspace':.32,'wspace':.20})
fig.patch.set_facecolor('#f4f7fb')
fig.subplots_adjust(left=.075,right=.93,bottom=.1,top=.88)
for ax in axs.flat:
    ax.set_facecolor('#ffffff')
    ax.set_aspect('equal',adjustable='box')
    ax.set_xlabel('X (mm)');ax.set_ylabel('Y (mm)')
    ax.grid(color='#e8eef5',lw=.6,zorder=0)
    ax.set_axisbelow(True)

def plot(ax,s,values,cmap,norm,label,width=2.0):
    xs=[[(a[0],a[1]),(b[0],b[1])] for a,b,e in s]
    lc=LineCollection(xs,array=np.asarray(values),cmap=cmap,norm=norm,linewidths=width,capstyle='round',zorder=3)
    ax.add_collection(lc);ax.autoscale();ax.margins(.03)
    if label:
        cb=fig.colorbar(lc,ax=ax,shrink=.75,pad=.03)
        cb.set_label(label,color='#233044')
    return lc

lo,hi=minmax_z(native)
znorm=Normalize(lo,hi)
plot(axs[0,0],native,[(a[2]+b[2])*.5 for a,b,e in native],'viridis',znorm,'Z real (mm)',2.0)
axs[0,0].set_title('1  Não planar — vale 90°')
v=variable(native);length=xy_total(native)
axs[0,0].text(.5,-.21,f'{v:.3f} / {length:.3f} mm com Z variável ({v/length*100:.2f}%)\n{len(native):,} segmentos; 14 linhas reais'.replace(',',' '),
               transform=axs[0,0].transAxes,ha='center',va='top',color='#233044')
plot(axs[0,1],fallback,[4. for a,b,e in fallback],'Greys',Normalize(3.9,4.1),None,2.)
axs[0,1].set_title('2  Fallback — vale 0°')
axs[0,1].text(.5,-.21,f'{xy_total(fallback):.3f} mm • Z constante de {max(minmax_z(fallback)):.3f} mm\n0% de Z variável: percurso plano preservado',
               transform=axs[0,1].transAxes,ha='center',va='top',color='#233044')
rnorm=TwoSlopeNorm(vmin=85,vcenter=100,vmax=115)
plot(axs[1,0],prat,[r for a,b,r in prat],'coolwarm',rnorm,'Caudal relativo (%)',2.)
axs[1,0].set_title('3  Fuzzy por fluxo — modo plano')
axs[1,0].text(.5,-.18,f'Camada Z = {top_z:.3f} mm; {len(prat):,} movimentos de deposição\n{min(r for a,b,r in prat):.1f}–{max(r for a,b,r in prat):.1f}% do E/mm nominal'.replace(',',' '),
               transform=axs[1,0].transAxes,ha='center',va='top',color='#233044')
plot(axs[1,1],native_flow,[100.]*len(native_flow),'coolwarm',rnorm,'Caudal relativo (%)',2.)
axs[1,1].set_title('4  Fuzzy por fluxo — mesmo vale 90°')
axs[1,1].text(.5,-.21,'100% do E/mm nominal • 0 / 3 360 segmentos alterados\n168 ondas rejeitadas: sem margem certificada para aumentar E',
               transform=axs[1,1].transAxes,ha='center',va='top',color='#233044')
fig.suptitle('PrusaSlicer unificado — linhas realmente exportadas',fontsize=20,fontweight='bold',color='#17263c',y=.965)
fig.text(.5,.925,'G-code nativo do teste Windows 53072495833 • XY real em escala • apenas deposição do topo',ha='center',color='#42536a',fontsize=12)
fig.text(.5,.017,'Modelo sintético QA, não o urso nem um teste de impressão física. A cor representa Z ou E/mm planeados, não relevo impresso. NÃO IMPRIMIR.',
         ha='center',color='#a33b2d',fontsize=10)
fig.savefig(args.out/'Previa_Prusaslicer_Unificado.png',dpi=180,facecolor=fig.get_facecolor())
fig.savefig(args.out/'Previa_Prusaslicer_Unificado.svg',facecolor=fig.get_facecolor())
summary={'source_run':53072495833,'artifact_id':18375858251,'native_xy_mm':length,'variable_z_xy_mm':v,'variable_z_percentage':v/length*100,
         'native_z_bounds_mm':[lo,hi],'native_segments':len(native),'native_E': e_total(native),'nominal_E':e_total(nominal),
         'native_flow_changed_segments':0,'native_flow_exact_equal':native==native_flow,'fallback_exact_equal':fallback==fallback_base,
         'planar_preview_z':top_z,'planar_preview_segments':len(prat),'planar_flow_percent_minmax':[min(r for a,b,r in prat),max(r for a,b,r in prat)]}
(args.out/'Dados_Previa_QA.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
