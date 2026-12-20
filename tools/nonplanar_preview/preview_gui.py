"""Portable, offline nonplanar analysis preview. No G-code export."""
import math, threading, queue
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from pathlib import Path
from preview_plan import Head,inspect,demo,stl_triangles
from top_candidates import TopMesh
from clearance import Box,stl_box
from head_profile import save_profile,load_profile

CANDIDATE='Candidato com folga'
COLLISION='Colisão geométrica'
UNKNOWN='Folga não confirmada'

def mesh_limits(triangles):
    pp=[p for f in triangles for p in f]
    if not pp:raise ValueError('Malha vazia.')
    return tuple(min(p[i] for p in pp) for i in range(3)),tuple(max(p[i] for p in pp) for i in range(3))

class PreviewApp:
    def __init__(self,root):
        self.root=root;self.rows=[];self.files={};self.busy=False
        root.title('PrusaSlicer Hybrid · Acabamento não planar · Pré-visualização')
        root.geometry('1040x660');root.minsize(890,510)
        ttk.Label(root,text='Acabamento não planar · diagnóstico',font=('Segoe UI',18,'bold')).pack(anchor='w',padx=15,pady=(10,0))
        ttk.Label(root,text='Protótipo: não cria G-code nem envia comandos à impressora.').pack(anchor='w',padx=16,pady=4)
        body=ttk.Frame(root);body.pack(fill='both',expand=True,padx=14,pady=9)
        left=ttk.Frame(body,padding=(0,0,10,0));left.pack(side='left',fill='y')
        right=ttk.Frame(body);right.pack(side='left',fill='both',expand=True)
        for key,label,allow_multi in (
            ('top','Topo da peça (STL)',False),('base','Base já impressa (STL)',False),
            ('head','Cabeça: componentes STL',True),('extra','Outros obstáculos (STL)',True)):
            row=ttk.Frame(left);row.pack(fill='x',pady=2)
            ttk.Button(row,text=label,command=lambda k=key,m=allow_multi:self.choose(k,m)).pack(side='left',fill='x',expand=True)
            out=ttk.Label(row,text='0',width=4,anchor='e');out.pack(side='left')
            self.files[key]=([],out)
        ttk.Label(left,text='Ponta do bico no CAD da cabeça (mm)').pack(anchor='w',pady=(7,2))
        row=ttk.Frame(left);row.pack(fill='x')
        self.tip=[]
        for axis in 'XYZ':
            ttk.Label(row,text=axis).pack(side='left')
            entry=ttk.Entry(row,width=7);entry.insert(0,'0');entry.pack(side='left',padx=(3,8));self.tip.append(entry)
        self.params={}
        for key,label,value in (('margin','Folga adicional (mm)','0,50'),('slope','Inclinação máxima (°)','20'),
                                ('step','Passo da pré-visualização (mm)','0,60'),
                                ('low','Espessura mínima (mm)','0,12'),('high','Espessura máxima (mm)','0,30')):
            row=ttk.Frame(left);row.pack(fill='x',pady=1)
            ttk.Label(row,text=label).pack(side='left');entry=ttk.Entry(row,width=7);entry.insert(0,value);entry.pack(side='right');self.params[key]=entry
        self.confirm=tk.BooleanVar(value=False)
        ttk.Checkbutton(left,text='Cabeça completa e obstáculos confirmados',variable=self.confirm).pack(anchor='w',pady=7)
        ttk.Label(left,wraplength=330,text='STL em mm e eixos alinhados. A base deve representar o material já depositado, não a peça final.').pack(anchor='w',pady=(0,6))
        toolbar=ttk.Frame(left);toolbar.pack(fill='x',pady=(0,5))
        ttk.Button(toolbar,text='Guardar perfil da cabeça',command=self.save_head).pack(side='left',padx=(0,4))
        ttk.Button(toolbar,text='Carregar perfil',command=self.load_head).pack(side='left')
        self.run_button=ttk.Button(left,text='Analisar os STL',command=self.run);self.run_button.pack(fill='x')
        ttk.Button(left,text='Ver demonstração',command=lambda:self.set_rows(demo(),'Demonstração sintética')).pack(fill='x',pady=5)
        self.canvas=tk.Canvas(right,background='#152033',highlightthickness=0)
        self.canvas.pack(fill='both',expand=True);self.canvas.bind('<Configure>',lambda _:self.draw())
        self.caption=ttk.Label(right,wraplength=625);self.caption.pack(anchor='w',pady=5)
        self.results=queue.Queue();self.root.after(70,self.poll)
        self.set_rows(demo(),'Demonstração sintética')
    def choose(self,key,multi):
        labels=[('STL','*.stl')]
        paths=filedialog.askopenfilenames(filetypes=labels) if multi else (filedialog.askopenfilename(filetypes=labels),)
        paths=[p for p in paths if p]
        if paths:
            self.files[key]=(paths,self.files[key][1]);self.files[key][1].config(text=str(len(paths)))
    def save_head(self):
        path=filedialog.asksaveasfilename(defaultextension='.json',filetypes=[('Perfil da cabeça','*.json')])
        if not path:return
        try:
            values=tuple(float(w.get().replace(',','.')) for w in self.tip)
            margin=float(self.params['margin'].get().replace(',','.'))
            angle=float(self.params['slope'].get().replace(',','.'))
            save_profile(path,self.files['head'][0],values,margin,angle)
        except (OSError,ValueError) as e:messagebox.showerror('Perfil não guardado',str(e))
    def load_head(self):
        path=filedialog.askopenfilename(filetypes=[('Perfil da cabeça','*.json')])
        if not path:return
        try:
            profile=load_profile(path)
            missing=[str(p) for p in profile['components'] if not Path(p).is_file()]
            if missing:raise ValueError('Não encontrei: '+', '.join(missing))
            self.files['head']=(profile['components'],self.files['head'][1]);self.files['head'][1].config(text=str(len(profile['components'])))
            for entry,num in zip(self.tip,profile['tip']):entry.delete(0,tk.END);entry.insert(0,str(num))
            for key in ('margin','slope'):
                entry=self.params[key];entry.delete(0,tk.END);entry.insert(0,str(profile[key]))
            self.confirm.set(False)
        except (OSError,ValueError) as e:messagebox.showerror('Perfil não carregado',str(e))
    def run(self):
        if self.busy:return
        try:
            files={k:list(v[0]) for k,v in self.files.items()}
            if not files['top'] or not files['head']:raise ValueError('Escolhe o STL da peça e pelo menos um STL da cabeça.')
            tip=tuple(float(w.get().replace(',','.')) for w in self.tip)
            settings={k:float(w.get().replace(',','.')) for k,w in self.params.items()}
            verified=bool(self.confirm.get())
        except ValueError as e:messagebox.showerror('Dados incompletos',str(e));return
        self.busy=True;self.run_button.config(state='disabled');self.caption.config(text='A analisar a geometria…')
        def work():
            try:
                mesh=stl_triangles(files['top'][0]);lo,hi=mesh_limits(mesh)
                if len(mesh)>35000:raise ValueError('Neste protótipo, usa um STL simplificado até 35 000 faces.')
                roof=TopMesh(mesh)
                base=TopMesh(stl_triangles(files['base'][0])) if files['base'] else None
                h=Head.from_stls(files['head'],tip,settings['margin'],verified)
                # Conservative, coarse first version: one box per obstacle file.
                obs=[stl_box(Path(f).read_bytes(),tip=(0,0,0)) for f in [*files['base'],*files['extra']]]
                result=inspect(roof,base,(lo[0],lo[1],hi[0],hi[1]),h,obs,inventory=verified and base is not None,
                  step=settings['step'],slope=settings['slope'],gap=(settings['low'],settings['high']))
                self.results.put((result,Path(files['top'][0]).name,None))
            except Exception as e:self.results.put((None,'',str(e) or 'Geometria indisponível.'))
        threading.Thread(target=work,daemon=True).start()
    def poll(self):
        try:
            rows,caption,err=self.results.get_nowait();self.busy=False;self.run_button.config(state='normal')
            if err:messagebox.showerror('Pré-visualização',err);self.caption.config(text='Análise não concluída.')
            else:self.set_rows(rows,caption)
        except queue.Empty:pass
        self.root.after(70,self.poll)
    def set_rows(self,rows,caption):
        self.rows=rows
        n=len(rows);ok=sum(r[2]==CANDIDATE for r in rows);blocked=sum(r[2]==COLLISION for r in rows)
        self.caption.config(text=f'{caption} · {ok} segmentos candidatos com folga · {blocked} em colisão · {n-ok-blocked} não aprovados.')
        self.draw()
    def draw(self):
        c=self.canvas;c.delete('all')
        if not self.rows:return
        ww=c.winfo_width();hh=c.winfo_height()
        if ww<80 or hh<80:return
        pts=[p for a,b,*_ in self.rows for p in (a,b)]
        xmin,xmax=min(p[0] for p in pts),max(p[0] for p in pts)
        ymin,ymax=min(p[1] for p in pts),max(p[1] for p in pts)
        def screen(p):return (32+(p[0]-xmin)/max(xmax-xmin,1e-8)*(ww-64),65+(ymax-p[1])/max(ymax-ymin,1e-8)*(hh-106))
        col={CANDIDATE:'#57d4ae',COLLISION:'#ff8178',UNKNOWN:'#f7d177'}
        c.create_text(32,23,text='Vista de cima · percurso candidato',anchor='w',fill='#edf4ff',font=('Segoe UI',15,'bold'))
        for a,b,reason in self.rows:c.create_line(*screen(a),*screen(b),fill=col.get(reason,'#657591'),width=3)
        labels=((CANDIDATE,col[CANDIDATE]),(COLLISION,col[COLLISION]),(UNKNOWN,col[UNKNOWN]),('Mantém planar','#8596b2'))
        for i,(label,color) in enumerate(labels):
            x=24+(i%2)*(ww-48)/2;y=hh-30+13*(i//2)
            c.create_text(x,y,text='● '+label,anchor='w',fill=color,font=('Segoe UI',8))
if __name__=='__main__':
    root=tk.Tk();PreviewApp(root);root.mainloop()
