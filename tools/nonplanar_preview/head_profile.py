"""Portable layer for the local head configuration; no data leaves this computer."""
import json,math
from pathlib import Path

FORMAT='prusa-nonplanar-head-preview-v1'

def save_profile(path,components,tip,margin,slope):
    values=validate_profile(dict(format=FORMAT,components=list(map(str,components)),tip=list(tip),margin=margin,slope=slope))
    Path(path).write_text(json.dumps(values,ensure_ascii=False,indent=2),encoding='utf-8')

def load_profile(path):
    raw=Path(path).read_bytes()
    if not raw or len(raw)>50000:raise ValueError('Perfil de cabeça inválido.')
    return validate_profile(json.loads(raw))

def validate_profile(data):
    if not isinstance(data,dict) or data.get('format')!=FORMAT:raise ValueError('Formato de perfil desconhecido.')
    components=data.get('components')
    if not isinstance(components,list) or not 1<=len(components)<=32 or not all(isinstance(s,str) and not '\0' in s and Path(s).suffix.lower()=='.stl' for s in components):
        raise ValueError('O perfil tem de apontar para 1 a 32 STL.')
    tip=data.get('tip');margin=data.get('margin');slope=data.get('slope')
    if not isinstance(tip,list) or len(tip)!=3 or not all(type(v) in (float,int) and math.isfinite(v) for v in [*tip,margin,slope]):
        raise ValueError('Parâmetros do perfil inválidos.')
    if margin<0 or not 0<=slope<90:raise ValueError('Folga ou inclinação inválida.')
    return dict(format=FORMAT,components=components,tip=tip,margin=margin,slope=slope)
