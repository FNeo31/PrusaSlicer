"""Diagnostic only; planned-deposition-proximity is never clearance."""
from math import isfinite
from clearance import Box, screen_path, xyz

def screen_deposition(a,b,body,tip,substrate,others,*,margin,gap,confirmed=False):
    """Only for a separately identified tip and a known local substrate envelope.

    The caller must certify tip/body coverage and the rest of the occupancy.
    An STL of the whole carriage must continue through the ordinary full-margin
    check. No movement, feed, or extrusion commands are produced here.
    """
    if not confirmed or not body or others is None or not isinstance(tip,Box) or not isinstance(substrate,Box):
        return 'unknown'
    if (len(gap)!=2 or not all(isfinite(x) for x in gap) or
        not 0<gap[0]<=gap[1] or tip.lo[2]!=0 or tip.hi[2]<=0 or
        not all(tip.lo[i]<=0<=tip.hi[i] for i in (0,1))):
        return 'unknown'
    if not all(isinstance(part,Box) for part in (*body,*others)):
        return 'unknown'
    a,b=xyz(a),xyz(b)
    def screen(tool,obs,m):
        return screen_path((a,b),tool,obs,margin=m,inventory_known=True,assembly_known=True)[0]
    if screen((*body,tip),others,margin)!='clear-in-model':return 'collision'
    if screen(body,(substrate,),margin)!='clear-in-model':return 'collision'
    if screen((tip,),(substrate,),margin)=='clear-in-model':return 'clear-in-model'
    if screen((tip,),(substrate,),0)!='clear-in-model':return 'collision'
    if not all(substrate.lo[i]<=min(a[i],b[i])+tip.lo[i]-margin and
               max(a[i],b[i])+tip.hi[i]+margin<=substrate.hi[i] for i in (0,1)):
        return 'unknown'
    if not all(gap[0]-1e-8<=p[2]-substrate.hi[2]<=gap[1]+1e-8 for p in (a,b)):
        return 'unknown'
    return 'planned-deposition-proximity'
