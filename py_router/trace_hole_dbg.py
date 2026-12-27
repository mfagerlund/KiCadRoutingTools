"""Run route.py and print where in the code a track or a via first lands nearer another net's via hole than NEED."""
import sys, math, runpy, traceback, collections
import kicad_parser as kp
from geometry_utils import point_to_segment_distance as psd
NEED=.3048-2e-4
seen=set(); sigs=collections.Counter()
def bad(s,v):
    if s.net_id==v.net_id or not v.drill or s.layer.endswith('Mask'): return False
    r=NEED+v.drill/2+s.width/2
    if min(s.start_x,s.end_x)-r>v.x or max(s.start_x,s.end_x)+r<v.x or min(s.start_y,s.end_y)-r>v.y or max(s.start_y,s.end_y)+r<v.y: return False
    return psd(v.x,v.y,s.start_x,s.start_y,s.end_x,s.end_y)<r
def say(pcb,s,v,what):
    st=[f"{f.filename.replace(chr(92),'/').split('/')[-1]}:{f.lineno}:{f.name}" for f in traceback.extract_stack()[:-3] if 'py_router' in f.filename.replace(chr(92),'/')]
    k=(what,tuple(st[-4:])); sigs[k]+=1
    if sigs[k]<=3:
        n=lambda i: pcb.nets[i].name if i in pcb.nets else i
        h=psd(v.x,v.y,s.start_x,s.start_y,s.end_x,s.end_y)-v.drill/2-s.width/2
        print(f"TRACE {what} hole {h:.4f} trk {n(s.net_id)} {s.layer} w{s.width} ({s.start_x:.3f},{s.start_y:.3f})-({s.end_x:.3f},{s.end_y:.3f}) via {n(v.net_id)} ({v.x:.3f},{v.y:.3f}) {v.size}/{v.drill} :: "+' < '.join(reversed(st[-6:])),flush=True)
class L(list):
    pcb=None; kind=''
    def _new(self,items):
        p=self.pcb
        for o in items:
            k=(self.kind,o.net_id,id(o))
            if k in seen: continue
            seen.add(k)
            if self.kind=='s':
                for v in p.__dict__.get('vias',()):
                    if bad(o,v): say(p,o,v,'track')
            else:
                for s in p.__dict__.get('segments',()):
                    if bad(s,o): say(p,s,o,'via')
    def append(self,o): super().append(o); self._new((o,))
    def extend(self,o): o=list(o); super().extend(o); self._new(o)
    def __iadd__(self,o): self.extend(o); return self
    def __reduce_ex__(self,p): return (list,(list(self),))
def prop(name,kind):
    def g(self):
        try: return self.__dict__[name]
        except KeyError: raise AttributeError(name)
    def s(self,val):
        l=L(val); l.pcb=self; l.kind=kind; self.__dict__[name]=l
        l._new(l)
    return property(g,s)
kp.PCBData.segments=prop('segments','s'); kp.PCBData.vias=prop('vias','v')
