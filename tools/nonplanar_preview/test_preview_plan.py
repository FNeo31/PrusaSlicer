import tempfile,unittest
from pathlib import Path
from preview_plan import Head,inspect,demo,stl_triangles
from top_candidates import one_ribbon,TopMesh

ASCII='''solid head
facet normal 0 0 1
outer loop
vertex 0 0 0
vertex 4 0 1
vertex 0 4 2
endloop
endfacet
endsolid head
'''
class TestPreviewPlan(unittest.TestCase):
 def test_partial_coverage(self):
  rows=demo();reasons={r[2] for r in rows}
  self.assertTrue({'Candidato com folga','Colisão geométrica','inclinação excessiva'}<=reasons)
  self.assertTrue(any(r[2]=='Candidato com folga' and r[0][0]<-1 for r in rows))
  self.assertTrue(any(r[2]=='Colisão geométrica' and r[0][0]>1 for r in rows))
 def test_tied_to_tcp_and_inventory_required(self):
  with tempfile.TemporaryDirectory() as t:
   f=Path(t)/'head.stl';f.write_text(ASCII)
   self.assertEqual(len(stl_triangles(f)),1)
   head=Head.from_stls([f],(0,0,-1),.2,True)
   self.assertEqual(head.shapes[0].lo,(0,0,1))
   points=[(0,0),(4,.4)]
   top=TopMesh(one_ribbon(points,-2,2));base=TopMesh(one_ribbon(points,-2,2,-.22))
   rows=inspect(top,base,(0,-1,4,1),head,None)
   self.assertEqual({r[2] for r in rows},{'Folga não confirmada'})
if __name__=='__main__':unittest.main()
