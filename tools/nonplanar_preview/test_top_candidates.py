import unittest
from top_candidates import TopMesh,one_ribbon,sample_round_top

class TestTop(unittest.TestCase):
    def test_round_top_with_planar_ends_and_supported_center(self):
        points=[(-8,0),(-5,3),(-2,3.8),(0,4),(2,3.8),(5,3),(8,0)]
        top=TopMesh(one_ribbon(points,-2,2))
        substrate=TopMesh(one_ribbon(points,-2,2,-.22))
        rows=list(sample_round_top(top,substrate,[.1],-8,8))
        self.assertIn('inclinação excessiva',[r.status for r in rows])
        self.assertTrue(any(r.status=='candidato' and abs(r.a[0])<1.5 for r in rows))
        self.assertFalse(any(r.status=='candidato' and r.a[0]<-5 for r in rows))
    def test_no_underlayer_no_finish(self):
        roof=TopMesh(one_ribbon([(0,2),(4,2.4)],-2,2))
        self.assertEqual({'sem suporte confirmado'},{r.status for r in sample_round_top(roof,None,[0],0,4)})
    def test_no_crossing_a_thin_support_gap(self):
        roof=TopMesh(one_ribbon([(0,2),(4,2.4)],-2,2))
        backing=TopMesh(one_ribbon([(0,2),(1.8,2.18)],-2,2,-.2)+one_ribbon([(1.9,2.19),(4,2.4)],-2,2,-.2))
        rows=list(sample_round_top(roof,backing,[0],0,4))
        self.assertTrue(any(r.status=='sem suporte confirmado' and abs(r.a[0]-1.8)<1e-5 for r in rows))
        self.assertFalse(any(r.status=='candidato' and r.a[0]<1.85<r.b[0] for r in rows))
    def test_flat_unchanged(self):
        roof=TopMesh(one_ribbon([(0,2),(4,2)],-2,2))
        backing=TopMesh(one_ribbon([(0,2),(4,2)],-2,2,-.22))
        self.assertEqual({'plano sem ganho'},{r.status for r in sample_round_top(roof,backing,[0],0,4)})
    def test_most_elevated_triangle_wins(self):
        roof=TopMesh(one_ribbon([(0,2),(4,2)],-2,2)+one_ribbon([(0,3),(4,3.4)],-2,2))
        self.assertAlmostEqual(roof.over(2,0).z,3.2)
if __name__=='__main__':unittest.main()
