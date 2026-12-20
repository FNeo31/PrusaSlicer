import struct
import unittest
from clearance import stl_box,screen_path
from deposition_preview import screen_deposition

def imported(lo,hi):
    corners=[(x,y,z) for z in (lo[2],hi[2]) for y in (lo[1],hi[1]) for x in (lo[0],hi[0])]
    faces=[(0,1,3),(0,3,2),(4,7,5),(4,6,7),(0,4,5),(0,5,1),
           (2,3,7),(2,7,6),(0,2,6),(0,6,4),(1,5,7),(1,7,3)]
    data=bytes(80)+struct.pack('<I',len(faces))
    data+=b''.join(struct.pack('<12fH',0,0,0,*(t for c in f for t in corners[c]),0) for f in faces)
    return stl_box(data,tip=(0,0,0))

class DepositionImportRegression(unittest.TestCase):
    def setUp(self):
        self.tool=imported((-2,-2,0),(2,2,4))
        self.tip=imported((-.32,-.32,0),(.32,.32,.6))
        self.body=imported((-2,-2,.6),(2,2,4))
        self.sub=imported((-6,-6,-2),(6,6,0))
        self.a=(-1,0,.2)
        self.b=(1,0,.28)
    def assess(self,**kw):
        args=dict(a=self.a,b=self.b,body=[self.body],tip=self.tip,substrate=self.sub,others=[],
                  margin=.5,gap=(.12,.30),confirmed=True)
        args.update(kw)
        return screen_deposition(**args)
    def test_imported_apex_near_part_is_distinct_not_clear(self):
        self.assertEqual(screen_path((self.a,self.b),[self.tool],[self.sub],margin=.5,
                         inventory_known=True,assembly_known=True),['collision'])
        self.assertEqual(self.assess(),'planned-deposition-proximity')
    def test_unknown_without_split_model_and_known_inventory(self):
        self.assertEqual(self.assess(confirmed=False),'unknown')
        self.assertEqual(self.assess(tip=None),'unknown')
        self.assertEqual(self.assess(others=None),'unknown')
    def test_keeps_collisions_against_obstacle_or_touching_substrate(self):
        obstacle=imported((-.2,-.01,.22),(.2,.01,.23))
        self.assertEqual(self.assess(others=[obstacle]),'collision')
        self.assertEqual(self.assess(a=(-1,0,0)),'collision')
        self.assertEqual(self.assess(body=[self.tool]),'collision')
    def test_does_not_infer_near_edge(self):
        self.assertEqual(self.assess(a=(5.5,0,.2),b=(5.6,0,.25)),'unknown')
