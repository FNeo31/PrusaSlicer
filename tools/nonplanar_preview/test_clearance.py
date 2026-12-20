import struct
import unittest
from clearance import Box,stl_box,screen_path
tool=[Box((-.3,-.3,1),(.3,.3,4))]
opts=dict(margin=.1,inventory_known=True,assembly_known=True)
class Clearance(unittest.TestCase):
    def test_partial(self):
        p=[(-10,0,3),(-3,0,3),(3,0,3),(5,0,3)]
        wall=Box((-.1,-1,0),(.1,1,7))
        self.assertEqual(screen_path(p,tool,[wall],**opts),['clear-in-model','collision','clear-in-model'])
    def test_tip_and_margin(self):
        b=bytes(80)+struct.pack('<I12fH',1,0,0,0,10,20,30,11,20,31,10,21,30,0)
        self.assertEqual(stl_box(b,tip=(10,20,29)),Box((0,0,1),(1,1,2)))
        def check(top):return screen_path([(-1,0,0),(1,0,0)],tool,[Box((0,-1,.1),(1,1,top))],**opts)
        self.assertEqual(check(.92),['collision'])
        self.assertEqual(check(.89),['clear-in-model'])
    def test_ascii(self):
        b=b"solid part\n facet normal 0 0 1\n outer loop\n vertex 0 0 0\n vertex 1 0 0\n vertex 0 1 0\n endloop\n endfacet\nendsolid part\n"
        self.assertEqual(stl_box(b,tip=(0,0,-1)),Box((0,0,1),(1,1,1)))
        with self.assertRaises(ValueError): stl_box(b.replace(b'endfacet',b''),tip=(0,0,0))
    def test_unknown(self):
        p=[(0,0,0),(1,1,1)]
        for t,o,k in [([],[],opts),(tool,None,opts),(tool,[],dict(margin=.1))]:
            self.assertEqual(screen_path(p,t,o,**k),['unknown'])
        self.assertEqual(screen_path(p,tool,[],**opts),['clear-in-model'])
        with self.assertRaises(ValueError): stl_box(bytes(84),tip=(0,0,0))

if __name__=='__main__':unittest.main()
