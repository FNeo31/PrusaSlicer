from pathlib import Path
import tempfile,unittest
from head_profile import load_profile,save_profile
class TestProfile(unittest.TestCase):
 def test_roundtrip(self):
  with tempfile.TemporaryDirectory() as d:
   f=Path(d)/'perfil.json';save_profile(f,[Path(d)/'bico.stl',Path(d)/'conduta.stl'],(4,5,6),.5,20)
   a=load_profile(f);self.assertEqual(a['tip'],[4,5,6]);self.assertEqual(a['slope'],20);self.assertEqual(a['margin'],.5)
 def test_invalid_is_rejected(self):
  with tempfile.TemporaryDirectory() as d:
   f=Path(d)/'perfil.json'
   with self.assertRaises(ValueError):save_profile(f,['texto.txt'],(0,0,0),.5,20)
   with self.assertRaises(ValueError):save_profile(f,['cabeca.stl'],(0,0,0),-.1,20)
if __name__=='__main__':unittest.main()
