import unittest,xml.etree.ElementTree as E
from pathlib import Path
from photo_policy import CONFIG
class MeasuredGeometry(unittest.TestCase):
    def setUp(self):self.world=E.parse(Path(__file__).with_name('mission_world_audit.sdf')).getroot().find('world')
    def test_start_end_lower_edges_and_support(self):
        link=self.world.find("model[@name='field']/link")
        for label in ['START','END']:
            for kind,prefix in [('visual',''),('collision','collision_')]:
                def get(part):return link.find(f"{kind}[@name='{prefix}qr_{part}_{label}']")
                base=get('base');size=list(map(float,base.find('geometry/box/size').text.split()))
                self.assertEqual(size[:2],[.12,.12])
                stand=get('stand');h=float(stand.find('geometry/cylinder/length').text);z=float(stand.find('pose').text.split()[2])
                self.assertAlmostEqual(z+h/2,.17)
                self.assertAlmostEqual(z-h/2,size[2])
                board=get('board');w=list(map(float,board.find('geometry/box/size').text.split()));z=float(board.find('pose').text.split()[2])
                self.assertEqual(w[1:],[.05,.05]);self.assertAlmostEqual(z-w[2]/2,.17)
                self.assertAlmostEqual(z,CONFIG[label.lower()]['position'][2])
            face=link.find(f"visual[@name='qr_face_{label}']/geometry/mesh/scale")
            self.assertAlmostEqual(float(face.text.split()[1])*.08,.05)
    def test_square_legs_and_flush_double_sided_cards(self):
        for letter in 'ABCD':
            link=self.world.find(f"model[@name='rack_{letter}']/link")
            posts=[o for o in link.findall('collision') if o.get('name','').endswith('_post')]
            self.assertEqual(len(posts),4)
            self.assertFalse(any(o.get('name','').startswith('qr_stand') for o in link))
            for kind in ['visual','collision']:
                for o in link.findall(kind):
                    if o.get('name','').endswith(('_post','_foot','_collar')):
                        self.assertIsNone(o.find('geometry/cylinder'))
                        self.assertEqual(list(map(float,o.find('geometry/box/size').text.split()))[:2],[.025,.025])
            boards=[o for o in link.findall('visual') if o.get('name','').startswith('qr_board_')]
            self.assertEqual(len(boards),2)
            for o in boards:
                p=list(map(float,o.find('pose').text.split()));size=list(map(float,o.find('geometry/box/size').text.split()))
                self.assertEqual(size[1:],[.05,.05]);self.assertAlmostEqual(p[2]-.025,.2325)
                self.assertEqual(p[1],0);self.assertAlmostEqual(abs(p[0])+.002,.078)
            for o in link.findall('visual'):
                if o.get('name','').startswith('qr_face_'):
                    self.assertAlmostEqual(float(o.find('geometry/mesh/scale').text.split()[1])*.06,.05)
if __name__=='__main__':unittest.main()
