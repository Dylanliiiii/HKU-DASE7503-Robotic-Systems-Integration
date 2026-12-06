import math,unittest
from photo_policy import visible,rack_options,choose,CONFIG
class PhotoTests(unittest.TestCase):
    def test_each_face_visible_from_its_own_side(self):
        for o in rack_options(1.5,1.).values():
            self.assertTrue(visible((*o['point'],o['yaw']),o['marker'],CONFIG['rack_marker_width'],o['normal'],CONFIG['rack_marker_height']))
            self.assertFalse(visible((*o['point'],o['yaw']),o['marker'],CONFIG['rack_marker_width'],o['normal']+math.pi,CONFIG['rack_marker_height']))
    def test_start_from_centre_and_end(self):
        c=CONFIG['start'];yaw=math.atan2(c['position'][1]-1.,c['position'][0]-2.7)
        self.assertTrue(visible((2.7,1.,yaw),c['position'],c['width'],c['normal_yaw'],c['position'][2]))
        c=CONFIG['end'];self.assertTrue(visible(c['scan_pose'],c['position'],c['width'],c['normal_yaw'],c['position'][2]))
    def test_height_rejects_unseen_card(self):
        o=rack_options(1.5,1.)['east']
        self.assertFalse(visible((*o['point'],o['yaw']),o['marker'],.06,o['normal'],1.))
    def test_side_choice_accounts_for_turn_and_unreachable_path(self):
        o=rack_options(1.5,1.)
        self.assertEqual(choose({'east':[(0,0),(1,0)],'west':[(0,0),(.9,0)]},o,math.pi)[0],'east')
        self.assertEqual(choose({'east':None,'west':[(0,0),(1,0)]},o,math.pi)[0],'west')
        with self.assertRaises(RuntimeError):choose({'east':None,'west':None},o,0.)
    def test_scan_event_order_with_same_simulation_tick(self):
        from analyze_photo import scan_precedes_docking
        events=[]
        for r in 'ABCD':
            events.extend([{'state':'SIMULATED_QR_DECODED','value':'RACK'+r+'_SIMULATION','simulation_seconds':1.},
                           {'state':'DOCK_BEGIN','rack':r,'simulation_seconds':1.}])
        self.assertTrue(scan_precedes_docking(events))
        events[0],events[1]=events[1],events[0]
        self.assertFalse(scan_precedes_docking(events))
    def test_bases_align_with_marked_corners_and_model(self):
        from pathlib import Path
        import xml.etree.ElementTree as E
        world=E.parse(Path(__file__).with_name('mission_world_audit.sdf'))
        field=world.getroot().find("world/model[@name='field']/link")
        half=CONFIG['base_size']/2
        self.assertAlmostEqual(CONFIG['start']['position'][0]-half,2.4)
        self.assertAlmostEqual(CONFIG['start']['position'][1]-half,.6)
        self.assertAlmostEqual(CONFIG['end']['position'][0]+half,.8)
        self.assertAlmostEqual(CONFIG['end']['position'][1]-half,.3)
        for label in ['START','END']:
            card=CONFIG[label.lower()]
            for prefix,kind in [('', 'visual'),('collision_','collision')]:
                base=field.find(f"{kind}[@name='{prefix}qr_base_{label}']")
                pose=list(map(float,base.find('pose').text.split()))
                self.assertEqual(pose[:2],card['position'][:2])
                self.assertEqual(pose[5],0.)
                board=field.find(f"{kind}[@name='{prefix}qr_board_{label}']")
                self.assertAlmostEqual(float(board.find('pose').text.split()[5]),math.pi/4)
        # D now occupies the final near slot beside the END stand.
        self.assertGreater(CONFIG['drop_positions']['D'][1]-.185,
                           CONFIG['end']['position'][1]+half+.05)
if __name__=='__main__':unittest.main()
