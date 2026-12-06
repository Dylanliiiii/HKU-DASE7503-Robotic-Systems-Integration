import math,unittest
from scan_policy import rack_scan_point,approach_points,marker_visible,START_MARKER,START_SCAN,compare_approaches,estimated_travel_time

class ScanPolicyTests(unittest.TestCase):
    def test_only_start_facing_side_is_readable(self):
        marker=(1.2,1.)
        self.assertTrue(marker_visible((1.52,1.,math.pi),marker,.06))
        self.assertFalse(marker_visible((.88,1.,0.),marker,.06))
        self.assertFalse(marker_visible((1.52,1.,0.),marker,.06))

    def test_A_C_reverse_cross_before_scanning(self):
        for name in 'AC':
            points=approach_points(name,(1.2,1.))
            self.assertLess(points[0][0],1.2)
            self.assertGreater(points[-1][0],1.2)
            self.assertEqual(points[-1],rack_scan_point((1.2,1.)))
        for name in 'DB':self.assertEqual(approach_points(name,(1.2,1.)),[rack_scan_point((1.2,1.))])

    def test_start_card_is_in_blue_upper_left_and_viewable(self):
        self.assertTrue(2.4<=START_MARKER[0]<2.5)
        self.assertTrue(1.3<START_MARKER[1]<=1.4)
        self.assertTrue(marker_visible((*START_SCAN,math.pi),START_MARKER,.08))
        # Scan position tolerance must not leave an edge of the card out of view.
        for dx in [-.012,.012]:
            for dy in [-.012,.012]:
                self.assertTrue(marker_visible((START_SCAN[0]+dx,START_SCAN[1]+dy,math.pi),START_MARKER,.08))

    def test_choose_between_direct_and_reverse_instead_of_always_crossing(self):
        direct=[(0,0),(1,0)];reverse=[(0,0),(.8,0)]
        self.assertEqual(compare_approaches({'direct':direct,'reverse':reverse})[0],'direct')
        self.assertEqual(compare_approaches({'direct':[(0,0),(4,0)],'reverse':reverse})[0],'reverse')
        self.assertEqual(compare_approaches({'direct':None,'reverse':reverse})[0],'reverse')
        with self.assertRaises(ValueError):compare_approaches({'direct':None,'reverse':None})
        self.assertEqual(approach_points('C',(1.3,.3),'direct'),[(1.62,.3)])

    def test_estimate_accounts_for_diagonal_wheel_budget(self):
        self.assertGreater(estimated_travel_time([(0,0),(1,1)]),math.sqrt(2)/__import__('drive_policy').CAPS['empty'])

if __name__=='__main__':unittest.main()
