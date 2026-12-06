import math,unittest
from holonomic_follower import command,remaining_distance,complete_goal_path
class FollowerTests(unittest.TestCase):
    def test_tolerated_planner_endpoint_does_not_strand_robot_short_of_goal(self):
        path=[(.95,0.),(.95,0.)]
        goal=(1.,0.)
        finished=complete_goal_path(path,goal,lambda a,b:True)
        self.assertEqual(finished[-1],goal)
        self.assertEqual(path,[(.95,0.),(.95,0.)])
        vx,vy,w=command(finished,(.95,0.,0.),0.,.3)
        self.assertGreater(vx,0.)
        self.assertEqual((vy,w),(0.,0.))

    def test_final_connection_requires_free_space_and_a_bounded_planner_gap(self):
        path=[(0.,0.),(.95,0.)]
        self.assertEqual(complete_goal_path(path,(1.,0.),lambda a,b:False),path)
        self.assertEqual(complete_goal_path(path,(1.1,0.),lambda a,b:True),path)
        self.assertEqual(complete_goal_path([], (1.,0.),lambda a,b:True),[])

    def test_backward_and_sideways_do_not_require_turning(self):
        for end in [(-1.,0.),(0.,1.),(-1.,1.)]:
            vx,vy,w=command([(0.,0.),end],(0.,0.,0.),0.,.3)
            self.assertEqual(w,0.)
            self.assertAlmostEqual(vx*end[1],vy*end[0])
            self.assertGreater(vx*end[0]+vy*end[1],0.)
    def test_follow_first_leg_not_direct_shortcut_to_destination(self):
        vx,vy,w=command([(0.,0.),(0.,1.),(1.,1.)],(0.,0.,0.),0.,.3)
        self.assertAlmostEqual(vx,0.);self.assertGreater(vy,.2)
    def test_final_approach_slows_and_frame_rotation_is_correct(self):
        far=command([(0.,0.),(1.,0.)],(0.,0.,math.pi),math.pi,.28)
        near=command([(.99,0.),(1.,0.)],(.99,0.,math.pi),math.pi,.28)
        self.assertLess(far[0],0);self.assertAlmostEqual(far[1],0)
        self.assertLess(math.hypot(*near[:2]),math.hypot(*far[:2]))
    def test_empty_and_invalid_input_stop(self):
        self.assertEqual(command([], (0.,0.,0.),0.,.3),(0.,0.,0.))
        self.assertEqual(command([(0.,0.),(float('nan'),0.)],(0.,0.,0.),0.,.3),(0.,0.,0.))

    def test_corner_shortcut_is_rejected(self):
        def free(a,b):
            return all(not(a[0]+(b[0]-a[0])*i/100>=0 and a[1]+(b[1]-a[1])*i/100<=1) for i in range(101))
        vx,vy,w=command([(-.01,0),(-.01,1.01),(1,1.01)],(-.01,.95,0),0,.3,free)
        self.assertAlmostEqual(vx,0);self.assertGreater(vy,0)
        self.assertEqual(command([(0,0),(1,0)],(0,0,0),0,.3,lambda a,b:False),(0,0,0))

    def test_progress_is_remaining_path_not_arbitrary_motion(self):
        path=[(0,0),(0,1),(1,1)]
        self.assertAlmostEqual(remaining_distance(path,(0,.5)),1.5)
        self.assertGreater(remaining_distance(path,(0,.4)),remaining_distance(path,(0,.5)))
