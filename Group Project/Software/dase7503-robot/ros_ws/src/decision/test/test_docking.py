"""Local docking convergence, frame transforms and live-leg geometry."""
import math
import unittest
from decision.docking import StraightDock, anchor_target, fit_rack_legs


class DockingTests(unittest.TestCase):
    def test_anchor_uses_rotated_odom_frame(self):
        target = anchor_target((1., 2., math.pi/2), (4., 5., 0.), (1., 2.4, math.pi/2))
        for actual, expected in zip(target, (4.4, 5., 0.)):
            self.assertAlmostEqual(actual, expected)

    def test_alignment_does_not_advance_between_legs(self):
        command = StraightDock((.4, 0., 0.)).command((0., .04, math.pi/2))
        # Convert from current body yaw back to the rack's frame.
        world_x = -command.vy
        self.assertAlmostEqual(world_x, 0.)
        self.assertEqual(command.phase, 'align')
        self.assertLessEqual(abs(command.wz), 1.2)

    def test_forward_and_reverse_converge_with_same_heading(self):
        for target in ((.4, 0., 0.), (-.28, 0., 0.), (0., -.28, -math.pi/2)):
            with self.subTest(target=target):
                pose = [0., .035, .14 if target[2] == 0 else -1.4]
                control = StraightDock(target)
                for _ in range(1500):
                    command = control.command(pose)
                    self.assertLessEqual(math.hypot(command.vx, command.vy), .35000001)
                    self.assertLessEqual(abs(command.wz), 1.20000001)
                    if command.done:
                        break
                    c, s = math.cos(pose[2]), math.sin(pose[2])
                    pose[0] += .05*(c*command.vx-s*command.vy)
                    pose[1] += .05*(s*command.vx+c*command.vy)
                    pose[2] += .05*command.wz
                self.assertTrue(command.done)
                self.assertLessEqual(math.dist(pose[:2], target[:2]), .012)
                self.assertLessEqual(abs(math.remainder(pose[2]-target[2], math.tau)), .04)

    def test_heading_wrap_does_not_turn_full_circle(self):
        command = StraightDock((.4, 0., -math.pi+.01)).command((0., 0., math.pi-.01))
        self.assertAlmostEqual(command.yaw_error, .02)

    @staticmethod
    def leg_returns(pose, only_one=False):
        points = []
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        for lx, ly in [(-.07, -.174), (-.07, .174)][:1 if only_one else 2]:
            px, py = x+c*lx-s*ly, y+s*lx+c*ly
            length = math.hypot(px, py)
            ux, uy = px/length, py/length
            for d in (-.004, -.002, 0., .002, .004):
                points.append((px-.0125*ux-d*uy, py-.0125*uy+d*ux))
        return points

    def test_two_front_legs_recover_real_offset_and_heading(self):
        actual = (.42, .02, .08)
        fit = fit_rack_legs(self.leg_returns(actual), (.4, 0., 0.))
        self.assertIsNotNone(fit)
        self.assertEqual(fit.observed_legs, 2)
        self.assertLess(math.dist(actual[:2], fit.pose[:2]), .002)
        self.assertLess(abs(actual[2]-fit.pose[2]), .01)

    def test_single_leg_and_unrelated_geometry_do_not_invent_fit(self):
        self.assertIsNone(fit_rack_legs(self.leg_returns((.4, 0., 0.), only_one=True), (.4, 0., 0.)))
        self.assertIsNone(fit_rack_legs([(3., 3.), (3.01, 3.)], (.4, 0., 0.)))


if __name__ == '__main__':
    unittest.main()
