"""Pickup uses observed shelf legs, not simulated wheel-perfect arrival."""
import math
import json
from pathlib import Path
import unittest

from decision.cargo_scene import compose, relative_pose
from decision.docking import RackDock, StraightDock, deskew_points


def leg_points(rack_relative, sensor=(.1209, 0.), half_spacing=(.07, .174)):
    points = []
    for x in (-half_spacing[0], half_spacing[0]):
        for y in (-half_spacing[1], half_spacing[1]):
            px, py, _ = compose(rack_relative, (x, y, 0.))
            distance = math.hypot(px-sensor[0], py-sensor[1])
            ux, uy = (px-sensor[0])/distance, (py-sensor[1])/distance
            for d in (-.004, -.002, 0., .002, .004):
                points.append((px-.0125*ux-d*uy, py-.0125*uy+d*ux))
    return points


class LiveRackDockingTests(unittest.TestCase):
    def test_each_beam_is_deskewed_from_its_acquisition_pose(self):
        start, end = (0., 0., 0.), (.027, -.01, .09)
        world = (1., .2, 0.)
        observations = []
        for i in range(11):
            pose = tuple(i/10*v for v in end)
            observations.append((i, relative_pose(pose, world)[:2]))
        expected = relative_pose(end, world)[:2]
        corrected = deskew_points(observations, start, end, 11)
        self.assertTrue(all(math.dist(point, expected) < 1e-12 for point in corrected))

    def test_ms200_angle_reversal_also_reverses_beam_acquisition_time(self):
        start, end = (0., 0., 0.), (.027, -.01, .09)
        world = (1., .2, 0.)
        observations = []
        for i in range(11):
            pose = tuple((1.-i/10)*v for v in end)
            observations.append((i, relative_pose(pose, world)[:2]))
        expected = relative_pose(end, world)[:2]
        correct = deskew_points(observations, start, end, 11, reverse=True)
        wrong = deskew_points(observations, start, end, 11)
        self.assertTrue(all(math.dist(point, expected) < 1e-12 for point in correct))
        self.assertGreater(max(math.dist(point, expected) for point in wrong), .05)

    def test_no_legs_at_nominal_target_never_authorizes_lift(self):
        controller = RackDock((0., 0., 0.))
        for stamp in (1, 2, 999999999999):
            result = controller.observe([], (0., 0., 0.), (0., 0., 0.), stamp)
            self.assertFalse(result.command.done)
            self.assertEqual((result.command.vx, result.command.vy, result.command.wz), (0., 0., 0.))
            self.assertEqual(result.reason, 'rack_legs_unresolved')
        self.assertFalse(controller.has_measurement)

    def test_missing_legs_after_a_good_fit_stops_instead_of_dead_reckoning(self):
        controller = RackDock((.4, 0., 0.))
        good = controller.observe(leg_points((.4, 0., 0.)), (0., 0., 0.), (0., 0., 0.), 1)
        self.assertGreater(good.command.vx, 0.)
        lost = controller.observe([], (.39, 0., 0.), (.39, 0., 0.), 2)
        self.assertFalse(lost.command.done)
        self.assertEqual((lost.command.vx, lost.command.vy, lost.command.wz), (0., 0., 0.))

    def test_first_two_leg_pair_does_not_guess_front_versus_far_row(self):
        controller = RackDock((.4, 0., 0.))
        all_legs = leg_points((.4, 0., 0.))
        ambiguous = controller.observe(all_legs[:10], (0., 0., 0.), (0., 0., 0.), 1)
        self.assertFalse(ambiguous.command.done)
        self.assertIsNone(ambiguous.fit)
        acquired = controller.observe(all_legs, (0., 0., 0.), (0., 0., 0.), 2)
        self.assertEqual(acquired.fit.observed_legs, 4)
        tracked = controller.observe(all_legs[:10], (0., 0., 0.), (0., 0., 0.), 3)
        self.assertEqual(tracked.fit.observed_legs, 2)
        self.assertAlmostEqual(tracked.rack_relative[0], .4, places=3)

    def test_new_measurement_corrects_wheel_slip_at_odom_target(self):
        controller = RackDock((.4, 0., 0.))
        controller.observe(leg_points((.4, 0., 0.)), (0., 0., 0.), (0., 0., 0.), 1)
        # Encoders claim arrival, but the physical base is 35 mm to the side
        # and 40 mm behind. A new scan must correct it rather than raise.
        actual = (.35, .035, 0.)
        odom = (.39, 0., 0.)
        result = controller.observe(leg_points(relative_pose(actual, (.4, 0., 0.))), odom, odom, 2)
        self.assertFalse(result.command.done)
        self.assertLess(result.command.vy, 0.)
        self.assertEqual(result.command.phase, 'fine_center')
        self.assertGreater(result.command.vx, 0.)
        self.assertAlmostEqual(result.rack_relative[0], .05, places=3)
        self.assertAlmostEqual(result.rack_relative[1], -.035, places=3)

    def test_continuous_leg_loop_centres_despite_translation_slip_and_partial_view(self):
        controller = RackDock((.4, 0., 0.))
        actual, odom = [0., .08, .03], [0., 0., 0.]
        for step in range(400):
            points = leg_points(relative_pose(actual, (.4, 0., 0.)))
            if actual[0] > .28:
                points = points[10:]  # near row is hidden by the robot
            result = controller.observe(points, odom, odom, step)
            cmd = result.command
            if cmd.done:
                break
            # Encoders overestimate actual forward/lateral motion. The live
            # relative rack observation must determine physical arrival.
            for pose, gx, gy in ((actual, .88, .70), (odom, 1., 1.)):
                c, s = math.cos(pose[2]), math.sin(pose[2])
                vx, vy = cmd.vx*gx, cmd.vy*gy
                pose[0] += .1*(c*vx-s*vy)
                pose[1] += .1*(s*vx+c*vy)
                pose[2] += .1*cmd.wz
        self.assertTrue(cmd.done)
        self.assertLessEqual(math.hypot(actual[0]-.39, actual[1]), .007)
        self.assertGreater(math.dist(actual[:2], odom[:2]), .10)

    def test_final_centering_corrects_all_axes_with_smaller_proportional_commands(self):
        controller = RackDock((.4, 0., 0.))
        coarse = controller.observe(leg_points((.4, 0., 0.)), (0., 0., 0.), (0., 0., 0.), 1)
        self.assertEqual(coarse.command.phase, 'coarse_entry')
        # This pose passed the old 12 mm / .04 rad arrival criterion. It now
        # needs actual three-axis microcorrection before the lift may start.
        base = (.381, .005, .03)
        fine = controller.observe(leg_points(relative_pose(base, (.4, 0., 0.))), base, base, 2)
        self.assertEqual(fine.command.phase, 'fine_center')
        self.assertFalse(fine.command.done)
        c, sn = math.cos(base[2]), math.sin(base[2])
        forward = c*fine.command.vx-sn*fine.command.vy
        sideways = sn*fine.command.vx+c*fine.command.vy
        self.assertAlmostEqual(forward, .9*.009, places=3)
        self.assertAlmostEqual(sideways, -1.2*.005, places=3)
        self.assertAlmostEqual(fine.command.wz, -1.5*.03, places=3)

    def test_all_abcd_rotations_need_a_new_finely_centred_observation(self):
        for letter, yaw in zip('ABCD', (0., math.pi/2, -.8, math.pi-.02)):
            with self.subTest(rack=letter):
                rack = (1.2, -.4, yaw)
                controller = RackDock(rack)
                far = compose(rack, (-.4, 0., 0.))
                controller.observe(leg_points(relative_pose(far, rack)), far, far, 1)
                near = compose(rack, (-.019, .005, .03))
                fine = controller.observe(leg_points(relative_pose(near, rack)), near, near, 2)
                self.assertEqual(fine.command.phase, 'fine_center')
                self.assertFalse(fine.command.done)
                # Prediction has reached the centre, but the scan has not.
                centred = compose(rack, (-.01, 0., 0.))
                predicted = controller.observe(leg_points(relative_pose(near, rack)), near, centred, 3)
                self.assertFalse(predicted.command.done)
                self.assertEqual(predicted.command.phase, 'waiting_for_arrival_scan')
                actual = controller.observe(leg_points(relative_pose(centred, rack)), centred, centred, 4)
                self.assertTrue(actual.command.done)
                self.assertLessEqual(math.hypot(actual.command.along_error, actual.command.lateral_error), .007)
                self.assertLessEqual(abs(actual.command.yaw_error), .025)
                duplicate = controller.observe(leg_points(relative_pose(centred, rack)), centred, centred, 4)
                self.assertFalse(duplicate.command.done)

    def test_scan_timestamp_pose_does_not_reinterpret_motion_as_rack_motion(self):
        controller = RackDock((.4, 0., 0.))
        result = controller.observe(leg_points((.2, 0., 0.)), (.2, 0., 0.), (.25, 0., 0.), 1)
        self.assertAlmostEqual(result.rack_odom[0], .4, places=3)
        self.assertAlmostEqual(result.command.along_error, .14, places=3)

    def test_arrival_needs_observed_centre_and_correct_platform_offset(self):
        controller = RackDock((.4, 0., 0.))
        # The current odom prediction is centred, but the acquired scan was
        # before arrival. Wait for a measurement instead of predicting UP.
        predicted = controller.observe(leg_points((.05, 0., 0.)), (.35, 0., 0.), (.39, 0., 0.), 1)
        self.assertFalse(predicted.command.done)
        self.assertEqual(predicted.command.phase, 'waiting_for_arrival_scan')
        actual = controller.observe(leg_points((.01, 0., 0.)), (.39, 0., 0.), (.39, 0., 0.), 2)
        self.assertTrue(actual.command.done)
        self.assertAlmostEqual(actual.rack_relative[0], .01, places=3)
        repeated = controller.observe(leg_points((.01, 0., 0.)), (.39, 0., 0.), (.39, 0., 0.), 2)
        self.assertFalse(repeated.command.done)
        self.assertEqual(repeated.reason, 'new_scan_required')

    def test_alignment_is_recomputed_after_side_slip(self):
        controller = StraightDock((.4, 0., 0.))
        self.assertGreater(controller.command((0., 0., 0.)).vx, 0.)
        slipped = controller.command((.1, .04, .1))
        self.assertEqual(slipped.phase, 'align')
        # Transform body velocity back into the rack frame: no advance while
        # correcting the newly measured lateral and yaw error.
        forward = math.cos(.1)*slipped.vx-math.sin(.1)*slipped.vy
        self.assertAlmostEqual(forward, 0.)

    def test_observed_width_supports_same_side_tracking_without_two_leg_acquisition(self):
        rack, start, centre = (.4, 0., 0.), (0., 0., 0.), (.39, 0., 0.)
        measured_size = (.07, .1975)
        controller = RackDock(rack)
        far = leg_points(rack, half_spacing=measured_size)
        # Same-side visibility cannot establish the first rack pose/width.
        first = controller.observe(far[:5]+far[10:15], start, start, 1)
        self.assertIsNone(first.fit)
        full = controller.observe(far, start, start, 2)
        self.assertEqual(full.fit.observed_legs, 4)
        self.assertAlmostEqual(full.fit.half_spacing[1], measured_size[1], places=5)
        nearby = leg_points(relative_pose(centre, rack), half_spacing=measured_size)
        tracked = controller.observe(nearby[:5]+nearby[10:15], centre, centre, 3)
        self.assertEqual(tracked.fit.observed_legs, 2)
        self.assertTrue(tracked.command.done)
        self.assertEqual(controller.half_spacing, full.fit.half_spacing)
        # Each new rack starts from its own nominal dimensions.
        self.assertEqual(RackDock(rack).half_spacing, (.07, .174))

    def test_recorded_a_width_mismatch_recovers_real_corners_and_rejects_clutter_pair(self):
        fixture = json.loads((Path(__file__).parent/'data/a_center_width_20261125.json').read_text())
        controller = RackDock(fixture['nominal_odom'])
        results = {f['name']:controller.observe(f['points'], f['odom'], f['odom'], f['stamp'])
                   for f in fixture['frames']}
        lost = results['first_original_loss']
        self.assertEqual(lost.fit.observed_legs, 4)
        self.assertGreater(lost.fit.half_spacing[1], .19)
        self.assertLess(lost.fit.mean_residual, .01)
        self.assertFalse(lost.command.done)  # fresh scan still needs yaw correction
        arrived = results['observed_arrival']
        self.assertEqual(arrived.fit.observed_legs, 3)
        self.assertTrue(arrived.command.done)
        self.assertLessEqual(math.hypot(arrived.command.along_error,
                                       arrived.command.lateral_error), .007)
        # The previously accepted 2-point clutter at +46.755 s claimed a
        # 0.252 rad yaw. Three actual corners now determine the same frame.
        clutter = results['two_point_clutter']
        self.assertEqual(clutter.fit.observed_legs, 3)
        self.assertLess(abs(clutter.command.yaw_error), .03)
        self.assertFalse(clutter.command.done)
        self.assertFalse(results['stationary_off_center'].command.done)
        lost_all = results['no_legs_after_operator_movement']
        self.assertIsNone(lost_all.fit)
        self.assertFalse(lost_all.command.done)

    def test_recorded_failed_a_pickup_recovers_four_legs_but_never_reports_centred(self):
        fixture = json.loads((Path(__file__).parent/'data/a_pickup_20261124.json').read_text())
        controller = RackDock(fixture['nominal_odom'])
        results = [controller.observe(f['points'], f['odom'], f['odom'], f['stamp'])
                   for f in fixture['frames']]
        first = results[0]
        self.assertEqual(first.fit.observed_legs, 4)
        # The real rack is roughly 10 cm away from the nominal map prediction;
        # the old 10 cm rejection lost all legs and proceeded on that map pose.
        self.assertGreater(first.fit.pose[0], .31)
        self.assertLess(first.fit.pose[0], .34)
        self.assertGreater(first.fit.pose[1], -.12)
        self.assertLess(first.fit.pose[1], -.09)
        self.assertLess(first.command.lateral_error, -.06)
        self.assertTrue(all(not result.command.done for result in results))
        # Late partial views must retain the known row identity rather than
        # reinterpret the same pair as the opposite row 14 cm away.
        self.assertEqual(results[2].fit.observed_legs, 2)
        self.assertLess(results[2].command.along_error, -.04)


if __name__ == '__main__':
    unittest.main()
