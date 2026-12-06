import math
import unittest
from route_policy import transport_waypoints
from audit_rules import classify_contact

class Routes(unittest.TestCase):
    def test_near_racks_do_not_detour_through_central_gate(self):
        self.assertEqual(transport_waypoints('A', .802, (.6, 1.4)), [(.63, 1.4)])
        self.assertEqual(transport_waypoints('C', 1.008, (.6, .6)), [(.63, .6)])

    def test_far_racks_use_planner_without_mandatory_retreat_or_central_stop(self):
        for rack in 'DB':
            self.assertEqual(transport_waypoints(rack,1.9,(.25,1.4)),[(.28,1.4)])

class Contacts(unittest.TestCase):
    def test_normal_floor_support_is_not_a_collision(self):
        self.assertEqual(classify_contact('field::body::collision_floor',
                         'mycar::wheel::collision', '', False), 'normal_floor')

    def test_wall_contact_is_a_violation_even_with_own_cargo(self):
        self.assertEqual(classify_contact('rack_A::body::collision_ws_post',
                         'field::body::collision_west', 'A', True), 'wall')

    def test_moving_cargo_touching_floor_is_violation(self):
        self.assertEqual(classify_contact('rack_A::body::collision_ws_foot',
                         'field::body::collision_floor', 'A', True), 'cargo_floor')

    def test_unloaded_rack_resting_on_floor_is_normal(self):
        self.assertEqual(classify_contact('rack_B::body::collision_ws_foot',
                         'field::body::collision_floor', 'A', True), 'normal_floor')

    def test_robot_hitting_own_rack_leg_is_not_filtered_out(self):
        self.assertEqual(classify_contact('rack_A::body::collision_ws_post',
                         'mycar::wheel::collision', 'A', True), 'robot_rack')

    def test_lift_support_is_allowed_only_for_current_cargo(self):
        pair=('rack_A::body::collision_deck_3','mycar::lift_platform::collision')
        self.assertEqual(classify_contact(*pair,'A',False), 'lift_support')
        self.assertEqual(classify_contact(*pair,'B',False), 'robot_rack')

    def test_rack_to_rack_contact_is_a_violation(self):
        self.assertEqual(classify_contact('rack_A::body::collision_deck_3',
                         'rack_D::body::collision_ws_post','A',True), 'rack_rack')

if __name__ == '__main__': unittest.main()
