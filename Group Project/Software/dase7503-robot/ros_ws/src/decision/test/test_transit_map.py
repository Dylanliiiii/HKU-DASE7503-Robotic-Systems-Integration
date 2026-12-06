"""A whole rack blocks Nav2 transit while deliberate dock geometry stays open."""
import copy
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from decision.cargo_scene import CargoScene, planner_footprint, update_navigation_grid


class TransitMapTests(unittest.TestCase):
    def setUp(self):
        self.layout=dict(racks={'A':[-.4,.4,0.], 'B':[.4,.4,0.],
                                'C':[-.4,-.4,0.], 'D':[.4,-.4,0.]},
            leg_half_spacing=[.07,.174],leg_width=.025,map_leg_radius=.04,
            carried_leg_radius=.0275,rack_half_size=[.09,.20],
            empty_footprint=[[.14,.095],[.14,-.095],[-.115,-.095],[-.115,.095]])
        self.original=[0]*10000
        self.origin=[-1.,-1.,0.]

    def grid(self,layout=None,state=None,docking_rack=None):
        layout=layout or self.layout
        state=state or CargoScene(layout).snapshot()
        return update_navigation_grid(self.original,100,100,.02,self.origin,layout,state,docking_rack)

    def cell(self,data,x,y):
        dx,dy=x-self.origin[0],y-self.origin[1]
        c,s=math.cos(self.origin[2]),math.sin(self.origin[2])
        col=math.floor((c*dx+s*dy)/.02)
        row=math.floor((-s*dx+c*dy)/.02)
        return data[row*100+col]

    def test_all_four_centres_are_blocked_without_mutating_input(self):
        before=list(self.original)
        data=self.grid()
        for letter,(x,y,_) in self.layout['racks'].items():
            with self.subTest(rack=letter):
                self.assertEqual(self.cell(data,x,y),100)
        self.assertEqual(self.original,before)
        self.assertEqual(self.cell(data,0.,0.),0)

    def test_only_requested_physical_dock_corridor_can_be_opened(self):
        data=self.grid(docking_rack='B')
        for letter,(x,y,_) in self.layout['racks'].items():
            self.assertEqual(self.cell(data,x,y),0 if letter=='B' else 100)
        self.assertEqual(self.cell(data,.4+.07,.4+.174),100)

    def test_pickup_removes_old_rack_and_drop_blocks_new_pose(self):
        layout=copy.deepcopy(self.layout)
        layout['racks']={'A':[-.4,0.,0.]}
        scene=CargoScene(layout)
        self.original=self.grid(layout,scene.snapshot(),docking_rack='A')
        self.original[0]=100
        self.assertEqual(self.cell(self.grid(layout),-.4,0.),100)
        scene.pickup('A',[-.4,0.,0.])
        lifted=self.grid(layout,scene.snapshot())
        self.assertEqual(sum(x==100 for x in lifted),1)
        self.assertEqual(lifted[0],100)
        scene.drop([.4,0.,0.])
        dropped=self.grid(layout,scene.snapshot())
        self.assertEqual(self.cell(dropped,-.4,0.),0)
        self.assertEqual(self.cell(dropped,.4,0.),100)
        self.assertEqual(dropped[0],100)

    def test_planner_polygon_encloses_actual_body_and_offset_payload(self):
        scene=CargoScene(self.layout)
        cases=[scene.snapshot()['footprint']]
        scene.pickup('A',[-.4,.4,0.])
        scene.attached['relative_pose']=[-.002398177646762391,-.027016532654225007,-.007819358740431806]
        cases.append(scene.snapshot()['footprint'])
        for actual in cases:
            polygon=planner_footprint(actual)
            self.assertEqual(len(polygon),32)
            for x,y in actual:
                for a,b in zip(polygon,polygon[1:]+polygon[:1]):
                    self.assertGreaterEqual((b[0]-a[0])*(y-a[1])-(b[1]-a[1])*(x-a[0]),-1e-12)
            inradius=min(abs(a[0]*b[1]-a[1]*b[0])/math.dist(a,b)
                         for a,b in zip(polygon,polygon[1:]+polygon[:1]))
            self.assertAlmostEqual(inradius,max(math.hypot(x,y) for x,y in actual),places=12)

    def test_planner_polygon_rejects_degenerate_geometry(self):
        for polygon,n in [([],32),([[0.,0.]]*3,32),([[0.,0.],[1.,0.],[0.,1.]],2),
                          ([[0.,0.],[1.,0.],[0.,float('nan')]],32)]:
            with self.assertRaises(ValueError):planner_footprint(polygon,n)

    def test_observed_rack_geometry_follows_load_without_shrinking_top_or_other_racks(self):
        scene = CargoScene(self.layout)
        geometry = scene.record_rack_geometry('A', [.07, .194])
        self.assertEqual(geometry['leg_half_spacing'], [.07, .194])
        self.assertAlmostEqual(geometry['rack_half_size'][1], .2065)
        self.assertEqual(geometry['rack_half_size'][0], .09)
        narrower = scene.record_rack_geometry('C', [.05, .15])
        self.assertEqual(narrower['rack_half_size'], [.09, .20])
        scene.pickup('A', [-.4, .4, 0.])
        state = scene.snapshot()
        self.assertEqual(state['leg_half_spacing'], [.07, .194])
        self.assertAlmostEqual(state['rack_half_size'][1], .2065)
        self.assertAlmostEqual(max(y for x,y in state['footprint']), .2065)
        self.assertAlmostEqual(min(y for x,y in state['footprint']), -.2065)
        state['rack_geometries']['A']['leg_half_spacing'][1] = 9.
        self.assertEqual(scene.rack_geometries['A']['leg_half_spacing'], [.07, .194])
        self.assertEqual(self.layout['leg_half_spacing'], [.07, .174])
        scene.drop([0., 0., 0.])
        scene.pickup('B', [.4, .4, 0.])
        other = scene.snapshot()
        self.assertEqual(other['leg_half_spacing'], [.07, .174])
        self.assertEqual(other['rack_half_size'], [.09, .20])
        self.assertEqual(other['rack_geometries']['A']['leg_half_spacing'], [.07, .194])

    def test_measured_drop_geometry_draws_wider_but_original_leg_erasure_stays_nominal(self):
        layout = copy.deepcopy(self.layout)
        layout['racks'] = {'A': [-.4, 0., 0.]}
        scene = CargoScene(layout)
        # An original-map leg return at the inner edge of its nominal erase
        # patch would survive if erasure incorrectly moved to the wider fit.
        col = math.floor((-.33-self.origin[0])/.02)
        row = math.floor((.15-self.origin[1])/.02)
        original_leg = row*100+col
        self.original[original_leg] = 100
        self.original[0] = 100
        scene.record_rack_geometry('A', [.07, .194])
        scene.pickup('A', [-.4, 0., 0.])
        carried = self.grid(layout, scene.snapshot())
        self.assertEqual(carried[original_leg], 0)
        self.assertEqual(carried[0], 100)
        scene.drop([0., .014, 0.])
        measured = scene.snapshot()
        nominal = copy.deepcopy(measured); nominal.pop('rack_geometries')
        self.assertEqual(self.cell(self.grid(layout, nominal), 0., .231), 0)
        self.assertEqual(self.cell(self.grid(layout, measured), 0., .231), 100)
        # The deliberate docking audit sees legs at measured half-spacing too.
        self.assertEqual(self.cell(self.grid(layout, nominal, 'A'), .07, .231), 0)
        self.assertEqual(self.cell(self.grid(layout, measured, 'A'), .07, .231), 100)

    def test_existing_scan_filter_reads_measured_attached_leg_spacing(self):
        path = Path(__file__).resolve().parents[4]/'navigation/dase7503_nav/scripts/navigation_scan.py'
        spec = importlib.util.spec_from_file_location('cargo_geometry_navigation_scan', path)
        module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
        scene = CargoScene(self.layout)
        scene.record_rack_geometry('A', [.07, .194])
        scene.pickup('A', [-.4, .4, 0.])
        state = scene.snapshot()
        # Surface return on the wider measured leg lies outside the old mask.
        x, y = .07, .204
        distance = math.hypot(x-.1209, y)
        angle = math.atan2(y, x-.1209)
        self.assertTrue(module.hits_carried_leg(distance, angle, state))
        nominal = copy.deepcopy(state); nominal['leg_half_spacing'] = [.07, .174]
        self.assertFalse(module.hits_carried_leg(distance, angle, nominal))
        scene.drop([0., 0., 0.])
        self.assertFalse(module.hits_carried_leg(distance, angle, scene.snapshot()))

    def test_rotated_rack_and_rotated_grid_origin(self):
        layout=copy.deepcopy(self.layout)
        layout['racks']={'A':[0.,0.,math.pi/4]}
        self.origin=[-1.,1.,-math.pi/2]
        data=self.grid(layout)
        self.assertEqual(self.cell(data,0.,0.),100)
        self.assertEqual(self.cell(data,.10,-.10),100)
        self.assertEqual(self.cell(data,.19,.19),0)

    def test_transit_margin_applies_to_every_standing_rack_only(self):
        layout=copy.deepcopy(self.layout)
        layout['transit_rack_margin_m']=.02
        before=CargoScene(self.layout)
        scene=CargoScene(layout)
        nominal=self.grid()
        expanded=self.grid(layout,scene.snapshot())
        for x,y,_ in layout['racks'].values():
            self.assertEqual(self.cell(nominal,x+.11,y),0)
            self.assertEqual(self.cell(expanded,x+.11,y),100)
        self.assertEqual(scene.snapshot()['footprint'],before.snapshot()['footprint'])
        self.assertEqual(scene.snapshot()['rack_half_size'],[.09,.20])
        opened=self.grid(layout,scene.snapshot(),docking_rack='A')
        self.assertEqual(self.cell(opened,-.4+.11,.4),0)
        self.assertEqual(self.cell(opened,.4+.11,.4),100)
        # The carried envelope stays physical; the margin follows a dropped rack.
        for model in (scene,before):model.pickup('A',[-.4,.4,0.])
        self.assertEqual(scene.snapshot()['footprint'],before.snapshot()['footprint'])
        lifted=self.grid(layout,scene.snapshot())
        self.assertEqual(self.cell(lifted,-.4+.11,.4),0)
        scene.drop([0.,0.,0.])
        dropped=self.grid(layout,scene.snapshot())
        self.assertEqual(self.cell(dropped,.11,0.),100)


if __name__=='__main__':unittest.main()
