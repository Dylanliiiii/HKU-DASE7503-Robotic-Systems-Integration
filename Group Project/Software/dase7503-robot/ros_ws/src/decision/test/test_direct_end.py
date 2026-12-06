"""Only the completed last D exit can use the short END approach."""
import ast,json,math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
from decision.cargo_scene import relative_pose
from decision.mission_qr import rack_target
from test_operator_control import mission_class

ROOT=Path(__file__).resolve().parents[4]


def mission():
    cls,env=mission_class();n=cls.__new__(cls)
    n.args=NS(operator_control=True,navigation_only=False)
    n.wait_for=Mock();n.set_enabled=Mock();n.settle=Mock();n.event=Mock()
    n.align_heading=Mock()
    n.pose=lambda:(1.74,.25,0.)
    n.lift=NS(begin_task=Mock(),raise_platform=Mock(),lower_platform=Mock())
    actions=Mock()
    for method in ('navigate','dock','scan_code','run_lift','pickup'):
        fn=Mock(return_value=(.01,0.,0.) if method=='pickup' else None)
        setattr(n,method,fn);actions.attach_mock(fn,method)
    plan=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
    plan.pop('scene',None)
    return n,plan,actions


class DirectEndTests(unittest.TestCase):
    def test_complete_reverse_before_one_end_dock_and_no_final_detour(self):
        n,plan,actions=mission();plan['racks'].reverse()
        n.run(plan)
        calls=[(c[0],c.args[0]) for c in actions.mock_calls]
        last_exit=max(i for i,c in enumerate(calls) if c==('dock','exit'))
        self.assertEqual(calls[last_exit-1],('run_lift','DOWN'))
        self.assertEqual(calls[last_exit:],[('dock','exit'),('dock','end_scan'),('scan_code','END')])
        self.assertEqual(calls.count(('dock','exit_clear')),3)
        self.assertEqual(n.dock.call_args_list[-1].args,('end_scan',plan['end']))

    def test_incomplete_final_reverse_never_turns_towards_end(self):
        n,plan,actions=mission();count=[0]
        def dock(leg,pose,**_):
            if leg=='exit':
                count[0]+=1
                if count[0]==4:raise KeyboardInterrupt()
        n.dock.side_effect=dock
        with self.assertRaises(KeyboardInterrupt):n.run(plan)
        self.assertNotIn('end_scan',[c.args[0] for c in n.dock.call_args_list])
        self.assertNotIn('END',[c.args[0] for c in n.scan_code.call_args_list])

    def test_legacy_plan_keeps_its_navigation_end_route(self):
        n,plan,actions=mission();plan.pop('end_from_final_exit')
        n.run(plan)
        self.assertEqual([(c[0],c.args[0]) for c in actions.mock_calls[-5:]],
            [('dock','exit_clear'),('navigate','transit'),('navigate','end'),('dock','end_scan'),('scan_code','END')])

    def test_navigation_only_still_returns_to_start_without_lift_or_direct_end(self):
        n,plan,actions=mission();n.args.navigation_only=True
        n.run(plan)
        n.run_lift.assert_not_called()
        self.assertEqual(n.navigate.call_args.args,('return_to_start',(1.74,.25,0.)))
        self.assertEqual(n.scan_code.call_args.args,('START',))
        self.assertNotIn('end_scan',[c.args[0] for c in n.dock.call_args_list])

    def test_plan_rejects_direct_end_without_d_or_end(self):
        source=ROOT/'ros_ws/src/decision/decision/mission.py'
        nodes=[n for n in ast.parse(source.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in ('read_plan','check_pose')]
        env=dict(json=json,math=math,relative_pose=relative_pose,LEGS=('scan','pickup','drop','exit'),rack_target=rack_target)
        exec(compile(ast.Module(body=nodes,type_ignores=[]),str(source),'exec'),env)
        for change in ('missing_end','missing_d','not_bool'):
            p=json.loads((ROOT/'tools/full_mission/plan.json').read_text())
            if change=='missing_end':p.pop('end')
            elif change=='missing_d':p['racks'].pop()
            else:p['end_from_final_exit']='true'
            with self.assertRaises(ValueError):env['read_plan'](NS(read_text=lambda:json.dumps(p)))


if __name__=='__main__':unittest.main()
