"""Lost startup delivery must recover without repeating a lifecycle transition."""
import ast
import copy
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

SOURCE = Path(__file__).parents[4]/'tools/full_mission/runtime.py'

class StartupTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.data = {}
        self.sent = []
        self.updates = []
        self.ack_after = 2
        self.stop_after = 20.
        self.pending_update = False
        self.receiver = True
        self.clock = NS(now=lambda: NS(nanoseconds=int(self.now*1e9)))
        self.client = NS(service_is_ready=lambda: True, call_async=self.update)
        self.node = NS(create_client=Mock(return_value=self.client),
                       destroy_client=Mock(), get_clock=lambda: self.clock)
        self.publisher = NS(get_subscription_count=lambda: int(self.receiver), publish=self.publish)
        self.msg = NS(header=NS(stamp=self.stamp(0.)),pose=NS(pose=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
        self.ros = NS(spin_once=self.spin,
                      time=NS(Time=lambda nanoseconds: NS(to_msg=lambda: self.stamp(nanoseconds/1e9))))
        env = {'math':math, 'time': NS(monotonic=lambda: self.now), 'print': Mock()}
        tree = ast.parse(SOURCE.read_text())
        funcs = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ('call','seed_amcl')]
        exec(compile(ast.Module(body=funcs,type_ignores=[]),str(SOURCE),'exec'),env)
        self.env = env
        self.modules = patch.dict('sys.modules', {'rclpy':self.ros,
            'std_srvs':NS(), 'std_srvs.srv':NS(Empty=NS(Request=lambda:object()))})
        self.modules.start(); self.addCleanup(self.modules.stop)

    @staticmethod
    def stamp(t):
        ns=round(t*1e9);return NS(sec=ns//10**9,nanosec=ns%10**9)

    def publish(self,msg):
        self.sent.append((self.now,copy.deepcopy(msg)))
        if len(self.sent)>=self.ack_after:
            self.data['amcl']=NS(header=NS(stamp=self.stamp(self.now)),pose=copy.deepcopy(msg.pose))

    def update(self,_):
        self.updates.append(self.now)
        return NS(done=lambda: not self.pending_update)

    def spin(self,_,timeout_sec):
        self.now+=max(.01,timeout_sec)
        if self.now>=self.stop_after:raise KeyboardInterrupt

    def seed(self):self.env['seed_amcl'](self.node,self.publisher,self.msg,self.data)

    def test_missing_first_initial_pose_is_resent_with_fresh_stamp(self):
        self.seed()
        self.assertEqual(len(self.sent),2)
        self.assertGreaterEqual(self.sent[1][0]-self.sent[0][0],1.)
        self.assertGreater(self.sent[1][1].header.stamp.sec,self.sent[0][1].header.stamp.sec)
        self.node.destroy_client.assert_called_once_with(self.client)

    def test_old_pose_is_not_accepted_and_first_good_ack_stops_republishing(self):
        self.data['amcl']=NS(header=NS(stamp=self.stamp(1.)))
        self.ack_after=1
        self.seed()
        self.assertEqual(len(self.sent),1)

    def test_fresh_update_at_previous_position_does_not_acknowledge_new_seed(self):
        original=self.publish
        def publish(msg):
            original(msg)
            if len(self.sent)==1:
                wrong=copy.deepcopy(msg)
                wrong.header.stamp=self.stamp(self.now)
                wrong.pose.pose.position.x=1.
                self.data['amcl']=wrong
        self.publisher.publish=publish
        self.seed()
        self.assertEqual(len(self.sent),2)

    def test_no_receiver_does_not_publish_or_report_success(self):
        self.receiver=False;self.stop_after=12.5
        with self.assertRaises(KeyboardInterrupt):self.seed()
        self.assertEqual(self.sent,[])
        self.assertLessEqual(len(self.updates),3)
        self.node.destroy_client.assert_called_once_with(self.client)

    def test_no_motion_requests_are_rate_limited_during_missing_ack(self):
        self.ack_after=100;self.stop_after=16.
        with self.assertRaises(KeyboardInterrupt):self.seed()
        self.assertGreater(len(self.updates),3)
        self.assertTrue(all(b-a>=1. for a,b in zip(self.updates,self.updates[1:])))

    def test_pending_no_motion_request_is_never_duplicated(self):
        self.pending_update=True;self.ack_after=100;self.stop_after=16.
        with self.assertRaises(KeyboardInterrupt):self.seed()
        self.assertEqual(len(self.updates),1)
        self.assertGreater(len(self.sent),3)

    def service(self,delay=11.):
        self.client.wait_for_service=Mock(return_value=True)
        self.client.call_async=Mock(return_value=NS(done=lambda:self.now>=10.+delay,result=lambda:'reply'))
        self.ros.spin_until_future_complete=lambda n,f,timeout_sec:self.spin(n,timeout_sec)
        self.stop_after=100.

    def test_slow_lifecycle_reply_waits_without_resending_or_deadline(self):
        self.service()
        result=self.env['call'](self.node,object,'/manager',object())
        self.assertEqual(result,'reply')
        self.client.call_async.assert_called_once()
        self.assertTrue(any('请求只发送一次' in c.args[0] for c in self.env['print'].call_args_list))
        self.node.destroy_client.assert_called_once_with(self.client)

    def test_persistent_client_is_retained_and_discovery_wait_precedes_send(self):
        self.service(delay=0.)
        self.client.call_async.side_effect=lambda request:(self.assertGreaterEqual(self.now,11.) or NS(done=lambda:True,result=lambda:'ok'))
        self.assertEqual(self.env['call'](self.node,object,'/manager',None,client=self.client,discovery_wait=1.),'ok')
        self.node.create_client.assert_not_called()
        self.node.destroy_client.assert_not_called()

    def test_bounded_cleanup_still_times_out_and_closes_client(self):
        self.service(delay=20.)
        with self.assertRaisesRegex(RuntimeError,'服务无响应'):
            self.env['call'](self.node,object,'/stop',None,seconds=5.)
        self.node.destroy_client.assert_called_once_with(self.client)

if __name__=='__main__':unittest.main()
