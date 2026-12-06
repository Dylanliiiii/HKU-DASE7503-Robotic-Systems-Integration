"""Recover completed-but-unconfirmed configuration without skipping lifecycle bonds.

Jazzy's lifecycle manager can abort on a short get_state timeout although a
server has reached inactive. Read actual states before requesting RESUME from
the original manager. Never directly activate nodes or start a mission while
the manager reports inactive.
"""
import argparse,time
import rclpy
from lifecycle_msgs.srv import GetState,ChangeState
from nav2_msgs.srv import ManageLifecycleNodes
from std_srvs.srv import Trigger

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--group',required=True,choices=['localization','navigation'])
    args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('mission_bringup_guard')
    clients={}
    def call(kind,name,request,timeout=4):
        if name not in clients:clients[name]=node.create_client(kind,name)
        client=clients[name]
        if not client.wait_for_service(timeout_sec=1):return None
        future=client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if future.done() and future.exception() is None:return future.result()
        future.cancel();return None
    groups=[('localization',['map_server','amcl']),
            ('navigation',['controller_server','planner_server','smoother_server','behavior_server',
                           'bt_navigator','velocity_smoother','collision_monitor'])]
    try:
        for group,names in groups:
            if group!=args.group:continue
            manager='/lifecycle_manager_'+group
            deadline=time.monotonic()+120
            previous=None;stable_since=time.monotonic();recovered=False
            manager_seen_at=None
            while time.monotonic()<deadline:
                status=call(Trigger,manager+'/is_active',Trigger.Request())
                if status is None:
                    time.sleep(.5)
                    continue
                if status.success:
                    print('MANAGER_READY',group,flush=True);break
                if manager_seen_at is None:
                    manager_seen_at=time.monotonic()
                states=[]
                for name in names:
                    response=call(GetState,'/'+name+'/get_state',GetState.Request())
                    states.append(response.current_state.id if response is not None else None)
                if states!=previous:previous=states;stable_since=time.monotonic()
                # The nodes exist before the delayed manager starts. Allow the
                # manager its own grace period once its service responds.
                quiet_since=max(manager_seen_at,stable_since)
                if not recovered and time.monotonic()-quiet_since>8 and all(s in (1,2) for s in states):
                    for name,state in zip(names,states):
                        if state==1:
                            request=ChangeState.Request();request.transition.id=1
                            call(ChangeState,'/'+name+'/change_state',request,10)
                            check=call(GetState,'/'+name+'/get_state',GetState.Request(),10)
                            if check is None or check.current_state.id!=2:
                                raise RuntimeError('Cannot confirm configured node: '+name)
                    print('RECOVER_CONFIGURED_GROUP',group,flush=True)
                    request=ManageLifecycleNodes.Request();request.command=ManageLifecycleNodes.Request.RESUME
                    reply=call(ManageLifecycleNodes,manager+'/manage_nodes',request,30)
                    if reply is None or not reply.success:
                        raise RuntimeError('Lifecycle manager could not resume: '+group)
                    recovered=True
                time.sleep(.5)
            else:raise RuntimeError('Lifecycle group not ready: '+group+'; last states='+str(previous))
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
