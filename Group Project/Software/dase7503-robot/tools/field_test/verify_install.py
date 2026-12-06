"""Fail installation before deployment is called ready; no robot connections."""
from pathlib import Path
import ctypes
import inspect
import json
import os
import signal
import subprocess
import tempfile
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from decision import mission

share = Path(get_package_share_directory('dase7503_nav'))
assert 'operator_control' in inspect.getsource(mission.Mission.__init__)
assert 'control_mode' in (share/'launch/navigation.launch.py').read_text()
assert (share/'progress_plugins.xml').is_file()
prefix = Path(get_package_prefix('dase7503_nav'))
assert os.access(prefix/'lib/dase7503_nav/navigation_scan.py', os.X_OK), 'Navigation scan executable bit missing'
ctypes.CDLL(str(prefix/'lib/liboperator_progress_checker.so'))
print(json.dumps({'operator_mission': inspect.getfile(mission), 'navigation_share': str(share),
                  'progress_plugin_loadable': True, 'robot_motion_started': False}))

# Configure a real Nav2 controller in an isolated ROS domain. This catches
# plugin registration/ABI errors before an operator can enable physical drive.
os.environ['ROS_DOMAIN_ID'] = '94'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
params = yaml.safe_load((share/'config/nav2_params.yaml').read_text())
params['controller_server']['ros__parameters']['progress_checker'] = {
    'plugin': 'dase7503_nav::OperatorProgressChecker'}
with tempfile.TemporaryDirectory(prefix='dase-controller-check-') as temporary:
    path = Path(temporary)/'params.yaml'
    path.write_text(yaml.safe_dump(params))
    executable = Path(get_package_prefix('nav2_controller'))/'lib/nav2_controller/controller_server'
    with (Path(temporary)/'controller.log').open('w+') as log:
        process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(path)],
                                   stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        node = rclpy.create_node('operator_plugin_install_check')
        try:
            client = node.create_client(ChangeState, '/controller_server/change_state')
            assert client.wait_for_service(timeout_sec=10), 'Controller did not start'
            request = ChangeState.Request(transition=Transition(id=Transition.TRANSITION_CONFIGURE))
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            assert future.done() and future.result().success, 'Controller could not configure the operator plugin'
            print('PASS Nav2 operator progress plugin configured in isolated domain 94; no drive or goals.')
        except Exception:
            log.flush()
            log.seek(0)
            print(log.read())
            raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
