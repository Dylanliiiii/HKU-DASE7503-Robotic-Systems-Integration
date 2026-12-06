#!/usr/bin/env python3
"""Real ROS parameter serialization test with an owned fake server; no hardware."""
import json
import os
import threading
from types import SimpleNamespace


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '93' or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise RuntimeError('Use rehearsal domain 93 with LOCALHOST discovery.')
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rcl_interfaces.msg import SetParametersResult
    from decision.mission import Mission

    class Client(Node):
        cached_service = Mission.cached_service
        controller_doubles = Mission.controller_doubles

        def result(self, future, timeout, message, check=False):
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
            if not future.done():raise RuntimeError(message)
            return future.result()

    rclpy.init()
    fixture = Node('timing_parameter_fixture', use_global_arguments=False)
    original = {'FollowPath.min_vel_x':-.7, 'FollowPath.max_vel_x':.7,
                'FollowPath.min_vel_y':-.7, 'FollowPath.max_vel_y':.7,
                'FollowPath.max_vel_theta':1.6, 'FollowPath.min_speed_theta':.05}
    fixture.declare_parameters('', list(original.items()))
    refused = False
    def validate(parameters):
        return SetParametersResult(successful=not(refused and any(
            p.name == 'FollowPath.max_vel_y' and p.value == .12 for p in parameters)),
            reason='intentional partial refusal' if refused else '')
    fixture.add_on_set_parameters_callback(validate)
    executor = SingleThreadedExecutor()
    executor.add_node(fixture)
    thread = threading.Thread(target=executor.spin, daemon=True)
    client = Client('timing_parameter_client', use_global_arguments=False, cli_args=[
        '--ros-args', '-r', '/controller_server/get_parameters:=/timing_parameter_fixture/get_parameters',
        '-r', '/controller_server/set_parameters:=/timing_parameter_fixture/set_parameters'])
    client.args = SimpleNamespace(operator_control=False)
    thread.start()
    try:
        before = client.controller_doubles(original)
        assert before == original
        limited = {k:max(-.12,min(.12,v)) for k,v in before.items()}
        client.controller_doubles(limited,limited)
        assert client.controller_doubles(original) == limited
        client.controller_doubles(original,original)
        refused = True
        try:
            client.controller_doubles(limited,limited)
        except RuntimeError as error:
            assert 'partial refusal' in str(error)
        else:
            raise AssertionError('Partial parameter refusal was not reported')
        finally:
            client.controller_doubles(original,original)
        assert client.controller_doubles(original) == original
        assert len(client.service_clients) == 2
        print(json.dumps(dict(status='passed',parameter_count=len(original),cached_clients=2,
                              partial_refusal_detected=True,originals_restored=True,hardware_opened=False)))
    finally:
        executor.shutdown()
        thread.join(timeout=3)
        client.destroy_node()
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':main()
