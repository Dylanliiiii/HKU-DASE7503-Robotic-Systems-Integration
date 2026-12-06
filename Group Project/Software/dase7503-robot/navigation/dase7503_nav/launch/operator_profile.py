"""Physical operator mode: Nav2 owns velocities; the operator owns task deadlines."""


def configure_operator_mode(params, output_topic):
    controller = params['controller_server']['ros__parameters']
    controller['progress_checker'] = {'plugin': 'dase7503_nav::OperatorProgressChecker'}
    # Nav2's documented -1 value waits with zero velocity when no local
    # trajectory is available instead of aborting after a 0.3 s exception.
    controller['failure_tolerance'] = -1.0
    return output_topic
