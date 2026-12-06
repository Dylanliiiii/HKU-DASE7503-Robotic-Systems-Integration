"""Small delayed plant for controller regression, NOT a calibrated robot model."""
import math
from decision.docking import StraightDock, SidewaysDock, ReverseExit


def simulate(controller, feedback_delay=.12, command_delay=.12, response_time=.10,
             acceleration=.3, tracking_gain=1., deadband=0., limit_seconds=30.):
    dt = .02
    pose, velocity, sent, desired = ([0., 0., 0.] for _ in range(4))
    history = [(pose.copy(), velocity.copy()) for _ in range(max(1, round(feedback_delay/dt)))]
    queue = [[0., 0., 0.] for _ in range(round(command_delay/dt))]
    trace = []
    arrived = None
    for step in range(round(limit_seconds/dt)):
        controller.response.clock = lambda: step*dt
        if step % 5 == 0:
            command = controller.command(*history[0])
            if command.done and arrived is None:
                arrived = step*dt
            desired = [0., 0., 0.] if arrived is not None else [command.vx, command.vy, command.wz]
        queue.append(desired.copy())
        goal = queue.pop(0)
        for axis, accel in enumerate((acceleration, acceleration, .8)):
            sent[axis] += max(-accel*dt, min(accel*dt, goal[axis]-sent[axis]))
            drive = 0. if abs(sent[axis]) < deadband else tracking_gain*sent[axis]
            velocity[axis] += (drive-velocity[axis])*min(1., dt/response_time)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose[0] += dt*(c*velocity[0]-s*velocity[1])
        pose[1] += dt*(s*velocity[0]+c*velocity[1])
        pose[2] += dt*velocity[2]
        history.append((pose.copy(), velocity.copy()))
        history.pop(0)
        trace.append(pose.copy())
        # Include coasting AFTER the controller declares arrival.
        if arrived is not None and step*dt >= arrived+1.:
            break
    return dict(done=arrived is not None, seconds=arrived, pose=pose,
                velocity=velocity, trace=trace)

def recorded_controller(case, profile):
    profile = 'baseline' if case['narrow_passage'] else profile
    if case['leg'] == 'exit':
        return ReverseExit((0., 0., 0.), linear=case['linear'], motion_profile=profile)
    kind = SidewaysDock if case['narrow_passage'] and case['leg'] == 'scan_shift' else StraightDock
    return kind(case['target'], case['linear'], case['angular'], motion_profile=profile,
                position_tolerance=.008 if case['narrow_passage'] else .012,
                yaw_tolerance=.025 if case['narrow_passage'] else .04)

