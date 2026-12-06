#!/usr/bin/env python3
"""Run a temporary, read-only camera preview through SSH; Ctrl-C cleans up."""
import argparse
from pathlib import Path
import re
import shlex
import subprocess

HERE = Path(__file__).resolve().parent
UNIT = 'dase7503-preview'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='dase7503-pi')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--domain', type=int, default=75)
    parser.add_argument('--orientation', type=int, choices=[0, 180], default=0)
    parser.add_argument('--compare', action='store_true', help='Compare OpenCV and WeChat on the same frames')
    parser.add_argument('--attach', action='store_true', help='Use an already running camera/scanner')
    args = parser.parse_args()
    if args.host.startswith('-') or not re.fullmatch(r'[A-Za-z0-9_.@-]+', args.host):
        parser.error('Invalid SSH host')
    if not 1024 <= args.port <= 65535 or not 0 <= args.domain <= 232:
        parser.error('Invalid port/domain')
    ssh = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', args.host]
    remote = '~/.cache/dase7503-preview'
    active = subprocess.run(ssh + [f'systemctl --user is-active --quiet {UNIT}'], check=False)
    if active.returncode == 0:
        raise SystemExit('A preview is already running. Stop that session first.')
    if active.returncode == 255:
        raise SystemExit('SSH connection failed')
    subprocess.run(ssh + [f'mkdir -p {remote}'], check=True)
    subprocess.run(['scp', str(HERE / 'camera_preview.py'), str(HERE / 'preview.html'), str(HERE / 'qr_comparison.py'),
                    args.host + ':' + remote + '/'], check=True)
    subprocess.run(['scp', str(HERE.parent / 'ros_ws/src/robot_bringup/launch/camera.launch.py'),
                    args.host + ':' + remote + '/camera.launch.py'], check=True)
    command = f'''set -eo pipefail
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/.local/share/dase7503/current/source/ros_ws/install/setup.bash
export ROS_DOMAIN_ID={args.domain} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
'''
    if args.compare:
        command += 'export QR_COMPARE=1\n'
    if args.attach:
        command += f'exec python3 {remote}/camera_preview.py\n'
    else:
        command += f'''ros2 launch {remote}/camera.launch.py orientation:={args.orientation} &
python3 {remote}/camera_preview.py &
wait -n
'''
    launch = (f'systemd-run --user --collect --unit={UNIT} '
              '--property=RuntimeMaxSec=2h --property=TimeoutStopSec=10 '
              '--property=KillSignal=SIGINT /bin/bash -c ' + shlex.quote(command))
    subprocess.run(ssh + [launch], check=True)
    print(f'Preview: http://127.0.0.1:{args.port} — Ctrl-C to stop. Maximum session: 2 hours.', flush=True)
    try:
        subprocess.run(['ssh', '-N', '-o', 'BatchMode=yes', '-o', 'ExitOnForwardFailure=yes',
                        '-o', 'ServerAliveInterval=15', '-o', 'ServerAliveCountMax=3',
                        '-L', f'127.0.0.1:{args.port}:127.0.0.1:8765', args.host], check=True)
    except KeyboardInterrupt:
        pass
    finally:
        subprocess.run(ssh + [f'systemctl --user stop {UNIT}'], check=False)


if __name__ == '__main__':
    main()
