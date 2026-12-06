#!/usr/bin/env python3
"""Mac entry for the independent ABCD mission; package never accesses the Pi."""
import argparse
import hashlib
import os
from pathlib import Path
import shlex
import subprocess
import tarfile
import tempfile

REPO = Path(__file__).resolve().parent.parent
KEY = Path('/Users/dylanli/Education/HKU/Courses/DASE 7503/Environment/raspberry-pi/.ssh/dase7503_pi_ed25519')
REMOTE = '/home/ray/dase7503_full_mission'
CONTENTS = [
    'ros_ws/src/decision', 'ros_ws/src/dase7503_chassis_bridge',
    'ros_ws/src/robot_interfaces', 'ros_ws/src/camera_scan', 'ros_ws/src/robot_bringup',
    'navigation/dase7503_nav',
    'simulation/navigation/gamefield/mecanum/navigation/maps/competition_car1.yaml',
    'simulation/navigation/gamefield/mecanum/navigation/maps/competition_car1.pgm',
    'simulation/navigation/gamefield/mecanum/navigation/photo_assumptions.json',
    'simulation/navigation/gamefield/mecanum/navigation/sim_rack_mission.py',
    'simulation/navigation/gamefield/mecanum/navigation/start_simulation.sh',
    'tools/full_mission',
    'scripts/full_mission.sh', 'scripts/full_mission_remote.py', 'scripts/install_full_mission.sh', 'docs/full_mission.md',
]


def package(path):
    missing = [name for name in CONTENTS if not (REPO / name).exists()]
    if missing:
        raise FileNotFoundError('Missing mission sources: ' + ', '.join(missing))
    def clean(info):
        if any(p in ('__pycache__', '.pytest_cache', '.DS_Store') for p in Path(info.name).parts):
            return None
        return None if info.name.endswith('.pyc') else info
    path = path.expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(path, 'w:gz') as archive:
        for name in CONTENTS:
            archive.add(REPO / name, arcname='source/' + name, filter=clean)
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['package', 'deploy', 'prepare', 'run', 'run-no-qr', 'resume-a-no-qr', 'stop', 'status', 'reset', 'shutdown'])
    parser.add_argument('--host', default=os.environ.get('DASE_PI_HOST', '10.42.0.1'))
    parser.add_argument('--key', type=Path, default=Path(os.environ.get('DASE_PI_KEY', str(KEY))))
    parser.add_argument('--host-key-alias', default='10.12.194.1')
    parser.add_argument('--output', type=Path, default=Path('/tmp/dase7503-full-mission.tar.gz'))
    parser.add_argument('--speed-profile', default='commissioning',
                        choices=['commissioning', 'validation', 'simulation_reference'],
                        help='Current commissioning profile: 0.70 m/s, 1.60 rad/s')
    parser.add_argument('--camera-orientation', type=int, default=180, choices=[0, 180])
    parser.add_argument('--motion-profile', choices=['baseline', 'efficient'], default='efficient',
                        help='Short-action control for this run; baseline retains the original approach curve.')
    args = parser.parse_args()
    if args.action == 'package':
        print(package(args.output), args.output.expanduser().resolve())
        return 0
    options = ['-i', str(args.key.expanduser()), '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes',
               '-o', 'StrictHostKeyChecking=yes', '-o', 'HostKeyAlias=' + args.host_key_alias,
               '-o', 'ConnectTimeout=8', '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2']
    host = 'ray@' + args.host
    if args.action == 'deploy':
        with tempfile.TemporaryDirectory(prefix='dase-full-') as temporary:
            bundle = Path(temporary) / 'full.tar.gz'
            digest = package(bundle)
            release = REMOTE + '/releases/' + digest[:16]
            subprocess.run(['ssh', *options, host, 'mkdir -p ' + shlex.quote(release)], check=True)
            subprocess.run(['scp', *options, str(bundle), host + ':' + release + '/full.tar.gz'], check=True)
            # Only our own stack is checked. No D-test service is stopped or changed.
            commands = [
                'set -e',
                'if systemctl --user is-active --quiet dase7503-full-stack.service || systemctl --user is-active --quiet dase7503-full-run.service; then echo "完整流程仍在运行；先执行 full_mission_remote.py shutdown 再更新。" >&2; exit 1; fi',
                'cd ' + shlex.quote(release),
                'printf %s ' + shlex.quote(digest + '  full.tar.gz\n') + ' | sha256sum --check --status',
                'tar -xzf full.tar.gz',
                '/bin/bash ' + shlex.quote(release + '/source/scripts/install_full_mission.sh'),
                'ln -sfn ' + shlex.quote(release + '/source') + ' ' + shlex.quote(REMOTE + '/source'),
                'echo "完整 ABCD 流程已安装到独立目录；未启动小车，未刷 ESP。"',
            ]
            subprocess.run(['ssh', *options, host, '\n'.join(commands)], check=True)
    else:
        command = shlex.join(['/bin/bash', REMOTE + '/source/scripts/full_mission.sh', args.action])
        if args.action == 'prepare':
            command = (f'DASE_SPEED_PROFILE={shlex.quote(args.speed_profile)} '
                       f'DASE_CAMERA_ORIENTATION={args.camera_orientation} ' + command)
        elif args.action in ('run', 'run-no-qr', 'resume-a-no-qr'):
            command = f'DASE_MOTION_PROFILE={shlex.quote(args.motion_profile)} ' + command
        subprocess.run(['ssh', '-t', *options, host, command], check=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
