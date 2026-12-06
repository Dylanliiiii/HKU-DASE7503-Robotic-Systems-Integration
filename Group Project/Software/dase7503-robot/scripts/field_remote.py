#!/usr/bin/env python3
"""Mac terminal entry: package/deploy, prepare, run, stop, status. No GitHub jobs."""
import argparse
import hashlib
from pathlib import Path
import shlex
import subprocess
import tarfile
import tempfile

REPO = Path(__file__).resolve().parent.parent
KEY = REPO.parents[2]/'Environment/raspberry-pi/.ssh/dase7503_pi_ed25519'
REMOTE = '/home/ray/dase7503_operator'
CONTENTS = ['ros_ws/src/decision', 'ros_ws/src/dase7503_chassis_bridge', 'navigation/dase7503_nav',
            'firmware/chassis_lift',
            'navigation/field_mapping/maps', 'tools/field_test',
            'scripts/field_test.sh', 'scripts/install_field_test.sh', 'scripts/rehearse_mission.py', 'docs/field_operator.md']


def package(path):
    def clean(info):
        if '__pycache__' in Path(info.name).parts or info.name.endswith('.pyc'):
            return None
        return info
    path.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(path, 'w:gz') as archive:
        for item in CONTENTS:
            archive.add(REPO/item, arcname='source/'+item, filter=clean)
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['package', 'deploy', 'prepare', 'run', 'prepare-full', 'run-full',
                                         'stop', 'status', 'reset', 'shutdown'])
    parser.add_argument('--host', default='10.42.0.1', help='Pi AP address; override for USB or phone hotspot')
    parser.add_argument('--key', type=Path, default=KEY)
    parser.add_argument('--output', type=Path, default=Path('/tmp/dase7503-field-operator.tar.gz'))
    parser.add_argument('--speed-profile', default='commissioning',
                        choices=['commissioning', 'validation', 'simulation_reference'],
                        help='Navigation profile; commissioning is 0.35/1.2, validation 0.20/0.4')
    args = parser.parse_args()
    if args.action == 'package':
        print(package(args.output), args.output)
        return
    options = ['-i', str(args.key), '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes',
               '-o', 'StrictHostKeyChecking=yes', '-o', 'HostKeyAlias=10.12.194.1',
               '-o', 'ConnectTimeout=8', '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2']
    host = 'ray@'+args.host
    if args.action == 'deploy':
        with tempfile.TemporaryDirectory(prefix='dase-field-') as temporary:
            bundle = Path(temporary)/'field.tar.gz'
            digest = package(bundle)
            release = REMOTE+'/releases/'+digest[:16]
            subprocess.run(['ssh', *options, host, 'mkdir -p '+shlex.quote(release)], check=True)
            subprocess.run(['scp', *options, str(bundle), host+':'+release+'/field.tar.gz'], check=True)
            commands = [
                'set -e',
                'if systemctl --user is-active --quiet dase7503-field-run.service; then echo "测试仍在运行，先 stop 再更新" >&2; exit 1; fi',
                'systemctl --user stop dase7503-field-stack.service 2>/dev/null || true',
                'cd '+shlex.quote(release),
                'printf '+shlex.quote(digest+'  field.tar.gz\n')+' | sha256sum --check --status',
                'tar -xzf field.tar.gz',
                '/bin/bash '+shlex.quote(release+'/source/scripts/install_field_test.sh'),
                'ln -sfn '+shlex.quote(release+'/source')+' '+shlex.quote(REMOTE+'/source'),
                'echo "ROS 更新已安装，没有启动车轮。v5 固件应已支持 0.35/1.2；deploy 不刷固件。"',
            ]
            subprocess.run(['ssh', *options, host, '; '.join(commands)], check=True)
    else:
        # A terminal delivers Ctrl-C to the foreground run wrapper and its
        # cleanup trap. stop is also usable independently in another terminal.
        command = shlex.join(['/bin/bash', REMOTE+'/source/scripts/field_test.sh', args.action])
        if args.action in ('prepare', 'prepare-full'):
            command = f'DASE_SPEED_PROFILE={shlex.quote(args.speed_profile)} ' + command
        subprocess.run(['ssh', '-t', *options, host, command], check=True)


if __name__ == '__main__':
    main()
