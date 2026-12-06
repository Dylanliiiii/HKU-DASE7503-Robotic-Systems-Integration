#!/usr/bin/env python3
# Runs as the normal robot user. No elevated privileges are needed for releases.
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess

ROOT = Path.home() / '.local/share/dase7503'
UNIT = 'dase7503-robot.service'
UNIT_PATH = Path.home() / '.config/systemd/user' / UNIT


def run(args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)


def link_target(path):
    return path.resolve() if path.is_symlink() else None


def switch_link(path, target):
    temporary = path.with_name(path.name + '.new')
    temporary.unlink(missing_ok=True)
    temporary.symlink_to(target)
    temporary.replace(path)


def health(target):
    source = target / 'source'
    command = ('source /opt/ros/jazzy/setup.bash; source '
               + shlex.quote(str(source / 'ros_ws/install/setup.bash'))
               + '; export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; python3 '
               + shlex.quote(str(source / 'scripts/healthcheck.py')))
    run(['bash', '-c', command], timeout=35)
    run(['systemctl', '--user', 'is-active', '--quiet', UNIT])


def configure_service(target):
    UNIT_PATH.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(target / 'source/scripts' / UNIT, UNIT_PATH)
    run(['systemctl', '--user', 'daemon-reload'])
    run(['systemctl', '--user', 'enable', UNIT])


def activate(target):
    if not (target / 'READY').is_file():
        raise RuntimeError('Release has not passed build and tests')
    previous = link_target(ROOT / 'current')
    switch_link(ROOT / 'current', target)
    try:
        configure_service(target)
        run(['systemctl', '--user', 'restart', UNIT])
        health(target)
    except Exception:
        if previous:
            switch_link(ROOT / 'current', previous)
            configure_service(previous)
            run(['systemctl', '--user', 'restart', UNIT])
            health(previous)
            print('Previous release restored after failed deployment', flush=True)
        else:
            subprocess.run(['systemctl', '--user', 'stop', UNIT], check=False)
            (ROOT / 'current').unlink(missing_ok=True)
        raise
    if previous and previous != target:
        switch_link(ROOT / 'previous', previous)
    print('Active release: ' + target.name, flush=True)


def install(sha):
    if not re.fullmatch('[0-9a-f]{40}', sha):
        raise ValueError('Expected a full commit SHA')
    release = ROOT / 'releases' / sha
    source = release / 'source'
    if not (release / 'READY').exists():
        with (release / 'build.log').open('w') as log:
            result = subprocess.run(['bash', str(source / 'scripts/check.sh')],
                                    stdout=log, stderr=subprocess.STDOUT)
        if result.returncode:
            print((release / 'build.log').read_text()[-12000:])
            raise RuntimeError('Build or tests failed; current release was not changed')
        (release / 'READY').write_text(sha + '\n')
    activate(release)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['install', 'rollback', 'status', 'logs', 'start', 'stop'])
    parser.add_argument('sha', nargs='?')
    args = parser.parse_args()
    ROOT.mkdir(parents=True, exist_ok=True)
    with (ROOT / 'deploy.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.action == 'install':
            if not args.sha:
                parser.error('install requires a commit SHA')
            install(args.sha)
        elif args.action == 'rollback':
            previous = link_target(ROOT / 'previous')
            if not previous:
                raise SystemExit('No previous successful release is available')
            activate(previous)
        elif args.action == 'status':
            print(json.dumps({key: str(link_target(ROOT / key)) for key in ['current', 'previous']}, indent=2))
            run(['systemctl', '--user', 'status', '--no-pager', UNIT])
        elif args.action == 'logs':
            run(['journalctl', '--user', '-u', UNIT, '-n', '60', '--no-pager'])
        elif args.action == 'start':
            current = link_target(ROOT / 'current')
            if not current:
                raise SystemExit('No deployed release')
            activate(current)
        else:
            run(['systemctl', '--user', 'stop', UNIT])


if __name__ == '__main__':
    main()
