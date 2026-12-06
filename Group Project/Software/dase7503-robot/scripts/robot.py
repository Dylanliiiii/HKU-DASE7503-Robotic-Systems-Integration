#!/usr/bin/env python3
# Mac-side entry point. Transfers only a committed, CI-passed source snapshot.
import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

REPO = Path(__file__).resolve().parents[1]


def run(args, **kwargs):
    return subprocess.run(args, cwd=REPO, check=True, **kwargs)


def output(args):
    return run(args, capture_output=True, text=True).stdout.strip()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['deploy', 'status', 'logs', 'start', 'stop', 'rollback'])
    parser.add_argument('--ref', default='HEAD')
    parser.add_argument('--host', default='dase7503-pi')
    args = parser.parse_args()
    if args.host.startswith('-') or not re.fullmatch(r'[A-Za-z0-9_.@:-]+', args.host):
        parser.error('Invalid SSH host')
    ssh = ['ssh', '-o', 'BatchMode=yes', args.host]
    if args.action != 'deploy':
        command = 'python3 ~/.local/share/dase7503/current/source/scripts/device.py ' + args.action
        run(ssh + [command])
        return
    sha = output(['git', 'rev-parse', '--verify', '--end-of-options', args.ref + '^{commit}'])
    if not re.fullmatch('[0-9a-f]{40}', sha):
        raise SystemExit('Invalid commit')
    if output(['git', 'status', '--porcelain']):
        raise SystemExit('Commit or stash local changes before deploying')
    runs = json.loads(output(['gh', 'run', 'list', '--commit', sha, '--workflow', 'ci.yml',
                              '--event', 'push', '--json', 'status,conclusion,headSha', '--limit', '1']))
    if not runs or runs[0]['status'] != 'completed' or runs[0]['conclusion'] != 'success':
        raise SystemExit('The selected commit must pass the GitHub ROS checks first')
    with tempfile.TemporaryDirectory(prefix='dase7503-deploy-') as temp:
        archive = Path(temp) / (sha + '.tar')
        run(['git', 'archive', '--format=tar', '--output', str(archive), sha])
        run(ssh + ['mkdir -p ~/.cache/dase7503-deploy'])
        run(['scp', str(archive), args.host + ':~/.cache/dase7503-deploy/' + archive.name])
        bootstrap = r"""
import fcntl, pathlib, subprocess, sys, tarfile
sha=sys.argv[1]
root=pathlib.Path.home()/'.local/share/dase7503'
root.mkdir(parents=True,exist_ok=True)
with (root/'upload.lock').open('w') as lock:
    fcntl.flock(lock,fcntl.LOCK_EX)
    release=root/'releases'/sha
    source=release/'source'
    if not (release/'READY').exists():
        source.mkdir(parents=True,exist_ok=True)
        archive=pathlib.Path.home()/'.cache/dase7503-deploy'/(sha+'.tar')
        with tarfile.open(archive) as tar: tar.extractall(source,filter='data')
    subprocess.run(['python3',str(source/'scripts/device.py'),'install',sha],check=True)
"""
        run(ssh + ['python3 - ' + shlex.quote(sha)], input=bootstrap, text=True)
    print('Deployed and checked ' + sha)


if __name__ == '__main__':
    main()
