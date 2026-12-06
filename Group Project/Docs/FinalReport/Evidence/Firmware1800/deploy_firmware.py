"""Apply the navigation D-turn ceiling to the known stationary ESP32-S3.

Backs up the app partition, checks the installed image, and verifies readback.
Only ID, STATUS, STOP and PLAN are used; no movement or lift requests are sent.
"""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import select
import shutil
import struct
import subprocess
import sys
import termios
import time
import tty

ROOT = Path(__file__).resolve().parent
PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
TOOL = Path.home() / 'dase7503_tools/esptool-5.3.1/esptool-linux-aarch64/esptool'
DESTINATION = Path.home() / 'dase7503-keys-speed250/bridge.py'
OLD_SHA = 'b18976293d46fd784a914de96d8752b842b4a3a14a5bf25c17d9b3c6a0223fb9'
OLD_BYTES = 350112
OFFSET = 0x10000


def sha(data):
    return hashlib.sha256(data).hexdigest()


def status(commands=b'ID\nSTATUS\n'):
    """Observe without resetting or stopping an existing lift output."""
    fd = os.open(PORT, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
    exclusive = False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        tty.setraw(fd)
        settings = termios.tcgetattr(fd)
        settings[2] = ((settings[2] | termios.CLOCAL | termios.CREAD)
                       & ~(termios.CRTSCTS | termios.HUPCL))
        settings[4] = settings[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        termios.tcflush(fd, termios.TCIFLUSH)
        os.write(fd, commands)
        data = b''
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline:
            if select.select([fd], [], [], .1)[0]:
                data += os.read(fd, 8192)
        return list(dict.fromkeys(data.decode('ascii', 'replace').splitlines()[:-1]))
    finally:
        if exclusive:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        os.close(fd)


def stationary(rows):
    assert 'DASE7503-PI-KEYS-5 READY' in rows, 'Wrong board identity'
    states = [r for r in rows if r.startswith('STATE ')]
    lifts = [r for r in rows if r.startswith('LIFT STATE ')]
    assert states and lifts, 'Missing state feedback'
    for row in states:
        fields = dict(p.split('=', 1) for p in row.split() if '=' in p)
        assert fields['active'] == fields['fault'] == '0', row
        for name in ('cmd', 't', 'speed'):
            assert all(abs(float(v)) <= 2 for v in fields[name].split(',')), row
    lift = dict(p.split('=', 1) for p in lifts[-1].split() if '=' in p)
    assert lift['fault'] == '0' and lift['phase'] in ('idle', 'assumed', 'complete'), lift
    assert lift['estimate'] == 'down' or (lift['phase'] == 'idle' and lift['pulse_us'] == '0'), lift


def flash(label, *arguments):
    cmd = [str(TOOL), '--chip', 'esp32s3', '--port', PORT, '--baud', '460800', *map(str, arguments)]
    print(label, flush=True)
    result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, timeout=240)
    (ROOT / (label + '.log')).write_text(result.stdout)
    if result.returncode:
        raise RuntimeError(result.stdout[-2500:])
    return result.stdout


def main():
    image = ROOT / 'chassis_lift.ino.bin'
    expected = json.loads((ROOT / 'image.json').read_text())
    assert sha(image.read_bytes()) == expected['sha256'], 'New image checksum mismatch'
    assert image.read_bytes()[:1] == b'\xe9' and image.read_bytes()[12:14] == b'\x09\x00'
    compile((ROOT / 'bridge.py').read_text(), 'bridge.py', 'exec')
    for unit in ('dase7503-full-stack.service', 'dase7503-full-run.service', 'dase7503-field-stack.service', 'dase7503-field-run.service'):
        assert subprocess.run(['systemctl', '--user', 'is-active', '--quiet', unit]).returncode != 0, unit + ' is active'
    assert subprocess.run(['fuser', PORT], capture_output=True).returncode == 1, 'Serial port is in use'
    before_bridge_sha = sha(DESTINATION.read_bytes())
    before = status()
    (ROOT / 'before_status.json').write_text(json.dumps(before, indent=2) + '\n')
    stationary(before)
    assert not (ROOT / 'app0_before.bin').exists(), 'Do not overwrite a previous backup'
    output = flash('read_partitions', 'read-flash', '--no-progress', '0x8000', '0x1000', ROOT / 'partitions_before.bin')
    assert '74:4d:bd:3f:4d:a4' in output.lower(), 'Wrong ESP32 MAC'
    partitions = (ROOT / 'partitions_before.bin').read_bytes()
    app = [entry for entry in struct.iter_unpack('<HBBII16sI', partitions)
           if entry[0] == 0x50AA and entry[1] == 0 and entry[2] == 0x10 and entry[3] == OFFSET]
    assert len(app) == 1 and app[0][4] == 0x140000 and not app[0][6] & 1, 'Wrong app partition'
    flash('read_app0_backup', 'read-flash', '--no-progress', hex(OFFSET), hex(app[0][4]), ROOT / 'app0_before.bin')
    original = (ROOT / 'app0_before.bin').read_bytes()
    assert len(original) == app[0][4] and sha(original[:OLD_BYTES]) == OLD_SHA, 'Installed firmware differs from known navigation build'
    report = {'old_application_sha256': OLD_SHA, 'new_application_sha256': expected['sha256'],
              'backup_sha256': sha(original), 'app_offset': OFFSET, 'app_bytes': expected['bytes'],
              'before': before, 'movement_or_lift_requests_sent': False}
    (ROOT / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
    try:
        flash('write_application', 'write-flash', hex(OFFSET), image)
        flash('read_application', 'read-flash', '--no-progress', hex(OFFSET), str(expected['bytes']), ROOT / 'app0_after.bin')
        assert (ROOT / 'app0_after.bin').read_bytes() == image.read_bytes(), 'Application readback mismatch'
        flash('verify_partitions', 'read-flash', '--no-progress', '0x8000', '0x1000', ROOT / 'partitions_after.bin')
        assert (ROOT / 'partitions_after.bin').read_bytes() == partitions, 'Partition table changed'
        time.sleep(.5)
        result = subprocess.run([sys.executable, str(ROOT / 'bridge.py'), '--port', PORT, '--check'],
                                capture_output=True, text=True, timeout=40)
        (ROOT / 'static_check.log').write_text(result.stdout + result.stderr)
        assert result.returncode == 0 and 'CHECK PASS' in result.stdout, result.stdout + result.stderr
        after = status(b'ID\nSTATUS\nPLAN 0 0 1800\nPLAN 0 0 -1800\nPLAN 650 0 0\nPLAN 0 650 0\nPLAN 400 0 0\n')
        for command in ('0 0 1800', '0 0 -1800', '650 0 0', '0 650 0', '400 0 0'):
            assert any(row.startswith('PLAN ' + command + ' ->') for row in after), (command, after)
        stationary(after)
        report.update(readback_match=True, partitions_unchanged=True, static_check=result.stdout, after=after)
        assert sha(DESTINATION.read_bytes()) == before_bridge_sha, 'Teleop bridge changed during update'
        report['teleop_bridge_unchanged'] = True
        report['verified'] = True
    except BaseException:
        print('Verification failed: restoring original app partition', flush=True)
        flash('rollback_application', 'write-flash', hex(OFFSET), ROOT / 'app0_before.bin')
        flash('verify_rollback', 'read-flash', '--no-progress', hex(OFFSET), hex(app[0][4]), ROOT / 'rollback_readback.bin')
        assert (ROOT / 'rollback_readback.bin').read_bytes() == original, 'Rollback readback mismatch'
        report['rolled_back'] = True
        (ROOT / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
        raise
    (ROOT / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({k: report[k] for k in ('verified', 'readback_match', 'partitions_unchanged',
                                            'new_application_sha256', 'teleop_bridge_unchanged')}, indent=2))


if __name__ == '__main__':
    main()
