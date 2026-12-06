"""Back up the affected v2/v3 application sectors, then update only the verified S3 app partition.

Run on the Pi from this staging directory. No nonzero V commands are sent.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import time
import zipfile

from bridge import Board, IDENTITY, check, find_port

KNOWN_APPLICATIONS = {
    'DASE7503-PI-KEYS-2 READY': (346640, '8f9dd6ce54a3c1b93b227fdb8ce17dfeb4d618d9d83f0dab7ca08f2b3d51e13a'),
    'DASE7503-PI-KEYS-3 READY': (346352, 'd97760c45d1df56a71540576a1f392a96717091800b8fb9e6b8aa65ab509d51d'),
}
TOOL_SHA = '3158e1c78f3e80ad0389c1d925b69736e1955a60b3cadf932e6d0d74d731b448'
OFFSET = 0x10000


def sha(data):
    return hashlib.sha256(data).hexdigest()


def idle(board):
    board.send('STOP')
    board.send('STATUS')
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        for row in board.lines(.1):
            if not row.startswith('STATE '):
                continue
            fields = dict(part.split('=', 1) for part in row.split()[1:])
            if (int(fields['mv']) >= 6500 and fields['active'] == '0'
                    and fields['fault'] == '0' and fields['s1'] == '0'
                    and all(abs(float(v)) <= 2 for name in ('cmd', 't', 'speed')
                            for v in fields[name].split(','))):
                print(row, flush=True)
                return row
    raise RuntimeError('Healthy idle state not confirmed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True)
    parser.add_argument('--sha256', required=True, help='Expected SHA256 of the staged v4 application')
    parser.add_argument('--espflash-archive', type=Path, required=True)
    parser.add_argument('--port', help='Explicit device path if CP210x discovery is ambiguous')
    options = parser.parse_args()
    image_path = options.image.resolve()
    image = image_path.read_bytes()
    expected = options.sha256.lower()
    if sha(image) != expected or image[:1] != b'\xe9' or image[12:14] != b'\x09\x00':
        raise ValueError('Unexpected new application image')
    if IDENTITY.encode() not in image:
        raise ValueError('Application identity missing')
    archive = options.espflash_archive
    if sha(archive.read_bytes()) != TOOL_SHA:
        raise ValueError('Unexpected flash tool')
    backup = Path.home() / 'dase7503-backups' / ('speed250_' + time.strftime('%Y%m%d_%H%M%S'))
    backup.mkdir(parents=True, mode=0o700)
    tool = backup / 'espflash'
    with zipfile.ZipFile(archive) as package:
        tool.write_bytes(package.read('espflash'))
    tool.chmod(0o700)
    port = options.port or find_port()
    board = Board(port, (*KNOWN_APPLICATIONS, IDENTITY))
    try:
        if board.identity == IDENTITY:
            check(board)
            print('Board is already v4; no flash write needed.', flush=True)
            return
        old_id = board.identity
        old_length, old_sha = KNOWN_APPLICATIONS[old_id]
        before = idle(board)
    finally:
        board.close()
    env = dict(os.environ, CI='true', NO_COLOR='1')

    def flash(action, *args):
        subprocess.run([str(tool), action, '--port', port, '--chip', 'esp32s3',
                        '--baud', '460800', *map(str, args)], env=env,
                       check=True, timeout=240)

    print('Backup directory:', backup, flush=True)
    table_path = backup / 'partitions.bin'
    flash('read-flash', '0x8000', '0x1000', table_path)
    table = table_path.read_bytes()
    restore_size = ((max(len(image), old_length) + 4095) // 4096) * 4096
    entries = struct.iter_unpack('<HBBII16sI', table)
    if not any(magic == 0x50AA and kind == 0 and subtype == 0x10 and offset == OFFSET
               and restore_size <= size and not flags & 1
               for magic, kind, subtype, offset, size, label, flags in entries):
        raise ValueError('Unexpected application partition')
    # Restore every sector that the new image can touch, including padding.
    restore = backup / 'rollback_app_sectors.bin'
    flash('read-flash', hex(OFFSET), restore_size, restore)
    previous = restore.read_bytes()
    if len(previous) != restore_size or sha(previous[:old_length]) != old_sha:
        raise ValueError('Installed firmware differs from the known image for the reported identity; update stopped')
    metadata = {'old_id': old_id, 'new_id': IDENTITY, 'old_app_sha256': old_sha,
                'new_app_sha256': expected, 'partition_table_sha256': sha(table),
                'restore_sha256': sha(previous), 'app_offset': OFFSET,
                'new_app_bytes': len(image), 'before': before}
    (backup / 'manifest.json').write_text(json.dumps(metadata, indent=2) + '\n')
    try:
        flash('write-bin', hex(OFFSET), image_path)
        readback = backup / 'speed250_readback.bin'
        flash('read-flash', hex(OFFSET), str(len(image)), readback)
        if readback.read_bytes() != image:
            raise IOError('Application readback mismatch')
        time.sleep(.5)
        board = Board(port)
        try:
            check(board)
            metadata['after'] = idle(board)
        finally:
            board.close()
    except BaseException:
        print('UPDATE FAILED: restoring original application sectors', flush=True)
        flash('write-bin', hex(OFFSET), restore)
        rollback_readback = backup / 'rollback_readback.bin'
        flash('read-flash', hex(OFFSET), str(restore_size), rollback_readback)
        if rollback_readback.read_bytes() != restore.read_bytes():
            raise RuntimeError('Rollback readback failed; keep teleop disabled')
        board = Board(port, (old_id,))
        try:
            idle(board)
        finally:
            board.close()
        raise
    metadata['verified'] = True
    (backup / 'manifest.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print('SPEED250 UPDATE VERIFIED; no nonzero V commands sent', flush=True)


if __name__ == '__main__':
    main()
