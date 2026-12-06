#!/usr/bin/env python3
"""Prepare a private, relocatable copy of the verified Gazebo demonstration.

Only asset paths and the Gazebo transport partition change. Planning, speed,
geometry, QR simulation and lift behavior remain the verified baseline.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
OLD_FIELD = '/home/dase7503/DASE7503/gamefield'
OLD_NAVIGATION = 'navigation_front_qr_adaptive_20261119'
PARTITION = 'dase7503_final_navigation'

# Gazebo consumes the literal gz:expressed_in extension when resolving wheel
# friction directions. ElementTree's default ns0 prefix loses that behavior.
ET.register_namespace('gz', 'http://gazebosim.org/schema')


def prepare(output_parent=None):
    manifest = json.loads((ROOT / 'baseline_sha256.json').read_text(encoding='utf-8'))
    for name, expected in manifest.items():
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != expected:
            raise RuntimeError(f'Baseline changed: {name}. Review and update its manifest first.')
    output_parent = Path(output_parent) if output_parent is not None else ROOT / 'runs'
    output_parent.mkdir(parents=True, exist_ok=True)
    destination = Path(tempfile.mkdtemp(prefix='trial_', dir=output_parent)).resolve()
    runtime = destination / 'gamefield'
    shutil.copytree(ROOT / 'gamefield', runtime)
    nav = runtime / 'mecanum/navigation'

    def local_asset(uri):
        prefix = 'file://' + OLD_FIELD + '/'
        if not uri.startswith(prefix):
            raise RuntimeError(f'Unexpected asset URI: {uri}')
        relative = uri[len(prefix):].replace(OLD_NAVIGATION, 'navigation')
        target = (runtime / relative).resolve()
        if not target.is_relative_to(runtime) or not target.is_file():
            raise RuntimeError(f'Missing or external asset: {relative}')
        return target.as_uri()

    for name in ('mission_world_audit.sdf', 'mission_robot.urdf'):
        tree = ET.parse(nav / name)
        for node in tree.findall('.//uri'):
            node.text = local_asset(node.text)
        for node in tree.findall('.//mesh'):
            if 'filename' in node.attrib:
                node.set('filename', local_asset(node.attrib['filename']))
        tree.write(nav / name, encoding='utf-8', xml_declaration=True)

    for path in nav.iterdir():
        if path.suffix not in ('.py', '.sh', '.yaml'):
            continue
        original = path.read_text(encoding='utf-8')
        updated = original.replace(OLD_FIELD, runtime.as_posix())
        updated = updated.replace(OLD_NAVIGATION, 'navigation')
        updated = updated.replace('dase7503_field', PARTITION)
        if updated != original:
            path.write_text(updated, encoding='utf-8', newline='\n')
    return runtime


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-parent', type=Path, help='Parent for a new trial directory; never overwrites an existing trial')
    args = parser.parse_args()
    print(prepare(args.output_parent))
