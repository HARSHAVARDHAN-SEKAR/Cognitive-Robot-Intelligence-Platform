#!/usr/bin/env python3
"""Spawn a scripted Gazebo Harmonic walking actor in CRIP's campus.
The actor is a rendering/sensor target, not a physical collision body.
Run inside the running CRIP container after downloading the Fuel model.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

SOURCE = 'https://fuel.gazebosim.org/1.0/Mingfei/models/actor'
NAME = 'campus_pedestrian'

def make_sdf(mesh, y=2.2):
    root = ET.Element('sdf', version='1.9')
    actor = ET.SubElement(root, 'actor', name=NAME)
    ET.SubElement(actor, 'pose').text = '0 0 0 0 0 0'
    skin = ET.SubElement(actor, 'skin')
    ET.SubElement(skin, 'filename').text = str(mesh)
    ET.SubElement(skin, 'scale').text = '1.0'
    animation = ET.SubElement(actor, 'animation', name='walk')
    ET.SubElement(animation, 'filename').text = str(mesh)
    ET.SubElement(animation, 'scale').text = '1.0'
    ET.SubElement(animation, 'interpolate_x').text = 'true'
    script = ET.SubElement(actor, 'script')
    for tag, value in [('loop','true'), ('delay_start','0'), ('auto_start','true')]:
        ET.SubElement(script, tag).text = value
    trajectory = ET.SubElement(script, 'trajectory', id='0', type='walk', tension='1')
    # 3.6 m / 4.5 s = 0.8 m/s nominal; turn at each endpoint.
    for t, x, yaw in [(0,-0.5,0), (4.5,3.1,0), (5.5,3.1,3.14159265),
                      (10,-0.5,3.14159265), (11,-0.5,0)]:
        wp = ET.SubElement(trajectory, 'waypoint')
        ET.SubElement(wp,'time').text = str(t)
        ET.SubElement(wp,'pose').text = f'{x} {y} 1.0 0 0 {yaw}'
    ET.indent(root)
    return ET.tostring(root, encoding='utf-8', xml_declaration=True) + b'\n'

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mesh', type=Path, required=True)
    p.add_argument('--output', type=Path, default=Path('/tmp/crip_pedestrian.sdf'))
    p.add_argument('--generate-only', action='store_true')
    args = p.parse_args()
    mesh = args.mesh.resolve(strict=True)
    if not mesh.is_file() or mesh.suffix.lower() != '.dae':
        p.error('Provide the downloaded walk.dae file')
    if ET.parse(mesh).getroot().tag.split('}')[-1] != 'COLLADA':
        p.error('The supplied mesh is not a COLLADA document')
    args.output.write_bytes(make_sdf(mesh))
    print(f'Actor asset: {SOURCE}', flush=True)
    print(f'Mesh: {mesh}', flush=True)
    print(f'Mesh SHA256: {hashlib.sha256(mesh.read_bytes()).hexdigest()}', flush=True)
    print(f'SDF: {args.output}', flush=True)
    print('Route: (-0.5, 2.2) <-> (3.1, 2.2); nominal 0.8 m/s; 11 s loop', flush=True)
    if args.generate_only:
        return
    request = 'sdf_filename: ' + json.dumps(str(args.output.resolve())) + ' allow_renaming: false'
    result = subprocess.run(['gz','service','-s','/world/crip_world/create/blocking',
        '--reqtype','gz.msgs.EntityFactory','--reptype','gz.msgs.Boolean',
        '--timeout','5000','--req',request], text=True, capture_output=True, timeout=15)
    print(result.stdout, end='')
    if result.stderr:
        print(result.stderr, end='')
    if result.returncode or 'data: true' not in result.stdout:
        raise SystemExit('Spawn not confirmed. Inspect Gazebo logs; do not retry blindly.')
    print('Creation service acknowledged. Verify visible walking and LiDAR returns before testing.')

if __name__ == '__main__':
    main()
