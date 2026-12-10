#!/usr/bin/env python3
"""Insert only the experimental campus world plugin, preserving all other bytes."""
from pathlib import Path
import argparse
import re
import xml.etree.ElementTree as ET

p = argparse.ArgumentParser()
p.add_argument('--check', action='store_true')
a = p.parse_args()
world = Path('src/crip_bringup/worlds/crip_campus.sdf')
source = world.read_text()
root = ET.fromstring(source)
world_el = root.find('world')
if world_el is None or world_el.get('name') != 'crip_world':
    raise SystemExit('Unexpected campus world; no changes made')
name = 'crip::ActorPosePublisher'
existing = [x for x in world_el.findall('plugin') if x.get('name') == name]
if existing:
    if len(existing) != 1 or existing[0].get('filename') != 'libcrip_actor_pose_publisher.so':
        raise SystemExit('Conflicting plugin configuration')
    print('Plugin already enabled; no changes made')
    raise SystemExit(0)
match = list(re.finditer(r'<world\s+name=[\"\']crip_world[\"\']\s*>', source))
if len(match) != 1:
    raise SystemExit('Unexpected world tag; no changes made')
block = '\n    <!-- Simulator-only actor ground truth; not a navigation input. -->\n    <plugin filename="libcrip_actor_pose_publisher.so" name="crip::ActorPosePublisher"/>\n'
i = match[0].end()
updated = source[:i] + block + source[i:]
ET.fromstring(updated)
if not a.check:
    world.write_text(updated)
print('PASS: campus plugin insertion ' + ('dry run' if a.check else 'applied'))
