#!/usr/bin/env python3
"""Install an opt-in, independently designed CRIP industrial-campus scenario.
Run from the CRIP repository root on a separate development branch.
No external assets, no changes to the existing arena SDF or PGM.
"""
from pathlib import Path
import argparse
import ast
import math
import xml.etree.ElementTree as ET
from collections import deque

ROOT = Path.cwd()
B = Path('src/crip_bringup')
N = Path('src/crip_navigation')
D = Path('src/crip_dashboard/crip_dashboard/dashboard_node.py')
RES = 0.05
SIZE = 320
ORIGIN = -8.0
BUILDINGS = [('service_workshop', -3.5, 3.9, 2.4, 2.4),
             ('utility_building', 0.0, -5.7, 2.4, 2.4)]


def swap(s, old, new):
    if s.count(old) != 1:
        raise ValueError(f'Expected exactly one occurrence of {old!r}; found {s.count(old)}. No files written.')
    return s.replace(old, new, 1)


def el(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def geometry(parent, kind, sizes):
    shape = el(el(parent, 'geometry'), kind)
    if kind == 'box':
        el(shape, 'size', ' '.join(map(str, sizes)))
    elif kind == 'plane':
        el(shape, 'normal', '0 0 1'); el(shape, 'size', ' '.join(map(str, sizes)))
    else:
        raise ValueError(kind)


def visual(link, name, pose, sizes, color, kind='box'):
    v = el(link, 'visual', name=name)
    el(v, 'pose', ' '.join(map(str, pose)))
    geometry(v, kind, sizes)
    mat = el(v, 'material')
    el(mat, 'ambient', color); el(mat, 'diffuse', color)
    el(mat, 'specular', '0.06 0.06 0.06 1')
    return v


def model(world, name, pose):
    m = el(world, 'model', name=name); el(m, 'static', 'true')
    el(m, 'pose', ' '.join(map(str, pose)))
    return el(m, 'link', name='link')


def marking(link, name, x, y, sx, sy, color, yaw=0, z=0.012):
    visual(link, name, (x, y, z, 0, 0, yaw), (sx, sy), color, 'plane')


def make_world(path):
    root = ET.parse(path).getroot()
    world = root.find('world')
    if world is None or world.get('name') != 'crip_world':
        raise ValueError('Expected the CRIP world name, needed by existing bridge.')
    # Fail closed if this is not the 16 m validated arena.
    expected = {'wall_north': (0,8), 'wall_south': (0,-8),
                'wall_east': (8,0), 'wall_west': (-8,0),
                'charging_station': (6.5,6.5)}
    for name, xy in expected.items():
        m = world.find(f"model[@name='{name}']")
        if m is None or tuple(map(float,m.findtext('pose').split()[:2])) != xy:
            raise ValueError(f'Unexpected baseline geometry for {name}; expected {xy}.')
    # The original robot, bridge, landmarks, walls and static obstacles are unchanged.
    for actor in world.findall('actor'):
        world.remove(actor)  # deliberate: avoid missing mesh, isolate static scenarios
    ground = world.find("model[@name='ground_plane']/link/visual/material")
    if ground is None:
        raise ValueError('Expected baseline ground plane.')
    for name in ('ambient', 'diffuse'):
        ground.find(name).text = '0.28 0.38 0.22 1'
    scene = world.find('scene')
    if scene is None:
        scene = el(world, 'scene')
    el(scene, 'ambient', '0.65 0.65 0.65 1')
    el(scene, 'background', '0.68 0.78 0.88 1')
    # Road, painted shoulders and markings are visual planes, not raised colliders.
    road = model(world, 'campus_road_markings', (0,0,0,0,0,0))
    asphalt = '0.16 0.18 0.20 1'; concrete = '0.55 0.55 0.52 1'
    white = '0.92 0.92 0.84 1'; yellow = '0.94 0.72 0.12 1'
    marking(road,'main_road',0,0,15.7,3.2,asphalt,z=.004)
    marking(road,'north_spur',4.5,4.0,3.2,7.8,asphalt,z=.005)
    marking(road,'loading_yard',4.0,-5.0,6.8,4.5,concrete,z=.004)
    marking(road,'station_pad',6.3,6.3,2.7,2.7,concrete,z=.006)
    for i,x in enumerate(range(-7,8,2)):
        if abs(x-4.5)>1.7:
            marking(road,f'center_dash_{i}',x,0,.8,.06,white)
    for i,y in enumerate((2.3,3.8,5.3)):
        marking(road,f'spur_dash_{i}',4.5,y,.06,.65,white)
    for i,y in enumerate((-1.5,1.5)):
        marking(road,f'road_edge_{i}',-1.6,y,12.0,.07,white)
    for i,x in enumerate((1.0,1.35,1.7,2.05,2.4)):
        marking(road,f'crosswalk_{i}',x,0,.16,2.6,white,z=.013)
    for i,x in enumerate((2.6,4.0,5.4,6.8)):
        marking(road,f'loading_bay_{i}',x,-5.0,.06,3.3,yellow)
    # Goal marking is not a collider and not a perception ground truth label.
    for i,(dx,dy,sx,sy) in enumerate(((0,.35,.7,.045),(0,-.35,.7,.045),(.35,0,.045,.7),(-.35,0,.045,.7))):
        marking(road,f'approach_marker_{i}',5.2+dx,5.2+dy,sx,sy,yellow,z=.014)
    # Two genuine new building footprints. All facade details stay inside the
    # collision envelope, so the occupancy map represents their real geometry.
    for i,(name,x,y,sx,sy) in enumerate(BUILDINGS):
        h=2.3
        link=model(world,name,(x,y,h/2,0,0,0))
        c=el(link,'collision',name='building_collision'); geometry(c,'box',(sx,sy,h))
        visual(link,'facade',(0,0,0,0,0,0),(sx,sy,h),'0.65 0.67 0.65 1' if i==0 else '0.51 0.56 0.61 1')
        # Inset base model a few millimetres visually to avoid coplanar faces.
        link.find("visual[@name='facade']/geometry/box/size").text=f'{sx-.012} {sy-.012} {h-.012}'
        visual(link,'roof_trim',(0,0,h/2-.07,0,0,0),(sx,sy,.14),'0.24 0.28 0.31 1')
        visual(link,'loading_door',(0,-sy/2+.003,-.39,0,0,0),(1.05,.006,1.45),'0.28 0.32 0.35 1')
        for j,dx in enumerate((-.8,.8)):
            visual(link,f'window_{j}',(dx,-sy/2+.003,.48,0,0,0),(.38,.006,.42),'0.12 0.23 0.31 1')
        for j in range(7):
            visual(link,f'door_seam_{j}',(0,-sy/2+.002,-.98+.18*j,0,0,0),(1.04,.004,.014),'0.18 0.21 0.23 1')
    # Industrial styling of existing station and obstacles; no new collision shapes.
    station=world.find("model[@name='charging_station']/link")
    if station is None:
        raise ValueError('Missing charging station')
    visual(station,'charge_panel',(0,-.452,.04,0,0,0),(.5,.004,.24),'0.1 0.15 0.17 1')
    # The panel is 4 mm outside the collider; excluded from occupancy as decoration.
    for i,x in enumerate((-.14,0,.14)):
        visual(station,f'charge_light_{i}',(x,-.456,.09,0,0,0),(.06,.004,.055),'0.1 0.9 0.4 1')
    for name in ('wall_north','wall_south','wall_east','wall_west'):
        mat=world.find(f"model[@name='{name}']/link/visual/material")
        if mat is not None:
            for k in ('ambient','diffuse'): mat.find(k).text='0.45 0.47 0.46 1'
    ET.indent(root, space='  ')
    return root, world


def make_map(world):
    shapes=[]
    for m in world.findall('model'):
        mp=[float(v) for v in m.findtext('pose','0 0 0 0 0 0').split()]
        for link in m.findall('link'):
            if link.find('pose') is not None:
                raise ValueError('Unexpected link pose: '+m.get('name'))
            for c in link.findall('collision'):
                if c.find('pose') is not None:
                    raise ValueError('Unexpected collision pose: '+m.get('name'))
                g=c.find('geometry')
                if g.find('plane') is not None: continue
                if abs(mp[3])+abs(mp[4])>1e-8: raise ValueError('Tilted collider not supported')
                if g.find('box') is not None:
                    sx,sy,sz=map(float,g.findtext('box/size').split()); shapes.append(('box',mp[0],mp[1],mp[5],sx/2,sy/2))
                elif g.find('cylinder') is not None:
                    r=float(g.findtext('cylinder/radius')); shapes.append(('circle',mp[0],mp[1],0,r,r))
                else: raise ValueError('Unsupported collision geometry: '+m.get('name'))
    # Conservative cell-centre rasterization: pad by the half-cell diagonal.
    pad=RES/math.sqrt(2)
    def occupied(x,y,margin=0):
        for kind,cx,cy,a,hx,hy in shapes:
            dx=x-cx;dy=y-cy
            if kind=='circle':
                if math.hypot(dx,dy)<=hx+pad+margin: return True
            else:
                u=math.cos(a)*dx+math.sin(a)*dy;v=-math.sin(a)*dx+math.cos(a)*dy
                if abs(u)<=hx+pad+margin and abs(v)<=hy+pad+margin: return True
        return False
    data=bytearray()
    for row in range(SIZE):
        y=ORIGIN+(SIZE-row-.5)*RES
        for col in range(SIZE):
            x=ORIGIN+(col+.5)*RES
            data.append(0 if occupied(x,y) else 254)
    # Independent coarse connectivity sanity check with 0.55 m clearance.
    # This is geometric connectivity, NOT a Nav2 or collision-free runtime test.
    step=.2; n=80
    def cell(x,y): return (round((x-ORIGIN)/step-.5), round((y-ORIGIN)/step-.5))
    def free(c):
        i,j=c
        return 0<=i<n and 0<=j<n and not occupied(ORIGIN+(i+.5)*step,ORIGIN+(j+.5)*step,.55+step/math.sqrt(2))
    start=cell(0,0); goal=cell(5.2,5.2)
    if not free(start) or not free(goal): raise ValueError('Start or goal blocked in coarse clearance check')
    todo=deque([start]); seen={start}
    while todo:
        i,j=todo.popleft()
        for nxt in ((i+1,j),(i-1,j),(i,j+1),(i,j-1)):
            if nxt not in seen and free(nxt): seen.add(nxt);todo.append(nxt)
    if goal not in seen: raise ValueError('No connected start-to-goal corridor in geometry check')
    print(f'Geometry check: {len(shapes)} static colliders; origin and goal connected (coarse, conservative check).')
    return b'P5\n320 320\n255\n'+data


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--check',action='store_true',help='check inputs and generate in memory; no writes');args=ap.parse_args()
    sim=B/'launch/simulation.launch.py'; nav=N/'launch/nav2.launch.py'; mission=B/'launch/mission.launch.py'
    files={p:p.read_text() for p in (sim,nav,mission,D)}
    s=files[sim]
    s=swap(s,"world_file = os.path.join(bringup_pkg, 'worlds', 'crip_world.sdf')", "scenario = LaunchConfiguration('scenario')\n    world_file = PathJoinSubstitution([bringup_pkg, 'worlds', PythonExpression([\"'crip_campus.sdf' if '\", scenario, \"' == 'campus' else 'crip_world.sdf'\"])])")
    s=swap(s,"DeclareLaunchArgument('rviz', default_value='true'),", "DeclareLaunchArgument('scenario', default_value='arena', choices=['arena', 'campus']),\n        DeclareLaunchArgument('rviz', default_value='true'),")
    files[sim]=s
    s=files[nav]
    s=swap(s,'from launch.substitutions import LaunchConfiguration','from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression')
    s=swap(s,"map_file = os.path.join(nav_pkg, 'maps', 'crip_map.yaml')", "scenario = LaunchConfiguration('scenario')\n    map_file = PathJoinSubstitution([nav_pkg, 'maps', PythonExpression([\"'crip_campus.yaml' if '\", scenario, \"' == 'campus' else 'crip_map.yaml'\"])])")
    s=swap(s,"DeclareLaunchArgument('use_sim_time', default_value='true'),", "DeclareLaunchArgument('scenario', default_value='arena', choices=['arena', 'campus']),\n        DeclareLaunchArgument('use_sim_time', default_value='true'),")
    files[nav]=s
    s=files[mission]
    if "'arena_half': 7.9" not in s and '"arena_half": 7.9' not in s:
        raise ValueError('Validated arena_half=7.9 missing; preserve your mission-validation fixes first.')
    s=swap(s,"launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),", "launch_arguments={'rviz': LaunchConfiguration('rviz'),\n                          'scenario': LaunchConfiguration('scenario')}.items(),")
    s=swap(s,"'autostart': 'true',", "'autostart': 'true',\n            'scenario': LaunchConfiguration('scenario'),")
    s=swap(s,"parameters=[{'use_sim_time': True, 'port': 8088}]", "parameters=[{'use_sim_time': True, 'port': 8088,\n                                  'scenario': LaunchConfiguration('scenario')}]")
    s=swap(s,"DeclareLaunchArgument('rviz', default_value='true'),", "DeclareLaunchArgument('scenario', default_value='arena', choices=['arena', 'campus']),\n        DeclareLaunchArgument('rviz', default_value='true'),")
    files[mission]=s
    s=files[D]
    if 'brain/goal_pose' not in s: raise ValueError('Corrected dashboard not found; preserve mission-validation changes first.')
    s=swap(s,"        self.state.set_obstacles(WORLD_OBSTACLES)", "        self.declare_parameter('scenario', 'arena')\n        obstacles = list(WORLD_OBSTACLES)\n        if self.get_parameter('scenario').value == 'campus':\n            obstacles.extend([\n                {'x': -3.5, 'y': 3.9, 'r': 1.2, 'shape': 'box'},\n                {'x': 0.0, 'y': -5.7, 'r': 1.2, 'shape': 'box'},\n            ])\n        self.state.set_obstacles(obstacles)")
    files[D]=s
    root,world=make_world(B/'worlds/crip_world.sdf')
    pgm=make_map(world)
    extra={B/'worlds/crip_campus.sdf':ET.tostring(root, encoding='utf-8',xml_declaration=True)+b'\n',
           N/'maps/crip_campus.pgm':pgm,
           N/'maps/crip_campus.yaml':b'image: crip_campus.pgm\nmode: trinary\nresolution: 0.05\norigin: [-8.0, -8.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n',
           Path('docker-compose.campus.yml'):b'''# Opt-in campus scenario. Create the separate database before launch.\nservices:\n  crip:\n    environment:\n      LIBGL_ALWAYS_SOFTWARE: "1"\n      GALLIUM_DRIVER: "llvmpipe"\n      QT_X11_NO_MITSHM: "1"\n      QT_QPA_PLATFORM: "xcb"\n      GZ_IP: "127.0.0.1"\n      CRIP_PG_DSN: "postgresql://crip:crip@127.0.0.1:5432/crip_campus"\n    command: ["ros2", "launch", "crip_bringup", "mission.launch.py", "scenario:=campus"]\n'''}
    for p,s in files.items(): ast.parse(s,filename=str(p))
    for p in extra:
        if p.exists(): raise ValueError(f'{p} already exists; refusing to overwrite.')
    if args.check:
        print('CHECK PASSED: no files written.');return
    for p,s in files.items(): p.write_text(s)
    for p,b in extra.items(): p.write_bytes(b)
    print('Campus scenario installed. Baseline SDF and map remain unchanged.')
    for p in (*files,*extra): print(p)

if __name__=='__main__': main()
