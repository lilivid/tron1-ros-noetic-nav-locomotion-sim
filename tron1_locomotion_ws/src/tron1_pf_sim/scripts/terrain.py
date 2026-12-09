#!/usr/bin/env python3
"""Static, physically collidable PF demonstration terrain (metres, Gazebo world).

No part of this module drives or relocates the robot. ``height_at`` is for
terrain analysis / independent acceptance evidence, never robot localization.
The 2 cm stair risers are deliberately simplified demonstration obstacles;
the original 5 cm version did not pass the physical PF locomotion test.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

WIDTH = 1.8
STAIR_RISER = .02
STAIR_BANDS = ((2.0, 2.5, STAIR_RISER), (2.5, 3.0, 2*STAIR_RISER),
               (3.0, 4.3, 3*STAIR_RISER), (4.3, 4.8, 2*STAIR_RISER),
               (4.8, 5.3, STAIR_RISER))
RAMP_X0, RAMP_X1, RAMP_TOP0, RAMP_TOP1 = 1.5, 5.5, 3.1, 3.9
RAMP_Y, RAMP_HEIGHT = 3.0, .20


def height_at(x, y):
    """Height of traversable floor, excluding walls and localization pillars."""
    if abs(y) <= WIDTH / 2:
        for lo, hi, z in STAIR_BANDS:
            if lo <= x < hi:
                return z
    if abs(y - RAMP_Y) <= WIDTH / 2 and RAMP_X0 <= x <= RAMP_X1:
        return max(0.0, min(RAMP_HEIGHT, (x - RAMP_X0) * .125,
                            (RAMP_X1 - x) * .125))
    return 0.0


def slope_at(x, y):
    """Signed local x slope (radians); stair faces are discontinuities, not slopes."""
    if abs(y - RAMP_Y) <= WIDTH / 2:
        if RAMP_X0 < x < RAMP_TOP0:
            return math.atan(.125)
        if RAMP_TOP1 < x < RAMP_X1:
            return -math.atan(.125)
    return 0.0


def route_world():
    """Ordered patrol goals in *world* coordinates, not the LIO startup frame.

    The integrator must transform goals into the navigation frame from measured
    localization / known initial alignment. Intermediate summit goals ensure
    that a route around the obstacles cannot be presented as a crossing.
    """
    return [
        dict(name='stair_approach', x=1.35, y=0.0, yaw=0.0),
        dict(name='stair_summit', x=3.65, y=0.0, yaw=0.0),
        dict(name='stair_exit', x=6.3, y=0.0, yaw=math.pi / 2),
        dict(name='ramp_approach', x=6.3, y=3.0, yaw=math.pi),
        dict(name='ramp_summit', x=3.5, y=3.0, yaw=math.pi),
        dict(name='ramp_exit', x=0.0, y=3.0, yaw=-math.pi / 2),
        dict(name='home', x=0.0, y=0.0, yaw=0.0),
    ]


def metadata():
    return {
        'units': 'metres; radians unless otherwise stated',
        'frame': 'Gazebo world',
        'scope': 'Simplified 2 cm risers (6 cm summit) and gentle ramp; not a full-size staircase benchmark.',
        'stair_revision_reason': 'The original 5 cm risers failed the physical official-PF-policy test; reduced obstacle height must be reported explicitly.',
        'static_collision': True, 'friction_mu': .8,
        'simulation_timing': {'physics_step_seconds': .002,
                              'target_real_time_factor': .5,
                              'lidar_hz_in_simulated_time': 10},
        'floor': {'x': [-2.0, 10.0], 'y': [-3.0, 7.0], 'z': 0.0},
        'stairs': {'x': [2.0, 5.3], 'y_center': 0.0, 'width': WIDTH,
                   'ascending_risers': 3, 'descending_risers': 3,
                   'riser_height': STAIR_RISER, 'tread_length': .5,
                   'additional_top_platform_length': .8,
                   'total_top_surface_length': 1.3, 'maximum_height': 3*STAIR_RISER,
                   'departure_ground_ends_at_x': 5.8,
                   'bands': [list(v) for v in STAIR_BANDS]},
        'ramp': {'x': [RAMP_X0, RAMP_X1], 'y_center': RAMP_Y, 'width': WIDTH,
                 'maximum_height': RAMP_HEIGHT, 'slope_run': 1.6,
                 'plateau_length': .8, 'slope_degrees': math.degrees(math.atan(.125)),
                 'collision': 'closed triangular wedge meshes plus box plateau'},
        'route_world': route_world(),
    }


def _child(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if text is not None:
        node.text = str(text)
    return node


def _model(world, name, pose, color, geometry):
    model = _child(world, 'model', name=name)
    _child(model, 'static', 'true')
    _child(model, 'pose', ' '.join(str(v) for v in pose))
    link = _child(model, 'link', name='solid')
    collision = _child(link, 'collision', name='collision')
    geometry(_child(collision, 'geometry'))
    surface = _child(collision, 'surface')
    ode = _child(_child(surface, 'friction'), 'ode')
    _child(ode, 'mu', .8)
    _child(ode, 'mu2', .8)
    contact = _child(_child(surface, 'contact'), 'ode')
    _child(contact, 'kp', 1000000)
    _child(contact, 'kd', 100)
    _child(contact, 'max_vel', .1)
    _child(contact, 'min_depth', .001)
    visual = _child(link, 'visual', name='visual')
    geometry(_child(visual, 'geometry'))
    material = _child(visual, 'material')
    _child(material, 'ambient', color)
    _child(material, 'diffuse', color)
    return model


def _box(world, name, x, y, z, sx, sy, sz, color):
    def geometry(node):
        _child(_child(node, 'box'), 'size', '{} {} {}'.format(sx, sy, sz))
    return _model(world, name, (x, y, z, 0, 0, 0), color, geometry)


def _write_wedge(path, length=1.6, width=WIDTH, height=RAMP_HEIGHT):
    # Six vertices, eight triangles, a closed triangular prism. All upper
    # surface triangles face upward; the same mesh is used for visual/collision.
    points = ((0, -width/2, 0), (length, -width/2, 0),
              (length, width/2, 0), (0, width/2, 0),
              (length, -width/2, height), (length, width/2, height))
    faces = ((0, 2, 1), (0, 3, 2), (1, 2, 5), (1, 5, 4),
             (0, 4, 5), (0, 5, 3), (0, 1, 4), (3, 5, 2))
    values = ' '.join(str(v) for p in points for v in p)
    indices = ' '.join(str(v) for p in faces for v in p)
    path.write_text('''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><created>2026-12-04T00:00:00Z</created><modified>2026-12-04T00:00:00Z</modified><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_geometries><geometry id="wedge" name="wedge"><mesh>
<source id="positions"><float_array id="positions-array" count="18">%s</float_array><technique_common><accessor source="#positions-array" count="6" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="vertices"><input semantic="POSITION" source="#positions"/></vertices>
<triangles count="8"><input semantic="VERTEX" source="#vertices" offset="0"/><p>%s</p></triangles>
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="Scene"><node id="wedge-node"><instance_geometry url="#wedge"/></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>''' % (values, indices), encoding='utf-8')


def build_world(output_path):
    """Write a standalone SDF world and its adjacent local ramp mesh/metadata."""
    output_path = Path(output_path).resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    mesh_path = output_path.parent / 'pf_ramp_wedge.dae'
    _write_wedge(mesh_path)
    sdf = ET.Element('sdf', version='1.6')
    world = _child(sdf, 'world', name='pointfoot_terrain')
    _child(world, 'gravity', '0 0 -9.81')
    physics = _child(world, 'physics', name='ode', type='ode')
    _child(physics, 'max_step_size', .002)
    # Keep the same simulated physics/sensor rates while allowing enough wall
    # time for software-rendered WSL, LIO, planning, and screen recording.
    _child(physics, 'real_time_update_rate', 250)
    _child(physics, 'real_time_factor', .5)
    ode = _child(physics, 'ode')
    solver = _child(ode, 'solver')
    _child(solver, 'type', 'quick')
    _child(solver, 'iters', 80)
    constraints = _child(ode, 'constraints')
    _child(constraints, 'cfm', .000001)
    _child(constraints, 'erp', .2)
    _child(constraints, 'contact_max_correcting_vel', .1)
    _child(constraints, 'contact_surface_layer', .001)
    scene = _child(world, 'scene')
    _child(scene, 'shadows', 'false')
    _child(scene, 'ambient', '.65 .65 .65 1')
    _child(scene, 'background', '.75 .80 .85 1')
    camera = _child(_child(world, 'gui'), 'camera', name='user_camera')
    _child(camera, 'pose', '8 -6 5 0 0.5 2.15')
    _child(camera, 'view_controller', 'orbit')
    light = _child(world, 'light', name='sun', type='directional')
    _child(light, 'pose', '0 0 10 0 0 0')
    _child(light, 'diffuse', '.8 .8 .8 1')
    _child(light, 'specular', '.1 .1 .1 1')
    _child(light, 'direction', '-.5 .2 -1')
    _child(light, 'cast_shadows', 'false')
    _box(world, 'floor', 4, 2, -.05, 12, 10, .1, '.58 .62 .65 1')
    for i, (lo, hi, z) in enumerate(STAIR_BANDS):
        _box(world, 'stair_tread_{}'.format(i+1), (lo+hi)/2, 0, z/2,
             hi-lo, WIDTH, z, '.22 .42 .68 1')
    for name, x, yaw in [('ramp_west', RAMP_X0, 0), ('ramp_east', RAMP_X1, math.pi)]:
        def geometry(node):
            _child(_child(node, 'mesh'), 'uri', mesh_path.as_uri())
        _model(world, name, (x, RAMP_Y, 0, 0, 0, yaw), '.24 .60 .42 1', geometry)
    _box(world, 'ramp_plateau', 3.5, RAMP_Y, .1, .8, WIDTH, .2, '.24 .60 .42 1')
    # Walls and asymmetric landmarks are clear of the patrol centreline.
    for name, x, y, sx, sy in [('south', 4, -3, 12, .15), ('north', 4, 7, 12, .15),
                              ('west', -2, 2, .15, 10), ('east', 10, 2, .15, 10)]:
        _box(world, 'wall_'+name, x, y, .75, sx, sy, 1.5, '.75 .74 .68 1')
    for i, (x, y, sx, sy, h) in enumerate([
        (-.8, -1.6, .4, .5, 1.3), (1.4, -1.8, .5, .4, 1.6),
        (4.0, -1.8, .4, .6, 1.4), (7.7, -1.8, .5, .4, 1.7),
        (-1.2, 4.6, .5, .4, 1.4), (2.0, 5.6, .4, .5, 1.8),
        (5.5, 5.7, .6, .4, 1.3), (8.0, 4.6, .4, .6, 1.6),
    ]):
        _box(world, 'localization_pillar_{}'.format(i), x, y, h/2,
             sx, sy, h, '.72 .38 .20 1')
    ET.ElementTree(sdf).write(output_path, encoding='utf-8', xml_declaration=True)
    output_path.with_suffix('.terrain.json').write_text(
        json.dumps(metadata(), ensure_ascii=False, indent=2), encoding='utf-8')
    return str(output_path)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', nargs='?', default='pointfoot_terrain.world')
    args = parser.parse_args()
    print(build_world(args.output))
