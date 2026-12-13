"""Generate the APLab field world (SDF) from config/field_aplab.yaml.

World frame: origin at the bottom-left corner of the field, +x right, +y up, z up.
Everything placed here is static: the floor (a texture image or a plain colour),
the border wall (rounded corners approximated by straight boxes, or square corners
when corner_radius is 0), the blocks, and flat floor paint (grid lines, markers)
that the robot drives over and the LiDAR does not see.

    ros2 run miniros_gazebo make_field_world <field.yaml> <out.sdf>
"""
import math
import sys

import yaml

WORLD_NAME = 'aplab_field'     # default when the YAML has no name
WALL_RGB = (0.85, 0.85, 0.10)
BLOCK_RGB = (0.05, 0.40, 0.15)
FLOOR_RGB = (0.5, 0.5, 0.5)


def load_field(path):
    with open(path) as fh:
        return yaml.safe_load(fh)


def _walls(field):
    """Border wall pieces: 4 straight sides + corner_segments boxes per rounded corner."""
    sx, sy = field['field']['size_x'], field['field']['size_y']
    h = field['heights']['border_wall']
    b = field['border']
    inset, t, r, n = b['inset'], b['thickness'], b['corner_radius'], b['corner_segments']
    mid = inset + t / 2
    out = [
        ('wall_bottom', sx / 2, mid, sx - 2 * (inset + r), t, h, 0.0),
        ('wall_top', sx / 2, sy - mid, sx - 2 * (inset + r), t, h, 0.0),
        ('wall_left', mid, sy / 2, t, sy - 2 * (inset + r), h, 0.0),
        ('wall_right', sx - mid, sy / 2, t, sy - 2 * (inset + r), h, 0.0),
    ]
    if r <= 0 or n <= 0:              # square corners: the straight sides meet
        return out
    c = inset + r
    corners = [  # (name, arc centre, start angle)
        ('bl', c, c, math.pi),
        ('br', sx - c, c, 1.5 * math.pi),
        ('tr', sx - c, sy - c, 0.0),
        ('tl', c, sy - c, 0.5 * math.pi),
    ]
    step = (math.pi / 2) / n
    rc = r - t / 2                       # radius of the wall's centre line
    length = 2 * r * math.tan(step / 2)  # outer edges meet: no gap in the curve
    for name, ox, oy, a0 in corners:
        for i in range(n):
            th = a0 + (i + 0.5) * step
            yaw = math.atan2(math.sin(th + math.pi / 2), math.cos(th + math.pi / 2))
            out.append((f'wall_{name}_{i}', ox + rc * math.cos(th), oy + rc * math.sin(th),
                        length, t, h, yaw))
    return out


def boxes(field):
    """Static boxes as (name, cx, cy, sx, sy, height, yaw) in world metres/radians.

    A height of 0 in field['heights'] leaves that group out.
    """
    out = []
    if field['heights']['border_wall'] > 0:
        out += _walls(field)
    h = field['heights']['block']
    if h > 0:
        for name, (x0, x1, y0, y1) in field['blocks'].items():
            out.append((name, (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, h, 0.0))
    return out


def paint(field):
    """Flat floor paint (no collision) as (name, cx, cy, sx, sy, rgb)."""
    out = []
    g = field.get('grid')
    if g:
        sx, sy = field['field']['size_x'], field['field']['size_y']
        k = 1
        while k * g['step'] < sx - 1e-9:
            out.append((f'grid_x_{k}', k * g['step'], sy / 2, g['width'], sy, tuple(g['rgb'])))
            k += 1
        k = 1
        while k * g['step'] < sy - 1e-9:
            out.append((f'grid_y_{k}', sx / 2, k * g['step'], sx, g['width'], tuple(g['rgb'])))
            k += 1
    for name, m in (field.get('markers') or {}).items():
        x0, x1, y0, y1 = m['rect']
        out.append((f'marker_{name}', (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0,
                    tuple(m['rgb'])))
    return out


def _rgb(v):
    return ' '.join(_f(c) for c in v)


def _f(v):
    s = f'{v:.4f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def _box_model(b, colors):
    name, cx, cy, sx, sy, h, yaw = b
    rgb = _rgb(colors.get('wall', WALL_RGB) if name.startswith('wall_')
               else colors.get('block', BLOCK_RGB))
    size = f'{_f(sx)} {_f(sy)} {_f(h)}'
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{_f(cx)} {_f(cy)} {_f(h / 2)} 0 0 {_f(yaw)}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


def _paint_model(p):
    name, cx, cy, sx, sy, rgb = p
    z = 0.002 if name.startswith('marker_') else 0.001   # markers drawn over grid lines
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{_f(cx)} {_f(cy)} {_f(z)} 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{_f(sx)} {_f(sy)} 0.001</size></box></geometry>
          <material><ambient>{_rgb(rgb)} 1</ambient><diffuse>{_rgb(rgb)} 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


def _field_material(field, texture_uri):
    if texture_uri:
        return f"""<material>
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.1 0.1 0.1 1</specular>
            <pbr><metal><albedo_map>{texture_uri}</albedo_map><roughness>0.9</roughness><metalness>0</metalness></metal></pbr>
          </material>"""
    rgb = _rgb((field.get('colors') or {}).get('floor', FLOOR_RGB))
    return f"""<material>
            <ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse><specular>0.1 0.1 0.1 1</specular>
          </material>"""


def world_sdf(field, texture_uri=None):
    """World SDF text. texture_uri defaults to field['texture'] (none = plain floor)."""
    if texture_uri is None:
        texture_uri = field.get('texture')
    sx, sy = field['field']['size_x'], field['field']['size_y']
    colors = field.get('colors') or {}
    models = ''.join(_box_model(b, colors) for b in boxes(field))
    models += ''.join(_paint_model(p) for p in paint(field))
    return f"""<?xml version="1.0"?>
<!-- GENERATED by miniros_gazebo/field_world.py from config/field_aplab.yaml. Do not edit by hand. -->
<sdf version="1.9">
  <world name="{field.get('name', WORLD_NAME)}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene>
      <ambient>0.85 0.85 0.85 1</ambient>
      <background>0.75 0.80 0.85 1</background>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>{_f(sx / 2)} {_f(sy / 2)} 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>
    <model name="floor">
      <static>true</static>
      <pose>{_f(sx / 2)} {_f(sy / 2)} -0.002 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="field">
      <static>true</static>
      <pose>{_f(sx / 2)} {_f(sy / 2)} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{_f(sx)} {_f(sy)}</size></plane></geometry></collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{_f(sx)} {_f(sy)}</size></plane></geometry>
          {_field_material(field, texture_uri)}
        </visual>
      </link>
    </model>
{models}  </world>
</sdf>
"""


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 2:
        print('usage: make_field_world <field.yaml> <out.sdf>', file=sys.stderr)
        return 2
    sdf = world_sdf(load_field(args[0]))
    with open(args[1], 'w', newline='\n') as fh:
        fh.write(sdf)
    print(f'wrote {args[1]} ({len(boxes(load_field(args[0])))} boxes)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
