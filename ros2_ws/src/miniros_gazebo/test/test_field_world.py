"""Field world generator: YAML -> boxes -> SDF (Task 2, M1 plan)."""
import copy
import math
import os
import xml.etree.ElementTree as ET

import pytest

from miniros_gazebo.field_world import boxes, load_field, world_sdf

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
YAML = os.path.join(PKG, 'config', 'field_aplab.yaml')
WORLD = os.path.join(PKG, 'worlds', 'aplab_field.sdf')
TEX = 'media/aplab_field.png'
EPS = 1e-6


@pytest.fixture
def field():
    return load_field(YAML)


def footprint(b):
    """Axis-aligned bounds (xmin, xmax, ymin, ymax) of a possibly rotated box."""
    _, cx, cy, sx, sy, _, yaw = b
    hx = abs(sx / 2 * math.cos(yaw)) + abs(sy / 2 * math.sin(yaw))
    hy = abs(sx / 2 * math.sin(yaw)) + abs(sy / 2 * math.cos(yaw))
    return cx - hx, cx + hx, cy - hy, cy + hy


def test_boxes_from_blocks(field):
    bs = [b for b in boxes(field) if not b[0].startswith('wall_')]
    assert len(bs) == 6
    ub = next(b for b in bs if b[0] == 'u_bottom')
    assert ub[0] == 'u_bottom'
    assert ub[1:] == pytest.approx((1.10, 0.705, 0.70, 0.37, 0.20, 0.0))


def test_zero_block_height_gives_no_blocks(field):
    f = copy.deepcopy(field)
    f['heights']['block'] = 0
    names = [b[0] for b in boxes(f)]
    assert not any(n in names for n in field['blocks'])
    assert any(n.startswith('wall_') for n in names)


def test_border_walls(field):
    walls = [b for b in boxes(field) if b[0].startswith('wall_')]
    n = field['border']['corner_segments']
    assert len(walls) == 4 + 4 * n
    bottom = next(b for b in walls if b[0] == 'wall_bottom')
    assert bottom[2] == pytest.approx(0.085)
    assert bottom[3] == pytest.approx(2.56)
    assert bottom[5] == pytest.approx(0.20)
    inset, t, r = 0.07, 0.03, 0.25
    sx, sy = 3.2, 2.8
    for b in walls:
        x0, x1, y0, y1 = footprint(b)
        assert x0 >= inset - 0.005 and x1 <= sx - inset + 0.005, b
        assert y0 >= inset - 0.005 and y1 <= sy - inset + 0.005, b
        m = inset + t + r      # inner driving rect must be clear of every wall piece
        clear = x1 <= m + EPS or x0 >= sx - m - EPS or y1 <= m + EPS or y0 >= sy - m - EPS
        assert clear, b


def test_zero_wall_height_gives_no_walls(field):
    f = copy.deepcopy(field)
    f['heights']['border_wall'] = 0
    assert not any(b[0].startswith('wall_') for b in boxes(f))


def test_spawn_inside_field_and_clear(field):
    s = field['spawn']
    assert 0 < s['x'] < field['field']['size_x'] and 0 < s['y'] < field['field']['size_y']
    for b in boxes(field):
        x0, x1, y0, y1 = footprint(b)
        dx = max(x0 - s['x'], 0, s['x'] - x1)
        dy = max(y0 - s['y'], 0, s['y'] - y1)
        assert math.hypot(dx, dy) > 0.15, b


def test_world_sdf_parses(field):
    root = ET.fromstring(world_sdf(field, TEX))
    w = root.find('world')
    assert w.get('name') == 'aplab_field'
    plugins = {p.get('name'): p for p in w.findall('plugin')}
    for sysname in ('Physics', 'UserCommands', 'SceneBroadcaster', 'Sensors', 'Imu'):
        assert 'gz::sim::systems::' + sysname in plugins
    assert plugins['gz::sim::systems::Sensors'].findtext('render_engine') == 'ogre2'
    ground = [m for m in w.findall('model')
              if m.find('.//visual/geometry/plane/size') is not None
              and m.find('.//visual/geometry/plane/size').text.split() == ['3.2', '2.8']]
    assert len(ground) == 1
    g = ground[0]
    assert [float(v) for v in g.findtext('pose').split()[:2]] == pytest.approx([1.6, 1.4])
    assert g.find('.//albedo_map').text == TEX
    names = {m.get('name') for m in w.findall('model')}
    assert {'u_bottom', 'wall_bottom'} <= names


def test_committed_world_is_up_to_date(field):
    with open(WORLD) as fh:
        assert fh.read() == world_sdf(field, TEX)
