"""Field world generator: YAML -> boxes -> SDF (Task 2, M1 plan)."""
import copy
import glob
import math
import os
import xml.etree.ElementTree as ET
from collections import deque

import pytest

from miniros_gazebo.field_world import boxes, load_field, world_sdf

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
YAML = os.path.join(PKG, 'config', 'field_aplab.yaml')
WORLD = os.path.join(PKG, 'worlds', 'aplab_field.sdf')
TEX = 'media/aplab_field.png'
EPS = 1e-6
ALL_YAML = sorted(glob.glob(os.path.join(PKG, 'config', 'field_*.yaml')))
PRACTICE = os.path.join(PKG, 'config', 'field_practice.yaml')
MAZE = os.path.join(PKG, 'config', 'field_maze.yaml')
ROBOT_RADIUS = 0.12   # half of the 0.21 m wheel-to-wheel width, plus a little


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
    assert ub[1:] == pytest.approx((1.165, 0.79, 0.65, 0.30, 0.20, 0.0))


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
    assert bottom[2] == pytest.approx(0.065)
    assert bottom[3] == pytest.approx(2.80)
    assert bottom[5] == pytest.approx(0.20)
    inset, t, r = 0.05, 0.03, 0.25
    sx, sy = 3.4, 3.0
    for b in walls:
        x0, x1, y0, y1 = footprint(b)
        assert x0 >= inset - 0.005 and x1 <= sx - inset + 0.005, b
        assert y0 >= inset - 0.005 and y1 <= sy - inset + 0.005, b
        m = inset + t + r      # inner driving rect must be clear of every wall piece
        clear = x1 <= m + EPS or x0 >= sx - m - EPS or y1 <= m + EPS or y0 >= sy - m - EPS
        assert clear, b


def test_aplab_corridors_wide_enough(field):
    # the robot needs ~0.39 m to turn in place (tail 0.16 m behind base_link): every corridor
    # between the border's inner side and the blocks, and between blocks, is at least 0.55 m
    b = field['blocks']
    inner = field['border']['inset'] + field['border']['thickness']
    sx, sy = field['field']['size_x'], field['field']['size_y']
    xs = [b['top_left'][0] - inner, b['top_right'][0] - b['top_left'][1], sx - inner - b['top_right'][1],
          b['u_left'][0] - inner, b['bottom_right'][0] - b['u_right'][1], sx - inner - b['bottom_right'][1]]
    ys = [b['u_left'][2] - inner, b['top_left'][2] - b['u_left'][3], sy - inner - b['top_left'][3],
          b['bottom_right'][2] - inner, b['top_right'][2] - b['bottom_right'][3], sy - inner - b['top_right'][3]]
    assert min(xs + ys) >= 0.55 - EPS, (xs, ys)


def test_zero_wall_height_gives_no_walls(field):
    f = copy.deepcopy(field)
    f['heights']['border_wall'] = 0
    assert not any(b[0].startswith('wall_') for b in boxes(f))


@pytest.mark.parametrize('path', ALL_YAML, ids=os.path.basename)
def test_spawn_inside_field_and_clear(path):
    field = load_field(path)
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
              and m.find('.//visual/geometry/plane/size').text.split() == ['3.4', '3']]
    assert len(ground) == 1
    g = ground[0]
    assert [float(v) for v in g.findtext('pose').split()[:2]] == pytest.approx([1.7, 1.5])
    assert g.find('.//albedo_map').text == TEX
    names = {m.get('name') for m in w.findall('model')}
    assert {'u_bottom', 'wall_bottom'} <= names


def test_three_worlds_exist():
    names = {load_field(p)['name'] for p in ALL_YAML}
    assert names == {'aplab_field', 'practice_arena', 'maze'}


@pytest.mark.parametrize('path', ALL_YAML, ids=os.path.basename)
def test_committed_world_is_up_to_date(path):
    field = load_field(path)
    with open(os.path.join(PKG, 'worlds', field['name'] + '.sdf')) as fh:
        assert fh.read() == world_sdf(field)


def test_aplab_texture_from_yaml(field):
    assert world_sdf(field) == world_sdf(field, TEX)


def test_world_name_from_yaml():
    w = ET.fromstring(world_sdf(load_field(PRACTICE))).find('world')
    assert w.get('name') == 'practice_arena'


def test_square_corners_give_four_walls():
    f = load_field(PRACTICE)
    walls = [b for b in boxes(f) if b[0].startswith('wall_')]
    assert len(walls) == 4
    bottom = next(b for b in walls if b[0] == 'wall_bottom')
    assert bottom[1:4] == pytest.approx((1.0, 0.015, 2.0))


def _models(sdf):
    return {m.get('name'): m for m in ET.fromstring(sdf).find('world').findall('model')}


def test_plain_floor_without_texture():
    f = load_field(PRACTICE)
    sdf = world_sdf(f)
    assert 'albedo_map' not in sdf
    floor = _models(sdf)['field'].find('.//visual/material/diffuse').text.split()
    assert [float(v) for v in floor[:3]] == pytest.approx(f['colors']['floor'])


def test_blocks_use_yaml_colors():
    f = load_field(PRACTICE)
    m = _models(world_sdf(f))['box_center']
    rgb = [float(v) for v in m.find('.//visual/material/diffuse').text.split()[:3]]
    assert rgb == pytest.approx(f['colors']['block'])


def test_markers_and_grid_are_visual_only():
    models = _models(world_sdf(load_field(PRACTICE)))
    paint = [n for n in models if n.startswith(('marker_', 'grid_'))]
    assert 'marker_start' in paint
    assert len([n for n in paint if n.startswith('grid_')]) == 6   # 0.5, 1.0, 1.5 on x and y
    for n in paint:
        assert models[n].find('.//collision') is None, n
        assert models[n].find('.//visual') is not None, n


def _free(field, x, y):
    for b in boxes(field):
        x0, x1, y0, y1 = footprint(b)
        dx = max(x0 - x, 0, x - x1)
        dy = max(y0 - y, 0, y - y1)
        if math.hypot(dx, dy) < ROBOT_RADIUS:
            return False
    return True


def test_maze_solvable_for_robot():
    """A disc of the robot's half-width can travel from the spawn to the goal marker."""
    f = load_field(MAZE)
    res = 0.02
    nx, ny = int(f['field']['size_x'] / res), int(f['field']['size_y'] / res)
    free = [[_free(f, (i + 0.5) * res, (j + 0.5) * res) for j in range(ny)] for i in range(nx)]
    s = f['spawn']
    g0, g1, h0, h1 = f['markers']['goal']['rect']
    start = (int(s['x'] / res), int(s['y'] / res))
    goal = (int((g0 + g1) / 2 / res), int((h0 + h1) / 2 / res))
    assert free[start[0]][start[1]] and free[goal[0]][goal[1]]
    seen, todo = {start}, deque([start])
    while todo:
        i, j = todo.popleft()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < nx and 0 <= b < ny and free[a][b] and (a, b) not in seen:
                seen.add((a, b))
                todo.append((a, b))
    assert goal in seen


def test_maze_goal_not_reachable_in_a_straight_line():
    """It must be a maze: the straight line spawn -> goal hits a wall."""
    f = load_field(MAZE)
    s = f['spawn']
    g0, g1, h0, h1 = f['markers']['goal']['rect']
    gx, gy = (g0 + g1) / 2, (h0 + h1) / 2
    pts = [(s['x'] + (gx - s['x']) * k / 100, s['y'] + (gy - s['y']) * k / 100) for k in range(101)]
    assert not all(_free(f, x, y) for x, y in pts)
