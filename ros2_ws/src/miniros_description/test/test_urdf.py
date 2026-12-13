"""URDF checks: the real robot gets no <gazebo> tags; sim:=true adds gz plugins
whose values match the real robot's topic contract (spec section 4.2)."""
import math
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

XACRO = os.path.join(os.path.dirname(__file__), '..', 'urdf', 'miniros.urdf.xacro')


def robot(sim):
    xml = xacro.process_file(XACRO, mappings={'sim': 'true' if sim else 'false'}).toxml()
    return ET.fromstring(xml)


def text(elem, path):
    found = elem.find(path)
    assert found is not None, f'missing <{path}>'
    return found.text.strip()


def sensor(root, sensor_type):
    found = [(g.get('reference'), s) for g in root.findall('gazebo')
             for s in g.findall('sensor') if s.get('type') == sensor_type]
    assert len(found) == 1, f'expected one {sensor_type} sensor, got {len(found)}'
    return found[0]


def test_real_has_no_gazebo_tags():
    assert robot(sim=False).findall('gazebo') == []


def test_links_have_inertial_when_sim():
    root = robot(sim=True)
    for link in root.findall('link'):
        if link.find('collision') is None:
            continue
        mass = link.find('inertial/mass')
        assert mass is not None, f'{link.get("name")} has collision but no inertial'
        assert float(mass.get('value')) > 0


def test_camera_frames():
    root = robot(sim=True)
    names = {link.get('name') for link in root.findall('link')}
    assert {'camera_link', 'camera_optical_link'} <= names
    joint = [j for j in root.findall('joint') if j.find('child').get('link') == 'camera_optical_link'][0]
    assert joint.find('parent').get('link') == 'camera_link'
    rpy = [float(v) for v in joint.find('origin').get('rpy').split()]
    assert rpy == pytest.approx([-math.pi / 2, 0.0, -math.pi / 2])


def test_diff_drive_params():
    root = robot(sim=True)
    plugins = [p for g in root.findall('gazebo') for p in g.findall('plugin')
               if p.get('filename') == 'gz-sim-diff-drive-system']
    assert len(plugins) == 1
    p = plugins[0]
    assert float(text(p, 'wheel_separation')) == pytest.approx(0.183)
    assert float(text(p, 'wheel_radius')) == pytest.approx(0.0425)
    assert float(text(p, 'max_linear_velocity')) == pytest.approx(0.20)
    assert float(text(p, 'min_linear_velocity')) == pytest.approx(-0.20)
    assert float(text(p, 'max_angular_velocity')) == pytest.approx(1.0)
    assert float(text(p, 'min_angular_velocity')) == pytest.approx(-1.0)
    assert text(p, 'odom_topic') == '/sim/odom'
    assert text(p, 'tf_topic') == '/sim/tf_unused'
    assert text(p, 'frame_id') == 'odom'
    assert text(p, 'child_frame_id') == 'base_link'
    assert text(p, 'topic') == '/cmd_vel'
    assert text(p, 'left_joint') == 'left_wheel_joint'
    assert text(p, 'right_joint') == 'right_wheel_joint'


def test_joint_state_publisher():
    root = robot(sim=True)
    plugins = [p for g in root.findall('gazebo') for p in g.findall('plugin')
               if p.get('filename') == 'gz-sim-joint-state-publisher-system']
    assert len(plugins) == 1
    joints = {j.text.strip() for j in plugins[0].findall('joint_name')}
    assert joints == {'left_wheel_joint', 'right_wheel_joint'}
    # real robot publishes /joint_states at 50 Hz; default would be every physics step (~1 kHz)
    assert plugins[0].findtext('update_rate').strip() == '50'
    # same gz topic in every world, so one bridge.yaml fits all worlds
    assert plugins[0].findtext('topic').strip() == '/joint_states'


def test_lidar_matches_real():
    ref, s = sensor(robot(sim=True), 'gpu_lidar')
    assert ref == 'laser_link'
    assert text(s, 'gz_frame_id') == 'laser_link'
    assert text(s, 'topic') == '/scan'
    assert float(text(s, 'update_rate')) == pytest.approx(5)
    h = s.find('lidar/scan/horizontal')
    assert int(text(h, 'samples')) == 360
    assert float(text(h, 'min_angle')) == pytest.approx(0.0)
    assert float(text(h, 'max_angle')) == pytest.approx(2 * math.pi * 359 / 360, abs=1e-4)
    assert float(text(s, 'lidar/range/min')) == pytest.approx(0.15)
    assert float(text(s, 'lidar/range/max')) == pytest.approx(6.0)


def test_imu():
    ref, s = sensor(robot(sim=True), 'imu')
    assert ref == 'imu_link'
    assert float(text(s, 'update_rate')) == pytest.approx(100)
    assert text(s, 'topic') == '/imu/data_raw'
    assert text(s, 'gz_frame_id') == 'imu_link'


def test_camera_sensor():
    _, s = sensor(robot(sim=True), 'camera')
    assert int(text(s, 'camera/image/width')) == 640
    assert int(text(s, 'camera/image/height')) == 480
    assert float(text(s, 'update_rate')) == pytest.approx(15)
    assert text(s, 'topic') == '/camera/image_raw'
    assert text(s, 'gz_frame_id') == 'camera_optical_link'


def test_caster_has_frictionless_collision():
    root = robot(sim=True)
    caster = [link for link in root.findall('link') if link.get('name') == 'caster_link'][0]
    assert caster.find('collision/geometry/sphere') is not None
    g = [g for g in root.findall('gazebo') if g.get('reference') == 'caster_link'][0]
    assert float(text(g, 'mu1')) == 0.0
    assert float(text(g, 'mu2')) == 0.0


def test_wheel_collision_is_sphere():
    # A cylinder touching the floor gets contacts at its edges in gz physics, making the
    # effective track ~ separation - width (robot turned 1.2x faster than commanded).
    # A sphere of the wheel radius touches at one point on the wheel's centre plane.
    root = robot(sim=True)
    for side in ('left', 'right'):
        link = next(l for l in root.findall('link') if l.get('name') == f'{side}_wheel_link')
        sphere = link.find('collision/geometry/sphere')
        assert sphere is not None, side
        assert float(sphere.get('radius')) == 0.0425
        assert link.find('visual/geometry/mesh') is not None   # CAD tyre mesh


# ---- CAD meshes and sensor poses (draft/Model_miniROS, measured by the user 2026-12-13) ----
MESH_DIR = os.path.join(os.path.dirname(__file__), '..', 'meshes')


def _link(root, name):
    return next(l for l in root.findall('link') if l.get('name') == name)


def _mesh_files(link):
    return [v.find('geometry/mesh').get('filename') for v in link.findall('visual')
            if v.find('geometry/mesh') is not None]


@pytest.mark.parametrize('sim', [False, True])
def test_body_uses_cad_meshes(sim):
    meshes = _mesh_files(_link(robot(sim), 'base_link'))
    assert len(meshes) == 8
    for uri in meshes:
        assert uri.startswith('package://miniros_description/meshes/'), uri
        assert os.path.isfile(os.path.join(MESH_DIR, os.path.basename(uri))), uri


def test_wheels_use_cad_meshes():
    root = robot(sim=False)
    for side in ('left', 'right'):
        meshes = _mesh_files(_link(root, f'{side}_wheel_link'))
        assert sorted(os.path.basename(m) for m in meshes) == ['wheel_hub_blue.stl', 'wheel_rubber.stl']


def _joint_xyz(root, name):
    j = next(j for j in root.findall('joint') if j.get('name') == name)
    return [float(v) for v in j.find('origin').get('xyz').split()]


@pytest.mark.parametrize('joint, xyz', [
    ('laser_joint', (-0.050, 0.0, 0.0774)),
    ('camera_joint', (0.048, 0.0, 0.0254)),
    ('imu_joint', (-0.050, 0.0, -0.016)),
])
def test_sensor_poses_from_cad(joint, xyz):
    assert _joint_xyz(robot(sim=False), joint) == pytest.approx(xyz, abs=1e-4)


def test_no_placeholder_visuals_inside_the_mesh():
    # LiDAR, camera, IMU board and ball caster are already part of the CAD body mesh
    root = robot(sim=False)
    for name in ('laser_link', 'camera_link', 'imu_link', 'caster_link'):
        assert _link(root, name).find('visual') is None, name


def test_wheel_axis_matches_cad():
    root = robot(sim=False)
    for side in ('left', 'right'):
        j = next(j for j in root.findall('joint') if j.get('name') == f'{side}_wheel_joint')
        assert j.find('axis').get('xyz').split() == ['0', '1', '0']
        assert j.find('origin').get('rpy', '0 0 0').split() == ['0', '0', '0']
