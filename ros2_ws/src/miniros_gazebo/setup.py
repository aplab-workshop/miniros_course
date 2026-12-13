from glob import glob

from setuptools import setup

package_name = 'miniros_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/worlds/media', glob('worlds/media/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='aplab',
    maintainer_email='aplab@miniros.local',
    description='Mini ROS Lab Gazebo Harmonic simulation: APLab field world and sim bringup',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'make_field_world = miniros_gazebo.field_world:main',
            'odom_relay = miniros_gazebo.odom_relay:main',
        ],
    },
)
