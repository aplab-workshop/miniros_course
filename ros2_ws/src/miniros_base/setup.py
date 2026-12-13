from glob import glob

from setuptools import setup

package_name = 'miniros_base'

setup(
    name=package_name,
    version='0.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aplab',
    maintainer_email='aplab@miniros.local',
    description='Mini ROS Lab serial bridge to the ESP32 robot_controller',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = miniros_base.serial_bridge:main',
            'cmd_vel_mux = miniros_base.cmd_vel_mux:main',
        ],
    },
)
