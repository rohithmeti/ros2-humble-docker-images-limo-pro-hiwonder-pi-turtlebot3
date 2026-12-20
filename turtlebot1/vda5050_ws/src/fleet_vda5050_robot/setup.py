from glob import glob
from setuptools import find_packages, setup

package_name = 'fleet_vda5050_robot'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml']),
                ('share/' + package_name + '/config', glob('config/*.yaml')),
                ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
                ('share/' + package_name + '/sounds', glob('sounds/*.wav'))],
    install_requires=['setuptools'], zip_safe=True, maintainer='user',
    maintainer_email='01fe23bar004@kletech.ac.in', description='VDA 5050 robot side', license='Apache-2.0',
    entry_points={'console_scripts': [
        'robot = fleet_vda5050_robot.robot_node:main',
        'fake_stack = fleet_vda5050_robot.tools.fake_stack:main',
        'obstacle_buzzer = fleet_vda5050_robot.obstacle_buzzer:main',
    ]},
)
