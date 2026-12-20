import os
from glob import glob
from setuptools import setup

package_name = 'limo2_pallet_docking'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kj',
    maintainer_email='01fe23bar004@kletech.ac.in',
    description='limo2 shelf docking: AprilTag leg tags -> shelf target pose.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pallet_finder = limo2_pallet_docking.pallet_finder:main',
            'docking_pid = limo2_pallet_docking.docking_pid:main',
            'shelf_stage = limo2_pallet_docking.shelf_stage:main',
            'shelf_undock = limo2_pallet_docking.shelf_undock:main',
            'shelf_ops = limo2_pallet_docking.shelf_ops:main',
        ],
    },
)
