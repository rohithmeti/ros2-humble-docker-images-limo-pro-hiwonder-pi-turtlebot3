# TEMPORARY Map 2 (momap) wrapper, 2026-12-13: the normal turtlebot1_navigation.launch.py with the momap map,
# the momap keepout mask and a params copy whose AMCL initial pose is dock charger_5. Original files untouched.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
T = '/root/turtlebot3_ws/map2_tmp'
def generate_launch_description():
    pkg = get_package_share_directory('turtlebot3_navigation2')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'turtlebot1_navigation.launch.py')),
        launch_arguments={'map': f'{T}/momap_cleaned.yaml', 'keepout_mask': f'{T}/momap_cleaned_keepout.yaml',
                          'params_file': f'{T}/turtlebot1_map2.yaml'}.items())])
