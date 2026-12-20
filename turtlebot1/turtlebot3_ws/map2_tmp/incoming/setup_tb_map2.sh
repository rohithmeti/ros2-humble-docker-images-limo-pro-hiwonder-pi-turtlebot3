set -e
T=/root/turtlebot3_ws/map2_tmp; cd $T
P=/root/turtlebot3_ws/install/turtlebot3_navigation2/share/turtlebot3_navigation2
cp -L $P/param/humble/turtlebot1.yaml turtlebot1_map2.yaml
cp incoming/momap_cleaned* .
python3 - <<'PY'
import re
p='turtlebot1_map2.yaml'; L=open(p).read().split('\n'); i=next(k for k,l in enumerate(L) if l.strip()=='initial_pose:')
for k in range(i+1,i+8):
    for key,val in (('x','-2.3035'),('y','0.6104'),('yaw','-1.99')):
        m=re.match(rf'^(\s*){key}:\s*[-0-9.]+',L[k])
        if m: L[k]=f'{m.group(1)}{key}: {val}   # TEMP map2 dock charger_5'
open(p,'w').write('\n'.join(L))
PY
cat > turtlebot1_navigation_map2.launch.py <<'PY'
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
PY
python3 -m py_compile turtlebot1_navigation_map2.launch.py && echo launch OK
grep -n "TEMP map2" turtlebot1_map2.yaml; ls
