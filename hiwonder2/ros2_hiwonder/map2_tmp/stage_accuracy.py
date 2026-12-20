#!/usr/bin/env python3
# Builds /home/ros2_hiwonder/map2_tmp/accuracy_staged/ for THIS robot: edited copies of the Map 2 nav files.
# Nothing running is touched. apply.sh copies them in (with a backup), revert.sh restores.
import os, re, sys, shutil, yaml, py_compile
robot = sys.argv[1]
C = '/home/ros2_hiwonder/map2_tmp/hiwonder_navigation'
T = '/home/ros2_hiwonder/map2_tmp/accuracy_staged'
shutil.rmtree(T, ignore_errors=True); os.makedirs(T + '/config'); os.makedirs(T + '/launch')
changes = []

def edit(rel, rules):
    src = f'{C}/{rel}'; dst = f'{T}/{rel}'
    s = open(os.path.realpath(src)).read()
    for key, new, why in rules:
        pat = re.compile(rf'^(\s*{re.escape(key)}:\s*)([-0-9.\[\], ]+?)(\s*(#.*)?)$', re.M)
        hits = pat.findall(s)
        if not hits:
            raise SystemExit(f'{rel}: key {key} not found')
        old = sorted({h[1].strip() for h in hits})
        s = pat.sub(lambda m: f'{m.group(1)}{new}   # ACCURACY 2026-12-14 (was {m.group(2).strip()}): {why}', s)
        changes.append(f'{rel}: {key} {",".join(old)} -> {new}  ({len(hits)}x)')
    open(dst, 'w').write(s)
    if dst.endswith('.yaml'):
        yaml.safe_load(open(dst))

amcl = [('alpha1', '0.08', 'smooth new floor, less slip'), ('alpha2', '0.08', 'smooth floor'),
        ('alpha3', '0.08', 'smooth floor'), ('alpha4', '0.08', 'smooth floor'), ('alpha5', '0.05', 'smooth floor'),
        ('update_min_d', '0.05', 'filter update every 5 cm'), ('update_min_a', '0.05', 'filter update every 3 deg')]
if robot == 'hiwonder1':
    edit('config/nav2_controller_mppi.yaml', [
        ('yaw_goal_tolerance', '0.6', 'RMF node yaw: no spin-in-place at every node'),
        ('vx_min', '0.0', 'no reversing wiggle (diff drive, RMF not reversible)')])
else:
    L = 'launch/navigation_mecanum.launch.py'
    s = open(f'{C}/{L}').read()
    a = '("cmd_vel_smoothed", "cmd_vel")'
    assert s.count(a) == 1
    s = s.replace(a, '("cmd_vel_smoothed", "cmd_vel_hold_in")')
    s = s.replace('from nav2_common.launch import ReplaceString',
                  'from nav2_common.launch import ReplaceString\nfrom launch.actions import ExecuteProcess as _HHExec')
    b = '''    group = GroupAction([
        stdout_linebuf_envvar,
        nav2_container_node,
        delayed_load_actions,
    ])'''
    assert s.count(b) == 1
    s = s.replace(b, '''    # ACCURACY 2026-12-14: yaw hold for the heading lock (smoother output -> + wz correction -> cmd_vel)
    heading_hold = _HHExec(cmd=["python3", "/home/ros2_hiwonder/map2_tmp/heading_hold.py", "--ns", ns, "--lock-deg", "-19.5"],
                           output="screen", name="heading_hold")
    group = GroupAction([
        stdout_linebuf_envvar,
        nav2_container_node,
        delayed_load_actions,
        heading_hold,
    ])''')
    open(f'{T}/{L}', 'w').write(s); py_compile.compile(f'{T}/{L}', doraise=True)
    changes.append(f'{L}: smoother output cmd_vel -> cmd_vel_hold_in; + heading_hold.py (lock -19.5 deg, kp 1.0, |wz|<=0.3, only while driving)')
open(T + '/CHANGES.txt', 'w').write('\n'.join(changes) + '\n')
print('\n'.join(changes))
