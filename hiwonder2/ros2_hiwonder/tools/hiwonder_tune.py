#!/usr/bin/env python3
"""hiwonder_tune.py apply|revert  - 2026-09-29 localization/reactivity tuning for the Hiwonders.
Edits the file each launch actually LOADS (install/, resolved) and keeps the src/ copy in sync.
Every touched file gets a one-time backup  <file>.bak_pre_tune_20260929 ; `revert` restores them."""
import os, re, shutil, sys, filecmp

WS = '/home/ros2_hiwonder'
TAG = '.bak_pre_tune_20260929'
NOTE = '  # tune 2026-09-29 (was {old})'

# (package, relative path) -> list of (regex on a full line, replacement value, expected min count)
# The regex captures (indent+key)(value)(rest-of-line); only the value is swapped.
def kv(key, old):  # match "   key: old   # comment"
    return re.compile(r'^(\s*' + re.escape(key) + r':\s*)(' + re.escape(old) + r')(\s*(#.*)?)$')

AMCL = [(kv('update_min_d', '0.05'), '0.10'), (kv('update_min_a', '0.05'), '0.10'),
        (kv('max_beams', '360'), '90'), (kv('min_particles', '500'), '300'), (kv('max_particles', '1500'), '1000')]
COSTMAP = [(kv('inflation_radius', '0.20'), '0.30'), (kv('cost_scaling_factor', '3.0'), '4.0')]
LOCAL_RATE = [(kv('update_frequency', '10.0'), '20.0')]   # local costmap only (global is 1.0)
MPPI = [(kv('controller_frequency', '10.0'), '20.0'), (kv('model_dt', '0.1'), '0.05'), (kv('time_steps', '30'), '40')]

FILES = {
    ('hiwonder_controller', 'config/ekf.yaml'): 'EKF',
    ('hiwonder_navigation', 'config/nav2_params.yaml'): AMCL + COSTMAP + LOCAL_RATE +
        [(kv('max_decel', '[-0.5, 0.0, -0.5]'), '[-1.0, 0.0, -0.5]')],
    ('hiwonder_navigation', 'config/nav2_params_mecanum.yaml'): AMCL + COSTMAP + LOCAL_RATE +
        [(kv('max_decel', '[-0.5, -0.5, 0.0]'), '[-1.0, -1.0, 0.0]')],
    ('hiwonder_navigation', 'config/nav2_controller_mppi.yaml'): MPPI +
        [(kv('batch_size', '2000'), '1000'), (kv('wz_std', '0.4'), '0.3')],
    ('hiwonder_navigation', 'config/nav2_controller_mppi_mecanum.yaml'): MPPI + [(kv('batch_size', '1500'), '1000')],
}

def src_path(pkg, rel):
    for root, dirs, _ in os.walk(WS + '/src'):
        if os.path.basename(root) == pkg and os.path.exists(os.path.join(root, 'package.xml')):
            return os.path.join(root, rel)

def targets(pkg, rel):
    inst = os.path.realpath(f'{WS}/install/{pkg}/share/{pkg}/{rel}')
    src = os.path.realpath(src_path(pkg, rel))
    out = [p for p in dict.fromkeys([inst, src]) if os.path.exists(p)]
    return out, inst, src

def edit_ekf(text):
    # odom0_config rows: [x y z | r p y | vx vy vz | vr vp vyaw | ax ay az]; drop wheel vyaw
    m = re.search(r'(odom0_config:\s*\[[^\]]*\])', text, re.S)
    block = m.group(1); vals = re.findall(r'true|false', block)
    if vals[11] != 'true': return text, 0
    rows = block.split('\n')
    # 4th row of the matrix holds vr, vp, vyaw
    rows[3] = re.sub(r'true(\s*,?\s*)$', r'false\1', rows[3].rstrip()) + '   # tune 2026-09-29: wheel yaw-rate dropped (mecanum slip + 0.70 fudge); IMU gyro only'
    return text.replace(block, '\n'.join(rows)), 1

def apply():
    for (pkg, rel), rules in FILES.items():
        paths, inst, src = targets(pkg, rel)
        if not paths: print(f'SKIP {pkg}/{rel}: not present'); continue
        same = len(paths) == 1 or filecmp.cmp(paths[0], paths[1], shallow=False)
        print(f'== {pkg}/{rel}  loaded={inst}' + ('' if len(paths) == 1 else f'  src={"identical" if same else "DIFFERENT"}'))
        for p in paths:
            if not os.path.exists(p + TAG): shutil.copy2(p, p + TAG)
            text = open(p).read()
            if rules == 'EKF':
                text, n = edit_ekf(text); print(f'   {os.path.basename(p)}: ekf wheel-vyaw off x{n}')
            else:
                lines = text.split('\n')
                for rx, new in rules:
                    n = 0
                    for i, l in enumerate(lines):
                        mm = rx.match(l)
                        if mm:
                            lines[i] = mm.group(1) + new + NOTE.format(old=mm.group(2)); n += 1
                    key = rx.pattern[5:].split(':')[0]   # pattern starts with ^(\s*
                    print(f'   {os.path.basename(p)}: {key} -> {new}  x{n}')
                text = '\n'.join(lines)
            open(p, 'w').write(text)

def revert():
    for (pkg, rel) in FILES:
        for p in targets(pkg, rel)[0]:
            if os.path.exists(p + TAG): shutil.copy2(p + TAG, p); print('restored', p)

{'apply': apply, 'revert': revert}[sys.argv[1]]()
