set -e
cd /workspace/map2_tmp
cp -p navigation2_map2.yaml navigation2_map2.yaml.bak_pre_tune_20261214
python3 - <<'PY'
p='navigation2_map2.yaml'; L=open(p).read().split('\n')
sec=None; changed=[]
for i,l in enumerate(L):
    s=l.strip()
    if s in ('goal_checker:','general_goal_checker:','FollowPath:'): sec=s
    if sec=='goal_checker:' and s.startswith('yaw_goal_tolerance: 0.25'):
        L[i]=l.replace('0.25','0.6   # tune 2026-12-14 (was 0.25): less turning on the spot at every RMF node'); changed.append(i)
    if sec=='FollowPath:' and s.startswith('vx_min: -0.15'):
        L[i]=l.replace('-0.15','0.0   # tune 2026-12-14 (was -0.15): no reversing wiggle at nodes'); changed.append(i)
    if sec=='FollowPath:' and s.startswith('wz_std: 0.4'):
        L[i]=l.replace('0.4','0.3   # tune 2026-12-14 (was 0.4): less weaving on straight lanes'); changed.append(i)
assert len(changed)==3, changed
open(p,'w').write('\n'.join(L))
PY
python3 -c "import yaml;yaml.safe_load(open('navigation2_map2.yaml'));print('yaml OK')"
diff navigation2_map2.yaml.bak_pre_tune_20261214 navigation2_map2.yaml || true
