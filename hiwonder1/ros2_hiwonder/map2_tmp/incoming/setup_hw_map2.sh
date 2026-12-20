#!/bin/bash
# runs INSIDE the hiwonder container: builds /home/ros2_hiwonder/map2_tmp/hiwonder_navigation (temp Map 2 copy)
set -e
X=$1; Y=$2; YAW=$3
SRC=/home/ros2_hiwonder/install/hiwonder_navigation/share/hiwonder_navigation
T=/home/ros2_hiwonder/map2_tmp; C=$T/hiwonder_navigation
rm -rf $C; mkdir -p $C; cp -rL $SRC/. $C/
cp $T/incoming/momap_cleaned* $C/maps/
cd $C/launch
for f in *.py include/*.py; do
  sed -i -e "s|get_package_share_directory(\"hiwonder_navigation\")|\"$C\"|g" -e "s|get_package_share_directory('hiwonder_navigation')|'$C'|g" \
         -e "s|/home/ros2_hiwonder/install/hiwonder_navigation/share/hiwonder_navigation|$C|g" \
         -e "s|caarlab_hall_keepout.yaml|momap_cleaned_keepout.yaml|g" -e "s|caarlab_hall_edited.yaml|momap_cleaned.yaml|g" "$f"
done
python3 - "$C/config" "$X" "$Y" "$YAW" <<'PY'
import sys,os,re
d,x,y,yaw=sys.argv[1:]
for f in os.listdir(d):
    if not f.startswith('nav2_params'): continue
    p=os.path.join(d,f); L=open(p).read().split('\n'); i=next((k for k,l in enumerate(L) if l.strip()=='initial_pose:'),None)
    if i is None: continue
    for k in range(i+1,min(i+8,len(L))):
        for key,val in (('x',x),('y',y),('yaw',yaw)):
            m=re.match(rf'^(\s*){key}:\s*[-0-9.]+',L[k])
            if m: L[k]=f'{m.group(1)}{key}: {val}   # TEMP map2 dock'
    open(p,'w').write('\n'.join(L)); print('initial pose set in',f)
PY
echo "# TEMPORARY Map 2 (momap) copy of hiwonder_navigation share, 2026-12-13. Original package untouched." > $C/MAP2_README.txt
grep -rn "caarlab" $C/launch | grep -v "^.*#" | head -3 || true
grep -rn "momap_cleaned" $C/launch | head -4
grep -n "TEMP map2 dock" $C/config/nav2_params*.yaml
