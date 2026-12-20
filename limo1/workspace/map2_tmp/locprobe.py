# 60 s read-only probe on limo1: AMCL jumps, map->odom correction, odom vs cmd, scan rate, goal activity.
import rclpy, math, time, collections
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import tf2_ros
NS='limo1'; DUR=float(__import__('sys').argv[1]) if len(__import__('sys').argv)>1 else 60
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
rclpy.init(); n=rclpy.create_node('loc_probe')
be=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
A=[];O=[];C=[];S=[]
n.create_subscription(PoseWithCovarianceStamped,f'/{NS}/amcl_pose',lambda m:A.append((time.time(),m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation),m.pose.covariance[0],m.pose.covariance[7],m.pose.covariance[35])),QoSProfile(depth=10))
n.create_subscription(Odometry,f'/{NS}/odom',lambda m:O.append((time.time(),m.twist.twist.linear.x,m.twist.twist.angular.z,m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation))),be)
for t in ('cmd_vel','cmd_vel_nav','cmd_vel_smoothed'):
    n.create_subscription(Twist,f'/{NS}/{t}',(lambda tt:(lambda m:C.append((time.time(),tt,m.linear.x,m.angular.z))))(t),10)
n.create_subscription(LaserScan,f'/{NS}/scan',lambda m:S.append(time.time()),be)
buf=tf2_ros.Buffer(); tl=tf2_ros.TransformListener(buf,n)
MO=[]; t0=time.time(); last=0
while time.time()-t0<DUR:
    rclpy.spin_once(n,timeout_sec=0.05)
    if time.time()-last>0.2:
        last=time.time()
        for f in ('odom','limo1/odom','limo1_odom'):
            try:
                tr=buf.lookup_transform('map',f,rclpy.time.Time()).transform
                MO.append((time.time(),tr.translation.x,tr.translation.y,yaw(tr.rotation)));break
            except Exception: pass
print(f'--- {DUR:.0f}s  amcl msgs {len(A)}  odom {len(O)}  scan {len(S)/DUR:.1f} Hz  cmd topics', dict(collections.Counter(c[1] for c in C)))
if O:
    v=[abs(o[1]) for o in O]; w=[abs(o[2]) for o in O]
    print(f'odom: moving {100*sum(x>0.03 for x in v)/len(v):.0f}% of time, |v| max {max(v):.2f}, |w| mean {sum(w)/len(w):.2f} max {max(w):.2f} rad/s')
    # wz sign flips while moving = weaving
    flips=0; prev=0
    for o in O:
        if abs(o[1])>0.05 and abs(o[2])>0.08:
            sg=1 if o[2]>0 else -1
            if prev and sg!=prev: flips+=1
            prev=sg
    print(f'odom angular-velocity sign flips while driving: {flips} ({flips/DUR*60:.0f}/min)')
for tt in ('cmd_vel_nav','cmd_vel','cmd_vel_smoothed'):
    cs=[c for c in C if c[1]==tt]
    if cs:
        fl=0;prev=0
        for c in cs:
            if abs(c[3])>0.08:
                sg=1 if c[3]>0 else -1
                if prev and sg!=prev: fl+=1
                prev=sg
        print(f'{tt}: {len(cs)/DUR:.1f} Hz, |wz| max {max(abs(c[3]) for c in cs):.2f}, wz sign flips {fl} ({fl/DUR*60:.0f}/min), vx min {min(c[2] for c in cs):.2f}')
if A:
    print('amcl std (last): x %.3f y %.3f yaw %.1f deg'%(math.sqrt(A[-1][4]),math.sqrt(A[-1][5]),math.degrees(math.sqrt(A[-1][6]))))
if len(MO)>2:
    j=[(math.hypot(b[1]-a[1],b[2]-a[2]),abs(math.degrees(math.atan2(math.sin(b[3]-a[3]),math.cos(b[3]-a[3]))))) for a,b in zip(MO,MO[1:])]
    big=[x for x in j if x[0]>0.05 or x[1]>2]
    print(f'map->odom correction: {len(MO)} samples, steps >5cm or >2deg: {len(big)}, max step {max(x[0] for x in j):.3f} m / {max(x[1] for x in j):.1f} deg, total drift x {MO[-1][1]-MO[0][1]:+.2f} y {MO[-1][2]-MO[0][2]:+.2f} yaw {math.degrees(MO[-1][3]-MO[0][3]):+.1f}')
else: print('no map->odom TF found')
