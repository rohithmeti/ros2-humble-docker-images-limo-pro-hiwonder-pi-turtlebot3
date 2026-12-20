# Read-only recorder: writes a CSV of pose (TF map->base), odom twist, smoothed cmd, global plan + goal events.
import rclpy, math, time, sys, json
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from action_msgs.msg import GoalStatusArray
import tf2_ros
DUR=float(sys.argv[1]); OUT=sys.argv[2]; NS=sys.argv[3]
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
rclpy.init(); n=rclpy.create_node('drive_logger')
st={'v':0,'w':0,'cv':0,'cw':0,'plan':None,'goal':None}
cnt={'odom':0,'ekf':0,'amcl':0,'scan':0,'cmd':0,'cmdnav':0}
be=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
def od(m): st['v']=m.twist.twist.linear.x; st['w']=m.twist.twist.angular.z; cnt['odom']+=1
n.create_subscription(Odometry,f'/{NS}/odom',od,be)
def cm(m): st['cv']=m.linear.x; st['cw']=m.angular.z; cnt['cmd']+=1
n.create_subscription(Twist,f'/{NS}/cmd_vel',cm,10)
def pl(m): st['plan']=[(p.pose.position.x,p.pose.position.y) for p in m.poses[::5]]
n.create_subscription(Path,f'/{NS}/plan',pl,10)
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
n.create_subscription(Odometry,f'/{NS}/odometry/filtered',lambda m:cnt.__setitem__('ekf',cnt['ekf']+1),be)
n.create_subscription(PoseWithCovarianceStamped,f'/{NS}/amcl_pose',lambda m:cnt.__setitem__('amcl',cnt['amcl']+1),10)
n.create_subscription(LaserScan,f'/{NS}/scan',lambda m:cnt.__setitem__('scan',cnt['scan']+1),be)
n.create_subscription(Twist,f'/{NS}/cmd_vel_nav',lambda m:cnt.__setitem__('cmdnav',cnt['cmdnav']+1),10)
f=open(OUT,'w'); lastc=time.time()
buf=tf2_ros.Buffer(); tl=tf2_ros.TransformListener(buf,n)
def gs(m):
    act=[s for s in m.status_list if s.status in (1,2)]
    f.write(json.dumps({'t':time.time(),'goals_active':len(act)})+'\n')
n.create_subscription(GoalStatusArray,f'/{NS}/navigate_to_pose/_action/status',gs,10)
t0=time.time(); last=0; lastplan=None
while time.time()-t0<DUR:
    rclpy.spin_once(n,timeout_sec=0.02)
    if time.time()-last>=0.1:
        last=time.time()
        tr=None
        for fr in (f'{NS}_base_footprint',f'{NS}_base_link'):
            try: tr=buf.lookup_transform('map',fr,rclpy.time.Time()).transform; break
            except Exception: pass
        if tr is None: continue
        rec={'t':last,'x':round(tr.translation.x,3),'y':round(tr.translation.y,3),'th':round(yaw(tr.rotation),4),'v':round(st['v'],3),'w':round(st['w'],3),'cv':round(st['cv'],3),'cw':round(st['cw'],3)}
        if st['plan'] is not lastplan and st['plan']: rec['plan']=st['plan']; lastplan=st['plan']
        if last-lastc>=1.0:
            rec['rates']=dict(cnt); [cnt.__setitem__(k,0) for k in cnt]; lastc=last
        f.write(json.dumps(rec)+'\n'); f.flush()
f.close()
