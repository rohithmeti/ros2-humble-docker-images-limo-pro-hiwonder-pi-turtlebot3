# Projects one lidar scan into the map using AMCL pose + TF and reports how well it matches the map walls.
import rclpy, math, numpy as np, yaml, time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
import tf2_ros
NS='limo1'
m=yaml.safe_load(open('/workspace/map2_tmp/momap_cleaned.yaml')); raw=open('/workspace/map2_tmp/momap_cleaned.pgm','rb').read(); hdr=raw.split(maxsplit=4); W,H=int(hdr[1]),int(hdr[2]); img=np.frombuffer(hdr[4][-W*H:],dtype=np.uint8).reshape(H,W)
ox,oy=m['origin'][0],m['origin'][1]; res=m['resolution']
occ=img<100
dist=np.full((H,W),9.0)
for dr in range(-6,7):
    for dc in range(-6,7):
        sh=np.roll(np.roll(occ,dr,0),dc,1); dist=np.where(sh,np.minimum(dist,math.hypot(dr,dc)*res),dist)
class N(Node):
    def __init__(s):
        super().__init__('map2_scanmatch'); s.scan=None; s.pose=None
        s.create_subscription(LaserScan,f'/{NS}/scan',lambda m:setattr(s,'scan',m),QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT))
        s.create_subscription(PoseWithCovarianceStamped,f'/{NS}/amcl_pose',lambda m:setattr(s,'pose',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        s.buf=tf2_ros.Buffer(); s.tl=tf2_ros.TransformListener(s.buf,s)
rclpy.init(); n=N(); t0=time.time()
while time.time()-t0<15 and (n.scan is None or n.pose is None): rclpy.spin_once(n,timeout_sec=0.2)
for _ in range(10): rclpy.spin_once(n,timeout_sec=0.1)
p=n.pose.pose.pose; q=p.orientation; yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
c=n.pose.pose.covariance
print(f'AMCL pose x={p.position.x:.3f} y={p.position.y:.3f} yaw={math.degrees(yaw):.1f}deg  std x={math.sqrt(c[0]):.3f} y={math.sqrt(c[7]):.3f} yaw={math.degrees(math.sqrt(c[35])):.1f}deg')
sc=n.scan
T=None
for _ in range(30):
    rclpy.spin_once(n,timeout_sec=0.1)
    try: T=n.buf.lookup_transform('map',sc.header.frame_id,rclpy.time.Time()).transform; break
    except Exception as e: err=e
try:
    if T is None: raise err
    tx,ty=T.translation.x,T.translation.y; r=T.rotation; ty_=math.atan2(2*(r.w*r.z+r.x*r.y),1-2*(r.y*r.y+r.z*r.z))
    print(f'TF map->{sc.header.frame_id}: x={tx:.3f} y={ty:.3f} yaw={math.degrees(ty_):.1f}')
except Exception as e:
    print('TF lookup failed',e); tx,ty,ty_=p.position.x,p.position.y,yaw
d=[]
for i,rg in enumerate(sc.ranges):
    if not (sc.range_min<rg<min(sc.range_max,8.0)): continue
    a=sc.angle_min+i*sc.angle_increment+ty_
    x,y=tx+rg*math.cos(a),ty+rg*math.sin(a); cc=int((x-ox)/res); rr=int(H-1-(y-oy)/res)
    if 0<=cc<W and 0<=rr<H: d.append(dist[rr,cc])
d=np.array(d)
print(f'scan points {len(d)}: within 0.10 m of a map wall {100*(d<0.10).mean():.1f}%  within 0.20 m {100*(d<0.20).mean():.1f}%  median error {np.median(d):.3f} m')

pts=[(sc.angle_min+i*sc.angle_increment,rg) for i,rg in enumerate(sc.ranges) if sc.range_min<rg<min(sc.range_max,8.0)]
A=np.array([a for a,_ in pts]); R=np.array([r for _,r in pts])
def score(x0,y0,th):
    x=x0+R*np.cos(A+th); y=y0+R*np.sin(A+th); cc=((x-ox)/res).astype(int); rr=(H-1-(y-oy)/res).astype(int)
    ok=(cc>=0)&(cc<W)&(rr>=0)&(rr<H); dd=np.full(len(x),9.0); dd[ok]=dist[rr[ok],cc[ok]]; return (dd<0.10).mean(),np.median(dd)
best=(0,)
for th in np.radians(np.arange(-180,180,2.0)):
    for x0 in np.arange(tx-1.0,tx+1.01,0.1):
        for y0 in np.arange(ty-1.0,ty+1.01,0.1):
            f,_=score(x0,y0,ty_+th)
            if f>best[0]: best=(f,x0,y0,ty_+th)
f,x0,y0,th=best
for th2 in np.radians(np.arange(-1,1.01,0.25)):
  for x1 in np.arange(x0-0.05,x0+0.051,0.01):
    for y1 in np.arange(y0-0.05,y0+0.051,0.01):
        g,_=score(x1,y1,th+th2)
        if g>best[0]: best=(g,x1,y1,th+th2)
f,x0,y0,th=best; _,med=score(x0,y0,th)
print(f'BEST-FIT laser pose in map: x={x0:.3f} y={y0:.3f} yaw={math.degrees(th):.1f}deg -> {100*f:.1f}% points within 0.10 m, median {med:.3f} m')
print(f'offset from current AMCL laser pose: dx={x0-tx:+.3f} dy={y0-ty:+.3f} dyaw={math.degrees(th-ty_):+.1f}deg')
