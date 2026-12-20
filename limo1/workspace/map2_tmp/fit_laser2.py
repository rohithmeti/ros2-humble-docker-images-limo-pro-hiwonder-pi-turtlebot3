# Fits the small lidar's mount (x, y, yaw in limo1_base_link) by matching its scan to the map at limo1's TF pose.
import rclpy, math, time, numpy as np, yaml
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
import tf2_ros
m=yaml.safe_load(open('/workspace/map2_tmp/momap_cleaned.yaml')); raw=open('/workspace/map2_tmp/momap_cleaned.pgm','rb').read()
hdr=raw.split(maxsplit=4); W,H=int(hdr[1]),int(hdr[2]); img=np.frombuffer(hdr[4][-W*H:],dtype=np.uint8).reshape(H,W)
ox,oy=m['origin'][:2]; res=m['resolution']; occ=img<100
dist=np.full((H,W),9.0)
for dr in range(-6,7):
    for dc in range(-6,7):
        sh=np.roll(np.roll(occ,dr,0),dc,1); dist=np.where(sh,np.minimum(dist,math.hypot(dr,dc)*res),dist)
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
rclpy.init(); n=rclpy.create_node('fit_laser2'); scans=[]
n.create_subscription(LaserScan,'/limo1/scan_tmini_probe',scans.append,QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT))
buf=tf2_ros.Buffer(); tl=tf2_ros.TransformListener(buf,n); t0=time.time()
while len(scans)<12 and time.time()-t0<25: rclpy.spin_once(n,timeout_sec=0.1)
T=buf.lookup_transform('map','limo1_base_link',rclpy.time.Time()).transform
bx,by,bth=T.translation.x,T.translation.y,yaw(T.rotation)
print(f'base pose in map: {bx:.3f} {by:.3f} {math.degrees(bth):.1f}deg, scans {len(scans)}')
pts=[]
for sc in scans[-8:]:
    for i,r in enumerate(sc.ranges):
        if sc.range_min<r<8.0: pts.append((sc.angle_min+i*sc.angle_increment,r))
A=np.array([a for a,_ in pts]); R=np.array([r for _,r in pts])
near=(R<0.25).mean(); print(f'points {len(R)}, share closer than 0.25 m (robot body?) {100*near:.1f}%')
keep=R>0.25; A,R=A[keep],R[keep]
def score(lx,ly,lth):
    gx=bx+lx*math.cos(bth)-ly*math.sin(bth); gy=by+lx*math.sin(bth)+ly*math.cos(bth); g=bth+lth
    x=gx+R*np.cos(A+g); y=gy+R*np.sin(A+g); cc=((x-ox)/res).astype(int); rr=(H-1-(y-oy)/res).astype(int)
    ok=(cc>=0)&(cc<W)&(rr>=0)&(rr<H); d=np.full(len(x),9.0); d[ok]=dist[rr[ok],cc[ok]]; return (d<0.07).mean(), np.median(d)
best=(0,)
for th in np.radians(np.arange(-180,180,3)):
    for lx in np.arange(-0.25,0.251,0.05):
        for ly in np.arange(-0.15,0.151,0.05):
            f,_=score(lx,ly,th)
            if f>best[0]: best=(f,lx,ly,th)
f,lx,ly,th=best
for dth in np.radians(np.arange(-3,3.01,0.5)):
    for dx in np.arange(-0.05,0.051,0.01):
        for dy in np.arange(-0.05,0.051,0.01):
            g,_=score(lx+dx,ly+dy,th+dth)
            if g>best[0]: best=(g,lx+dx,ly+dy,th+dth)
f,lx,ly,th=best; _,med=score(lx,ly,th)
print(f'BEST laser2 mount in base_link: x={lx:.3f} y={ly:.3f} yaw={math.degrees(th):.1f}deg  -> {100*f:.1f}% points within 7 cm of a wall, median {med:.3f} m')
# angular sectors blocked by the robot body (returns < 0.25 m)
sc=scans[-1]; blk=[round(math.degrees(sc.angle_min+i*sc.angle_increment)) for i,r in enumerate(sc.ranges) if 0<r<0.25]
print('angles (deg, sensor frame) with returns < 0.25 m:', (min(blk),max(blk),len(blk)) if blk else 'none')
