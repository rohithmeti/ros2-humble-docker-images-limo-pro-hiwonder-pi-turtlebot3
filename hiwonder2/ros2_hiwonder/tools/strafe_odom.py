#!/usr/bin/env python3
"""Verify Step A: odom must now register a sideways move.
odom starts at (0,0,yaw=0), so a pure LEFT strafe should give y=+d, x~0.
Before the fix both stayed at 0 because linear_y was never integrated."""
import math, time, sys, statistics
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
NS='hiwonder2'; VY=0.10; DUR=2.5
class T(Node):
    def __init__(self):
        super().__init__('strafe_odom'); self.o=None; self.s=None
        self.create_subscription(Odometry,f'/{NS}/odom_raw',lambda m:setattr(self,'o',m),10)
        self.create_subscription(LaserScan,f'/{NS}/scan',lambda m:setattr(self,'s',m),
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub=self.create_publisher(Twist,f'/{NS}/cmd_vel',10)
    def sec(self,c,half=0.20):
        s=self.s; out=[]
        for i,v in enumerate(s.ranges):
            if not(s.range_min<v<s.range_max) or math.isinf(v) or math.isnan(v): continue
            a=s.angle_min+i*s.angle_increment
            if abs(math.atan2(math.sin(a-c),math.cos(a-c)))<half: out.append(v)
        return statistics.median(out) if out else None
def spin(n,s):
    e=time.time()+s
    while time.time()<e: rclpy.spin_once(n,timeout_sec=0.05)
rclpy.init(); n=T(); spin(n,3.0)
if n.o is None or n.s is None: print("  missing odom or scan"); sys.exit(1)
p0=n.o.pose.pose.position; L0,R0=n.sec(math.pi/2),n.sec(3*math.pi/2)
print(f"  BEFORE odom x={p0.x:+.3f} y={p0.y:+.3f}   lidar left={L0} right={R0}")
if L0 is None or min(L0,R0 or 9) < 0.35: print("  ABORT: not enough side clearance"); sys.exit(1)
print(f"  commanding vy=+{VY} (LEFT) for {DUR}s (~{VY*DUR*100:.0f} cm)")
t=Twist(); t.linear.y=VY; e=time.time()+DUR
while time.time()<e: n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
t=Twist()
for _ in range(25): n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
spin(n,2.5)
p1=n.o.pose.pose.position; L1,R1=n.sec(math.pi/2),n.sec(3*math.pi/2)
print(f"  AFTER  odom x={p1.x:+.3f} y={p1.y:+.3f}   lidar left={L1} right={R1}")
dx,dy=p1.x-p0.x,p1.y-p0.y
print()
print(f"  odom delta  x={dx:+.3f}  y={dy:+.3f}")
print(f"  lidar delta left={L1-L0:+.3f}  right={R1-R0:+.3f}  (left should shrink)")
if abs(dy)>0.05:
    print(f"  => ODOM REGISTERED THE STRAFE ({dy:+.3f} m). Step A works.")
else:
    print(f"  => odom still blind to strafe (dy={dy:+.3f}). Step A did NOT take effect.")
rclpy.shutdown()
