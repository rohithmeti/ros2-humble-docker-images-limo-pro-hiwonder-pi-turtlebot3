#!/usr/bin/env python3
"""Recover localization properly: scatter particles over the whole map with
AMCL's global localization service, then rotate in place so the laser can
disambiguate. Beats me dead-reckoning a pose and compounding errors."""
import math, time, sys
import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
NS='hiwonder2'
class G(Node):
    def __init__(self):
        super().__init__('globalloc'); self.pose=None
        self.cli=self.create_client(Empty,f'/{NS}/reinitialize_global_localization')
        self.pub=self.create_publisher(Twist,f'/{NS}/cmd_vel',10)
        self.create_subscription(PoseWithCovarianceStamped,f'/{NS}/amcl_pose',
            lambda m:setattr(self,'pose',m),
            QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
def spin(n,s):
    e=time.time()+s
    while time.time()<e: rclpy.spin_once(n,timeout_sec=0.05)
rclpy.init(); n=G()
if not n.cli.wait_for_service(timeout_sec=8.0):
    print("  global localization service unavailable"); sys.exit(1)
n.cli.call_async(Empty.Request()); spin(n,2.0)
print("  particles scattered across the map")
# rotate in place; each sweep gives the filter fresh, varied geometry
for lap in range(3):
    t=Twist(); t.angular.z=0.5; e=time.time()+8.0
    while time.time()<e: n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
    t=Twist()
    for _ in range(20): n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
    spin(n,2.0)
    if n.pose:
        p=n.pose.pose.pose; c=n.pose.pose.covariance
        q=p.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
        print(f"  lap {lap+1}: x={p.position.x:+.3f} y={p.position.y:+.3f} "
              f"yaw={math.degrees(yaw):+.1f}  cov[0]={c[0]:.4f} cov[35]={c[35]:.4f}")
rclpy.shutdown()
