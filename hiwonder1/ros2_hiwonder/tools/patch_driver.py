#!/usr/bin/env python3
"""patch_driver.py FILE - add standstill gyro-bias removal to hiwonder_driver_node.py (idempotent).
Backup: FILE.bak_pre_gyrobias_20260929"""
import shutil, sys, os
F = sys.argv[1]; B = F + '.bak_pre_gyrobias_20260929'
s = open(F).read()
if 'gyro_bias' in s: print('already patched', F); sys.exit(0)
if not os.path.exists(B): shutil.copy2(F, B)

s = s.replace('from sensor_msgs.msg import Imu, Joy\n',
              'from sensor_msgs.msg import Imu, Joy\nfrom nav_msgs.msg import Odometry\nfrom rclpy.qos import qos_profile_sensor_data\n', 1)

anchor = "        self.imu_pub = self.create_publisher(Imu, 'imu', 1)\n"
assert anchor in s
s = s.replace(anchor, anchor + '''        # 2026-09-29 standstill gyro-bias removal. The STM32 IMU is published raw (no
        # imu_calib): measured z-bias 13-22 deg/min, which the EKF (gyro-only yaw rate)
        # integrated into a slowly rotating scan while parked. While the wheel encoders
        # read exactly zero the robot is still, so the gyro reading IS the bias: learn it
        # (running mean for the first 150 samples, then slow EMA for thermal drift) and
        # subtract it. |w - bias| > 0.05 rad/s is never learned (robot carried/bumped).
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.gyro_bias_n = 0
        self.last_moving = time.monotonic()
        self.have_odom = False
        self.create_subscription(Odometry, 'odom_raw', self.odom_raw_cb, qos_profile_sensor_data)
''', 1)

anchor = "    def pub_imu_data(self, pub):\n"
assert anchor in s
s = s.replace(anchor, '''    def odom_raw_cb(self, msg):
        self.have_odom = True
        t = msg.twist.twist
        if abs(t.linear.x) > 1e-4 or abs(t.linear.y) > 1e-4 or abs(t.angular.z) > 1e-4:
            self.last_moving = time.monotonic()

    def remove_gyro_bias(self, g):
        still = self.have_odom and time.monotonic() - self.last_moving > 1.0
        if still and all(abs(g[i] - self.gyro_bias[i]) < 0.05 for i in range(3)):
            a = 1.0 / (self.gyro_bias_n + 1) if self.gyro_bias_n < 150 else 0.002
            self.gyro_bias = [b + a * (x - b) for b, x in zip(self.gyro_bias, g)]
            self.gyro_bias_n += 1
            if self.gyro_bias_n == 150:
                self.get_logger().info('gyro bias learned: z=%+.5f rad/s (%+.1f deg/min)'
                                       % (self.gyro_bias[2], math.degrees(self.gyro_bias[2]) * 60))
        return [x - b for x, b in zip(g, self.gyro_bias)]

''' + anchor, 1)

old = '''            msg.angular_velocity.x = math.radians(gx)
            msg.angular_velocity.y = math.radians(gy)
            msg.angular_velocity.z = math.radians(gz)
'''
assert old in s
s = s.replace(old, '''            wx, wy, wz = self.remove_gyro_bias([math.radians(gx), math.radians(gy), math.radians(gz)])
            msg.angular_velocity.x = wx
            msg.angular_velocity.y = wy
            msg.angular_velocity.z = wz
''', 1)
open(F, 'w').write(s)
print('patched', F)
