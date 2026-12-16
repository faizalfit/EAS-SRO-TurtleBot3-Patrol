#!/usr/bin/env python3
"""
safety_monitor
--------------
Membaca data LiDAR (/scan), mencari rintangan terdekat, lalu mempublish
jarak dan sudutnya sebagai eas_5022241019/ObstacleStatus ke /obstacle_status.

Parameter (private):
  ~danger_distance  (float, default 0.25 m)  batas jarak dianggap berbahaya
  ~scan_topic       (str,   default /scan)
"""
import math

import rospy
from sensor_msgs.msg import LaserScan

from eas_5022241019.msg import ObstacleStatus


class SafetyMonitor:
    def __init__(self):
        self.danger_distance = rospy.get_param("~danger_distance", 0.25)
        scan_topic = rospy.get_param("~scan_topic", "/scan")

        self.pub = rospy.Publisher("/obstacle_status", ObstacleStatus, queue_size=10)
        rospy.Subscriber(scan_topic, LaserScan, self.scan_callback, queue_size=1)
        self.was_danger = False
        rospy.loginfo("[safety_monitor] aktif, ambang bahaya = %.2f m", self.danger_distance)

    def scan_callback(self, scan):
        min_dist = float("inf")
        min_angle = 0.0
        # Cari jarak terkecil yang valid (abaikan inf, nan, dan nilai di luar range sensor)
        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or math.isinf(r) or r < scan.range_min or r > scan.range_max:
                continue
            if r < min_dist:
                min_dist = r
                min_angle = scan.angle_min + i * scan.angle_increment

        msg = ObstacleStatus()
        msg.header.stamp = scan.header.stamp
        msg.header.frame_id = scan.header.frame_id     # base_scan
        if math.isinf(min_dist):
            # Tidak ada pantulan sama sekali: tidak ada rintangan dalam jangkauan sensor
            msg.min_distance = scan.range_max
            msg.angle = 0.0
            msg.is_danger = False
        else:
            msg.min_distance = min_dist
            # Normalisasi sudut ke [-pi, pi]; 0 = depan robot, positif = kiri (CCW)
            msg.angle = math.atan2(math.sin(min_angle), math.cos(min_angle))
            msg.is_danger = min_dist < self.danger_distance
        self.pub.publish(msg)

        # Log hanya saat status berubah supaya terminal tidak penuh
        if msg.is_danger and not self.was_danger:
            rospy.logwarn("[safety_monitor] rintangan dekat: %.2f m pada sudut %.0f deg",
                          msg.min_distance, math.degrees(msg.angle))
        self.was_danger = msg.is_danger


if __name__ == "__main__":
    rospy.init_node("safety_monitor")
    SafetyMonitor()
    rospy.spin()
