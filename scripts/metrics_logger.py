#!/usr/bin/env python3
"""
metrics_logger
--------------
Mencatat metrik misi patroli dan memvisualisasikannya di RViz.

  subscribe : /amcl_pose (PoseWithCovarianceStamped)  -> jalur & jarak tempuh
              /patrol_status (PatrolStatus)           -> waktu & status per titik
              /obstacle_status (ObstacleStatus)       -> jarak rintangan terdekat per segmen
  publish   : /robot_path (nav_msgs/Path)             -> jalur robot di frame map
              /patrol_markers (visualization_msgs/MarkerArray) -> titik patroli berwarna sesuai status
  berkas    : <output_dir>/patrol_metrics_<waktu>.csv

Parameter (private):
  ~output_dir        (str,   default <package>/results)
  ~path_min_step     (float, default 0.05 m) jarak minimum antar titik pada /robot_path
"""
import csv
import math
import os
import time

import rospkg
import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

from eas_5022241019.msg import ObstacleStatus, PatrolStatus

# Warna marker per status (r, g, b)
COLORS = {
    "ACTIVE": (1.0, 0.8, 0.0),    # kuning: sedang dituju
    "REACHED": (0.1, 0.8, 0.1),   # hijau: tercapai
    "FAILED": (0.9, 0.1, 0.1),    # merah: gagal
    "TIMEOUT": (0.9, 0.1, 0.1),
}


class MetricsLogger:
    def __init__(self):
        default_dir = os.path.join(rospkg.RosPack().get_path("eas_5022241019"), "results")
        self.output_dir = rospy.get_param("~output_dir", default_dir)
        self.min_step = rospy.get_param("~path_min_step", 0.05)
        os.makedirs(self.output_dir, exist_ok=True)

        self.path = Path()
        self.path.header.frame_id = "map"
        self.total_distance = 0.0
        self.last_xy = None

        # Data segmen (dari satu titik ke titik berikutnya)
        self.seg_start_time = None
        self.seg_start_dist = 0.0
        self.seg_min_obstacle = float("inf")
        self.mission_start_time = None
        self.markers = {}
        self.csv_path = None

        self.path_pub = rospy.Publisher("/robot_path", Path, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher("/patrol_markers", MarkerArray, queue_size=1, latch=True)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.pose_callback, queue_size=10)
        rospy.Subscriber("/patrol_status", PatrolStatus, self.status_callback, queue_size=20)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self.obstacle_callback, queue_size=10)
        rospy.loginfo("[metrics_logger] aktif, hasil disimpan di %s", self.output_dir)

    # ------------------------------------------------------------- callbacks
    def pose_callback(self, msg):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if self.last_xy is not None:
            step = math.hypot(x - self.last_xy[0], y - self.last_xy[1])
            if step < self.min_step:
                return
            self.total_distance += step
        self.last_xy = (x, y)

        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose
        self.path.poses.append(ps)
        self.path.header.stamp = msg.header.stamp
        self.path_pub.publish(self.path)

    def obstacle_callback(self, msg):
        if self.seg_start_time is not None:
            self.seg_min_obstacle = min(self.seg_min_obstacle, msg.min_distance)

    def status_callback(self, msg):
        now = rospy.Time.now()
        if msg.mission_state == "RUNNING" and msg.goal_state == "ACTIVE":
            if self.mission_start_time is None:
                self.start_csv()
                self.mission_start_time = now
            # Ulangan goal yang sama tidak mereset waktu segmen
            if self.seg_start_time is None:
                self.seg_start_time = now
                self.seg_start_dist = self.total_distance
                self.seg_min_obstacle = float("inf")
            self.update_marker(msg, "ACTIVE")

        elif msg.mission_state == "RUNNING" and msg.goal_state in ("REACHED", "FAILED", "TIMEOUT"):
            duration = (now - self.seg_start_time).to_sec() if self.seg_start_time else 0.0
            dist = self.total_distance - self.seg_start_dist
            err = self.position_error(msg)
            self.write_row([msg.index, msg.point_name, msg.room,
                            "%.3f" % msg.target.x, "%.3f" % msg.target.y, "%.3f" % msg.target.theta,
                            msg.goal_state, "%.1f" % duration, "%.2f" % dist,
                            "%.3f" % err if err is not None else "",
                            "%.2f" % self.seg_min_obstacle if not math.isinf(self.seg_min_obstacle) else ""])
            rospy.loginfo("[metrics_logger] %s %s: %.1f s, %.2f m", msg.point_name, msg.goal_state, duration, dist)
            self.update_marker(msg, msg.goal_state)
            self.seg_start_time = None

        elif msg.mission_state == "DONE" and self.mission_start_time is not None:
            total_time = (now - self.mission_start_time).to_sec()
            self.write_row(["TOTAL", "", "", "", "", "", "", "%.1f" % total_time, "%.2f" % self.total_distance, "", ""])
            rospy.loginfo("[metrics_logger] misi selesai: %.1f s, jarak total %.2f m -> %s",
                          total_time, self.total_distance, self.csv_path)
            self.mission_start_time = None

    # --------------------------------------------------------------- helpers
    def position_error(self, msg):
        """Jarak antara posisi robot terakhir (AMCL) dengan koordinat titik target."""
        if self.last_xy is None:
            return None
        return math.hypot(self.last_xy[0] - msg.target.x, self.last_xy[1] - msg.target.y)

    def start_csv(self):
        self.csv_path = os.path.join(self.output_dir, time.strftime("patrol_metrics_%Y%m%d_%H%M%S.csv"))
        with open(self.csv_path, "w", newline="") as f:
            csv.writer(f).writerow(["no", "titik", "ruangan", "x", "y", "theta", "status",
                                    "waktu_s", "jarak_m", "error_posisi_m", "rintangan_min_m"])

    def write_row(self, row):
        if self.csv_path is None:
            return
        with open(self.csv_path, "a", newline="") as f:
            csv.writer(f).writerow(row)

    def update_marker(self, msg, state):
        r, g, b = COLORS.get(state, (0.5, 0.5, 0.5))
        base_id = msg.index * 2
        sphere = Marker()
        sphere.header.frame_id = "map"
        sphere.header.stamp = rospy.Time.now()
        sphere.ns = "patrol_points"
        sphere.id = base_id
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = msg.target.x
        sphere.pose.position.y = msg.target.y
        sphere.pose.position.z = 0.1
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.25
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = r, g, b, 0.9

        label = Marker()
        label.header = sphere.header
        label.ns = "patrol_labels"
        label.id = base_id + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = msg.target.x
        label.pose.position.y = msg.target.y
        label.pose.position.z = 0.45
        label.pose.orientation.w = 1.0
        label.scale.z = 0.25
        label.color.r = label.color.g = label.color.b = 0.1
        label.color.a = 1.0
        label.text = "%s (%s)" % (msg.point_name, state)

        self.markers[msg.index] = (sphere, label)
        arr = MarkerArray()
        for s, l in self.markers.values():
            arr.markers.extend([s, l])
        self.marker_pub.publish(arr)


if __name__ == "__main__":
    rospy.init_node("metrics_logger")
    MetricsLogger()
    rospy.spin()
