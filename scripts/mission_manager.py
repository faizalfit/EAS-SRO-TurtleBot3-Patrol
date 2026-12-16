#!/usr/bin/env python3
"""
mission_manager
---------------
Mengelola urutan titik patroli dan mengirim setiap titik sebagai goal ke move_base
melalui actionlib (move_base_msgs/MoveBaseAction). Setelah titik terakhir, robot
dikirim kembali ke titik awal (posisi robot saat misi dimulai).

Titik patroli TIDAK ditulis di kode. Sumber titik:
  1. parameter ~patrol_points (dimuat dari config/patrol_points.yaml oleh launch), atau
  2. service /start_patrol (eas_5022241019/StartPatrol) yang membawa daftar titik sendiri.

Topic / service / action:
  action client : move_base (MoveBaseAction)
  service server: /start_patrol (StartPatrol)
  publish       : /patrol_status (PatrolStatus)
  subscribe     : /obstacle_status (ObstacleStatus)

Parameter (private):
  ~patrol_points  list of {name, room, x, y, theta}
  ~auto_start     (bool,  default true)  mulai misi otomatis setelah navigasi siap
  ~start_delay    (float, default 5.0 s) jeda sebelum auto start (memberi waktu AMCL)
  ~return_home    (bool,  default true)
  ~goal_timeout   (float, default 180 s) batas waktu per titik
  ~max_retries    (int,   default 1)     jumlah pengulangan bila goal gagal
"""
import math
import threading

import actionlib
import rospy
import tf
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose2D
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

from eas_5022241019.msg import ObstacleStatus, PatrolStatus
from eas_5022241019.srv import StartPatrol, StartPatrolResponse


class MissionManager:
    def __init__(self):
        self.auto_start = rospy.get_param("~auto_start", True)
        self.start_delay = rospy.get_param("~start_delay", 5.0)
        self.return_home = rospy.get_param("~return_home", True)
        self.goal_timeout = rospy.get_param("~goal_timeout", 180.0)
        self.max_retries = rospy.get_param("~max_retries", 1)

        self.lock = threading.Lock()
        self.running = False
        self.danger_count = 0
        self.last_danger = False

        self.status_pub = rospy.Publisher("/patrol_status", PatrolStatus, queue_size=10, latch=True)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self.obstacle_callback, queue_size=10)
        self.tf_listener = tf.TransformListener()

        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("[mission_manager] menunggu action server move_base ...")
        self.client.wait_for_server()
        rospy.loginfo("[mission_manager] move_base siap")

        rospy.Service("/start_patrol", StartPatrol, self.handle_start_patrol)
        self.publish_status("IDLE", 0, 0, None, "")

        if self.auto_start:
            rospy.Timer(rospy.Duration(self.start_delay), self.auto_start_callback, oneshot=True)

    # ------------------------------------------------------------------ input
    def load_points_from_param(self):
        """Membaca titik patroli dari parameter ~patrol_points."""
        raw = rospy.get_param("~patrol_points", [])
        points = []
        for i, p in enumerate(raw):
            points.append({
                "name": str(p.get("name", "P%d" % (i + 1))),
                "room": str(p.get("room", "")),
                "pose": Pose2D(float(p["x"]), float(p["y"]), float(p.get("theta", 0.0))),
            })
        return points

    def obstacle_callback(self, msg):
        # Hitung berapa kali robot masuk kondisi bahaya selama misi (untuk laporan/log)
        if self.running and msg.is_danger and not self.last_danger:
            self.danger_count += 1
        self.last_danger = msg.is_danger

    def current_pose(self):
        """Pose robot saat ini di frame map, diambil dari TF map -> base_footprint."""
        self.tf_listener.waitForTransform("map", "base_footprint", rospy.Time(0), rospy.Duration(10.0))
        trans, rot = self.tf_listener.lookupTransform("map", "base_footprint", rospy.Time(0))
        yaw = tf.transformations.euler_from_quaternion(rot)[2]
        return Pose2D(trans[0], trans[1], yaw)

    # ------------------------------------------------------------------ start
    def auto_start_callback(self, _event):
        points = self.load_points_from_param()
        if not points:
            rospy.logwarn("[mission_manager] ~patrol_points kosong, menunggu /start_patrol")
            return
        self.start_mission(points, self.return_home)

    def handle_start_patrol(self, req):
        if req.points:
            points = [{"name": "P%d" % (i + 1), "room": "", "pose": p} for i, p in enumerate(req.points)]
        else:
            points = self.load_points_from_param()
        if not points:
            return StartPatrolResponse(False, "Tidak ada titik patroli (request dan ~patrol_points kosong)")
        ok, message = self.start_mission(points, req.return_home)
        return StartPatrolResponse(ok, message)

    def start_mission(self, points, return_home):
        with self.lock:
            if self.running:
                return False, "Misi sedang berjalan"
            self.running = True
        thread = threading.Thread(target=self.run_mission, args=(points, return_home))
        thread.daemon = True
        thread.start()
        return True, "Misi dimulai dengan %d titik" % len(points)

    # ---------------------------------------------------------------- mission
    def run_mission(self, points, return_home):
        try:
            home = self.current_pose()
        except tf.Exception as e:
            rospy.logerr("[mission_manager] gagal membaca pose awal: %s", e)
            self.running = False
            return
        if return_home:
            points = points + [{"name": "HOME", "room": "Titik awal", "pose": home}]

        total = len(points)
        self.danger_count = 0
        rospy.loginfo("[mission_manager] misi dimulai: %d titik, titik awal (%.2f, %.2f)", total, home.x, home.y)
        t_start = rospy.Time.now()
        results = []

        for idx, pt in enumerate(points, start=1):
            if rospy.is_shutdown():
                break
            state = self.go_to(idx, total, pt)
            results.append((pt["name"], state))

        reached = sum(1 for _, s in results if s == "REACHED")
        duration = (rospy.Time.now() - t_start).to_sec()
        self.publish_status("DONE", total, total, None, "")
        rospy.loginfo("[mission_manager] misi selesai: %d/%d titik tercapai, %.1f s, %d kejadian bahaya",
                      reached, total, duration, self.danger_count)
        for name, s in results:
            rospy.loginfo("[mission_manager]   %-5s : %s", name, s)
        self.running = False

    def go_to(self, idx, total, pt):
        """Mengirim satu goal ke move_base, dengan pengulangan bila gagal."""
        pose = pt["pose"]
        for attempt in range(self.max_retries + 1):
            goal = MoveBaseGoal()
            goal.target_pose.header.frame_id = "map"
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x = pose.x
            goal.target_pose.pose.position.y = pose.y
            # Sudut yaw (theta) diubah ke quaternion karena move_base menerima orientasi quaternion
            q = tf.transformations.quaternion_from_euler(0.0, 0.0, pose.theta)
            goal.target_pose.pose.orientation.x = q[0]
            goal.target_pose.pose.orientation.y = q[1]
            goal.target_pose.pose.orientation.z = q[2]
            goal.target_pose.pose.orientation.w = q[3]

            rospy.loginfo("[mission_manager] (%d/%d) menuju %s [%s] x=%.2f y=%.2f th=%.2f%s",
                          idx, total, pt["name"], pt["room"], pose.x, pose.y, pose.theta,
                          "" if attempt == 0 else " (ulang %d)" % attempt)
            self.publish_status("RUNNING", idx, total, pt, "ACTIVE")
            self.client.send_goal(goal)
            finished = self.client.wait_for_result(rospy.Duration(self.goal_timeout))

            if not finished:
                self.client.cancel_goal()
                state = "TIMEOUT"
            elif self.client.get_state() == GoalStatus.SUCCEEDED:
                state = "REACHED"
            else:
                state = "FAILED"

            if state == "REACHED" or attempt == self.max_retries:
                break
            rospy.logwarn("[mission_manager] %s %s, mencoba lagi", pt["name"], state)

        self.publish_status("RUNNING", idx, total, pt, state)
        rospy.loginfo("[mission_manager] (%d/%d) %s -> %s", idx, total, pt["name"], state)
        return state

    # ----------------------------------------------------------------- output
    def publish_status(self, mission_state, idx, total, pt, goal_state):
        msg = PatrolStatus()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.mission_state = mission_state
        msg.index = idx
        msg.total = total
        msg.goal_state = goal_state
        if pt is not None:
            msg.point_name = pt["name"]
            msg.room = pt["room"]
            msg.target = pt["pose"]
        self.status_pub.publish(msg)

    def shutdown(self):
        if self.running:
            self.client.cancel_all_goals()


if __name__ == "__main__":
    rospy.init_node("mission_manager")
    manager = MissionManager()
    rospy.on_shutdown(manager.shutdown)
    rospy.spin()
