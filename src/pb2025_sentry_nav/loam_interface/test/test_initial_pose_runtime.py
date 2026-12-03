# Copyright 2026 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import StaticTransformBroadcaster


def test_first_pointlio_pose_is_removed_from_startup_alignment():
    rclpy.init()
    node = rclpy.create_node("loam_initial_pose_test")
    ns = "/loam_pose_test_" + str(os.getpid())
    prefix = "loam_frame_" + str(os.getpid())
    msgs = []
    node.create_subscription(Odometry, ns + "/lidar_odometry", msgs.append, 10)
    pub = node.create_publisher(Odometry, ns + "/aft_mapped_to_init", 10)
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child, x in [("odom", "base", 5.0), ("base", "lidar", 0.2)]:
        t = TransformStamped()
        t.header.frame_id = prefix + parent
        t.child_frame_id = prefix + child
        t.transform.translation.x = x
        t.transform.rotation.w = 1.0
        transforms.append(t)
    broadcaster.sendTransform(transforms)
    exe = (
        get_package_prefix("loam_interface") + "/lib/loam_interface/loam_interface_node"
    )
    process = subprocess.Popen(
        [
            exe,
            "--ros-args",
            "-r",
            "__ns:=" + ns,
            "-p",
            "state_estimation_topic:=aft_mapped_to_init",
            "-p",
            "registered_scan_topic:=cloud_registered",
            "-p",
            "odom_frame:=" + prefix + "odom",
            "-p",
            "base_frame:=" + prefix + "base",
            "-p",
            "lidar_frame:=" + prefix + "lidar",
        ],
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    try:
        odom = Odometry()
        odom.header.frame_id = "camera_init"
        odom.header.stamp.sec = 2
        odom.pose.pose.position.x = 0.3
        odom.pose.pose.orientation.w = 1.0
        deadline = time.monotonic() + 5
        while not msgs and time.monotonic() < deadline:
            pub.publish(odom)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert msgs, "loam emitted no odometry"
        assert abs(msgs[-1].pose.pose.position.x - 5.2) < 1e-6
    finally:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
