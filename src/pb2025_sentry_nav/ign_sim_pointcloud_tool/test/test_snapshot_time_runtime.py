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

"""Exercise the actual converter with synchronous GPU snapshot data."""
import os
import signal
import struct
import subprocess
import time

import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


@pytest.mark.skipif(
    not os.environ.get("AMENT_PREFIX_PATH")
    or not any(
        "ign_sim_pointcloud_tool" in p
        for p in os.environ["AMENT_PREFIX_PATH"].split(":")
    ),
    reason="requires the built ign_sim_pointcloud_tool overlay",
)
def test_gpu_snapshot_preserves_one_acquisition_time():
    rclpy.init()
    node = rclpy.create_node("gpu_snapshot_time_test")
    namespace = "/gpu_snapshot_test_" + str(os.getpid())
    received = []
    node.create_subscription(
        PointCloud2,
        namespace + "/velodyne_points",
        received.append,
        qos_profile_sensor_data,
    )
    publisher = node.create_publisher(PointCloud2, namespace + "/livox/lidar", 10)
    from ament_index_python.packages import get_package_prefix

    executable = (
        get_package_prefix("ign_sim_pointcloud_tool")
        + "/lib/ign_sim_pointcloud_tool/ign_sim_pointcloud_tool_node"
    )
    proc = subprocess.Popen(
        [
            executable,
            "--ros-args",
            "-r",
            "__ns:=" + namespace,
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:
        msg = PointCloud2()
        msg.header.frame_id = "front_mid360"
        msg.header.stamp.sec = 7
        msg.header.stamp.nanosec = 123000000
        msg.width = 4
        msg.height = 1
        msg.point_step = 12
        msg.row_step = 48
        msg.fields = [
            PointField(
                name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1
            )
            for index, name in enumerate(("x", "y", "z"))
        ]
        msg.data = b"".join(
            struct.pack("<fff", *p)
            for p in (
                (2.0, 0.0, 0.0),
                (0.0, 2.0, 0.0),
                (-2.0, 0.0, 0.0),
                (float("inf"), 0.0, float("nan")),
            )
        )
        deadline = time.monotonic() + 8
        while not received and time.monotonic() < deadline:
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
        assert received, "installed converter produced no data"
        out = received[-1]
        assert out.header == msg.header
        assert out.width * out.height == 3
        offset = next(f.offset for f in out.fields if f.name == "time")
        times = [
            struct.unpack_from("<f", out.data, offset + i * out.point_step)[0]
            for i in range(out.width * out.height)
        ]
        assert times == [0.0, 0.0, 0.0], (
            "GPU LiDAR snapshots must not invent a 100 ms rotating-scan delay",
            times,
        )
    finally:
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()
