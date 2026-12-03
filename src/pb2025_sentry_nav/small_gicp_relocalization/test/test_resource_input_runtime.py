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

"""Real standalone ROS process regressions; synthetic clouds are test fixtures only."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import pytest


def executable():
    return os.environ.get(
        "GICP_NODE_EXE",
        str(
            Path(get_package_prefix("small_gicp_relocalization"))
            / "lib/small_gicp_relocalization/small_gicp_relocalization_mt_node"
        ),
    )


def write_pcd(path, points):
    body = "\n".join(" ".join(map(str, point)) for point in points)
    path.write_text(
        "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n{body}\n"
    )
    return path


def start_node(map_path, log, extra=()):
    env = dict(os.environ, ROS_DOMAIN_ID="229", ROS_LOCALHOST_ONLY="1")
    return subprocess.Popen(
        [
            executable(),
            "--ros-args",
            "-p",
            f"prior_pcd_file:={map_path}",
            "-p",
            "num_threads:=1",
            *extra,
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        env=env,
    )


def stop_node(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)


@pytest.mark.parametrize(
    "kind", ["missing", "empty", "nan", "infinity", "malformed", "missing_xyz"]
)
def test_invalid_prior_map_fails_closed(tmp_path, kind):
    path = tmp_path / f"{kind}.pcd"
    if kind == "empty":
        write_pcd(path, [])
    elif kind == "nan":
        write_pcd(path, [(float("nan"), 0, 0)])
    elif kind == "infinity":
        write_pcd(path, [(0, float("inf"), 0)])
    elif kind == "malformed":
        path.write_text("not a PCD file\n")
    elif kind == "missing_xyz":
        path.write_text(
            "VERSION .7\nFIELDS intensity\nSIZE 4\nTYPE F\nCOUNT 1\n"
            "WIDTH 20\nHEIGHT 1\nPOINTS 20\nDATA ascii\n" + "1.0\n" * 20
        )
    log_path = tmp_path / "node.log"
    with log_path.open("w") as log:
        proc = start_node(path, log)
        try:
            deadline = time.monotonic() + 3
            while proc.poll() is None and time.monotonic() < deadline:
                time.sleep(0.05)
            assert (
                proc.poll() is not None
            ), "invalid prior must stop startup, not broadcast seed TF"
            assert proc.returncode != 0
            assert "Invalid prior PCD" in log_path.read_text()
        finally:
            stop_node(proc)


@pytest.mark.parametrize("prior_frame", ["", "camera_init", "Map"])
def test_invalid_prior_frame_fails_closed(tmp_path, prior_frame):
    points = [
        (x * 0.4, y * 0.4, z * 0.4)
        for x in range(5)
        for y in range(5)
        for z in range(3)
    ]
    path = write_pcd(tmp_path / "fixture.pcd", points)
    log_path = tmp_path / "node.log"
    with log_path.open("w") as log:
        frame_arg = prior_frame if prior_frame else '""'
        proc = start_node(path, log, ["-p", f"prior_pcd_frame:={frame_arg}"])
        try:
            deadline = time.monotonic() + 2
            while proc.poll() is None and time.monotonic() < deadline:
                time.sleep(0.05)
            assert proc.poll() is not None, "invalid prior frame must stop startup"
            assert proc.returncode != 0
            assert "Invalid prior_pcd_frame" in log_path.read_text()
        finally:
            stop_node(proc)


@pytest.mark.parametrize(
    "kind", ["empty", "nan", "infinity", "missing_xyz", "truncated", "duplicate_x"]
)
def test_invalid_live_cloud_is_ignored(tmp_path, kind):
    import rclpy
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header

    points = [
        (x * 0.4, y * 0.4, z * 0.4)
        for x in range(5)
        for y in range(5)
        for z in range(3)
    ]
    path = write_pcd(tmp_path / "fixture.pcd", points)
    log_path = tmp_path / "node.log"
    rclpy.init()
    probe = rclpy.create_node("gicp_invalid_input_probe")
    pub = probe.create_publisher(PointCloud2, "/gicp_test_input", 10)
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id="camera_init"), [])
    if kind == "nan":
        cloud = point_cloud2.create_cloud_xyz32(
            Header(frame_id="camera_init"), [(float("nan"), 0, 0)] * 20
        )
        cloud.is_dense = True  # Do not trust producer metadata.
    elif kind == "infinity":
        cloud = point_cloud2.create_cloud_xyz32(
            Header(frame_id="camera_init"), [(0, float("inf"), 0)] * 20
        )
    elif kind == "missing_xyz":
        cloud = point_cloud2.create_cloud(
            Header(frame_id="camera_init"),
            [PointField(name="intensity", offset=0, datatype=7, count=1)],
            [(1.0,)] * 20,
        )
    elif kind == "truncated":
        cloud = point_cloud2.create_cloud_xyz32(Header(frame_id="camera_init"), points)
        cloud.data = cloud.data[:4]
    elif kind == "duplicate_x":
        # Both x fields are fully in bounds; only the schema is ambiguous.
        cloud = point_cloud2.create_cloud(
            Header(frame_id="camera_init"),
            [
                PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, name in enumerate(("x", "y", "z", "extra_x"))
            ],
            [(x, y, z, x) for x, y, z in points],
        )
        cloud.fields[3].name = "x"
    with log_path.open("w") as log:
        proc = start_node(path, log, ["-p", "input_cloud_topic:=/gicp_test_input"])
        try:
            deadline = time.monotonic() + 5
            while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.05)
            assert pub.get_subscription_count() > 0, log_path.read_text()
            for _ in range(15):
                cloud.header.stamp = probe.get_clock().now().to_msg()
                pub.publish(cloud)
                rclpy.spin_once(probe, timeout_sec=0.1)
            assert proc.poll() is None, log_path.read_text()
            text = log_path.read_text()
            assert "Accepted GICP" not in text, text
            assert "Ignoring invalid input cloud" in text, text
        finally:
            stop_node(proc)
            probe.destroy_node()
            rclpy.shutdown()


def test_bootstrap_tf_is_not_accepted_localization(tmp_path):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool
    from tf2_msgs.msg import TFMessage

    points = [
        (x * 0.4, y * 0.4, z * 0.4)
        for x in range(5)
        for y in range(5)
        for z in range(3)
    ]
    path = write_pcd(tmp_path / "fixture.pcd", points)
    rclpy.init()
    probe = rclpy.create_node("gicp_bootstrap_probe")
    states, transforms = [], []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_sub = probe.create_subscription(
        Bool,
        "/small_gicp_relocalization/registration_accepted",
        lambda msg: states.append(msg.data),
        qos,
    )
    assert status_sub
    tf_sub = probe.create_subscription(
        TFMessage, "/tf", lambda msg: transforms.extend(msg.transforms), 10
    )
    assert tf_sub
    with (tmp_path / "node.log").open("w") as log:
        proc = start_node(path, log)
        try:
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.05)
            assert proc.poll() is None
            assert transforms, "bootstrap TF must remain available"
            assert states and not any(
                states
            ), "seed TF must explicitly remain unaccepted"
        finally:
            stop_node(proc)
            probe.destroy_node()
            rclpy.shutdown()


@pytest.mark.parametrize(
    "prior_frame, pose_case",
    [
        ("map", "unit"),
        ("startup_reference", "unit"),
        (None, "unit"),
        ("map", "scaled"),
        ("map", "zero"),
        ("map", "nonfinite_quaternion"),
        ("map", "nonfinite_position"),
    ],
)
def test_paired_prior_frame_controls_map_to_reference(tmp_path, prior_frame, pose_case):
    import math
    import random

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Bool, Header
    from tf2_msgs.msg import TFMessage
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

    rng = random.Random(43)
    points = [
        (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-1, 1)) for _ in range(300)
    ]
    path = write_pcd(tmp_path / "fixture.pcd", points)
    log_path = tmp_path / "node.log"
    rclpy.init()
    probe = rclpy.create_node("gicp_prior_frame_probe")
    cloud_pub = probe.create_publisher(PointCloud2, "/gicp_frame_cloud", 10)
    odom_pub = probe.create_publisher(Odometry, "/gicp_frame_odom", 10)
    states, transforms = [], []
    status_sub = probe.create_subscription(
        Bool,
        "/small_gicp_relocalization/registration_accepted",
        lambda msg: states.append(msg.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    tf_sub = probe.create_subscription(
        TFMessage, "/tf", lambda msg: transforms.extend(msg.transforms), 10
    )
    assert status_sub and tf_sub
    broadcaster = StaticTransformBroadcaster(probe)
    sensor_tf = TransformStamped()
    sensor_tf.header.frame_id = "odom"
    sensor_tf.child_frame_id = "fixture_lidar"
    sensor_tf.transform.translation.x = 0.4
    sensor_tf.transform.rotation.w = 1.0
    broadcaster.sendTransform(sensor_tf)
    odom = Odometry()
    odom.header.frame_id = "camera_init"
    odom.child_frame_id = "fixture_lidar"
    odom.pose.pose.position.x = 0.4
    odom.pose.pose.orientation.w = 1.0
    if pose_case == "scaled":
        odom.pose.pose.orientation.w = 2.0
        odom.pose.pose.orientation.z = 0.1
    elif pose_case == "zero":
        odom.pose.pose.orientation.w = 0.0
    elif pose_case == "nonfinite_quaternion":
        # The generated Python setter rejects non-finite doubles. Set the
        # backing value to exercise how the C++ receiver validates IEEE data.
        odom.pose.pose.orientation._z = float("nan")
    elif pose_case == "nonfinite_position":
        odom.pose.pose.position._z = float("inf")
    should_reject = pose_case in ("zero", "nonfinite_quaternion", "nonfinite_position")
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id="camera_init"), points)
    extra = [
        "-p",
        "input_cloud_topic:=/gicp_frame_cloud",
        "-p",
        "state_estimation_topic:=/gicp_frame_odom",
        "-p",
        "lidar_frame:=fixture_lidar",
        "-p",
        "init_pose:=[0.2, 0.0, 0.0, 0.0, 0.0, 0.0]",
    ]
    if prior_frame is not None:
        extra += ["-p", f"prior_pcd_frame:={prior_frame}"]
    with log_path.open("w") as log:
        proc = start_node(path, log, extra)
        try:
            deadline = time.monotonic() + 5
            while (
                cloud_pub.get_subscription_count() == 0
                or odom_pub.get_subscription_count() == 0
            ) and time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.05)
            assert cloud_pub.get_subscription_count() > 0, log_path.read_text()
            assert odom_pub.get_subscription_count() > 0, log_path.read_text()
            deadline = time.monotonic() + (2 if should_reject else 5)
            while not any(states) and time.monotonic() < deadline:
                stamp = probe.get_clock().now().to_msg()
                odom.header.stamp = stamp
                cloud.header.stamp = stamp
                odom_pub.publish(odom)
                rclpy.spin_once(probe, timeout_sec=0.04)
                cloud_pub.publish(cloud)
                rclpy.spin_once(probe, timeout_sec=0.06)
            assert proc.poll() is None, log_path.read_text()
            if should_reject:
                assert states and not any(states), log_path.read_text()
                assert "Ignoring invalid paired odometry pose" in log_path.read_text()
                return
            assert any(states), log_path.read_text()
            deadline = time.monotonic() + 0.25
            while time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.02)
            map_tf = [
                tf
                for tf in transforms
                if tf.header.frame_id == "map" and tf.child_frame_id == "odom"
            ]
            assert map_tf
            tf = map_tf[-1].transform
            if pose_case == "scaled":
                expected_yaw = 2 * math.atan2(0.1, 2.0)
                assert 2 * math.atan2(tf.rotation.z, tf.rotation.w) == pytest.approx(
                    expected_yaw, abs=0.02
                ), log_path.read_text()
                assert tf.translation.y == pytest.approx(
                    -0.4 * math.sin(expected_yaw), abs=0.02
                ), log_path.read_text()
            else:
                expected_x = 0.0 if prior_frame == "map" else 0.6
                assert tf.translation.x == pytest.approx(
                    expected_x, abs=0.02
                ), log_path.read_text()
            assert proc.poll() is None, log_path.read_text()
        finally:
            stop_node(proc)
            probe.destroy_node()
            rclpy.shutdown()


def test_mixed_finite_cloud_can_produce_real_acceptance(tmp_path):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Bool, Header

    points = [
        (x * 0.4, y * 0.4, z * 0.4)
        for x in range(5)
        for y in range(5)
        for z in range(3)
    ]
    path = write_pcd(tmp_path / "fixture.pcd", points)
    log_path = tmp_path / "node.log"
    rclpy.init()
    probe = rclpy.create_node("gicp_acceptance_probe")
    pub = probe.create_publisher(PointCloud2, "/gicp_test_input", 10)
    states = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = probe.create_subscription(
        Bool,
        "/small_gicp_relocalization/registration_accepted",
        lambda msg: states.append(msg.data),
        qos,
    )
    assert sub
    cloud = point_cloud2.create_cloud_xyz32(
        Header(frame_id="camera_init"),
        points + [(float("nan"), 0, 0), (0, float("inf"), 0)],
    )
    cloud.is_dense = True
    with log_path.open("w") as log:
        proc = start_node(path, log, ["-p", "input_cloud_topic:=/gicp_test_input"])
        try:
            deadline = time.monotonic() + 5
            while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.05)
            assert pub.get_subscription_count() > 0, log_path.read_text()
            deadline = time.monotonic() + 4
            while not any(states) and time.monotonic() < deadline:
                cloud.header.stamp = probe.get_clock().now().to_msg()
                pub.publish(cloud)
                rclpy.spin_once(probe, timeout_sec=0.1)
            assert proc.poll() is None, log_path.read_text()
            assert states and states[0] is False and any(states), log_path.read_text()
            assert "Accepted GICP" in log_path.read_text()
        finally:
            stop_node(proc)
            probe.destroy_node()
            rclpy.shutdown()
