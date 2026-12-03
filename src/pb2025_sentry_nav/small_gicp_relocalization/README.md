# small_gicp_relocalization

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![Build](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization/actions/workflows/build_and_test.yml/badge.svg?branch=main)](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization/actions/workflows/build_and_test.yml)

A simple example: Implementing point cloud alignment and localization using [small_gicp](https://github.com/koide3/small_gicp.git)

Given a registered pointcloud (based on the odom frame) and prior pointcloud (mapped using [pointlio](https://github.com/SMBU-PolarBear-Robotics-Team/Point-LIO) or similar tools), the node will calculate the transformation between the two point clouds and publish the correction from the `map` frame to the `odom` frame.

## Dependencies

- ROS2 Humble
- small_gicp
- pcl
- OpenMP

## Build

```zsh
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

git clone https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization.git

cd ..
```

1. Install dependencies

    ```zsh
    rosdepc install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
    ```

2. Build

    ```zsh
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=release
    ```

## Prior point-cloud frame contract

`prior_pcd_frame` is a startup parameter with exactly two supported values:

- `startup_reference` (default): preserves the legacy Point-LIO startup-reference prior. In paired mode, the first valid synchronized cloud fixes `map_to_reference = init_pose * odom_to_sensor`.
- `map`: the prior is already in the map frame, so `map_to_reference` is identity. The startup robot/sensor pose must not be multiplied into the map prior again.

Other values (including empty strings and frame IDs such as `camera_init`) fail node construction. This parameter describes the PCD coordinate convention; it is not an arbitrary TF frame lookup. `init_pose` remains the initial `map -> odom` seed in both modes. Set `prior_pcd_frame:=map` explicitly for a map-coordinate PCD.

In paired mode (`state_estimation_topic` nonempty), registration uses the synchronized live odometry and `odom -> lidar_frame` TF. In unpaired mode, the existing direct scan-to-prior correction is unchanged. The PCD points themselves are not transformed on load.

Bootstrap `map -> odom` TF is still published before registration. `~/registration_accepted` is historical acceptance since the current seed, not proof of fresh input or current localization quality.

## Usage

1. Set prior pointcloud file in [launch file](launch/small_gicp_relocalization_launch.py)

2. Adjust the transformation between `base_frame` and `lidar_frame`

    The `global_pcd_map` output by algorithms such as `pointlio` and `fastlio` is strictly based on the `lidar_odom` frame. However, the initial position of the robot is typically defined by the `base_link` frame within the `odom` coordinate system. To address this discrepancy, the code listens for the coordinate transformation from `base_frame`(velocity_reference_frame) to `lidar_frame`, allowing the `global_pcd_map` to be converted into the `odom` coordinate system.

    If not set, empty transformation will be used.

3. Run

    ```zsh
    ros2 launch small_gicp_relocalization small_gicp_relocalization_launch.py
    ```
