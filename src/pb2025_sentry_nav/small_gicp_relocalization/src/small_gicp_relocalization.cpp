// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp_relocalization/frame_alignment.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("transform_tolerance_sec", 0.1);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("prior_pcd_frame", "startup_reference");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");
  this->declare_parameter("state_estimation_topic", "");
  this->declare_parameter("planar_output", false);

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("transform_tolerance_sec", transform_tolerance_sec_);
  if (transform_tolerance_sec_ < 0.0) {
    RCLCPP_WARN(this->get_logger(), "transform_tolerance_sec must be non-negative; using 0.0");
    transform_tolerance_sec_ = 0.0;
  }
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("prior_pcd_frame", prior_pcd_frame_);
  if (prior_pcd_frame_ != "startup_reference" && prior_pcd_frame_ != "map") {
    throw std::invalid_argument("Invalid prior_pcd_frame: expected startup_reference or map");
  }
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);
  this->get_parameter("state_estimation_topic", state_estimation_topic_);
  this->get_parameter("planar_output", planar_output_);

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  previous_result_t_ = result_t_;
  initial_map_to_odom_ = result_t_;

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  // Downsample points and convert them into pcl::PointCloud<pcl::PointCovariance>
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *global_map_, global_leaf_size_);
  if (!target_ || target_->empty()) {
    throw std::runtime_error("Invalid prior PCD: no usable points after downsampling");
  }

  // Estimate covariances of points
  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);

  // Create KdTree for target
  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));

  // Bootstrap TF remains available for downstream startup, but is not a
  // localization acceptance signal. This latched state is false until a real
  // converged, finite, nonzero-inlier correction passes the existing gates.
  registration_accepted_pub_ = this->create_publisher<std_msgs::msg::Bool>(
    "~/registration_accepted", rclcpp::QoS(1).reliable().transient_local());
  registration_accepted_pub_->publish(std_msgs::msg::Bool());
  RCLCPP_INFO(this->get_logger(), "Bootstrap TF only; no GICP registration accepted yet");

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, 10,
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));
  if (!state_estimation_topic_.empty()) {
    odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      state_estimation_topic_, 100,
      std::bind(&SmallGicpRelocalizationNode::odometryCallback, this, std::placeholders::_1));
  }

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  registration_callback_group_ =
    this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  transform_callback_group_ =
    this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),  // 2 Hz
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this),
    registration_callback_group_);

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this), transform_callback_group_);
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  const auto invalid_map = [this, &file_name](const std::string & reason) {
    const std::string error = "Invalid prior PCD '" + file_name + "': " + reason;
    RCLCPP_ERROR(this->get_logger(), "%s", error.c_str());
    throw std::runtime_error(error);
  };
  pcl::PCLPointCloud2 map_blob;
  if (file_name.empty() || pcl::io::loadPCDFile(file_name, map_blob) < 0) {
    invalid_map("file is missing, unreadable or malformed");
  }
  for (const char axis : std::string("xyz")) {
    const bool found =
      std::any_of(map_blob.fields.begin(), map_blob.fields.end(), [axis](const auto & field) {
        return field.name == std::string(1, axis) && field.count == 1 &&
               field.datatype == pcl::PCLPointField::FLOAT32;
      });
    if (!found) {
      invalid_map("map must contain FLOAT32 x, y and z fields");
    }
  }
  pcl::fromPCLPointCloud2(map_blob, *global_map_);
  if (global_map_->empty()) {
    invalid_map("map contains no points");
  }
  if (!std::all_of(global_map_->begin(), global_map_->end(), [](const pcl::PointXYZ & point) {
        return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
      })) {
    invalid_map("map contains non-finite XYZ coordinates");
  }
  RCLCPP_INFO(this->get_logger(), "Loaded global map with %zu points", global_map_->points.size());

  // The RMUL prior and Point-LIO cloud_registered are both in camera_init
  // under the legacy startup_reference contract. A map prior instead keeps
  // map_to_reference identity; neither mode transforms the PCD on load.
}

void SmallGicpRelocalizationNode::odometryCallback(
  const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  odometry_queue_.push_back(msg);
  while (odometry_queue_.size() > 100) {
    odometry_queue_.pop_front();
  }
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  Eigen::Isometry3d camera_to_sensor = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d odom_to_sensor = Eigen::Isometry3d::Identity();
  if (!state_estimation_topic_.empty()) {
    if (odometry_queue_.empty()) {
      return;
    }
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    const auto best = std::min_element(
      odometry_queue_.begin(), odometry_queue_.end(), [stamp](const auto & a, const auto & b) {
        return std::abs(rclcpp::Time(a->header.stamp).seconds() - stamp) <
               std::abs(rclcpp::Time(b->header.stamp).seconds() - stamp);
      });
    if (std::abs(rclcpp::Time((*best)->header.stamp).seconds() - stamp) > 0.001) {
      return;
    }
    const auto & pose = (*best)->pose.pose;
    camera_to_sensor.translation() << pose.position.x, pose.position.y, pose.position.z;
    camera_to_sensor.linear() =
      Eigen::Quaterniond(
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        .toRotationMatrix();
    try {
      const auto tf = tf_buffer_->lookupTransform(odom_frame_, lidar_frame_, msg->header.stamp);
      odom_to_sensor = tf2::transformToEigen(tf.transform);
    } catch (tf2::TransformException & ex) {
      RCLCPP_DEBUG_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000, "Waiting for sensor-pose TF: %s", ex.what());
      return;
    }
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
  const auto invalid_input = [this]() {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000, "Ignoring invalid input cloud");
  };
  // Validate the wire layout before PCL can read it. Missing fields otherwise
  // silently become zero coordinates and truncated data can be read out of bounds.
  const bool xyz_fields = std::all_of(std::begin("xyz"), std::end("xyz") - 1, [&msg](char axis) {
    return std::any_of(msg->fields.begin(), msg->fields.end(), [&msg, axis](const auto & field) {
      return field.name == std::string(1, axis) && field.count == 1 &&
             field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
             static_cast<uint64_t>(field.offset) + sizeof(float) <= msg->point_step;
    });
  });
  if (
    msg->width == 0 || msg->height == 0 || !xyz_fields || msg->is_bigendian ||
    msg->point_step == 0 || static_cast<uint64_t>(msg->width) * msg->point_step > msg->row_step ||
    static_cast<uint64_t>(msg->row_step) * msg->height > msg->data.size()) {
    invalid_input();
    return;
  }
  pcl::fromROSMsg(*msg, *scan);
  scan->erase(
    std::remove_if(
      scan->begin(), scan->end(),
      [](const pcl::PointXYZ & point) {
        return !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z);
      }),
    scan->end());
  if (scan->empty()) {
    invalid_input();
    return;
  }
  scan->is_dense = true;
  std::lock_guard<std::mutex> lock(cloud_mutex_);
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;
  current_camera_to_sensor_ = camera_to_sensor;
  current_odom_to_sensor_ = odom_to_sensor;
  if (!reference_initialized_) {
    map_to_reference_ =
      initialMapToReference(prior_pcd_frame_ == "map", initial_map_to_odom_, odom_to_sensor);
    reference_initialized_ = true;
  }
  *accumulated_cloud_ += *scan;
}

void SmallGicpRelocalizationNode::performRegistration()
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  Eigen::Isometry3d camera_to_sensor, odom_to_sensor, map_to_reference;
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    if (accumulated_cloud_->empty()) {
      RCLCPP_DEBUG(this->get_logger(), "No accumulated points to process.");
      return;
    }
    cloud->swap(*accumulated_cloud_);
    camera_to_sensor = current_camera_to_sensor_;
    odom_to_sensor = current_odom_to_sensor_;
    map_to_reference = map_to_reference_;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *cloud, registered_leaf_size_);
  if (!source_ || source_->empty()) {
    RCLCPP_WARN(this->get_logger(), "Ignoring invalid input cloud: no usable downsampled points");
    return;
  }

  // The accumulated clouds share the live camera_init frame. Each estimate
  // is composed with sensor poses from the exact latest cloud stamp.

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  source_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source_, small_gicp::KdTreeBuilderOMP(num_threads_));

  if (!source_ || !source_tree_) {
    return;
  }

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = 30;
  register_->optimizer.verbose = false;

  Eigen::Isometry3d initial_guess;
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    initial_guess = state_estimation_topic_.empty()
                      ? previous_result_t_
                      : map_to_reference.inverse() * previous_result_t_ * odom_to_sensor *
                          camera_to_sensor.inverse();
  }
  auto result = register_->align(*target_, *source_, *target_tree_, initial_guess);

  RCLCPP_DEBUG(
    this->get_logger(), "GICP result: converged=%s target=%zu source=%zu error=%.6f",
    result.converged ? "true" : "false", target_ ? target_->size() : 0,
    source_ ? source_->size() : 0, result.error);

  if (result.converged) {
    const Eigen::Isometry3d candidate_transform =
      state_estimation_topic_.empty()
        ? result.T_target_source
        : composeMapToOdom(
            map_to_reference, result.T_target_source, camera_to_sensor, odom_to_sensor);
    const Eigen::Vector3d candidate_translation = candidate_transform.translation();
    const double candidate_yaw =
      std::atan2(candidate_transform.linear()(1, 0), candidate_transform.linear()(0, 0));
    const double translation_jump =
      (candidate_translation - previous_result_t_.translation()).norm();
    const double yaw_jump = std::abs(
      std::atan2(std::sin(candidate_yaw), std::cos(candidate_yaw)) -
      std::atan2(previous_result_t_.linear()(1, 0), previous_result_t_.linear()(0, 0)));
    if (translation_jump > 1.0 || yaw_jump > 0.5) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejecting implausible GICP correction: translation_jump=%.3f yaw_jump=%.3f",
        translation_jump, yaw_jump);
      return;
    }
    if (!candidate_transform.matrix().allFinite() || result.num_inliers == 0) {
      return;
    }
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Accepted GICP: inliers=%zu source=%zu map_odom=(%.4f, %.4f, %.4f)", result.num_inliers,
      source_->size(), candidate_translation.x(), candidate_translation.y(), candidate_yaw);
    std::lock_guard<std::mutex> lock(result_mutex_);
    result_t_ = previous_result_t_ = candidate_transform;
    if (planar_output_) {
      const double yaw = std::atan2(result_t_.linear()(1, 0), result_t_.linear()(0, 0));
      result_t_.translation().z() = 0.0;
      result_t_.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      previous_result_t_ = result_t_;
    }
    std_msgs::msg::Bool accepted;
    accepted.data = true;
    registration_accepted_pub_->publish(accepted);
  } else {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "GICP did not converge: target=%zu source=%zu frame=%s initial=(%.3f, %.3f, %.3f)",
      target_ ? target_->size() : 0, source_ ? source_->size() : 0, current_scan_frame_id_.c_str(),
      initial_guess.translation().x(), initial_guess.translation().y(),
      initial_guess.translation().z());
  }
}

void SmallGicpRelocalizationNode::publishTransform()
{
  Eigen::Isometry3d result;
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    result = result_t_;
  }
  if (result.matrix().isZero()) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = this->now();
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = result.translation();
  const Eigen::Quaterniond rotation(result.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, current_scan_frame_id_, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    std::lock_guard<std::mutex> lock(result_mutex_);
    previous_result_t_ = result_t_ = map_to_odom;
    registration_accepted_pub_->publish(std_msgs::msg::Bool());
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), current_scan_frame_id_.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
