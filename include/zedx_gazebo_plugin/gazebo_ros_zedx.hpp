// Copyright (c) 2024 RoboGarage. All rights reserved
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

#pragma once

#include <memory>
#include <string>

#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "zedx_gazebo_plugin/ZedXPlugin.hpp"

namespace gazebo
{
/// \brief A ROS wrapper for the ZED X camera plugin
/**
 * Publishes (matching ZED ROS2 wrapper topics):
 * - /zed/zed_node/rgb/color/rect/image (sensor_msgs/Image) - Left RGB
 * - /zed/zed_node/rgb/camera_info (sensor_msgs/CameraInfo)
 * - /zed/zed_node/depth/depth_registered (sensor_msgs/Image)
 * - /zed/zed_node/depth/camera_info (sensor_msgs/CameraInfo)
 * - /zed/zed_node/point_cloud/cloud_registered (sensor_msgs/PointCloud2)
 * - /zed/zed_node/imu/data (sensor_msgs/Imu) - optional
 *
 * Note: Right camera image is NOT published (internal use only for stereo matching)
 */
class GazeboRosZedX : public ZedXPlugin
{
public:
  /// \brief Constructor.
  GazeboRosZedX();

  /// \brief Destructor.
  virtual ~GazeboRosZedX();

  /// \brief Load the plugin.
  virtual void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf);

protected:
  /// \brief Callback for new depth frame
  virtual void OnNewDepthFrame();

  /// \brief Callback for new camera frame
  virtual void OnNewFrame(
    const rendering::CameraPtr cam,
    const transport::PublisherPtr pub);

  /// \brief Camera info manager for intrinsics
  boost::shared_ptr<camera_info_manager::CameraInfoManager>
  camera_info_manager_;

  /// \brief ROS node
  rclcpp::Node::SharedPtr node_;

  /// \brief Image transport publishers
  image_transport::CameraPublisher left_pub_;   // Left RGB camera
  image_transport::CameraPublisher depth_pub_;  // Depth image

  /// \brief Point cloud publisher
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;

  /// \brief IMU publisher (optional)
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

  /// \brief Static TF broadcaster for camera frames
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  /// \brief Image messages
  sensor_msgs::msg::Image image_msg_;
  sensor_msgs::msg::Image depth_msg_;

  /// \brief Point cloud message
  sensor_msgs::msg::PointCloud2 pointcloud_msg_;

  /// \brief IMU message
  sensor_msgs::msg::Imu imu_msg_;

  /// \brief Enable IMU simulation
  bool enable_imu_;

  /// \brief IMU update rate (100 Hz typical for ZED X)
  double imu_rate_;

  /// \brief Last IMU update time
  common::Time last_imu_time_;
};

}  // namespace gazebo
