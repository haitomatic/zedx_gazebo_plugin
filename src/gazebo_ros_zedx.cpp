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

#include "zedx_gazebo_plugin/gazebo_ros_zedx.hpp"

#include <sensor_msgs/fill_image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_modifier.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace
{
/// \brief Extract camera name from full sensor name
std::string extractCameraName(const std::string & name)
{
  std::string local_name = name;
  auto pos = local_name.rfind("::");
  if (pos != std::string::npos) {
    local_name = local_name.substr(pos + 2);
  }
  return local_name;
}

/// \brief Create CameraInfo message from image and FOV
sensor_msgs::msg::CameraInfo cameraInfo(
  const sensor_msgs::msg::Image & image,
  float horizontal_fov)
{
  sensor_msgs::msg::CameraInfo info_msg;

  info_msg.header = image.header;
  info_msg.height = image.height;
  info_msg.width = image.width;

  float focal_length = (image.width / 2.0) / tan(horizontal_fov / 2.0);

  info_msg.k[0] = focal_length;  // fx
  info_msg.k[2] = image.width / 2.0;  // cx
  info_msg.k[4] = focal_length;  // fy
  info_msg.k[5] = image.height / 2.0;  // cy
  info_msg.k[8] = 1.0;

  info_msg.p[0] = info_msg.k[0];  // fx
  info_msg.p[2] = info_msg.k[2];  // cx
  info_msg.p[5] = info_msg.k[4];  // fy
  info_msg.p[6] = info_msg.k[5];  // cy
  info_msg.p[10] = 1.0;

  info_msg.distortion_model = "plumb_bob";
  info_msg.d.resize(5, 0.0);

  return info_msg;
}
}  // namespace

namespace gazebo
{

// Register the plugin
GZ_REGISTER_MODEL_PLUGIN(GazeboRosZedX)

GazeboRosZedX::GazeboRosZedX()
  : enable_imu_(false),
    imu_rate_(100.0)
{
}

GazeboRosZedX::~GazeboRosZedX()
{
  if (this->node_) {
    RCLCPP_INFO(this->node_->get_logger(), "ZED X Gazebo plugin unloaded");
  }
}

void GazeboRosZedX::Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
{
  // Load base plugin
  ZedXPlugin::Load(_model, _sdf);

  // Create ROS node
  std::string node_name = "gazebo_zedx";
  node_name += this->prefix.empty() ? "" : "_" + this->prefix;
  this->node_ = rclcpp::Node::make_shared(node_name);

  // Check if ROS is initialized
  if (!rclcpp::ok()) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "A ROS node for Gazebo has not been initialized. "
      "Unable to load plugin. "
      "Load the Gazebo system plugin 'libgazebo_ros_api_plugin.so' "
      "in the gazebo_ros package");
    return;
  }

  RCLCPP_INFO(node_->get_logger(), "ZED X Gazebo ROS plugin loading...");

  // Read IMU parameters
  if (_sdf->HasElement("enableIMU")) {
    this->enable_imu_ = _sdf->Get<bool>("enableIMU");
  }

  if (_sdf->HasElement("imuRate")) {
    this->imu_rate_ = _sdf->Get<double>("imuRate");
  }

  // Initialize camera info manager
  this->camera_info_manager_.reset(
    new camera_info_manager::CameraInfoManager(
      this->node_.get(), this->GetHandle()));

  // Create image transport publishers (matching ZED ROS2 wrapper topics)
  this->left_pub_ = image_transport::create_camera_publisher(
    this->node_.get(),
    prefix + "/" + cameraParamsMap_[LEFT_CAMERA_NAME].topic_name,
    rmw_qos_profile_sensor_data);

  this->depth_pub_ = image_transport::create_camera_publisher(
    this->node_.get(),
    prefix + "/" + cameraParamsMap_[DEPTH_CAMERA_NAME].topic_name,
    rmw_qos_profile_sensor_data);

  // Create point cloud publisher (matching ZED ROS2 wrapper topic)
  this->pointcloud_pub_ = this->node_->create_publisher<sensor_msgs::msg::PointCloud2>(
    prefix + "/" + cameraParamsMap_[POINTCLOUD_NAME].topic_name,
    rclcpp::QoS(rclcpp::SensorDataQoS()));

  // Create IMU publisher if enabled (matching ZED ROS2 wrapper topic)
  if (this->enable_imu_) {
    this->imu_pub_ = this->node_->create_publisher<sensor_msgs::msg::Imu>(
      prefix + "/zed_node/imu/data",
      rclcpp::QoS(rclcpp::SensorDataQoS()));

    RCLCPP_INFO(
      node_->get_logger(),
      "IMU simulation enabled at %0.1f Hz", this->imu_rate_);
  }

  // Initialize static TF broadcaster
  this->static_tf_broadcaster_ =
    std::make_shared<tf2_ros::StaticTransformBroadcaster>(this->node_);

  RCLCPP_INFO(
    node_->get_logger(),
    "ZED X Gazebo ROS plugin loaded successfully");
  RCLCPP_INFO(
    node_->get_logger(),
    "Publishing on topics:");
  RCLCPP_INFO(
    node_->get_logger(),
    "  - %s/%s", prefix.c_str(),
    cameraParamsMap_[LEFT_CAMERA_NAME].topic_name.c_str());
  RCLCPP_INFO(
    node_->get_logger(),
    "  - %s/%s", prefix.c_str(),
    cameraParamsMap_[DEPTH_CAMERA_NAME].topic_name.c_str());
  RCLCPP_INFO(
    node_->get_logger(),
    "  - %s/%s", prefix.c_str(),
    cameraParamsMap_[POINTCLOUD_NAME].topic_name.c_str());
}

void GazeboRosZedX::OnNewFrame(
  const rendering::CameraPtr cam,
  const transport::PublisherPtr pub)
{
  common::Time current_time = this->world->SimTime();

  // Identify camera
  std::string camera_id = extractCameraName(cam->Name());

  // Only publish left camera (right is internal use only)
  if (camera_id != LEFT_CAMERA_NAME) {
    return;
  }

  // Fill image message
  this->image_msg_.header.frame_id =
    this->cameraParamsMap_[camera_id].optical_frame;
  this->image_msg_.header.stamp.sec = current_time.sec;
  this->image_msg_.header.stamp.nanosec = current_time.nsec;

  // Set image encoding (RGB8 for color cameras)
  const std::map<std::string, std::string> supported_image_encodings = {
    {"RGB_INT8", sensor_msgs::image_encodings::RGB8},
    {"L_INT8", sensor_msgs::image_encodings::MONO8}
  };

  const auto pixel_format = supported_image_encodings.at(cam->ImageFormat());

  // Copy from simulation image to ROS msg
  sensor_msgs::fillImage(
    this->image_msg_,
    pixel_format,
    cam->ImageHeight(),
    cam->ImageWidth(),
    cam->ImageDepth() * cam->ImageWidth(),
    reinterpret_cast<const void *>(cam->ImageData()));

  // Create camera info
  auto camera_info_msg = cameraInfo(this->image_msg_, cam->HFOV().Radian());

  // Publish left camera
  this->left_pub_.publish(this->image_msg_, camera_info_msg);
}

void GazeboRosZedX::OnNewDepthFrame()
{
  if (!this->depthCam) {
    return;
  }

  common::Time current_time = this->world->SimTime();

  // Publish depth image if subscribers exist
  if (this->depth_pub_.getNumSubscribers() > 0) {
    // Fill depth image message
    this->depth_msg_.header.frame_id =
      this->cameraParamsMap_[DEPTH_CAMERA_NAME].optical_frame;
    this->depth_msg_.header.stamp.sec = current_time.sec;
    this->depth_msg_.header.stamp.nanosec = current_time.nsec;

    // ZED X depth is in meters, 32-bit float
    sensor_msgs::fillImage(
      this->depth_msg_,
      sensor_msgs::image_encodings::TYPE_32FC1,
      this->depthCam->ImageHeight(),
      this->depthCam->ImageWidth(),
      4 * this->depthCam->ImageWidth(),  // 4 bytes per pixel (float32)
      reinterpret_cast<const void *>(this->depthCam->DepthData()));

    // Create camera info for depth
    auto depth_info_msg = cameraInfo(this->depth_msg_, this->depthCam->HFOV().Radian());

    // Publish depth
    this->depth_pub_.publish(this->depth_msg_, depth_info_msg);
  }

  // Publish point cloud if subscribers exist
  if (this->pointcloud_pub_->get_subscription_count() > 0) {
    // Fill point cloud header
    this->pointcloud_msg_.header.frame_id =
      this->cameraParamsMap_[POINTCLOUD_NAME].optical_frame;
    this->pointcloud_msg_.header.stamp.sec = current_time.sec;
    this->pointcloud_msg_.header.stamp.nanosec = current_time.nsec;

    // Set up point cloud fields (XYZ + RGB)
    sensor_msgs::PointCloud2Modifier pcd_modifier(this->pointcloud_msg_);
    pcd_modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    pcd_modifier.resize(this->depthCam->ImageHeight() * this->depthCam->ImageWidth());

    // Get depth and color data
    const float* depthData = this->depthCam->DepthData();
    const unsigned char* colorData = this->leftCam ? this->leftCam->ImageData() : nullptr;

    // Camera intrinsics
    double hfov = this->depthCam->HFOV().Radian();
    double focal_length = (this->depthCam->ImageWidth() / 2.0) / tan(hfov / 2.0);
    double cx = this->depthCam->ImageWidth() / 2.0;
    double cy = this->depthCam->ImageHeight() / 2.0;

    // Fill point cloud
    sensor_msgs::PointCloud2Iterator<float> iter_x(this->pointcloud_msg_, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(this->pointcloud_msg_, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(this->pointcloud_msg_, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(this->pointcloud_msg_, "r");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(this->pointcloud_msg_, "g");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(this->pointcloud_msg_, "b");

    for (uint32_t j = 0; j < this->depthCam->ImageHeight(); ++j) {
      for (uint32_t i = 0; i < this->depthCam->ImageWidth(); ++i) {
        uint32_t index = j * this->depthCam->ImageWidth() + i;
        float depth = depthData[index];

        // Calculate 3D point from depth
        if (depth > this->depthNearClip && depth < this->depthFarClip) {
          *iter_z = depth;
          *iter_x = (i - cx) * depth / focal_length;
          *iter_y = (j - cy) * depth / focal_length;
        } else {
          // Invalid depth
          *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
        }

        // Add color if available
        if (colorData) {
          uint32_t color_index = index * 3;  // RGB format
          *iter_r = colorData[color_index];
          *iter_g = colorData[color_index + 1];
          *iter_b = colorData[color_index + 2];
        } else {
          *iter_r = *iter_g = *iter_b = 255;  // White if no color
        }

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_r;
        ++iter_g;
        ++iter_b;
      }
    }

    this->pointcloud_msg_.is_dense = false;  // Has NaN values
    this->pointcloud_pub_->publish(this->pointcloud_msg_);
  }

  // Publish IMU data if enabled
  if (this->enable_imu_) {
    double dt = (current_time - this->last_imu_time_).Double();
    if (dt >= (1.0 / this->imu_rate_)) {
      this->imu_msg_.header.frame_id = this->prefix + "_imu_link";
      this->imu_msg_.header.stamp.sec = current_time.sec;
      this->imu_msg_.header.stamp.nanosec = current_time.nsec;

      // Get model pose for orientation
      auto model_pose = this->model->WorldPose();
      this->imu_msg_.orientation.x = model_pose.Rot().X();
      this->imu_msg_.orientation.y = model_pose.Rot().Y();
      this->imu_msg_.orientation.z = model_pose.Rot().Z();
      this->imu_msg_.orientation.w = model_pose.Rot().W();

      // Get linear acceleration
      auto linear_accel = this->model->RelativeLinearAccel();
      this->imu_msg_.linear_acceleration.x = linear_accel.X();
      this->imu_msg_.linear_acceleration.y = linear_accel.Y();
      this->imu_msg_.linear_acceleration.z = linear_accel.Z();

      // Get angular velocity
      auto angular_vel = this->model->RelativeAngularVel();
      this->imu_msg_.angular_velocity.x = angular_vel.X();
      this->imu_msg_.angular_velocity.y = angular_vel.Y();
      this->imu_msg_.angular_velocity.z = angular_vel.Z();

      this->imu_pub_->publish(this->imu_msg_);
      this->last_imu_time_ = current_time;
    }
  }
}

}  // namespace gazebo
