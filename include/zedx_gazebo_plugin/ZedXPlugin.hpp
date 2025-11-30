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

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/rendering/DepthCamera.hh>
#include <gazebo/sensors/sensors.hh>

#include <memory>
#include <string>

namespace gazebo
{
/// \brief A plugin that simulates ZED X stereo camera streams.
/**
 * ZED X Specifications:
 * - Resolution: 2 x (1920x1200) @ 60fps
 * - Sensor: 2.3MP Global Shutter
 * - Depth Range: 0.2m - 20m (2.2mm lens) or 1.0m - 35m (4mm lens)
 * - Baseline: 120mm
 * - IMU: Built-in industrial grade
 *
 * Depth Generation Method:
 * Unlike RealSense (active IR stereo), ZED X uses PASSIVE STEREO:
 * - Left RGB + Right RGB cameras capture scene
 * - Stereo matching algorithm computes disparity from RGB images
 * - Depth = (focal_length * baseline) / disparity
 * - Requires textured scenes (no IR projector)
 *
 * In Gazebo simulation:
 * - We use a depth camera sensor for efficiency (GPU-accelerated)
 * - This simulates the OUTPUT of ZED's stereo matching
 * - No actual right camera simulation needed (depth is directly generated)
 * - Point cloud is created from depth + left RGB color
 */
class ZedXPlugin : public ModelPlugin
{
public:
  /// \brief Constructor.
  ZedXPlugin();

  /// \brief Destructor.
  virtual ~ZedXPlugin();

  /// \brief Load the plugin
  virtual void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf);

protected:
  /// \brief Update the controller
  virtual void OnUpdate();

  /// \brief Pointer to the model containing the plugin
  physics::ModelPtr model;

  /// \brief Pointer to the world
  physics::WorldPtr world;

  /// \brief Pointer to the depth camera
  /// Note: In real ZED X, depth is computed from left+right RGB stereo matching.
  /// In simulation, we use Gazebo's depth camera for GPU-accelerated depth generation.
  /// This simulates the OUTPUT of ZED's stereo algorithm, not the physical mechanism.
  rendering::DepthCameraPtr depthCam;

  /// \brief Pointer to the left RGB camera (main color camera)
  rendering::CameraPtr leftCam;

  /// \brief Pointer to the update event connection
  event::ConnectionPtr updateConnection;

  /// \brief Camera sensors
  sensors::DepthCameraSensorPtr depthSensor;     // Simulates stereo-computed depth output
  sensors::CameraSensorPtr leftSensor;           // Left RGB camera

  /// \brief Image width (1920 for ZED X)
  unsigned int imageWidth;

  /// \brief Image height (1200 for ZED X)
  unsigned int imageHeight;

  /// \brief Depth camera near clip (0.2m for 2.2mm lens, 1.0m for 4mm lens)
  double depthNearClip;

  /// \brief Depth camera far clip (20m for 2.2mm lens, 35m for 4mm lens)
  double depthFarClip;

  /// \brief Camera update rate (60 Hz for ZED X)
  double updateRate;

  /// \brief Stereo baseline (120mm for ZED X)
  double baseline;

  /// \brief Camera prefix for topics
  std::string prefix;

  /// \brief Camera parameters structure
  struct CameraParams
  {
    std::string camera_name;
    std::string topic_name;
    std::string optical_frame;
  };

  /// \brief Left camera name
  static constexpr const char * LEFT_CAMERA_NAME = "left";

  /// \brief Depth camera name
  static constexpr const char * DEPTH_CAMERA_NAME = "depth";

  /// \brief Point cloud name
  static constexpr const char * POINTCLOUD_NAME = "pointcloud";

  /// \brief Map of camera parameters
  std::map<std::string, CameraParams> cameraParamsMap_;

  /// \brief Get camera name
  std::string GetHandle() const { return this->prefix; }
};

}  // namespace gazebo
