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

#include "zedx_gazebo_plugin/ZedXPlugin.hpp"

#include <gazebo/sensors/Sensor.hh>
#include <gazebo/sensors/CameraSensor.hh>
#include <gazebo/sensors/SensorTypes.hh>

#include <sdf/sdf.hh>

namespace gazebo
{

ZedXPlugin::ZedXPlugin()
  : imageWidth(1920),
    imageHeight(1200),
    depthNearClip(0.2),   // Default for 2.2mm lens
    depthFarClip(20.0),   // Default for 2.2mm lens
    updateRate(60.0),
    baseline(0.12)        // 120mm baseline
{
}

ZedXPlugin::~ZedXPlugin()
{
}

void ZedXPlugin::Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
{
  this->model = _model;
  this->world = this->model->GetWorld();

  // Read SDF parameters
  if (_sdf->HasElement("prefix"))
  {
    this->prefix = _sdf->Get<std::string>("prefix");
  }
  else
  {
    this->prefix = "zed";
  }

  if (_sdf->HasElement("imageWidth"))
  {
    this->imageWidth = _sdf->Get<unsigned int>("imageWidth");
  }

  if (_sdf->HasElement("imageHeight"))
  {
    this->imageHeight = _sdf->Get<unsigned int>("imageHeight");
  }

  if (_sdf->HasElement("depthNearClip"))
  {
    this->depthNearClip = _sdf->Get<double>("depthNearClip");
  }

  if (_sdf->HasElement("depthFarClip"))
  {
    this->depthFarClip = _sdf->Get<double>("depthFarClip");
  }

  if (_sdf->HasElement("updateRate"))
  {
    this->updateRate = _sdf->Get<double>("updateRate");
  }

  if (_sdf->HasElement("baseline"))
  {
    this->baseline = _sdf->Get<double>("baseline");
  }

  // Initialize camera parameters (matching ZED ROS2 wrapper topic structure)
  cameraParamsMap_[LEFT_CAMERA_NAME] = {
    .camera_name = "left",
    .topic_name = "zed_node/rgb/color/rect/image",
    .optical_frame = this->prefix + "_left_camera_optical_frame"
  };

  cameraParamsMap_[DEPTH_CAMERA_NAME] = {
    .camera_name = "depth",
    .topic_name = "zed_node/depth/depth_registered",
    .optical_frame = this->prefix + "_left_camera_optical_frame"  // Depth aligned to left
  };

  cameraParamsMap_[POINTCLOUD_NAME] = {
    .camera_name = "pointcloud",
    .topic_name = "zed_node/point_cloud/cloud_registered",
    .optical_frame = this->prefix + "_left_camera_optical_frame"
  };

  gzmsg << "ZED X Gazebo Plugin loaded for model: " << _model->GetName() << std::endl;
  gzmsg << "  Prefix: " << this->prefix << std::endl;
  gzmsg << "  Resolution: " << this->imageWidth << "x" << this->imageHeight << std::endl;
  gzmsg << "  Depth range: " << this->depthNearClip << "m - " << this->depthFarClip << "m" << std::endl;
  gzmsg << "  Baseline: " << this->baseline << "m" << std::endl;
  gzmsg << "  Update rate: " << this->updateRate << " Hz" << std::endl;
}

void ZedXPlugin::OnUpdate()
{
  // Update logic (handled by derived class)
}

}  // namespace gazebo
