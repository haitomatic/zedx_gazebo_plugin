# ZED X Gazebo Plugin

Gazebo plugin for simulating the Stereolabs ZED X stereo camera with depth perception and IMU.

## Overview

This plugin simulates the ZED X stereo camera in Gazebo, providing:
- **Stereo RGB images** (left and right cameras)
- **Depth perception** (aligned to left camera)
- **Camera intrinsics** (camera_info messages)
- **Optional IMU data** (industrial-grade 6-axis IMU simulation)

## Depth Generation: ZED X vs RealSense

```
┌─────────────────────────────────────────────────────────────────┐
│                    ZED X Gazebo Simulation                      │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│  ┌──────────────┐                                              │
│  │  Left RGB    │ ───► /zed/zed_node/rgb/color/rect/image     │
│  │   Camera     │                                              │
│  │ (simulated)  │      ┌─────────────────────┐                │
│  └──────────────┘      │  Point Cloud Gen    │                │
│                   ┌───►│  (depth + RGB)      │                │
│                   │    └─────────────────────┘                │
│                   │              │                             │
│  ┌──────────────┐ │              ▼                             │
│  │ Depth Camera │ ├──► /zed/zed_node/depth/depth_registered   │
│  │  (Gazebo)    │ │                                            │
│  │ Simulates    │ └──► /zed/zed_node/point_cloud/             │
│  │ stereo output│         cloud_registered                    │
│  └──────────────┘                                              │
│                                                                 │
│  Right camera: NOT simulated (depth from Gazebo, not stereo)   │
│                                                                 │
│  Hardware: 1× RGB sensor + 1× depth sensor (Gazebo)           │
│  Output: Matches real ZED X SDK topics                        │
└─────────────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────────────┐
│                Real ZED X Hardware (for comparison)             │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│  ┌──────────┐                              ┌──────────┐        │
│  │ Left RGB │ ──┐                      ┌── │Right RGB │        │
│  │  Camera  │   │                      │   │  Camera  │        │
│  └──────────┘   │  Stereo Matching     │   └──────────┘        │
│                 └─► Algorithm (SW) ────┘                        │
│                          │                                      │
│                          ├──► Depth Output                      │
│                          │                                      │
│                          └──► Point Cloud                       │
│                                                                 │
│  Hardware: 2× RGB sensors (120mm baseline)                     │
└─────────────────────────────────────────────────────────────────┘
```

┌─────────────────────────────────────────────────────────────────┐
│              RealSense D435 (Active IR Stereo)                  │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│  ┌────────────┐                                                │
│  │IR Projector│ ───► Structured Light Pattern                  │
│  └────────────┘              │                                 │
│                              ▼                                 │
│  ┌─────────┐           ┌──────────┐         ┌─────────┐       │
│  │ IRED1   │ ──┐       │  Scene   │     ┌── │ IRED2   │       │
│  │(IR Cam) │   │       └──────────┘     │   │(IR Cam) │       │
│  └─────────┘   │                        │   └─────────┘       │
│                └─► Stereo Matching  ────┘                      │
│                        (on IR)                                 │
│                          │                                     │
│                          ▼                                     │
│  ┌─────────┐      Depth Map Output                            │
│  │RGB Cam  │ ──► Color Image (separate)                       │
│  └─────────┘                                                   │
│                                                                │
│  Hardware: 2× IR sensors + IR projector + 1× RGB              │
│  Pros: Works in low-light/textureless scenes                  │
│  Cons: IR interference issues, indoor-focused                 │
└─────────────────────────────────────────────────────────────────┘
```

### **ZED X (Passive Stereo Vision)**
The ZED X uses **passive stereo** to compute depth:
1. **Left RGB + Right RGB cameras** capture the scene simultaneously
2. **Stereo matching algorithm** finds corresponding pixels between left/right images
3. **Disparity map** is computed from pixel offsets
4. **Depth** is calculated: `depth = (focal_length × baseline) / disparity`
5. **Requires textured scenes** - no IR projector

**Physical sensors:** 2× RGB cameras (no IR emitters)

### **RealSense D435 (Active IR Stereo)**
RealSense uses **active stereo** with structured light:
1. **IR projector** emits structured light pattern
2. **IRED1 + IRED2 cameras** capture the IR pattern
3. **Stereo matching** on IR images (works in low-light/textureless scenes)
4. **RGB camera** is separate (not used for depth)

**Physical sensors:** 2× IR cameras + 1× IR projector + 1× RGB camera

### **Simulation Approach**
In Gazebo, for efficiency and realism:
- We use a **depth camera sensor** (GPU-accelerated) to simulate the depth OUTPUT
- This represents the result of ZED's stereo matching algorithm
- **No right camera simulation**: Depth is directly generated by Gazebo (not from stereo matching)
- **Why?**
  - Real stereo matching is computationally expensive
  - Applications only care about the depth result, not the algorithm
  - Gazebo's depth sensor provides physically accurate depth
- The depth range and characteristics match real ZED X specs
- Point cloud combines depth + left RGB for colored 3D output

## ZED X Specifications

- **Resolution**: 2 x (1920x1200) @ 60fps
- **Sensor**: 2.3MP Global Shutter
- **Depth Range**:
  - 2.2mm lens: 0.2m - 20m
  - 4mm lens: 1.0m - 35m
- **Baseline**: 120mm
- **Depth Technology**: Passive stereo vision (RGB-based)
- **IMU**: Built-in industrial grade (optional simulation)

## Dependencies

- ROS 2 (Jazzy or later)
- Gazebo Classic 11 or Gazebo Harmonic
- gazebo_ros
- image_transport
- camera_info_manager

## Installation

```bash
cd ~/haito_dev/ros2_ws
colcon build --packages-select zedx_gazebo_plugin
source install/setup.bash
```

## Usage

### URDF/xacro Integration

Add the ZED X plugin to your robot's URDF:

```xml
<gazebo reference="zed_camera_center">
  <sensor type="multicamera" name="zedx_stereo_camera">
    <update_rate>60.0</update_rate>
    <plugin name="zedx_camera_controller" filename="libzedx_gazebo_plugin.so">
      <!-- Camera prefix for topics -->
      <prefix>zed</prefix>

      <!-- Image resolution (ZED X: 1920x1200) -->
      <imageWidth>1920</imageWidth>
      <imageHeight>1200</imageHeight>

      <!-- Depth range (2.2mm lens) -->
      <depthNearClip>0.2</depthNearClip>
      <depthFarClip>20.0</depthFarClip>

      <!-- Stereo baseline (120mm for ZED X) -->
      <baseline>0.12</baseline>

      <!-- Update rate -->
      <updateRate>60.0</updateRate>

      <!-- IMU (optional) -->
      <enableIMU>true</enableIMU>
      <imuRate>100.0</imuRate>
    </plugin>

    <!-- Left camera -->
    <camera name="left">
      <horizontal_fov>1.91986</horizontal_fov> <!-- ~110 degrees -->
      <image>
        <width>1920</width>
        <height>1200</height>
        <format>R8G8B8</format>
      </image>
      <clip>
        <near>0.1</near>
        <far>100</far>
      </clip>
      <noise>
        <type>gaussian</type>
        <mean>0.0</mean>
        <stddev>0.007</stddev>
      </noise>
    </camera>

    <!-- Right camera -->
    <camera name="right">
      <pose>0 -0.12 0 0 0 0</pose> <!-- 120mm baseline -->
      <horizontal_fov>1.91986</horizontal_fov>
      <image>
        <width>1920</width>
        <height>1200</height>
        <format>R8G8B8</format>
      </image>
      <clip>
        <near>0.1</near>
        <far>100</far>
      </clip>
      <noise>
        <type>gaussian</type>
        <mean>0.0</mean>
        <stddev>0.007</stddev>
      </noise>
    </camera>
  </sensor>
</gazebo>

<!-- Add depth camera for depth perception -->
<gazebo reference="zed_left_camera_optical_frame">
  <sensor type="depth" name="zedx_depth_camera">
    <update_rate>60.0</update_rate>
    <camera>
      <horizontal_fov>1.91986</horizontal_fov>
      <image>
        <width>1920</width>
        <height>1200</height>
        <format>R8G8B8</format>
      </image>
      <clip>
        <near>0.2</near>
        <far>20.0</far>
      </clip>
    </camera>
  </sensor>
</gazebo>
```

### Published Topics

When using prefix `zed` (matching ZED ROS2 wrapper):

**Essential Outputs (matching real ZED SDK):**
- `/zed/zed_node/rgb/color/rect/image` - Left camera RGB image (rectified)
- `/zed/zed_node/rgb/camera_info` - Left camera intrinsics
- `/zed/zed_node/depth/depth_registered` - Depth image (aligned to left camera, 32-bit float meters)
- `/zed/zed_node/depth/camera_info` - Depth camera intrinsics
- `/zed/zed_node/point_cloud/cloud_registered` - Colored point cloud (PointCloud2, XYZ+RGB)

**Optional:**
- `/zed/zed_node/imu/data` - IMU data (if `enableIMU=true`)

**Camera Frames (matching ZED ROS2 wrapper):**
- `zed_camera_link` - Camera mounting point
- `zed_camera_center` - Camera center
- `zed_left_camera_frame` - Left camera frame
- `zed_left_camera_optical_frame` - Left optical frame (ROS convention)
- `zed_right_camera_frame` - Right camera frame (internal use)
- `zed_right_camera_optical_frame` - Right optical frame (internal use)

**Note:** Right camera image is NOT published externally (used only for internal stereo matching simulation)

### Configuration Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `prefix` | string | `"zed"` | Topic namespace prefix |
| `imageWidth` | int | `1920` | Image width in pixels |
| `imageHeight` | int | `1200` | Image height in pixels |
| `depthNearClip` | double | `0.2` | Minimum depth range (meters) |
| `depthFarClip` | double | `20.0` | Maximum depth range (meters) |
| `baseline` | double | `0.12` | Stereo baseline (meters) |
| `updateRate` | double | `60.0` | Camera update rate (Hz) |
| `enableIMU` | bool | `false` | Enable IMU simulation |
| `imuRate` | double | `100.0` | IMU update rate (Hz) |

### Lens Options

**2.2mm lens (wide angle)**:
```xml
<depthNearClip>0.2</depthNearClip>
<depthFarClip>20.0</depthFarClip>
<horizontal_fov>1.91986</horizontal_fov> <!-- ~110° -->
```

**4mm lens (standard)**:
```xml
<depthNearClip>1.0</depthNearClip>
<depthFarClip>35.0</depthFarClip>
<horizontal_fov>1.39626</horizontal_fov> <!-- ~80° -->
```

## Testing

### View camera streams in RViz2:

```bash
# Launch your Gazebo simulation
ros2 launch jaska_gazebo_sim jaska_empty_world.launch.py

# In another terminal, launch RViz2
rviz2

# Add displays (matching real ZED topics):
# - Image: /zed/zed_node/rgb/color/rect/image
# - Image: /zed/zed_node/stereo/color/rect/image
# - Image: /zed/zed_node/depth/depth_registered
# - PointCloud2: /zed/zed_node/point_cloud/cloud_registered
# - Imu: /zed/zed_node/imu/data (if enabled)
```

### List published topics:

```bash
ros2 topic list | grep zed
```

### View camera info:

```bash
ros2 topic echo /zed/left/camera_info
```

## Integration with ZED ROS 2 Wrapper

This plugin is designed to be compatible with the official ZED ROS 2 wrapper topics and frame names. You can test your code in simulation and deploy on real hardware without changes.

## License

Apache 2.0

## Author

RoboGarage

## References

- [Stereolabs ZED X](https://www.stereolabs.com/products/zed-x)
- [ZED ROS 2 Wrapper](https://github.com/stereolabs/zed-ros2-wrapper)
