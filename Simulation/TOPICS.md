# Simulation topic contract

Only topics present on the real car are public actuation interfaces. The real
`smart_can_stuff/ros2can_node` converts commands to raw frames, SocketCAN moves
them over `vcan0`, and the Gazebo model plugin acts as the vehicle ECU.
Feedback returns through the real `smart_can_stuff/can2ros_node`.
Publishing `/cmd_vel`, `/simulation/internal/cmd_vel`, or
`/beemobs/steering_target_value` does not control this simulation; none of
those topics is created by the vehicle plant.

## Real-car-compatible vehicle and CAN

| Topic | Type |
|---|---|
| `/beemobs/rc_unittoOmux` | `smart_can_msgs/msg/Rcunittoomux` |
| `/beemobs/RC_THRT_DATA` | `smart_can_msgs/msg/Rcthrtdata` |
| `/beemobs/AUTONOMOUS_BrakePedalControl` | `smart_can_msgs/msg/Autonomousbrakepedalcontrol` |
| `/beemobs/AUTONOMOUS_HB_MotorControl` | `smart_can_msgs/msg/Autonomoushbmotorcontrol` |
| `/beemobs/AUTONOMOUS_SteeringMot_Control` | `smart_can_msgs/msg/Autonomoussteeringmotcontrol` |
| `/beemobs/AutonomousHeardBit` | `smart_can_msgs/msg/Autonomousheardbit` |
| `/beemobs/FB_MotorDriver` | `smart_can_msgs/msg/Fbmotordriver` |
| `/beemobs/FB_OMUX_to_AUTONOMOUS` | `smart_can_msgs/msg/Fbomuxtoautonomous` |
| `/beemobs/FB_VehicleSpeed` | `smart_can_msgs/msg/Fbvehiclespeed` |
| `/beemobs/Feedback_SENSOR` | `smart_can_msgs/msg/Feedbacksensor` |
| `/beemobs/FeedbackSteeringAngle` | `smart_can_msgs/msg/Feedbacksteeringangle` |
| `/beemobs/snd_RCUnit_BrakeData` | `smart_can_msgs/msg/Sndrcunitbrakedata` |
| `/beemobs/snd_RCUnit_HandBrakeData` | `smart_can_msgs/msg/Sndrcunithandbrakedata` |
| `/beemobs/snd_RCUnit_SteeringData` | `smart_can_msgs/msg/Sndrcunitsteeringdata` |
| `/from_can_bus` | `can_msgs/msg/Frame` |
| `/to_can_bus` | `can_msgs/msg/Frame` |
| `/socket_can_receiver/transition_event` | `lifecycle_msgs/msg/TransitionEvent` |
| `/socket_can_sender/transition_event` | `lifecycle_msgs/msg/TransitionEvent` |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` |
| `/clicked_point` | `geometry_msgs/msg/PointStamped` |

`/to_can_bus` and `/from_can_bus` are bridge transport topics, not alternate
actuation APIs. Raw frames cross a real virtual SocketCAN device; the simulator
does not mirror decoded commands directly onto both topics.

Steering is an effort-controlled actuator on both systems. Software must
publish `/beemobs/AUTONOMOUS_SteeringMot_Control` and close the position loop
using `/beemobs/FeedbackSteeringAngle` and
`/beemobs/snd_RCUnit_SteeringData`.

The handbrake is a momentary motor actuator rather than a state setter.
`autonomous_hb_motstate` is sampled only while `autonomous_hb_moten=1`, and the
resulting mechanical state is latched.

## Simulation internals and diagnostics

These topics are not part of the real-car interface and must not be used by
portable vehicle software:

| Topic | Type | Purpose |
|---|---|---|
| `/distance` | `std_msgs/msg/Float32` | Gazebo odometry diagnostic |
| `/steer_angle` | `std_msgs/msg/Float32` | Simulated road-wheel angle diagnostic |
| `/gps/data` | `sensor_msgs/msg/NavSatFix` | Native Gazebo GPS input |
| `/gps/velocity` | `geometry_msgs/msg/Vector3Stamped` | Native Gazebo GPS velocity |
| `/odom` | `nav_msgs/msg/Odometry` | Native Gazebo plant feedback |

## Native sensors and INS aliases

| Topic | Type |
|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` |
| `/velodyne_points` | `sensor_msgs/msg/PointCloud2` |
| `/velodyne_packets` | `velodyne_msgs/msg/VelodyneScan` |
| `/imu/data` | `sensor_msgs/msg/Imu` |
| `/imu/acceleration` | `geometry_msgs/msg/Vector3Stamped` |
| `/imu/angular_velocity` | `geometry_msgs/msg/Vector3Stamped` |
| `/imu/dq` | `geometry_msgs/msg/QuaternionStamped` |
| `/imu/dv` | `geometry_msgs/msg/Vector3Stamped` |
| `/imu/mag` | `sensor_msgs/msg/MagneticField` |
| `/imu/time_ref` | `sensor_msgs/msg/TimeReference` |
| `/pressure` | `sensor_msgs/msg/FluidPressure` |
| `/temperature` | `sensor_msgs/msg/Temperature` |
| `/gps/data` | `sensor_msgs/msg/NavSatFix` |
| `/gps/velocity` | `geometry_msgs/msg/Vector3Stamped` |
| `/gnss` | `sensor_msgs/msg/NavSatFix` |
| `/filter/positionlla` | `geometry_msgs/msg/Vector3Stamped` |
| `/filter/quaternion` | `geometry_msgs/msg/QuaternionStamped` |
| `/filter/velocity` | `geometry_msgs/msg/Vector3Stamped` |
| `/filter/twist` | `geometry_msgs/msg/TwistStamped` |
| `/filter/free_acceleration` | `geometry_msgs/msg/Vector3Stamped` |
| `/odom` | `nav_msgs/msg/Odometry` |

## Gazebo stereo camera inputs

All image topics use `sensor_msgs/msg/Image`; camera-info topics use
`sensor_msgs/msg/CameraInfo`. `/zed/zed_node/depth/depth_info` uses
`zed_interfaces/msg/DepthInfoStamped`.

```text
/zed_cam/stereo_camera/left/image_raw
/zed_cam/stereo_camera/left/camera_info
/zed_cam/stereo_camera/right/image_raw
/zed_cam/stereo_camera/right/camera_info
```

## ZED compatibility outputs

Image topics (`sensor_msgs/msg/Image`):

```text
/zed/zed_node/left/image_rect_color
/zed/zed_node/left_gray/image_rect_gray
/zed/zed_node/left_raw/image_raw_color
/zed/zed_node/left_raw_gray/image_raw_gray
/zed/zed_node/right/image_rect_color
/zed/zed_node/right_gray/image_rect_gray
/zed/zed_node/right_raw/image_raw_color
/zed/zed_node/right_raw_gray/image_raw_gray
/zed/zed_node/rgb/image_rect_color
/zed/zed_node/rgb_gray/image_rect_gray
/zed/zed_node/rgb_raw/image_raw_color
/zed/zed_node/rgb_raw_gray/image_raw_gray
/zed/zed_node/stereo/image_rect_color
/zed/zed_node/stereo_raw/image_raw_color
/zed/zed_node/depth/depth_registered
/zed/zed_node/confidence/confidence_map
```

Camera information (`sensor_msgs/msg/CameraInfo`):

```text
/zed/zed_node/left/camera_info
/zed/zed_node/left_gray/camera_info
/zed/zed_node/left_raw/camera_info
/zed/zed_node/left_raw_gray/camera_info
/zed/zed_node/right/camera_info
/zed/zed_node/right_gray/camera_info
/zed/zed_node/right_raw/camera_info
/zed/zed_node/right_raw_gray/camera_info
/zed/zed_node/rgb/camera_info
/zed/zed_node/rgb_gray/camera_info
/zed/zed_node/rgb_raw/camera_info
/zed/zed_node/rgb_raw_gray/camera_info
/zed/zed_node/depth/camera_info
```

Other ZED topics:

| Topic | Type |
|---|---|
| `/zed/zed_node/imu/data` | `sensor_msgs/msg/Imu` |
| `/zed/zed_node/imu/data_raw` | `sensor_msgs/msg/Imu` |
| `/zed/zed_node/imu/mag` | `sensor_msgs/msg/MagneticField` |
| `/zed/zed_node/atm_press` | `sensor_msgs/msg/FluidPressure` |
| `/zed/zed_node/temperature/imu` | `sensor_msgs/msg/Temperature` |
| `/zed/zed_node/temperature/left` | `sensor_msgs/msg/Temperature` |
| `/zed/zed_node/temperature/right` | `sensor_msgs/msg/Temperature` |
| `/zed/zed_node/odom` | `nav_msgs/msg/Odometry` |
| `/zed/zed_node/pose` | `geometry_msgs/msg/PoseStamped` |
| `/zed/zed_node/pose/status` | `zed_interfaces/msg/PosTrackStatus` |
| `/zed/zed_node/pose_with_covariance` | `geometry_msgs/msg/PoseWithCovarianceStamped` |
| `/zed/zed_node/path_map` | `nav_msgs/msg/Path` |
| `/zed/zed_node/path_odom` | `nav_msgs/msg/Path` |
| `/zed/zed_node/point_cloud/cloud_registered` | `sensor_msgs/msg/PointCloud2` |
| `/zed/zed_node/disparity/disparity_image` | `stereo_msgs/msg/DisparityImage` |
| `/zed/joint_states` | `sensor_msgs/msg/JointState` |
| `/zed/plane` | `zed_interfaces/msg/PlaneStamped` |
| `/zed/plane_marker` | `visualization_msgs/msg/Marker` |
| `/zed/robot_description` | `std_msgs/msg/String` |
| `/zed/zed_node/left_cam_imu_transform` | `geometry_msgs/msg/TransformStamped` |
| `/zed/zed_node/depth/depth_info` | `zed_interfaces/msg/DepthInfoStamped` |

## Standard runtime topics

```text
/clock                    rosgraph_msgs/msg/Clock
/tf                       tf2_msgs/msg/TFMessage
/tf_static                tf2_msgs/msg/TFMessage
/parameter_events         rcl_interfaces/msg/ParameterEvent
/rosout                   rcl_interfaces/msg/Log
```
