# Robotaksi blank simulation

This workspace contains only the original Gazebo vehicle, TEKNOFEST course,
map, sensor interfaces, and the original ROS topic/message contract. It
contains no autonomous-driving code, teleop, planner, or mission behavior.

The simulator runs the real car's `smart_can_stuff` conversion code and the
standard `ros2_socketcan` sender/receiver. The simulated vehicle is a virtual
ECU on `vcan0`: it consumes the five raw command frames and emits the nine raw
feedback frames defined by the car's `rc_unit.dbc`. It does not subscribe to
decoded `/beemobs/*` commands itself.

## Control boundary

The public actuation workflow is the same as the real car. A controller still
needs the same decoded message packages and any PID/controller scripts it uses
on the vehicle. Its `/beemobs/*` messages pass through the real `ros2can` node,
the CAN bus, and the real `can2ros` decoder. In particular,
steering is controlled only through
`/beemobs/AUTONOMOUS_SteeringMot_Control`; the simulation does not accept a
direct target angle. The Gazebo model plugin is the virtual ECU: it integrates
motor effort, applies it directly to the simulated joints, and returns only raw
CAN feedback. The loop therefore uses the same conversion path as vehicle
software without a ROS velocity-command layer underneath it.

The handbrake command is also actuator-like: changing
`autonomous_hb_motstate` has no effect unless `autonomous_hb_moten=1`. Once
actuated, the simulated mechanical handbrake state remains latched, as it does
on the vehicle.

The vehicle plant exposes no `geometry_msgs/msg/Twist` input. `/cmd_vel`,
`/simulation/internal/cmd_vel`, and `/beemobs/steering_target_value` are
intentionally absent. The Gazebo plugin accepts only raw command frames from
`/from_can_bus`, so a velocity topic cannot bypass the CAN conversion path.

Interface packages are mandatory, just as they are for vehicle-side software.
The simulation never substitutes a different type when `can_msgs`,
`velodyne_msgs`, or `zed_interfaces` is missing; startup fails until the same
dependency is installed.

## Build and run

ROS 2 Foxy and Gazebo Classic:

```bash
source /opt/ros/foxy/setup.bash
colcon build --symlink-install
source install/setup.bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan  # once; ignore "File exists"
sudo ip link set up vcan0
ros2 launch robotaksi_gazebo simulation.launch.py
```

The equivalent helper is `sudo ros2 run robotaksi_gazebo setup_vcan.sh`. The
setup step is deliberately separate: the real system also requires a working
CAN interface before its bridge can run. To use another virtual interface,
pass it to both commands, for example `setup_vcan.sh vcan1` and
`simulation.launch.py can_interface:=vcan1`.

On macOS, run the workspace in the provided Linux container because SocketCAN
is a Linux kernel interface. Start the container with `--cap-add=NET_ADMIN` so
it can create `vcan0`.

Spawn position can be changed without editing the world:

```bash
ros2 launch robotaksi_gazebo simulation.launch.py x:=33.3216 y:=-22.1187 Y:=1.66263
```

The occupancy map is installed under
`share/robotaksi_gazebo/maps/`. It is an asset only; no localization or map
server is started.

## Topics

Native Gazebo topics:

- `/scan`
- `/imu/data`
- `/gps/data`
- `/gps/velocity`
- `/odom`
- `/zed_cam/stereo_camera/left/image_raw`
- `/zed_cam/stereo_camera/left/camera_info`
- `/zed_cam/stereo_camera/right/image_raw`
- `/zed_cam/stereo_camera/right/camera_info`
- `/tf`
- `/tf_static`

Existing vehicle-compatible aliases retained for new code:

- `/velodyne_points`
- `/gnss`
- `/filter/positionlla`
- `/filter/quaternion`
- `/filter/velocity`
- `/filter/twist`
- `/filter/free_acceleration`
- `/imu/acceleration`
- `/imu/angular_velocity`
- `/imu/dq`
- `/imu/dv`
- `/imu/mag`
- `/imu/time_ref`
- `/pressure`
- `/temperature`
- `/zed/zed_node/left/image_rect_color`
- `/zed/zed_node/left/camera_info`
- `/zed/zed_node/right/image_rect_color`
- `/zed/zed_node/right/camera_info`
- `/zed/zed_node/imu/data`
- `/zed/zed_node/odom`

The complete topic list and exact message types are documented in
[`TOPICS.md`](TOPICS.md). It separates the real-car-compatible contract from
Gazebo implementation topics.

`/vehicle_command` and `/car_control/*` are not original simulation interfaces,
so they are not created.
