#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include <can_msgs/msg/frame.hpp>
#include <gazebo/common/Events.hh>
#include <gazebo/common/PID.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sdf/sdf.hh>
#include <std_msgs/msg/float32.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace robotaksi_gazebo
{

namespace
{
constexpr uint32_t CMD_UNIT = 0x800;
constexpr uint32_t CMD_THROTTLE = 0xCF00300;
constexpr uint32_t CMD_BRAKE = 0x700;
constexpr uint32_t CMD_STEERING = 0x701;
constexpr uint32_t CMD_HANDBRAKE = 0x702;

constexpr uint32_t FB_MOTOR_DRIVER = 0x18316296;
constexpr uint32_t FB_VEHICLE_SPEED = 0x18326239;
constexpr uint32_t FB_OMUX = 0x901;
constexpr uint32_t FB_STEERING_DATA = 0x801;
constexpr uint32_t FB_BRAKE_DATA = 0x802;
constexpr uint32_t FB_HANDBRAKE_DATA = 0x803;
constexpr uint32_t FB_HEARTBEAT = 0x799;
constexpr uint32_t FB_STEERING_ANGLE = 0x903;
constexpr uint32_t FB_SENSOR = 0x902;

constexpr double PI = 3.14159265358979323846;

uint8_t clamp_byte(double value)
{
  return static_cast<uint8_t>(std::clamp(std::lround(value), 0L, 255L));
}

void put_u16(std::array<uint8_t, 8> & data, std::size_t offset, uint16_t value)
{
  data[offset] = static_cast<uint8_t>(value & 0xff);
  data[offset + 1] = static_cast<uint8_t>((value >> 8) & 0xff);
}

template<typename T>
T sdf_value(const sdf::ElementPtr & sdf, const std::string & key, const T & fallback)
{
  return sdf->HasElement(key) ? sdf->GetElement(key)->Get<T>() : fallback;
}
}  // namespace

class RobotaksiCanVehiclePlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    world_ = model_->GetWorld();
    node_ = gazebo_ros::Node::Get(sdf);

    wheel_radius_ = sdf_value(sdf, "wheel_radius", 0.3);
    wheel_base_ = sdf_value(sdf, "wheel_base", 1.865);
    wheel_track_ = sdf_value(sdf, "wheel_track", 1.04);
    throttle_scale_ = sdf_value(sdf, "throttle_scale", 0.00926);
    steer_center_ = sdf_value(sdf, "steer_center_position", -4.0);
    steer_left_limit_ = sdf_value(sdf, "steer_left_limit", -40.0);
    steer_right_limit_ = sdf_value(sdf, "steer_right_limit", 32.0);
    steer_left_max_rad_ = sdf_value(sdf, "steer_left_max_angle_deg", 32.5) * PI / 180.0;
    steer_right_max_rad_ = sdf_value(sdf, "steer_right_max_angle_deg", 30.0) * PI / 180.0;
    steer_rate_units_per_s_ = sdf_value(sdf, "steer_rate_units_per_s", 18.0);
    feedback_period_ = 1.0 / sdf_value(sdf, "feedback_rate", 20.0);
    steer_position_ = steer_center_;

    rear_left_ = required_joint(sdf, "rear_left_joint");
    rear_right_ = required_joint(sdf, "rear_right_joint");
    front_left_ = required_joint(sdf, "front_left_joint");
    front_right_ = required_joint(sdf, "front_right_joint");
    steer_left_ = required_joint(sdf, "left_steering_joint");
    steer_right_ = required_joint(sdf, "right_steering_joint");
    if (!rear_left_ || !rear_right_ || !front_left_ || !front_right_ ||
      !steer_left_ || !steer_right_)
    {
      RCLCPP_FATAL(node_->get_logger(), "CAN vehicle plugin is missing a required joint");
      return;
    }

    joint_controller_ = model_->GetJointController();
    for (const auto & joint : {rear_left_, rear_right_, front_left_, front_right_}) {
      joint_controller_->SetVelocityPID(joint->GetScopedName(), gazebo::common::PID(1000, 0, 1));
    }
    joint_controller_->SetPositionPID(
      steer_left_->GetScopedName(), gazebo::common::PID(2000, 0, 100));
    joint_controller_->SetPositionPID(
      steer_right_->GetScopedName(), gazebo::common::PID(2000, 0, 100));

    can_tx_pub_ = node_->create_publisher<can_msgs::msg::Frame>("/to_can_bus", 100);
    odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
    distance_pub_ = node_->create_publisher<std_msgs::msg::Float32>("/distance", 10);
    steer_angle_pub_ = node_->create_publisher<std_msgs::msg::Float32>("/steer_angle", 10);
    can_rx_sub_ = node_->create_subscription<can_msgs::msg::Frame>(
      "/from_can_bus", 500,
      std::bind(&RobotaksiCanVehiclePlugin::on_can, this, std::placeholders::_1));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);

    last_update_time_ = world_->SimTime();
    last_feedback_time_ = last_update_time_;
    last_odom_time_ = last_update_time_;
    update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&RobotaksiCanVehiclePlugin::on_update, this));

    RCLCPP_INFO(
      node_->get_logger(),
      "Robotaksi CAN vehicle plugin active; raw /from_can_bus is the only actuation input");
  }

private:
  gazebo::physics::JointPtr required_joint(const sdf::ElementPtr & sdf, const std::string & key)
  {
    if (!sdf->HasElement(key)) {
      RCLCPP_ERROR(node_->get_logger(), "Missing <%s> in vehicle plugin SDF", key.c_str());
      return nullptr;
    }
    const auto name = sdf->GetElement(key)->Get<std::string>();
    auto joint = model_->GetJoint(name);
    if (!joint) {
      RCLCPP_ERROR(node_->get_logger(), "Joint '%s' does not exist", name.c_str());
    }
    return joint;
  }

  void on_can(const can_msgs::msg::Frame::SharedPtr msg)
  {
    if (msg->is_rtr || msg->is_error || msg->dlc < 1) {
      return;
    }
    const auto & d = msg->data;
    std::lock_guard<std::mutex> lock(state_mutex_);
    switch (msg->id) {
      case CMD_UNIT:
        if (msg->dlc < 2) {return;}
        ignition_on_ = (d[0] & 0x01) != 0;
        gear_ = (d[0] >> 1) & 0x03;
        high_beam_ = (d[0] >> 3) & 0x01;
        low_beam_ = (d[0] >> 4) & 0x01;
        drl_ = (d[0] >> 5) & 0x01;
        signal_ = (d[0] >> 6) & 0x03;
        reverse_light_ = (d[1] >> 2) & 0x01;
        interior_light_ = (d[1] >> 3) & 0x01;
        window_resistance_ = (d[1] >> 4) & 0x01;
        brake_light_ = (d[1] >> 5) & 0x01;
        emergency_ = (d[1] >> 6) & 0x01;
        break;
      case CMD_THROTTLE:
        if (msg->dlc < 2) {return;}
        throttle_press_ = d[0] & 0x01;
        throttle_position_ = d[1];
        break;
      case CMD_BRAKE:
        if (msg->dlc < 5) {return;}
        brake_enabled_ = d[0];
        brake_percent_ = d[3];
        brake_voltage_ = d[4];
        break;
      case CMD_STEERING:
        if (msg->dlc < 2) {return;}
        steering_enabled_ = d[1] != 0;
        steering_pwm_ = steering_enabled_ ? d[0] : 0;
        break;
      case CMD_HANDBRAKE:
        if (msg->dlc < 3) {return;}
        if (d[0] == 1) {
          handbrake_engaged_ = d[1] == 0;
          handbrake_pwm_ = d[2];
        }
        break;
      default:
        break;
    }
  }

  void on_update()
  {
    const auto now = world_->SimTime();
    const double dt = std::clamp((now - last_update_time_).Double(), 0.0, 0.1);
    last_update_time_ = now;

    double speed_target = 0.0;
    double steer_angle = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      update_steering(dt);
      steer_angle = effective_steer_angle();
      if (ignition_on_ && !emergency_ && !handbrake_engaged_ && (gear_ == 1 || gear_ == 2)) {
        if (!(brake_enabled_ && brake_percent_ >= 5) &&
          throttle_press_ == 0 && throttle_position_ > 0)
        {
          speed_target = throttle_position_ * throttle_scale_ * (gear_ == 2 ? -1.0 : 1.0);
        }
      }
    }

    apply_ackermann(speed_target, steer_angle);
    joint_controller_->Update();
    const double actual_speed = model_->RelativeLinearVel().X();
    distance_ += std::abs(actual_speed) * dt;
    if ((now - last_odom_time_).Double() >= odom_period_) {
      last_odom_time_ = now;
      publish_odometry(actual_speed, steer_angle);
    }

    if ((now - last_feedback_time_).Double() >= feedback_period_) {
      last_feedback_time_ = now;
      publish_feedback(actual_speed, steer_angle);
    }
  }

  void update_steering(double dt)
  {
    if (!ignition_on_ || !steering_enabled_) {
      return;
    }
    double effort = 0.0;
    if (steering_pwm_ >= 1 && steering_pwm_ <= 126) {
      effort = -static_cast<double>(steering_pwm_);
    } else if (steering_pwm_ >= 129 && steering_pwm_ <= 254) {
      effort = static_cast<double>(steering_pwm_ - 128);
    }
    steer_position_ += steer_rate_units_per_s_ * effort / 126.0 * dt;
    steer_position_ = std::clamp(steer_position_, steer_left_limit_, steer_right_limit_);
  }

  double effective_steer_angle() const
  {
    if (steer_position_ < steer_center_) {
      return (steer_center_ - steer_position_) /
        (steer_center_ - steer_left_limit_) * steer_left_max_rad_;
    }
    if (steer_position_ > steer_center_) {
      return -(steer_position_ - steer_center_) /
        (steer_right_limit_ - steer_center_) * steer_right_max_rad_;
    }
    return 0.0;
  }

  void apply_ackermann(double speed, double center_angle)
  {
    double left_angle = 0.0;
    double right_angle = 0.0;
    if (std::abs(center_angle) > 1e-6) {
      const double tangent = std::tan(center_angle);
      left_angle = std::atan(wheel_base_ * tangent /
        (wheel_base_ - 0.5 * wheel_track_ * tangent));
      right_angle = std::atan(wheel_base_ * tangent /
        (wheel_base_ + 0.5 * wheel_track_ * tangent));
    }
    joint_controller_->SetPositionTarget(steer_left_->GetScopedName(), left_angle);
    joint_controller_->SetPositionTarget(steer_right_->GetScopedName(), right_angle);

    const double wheel_velocity = speed / wheel_radius_;
    for (const auto & joint : {rear_left_, rear_right_, front_left_, front_right_}) {
      joint_controller_->SetVelocityTarget(joint->GetScopedName(), wheel_velocity);
    }
  }

  can_msgs::msg::Frame make_frame(uint32_t id, const std::array<uint8_t, 8> & data)
  {
    can_msgs::msg::Frame frame;
    frame.header.stamp = node_->now();
    frame.header.frame_id = "vcan0";
    frame.id = id;
    frame.is_extended = true;
    frame.is_rtr = false;
    frame.is_error = false;
    frame.dlc = 8;
    frame.data = data;
    return frame;
  }

  void publish_feedback(double actual_speed_signed, double steer_angle)
  {
    (void)steer_angle;
    std::lock_guard<std::mutex> lock(state_mutex_);
    const double speed = std::abs(actual_speed_signed);
    const uint8_t speed_kmh = clamp_byte(speed * 3.6);
    const uint8_t speed_ms = clamp_byte(speed);
    const uint16_t rpm = ignition_on_ ?
      static_cast<uint16_t>(std::min(65535.0, speed * 300.0)) : 0;
    const uint8_t brake = clamp_byte(brake_percent_);
    const uint8_t steer_raw = clamp_byte(steer_position_ + 40.0);

    std::unordered_map<uint32_t, std::array<uint8_t, 8>> frames;
    auto & motor = frames[FB_MOTOR_DRIVER];
    put_u16(motor, 0, rpm);
    motor[6] = gear_ & 0x03;

    auto & vehicle_speed = frames[FB_VEHICLE_SPEED];
    vehicle_speed[0] = speed_kmh;
    vehicle_speed[6] = speed_ms;
    vehicle_speed[7] = speed_kmh;

    auto & omux = frames[FB_OMUX];
    omux[0] = static_cast<uint8_t>(
      ((brake_enabled_ && brake_voltage_) ? 1 : 0) |
      ((signal_ == 3 ? 1 : 0) << 6) | ((ignition_on_ ? 1 : 0) << 7));
    omux[1] = static_cast<uint8_t>(
      (low_beam_ ? 1 : 0) | ((high_beam_ ? 1 : 0) << 1) |
      ((brake_light_ ? 1 : 0) << 3) | ((drl_ ? 1 : 0) << 5) |
      ((interior_light_ ? 1 : 0) << 6) | ((window_resistance_ ? 1 : 0) << 7));
    omux[2] = static_cast<uint8_t>(
      (signal_ == 2 ? 1 : 0) | ((signal_ == 1 ? 1 : 0) << 1) |
      ((reverse_light_ ? 1 : 0) << 2) | ((emergency_ ? 1 : 0) << 3));
    omux[3] = 100;
    omux[4] = 120;

    auto & steering = frames[FB_STEERING_DATA];
    steering[0] = steering_pwm_ >= 1 && steering_pwm_ <= 127 ? 2 :
      (steering_pwm_ >= 129 ? 1 : 0);
    put_u16(steering, 1, steering_pwm_);
    steering[3] = static_cast<uint8_t>(
      (steer_position_ < steer_right_limit_ ? 1 : 0) |
      ((steer_position_ > steer_left_limit_ ? 1 : 0) << 1));

    frames[FB_BRAKE_DATA][0] = brake;
    auto & handbrake = frames[FB_HANDBRAKE_DATA];
    handbrake[0] = handbrake_engaged_ ? 2 : 1;
    put_u16(handbrake, 1, handbrake_pwm_);
    handbrake[3] = handbrake_engaged_ ? 1 : 2;
    frames[FB_HEARTBEAT][0] = ignition_on_ ? 1 : 0;
    frames[FB_STEERING_ANGLE][0] = steer_raw;
    frames[FB_STEERING_ANGLE][1] = brake;
    frames[FB_SENSOR][0] = brake;
    frames[FB_SENSOR][1] = steering_pwm_;
    frames[FB_SENSOR][4] = handbrake_engaged_ ? 1 : 0;
    frames[FB_SENSOR][5] = handbrake_engaged_ ? 1 : 0;

    for (const auto & item : frames) {
      can_tx_pub_->publish(make_frame(item.first, item.second));
    }

    std_msgs::msg::Float32 angle_msg;
    angle_msg.data = static_cast<float>(effective_steer_angle());
    steer_angle_pub_->publish(angle_msg);
  }

  void publish_odometry(double actual_speed, double steer_angle)
  {
    const auto pose = model_->WorldPose();
    const auto angular = model_->RelativeAngularVel();
    const auto stamp = node_->now();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = pose.Pos().Z();
    odom.pose.pose.orientation.x = pose.Rot().X();
    odom.pose.pose.orientation.y = pose.Rot().Y();
    odom.pose.pose.orientation.z = pose.Rot().Z();
    odom.pose.pose.orientation.w = pose.Rot().W();
    odom.twist.twist.linear.x = actual_speed;
    odom.twist.twist.angular.z = angular.Z();
    odom_pub_->publish(odom);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = odom.child_frame_id;
    transform.transform.translation.x = pose.Pos().X();
    transform.transform.translation.y = pose.Pos().Y();
    transform.transform.translation.z = pose.Pos().Z();
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);

    std_msgs::msg::Float32 distance_msg;
    distance_msg.data = static_cast<float>(distance_);
    distance_pub_->publish(distance_msg);
    (void)steer_angle;
  }

  gazebo::physics::ModelPtr model_;
  gazebo::physics::WorldPtr world_;
  gazebo::physics::JointPtr rear_left_, rear_right_, front_left_, front_right_;
  gazebo::physics::JointPtr steer_left_, steer_right_;
  gazebo::physics::JointControllerPtr joint_controller_;
  gazebo::event::ConnectionPtr update_connection_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_rx_sub_;
  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_tx_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr distance_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steer_angle_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::mutex state_mutex_;

  bool ignition_on_{false}, emergency_{false}, handbrake_engaged_{true};
  bool steering_enabled_{false};
  bool high_beam_{false}, low_beam_{false}, drl_{false};
  bool reverse_light_{false}, interior_light_{false};
  bool window_resistance_{false}, brake_light_{false};
  uint8_t gear_{0}, signal_{0}, throttle_press_{1}, throttle_position_{0};
  uint8_t brake_enabled_{0}, brake_percent_{0}, brake_voltage_{0};
  uint8_t steering_pwm_{0}, handbrake_pwm_{0};
  double steer_position_{-4.0};
  double wheel_radius_{0.3}, wheel_base_{1.865}, wheel_track_{1.04};
  double throttle_scale_{0.00926};
  double steer_center_{-4.0}, steer_left_limit_{-40.0}, steer_right_limit_{32.0};
  double steer_left_max_rad_{32.5 * PI / 180.0};
  double steer_right_max_rad_{30.0 * PI / 180.0};
  double steer_rate_units_per_s_{18.0};
  double feedback_period_{0.05}, odom_period_{0.01}, distance_{0.0};
  gazebo::common::Time last_update_time_, last_feedback_time_, last_odom_time_;
};

GZ_REGISTER_MODEL_PLUGIN(RobotaksiCanVehiclePlugin)

}  // namespace robotaksi_gazebo
