#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

struct PIDController
{
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double integral_limit{0.0};

  double integral_{0.0};
  double prev_error_{0.0};
  bool first_run_{true};

  void reset()
  {
    integral_ = 0.0;
    prev_error_ = 0.0;
    first_run_ = true;
  }

  double compute(double error, double dt)
  {
    if (dt <= 0.0) {
      return 0.0;
    }

    integral_ = std::clamp(integral_ + error * dt, -integral_limit, integral_limit);
    const double derivative = first_run_ ? 0.0 : (error - prev_error_) / dt;

    prev_error_ = error;
    first_run_ = false;

    return kp * error + ki * integral_ + kd * derivative;
  }
};

std::pair<double, double> allocateThrust(
  double fx,
  double tau_z,
  double y_left,
  double y_right,
  double min_thrust,
  double max_thrust)
{
  const double span = y_right - y_left;
  if (std::abs(span) < 1e-6 || max_thrust < min_thrust) {
    return {0.0, 0.0};
  }

  // Yaw-priority allocation: reserve feasible differential thrust for torque first,
  // then scale forward force Fx into whatever headroom remains on both thrusters.
  const double yaw_low = std::max(min_thrust, -max_thrust);
  const double yaw_high = std::min(max_thrust, -min_thrust);
  const double t_left_yaw = (yaw_low <= yaw_high) ?
    std::clamp(tau_z / span, yaw_low, yaw_high) : 0.0;
  const double t_right_yaw = -t_left_yaw;

  const double a_left = y_right / span;
  const double a_right = -y_left / span;

  double fx_min = -std::numeric_limits<double>::infinity();
  double fx_max = std::numeric_limits<double>::infinity();

  auto constrain_fx = [&](double t_yaw, double a) {
    if (std::abs(a) < 1e-6) {
      return;
    }
    const double b1 = (min_thrust - t_yaw) / a;
    const double b2 = (max_thrust - t_yaw) / a;
    fx_min = std::max(fx_min, std::min(b1, b2));
    fx_max = std::min(fx_max, std::max(b1, b2));
  };

  constrain_fx(t_left_yaw, a_left);
  constrain_fx(t_right_yaw, a_right);

  const double fx_clamped = (fx_min <= fx_max) ? std::clamp(fx, fx_min, fx_max) : 0.0;

  const double t_left = std::clamp(t_left_yaw + a_left * fx_clamped, min_thrust, max_thrust);
  const double t_right = std::clamp(t_right_yaw + a_right * fx_clamped, min_thrust, max_thrust);

  return {t_left, t_right};
}

class VelTargetToForceNode : public rclcpp::Node
{
public:
  VelTargetToForceNode()
  : Node("veltarget_toforce"),
    last_cmd_time_(this->now())
  {
    // Thruster geometry & force limits
    left_thruster_y_ = this->declare_parameter<double>("left_thruster_y", 1.027);
    right_thruster_y_ = this->declare_parameter<double>("right_thruster_y", -1.027);
    min_thrust_ = this->declare_parameter<double>("min_thrust", -500.0);
    max_thrust_ = this->declare_parameter<double>("max_thrust", 500.0);

    // Surge PID parameters
    surge_pid_.kp = this->declare_parameter<double>("surge_kp", 200.0);
    surge_pid_.ki = this->declare_parameter<double>("surge_ki", 40.0);
    surge_pid_.kd = this->declare_parameter<double>("surge_kd", 0.0);
    surge_pid_.integral_limit = this->declare_parameter<double>("surge_i_limit", 5.0);

    // Yaw rate PID parameters
    yaw_pid_.kp = this->declare_parameter<double>("yaw_kp", 300.0);
    yaw_pid_.ki = this->declare_parameter<double>("yaw_ki", 40.0);
    yaw_pid_.kd = this->declare_parameter<double>("yaw_kd", 20.0);
    yaw_pid_.integral_limit = this->declare_parameter<double>("yaw_i_limit", 5.0);

    // Safety timeout & loop rate
    cmd_timeout_ = this->declare_parameter<double>("cmd_timeout", 0.5);
    const double control_rate_hz =
      std::max(1.0, this->declare_parameter<double>("control_rate_hz", 50.0));
    dt_ = 1.0 / control_rate_hz;

    // Topic names
    const std::string cmd_vel_topic =
      this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const std::string odom_topic = this->declare_parameter<std::string>(
      "odom_topic", "/odom");
    const std::string left_thrust_topic =
      this->declare_parameter<std::string>("left_thrust_topic", "/wamv/thrusters/left/thrust");
    const std::string right_thrust_topic =
      this->declare_parameter<std::string>("right_thrust_topic", "/wamv/thrusters/right/thrust");
    const std::string left_pos_topic =
      this->declare_parameter<std::string>("left_pos_topic", "/wamv/thrusters/left/pos");
    const std::string right_pos_topic =
      this->declare_parameter<std::string>("right_pos_topic", "/wamv/thrusters/right/pos");

    // Publishers
    left_thrust_pub_ = this->create_publisher<std_msgs::msg::Float64>(left_thrust_topic, 10);
    right_thrust_pub_ = this->create_publisher<std_msgs::msg::Float64>(right_thrust_topic, 10);
    left_pos_pub_ = this->create_publisher<std_msgs::msg::Float64>(left_pos_topic, 10);
    right_pos_pub_ = this->create_publisher<std_msgs::msg::Float64>(right_pos_topic, 10);

    // Subscribers
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic,
      10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        target_vx_ = msg->linear.x;
        target_wz_ = msg->angular.z;
        last_cmd_time_ = this->now();
        has_cmd_ = true;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic,
      10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        actual_vx_ = msg->twist.twist.linear.x;
        actual_wz_ = msg->twist.twist.angular.z;
        has_odom_ = true;
      });

    // Allow live tuning of gains, thrust limits, geometry, and timeout
    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        return onParametersSet(params);
      });

    // Fixed-rate control loop
    control_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(dt_),
      [this]() {controlLoop();});

    RCLCPP_INFO(
      this->get_logger(),
      "veltarget_toforce started | cmd_vel: %s | odom: %s | thrust limits: [%.1f, %.1f] N | "
      "rate: %.1f Hz",
      cmd_vel_topic.c_str(),
      odom_topic.c_str(),
      min_thrust_,
      max_thrust_,
      control_rate_hz);
  }

private:
  rcl_interfaces::msg::SetParametersResult onParametersSet(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    // Stage all updates so a rejected batch leaves state unchanged
    double new_surge_kp = surge_pid_.kp;
    double new_surge_ki = surge_pid_.ki;
    double new_surge_kd = surge_pid_.kd;
    double new_surge_i_limit = surge_pid_.integral_limit;

    double new_yaw_kp = yaw_pid_.kp;
    double new_yaw_ki = yaw_pid_.ki;
    double new_yaw_kd = yaw_pid_.kd;
    double new_yaw_i_limit = yaw_pid_.integral_limit;

    double new_min_thrust = min_thrust_;
    double new_max_thrust = max_thrust_;
    double new_left_y = left_thruster_y_;
    double new_right_y = right_thruster_y_;
    double new_cmd_timeout = cmd_timeout_;

    std::ostringstream updated;
    auto reject = [&result](const std::string & reason) {
      result.successful = false;
      result.reason = reason;
      return result;
    };

    for (const auto & param : params) {
      const std::string & name = param.get_name();
      const bool is_dynamic =
        name == "surge_kp" || name == "surge_ki" || name == "surge_kd" ||
        name == "surge_i_limit" || name == "yaw_kp" || name == "yaw_ki" ||
        name == "yaw_kd" || name == "yaw_i_limit" || name == "min_thrust" ||
        name == "max_thrust" || name == "left_thruster_y" ||
        name == "right_thruster_y" || name == "cmd_timeout";

      if (!is_dynamic) {
        continue;
      }

      if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        return reject(name + " must be a double");
      }

      const double value = param.as_double();
      if (name == "surge_kp") {
        new_surge_kp = value;
      } else if (name == "surge_ki") {
        new_surge_ki = value;
      } else if (name == "surge_kd") {
        new_surge_kd = value;
      } else if (name == "surge_i_limit") {
        if (value < 0.0) {
          return reject("surge_i_limit must be >= 0.0");
        }
        new_surge_i_limit = value;
      } else if (name == "yaw_kp") {
        new_yaw_kp = value;
      } else if (name == "yaw_ki") {
        new_yaw_ki = value;
      } else if (name == "yaw_kd") {
        new_yaw_kd = value;
      } else if (name == "yaw_i_limit") {
        if (value < 0.0) {
          return reject("yaw_i_limit must be >= 0.0");
        }
        new_yaw_i_limit = value;
      } else if (name == "min_thrust") {
        new_min_thrust = value;
      } else if (name == "max_thrust") {
        new_max_thrust = value;
      } else if (name == "left_thruster_y") {
        new_left_y = value;
      } else if (name == "right_thruster_y") {
        new_right_y = value;
      } else if (name == "cmd_timeout") {
        if (value <= 0.0) {
          return reject("cmd_timeout must be > 0.0");
        }
        new_cmd_timeout = value;
      }

      if (updated.tellp() > 0) {
        updated << ", ";
      }
      updated << name << "=" << value;
    }

    if (new_max_thrust < new_min_thrust) {
      return reject("max_thrust must be >= min_thrust");
    }
    if (std::abs(new_right_y - new_left_y) < 1e-6) {
      return reject("left_thruster_y and right_thruster_y must be distinct");
    }

    surge_pid_.kp = new_surge_kp;
    surge_pid_.ki = new_surge_ki;
    surge_pid_.kd = new_surge_kd;
    surge_pid_.integral_limit = new_surge_i_limit;
    surge_pid_.integral_ = std::clamp(
      surge_pid_.integral_, -surge_pid_.integral_limit, surge_pid_.integral_limit);

    yaw_pid_.kp = new_yaw_kp;
    yaw_pid_.ki = new_yaw_ki;
    yaw_pid_.kd = new_yaw_kd;
    yaw_pid_.integral_limit = new_yaw_i_limit;
    yaw_pid_.integral_ = std::clamp(
      yaw_pid_.integral_, -yaw_pid_.integral_limit, yaw_pid_.integral_limit);

    min_thrust_ = new_min_thrust;
    max_thrust_ = new_max_thrust;
    left_thruster_y_ = new_left_y;
    right_thruster_y_ = new_right_y;
    cmd_timeout_ = new_cmd_timeout;

    if (updated.tellp() > 0) {
      RCLCPP_INFO(this->get_logger(), "Updated parameters: %s", updated.str().c_str());
    }

    return result;
  }

  void publishCommands(double left_thrust, double right_thrust, double pod_pos)
  {
    std_msgs::msg::Float64 msg;

    msg.data = left_thrust;
    left_thrust_pub_->publish(msg);

    msg.data = right_thrust;
    right_thrust_pub_->publish(msg);

    msg.data = pod_pos;
    left_pos_pub_->publish(msg);
    right_pos_pub_->publish(msg);
  }

  void controlLoop()
  {
    const bool timed_out = (this->now() - last_cmd_time_).seconds() > cmd_timeout_;
    if (!has_cmd_ || !has_odom_ || timed_out) {
      surge_pid_.reset();
      yaw_pid_.reset();
      publishCommands(0.0, 0.0, 0.0);
      return;
    }

    const double fx = surge_pid_.compute(target_vx_ - actual_vx_, dt_);
    const double tau_z = yaw_pid_.compute(target_wz_ - actual_wz_, dt_);

    const auto [t_left, t_right] = allocateThrust(
      fx,
      tau_z,
      left_thruster_y_,
      right_thruster_y_,
      min_thrust_,
      max_thrust_);

    publishCommands(t_left, t_right, 0.0);
  }

  // Parameters
  double left_thruster_y_{1.027};
  double right_thruster_y_{-1.027};
  double min_thrust_{-500.0};
  double max_thrust_{500.0};
  double cmd_timeout_{0.5};
  double dt_{0.02};

  // Controllers
  PIDController surge_pid_;
  PIDController yaw_pid_;

  // State
  double target_vx_{0.0};
  double target_wz_{0.0};
  double actual_vx_{0.0};
  double actual_wz_{0.0};
  bool has_cmd_{false};
  bool has_odom_{false};
  rclcpp::Time last_cmd_time_;

  // ROS interfaces
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_thrust_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_thrust_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_pos_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_pos_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VelTargetToForceNode>());
  rclcpp::shutdown();
  return 0;
}
