#include <iostream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

// Keep X11 headers after ROS 2 headers to avoid macro collisions
#include <X11/Xlib.h>
#include <X11/keysym.h>

// this is for hold down to move instead of every press adjusting thrust
bool isKeyPressed(Display* dpy, const char keys[32], KeySym sym) {
  KeyCode kc = XKeysymToKeycode(dpy, sym);
  if (kc == 0) {
    return false;
  }
  return (keys[kc / 8] & (1 << (kc % 8))) != 0;
}



int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("keyboard_teleop");

  auto left_thrust_pub =
      node->create_publisher<std_msgs::msg::Float64>("/wamv/thrusters/left/thrust", 10);
  auto right_thrust_pub =
      node->create_publisher<std_msgs::msg::Float64>("/wamv/thrusters/right/thrust", 10);
  auto left_pos_pub =
      node->create_publisher<std_msgs::msg::Float64>("/wamv/thrusters/left/pos", 10);
  auto right_pos_pub =
      node->create_publisher<std_msgs::msg::Float64>("/wamv/thrusters/right/pos", 10);

  Display* dpy = XOpenDisplay(nullptr);
  if (!dpy) {
    RCLCPP_ERROR(node->get_logger(), "Failed to open X11 display.");
    rclcpp::shutdown();
    return 1;
  }

  constexpr double THRUST_CMD = 250.0;   // Newtons
  constexpr double RUDDER_ANGLE = 0.5;   // Radians (~28.6 deg)

  RCLCPP_INFO(node->get_logger(),
              "Keyboard teleop active:\n"
              "  Numpad 7/4 : Left thruster forward/reverse\n"
              "  Numpad 9/6 : Right thruster forward/reverse\n"
              "  s / d      : Steer thruster pods left/right\n"
              "  Ctrl+C     : Stop and exit");

  rclcpp::WallRate loop_rate(50);
  char keys[32];

  while (rclcpp::ok()) {
    XQueryKeymap(dpy, keys);

    std_msgs::msg::Float64 left_thrust, right_thrust, pod_pos;
    left_thrust.data = 0.0;
    right_thrust.data = 0.0;
    pod_pos.data = 0.0;

    // Left thruster (handles NumLock on or off)
    if (isKeyPressed(dpy, keys, XK_KP_7) || isKeyPressed(dpy, keys, XK_KP_Home)) {
      left_thrust.data += THRUST_CMD;
    }
    if (isKeyPressed(dpy, keys, XK_KP_4) || isKeyPressed(dpy, keys, XK_KP_Left)) {
      left_thrust.data -= THRUST_CMD;
    }

    // Right thruster (handles NumLock on or off)
    if (isKeyPressed(dpy, keys, XK_KP_9) || isKeyPressed(dpy, keys, XK_KP_Prior)) {
      right_thrust.data += THRUST_CMD;
    }
    if (isKeyPressed(dpy, keys, XK_KP_6) || isKeyPressed(dpy, keys, XK_KP_Right)) {
      right_thrust.data -= THRUST_CMD;
    }

    // Rudder / azimuth pods (s = left, d = right)
    if (isKeyPressed(dpy, keys, XK_s)) {
      pod_pos.data += RUDDER_ANGLE;
    }
    if (isKeyPressed(dpy, keys, XK_d)) {
      pod_pos.data -= RUDDER_ANGLE;
    }

    left_thrust_pub->publish(left_thrust);
    right_thrust_pub->publish(right_thrust);
    left_pos_pub->publish(pod_pos);
    right_pos_pub->publish(pod_pos);

    rclcpp::spin_some(node);
    loop_rate.sleep();
  }

  // Zero thrusters before exiting
  std_msgs::msg::Float64 zero;
  zero.data = 0.0;
  left_thrust_pub->publish(zero);
  right_thrust_pub->publish(zero);
  left_pos_pub->publish(zero);
  right_pos_pub->publish(zero);

  XCloseDisplay(dpy);
  rclcpp::shutdown();
  return 0;
}