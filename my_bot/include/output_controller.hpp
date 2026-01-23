#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <gpiod.h>

class OutputController : public rclcpp::Node
{
public:
  OutputController();
  ~OutputController();

private:
  void steering_callback(const std_msgs::msg::Float64::SharedPtr msg);
  void velocity_callback(const std_msgs::msg::Float64::SharedPtr msg);
  void set_enable_gpio(bool state);
  void publish_outputs();

  // Latest commands
  double steering_;
  double velocity_;

  // ROS
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr steering_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr velocity_sub_;

  // GPIO
  gpiod_chip* gpio_chip_;
  gpiod_line* enable_line_;

  // Limits
  double max_steering_;
  double max_velocity_;
};
