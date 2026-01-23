#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <cstdint>
#include <string>

class InputController : public rclcpp::Node
{
public:
  InputController();
  ~InputController();

private:
  void update();

  int16_t read_adc(uint8_t channel);
  void write_config(uint16_t config);

  int i2c_fd_;

  uint8_t adc_address_;
  uint8_t channel_steering_;
  uint8_t channel_velocity_;

  double max_steering_;
  double max_velocity_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr steering_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr velocity_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
