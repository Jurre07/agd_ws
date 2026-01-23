#include "output_controller.hpp"

#include <algorithm>
#include <stdexcept>

OutputController::OutputController()
: Node("output_controller"),
  steering_(0.0),
  velocity_(0.0),
  gpio_chip_(nullptr),
  enable_line_(nullptr)
{
  declare_parameter("steering_topic", "steering_angle");
  declare_parameter("velocity_topic", "velocity");
  declare_parameter("gpio_chip", "gpiochip0");
  declare_parameter("enable_gpio_line", 17);
  declare_parameter("max_steering", 1.0);   // rad or normalized
  declare_parameter("max_velocity", 1.0);   // m/s or normalized

  std::string steering_topic;
  std::string velocity_topic;
  std::string gpio_chip_name;
  int gpio_line;

  get_parameter("steering_topic", steering_topic);
  get_parameter("velocity_topic", velocity_topic);
  get_parameter("gpio_chip", gpio_chip_name);
  get_parameter("enable_gpio_line", gpio_line);
  get_parameter("max_steering", max_steering_);
  get_parameter("max_velocity", max_velocity_);

  // GPIO setup
  gpio_chip_ = gpiod_chip_open_by_name(gpio_chip_name.c_str());
  if (!gpio_chip_)
    throw std::runtime_error("Failed to open GPIO chip");

  enable_line_ = gpiod_chip_get_line(gpio_chip_, gpio_line);
  if (!enable_line_)
    throw std::runtime_error("Failed to get GPIO line");

  if (gpiod_line_request_output(enable_line_, "vehicle_enable", 0) < 0)
    throw std::runtime_error("Failed to request GPIO output");

  set_enable_gpio(true);

  // Subscribers
  steering_sub_ = create_subscription<std_msgs::msg::Float64>(
    steering_topic, 10,
    std::bind(&OutputController::steering_callback, this, std::placeholders::_1));

  velocity_sub_ = create_subscription<std_msgs::msg::Float64>(
    velocity_topic, 10,
    std::bind(&OutputController::velocity_callback, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "Output controller active — REAL VEHICLE ENABLED");
}

OutputController::~OutputController()
{
  set_enable_gpio(false);

  if (enable_line_)
    gpiod_line_release(enable_line_);
  if (gpio_chip_)
    gpiod_chip_close(gpio_chip_);
}

void OutputController::set_enable_gpio(bool state)
{
  gpiod_line_set_value(enable_line_, state ? 1 : 0);
}

void OutputController::steering_callback(
  const std_msgs::msg::Float64::SharedPtr msg)
{
  steering_ = msg->data;
  publish_outputs();
}

void OutputController::velocity_callback(
  const std_msgs::msg::Float64::SharedPtr msg)
{
  velocity_ = msg->data;
  publish_outputs();
}

void OutputController::publish_outputs()
{
  // Normalize
  double steering_norm =
    std::clamp(steering_ / max_steering_, -1.0, 1.0);

  double velocity_norm =
    std::clamp(velocity_ / max_velocity_, 0.0, 1.0);

  // Map to analog-equivalent voltages
  double steering_voltage = (steering_norm + 1.0) * 1.65; // 0–3.3 V
  double velocity_voltage = velocity_norm * 5.0;         // 0–5 V

  // TODO: send to DAC / motor controller
  // set_steering_voltage(steering_voltage);
  // set_velocity_voltage(velocity_voltage);

  RCLCPP_DEBUG(
    get_logger(),
    "Steer %.2f V | Vel %.2f V",
    steering_voltage,
    velocity_voltage);
}
