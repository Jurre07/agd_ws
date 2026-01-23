#include "input_controller.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <algorithm>
#include <stdexcept>

// ADS1115 registers
static constexpr uint8_t REG_CONVERSION = 0x00;
static constexpr uint8_t REG_CONFIG     = 0x01;

// ±6.144V range
static constexpr uint16_t PGA_6_144V = 0x0000;

// 128 SPS, single-shot
static constexpr uint16_t BASE_CONFIG =
    0x8000 |
    0x0100 |
    0x0080 |
    PGA_6_144V |
    0x0003;

InputController::InputController()
: Node("input_controller"), i2c_fd_(-1)
{
  declare_parameter("i2c_device", "/dev/i2c-1");
  declare_parameter("adc_address", 0x48);
  declare_parameter("channel_steering", 0);
  declare_parameter("channel_velocity", 1);
  declare_parameter("max_steering", 1.0);
  declare_parameter("max_velocity", 1.0);

  std::string i2c_device;
  get_parameter("i2c_device", i2c_device);
  get_parameter("adc_address", adc_address_);
  get_parameter("channel_steering", channel_steering_);
  get_parameter("channel_velocity", channel_velocity_);
  get_parameter("max_steering", max_steering_);
  get_parameter("max_velocity", max_velocity_);

  i2c_fd_ = open(i2c_device.c_str(), O_RDWR);
  if (i2c_fd_ < 0)
    throw std::runtime_error("Failed to open I2C device");

  if (ioctl(i2c_fd_, I2C_SLAVE, adc_address_) < 0)
    throw std::runtime_error("Failed to set ADS1115 address");

  steering_pub_ = create_publisher<std_msgs::msg::Float64>("steering_angle", 10);
  velocity_pub_ = create_publisher<std_msgs::msg::Float64>("velocity", 10);

  timer_ = create_wall_timer(
    std::chrono::milliseconds(20),
    std::bind(&InputController::update, this));
}

InputController::~InputController()
{
  if (i2c_fd_ >= 0)
    close(i2c_fd_);
}

void InputController::write_config(uint16_t config)
{
  uint8_t buf[3];
  buf[0] = REG_CONFIG;
  buf[1] = config >> 8;
  buf[2] = config & 0xFF;
  write(i2c_fd_, buf, 3);
}

int16_t InputController::read_adc(uint8_t channel)
{
  uint16_t mux = 0x4000 + (channel << 12);
  write_config(BASE_CONFIG | mux);

  usleep(8000);

  uint8_t reg = REG_CONVERSION;
  write(i2c_fd_, &reg, 1);

  uint8_t data[2];
  read(i2c_fd_, data, 2);

  return (data[0] << 8) | data[1];
}

void InputController::update()
{
  constexpr double ADC_FS = 32768.0;

  int16_t raw_steer = read_adc(channel_steering_);
  int16_t raw_vel   = read_adc(channel_velocity_);

  double v_steer = (raw_steer / ADC_FS) * 6.144;
  double v_vel   = (raw_vel   / ADC_FS) * 6.144;

  // Steering: 0–3.3 V → -max..+max
  double steering =
    std::clamp((v_steer - 1.65) / 1.65, -1.0, 1.0) * max_steering_;

  // Velocity: 0–5 V → 0..max
  double velocity =
    std::clamp(v_vel / 5.0, 0.0, 1.0) * max_velocity_;

  std_msgs::msg::Float64 steer_msg;
  steer_msg.data = steering;
  steering_pub_->publish(steer_msg);

  std_msgs::msg::Float64 vel_msg;
  vel_msg.data = velocity;
  velocity_pub_->publish(vel_msg);
}
