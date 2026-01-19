#include "input_controller.hpp"
#include <algorithm>
#include <chrono>

using std::placeholders::_1;

InputController::InputController(const double timer_period)
: Node("input_controller"),
  max_steering_angle_(0.8),
  max_velocity_(1.0),
  emergency_distance_(1.5),
  avoid_distance_(4.0),
  steer_away_angle_(0.8),
  max_deceleration_(6.66),
  steering_angle_(0.0),
  velocity_(0.0),
  front_min_distance_(std::numeric_limits<double>::infinity()),
  rear_min_distance_(std::numeric_limits<double>::infinity()),
  front_obstacle_angle_(0.0),
  rear_obstacle_angle_(0.0)
{
    // Load all parameters from YAML
    max_steering_angle_ = declare_parameter("max_steering_angle", 0.8);
    max_velocity_       = declare_parameter("max_velocity", 2.0);
    emergency_distance_ = declare_parameter("emergency_distance", 1.5);
    avoid_distance_     = declare_parameter("avoid_distance", 4.0);
    steer_away_angle_   = declare_parameter("steer_away_angle", 0.8);
    max_deceleration_   = declare_parameter("max_deceleration", 6.66);

    joy_subscriber_ = create_subscription<sensor_msgs::msg::Joy>(
        "joy", 10, std::bind(&InputController::listener_callback, this, _1));

    front_lidar_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "front_scan", 10, std::bind(&InputController::lidar_callback, this, _1));

    rear_lidar_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "rear_scan", 10, std::bind(&InputController::lidar_callback, this, _1));

    steering_angle_publisher_ =
        create_publisher<std_msgs::msg::Float64>("steering_angle", 10);

    velocity_publisher_ =
        create_publisher<std_msgs::msg::Float64>("velocity", 10);

    timer_ = create_wall_timer(
        std::chrono::duration<double>(timer_period),
        std::bind(&InputController::timer_callback, this));

    RCLCPP_INFO(get_logger(), "Input controller with hard emergency stop started");
}

void InputController::listener_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    steering_angle_ = msg->axes[0] * max_steering_angle_;
    velocity_ = msg->axes[3] * max_velocity_;
}

void InputController::lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    bool is_front = msg->header.frame_id.find("front") != std::string::npos;

    double min_distance = std::numeric_limits<double>::infinity();
    double angle_bias = 0.0;

    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
        double r = msg->ranges[i];
        if (!std::isfinite(r)) continue;

        double angle = msg->angle_min + i * msg->angle_increment;
        if (std::abs(angle) > M_PI / 2.0) continue;

        if (r < min_distance)
        {
            min_distance = r;
            angle_bias = angle;
        }
    }

    if (is_front)
    {
        front_min_distance_ = min_distance;
        front_obstacle_angle_ = angle_bias;
    }
    else
    {
        rear_min_distance_ = min_distance;
        rear_obstacle_angle_ = angle_bias;
    }
}

double InputController::apply_braking(
    double current, double target, double max_decel, double dt)
{
    double diff = target - current;
    double max_change = max_decel * dt;
    diff = std::clamp(diff, -max_change, max_change);
    return current + diff;
}

void InputController::timer_callback()
{
    const bool emergency_stop =
        (front_min_distance_ < emergency_distance_) ||
        (rear_min_distance_ < emergency_distance_);

    double final_velocity = 0.0;
    double final_steering = steering_angle_;

    // HARD SAFETY OVERRIDE
    if (emergency_stop)
    {
        final_velocity = 0.0;
    }
    else
    {
        final_velocity = velocity_;

    // Front avoidance (steering only)
        if (front_min_distance_ < avoid_distance_)
        {
            double factor = (avoid_distance_ - front_min_distance_) / avoid_distance_;
            final_steering +=
                (front_obstacle_angle_ >= 0 ? -1 : 1) *
                steer_away_angle_ * factor;
        }

    // Rear avoidance (only if reversing)
        if (rear_min_distance_ < avoid_distance_ && velocity_ < 0.0)
        {
            double factor = (avoid_distance_ - rear_min_distance_) / avoid_distance_;
            final_steering +=
                (rear_obstacle_angle_ >= 0 ? -1 : 1) *
                steer_away_angle_ * factor;
        }
    }

    final_steering =
        std::clamp(final_steering, -max_steering_angle_, max_steering_angle_);

    std_msgs::msg::Float64 steer_msg;
    steer_msg.data = final_steering;
    steering_angle_publisher_->publish(steer_msg);

    std_msgs::msg::Float64 vel_msg;
    vel_msg.data = final_velocity;
    velocity_publisher_->publish(vel_msg);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<InputController>());
    rclcpp::shutdown();
    return 0;
}
