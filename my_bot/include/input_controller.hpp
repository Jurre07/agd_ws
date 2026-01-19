#ifndef INPUT_HPP
#define INPUT_HPP

#include <cmath>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64.hpp"

class InputController : public rclcpp::Node
{
public:
    explicit InputController(const double timer_period = 0.02);

private:
    // Callbacks
    void listener_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void timer_callback();

    // Ros interfaces
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr front_lidar_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr rear_lidar_subscriber_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr steering_angle_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr velocity_publisher_;

    rclcpp::TimerBase::SharedPtr timer_;

    // Parameters
    double max_steering_angle_;
    double max_velocity_;
    double emergency_distance_;
    double avoid_distance_;
    double steer_away_angle_;
    double max_deceleration_;
    double control_period_;

    double steering_angle_;
    double velocity_;
    double front_min_distance_;
    double rear_min_distance_;
    double front_obstacle_angle_;
    double rear_obstacle_angle_;

    // --- Helpers ---
    double apply_braking(double current, double target, double max_decel, double dt);
};

#endif  // INPUT_HPP
