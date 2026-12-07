#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"

class UltrasonicGuard : public rclcpp::Node
{
public:
  UltrasonicGuard()
  : Node("ultrasonic_guard")
  {
    declare_parameter<std::string>("input_topic", "/cmd_vel_raw");
    declare_parameter<std::string>("output_topic", "/cmd_vel");
    declare_parameter<double>("front_stop", 0.14);
    declare_parameter<double>("front_slow", 0.40);
    declare_parameter<double>("rear_stop", 0.14);
    declare_parameter<double>("rear_slow", 0.40);
    // Keep low so 0.9 m aisles (~0.13 m wall gap) do not trip; yaw stays free
    // while driving straight so path corrections are not frozen.
    declare_parameter<double>("side_stop", 0.08);
    declare_parameter<double>("stale_after", 0.5);
    declare_parameter<bool>("stop_on_stale", false);
    // Never hard-zero linear (felt like mid-path freezes). Floor keeps creep.
    declare_parameter<double>("min_scale", 0.08);
    // Pure in-place spin stalls on this base; convert rotate-to-heading into a
    // sharp differential (one-wheel-dominant) turn with a small linear creep.
    declare_parameter<bool>("pivot_assist", true);
    declare_parameter<double>("pivot_w_min", 0.05);
    declare_parameter<double>("pivot_v_eps", 0.02);
    // 0: never inject reverse creep — jam→backup feel is unwanted.
    declare_parameter<double>("pivot_creep", 0.0);

    const std::vector<std::string> sensors{
      "ultrasonic_front_left", "ultrasonic_front_right",
      "ultrasonic_rear_left", "ultrasonic_rear_right",
      "ultrasonic_side_left", "ultrasonic_side_right"};
    for (const auto & sensor : sensors) {
      range_subscriptions_.push_back(create_subscription<sensor_msgs::msg::Range>(
          "/" + sensor, rclcpp::SensorDataQoS(),
          [this, sensor](const sensor_msgs::msg::Range::SharedPtr message) {
            on_range(sensor, *message);
          }));
    }

    command_publisher_ = create_publisher<geometry_msgs::msg::Twist>(
      get_parameter("output_topic").as_string(), 10);
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      get_parameter("input_topic").as_string(), 10,
      std::bind(&UltrasonicGuard::on_command, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "guarding %s -> %s (pivot_assist=%s)",
      get_parameter("input_topic").as_string().c_str(),
      get_parameter("output_topic").as_string().c_str(),
      get_parameter("pivot_assist").as_bool() ? "on" : "off");
  }

private:
  struct Reading
  {
    double range;
    rclcpp::Time stamp;
  };

  static constexpr double kInfinity = std::numeric_limits<double>::infinity();

  void on_range(const std::string & sensor, const sensor_msgs::msg::Range & message)
  {
    double range = message.range;
    if (std::isnan(range)) {
      return;
    }
    if (range < message.min_range) {
      range = message.min_range;
    } else if (std::isinf(range) || range >= message.max_range) {
      range = kInfinity;
    }
    readings_[sensor] = {range, now()};
  }

  std::pair<double, bool> group_min(const std::vector<std::string> & sensors) const
  {
    const auto current_time = now();
    double best = kInfinity;
    bool stale = false;
    const double stale_after = get_parameter("stale_after").as_double();
    for (const auto & sensor : sensors) {
      const auto reading = readings_.find(sensor);
      if (reading == readings_.end() ||
        (current_time - reading->second.stamp).seconds() > stale_after)
      {
        stale = true;
        continue;
      }
      best = std::min(best, reading->second.range);
    }
    return {best, stale};
  }

  static double scale(
    const double range, const double stop, const double slow, const double min_scale)
  {
    double value = 1.0;
    if (range <= stop) {
      value = 0.0;
    } else if (range < slow) {
      value = (range - stop) / (slow - stop);
    }
    return std::max(min_scale, value);
  }

  void on_command(const geometry_msgs::msg::Twist::SharedPtr command)
  {
    const std::vector<std::string> front{"ultrasonic_front_left", "ultrasonic_front_right"};
    const std::vector<std::string> rear{"ultrasonic_rear_left", "ultrasonic_rear_right"};
    const std::vector<std::string> sides{"ultrasonic_side_left", "ultrasonic_side_right"};

    double velocity = command->linear.x;
    double yaw_rate = command->angular.z;
    bool pivoting = false;

    // rotate-to-heading sends v≈0, w≠0 — convert to sharp differential turn.
    if (get_parameter("pivot_assist").as_bool() &&
      std::fabs(velocity) <= get_parameter("pivot_v_eps").as_double() &&
      std::fabs(yaw_rate) >= get_parameter("pivot_w_min").as_double())
    {
      pivoting = true;
      // Keep yaw-only pivot; do not inject reverse when face is close.
      velocity = get_parameter("pivot_creep").as_double();
    }

    double multiplier = 1.0;
    std::string reason;
    const double min_scale = get_parameter("min_scale").as_double();

    if (velocity != 0.0) {
      const bool forward = velocity > 0.0;
      const auto [range, stale] = group_min(forward ? front : rear);
      const std::string prefix = forward ? "front" : "rear";
      multiplier = scale(
        range, get_parameter(prefix + "_stop").as_double(),
        get_parameter(prefix + "_slow").as_double(), min_scale);
      reason = prefix + " range " + std::to_string(range) + " m";
      if (stale && get_parameter("stop_on_stale").as_bool()) {
        multiplier = min_scale;
        reason = prefix + " sensor data stale";
      }

      // Side proximity: slow linear only. Do not lock yaw while driving
      // straight — aisle wall gaps (~0.13 m) are normal and path corrections
      // need angular. Pivot turns already keep full yaw above.
      if (!pivoting) {
        const auto [side_range, unused_stale] = group_min(sides);
        (void)unused_stale;
        if (side_range <= get_parameter("side_stop").as_double()) {
          multiplier = std::min(multiplier, std::max(0.3, min_scale));
          reason = "side range " + std::to_string(side_range) + " m";
        }
      } else {
        // Pivot: keep full yaw; drop injected creep if blocked, never reverse.
        multiplier = 1.0;
        velocity = 0.0;
      }
    }

    auto output = *command;
    output.linear.x = velocity * multiplier;
    // Keep yaw free while driving; only scale linear for side proximity.
    // Pivot assist also keeps full yaw for one-wheel-dominant turns.
    output.angular.z = yaw_rate;

    if (pivoting) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "sharp pivot assist: v=%.3f w=%.3f (one-wheel-dominant turn)",
        output.linear.x, output.angular.z);
    }

    if (!pivoting && multiplier <= min_scale + 1e-6 &&
      std::fabs(command->linear.x) > 1e-4)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "near object, creeping (%s), scale=%.2f", reason.c_str(), multiplier);
    } else if (multiplier < 1.0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "limiting motion (%s), scale=%.2f",
        reason.c_str(), multiplier);
    }
    command_publisher_->publish(output);
  }

  std::unordered_map<std::string, Reading> readings_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> range_subscriptions_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UltrasonicGuard>());
  rclcpp::shutdown();
  return 0;
}
