// Gazebo's ray->Range conversion sets range=FLT_MAX when nothing is hit.
// Nav2's RangeSensorLayer accepts a variable range only through max_range.
// A clear sensor cone must therefore be represented by exactly max_range;
// +Inf (and Gazebo's FLT_MAX) is discarded before Nav2 records the reading.
//
// This node remaps:  /<sensor>_raw  ->  /<sensor>  with FLT_MAX/+huge -> max_range.

#include <cmath>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"

class UltrasonicRangeFixer : public rclcpp::Node
{
public:
  UltrasonicRangeFixer()
  : Node("ultrasonic_range_fixer")
  {
    const std::vector<std::string> sensors{
      "ultrasonic_front_left", "ultrasonic_front_right",
      "ultrasonic_rear_left", "ultrasonic_rear_right",
      "ultrasonic_side_left", "ultrasonic_side_right"};

    for (const auto & sensor : sensors) {
      auto publisher = create_publisher<sensor_msgs::msg::Range>("/" + sensor, rclcpp::SensorDataQoS());
      publishers_.push_back(publisher);

      subscriptions_.push_back(
        create_subscription<sensor_msgs::msg::Range>(
          "/" + sensor + "_raw", rclcpp::SensorDataQoS(),
          [publisher](const sensor_msgs::msg::Range::SharedPtr message) {
            auto out = *message;
            if (!std::isnan(out.range) &&
              (std::isinf(out.range) || out.range >= out.max_range ||
              out.range >= 1.0e38f))
            {
              out.range = out.max_range;
            }
            if (out.radiation_type > 1) {
              out.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
            }
            publisher->publish(out);
          }));
    }

    RCLCPP_INFO(get_logger(), "fixing ultrasonic *_raw -> * (FLT_MAX -> max_range)");
  }

private:
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> subscriptions_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr> publishers_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UltrasonicRangeFixer>());
  rclcpp::shutdown();
  return 0;
}
