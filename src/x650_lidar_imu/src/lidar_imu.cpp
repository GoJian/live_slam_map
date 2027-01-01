// The lidar's IMU in SI units and its own frame (sensor fusion F0, 2027-01-01).
//
// livox_ros_driver2 publishes /livox/imu with linear acceleration in g and frame_id "livox_frame",
// which has no transform. This node republishes each message unchanged except: acceleration times
// accel_scale (9.80665, so m/s^2) and frame_id `frame` (<lidar>_imu_link, placed inside the lidar by
// a static transform in the live map's launch file). The raw topic stays for recordings. Listen-only:
// it talks to no device. C++ because rclpy took a third of a core at 200 Hz and dropped messages.
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class LidarImu : public rclcpp::Node {
 public:
  LidarImu() : Node("lidar_imu") {
    frame_ = declare_parameter<std::string>("frame", "lidar_imu_link");
    scale_ = declare_parameter<double>("accel_scale", 9.80665);
    const auto in = declare_parameter<std::string>("in", "/livox/imu");
    const auto out = declare_parameter<std::string>("out", "/lidar/imu");
    pub_ = create_publisher<sensor_msgs::msg::Imu>(out, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::Imu>(
        in, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::UniquePtr m) {
          m->header.frame_id = frame_;
          m->linear_acceleration.x *= scale_;
          m->linear_acceleration.y *= scale_;
          m->linear_acceleration.z *= scale_;
          if (m->linear_acceleration_covariance[0] > 0) {   // variances scale with the square
            for (auto &v : m->linear_acceleration_covariance) v *= scale_ * scale_;
          }
          pub_->publish(std::move(m));
        });
    RCLCPP_INFO(get_logger(), "%s (g) -> %s (m/s^2, frame %s)", in.c_str(), out.c_str(), frame_.c_str());
  }

 private:
  std::string frame_;
  double scale_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarImu>());
  rclcpp::shutdown();
  return 0;
}
