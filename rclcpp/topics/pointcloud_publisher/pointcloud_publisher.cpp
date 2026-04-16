// Copyright 2024 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using namespace std::chrono_literals;

class PointCloudPublisher : public rclcpp::Node
{
public:
  PointCloudPublisher()
  : Node("pc_publisher"), counter_(0)
  {
    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("test_cloud", 10);
    // Publish at 30 Hz to match the rclpy example
    timer_ = this->create_wall_timer(
      33ms, std::bind(&PointCloudPublisher::timer_callback, this));
  }

private:
  void timer_callback()
  {
    const int width = 100;
    const int height = 100;

    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header.stamp = this->get_clock()->now().to_msg();
    cloud_msg.header.frame_id = "map";
    cloud_msg.height = height;
    cloud_msg.width = width;
    cloud_msg.is_bigendian = false;
    cloud_msg.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
    modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(static_cast<std::size_t>(width * height));

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_i(cloud_msg, "intensity");

    const double step = 4.0 / (width - 1);
    for (int row = 0; row < height; ++row) {
      for (int col = 0; col < width; ++col, ++iter_x, ++iter_y, ++iter_z, ++iter_i) {
        float x = static_cast<float>(-2.0 + col * step);
        float y = static_cast<float>(-2.0 + row * step);
        float z = static_cast<float>(
          0.5 * std::sin(2.0 * x - counter_ / 10.0) * std::sin(2.0 * y));
        *iter_x = x;
        *iter_y = y;
        *iter_z = z;
        *iter_i = z;
      }
    }

    RCLCPP_INFO(this->get_logger(), "Publishing PointCloud2 (%d points)", width * height);
    publisher_->publish(cloud_msg);
    ++counter_;
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  size_t counter_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudPublisher>());
  rclcpp::shutdown();
  return 0;
}
