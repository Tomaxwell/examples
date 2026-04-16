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
#include <ctime>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
 * member function as a callback from the timer.
 *
 * It publishes a PointCloud2 message at 30 Hz containing a 100x100 grid of
 * points whose Z values follow an animated sinusoidal surface.  Each point
 * also carries an intensity channel equal to its Z value, mirroring the
 * rclpy pointcloud_publisher example.
 *
 * Each run writes a timestamped log file to /tmp recording per-frame metadata,
 * z/intensity statistics, and the first three sample points. */

class PointCloudPublisher : public rclcpp::Node
{
public:
  PointCloudPublisher()
  : Node("pointcloud_publisher"), counter_(0)
  {
    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("pointcloud", 10);
    timer_ = this->create_wall_timer(
      33ms,  // ~30 Hz
      std::bind(&PointCloudPublisher::timer_callback, this));

    log_file_.open(log_path(), std::ios::out | std::ios::trunc);
    if (!log_file_.is_open()) {
      RCLCPP_WARN(this->get_logger(), "Could not open log file at %s", log_path().c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "Logging to %s", log_path().c_str());
      log_file_ << "# pointcloud_publisher run log\n"
                << "# fields: frame, ros_sec, ros_nanosec, "
                   "width, height, point_step, data_bytes, "
                   "z_min, z_max, z_mean, "
                   "p0(x y z i), p1(x y z i), p2(x y z i)\n";
    }
  }

  ~PointCloudPublisher()
  {
    if (log_file_.is_open()) {
      log_file_.close();
    }
  }

private:
  static constexpr int kWidth = 100;
  static constexpr int kHeight = 100;

  // Build a run-specific log path like /tmp/pointcloud_publisher_20260416_153012.log
  static std::string log_path()
  {
    std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    std::ostringstream ss;
    ss << "/tmp/pointcloud_publisher_"
       << std::put_time(&tm, "%Y%m%d_%H%M%S") << ".log";
    return ss.str();
  }

  void timer_callback()
  {
    auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    msg->header.stamp = this->get_clock()->now();
    msg->header.frame_id = "map";
    msg->height = static_cast<uint32_t>(kHeight);
    msg->width = static_cast<uint32_t>(kWidth);
    msg->is_dense = true;
    msg->is_bigendian = false;

    // Declare x, y, z, intensity fields (all float32)
    sensor_msgs::PointCloud2Modifier modifier(*msg);
    modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(kHeight * kWidth);

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_i(*msg, "intensity");

    // Stats accumulators
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::lowest();
    double z_sum = 0.0;

    // Sample the first 3 points for the log
    struct Sample { float x, y, z, i; };
    Sample samples[3]{};
    int total = kHeight * kWidth;

    for (int row = 0; row < kHeight; ++row) {
      float y = -2.0f + 4.0f * static_cast<float>(row) / static_cast<float>(kHeight - 1);
      for (int col = 0; col < kWidth; ++col, ++iter_x, ++iter_y, ++iter_z, ++iter_i) {
        float x = -2.0f + 4.0f * static_cast<float>(col) / static_cast<float>(kWidth - 1);
        float z = 0.5f *
          std::sin(2.0f * x - static_cast<float>(counter_) / 10.0f) *
          std::sin(2.0f * y);
        *iter_x = x;
        *iter_y = y;
        *iter_z = z;
        *iter_i = z;  // intensity mirrors height

        z_min = std::min(z_min, z);
        z_max = std::max(z_max, z);
        z_sum += static_cast<double>(z);

        int idx = row * kWidth + col;
        if (idx < 3) {
          samples[idx] = {x, y, z, z};
        }
      }
    }

    float z_mean = static_cast<float>(z_sum / total);

    RCLCPP_INFO(
      this->get_logger(),
      "frame=%lu  points=%dx%d  z=[%.4f, %.4f]  mean=%.4f",
      counter_, kWidth, kHeight, z_min, z_max, z_mean);

    if (log_file_.is_open()) {
      log_file_ << std::fixed << std::setprecision(6)
                << counter_ << " "
                << msg->header.stamp.sec << " "
                << msg->header.stamp.nanosec << " "
                << msg->width << " "
                << msg->height << " "
                << msg->point_step << " "
                << msg->data.size() << " "
                << z_min << " " << z_max << " " << z_mean << " "
                << samples[0].x << " " << samples[0].y << " "
                << samples[0].z << " " << samples[0].i << " "
                << samples[1].x << " " << samples[1].y << " "
                << samples[1].z << " " << samples[1].i << " "
                << samples[2].x << " " << samples[2].y << " "
                << samples[2].z << " " << samples[2].i << "\n";
      log_file_.flush();
    }

    publisher_->publish(std::move(msg));
    ++counter_;
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  uint64_t counter_;
  std::ofstream log_file_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudPublisher>());
  rclcpp::shutdown();
  return 0;
}
