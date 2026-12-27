# PointCloud2 Publisher Example

This package provides a minimal example demonstrating how to publish
`sensor_msgs/msg/PointCloud2` messages in ROS 2 using `rclcpp`.

This is the C++ counterpart of the `examples_rclpy_pointcloud_publisher` package.

### pointcloud_publisher.cpp

Publishes a 100×100 animated sine-wave point cloud at 30 Hz on the `test_cloud` topic.
Each point carries `x`, `y`, `z`, and `intensity` fields (all `FLOAT32`).
The wave shifts over time so the cloud appears to move when visualized in RViz.
