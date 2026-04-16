# PointCloud Publisher Example

This package demonstrates how to publish a `sensor_msgs/msg/PointCloud2` message
using `rclcpp`.

It mirrors the Python `examples_rclpy_pointcloud_publisher` example and is
intended as a minimal, self-contained reference for new ROS 2 developers
working with 3D point cloud data.

## member_function.cpp

Subclasses `rclcpp::Node` and uses a member function as the timer callback.

At ~30 Hz the node publishes a `PointCloud2` message containing a 100 x 100
grid of points (x, y in [-2, 2]) whose Z values follow the animated sinusoidal
surface:

```
z = 0.5 * sin(2x - counter/10) * sin(2y)
```

Each point also carries an `intensity` channel equal to its Z value.

Key techniques demonstrated:

- Creating a `PointCloud2` message and setting its `header`, `height`, `width`,
  `is_dense`, and `is_bigendian` fields.
- Using `sensor_msgs::PointCloud2Modifier::setPointCloud2Fields` to declare
  custom named fields (x, y, z, intensity) and allocate the data buffer.
- Using `sensor_msgs::PointCloud2Iterator<float>` to write point data without
  manual byte arithmetic.
- Publishing with a unique-pointer overload to avoid an unnecessary copy.

## Build Instructions

From the root of your ROS 2 workspace:

```bash
colcon build --packages-select examples_rclcpp_pointcloud_publisher
source install/setup.bash
```

## Run Example

```bash
ros2 run examples_rclcpp_pointcloud_publisher pointcloud_publisher_member_function
```

To visualise the output, open RViz2, set the **Fixed Frame** to `map`, and add a
**PointCloud2** display subscribed to the `/pointcloud` topic.  Colour by
`intensity` to see the animated wave pattern.
