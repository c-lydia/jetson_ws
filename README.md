# Jetson robot workspace

ROS 2 packages for manual control, CAN communication and odometry. Start with [can_driver](can_driver), [robot_control](robot_control) and [odometry](odometry). The packages live directly in the repository root.

With a compatible ROS 2 installation sourced and colcon installed, run `colcon list` to check package discovery. Verify that `dc_gamepad` and `ds4_driver` contain their source checkouts before building packages that depend on them.

Build only the packages needed for the target robot. Review the selected driver and CAN interface before connecting hardware.
