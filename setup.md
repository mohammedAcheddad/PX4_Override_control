cd ~/work/ros2_ws
colcon build --symlink-install --packages-select px4_ros_com
source install/setup.bash
ros2 run px4_ros_com backstepping_control