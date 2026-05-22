colcon build --packages-select ctrl_ros2
source install/setup.bash
# ros2 run ctrl_ros2 sim_node
ros2 launch ctrl_ros2 mujoco_sim.launch.py
# ros2 launch ctrl_ros2 torque_plot.launch.py