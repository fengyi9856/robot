import mujoco

# Load URDF using MjSpec
spec = mujoco.MjSpec.from_file('/home/fy/ros2Project/src/ctrl_ros2/model/rm_description/urdf/rm_65_absolute.urdf')

# Save to XML
with open('/home/fy/ros2Project/src/ctrl_ros2/model/robot.xml', 'w') as f:
    f.write(spec.to_xml())

print("MJCF saved to robot.xml")