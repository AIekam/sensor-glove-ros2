# sensor-glove-ros2
Sensor glove that controls a robot arm model in ROS 2 in real time. An ESP32 reads a flex sensor and an MPU-6050 IMU, calibrates and filters the data, and sends it over USB. A ROS 2 node maps hand orientation to arm joints and finger bend to the gripper; the arm is shown in RViz. Student project at Poznan University of Technology.
