## Manual installation of MockBOTQ-Robot packages on Robot Computer  

### Refer to separate Manual Installation of MockBOTQ-Desktop on the Desktop Ubuntu computer

This Repository is a varient of the Linorobot2 Repository with hardwire specific revisions to an URDF applicable to the Arduino Sketch protocol base, LDRobot LD19 Lidar, SR-H04 Ultrasonic, Luxonis© Oak-D-Lite Camera for RGB and Spatial object sensing & ICM-20948 IMU.

Note: This Procedure installs all base, lidar, Ultrasonic, EKF, joy_teleop , description bringup scripts, on the Robot Computer that does not necessarily require a connected monitor, though any robot SLAM & Nav Visualization functions should be done on the Remote Desktop Computer. These hardware launch procedures can be done directly on the Robot Computer running Ubuntu 26.04 Desktop/ROS 2 Lyrical with a connected dMonitor, Keyboard & Mouse, or from a Ubuntu Desktop with a SSH remote connnection.  

### 1. Install specfic functional Packages from ROS 2 and MockBOTQ-ROBOT Github Repository into the workspace. e.g. ros2_ws

### 1.1 Install and Source your ROS2 distro including col