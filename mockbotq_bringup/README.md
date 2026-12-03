# MockBOTQ Project - ROS Robot 4WD Skid-steer Base with Lidar, IMU, Ultrsonic, Joy Teleop 

This repository for **MockBOTQ** project supports the ROS 2 Lyrical ranch. It is a  varient of the Linorobot2 plaform with revsions to use the Qualcomm Arduino Ventuno Q

At this time, this repository is "Work in Progress" so expect errors to be displayed after launching many of the scripts and packages. 

The Ventuno Q, Arduino MPU is an "accelerated dual-brain architecture' with a DragonWing processor and STM32H5 MCU on one board. MCU Linux ROS 2 python to Arduino Framework cpp Sketches interact using a direct protocol called “arduino_ros_bridge”.

The MockBOTQ-Robot Repository contains mockbotc1\_bringup, mockbotc1\_description, and EKF Sensor fusion packages
**NOTE**: At the current **commit** status of this repository, the **Launch** script, **\$ ros2 launch mockbotc1\_bringup bringup.launch.py**. This script launches the Base LD19 Lidar, ekf\_filter, robot_description, joy\_teleop, twist\_mux, Luxonis OAK-D-Lite camera.

Launching the slam\_toolbox, mapping and locaization, navigation functions are executed on the Desktop.

The Robot EKF Sensor Fusion and twist\_mux packages manage the several /cmd_vel messages from the  teleop (/cmd_vel_joy, cmd_vel_key, cmd_vel_key and Desktop  navigation (cmd_vel_nav) packages functions into a single /cmd_vel to drive the Create Base.

For ongoing work it is customary and convenient to include the ros2 and workspace path locations saved into the Raspberry Pi Ubuntu root directory /home/ubuntu/ .bashrc file, as follows:  

.bashrc
\$ source /opt/ros/lyrical/setup.bash  
\$ source /home/ubuntu/ros2\_ws/install/setup.bash  

Robot MPU and Motors are powered by a 3S Lipo 5500 MaH battery directly to its 2.1/5.5 mm barrel jack.

**Note regarding the EKF Node and Odometry system on this robot**, with reference to this linorobot2 document: [Odometry] <https://linorobot.github.io/linorobot2/odometry/>
The EKF Node runs an **Extended Kalman Filter** that fuses wheel odometry and IMU data into one smoother estimate of the robot's position.

wheel driver - odom/unfiltered-- 
                               - ekf_filter_node --> odometry/filtered topic name /odom 
IMU driver - imu/data ----------       -- /tf: odom > base_footprint >

This Robot's 4WD wheel driver publishes topic /odom/unfiltered as described in the Linorobot2 Odometry docs.