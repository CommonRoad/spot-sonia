# README #

A tool for set-based prediction of traffic participants. The tool is implemented in C++. The software is tested on Linux. This framework fascilates the visualization of the calculated occuapncies by RVIZ.

Requirements
============

The required dependencies for running spot are:

* gcc >= 8.0.0
* Boost >= 1.66.0
* ROS Kinetic or ROS Melodic

Installation 
============

1. Configure a ROS environment.

2. Install JSK Rviz plugins: sudo apt-get install ros-melodic-jsk-rviz-plugins or sudo apt-get install ros-kinetic-jsk-rviz-plugins

3. Place this framework in the source folder of your ROS environment.

4. Open <ROS-Env>/src/set_based_prediction/src/spot/src/main.h and set the define-values as follows:

	- define ROS 1
	- define BMW 0

5. Set your C++ compiler: export CXX=/path/to/compiler

6. Build spot: catkin build set_based_prediction.

7. Source your ROS environment in every terminal: source <ROS-Env>/devel/setup.bash. Or add it in .bashrc.

8. Start ROS: roscore

7. Go to <ROS-Env>/src/set_based_prediction/src/spot and start spot: rosrun set_based_prediction spot

8. Start a talker node: rosrun set_based_predition talker.py

9. Start RVIZ and change the fixed_frame to my_frame. Moreover, add the following markers:

	- jsk_recognition_msgs/BoundingBoxArray with topic /initial_array

	- MarkerArray with topic /occupancy_array

	- MarkerArray with topic /marker_viz

	- MarkerArray with topic /lanelet_viz

If RVIZ gives the the error 'No tf data. Actual error: Fixed Frame [world] does not exist', start a new terminal and execute: rosrun tf static_transform_publisher 0 0 0 0 0 0 1 map my_frame 10.

10. Start dynamic reconfigure to modify values of the obstacles, the calculations, and the visualization. Note, not every feature given in the dynamic_reocnfigure window is implemented for this framework yet. 
