// ######################################################################################################################
/// \file  ros.h
/// \brief Functions, that are exposed, so that they are usable with ROS
///
///        Note, that all information is copied to the defined C++-types and -classes.
///        This means, that there are no changes to variables, which are defined inside Ros.
///
///        Implementation philosophy uses as few exposure as possible: ROS gives information to the functions and
///        doesn't have to know about specific implemenations on the C++ side
///
///         Expected program flow in ROS:
///         1. Add one or more scenario with unique IDs (scenario with lanelets and obstacles + egoVehicle)
///         2. Calculate Occupancies for specific scenario (for the given road network)
///         3. Update scenarios as often as desired (add lanelets, obstacles,...)
///         4. Delete scenarios from SPOT
///
/// \author Florian Schmucker
/// \date 16.07.2019

#ifndef SPOT_ROS_H
#define SPOT_ROS_H

#define ROS 1
#define BMW 0

#include "../../src/world/obstacle/egoVehicle.h"
#include "../../src/world/obstacle/obstacle_operations.h"
#include "../../src/world/lanelets/lanelet_operations.h"
#include "../../src/inputs/XMLReader.h"

// Doxygen documentation of interface
/// \defgroup group2 ROS_interface
/// @{
/// \brief ROS interface still has to be defined in detail
///
/// @}

#if ROS == 1

    #include "ros/ros.h"
	#include "std_msgs/Int32.h"
	#include <sstream>
	#include <visualization_msgs/MarkerArray.h>
	#include <dynamic_reconfigure/server.h>
	#include <spot/TutorialsConfig.h>
	#include <tf/transform_listener.h>
	#include <message_filters/subscriber.h>
	#include <message_filters/time_synchronizer.h>
	#include <message_filters/sync_policies/approximate_time.h>
	#include <message_filters/sync_policies/exact_time.h>


	#if BMW == 1

		#include "bmw_em_msgs/ObjectDynamicList.h"
		#include "bmw_em_msgs/CommonRoad.h"
		#include "bmw_em_msgs/EgoInfo.h"
		#include "bmw_arch_msgs/VehicleModelDynamics.h"
		#include "bmw_arch_msgs/Odometry.h"
		#include "bmw_sen_msgs/IbeoLaserpointcloud.h"
		#include "inputs/bmw_ros_msg.h"

	#else

		#include "rviz/exportToRVIZ.h"

	#endif
#endif



#endif //SPOT_ROS_H
