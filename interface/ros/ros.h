//
// Created by florian on 02.07.19.
//

#ifndef SPOT_ROS_H
#define SPOT_ROS_H

#define ROS 1
#define BMW 0

#include "../../src/world/obstacle/egoVehicle.h"
#include "../../src/world/obstacle/obstacle_operations.h"
#include "../../src/world/lanelets/lanelet_operations.h"
#include "../../src/inputs/XMLReader.h"

#if ROS == 1

    #include "ros/ros.h"
	#include "std_msgs/Int32.h"
	#include <sstream>
	#include <visualization_msgs/MarkerArray.h>
	#include <dynamic_reconfigure/server.h>
	#include <set_based_prediction/TutorialsConfig.h>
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

		#include "../../src/output/rviz/exportToRVIZ.h"

	#endif
#endif



#endif //SPOT_ROS_H
