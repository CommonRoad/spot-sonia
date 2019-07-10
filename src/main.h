#ifndef HEADER_MAIN
#define HEADER_MAIN

#define ROS 0
#define BMW 0

#include "world/obstacle/egoVehicle.h"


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

		#include "output/rviz/exportToRVIZ.h"

	#endif

#else

	void run_unitTests();

#endif

// expose spot to python interface
double run_spot(std::vector <vehicularLanelet>* lanelets, std::vector <lane>* lanes, std::vector <obstacle*>* obstacles, egoVehicle* myCar, timeStruct timeInterval, int num_threads);

#endif
