/*
 * bmw_ros_msg.h
 *
 *  Created on: Nov 17, 2018
 *      Author: sebastian
 */

#if 1
#ifndef SRC_SPOT_SRC_INPUTS_BMW_ROS_MSG_H_

#include <dynamic_reconfigure/server.h>
#include <set_based_prediction/TutorialsConfig.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/MarkerArray.h>

#include "../../../src/geometry/geometricOperations.h"
#include "../../../src/geometry/rectangle.h"
#include "../../../src/prediction/occupancyCalculation.h"
#include "../../../src/world/lane/lane_operations.h"
#include "../../../src/world/lanelets/lanelet_operations.h"
#include "../../../src/world/obstacle/egoVehicle.h"
#include "../../../src/world/obstacle/obstacle_operations.h"
#include "../../../src/world/obstacle/pedestrian.h"
#include "bmw_em_msgs/CommonRoad.h"
#include "bmw_em_msgs/ObjectDynamicList.h"
#include <typeinfo>

#include <chrono> // for high_resolution_clock

namespace bmwInput {
// initialize lanelets and construct lanes
void newRoadNetwork(const boost::shared_ptr<const bmw_em_msgs::CommonRoad> &msg, ros::Publisher *marker_pub,
                    road_network *rNetwork, parameters param);

/*
 * Calculate occuapncies for a traffic situations for the perceived environment.
 * The calcuations consider uncertainties of the sensors in several ways. The occupancies are published as ROS msg.
 */
std::chrono::duration<double> calcOccupancies(const boost::shared_ptr<const bmw_em_msgs::ObjectDynamicList> &msg,
                                              ros::Publisher *marker_pub, ros::Publisher *rel_marker_pub,
                                              ros::Publisher *egoViz_pub, ros::Publisher *ego_info_pub,
                                              tf::TransformListener *listener, std::vector<obstacle *> *obstacleList,
                                              road_network *net, egoVehicle *egoCar, parameters param);

} // namespace bmwInput

#endif /* SRC_SPOT_SRC_INPUTS_BMW_ROS_MSG_H_ */

#endif
