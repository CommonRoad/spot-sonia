
#if 1
/*
 * bmw_ros_msg.cpp
 *
 *  Created on: Nov 17, 2018
 *      Author: sebastian
 */

#include "bmw_ros_msg.h"

#include "../../../src/world/obstacle/cyclist.h"
#include "../../../src/world/obstacle/motorcycle.h"
#include "../../../src/world/obstacle/passengerCar.h"
#include "../../../src/world/obstacle/truck.h"
#include "../ros/ros.h"
#include "../rviz/exportToRVIZ.h"
#include "bmw_arch_msgs/Odometry.h"
#include "bmw_arch_msgs/VehicleModelDynamics.h"
#include "bmw_em_msgs/EgoInfo.h"
#include "std_msgs/Int32.h"
#include <omp.h>
#include <sstream>
#include <tf/transform_datatypes.h>
#include <tf2/LinearMath/Quaternion.h>

#include <fstream>

#define VIS_LANELETS 0 // visualize lanelets
#define OUPUT 0        // output for evaluation

static tf::Quaternion q_orig(0.5, 0.5, 0.5, 0.5); // start orientation of sphere

// counters
static size_t num_calc = 0;
static size_t ego_not_safe = 0;
static size_t ego_safe = 0;
static size_t violated_c_vmax_vehicles = 0;
static size_t violated_c_vmax_lane_vehicles = 0;
static size_t violated_c_amax_vehicles = 0;
static size_t violated_c_amax_long_vehicles = 0;
static size_t violated_c_engine_vehicles = 0;
static size_t violated_c_back_vehicles = 0;
static size_t violated_c_vmax_vehicles_cyclist = 0;
static size_t violated_c_vmax_lane_cyclist = 0;
static size_t violated_c_amax_cyclist = 0;
static size_t violated_c_amax_long_cyclist = 0;
static size_t violated_c_engine_cyclist = 0;
static size_t violated_c_back_cyclist = 0;
static size_t violated_c_vmax_pedo = 0;
static size_t violated_c_amax_pedo = 0;
static size_t no_init_lanelet_motor = 0;
static size_t no_init_lanelet_cyclist = 0;
static size_t in_road_network_motor = 0;
static size_t in_road_network_cyc = 0;
static size_t num_vehicles = 0;
static size_t num_pedestrians = 0;
static size_t num_obstacles = 0;
static size_t num_relevant_obstacles = 0;
static size_t num_phantom_obstacles = 0;
static size_t num_cyclist = 0;

static double max_fs = 0.2;
static double a_max = 6.0;

// reduction operators for OpenMP
#pragma omp declare reduction(merge_markers : std::vector<visualization_msgs::Marker> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))
#pragma omp declare reduction(merge_obstacles : std::vector<obstacle*> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))
#pragma omp declare reduction(merge_relevantObstacles : std::vector<std::pair<obstacle*, float const*> > : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))

// colors for different traffic participants
const float color_car[3] = {0.0, 1.0, 0.0};
const float color_truck[3] = {1.0, 0.0, 0.0};
const float color_motorcycle[3] = {0.0, 0.0, 1.0};
const float color_cyclist[3] = {0.477, 0.773, 0.804};
const float color_pedestrian[3] = {0.6, 0.196, 0.8};
const float color_static[3] = {0.86, 0.86, 0.86};
const float color_phantom[3] = {0.4117, 0.4117, 0.4117};

void bmwInput::newRoadNetwork(const boost::shared_ptr<const bmw_em_msgs::CommonRoad> &msg, ros::Publisher *marker_pub,
                              road_network *rNetwork, parameters param)
{
    // Record start time
    auto start = boost::chrono::high_resolution_clock::now();
    std::cout << "num lanelets: " << msg->lanelets.size() << std::endl;

    // free space
    (*rNetwork).lanelets.clear();
    (*rNetwork).lanelets.shrink_to_fit();
    (*rNetwork).lanelets.resize(msg->lanelets.size());
    (*rNetwork).lanes.clear();
    (*rNetwork).lanes.shrink_to_fit();

    size_t msg_idx;

// initialize lanelet with borders and center line
#pragma omp parallel for schedule(guided) private(msg_idx)
    for (msg_idx = 0; msg_idx < msg->lanelets.size(); msg_idx++)
    {
        vehicularLanelet newLanelet;
        newLanelet.setId(msg->lanelets[msg_idx].id);

        int i;

        std::vector<vertice> centerVertices(msg->lanelets[msg_idx].centerLine_x.size());
        for (size_t i = 0; i < msg->lanelets[msg_idx].centerLine_x.size(); i++)
        {
            centerVertices[i] = vertice{msg->lanelets[msg_idx].centerLine_x[i], msg->lanelets[msg_idx].centerLine_y[i]};
        }
        newLanelet.setCenterVertices(centerVertices);

        if (msg->lanelets[msg_idx].direction == 2)
        {
            std::vector<vertice> leftBorder(msg->lanelets[msg_idx].leftBoundary_x.size());
            std::vector<vertice> rightBorder(msg->lanelets[msg_idx].leftBoundary_x.size());
            for (i = 0; i < msg->lanelets[msg_idx].leftBoundary_x.size(); i++)
            {
                leftBorder[i] =
                    vertice{msg->lanelets[msg_idx].leftBoundary_x[i], msg->lanelets[msg_idx].leftBoundary_y[i]};
                rightBorder[i] =
                    vertice{msg->lanelets[msg_idx].rightBoundary_x[i], msg->lanelets[msg_idx].rightBoundary_y[i]};
            }

            newLanelet.setLeftBorder(leftBorder);
            newLanelet.setRightBorder(rightBorder);
        }
        else
        {
            std::vector<vertice> leftBorder(msg->lanelets[msg_idx].leftBoundary_x.size());
            std::vector<vertice> rightBorder(msg->lanelets[msg_idx].leftBoundary_x.size());
            int idx = 0;
            for (i = msg->lanelets[msg_idx].leftBoundary_x.size() - 1; i >= 0; i--)
            {
                leftBorder[idx] =
                    vertice{msg->lanelets[msg_idx].leftBoundary_x[i], msg->lanelets[msg_idx].leftBoundary_y[i]};
                rightBorder[idx] =
                    vertice{msg->lanelets[msg_idx].rightBoundary_x[i], msg->lanelets[msg_idx].rightBoundary_y[i]};
                idx++;
            }
            newLanelet.setLeftBorder(leftBorder);
            newLanelet.setRightBorder(rightBorder);
        }

        newLanelet.setSpeedLimit(msg->lanelets[msg_idx].speedLimit);
        (*rNetwork).lanelets[msg_idx] = newLanelet;
    }

    size_t i; // iterator

// add adjacencies between lanelets
#pragma omp parallel for schedule(guided) private(i)
    for (i = 0; i < (*rNetwork).lanelets.size(); i++)
    {
        size_t j, k;
        for (j = 0; j < msg->lanelets[i].predecessor_lanelets.size(); j++)
        {
            for (k = 0; k < (*rNetwork).lanelets.size(); k++)
            {
                if ((*rNetwork).lanelets[k].getId() == msg->lanelets[i].predecessor_lanelets[j])
                {
                    (*rNetwork).lanelets[i].addPredecessor(&(*rNetwork).lanelets[k]);
                    break;
                }
            }
        }
        for (j = 0; j < msg->lanelets[i].successor_lanelets.size(); j++)
        {
            for (k = 0; k < (*rNetwork).lanelets.size(); k++)
            {
                if ((*rNetwork).lanelets[k].getId() == msg->lanelets[i].successor_lanelets[j])
                {
                    (*rNetwork).lanelets[i].addSuccessor(&(*rNetwork).lanelets[k]);
                    break;
                }
            }
        }
        if (msg->lanelets[i].left_lanelet_id != 0)
        {
            for (k = 0; k < (*rNetwork).lanelets.size(); k++)
            {
                if ((*rNetwork).lanelets[k].getId() == msg->lanelets[i].left_lanelet_id)
                {
                    if (msg->lanelets[i].direction == msg->lanelets[k].direction)
                    {
                        (*rNetwork).lanelets[i].setLeftAdjacent(&(*rNetwork).lanelets[k], "same");
                    }
                    else
                    {
                        (*rNetwork).lanelets[i].setLeftAdjacent(&(*rNetwork).lanelets[k], "opposite");
                    }
                    break;
                }
            }
        }
        if (msg->lanelets[i].right_lanelet_id != 0)
        {
            for (k = 0; k < (*rNetwork).lanelets.size(); k++)
            {
                if ((*rNetwork).lanelets[k].getId() == msg->lanelets[i].right_lanelet_id)
                {
                    if (msg->lanelets[i].direction == msg->lanelets[k].direction)
                    {
                        (*rNetwork).lanelets[i].setRightAdjacent(&(*rNetwork).lanelets[k], "same");
                    }
                    else
                    {
                        (*rNetwork).lanelets[i].setRightAdjacent(&(*rNetwork).lanelets[k], "opposite");
                    }
                    break;
                }
            }
        }
        (*rNetwork).lanelets[i].constructOuterPolygon();
    }

#pragma omp parallel num_threads(2)
    {
// construct lanes upon lanelets
#pragma omp master
        createLanesFromLanelets(&(*rNetwork).lanes, &(*rNetwork).lanelets);

// create w_forbidden (union of all lanelets)
#pragma omp single
        {
            rNetwork->unionLanelets = unify_lanelets(&(*rNetwork).lanelets);
        }
    }

    std::cout << "number of lanes: " << (*rNetwork).lanes.size() << std::endl;

#if VIS_LANELETS == 1

    std::vector<visualization_msgs::Marker> markers;

#pragma omp parallel for schedule(guided) private(i) reduction(merge_markers : markers)
    for (i = 0; i < (*rNetwork).lanes.size(); i++)
    {
        const std::vector<vertice> &leftBoundary = (*rNetwork).lanes[i].getLeftBorderVertices();
        const std::vector<vertice> &rightBoundary = (*rNetwork).lanes[i].getRightBorderVertices();
        if (leftBoundary.size() > 0)
        {
            visualization_msgs::Marker marker;
            marker.ns = "aLanelet";
            marker.id = (*rNetwork).lanes[i].getId();
            marker.type = visualization_msgs::Marker::LINE_STRIP;
            marker.action = visualization_msgs::Marker::ADD;
            marker.lifetime = ros::Duration();
            marker.header.frame_id = "/local_map_frame";
            marker.header.stamp = ros::Time(0);
            marker.scale.x = param.scale;
            // Set the color -- be sure to set alpha to something non-zero!
            marker.color.r = 0.0f;
            marker.color.g = 1.0f;
            marker.color.b = 0.0f;
            marker.color.a = 1.0;

            marker.points.resize(leftBoundary.size() * 2 + 1);
            int idx = 0;

            for (size_t idx_3 = 0; idx_3 < leftBoundary.size(); idx_3++)
            {
                geometry_msgs::Point tmp_p;

                tmp_p.x = leftBoundary[idx_3].x;
                tmp_p.y = leftBoundary[idx_3].y;
                marker.points[idx] = tmp_p;
                idx++;
            }

            for (int idx_4 = rightBoundary.size() - 1; idx_4 >= 0; idx_4--)
            {
                geometry_msgs::Point tmp_p;

                tmp_p.x = rightBoundary[idx_4].x;
                tmp_p.y = rightBoundary[idx_4].y;
                marker.points[idx] = tmp_p;
                idx++;
            }
            geometry_msgs::Point end_p;
            end_p.x = leftBoundary[0].x;
            end_p.y = leftBoundary[0].y;
            marker.points.back() = end_p;

            markers.emplace_back(marker);
        }
    }

    // delete previous visualized lanelets
    visualization_msgs::Marker text_marker;
    text_marker.header.frame_id = "/local_map_frame";
    text_marker.type = text_marker.TEXT_VIEW_FACING;
    text_marker.action = text_marker.DELETEALL;
    text_marker.color.a = 0.0; // this is a hack to make marker invisible
    text_marker.lifetime = ros::Duration();
    visualization_msgs::MarkerArray marker_array1;
    marker_array1.markers.emplace_back(text_marker);

    visualization_msgs::MarkerArray markerArray;
    markerArray.markers = std::move(markers);

    marker_pub->publish(marker_array1);
    marker_pub->publish(markerArray);

#endif

// calculate properties of lanes
#pragma omp parallel for schedule(guided) private(i)
    for (i = 0; i < (*rNetwork).lanes.size(); i++)
    {
        (*rNetwork).lanes[i].calculateShortestPath();
        (*rNetwork).lanes[i].constructOuterPolygon();
        (*rNetwork).lanes[i].calcCenterVerticesDistances();
        (*rNetwork).lanes[i].calcMaxSpeedLimit();
    }

    auto finish = boost::chrono::high_resolution_clock::now();
    boost::chrono::duration<double> elapsed = finish - start;

    std::cout << "Elapsed time - Creating Lanes: " << elapsed.count() << " s\n\n";
}

bmw_em_msgs::EgoInfo publishEgoInfo(ros::Publisher *ego_info_pub, egoVehicle *egoCar,
                                    visualization_msgs::MarkerArray occ, mpolygon_t *poly)
{
    bmw_em_msgs::EgoInfo ego_inf;

    ego_inf.header.stamp = ros::Time::now();
    ego_inf.header.frame_id = "/local_map_frame";
    ego_inf.egoPos_x = egoCar->getXpos();
    ego_inf.egoPos_y = egoCar->getYpos();
    ego_inf.egoOrientation = egoCar->getOrientation();
    ego_inf.egoCurvatureVehicleMove = egoCar->getCurvatureVehicleMove();
    ego_inf.egoAcceleration = egoCar->getAcceleration();
    ego_inf.egoVelocity = egoCar->getVelocity();

    mpolygon_t egoLanelets;

    ego_inf.inLanelet_id = 0;
    vehicularLanelet *laneletPtr = egoCar->getInLanelet();

    if (laneletPtr != NULL)
    {
        size_t num_lanelets = 0;
        size_t start_id = laneletPtr->getId();
        ego_inf.inLanelet_id = laneletPtr->getId();
        bmw_em_msgs::Lanelet laneletObj;
        laneletObj.id = laneletPtr->getId();
        laneletObj.speedLimit = laneletPtr->getSpeedLimit();
        egoLanelets.emplace_back(laneletPtr->getOuterPolygon());
        for (size_t i = 0; i < laneletPtr->getLeftBorder().size(); i++)
        {
            laneletObj.leftBoundary_x.emplace_back(laneletPtr->getLeftBorder()[i].x);
            laneletObj.leftBoundary_y.emplace_back(laneletPtr->getLeftBorder()[i].y);
            laneletObj.rightBoundary_x.emplace_back(laneletPtr->getRightBorder()[i].x);
            laneletObj.rightBoundary_y.emplace_back(laneletPtr->getRightBorder()[i].y);
            laneletObj.centerLine_x.emplace_back(laneletPtr->getCenter()[i].x);
            laneletObj.centerLine_y.emplace_back(laneletPtr->getCenter()[i].y);
        }
        ego_inf.lanelets.emplace_back(laneletObj);

        while (!laneletPtr->getSuccessors().empty())
        {
            if (start_id == laneletPtr->getSuccessors()[0]->getId() || num_lanelets > 20)
            {
                break;
            }
            ego_inf.lanelets.back().successor_lanelets.emplace_back(laneletPtr->getSuccessors()[0]->getId());
            laneletPtr = laneletPtr->getSuccessors()[0];
            bmw_em_msgs::Lanelet laneletObj;
            laneletObj.predecessor_lanelets.emplace_back(ego_inf.lanelets.back().id);
            laneletObj.id = laneletPtr->getId();
            laneletObj.speedLimit = laneletPtr->getSpeedLimit();
            egoLanelets.emplace_back(laneletPtr->getOuterPolygon());
            for (size_t i = 0; i < laneletPtr->getLeftBorder().size(); i++)
            {
                laneletObj.leftBoundary_x.emplace_back(laneletPtr->getLeftBorder()[i].x);
                laneletObj.leftBoundary_y.emplace_back(laneletPtr->getLeftBorder()[i].y);
                laneletObj.rightBoundary_x.emplace_back(laneletPtr->getRightBorder()[i].x);
                laneletObj.rightBoundary_y.emplace_back(laneletPtr->getRightBorder()[i].y);
                laneletObj.centerLine_x.emplace_back(laneletPtr->getCenter()[i].x);
                laneletObj.centerLine_y.emplace_back(laneletPtr->getCenter()[i].y);
            }
            num_lanelets++;
            ego_inf.lanelets.emplace_back(laneletObj);
        }

        /*
        if(!egoCar->getInLanelet()->getAdjacentLeft().empty() && egoCar->getInLanelet()->getAdjacentLeftDir() == "same")
        {
                num_lanelets = 0;
                ego_inf.lanelets[0].left_lanelet_id = egoCar->getInLanelet()->getAdjacentLeft()[0]->getId();
                laneletPtr = egoCar->getInLanelet()->getAdjacentLeft()[0];
                start_id = laneletPtr->getId();
                bmw_em_msgs::Lanelet laneletObj;
                laneletObj.id = laneletPtr->getId();
                laneletObj.right_lanelet_id = ego_inf.lanelets[0].id;
                laneletObj.speedLimit = laneletPtr->getSpeedLimit();
                for(size_t i = 0; i < laneletPtr->getLeftBorder().size(); i++)
                {
                        laneletObj.leftBoundary_x.emplace_back(laneletPtr->getLeftBorder()[i].x);
                        laneletObj.leftBoundary_y.emplace_back(laneletPtr->getLeftBorder()[i].y);
                        laneletObj.rightBoundary_x.emplace_back(laneletPtr->getRightBorder()[i].x);
                        laneletObj.rightBoundary_y.emplace_back(laneletPtr->getRightBorder()[i].y);
                        laneletObj.centerLine_x.emplace_back(laneletPtr->getCenter()[i].x);
                        laneletObj.centerLine_y.emplace_back(laneletPtr->getCenter()[i].y);
                }

                ego_inf.lanelets.emplace_back(laneletObj);

                while(!laneletPtr->getSuccessors().empty())
                {
                        if(start_id == laneletPtr->getSuccessors()[0]->getId() || num_lanelets > 20)
                        {
                                break;
                        }
                        ego_inf.lanelets.back().successor_lanelets.emplace_back(laneletPtr->getSuccessors()[0]->getId());
                        laneletPtr = laneletPtr->getSuccessors()[0];
                        bmw_em_msgs::Lanelet laneletObj;
                        laneletObj.predecessor_lanelets.emplace_back(ego_inf.lanelets.back().id);
                        laneletObj.id = laneletPtr->getId();
                        laneletObj.speedLimit = laneletPtr->getSpeedLimit();
                        for(size_t i = 0; i < laneletPtr->getLeftBorder().size(); i++)
                        {
                                laneletObj.leftBoundary_x.emplace_back(laneletPtr->getLeftBorder()[i].x);
                                laneletObj.leftBoundary_y.emplace_back(laneletPtr->getLeftBorder()[i].y);
                                laneletObj.rightBoundary_x.emplace_back(laneletPtr->getRightBorder()[i].x);
                                laneletObj.rightBoundary_y.emplace_back(laneletPtr->getRightBorder()[i].y);
                                laneletObj.centerLine_x.emplace_back(laneletPtr->getCenter()[i].x);
                                laneletObj.centerLine_y.emplace_back(laneletPtr->getCenter()[i].y);
                        }
                        ego_inf.lanelets.emplace_back(laneletObj);
                        num_lanelets++;
                }

        }
        if(!egoCar->getInLanelet()->getAdjacentRight().empty() && egoCar->getInLanelet()->getAdjacentRightDir() ==
        "same")
        {
                num_lanelets = 0;
                ego_inf.lanelets[0].right_lanelet_id = egoCar->getInLanelet()->getAdjacentRight()[0]->getId();
                laneletPtr = egoCar->getInLanelet()->getAdjacentRight()[0];
                start_id = laneletPtr->getId();
                bmw_em_msgs::Lanelet laneletObj;
                laneletObj.id = laneletPtr->getId();
                laneletObj.left_lanelet_id = ego_inf.lanelets[0].id;
                laneletObj.speedLimit = laneletPtr->getSpeedLimit();
                for(size_t i = 0; i < laneletPtr->getLeftBorder().size(); i++)
                {
                        laneletObj.leftBoundary_x.emplace_back(laneletPtr->getLeftBorder()[i].x);
                        laneletObj.leftBoundary_y.emplace_back(laneletPtr->getLeftBorder()[i].y);
                        laneletObj.rightBoundary_x.emplace_back(laneletPtr->getRightBorder()[i].x);
                        laneletObj.rightBoundary_y.emplace_back(laneletPtr->getRightBorder()[i].y);
                        laneletObj.centerLine_x.emplace_back(laneletPtr->getCenter()[i].x);
                        laneletObj.centerLine_y.emplace_back(laneletPtr->getCenter()[i].y);
                }
                ego_inf.lanelets.emplace_back(laneletObj);

                while(!laneletPtr->getSuccessors().empty())
                {
                        if(start_id == laneletPtr->getSuccessors()[0]->getId() || num_lanelets > 20)
                        {
                                break;
                        }
                        ego_inf.lanelets.back().successor_lanelets.emplace_back(laneletPtr->getSuccessors()[0]->getId());
                        laneletPtr = laneletPtr->getSuccessors()[0];


                        bmw_em_msgs::Lanelet laneletObj;
                        laneletObj.predecessor_lanelets.emplace_back(ego_inf.lanelets.back().id);
                        laneletObj.id = laneletPtr->getId();
                        laneletObj.speedLimit = laneletPtr->getSpeedLimit();
                        for(size_t i = 0; i < laneletPtr->getLeftBorder().size(); i++)
                        {
                                laneletObj.leftBoundary_x.emplace_back(laneletPtr->getLeftBorder()[i].x);
                                laneletObj.leftBoundary_y.emplace_back(laneletPtr->getLeftBorder()[i].y);
                                laneletObj.rightBoundary_x.emplace_back(laneletPtr->getRightBorder()[i].x);
                                laneletObj.rightBoundary_y.emplace_back(laneletPtr->getRightBorder()[i].y);
                                laneletObj.centerLine_x.emplace_back(laneletPtr->getCenter()[i].x);
                                laneletObj.centerLine_y.emplace_back(laneletPtr->getCenter()[i].y);
                        }
                        ego_inf.lanelets.emplace_back(laneletObj);
                        num_lanelets++;
                }

        }
        */
    }
    *poly = egoLanelets;
    return ego_inf;
}

std::chrono::duration<double>
bmwInput::calcOccupancies(const boost::shared_ptr<const bmw_em_msgs::ObjectDynamicList> &msg,
                          ros::Publisher *marker_pub, ros::Publisher *rel_marker_pub, ros::Publisher *egoViz_pub,
                          ros::Publisher *ego_info_pub, tf::TransformListener *listener,
                          std::vector<obstacle *> *obstacleList, road_network *net, egoVehicle *egoCar,
                          parameters param)
{

    // counter for number of calculations
    num_calc++;

    ROS_INFO("Number of obstacles: [%zu]", msg->dynamic_objects.size());

    size_t i, j;

    //
    std::vector<obstacle *> oldObstacles = *obstacleList;

    // free memory of list
    obstacleList->clear();
    obstacleList->shrink_to_fit();

    // delete previous visualized occupancies
    visualization_msgs::Marker text_marker;
    text_marker.header.frame_id = "/local_map_frame";
    text_marker.type = text_marker.TEXT_VIEW_FACING;
    text_marker.action = text_marker.DELETEALL;
    text_marker.color.a = 0.0; // this is a hack to make marker invisible
    text_marker.lifetime = ros::Duration();
    visualization_msgs::MarkerArray marker_array1;
    marker_array1.markers.emplace_back(text_marker);

    // acceleration based occupancy of the ego vehicle of the whole time horizon
    mpolygon_t egoPolygonM1;
    egoCar->M1_fast(timeStruct{0.0, param.timeHorizon.ending, param.timeHorizon.ending}, &egoPolygonM1);

    // container for ROS messages
    visualization_msgs::MarkerArray markerArray;
    visualization_msgs::MarkerArray relMarkerArray;
    visualization_msgs::MarkerArray egoArray;

    std::vector<lane> relevantLanes;

    // all obstacles of the current measurement
    std::vector<obstacle *> obstacles;

    // marker for visualization
    std::vector<visualization_msgs::Marker> markers;

    std::vector<std::pair<obstacle *, float const *>> relevantObstacles;

    std::vector<obstacle *> phantomObstacles;

    // create phantom obstacles at boundaries of sensor range
    if (param.phantomObstacles)
    {
        phantomObstacles = addPhantomObstacles(&(net->lanelets), vertice{egoCar->getXpos(), egoCar->getYpos()},
                                               egoCar->getOrientation(), &param, &egoPolygonM1[0]);
    }

#pragma omp parallel
    {

// obstacle
#pragma omp master
        {
            determineRelevantLanes(&(net->lanes), &egoPolygonM1[0], &relevantLanes); // intersect lanes by O_{1,ego}
            egoCar->lanes_of_position(&relevantLanes, &(net->lanelets));
            egoCar->calcTrajectory(param.timeHorizon); // calculate
            if (param.constVelPred_ego)
            {
                egoCar->constantVelocityPrediction(param.timeHorizon, &relevantLanes);
            }
        }

// traverse obstacles
#pragma omp for schedule(guided) private(i) reduction(merge_markers                                                    \
                                                      : markers) reduction(merge_obstacles                             \
                                                                           : obstacles)                                \
    reduction(merge_relevantObstacles                                                                                  \
              : relevantObstacles)
        for (i = 0; i < msg->dynamic_objects.size(); i++)
        {

            // class probabilities of membership
            std::vector<int> classProbs{
                (int)msg->dynamic_objects[i].class_prob_car,        (int)msg->dynamic_objects[i].class_prob_truck,
                (int)msg->dynamic_objects[i].class_prob_motorcycle, (int)msg->dynamic_objects[i].class_prob_bicycle,
                (int)msg->dynamic_objects[i].class_prob_pedestrian, (int)msg->dynamic_objects[i].class_prob_stationary,
                (int)msg->dynamic_objects[i].class_prob_unknown};

            // get status of obstacle of the last measurement (if there was an instance in the last measurement)
            auto prevObstInstance = std::find_if(oldObstacles.begin(), oldObstacles.end(), [&](obstacle *const obj) {
                return obj->getId() == (size_t)msg->dynamic_objects[i].id;
            });

            // get class membership (
            std::vector<int>::iterator maxElem;
            maxElem = std::max_element(classProbs.begin(), classProbs.end());
            int intClass = std::distance(classProbs.begin(), maxElem);

            // get pose of obstacle in time-independent frame (local-map-frame)
            geometry_msgs::PoseStamped poseIn, poseOut;
            poseIn.header.frame_id = msg->header.frame_id;
            poseIn.header.stamp = ros::Time(0);
            poseIn.pose.position.x = msg->dynamic_objects[i].x;
            poseIn.pose.position.y = msg->dynamic_objects[i].y;
            poseIn.pose.position.z = 0;
            poseIn.pose.orientation = tf::createQuaternionMsgFromYaw(msg->dynamic_objects[i].orientation);
            listener->transformPose("/local_map_frame", poseIn, poseOut);
            double q0 = poseOut.pose.orientation.w;
            double q1 = poseOut.pose.orientation.x;
            double q2 = poseOut.pose.orientation.y;
            double q3 = poseOut.pose.orientation.z;
            double yaw = atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3));

            /* plausibility checks */
            if (intClass < 5 && *maxElem < 50)
            {

                // check if obstacle behaves like a pedestrian
                if (intClass != 4 && intClass != 3 && (int)msg->dynamic_objects[i].class_prob_pedestrian > 15)
                {

                    std::vector<vehicularLanelet *> inLanelets =
                        findLaneletByPosition(&(net->lanelets), poseOut.pose.position.x, poseOut.pose.position.y);
                    if (inLanelets.empty())
                    {
                        intClass = 4;
                    }
                    else if (inLanelets.size() == 1)
                    {
                        // calculate orientation of lanelet at obstacle position
                        double orientation = calcAngleOfVerticesAtPosition(
                            inLanelets[0]->getCenter(), vertice{poseOut.pose.position.x, poseOut.pose.position.y});

                        double orientationDiff = M_PI - std::abs(std::abs(yaw - orientation) - M_PI);
                        // obstacle is only in a lanelet if it has approx. the same orientation
                        if (orientationDiff > M_PI / 5 && orientationDiff < 4 * M_PI / 5)
                        {
                            intClass = 4;
                        }
                    }
                }
            }
            else if (intClass >= 5)
            {
                /*
                 *  check if static obstacle was dynamic in previous messages.
                 *  If an static obstacle was dynamic in a previous measurement it is also considered as dynamic in the
                 * current one.
                 */
                if (prevObstInstance != oldObstacles.end())
                {
                    if (dynamic_cast<dynamicObstacle *>(*prevObstInstance))
                    {
                        if ((msg->header.stamp.toSec() -
                             dynamic_cast<dynamicObstacle *>(*prevObstInstance)->getTimeStamp()) < 1)
                        {
                            if (dynamic_cast<truck *>(*prevObstInstance))
                            {
                                truck *oldTruck = dynamic_cast<truck *>(*prevObstInstance);
                                truck *newTruck = new truck(
                                    param.a_max_vehicles, param.a_long_max_vehicles, param.a_long_min_vehicles,
                                    param.v_max_vehicles, param.v_s_vehicles, param.speedingFactor,
                                    param.occM1_vehicles, param.occM2_vehicles, param.occM3_vehicles);
                                newTruck->setId((int)msg->dynamic_objects[i].id);
                                newTruck->setPosition(oldTruck->getXpos(), oldTruck->getYpos());
                                newTruck->setVelocity(oldTruck->getVelocity());
                                newTruck->setVelocityError(oldTruck->getVelocityError());
                                newTruck->setOrientation(oldTruck->getOrientation());
                                newTruck->setOrientationError(oldTruck->getOrientationError());
                                newTruck->setAcceleration(oldTruck->getAcceleration());
                                newTruck->setAccelerationError(oldTruck->getAccelerationError());
                                newTruck->setAccelerationLongitudinal(oldTruck->getAccelerationLongitudinal());
                                newTruck->setAccelerationLongitudinalError(
                                    oldTruck->getAccelerationLongitudinalError());
                                newTruck->setTimeStamp(oldTruck->getTimeStamp());
                                newTruck->setOffset(msg->header.stamp.toSec() - oldTruck->getTimeStamp());

                                float const *color;
                                newTruck->setClassProb(0);
                                newTruck->setClassType(classType::Truck);
                                color = color_truck;
                                rectangle *old_rect =
                                    dynamic_cast<rectangle *>(dynamic_cast<vehicle *>(*prevObstInstance)->getShape());
                                rectangle *rect = new rectangle(old_rect->getLength(), old_rect->getWidth(),
                                                                old_rect->getRawLength(), old_rect->getRawWidth());
                                newTruck->setShape(rect);

                                newTruck->setVmax(oldTruck->getVmax());
                                newTruck->setAmax(oldTruck->getAmax());
                                newTruck->setVs(oldTruck->getVs());
                                newTruck->setAmaxLong(oldTruck->getAmaxLong());
                                newTruck->setAminLong(oldTruck->getAminLong());

                                obstacles.emplace_back(newTruck);

                                if (newTruck->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                                {
                                    relevantObstacles.emplace_back(newTruck, color);
                                }

                                continue;
                            }
                            else if (dynamic_cast<passengerCar *>(*prevObstInstance))
                            {
                                passengerCar *oldCar = dynamic_cast<passengerCar *>(*prevObstInstance);
                                passengerCar *newCar = new passengerCar(
                                    param.a_max_vehicles, param.a_long_max_vehicles, param.a_long_min_vehicles,
                                    param.v_max_vehicles, param.v_s_vehicles, param.speedingFactor,
                                    param.occM1_vehicles, param.occM2_vehicles, param.occM3_vehicles);
                                newCar->setId((int)msg->dynamic_objects[i].id);
                                newCar->setPosition(oldCar->getXpos(), oldCar->getYpos());
                                newCar->setVelocity(oldCar->getVelocity());
                                newCar->setVelocityError(oldCar->getVelocityError());
                                newCar->setOrientation(oldCar->getOrientation());
                                newCar->setOrientationError(oldCar->getOrientationError());
                                newCar->setAcceleration(oldCar->getAcceleration());
                                newCar->setAccelerationError(oldCar->getAccelerationError());
                                newCar->setAccelerationLongitudinal(oldCar->getAccelerationLongitudinal());
                                newCar->setAccelerationLongitudinalError(oldCar->getAccelerationLongitudinalError());
                                newCar->setTimeStamp(oldCar->getTimeStamp());
                                newCar->setOffset(msg->header.stamp.toSec() - oldCar->getTimeStamp());

                                float const *color;
                                newCar->setClassProb(0);
                                newCar->setClassType(classType::Car);
                                color = color_car;
                                rectangle *old_rect =
                                    dynamic_cast<rectangle *>(dynamic_cast<vehicle *>(*prevObstInstance)->getShape());
                                rectangle *rect = new rectangle(old_rect->getLength(), old_rect->getWidth(),
                                                                old_rect->getRawLength(), old_rect->getRawWidth());
                                newCar->setShape(rect);

                                newCar->setVmax(oldCar->getVmax());
                                newCar->setAmax(oldCar->getAmax());
                                newCar->setSpeedingFactor(oldCar->getSpeedingFactor());
                                newCar->setVs(oldCar->getVs());
                                newCar->setAmaxLong(oldCar->getAmaxLong());
                                newCar->setAminLong(oldCar->getAminLong());

                                obstacles.emplace_back(newCar);

                                if (newCar->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                                {
                                    relevantObstacles.emplace_back(newCar, color);
                                }
                                continue;
                            }
                            else if (dynamic_cast<motorcycle *>(*prevObstInstance))
                            {
                                motorcycle *oldMotorcycle = dynamic_cast<motorcycle *>(*prevObstInstance);
                                motorcycle *newMotorcycle = new motorcycle(
                                    param.a_max_vehicles, param.a_long_max_vehicles, param.a_long_min_vehicles,
                                    param.v_max_vehicles, param.v_s_vehicles, param.speedingFactor,
                                    param.occM1_vehicles, param.occM2_vehicles, param.occM3_vehicles);
                                newMotorcycle->setId((int)msg->dynamic_objects[i].id);
                                newMotorcycle->setPosition(oldMotorcycle->getXpos(), oldMotorcycle->getYpos());
                                newMotorcycle->setVelocity(oldMotorcycle->getVelocity());
                                newMotorcycle->setVelocityError(oldMotorcycle->getVelocityError());
                                newMotorcycle->setOrientation(oldMotorcycle->getOrientation());
                                newMotorcycle->setOrientationError(oldMotorcycle->getOrientationError());
                                newMotorcycle->setAcceleration(oldMotorcycle->getAcceleration());
                                newMotorcycle->setAccelerationError(oldMotorcycle->getAccelerationError());
                                newMotorcycle->setAccelerationLongitudinal(
                                    oldMotorcycle->getAccelerationLongitudinal());
                                newMotorcycle->setAccelerationLongitudinalError(
                                    oldMotorcycle->getAccelerationLongitudinalError());
                                newMotorcycle->setTimeStamp(oldMotorcycle->getTimeStamp());
                                newMotorcycle->setOffset(msg->header.stamp.toSec() - oldMotorcycle->getTimeStamp());

                                float const *color;
                                newMotorcycle->setClassProb(0);
                                newMotorcycle->setClassType(classType::Motorcycle);
                                color = color_motorcycle;
                                rectangle *old_rect =
                                    dynamic_cast<rectangle *>(dynamic_cast<vehicle *>(*prevObstInstance)->getShape());
                                rectangle *rect = new rectangle(old_rect->getLength(), old_rect->getWidth(),
                                                                old_rect->getRawLength(), old_rect->getRawWidth());
                                newMotorcycle->setShape(rect);

                                newMotorcycle->setVmax(oldMotorcycle->getVmax());
                                newMotorcycle->setAmax(oldMotorcycle->getAmax());
                                newMotorcycle->setSpeedingFactor(oldMotorcycle->getSpeedingFactor());
                                newMotorcycle->setVs(oldMotorcycle->getVs());
                                newMotorcycle->setAmaxLong(oldMotorcycle->getAmaxLong());
                                newMotorcycle->setAminLong(oldMotorcycle->getAminLong());

                                obstacles.emplace_back(newMotorcycle);

                                if (newMotorcycle->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                                {
                                    relevantObstacles.emplace_back(newMotorcycle, color);
                                }

                                continue;
                            }
                            else if (dynamic_cast<cyclist *>(*prevObstInstance))
                            {
                                cyclist *oldCyclist = dynamic_cast<cyclist *>(*prevObstInstance);
                                cyclist *newCyclist =
                                    new cyclist(param.a_max_cyclist, param.a_long_max_cyclist, param.a_long_min_cyclist,
                                                param.v_max_cyclist, param.v_s_cyclist, param.speedingFactor,
                                                param.occM1_vehicles, param.occM2_vehicles, param.occM3_vehicles);
                                newCyclist->setId((int)msg->dynamic_objects[i].id);
                                newCyclist->setPosition(oldCyclist->getXpos(), oldCyclist->getYpos());
                                newCyclist->setVelocity(oldCyclist->getVelocity());
                                newCyclist->setVelocityError(oldCyclist->getVelocityError());
                                newCyclist->setOrientation(oldCyclist->getOrientation());
                                newCyclist->setOrientationError(oldCyclist->getOrientationError());
                                newCyclist->setAcceleration(oldCyclist->getAcceleration());
                                newCyclist->setAccelerationError(oldCyclist->getAccelerationError());
                                newCyclist->setAccelerationLongitudinal(oldCyclist->getAccelerationLongitudinal());
                                newCyclist->setAccelerationLongitudinalError(
                                    oldCyclist->getAccelerationLongitudinalError());
                                newCyclist->setTimeStamp(oldCyclist->getTimeStamp());
                                newCyclist->setOffset(msg->header.stamp.toSec() - oldCyclist->getTimeStamp());

                                float const *color;
                                newCyclist->setClassProb(0);
                                newCyclist->setClassType(classType::Cyclist);
                                color = color_cyclist;
                                rectangle *old_rect =
                                    dynamic_cast<rectangle *>(dynamic_cast<vehicle *>(*prevObstInstance)->getShape());
                                rectangle *rect = new rectangle(old_rect->getLength(), old_rect->getWidth(),
                                                                old_rect->getRawLength(), old_rect->getRawWidth());
                                newCyclist->setShape(rect);

                                newCyclist->setVmax(oldCyclist->getVmax());
                                newCyclist->setAmax(oldCyclist->getAmax());
                                newCyclist->setSpeedingFactor(oldCyclist->getSpeedingFactor());
                                newCyclist->setVs(oldCyclist->getVs());
                                newCyclist->setAmaxLong(oldCyclist->getAmaxLong());
                                newCyclist->setAminLong(oldCyclist->getAminLong());

                                obstacles.emplace_back(newCyclist);

                                // check if obstacle is relevant for trajectory planning
                                if (newCyclist->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                                {
                                    relevantObstacles.emplace_back(newCyclist, color);
                                }

                                continue;
                            }
                            else if (dynamic_cast<pedestrian *>(*prevObstInstance))
                            {
                                pedestrian *oldPedestrian = dynamic_cast<pedestrian *>(*prevObstInstance);
                                pedestrian *newPedo =
                                    new pedestrian(param.a_max_pedestrians, param.a_stop_pedestrians,
                                                   param.v_max_pedestrians, param.num_vertices,
                                                   param.occDynamicBased_pedestrians, param.occRuleBased_pedestrians,
                                                   param.dSlack, param.bstop, param.bslack, param.bperp);
                                newPedo->setId((int)msg->dynamic_objects[i].id);
                                newPedo->setPosition(oldPedestrian->getXpos(), oldPedestrian->getYpos());
                                newPedo->setVelocity(oldPedestrian->getVelocity());
                                newPedo->setVelocityError(oldPedestrian->getVelocityError());
                                newPedo->setOrientation(oldPedestrian->getOrientation());
                                newPedo->setOrientationError(oldPedestrian->getOrientationError());
                                newPedo->setAcceleration(oldPedestrian->getAcceleration());
                                newPedo->setAccelerationError(oldPedestrian->getAccelerationError());
                                newPedo->setTimeStamp(oldPedestrian->getTimeStamp());
                                newPedo->setOffset(msg->header.stamp.toSec() - oldPedestrian->getTimeStamp());

                                circle *old_circ =
                                    dynamic_cast<circle *>(dynamic_cast<pedestrian *>(*prevObstInstance)->getShape());
                                circle *circ = new circle(old_circ->getRadius());

                                if (!oldPedestrian->getbCross())
                                {
                                    newPedo->setOperp(oldPedestrian->getOperp());
                                }
                                newPedo->setVmax(oldPedestrian->getVmax());
                                newPedo->setAmax(oldPedestrian->getAmax());

                                obstacles.emplace_back(newPedo);

                                float const *color;
                                color = color_pedestrian;
                                newPedo->setClassProb(0);
                                newPedo->setClassType(classType::Pedestrian);

                                // check if constraints and upper/lower bounds are still valid
                                newPedo->manageConstraints();

                                if (newPedo->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                                {
                                    relevantObstacles.emplace_back(newPedo, color);
                                }
                                continue;
                            }
                        }
                    }
                }
            }
            /* plausibility checks end*/

            /* create obstacles */
            if (intClass == 0)
            {
                // get uncertainties
                double vel_error = msg->dynamic_objects[i].err_v_lon;
                double or_error = msg->dynamic_objects[i].err_orientation;
                double pos_diag_err = std::sqrt(std::pow(msg->dynamic_objects[i].err_x, 2.0) +
                                                std::pow(msg->dynamic_objects[i].err_y, 2.0));
                double err_length = msg->dynamic_objects[i].err_length;
                double err_width = msg->dynamic_objects[i].err_width;
                passengerCar *newCar =
                    new passengerCar(param.a_max_vehicles, param.a_long_max_vehicles, param.a_long_min_vehicles,
                                     param.v_max_vehicles, param.v_s_vehicles, param.speedingFactor,
                                     param.occM1_vehicles, param.occM2_vehicles, param.occM3_vehicles);
                newCar->setId((int)msg->dynamic_objects[i].id);
                newCar->setPosition(poseOut.pose.position.x, poseOut.pose.position.y);
                newCar->setVelocity(
                    msg->dynamic_objects[i]
                        .v_lon); // Lateral velocity is assumed to be zero due to no slip angle estimation of objects.
                newCar->setVelocityError(vel_error);

                newCar->setOrientation(yaw);
                newCar->setOrientationError(or_error);
                newCar->setAcceleration(
                    sqrt(std::pow(msg->dynamic_objects[i].err_ax_abs + msg->dynamic_objects[i].ax_abs, 2.0) +
                         std::pow(msg->dynamic_objects[i].err_ay_abs + msg->dynamic_objects[i].ay_abs, 2.0)));
                newCar->setAccelerationLongitudinal(msg->dynamic_objects[i].a_lon);
                newCar->setAccelerationLongitudinalError(msg->dynamic_objects[i].err_a_lon);
                newCar->setTimeStamp(msg->header.stamp.toSec());
                // newCar->setOffset((ros::Time::now() - msg->header.stamp).toSec());

                // shape of current measurement
                double length, width;
                length = msg->dynamic_objects[i].length;
                width = msg->dynamic_objects[i].width;

                if (prevObstInstance != oldObstacles.end())
                {
                    // take the biggest shape of all occurences of the obstacle
                    if (dynamic_cast<vehicle *>(*prevObstInstance) || dynamic_cast<staticObstacle *>(*prevObstInstance))
                    {
                        rectangle *old_rect =
                            dynamic_cast<rectangle *>(dynamic_cast<obstacle *>(*prevObstInstance)->getShape());
                        if (msg->dynamic_objects[i].length < old_rect->getRawLength())
                        {
                            length = old_rect->getRawLength();
                        }
                        if (msg->dynamic_objects[i].width < old_rect->getRawWidth())
                        {
                            width = old_rect->getRawWidth();
                        }
                    }

                    // if a constriant was violated in the last measuremnet, use updated variables
                    if (dynamic_cast<passengerCar *>(*prevObstInstance))
                    {
                        vehicle *prevInst = dynamic_cast<vehicle *>(*prevObstInstance);
                        newCar->setVmax(prevInst->getVmax());
                        newCar->setAmax(prevInst->getAmax());
                        newCar->setSpeedingFactor(prevInst->getSpeedingFactor());
                        newCar->setVs(prevInst->getVs());
                        newCar->setAmaxLong(prevInst->getAmaxLong());
                        newCar->setAminLong(prevInst->getAminLong());
                    }
                }

                obstacles.emplace_back(newCar);

                newCar->setClassProb((double)*maxElem);
                newCar->setClassType(classType::Car);
                float const *color;
                color = color_car;

                rectangle *rect =
                    new rectangle(length + err_length + pos_diag_err, width + err_width + pos_diag_err, length, width);
                newCar->setShape(rect);

                // check if constraints and upper/lower bounds are still valid
                newCar->manageConstraints();

                // check if obstacle is relevant for trajectory planning
                if (newCar->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                {
                    relevantObstacles.emplace_back(newCar, color);
                }
            }
            else if (intClass == 1)
            {
                // get uncertainties
                double vel_error = msg->dynamic_objects[i].err_v_lon;
                double or_error = msg->dynamic_objects[i].err_orientation;
                double pos_diag_err = std::sqrt(std::pow(msg->dynamic_objects[i].err_x, 2.0) +
                                                std::pow(msg->dynamic_objects[i].err_y, 2.0));
                double err_length = msg->dynamic_objects[i].err_length;
                double err_width = msg->dynamic_objects[i].err_width;

                truck *newTruck = new truck(param.a_max_vehicles, param.a_long_max_vehicles, param.a_long_min_vehicles,
                                            param.v_max_vehicles, param.v_s_vehicles, param.speedingFactor,
                                            param.occM1_vehicles, param.occM2_vehicles, param.occM3_vehicles);
                newTruck->setId((int)msg->dynamic_objects[i].id);
                newTruck->setPosition(poseOut.pose.position.x, poseOut.pose.position.y);
                newTruck->setVelocity(
                    msg->dynamic_objects[i]
                        .v_lon); // Lateral velocity is assumed to be zero due to no slip angle estimation of objects.
                newTruck->setVelocityError(vel_error);
                newTruck->setOrientation(yaw);
                newTruck->setOrientationError(or_error);
                newTruck->setAcceleration(
                    sqrt(std::pow(msg->dynamic_objects[i].err_ax_abs + msg->dynamic_objects[i].ax_abs, 2.0) +
                         std::pow(msg->dynamic_objects[i].err_ay_abs + msg->dynamic_objects[i].ay_abs, 2.0)));
                newTruck->setAccelerationLongitudinal(msg->dynamic_objects[i].a_lon);
                newTruck->setAccelerationLongitudinalError(msg->dynamic_objects[i].err_a_lon);
                newTruck->setTimeStamp(msg->header.stamp.toSec());
                // newTruck->setOffset(ros::Time(0).toSec() - msg->header.stamp.toSec());

                double length, width;

                length = msg->dynamic_objects[i].length;
                width = msg->dynamic_objects[i].width;

                if (prevObstInstance != oldObstacles.end())
                {
                    if (dynamic_cast<vehicle *>(*prevObstInstance) || dynamic_cast<staticObstacle *>(*prevObstInstance))
                    {
                        rectangle *old_rect =
                            dynamic_cast<rectangle *>(dynamic_cast<obstacle *>(*prevObstInstance)->getShape());
                        if (msg->dynamic_objects[i].length < old_rect->getRawLength())
                        {
                            length = old_rect->getRawLength();
                        }
                        if (msg->dynamic_objects[i].width < old_rect->getRawWidth())
                        {
                            width = old_rect->getRawWidth();
                        }
                    }

                    if (dynamic_cast<truck *>(*prevObstInstance))
                    {
                        vehicle *prevInst = dynamic_cast<vehicle *>(*prevObstInstance);
                        newTruck->setVmax(prevInst->getVmax());
                        newTruck->setAmax(prevInst->getAmax());
                        newTruck->setSpeedingFactor(prevInst->getSpeedingFactor());
                        newTruck->setVs(prevInst->getVs());
                        newTruck->setAmaxLong(prevInst->getAmaxLong());
                        newTruck->setAminLong(prevInst->getAminLong());
                    }
                }

                obstacles.emplace_back(newTruck);

                float const *color;
                newTruck->setClassProb((double)*maxElem);
                newTruck->setClassType(classType::Truck);
                color = color_truck;

                rectangle *rect = new rectangle(length + err_length + pos_diag_err, width + err_width + pos_diag_err,
                                                length + err_length, width + err_width);
                newTruck->setShape(rect);

                // check if constraints and upper/lower bounds are still valid
                newTruck->manageConstraints();

                // check if obstacle is relevant for trajectory planning
                if (newTruck->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                {
                    relevantObstacles.emplace_back(newTruck, color);
                }
            }
            else if (intClass == 2)
            {

                // get uncertainties
                double vel_error = msg->dynamic_objects[i].err_v_lon;
                double or_error = msg->dynamic_objects[i].err_orientation;
                double pos_diag_err = std::sqrt(std::pow(msg->dynamic_objects[i].err_x, 2.0) +
                                                std::pow(msg->dynamic_objects[i].err_y, 2.0));
                double err_length = msg->dynamic_objects[i].err_length;
                double err_width = msg->dynamic_objects[i].err_width;

                motorcycle *newMotorcycle =
                    new motorcycle(param.a_max_vehicles, param.a_long_max_vehicles, param.a_long_min_vehicles,
                                   param.v_max_vehicles, param.v_s_vehicles, param.speedingFactor, param.occM1_vehicles,
                                   param.occM2_vehicles, param.occM3_vehicles);
                newMotorcycle->setId((int)msg->dynamic_objects[i].id);
                newMotorcycle->setPosition(poseOut.pose.position.x, poseOut.pose.position.y);
                newMotorcycle->setVelocity(
                    msg->dynamic_objects[i]
                        .v_lon); // Lateral velocity is assumed to be zero due to no slip angle estimation of objects.
                newMotorcycle->setVelocityError(vel_error);
                newMotorcycle->setOrientation(yaw);
                newMotorcycle->setOrientationError(or_error);
                newMotorcycle->setAcceleration(
                    sqrt(std::pow(msg->dynamic_objects[i].err_ax_abs + msg->dynamic_objects[i].ax_abs, 2.0) +
                         std::pow(msg->dynamic_objects[i].err_ay_abs + msg->dynamic_objects[i].ay_abs, 2.0)));
                newMotorcycle->setAccelerationLongitudinal(msg->dynamic_objects[i].a_lon);
                newMotorcycle->setAccelerationLongitudinalError(msg->dynamic_objects[i].err_a_lon);
                newMotorcycle->setTimeStamp(msg->header.stamp.toSec());
                // newMotorcycle->setOffset(ros::Time(0).toSec() - msg->header.stamp.toSec());

                double length, width;

                length = msg->dynamic_objects[i].length;
                width = msg->dynamic_objects[i].width;

                if (prevObstInstance != oldObstacles.end())
                {
                    if (dynamic_cast<vehicle *>(*prevObstInstance) || dynamic_cast<staticObstacle *>(*prevObstInstance))
                    {
                        rectangle *old_rect =
                            dynamic_cast<rectangle *>(dynamic_cast<obstacle *>(*prevObstInstance)->getShape());
                        if (msg->dynamic_objects[i].length < old_rect->getRawLength())
                        {
                            length = old_rect->getRawLength();
                        }
                        if (msg->dynamic_objects[i].width < old_rect->getRawWidth())
                        {
                            width = old_rect->getRawWidth();
                        }
                    }

                    if (dynamic_cast<motorcycle *>(*prevObstInstance))
                    {
                        vehicle *prevInst = dynamic_cast<vehicle *>(*prevObstInstance);
                        newMotorcycle->setVmax(prevInst->getVmax());
                        newMotorcycle->setAmax(prevInst->getAmax());
                        newMotorcycle->setSpeedingFactor(prevInst->getSpeedingFactor());
                        newMotorcycle->setVs(prevInst->getVs());
                        newMotorcycle->setAmaxLong(prevInst->getAmaxLong());
                        newMotorcycle->setAminLong(prevInst->getAminLong());
                    }
                }

                obstacles.emplace_back(newMotorcycle);

                float const *color;
                newMotorcycle->setClassProb((double)*maxElem);
                newMotorcycle->setClassType(classType::Motorcycle);
                color = color_motorcycle;

                rectangle *rect = new rectangle(length + err_length + pos_diag_err, width + err_width + pos_diag_err,
                                                length + err_length, width + err_width);
                newMotorcycle->setShape(rect);

                // check if constraints and upper/lower bounds are still valid
                newMotorcycle->manageConstraints();

                // check if obstacle is relevant for trajectory planning
                if (newMotorcycle->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                {
                    relevantObstacles.emplace_back(newMotorcycle, color);
                }
            }
            else if (intClass == 3)
            {
                // get uncertainties
                double vel_error = msg->dynamic_objects[i].err_v_lon;
                double or_error = msg->dynamic_objects[i].err_orientation;
                double pos_diag_err = std::sqrt(std::pow(msg->dynamic_objects[i].err_x, 2.0) +
                                                std::pow(msg->dynamic_objects[i].err_y, 2.0));
                double err_length = msg->dynamic_objects[i].err_length;
                double err_width = msg->dynamic_objects[i].err_width;

                cyclist *newCyclist =
                    new cyclist(param.a_max_cyclist, param.a_long_max_cyclist, param.a_long_min_cyclist,
                                param.v_max_cyclist, param.v_s_cyclist, param.speedingFactor, param.occM1_vehicles,
                                param.occM2_vehicles, param.occM3_vehicles);
                newCyclist->setId((int)msg->dynamic_objects[i].id);
                newCyclist->setPosition(poseOut.pose.position.x, poseOut.pose.position.y);
                newCyclist->setVelocity(
                    msg->dynamic_objects[i]
                        .v_lon); // Lateral velocity is assumed to be zero due to no slip angle estimation of objects.
                newCyclist->setVelocityError(vel_error);
                newCyclist->setOrientation(yaw);
                newCyclist->setOrientationError(or_error);
                newCyclist->setAcceleration(
                    sqrt(std::pow(msg->dynamic_objects[i].err_ax_abs + msg->dynamic_objects[i].ax_abs, 2.0) +
                         std::pow(msg->dynamic_objects[i].err_ay_abs + msg->dynamic_objects[i].ay_abs, 2.0)));
                newCyclist->setAccelerationLongitudinal(msg->dynamic_objects[i].a_lon);
                newCyclist->setAccelerationLongitudinalError(msg->dynamic_objects[i].err_a_lon);
                newCyclist->setTimeStamp(msg->header.stamp.toSec());
                // newCyclist->setOffset(ros::Time(0).toSec() - msg->header.stamp.toSec());

                double length, width;

                length = msg->dynamic_objects[i].length;
                width = msg->dynamic_objects[i].width;

                if (prevObstInstance != oldObstacles.end())
                {
                    if (dynamic_cast<vehicle *>(*prevObstInstance) || dynamic_cast<staticObstacle *>(*prevObstInstance))
                    {
                        rectangle *old_rect =
                            dynamic_cast<rectangle *>(dynamic_cast<obstacle *>(*prevObstInstance)->getShape());
                        if (msg->dynamic_objects[i].length < old_rect->getRawLength())
                        {
                            length = old_rect->getRawLength();
                        }
                        if (msg->dynamic_objects[i].width < old_rect->getRawWidth())
                        {
                            width = old_rect->getRawWidth();
                        }
                    }

                    if (dynamic_cast<cyclist *>(*prevObstInstance))
                    {
                        vehicle *prevInst = dynamic_cast<vehicle *>(*prevObstInstance);
                        newCyclist->setVmax(prevInst->getVmax());
                        newCyclist->setAmax(prevInst->getAmax());
                        newCyclist->setSpeedingFactor(prevInst->getSpeedingFactor());
                        newCyclist->setVs(prevInst->getVs());
                        newCyclist->setAmaxLong(prevInst->getAmaxLong());
                        newCyclist->setAminLong(prevInst->getAminLong());
                    }
                }

                obstacles.emplace_back(newCyclist);

                float const *color;

                newCyclist->setClassProb((double)*maxElem);
                newCyclist->setClassType(classType::Cyclist);
                color = color_cyclist;

                rectangle *rect = new rectangle(length + err_length + pos_diag_err, width + err_width + pos_diag_err,
                                                length + err_length, width + err_width);
                newCyclist->setShape(rect);

                // check if constraints and upper/lower bounds are still valid
                newCyclist->manageConstraints();

                if (newCyclist->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                {
                    relevantObstacles.emplace_back(newCyclist, color);
                }
            }
            else if (intClass == 4)
            {
                pedestrian *newPedo = new pedestrian(param.a_max_pedestrians, param.a_stop_pedestrians,
                                                     param.v_max_pedestrians, param.num_vertices,
                                                     param.occDynamicBased_pedestrians, param.occRuleBased_pedestrians,
                                                     param.dSlack, param.bstop, param.bslack, param.bperp);
                newPedo->setId((int)msg->dynamic_objects[i].id);

                newPedo->setPosition(poseOut.pose.position.x, poseOut.pose.position.y);
                newPedo->setVelocity(
                    msg->dynamic_objects[i]
                        .v_lon); // Lateral velocity is assumed to be zero due to no slip angle estimation of objects.
                newPedo->setVelocityError(msg->dynamic_objects[i].err_v_lon);
                newPedo->setOrientation(wrapToPi(yaw));
                newPedo->setOrientationError(msg->dynamic_objects[i].err_orientation);
                circle *circ = new circle();
                double pos_diag_err = sqrt(std::pow(msg->dynamic_objects[i].err_x * 2.0, 2.0) +
                                           std::pow(msg->dynamic_objects[i].err_y * 2.0, 2.0));
                double diagonal =
                    sqrt(std::pow(msg->dynamic_objects[i].width + msg->dynamic_objects[i].err_width, 2.0) +
                         std::pow(msg->dynamic_objects[i].length + msg->dynamic_objects[i].err_length, 2.0));
                circ->setRadius((diagonal + pos_diag_err) / 2.0);
                newPedo->setShape(circ);
                newPedo->setAcceleration(
                    sqrt(std::pow(msg->dynamic_objects[i].err_ax_abs + msg->dynamic_objects[i].ax_abs, 2.0) +
                         std::pow(msg->dynamic_objects[i].err_ay_abs + msg->dynamic_objects[i].ay_abs, 2.0)));
                newPedo->setTimeStamp(msg->header.stamp.toSec());
                // newPedo->setOffset(ros::Time::now().toSec() - msg->header.stamp.toSec());

                if (prevObstInstance != oldObstacles.end())
                {

                    // copy constriants if obstacle was also a pedestrian in previous measurement
                    if (dynamic_cast<pedestrian *>(*prevObstInstance))
                    {
                        pedestrian *prevInst = dynamic_cast<pedestrian *>(*prevObstInstance);
                        if (!prevInst->getbCross())
                        {
                            newPedo->setOperp(prevInst->getOperp());
                        }
                        newPedo->setVmax(prevInst->getVmax());
                        newPedo->setAmax(prevInst->getAmax());
                    }
                }

                obstacles.emplace_back(newPedo);

                float const *color;
                color = color_pedestrian;
                newPedo->setClassProb((double)msg->dynamic_objects[i].class_prob_pedestrian);
                newPedo->setClassType(classType::Pedestrian);

                // check if constraints and upper/lower bounds are still valid
                newPedo->manageConstraints();

                if (newPedo->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                {
                    relevantObstacles.emplace_back(newPedo, color);
                }
            }
            else
            {

                double pos_diag_err = std::sqrt(std::pow(msg->dynamic_objects[i].err_x, 2.0) +
                                                std::pow(msg->dynamic_objects[i].err_y, 2.0));
                staticObstacle *staticObst = new staticObstacle();
                staticObst->setId((int)msg->dynamic_objects[i].id);
                staticObst->setPosition(poseOut.pose.position.x, poseOut.pose.position.y);
                staticObst->setOrientation(yaw);
                staticObst->setOrientationError(msg->dynamic_objects[i].err_orientation);
                rectangle *rect = new rectangle();
                rect->setLength(msg->dynamic_objects[i].length + msg->dynamic_objects[i].err_length + pos_diag_err);
                rect->setWidth(msg->dynamic_objects[i].width + msg->dynamic_objects[i].err_width + pos_diag_err);
                staticObst->setShape(rect);
                obstacles.emplace_back(staticObst);

                float const *color;
                color = color_static;
                staticObst->setClassProb((double)msg->dynamic_objects[i].class_prob_stationary +
                                         (double)msg->dynamic_objects[i].class_prob_unknown);
                staticObst->setClassType(classType::Static);

                if (staticObst->possibleIntersection(&egoPolygonM1[0], param.timeHorizon))
                {
                    relevantObstacles.emplace_back(staticObst, color);
                }
            }
        }
    }

    size_t curNum_relObstacles = relevantObstacles.size(); // number of relevant obstacles without phantom obstacles

    // update global counting variables
    num_relevant_obstacles += relevantObstacles.size();
    num_obstacles += msg->dynamic_objects.size();
    num_phantom_obstacles += phantomObstacles.size();

    // insert pantom obstacles into list of relevant obstacles
    for (i = 0; i < phantomObstacles.size(); i++)
    {
        relevantObstacles.emplace_back(phantomObstacles[i], color_phantom);
    }

    // delete allocated memory of previous measurement
    while (!(oldObstacles.empty()))
    {
        obstacle *temp = oldObstacles.back();
        oldObstacles.pop_back();
        if (temp != 0)
        {
            delete temp;
            temp = 0;
        }
    }
    (*obstacleList) = std::move(obstacles);

    /*
     * get boundary for M3 calculation. The safe-distance in frontward driection of the ego vehicle is bounded by the
     * preceding vehicle. M3 is not bounded if there is no preceding vehicle
     */
    std::vector<trajLane> egoCar_traj = egoCar->getTrajectory();
    if (!egoCar->getInLane().empty())
    {
#pragma omp parallel for schedule(guided) private(i, j)
        for (i = 0; i < egoCar->getInLane().size(); i++)
        {
            obstacle *closestObstacle;
            size_t closestObstacle_id = 0;
            bool initialized = false;

            // get closest obstacle to ego vehicle in lane
            for (j = 0; j < relevantObstacles.size(); j++)
            {
                if (!dynamic_cast<vehicle *>(relevantObstacles[j].first))
                {
                    continue;
                }
                vehicle *tempCar = dynamic_cast<vehicle *>(relevantObstacles[j].first);
                boost::geometry::model::d2::point_xy<double> point2(tempCar->getXpos(), tempCar->getYpos());
                if (boost::geometry::intersects(point2, egoCar->getInLane()[i]->getOuterPolygon()))
                {
                    size_t closestVert_id = findVerticeOfPosition(vertice{tempCar->getXpos(), tempCar->getYpos()},
                                                                  egoCar->getInLane()[i]->getCenterVertices());
                    if (closestVert_id >= egoCar_traj[i].iPath)
                    {

                        if (closestVert_id == egoCar_traj[i].iPath)
                        {
                            double projectedDist =
                                calcProjectedDistance(closestVert_id, egoCar->getInLane()[i]->getCenterVertices(),
                                                      egoCar->getInLane()[i]->getCenterDistances(),
                                                      vertice{tempCar->getXpos(), tempCar->getYpos()});
                            if (projectedDist < egoCar_traj[i].projectedDist)
                            {
                                continue;
                            }
                        }

                        // tempCar->setCompute_Occ_M3(false);

                        if ((closestVert_id < closestObstacle_id || !initialized))
                        {
                            initialized = true;
                            closestObstacle_id = closestVert_id;
                            closestObstacle = relevantObstacles[j].first;
                            egoCar_traj[i].bounded = true;
                        }
                    }
                }
            }

            if (initialized)
            {
                size_t timeLength =
                    round((param.timeHorizon.ending - param.timeHorizon.startingTime) / param.timeHorizon.timeStep);
                vehicle *precedingVehicle = dynamic_cast<vehicle *>(closestObstacle);

                double xiClosest;
                for (j = 0; j < timeLength; j++)
                {
                    // xi is the path variable (equation (7))
                    // compute the closest longitudinal reach, i.e. xi of hStart (Definition 7)

                    xiClosest = closestLongitudinalReach(
                        param.timeHorizon.startingTime + j * param.timeHorizon.timeStep,
                        precedingVehicle->getVelocity() - precedingVehicle->getVelocityError(),
                        precedingVehicle->getAminLong(), precedingVehicle->getAmaxLong(), true);

                    std::vector<size_t> ids = findInnerVerticeOfPosition(
                        vertice{precedingVehicle->getXpos(), precedingVehicle->getYpos()},
                        egoCar->getInLane()[i]->getShortestPath(), egoCar->getInLane()[i]->getLeftBorderVertices(),
                        egoCar->getInLane()[i]->getRightBorderVertices());

                    border innerBound;
                    if (egoCar->getInLane()[i]->getShortestPath().side[ids[0]]) // i.e. left
                    {
                        innerBound = egoCar->getInLane()[i]->getLeftBorder();
                    }
                    else // i.e. right
                    {
                        innerBound = egoCar->getInLane()[i]->getRightBorder();
                    }

                    /*
                     * calculate the distance between the vertice iBorder and the perpendicular
                     * projection of the obstacle's coordinates onto the inner bound, i.e. the
                     * path variable xi at the vertice iBorder (xi = 0 at objPosition)
                     * (instead of constructing the initial inner lane bound which is
                     * perdendicular to hStart)
                     * xiObstacle is positive, if projection is behind in driving direction
                     * xiObstacle is negative, if projection is in front in driving direction
                     */

                    double xiObstacle = calcProjectedDistance(
                        ids[1], innerBound, vertice{precedingVehicle->getXpos(), precedingVehicle->getYpos()});

                    rectangle *rect = dynamic_cast<rectangle *>(closestObstacle->getShape());
                    double diagonal = sqrt(rect->getLength() * rect->getLength() + rect->getWidth() * rect->getWidth());

                    vertice temp;
                    size_t index = inflectionPointSegmentation(
                        ids[0], xiObstacle, (xiClosest - (0.5 * diagonal)), egoCar->getInLane()[i]->getShortestPath(),
                        egoCar->getInLane()[i]->getLeftBorder(), egoCar->getInLane()[i]->getRightBorder(), &temp);

                    egoCar_traj[i].trajectory[j].finalBound = index;
                    egoCar_traj[i].trajectory[j].final = temp;
                }
            }
        }
    }

    // update bounded ego vehicle trajectory
    egoCar->setAllTrajectories(std::move(egoCar_traj));

    mpolygon_t egoLanelet_poly;

    bmw_em_msgs::EgoInfo ego_inf = publishEgoInfo(ego_info_pub, egoCar, relMarkerArray, &egoLanelet_poly);

    mpolygon_t egoLanes_polygon;
    egoLanes_polygon.resize(egoCar->getInLane().size());
    size_t iter;
    boost::geometry::strategy::buffer::join_round join_strategy;
    boost::geometry::strategy::buffer::end_round end_strategy;
    boost::geometry::strategy::buffer::point_circle point_strategy;
    boost::geometry::strategy::buffer::side_straight side_strategy;
    boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(-0.1);
    mpolygon_t buffered_poly;
    boost::geometry::buffer(egoLanelet_poly, buffered_poly, distance_strategy, side_strategy, join_strategy,
                            end_strategy, point_strategy);
    egoLanelet_poly = buffered_poly;

    // marker for visualization
    std::vector<visualization_msgs::Marker> relevantMarkers;

    // Record start time
    auto start = std::chrono::high_resolution_clock::now();

#pragma omp parallel
    {
// ego vehicle visualization
#pragma omp master
        {
            visualization_msgs::Marker marker1;
            marker1.ns = "egoVehicle_M1";
            marker1.id = 99999999;
            marker1.type = visualization_msgs::Marker::LINE_STRIP;
            marker1.action = visualization_msgs::Marker::ADD;
            marker1.lifetime = ros::Duration();
            marker1.header.frame_id = "/local_map_frame";
            marker1.header.stamp = ros::Time(0);
            marker1.scale.x = param.scale;
            // Set the color -- be sure to set alpha to something non-zero!
            marker1.color.r = 1;
            marker1.color.g = 0.647;
            marker1.color.b = 0;
            marker1.color.a = 1.0;

            marker1.points.reserve(egoPolygonM1[0].outer().size() + 1);
            for (size_t idx_3 = 0; idx_3 < egoPolygonM1[0].outer().size(); idx_3++)
            {
                geometry_msgs::Point tmp_p;

                tmp_p.x = egoPolygonM1[0].outer()[idx_3].x();
                tmp_p.y = egoPolygonM1[0].outer()[idx_3].y();
                marker1.points.emplace_back(tmp_p);
            }

            if (!egoPolygonM1[0].outer().empty())
            {
                geometry_msgs::Point tmp_p;

                tmp_p.x = egoPolygonM1[0].outer()[0].x();
                tmp_p.y = egoPolygonM1[0].outer()[0].y();
                marker1.points.emplace_back(tmp_p);
            }
            egoArray.markers.emplace_back(marker1);
        }

// calculations of occupancies
#pragma omp for schedule(guided) private(i) reduction(merge_markers                                                    \
                                                      : markers) reduction(merge_markers                               \
                                                                           : relevantMarkers) nowait
        for (i = 0; i < relevantObstacles.size(); i++)
        {
            relevantObstacles[i].first->computeOccupancyCore(&(net->lanelets), &(net->lanes), param.timeHorizon, egoCar,
                                                             &(net->unionLanelets));

            const std::vector<std::vector<occTypes>> &occMatrix = relevantObstacles[i].first->getOccupancyMatrix();
            int marker_id = 0;
            float const *color = relevantObstacles[i].second;

            for (size_t idx_1 = 0; idx_1 < occMatrix.size(); idx_1++)
            {
                for (size_t idx_2 = 0; idx_2 < occMatrix[idx_1].size(); idx_2++)
                {
                    for (size_t idx_3 = 0; idx_3 < occMatrix[idx_1][idx_2].vertices.size(); idx_3++)
                    {
                        if (!occMatrix[idx_1][idx_2].vertices[idx_3].outer().empty())
                        {
                            visualization_msgs::Marker marker;
                            marker.ns = std::to_string(occMatrix[idx_1][idx_2].timeInterval.startingTime) + " - " +
                                        std::to_string(occMatrix[idx_1][idx_2].timeInterval.ending);
                            marker_id++;
                            marker.id = marker_id * (int)relevantObstacles[i].first->getId();
                            marker.type = visualization_msgs::Marker::LINE_STRIP;
                            marker.action = visualization_msgs::Marker::ADD;
                            marker.lifetime = ros::Duration();
                            marker.header.frame_id = "/local_map_frame";
                            marker.header.stamp = msg->header.stamp;
                            marker.scale.x = param.scale;
                            // Set the color -- be sure to set alpha to something non-zero!
                            marker.color.r = color[0];
                            marker.color.g = color[1];
                            marker.color.b = color[2];
                            marker.color.a = 1.0 * std::pow(0.9, idx_1);

                            marker.points.resize(occMatrix[idx_1][idx_2].vertices[idx_3].outer().size() + 1);

                            for (size_t idx_4 = 0; idx_4 < occMatrix[idx_1][idx_2].vertices[idx_3].outer().size();
                                 idx_4++)
                            {
                                geometry_msgs::Point tmp_p;
                                tmp_p.x = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[idx_4].x();
                                tmp_p.y = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[idx_4].y();
                                marker.points[idx_4] = tmp_p;
                            }

                            geometry_msgs::Point tmp_end;
                            tmp_end.x = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[0].x();
                            tmp_end.y = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[0].y();
                            marker.points.back() = tmp_end;

                            markers.emplace_back(marker);
                            if (boost::geometry::intersects(occMatrix[idx_1][idx_2].vertices[idx_3], egoLanelet_poly) ||
                                egoCar->getInLane().empty())
                            {
                                relevantMarkers.emplace_back(marker);
                            }
                        }
                    }
                }
            }
        }
    }

    auto finish = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = finish - start;

    // count violations of constraints
    for (i = 0; i < relevantObstacles.size(); i++)
    {
        if (i >= curNum_relObstacles)
        {
            break;
        }

        if (dynamic_cast<pedestrian *>(relevantObstacles[i].first))
        {
            num_pedestrians++;
            pedestrian *pedoInst = dynamic_cast<pedestrian *>(relevantObstacles[i].first);
            if (pedoInst->getViolatedCvmax())
            {
                violated_c_vmax_pedo++;
            }
            if (pedoInst->getViolatedCamax())
            {
                violated_c_amax_pedo++;
            }
        }

        if (dynamic_cast<vehicle *>(relevantObstacles[i].first))
        {
            vehicle *vehInst = dynamic_cast<vehicle *>(relevantObstacles[i].first);

            if (dynamic_cast<cyclist *>(vehInst))
            {

                num_cyclist++;
                if (vehInst->getViolatedCvmax())
                {
                    violated_c_vmax_vehicles_cyclist++;
                }
                if (vehInst->getViolatedCamax())
                {
                    violated_c_amax_cyclist++;
                }

                if (vehInst->getViolatedCamaxLon())
                {
                    violated_c_amax_long_cyclist++;
                }

                if (vehInst->getViolatedCvmaxLane())
                {
                    violated_c_vmax_lane_cyclist++;
                }
                if (vehInst->getViolatedCengine())
                {
                    violated_c_engine_cyclist++;
                }
                if (vehInst->getViolatedCback())
                {
                    violated_c_back_cyclist++;
                }
                if (vehInst->getInRoadNetwork())
                {
                    in_road_network_cyc++;
                    if (vehInst->getNoInitialLanelet())
                    {
                        no_init_lanelet_cyclist++;
                    }
                }
            }
            else
            {
                num_vehicles++;
                if (vehInst->getViolatedCvmax())
                {
                    violated_c_vmax_vehicles++;
                }
                if (vehInst->getViolatedCamax())
                {
                    violated_c_amax_vehicles++;
                    if (vehInst->getAmax() > a_max)
                    {
                        a_max = vehInst->getAmax();
                    }
                }

                if (vehInst->getViolatedCamaxLon())
                {
                    violated_c_amax_long_vehicles++;
                }

                if (vehInst->getViolatedCvmaxLane())
                {
                    if (vehInst->getSpeedingFactor() > max_fs)
                    {
                        max_fs = vehInst->getSpeedingFactor();
                    }
                    violated_c_vmax_lane_vehicles++;
                }
                if (vehInst->getViolatedCengine())
                {
                    violated_c_engine_vehicles++;
                }
                if (vehInst->getViolatedCback())
                {
                    violated_c_back_vehicles++;
                }
                if (vehInst->getInRoadNetwork())
                {
                    in_road_network_motor++;
                    if (vehInst->getNoInitialLanelet())
                    {
                        no_init_lanelet_motor++;
                    }
                }
            }
        }
    }

    markerArray.markers = std::move(markers);
    relMarkerArray.markers = std::move(relevantMarkers);
    ego_inf.occupancies = relMarkerArray;

    ego_info_pub->publish(ego_inf);

    // visulation and collision checking of ego vehicle's trajectory
    if (param.constVelPred_ego)
    {
        const std::vector<std::vector<occTypes>> &occMatrix = egoCar->getOccupancyMatrix();
        int marker_id = 0;
        float const *color = color_car;

        for (size_t idx_1 = 0; idx_1 < occMatrix.size(); idx_1++)
        {
            for (size_t idx_2 = 0; idx_2 < occMatrix[idx_1].size(); idx_2++)
            {
                for (size_t idx_3 = 0; idx_3 < occMatrix[idx_1][idx_2].vertices.size(); idx_3++)
                {
                    if (!occMatrix[idx_1][idx_2].vertices[idx_3].outer().empty())
                    {
                        visualization_msgs::Marker marker;
                        marker.ns = std::to_string(occMatrix[idx_1][idx_2].timeInterval.startingTime) + " - " +
                                    std::to_string(occMatrix[idx_1][idx_2].timeInterval.ending);
                        marker_id++;
                        marker.id = marker_id * 88;
                        marker.type = visualization_msgs::Marker::LINE_STRIP;
                        marker.action = visualization_msgs::Marker::ADD;
                        marker.lifetime = ros::Duration();
                        marker.header.frame_id = "/local_map_frame";
                        marker.header.stamp = ros::Time(0);
                        marker.scale.x = param.scale;
                        // Set the color -- be sure to set alpha to something non-zero!
                        marker.color.r = 1;
                        marker.color.g = 0.647;
                        marker.color.b = 0;
                        marker.color.a = 1.0 * std::pow(0.9, idx_1);

                        marker.points.resize(occMatrix[idx_1][idx_2].vertices[idx_3].outer().size() + 1);

                        for (size_t idx_4 = 0; idx_4 < occMatrix[idx_1][idx_2].vertices[idx_3].outer().size(); idx_4++)
                        {
                            geometry_msgs::Point tmp_p;
                            tmp_p.x = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[idx_4].x();
                            tmp_p.y = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[idx_4].y();
                            marker.points[idx_4] = tmp_p;
                        }
                        geometry_msgs::Point tmp_end;
                        tmp_end.x = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[0].x();
                        tmp_end.y = occMatrix[idx_1][idx_2].vertices[idx_3].outer()[0].y();
                        marker.points.back() = tmp_end;

                        egoArray.markers.emplace_back(marker);
                    }
                }
            }
        }

        /*
         * sphere that gives feedback if a planned trajectory is safe (green) or not (red).
         * Furthermore the rotation of the sphere shows the update rate.
         * A faster rotation implies a higher update rate
         */
        visualization_msgs::Marker marker;
        marker.ns = "discokugel";
        marker.id = 99999998;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.lifetime = ros::Duration();
        marker.header.frame_id = "/local_map_frame";
        marker.header.stamp = ros::Time(0);
        marker.pose.position.x = egoCar->getXpos();
        marker.pose.position.y = egoCar->getYpos();
        marker.pose.position.z = 2;
        tf::Quaternion q_rot, q_new;
        double r = 0, p = 0, y = 0.3; // Rotate the previous pose
        q_rot = tf::createQuaternionFromRPY(r, p, y);
        q_new = q_rot * q_orig; // Calculate the new orientation
        q_new.normalize();
        quaternionTFToMsg(q_new, marker.pose.orientation); // Stuff the new rotation back into the pose. This requires
                                                           // conversion into a msg type
        q_orig = q_new;
        marker.scale.x = 1;
        marker.scale.y = 1;
        marker.scale.z = 1;
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0; // Don't forget to set the alpha!

        std::vector<obstacle *> allObstacles = *obstacleList; // list including measurement and phantom obstacles
        allObstacles.insert(std::end(allObstacles), std::begin(phantomObstacles), std::end(phantomObstacles));

        if (!verifyTrajectory(&allObstacles, egoCar) ||
            egoCar->getInLane().empty()) // check  planned trajectory of the ego vehicle for collision
        {
            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;

            // we can not plan a trajectory if we do not have information about the road network
            if (!net->lanelets.empty())
            {
                ego_not_safe++;
            }
        }
        else
        {
            ego_safe++; // if trajectory is safe increment counter
        }
        egoArray.markers.emplace_back(marker);
    }

    // publish markers
    rel_marker_pub->publish(relMarkerArray);
    marker_pub->publish(marker_array1);
    marker_pub->publish(markerArray);
    egoViz_pub->publish(marker_array1);
    egoViz_pub->publish(egoArray);

    // delete allocated memory for phantom obstacles
    while (!(phantomObstacles.empty()))
    {
        obstacle *temp = phantomObstacles.back();
        phantomObstacles.pop_back();
        if (temp != 0)
        {
            delete temp;
            temp = 0;
        }
    }

#if OUPUT
    // terminal output
    std::cout << "max_fs: " << max_fs << " a_max: " << a_max << std::endl;
    std::cout << "num_obstacles: " << num_obstacles << " num_relevant_obstacles: " << num_relevant_obstacles
              << "num_phantom_obstacles: " << num_phantom_obstacles << std::endl;
    std::cout << "num_calc: " << num_calc << " ego_safe: " << ego_safe << " ego_not_safe: " << ego_not_safe
              << std::endl;
    std::cout << "num_pedestrians: " << num_pedestrians << " violated_c_vmax_pedo: " << violated_c_vmax_pedo
              << " violated_c_amax_pedo: " << violated_c_amax_pedo << std::endl;
    std::cout << "num_vehicles: " << num_vehicles << " violated_c_back_vehicles: " << violated_c_back_vehicles
              << " violated_c_engine_vehicles: " << violated_c_engine_vehicles
              << " violated_c_amax_vehicles: " << violated_c_amax_vehicles
              << " violated_c_vmax_lane_vehicles: " << violated_c_vmax_lane_vehicles
              << " violated_c_vmax_vehicles: " << violated_c_vmax_vehicles
              << " violated_c_amax_long_vehicles: " << violated_c_amax_long_vehicles << std::endl;
    std::cout << "no_init_lanelet_cyclist: " << no_init_lanelet_cyclist
              << " no_init_lanelet_motor: " << no_init_lanelet_motor << " num_cyclist: " << num_cyclist << std::endl;
    std::cout << "violated_c_vmax_vehicles_cyclist: " << violated_c_vmax_vehicles_cyclist
              << " violated_c_vmax_lane_cyclist: " << violated_c_vmax_lane_cyclist
              << " violated_c_amax_cyclist: " << violated_c_amax_cyclist
              << " violated_c_amax_long_cyclist: " << violated_c_amax_long_cyclist
              << " violated_c_engine_cyclist: " << violated_c_engine_cyclist
              << " violated_c_back_cyclist: " << violated_c_back_cyclist << std::endl;
    std::cout << "in_road_network_motor: " << in_road_network_motor << " in_road_network_cyc: " << in_road_network_cyc
              << std::endl;

#endif

    return elapsed;
}

#endif
