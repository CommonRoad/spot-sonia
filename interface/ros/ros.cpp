//
// Created by Florian Schmucker on 02.07.19.
//

#include "ros.h"
#include "../../src/world/Journal.h"
#include "../../src/world/Spot.h"
#include "rviz/exportToRVIZ.h"

#include <chrono> // for high_resolution_clock
#include <omp.h>

// --------------------------- ROS ----------------------------------- //

// Copied information from old main.cpp
#if ROS == 1
parameters param;
std::vector<std::shared_ptr<obstacle>> obstacleList;
egoVehicle egoCar;

// dynamic reconfigure
void updateParameters(dynamic_tutorials::TutorialsConfig &config, uint32_t level) {

    ROS_INFO("Reconfigure Data");
    omp_set_num_threads(config.num_threads);
    param.scale = config.occupancyLine_scale;
    param.a_max_vehicles = config.a_max_vehicles;
    param.a_max_pedestrians = config.a_max_pedestrians;
    param.a_max_bicycle = config.a_max_bicycle;
    param.a_long_max_vehicles = config.a_max_long_vehicles;
    param.a_long_max_bicycle = config.a_max_long_bicycle;
    param.a_long_min_vehicles = config.a_min_long_vehicles;
    param.a_long_min_bicycle = config.a_min_long_bicycle;
    param.a_stop_pedestrians = config.a_stop_pedestrians;
    param.v_max_vehicles = config.v_max_vehicles;
    param.v_s_vehicles = config.v_s_vehicles;
    param.v_s_bicycle = config.v_s_bicycle;
    param.v_max_pedestrians = config.v_max_pedestrians;
    param.v_max_bicycle = config.v_max_bicycle;
    param.dSlack = config.dSlack;
    param.speedingFactor = config.speedingFactor;
    param.num_vertices = config.num_vertices;
    param.occDynamicBased_pedestrians = config.occDynamicBased_pedestrians;
    param.occRuleBased_pedestrians = config.occRuleBased_pedestrians;
    param.occM1_vehicles = config.occM1_vehicles;
    param.occM2_vehicles = config.occM2_vehicles;
    param.occM3_vehicles = config.occM3_vehicles;
    param.bstop = config.bstop;
    param.bslack = config.bslack;
    param.bperp = config.bperp;
    param.constVelPred_ego = config.constVelPred_ego;
    param.phantomObstacles = config.phantomObstacles;
    param.sensorRange_lateral = config.sensorRange_lateral;
    param.sensorRange_longitudinal = config.sensorRange_longitudinal;
    egoCar.setAccComfortMin(-999); // config.a_comfort_min_ego);
    egoCar.setAccComfortMax(config.a_comfort_max_ego);
    if (((int)(10 * config.time_end) - (int)(10 * config.time_start)) % (int)(10 * config.time_step) == 0) {
        param.timeHorizon = timeStruct{(float)config.time_start, (float)config.time_step, (float)config.time_end};
    }
}

#if BMW == 0

// --------------------------- ROS - CommonRoad ----------------------------------- //

typedef ros::Publisher publisher_array[4];
std::vector<std::shared_ptr<vehicularLanelet>> lanelets;
bool isInitialized = false; // keeps track of whether the first initialization step in test_spot should be executed
mpolygon_t unionLanelets;

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Loads a scenario from XML and calculates & publishes occupancies to ros
///
/// This function will load the scenario file supplied as the xmlFileName parameter and create a scenario instance
/// with it. Obstacles will be read from the xml file as well and their current state will be the state of each obstacle
/// at timeStep. This function will then calculate obstacle occupancies and publish them in a format that can be
/// displayed by rviz via multiple ros::Publisher.
///
/// \param[in] xmlFileName = Name of the XML file to load (last path segment only)
/// \param[in] pub_array = array of 4 publishers to publish obstacles, occupancies, lanelets and markers to
/// \param[in] timeStamp = timeStep at which obstacles should be in their trajectory for the calculation
/// \returns Number that indicates if the test run was successful
///          0 = success
///          1 = scenario creation failed
///          2 = occupancy prediction failed
int test_spot(std::string xmlFileName, publisher_array *pub_array, int timeStamp) {
    ros::Publisher *obstacles_pub = &((*pub_array)[0]);
    ros::Publisher *occupancy_pub = &((*pub_array)[1]);
    ros::Publisher *lanelets_pub = &((*pub_array)[2]);
    ros::Publisher *marker_pub = &((*pub_array)[3]);

    int ScenarioID = 1;
    std::string xmlFilePath = "unittest_data/" + xmlFileName;

    auto start = std::chrono::high_resolution_clock::now();

    Spot *SpotInterface = Spot::getInstance();

    if (!isInitialized) {
        // We only need to read lanelets once, at the first call of this function during runtime
        lanelets = XMLReader::createLaneletFromXML(xmlFilePath);
        isInitialized = true;
    } else {
        // If this is not the first runtime call of this function, we need to remove the previous scenario
        SpotInterface->removeScenario(ScenarioID);
    }

    // This has to be done each step, since we need to use different obstacles (timestep) each time.
    std::vector<std::shared_ptr<obstacle>> obstacleVector =
        XMLReader::createObstacleFromXML(xmlFilePath, &param, timeStamp);
    // We need a reference to obstacles later on to publish via ros, however the rvalue constructor requires the
    // use of std::move, which empties the supplied reference. This is why we create a copy here
    std::vector<std::shared_ptr<obstacle>> obstacleVectorCpy(obstacleVector);

    // This part is a little hacky - we need to supply an ego vehicle to SpotInterface::registerScenario,
    // which is why we initialize a default one here and mvoe it out of the relevant frame.
    std::shared_ptr<egoVehicle> tempEgo = std::make_shared<egoVehicle>();
    tempEgo->setPosition(-100000, -100000);

    // See reasoning for copying obstacles above
    std::vector<std::shared_ptr<vehicularLanelet>> laneletsCpy(lanelets);
    uint8_t returnValue = SpotInterface->registerScenario(ScenarioID, std::move(laneletsCpy),
                                                          std::move(obstacleVectorCpy), std::move(tempEgo));
    if (returnValue) {
        std::cout << "Creation of Scenario terminated with error: " << returnValue << std::endl;
        return 1;
    }

    returnValue = SpotInterface->triggerOccupancyPrediction(ScenarioID, param.timeHorizon.startingTime,
                                                            param.timeHorizon.timeStep, param.timeHorizon.ending, 2);
    if (returnValue) {
        std::cout << "Prediction of Scenario terminated with error: " << returnValue << std::endl;
        return 2;
    }

    std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>> occupancies =
        SpotInterface->getOccupcancyList(ScenarioID);

    visualization_msgs::MarkerArray marker_array, lanelets_array, occupancy_array;
    jsk_recognition_msgs::BoundingBoxArray obstacles_initial;

    // Parse our native obstacles, occupancies and lanelets to an rviz readable format
    exportRVIZ_obstacles(&obstacles_initial, &marker_array, &obstacleVector, &occupancies, &occupancy_array);
    exportRVIZ_lanelets(&lanelets_array, &lanelets);

    lanelets_pub->publish(lanelets_array);
    occupancy_pub->publish(occupancy_array);
    obstacles_pub->publish(obstacles_initial);
    marker_pub->publish(marker_array);

    auto finish = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = finish - start;
    std::cout << "Elapsed time: " << elapsed.count() << " s\n\n";
}

void chatterCallback(const std_msgs::Int32::ConstPtr &msg, publisher_array *pub_array) {
    ROS_INFO("Timestamp: [%i]", msg->data);
    test_spot("DEU_Muc-3_1_T-1.xml", pub_array, msg->data);
    // test_spot("C-USA_Lanker-1_1_T-1.xml", pub_array, msg->data);
    // test_spot("C-USA_US101-1_1_T-1.xml", pub_array, msg->data);
    // test_spot("DEU_A9-2_1_T-1.xml", pub_array, msg->data);
    // test_spot("NGSIM/Lankersheim/USA_Lanker-2_3_T-1.xml", pub_array, msg->data);
    // test_spot("NGSIM/Peachtree/USA_Peach-4_4_T-1.xml", pub_array, msg->data);
    // test_spot("NGSIM/US101/USA_US101-5_1_T-1.xml", pub_array, msg->data);
    // test_spot("DEU_Ffb-1_1_T-1.xml", pub_array, msg->data);
    // test_spot("scenario_minimalExample.xml", pub_array, 0);
}

int main(int argc, char **argv) {
    // Debug mode can be turned OFF/ON by using Journal class as depicted below.
    // By default debug mode is OFF and all the logs are omitted.
    // If compile configuration is DEBUG, then default value for debug mode is also ON(true).
    /*
    Journal::getJournal()->setDebugMode(true);
     */

    omp_set_dynamic(false);

    ros::init(argc, argv, "dynamic_tutorials");

    ros::NodeHandle n;

    ros::Publisher obstacles_pub = n.advertise<jsk_recognition_msgs::BoundingBoxArray>("initial_array", 1);
    ros::Publisher occupancy_pub = n.advertise<visualization_msgs::MarkerArray>("occupancy_array", 1);
    ros::Publisher lanelet_pub = n.advertise<visualization_msgs::MarkerArray>("lanelet_viz", 1);
    ros::Publisher marker_pub = n.advertise<visualization_msgs::MarkerArray>("marker_viz", 1);

    publisher_array pub_array;
    pub_array[0] = obstacles_pub;
    pub_array[1] = occupancy_pub;
    pub_array[2] = lanelet_pub;
    pub_array[3] = marker_pub;

    ros::Subscriber sub = n.subscribe<std_msgs::Int32>("chatter", 1000, boost::bind(&chatterCallback, _1, &pub_array));

    dynamic_reconfigure::Server<dynamic_tutorials::TutorialsConfig> server;
    dynamic_reconfigure::Server<dynamic_tutorials::TutorialsConfig>::CallbackType f;

    f = boost::bind(&updateParameters, _1, _2);
    server.setCallback(f);

    ros::spin();

    return 0;
}

#else

// --------------------------- ROS - BMW ----------------------------------- //

static double min_runTime = 1000;
static double max_runTime = 0;
static size_t num_iter = 0;
static double summed_runTime = 0;

road_network rNetwork;

void newRoadNetwork(const boost::shared_ptr<const bmw_em_msgs::CommonRoad> &msg, ros::Publisher *marker_pub) {
    bmwInput::newRoadNetwork(msg, marker_pub, &rNetwork, param);
}

void updateEgoPos(tf::TransformListener *listener) {
    std::vector<vertice> temp = rotateAndTranslateVertices(
        std::vector<vertice>{
            vertice{dynamic_cast<rectangle *>(egoCar.getShape())->getLength() / 2.0 - egoCar.getDistRearAxisRear(), 0}},
        vertice{0, 0}, 0.0);

    geometry_msgs::PoseStamped poseIn, poseOut;
    poseIn.header.frame_id = "/ego_vehicle_rear_axis";

    poseIn.header.stamp = ros::Time(0);
    poseIn.pose.position.x = temp[0].x;
    poseIn.pose.position.y = temp[0].y;
    poseIn.pose.position.z = 0;
    poseIn.pose.orientation = tf::createQuaternionMsgFromYaw(2 * M_PI);
    listener->transformPose("/local_map_frame", poseIn, poseOut);

    egoCar.setPosition(poseOut.pose.position.x, poseOut.pose.position.y);
    egoCar.setTimeStamp(ros::Time(0).toSec());
    double q0 = poseOut.pose.orientation.w;
    double q1 = poseOut.pose.orientation.x;
    double q2 = poseOut.pose.orientation.y;
    double q3 = poseOut.pose.orientation.z;
    double yaw = atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3));
    egoCar.setOrientation(yaw);
}

void newEgoVehicleDynamics(const boost::shared_ptr<const bmw_arch_msgs::VehicleModelDynamics> &msg) {
    egoCar.setVelocity((double)msg->velocity.value);
    egoCar.setAcceleration((double)msg->acceleration_x.value);
    egoCar.setCurvatureVehicleMove((double)msg->curvature_vehicle_move.value);
}

void newObstacles(const boost::shared_ptr<const bmw_em_msgs::ObjectDynamicList> &msg, ros::Publisher *marker_pub,
                  ros::Publisher *rel_marker_pub, ros::Publisher *egoViz_pub, ros::Publisher *ego_info_pub,
                  tf::TransformListener *listener) {
    std::chrono::duration<double> occCalc_time = bmwInput::calcOccupancies(
        msg, marker_pub, rel_marker_pub, egoViz_pub, ego_info_pub, listener, &obstacleList, &rNetwork, &egoCar, param);
    /*
    std::ofstream out("relOccCalc_time.txt", std::ios::app);
    out << occCalc_time.count() << std::endl;
    out.close();
    */
}

void syncCallback(const boost::shared_ptr<const bmw_arch_msgs::VehicleModelDynamics> &msgEgoDyn,
                  const boost::shared_ptr<const bmw_em_msgs::ObjectDynamicList> &msgObstacles,
                  ros::Publisher *marker_pub, ros::Publisher *rel_marker_pub, ros::Publisher *egoViz_pub,
                  ros::Publisher *ego_info_pub, tf::TransformListener *listener) {
    // Record start time
    auto start = std::chrono::high_resolution_clock::now();
    updateEgoPos(listener);
    double timeDiff = std::abs(msgEgoDyn->header.stamp.toSec() - msgObstacles->header.stamp.toSec());
    std::cout << "time difference: " << timeDiff << std::endl;
    if (timeDiff > 0.02) {
        std::cout << "Time stamps not valid!" << std::endl;
        return;
    }
    newEgoVehicleDynamics(msgEgoDyn);
    newObstacles(msgObstacles, marker_pub, rel_marker_pub, egoViz_pub, ego_info_pub, listener);
    auto finish = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = finish - start;

    if (elapsed.count() < min_runTime) {
        min_runTime = elapsed.count();
    }

    if (elapsed.count() > max_runTime) {
        max_runTime = elapsed.count();
    }

    num_iter++;
    summed_runTime += elapsed.count();
    std::cout << "min_runTime: " << min_runTime << " mean_runTime: " << (double)summed_runTime / (double)num_iter
              << " max_runTime: " << max_runTime << std::endl;
    /*
    std::ofstream out("overall_runtime.txt", std::ios::app);
    out << elapsed.count() << std::endl;
    out.close();
    */
    std::cout << "Elapsed time - Overall: " << elapsed.count() << " s\n\n";
}

/**
 * This tutorial demonstrates simple sending of messages over the ROS system.
 */
int main(int argc, char **argv) {

    omp_set_dynamic(false);

    ros::init(argc, argv, "dynamic_tutorials");
    ros::NodeHandle n;

    tf::TransformListener listener;

    // get and set ego vehicle dimensions
    std::map<std::string, double> vehicle_param_map;
    n.getParam("vehicle", vehicle_param_map);
    rectangle *rect1 =
        new rectangle(vehicle_param_map["dimension_length"], vehicle_param_map["dimension_width_mirror"]);
    egoCar.setShape(rect1);
    egoCar.setDistRearAxisRear(vehicle_param_map["distance_rearaxis_rear"]);

    ros::Publisher occupancy_pub = n.advertise<visualization_msgs::MarkerArray>("occupancy_array", 1);
    ros::Publisher rel_occupancy_pub = n.advertise<visualization_msgs::MarkerArray>("relevant_occupancies", 1);
    ros::Publisher egoViz_pub = n.advertise<visualization_msgs::MarkerArray>("egoViz", 1);
    ros::Publisher lanelet_pub = n.advertise<visualization_msgs::MarkerArray>("lanelet_viz", 1);
    ros::Publisher ego_info_pub = n.advertise<bmw_em_msgs::EgoInfo>("ego_info", 1);
    ros::Publisher ibeo_pub = n.advertise<visualization_msgs::MarkerArray>("ibeo", 1);

    std::string egoVehicle_dynamics_topic = "/vehicle/dynamics";
    std::string objectList_topic = "/em/object_list_incl_nonmoving";

    ros::Subscriber sub4 =
        n.subscribe<bmw_em_msgs::CommonRoad>("/lanelets", 1, boost::bind(&newRoadNetwork, _1, &lanelet_pub));

    message_filters::Subscriber<bmw_arch_msgs::VehicleModelDynamics> egoDyn_sub(n, egoVehicle_dynamics_topic, 10);
    message_filters::Subscriber<bmw_em_msgs::ObjectDynamicList> obstacles_sub(n, objectList_topic, 10);

    typedef message_filters::sync_policies::ApproximateTime<bmw_arch_msgs::VehicleModelDynamics,
                                                            bmw_em_msgs::ObjectDynamicList>
        MySyncPolicy;

    // ApproximateTime takes a queue size as its constructor argument, hence MySyncPolicy(n)
    message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(1000), egoDyn_sub, obstacles_sub);
    sync.registerCallback(
        boost::bind(&syncCallback, _1, _2, &occupancy_pub, &rel_occupancy_pub, &egoViz_pub, &ego_info_pub, &listener));

    dynamic_reconfigure::Server<dynamic_tutorials::TutorialsConfig> server;
    dynamic_reconfigure::Server<dynamic_tutorials::TutorialsConfig>::CallbackType f;

    f = boost::bind(&updateParameters, _1, _2);
    server.setCallback(f);

    ros::spin();

    return 0;
}

#endif
#endif