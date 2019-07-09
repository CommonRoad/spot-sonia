/*
 * test_shortestPath.cpp
 *
 *  Created on: 18.05.2018
 *      Author: Sebastian
 */

#define TESTOCCUPANCY 1
#include "../../prediction/occupancyCalculation.h"
#include "../../world/lane/lane_operations.h"
#include "../../world/lanelets/lanelet_operations.h"
#include "../../world/obstacle/egoVehicle.h"
#include "../../world/obstacle/obstacle_operations.h"
#include "../../world/obstacle/pedestrian.h"
#include "../../inputs/XMLReader.h"
#include "../../world/Scenario.h"
#include "../catch.hpp"

#if TESTOCCUPANCY==1

#ifndef EPSILON
#define EPSILON    0.0000001
#endif

TEST_CASE( "clostestLongitudinalReach", "[clostestLongitudinalReach]" )
{

	double a_max = 8;
	double a_break = -8;
	double v0 = 20;
	double t = 4;

	// backward-driving not allowed (constrain3 = true)
	double result = closestLongitudinalReach(t, v0, a_break, a_max, true);
	REQUIRE( result == 25.0 );

	// backward-driving allowed (constrain3 = false)
	result = closestLongitudinalReach(t, v0, a_break, a_max, false);
	REQUIRE( result == 16.0 );

}

TEST_CASE( "furthestLongitudinalReach", "[furthestLongitudinalReach]" )
{

	double a_max = 8;
	double v0 = 20;
	double t = 4;
	double v_s = 5.0;
	double v_max = 80;
	double v_error = 0;

	double result = furthestLongitudinalReach_old(t, v0, v_error, v_s, v_max, a_max);
	REQUIRE( std::abs(result - 94.3302277133) < EPSILON );

	v_error = 1.0;
	double result_uncertain = furthestLongitudinalReach_old(t, v0, v_error, v_s, v_max, a_max);
	REQUIRE( result < result_uncertain );
	REQUIRE( std::abs(result_uncertain - 97.7676654094) < EPSILON );


}

TEST_CASE( "constantAccelerationMotion", "[constantAccelerationMotion]" )
{

	double t = 1;
	double a = 8;;
	double v0 = 10;;
	double v_max = 30;
	double newVelocity;

	double dist = constantAccelerationMotion(t, a, v0, v_max, &newVelocity);

	REQUIRE( std::abs(dist - 14.0)  < EPSILON);
	REQUIRE( std::abs(newVelocity - 18.0)  < EPSILON);

	v0 = 30;

	dist = constantAccelerationMotion(t, a, v0, v_max, &newVelocity);

	REQUIRE( std::abs(dist - 30.0)  < EPSILON);
	REQUIRE( std::abs(newVelocity - 30.0)  < EPSILON);

	// no acceleration
	v0 = 10;
	a = 0.0;

	dist = constantAccelerationMotion(t, a, v0, v_max, &newVelocity);

	REQUIRE( std::abs(dist - 10.0)  < EPSILON);
	REQUIRE( std::abs(newVelocity - 10.0)  < EPSILON);


	//  braking
	v0 = 10;
	a = -1.0;

	dist = constantAccelerationMotion(t, a, v0, v_max, &newVelocity);

	REQUIRE( std::abs(dist - 9.5)  < EPSILON);
	REQUIRE( std::abs(newVelocity - 9.0)  < EPSILON);

}

TEST_CASE( "maximalVelocity", "[maximalVelocity]" )
{

	double a_max = 8;
	double v0 = 20;
	double t = 4;
	double v_s = 5.0;
	double v_max = 40;
	double v_error = 0;

	double result = maximalVelocity(t, a_max, v0+v_error, v_s, v_max);
	REQUIRE( std::abs(result - 26.83281573) < EPSILON );
	v_error = 1.0;
	double result_uncertain = maximalVelocity(t, a_max, v0+v_error, v_s, v_max);
	REQUIRE( result < result_uncertain );

	t = 15;
	result = maximalVelocity(t, a_max, v0+v_error, v_s, v_max);
	REQUIRE( std::abs(result - v_max) < EPSILON );
}

TEST_CASE( "minimalVelocity", "[minimalVelocity]" )
{

	double a_max = 8;
	double v0 = 16;
	double t = 1;
	double v_s = 5.0;
	double v_max = 40;
	double v_error = 0;

	double result = minimalVelocity(t, v0-v_error, a_max);
	REQUIRE( std::abs(result - 8.0) < EPSILON );
	t = 2;
	result = minimalVelocity(t, v0-v_error, a_max);
	REQUIRE( std::abs(result - 0.0) < EPSILON);
}

TEST_CASE( "M1_Occupancy_uncertain", "[M1_Occupancy_uncertain]")
{

	// M1 without uncertainties should be within the set of M1 with uncertainties

	parameters param;
	param.a_max_vehicles = 8;
	param.v_max_vehicles = 83.3333;
	param.v_s_vehicles = 5;
	param.speedingFactor = 0.2;
	param.occM1_vehicles = true;
	param.occM2_vehicles = true;
	param.occM3_vehicles = true;
	param.a_max_vehicles = 8;
	param.v_max_vehicles = 83.3333;
	param.v_s_vehicles = 5;
	param.speedingFactor = 0.2;
	param.occM1_vehicles = true;
	param.occM2_vehicles = true;
	param.occM3_vehicles = true;

    //Todo are the lanes and lanelets even needed here: only for obstacles->updateinLane?
    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    //std::vector <std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    //std::shared_ptr<egoVehicle> EmpytEgo(nullptr); //only test lanes and lanelets here
    std::vector<std::shared_ptr<dynamicObstacle>> obstacles = XMLReader::createDynObstacleFromXML(xmlFileDirectory, &param, 0.0);
    //Scenario TestScenario(std::move(lanelets),std::move(EmptyObstacle),std::move(EmpytEgo));
    //std::vector<std::shared_ptr<lane>> lanes(TestScenario.getLaneList()); //not allowed to change lanes

	timeStruct timeInterval = {0.0, 0.1, 1.0};

	vehicle* car = dynamic_cast<vehicle*>(obstacles[1].get());
	mpolygon_t M1_withoutUncertainties, M1_withUncertainties;

	car->setOrientationError(0.0);
	car->setVelocityError(0.0);
	car->setAccelerationError(0.0);

	car->M1_accelerationBasedOccupancy(timeInterval, &M1_withoutUncertainties);

	car->setOrientationError(1.0);
	car->setVelocityError(1.0);
	car->setAccelerationError(1.0);

	car->M1_accelerationBasedOccupancy(timeInterval, &M1_withUncertainties);


	REQUIRE( M1_withUncertainties.size() == M1_withoutUncertainties.size());
	REQUIRE( M1_withUncertainties.size() == 10);
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[0]) <= boost::geometry::area(M1_withUncertainties[0]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[0], M1_withUncertainties[0]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[1]) <= boost::geometry::area(M1_withUncertainties[1]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[1], M1_withUncertainties[1]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[2]) <= boost::geometry::area(M1_withUncertainties[2]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[2], M1_withUncertainties[2]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[3]) <= boost::geometry::area(M1_withUncertainties[3]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[3], M1_withUncertainties[3]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[4]) <= boost::geometry::area(M1_withUncertainties[4]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[4], M1_withUncertainties[4]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[5]) <= boost::geometry::area(M1_withUncertainties[5]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[5], M1_withUncertainties[5]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[6]) <= boost::geometry::area(M1_withUncertainties[6]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[6], M1_withUncertainties[6]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[7]) <= boost::geometry::area(M1_withUncertainties[7]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[7], M1_withUncertainties[7]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[8]) <= boost::geometry::area(M1_withUncertainties[8]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[8], M1_withUncertainties[8]));
	REQUIRE( boost::geometry::area(M1_withoutUncertainties[9]) <= boost::geometry::area(M1_withUncertainties[9]));
	REQUIRE( boost::geometry::within(M1_withoutUncertainties[9], M1_withUncertainties[9]));

}

TEST_CASE( "M1_Occupancy_basic", "[M1_Occupancy_basic]")
{
	std::cout << "occupancy unittests executed" << std::endl;
	parameters param;
	param.a_max_vehicles = 8;
	param.v_max_vehicles = 83.3333;
	param.v_s_vehicles = 5;
	param.speedingFactor = 0.2;
	param.occM1_vehicles = true;
	param.occM2_vehicles = true;
	param.occM3_vehicles = true;
	param.a_max_vehicles = 0.6;

    //Todo are the lanes and lanelets even needed here: only for obstacles->updateinLane?
    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    //std::vector <std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    //std::shared_ptr<egoVehicle> EmpytEgo(nullptr); //only test lanes and lanelets here
    std::vector<std::shared_ptr<dynamicObstacle>> obstacles = XMLReader::createDynObstacleFromXML(xmlFileDirectory, &param, 0.0);
    //Scenario TestScenario(std::move(lanelets),std::move(EmptyObstacle),std::move(EmpytEgo));
    //std::vector<std::shared_ptr<const lane>> lanes(TestScenario.getLaneList()); //not allowed to change lanes

	timeStruct timeInterval = {0.0, 0.1, 1.0};

	mpolygon_t result;
	dynamic_cast<vehicle*>(obstacles[1].get())->M1_accelerationBasedOccupancy(timeInterval, &result);

	mpolygon_t enlarged_M1;
	enlarged_M1.resize(10);
	enlarged_M1[0].outer() = {point_type{-12.2038, -1.06139}, point_type{-12.2038, 1.06139},
			point_type{-6.29322, 1.60139}, point_type{-6.29322, -1.60139}, point_type{-12.2038, -1.06139}};
	enlarged_M1[1].outer() = {point_type{-10.7105, -1.07877}, point_type{-10.7105, 1.07877},
			point_type{-4.78047, 1.07877}, point_type{-4.78047, -1.07877}, point_type{-10.7105, -1.07877}};
	enlarged_M1[2].outer() = {point_type{-9.22325, -1.10213}, point_type{-9.22325, 1.10213},
			point_type{-3.26175, 1.10213}, point_type{-3.26175, -1.10213}, point_type{-9.22325, -1.10213}};
	enlarged_M1[3].outer() = {point_type{-7.74193, -1.13148}, point_type{-7.74193, 1.13148},
			point_type{-1.73707, 1.13148}, point_type{-1.73707, -1.13148}, point_type{-7.74193, -1.13148}};
	enlarged_M1[4].outer() = {point_type{-6.26658, -1.16681}, point_type{-6.26658, 1.16681},
			point_type{-0.20642, 1.16681}, point_type{-0.20642, -1.16681}, point_type{-6.26658, -1.16681}};
	enlarged_M1[5].outer() = {point_type{-4.7972, -1.20813}, point_type{-4.7972, 1.20813},
			point_type{1.3302, 1.20813}, point_type{1.3302, -1.20813}, point_type{-4.7972, -1.20813}};
	enlarged_M1[6].outer() = {point_type{-3.33378, -1.25543}, point_type{-3.33378, 1.25543},
			point_type{2.87278, 1.25543}, point_type{2.87278, -1.25543}, point_type{-3.33378, -1.25543}};
	enlarged_M1[7].outer() = {point_type{-1.87632, -1.30871}, point_type{-1.87632, 1.30871},
			point_type{4.42132, 1.30871}, point_type{4.42132, -1.30871}, point_type{-1.87632, -1.30871}};
	enlarged_M1[8].outer() = {point_type{-0.424839, -1.36798}, point_type{-0.424839, 1.36798},
			point_type{5.97584, 1.36798}, point_type{5.97584, -1.36798}, point_type{-0.424839, -1.36798}};
	enlarged_M1[9].outer() = {point_type{1.02068, -1.43324}, point_type{1.02068, 1.43324},
			point_type{7.53632, 1.43324}, point_type{7.53632, -1.43324}, point_type{1.02068, -1.43324}};


	REQUIRE( result.size() == enlarged_M1.size());
	REQUIRE( boost::geometry::within(result[0], enlarged_M1[0]));
	REQUIRE( boost::geometry::within(result[1], enlarged_M1[1]));
	REQUIRE( boost::geometry::within(result[2], enlarged_M1[2]));
	REQUIRE( boost::geometry::within(result[3], enlarged_M1[3]));
	REQUIRE( boost::geometry::within(result[4], enlarged_M1[4]));
	REQUIRE( boost::geometry::within(result[5], enlarged_M1[5]));
	REQUIRE( boost::geometry::within(result[6], enlarged_M1[6]));
	REQUIRE( boost::geometry::within(result[7], enlarged_M1[7]));
	REQUIRE( boost::geometry::within(result[8], enlarged_M1[8]));
	REQUIRE( boost::geometry::within(result[9], enlarged_M1[9]));

}

TEST_CASE( "M2_Occupancy_uncertain", "[M2_Occupancy_uncertain]")
{
	parameters param;

    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    std::vector <std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

	// compute the shortest path for every lane
	for (size_t i = 0; i < lanelets.size(); i++)
	{
		lanelets[i]->constructOuterPolygon();
	}

    std::shared_ptr<egoVehicle> EmpytEgo(nullptr); //only test lanes and lanelets here
    std::vector<std::shared_ptr<dynamicObstacle>> obstacles = XMLReader::createDynObstacleFromXML(xmlFileDirectory, &param, 0.0);

    //The lanes are only created during construction of a scenario: Normally the memory from both lanelets and obstacles
    // is moved, but here want to use it later --> copy
    std::vector<std::shared_ptr<dynamicObstacle>> ObstacleCopy = obstacles;
    std::vector <std::shared_ptr<vehicularLanelet>> LaneletsCopy = lanelets;
    Scenario TestScenario(std::move(LaneletsCopy),std::move(ObstacleCopy),std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> lanes(TestScenario.getLaneList()); //not allowed to change lanes


	timeStruct timeInterval = {0.0, 0.1, 1.0};

	vehicle* car = dynamic_cast<vehicle*>(obstacles[1].get());
	mpolygon_t M2_withoutUncertainties, M2_withUncertainties;

	std::vector<size_t> reachabelLanelet_ids;
	for(size_t i = 0; i < lanelets.size(); i++)
	{
		reachabelLanelet_ids.emplace_back(lanelets[i]->getId());
	}

	// compute the shortest path for every lane
	for (size_t i = 0; i <lanes.size(); i++)
	{
		lanes[i]->calculateShortestPath();
		lanes[i]->constructOuterPolygon();
		lanes[i]->calcCenterVerticesDistances();
		lanes[i]->calcMaxSpeedLimit();
	}


	car->setOrientationError(0.0);
	car->setVelocityError(0.0);
	car->setAccelerationError(0.0);
        //car->updateInLane(lanes);
	car->M2_laneFollowingOccupancy(lanes[0].get(), timeInterval, &reachabelLanelet_ids, &M2_withoutUncertainties);



	car->setOrientationError(1.0);
	car->setVelocityError(1.0);
	car->setAccelerationError(1.0);

	car->M2_laneFollowingOccupancy(lanes[0].get(), timeInterval, &reachabelLanelet_ids, &M2_withUncertainties);


	REQUIRE( M2_withUncertainties.size() == M2_withoutUncertainties.size());
	REQUIRE( M2_withUncertainties.size() == 10);
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[0]) <= boost::geometry::area(M2_withUncertainties[0]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[1]) <= boost::geometry::area(M2_withUncertainties[1]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[2]) <= boost::geometry::area(M2_withUncertainties[2]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[3]) <= boost::geometry::area(M2_withUncertainties[3]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[4]) <= boost::geometry::area(M2_withUncertainties[4]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[5]) <= boost::geometry::area(M2_withUncertainties[5]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[6]) <= boost::geometry::area(M2_withUncertainties[6]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[7]) <= boost::geometry::area(M2_withUncertainties[7]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[8]) <= boost::geometry::area(M2_withUncertainties[8]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[9]) <= boost::geometry::area(M2_withUncertainties[9]));

	car->setOrientationError(0.0);
	car->setVelocityError(0.0);
	car->setAccelerationError(0.0);

	car->M2_laneFollowingOccupancy(lanes[1].get(), timeInterval, &reachabelLanelet_ids, &M2_withoutUncertainties);



	car->setOrientationError(1.0);
	car->setVelocityError(1.0);
	car->setAccelerationError(1.0);

	car->M2_laneFollowingOccupancy(lanes[1].get(), timeInterval, &reachabelLanelet_ids, &M2_withUncertainties);


	REQUIRE( M2_withUncertainties.size() == M2_withoutUncertainties.size());
	REQUIRE( M2_withUncertainties.size() == 10);
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[0]) <= boost::geometry::area(M2_withUncertainties[0]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[1]) <= boost::geometry::area(M2_withUncertainties[1]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[2]) <= boost::geometry::area(M2_withUncertainties[2]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[3]) <= boost::geometry::area(M2_withUncertainties[3]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[4]) <= boost::geometry::area(M2_withUncertainties[4]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[5]) <= boost::geometry::area(M2_withUncertainties[5]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[6]) <= boost::geometry::area(M2_withUncertainties[6]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[7]) <= boost::geometry::area(M2_withUncertainties[7]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[8]) <= boost::geometry::area(M2_withUncertainties[8]));
	REQUIRE( boost::geometry::area(M2_withoutUncertainties[9]) <= boost::geometry::area(M2_withUncertainties[9]));

}


TEST_CASE( "M1_staticObstacle", "[M1_staticObstacle]" )
{
	parameters param;
	param.a_max_vehicles = 8;
	param.v_max_vehicles = 83.3333;
	param.v_s_vehicles = 5;
	param.speedingFactor = 0.2;
	param.occM1_vehicles = true;
	param.occM2_vehicles = true;
	param.occM3_vehicles = true;

    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    std::vector <std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);


    std::shared_ptr<egoVehicle> EmpytEgo(nullptr); //only test lanes and lanelets here
    std::vector<std::shared_ptr<staticObstacles>> obstacles = XMLReader::createStatObstacleFromXML(xmlFileDirectory, &param, 0.0);

    //The lanes are only created during construction of a scenario: Normally the memory from both lanelets and obstacles
    // is moved, but here want to use it later --> copy
    std::vector<std::shared_ptr<dynamicObstacle>> ObstacleCopy = obstacles;
    std::vector <std::shared_ptr<vehicularLanelet>> LaneletsCopy = lanelets;
    Scenario TestScenario(std::move(LaneletsCopy),std::move(ObstacleCopy),std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> lanes(TestScenario.getLaneList()); //not allowed to change lanes

    // compute the shortest path for every lane
	for (size_t i = 0; i < lanelets.size(); i++)
	{
		lanelets[i]->constructOuterPolygon();
	}

	// compute the shortest path for every lane
	for (size_t i = 0; i <lanes.size(); i++)
	{
		lanes[i]->calculateShortestPath();
		lanes[i]->constructOuterPolygon();
		lanes[i]->calcCenterVerticesDistances();
		lanes[i]->calcMaxSpeedLimit();
	}

	timeStruct timeInterval = {0.0, 0.1, 1.0};

    //doOccupancyPrediction(const float& GiveStartTime, const float& GiveTimeStep, const float& GiveEndTime,
    //const int& NumThreads)

	egoVehicle ego_car;
	//rectangle* rect = new rectangle(5, 2);
        std::unique_ptr<shape> rect = std::make_unique<rectangle>(5,2);
	ego_car.setShape(rect);

	mpolygon_t unionLanelets = unify_lanelets(lanelets);

	obstacles.front()->manageConstraints();
	obstacles.front()->computeOccupancyCore(lanelets, &lanes, timeInterval, ego_car, unionLanelets);
	const std::vector <std::vector <occTypes> >& occMatrix = obstacles.front()->getOccupancyMatrix();


	REQUIRE( occMatrix.size() == 10);
	REQUIRE( occMatrix[0].size() == 1);
	REQUIRE( occMatrix[1].size() == 1);
	REQUIRE( occMatrix[2].size() == 1);
	REQUIRE( occMatrix[3].size() == 1);
	REQUIRE( occMatrix[4].size() == 1);
	REQUIRE( occMatrix[5].size() == 1);
	REQUIRE( occMatrix[6].size() == 1);
	REQUIRE( occMatrix[7].size() == 1);
	REQUIRE( occMatrix[8].size() == 1);
	REQUIRE( occMatrix[9].size() == 1);
	REQUIRE( occMatrix[0][0].vertices.size() == 1);
	REQUIRE( occMatrix[1][0].vertices.size() == 1);
	REQUIRE( occMatrix[2][0].vertices.size() == 1);
	REQUIRE( occMatrix[3][0].vertices.size() == 1);
	REQUIRE( occMatrix[4][0].vertices.size() == 1);
	REQUIRE( occMatrix[5][0].vertices.size() == 1);
	REQUIRE( occMatrix[6][0].vertices.size() == 1);
	REQUIRE( occMatrix[7][0].vertices.size() == 1);
	REQUIRE( occMatrix[8][0].vertices.size() == 1);
	REQUIRE( occMatrix[9][0].vertices.size() == 1);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[1][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[2][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[3][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[4][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[5][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[6][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[7][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[8][0].vertices[0])) < EPSILON);
	REQUIRE( std::abs(boost::geometry::area(occMatrix[0][0].vertices[0]) - boost::geometry::area(occMatrix[9][0].vertices[0])) < EPSILON);

	while(!(obstacles.empty()))
	{
		obstacle* temp = obstacles.back();
		obstacles.pop_back();
		if( temp != 0)
		{
			delete temp;
			temp = 0;
		}
	}

}

TEST_CASE("M3_safe_distance", "[M3_safe_distance]") {
    parameters param;
    param.a_max_vehicles = 8;
    param.v_max_vehicles = 83.3333;
    param.v_s_vehicles = 5;
    param.speedingFactor = 0.2;
    param.occM1_vehicles = true;
    param.occM2_vehicles = true;
    param.occM3_vehicles = true;
    std::vector<vehicularLanelet> lanelets =
        createLaneletFromXML("unittest_data/DEU_Muc-3_1_T-1.xml");
    mpolygon_t unionLanelets = unify_lanelets(&lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanelets.size(); i++) {
        lanelets[i].constructOuterPolygon();
    }

    std::vector<lane> lanes;
    createLanesFromLanelets(&lanes, &lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanes.size(); i++) {
        lanes[i].calculateShortestPath();
        lanes[i].constructOuterPolygon();
        lanes[i].calcCenterVerticesDistances();
        lanes[i].calcMaxSpeedLimit();
    }

    std::vector<obstacle *> obstacles;
    obstacles = createObstacleFromXML("unittest_data/DEU_Muc-3_1_T-1.xml",
                                      &obstacles, &param, 1, false, &lanes);

    timeStruct timeInterval = {0.0, 0.1, 1.0};

    egoVehicle ego_car;
    rectangle *rect = new rectangle(5, 2);
    ego_car.setShape(rect);
    ego_car.setPosition(-11.4238, 58.9059);
    ego_car.setOrientation(wrapToPi(-1.8411));
    ego_car.setVelocity(0);
    ego_car.manageConstraints();
    ego_car.updateInLane(&lanes);
    ego_car.calcTrajectory(timeInterval);
    ego_car.calcM3Bound(&obstacles, timeInterval);
    ego_car.setAccComfortMin(-1.0);
    ego_car.setAccComfortMax(4.0);
    ego_car.constantVelocityPrediction(timeInterval, &lanes);

    vehicle *car = dynamic_cast<vehicle *>(obstacles.front());
    car->setCompute_Occ_M3(false);
    car->manageConstraints();
    car->computeOccupancyCore(&lanelets, &lanes, timeInterval, &ego_car,
                              &unionLanelets);

    bool safe = verifyTrajectory(&obstacles, &ego_car);

    REQUIRE(!safe); // without M3_calc the car rearward could endanger the ego
                    // vehicle

    car->setCompute_Occ_M3(true);
    car->computeOccupancyCore(&lanelets, &lanes, timeInterval, &ego_car,
                              &unionLanelets);

    safe = verifyTrajectory(&obstacles, &ego_car);

    REQUIRE(safe);

    while (!(obstacles.empty())) {
        obstacle *temp = obstacles.back();
        obstacles.pop_back();
        if (temp != 0) {
            delete temp;
            temp = 0;
        }
    }
}

TEST_CASE("M3_safe_distance_2", "[M3_safe_distance_2]") {
    parameters param;
    param.a_max_vehicles = 8;
    param.v_max_vehicles = 83.3333;
    param.v_s_vehicles = 5;
    param.speedingFactor = 0.2;
    param.occM1_vehicles = true;
    param.occM2_vehicles = true;
    param.occM3_vehicles = true;
    std::vector<vehicularLanelet> lanelets =
        createLaneletFromXML("unittest_data/DEU_Muc-3_1_T-1.xml");
    mpolygon_t unionLanelets = unify_lanelets(&lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanelets.size(); i++) {
        lanelets[i].constructOuterPolygon();
    }

    std::vector<lane> lanes;
    createLanesFromLanelets(&lanes, &lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanes.size(); i++) {
        lanes[i].calculateShortestPath();
        lanes[i].constructOuterPolygon();
        lanes[i].calcCenterVerticesDistances();
        lanes[i].calcMaxSpeedLimit();
    }

    std::vector<obstacle *> obstacles;
    obstacles = createObstacleFromXML("unittest_data/DEU_Muc-3_1_T-1.xml",
                                      &obstacles, &param, 15, false, &lanes);

    timeStruct timeInterval = {0.0, 0.1, 1.0};

    egoVehicle ego_car;
    rectangle *rect = new rectangle(5, 2);
    ego_car.setShape(rect);
    ego_car.setPosition(-11.4238, 58.9059);
    ego_car.setOrientation(wrapToPi(-1.8411));
    ego_car.setVelocity(11.1111);
    ego_car.setAccComfortMin(-1.0);
    ego_car.setAccComfortMax(4.0);
    ego_car.manageConstraints();
    ego_car.updateInLane(&lanes);
    ego_car.calcTrajectory(timeInterval);
    ego_car.calcM3Bound(&obstacles, timeInterval);
    ego_car.constantVelocityPrediction(timeInterval, &lanes);

    vehicle *car = dynamic_cast<vehicle *>(obstacles.front());
    car->setCompute_Occ_M3(true);
    car->manageConstraints();
    car->computeOccupancyCore(&lanelets, &lanes, timeInterval, &ego_car,
                              &unionLanelets);

    bool safe = verifyTrajectory(&obstacles, &ego_car);

    // The ego vehicle is behind anoter car. Due to same velocity following ego
    // and preceding car vehicle, the following ego vehicle will not crash with
    // the preceding car.
    REQUIRE(safe);

    while (!(obstacles.empty())) {
        obstacle *temp = obstacles.back();
        obstacles.pop_back();
        if (temp != 0) {
            delete temp;
            temp = 0;
        }
    }
}

TEST_CASE("M3_safe_distance_3", "[M3_safe_distance_3]") {
    parameters param;
    param.a_max_vehicles = 8;
    param.v_max_vehicles = 83.3333;
    param.v_s_vehicles = 5;
    param.speedingFactor = 0.2;
    param.occM1_vehicles = true;
    param.occM2_vehicles = true;
    param.occM3_vehicles = true;
    std::vector<vehicularLanelet> lanelets =
        createLaneletFromXML("unittest_data/DEU_Muc-3_1_T-1.xml");
    mpolygon_t unionLanelets = unify_lanelets(&lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanelets.size(); i++) {
        lanelets[i].constructOuterPolygon();
    }

    std::vector<lane> lanes;
    createLanesFromLanelets(&lanes, &lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanes.size(); i++) {
        lanes[i].calculateShortestPath();
        lanes[i].constructOuterPolygon();
        lanes[i].calcCenterVerticesDistances();
        lanes[i].calcMaxSpeedLimit();
    }

    std::vector<obstacle *> obstacles;
    obstacles = createObstacleFromXML("unittest_data/DEU_Muc-3_1_T-1.xml",
                                      &obstacles, &param, 15, false, &lanes);

    timeStruct timeInterval = {0.0, 0.1, 1.0};

    egoVehicle ego_car;
    rectangle *rect = new rectangle(5, 2);
    ego_car.setShape(rect);
    ego_car.setPosition(-11.4238, 58.9059);
    ego_car.setOrientation(wrapToPi(-1.8411));
    ego_car.setVelocity(15.0);
    ego_car.setAccComfortMin(-1.0);
    ego_car.setAccComfortMax(4.0);
    ego_car.manageConstraints();
    ego_car.updateInLane(&lanes);
    ego_car.calcTrajectory(timeInterval);
    ego_car.calcM3Bound(&obstacles, timeInterval);
    ego_car.constantVelocityPrediction(timeInterval, &lanes);

    vehicle *car = dynamic_cast<vehicle *>(obstacles.front());
    car->setCompute_Occ_M3(true);
    car->manageConstraints();
    car->computeOccupancyCore(&lanelets, &lanes, timeInterval, &ego_car,
                              &unionLanelets);

    bool safe = verifyTrajectory(&obstacles, &ego_car);

    // The ego vehicle is behind anoter car. Due to not large enough velocity of
    // the follwing ego vehicle, the follwing ego vehicle will not crash with
    // the preceding car.
    REQUIRE(safe);

    while (!(obstacles.empty())) {
        obstacle *temp = obstacles.back();
        obstacles.pop_back();
        if (temp != 0) {
            delete temp;
            temp = 0;
        }
    }
}

TEST_CASE("M3_safe_distance_4", "[M3_safe_distance_4]") {
    parameters param;
    param.a_max_vehicles = 8;
    param.v_max_vehicles = 83.3333;
    param.v_s_vehicles = 5;
    param.speedingFactor = 0.2;
    param.occM1_vehicles = true;
    param.occM2_vehicles = true;
    param.occM3_vehicles = true;
    std::vector<vehicularLanelet> lanelets =
        createLaneletFromXML("unittest_data/DEU_Muc-3_1_T-1.xml");
    mpolygon_t unionLanelets = unify_lanelets(&lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanelets.size(); i++) {
        lanelets[i].constructOuterPolygon();
    }

    std::vector<lane> lanes;
    createLanesFromLanelets(&lanes, &lanelets);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanes.size(); i++) {
        lanes[i].calculateShortestPath();
        lanes[i].constructOuterPolygon();
        lanes[i].calcCenterVerticesDistances();
        lanes[i].calcMaxSpeedLimit();
    }

    std::vector<obstacle *> obstacles;
    obstacles = createObstacleFromXML("unittest_data/DEU_Muc-3_1_T-1.xml",
                                      &obstacles, &param, 15, false, &lanes);

    timeStruct timeInterval = {0.0, 0.1, 1.0};

    egoVehicle ego_car;
    rectangle *rect = new rectangle(5, 2);
    ego_car.setShape(rect);
    ego_car.setPosition(-11.4238, 58.9059);
    ego_car.setOrientation(wrapToPi(-1.8411));
    ego_car.setVelocity(25.0);
    ego_car.setAccComfortMin(-1.0);
    ego_car.setAccComfortMax(4.0);
    ego_car.manageConstraints();
    ego_car.updateInLane(&lanes);
    ego_car.calcTrajectory(timeInterval);
    ego_car.calcM3Bound(&obstacles, timeInterval);
    ego_car.constantVelocityPrediction(timeInterval, &lanes);

    vehicle *car = dynamic_cast<vehicle *>(obstacles.front());
    car->setCompute_Occ_M3(true);
    car->manageConstraints();
    car->computeOccupancyCore(&lanelets, &lanes, timeInterval, &ego_car,
                              &unionLanelets);

    bool safe = verifyTrajectory(&obstacles, &ego_car);

    // The ego vehicle is behind anoter car. Due to larger velocity the ego
    // vehicle will crash with the preceding car.
    REQUIRE(!safe);

    while (!(obstacles.empty())) {
        obstacle *temp = obstacles.back();
        obstacles.pop_back();
        if (temp != 0) {
            delete temp;
            temp = 0;
        }
    }
}

TEST_CASE( "pedestrian_acc_uncertain", "pedestrian_acc_uncertain" )
{
	pedestrian pedo;
	pedo.setPosition(0, 0);
	pedo.setNumVert(24);
	pedo.setComputeOccDynamicBased(true);
	pedo.setComputeOccRuleBased(false);
	pedo.setbCross(true);
	pedo.setbSlack(true);
	pedo.setbStop(true);
	pedo.setAmax(0.6);
	pedo.setAstop(0.6);
	pedo.setVmax(2);
	pedo.setdPerp(2);
	pedo.setdSlack(1);
	pedo.setVelocity(1.0);
	pedo.setOrientation(0.2);
	circle* circ_obj = new circle(0.5);
	pedo.setShape(circ_obj);

	for(size_t i = 0; i < 10; i++)
	{
		pedo.setVelocityError(0.0);
		pedo.setOrientationError(0.0);
		polygon_type poly_acc = pedo.accOccPedestrian(i*0.1, 0.1);

		pedo.setVelocityError(1.0);
		pedo.setOrientationError(0.1);
		polygon_type poly_acc_uncertian = pedo.accOccPedestrian(i*0.1, 0.1);

		REQUIRE( boost::geometry::area(poly_acc) <= boost::geometry::area(poly_acc_uncertian));
	}

}


#endif
