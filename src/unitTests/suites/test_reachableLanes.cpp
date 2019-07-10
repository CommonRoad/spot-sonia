/*
 * test_reachableLanes.cpp
 *
 *  Created on: 21.03.2018
 *      Author: Sebastian
 */

#define TESTREACHABLELANES 1
#include "../../prediction/occupancyCalculation.h"
#include "../../world/lane/lane_operations.h"
#include "../../world/lanelets/lanelet_operations.h"
#include "../../world/obstacle/egoVehicle.h"
#include "../../world/obstacle/obstacle_operations.h"
#include "../catch.hpp"

#if TESTREACHABLELANES==1

TEST_CASE( "Ger_Muc_1a_reachableLanes", "[reachableLanes]" )
{
	std::cout << "reachable lanes unittests executed" << std::endl;
	parameters param;
	std::vector <vehicularLanelet> lanelets = createLaneletFromXML("unittest_data/GER_Muc_1a_lanelets.xml");
	mpolygon_t unionLanelets = unify_lanelets(&lanelets);

	// compute the shortest path for every lane
	for (size_t i = 0; i < lanelets.size(); i++)
	{
		lanelets[i].constructOuterPolygon();
	}
	std::vector <lane> lanes;
	createLanesFromLanelets(&lanes, &lanelets);

	// compute the shortest path for every lane
	for (size_t i = 0; i <lanes.size(); i++)
	{
		lanes[i].calculateShortestPath();
		lanes[i].constructOuterPolygon();
		lanes[i].calcCenterVerticesDistances();
		lanes[i].calcMaxSpeedLimit();
	}

	egoVehicle ego_car;
	rectangle* rect = new rectangle(5, 2);
	ego_car.setShape(rect);

	std::vector <obstacle*> obstacles;
	obstacles = createObstacleFromXML("unittest_data/GER_Muc_1a_lanelets.xml", &obstacles, &param,  0.0, false, &lanes);

	REQUIRE( obstacles.size() == 1);
	REQUIRE( obstacles.front()->getId() == 102 );

	vehicle* car = dynamic_cast<vehicle*>(obstacles[0]);

	timeStruct timeInterval = {0.0, 0.1, 1.0};

	car->manageConstraints();
	car->computeOccupancyCore(&lanelets, &lanes, timeInterval, &ego_car, &unionLanelets);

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


TEST_CASE( "minimalExample_reachableLanes", "[minimalExample_reachableLanes]" )
{
	std::cout << "reachable lanes unittests executed" << std::endl;
	parameters param;
	std::vector <vehicularLanelet> lanelets = createLaneletFromXML("unittest_data/XML_commonRoad_minimalExample.xml");
	mpolygon_t unionLanelets = unify_lanelets(&lanelets);


	// compute the shortest path for every lane
	for (size_t i = 0; i < lanelets.size(); i++)
	{
		lanelets[i].constructOuterPolygon();
	}

	std::vector <lane> lanes;
	createLanesFromLanelets(&lanes, &lanelets);

	// compute the shortest path for every lane
	for (size_t i = 0; i <lanes.size(); i++)
	{
		lanes[i].calculateShortestPath();
		lanes[i].constructOuterPolygon();
		lanes[i].calcCenterVerticesDistances();
		lanes[i].calcMaxSpeedLimit();
	}

	std::vector <obstacle*> obstacles;
	obstacles = createObstacleFromXML("unittest_data/XML_commonRoad_minimalExample.xml", &obstacles, &param, 0.0, false, &lanes);

	timeStruct timeInterval = {0.0, 0.1, 1.0};

	egoVehicle ego_car;
	rectangle* rect = new rectangle(5, 2);
	ego_car.setShape(rect);

	vehicle* car = dynamic_cast<vehicle*>(obstacles[1]);

	car->manageConstraints();
	car->computeOccupancyCore(&lanelets, &lanes, timeInterval, &ego_car, &unionLanelets);

	REQUIRE( car->getReachableLanes().size() == 1);
	REQUIRE( car->getReachableLanes()[0] == lanes.front().getId());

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


#endif

