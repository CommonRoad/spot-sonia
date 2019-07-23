/*
 * test_reachableLanes.cpp
 *
 *  Created on: 21.03.2018
 *      Author: Sebastian
 */

#define TESTREACHABLELANES 1
#include "../../inputs/XMLReader.h"
#include "../../prediction/occupancyCalculation.h"
#include "../../world/Scenario.h"
#include "../../world/lane/lane_operations.h"
#include "../../world/lanelets/lanelet_operations.h"
#include "../../world/obstacle/egoVehicle.h"
#include "../../world/obstacle/obstacle_operations.h"
#include "../catch.hpp"

#if TESTREACHABLELANES == 1

TEST_CASE("Ger_Muc_1a_reachableLanes", "[reachableLanes]")
{
    std::cout << "reachable lanes unittests executed" << std::endl;
    parameters param;

    std::string xmlFileDirectory = "unittest_data/GER_Muc_1a_lanelets.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanelets.size(); i++)
    {
        lanelets[i]->constructOuterPolygon();
    }

    std::shared_ptr<egoVehicle> tempEgo = std::make_shared<egoVehicle>();
    std::unique_ptr<shape> tempShape =
        std::make_unique<rectangle>(5, 2); // Create rectangle with standard width (1,8) and length (4,5)
    tempEgo->setShape(std::move(tempShape));

    std::vector<std::shared_ptr<obstacle>> obstacles = XMLReader::createObstacleFromXML(xmlFileDirectory, &param, 0.0);
    std::vector<obstacle *> TempObstacleList;

    REQUIRE(obstacles.size() == 1);
    REQUIRE(obstacles.front()->getId() == 102);

    for (auto &ObstPtr : obstacles)
    {
        TempObstacleList.push_back(
            ObstPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(tempEgo));

    float GiveStartTime = 0.0;
    float GiveTimeStep = 0.1;
    float GiveEndTime = 1.0;
    int NumThreads = 1;

    // This includes: union of lanelets, shortest path for every lane and computeOccupancyCore
    TestScenario.doOccupancyPrediction(GiveStartTime, GiveTimeStep, GiveEndTime, NumThreads);

    // Todo More tests?
    // Like getreachable lanes?
}

TEST_CASE("minimalExample_reachableLanes", "[minimalExample_reachableLanes]")
{
    std::cout << "reachable lanes unittests executed" << std::endl;
    parameters param;

    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    // compute the shortest path for every lane
    for (size_t i = 0; i < lanelets.size(); i++)
    {
        lanelets[i]->constructOuterPolygon();
    }

    std::shared_ptr<egoVehicle> tempEgo = std::make_shared<egoVehicle>();
    std::unique_ptr<shape> tempShape =
        std::make_unique<rectangle>(5, 2); // Create rectangle with standard width (1,8) and length (4,5)
    tempEgo->setShape(std::move(tempShape));

    std::vector<std::shared_ptr<obstacle>> obstacles = XMLReader::createObstacleFromXML(xmlFileDirectory, &param, 0.0);
    std::vector<obstacle *> TempObstacleList;
    for (auto &ObstPtr : obstacles)
    {
        TempObstacleList.push_back(
            ObstPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(tempEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    float GiveStartTime = 0.0;
    float GiveTimeStep = 0.1;
    float GiveEndTime = 1.0;
    int NumThreads = 1;

    // This includes: union of lanelets, shortest path for every lane and computeOccupancyCore
    TestScenario.doOccupancyPrediction(GiveStartTime, GiveTimeStep, GiveEndTime, NumThreads);

    vehicle *car = dynamic_cast<vehicle *>(TempObstacleList[1]);

    REQUIRE(car->getReachableLanes().size() == 1);
    REQUIRE(car->getReachableLanes()[0] == Lanes.front()->getId());
}

#endif
