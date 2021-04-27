/*
 * test_reachableLanes.cpp
 *
 *  Created on: 21.03.2018
 *      Author: Sebastian
 */

#define TESTREACHABLELANES 1
#include <catch2/catch.hpp>
#include "../../src/inputs/XMLReader.h"
#include "../../src/prediction/OccupancyCalculation.h"
#include "../../src/world/EgoVehicle.h"
#include "../../src/world/Scenario.h"
#include "../../src/world/lane/LaneOperations.h"
#include "../../src/world/lanelets/LaneletOperations.h"
#include "../../src/world/obstacle/ObstacleOperations.h"

#if TESTREACHABLELANES == 1

TEST_CASE("Ger_Muc_1a_reachableLanes", "[reachableLanes]") {
    std::cout << "reachable lanes unittests executed" << std::endl;

    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "GER_Muc_1a_lanelets.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    // compute the shortest path for every Lane
    for (auto &lanelet : lanelets) {
        lanelet->constructOuterPolygon();
    }

    std::shared_ptr<EgoVehicle> tempEgo = std::make_shared<EgoVehicle>();
    Vehicle *tempEgoVehicleObj = &(tempEgo->getVehicleObj());

    tempEgoVehicleObj->getGeoShape().setLength(5);
    tempEgoVehicleObj->getGeoShape().setWidth(2);

    std::vector<std::shared_ptr<Obstacle>> obstacles = XMLReader::createObstacleFromXML(xmlFileDirectory, 0.0);
    std::vector<Obstacle *> TempObstacleList;

    REQUIRE(obstacles.size() == 1);
    REQUIRE(obstacles.front()->getId() == 102);

    TempObstacleList.reserve(obstacles.size());
    for (auto &ObstPtr : obstacles) {
        TempObstacleList.push_back(
            ObstPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(tempEgo));

    float GiveStartTime = 0.0;
    float GiveTimeStep = 0.1;
    float GiveEndTime = 1.0;
    int NumThreads = 1;

    // This includes: union of lanelets, shortest path for every Lane and computeOccupancyCore
    TestScenario.doOccupancyPrediction(GiveStartTime, GiveTimeStep, GiveEndTime, NumThreads);

    // Todo More tests?
    // Like getreachable lanes?
}

TEST_CASE("minimalExample_reachableLanes", "[minimalExample_reachableLanes]") {
    std::cout << "reachable lanes unittests executed" << std::endl;

    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    // compute the shortest path for every Lane
    for (auto &lanelet : lanelets) {
        lanelet->constructOuterPolygon();
    }

    std::shared_ptr<EgoVehicle> tempEgo = std::make_shared<EgoVehicle>();
    Vehicle *tempEgoVehicleObj = &(tempEgo->getVehicleObj());

    tempEgoVehicleObj->getGeoShape().setLength(5);
    tempEgoVehicleObj->getGeoShape().setWidth(2);

    std::vector<std::shared_ptr<Obstacle>> obstacles = XMLReader::createObstacleFromXML(xmlFileDirectory, 0.0);
    std::vector<Obstacle *> TempObstacleList;
    TempObstacleList.reserve(obstacles.size());
    for (auto &ObstPtr : obstacles) {
        TempObstacleList.push_back(
            ObstPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(tempEgo));
    std::vector<std::shared_ptr<Lane>> Lanes(TestScenario.getLaneList());

    float GiveStartTime = 0.0;
    float GiveTimeStep = 0.1;
    float GiveEndTime = 1.0;
    int NumThreads = 1;

    // This includes: union of lanelets, shortest path for every Lane and computeOccupancyCore
    TestScenario.doOccupancyPrediction(GiveStartTime, GiveTimeStep, GiveEndTime, NumThreads);

    auto *car = dynamic_cast<Vehicle *>(TempObstacleList[1]);

    REQUIRE(car->getReachableLanes().size() == 1);
    REQUIRE(car->getReachableLanes()[0] == Lanes.front()->getId());
}

#endif
