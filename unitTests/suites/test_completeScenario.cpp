/*
 * test_completeScenario.cpp
 *
 * Created on: 30.03.2020
 *     Author: Benjamin
 *
 * Notes: Integration test;
 *        this is also to check that one change in the source code does not change the prediction
 *        in some unintended way
 */

#define TESTCOMPLETESCENARIO 1

#include "../../src/inputs/XMLReader.h"
#include "../../src/prediction/OccupancyCalculation.h"
#include "../../src/world/EgoVehicle.h"
#include "../../src/world/Scenario.h"
#include "../../src/world/Spot.h"
#include "../catch.hpp"
#include <vector>

#if TESTCOMPLETESCENARIO

const double epsilon = 0.00000001; // comparison accuracy for floats

TEST_CASE("DEU_Muc-3_1_T-1", "[completeScenarioTest]") {

    float timeStep = 0.1;
    int numThreads = 4;
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "DEU_Muc-3_1_T-1.xml";
    int timeStamp = 0;
    int scenarioID = 1;
    timeStruct timeHorizon{0.0, timeStep, 1.0};

    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);
    std::vector<std::shared_ptr<Obstacle>> obstacleVector =
        XMLReader::createObstacleFromXML(xmlFileDirectory, timeStamp);
    std::shared_ptr<EgoVehicle> tempEgo =
        std::make_shared<EgoVehicle>(); // empty ego Vehicle with default values from constructor
    Spot *spotInterface = Spot::getInstance();

    uint8_t returnValue =
        spotInterface->registerScenario(scenarioID, std::move(lanelets), std::move(obstacleVector), std::move(tempEgo));
    REQUIRE(returnValue == 0);

    returnValue = spotInterface->triggerOccupancyPrediction(scenarioID, timeHorizon.startingTime, timeHorizon.timeStep,
                                                            timeHorizon.ending, numThreads);

    REQUIRE(returnValue == 0);

    auto occupancyList = spotInterface->getOccupancyList(scenarioID);

    REQUIRE(occupancyList.size() == 3);

    // test samples from occupancy from each dynamic Vehicle

    // test position in occupancy from Vehicle 0
    auto vecOfOccTypes = std::get<1>(occupancyList[0]);
    occTypes testOccType = (*vecOfOccTypes)[1][0];
    auto testPoly = testOccType.vertices[1].outer();
    REQUIRE(abs(testPoly[0].x() - (-9.5086268987842697)) < epsilon);

    // test some polygon sizes which should be 0 (#116 where they weren't)
    testOccType = (*vecOfOccTypes)[0][0];
    testPoly = testOccType.vertices[2].outer();
    REQUIRE(testPoly.size() == 0);

    // test occupancy from Vehicle 1

    // first test sizes of different polygons (change this when the prediction changes
    vecOfOccTypes = std::get<1>(occupancyList[1]);
    REQUIRE((*vecOfOccTypes).size() == 10);

    testOccType = (*vecOfOccTypes)[2][0];
    testPoly = testOccType.vertices[0].outer();
    REQUIRE(testPoly.size() == 5);

    testOccType = (*vecOfOccTypes)[2][1];
    testPoly = testOccType.vertices[0].outer();
    REQUIRE(testPoly.size() == 0);

    testOccType = (*vecOfOccTypes)[2][2];
    testPoly = testOccType.vertices[0].outer();
    REQUIRE(testPoly.size() == 0);

    // sample velocity (change when movement prediction algos are changed)
    testOccType = (*vecOfOccTypes)[6][1];
    REQUIRE(abs(testOccType.minVelo - 9.0888998092651363) < epsilon);
    REQUIRE(abs(testOccType.maxVelo - 15.776613776610166) < epsilon);

    // test position at the end in occupancy from Vehicle 2
    vecOfOccTypes = std::get<1>(occupancyList[2]);
    testOccType = (*vecOfOccTypes)[9][0];
    testPoly = testOccType.vertices[0].outer();
    // test one x and one y value
    REQUIRE(abs(testPoly[0].x() - (-59.302355904073956)) < epsilon);
    REQUIRE(abs(testPoly[5].y() - 11.66029444938567) < epsilon);
}

#endif
