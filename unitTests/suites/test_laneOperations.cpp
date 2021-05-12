/*
 * test_laneOperations.cpp
 *
 *  Created on: 24.06.2019
 *      Author: Lukas Streit
 */
#include <catch2/catch.hpp>
#include "../../src/inputs/XMLReader.h"
#include "../../src/world/EgoVehicle.h"
#include "../../src/world/Scenario.h"
#include "../../src/world/lane/LaneOperations.h"
#include "../../src/world/lanelets/LaneletOperations.h"

TEST_CASE("find2LanesByShape", "[findLaneByShape]") {

    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> emptyEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<Obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario testScenario(std::move(lanelets), std::move(obstacles), std::move(emptyEgo));
    std::vector<std::shared_ptr<Lane>> lanes(testScenario.getLaneList());

    polygon_type vertices;
    vertices.outer().reserve(4);
    vertices.outer().emplace_back(point_type{-10.0, 0.0});
    vertices.outer().emplace_back(point_type{-5.0, 0.0});
    vertices.outer().emplace_back(point_type{-7.5, 3});
    vertices.outer().emplace_back(point_type{-10.0, 0.0});

    polygon_type out; // to hold new geometry
    boost::geometry::simplify(vertices, out, 0.01);
    boost::geometry::correct(out);

    std::vector<Lane *> transLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &lane : lanes) {
        lane->constructOuterPolygon();
        transLanes.emplace_back(lane.get());
    }

    std::vector<Lane *> lanesAtObjPosition = findTracksByShape(transLanes, out);
    REQUIRE(lanesAtObjPosition.size() == 2);

    // We need to account for the parallel processing here
    std::vector<VehicularLanelet *> resLanelets1;
    std::vector<VehicularLanelet *> resLanelets2;
    if (lanesAtObjPosition[0]->getAssLanelets()[0]->getId() == 10) {
        resLanelets1 = lanesAtObjPosition[0]->getAssLanelets();
        resLanelets2 = lanesAtObjPosition[1]->getAssLanelets();
    } else {
        resLanelets1 = lanesAtObjPosition[1]->getAssLanelets();
        resLanelets2 = lanesAtObjPosition[0]->getAssLanelets();
    }

    REQUIRE(resLanelets1[0]->getId() == 10);
    REQUIRE(resLanelets1[1]->getId() == 11);
    REQUIRE(resLanelets2[0]->getId() == 12);
    REQUIRE(resLanelets2[1]->getId() == 13);
}

TEST_CASE("find1LaneByShape", "[findLaneByShape]") {
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> emptyEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<Obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario testScenario(std::move(lanelets), std::move(obstacles), std::move(emptyEgo));
    std::vector<std::shared_ptr<Lane>> lanes(testScenario.getLaneList());

    polygon_type vertices;
    vertices.outer().reserve(4);
    vertices.outer().emplace_back(point_type{-10.0, 0.0});
    vertices.outer().emplace_back(point_type{-5.0, 0.0});
    vertices.outer().emplace_back(point_type{-7.5, 1.8});
    vertices.outer().emplace_back(point_type{-10.0, 0.0});

    polygon_type out; // to hold new geometry
    boost::geometry::simplify(vertices, out, 0.01);
    boost::geometry::correct(out);

    std::vector<Lane *> transLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &lane : lanes) {
        lane->constructOuterPolygon();
        transLanes.emplace_back(lane.get());
    }

    std::vector<Lane *> lanesAtObjPosition = findTracksByShape(transLanes, out);
    REQUIRE(lanesAtObjPosition.size() == 1);

    std::vector<VehicularLanelet *> resLanelets = lanesAtObjPosition[0]->getAssLanelets();

    REQUIRE(resLanelets[0]->getId() == 10);
    REQUIRE(resLanelets[1]->getId() == 11);
}

TEST_CASE("findLaneByLanelet", "[findLaneByLanelet]") {
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> emptyEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<Obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario testScenario(std::move(lanelets), std::move(obstacles), std::move(emptyEgo));
    std::vector<std::shared_ptr<Lane>> lanes(testScenario.getLaneList());

    std::vector<Lane *> transLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &lane : lanes) {
        transLanes.emplace_back(lane.get());
    }

    std::vector<Lane *> laneOfPos = findLaneByLanelet(transLanes, 11);

    REQUIRE(laneOfPos.size() == 1);
    REQUIRE(laneOfPos[0]->getAssLanelets()[0]->getId() == 10);
    REQUIRE(laneOfPos[0]->getAssLanelets()[1]->getId() == 11);
}

bool compareVerticeVectors(std::vector<vertice> a, std::vector<vertice> b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); i++) {
        if (a[i].x != b[i].x || a[i].y != b[i].y) {
            return false;
        }
    }
    return true;
}

TEST_CASE("flipLanes", "[flipLane]") {
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "DEU_Muc-3_1_T-1.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> emptyEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<Obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(emptyEgo));
    std::vector<std::shared_ptr<Lane>> lanes(TestScenario.getLaneList());

    for (auto &lane : lanes) {
        Lane *laneToFlip = lane.get();
        Lane *flippedLane = flipLane(laneToFlip);

        std::vector<vertice> rightFlippedExp = laneToFlip->getLeftBorderVertices();
        std::vector<vertice> leftFlippedExp = laneToFlip->getRightBorderVertices();
        std::reverse(leftFlippedExp.begin(), leftFlippedExp.end());
        std::reverse(rightFlippedExp.begin(), rightFlippedExp.end());

        REQUIRE(compareVerticeVectors(leftFlippedExp, flippedLane->getLeftBorderVertices()));
        REQUIRE(compareVerticeVectors(rightFlippedExp, flippedLane->getRightBorderVertices()));
    }
}

TEST_CASE("flipLanesTwice", "[flipLane]") {
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "DEU_Muc-3_1_T-1.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> emptyEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<Obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(emptyEgo));
    std::vector<std::shared_ptr<Lane>> lanes(TestScenario.getLaneList());

    for (auto &lane : lanes) {
        Lane *laneToFlip = lane.get();
        Lane *twiceFlippedLane = flipLane(flipLane(laneToFlip));

        REQUIRE(compareVerticeVectors(laneToFlip->getLeftBorderVertices(), twiceFlippedLane->getLeftBorderVertices()));
        REQUIRE(
            compareVerticeVectors(laneToFlip->getRightBorderVertices(), twiceFlippedLane->getRightBorderVertices()));
    }
}

TEST_CASE("mergingLanes", "[mergingLanes]") {
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "GER_Muc_1a_lanelets.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> emptyEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<Obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(emptyEgo));
    std::vector<std::shared_ptr<Lane>> lanes(TestScenario.getLaneList());

    std::vector<Lane *> transLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &lane : lanes) {
        transLanes.emplace_back(lane.get());
    }

    std::vector<Lane *> mergingLanesVector = findLaneByLanelet(transLanes, 41225);
    Lane *disjunctLane1 = findLaneByLanelet(transLanes, 40955)[0];
    Lane *disjunctLane2 = findLaneByLanelet(transLanes, 41239)[0];

    REQUIRE(mergingLanes(mergingLanesVector[0], mergingLanesVector[1]));
    // lanes are not merging with themselves
    REQUIRE(!mergingLanes(disjunctLane1, disjunctLane1));
    // Disjunct lanes should not be merging
    REQUIRE(!mergingLanes(disjunctLane1, disjunctLane2));
}

TEST_CASE("roadFork", "[roadFork]") {
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "GER_Muc_1a_lanelets.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> emptyEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<Obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario testScenario(std::move(lanelets), std::move(obstacles), std::move(emptyEgo));
    std::vector<std::shared_ptr<Lane>> lanes(testScenario.getLaneList());

    std::vector<Lane *> transLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &lane : lanes) {
        transLanes.emplace_back(lane.get());
    }

    std::vector<Lane *> forkingLanes = findLaneByLanelet(transLanes, 40951);
    Lane *disjunctLane1 = findLaneByLanelet(transLanes, 40955)[0];
    Lane *disjunctLane2 = findLaneByLanelet(transLanes, 41239)[0];

    REQUIRE(roadFork(forkingLanes[0], forkingLanes[1]));
    // lanes are not forking with themselves
    REQUIRE(!roadFork(disjunctLane1, disjunctLane1));
    // Disjunct lanes should not be forking
    REQUIRE(!roadFork(disjunctLane1, disjunctLane2));
}

// TEST_CASE("findLaneletsByUseShapeOfEgoVehicle", "[findLaneletByShape]") {
//     std::string xmlFileDirectory = std::string(UNITTESTDATA) + "DEU_Muc-3_1_T-1.xml";
//     std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);
//     // compute the shortest path for every Lane
//     for (size_t i = 0; i < lanelets.size(); i++) {
//         lanelets[i]->constructOuterPolygon();
//     }
//     std::vector<VehicularLanelet *> tempLaneletList;
//     for (auto &laneletPtr : lanelets) {
//         tempLaneletList.push_back(laneletPtr.get());
//     }

//     std::shared_ptr<EgoVehicle> tempEgo = std::make_shared<EgoVehicle>();

//     Vehicle *tempEgoVehicleObj = &(tempEgo->getVehicleObj());

//     tempEgoVehicleObj->getGeoShape().setLength(5);
//     tempEgoVehicleObj->getGeoShape().setWidth(6);
//     tempEgoVehicleObj->useShapeAsRef(true);
//     tempEgoVehicleObj->setPosition(-9, 56);
//     tempEgoVehicleObj->setOrientation(-1.841);
//     tempEgoVehicleObj->updateInLanelets(tempLaneletList);
//     REQUIRE(tempEgoVehicleObj->getInLanelets().size() == 3);
// }

// TEST_CASE("findOppositeLaneletsByUseShapeOfEgoVehicle", "[findLaneletByShape]") {
//     std::string xmlFileDirectory = std::string(UNITTESTDATA) + "DEU_Muc-3_1_T-1.xml";
//     std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);
//     // compute the shortest path for every Lane
//     for (size_t i = 0; i < lanelets.size(); i++) {
//         lanelets[i]->constructOuterPolygon();
//     }
//     std::vector<VehicularLanelet *> tempLaneletList;
//     for (auto &laneletPtr : lanelets) {
//         tempLaneletList.push_back(laneletPtr.get());
//     }

//     std::shared_ptr<EgoVehicle> tempEgo = std::make_shared<EgoVehicle>();
//     Vehicle *tempEgoVehicleObj = &(tempEgo->getVehicleObj());

//     tempEgoVehicleObj->getGeoShape().setLength(5);
//     tempEgoVehicleObj->getGeoShape().setWidth(4);
//     tempEgoVehicleObj->useShapeAsRef(true);
//     tempEgoVehicleObj->setPosition(0, 50);
//     tempEgoVehicleObj->setOrientation(-1.841); // EgoVehicle is on lanelets with opposite directions
//     tempEgoVehicleObj->updateInLanelets(tempLaneletList);
//     REQUIRE(tempEgoVehicleObj->getInLanelets().size() == 2);
// }

// compute the intersection function whether it properly detects partial and total intersections
TEST_CASE("checkIntersectionOfTrackAndPolygon", "[checkIntersectionFunctions]") {
    std::string xmlFileDirectory = std::string(UNITTESTDATA) + "XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);
    for (auto & lanelet : lanelets) {
        lanelet->constructOuterPolygon();
    }
    auto laneletLowerRight = findTrackById(lanelets, 11);
    auto laneletLowerLeft = findTrackById(lanelets, 10);

    polygon_type containedPoly{{{1.0, 1.0}, {6.0, 1.0}, {3.0, -1.0}}, {}};
    polygon_type intersectedPoly{{{1.0, 1.0}, {6.0, 4.0}, {3.0, -1.0}}, {}};
    point_type point{-10.0, 0.0};
    REQUIRE((*laneletLowerRight).checkIntersection(containedPoly, COMPLETELY_CONTAINED) == true);
    REQUIRE((*laneletLowerRight).checkIntersection(intersectedPoly, COMPLETELY_CONTAINED) == false);

    REQUIRE((*laneletLowerLeft).checkIntersection(containedPoly, PARTIALLY_CONTAINED) == false);
    REQUIRE((*laneletLowerRight).checkIntersection(intersectedPoly, PARTIALLY_CONTAINED) == true);

    REQUIRE((*laneletLowerLeft).checkIntersection(point) == true);
}
