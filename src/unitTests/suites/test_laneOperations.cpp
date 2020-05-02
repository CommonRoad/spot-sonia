/*
 * test_laneOperations.cpp
 *
 *  Created on: 24.06.2019
 *      Author: Lukas Streit
 */

#include "../../inputs/XMLReader.h"
#include "../../world/EgoVehicle.h"
#include "../../world/Scenario.h"
#include "../../world/lane/lane_operations.h"
#include "../../world/lanelets/lanelet_operations.h"
#include "../catch.hpp"

TEST_CASE("find2LanesByShape", "[findLaneByShape]") {

    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> EmpytEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    polygon_type Vertices;
    Vertices.outer().reserve(4);
    Vertices.outer().emplace_back(point_type{-10.0, 0.0});
    Vertices.outer().emplace_back(point_type{-5.0, 0.0});
    Vertices.outer().emplace_back(point_type{-7.5, 3});
    Vertices.outer().emplace_back(point_type{-10.0, 0.0});

    polygon_type Out; // to hold new geometry
    boost::geometry::simplify(Vertices, Out, 0.01);
    boost::geometry::correct(Out);

    std::vector<lane *> TransLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &Lane : Lanes) {
        Lane->constructOuterPolygon();
        TransLanes.emplace_back(Lane.get());
    }

    std::vector<lane *> LanesAtObjPosition = findTracksByShape(TransLanes, Out);
    REQUIRE(LanesAtObjPosition.size() == 2);

    // We need to account for the parallel processing here
    std::vector<vehicularLanelet *> ResLanelets1;
    std::vector<vehicularLanelet *> ResLanelets2;
    if (LanesAtObjPosition[0]->getAssLanelets()[0]->getId() == 10) {
        ResLanelets1 = LanesAtObjPosition[0]->getAssLanelets();
        ResLanelets2 = LanesAtObjPosition[1]->getAssLanelets();
    } else {
        ResLanelets1 = LanesAtObjPosition[1]->getAssLanelets();
        ResLanelets2 = LanesAtObjPosition[0]->getAssLanelets();
    }

    REQUIRE(ResLanelets1[0]->getId() == 10);
    REQUIRE(ResLanelets1[1]->getId() == 11);
    REQUIRE(ResLanelets2[0]->getId() == 12);
    REQUIRE(ResLanelets2[1]->getId() == 13);
}

TEST_CASE("find1LaneByShape", "[findLaneByShape]") {
    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> EmpytEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    polygon_type Vertices;
    Vertices.outer().reserve(4);
    Vertices.outer().emplace_back(point_type{-10.0, 0.0});
    Vertices.outer().emplace_back(point_type{-5.0, 0.0});
    Vertices.outer().emplace_back(point_type{-7.5, 1.8});
    Vertices.outer().emplace_back(point_type{-10.0, 0.0});

    polygon_type Out; // to hold new geometry
    boost::geometry::simplify(Vertices, Out, 0.01);
    boost::geometry::correct(Out);

    std::vector<lane *> TransLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &Lane : Lanes) {
        Lane->constructOuterPolygon();
        TransLanes.emplace_back(Lane.get());
    }

    std::vector<lane *> LanesAtObjPosition = findTracksByShape(TransLanes, Out);
    REQUIRE(LanesAtObjPosition.size() == 1);

    std::vector<vehicularLanelet *> ResLanelets = LanesAtObjPosition[0]->getAssLanelets();

    REQUIRE(ResLanelets[0]->getId() == 10);
    REQUIRE(ResLanelets[1]->getId() == 11);
}

TEST_CASE("findLaneByLanelet", "[findLaneByLanelet]") {
    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> EmpytEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    std::vector<lane *> TransLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &Lane : Lanes) {
        TransLanes.emplace_back(Lane.get());
    }

    std::vector<lane *> LaneOfPos = findLaneByLanelet(TransLanes, 11);

    REQUIRE(LaneOfPos.size() == 1);
    REQUIRE(LaneOfPos[0]->getAssLanelets()[0]->getId() == 10);
    REQUIRE(LaneOfPos[0]->getAssLanelets()[1]->getId() == 11);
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
    std::string xmlFileDirectory = "unittest_data/DEU_Muc-3_1_T-1.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> EmpytEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    for (auto &Lane : Lanes) {
        lane *LaneToFlip = Lane.get();
        lane *FlippedLane = flipLane(LaneToFlip);

        std::vector<vertice> RightFlippedExp = LaneToFlip->getLeftBorderVertices();
        std::vector<vertice> LeftFlippedExp = LaneToFlip->getRightBorderVertices();
        std::reverse(LeftFlippedExp.begin(), LeftFlippedExp.end());
        std::reverse(RightFlippedExp.begin(), RightFlippedExp.end());

        REQUIRE(compareVerticeVectors(LeftFlippedExp, FlippedLane->getLeftBorderVertices()));
        REQUIRE(compareVerticeVectors(RightFlippedExp, FlippedLane->getRightBorderVertices()));
    }
}

TEST_CASE("flipLanesTwice", "[flipLane]") {
    std::string xmlFileDirectory = "unittest_data/DEU_Muc-3_1_T-1.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> EmpytEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    for (auto &Lane : Lanes) {
        lane *LaneToFlip = Lane.get();
        lane *TwiceFlippedLane = flipLane(flipLane(LaneToFlip));

        REQUIRE(compareVerticeVectors(LaneToFlip->getLeftBorderVertices(), TwiceFlippedLane->getLeftBorderVertices()));
        REQUIRE(
            compareVerticeVectors(LaneToFlip->getRightBorderVertices(), TwiceFlippedLane->getRightBorderVertices()));
    }
}

TEST_CASE("mergingLanes", "[mergingLanes]") {
    std::string xmlFileDirectory = "unittest_data/GER_Muc_1a_lanelets.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> EmpytEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    std::vector<lane *> TransLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &Lane : Lanes) {
        TransLanes.emplace_back(Lane.get());
    }

    std::vector<lane *> MergingLanes = findLaneByLanelet(TransLanes, 41225);
    lane *DisjunctLane1 = findLaneByLanelet(TransLanes, 40955)[0];
    lane *DisjunctLane2 = findLaneByLanelet(TransLanes, 41239)[0];

    REQUIRE(mergingLanes(MergingLanes[0], MergingLanes[1]));
    // Lanes are not merging with themselves
    REQUIRE(!mergingLanes(DisjunctLane1, DisjunctLane1));
    // Disjunct lanes should not be merging
    REQUIRE(!mergingLanes(DisjunctLane1, DisjunctLane2));
}

TEST_CASE("roadFork", "[roadFork]") {
    std::string xmlFileDirectory = "unittest_data/GER_Muc_1a_lanelets.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);

    std::shared_ptr<EgoVehicle> EmpytEgo(nullptr);      // only test lanes and lanelets here
    std::vector<std::shared_ptr<obstacle>> obstacles{}; // only test lanes and lanelets here
    Scenario TestScenario(std::move(lanelets), std::move(obstacles), std::move(EmpytEgo));
    std::vector<std::shared_ptr<lane>> Lanes(TestScenario.getLaneList());

    std::vector<lane *> TransLanes{}; // for now needed, as the underlying functions use raw pointers
    for (auto &Lane : Lanes) {
        TransLanes.emplace_back(Lane.get());
    }

    std::vector<lane *> ForkingLanes = findLaneByLanelet(TransLanes, 40951);
    lane *DisjunctLane1 = findLaneByLanelet(TransLanes, 40955)[0];
    lane *DisjunctLane2 = findLaneByLanelet(TransLanes, 41239)[0];

    REQUIRE(roadFork(ForkingLanes[0], ForkingLanes[1]));
    // Lanes are not forking with themselves
    REQUIRE(!roadFork(DisjunctLane1, DisjunctLane1));
    // Disjunct lanes should not be forking
    REQUIRE(!roadFork(DisjunctLane1, DisjunctLane2));
}

// TEST_CASE("findLaneletsByUseShapeOfEgoVehicle", "[findLaneletByShape]") {
//     std::string xmlFileDirectory = "unittest_data/DEU_Muc-3_1_T-1.xml";
//     std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);
//     // compute the shortest path for every lane
//     for (size_t i = 0; i < lanelets.size(); i++) {
//         lanelets[i]->constructOuterPolygon();
//     }
//     std::vector<vehicularLanelet *> tempLaneletList;
//     for (auto &laneletPtr : lanelets) {
//         tempLaneletList.push_back(laneletPtr.get());
//     }

//     std::shared_ptr<EgoVehicle> tempEgo = std::make_shared<EgoVehicle>();

//     vehicle *tempEgoVehicleObj = &(tempEgo->getVehicleObj());

//     tempEgoVehicleObj->getGeoShape().setLength(5);
//     tempEgoVehicleObj->getGeoShape().setWidth(6);
//     tempEgoVehicleObj->useShapeAsRef(true);
//     tempEgoVehicleObj->setPosition(-9, 56);
//     tempEgoVehicleObj->setOrientation(-1.841);
//     tempEgoVehicleObj->updateInLanelets(tempLaneletList);
//     REQUIRE(tempEgoVehicleObj->getInLanelets().size() == 3);
// }

// TEST_CASE("findOppositeLaneletsByUseShapeOfEgoVehicle", "[findLaneletByShape]") {
//     std::string xmlFileDirectory = "unittest_data/DEU_Muc-3_1_T-1.xml";
//     std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);
//     // compute the shortest path for every lane
//     for (size_t i = 0; i < lanelets.size(); i++) {
//         lanelets[i]->constructOuterPolygon();
//     }
//     std::vector<vehicularLanelet *> tempLaneletList;
//     for (auto &laneletPtr : lanelets) {
//         tempLaneletList.push_back(laneletPtr.get());
//     }

//     std::shared_ptr<EgoVehicle> tempEgo = std::make_shared<EgoVehicle>();
//     vehicle *tempEgoVehicleObj = &(tempEgo->getVehicleObj());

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
    std::string xmlFileDirectory = "unittest_data/XML_commonRoad_minimalExample.xml";
    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFileDirectory);
    for (size_t i = 0; i < lanelets.size(); i++) {
        lanelets[i]->constructOuterPolygon();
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
