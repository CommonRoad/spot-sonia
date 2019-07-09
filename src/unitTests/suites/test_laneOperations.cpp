/*
 * test_laneletOperations.cpp
 *
 *  Created on: 24.06.2019
 *      Author: Lukas Streit
 */

#include "../../world/lane/lane_operations.h"
#include "../../world/lanelets/lanelet_operations.h"
#include "../catch.hpp"

TEST_CASE("find2LanesByShape", "[findLaneByShape]") {
    std::vector<vehicularLanelet> Lanelets =
        createLaneletFromXML("unittest_data/XML_commonRoad_minimalExample.xml");
    std::vector<lane> Lanes;
    createLanesFromLanelets(&Lanes, &Lanelets);

    polygon_type Vertices;
    Vertices.outer().reserve(4);
    Vertices.outer().emplace_back(point_type{-10.0, 0.0});
    Vertices.outer().emplace_back(point_type{-5.0, 0.0});
    Vertices.outer().emplace_back(point_type{-7.5, 3});

    polygon_type Out; // to hold new geometry
    boost::geometry::simplify(Vertices, Out, 0.01);
    boost::geometry::correct(Out);

    for (auto &Lane : Lanes) {
        Lane.constructOuterPolygon();
    }

    std::vector<lane *> LanesAtObjPosition = findLaneByShape(&Lanes, &Out);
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
    std::vector<vehicularLanelet> Lanelets =
        createLaneletFromXML("unittest_data/XML_commonRoad_minimalExample.xml");
    std::vector<lane> Lanes;
    createLanesFromLanelets(&Lanes, &Lanelets);

    polygon_type Vertices;
    Vertices.outer().reserve(4);
    Vertices.outer().emplace_back(point_type{-10.0, 0.0});
    Vertices.outer().emplace_back(point_type{-5.0, 0.0});
    Vertices.outer().emplace_back(point_type{-7.5, 1.8});

    polygon_type Out; // to hold new geometry
    boost::geometry::simplify(Vertices, Out, 0.01);
    boost::geometry::correct(Out);

    for (auto &Lane : Lanes) {
        Lane.constructOuterPolygon();
    }

    std::vector<lane *> LanesAtObjPosition = findLaneByShape(&Lanes, &Out);
    REQUIRE(LanesAtObjPosition.size() == 1);

    std::vector<vehicularLanelet *> ResLanelets =
        LanesAtObjPosition[0]->getAssLanelets();

    REQUIRE(ResLanelets[0]->getId() == 10);
    REQUIRE(ResLanelets[1]->getId() == 11);
}

TEST_CASE("findLaneByLanelet", "[findLaneByLanelet]") {
    std::vector<vehicularLanelet> Lanelets =
        createLaneletFromXML("unittest_data/XML_commonRoad_minimalExample.xml");
    std::vector<lane> Lanes;
    createLanesFromLanelets(&Lanes, &Lanelets);

    std::vector<lane *> LaneOfPos = findLaneByLanelet(&Lanes, 11);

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
    std::vector<vehicularLanelet> Lanelets =
        createLaneletFromXML("unittest_data/DEU_Muc-3_1_T-1.xml");
    std::vector<lane> Lanes;
    createLanesFromLanelets(&Lanes, &Lanelets);

    for (auto &Lane : Lanes) {
        lane *LaneToFlip = &Lane;
        lane *FlippedLane = flipLane(LaneToFlip);

        std::vector<vertice> RightFlippedExp =
            LaneToFlip->getLeftBorderVertices();
        std::vector<vertice> LeftFlippedExp =
            LaneToFlip->getRightBorderVertices();
        std::reverse(LeftFlippedExp.begin(), LeftFlippedExp.end());
        std::reverse(RightFlippedExp.begin(), RightFlippedExp.end());

        REQUIRE(compareVerticeVectors(LeftFlippedExp,
                                      FlippedLane->getLeftBorderVertices()));
        REQUIRE(compareVerticeVectors(RightFlippedExp,
                                      FlippedLane->getRightBorderVertices()));
    }
}

TEST_CASE("flipLanesTwice", "[flipLane]") {
    std::vector<vehicularLanelet> Lanelets =
        createLaneletFromXML("unittest_data/DEU_Muc-3_1_T-1.xml");
    std::vector<lane> Lanes;
    createLanesFromLanelets(&Lanes, &Lanelets);

    for (auto &Lane : Lanes) {
        lane *LaneToFlip = &Lane;
        lane *TwiceFlippedLane = flipLane(flipLane(LaneToFlip));

        REQUIRE(
            compareVerticeVectors(LaneToFlip->getLeftBorderVertices(),
                                  TwiceFlippedLane->getLeftBorderVertices()));
        REQUIRE(
            compareVerticeVectors(LaneToFlip->getRightBorderVertices(),
                                  TwiceFlippedLane->getRightBorderVertices()));
    }
}

TEST_CASE("mergingLanes", "[mergingLanes]") {
    std::vector<vehicularLanelet> Lanelets =
        createLaneletFromXML("unittest_data/GER_Muc_1a_lanelets.xml");
    std::vector<lane> Lanes;
    createLanesFromLanelets(&Lanes, &Lanelets);

    std::vector<lane *> MergingLanes = findLaneByLanelet(&Lanes, 41225);
    lane *DisjunctLane1 = findLaneByLanelet(&Lanes, 40955)[0];
    lane *DisjunctLane2 = findLaneByLanelet(&Lanes, 41239)[0];

    REQUIRE(mergingLanes(MergingLanes[0], MergingLanes[1]));
    // Lanes are not merging with themselves
    REQUIRE(!mergingLanes(DisjunctLane1, DisjunctLane1));
    // Disjunct lanes should not be merging
    REQUIRE(!mergingLanes(DisjunctLane1, DisjunctLane2));
}

TEST_CASE("roadFork", "[roadFork]") {
    std::vector<vehicularLanelet> Lanelets =
        createLaneletFromXML("unittest_data/GER_Muc_1a_lanelets.xml");
    std::vector<lane> Lanes;
    createLanesFromLanelets(&Lanes, &Lanelets);

    std::vector<lane *> ForkingLanes = findLaneByLanelet(&Lanes, 40951);
    lane *DisjunctLane1 = findLaneByLanelet(&Lanes, 40955)[0];
    lane *DisjunctLane2 = findLaneByLanelet(&Lanes, 41239)[0];

    REQUIRE(roadFork(ForkingLanes[0], ForkingLanes[1]));
    // Lanes are not forking with themselves
    REQUIRE(!roadFork(DisjunctLane1, DisjunctLane1));
    // Disjunct lanes should not be forking
    REQUIRE(!roadFork(DisjunctLane1, DisjunctLane2));
}
