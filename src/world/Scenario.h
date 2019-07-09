// ######################################################################################################################
/// \file This file contains the declaration of the Scenario class
/// \class Scenario Scenario.h
/// \brief Container for all relevant information for one specific scenario setting
///
///        The Spot-class contains different scenario instances. Each scenario instance
///        contains a distinctive parameter set for the occupancy predicition and holds
///        its own set of lanelets, lanes, obstacles and the egoVehicle
///
/// \author Florian Schmucker
/// \date 28.05.2019
/// \note This class is part of the SPOT extension for Commonroad
///     See https://commonroad.in.tum.de/

#ifndef NEW_INTERFACE_SCENARIO_H
#define NEW_INTERFACE_SCENARIO_H

#include <iostream>
#include "lanelets/vehicularLanelet.h"
#include "lane/lane.h"
//#include "obstacle/vehicle.h" //todo change to subclasses?
#include "obstacle/egoVehicle.h"
#include "obstacle/pedestrian.h"
#include "obstacle/staticObstacle.h"
#include "../geometry/rectangle.h"
#include "../geometry/circle.h"

#include <memory>
#include <vector>
#include <chrono>  // for high_resolution_clock
#include <omp.h>
#include "../auxiliaryDefs/structs.h"

class Scenario {
    //-------------- Functions -------------------------------
    public:
        Scenario(std::vector<std::shared_ptr<vehicularLanelet>>&& tempLanelet,
                 std::vector<std::shared_ptr<dynamicObstacle>>&& tempDynObstacle,
                 std::shared_ptr<egoVehicle>&& tempEgoCar);
        ~Scenario();
        std::vector<std::shared_ptr<lane>> getLaneList() const; //Only used for unit tests
        //Use later: std::vector<std::shared_ptr<const lane>> getLaneList() const; (for now unit tests need to do changes in lane)

        //Function that triggers occupancy calculation of each obstacle member
        uint8_t doOccupancyPrediction(const float& GiveStartTime, const float& GiveTimeStep, const float& GiveEndTime, const int& NumThreads);

        //Return Occupancy list (these should not be changed by receiver, but information is solely copied by interface in specific ways)
        std::vector<std::tuple< size_t, const std::vector< std::vector< occTypes>>* >> getOccupcancyMatrices() const;

        void writeToXML(const std::string& xmlFile); //Write all information into XML

    private:
        void createLanesFromLanelets(); //Called during construction of class or after lanelet update
        std::vector <vehicularLanelet*> findLaneStarts() const; //Called solely during laneCreation

    //-------------- Variables -------------------------------
    private:

    //Contains all lanelets from the scenario
    //Use shared_ptr, as in a later step the lanelets could be created only once and used in multiple classes
    //For now all the information is copied, so that one could also use a unique_ptr
    std::vector< std::shared_ptr<vehicularLanelet> >VehLaneletList;
    std::vector< std::shared_ptr<lane> >LaneList;
    std::vector< std::shared_ptr<dynamicObstacle> > DynObstacleList; //todo check if parentClass Obstacle to use
    //std::vector< std::shared_ptr<staticObstacle> > StatObstacleList;
    std::shared_ptr<egoVehicle> EgoCar;

    bool PredictionDone;
    timeStruct timeInterval;
    double TimeElapsed;
};


#endif //NEW_INTERFACE_SCENARIO_H
