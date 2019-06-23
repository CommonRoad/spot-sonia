// ######################################################################################################################
/// \file This file contains the declaration of the Scenario class
/// \class Scenario Scenario.h
/// \brief Container for all relevant information for one specific prediction setting
///
///        The Spot-class contains different scenario instances. Each scenario instance
///        contains a distinctive parameter set for the occupancy predicition and holds
///        its own set of lanelets...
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
#include "../geometry/rectangle.h"

#include <memory>
#include <vector>

class Scenario {
    //-------------- Functions -------------------------------
    public:
        Scenario(std::vector<std::shared_ptr<vehicularLanelet>>&& tempLanelet,
                 std::vector<std::shared_ptr<dynamicObstacle>>&& tempDynObstacle,
                 std::shared_ptr<egoVehicle>&& tempEgoCar);
        ~Scenario();
        std::vector<std::shared_ptr<vehicularLanelet>>
        getVehicularLaneletList();

    private:
        void createLanesFromLanelets(); //Called during construction of class or after lanelet update
        std::vector <vehicularLanelet*> findLaneStarts() const;

    //-------------- Variables -------------------------------
    private:

    //Contains all lanelets from the scenario
    //Use shared_ptr, as in a later step the lanelets could be created only once and used in multiple classes
    //For now all the information is copied, so that one could also use a unique_ptr
    std::vector< std::shared_ptr<vehicularLanelet> >VehLaneletList;
    std::vector< std::shared_ptr<lane> >LaneList;
    std::vector< std::shared_ptr<dynamicObstacle> > DynObstacleList; //todo check if parentClass Obstacle to use
    std::shared_ptr<egoVehicle> EgoCar;

    bool PredictionDone;
    int StartTime;
    int TimeStep;
    int EndTime;
};


#endif //NEW_INTERFACE_SCENARIO_H
