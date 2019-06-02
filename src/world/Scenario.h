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
#include "../../src/world/lanelets/lanelet.h"
#include <memory>
#include <vector>

class Scenario {
    //-------------- Functions -------------------------------
    public:
        Scenario();
        ~Scenario();

    //-------------- Variables -------------------------------
    private:
    std::vector< std::shared_ptr<lanelet> >LaneletList;  //Contains all lanelets from the scenario

};


#endif //NEW_INTERFACE_SCENARIO_H
