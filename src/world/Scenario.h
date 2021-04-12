// ######################################################################################################################
/// \file This file contains the declaration of the Scenario class
/// \class Scenario Scenario.h
/// \brief Container for all relevant information for one specific scenario setting
///
///        The Spot-class contains different scenario instances. Each scenario instance
///        contains a distinctive parameter set for the occupancy predicition and holds
///        its own set of lanelets, lanes, obstacles and the EgoVehicle
///
/// \author Markus Koschi
/// \author Florian Schmucker
/// \date 28.05.2019
/// \note This class is part of the SPOT extension for Commonroad
///     See https://commonroad.in.tum.de/

#ifndef NEW_INTERFACE_SCENARIO_H
#define NEW_INTERFACE_SCENARIO_H

#include "../auxiliaryDefs/Structs.h"
#include "../geometry/Circle.h"
#include "../geometry/Rectangle.h"
#include "EgoVehicle.h"
#include "lane/Lane.h"
#include "lanelets/VehicularLanelet.h"
#include "obstacle/Bicycle.h"
#include "obstacle/Bus.h"
#include "obstacle/Motorcycle.h"
#include "obstacle/PassengerCar.h"
#include "obstacle/Pedestrian.h"
#include "obstacle/PriorityVehicle.h"
#include "obstacle/Train.h"
#include "obstacle/Truck.h"

#include <chrono> // for high_resolution_clock
#include <iostream>
#include <memory>
#include <omp.h>
#include <variant>
#include <vector>

class Scenario {
    //-------------- Functions -------------------------------
  public:
    Scenario(std::vector<std::shared_ptr<VehicularLanelet>> &&tempLanelet,
             std::vector<std::shared_ptr<Obstacle>> &&tempObstacle, std::shared_ptr<EgoVehicle> &&tempEgoCar,
             std::shared_ptr<std::vector<vertice>> &&tmpFieldOfView = nullptr);
    Scenario(const Scenario &) = default;            // copy constructor
    Scenario &operator=(const Scenario &) = default; // copy assignment
    Scenario(Scenario &&) = default;                 // move constructor
    Scenario &operator=(Scenario &&) = default;      // move assignment
    ~Scenario() = default;                           // virtual destructor

    std::vector<std::shared_ptr<Lane>> getLaneList() const; // Only used for unit tests
    // TODO: Use later: std::vector<std::shared_ptr<const Lane>> getLaneList() const; (for now unit tests need to do
    // changes in Lane)

    // Function that triggers occupancy calculation of each Obstacle member
    uint8_t doOccupancyPrediction(const float &GiveStartTime, const float &GiveTimeStep, const float &GiveEndTime,
                                  const int &NumThreads);
    uint8_t updateProperties(
        const std::map<std::string, std::map<size_t, std::map<std::string, std::variant<bool, float>>>> &UpdateMap);
    // Return Occupancy list (these should not be changed by receiver, but information is solely copied by interface in
    // specific ways)
    std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>> getOccupcancyMatrices() const;

    void writeToXML(const std::string &xmlFile); // Write all information into XML

  private:
    void createLanesFromLanelets(); // Called during construction of class or after Lanelet update
    std::shared_ptr<Obstacle> findObstacleById(const size_t &Id);
    std::vector<VehicularLanelet *> findLaneStarts() const; // Called solely during laneCreation
    std::vector<Obstacle *> createPhantomObstacles(const std::vector<VehicularLanelet *> &lanelets, vertice pos,
                                                   double orientation, polygon_type *egoM1);

    //-------------- Variables -------------------------------
  private:
    // Contains all lanelets from the scenario
    // Use shared_ptr, as in a later step the lanelets could be created only once and used in multiple classes
    // For now all the information is copied, so that one could also use a unique_ptr
    std::vector<std::shared_ptr<VehicularLanelet>> VehLaneletList;
    std::vector<std::shared_ptr<Lane>> LaneList;
    std::vector<std::shared_ptr<Obstacle>> ObstacleList;
    std::shared_ptr<EgoVehicle> EgoCar;
    std::shared_ptr<std::vector<vertice>> FieldOfView;

    bool PredictionDone;
    timeStruct timeInterval;
    double TimeElapsed;
};

// required for createPhantomObstacles
// ToDo: move
struct p_segment {
    segment_t segment;
    VehicularLanelet *laneletPtr;
};

#endif // NEW_INTERFACE_SCENARIO_H
