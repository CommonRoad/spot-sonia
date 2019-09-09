// ######################################################################################################################
/// \file This file contains the declaration of the Spot class
/// \class Spot Spot.h
/// \brief Singleton-Class, that handles all information on the C++ side
///
///        An instance of SPOT is created once during runtime
///
///        One can register new scenarios over this class, which only holds a tuple
///        of scenario ID and the pointer to the scenario class
///        (which hold all information regarding the road network and obstacle parameters).
///
/// \author Markus Koschi
/// \author Florian Schmucker
/// \date 28.05.2019
/// \note This class is part of the SPOT extension for Commonroad
///     See https://commonroad.in.tum.de/

#ifndef NEW_INTERFACE_SPOT_H
#define NEW_INTERFACE_SPOT_H

#include "Scenario.h"
#include <tuple>
#include <variant>

class Spot {
    //-------------- Functions -------------------------------
  public:
    static Spot *getInstance(); // Instantiates Singleton/gives back reference
    uint8_t registerScenario(const int &Id, std::vector<std::shared_ptr<vehicularLanelet>> &&tempLanlet,
                             std::vector<std::shared_ptr<obstacle>> &&tempObstacle,
                             std::shared_ptr<egoVehicle> &&tempEgoCar,
                             std::shared_ptr<std::vector<vertice>> &&tmpFieldOfView  = nullptr);
    uint8_t updateProperties(
        const int &ScenarioID,
        const std::map<std::string, std::map<uint8_t, std::map<std::string, std::variant<bool, float>>>> &UpdateParams);
    uint8_t removeScenario(const int &Id);
    uint8_t triggerOccupancyPrediction(const int &ScenarioID, const float &StartTime, const float &TimeStep,
                                       const float &EndTime, const int &NumThreads);
    uint8_t writeScenarioToXML(const int &Id, const std::string &FileName);
    std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>>
    getOccupcancyList(const int &ScenarioID) const;

  private:
    // Private constructors and destructors force user to use interfaces
    Spot();                          // Private constructor so that it cannot be called
    ~Spot();                         // private destructor
    Spot(Spot const &){};            // copy constructor is private
    Spot &operator=(Spot const &){}; // assignment operator is private

    //-------------- Variables -------------------------------
  private:
    static Spot *Instance; // self-reference
    std::vector<std::tuple<int, std::unique_ptr<Scenario>>> ScenarioList;
};

#endif // NEW_INTERFACE_SPOT_H
