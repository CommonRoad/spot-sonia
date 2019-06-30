//######################################################################################################################
//DESCRIPTION: Implementation of the class "Spot"
//######################################################################################################################

#include "Spot.h"
#include "../output/commonroad/writeToXML.h"


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Global static pointer used to ensure a single instance of the class.
Spot* Spot::Instance = nullptr; // with static declaration, this can live outside of class instance


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Spot::Spot()
{
    std::cout << "Constructor of Spot" << std::endl; // only for testing
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief If the Spot collapses (over the interface), all allocated memory
/// should be given free (this is automaticall done by using smart-pointers)
/// \note This destructor is private and can only be called over the
///       function "getInstance"
Spot::~Spot()
{
    //Delete additionally allocated memory of
    std::cout << "Destructor of Spot" << std::endl; // only for testing
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to create an instance of the class.
/// \note Calling the constructor publicly is not allowed. The constructor
/// is private and is only called by this Instance function.
Spot* Spot::getInstance()
{
    if (!Spot::Instance)   // Only allow one instance of class to be generated.
    {
        std::cout << "Creating unique instance of Spot" << std::endl; //only for debugging
        Spot::Instance = new Spot();
    }
    std::cout << "Returning instance of Spot"<< std::endl; //only for debugging
    return Spot::Instance;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Adds a new Scenario, if Id is unused
/// \param[in] Id = Unique scenario-ID
/// \param[in] Input
/// \param[out] Output
/// \returns 0 = success
///          1 = ID already in use
uint8_t Spot::registerScenario(const int& Id, std::vector<std::shared_ptr<vehicularLanelet>>&& tempLanelet,
                               std::vector<std::shared_ptr<dynamicObstacle>>&& tempDynObstacle,
                               std::shared_ptr<egoVehicle>&& tempEgoCar)
{
    for (int i = 0; i < Spot::ScenarioList.size(); i++) {
        std::cout << "Registered IDs: " << std::get<0>(Spot::ScenarioList.at(i)) << std::endl;

        if (std::get<0>(Spot::ScenarioList.at(i)) == Id){
            std::cout << "Scenario ID already in use" << std::endl; //only for debugging
            return 1; //Id already given
        }
    }

    std::cout << "Unique ID: " << Id << std::endl;
    Spot::ScenarioList.emplace_back(std::make_tuple(Id, new Scenario(std::move(tempLanelet), std::move(tempDynObstacle),
            std::move(tempEgoCar))));

    return 0;

}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Remove the Scenario with the given ID from the list
///
///     Additionally all allocated memory with information regarding the scenario
///     is freed
///
/// \param[in] Id = Unique scenario-ID
/// \param[in] Input
/// \param[out] Output
/// \returns Number that indicates if run was successfull
///          0 = success
///          1 = ID not found
uint8_t Spot::removeScenario(const int& Id)
{
    for (int i = 0; i < Spot::ScenarioList.size(); i++) {
        if (std::get<0>(Spot::ScenarioList.at(i)) == Id){
            std::cout << "Remove scenario with ID" << Id << std::endl; //only for debugging
            Spot::ScenarioList.erase(Spot::ScenarioList.begin()+i);
            return 0; //Id already given
        }
    }
    std::cout << "Scenario with ID" << Id << " not found"<< std::endl; //only for debugging
    return 1;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
uint8_t Spot::triggerOccupancyPrediction(const int& ScenarioID, const float& StartTime, const float& TimeStep, const float& EndTime, const int& NumThreads)
{
    for (int i = 0; i < Spot::ScenarioList.size(); i++) {
        if (std::get<0>(Spot::ScenarioList.at(i)) == ScenarioID){
            std::cout << "Do predicition for scenario: " << ScenarioID << std::endl; //only for debugging
            std::get<1>(Spot::ScenarioList.at(i))->doOccupancyPrediction(StartTime, TimeStep, EndTime, NumThreads);
            return 0; //Id already given
        }
    }
    std::cout << "Scenario with ID" << ScenarioID << " not found"<< std::endl; //only for debugging
    return 1;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Writes a scenario to XML
/// \param[in] Id = Unique scenario-ID
/// \param[in] FileName = Name of the file the scenario should be stored to
/// \param[out] Output
/// \returns 0 = success
///          1 = Scenario not found
uint8_t Spot::writeScenarioToXML(const int &Id, const std::string &FileName) {
  std::cout << "writeScenarioToXML called with id " << Id;
  for (auto & i : Spot::ScenarioList) {
    if (std::get<0>(i) == Id) {

      std::vector<std::shared_ptr<vehicularLanelet>> LaneletPtrs =
          std::get<1>(i)->getVehicularLaneletList();

      std::vector<vehicularLanelet> Lanelets{};
      for (auto &Lanelet : LaneletPtrs) {
        Lanelets.push_back(*Lanelet);
      }
      std::cout << "Writing scenario to XML" << std::endl;
      writeToXML(Lanelets, std::vector<obstacle *>{}, FileName, 0.1f);
      return 0;
    }
  }
  return 1;
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
std::vector<std::tuple< size_t, const std::vector<std::vector<occTypes>>* >> Spot::getOccupcancyList(const int& ScenarioID) const
{
    for (auto & i : Spot::ScenarioList)
    {
        if (std::get<0>(i) == ScenarioID)
        {
            /*std::vector<std::tuple< size_t, const std::vector<std::vector<occTypes>>* >> temp(std::get<1>(i)->getOccupcancyMatrices());
            std::cout << "Occupancy List in getOccupcancyList:" << std::endl;
            for (int test = 0; test < temp.size(); test++)
            {
                const std::vector<std::vector<occTypes>>* test2 = std::get<1>(temp[test]);
                std::cout << "Obstacle with ID: " << std::get<0>(temp[test]) << std::endl;
                std::cout << "Number of timestep prediction: " << test2->size() << std::endl;
                std::cout << "Size at timestep 0: " << (*test2)[0].size() << std::endl;
                std::cout << "Size at timestep 1: " << (*test2)[1].size() << std::endl;
                std::cout << "Size at timestep 2: " << (*test2)[2].size() << std::endl;
            }*/
            return std::get<1>(i)->getOccupcancyMatrices();
        }
    }
    std::cout << "Scenario with ID" << ScenarioID << " not found"<< std::endl; //only for debugging
    return {};

}