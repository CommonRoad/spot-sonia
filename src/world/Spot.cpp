//######################################################################################################################
// DESCRIPTION: Implementation of the class "Spot"
//######################################################################################################################

#include "Spot.h"

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Global static pointer used to ensure a single instance of the class.
Spot *Spot::Instance = nullptr; // with static declaration, this can live outside of class instance

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Spot::Spot()
{
    // No memory allocation needed: ScenarioList is empty in beginning
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief If the Spot instance collapses (through the interface), all allocated memory
/// should be given free (this is automatically done by usage ofsmart-pointers)
Spot::~Spot()
{
    // The dynamically allocated Scenarios are stored with an unique_pointer and deleted automatically upon
    // deletion of Spot instance
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to get the sole existing pointer of the class
///
/// As this class is a Singleton only one instance exists at one time.
/// Class holds a static pointer to itself. If this one is still the nullptr, create one instance.
/// Otherwise Singleton was already instantiated before, thus only return pointer to instance.
///
/// \note Calling the constructor publicly is not allowed. The constructor
/// is private and is only called by this Instance function.
Spot *Spot::getInstance()
{
    if (!Spot::Instance) // Only allow one instance of class to be generated.
    {
        std::cout << "Creating unique instance of Spot" << std::endl; // only for debugging
        Spot::Instance = new Spot();
    }
    std::cout << "Returning instance of Spot" << std::endl; // only for debugging
    return Spot::Instance;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Adds a new Scenario, if Id is unused
/// \param[in] Id = Unique scenario-ID (shouldn't be already used by other scenario)
/// \param[in] tempLanelet = rvalue-Reference to container with vehicularLanelets (gets plundered)
/// \param[in] tempDynObstacle = rvalue-Reference to container with dynamicObstacles (gets plundered)
/// \param[in] tempEgoCar = rvalue-Reference to egoVehicle pointer
/// \returns 0 = success
///          1 = ID already in use
/// \note The given std::vectors are rvalue references and the information plundered with std::move in the process.
/// Thus, the caller shouldn't use the std::vectors anymore
uint8_t Spot::registerScenario(const int &Id, std::vector<std::shared_ptr<vehicularLanelet>> &&tempLanelet,
                               std::vector<std::shared_ptr<obstacle>> &&tempObstacle,
                               std::shared_ptr<egoVehicle> &&tempEgoCar)
{
    for (int i = 0; i < Spot::ScenarioList.size(); i++)
    {
        std::cout << "Registered IDs: " << std::get<0>(Spot::ScenarioList.at(i)) << std::endl;

        if (std::get<0>(Spot::ScenarioList.at(i)) == Id)
        {
            std::cout << "Scenario ID already in use" << std::endl; // only for debugging
            return 1;                                               // Id already given
        }
    }

    std::cout << "Unique ID: " << Id << std::endl;
    Spot::ScenarioList.emplace_back(
        std::make_tuple(Id, new Scenario(std::move(tempLanelet), std::move(tempObstacle), std::move(tempEgoCar))));

    return 0;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Updates scenario properties according to Update map
///
/// Updates scenario properties using the supplied update map. The update map is a nested map with three levels:
/// UpdateTargetType->UpdateInstanceId->(InstancePropertyName, Value)
///
/// "obstacles" is the only valid UpdateTargetType as of now.
///
/// An example for the structure of the update map:
///
///     {
///         "obstacles":
///         {
///             58:
///             {
///                 "xPosition": 0.0,
///                 "v_max": 100.0,
///                 "compute_occ_m1": False,
///                 "compute_occ_m2": True,
///                 "compute_occ_m3": False
///             }
///         }
///     }
///
/// \param ScenarioID Has to be an existing ID
/// \param UpdateParams Nested map of attributes to update
/// \return 0 if operation was successful, else error code
uint8_t Spot::updateProperties(
    const int &ScenarioID,
    const std::map<std::string, std::map<uint8_t, std::map<std::string, std::variant<bool, float>>>> &UpdateParams)
{
    for (int i = 0; i < Spot::ScenarioList.size(); i++)
    {
        if (std::get<0>(Spot::ScenarioList.at(i)) == ScenarioID)
        {
            std::cout << "Do predicition for scenario: " << ScenarioID << std::endl; // only for debugging
            return std::get<1>(Spot::ScenarioList.at(i))->updateProperties(UpdateParams);
        }
    }
    std::cout << "Scenario with ID" << ScenarioID << " not found" << std::endl; // only for debugging
    return 1;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Remove the Scenario with the given ID from the list
///
///     Additionally all allocated memory with information regarding the scenario
///     is freed if the the shared_pointer reference count reaches zero
///
/// \param[in] Id = Unique scenario-ID
/// \returns Number that indicates if run was successful
///          0 = success
///          1 = ScenarioID not found
uint8_t Spot::removeScenario(const int &Id)
{
    for (int i = 0; i < Spot::ScenarioList.size(); i++)
    {
        if (std::get<0>(Spot::ScenarioList.at(i)) == Id)
        {
            Spot::ScenarioList.erase(Spot::ScenarioList.begin() + i);
            return 0;
        }
    }
    std::cout << "Scenario with ID" << Id << " not found" << std::endl; // only for debugging
    return 1;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to forward the occupancy prediction call to the specified ID
///
///  If the given Id exists as a scenario, the call is forwarded to it.
///
/// \param[in] ScenarioID An existing scenario Id
/// \param[in] StartTime Start time for which the occupancies shall be predicted
/// \param[in] TimeStep Intervall dt in timesteps
/// \param[in] EndTime End time, which is already scaled: TimeStep * NumberOfSteps + StartTime
/// \param[in] NumThreads Number of parallelized loops to improve temporal response
///
/// \returns Number that indicates if run was successful
///          0 = success
///          1 = ScenarioID not found
///          moe returnvalues to be defined
/// \note The unit of the time is in TimeSteps (according to Commonroad_Definition)
uint8_t Spot::triggerOccupancyPrediction(const int &ScenarioID, const float &StartTime, const float &TimeStep,
                                         const float &EndTime, const int &NumThreads)
{
    for (int i = 0; i < Spot::ScenarioList.size(); i++)
    {
        if (std::get<0>(Spot::ScenarioList.at(i)) == ScenarioID)
        {
            std::cout << "Do predicition for scenario: " << ScenarioID << std::endl; // only for debugging
            uint8_t returnvalue =
                std::get<1>(Spot::ScenarioList.at(i))->doOccupancyPrediction(StartTime, TimeStep, EndTime, NumThreads);
            return returnvalue;
        }
    }
    std::cout << "Scenario with ID" << ScenarioID << " not found" << std::endl; // only for debugging
    return 1;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Writes a scenario to XML
/// \param[in] Id = Unique scenario-ID
/// \param[in] FileName = Name of the file the scenario should be stored to
/// \returns 0 = success
///          1 = Scenario not found
uint8_t Spot::writeScenarioToXML(const int &Id, const std::string &FileName)
{
    std::cout << "writeScenarioToXML called with id " << Id << std::endl;
    for (auto &i : Spot::ScenarioList)
    {
        if (std::get<0>(i) == Id)
        {

            /*      std::vector<std::shared_ptr<vehicularLanelet>> LaneletPtrs =
                      std::get<1>(i)->getVehicularLaneletList();

                  std::vector<vehicularLanelet> Lanelets{};
                  for (auto &Lanelet : LaneletPtrs) {
                    Lanelets.push_back(*Lanelet);
                  }
                  */
            std::cout << "Writing scenario to XML" << std::endl;
            std::get<1>(i)->writeToXML(FileName);
            return 0;
        }
    }
    return 1;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Get occupancy predicitons from a selected scenario
///
///  If the given Id exists as a scenario, the call is forwarded to it.
///
/// \param[in] ScenarioID An existing scenario Id
/// \returns std::vector, that contains tuples of ObstacleIds and their occupancies as occTypes
///          (sorted by lanes and timesteps)
std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>>
Spot::getOccupcancyList(const int &ScenarioID) const
{
    for (auto &i : Spot::ScenarioList)
    {
        if (std::get<0>(i) == ScenarioID)
        {
            return std::get<1>(i)->getOccupcancyMatrices();
        }
    }
    std::cout << "Scenario with ID" << ScenarioID << " not found" << std::endl; // only for debugging
    return {};                                                                  // Return empty list
}