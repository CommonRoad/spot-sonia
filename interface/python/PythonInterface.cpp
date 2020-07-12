//######################################################################################################################
// DESCRIPTION: Implementation of the interface functions defined in "PythonInterface.h"
//######################################################################################################################

#include "PythonInterface.h"
#include "../../src/world/Journal.h"
#include "TranslatePythonTypes.h"
#include <cmath>

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called from the Python-interface to set debug mode to store and display log messages
///
///     Create a new scenarios (multiple ones can be hold by SPOT at the same time
///     A new instance of the class defined in \ref Scenario.h is build.
///     Needs information for Lanelets, Obstacles and egoVehicle
///
///
/// \param[in] Boolean variable to set debug mode to false or true
///
uint8_t py_setLoggingMode(py::int_ flag) {
    if (flag == 1) {
        Journal::getJournal()->setLoggingMode(true);
    } else {
        Journal::getJournal()->setLoggingMode(false);
    }
    return 0;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called from the Python-interface to create a new scenario
///
///     Create a new scenarios (multiple ones can be hold by SPOT at the same time
///     A new instance of the class defined in \ref Scenario.h is build.
///     Needs information for Lanelets, Obstacles and egoVehicle
///
///     Exemplary usage:
///  \code{.py}
///     scenario, planning_problem_set = CommonRoadFileReader(scenario_path + scenario_name + '.xml').open()
///     planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
///     lanelets = scenario.lanelet_network.lanelets
///     dynamicObstacles = scenario.dynamic_obstacles
///     planning_list = [planning_problem]
///
///     result = registerScenario(1, lanelets, dynamicObstacles, planning_list)
/// \endcode
///
/// \param[in] ScenarioID Unique Id for differentiation between different Scenarios
/// \param[in] py_lanelets Python-List of instances of the Commonroad class "Lanelet"
/// \param[in] py_dynamicObstacles Python-List of instances of the Commonroad class "DynamicObstacle"
/// \param[in] py_planningProblem One instance of the Commonroad class "PlanningProblem" wrapped in a python-list
/// \param[in] py_fieldOfView <b>[optional argument]</b> polygon as np.array (n x 2) describing the field of view of the
/// ego vehicle
///
/// \returns Integer that indicates if function terminated successfully
/// \note Variables with python specific types contain a "py_" prefix
uint8_t py_registerScenario(py::int_ &ScenarioID, py::handle &py_laneletNetwork, py::list &py_dynamicObstacles,
                            py::list &py_planningProblem, py::array_t<double> &py_fieldOfView) {
    // todo Possible to give parameters as const? (as c++ shouldn't change the python side)

    // todo With addition of pedestrianLanelets later on:
    // todo Clarify whether this should be a vector regular Lanelet pointers or if both types are seperated
    // todo This has implications on e.g. addPredecessor (currently only available in derived class VehicularLanelet)
    //------------------------------- Creating lanelets  -------------------------------
    // how to tell vehicular and pedestrian lanelets apart (later on if implemented in commonroad)
    // py_SingleLanelet.get_type().attr("__name__").cast<std::string>()

    // temporary pointer which stores translated lanelets
    std::vector<std::shared_ptr<vehicularLanelet>> tempLaneletContainer;
    tempLaneletContainer.clear();
	const py::list &py_lanelets = py_laneletNetwork.attr("lanelets").cast<py::list>();
    tempLaneletContainer.reserve(py_lanelets.size()); // Already know the size --> Faster memory allocation
    // tempLaneletContainer will be filled with the converted lanelets from the python list
    TranslatePythonTypes::convertLanelets(py_lanelets, tempLaneletContainer); // outsourced function

    //------------------------------- Lane creation  -------------------------------
    // Lanes are now created when constructing the scenario from transfered lanelets (by private member function)

    //------------------------------- Dynamic obstacles  -------------------------------
    // temporary pointer which stores translated dynamic obstacles
    std::vector<std::shared_ptr<obstacle>> tempObstacleContainer{};
    uint8_t ObstacleConversionFlag = TranslatePythonTypes::convertObstacles(py_dynamicObstacles, tempObstacleContainer);
    if (ObstacleConversionFlag) {
        // Todo One undefined obstacle parameter brings the program to a stop --> Check if this is desired
        // Otherwise only give an error and proceed with next obstacle (or set default values)
        std::cout << "Error during obstacleConversion" << std::endl;
        return ObstacleConversionFlag; // error during conversion of obstacles
    }

    //------------------------------- Static obstacles  -------------------------------
    // Would be a new parameter given to function
    // Creates only staticObstacles and pushes them to tempObstacleContainer (obstacle = parentClass)
    // Todo give static obstacles through interface

    //------------------------------- Set ego vehicle -------------------------------
    // Define the egoVehicle (this is currently defined as special kind of obstacle)
    std::shared_ptr<EgoVehicle> tempEgo = std::make_shared<EgoVehicle>();
    TranslatePythonTypes::convertEgoVehicle(py_planningProblem, tempEgo); // outsourced function

    //------------------------------- Field of view -------------------------------
    std::shared_ptr<std::vector<vertice>> tmpFieldOfView;

    if (py_fieldOfView && py_fieldOfView.size() > 0) {
        // Copy np.ndarray based on https://stackoverflow.com/questions/49582252/pybind-numpy-access-2d-nd-arrays
        auto py_buffer = py_fieldOfView.request(); // request() accesses numpy header of type py::buffer_info
        if (py_buffer.shape[0] < 3 || py_buffer.shape[1] != 2) {
            throw std::invalid_argument(
                "Dimensions of py_fieldOfView are incompatible. Expected n x 2 with n >= 3, but received " +
                std::to_string(py_buffer.shape[0]) + " x " + std::to_string(py_buffer.shape[1]));
        }
        std::vector<vertice> VectorFieldOfView;
        double *py_verticeList = (double *)py_buffer.ptr;
        for (ssize_t idx = 0; idx < py_buffer.shape[0]; idx++) {
            VectorFieldOfView.emplace_back(vertice{py_verticeList[idx * 2], py_verticeList[idx * 2 + 1]});
        }
        tmpFieldOfView = std::make_shared<std::vector<vertice>>(VectorFieldOfView);
        std::cout << "Successfully converted field of view from Python" << std::endl;
    }

    //------------------------------- Add scenario to Spot  -------------------------------
    // Create Scenario --> Move containers to scenario instance
    Spot *SpotInterface = Spot::getInstance();
    return SpotInterface->registerScenario(py::cast<int>(ScenarioID), std::move(tempLaneletContainer),
                                           std::move(tempObstacleContainer), std::move(tempEgo),
                                           std::move(tmpFieldOfView));
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called from the Python-interface to create a new scenario
///
/// \overload
uint8_t py_registerScenario(py::int_ &ScenarioID, py::handle &py_laneletNetwork, py::list &py_dynamicObstacles,
                            py::list &py_planningProblem) {
    // create dummy and call overlaoded py_registerScenario (default argument did not work with bindings)
    auto dummy_py_fieldOfView = py::array_t<double>();
    return py_registerScenario(ScenarioID, py_laneletNetwork, py_dynamicObstacles, py_planningProblem, dummy_py_fieldOfView);
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function triggers an update of specified parameters for an existing scenario
///
/// A dictionary, that either adds/changes/deletes lanelets, obstacles and the egoVehicle
/// This function is thus regularly called over time
///
/// \warning This function is currently not implemented yet
uint8_t py_updateScenario() {
    // Todo Identify what kind information has to be updated and define approach
    // Probably do it similarly with dictionary as py_updateProperties
    // BUT: Handling will probably be a little different
    return 0;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function writes the scenario to XML.
///
/// All relevant information is stored: Lanelets, egoVehicle, Obstacles and Occupancies (if predicted)
///
/// \param[in] ScenarioID
/// \param[in] FileName
uint8_t py_writeScenarioToXML(py::int_ &ScenarioID, py::str &FileName) {
    Spot *SpotInterface = Spot::getInstance();
    return SpotInterface->writeScenarioToXML(py::cast<int>(ScenarioID), py::cast<std::string>(FileName));
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to do the occupancy prediction
///
///  The information from a previously defined scenario is used predict the occupancies for the given time intervall
///  Note, that the information has to be given and updated by the other interface functions before
///  This can be done in parallel with the usage of multiple threads
///
/// \param[in] ScenarioID An existing scenario Id
/// \param[in] StartTime Start time for which the occupancies shall be predicted
/// \param[in] TimeStep Intervall dt in timesteps
/// \param[in] EndTime End time, which is already scaled: TimeStep * NumberOfSteps + StartTime
/// \param[in] NumThreads Number of parallelized loops to improve temporal response
///
/// \param[out] Python-List, that contains the predicted occupancies
///             Elements in list:
///              - ObstacleId
///              - py_list (length = Number of specified timesteps):
///                 - py_list containing velocity information about the lanes, which are part of the prediction
///                 - py_list containing all the vertices of the occupancy at the certain timesteps for obstacle
///
/// \note The unit of the time is in TimeSteps (according to Commonroad_Definition)
py::list py_doOccupancyPrediction(py::int_ &ScenarioID, py::float_ &StartTime, py::float_ &TimeStep,
                                  py::float_ &EndTime, py::int_ &NumThreads) {
    py::list pyPredictionList{}; // empty list, which will later be returned to caller
    Spot *SpotInterface = Spot::getInstance();

    uint8_t returnValue;
    // Trigger the occupancy predicition (information is stored inside a "Occupancy matrix" for each obstacle
    returnValue = SpotInterface->triggerOccupancyPrediction(ScenarioID, StartTime, TimeStep, EndTime, NumThreads);

    if (returnValue != 0) {
        std::cout << "Error during Occupancy prediction "
                  << std::endl; // todo meaningful error handling (give back more information)
        py::list pyError;
        pyError.append(1);
        return py::cast<py::list>(pyError); // Todo change number to meaningful number (numerate some errors
    }

    // Get occupancy prediction results
    // getOccupancyList gathers the different predictions from the single obstacles in one container
    std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>> OccupancyList(
        SpotInterface->getOccupancyList(ScenarioID));
    if (OccupancyList.empty()) {
        // ID was not found
        return pyPredictionList; // Return empty list
    }

    // Go through all obstacles in the list
    for (auto &OccForObstacle : OccupancyList) {
        py::list pyOccupancyObstacle{};  // Occupancy information of one obstacle (pyOccupanciesAllTime + Obstacle Id)
        py::list pyOccupanciesAllTime{}; // Occupancy predicition information of one obstacle over all timesteps
        // For each obstacle: Occupancies for multiple timesteps
        for (auto &OccAtTimeStep : *(std::get<1>(OccForObstacle))) {
            // Each occupancy for each obstacle is done for one timestep: Go through timesteps
            py::list pyOccupanciesEachTimestep{}; // List that contains: VerticeList and VelocityList
            py::list pyListObstacleVertices;      // Gather the vertices from the different lanes
            py::list pyVelocitiesAllLanes;        // Gather the velocity information from all different lanes
            for (auto &OccAtLane : OccAtTimeStep) // Get different occTypes
            {
                // Each occupancy is seperated lane-wise: go through all lanes inside hee
                py::list pyVelocityOneLane{};
                // OccAtLane is of type "occTypes": Each occType contains vector with lane-pointers
                // and vector with polygon_type (boost object --> Can be used to obtain vertices of occupancies)

                //-------------------------------------------------------------------
                if (OccAtLane.forLane.empty()) {
                    // std::vector<lane*> is empty --> Set lane_id = 0
                    pyVelocityOneLane.append(0); // ID = 0
                } else {
                    pyVelocityOneLane.append(OccAtLane.forLane[0]->getId()); // ID = first Lane in vector
                    // Todo Discussed: instead of lane ids give list of lanelet ids back (Commonroad has no notion
                    // of lanes
                }
                pyVelocityOneLane.append(OccAtLane.minVelo);
                pyVelocityOneLane.append(OccAtLane.maxVelo);
                pyVelocitiesAllLanes.append(pyVelocityOneLane);

                //-------------------------------------------------------------------
                // Convert the vector of boost::polygon_types to a list of of vertices
                // Go through the vector of polygon_tpyes (member of occTypes)
                for (size_t i = 0; i < OccAtLane.vertices.size(); i++) {
                    polygon_type poly = OccAtLane.vertices[i]; // temporarily store one polygon_type
                    for (size_t m = 0; m < poly.outer().size(); m++) {
                        // OccAtLane.vertices is a boost object "polygon_type"
                        py::list pyListVertices;
                        pyListVertices.append(poly.outer()[m].x());
                        pyListVertices.append(poly.outer()[m].y());
                        pyListObstacleVertices.append(pyListVertices);
                    }
                }
            }

            //-------------------------------------------------------------------
            // Add information from each timeStep to list (over all different lanes)
            pyOccupanciesEachTimestep.append(pyVelocitiesAllLanes);
            pyOccupanciesEachTimestep.append(pyListObstacleVertices);
            pyOccupanciesAllTime.append(pyOccupanciesEachTimestep);
        }
        //-------------------------------------------------------------------
        // Add information from reviewed obstacle
        pyOccupancyObstacle.append(std::get<0>(OccForObstacle)); // Set Id of the obstacle
        pyOccupancyObstacle.append(pyOccupanciesAllTime);
        pyPredictionList.append(pyOccupancyObstacle);
    }

    return pyPredictionList;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to remove the specified scenario
///
/// All occupied memory space is freed upon scenario deletion
///
/// \note In a later version it will be possible to copy scenarios: the containers of the scenarios only remove
/// their shared pointers (reducing index by one). Thus other scenarios will be able to hold the same information,
/// which is only deleted by the last holder
///
/// \param ScenarioID Has to be an existing ID
/// \return Indicator if removal was successful
uint8_t py_removeScenario(py::int_ &ScenarioID) {
    Spot *SpotInterface = Spot::getInstance();
    return SpotInterface->removeScenario(py::cast<int>(ScenarioID));
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Updates scenario properties according to Update dictionary
///
///     Compared to py_updateScenario: This function updates only parameters (doesn't add whole lanelets,...)
///     See \link Spot.cpp::updateProperties Spot::updateProperties \endlink
///
/// \param ScenarioID Has to be an existing ID
/// \param UpdateParams Dictionary of attributes to update
/// \return Indicator if removal was successful
uint8_t py_updateProperties(
    py::int_ &ScenarioID,
    std::map<std::string, std::map<size_t, std::map<std::string, std::variant<bool, float>>>> UpdateParams) {
    Spot *SpotInterface = Spot::getInstance();
    return SpotInterface->updateProperties(ScenarioID, UpdateParams);
}
