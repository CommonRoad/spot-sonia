//######################################################################################################################
//DESCRIPTION: Implementation of the interface functions defined in "PythonInterface.h"
//######################################################################################################################

#include "PythonInterface.h"

// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called from the Python-interface to create a new scenario
///
///     fghjk
///
/// \param[in] ScenarioID
/// \param[in] py_lanelets
/// \returns
/// \note Variables with python specific types contain a "py_" prefix
uint8_t py_registerScenario(py::int_& ScenarioID, py::list& py_lanelets){
    std::cout << "Scenario-ID " << ScenarioID << std::endl;

    //iterate over items in list
    std::cout << "Number of lanelets: " << py_lanelets.size() << std::endl;

    //todo With addition of pedestrianLanelets later on:
    //todo Clarify whether this should be a vector regular Lanlet pointers or if both types are seperated
    //todo This has implications on e.g. addPredecessor (currently only available in derived class VehicularLanelet
    std::vector <std::shared_ptr<vehicularLanelet> > tempLaneletContainer; //temporary pointer which stores translated lanelets
    tempLaneletContainer.clear();
    tempLaneletContainer.reserve(py_lanelets.size()); //Already know the size --> Faster memory allocation

    //------------------------------- Creating lanelets  -------------------------------
    for (py::handle py_SingleLanelet : py_lanelets)
    {
        std::cout << py_SingleLanelet << std::endl;
        std::cout << py_SingleLanelet.get_type() << std::endl;
        //how to tell vehicular and pedestrian lanelets apart (later on if implemented in commonroad)
        std::cout << py_SingleLanelet.get_type().attr("__name__").cast<std::string>() << std::endl;

        //-----------------------------------------------------------
        double speed_lim = py::cast<float>(py_SingleLanelet.attr("speed_limit"));
        std::cout << "Speed_limit: " << speed_lim << std::endl;

        //-----------------------------------------------------------
        size_t id = py::cast<size_t>(py_SingleLanelet.attr("lanelet_id"));
        std::cout << "ID: " << id << std::endl;

        //-----------------------------------------------------------
        //py_left_vertices is a numpy array with two dimensions
        //Possible alternative (needs numpy.h
        //py::array_t<double> py_left_vertices2 = py::getattr(item, "left_vertices");
        py::object py_left_vertices = py_SingleLanelet.attr("left_vertices");

        std::vector<vertice> left_vertices;
        for (auto &el : py_left_vertices)
        {
            vertice temp_vert;
            int i = 0;
            for (auto &el2 : el) {
                //not possible to loop over struct --> use i as counter to differentiate
                if (i == 0) {
                    temp_vert.x = el2.cast<double>();
                } else {
                    temp_vert.y = el2.cast<double>();
                }
                i++;
            }
            left_vertices.emplace_back(std::move(temp_vert));
        }

        //-----------------------------------------------------------
        py::object py_right_vertices = py_SingleLanelet.attr("right_vertices");

        std::vector<vertice>right_vertices;
        for (auto &el : py_right_vertices)
        {
            vertice temp_vert;
            int i = 0;
            for (auto &el2 : el) {
                //not possible to loop over struct --> use i as counter to differentiate
                if (i == 0) {
                    temp_vert.x = el2.cast<double>();
                } else {
                    temp_vert.y = el2.cast<double>();
                }
                i++;
            }
            right_vertices.emplace_back(std::move(temp_vert));
        }


        //-----------------------------------------------------------
        py::object py_center_vertices = py_SingleLanelet.attr("center_vertices");

        std::vector<vertice> center_vertices;
        for (auto &el : py_center_vertices)
        {
            vertice temp_vert;
            int i = 0;
            for (auto &el2 : el) {
                //not possible to loop over struct --> use i as counter to differentiate
                if (i == 0) {
                    temp_vert.x = el2.cast<double>();
                } else {
                    temp_vert.y = el2.cast<double>();
                }
                i++;
            }
            center_vertices.emplace_back(std::move(temp_vert));
        }

        //-----------------------------------------------------------
        //Assign the information to a lanelet instance
        //For now it is assumed, that the lanelet is vehicularlanelet
        //(Like in the old interface)
        //Later: Compare what distinguishes the lanelets and create right instance
        //Specific lanelet can both be assigned to general pointer (polymorphism)
        std::shared_ptr<vehicularLanelet> tempLanelet =  std::make_shared<vehicularLanelet>();
        //make_shared is faster than (new vehicularLanelet());
        tempLanelet->setId(id);
        tempLanelet->setSpeedLimit(speed_lim);
        tempLanelet->moveLeftBorder(std::move(left_vertices));
        tempLanelet->moveRightBorder(std::move(right_vertices));
        tempLanelet->moveCenterVertices(std::move(center_vertices));
        tempLanelet->constructOuterPolygon();

        //Change to lanelet/vehicularlanelet class: double references to allow std::move (avoid copying)
        //std::cout << "How often ist lanelet pointer used: " << tempLanelet.use_count() << std::endl;
        tempLaneletContainer.emplace_back(tempLanelet);

    }


    //Second loop through lanelets to set pointers correctly
    //Todo: Check if this can be done more efficiently (don't loop two times through lanelets, Use std::map?)
    int IndexPointer = 0;
    for (py::handle py_SingleLanelet : py_lanelets)
    {
        std::cout << std::endl << std::endl;
        std::cout << "Vehicular attributes" << std::endl;
        //-----------------------------------------------------------
        //All predecessors
        py::object py_predecessors = py_SingleLanelet.attr("predecessor");
        std::cout << "Predecessors" << std::endl;
        py::print(py_predecessors);
        for (py::handle py_item : py_predecessors)
        {
            //One lanelet can have multiple predecessors
            for(auto it = tempLaneletContainer.begin();
            it != tempLaneletContainer.end(); ++it)
            {
                //Search specified predecessor id and store its pointer
                if ((*it)->getId() == py_item.cast<size_t>())
                {
                    //std::cout << "Found one:" << (*it)->getId() << std::endl;
                    tempLaneletContainer.at(IndexPointer)->addPredecessor((*it).get());
                    //todo now the smart pointer is converted to a raw one: Wait for answer how to handle this
                    break; //Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        //All Successors
        py::object py_successors = py_SingleLanelet.attr("successor");
        std::cout << "Successors" << std::endl;
        py::print(py_successors);
        for (py::handle py_item : py_successors)
        {
            //One lanelet can have multiple sucessors
            //for(std::size_t i=0; i<tempLaneletContainer.size(); ++i)
            for(auto it = tempLaneletContainer.begin();
                it != tempLaneletContainer.end(); ++it)
            {
                //Search specified successor id and store its pointer
                if ((*it)->getId() == py_item.cast<size_t>())
                {
                    //std::cout << "Found one:" << (*it)->getId() << std::endl;
                    tempLaneletContainer.at(IndexPointer)->addSuccessor((*it).get());
                    //todo now the smart pointer is converted to a raw one: Wait for answer how to handle this
                    break; //Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        //Adjacent left
        py::object py_AdjLeft = py_SingleLanelet.attr("adj_left");
        std::cout << "Adjacent left" << std::endl;
        py::print(py_AdjLeft);
        py::print(py_SingleLanelet.attr("adj_left_same_direction"));
        if (py_AdjLeft.get_type().attr("__name__").cast<std::string>()  == "int")
        {
            //One adjacent lanelet on the left (if not the type is "NoneType" not "int")
            for(auto it = tempLaneletContainer.begin();
                it != tempLaneletContainer.end(); ++it)
            {
                //Search specified predecessor id and store its pointer
                if ((*it)->getId() == py_AdjLeft.cast<size_t>())
                {
                    //Found lanelet which is adjacent left
                    //std::cout << "Found one:" << (*it)->getId() << std::endl;
                    //Same or opposite direction:
                    py::object py_AdjLeftSameDir = py_SingleLanelet.attr("adj_left_same_direction");
                    if (py_AdjLeftSameDir.cast<bool>())
                    {
                        //Same direction
                        tempLaneletContainer.at(IndexPointer)->setLeftAdjacent((*it).get(), "same");
                        //todo now the smart pointer is converted to a raw one: Wait for answer how to handle this
                    }
                    else
                    {
                        //opposite direction
                        tempLaneletContainer.at(IndexPointer)->setLeftAdjacent((*it).get(), "opposite");
                        //todo now the smart pointer is converted to a raw one: Wait for answer how to handle this
                    }
                    break; //Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        //Adjacent right
        py::object py_AdjRight = py_SingleLanelet.attr("adj_right");
        std::cout << "Adjacent right" << std::endl;
        py::print(py_AdjRight);
        py::print(py_SingleLanelet.attr("adj_right_same_direction"));
        if (py_AdjRight.get_type().attr("__name__").cast<std::string>()  == "int")
        {
            //One adjacent lanelet on the right (if not the type is "NoneType" not "int")
            for(auto it = tempLaneletContainer.begin();
                it != tempLaneletContainer.end(); ++it)
            {
                //Search specified predecessor id and store its pointer
                if ((*it)->getId() == py_AdjRight.cast<size_t>())
                {
                    //Found lanelet which is adjacent left
                    //std::cout << "Found one:" << (*it)->getId() << std::endl;
                    //Same or opposite direction:
                    py::object py_AdjRightSameDir = py_SingleLanelet.attr("adj_right_same_direction");
                    if (py_AdjRightSameDir.cast<bool>())
                    {
                        //Same direction
                        //std::cout << "sameDir" << std::endl;
                        tempLaneletContainer.at(IndexPointer)->setRightAdjacent((*it).get(), "same");
                        //todo now the smart pointer is converted to a raw one: Wait for answer how to handle this
                    }
                    else
                    {
                        //opposite direction
                        //std::cout << "oppositeDir" << std::endl;
                        tempLaneletContainer.at(IndexPointer)->setRightAdjacent((*it).get(), "opposite");
                        //todo now the smart pointer is converted to a raw one: Wait for answer how to handle this
                    }
                    break; //Id's are unique
                }
            }
        }
        IndexPointer++;
    }

    //------------------------------- Lane creation  -------------------------------
    //Call of createLanesFromLanelets, which is located in lane_operations
    //void createLanesFromLanelets(std::vector <lane>* lanes, std::vector <vehicularLanelet>* vehicularLanelets)

    //todo The current structure does a lot of copies and is not that easy to understand: Called from pyModule with a struct of lane and lanelets
    // 1. Usage of roadNetwork struct and copying of lanelets
    // struct roadNetwork {
    //    std::vector <vehicularLanelet> lanelets;
    //    std::vector <lane> lanes;
    // };
    // 2. Uses createLanesFromLanelets where the lanes are stored inside the struct (uses pointer to vector of lanes)
    //  Normally it should be sufficient to do the creation of the lanes inside the Scenario class (and move all subfunctions also there)
    // Or are there use- cases, that would create a need for this kind of structure


    //------------------------------- Obstacles  -------------------------------


    //



    //------------------------------- Create scenario instance -------------------------------
    //set tempLaneletContainer

    //------------------------------- Add scenario to Spot  -------------------------------
    //Create Scenario
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->registerScenario(py::cast<int>(ScenarioID), std::move(tempLaneletContainer));

}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to create an instance of the class.
/// \note Calling the constructor publicly is not allowed. The constructor
/// is private and is only called by this Instance function.
uint8_t py_updateScenario() {
    return 0;
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to create an instance of the class.
/// \note Calling the constructor publicly is not allowed. The constructor
/// is private and is only called by this Instance function.
uint8_t py_doOccupancyPrediction() {
    return 0;
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to create an instance of the class.
/// \note Calling the constructor publicly is not allowed. The constructor
/// is private and is only called by this Instance function.
uint8_t py_removeScenario(py::int_& ScenarioID) {
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->removeScenario(py::cast<int>(ScenarioID));
}
