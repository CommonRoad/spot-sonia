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
uint8_t py_registerScenario(py::int_& ScenarioID, py::list& py_lanelets){
    std::cout << "Scenario-ID " << ScenarioID << std::endl;

    //iterate over items in list
    std::cout << "Number of lanelets: " << py_lanelets.size() << std::endl;

    std::vector <std::shared_ptr<lanelet> > tempLaneletContainer; //temporary pointer which stores translated lanelets
    tempLaneletContainer.clear();
    //------------------------------- Creating lanelets  -------------------------------
    for (py::handle item : py_lanelets) {
        std::cout << item << std::endl;
        std::cout << item.get_type() << std::endl;

        //-----------------------------------------------------------
        double speed_lim = py::cast<float>(item.attr("speed_limit"));
        std::cout << "Speed_limit: " << speed_lim << std::endl;

        //-----------------------------------------------------------
        size_t id = py::cast<int>(item.attr("lanelet_id"));
        std::cout << "ID: " << id << std::endl;

        //-----------------------------------------------------------
        //py_left_vertices is a numpy array with two dimensions
        //Possible alternative (needs numpy.h
        //py::array_t<double> py_left_vertices2 = py::getattr(item, "left_vertices");
        py::object py_left_vertices = item.attr("left_vertices");

        std::vector<vertice> left_vertices;
        for (auto &el : py_left_vertices) {     //for (auto& el : py_left_vertices)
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
        py::object py_right_vertices = item.attr("right_vertices");

        std::vector<vertice>right_vertices;
        for (auto &el : py_right_vertices) {     //for (auto& el : py_left_vertices)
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
        py::object py_center_vertices = item.attr("center_vertices");

        std::vector<vertice> center_vertices;
        for (auto &el : py_center_vertices) {     //for (auto& el : py_left_vertices)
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
        std::shared_ptr<vehicularLanelet> tempLanelet (new vehicularLanelet()); //could also be lanelet pointer (base class pointer) later on
        tempLanelet->setId(id);
        tempLanelet->setSpeedLimit(speed_lim);
        tempLanelet->moveLeftBorder(std::move(left_vertices));
        tempLanelet->moveRightBorder(std::move(right_vertices));

        std::cout << "Before move: Empty = " << center_vertices.empty() << std::endl;
        tempLanelet->moveCenterVertices(std::move(center_vertices));
        std::cout << "After move: Empty = " << center_vertices.empty() << std::endl;

        //Do this for all information
        //Change to lanelet/vehicularlanelet class: double references to allow std::move (avoid copying)
        tempLaneletContainer.emplace_back(tempLanelet);
    }

    //Second loop through lanelets to set pointers correctly
    /*for (py::handle item : py_lanelets) {
        //-----------------------------------------------------------
        // STOPPED HERE
        //-----------------------------------------------------------

        //-----------------------------------------------------------
        std::cout << "Open attributes" << std::endl;
        py::print(item.attr("predecessor"));
        std::cout << "Converted: " << py::str(item.attr("predecessor").get_type()).cast<std::string>() << std::endl;
        if (item.attr("predecessor").get_type().attr("__name__").cast<std::string>()  == "list")
        {
            std::cout << "Found list type" << std::endl;
        }

        //(py::str(item.attr("predecessor").get_type().attr("__name__")) == 'list'))
        std::cout << "Fancy" << std::endl;
        py::print(item.attr("predecessor").get_type().attr("__name__"));
        std::cout << item.attr("predecessor").get_type().attr("__name__").cast<std::string>() << std::endl;

        py::print(item.attr("successor"));
        py::print(item.attr("adj_left"));
        if (item.attr("adj_left").get_type().attr("__name__").cast<std::string>()  == "int")
        {
            std::cout << "Found Int type" << std::endl;
        }
        else if (item.attr("adj_left").get_type().attr("__name__").cast<std::string>()  == "NoneType")
        {
            std::cout << "Found NoneType" << std::endl;
        }
        else{
            std::cout << "Couldn't match type" << std::endl;
        }

        //int test = py::cast<int>(item.attr("adj_left") );
        //std::cout << test << std::endl;
        //std::string test2 = py::cast<std::string>(item.attr("adj_left") );
        //std::cout << test2 << std::endl;
        //if (test2 == "None"){
        //    std::cout << "NONE" << std::endl;
        //}

        py::print(item.attr("adj_left_same_direction"));
        py::print(item.attr("adj_left_same_direction").get_type());
        py::print(item.attr("adj_right"));
        py::print(item.attr("adj_right_same_direction"));
    }
    */

    //------------------------------- Obstacles  -------------------------------


    //



    //------------------------------- Create scenario instance -------------------------------
    //set tempLaneletContainer


    //------------------------------- Add scenario to Spot  -------------------------------
    //Create Scenario
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->registerScenario(py::cast<int>(ScenarioID));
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
