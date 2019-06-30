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
uint8_t py_registerScenario(py::int_& ScenarioID, py::list& py_lanelets, py::list& py_dynamicObstacles, py::list& py_planningProblem)
{
    std::cout << "Scenario-ID " << ScenarioID << std::endl;

    //iterate over items in list
    std::cout << "Number of given lanelets: " << py_lanelets.size() << std::endl;

    //todo With addition of pedestrianLanelets later on:
    //todo Clarify whether this should be a vector regular Lanlet pointers or if both types are seperated
    //todo This has implications on e.g. addPredecessor (currently only available in derived class VehicularLanelet
    std::vector <std::shared_ptr<vehicularLanelet> > tempLaneletContainer; //temporary pointer which stores translated lanelets
    tempLaneletContainer.clear();
    tempLaneletContainer.reserve(py_lanelets.size()); //Already know the size --> Faster memory allocation

    //------------------------------- Creating lanelets  -------------------------------
    for (py::handle py_SingleLanelet : py_lanelets)
    {
        //how to tell vehicular and pedestrian lanelets apart (later on if implemented in commonroad)
        //py_SingleLanelet.get_type().attr("__name__").cast<std::string>()

        //-----------------------------------------------------------
        double speed_lim = py::cast<float>(py_SingleLanelet.attr("speed_limit"));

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
        //-----------------------------------------------------------
        //All predecessors
        py::object py_predecessors = py_SingleLanelet.attr("predecessor");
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
                    tempLaneletContainer.at(IndexPointer)->addPredecessor((*it).get()); //give raw pointer (no ownership only access)
                    break; //Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        //All Successors
        py::object py_successors = py_SingleLanelet.attr("successor");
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
                    tempLaneletContainer.at(IndexPointer)->addSuccessor((*it).get());  //give raw pointer (no ownership only access)
                    break; //Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        //Adjacent left
        py::object py_AdjLeft = py_SingleLanelet.attr("adj_left");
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
                        tempLaneletContainer.at(IndexPointer)->setLeftAdjacent((*it).get(), "same");  //give raw pointer (no ownership only access)
                    }
                    else
                    {
                        //opposite direction
                        tempLaneletContainer.at(IndexPointer)->setLeftAdjacent((*it).get(), "opposite");  //give raw pointer (no ownership only access)
                    }
                    break; //Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        //Adjacent right
        py::object py_AdjRight = py_SingleLanelet.attr("adj_right");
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
                        tempLaneletContainer.at(IndexPointer)->setRightAdjacent((*it).get(), "same");  //give raw pointer (no ownership only access)
                    }
                    else
                    {
                        //opposite direction
                        //std::cout << "oppositeDir" << std::endl;
                        tempLaneletContainer.at(IndexPointer)->setRightAdjacent((*it).get(), "opposite");  //give raw pointer (no ownership only access)
                    }
                    break; //Id's are unique
                }
            }
        }
        IndexPointer++;
    }

    //------------------------------- Lane creation  -------------------------------
    // Lanes are created when constructing the scenario from transfered lanelets (by private member function)


    //------------------------------- Dynamic obstacles  -------------------------------
    std::vector <std::shared_ptr<dynamicObstacle> > tempDynObstacleContainer; //temporary pointer which stores translated dynamic obstacles
    for (py::handle py_singleObstacle : py_dynamicObstacles)
    {
        //-----------------------------------------------------------
        //Differentiate the different types of dynamic obstacles
        //todo For now only small adaptions on previous functionality --> To clarify: Which types of obstacles should be handled
        //todo (Commonroad differentiates a lot of different types): Currently only CAR, PEDESTRIAN and BICYCLE obstacles
        //todo Additionally clarify how they should be handled on C++-side (currently only create "vehicle" for a car
        //todo (Why even need different subclasses, if not used (what is intuition?))
        py::object py_ObstacleType = py_singleObstacle.attr("obstacle_type");
        std::shared_ptr<dynamicObstacle> tempObstacle(nullptr); //Empty pointer (specific object gets assigned depending on obstacle type)
        if (py_ObstacleType.is(py_ObstacleType.attr("CAR")))
        {
            tempObstacle = std::make_shared<vehicle>();
            std::cout << "Found a car" << std::endl;
        }
        else if (py_ObstacleType.is(py_ObstacleType.attr("BICYCLE")))
        {
            tempObstacle =  std::make_shared<vehicle>(); //Old implmentation used "Bicycle" but to make it uniform vehicle is used here
            std::cout << "Found a bicycle" << std::endl;
        }
        else if (py_ObstacleType.is(py_ObstacleType.attr("PEDESTRIAN")))
        {
            tempObstacle =  std::make_shared<pedestrian>();
            std::cout << "Found a pedestrian" << std::endl;
        }
        else
        {
            std::cout << "Unknown obstacle type (only Cars, Bicycles and pedestrians supported for now" << std::endl;
            return 1; //Don't know obstacle type
        }

        //-----------------------------------------------------------
        //Generate values which are handled the same for all obstacle types
        //Note: Specific assignments have to be added into if-structure above
        size_t temp_ID = py::cast<size_t>(py_singleObstacle.attr("obstacle_id"));
        tempObstacle->setId(temp_ID);

        //-----------------------------------------------------------
        //Get position: Different handling if position is uncertain (than instead of x,y value, we have a shape
        double xPos=0, yPos=0;
        double UncertaintyAllDim=0, UncertaintyLength=0, UncertaintyWidth=0;
        std::string temp_Uncertainty = py_singleObstacle.attr("initial_state").attr("position").get_type().attr("__name__").cast<std::string>();
        if (temp_Uncertainty == "ndarray")
        {
            //No uncertainty
            int i = 0;
            for (auto &elements : py_singleObstacle.attr("initial_state").attr("position"))
            {
                if (i == 0) {
                    xPos = elements.cast<double>();
                } else {
                    yPos = elements.cast<double>();
                }
                i++;
            }
        }
        else if (temp_Uncertainty == "Rectangle")
        {
            //Uncertainty is given with shape of rectangle
            int i = 0;
            for (auto &elements : py_singleObstacle.attr("initial_state").attr("position").attr("center"))
            {
                if (i == 0) {
                    xPos = elements.cast<double>();
                } else {
                    yPos = elements.cast<double>();
                }
                i++;
            }
            UncertaintyLength = py_singleObstacle.attr("initial_state").attr("position").attr("length").cast<double>();
            UncertaintyWidth = py_singleObstacle.attr("initial_state").attr("position").attr("width").cast<double>();
            //todo orientation of uncertainty not included?
        }
        else if (temp_Uncertainty == "Circle")
        {
            //Uncertainty is given with shape of circle
            int i = 0;
            for (auto &elements : py_singleObstacle.attr("initial_state").attr("position").attr("center"))
            {
                if (i == 0) {
                    xPos = elements.cast<double>();
                } else {
                    yPos = elements.cast<double>();
                }
                i++;
            }
            //uncertainty of size is given by the diameter
            UncertaintyAllDim =  2 * py_singleObstacle.attr("initial_state").attr("position").attr("radius").cast<double>();
        }
        else if (temp_Uncertainty == "Polygon")
        {
            std::cout << "Uncertainty type not included yet" << std::endl;
            //Todo: Implement old implementation from python (don't have shapely + how is ndaray stuctured
            //Python code:
            //minx, miny, maxx, maxy = item.initial_state.position._shapely_polygon.bounds
            //length_x = abs(maxx-minx)
            //length_y = abs(maxy-miny)
            //dynamicObj.setPosition(minx+length_x/2.0, miny+length/2.0)
            //position_uncertainty = math.sqrt(length_x**2+length_y**2)
        }
        else
        {
            std::cout << "Unknown uncertainty type for ID: " << temp_ID << " (only circles, polygons and rectangles supported)" << std::endl;
            return 2; //Don't know uncertainty type
        }
        tempObstacle->setPosition(xPos, yPos);


        //-----------------------------------------------------------
        //todo Level 2 Architecure change: Why does the obstacle hold x- and y-position and orientation, but not the shape itself
        //todo (this one holds only length and width)
        std::unique_ptr<shape> tempShape(nullptr); //Empty pointer (specific object gets assigned depending on obstacle shape)
        std::string temp_Shape = py_singleObstacle.attr("obstacle_shape").get_type().attr("__name__").cast<std::string>();
        if (temp_Shape == "Rectangle")
        {
            double RawLength = py_singleObstacle.attr("obstacle_shape").attr("length").cast<double>();
            double RawWidth = py_singleObstacle.attr("obstacle_shape").attr("width").cast<double>();

            //If there were uncertainties, one has to add these to length and width
            double RectLength = RawLength + UncertaintyAllDim + UncertaintyLength;
            double RectWidth = RawWidth + UncertaintyAllDim + UncertaintyWidth;
            tempShape = std::make_unique<rectangle>(RectLength, RectWidth, RawLength, RawWidth);
            std::cout << "Found a rectangle" << std::endl;
            std::cout << "Length: " << RectLength << std::endl;
            std::cout << "Width: " << RectWidth << std::endl;
        }
        else if (temp_Shape == "Circle")
        {
            std::cout << "Currently not supported" << std::endl;
            //Todo: Current structure with shape as baseclass of circle and rectangle make polymorphic calls very hard
            //todo (basically in occupancy calculation the algorithm needs to know whether this is a rectangle or a circle)
            //todo Suggestion: Add string to subclasses: std::string shape = "Rectangle" or similar
            //todo Otherwise check if another structure can be found, that uses polymorphism (tell not ask)
            //todo E.g. The shapes contain the information of their specific occupancy calculations (= level 2 Architecture change)

            //Todo Update: Pedestrians seem to be interpreted as circles --> Change location of shape storage to solve this?
            //todo (one could directly store the specific shape pointer (if vehicle = rectangle and pedestrian = circle)
            //if isinstance(item._obstacle_shape, Circle):
            //  circ = cpp_circle()
            //  circ.setRadius(item._obstacle_shape.radius + position_uncertainty)
            //  circ.setCenter(item._obstacle_shape.center[0], item.obstacle_shape.center[1])
            //elif isinstance(item._obstacle_shape, Rectangle):
            //  circ = cpp_circle()
            //  circ.setRadius(math.sqrt(item._obstacle_shape.length**2+item._obstacle_shape.width**2)/2.0 + position_uncertainty)
            //else:
            //  raise TypeError('Pedestrian with ID %s must have appropriate shape. Got shape: %s' % (
            //        (item._obstacle_id, item._obstacle_shape.__class__)))
        }
        else if (temp_Shape == "Polygon")
        {
            std::cout << "Currently not supported" << std::endl;
            //This would basically be a bounding box = rectangle?
            //Todo: Return != 0
        }
        else
        {
            std::cout << "Unknown obstacle shape for ID: " << temp_ID << " (only circles, polygons and rectangles supported)" << std::endl;
            return 3; //Don't know obstacle shape
        }
        tempObstacle->setShape(std::move(tempShape));


        //-----------------------------------------------------------
        //Assign orientation (depending if uncertainty)
        if(py::hasattr(py_singleObstacle.attr("initial_state").attr("orientation"),"start") &&
           py::hasattr(py_singleObstacle.attr("initial_state").attr("orientation"),"end"))
        {
            //Uncertain orientation: Intervall is given
            double StartOrientation = py_singleObstacle.attr("initial_state").attr("orientation").attr("start").cast<double>();
            double EndOrientation = py_singleObstacle.attr("initial_state").attr("orientation").attr("end").cast<double>();
            double MeanOrientation = (StartOrientation + EndOrientation)/2.0;

            tempObstacle->setOrientation(MeanOrientation);
            tempObstacle->setOrientationError(abs(MeanOrientation-StartOrientation));
        }
        else
        {
            //No uncertainty: get one value
            tempObstacle->setOrientation(py_singleObstacle.attr("initial_state").attr("orientation").cast<double>());
        }


        //-----------------------------------------------------------
        //Assign Velocity (depending if uncertainty)
        if(py::hasattr(py_singleObstacle.attr("initial_state").attr("velocity"),"start") &&
           py::hasattr(py_singleObstacle.attr("initial_state").attr("velocity"),"end"))
        {
            //Uncertain orientation: Intervall is given
            double StartVelocity = py_singleObstacle.attr("initial_state").attr("velocity").attr("start").cast<double>();
            double EndVelocity = py_singleObstacle.attr("initial_state").attr("velocity").attr("end").cast<double>();
            double MeanVelocity = (StartVelocity + EndVelocity)/2.0;

            tempObstacle->setVelocity(MeanVelocity);
            tempObstacle->setVelocityError(abs(MeanVelocity-StartVelocity));
        }
        else
        {
            //No uncertainty: get one value
            tempObstacle->setVelocity(py_singleObstacle.attr("initial_state").attr("velocity").cast<double>());
        }


        //-----------------------------------------------------------
        //Set values which are handled the same for all obstacle types
        std::cout << "Converted: " << std::endl;
        std::cout << "Id: " << temp_ID << std::endl;
        std::cout << "Obstacle_Shape: " << temp_Shape << std::endl;
        std::cout << "Orientation: " << tempObstacle->getVelocity() <<std::endl;
        std::cout << "Velocity: " << tempObstacle->getOrientation() << std::endl;
        std::cout << "xPos: " << tempObstacle->getXpos() << std::endl;
        std::cout << "yPos: " << tempObstacle->getYpos() << std::endl;
        tempDynObstacleContainer.emplace_back(tempObstacle);
    }


    //------------------------------- Set ego vehicle -------------------------------
    std::shared_ptr<egoVehicle> tempEgo =  std::make_shared<egoVehicle>();
    for (py::handle pyEgo : py_planningProblem)
    {
        //List should contain only one element (loop only one time)
        tempEgo->setId(pyEgo.attr("planning_problem_id").cast<size_t>());
        tempEgo->setVelocity(pyEgo.attr("initial_state").attr("velocity").cast<double>());
        tempEgo->setOrientation(pyEgo.attr("initial_state").attr("orientation").cast<double>());
        //py_planningProblem

        double xPos = 0, yPos = 0;
        int i = 0;
        for (auto &elements : pyEgo.attr("initial_state").attr("position"))
        {
            if (i == 0) {
                xPos = elements.cast<double>();
            } else {
                yPos = elements.cast<double>();
            }
            i++;
        }
        tempEgo->setPosition(xPos,yPos);
        std::unique_ptr<shape> tempShape = std::make_unique<rectangle>(); //Create rectangle with standard width (1,8) and length (4,5)
        tempEgo->setShape(std::move(tempShape)); //To change sizes use updateScenario
        //Acc_Comfort min and max also have to be change with updateScenario (default = 4 and -1)
    }



    //------------------------------- Add scenario to Spot  -------------------------------
    //Create Scenario
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->registerScenario(py::cast<int>(ScenarioID), std::move(tempLaneletContainer), std::move(tempDynObstacleContainer),
            std::move(tempEgo));
}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to create an instance of the class.
/// \note Calling the constructor publicly is not allowed. The constructor
/// is private and is only called by this Instance function.
uint8_t py_updateScenario()
{
    return 0;
}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function writes the scenario to XML.
/// \param[in] ScenarioID
uint8_t py_writeScenarioToXML(py::int_ &ScenarioID, py::str &FileName) {
  Spot *SpotInterface = Spot::getInstance();
  return SpotInterface->writeScenarioToXML(py::cast<int>(ScenarioID),
                                           py::cast<std::string>(FileName));
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to do the occupancy prediction
/// \note The unit of the time is in TimeSteps (according to Commonroad_Definition)
py::list py_doOccupancyPrediction(py::int_& ScenarioID, py::float_& StartTime, py::float_& TimeStep, py::float_& EndTime, py::int_& NumThreads)
{
    py::list pyPredictionList{};
    //todo Do occupancy prediction
    //todo Return is a tuple of int, occupancies
    Spot* SpotInterface = Spot::getInstance();

    uint8_t returnValue;
    returnValue = SpotInterface->triggerOccupancyPrediction(ScenarioID, StartTime, TimeStep, EndTime, NumThreads);

    if (returnValue != 0)
    {
        std::cout << "Error while Occupancy prediction " << std::endl; //todo meaningful error handling (give back more information)
        py::list pyError;
        pyError.append(1);
        return py::cast<py::list>(pyError); //Todo change number to meaningful number (numerate some errors
    }

    std::vector<std::tuple< size_t, const std::vector<std::vector<occTypes>>* >> OccupancyList(SpotInterface->getOccupcancyList(ScenarioID));
    /*std::cout << std::endl << std::endl;
    std::cout << "Occupancies for all obstacles" << std::endl;
    for (int i = 0; i < OccupancyList.size(); i++)
    {
        const std::vector<std::vector<occTypes>>* test2 = std::get<1>(OccupancyList.at(i));
        std::cout << "Obstacle with ID: " << std::get<0>(OccupancyList.at(i)) << std::endl;
        std::cout << "Number of timestep prediction: " << test2->size() << std::endl;
        std::cout << "Size at timestep 0: " << test2->at(0).size() << std::endl;
        std::cout << "Size at timestep 1: " << test2->at(1).size() << std::endl;
        std::cout << "Size at timestep 2: " << test2->at(2).size() << std::endl;
        std::cout << "Size at timestep 3: " << test2->at(3).size() << std::endl;
        std::cout << "Size at timestep 4: " << test2->at(4).size() << std::endl;
        std::cout << "Size at timestep 5: " << test2->at(5).size() << std::endl;
        std::cout << "Occupancies of lanes in first timestep:" << std::endl;
        std::cout << "Lane1: " << test2->at(0).at(0).vertices.size() << std::endl;
    } */

    //Go through all obstacles in the list
    for (auto &OccForObstacle: OccupancyList)
    {
        py::list pyOccupancyObstacle{}; //Occupancy information of one obstacle
        //std::cout << "Obstacle with ID: " << std::get<0>(OccForObstacle) << std::endl;
        //std::cout << "TimeStep size: " << std::get<1>(OccForObstacle)->size() << std::endl;

        py::list pyOccupanciesAllTime{}; //Occupancy predicition information of one obstacle over all timesteps
        //For each obstacle: Occupancies for multiple timesteps
        for (auto &OccAtTimeStep : *(std::get<1>(OccForObstacle)) )
        {
            //Each occupancy for each obstacle is done for one timestep: Go through timesteps
            py::list pyOccupanciesEachTimestep{}; //List that contains: VerticeList and VelocityList

            //std::cout << "Lane size: " << OccAtTimeStep.size() << std::endl;
            py::list pyListObstacleVertices; //Gather the vertices from the different lanes
            py::list pyVelocitiesAllLanes; //Gather the velocity information from all different lanes
            for (auto &OccAtLane : OccAtTimeStep) //Get different occTypes
            {
                //Each occupancy is seperated lane-wise: go through all lanes inside hee
                py::list pyVelocityOneLane{};
                //OccAtLane is of type "occTypes"
                //Each occType contains vector with lane-pointers
                //vector with polygon_type (boost object)

                //-------------------------------------------------------------------
                if (OccAtLane.forLane.empty())
                {
                    //std::vector<lane*> is empty --> Set lane_id = 0
                    pyVelocityOneLane.append(0); //ID = 0
                }
                else
                {
                    pyVelocityOneLane.append(OccAtLane.forLane[0]->getId()); //ID = first Lane in vector

                }
                pyVelocityOneLane.append(OccAtLane.minVelo);
                pyVelocityOneLane.append(OccAtLane.maxVelo);
                pyVelocitiesAllLanes.append(pyVelocityOneLane);


                //-------------------------------------------------------------------
                //Convert the vector of boost::polygon_types to a list of of vertices
                //std::cout << "occTypes vertices size: " << OccAtLane.vertices.size() << std::endl;

                //Go through the vector of polygon_tpyes (member of occTypes)
                for(size_t i = 0; i < OccAtLane.vertices.size(); i++)
                {
                    polygon_type poly = OccAtLane.vertices[i];
                    //std::cout << "occTypes polygon_type outer size: " << poly.outer().size() << std::endl;
                    for (size_t m = 0; m < poly.outer().size(); m++)
                    {
                        //OccAtLane.vertices is a boost object "polygon_type"
                        py::list pyListVertices;
                        pyListVertices.append(poly.outer()[m].x());
                        pyListVertices.append(poly.outer()[m].y());
                        //vert_temp.x = poly.outer()[m].x();
                        //vert_temp.y = poly.outer()[m].y();
                        //converted_vertices[i].push_back(vert_temp);
                        pyListObstacleVertices.append(pyListVertices);
                    }
                }
                //py::print(pyListObstacleVertices);
            }

            //-------------------------------------------------------------------
            //Add information from each timeStep to list (over all differrent lanes)
            pyOccupanciesEachTimestep.append(pyVelocitiesAllLanes);
            pyOccupanciesEachTimestep.append(pyListObstacleVertices);
            pyOccupanciesAllTime.append(pyOccupanciesEachTimestep);
        }
        pyOccupancyObstacle.append(std::get<0>(OccForObstacle)); //Set Id of the obstacle
        pyOccupancyObstacle.append(pyOccupanciesAllTime);
        pyPredictionList.append(pyOccupancyObstacle);
    }

    return pyPredictionList;
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to create an instance of the class.
/// \note Calling the constructor publicly is not allowed. The constructor
/// is private and is only called by this Instance function.
uint8_t py_removeScenario(py::int_& ScenarioID)
{
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->removeScenario(py::cast<int>(ScenarioID));
}
