//######################################################################################################################
//DESCRIPTION: Implementation of the interface functions defined in "PythonInterface.h"
//######################################################################################################################

#include "PythonInterface.h"
#include <cmath>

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
/// \param[in] ScenarioID = Unique Id for differentiation between different Scenarios
/// \param[in] py_lanelets = Python-List of instances of the Commonroad class "Lanelet"
/// \param[in] py_dynamicObstacles = Python-List of instances of the Commonroad class "DynamicObstacle"
/// \param[in] py_planningProblem = Once instance of the Commonroad class "PlanningProblem" wrapped in a python-list
///            e.g. scenario, planning_problem_set = CommonRoadFileReader(scenario_path + scenario_name + '.xml').open()
///                 planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
///
/// \returns Integer, that indicates if function terminated successfully
/// \note Variables with python specific types contain a "py_" prefix
uint8_t py_registerScenario(py::int_& ScenarioID, py::list& py_lanelets, py::list& py_dynamicObstacles, py::list& py_planningProblem)
{
    //todo With addition of pedestrianLanelets later on:
    //todo Clarify whether this should be a vector regular Lanlet pointers or if both types are seperated
    //todo This has implications on e.g. addPredecessor (currently only available in derived class VehicularLanelet
    std::vector <std::shared_ptr<vehicularLanelet> > tempLaneletContainer; //temporary pointer which stores translated lanelets
    tempLaneletContainer.clear();
    tempLaneletContainer.reserve(py_lanelets.size()); //Already know the size --> Faster memory allocation

    //------------------------------- Creating lanelets  -------------------------------
    //iterate over items in list
    for (py::handle py_SingleLanelet : py_lanelets)
    {
        //how to tell vehicular and pedestrian lanelets apart (later on if implemented in commonroad)
        //py_SingleLanelet.get_type().attr("__name__").cast<std::string>()

        //-----------------------------------------------------------
        double speed_lim = py::cast<float>(py_SingleLanelet.attr("speed_limit"));

        //-----------------------------------------------------------
        size_t id = py::cast<size_t>(py_SingleLanelet.attr("lanelet_id"));

        //-----------------------------------------------------------
        //py_left_vertices is a numpy array with two dimensions
        //Possible alternative (needs numpy.h)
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
            left_vertices.emplace_back(temp_vert); //don't use std::move = trivially copyable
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
            right_vertices.emplace_back(temp_vert);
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
            center_vertices.emplace_back(temp_vert); //no std::move as trivially copyable
        }

        //-----------------------------------------------------------
        //Assign the information to a lanelet instance
        //For now it is assumed, that the lanelet is vehicularlanelet (Like in the old interface)
        //Later: Compare what distinguishes the lanelets and create right instance (for addition of pedestrianLanelets)
        //Specific lanelet then should both be assignable to general pointer (polymorphism)
        //Alternative: Add container with pedestrianLanelets to Scenario
        std::shared_ptr<vehicularLanelet> tempLanelet =  std::make_shared<vehicularLanelet>(); //make_shared is faster than (new vehicularLanelet());
        tempLanelet->setId(id);
        tempLanelet->setSpeedLimit(speed_lim);
        tempLanelet->moveLeftBorder(std::move(left_vertices));
        tempLanelet->moveRightBorder(std::move(right_vertices));
        tempLanelet->moveCenterVertices(std::move(center_vertices));
        tempLanelet->constructOuterPolygon();

        //Add final Lanelet to container
        tempLaneletContainer.emplace_back(tempLanelet);

    }


    //Second loop through lanelets to set pointers of predecessor/successors correctly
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
    // Lanes are now created when constructing the scenario from transfered lanelets (by private member function)


    std::vector <std::shared_ptr<obstacle> > tempObstacleContainer; //temporary pointer which stores translated dynamic obstacles
    //------------------------------- Dynamic obstacles  -------------------------------
    for (py::handle py_singleObstacle : py_dynamicObstacles)
    {
        //-----------------------------------------------------------
        //Differentiate the different types of dynamic obstacles
        //dynamicObstacle is the base class --> depending on actual obstacles create specific subclasses and store them
        //inside the base class pointer
        //todo For now only small adaptions on previous functionality --> To clarify: Which types of obstacles should be handled
        //todo (Commonroad differentiates a lot of different types): Currently only CAR, PEDESTRIAN and BICYCLE obstacles
        //todo Additionally clarify how they should be handled on C++-side (currently only create "vehicle" for a car
        //todo (Why even need different subclasses, if not used (what is intuition?))
        py::object py_ObstacleType = py_singleObstacle.attr("obstacle_type");
        std::shared_ptr<dynamicObstacle> tempObstacle(nullptr); //Empty pointer (specific object gets assigned depending on obstacle type)

        //Vehicles get the shape rectangular and pedestrian a circle in SPOT
        //The the subclasses of dynamicObstacle: vehicle and pedestrian have their own specific
        //implementations of "Compute occupancy core --> There either a rectangle or a circle is extracted from shape
        //Todo this implicit handling might not be advisable for the future (needs assumption, that here the corect subclass of shape is assigned)
        //Todo Is this assumption even needed? (Why not let also pedestrian be rectangles if they were like this in Commonroad)
        //Todo might be interesting to look at with level 2 architecture change

        //Todo: Current structure with shape as baseclass of circle and rectangle make polymorphic calls very hard
        //todo (basically in occupancy calculation the algorithm needs to know whether this is a rectangle or a circle)
        //todo Suggestion: Add string to subclasses: std::string shape = "Rectangle" or similar
        //todo Otherwise check if another structure can be found, that uses polymorphism (principle "tell not ask")
        //todo E.g. The shapes contain the information of their specific occupancy calculations (= level 2 Architecture change)

        //Todo Update: Pedestrians seem to be interpreted as circles --> Change location of shape storage to solve this?
        //todo (one could directly store the specific shape pointer (if vehicle = rectangle and pedestrian = circle)
        bool IsRectangle = true;

        if (py_ObstacleType.is(py_ObstacleType.attr("CAR")))
        {
            tempObstacle = std::make_shared<vehicle>();
            IsRectangle = true;
        }
        else if (py_ObstacleType.is(py_ObstacleType.attr("BICYCLE")))
        {
            tempObstacle =  std::make_shared<vehicle>(); //Old implmentation used "Bicycle" but to make it uniform vehicle is used here
            IsRectangle = true;
        }
        else if (py_ObstacleType.is(py_ObstacleType.attr("PEDESTRIAN")))
        {
            tempObstacle =  std::make_shared<pedestrian>();
            IsRectangle = false; //Pedestrian always are assigned the shape "circle" (even if the were rectangles in Commonroad
        }
        else
        {
            std::cout << "Unknown obstacle type (only Cars, Bicycles and pedestrians supported for now" << std::endl;
            return 1; //Don't know obstacle type
        }

        //-----------------------------------------------------------
        //Generate values which are handled the same for all obstacle types
        //Note: Specific assignments might have to be added into if-structure above
        size_t temp_ID = py::cast<size_t>(py_singleObstacle.attr("obstacle_id"));
        tempObstacle->setId(temp_ID);

        //-----------------------------------------------------------
        //Get position: Different handling if position is uncertain (then instead of x,y value, we have a shape)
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
        tempObstacle->setPosition(xPos, yPos); //set position


        //-----------------------------------------------------------
        //Use extracted uncertainties from above to
        std::unique_ptr<shape> tempShape(nullptr); //Empty pointer (specific object gets assigned depending on obstacle shape)

        //Get the shape of the obstacle in commonRoad
        std::string CommonroadShape = py_singleObstacle.attr("obstacle_shape").get_type().attr("__name__").cast<std::string>();

        //SPOT handles the shapes a little differently
        //Independently from the shape in Commonroad --> Pedestrians are Circles in SPOT, Vehicles are Rectangles
        if (IsRectangle)
        {
            //This means, that this obstacle is some kind of vehicle
            double RectLength = 0;
            double RectWidth = 0;
            double RawLength = 0;
            double RawWidth = 0;

            if (CommonroadShape == "Rectangle")
            {
                RawLength = py_singleObstacle.attr("obstacle_shape").attr("length").cast<double>();
                RawWidth = py_singleObstacle.attr("obstacle_shape").attr("width").cast<double>();

                //If there were uncertainties, one has to add these to length and width
                RectLength = RawLength + UncertaintyAllDim + UncertaintyLength;
                RectWidth = RawWidth + UncertaintyAllDim + UncertaintyWidth;
            }
            else if (CommonroadShape == "Circle")
            {
                std::cout << "Commonroad vehicles of shape circle currently not supported" << std::endl;
                return 5;
            }
            else if (CommonroadShape == "Polygon")
            {
                std::cout << "Obstacles with polygon shape currently not supported" << std::endl;
                //Todo This would basically be a bounding box = rectangle?
                return 4;
            }
            else
            {
                std::cout << "Unknown obstacle shape for ID: " << temp_ID << " (only circles, polygons and rectangles supported)" << std::endl;
                return 3; //Don't know obstacle shape
            }

            tempShape = std::make_unique<rectangle>(RectLength, RectWidth, RawLength, RawWidth);
        }
        else
        {
            //This means that the obstacle is a pedestrian
            //Small corrections for uncertainties needed if circular shape is used
            UncertaintyAllDim = UncertaintyAllDim/2.0; //Radius instead of diameter from before
            double UncertaintyRadius = sqrt(pow(UncertaintyLength,2)+pow(UncertaintyWidth,2))/2.0;
            double Radius = 0; //Radius assigned to circular shape

            if (CommonroadShape == "Rectangle")
            {
                double RawLength = py_singleObstacle.attr("obstacle_shape").attr("length").cast<double>();
                double RawWidth = py_singleObstacle.attr("obstacle_shape").attr("width").cast<double>();

                Radius = sqrt(pow(RawLength,2)+pow(RawWidth,2))/2.0 + UncertaintyAllDim + UncertaintyRadius;
            }
            else if (CommonroadShape == "Circle")
            {
                double RawRadius = py_singleObstacle.attr("obstacle_shape").attr("radius").cast<double>();

                Radius = RawRadius + UncertaintyAllDim + UncertaintyRadius + UncertaintyAllDim;
            }
            else if (CommonroadShape == "Polygon")
            {
                std::cout << "Obstacles with polygon shape currently not supported" << std::endl;
                //Todo This would basically be a bounding box = rectangle?
                return 4;
            }
            else
            {
                std::cout << "Unknown obstacle shape for ID: " << temp_ID << " (only circles, polygons and rectangles supported)" << std::endl;
                return 3; //Don't know obstacle shape
            }

            //Center point can be assinged independent from Commonroad Shape (all use center attribute
            vertice CenterPoint; //Center point assigned to circular shape
            py::object pyCenter = py_singleObstacle.attr("obstacle_shape").attr("center");
            int XorY = 0; //Fo selection of x or y in struct
            for (auto &el : pyCenter)
            {
                //not possible to loop over struct --> use i as counter to differentiate
                if (XorY == 0) {
                    CenterPoint.x = el.cast<double>();
                } else {
                    CenterPoint.y = el.cast<double>();
                }
                XorY++;
            }
            tempShape = std::make_unique<circle>(Radius,CenterPoint);

        }
        tempObstacle->setShape(std::move(tempShape)); //Assign created shape to obstacle


        //-----------------------------------------------------------
        //Assign orientation (depending on uncertainty)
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
        //Assign Velocity (depending on uncertainty)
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
        tempObstacleContainer.emplace_back(tempObstacle);
        /*std::cout << "Converted: " << std::endl;
        std::cout << "Id: " << temp_ID << std::endl;
        std::cout << "Obstacle_Shape: " << temp_Shape << std::endl;
        std::cout << "Orientation: " << tempObstacle->getVelocity() <<std::endl;
        std::cout << "Velocity: " << tempObstacle->getOrientation() << std::endl;
        std::cout << "xPos: " << tempObstacle->getXpos() << std::endl;
        std::cout << "yPos: " << tempObstacle->getYpos() << std::endl; */
    }

    //------------------------------- Static obstacles  -------------------------------
    //Would be a new parameter given to function
    //Creates only staticObstacles and pushes them to tempObstacleContainer (obstacle = parentClass)

    //------------------------------- Set ego vehicle -------------------------------
    //The planning problem contains information about position, velocity and orientation of the egoVehicle
    //Note, that the information about the size of the rectangular shape is curently by default: width = 1,8 and length = 4,5
    //To change these values: Use update function
    //Also information about comfortable accelerations min/max should be updated with updateScenario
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
    //Create Scenario --> Move containers to scenario instance
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->registerScenario(py::cast<int>(ScenarioID), std::move(tempLaneletContainer), std::move(tempObstacleContainer),
            std::move(tempEgo));
}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function triggers an update of specified parameters for an existing scenario
///
/// A python_list contains the relevant information. The desired update is read from a given parameter and
/// the information is then forwarded to the relevant updateFunctions
///
/// \warning This function is currently not implemented yet
uint8_t py_updateScenario()
{
    //Todo Identify what kind information has to be updated and define approach
    //Probably do with  py::list(ScenarioID,"What", "Values") as parameters
    //Here: List, that checks "What" (could be string or number) and calls underlying functions
    //E.g. UpdateVeocity for obstacle with ID=3
    return 0;
}



// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function writes the scenario to XML.
///
/// All relevant information is stored: Lanelets, egoVehicle, Obstacles and Occupancies (if predicted)
///
/// \param[in] ScenarioID
/// \param[in] FileName
uint8_t py_writeScenarioToXML(py::int_ &ScenarioID, py::str &FileName)
{
  Spot *SpotInterface = Spot::getInstance();
  return SpotInterface->writeScenarioToXML(py::cast<int>(ScenarioID),
                                           py::cast<std::string>(FileName));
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
py::list py_doOccupancyPrediction(py::int_& ScenarioID, py::float_& StartTime, py::float_& TimeStep, py::float_& EndTime, py::int_& NumThreads)
{
    py::list pyPredictionList{}; //empty list, which will later be returned to caller
    Spot* SpotInterface = Spot::getInstance();

    uint8_t returnValue;
    //Trigger the occupancy predicition (information is stored inside a "Occupancy matrix" for each obstacle
    returnValue = SpotInterface->triggerOccupancyPrediction(ScenarioID, StartTime, TimeStep, EndTime, NumThreads);

    if (returnValue != 0)
    {
        std::cout << "Error during Occupancy prediction " << std::endl; //todo meaningful error handling (give back more information)
        py::list pyError;
        pyError.append(1);
        return py::cast<py::list>(pyError); //Todo change number to meaningful number (numerate some errors
    }

    //Get occupancy prediction results
    //getOccupcancyList gathers the different predictions from the single obstacles in one container
    std::vector<std::tuple< size_t, const std::vector<std::vector<occTypes>>* >> OccupancyList(SpotInterface->getOccupcancyList(ScenarioID));
    if (OccupancyList.empty())
    {
        //ID was not found
        return pyPredictionList; //Return empty list
    }

    //Go through all obstacles in the list
    for (auto &OccForObstacle: OccupancyList)
    {
        py::list pyOccupancyObstacle{};     //Occupancy information of one obstacle (pyOccupanciesAllTime + Obstacle Id)
        py::list pyOccupanciesAllTime{};    //Occupancy predicition information of one obstacle over all timesteps
        //For each obstacle: Occupancies for multiple timesteps
        for (auto &OccAtTimeStep : *(std::get<1>(OccForObstacle)) )
        {
            //Each occupancy for each obstacle is done for one timestep: Go through timesteps
            py::list pyOccupanciesEachTimestep{};   //List that contains: VerticeList and VelocityList
            py::list pyListObstacleVertices;        //Gather the vertices from the different lanes
            py::list pyVelocitiesAllLanes;          //Gather the velocity information from all different lanes
            for (auto &OccAtLane : OccAtTimeStep)   //Get different occTypes
            {
                //Each occupancy is seperated lane-wise: go through all lanes inside hee
                py::list pyVelocityOneLane{};
                //OccAtLane is of type "occTypes": Each occType contains vector with lane-pointers
                //and vector with polygon_type (boost object --> Can be used to obtain vertices of occupancies)

                //-------------------------------------------------------------------
                if (OccAtLane.forLane.empty())
                {
                    //std::vector<lane*> is empty --> Set lane_id = 0
                    pyVelocityOneLane.append(0); //ID = 0
                }
                else
                {
                    pyVelocityOneLane.append(OccAtLane.forLane[0]->getId()); //ID = first Lane in vector
                    //Todo Discussed: instead of lane ids give list of lanelet ids back (Commonroad has no notion
                    // of lanes

                }
                pyVelocityOneLane.append(OccAtLane.minVelo);
                pyVelocityOneLane.append(OccAtLane.maxVelo);
                pyVelocitiesAllLanes.append(pyVelocityOneLane);


                //-------------------------------------------------------------------
                //Convert the vector of boost::polygon_types to a list of of vertices
                //Go through the vector of polygon_tpyes (member of occTypes)
                for(size_t i = 0; i < OccAtLane.vertices.size(); i++)
                {
                    polygon_type poly = OccAtLane.vertices[i]; //temporarily store one polygon_type
                    for (size_t m = 0; m < poly.outer().size(); m++)
                    {
                        //OccAtLane.vertices is a boost object "polygon_type"
                        py::list pyListVertices;
                        pyListVertices.append(poly.outer()[m].x());
                        pyListVertices.append(poly.outer()[m].y());
                        pyListObstacleVertices.append(pyListVertices);
                    }
                }
            }

            //-------------------------------------------------------------------
            //Add information from each timeStep to list (over all different lanes)
            pyOccupanciesEachTimestep.append(pyVelocitiesAllLanes);
            pyOccupanciesEachTimestep.append(pyListObstacleVertices);
            pyOccupanciesAllTime.append(pyOccupanciesEachTimestep);
        }
        //-------------------------------------------------------------------
        //Add information from reviewed obstacle
        pyOccupancyObstacle.append(std::get<0>(OccForObstacle)); //Set Id of the obstacle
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
/// \note In a later version it will be possible to copy scenarios: the containers of the scenarios only remove their
/// shared pointers (reducing index by one). Thus other scenarios will be able to hold the same information, which is
/// only deleted by the last holder
///
/// \param ScenarioID Has to be an existing ID
/// \return Indicator if removal was successful
uint8_t py_removeScenario(py::int_& ScenarioID)
{
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->removeScenario(py::cast<int>(ScenarioID));
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Updates scenario properties according to Update dictionary
///
///     See \link Spot.cpp::updateProperties Spot::updateProperties \endlink
///
/// \param ScenarioID Has to be an existing ID
/// \param UpdateParams Dictionary of attributes to update
/// \return Indicator if removal was successful
uint8_t py_updateProperties(
    py::int_ &ScenarioID,
    std::map<std::string, std::map<uint8_t, std::map<std::string, std::variant<bool, float>>>> UpdateParams)
{
    Spot* SpotInterface = Spot::getInstance();
    return SpotInterface->updateProperties(ScenarioID, UpdateParams);
}