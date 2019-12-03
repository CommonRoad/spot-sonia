//######################################################################################################################
// DESCRIPTION: Implementation of the conversion functions defined in "TranslatePythonTypes.h"
//######################################################################################################################
#include "TranslatePythonTypes.h"

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Convert the vehicular lanelets from Commonroad to the C++ counterpart
///
///     This function is called from the PythonInterface.cpp
///
/// \param[in] py_lanelets = Commonroad version of lanelets
/// \param[in] LaneletContainer = Container for SPOT version of lanelets (is filled here and should be empty before)
/// \note The functions inside the namesapce "TranslatePythonTypes" are only used by the python-interface
void TranslatePythonTypes::convertLanletes(const py::list &py_lanelets,
                                           std::vector<std::shared_ptr<vehicularLanelet>> &LaneletContainer) {
    // todo add checks if LaneletContainer is unused

    // iterate over items in python list
    for (py::handle py_SingleLanelet : py_lanelets) {
        // how to tell vehicular and pedestrian lanelets apart (later on if implemented in commonroad)
        // py_SingleLanelet.get_type().attr("__name__").cast<std::string>()

        //-----------------------------------------------------------
        double speed_lim = py::cast<float>(py_SingleLanelet.attr("speed_limit"));

        //-----------------------------------------------------------
        size_t id = py::cast<size_t>(py_SingleLanelet.attr("lanelet_id"));

        //-----------------------------------------------------------
        // py_left_vertices is a numpy array with two dimensions
        // Possible alternative (needs numpy.h)
        // py::array_t<double> py_left_vertices2 = py::getattr(item, "left_vertices");
        py::object py_left_vertices = py_SingleLanelet.attr("left_vertices");

        std::vector<vertice> left_vertices;
        for (auto &el : py_left_vertices) {
            vertice temp_vert;
            int i = 0;
            for (auto &el2 : el) {
                // not possible to loop over struct --> use i as counter to differentiate
                if (i == 0) {
                    temp_vert.x = el2.cast<double>();
                } else {
                    temp_vert.y = el2.cast<double>();
                }
                i++;
            }
            left_vertices.emplace_back(temp_vert); // don't use std::move = trivially copyable
        }

        //-----------------------------------------------------------
        py::object py_right_vertices = py_SingleLanelet.attr("right_vertices");

        std::vector<vertice> right_vertices;
        for (auto &el : py_right_vertices) {
            vertice temp_vert;
            int i = 0;
            for (auto &el2 : el) {
                // not possible to loop over struct --> use i as counter to differentiate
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
        for (auto &el : py_center_vertices) {
            vertice temp_vert;
            int i = 0;
            for (auto &el2 : el) {
                // not possible to loop over struct --> use i as counter to differentiate
                if (i == 0) {
                    temp_vert.x = el2.cast<double>();
                } else {
                    temp_vert.y = el2.cast<double>();
                }
                i++;
            }
            center_vertices.emplace_back(temp_vert); // no std::move as trivially copyable
        }

        //-----------------------------------------------------------
        // Assign the information to a lanelet instance
        // For now it is assumed, that the lanelet is vehicularlanelet (Like in the old interface)
        // Later: Compare what distinguishes the lanelets and create right instance (for addition of pedestrianLanelets)
        // Specific lanelet then should both be assignable to general pointer (polymorphism)
        // Alternative: Add container with pedestrianLanelets to Scenario
        std::shared_ptr<vehicularLanelet> tempLanelet =
            std::make_shared<vehicularLanelet>(); // make_shared is faster than (new vehicularLanelet());
        tempLanelet->setId(id);
        tempLanelet->setSpeedLimit(speed_lim);
        tempLanelet->moveLeftBorder(std::move(left_vertices));
        tempLanelet->moveRightBorder(std::move(right_vertices));
        tempLanelet->moveCenterVertices(std::move(center_vertices));
        tempLanelet->constructOuterPolygon();

        // Add final Lanelet to container
        LaneletContainer.emplace_back(tempLanelet);
    }

    // After creation of Lanelets still assign predecessor/successor pointers
    // Call the function below for this (keeps the single functions smaller)
    TranslatePythonTypes::setLaneletPointer(py_lanelets, LaneletContainer);
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function adds the predecessor and sucessor lanelet pointers to the laneletObjects
///
///     This function should only be called by TranslatePythonTypes::convertLanletes() and is only meant to outsource
///     some of the code.
///     It is always assumed, that the LaneletContainer is already initialized (holds all the lanelets).
///     Thus this function only assigns the pointer values to predecessor/sucessor
///
/// \param[in] py_lanelets = Commonroad version of lanelets
/// \param[in] LaneletContainer = Container for SPOT version of lanelets (changes existing given lanelet instances)
/// \note The functions inside the namesapce "TranslatePythonTypes" are only used by the python-interface
void TranslatePythonTypes::setLaneletPointer(const py::list &py_lanelets,
                                             std::vector<std::shared_ptr<vehicularLanelet>> &LaneletContainer) {
    // Second loop through lanelets to set pointers of predecessor/successors correctly
    // In commonroad only IDs are given as Integer values --> Search ID in C++ container and store pointer value
    // Todo: Check if this can be done more efficiently (don't loop two times through lanelets, Use std::map?)
    int IndexPointer = 0;
    for (py::handle py_SingleLanelet : py_lanelets) {
        //-----------------------------------------------------------
        // All predecessors
        py::object py_predecessors = py_SingleLanelet.attr("predecessor");
        for (py::handle py_item : py_predecessors) {
            // One lanelet can have multiple predecessors
            for (auto it = LaneletContainer.begin(); it != LaneletContainer.end(); ++it) {
                // Search specified predecessor id and store its pointer
                if ((*it)->getId() == py_item.cast<size_t>()) {
                    // give raw pointer (no ownership only access)
                    LaneletContainer.at(IndexPointer)->addPredecessor((*it).get());
                    break; // Id's are unique: Stop if found
                }
            }
        }

        //-----------------------------------------------------------
        // All Successors
        py::object py_successors = py_SingleLanelet.attr("successor");
        for (py::handle py_item : py_successors) {
            // One lanelet can have multiple sucessors
            // for(std::size_t i=0; i<tempLaneletContainer.size(); ++i)
            for (auto it = LaneletContainer.begin(); it != LaneletContainer.end(); ++it) {
                // Search specified successor id and store its pointer
                if ((*it)->getId() == py_item.cast<size_t>()) {
                    // give raw pointer (no ownership only access)
                    LaneletContainer.at(IndexPointer)->addSuccessor((*it).get());
                    break; // Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        // Adjacent left
        py::object py_AdjLeft = py_SingleLanelet.attr("adj_left");
        if (py_AdjLeft.get_type().attr("__name__").cast<std::string>() == "int") {
            // One adjacent lanelet on the left (if not the type is "NoneType" not "int")
            for (auto it = LaneletContainer.begin(); it != LaneletContainer.end(); ++it) {
                // Search specified predecessor id and store its pointer
                if ((*it)->getId() == py_AdjLeft.cast<size_t>()) {
                    // Found lanelet which is adjacent left
                    // Same or opposite direction:
                    py::object py_AdjLeftSameDir = py_SingleLanelet.attr("adj_left_same_direction");
                    if (py_AdjLeftSameDir.cast<bool>()) {
                        // Same direction
                        // give raw pointer (no ownership only access)
                        LaneletContainer.at(IndexPointer)->setLeftAdjacent((*it).get(), "same");
                    } else {
                        // opposite direction
                        // give raw pointer (no ownership only access)
                        LaneletContainer.at(IndexPointer)->setLeftAdjacent((*it).get(), "opposite");
                    }
                    break; // Id's are unique
                }
            }
        }

        //-----------------------------------------------------------
        // Adjacent right
        py::object py_AdjRight = py_SingleLanelet.attr("adj_right");
        if (py_AdjRight.get_type().attr("__name__").cast<std::string>() == "int") {
            // One adjacent lanelet on the right (if not the type is "NoneType" not "int")
            for (auto it = LaneletContainer.begin(); it != LaneletContainer.end(); ++it) {
                // Search specified predecessor id and store its pointer
                if ((*it)->getId() == py_AdjRight.cast<size_t>()) {
                    // Found lanelet which is adjacent left
                    // Same or opposite direction:
                    py::object py_AdjRightSameDir = py_SingleLanelet.attr("adj_right_same_direction");
                    if (py_AdjRightSameDir.cast<bool>()) {
                        // Same direction
                        // give raw pointer (no ownership only access)
                        LaneletContainer.at(IndexPointer)->setRightAdjacent((*it).get(), "same");
                    } else {
                        // opposite direction
                        // give raw pointer (no ownership only access)
                        LaneletContainer.at(IndexPointer)->setRightAdjacent((*it).get(), "opposite");
                    }
                    break; // Id's are unique
                }
            }
        }
        IndexPointer++;
    }
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Convert the obstacles from Commonroad to the C++ counterpart
///
///     This function is called from the PythonInterface.cpp
///
/// \param[in] py_obstacles = Commonroad version of obstacles
/// \param[in] ObstacleContainer = Container for SPOT version of the obstacles (filled here and should be empty before)
/// \note The functions inside the namesapce "TranslatePythonTypes" are only used by the python-interface
uint8_t TranslatePythonTypes::convertObstacles(const py::list &py_obstacles,
                                               std::vector<std::shared_ptr<obstacle>> &ObstacleContainer) {
    // loop through all the given py_obstacles and differentiate between different commonroad types
    // assign the corresponding C++ version of the obstacles
    for (py::handle py_singleObstacle : py_obstacles) {
        //-----------------------------------------------------------
        // ToDo: Additionally revise how the default parameters of each class are set
        py::object py_ObstacleRole = py_singleObstacle.attr("obstacle_role");
        py::object py_ObstacleType = py_singleObstacle.attr("obstacle_type");
        std::shared_ptr<obstacle> tempObstacle(
            nullptr); // Empty pointer (specific object gets assigned depending on obstacle type)

        // Vehicles get the shape rectangular and pedestrian a circle in SPOT
        // The subclasses of obstacle: vehicle and pedestrian have their own specific
        // implementations of "Compute occupancy core --> There either a rectangle or a circle is extracted from shape
        // Todo this implicit handling might not be advisable for the future (needs assumption, that here the corect
        // subclass of shape is assigned)
        // Is this assumption even needed? (Why not let also pedestrian be rectangles
        // if they were like this in Commonroad)
        // might be interesting to look at with level 2 architecture change

        // Todo: Current structure with shape as baseclass of circle and rectangle make polymorphic calls very hard
        // todo (basically in occupancy calculation the algorithm needs to know whether this is a rectangle or a circle)
        // todo Suggestion: Add string to subclasses: std::string shape = "Rectangle" or similar
        // todo Otherwise check if another structure can be found, that uses polymorphism (principle "tell not ask")
        // todo E.g. The shapes contain the information of their specific occupancy calculations (= level 2 Architecture
        // change)

        // Todo Update: Pedestrians seem to be interpreted as circles --> Change location of shape storage to solve
        // this? todo (one could directly store the specific shape pointer (if vehicle = rectangle and pedestrian =
        // circle)
        bool IsRectangle = true; // Only the pedestrians should be circle, otherwise all objects are rectangle

        if (py_ObstacleRole.is(py_ObstacleRole.attr("STATIC"))) {
            tempObstacle = std::make_shared<staticObstacle>();
        } else if (py_ObstacleRole.is(py_ObstacleRole.attr("DYNAMIC"))) {
            if (py_ObstacleType.is(py_ObstacleType.attr("CAR"))) {
                tempObstacle = std::make_shared<passengerCar>();
            } else if (py_ObstacleType.is(py_ObstacleType.attr("TRUCK"))) {
                tempObstacle = std::make_shared<truck>();
            } else if (py_ObstacleType.is(py_ObstacleType.attr("BUS"))) {
                tempObstacle = std::make_shared<bus>();
            } else if (py_ObstacleType.is(py_ObstacleType.attr("PRIORITY_VEHICLE"))) {
                tempObstacle = std::make_shared<priorityVehicle>();
                //        ToDo: uncomment the lines below when commonroad-io supports motorcycles
                //        } else if (py_ObstacleType.is(py_ObstacleType.attr("MOTORCYCLE"))) {
                //            tempObstacle = std::make_shared<motorcycle>();
            } else if (py_ObstacleType.is(py_ObstacleType.attr("BICYCLE"))) {
                tempObstacle = std::make_shared<bicycle>();
            } else if (py_ObstacleType.is(py_ObstacleType.attr("TRAIN"))) {
                tempObstacle = std::make_shared<train>();
            } else if (py_ObstacleType.is(py_ObstacleType.attr("PEDESTRIAN"))) {
                tempObstacle = std::make_shared<pedestrian>();
                // Pedestrian always are assigned the shape "circle" (even if they were rectangles in Commonroad)
                IsRectangle = false;
            } else if (py_ObstacleType.is(py_ObstacleType.attr("UNKNOWN"))) {
                // ToDo: after prediction method for dynamicObstacle has been implemented, remove return and use
                //  tempObstacle =  std::make_shared<dynamicObstacle>();
                std::cout << "Obstacle type is " << py_ObstacleType << std::endl;
                return 1;
            } else {
                std::cout << "Received obstacle type ( " << py_ObstacleType << " ) is not supported." << std::endl;
                return 1; // Don't know obstacle type
            }
        } else {
            std::cout << "Received obstacle role ( " << py_ObstacleRole << " ) is not supported." << std::endl;
            return 1;
        }

        //-----------------------------------------------------------
        // Generate values which are handled the same for all obstacle types
        // Note: Specific assignments might have to be added into if-structure above
        size_t temp_ID = py::cast<size_t>(py_singleObstacle.attr("obstacle_id"));
        tempObstacle->setId(temp_ID);

        //-----------------------------------------------------------
        // Get position: Different handling if position is uncertain (then instead of x,y value, we have a shape)
        double xPos = 0, yPos = 0;
        double UncertaintyAllDim = 0, UncertaintyLength = 0, UncertaintyWidth = 0;
        std::string temp_Uncertainty =
            py_singleObstacle.attr("initial_state").attr("position").get_type().attr("__name__").cast<std::string>();
        if (temp_Uncertainty == "ndarray") {
            // No uncertainty
            int i = 0;
            for (auto &elements : py_singleObstacle.attr("initial_state").attr("position")) {
                if (i == 0) {
                    xPos = elements.cast<double>();
                } else {
                    yPos = elements.cast<double>();
                }
                i++;
            }
        } else if (temp_Uncertainty == "Rectangle") {
            // Uncertainty is given with shape of rectangle
            int i = 0;
            for (auto &elements : py_singleObstacle.attr("initial_state").attr("position").attr("center")) {
                if (i == 0) {
                    xPos = elements.cast<double>();
                } else {
                    yPos = elements.cast<double>();
                }
                i++;
            }
            UncertaintyLength = py_singleObstacle.attr("initial_state").attr("position").attr("length").cast<double>();
            UncertaintyWidth = py_singleObstacle.attr("initial_state").attr("position").attr("width").cast<double>();
        } else if (temp_Uncertainty == "Circle") {
            // Uncertainty is given with shape of circle
            int i = 0;
            for (auto &elements : py_singleObstacle.attr("initial_state").attr("position").attr("center")) {
                if (i == 0) {
                    xPos = elements.cast<double>();
                } else {
                    yPos = elements.cast<double>();
                }
                i++;
            }
            // uncertainty of size is given by the diameter
            UncertaintyAllDim =
                2 * py_singleObstacle.attr("initial_state").attr("position").attr("radius").cast<double>();
        } else if (temp_Uncertainty == "Polygon") {
            std::cout << "Uncertainty type not included yet" << std::endl;
            // Todo: Implement old implementation from python (don't have shapely + how is ndaray stuctured
            // Python code:
            // minx, miny, maxx, maxy = item.initial_state.position._shapely_polygon.bounds
            // length_x = abs(maxx-minx)
            // length_y = abs(maxy-miny)
            // dynamicObj.setPosition(minx+length_x/2.0, miny+length/2.0)
            // position_uncertainty = math.sqrt(length_x**2+length_y**2)
        } else {
            std::cout << "Unknown uncertainty type for ID: " << temp_ID
                      << " (only circles, polygons and rectangles supported)" << std::endl;
            return 2; // Don't know uncertainty type
        }
        tempObstacle->setPosition(xPos, yPos); // set position

        //-----------------------------------------------------------
        // Use extracted uncertainties from above to
        std::unique_ptr<shape> tempShape(
            nullptr); // Empty pointer (specific object gets assigned depending on obstacle shape)

        // Get the shape of the obstacle in commonRoad
        std::string CommonroadShape =
            py_singleObstacle.attr("obstacle_shape").get_type().attr("__name__").cast<std::string>();

        // SPOT handles the shapes a little differently
        // Independently from the shape in Commonroad --> Pedestrians are Circles in SPOT, Vehicles are Rectangles
        if (IsRectangle) {
            // This means, that this obstacle is some kind of vehicle
            double RectLength = 0;
            double RectWidth = 0;
            double RawLength = 0;
            double RawWidth = 0;

            if (CommonroadShape == "Rectangle") {
                RawLength = py_singleObstacle.attr("obstacle_shape").attr("length").cast<double>();
                RawWidth = py_singleObstacle.attr("obstacle_shape").attr("width").cast<double>();

                // If there were uncertainties, one has to add these to length and width
                RectLength = RawLength + UncertaintyAllDim + UncertaintyLength;
                RectWidth = RawWidth + UncertaintyAllDim + UncertaintyWidth;
            } else if (CommonroadShape == "Circle") {
                std::cout << "Commonroad vehicles of shape circle currently not supported" << std::endl;
                return 5;
            } else if (CommonroadShape == "Polygon") {
                std::cout << "Obstacles with polygon shape currently not supported" << std::endl;
                // Todo This would basically be a bounding box = rectangle?
                return 4;
            } else {
                std::cout << "Unknown obstacle shape for ID: " << temp_ID
                          << " (only circles, polygons and rectangles supported)" << std::endl;
                return 3; // Don't know obstacle shape
            }

            tempShape = std::make_unique<rectangle>(RectLength, RectWidth, RawLength, RawWidth);
        } else {
            // This means that the obstacle is a pedestrian
            // Small corrections for uncertainties needed if circular shape is used
            UncertaintyAllDim = UncertaintyAllDim / 2.0; // Radius instead of diameter from before
            double UncertaintyRadius = sqrt(pow(UncertaintyLength, 2) + pow(UncertaintyWidth, 2)) / 2.0;
            double Radius = 0; // Radius assigned to circular shape

            if (CommonroadShape == "Rectangle") {
                double RawLength = py_singleObstacle.attr("obstacle_shape").attr("length").cast<double>();
                double RawWidth = py_singleObstacle.attr("obstacle_shape").attr("width").cast<double>();

                Radius = sqrt(pow(RawLength, 2) + pow(RawWidth, 2)) / 2.0 + UncertaintyAllDim + UncertaintyRadius;
            } else if (CommonroadShape == "Circle") {
                double RawRadius = py_singleObstacle.attr("obstacle_shape").attr("radius").cast<double>();

                Radius = RawRadius + UncertaintyAllDim + UncertaintyRadius + UncertaintyAllDim;
            } else if (CommonroadShape == "Polygon") {
                std::cout << "Obstacles with polygon shape currently not supported" << std::endl;
                // Todo This would basically be a bounding box = rectangle?
                return 4;
            } else {
                std::cout << "Unknown obstacle shape for ID: " << temp_ID
                          << " (only circles, polygons and rectangles supported)" << std::endl;
                return 3; // Don't know obstacle shape
            }

            // Center point can be assinged independent from Commonroad Shape (all use center attribute
            vertice CenterPoint; // Center point assigned to circular shape
            py::object pyCenter = py_singleObstacle.attr("obstacle_shape").attr("center");
            int XorY = 0; // Fo selection of x or y in struct
            for (auto &el : pyCenter) {
                // not possible to loop over struct --> use i as counter to differentiate
                if (XorY == 0) {
                    CenterPoint.x = el.cast<double>();
                } else {
                    CenterPoint.y = el.cast<double>();
                }
                XorY++;
            }
            tempShape = std::make_unique<circle>(Radius, CenterPoint);
        }
        tempObstacle->setShape(std::move(tempShape)); // Assign created shape to obstacle

        //-----------------------------------------------------------
        // Assign orientation (depending on uncertainty)
        if (py::hasattr(py_singleObstacle.attr("initial_state").attr("orientation"), "start") &&
            py::hasattr(py_singleObstacle.attr("initial_state").attr("orientation"), "end")) {
            // Uncertain orientation: Intervall is given
            double StartOrientation =
                py_singleObstacle.attr("initial_state").attr("orientation").attr("start").cast<double>();
            double EndOrientation =
                py_singleObstacle.attr("initial_state").attr("orientation").attr("end").cast<double>();
            double MeanOrientation = (StartOrientation + EndOrientation) / 2.0;

            tempObstacle->setOrientation(MeanOrientation);
            tempObstacle->setOrientationError(abs(MeanOrientation - StartOrientation));
        } else {
            // No uncertainty: get one value
            tempObstacle->setOrientation(py_singleObstacle.attr("initial_state").attr("orientation").cast<double>());
        }

        //-----------------------------------------------------------
        // Assign Velocity (depending on uncertainty)
        if (dynamicObstacle *tempDynamicObstacle = dynamic_cast<dynamicObstacle *>(tempObstacle.get())) {
            if (py::hasattr(py_singleObstacle.attr("initial_state").attr("velocity"), "start") &&
                py::hasattr(py_singleObstacle.attr("initial_state").attr("velocity"), "end")) {
                // Uncertain orientation: Intervall is given
                double StartVelocity =
                    py_singleObstacle.attr("initial_state").attr("velocity").attr("start").cast<double>();
                double EndVelocity =
                    py_singleObstacle.attr("initial_state").attr("velocity").attr("end").cast<double>();
                double MeanVelocity = (StartVelocity + EndVelocity) / 2.0;

                tempDynamicObstacle->setVelocity(MeanVelocity);
                tempDynamicObstacle->setVelocityError(abs(MeanVelocity - StartVelocity));
            } else {
                // No uncertainty: get one value
                tempDynamicObstacle->setVelocity(
                    py_singleObstacle.attr("initial_state").attr("velocity").cast<double>());
            }
        }

        //-----------------------------------------------------------
        // Set values which are handled the same for all obstacle types
        ObstacleContainer.emplace_back(tempObstacle);
    }

    return 0;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Use the information from the planning problem from Commonroad to define the egoVehicle
///
///     This function is called from the PythonInterface.cpp
///
/// \param[in] py_planningProblem = Commonroad version of a planningProblem
/// \param[in] tempEgo = create the egoVehicle and store it in this pointer
/// \note The functions inside the namesapce "TranslatePythonTypes" are only used by the python-interface
void TranslatePythonTypes::convertEgoVehicle(const py::list &py_planningProblem, std::shared_ptr<egoVehicle> tempEgo) {
    // The planning problem contains information about position, velocity and orientation of the egoVehicle
    // Note, that the information about the size of the rectangular shape is curently by default: width = 1,8 and length
    // = 4,5 To change these values: Use update function Also information about comfortable accelerations min/max should
    // be updated with updateScenario
    for (py::handle pyEgo : py_planningProblem) {
        // List should contain only one element (loop only one time)
        tempEgo->setId(pyEgo.attr("planning_problem_id").cast<size_t>());
        tempEgo->setVelocity(pyEgo.attr("initial_state").attr("velocity").cast<double>());
        tempEgo->setOrientation(pyEgo.attr("initial_state").attr("orientation").cast<double>());
        // py_planningProblem

        double xPos = 0, yPos = 0;
        int i = 0;
        for (auto &elements : pyEgo.attr("initial_state").attr("position")) {
            if (i == 0) {
                xPos = elements.cast<double>();
            } else {
                yPos = elements.cast<double>();
            }
            i++;
        }
        tempEgo->setPosition(xPos, yPos);
        std::unique_ptr<shape> tempShape =
            std::make_unique<rectangle>();       // Create rectangle with standard width (1,8) and length (4,5)
        tempEgo->setShape(std::move(tempShape)); // To change sizes use updateScenario //ToDo: is this best practise?
        // Acc_Comfort min and max also have to be change with updateScenario (default = 4 and -1)
    }
}