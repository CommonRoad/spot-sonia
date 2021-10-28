//######################################################################################################################
// DESCRIPTION: Implementation of the class "Scenario"
//######################################################################################################################

#include "Scenario.h"
#include "../geometry/GeometricOperations.h"
#include "../inputs/pugi_xml/pugixml.hpp"
#include "lanelets/LaneletOperations.h"
#include "obstacle/ObstacleOperations.h"
#include "obstacle/PassengerCar.h"
#include <ctime>
#include <memory>

// required for createPhantomObstacles
// ToDo: move
#pragma omp declare reduction(merge_segments: std::vector<p_segment> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))
#pragma omp declare reduction(merge_obstacles : std::vector<Obstacle*> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Constructor of Scenario class
///
///  Gets rvalue references and moves them to the Scenario variables.
///  Additionally, the lanes are created during construction.
///
/// \param[in] tempLanelet rvalue-Reference to container with vehicularLanelets (gets plundered)
/// \param[in] tempObstacle rvalue-Reference to container with obstacles (gets plundered)
/// \param[in] tempEgoCar rvalue-Reference to EgoVehicle pointer (gets plundered)
/// \param[in] tmpFieldOfView <b>[optional argument]</b> rvalue-Reference to FieldOfView pointer (gets plundered)
Scenario::Scenario(std::vector<std::shared_ptr<VehicularLanelet>> &&tempLanelet,
                   std::vector<std::shared_ptr<Obstacle>> &&tempObstacle, std::shared_ptr<EgoVehicle> &&tempEgoCar,
                   std::shared_ptr<std::vector<vertice>> &&tmpFieldOfView)
    : VehLaneletList(std::move(tempLanelet)), ObstacleList(std::move(tempObstacle)), EgoCar(std::move(tempEgoCar)),
      FieldOfView(std::move(tmpFieldOfView)) {
    PredictionDone = false;
    Scenario::timeInterval.startingTime = 0;
    Scenario::timeInterval.timeStep = 0;
    Scenario::timeInterval.ending = 0;
    Scenario::TimeElapsed = 0;

    // Only for debugging purposes (check if lanelets were created correctly with overloaded ostream)
#if 0
    std::cout << std::endl << "Given lanelets: " << std::endl;
    for(std::size_t i=0; i<VehLaneletList.size(); ++i)
    {
        std::cout << i+1 <<"-th Lanelet:" << std::endl;
        std::cout << *(VehLaneletList.at(i)) << std::endl;
    }
#endif

    Scenario::createLanesFromLanelets(); // the lanelets are structured into lanes
#if 0
    for(std::size_t i=0; i<LaneList.size(); ++i)
    {
        std::cout << i+1 <<"-th Lane:" << std::endl;
        std::cout << *(LaneList.at(i)) << std::endl;
    }
#endif
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Uses the information from the lanelets (member variable) to construct the lanes (also member)
///
///  Private member function, that is called by constructor and possibly also later after an update of the lanelets
///
void Scenario::createLanesFromLanelets() {
    // Get the starting points of the lanes (lanelets that don't have predecessor)
    std::vector<VehicularLanelet *> firstLanelets = Scenario::findLaneStarts();

    for (auto itv = firstLanelets.begin(); itv != firstLanelets.end(); itv++) {
        // set the VehicularLanelet properties of the ith first VehicularLanelet into the list
        std::shared_ptr<Lane> tempLaneObject = std::make_shared<Lane>();
        tempLaneObject->setLeftBorderVertices((*itv)->getLeftBorderVertices());
        tempLaneObject->setRightBorderVertices((*itv)->getRightBorderVertices());
        tempLaneObject->setAssemblingLanelets(std::vector<VehicularLanelet *>{(*itv)});
        // set speed limit for each Lane in m/s at each vertice
        std::vector<double> speedLim((*itv)->getLeftBorderVertices().size(), (*itv)->getSpeedLimit());
        tempLaneObject->setSpeedLimit(speedLim);
        tempLaneObject->setCenterVertices((*itv)->getCenterVertices());

        LaneList.emplace_back(std::move(tempLaneObject));
    }

    // The Lanelist contains the curret starting lanelets at this point (start different lanes for sure)
    // Go through current Lanes and add the successors of the last Lanelet
    // At a road fork: Copy the current Lane and add a new Lane at the end of the vector
    // The outer loop gets dynamically enlarged with additional road forks
    bool cycle = false;
    auto size = LaneList.size();
    for (std::vector<std::shared_ptr<Lane>>::size_type LaneIndex = 0; LaneIndex < size; ++LaneIndex) {
        // The number of successors indicate a road fork
        std::vector<VehicularLanelet *> LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors();
        int cycle_cnt = 0;
        while (!LastInLane.empty() && !cycle && cycle_cnt < 10000) {
            // Go backwards through vector (so that no new element is asserted before copying the lanes
            // This makes the copying approach a lot easier
            for (int k = LastInLane.size() - 1; k >= 0; k--) // need signed int (before used size_t)
            {
                // One successor (size() = 1) = continue through lanelets
                // Multiple successors (size() > 1) = first successor is the current Lane, the others build a new one
                // the new lanes contain all the previous information (is copied)
                if (k == 0) {
                    // Check if the Lanelet Id is already in the assembly (== cycle)
                    // TODO: this gets rerun after every outer loop, should be run only once and cycle attr for Lane
                    // should be saved
                    // FIXME: if LastInLane.at(1) would introduce a cycle, this would not be caught here?
                    // TODO: for DC, add method isLaneletAlready included
                    for (size_t i = 0; i < LaneList.at(LaneIndex)->getAssLanelets().size(); i++) {
                        if (LastInLane.at(k)->getId() == LaneList.at(LaneIndex)->getAssLanelets().at(i)->getId()) {
                            cycle = true;
                            //                            std::cout << "The cyclic adjacency of VehicularLanelet has
                            //                            been cut after one cycle!"
                            //                                      << std::endl;
                            break;
                        }
                    }
                    if (!cycle) {
                        LaneList.at(LaneIndex)->addAssemblingLanelet(LastInLane.at(k));
                        // Move the vertice information to Lane instance (note, that the first vertice should be and
                        // is ignored (shares it with previous Lanelet)
                        LaneList.at(LaneIndex)->addLeftBorderVertices(LastInLane.at(k)->getLeftBorderVerticesDirect());
                        LaneList.at(LaneIndex)->addRightBorderVertices(
                            LastInLane.at(k)->getRightBorderVerticesDirect());
                        LaneList.at(LaneIndex)->addCenterVertices(LastInLane.at(k)->getCenterVerticesDirect());

                        std::vector<double> speedlim(LastInLane.at(k)->getLeftBorderVertices().size() - 1,
                                                     LastInLane.at(k)->getSpeedLimit());
                        LaneList.at(LaneIndex)->addSpeedLimit(std::move(speedlim));
                    } else {
                        ++cycle_cnt;
                    }
                } else {
                    // Add the new lanes at the end of the list
                    std::shared_ptr<Lane> tempLaneObject = std::make_shared<Lane>();
                    tempLaneObject->copyLane(*(LaneList.at(LaneIndex).get()));

                    // For the new lanes: Copy previous Lane
                    // Already add the specific successor and push back as new Lane
                    tempLaneObject->addAssemblingLanelet(LastInLane.at(k));
                    // Move the vertice information to Lane instance (note, that the first vertice should be and
                    // is ignored (shares it with previous Lanelet)
                    tempLaneObject->addLeftBorderVertices(LastInLane.at(k)->getLeftBorderVerticesDirect());
                    tempLaneObject->addRightBorderVertices(LastInLane.at(k)->getRightBorderVerticesDirect());
                    tempLaneObject->addCenterVertices(LastInLane.at(k)->getCenterVerticesDirect());

                    std::vector<double> speedlim(LastInLane.at(k)->getLeftBorderVertices().size() - 1,
                                                 LastInLane.at(k)->getSpeedLimit());
                    LaneList.at(LaneIndex)->addSpeedLimit(std::move(speedlim));

                    // LaneList.emplace_back(std::move(tempLaneObject)); //push back fork
                    LaneList.insert(LaneList.begin() + LaneIndex + 1,
                                    std::move(tempLaneObject)); // Insert after current Lane
                    ++size;                                     // Added new Lane --> Outer loop is increased by one
                }
            }
            LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors(); // next successors
            // if no successor --> finished Lane (while loop condition met)
            // if one or more successor --> continue Lane
        }
        cycle = false;
        // continue building of next Lane
        if (size > 10000) {
            throw std::runtime_error(std::string(
                "Probably Infinite Loop because of the cyclic adjacency of VehicularLanelet, solution has not been "
                "implemented yet."));
        }
    }
}

// TODO alredy exists in ObstacleOperations
std::shared_ptr<Obstacle> Scenario::findObstacleById(const size_t &Id) {
    for (auto obstacle : Scenario::ObstacleList) {
        if (obstacle->getId() == Id) {
            return obstacle;
        }
    }

    return nullptr;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Get the stored list of lanes
///
///  The receiver is not allowed to change the values from the different Lane instances
///  This function is solely used for testing inside unit tests and shouldn't be used otherwise
///
std::vector<std::shared_ptr<Lane>> Scenario::getLaneList() const {
    // Later: std::vector<std::shared_ptr<const Lane>> Scenario::getLaneList() const
    // Ensure, that values of pointers cannot be changed by caller
    // std::vector<std::shared_ptr<const Lane>> returnLanes;
    // returnLanes.assign(Scenario::LaneList.begin(), Scenario::LaneList.end());
    // return returnLanes;
    // alternatively could also return a const reference to the member itself

    // For now: unitTests change Lane instances thus:
    return Scenario::LaneList;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Search the lanelets, that have no predecessors
///
///  The lanelets without predecessors mark beginnings of lanes.
///  This lanelets are thus the starting point for the building of the lanes.
///
std::vector<VehicularLanelet *> Scenario::findLaneStarts() const {
    std::vector<VehicularLanelet *> noPredLanelets;
    for (size_t i = 0; i < VehLaneletList.size(); i++) {
        if (VehLaneletList.at(i)->getPredecessors().empty()) // Lanelet has no predecessor
        {
            noPredLanelets.emplace_back(VehLaneletList.at(i).get());
        }
    }
    return noPredLanelets;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Create phantom obstacles at the edges of the field of view of the ego Vehicle
///
///     Phantom obstacles are created at all edges of the polygon Scenario::FieldOfView that intersect with the Lanelet
///     network.
///
///  \note This function has been copied from obstacle_operations.cpp and requires review! This function is still in
///  development.
std::vector<Obstacle *> Scenario::createPhantomObstacles(const std::vector<VehicularLanelet *> &lanelets,
                                                         const vertice pos, const double orientation,
                                                         polygon_type *egoM1) {
    std::vector<Obstacle *> phantomObstacles; // return object
    timeStruct timeHorizon = {0.0, 0.1, 1.0};

    /*
    // create FieldOfView as a polygon around the current state of the ego Vehicle
    std::vector<vertice> field_of_view = {
        vertice{(double)-param->sensorRange_longitudinal, (double)param->sensorRange_lateral},
        vertice{(double)-param->sensorRange_longitudinal / 2, (double)param->sensorRange_lateral / 2},
        vertice{(double)param->sensorRange_longitudinal / 2, (double)param->sensorRange_lateral / 2},
        vertice{(double)param->sensorRange_longitudinal, (double)param->sensorRange_lateral},
        vertice{(double)param->sensorRange_longitudinal, (double)-param->sensorRange_lateral},
        vertice{(double)param->sensorRange_longitudinal / 2, (double)-param->sensorRange_lateral / 2},
        vertice{(double)-param->sensorRange_longitudinal / 2, (double)-param->sensorRange_lateral / 2},
        vertice{(double)-param->sensorRange_longitudinal, (double)-param->sensorRange_lateral}};
    field_of_view = rotateAndTranslateVertices(field_of_view, pos, orientation); // transform into ego coordinates
    */

    assert(Scenario::FieldOfView && "field_of_view is empty");
    // todo: it seems that Scenario::FieldOfView must be ordered clock-wise; test this condition here

    size_t i;
    linestring_t sensorLine;
    sensorLine.resize(Scenario::FieldOfView->size() + 1);
    for (i = 0; i < Scenario::FieldOfView->size(); i++) {
        sensorLine[i] = point_type((*Scenario::FieldOfView)[i].x, (*Scenario::FieldOfView)[i].y);
    }
    sensorLine.back() = point_type((*Scenario::FieldOfView)[0].x, (*Scenario::FieldOfView)[0].y);

    // intersect sensor range with Lanelet network
    std::vector<p_segment> phantomSegments;
#pragma omp parallel for schedule(guided) private(i) reduction(merge_segments : phantomSegments)
    for (i = 0; i < lanelets.size(); i++) {
        boost::geometry::validity_failure_type failure;
        if (boost::geometry::is_valid(lanelets[i]->getOuterPolygon(), failure)) {
            multi_linestring_type intersection;
            boost::geometry::intersection(lanelets[i]->getOuterPolygon(), sensorLine, intersection);

            for (size_t j = 0; j < intersection.size(); j++) {
                for (size_t k = 0; k < intersection[j].size() - 1; k++) {
                    p_segment temp;
                    temp.segment = segment_t{point_type(intersection[j][k]), point_type(intersection[j][k + 1])};
                    temp.laneletPtr = lanelets[i];

                    phantomSegments.emplace_back(temp);
                }
            }
        }
    }

    phantomObstacles.reserve(phantomSegments.size());
#pragma omp parallel for schedule(guided) private(i) reduction(merge_obstacles : phantomObstacles)
    for (i = 0; i < phantomSegments.size(); i++) {
        // calculate direction perpendicular to the line segment
        double orientation = std::atan2(phantomSegments[i].segment.second.y() - phantomSegments[i].segment.first.y(),
                                        phantomSegments[i].segment.second.x() - phantomSegments[i].segment.first.x());

        double laneletOrientation = calcAngleOfVerticesAtPosition(
            phantomSegments[i].laneletPtr->getCenterVertices(),
            vertice{(phantomSegments[i].segment.second.x() + phantomSegments[i].segment.first.x()) / 2.0,
                    (phantomSegments[i].segment.second.y() + phantomSegments[i].segment.first.y()) / 2.0});

        if (M_PI - std::abs(std::abs((orientation - M_PI / 2.0) - laneletOrientation) - M_PI) < M_PI / 4.0) {
            PassengerCar *car = new PassengerCar();

            vertice areaSegment;
            areaSegment.x = phantomSegments[i].segment.first.x() - phantomSegments[i].segment.second.x();
            areaSegment.y = phantomSegments[i].segment.first.y() - phantomSegments[i].segment.second.y();

            double length = std::cos(laneletOrientation) * areaSegment.x - std::sin(laneletOrientation) * areaSegment.y;
            double width = std::sin(laneletOrientation) * areaSegment.x + std::cos(laneletOrientation) * areaSegment.y;

            if (length < 3) {
                length = 3;
            }
            if (width < 1) {
                width = 1;
            }

            car->setPosition((phantomSegments[i].segment.first.x() + phantomSegments[i].segment.second.x()) / 2.0,
                             (phantomSegments[i].segment.first.y() + phantomSegments[i].segment.second.y()) / 2.0);

            car->getGeoShape().setLength(length);
            car->getGeoShape().setWidth(width);

            double laneletSpeedLimit = phantomSegments[i].laneletPtr->getSpeedLimit();
            double speedLimit = std::min(laneletSpeedLimit * (1 + car->getSpeedingFactor()), car->getVmax());
            car->setVelocity(speedLimit / 2.0);
            car->setVelocityError(speedLimit / 2.0);
            car->setOrientation(laneletOrientation);
            car->setOrientationError(0.10473); // 6 degrees
            car->setId(i + 1);                 // TODO: not unique to existing obstacles
            if (car->possibleIntersection(egoM1, timeHorizon)) {
                phantomObstacles.emplace_back(car);
            }
        } else {
            Obstacle *staticObj = new Obstacle(true);

            double length = 0.01;
            double width =
                sqrt(std::pow(phantomSegments[i].segment.first.x() - phantomSegments[i].segment.second.x(), 2.0) +
                     std::pow(phantomSegments[i].segment.first.y() - phantomSegments[i].segment.second.y(), 2.0));

            if (length < 0.5) {
                length = 0.5;
            }
            if (width < 0.5) {
                width = 0.5;
            }

            staticObj->setPosition((phantomSegments[i].segment.first.x() + phantomSegments[i].segment.second.x()) / 2.0,
                                   (phantomSegments[i].segment.first.y() + phantomSegments[i].segment.second.y()) /
                                       2.0);

            staticObj->getGeoShape().setLength(length);
            staticObj->getGeoShape().setWidth(width);
            staticObj->setOrientation(orientation + M_PI / 2.0);
            staticObj->setId(i + 1);

            if (staticObj->possibleIntersection(egoM1, timeHorizon)) {
                phantomObstacles.emplace_back(staticObj);
            }
        }
    }
    phantomObstacles.shrink_to_fit();
    return phantomObstacles;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function is called to initiate an occupancy prediction
///
///  All necessary information is fed to Scenario upon constructions or is later updated
///
/// \param[in] StartTime Start time for which the occupancies shall be predicted
/// \param[in] TimeStep Intervall dt in timesteps
/// \param[in] EndTime End time, which is already scaled: TimeStep * NumberOfSteps + StartTime
/// \param[in] NumThreads Number of parallelized loops to improve temporal response
///
/// \returns Number that indicates if run was successful
///          0 = success
///          1 = ScenarioID not found
///          more returnvalues to be defined
/// \note The unit of the time is in TimeSteps (according to Commonroad_Definition)
uint8_t Scenario::doOccupancyPrediction(const float &GiveStartTime, const float &GiveTimeStep, const float &GiveEndTime,
                                        const int &NumThreads) {
    // Save parameters for verification (under which conditions was the prediction done
    Scenario::timeInterval.startingTime = GiveStartTime;
    Scenario::timeInterval.timeStep = GiveTimeStep;
    Scenario::timeInterval.ending = GiveEndTime;

    //std::cout << "Using Boost " << BOOST_VERSION / 100000 << "." // major version
    //          << BOOST_VERSION / 100 % 1000 << "."               // minor version
    //          << BOOST_VERSION % 100                             // patch level
    //          << std::endl;

    auto start = std::chrono::high_resolution_clock::now(); // Record start time

    //std::cout << "Number of obstacles: " << ObstacleList.size() << std::endl;
    //std::cout << "Number of lanelets: " << VehLaneletList.size() << std::endl;
    //std::cout << "Number of lanes: " << LaneList.size() << std::endl;

    omp_set_num_threads(NumThreads); // set number of threads for all regions which are parallelized with OpenMP

// Todo: Do this already when creating lanes?
#pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < LaneList.size(); i++) {
        LaneList[i]->calculateShortestPath();
        LaneList[i]->constructOuterPolygon();
        LaneList[i]->calcCenterVerticesDistances();
        LaneList[i]->calcMaxSpeedLimit();
    }

    // todo: Clarify what should be done where: Completeley rework given parameters + make more clear, when pointer
    // values are changed
    // The given pointers should be const std::vector <const std::shared_ptr<const Lane>> if they only read
    // (Don't allow subfunctions to change values if not needed --> Use const): Part of level 2 architecture change

    // Todo: Remove conversion
    std::vector<Lane *> TempLanelist; // Temporary conversion solution (should later be fixed)
    for (auto &LanePtr : LaneList) {
        TempLanelist.push_back(
            LanePtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    std::vector<VehicularLanelet *> TempLaneletlist; // Temporary conversion solution (should later be fixed)
    for (auto &LaneletPtr : VehLaneletList) {
        TempLaneletlist.push_back(
            LaneletPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    std::vector<Obstacle *> TempObstacleList;
    for (auto &ObstPtr : ObstacleList) {
        TempObstacleList.push_back(
            ObstPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }
    Vehicle *egoVehicleObj = &(EgoCar->getVehicleObj());

    // add phantom obstacles to scenario
    if (Scenario::FieldOfView) {
        mpolygon_t egoPolygonM1; // acceleration based occupancy of the ego Vehicle of the whole time horizon
        EgoCar->M1_fast(timeStruct{0.0, timeInterval.ending, timeInterval.ending}, &egoPolygonM1);
        std::vector<Obstacle *> phantomObstacles;
        phantomObstacles = Scenario::createPhantomObstacles(TempLaneletlist,
                                                            vertice{egoVehicleObj->getXpos(), egoVehicleObj->getYpos()},
                                                            egoVehicleObj->getOrientation(), &egoPolygonM1[0]);
        std::cout << "Created " << phantomObstacles.size() << " phantom obstacles" << std::endl;
        for (auto &phantomObstacle : phantomObstacles) {
            ObstacleList.emplace_back(phantomObstacle);  // TODO: is this a shared_ptr?
            TempObstacleList.push_back(phantomObstacle); // TODO: raw pointers should only be a temporary solution
        }
    }

    // Update ego Vehicle properties
    egoVehicleObj->manageConstraints();
    egoVehicleObj->updateInLane(TempLanelist);
    // egoVehicleObj->updateInLanelets(TempLaneletlist);
    EgoCar->calcTrajectory(timeInterval);
    EgoCar->calcM3Bound(TempObstacleList, timeInterval);
    // EgoCar->constantVelocityPrediction(timeInterval); //Todo is included in some test cases --> should do here too?

    mpolygon_t unionLanelets = unify_lanelets(TempLaneletlist);

    auto finish = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = finish - start;
    //std::cout << "Elapsed time setup: " << elapsed.count() << " s\n";
    start = std::chrono::high_resolution_clock::now();

// compute the occupancy for all obstacles in the map for the time interval
// parallelize the prediction of each Obstacle
#pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < ObstacleList.size(); i++) {
        ObstacleList[i]->updateInLane(TempLanelist); // Needed?
        ObstacleList[i]->manageConstraints();
        ObstacleList[i]->computeOccupancyCore(TempLaneletlist, TempLanelist, timeInterval, EgoCar.get(), unionLanelets);

        // Todo rewrite underlying functions so that they use std::vector<unique_ptr<const T>> vec
    }

    finish = std::chrono::high_resolution_clock::now();
    elapsed = finish - start;
    //std::cout << "Elapsed time prediction: " << elapsed.count() << " s\n\n";

    PredictionDone = true;
    TimeElapsed = elapsed.count();
    return 0;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Updates properties of a Scenario according to UpdateParams map by calling Obstacle::updateProperties()
///
/// \param[in] UpdateParams Nested map with three levels: ObstacleType -> ObstacleId -> (ObstacleParameterName, Value)
///
/// ObstacleType: any Obstacle class (defined in src/world/Obstacle)
/// ObstacleId: (positive) ID of Obstacle or 0 to update all obstacles (of given type)
/// (ObstacleParameterName, Value): see Obstacle::updateProperties() for supported properties
///
/// An example for the structure of the update map:
///
///     UpdateParams = {
///         "Vehicle": {
///             58: {
///                 "v_max": 100.0,
///                 "compute_occ_m3": False
///             }
///         },
///         "Pedestrian": {
///             0: {
///                 "notOnRoad": False
///             }
///         }
///     }
///
/// \returns Number that indicates if update was successful
///          0 = success
///          1 = Obstacle for given type and/or id not found
///          2 = Obstacle property not found
///          more return values to be defined
uint8_t Scenario::updateProperties(
    const std::map<std::string, std::map<size_t, std::map<std::string, std::variant<bool, float>>>> &UpdateMap) {
    for (auto const &[ObstacleType, UpdateMapById] : UpdateMap) {
        for (auto const &[ObstacleId, UpdatePair] : UpdateMapById) {
            if (ObstacleType == "EgoVehicle") {
//                std::cout << "updating EgoVehicle properties\n";
//                Vehicle *vehicleObj = &(EgoCar->getVehicleObj());
                uint8_t EgoVehicleUpdateResult = EgoCar->updateProperties(UpdatePair);
                if (EgoVehicleUpdateResult > 0) {
                    return EgoVehicleUpdateResult;
                }
            } else if (ObstacleId > 0) {
                std::shared_ptr<Obstacle> obstacle = Scenario::findObstacleById(ObstacleId);
                if (!obstacle || !isObstacleTypeOfClass(obstacle, ObstacleType)) {
                    std::cout << "Cannot update, since obstacle with ID " << std::to_string(ObstacleId)
                              << " and of type " << ObstacleType << " not found!" << std::endl;
                    return 1;
                }
                uint8_t ObstacleUpdateResult = obstacle->updateProperties(UpdatePair);
                if (ObstacleUpdateResult > 0) {
                    return ObstacleUpdateResult;
                }
            } else if (ObstacleId == 0) { // change UpdatePair for all obstacles of ObstacleType
                bool ObstacleTypeExists = false;
                for (auto &obstacle : Scenario::ObstacleList) {
                    if (!isObstacleTypeOfClass(obstacle, ObstacleType)) {
                        continue;
                    }
                    ObstacleTypeExists = true;
                    uint8_t ObstacleUpdateResult = obstacle->updateProperties(UpdatePair);
                    // std::cout << "updated obstacle " << std::to_string(obstacle->getId()) << " of type "
                    //          << typeid(*obstacle).name() << '\n'; // only for debugging
                    if (ObstacleUpdateResult > 0) {
                        return ObstacleUpdateResult;
                    }
                }
                if (!ObstacleTypeExists) {
                    std::cout << "Warning in Scenario::updateProperties: No Obstacle of type " << ObstacleType
                              << " found! All parameters for this type have been skipped." << std::endl;
                    // function does not return here to accept a general applicable UpdateMap
                }
            } else {
                std::cout << "Obstacle ID must be positive. Alternatively, use 0 to update all obstacles." << std::endl;
                return 1;
            }
        }
    }
    return 0;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Read out the occupancyMatrices from the different obstacles
///
///  Stores the occupancy predictions of all the obstacles inside a vector of tuples
///  Tuple consists of Obstacle Id and the prediction
///
/// \returns std::vector, that contains tuples of ObstacleIds and their occupancies as occTypes
///          (sorted by lanes and timesteps)
std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>> Scenario::getOccupcancyMatrices() const {
    if (PredictionDone) {
        std::vector<std::tuple<size_t, const std::vector<std::vector<occTypes>> *>> tempTupleList;
        for (auto it = ObstacleList.begin(); it != ObstacleList.end(); ++it) {
            tempTupleList.emplace_back(std::make_tuple((*it)->getId(), (*it)->getOccupancyMatrixPtr()));
        }
        return tempTupleList; // todo: Check if this can be done more efficiently / If it makes more sense to return
                              // other information
    }
    std::cout << "No prediction was done for the selected scenario" << std::endl;
    return {}; // Return empty std::vector
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Small function that converts template values to strings
template <typename T> std::string ToString(T const &in_val) { return std::to_string(in_val); }

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Moved from output/commonroad/writeToXML
void Scenario::writeToXML(const std::string &xmlFile) {
    float timeStepSize = timeInterval.timeStep;

    // get date
    time_t t = time(0); // get time now
    struct tm *now = localtime(&t);
    // construct string from given int data
    std::string date = std::to_string(now->tm_year + 1900);
    date += "-";
    date += std::to_string(now->tm_mon + 1);
    date += "-";
    date += std::to_string(now->tm_mday);

    // create new xml document
    pugi::xml_document doc;

    // add node
    pugi::xml_node commonRoad = doc.append_child("commonRoad");

    // add attributes to commonroad root node
    commonRoad.append_attribute("benchmarkID") = xmlFile.c_str();
    commonRoad.append_attribute("commonRoadVersion") = "2018b";
    commonRoad.append_attribute("date") = date.c_str();
    timeStepSize = floor(timeStepSize * 100.00 + 0.5) / 100.00; // round to two decimal places
    commonRoad.append_attribute("timeStepSize") =
        timeStepSize; // ToDo: precision is not defined; set precision using
                      // https://stackoverflow.com/questions/47533234/pugi-xml-how-to-set-the-precision-for-float-numbers
    commonRoad.append_attribute("author") = "Markus Koschi";
    commonRoad.append_attribute("affiliation") = "Technical University of Munich, Germany";
    commonRoad.append_attribute("source") = "Set-based Prediction of Traffic Participants (SPOT)";
    commonRoad.append_attribute("tags") = "";

    // write lanelets
    for (size_t i = 0; i < VehLaneletList.size(); i++) {
        // add Lanelet node with id
        pugi::xml_node curLanelet = commonRoad.append_child("lanelet");
        curLanelet.append_attribute("id") = VehLaneletList[i]->getId();

        // add left bound vertices
        pugi::xml_node leftBound = curLanelet.append_child("leftBound");
        for (size_t j = 0; j < VehLaneletList[i]->getLeftBorderVertices().size(); j++) {
            pugi::xml_node point = leftBound.append_child("point");
            vertice curVertice = VehLaneletList[i]->getLeftBorderVertices()[j];
            pugi::xml_node x = point.append_child("x");
            x.append_child(pugi::node_pcdata).set_value(ToString(curVertice.x).c_str());
            pugi::xml_node y = point.append_child("y");
            y.append_child(pugi::node_pcdata).set_value(ToString(curVertice.y).c_str());
        }

        // add right bound vertices
        pugi::xml_node rightBound = curLanelet.append_child("rightBound");
        for (size_t j = 0; j < VehLaneletList[i]->getRightBorderVertices().size(); j++) {
            pugi::xml_node point = rightBound.append_child("point");
            vertice curVertice = VehLaneletList[i]->getRightBorderVertices()[j];
            pugi::xml_node x = point.append_child("x");
            x.append_child(pugi::node_pcdata).set_value(ToString(curVertice.x).c_str());
            pugi::xml_node y = point.append_child("y");
            y.append_child(pugi::node_pcdata).set_value(ToString(curVertice.y).c_str());
        }

        // add predecessors
        for (size_t j = 0; j < VehLaneletList[i]->getPredecessors().size(); j++) {
            pugi::xml_node predecessor = curLanelet.append_child("predecessor");
            predecessor.append_attribute("ref") = VehLaneletList[i]->getPredecessors()[j]->getId();
        }

        // add successors
        for (size_t j = 0; j < VehLaneletList[i]->getSuccessors().size(); j++) {
            pugi::xml_node successor = curLanelet.append_child("successor");
            successor.append_attribute("ref") = VehLaneletList[i]->getSuccessors()[j]->getId();
        }

        // add adjacent left Lanelet
        if (VehLaneletList[i]->getAdjacentLeft().size() != 0) {
            pugi::xml_node adjacentLeft = curLanelet.append_child("adjacentLeft");
            adjacentLeft.append_attribute("drivingDir") = VehLaneletList[i]->getAdjacentLeftDir().c_str();
            adjacentLeft.append_attribute("ref") = VehLaneletList[i]->getAdjacentLeft()[0]->getId();
        }

        // add adjacent right Lanelet
        if (VehLaneletList[i]->getAdjacentRight().size() != 0) {
            pugi::xml_node adjacentRight = curLanelet.append_child("adjacentRight");
            adjacentRight.append_attribute("drivingDir") = VehLaneletList[i]->getAdjacentRightDir().c_str();
            adjacentRight.append_attribute("ref") = VehLaneletList[i]->getAdjacentRight()[0]->getId();
        }

        // add speed limit
        pugi::xml_node speedLimit = curLanelet.append_child("speedLimit");
        speedLimit.append_child(pugi::node_pcdata).set_value(ToString(VehLaneletList[i]->getSpeedLimit()).c_str());
    }

    // write dynamic obstacles (always write them, leave out occupancy if prediction is not done)
    for (size_t i = 0; i < ObstacleList.size(); i++) {
        // add Lanelet node with id
        pugi::xml_node curObstacle = commonRoad.append_child("obstacle");
        curObstacle.append_attribute("id") = ObstacleList[i]->getId();

        // Go through Obstacle
        if (ObstacleList[i].get()->getIsStatic()) {
            pugi::xml_node role = curObstacle.append_child("role");
            role.append_child(pugi::node_pcdata).set_value("static");
            pugi::xml_node type = curObstacle.append_child("type");
            type.append_child(pugi::node_pcdata).set_value("parkedVehicle");
            pugi::xml_node occupancySet = curObstacle.append_child("occupancySet");
            pugi::xml_node occupancy = occupancySet.append_child("occupancy");
            pugi::xml_node shapeOfObstacle = occupancy.append_child("shape");
            pugi::xml_node poly = shapeOfObstacle.append_child("polygon");
            std::vector<std::vector<occTypes>> occupancyMatrix = ObstacleList[i]->getOccupancyMatrix();

            // Only create occupancy node if prediction has been made
            if (PredictionDone) {
                // add occupancy object vertices
                for (size_t m = 0; m < occupancyMatrix[0][0].vertices[0].outer().size(); m++) {
                    pugi::xml_node point = poly.append_child("point");
                    point_type tempVertice = occupancyMatrix[0][0].vertices[0].outer()[m];
                    pugi::xml_node x = point.append_child("x");
                    x.append_child(pugi::node_pcdata).set_value(ToString(tempVertice.x()).c_str());
                    pugi::xml_node y = point.append_child("y");
                    y.append_child(pugi::node_pcdata).set_value(ToString(tempVertice.y()).c_str());
                }
                pugi::xml_node time = occupancy.append_child("time");
                pugi::xml_node exact = time.append_child("exact");
                exact.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            }
        } else {

            pugi::xml_node role = curObstacle.append_child("role");
            role.append_child(pugi::node_pcdata).set_value("dynamic");

            if (dynamic_cast<Vehicle *>(ObstacleList[i].get())) {
                pugi::xml_node type = curObstacle.append_child("type");
                type.append_child(pugi::node_pcdata).set_value("car");
                pugi::xml_node shape_obst = curObstacle.append_child("shape");
                pugi::xml_node rect_shape = shape_obst.append_child("rectangle");
                pugi::xml_node length = rect_shape.append_child("length");
                length.append_child(pugi::node_pcdata)
                    .set_value(ToString(ObstacleList[i]->getGeoShape().getLength()).c_str());
                pugi::xml_node width = rect_shape.append_child("width");
                width.append_child(pugi::node_pcdata)
                    .set_value(ToString(ObstacleList[i]->getGeoShape().getWidth()).c_str());
                pugi::xml_node initial_st = curObstacle.append_child("initialState");
                pugi::xml_node pos = initial_st.append_child("position");
                pugi::xml_node point = pos.append_child("point");
                pugi::xml_node x = point.append_child("x");
                x.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getXpos()).c_str());
                pugi::xml_node y = point.append_child("y");
                y.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getYpos()).c_str());
                pugi::xml_node orientation = initial_st.append_child("orientation");
                pugi::xml_node exact1 = orientation.append_child("exact");
                exact1.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getOrientation()).c_str());
                pugi::xml_node velocity = initial_st.append_child("velocity");
                pugi::xml_node exact2 = velocity.append_child("exact");
                exact2.append_child(pugi::node_pcdata)
                    .set_value(ToString(dynamic_cast<Vehicle *>(ObstacleList[i].get())->getVelocity()).c_str());
                pugi::xml_node time = initial_st.append_child("time");
                pugi::xml_node exact3 = time.append_child("exact");
                exact3.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            } else if (dynamic_cast<Pedestrian *>(ObstacleList[i].get())) {
                pugi::xml_node type = curObstacle.append_child("type");
                type.append_child(pugi::node_pcdata).set_value("Pedestrian");
                pugi::xml_node shape_obst = curObstacle.append_child("shape");
                pugi::xml_node circle_sh = shape_obst.append_child("circle");
                pugi::xml_node radius = circle_sh.append_child("radius");
                radius.append_child(pugi::node_pcdata)
                    .set_value(ToString(ObstacleList[i]->getGeoShape().getRadius()).c_str());
                pugi::xml_node initial_st = curObstacle.append_child("initialState");
                pugi::xml_node pos = initial_st.append_child("position");
                pugi::xml_node point = pos.append_child("point");
                pugi::xml_node x = point.append_child("x");
                x.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getXpos()).c_str());
                pugi::xml_node y = point.append_child("y");
                y.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getYpos()).c_str());
                pugi::xml_node orientation = initial_st.append_child("orientation");
                pugi::xml_node exact1 = orientation.append_child("exact");
                exact1.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getOrientation()).c_str());
                pugi::xml_node velocity = initial_st.append_child("velocity");
                pugi::xml_node exact2 = velocity.append_child("exact");
                exact2.append_child(pugi::node_pcdata)
                    .set_value(ToString(dynamic_cast<Pedestrian *>(ObstacleList[i].get())->getVelocity()).c_str());
                pugi::xml_node time = initial_st.append_child("time");
                pugi::xml_node exact3 = time.append_child("exact");
                exact3.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            }

            // Only create occupancy node if prediction has been made
            if (PredictionDone) {
                pugi::xml_node occupancySet = curObstacle.append_child("occupancySet");

                std::vector<std::vector<occTypes>> occupancyMatrix = ObstacleList[i]->getOccupancyMatrix();
                // add occupancy objects
                for (size_t k = 0; k < occupancyMatrix.size(); k++) {
                    pugi::xml_node occupancy = occupancySet.append_child("occupancy");
                    pugi::xml_node shapeOfObstacle = occupancy.append_child("shape");

                    for (size_t l = 0; l < occupancyMatrix[k].size(); l++) {
                        for (size_t n = 0; n < occupancyMatrix[k][l].vertices.size(); n++) {
                            if (occupancyMatrix[k][l].vertices[n].outer().empty()) {
                                continue;
                            }
                            pugi::xml_node poly = shapeOfObstacle.append_child("polygon");
                            for (size_t m = 0; m < occupancyMatrix[k][l].vertices[n].outer().size(); m++) {
                                pugi::xml_node point = poly.append_child("point");
                                point_type tempVertice = occupancyMatrix[k][l].vertices[n].outer()[m];
                                pugi::xml_node x = point.append_child("x");
                                x.append_child(pugi::node_pcdata).set_value(ToString(tempVertice.x()).c_str());
                                pugi::xml_node y = point.append_child("y");
                                y.append_child(pugi::node_pcdata).set_value(ToString(tempVertice.y()).c_str());
                            }
                        }
                    }

                    pugi::xml_node time = occupancy.append_child("time");
                    pugi::xml_node exact = time.append_child("exact");
                    exact.append_child(pugi::node_pcdata).set_value(ToString(k + 1).c_str());
                }
            }
        }
    }

    // TODO existing files are not overwritten
    std::string output_name = std::string(RESULTS) + "Output_";
    const std::string &temp = xmlFile;
    size_t found = temp.find_last_of('/');
    output_name += temp.substr(found + 1);
    output_name += ".xml";

    // Addition: Check if the directory exists: If not, the results folder is created
    // With C++17 can simply used std::filesystem for system independent check
    // Reverted: Assume results folder exists (otherwise only give an error)
    //
    // If one wants to readd possibilities to create directories with boost::filestystem:
    //#include <boost/filesystem.hpp> //For check if directory exists
    //+
    // Inside CmakeLists.txt: Add linker
    // find_package(Boost COMPONENTS system filesystem REQUIRED)
    // For Pybind: target_link_libraries(spot PRIVATE ${Boost_FILESYSTEM_LIBRARY}  ${Boost_SYSTEM_LIBRARY} )
    //    target_link_libraries(spot_exec  ${Boost_FILESYSTEM_LIBRARY} ${Boost_SYSTEM_LIBRARY})
    //    target_link_libraries(spot_test ${Boost_FILESYSTEM_LIBRARY} ${Boost_SYSTEM_LIBRARY} )
    //
    // const char* Path = "results/"; //output_name.c_str();
    // boost::filesystem::path CheckDir(Path);
    // if(!boost::filesystem::is_directory(CheckDir))
    //{
    //    std::cout << "Directory results doesn't exist" << std::endl;
    //    if(boost::filesystem::create_directory(CheckDir))
    //    {
    //        std::cout << "Directory Created: results/" << std::endl;
    //    }
    //    else
    //    {
    //        std::cout << "Error creating directory: results/" << std::endl;
    //        //Throw some kind of error in this case?
    //    }
    //}

    if (!doc.save_file(output_name.c_str())) {
        std::cout << "File couldn't be saved: Does the results directory exist?\n" << output_name.c_str() << std::endl;
    }
}

// Tests for const pointer to const value interaction
// const std::shared_ptr<const Lane> tester = LaneList[0]; //This does work
// const std::shared_ptr<const Lane> tester2 = tester;     //This does also work
// std::shared_ptr<Lane> tester3 = tester2;          //This obviously doesn't work
// std::shared_ptr<const Lane> tester3 = tester2;          //This works
// Note with C++11 the std::vector isn't allowed to hold const or references
// Other note: std::vector<unique_ptr<const T>> vec; is allowed -->Usable for other containers
