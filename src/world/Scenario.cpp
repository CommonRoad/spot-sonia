//######################################################################################################################
// DESCRIPTION: Implementation of the class "Scenario"
//######################################################################################################################

#include "Scenario.h"
#include "../geometry/geometricOperations.h"
#include "../geometry/rectangle.h"
#include "../inputs/pugi_xml/pugixml.hpp"
#include "lanelets/lanelet_operations.h"
#include "obstacle/obstacle_operations.h"
#include "obstacle/passengerCar.h"
#include "obstacle/staticObstacle.h"
#include "Journal.h"
#include <ctime>

// required for createPhantomObstacles
// ToDo: move
#pragma omp declare reduction(merge_segments: std::vector<p_segment> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))
#pragma omp declare reduction(merge_obstacles : std::vector<obstacle*> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Constructor of Scenario class
///
///  Gets rvalue references and moves them to the Scenario variables.
///  Additionally, the lanes are created during construction.
///
/// \param[in] tempLanelet rvalue-Reference to container with vehicularLanelets (gets plundered)
/// \param[in] tempDynObstacle rvalue-Reference to container with dynamicObstacles (gets plundered)
/// \param[in] tempEgoCar rvalue-Reference to egoVehicle pointer (gets plundered)
/// \param[in] tmpFieldOfView <b>[optional argument]</b> rvalue-Reference to FieldOfView pointer (gets plundered)
Scenario::Scenario(std::vector<std::shared_ptr<vehicularLanelet>> &&tempLanelet,
                   std::vector<std::shared_ptr<obstacle>> &&tempObstacle, std::shared_ptr<egoVehicle> &&tempEgoCar,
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
        std::cout << i+1 <<"-th lanelet:" << std::endl;
        std::cout << *(VehLaneletList.at(i)) << std::endl;
    }
#endif

    Scenario::createLanesFromLanelets(); // the lanelets are structured into lanes
#if 0
    for(std::size_t i=0; i<LaneList.size(); ++i)
    {
        std::cout << i+1 <<"-th lane:" << std::endl;
        std::cout << *(LaneList.at(i)) << std::endl;
    }
#endif
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Scenario::~Scenario() {
    // Smart pointers handle the destruction
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Uses the information from the lanelets (member variable) to construct the lanes (also member)
///
///  Private member function, that is called by constructor and possibly also later after an update of the lanelets
///
void Scenario::createLanesFromLanelets() {
    // Get the starting points of the lanes (lanelets that don't have predecessor)
    std::vector<vehicularLanelet *> firstLanelets = Scenario::findLaneStarts();

    for (auto itv = firstLanelets.begin(); itv != firstLanelets.end(); itv++) {
        // set the vehicularLanelet properties of the ith first vehicularLanelet into the list
        std::shared_ptr<lane> tempLaneObject = std::make_shared<lane>();
        tempLaneObject->setLeftBorderVertices((*itv)->getLeftBorder());
        tempLaneObject->setRightBorderVertices((*itv)->getRightBorder());
        tempLaneObject->setAssemblingLanelets(std::vector<vehicularLanelet *>{(*itv)});
        // set speed limit for each lane in m/s at each vertice
        std::vector<double> speedLim((*itv)->getLeftBorder().size(), (*itv)->getSpeedLimit());
        tempLaneObject->setSpeedLimit(speedLim);
        tempLaneObject->setCenterVertices((*itv)->getCenterVertices());

        LaneList.emplace_back(std::move(tempLaneObject));
    }

    // The Lanelist contains the curret starting lanelets at this point (start different lanes for sure)
    // Go through current Lanes and add the successors of the last lanelet
    // At a road fork: Copy the current lane and add a new lane at the end of the vector
    // The outer loop gets dynamically enlarged with additional road forks
    bool cycle = false;
    auto size = LaneList.size();
    for (std::vector<std::shared_ptr<lane>>::size_type LaneIndex = 0; LaneIndex < size; ++LaneIndex) {
        // The number of successors indicate a road fork
        std::vector<vehicularLanelet *> LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors();
        while (!LastInLane.empty() && !cycle) {
            // for (size_t k = 0; k < LastInLane.size(); k++)
            // Go backwards through vector (so that no new element is asserted before copying the lanes
            // This makes the copying approach a lot easier
            for (int k = LastInLane.size() - 1; k >= 0; k--) // need signed int (before used size_t)
            {
                // One successor (size() = 1) = continue through lanelets
                // Multiple successors (size() > 1) = first successor is the current lane, the others build a new one
                // the new lanes contain all the previous information (is copied)
                if (k == 0) {
                    // Check if the lanelet Id is already in the assembly (== cycle)
                    for (size_t i = 0; i < LaneList.at(LaneIndex)->getAssLanelets().size(); i++) {
                        if (LastInLane.at(k)->getId() == LaneList.at(LaneIndex)->getAssLanelets().at(i)->getId()) {
                            cycle = true;
                            std::cout << "The cyclic adjacency of vehicularLanelet has been cut after one cycle!"
                                      << std::endl;
                            break;
                        }
                    }
                    if (!cycle) {
                        LaneList.at(LaneIndex)->addAssemblingLanelet(LastInLane.at(k));
                        // Move the vertice information to lane instance (note, that the first vertice should be and
                        // is ignored (shares it with previous lanelet)
                        LaneList.at(LaneIndex)->addLeftBorderVertices(std::move(LastInLane.at(k)->getLeftBorder()));
                        LaneList.at(LaneIndex)->addRightBorderVertices(std::move(LastInLane.at(k)->getRightBorder()));
                        LaneList.at(LaneIndex)->addCenterVertices(std::move(LastInLane.at(k)->getCenter()));

                        std::vector<double> speedlim(LastInLane.at(k)->getLeftBorder().size() - 1,
                                                     LastInLane.at(k)->getSpeedLimit());
                        LaneList.at(LaneIndex)->addSpeedLimit(std::move(speedlim));
                    }
                } else {
                    // Add the new lanes at the end of the list
                    std::shared_ptr<lane> tempLaneObject = std::make_shared<lane>();
                    tempLaneObject->copyLane(*(LaneList.at(LaneIndex).get()));

                    // For the new lanes: Copy previous lane
                    // Already add the specific successor and push back as new lane
                    tempLaneObject->addAssemblingLanelet(LastInLane.at(k));
                    // Move the vertice information to lane instance (note, that the first vertice should be and
                    // is ignored (shares it with previous lanelet)
                    tempLaneObject->addLeftBorderVertices(std::move(LastInLane.at(k)->getLeftBorder()));
                    tempLaneObject->addRightBorderVertices(std::move(LastInLane.at(k)->getRightBorder()));
                    tempLaneObject->addCenterVertices(std::move(LastInLane.at(k)->getCenter()));

                    std::vector<double> speedlim(LastInLane.at(k)->getLeftBorder().size() - 1,
                                                 LastInLane.at(k)->getSpeedLimit());
                    LaneList.at(LaneIndex)->addSpeedLimit(std::move(speedlim));

                    // LaneList.emplace_back(std::move(tempLaneObject)); //push back fork
                    LaneList.insert(LaneList.begin() + LaneIndex + 1,
                                    std::move(tempLaneObject)); // Insert after current lane
                    ++size;                                     // Added new lane --> Outer loop is increased by one
                }
            }
            LastInLane = LaneList.at(LaneIndex)->getAssLanelets().back()->getSuccessors(); // next successors
            // if no successor --> finished lane (while loop condition met)
            // if one or more successor --> continue lane
        }
        cycle = false;
        // continue building of next lane
    }
}

std::shared_ptr<obstacle> Scenario::findObstacleById(const int &Id) {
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
///  The receiver is not allowed to change the values from the different lane instances
///  This function is solely used for testing inside unit tests and shouldn't be used otherwise
///
std::vector<std::shared_ptr<lane>> Scenario::getLaneList() const {
    // Later: std::vector<std::shared_ptr<const lane>> Scenario::getLaneList() const
    // Ensure, that values of pointers cannot be changed by caller
    // std::vector<std::shared_ptr<const lane>> returnLanes;
    // returnLanes.assign(Scenario::LaneList.begin(), Scenario::LaneList.end());
    // return returnLanes;
    // alternatively could also return a const reference to the member itself

    // For now: unitTests change lane instances thus:
    return Scenario::LaneList;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Search the lanelets, that have no predecessors
///
///  The lanelets without predecessors mark beginnings of lanes.
///  This lanelets are thus the starting point for the building of the lanes.
///
std::vector<vehicularLanelet *> Scenario::findLaneStarts() const {
    std::vector<vehicularLanelet *> noPredLanelets;
    for (size_t i = 0; i < VehLaneletList.size(); i++) {
        if (VehLaneletList.at(i)->getPredecessors().empty()) // lanelet has no predecessor
        {
            noPredLanelets.emplace_back(VehLaneletList.at(i).get());
        }
    }
    return noPredLanelets;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Create phantom obstacles at the edges of the field of view of the ego vehicle
///
///     Phantom obstacles are created at all edges of the polygon Scenario::FieldOfView that intersect with the lanelet
///     network.
///
///  \note This function is still in development.
std::vector<obstacle *> Scenario::createPhantomObstacles(const std::vector<vehicularLanelet *> &lanelets,
                                                         const vertice pos, const double orientation, parameters *param,
                                                         polygon_type *egoM1) {
    std::vector<obstacle *> phantomObstacles; // return object

    assert(Scenario::FieldOfView && "field_of_view is empty");
    // todo: it seems that Scenario::FieldOfView must be ordered clock-wise; test this condition here

    size_t i;
    linestring_t sensorLine;
    sensorLine.resize(Scenario::FieldOfView->size() + 1);
    for (i = 0; i < Scenario::FieldOfView->size(); i++) {
        sensorLine[i] = point_type((*Scenario::FieldOfView)[i].x, (*Scenario::FieldOfView)[i].y);
    }
    sensorLine.back() = point_type((*Scenario::FieldOfView)[0].x, (*Scenario::FieldOfView)[0].y);

    // intersect sensor range with lanelet network to obtain relevant line segments
    std::vector<p_segment> phantomSegments;
#pragma omp parallel for schedule(guided) private(i) reduction(merge_segments : phantomSegments)
    for (i = 0; i < lanelets.size(); i++) {
        boost::geometry::validity_failure_type failure;
        if (boost::geometry::is_valid(lanelets[i]->getOuterPolygon(), failure)) {
            multi_linestring_type intersection;
            boost::geometry::intersection(lanelets[i]->getOuterPolygon(), sensorLine, intersection);

            for (size_t j = 0; j < intersection.size(); j++) {
                // intersection[j] are only split due to intersection with sensorLine, but are physically connected.
                // if they (roughly) lie on a line, we combine them in one phantomSegment
                size_t begin = 0;
                size_t end = 2;
                while (end < intersection[j].size()) {
                    if (boost::geometry::distance(
                            point_type(intersection[j][end - 1]),
                            linestring_t{point_type(intersection[j][begin]), point_type(intersection[j][end])}) < 0.1) {
                        ++end;
                    } else {
                        p_segment temp;
                        temp.segment =
                            segment_t{point_type(intersection[j][begin]), point_type(intersection[j][end - 1])};
                        temp.laneletPtr = lanelets[i];
                        phantomSegments.emplace_back(temp);
                        begin = end - 1;
                        ++end;
                    }
                }
                p_segment temp;
                temp.segment = segment_t{point_type(intersection[j][begin]), point_type(intersection[j][end - 1])};
                temp.laneletPtr = lanelets[i];
                phantomSegments.emplace_back(temp);
            }
        }
    }

    // create phantom obstacles at line segments
    phantomObstacles.reserve(phantomSegments.size());
#pragma omp parallel for schedule(guided) private(i) reduction(merge_obstacles : phantomObstacles)
    for (i = 0; i < phantomSegments.size(); i++) {
        auto segmentCenter =
            vertice{(phantomSegments[i].segment.first.x() + phantomSegments[i].segment.second.x()) / 2.0,
                    (phantomSegments[i].segment.first.y() + phantomSegments[i].segment.second.y()) / 2.0};
        double segmentLength =
            sqrt(std::pow(phantomSegments[i].segment.first.x() - phantomSegments[i].segment.second.x(), 2.0) +
                 std::pow(phantomSegments[i].segment.first.y() - phantomSegments[i].segment.second.y(), 2.0));
        double segmentOrientation =
            std::atan2(phantomSegments[i].segment.second.y() - phantomSegments[i].segment.first.y(),
                       phantomSegments[i].segment.second.x() - phantomSegments[i].segment.first.x());
        double laneletOrientation =
            calcAngleOfVerticesAtPosition(phantomSegments[i].laneletPtr->getCenterVertices(), segmentCenter);
        double diffOrientation = M_PI - std::abs(std::abs(segmentOrientation - laneletOrientation) - M_PI);

        Journal::getJournal()->addLog(
            "phantom " + std::to_string(i) + ": " + ", segmentLength = " + std::to_string(segmentLength) + ", pos: (" +
            std::to_string(segmentCenter.x) + ", " + std::to_string(segmentCenter.y) + ")" + ", segmentOrientation = " +
            std::to_string(segmentOrientation) + ", laneletOrientation = " + std::to_string(laneletOrientation) +
            ", diffOrientation = " + std::to_string(diffOrientation) + ", diff for dynamic/static = " +
            std::to_string(M_PI - std::abs(std::abs((segmentOrientation - M_PI / 2.0) - laneletOrientation) - M_PI)));

        // TODO: determine relationship between reachable lanes of ego and phantom

        // check difference in orientation (perpendicular to the line segment) to decide whether the phantom obstacle
        // drives towards or away from the ego vehicle
        if (M_PI - std::abs(std::abs((segmentOrientation - M_PI / 2.0) - laneletOrientation) - M_PI) < M_PI / 4.0) {
            auto *car = new passengerCar(param->a_max_vehicles, param->a_long_max_vehicles, param->a_long_min_vehicles,
                                         param->v_max_vehicles, param->v_s_vehicles, param->speedingFactor,
                                         param->occM1_vehicles, param->occM2_vehicles, param->occM3_vehicles);

            double length = std::max(std::cos(diffOrientation) * segmentLength, 0.25); // in laneletOrientation
            double width =
                std::max(std::sin(diffOrientation) * segmentLength, 0.25); // perpendicular to laneletOrientation
            std::unique_ptr<shape> rect = std::make_unique<rectangle>(length, width);
            car->setPosition(segmentCenter.x, segmentCenter.y);
            car->setShape(std::move(rect));
            double laneletSpeedLimit = phantomSegments[i].laneletPtr->getSpeedLimit();
            double speedLimit = std::min(laneletSpeedLimit * (1 + car->getSpeedingFactor()), car->getVmax());
            car->setVelocity(speedLimit / 2.0);
            car->setVelocityError(speedLimit / 2.0);
            car->setOrientation(laneletOrientation);
            car->setOrientationError(0);
            car->setId(i + 1 + 50000000); // TODO: not unique to existing obstacles

            phantomObstacles.emplace_back(car);
        } else {
            auto *staticObj = new staticObstacle();

            double length = 0.25;                         // in laneletOrientation
            double width = std::max(segmentLength, 0.25); // perpendicular to laneletOrientation
            std::unique_ptr<shape> rect = std::make_unique<rectangle>(length, width);
            staticObj->setPosition(segmentCenter.x, segmentCenter.y);
            staticObj->setShape(std::move(rect));
            staticObj->setOrientation(segmentOrientation + M_PI / 2.0);
            staticObj->setId(i + 1 + 50000000); // TODO: not unique to existing obstacles

            phantomObstacles.emplace_back(staticObj);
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

    std::cout << "Using Boost " << BOOST_VERSION / 100000 << "." // major version
              << BOOST_VERSION / 100 % 1000 << "."               // minor version
              << BOOST_VERSION % 100                             // patch level
              << std::endl;

    auto start = std::chrono::high_resolution_clock::now(); // Record start time

    std::cout << "Number of obstacles: " << ObstacleList.size() << std::endl;
    std::cout << "Number of lanelets: " << VehLaneletList.size() << std::endl;
    std::cout << "Number of lanes: " << LaneList.size() << std::endl;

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
    // The given pointers should be const std::vector <const std::shared_ptr<const lane>> if they only read
    // (Don't allow subfunctions to change values if not needed --> Use const): Part of level 2 architecture change

    // Todo: Remove conversion
    std::vector<lane *> TempLanelist; // Temporary conversion solution (should later be fixed)
    for (auto &LanePtr : LaneList) {
        TempLanelist.push_back(
            LanePtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    std::vector<vehicularLanelet *> TempLaneletlist; // Temporary conversion solution (should later be fixed)
    for (auto &LaneletPtr : VehLaneletList) {
        TempLaneletlist.push_back(
            LaneletPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    std::vector<obstacle *> TempObstacleList;
    for (auto &ObstPtr : ObstacleList) {
        TempObstacleList.push_back(
            ObstPtr.get()); // Store raw pointers from share_ptrs (should only be a temporary solution)
    }

    // add phantom obstacles to scenario
    if (Scenario::FieldOfView) {
        parameters param;
        mpolygon_t egoPolygonM1; // acceleration based occupancy of the ego vehicle of the whole time horizon
        EgoCar->M1_fast(timeStruct{0.0, timeInterval.ending, timeInterval.ending}, &egoPolygonM1);
        std::vector<obstacle *> phantomObstacles;
        phantomObstacles =
            Scenario::createPhantomObstacles(TempLaneletlist, vertice{EgoCar->getXpos(), EgoCar->getYpos()},
                                             EgoCar->getOrientation(), &param, &egoPolygonM1[0]);
        std::cout << "Created " << phantomObstacles.size() << " phantom obstacles" << std::endl;
        for (auto &phantomObstacle : phantomObstacles) {
            ObstacleList.emplace_back(phantomObstacle);  // TODO: is this a shared_ptr?
            TempObstacleList.push_back(phantomObstacle); // TODO: raw pointers should only be a temporary solution
        }
    }

    // Update ego vehicle properties
    EgoCar->manageConstraints();
    EgoCar->updateInLane(TempLanelist);
    EgoCar->updateInLanelets(TempLaneletlist);
    EgoCar->calcTrajectory(timeInterval);
    EgoCar->calcM3Bound(TempObstacleList, timeInterval);
    // EgoCar->constantVelocityPrediction(timeInterval); //Todo is included in some test cases --> should do here too?

    mpolygon_t unionLanelets = unify_lanelets(TempLaneletlist);

    auto finish = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = finish - start;
    std::cout << "Elapsed time setup: " << elapsed.count() << " s\n";
    start = std::chrono::high_resolution_clock::now();

// compute the occupancy for all obstacles in the map for the time interval
// parallelize the prediction of each obstacle
#pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < ObstacleList.size(); i++) {
        ObstacleList[i]->updateInLane(TempLanelist); // Needed?
        ObstacleList[i]->manageConstraints();
        ObstacleList[i]->computeOccupancyCore(TempLaneletlist, TempLanelist, timeInterval, EgoCar.get(), unionLanelets);

        // Todo rewrite underlying functions so that they use std::vector<unique_ptr<const T>> vec
    }

    finish = std::chrono::high_resolution_clock::now();
    elapsed = finish - start;
    std::cout << "Elapsed time prediction: " << elapsed.count() << " s\n\n";

    PredictionDone = true;
    TimeElapsed = elapsed.count();
    return 0;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Updates properties of a Scenario according to UpdateParams map by calling obstacle::updateProperties()
///
/// \param[in] UpdateParams Nested map with three levels: ObstacleType -> ObstacleId -> (ObstacleParameterName, Value)
///
/// ObstacleType: any obstacle class (defined in src/world/obstacle)
/// ObstacleId: (positive) ID of obstacle or 0 to update all obstacles (of given type)
/// (ObstacleParameterName, Value): see obstacle::updateProperties() for supported properties
///
/// An example for the structure of the update map:
///
///     UpdateParams = {
///         "vehicle": {
///             58: {
///                 "v_max": 100.0,
///                 "compute_occ_m3": False
///             }
///         },
///         "pedestrian": {
///             0: {
///                 "notOnRoad": False
///             }
///         }
///     }
///
/// \returns Number that indicates if update was successful
///          0 = success
///          1 = obstacle for given type and/or id not found
///          2 = obstacle property not found
///          more return values to be defined
uint8_t Scenario::updateProperties(
    const std::map<std::string, std::map<size_t, std::map<std::string, std::variant<bool, float>>>> &UpdateMap) {
    for (auto const &[ObstacleType, UpdateMapById] : UpdateMap) {
        for (auto const &[ObstacleId, UpdatePair] : UpdateMapById) {
            if (ObstacleType == "egoVehicle") {
                uint8_t EgoVehicleUpdateResult = Scenario::EgoCar->updateProperties(UpdatePair);
                if (EgoVehicleUpdateResult > 0) {
                    return EgoVehicleUpdateResult;
                }
            } else if (ObstacleId > 0) {
                std::shared_ptr<obstacle> Obstacle = Scenario::findObstacleById(ObstacleId);
                if (!Obstacle || !isObstacleTypeOfClass(Obstacle, ObstacleType)) {
                    std::cout << "Cannot update, since obstacle with ID " << std::to_string(ObstacleId)
                              << " and of type " << ObstacleType << " not found!" << std::endl;
                    return 1;
                }
                uint8_t ObstacleUpdateResult = Obstacle->updateProperties(UpdatePair);
                if (ObstacleUpdateResult > 0) {
                    return ObstacleUpdateResult;
                }
            } else if (ObstacleId == 0) { // change UpdatePair for all obstacles of ObstacleType
                bool ObstacleTypeExists = false;
                for (auto &Obstacle : Scenario::ObstacleList) {
                    if (!isObstacleTypeOfClass(Obstacle, ObstacleType)) {
                        continue;
                    }
                    ObstacleTypeExists = true;
                    uint8_t ObstacleUpdateResult = Obstacle->updateProperties(UpdatePair);
                    // std::cout << "updated obstacle " << std::to_string(Obstacle->getId()) << " of type "
                    //          << typeid(*Obstacle).name() << '\n'; // only for debugging
                    if (ObstacleUpdateResult > 0) {
                        return ObstacleUpdateResult;
                    }
                }
                if (!ObstacleTypeExists) {
                    std::cout << "Warning in Scenario::updateProperties: No obstacle of type " << ObstacleType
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
///  Tuple consists of obstacle Id and the prediction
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
    if (now->tm_mon + 1 < 10) {
        date += "0";
    }
    date += std::to_string(now->tm_mon + 1);
    date += "-";
    if (now->tm_mday < 10) {
        date += "0";
    }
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
        // add lanelet node with id
        pugi::xml_node curLanelet = commonRoad.append_child("lanelet");
        curLanelet.append_attribute("id") = VehLaneletList[i]->getId();

        // add left bound vertices
        pugi::xml_node leftBound = curLanelet.append_child("leftBound");
        for (size_t j = 0; j < VehLaneletList[i]->getLeftBorder().size(); j++) {
            pugi::xml_node point = leftBound.append_child("point");
            vertice curVertice = VehLaneletList[i]->getLeftBorder()[j];
            pugi::xml_node x = point.append_child("x");
            x.append_child(pugi::node_pcdata).set_value(ToString(curVertice.x).c_str());
            pugi::xml_node y = point.append_child("y");
            y.append_child(pugi::node_pcdata).set_value(ToString(curVertice.y).c_str());
        }

        // add right bound vertices
        pugi::xml_node rightBound = curLanelet.append_child("rightBound");
        for (size_t j = 0; j < VehLaneletList[i]->getRightBorder().size(); j++) {
            pugi::xml_node point = rightBound.append_child("point");
            vertice curVertice = VehLaneletList[i]->getRightBorder()[j];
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

        // add adjacent left lanelet
        if (VehLaneletList[i]->getAdjacentLeft().size() != 0) {
            pugi::xml_node adjacentLeft = curLanelet.append_child("adjacentLeft");
            adjacentLeft.append_attribute("drivingDir") = VehLaneletList[i]->getAdjacentLeftDir().c_str();
            adjacentLeft.append_attribute("ref") = VehLaneletList[i]->getAdjacentLeft()[0]->getId();
        }

        // add adjacent right lanelet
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
        // add lanelet node with id
        pugi::xml_node curObstacle = commonRoad.append_child("obstacle");
        curObstacle.append_attribute("id") = ObstacleList[i]->getId();

        // Go through obstacle
        if (dynamic_cast<staticObstacle *>(ObstacleList[i].get())) {
            pugi::xml_node role = curObstacle.append_child("role");
            role.append_child(pugi::node_pcdata).set_value("static");
            pugi::xml_node type = curObstacle.append_child("type");
            type.append_child(pugi::node_pcdata).set_value("unknown");
            pugi::xml_node shapeOfObstacle = curObstacle.append_child("shape");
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
            }
            // empty initial state (since shape polygon already contains this information)
            pugi::xml_node initial_st = curObstacle.append_child("initialState");
            pugi::xml_node pos = initial_st.append_child("position");
            pugi::xml_node point = pos.append_child("point");
            pugi::xml_node x = point.append_child("x");
            x.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            pugi::xml_node y = point.append_child("y");
            y.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            pugi::xml_node orientation = initial_st.append_child("orientation");
            pugi::xml_node exact1 = orientation.append_child("exact");
            exact1.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            pugi::xml_node time = initial_st.append_child("time");
            pugi::xml_node exact3 = time.append_child("exact");
            exact3.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());

        } else if (dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())) {
            pugi::xml_node role = curObstacle.append_child("role");
            role.append_child(pugi::node_pcdata).set_value("dynamic");
            if (dynamic_cast<vehicle *>(ObstacleList[i].get())) {
                pugi::xml_node type = curObstacle.append_child("type");
                type.append_child(pugi::node_pcdata).set_value("car");
                pugi::xml_node shape_obst = curObstacle.append_child("shape");
                pugi::xml_node rect_shape = shape_obst.append_child("rectangle");
                pugi::xml_node length = rect_shape.append_child("length");
                length.append_child(pugi::node_pcdata)
                    .set_value(ToString(dynamic_cast<rectangle *>(ObstacleList[i]->getShape())->getLength()).c_str());
                pugi::xml_node width = rect_shape.append_child("width");
                width.append_child(pugi::node_pcdata)
                    .set_value(ToString(dynamic_cast<rectangle *>(ObstacleList[i]->getShape())->getWidth()).c_str());
                pugi::xml_node initial_st = curObstacle.append_child("initialState");
                pugi::xml_node pos = initial_st.append_child("position");
                pugi::xml_node point = pos.append_child("point");
                pugi::xml_node x = point.append_child("x");
                x.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getXpos()).c_str());
                pugi::xml_node y = point.append_child("y");
                y.append_child(pugi::node_pcdata).set_value(ToString(ObstacleList[i]->getYpos()).c_str());
                pugi::xml_node orientation = initial_st.append_child("orientation");
                if (ObstacleList[i]->getOrientationError() < 10e-6) { // TODO: intervals for other states + pedestrians
                    pugi::xml_node exact1 = orientation.append_child("exact");
                    exact1.append_child(pugi::node_pcdata)
                        .set_value(ToString(ObstacleList[i]->getOrientation()).c_str());
                } else {
                    pugi::xml_node intervalStart1 = orientation.append_child("intervalStart");
                    intervalStart1.append_child(pugi::node_pcdata)
                        .set_value(ToString(ObstacleList[i]->getOrientation() - ObstacleList[i]->getOrientationError())
                                       .c_str());
                    pugi::xml_node intervalEnd1 = orientation.append_child("intervalEnd");
                    intervalEnd1.append_child(pugi::node_pcdata)
                        .set_value(ToString(ObstacleList[i]->getOrientation() + ObstacleList[i]->getOrientationError())
                                       .c_str());
                }
                pugi::xml_node velocity = initial_st.append_child("velocity");
                if (dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())->getVelocityError() < 10e-6) {
                    pugi::xml_node exact2 = velocity.append_child("exact");
                    exact2.append_child(pugi::node_pcdata)
                        .set_value(
                            ToString(dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())->getVelocity()).c_str());
                } else {
                    pugi::xml_node intervalStart2 = velocity.append_child("intervalStart");
                    intervalStart2.append_child(pugi::node_pcdata)
                        .set_value(ToString(dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())->getVelocity() -
                                            dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())->getVelocityError())
                                       .c_str());
                    pugi::xml_node intervalEnd2 = velocity.append_child("intervalEnd");
                    intervalEnd2.append_child(pugi::node_pcdata)
                        .set_value(ToString(dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())->getVelocity() +
                                            dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())->getVelocityError())
                                       .c_str());
                }
                pugi::xml_node time = initial_st.append_child("time");
                pugi::xml_node exact3 = time.append_child("exact");
                exact3.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            } else if (dynamic_cast<pedestrian *>(ObstacleList[i].get())) {
                pugi::xml_node type = curObstacle.append_child("type");
                type.append_child(pugi::node_pcdata).set_value("pedestrian");
                pugi::xml_node shape_obst = curObstacle.append_child("shape");
                pugi::xml_node circle_sh = shape_obst.append_child("circle");
                pugi::xml_node radius = circle_sh.append_child("radius");
                radius.append_child(pugi::node_pcdata)
                    .set_value(ToString(dynamic_cast<circle *>(ObstacleList[i]->getShape())->getRadius()).c_str());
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
                    .set_value(ToString(dynamic_cast<dynamicObstacle *>(ObstacleList[i].get())->getVelocity()).c_str());
                pugi::xml_node time = initial_st.append_child("time");
                pugi::xml_node exact3 = time.append_child("exact");
                exact3.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
            }

            // Only create occupancy node if prediction has been made
            if (PredictionDone) {
                pugi::xml_node occupancySet = curObstacle.append_child("occupancySet");

                std::vector<std::vector<occTypes>> occupancyMatrix = ObstacleList[i]->getOccupancyMatrix();
                // add occupancy objetcs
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
                    pugi::xml_node intervalStart = time.append_child("intervalStart");
                    intervalStart.append_child(pugi::node_pcdata).set_value(ToString(k).c_str());
                    pugi::xml_node intervalEnd = time.append_child("intervalEnd");
                    intervalEnd.append_child(pugi::node_pcdata).set_value(ToString(k + 1).c_str());
                }
            }
        }
    }

    // write planning problem
    pugi::xml_node planningProblem = commonRoad.append_child("planningProblem");
    planningProblem.append_attribute("id") = EgoCar->getId();
    pugi::xml_node initial_st = planningProblem.append_child("initialState");
    pugi::xml_node pos = initial_st.append_child("position");
    pugi::xml_node point = pos.append_child("point");
    pugi::xml_node x = point.append_child("x");
    x.append_child(pugi::node_pcdata).set_value(ToString(EgoCar->getXpos()).c_str());
    pugi::xml_node y = point.append_child("y");
    y.append_child(pugi::node_pcdata).set_value(ToString(EgoCar->getYpos()).c_str());
    pugi::xml_node orientation = initial_st.append_child("orientation");
    pugi::xml_node exact1 = orientation.append_child("exact");
    exact1.append_child(pugi::node_pcdata).set_value(ToString(EgoCar->getOrientation()).c_str());
    pugi::xml_node velocity = initial_st.append_child("velocity");
    pugi::xml_node exact2 = velocity.append_child("exact");
    exact2.append_child(pugi::node_pcdata).set_value(ToString(EgoCar->getVelocity()).c_str());
    pugi::xml_node time1 = initial_st.append_child("time");
    pugi::xml_node exact3 = time1.append_child("exact");
    exact3.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
    pugi::xml_node yawRate = initial_st.append_child("yawRate");
    pugi::xml_node exact4 = yawRate.append_child("exact");
    exact4.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
    pugi::xml_node slipAngle = initial_st.append_child("slipAngle");
    pugi::xml_node exact5 = slipAngle.append_child("exact");
    exact5.append_child(pugi::node_pcdata).set_value(ToString(0).c_str());
    pugi::xml_node goalState = planningProblem.append_child("goalState");
    pugi::xml_node time2 = goalState.append_child("time");
    pugi::xml_node intervalStart = time2.append_child("intervalStart");
    intervalStart.append_child(pugi::node_pcdata)
        .set_value(ToString(int((timeInterval.ending - timeInterval.timeStep) / timeInterval.timeStep)).c_str());
    pugi::xml_node intervalEnd = time2.append_child("intervalEnd");
    intervalEnd.append_child(pugi::node_pcdata)
        .set_value(ToString(int(timeInterval.ending / timeInterval.timeStep)).c_str());

    std::string output_name = "results/Output_";
    std::string temp = xmlFile;
    size_t found = temp.find_last_of("/");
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
        std::cout << "File couldn't be saved: Does the results directory exist?" << std::endl;
    }
}

// Tests for const pointer to const value interaction
// const std::shared_ptr<const lane> tester = LaneList[0]; //This does work
// const std::shared_ptr<const lane> tester2 = tester;     //This does also work
// std::shared_ptr<lane> tester3 = tester2;          //This obviously doesn't work
// std::shared_ptr<const lane> tester3 = tester2;          //This works
// Note with C++11 the std::vector isn't allowed to hold const or references
// Other note: std::vector<unique_ptr<const T>> vec; is allowed -->Usable for other containers
