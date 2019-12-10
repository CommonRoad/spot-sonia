#include "vehicle.h"

#include "../../geometry/geometricOperations.h"
#include "../../geometry/rectangle.h"
#include "../../prediction/occupancyCalculation.h"
#include "../lanelets/lanelet_operations.h"
#include "egoVehicle.h"
#include <boost/math/tools/precision.hpp>

#include <chrono>

#define DEBUG 0

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define max(a, b)                                                                                                      \
    ({                                                                                                                 \
        __typeof__(a) _a = (a);                                                                                        \
        __typeof__(b) _b = (b);                                                                                        \
        _a > _b ? _a : _b;                                                                                             \
    })

#define min(a, b)                                                                                                      \
    ({                                                                                                                 \
        __typeof__(a) _a = (a);                                                                                        \
        __typeof__(b) _b = (b);                                                                                        \
        _a < _b ? _a : _b;                                                                                             \
    })

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update a specific property of this vehicle.
///
///     See Scenario::updateProperties() for more information.
///
/// \param[in] name = Name of the property to be updated. The supported properties are:
///        - v_s
///        - constr_no_backward
///        - constr_no_lane_change
///        - compute_occ_m1
///        - compute_occ_m2
///        - compute_occ_m3
///        - compute_occ_static_interaction
///        - speedingFactor
///        - onlyInLane
///        - wheelbase
///        - alphaMax
/// \param[in] value = variant<bool, float> of the value that the property should be set to. Should contain a value
///                    that matches the property.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t vehicle::updateProperty(const std::string &name, const std::variant<bool, float> &value) {
    /*
     * As far as my limited knowledge goes, these have to be hardcoded since there is no reflection in C++.
     * These definitions can possibly also be done using a recursion loop in preprocessor statements or the boost
     * preprocessor library as well,
     * have a look at https://stackoverflow.com/questions/319328/how-to-write-a-while-loop-with-the-c-preprocessor
     */
    if (name == "v_s") {
        v_s = std::get<float>(value);
    } else if (name == "constr_no_backward") {
        constr_no_backward = std::get<bool>(value);
    } else if (name == "constr_no_lane_change") {
        constr_no_lane_change = std::get<bool>(value);
    } else if (name == "compute_occ_m1") {
        compute_occ_m1 = std::get<bool>(value);
    } else if (name == "compute_occ_m2") {
        compute_occ_m2 = std::get<bool>(value);
    } else if (name == "compute_occ_m3") {
        compute_occ_m3 = std::get<bool>(value);
    } else if (name == "compute_occ_static_interaction") {
        compute_occ_static_interaction = std::get<bool>(value);
    } else if (name == "speedingFactor") {
        speedingFactor = std::get<float>(value);
    } else if (name == "onlyInLane") {
        onlyInLane = std::get<bool>(value);
    } else if (name == "wheelbase") {
        wheelbase = std::get<float>(value);
    } else if (name == "maxSteeringAngle") {
        maxSteeringAngle = std::get<float>(value);
    } else {
        uint8_t result = dynamicObstacle::updateProperty(name, value);
        if (result) {
            return result;
        }
    }
    return 0;
}

double vehicle::getWheelbase() const { return wheelbase; }

double vehicle::getMaxSteeringAngle() const { return maxSteeringAngle; }

double vehicle::getVs() const { return v_s; }

bool vehicle::getConstrNoBackward() const { return constr_no_backward; }

bool vehicle::getConstrNoLaneChange() const { return constr_no_lane_change; }

bool vehicle::getConstrMaxSpeed() const { return constr_max_speed; }

bool vehicle::getConstrMaxEngine() const { return constr_max_engine; }

bool vehicle::getConstrMaxAcc() const { return constr_max_acc; }

bool vehicle::getOnlyInLane() const { return onlyInLane; }

double vehicle::getAccelerationLongitudinal() const { return long_acceleration; }

double vehicle::getAccelerationLongitudinalError() const { return long_acceleration_error; }

bool vehicle::getViolatedCvmaxLane() const { return violated_cvmax_lane; }

bool vehicle::getViolatedCengine() const { return violated_cengine; }

bool vehicle::getViolatedCback() const { return violated_cback; }

bool vehicle::getNoInitialLanelet() const { return no_initial_lanelet; }

void vehicle::setViolatedCvmaxLane(const bool val) { violated_cvmax_lane = val; }

void vehicle::setViolatedCengine(const bool val) { violated_cengine = val; }

void vehicle::setViolatedCamaxLon(const bool val) { violated_camax_lon = val; }

void vehicle::setViolatedCback(const bool val) { violated_cback = val; }

void vehicle::setVs(const double velo) { v_s = velo; }

void vehicle::setConstrNoBackward(const bool c) { constr_no_backward = c; }

void vehicle::setConstrNoLaneChange(const bool c) { constr_no_lane_change = c; }

void vehicle::setConstrMaxSpeed(const bool c) { constr_max_speed = c; }

void vehicle::setConstrMaxEngine(const bool c) { constr_max_engine = c; }

void vehicle::setConstrMaxAcc(const bool c) { constr_max_acc = c; }

void vehicle::setInRoadNetwork(const bool val) { in_road_network = val; }

void vehicle::setAccelerationLongitudinal(const double acc) { long_acceleration = acc; }

void vehicle::setAccelerationLongitudinalError(const double acc_error) { long_acceleration_error = acc_error; }

bool vehicle::getInRoadNetwork() const { return in_road_network; }

bool vehicle::getViolatedCamaxLon() const { return violated_camax_lon; }

const bool &vehicle::getCompute_Occ_M1() const { return compute_occ_m1; }

const bool &vehicle::getCompute_Occ_M2() const { return compute_occ_m2; }

const bool &vehicle::getCompute_Occ_M3() const { return compute_occ_m3; }

const bool &vehicle::getCompute_Occ_Static_Interaction() const { return compute_occ_static_interaction; }

void vehicle::setSpeedingFactor(const double factor) { speedingFactor = factor; }

double vehicle::getSpeedingFactor() const { return speedingFactor; }

void vehicle::setCompute_Occ_M1(const bool m1) { compute_occ_m1 = m1; }

void vehicle::setCompute_Occ_M2(const bool m2) { compute_occ_m2 = m2; }

void vehicle::setCompute_Occ_M3(const bool m3) { compute_occ_m3 = m3; }

void vehicle::setCompute_Occ_Static_Interaction(const bool interaction) { compute_occ_static_interaction = interaction; }

void vehicle::setOnlyInLane(const bool val) { onlyInLane = val; }

void vehicle::setWheelbase(const double wBase) { wheelbase = wBase; }

void vehicle::setMaxSteeringAngle(const double alpha) { maxSteeringAngle = alpha; }

void vehicle::setNoInitialLanelet(const bool val) { no_initial_lanelet = val; }

void vehicle::printParameters() {
    std::cout << "--- obstacle parameters of " << this->getId() << " ---" << std::endl;
    std::cout << "velocity: " << this->getVelocity() << std::endl;
    std::cout << "velocityError: " << this->getVelocityError() << std::endl;
    std::cout << "orientation: " << this->getOrientation() << std::endl;
    std::cout << "orientationError: " << this->getOrientationError() << std::endl;
    std::cout << "acceleration: " << this->getAcceleration() << std::endl;
    std::cout << "accelerationError: " << this->getAccelerationError() << std::endl;
    std::cout << "pos: " << this->getXpos() << " " << this->getYpos() << std::endl;
    std::cout << "offset: " << this->getOffset() << std::endl;
    std::cout << "wheelbase: " << this->getWheelbase() << std::endl;
    std::cout << "maxSteeringAngle: " << this->getMaxSteeringAngle() << std::endl;
    this->getShape()->printParameters();
}

void vehicle::updateParameters(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2,
                               bool &occM3) {
    // ToDo: remove this function if not required?
    v_s = vs;
    v_max = vmax;
    a_max = amax;
    a_max_long = amax;  // maximal longitudinal acceleration
    a_min_long = -amax; // minimal longitudinal acceleration
    constr_no_backward = true;
    constr_no_lane_change = true;
    compute_occ_m1 = occM1;
    compute_occ_m2 = occM2;
    compute_occ_m3 = occM3;
    speedingFactor = factor;
}

void vehicle::computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                                   timeStruct &timeInterval, obstacle *egoVehicle, mpolygon_t &unionLanelets,
                                   const std::vector<obstacle *> &obstacles) {

    /*
     * if the uncertainties of an obstacle for the current obstacle is too high we use
     * a state froma previous time stamp for calculations.
     * Therefore we have to add an offset to the time horizon
     */
    timeStruct obstacle_timeInterval = timeInterval;
    double offset = this->getOffset();
    if (offset > 0.0) {
        obstacle_timeInterval.startingTime += offset;
        obstacle_timeInterval.ending += offset;
    }

    mpolygon_t verticesM1;
    mpolygon_t verticesM2;
    mpolygon_t polygonShape;
    this->M1_fast(timeStruct{0.0, 0.0, 0.0}, &polygonShape); // hack to get shape of obstacle

    double shape_area = 0;
    if (!polygonShape.empty()) {
        shape_area = boost::geometry::area(polygonShape[0]);
    }

    size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);

    if (this->getCompute_Occ_M1()) {

        if (0) //(this->getVelocity() + this->getVelocityError() < 5 && this->getConstrNoBackward()) // currently
               // disabled
        {
            this->M1_accelerationBasedOccupancy_tRadius(obstacle_timeInterval, &verticesM1);
        } else {
            this->M1_accelerationBasedOccupancy(obstacle_timeInterval, &verticesM1);
        }
        this->setOccType(1);
    }

    size_t i, j, k, m; // iterators

    std::vector<size_t> reachableLanelets_ids;
    std::vector<vehicularLanelet *> inLanelet;
    std::vector<lane *> reachableLanes;
    std::vector<lane *> flippedLanes;

    bool v_adjacentLanelets = false; // are there adjacent lanelets

#if DEBUG == 1
    std::cout << std::endl
              << "in vehicle::computeOccupancyCore: getCompute_Occ_M3 is " << this->getCompute_Occ_M3()
              << " of obstacle " << this->getId() << std::endl;
#endif

    /*
     * find all Lane objects of the map which can be reached by the
     * obstacle according to the adjacency graph and contraint5
     * (only if ~constr_no_lane_change: the occupancy will be computed for all lanes)
     */
    if (this->getCompute_Occ_M1() || this->getCompute_Occ_M2() || this->getCompute_Occ_M3()) {

        // calculate big M1 for the whole time interval.
        mpolygon_t polygonM1;
        this->M1_fast(timeStruct{0.0, obstacle_timeInterval.ending, obstacle_timeInterval.ending}, &polygonM1);

        std::vector<vehicularLanelet *> intersectionLanelets;
        intersectionLanelets.reserve(lanelets.size());

        // get relevant lanelets by intersecting with M1 for the whole time horizon
        for (i = 0; i < lanelets.size(); i++) {
            if (boost::geometry::intersects(lanelets[i]->getOuterPolygon(), polygonM1[0])) {
                intersectionLanelets.emplace_back(lanelets[i]);
            }
        }

        intersectionLanelets.shrink_to_fit();
        reachableLanes.reserve(intersectionLanelets.size());

        bool inRoadNetwork = false; // boolean variable which determines if obstacle is in road network

        // get lanelets of position. The boolean variable flip indicates if the vehicle is performing an overtaking
        // maneuvre
        polygon_type vehicleCenter;
        boost::geometry::append(vehicleCenter.outer(), point_type(this->getXpos(), this->getYpos()));
        bool flip = findInLaneletByShape(&intersectionLanelets, &inLanelet, this, &inRoadNetwork,
                                         &polygonShape[0]); // &vehicleCenter);

        if (inRoadNetwork) {
            this->setInRoadNetwork(true);
        }

        // only considering lane flipping if constr_no_lane_change is disabled or obstacle is solely in lanelets with
        // opposite driving direction
        if (flip || !this->getConstrNoLaneChange()) {
            // flip lane functionality
            for (i = 0; i < inLanelet.size(); i++) {

                double laneletOrientation =
                    calcAngleOfVerticesAtPosition(inLanelet[i]->getCenter(), vertice{this->getXpos(), this->getYpos()});

                // flip lane if difference of orientation is larger than pi/2
                if (M_PI - std::abs(std::abs(this->getOrientation() - laneletOrientation) - M_PI) > M_PI / 2) {

                    if (inLanelet[i]->getAdjacentLeft().size() > 0 &&
                        inLanelet[i]->getAdjacentLeftDir() == "opposite") {
                        std::vector<lane *> laneletLanes = findLaneByLanelet(lanes, inLanelet[i]->getId());
                        inLanelet.emplace_back(inLanelet[i]->getAdjacentLeft()[0]);
                        for (k = 0; k < laneletLanes.size(); k++) {
                            lane *tempPointer = laneletLanes[k];
                            for (j = 0; j < tempPointer->getAssLanelets().size(); j++) {
                                reachableLanelets_ids.emplace_back(tempPointer->getAssLanelets()[j]->getId());
                            }

                            lane *temp = flipLane(tempPointer);
                            flippedLanes.emplace_back(temp);
                            reachableLanes.emplace_back(flippedLanes.back());
#if DEBUG == 1
                            std::cout << "lane " << tempPointer->getId() << " flipped for obstacle " << this->getId()
                                      << " in lanelet " << inLanelet[i]->getId() << std::endl;
#endif
                        }
                    }
                    inLanelet.erase(inLanelet.begin() + i);
                } else if (!this->getConstrNoLaneChange()) {
                    // if constr_no_lane_change is false the vehicle can change to a adjacent lane with opposite
                    // direction
                    if (inLanelet[i]->getAdjacentLeft().size() > 0 &&
                        inLanelet[i]->getAdjacentLeftDir() == "opposite") {
                        std::vector<lane *> laneletLanes =
                            findLaneByLanelet(lanes, inLanelet[i]->getAdjacentLeft()[0]->getId());
                        for (k = 0; k < laneletLanes.size(); k++) {
                            lane *tempPointer = laneletLanes[k];
                            for (j = 0; j < tempPointer->getAssLanelets().size(); j++) {
                                reachableLanelets_ids.emplace_back(tempPointer->getAssLanelets()[j]->getId());
                            }

                            lane *temp = flipLane(tempPointer);
                            flippedLanes.emplace_back(temp);

                            reachableLanes.emplace_back(flippedLanes.back());
#if DEBUG == 1
                            std::cout << "lane " << tempPointer->getId() << " flipped for obstacle " << this->getId()
                                      << " in lanelet " << inLanelet[i]->getId() << std::endl;
#endif
                        }
                    }
                }
            }
        }

        // if constriant three is valid, then reserve memory for vector. Otherwise, the size can not be estimated.
        if (this->getConstrNoBackward()) {
            reachableLanelets_ids.reserve(intersectionLanelets.size());
        }

        // get reachable lanes from current positon
        for (i = 0; i < inLanelet.size(); i++) {
            reachableLanelets_ids.emplace_back(inLanelet[i]->getId());

            // also add prdeccesors if constr_no_backward is violated (backwards driving not allowed)
            if (!this->getConstrNoBackward()) {
                for (j = 0; j < inLanelet[i]->getPredecessors().size(); j++) {
                    reachableLanelets_ids.emplace_back(inLanelet[i]->getPredecessors()[j]->getId());
                }
            }
            insertLaneFromLanelet(inLanelet[i], lanes, reachableLanes);
        }

        // get lane(s) of position
        for (i = 0; i < reachableLanes.size(); i++) {
            this->addInLane(reachableLanes[i]);
        }

        // get reachable lanes
        if (!this->getOnlyInLane()) {
            for (i = 0; i < inLanelet.size(); i++) {
                findAllReachableLaneletsAndLanes(inLanelet[i], &reachableLanelets_ids, intersectionLanelets,
                                                 reachableLanes, lanes, &v_adjacentLanelets);
            }
        } else {
            for (i = 0; i < intersectionLanelets.size(); i++) {
                reachableLanelets_ids.emplace_back(intersectionLanelets[i]->getId());
            }
            for (i = 0; i < this->getInLane().size(); i++) {
                for (j = 0; j < this->getInLane()[i]->getAssLanelets().size(); j++) {
                    if (!this->getInLane()[i]->getAssLanelets()[j]->getAdjacentLeft().empty()) {
                        if (this->getInLane()[i]->getAssLanelets()[j]->getAdjacentLeftDir() == "same") {
                            v_adjacentLanelets = true;
                            break;
                        }
                    }
                    if (!this->getInLane()[i]->getAssLanelets()[j]->getAdjacentRight().empty()) {
                        if (this->getInLane()[i]->getAssLanelets()[j]->getAdjacentRightDir() == "same") {
                            v_adjacentLanelets = true;
                            break;
                        }
                    }
                }
                if (v_adjacentLanelets) {
                    break;
                }
            }
        }

        /*
         * manage constr_max_speed (maximum speed of obstacle):
         * if speed of obstacle is higher than the speed limit * speeding
         * factor, increase speeding factor
         */
        if (!(this->getInLane().empty())) {
            if ((this->getVelocity() + this->getVelocityError()) >
                (this->getInLane().front()->getMaxSpeedLimit() * (1 + this->getSpeedingFactor()))) {

                std::cout << "id: " << this->getId()
                          << "this->getVelocity() + this->getVelocityError(): " << this->getVelocity()
                          << " v: " << this->getVelocityError()
                          << " lvamx: " << this->getInLane().front()->getMaxSpeedLimit() << std::endl;
                double speedingFactor_currently =
                    ((this->getVelocity() + this->getVelocityError()) / this->getInLane().front()->getMaxSpeedLimit()) -
                    1;
                this->setSpeedingFactor(speedingFactor_currently);

                this->setViolatedCvmaxLane(true); // set flag for violation of speedlimit constraint
            }
        }
        reachableLanes.shrink_to_fit();
        reachableLanelets_ids.shrink_to_fit();
    }

    // no M2 nor M3 calc if obstacle is not in a lanelet
    if (inLanelet.empty()) {
        // return M1 occupancies if obstacle is in road network (but not in a lanelet with approx. same orientation)
        if (lanelets.empty() || this->getInRoadNetwork()) {
            if (this->getInRoadNetwork()) {
                this->setNoInitialLanelet(true);
            }
            std::vector<std::vector<occTypes>> occMatrix = this->getOccupancyMatrix();
            occMatrix.resize(timeLength);

            timeStruct tInterval;
            for (size_t k = 0; k < timeLength; k++) {
                occMatrix[k].resize(1);
                tInterval.startingTime = timeInterval.startingTime + timeInterval.timeStep * k;
                tInterval.timeStep = timeInterval.timeStep;
                tInterval.ending = timeInterval.startingTime + (k + 1) * timeInterval.timeStep;
                occMatrix[k][0].timeInterval = tInterval;
                if (this->getCompute_Occ_M1()) {
                    occMatrix[k][0].vertices.emplace_back(verticesM1[k]);
                } else {
                    occMatrix[k][0].vertices.emplace_back(polygon_type{});
                }
            }
            this->setOccupancyMatrix(std::move(occMatrix));
#if DEBUG == 1
            std::cout << "Obstacle " << this->getId() << " is not in Lane. Only considering M1." << std::endl;
#endif
        } else {
#if DEBUG == 1
            std::cout << "Obstacle " << this->getId() << " is not in a Lane. This object is not considered."
                      << std::endl;
#endif
        }
        return;
    }

    this->setReachableLanes(reachableLanes);

    // initialise the new occupancy matrix
    std::vector<std::vector<occTypes>> occMatrix;
    occMatrix.resize(timeLength);
    for (i = 0; i < timeLength; i++) {
        occMatrix[i].resize(reachableLanes.size());
    }

    // get lane ids of ego vehicles for M3 calc
    std::vector<size_t> laneIds_egoVehicle(egoVehicle->getInLane().size());
    for (i = 0; i < egoVehicle->getInLane().size(); i++) {
        laneIds_egoVehicle[i] = egoVehicle->getInLane()[i]->getId();
    }

    rectangle *rect = dynamic_cast<rectangle *>(this->getShape());
    double minimalSize = rect->getLength() * rect->getWidth();
#if DEBUG == 1
    std::cout << "vehicle " << this->getId() << " has shape_area = " << shape_area
              << " and minimalSize = " << minimalSize << " with length = " << rect->getLength()
              << " and width = " << rect->getWidth() << std::endl;
#endif

    // compute occupancy for all reachable lanes
    for (i = 0; i < reachableLanes.size(); i++) {

#if DEBUG == 1
        std::cout << std::endl
                  << "starting for loop for reachableLanes " << reachableLanes[i]->getId()
                  << " containing the lanelets ";
        for (j = 0; j < reachableLanes[i]->getAssLanelets().size(); j++) {
            std::cout << reachableLanes[i]->getAssLanelets()[j]->getId() << ", ";
        }
        std::cout << std::endl;
#endif

        /*
         * M_2: compute the lane-following occupancy in the current lane
         * for each time interval (already cut with lane borders)
         * (maximum possible occupancy with maximum longitudinally
         * acceleration and deceleration along the shortest path through the lane)
         */
        mpolygon_t verticesM2;
        if (this->getCompute_Occ_M2()) {
            this->M2_laneFollowingOccupancy(reachableLanes[i], obstacle_timeInterval, &reachableLanelets_ids,
                                            &verticesM2);
            this->setOccType(2);
        }

        // M3 calc if current lane is in ego vehicle lane
        bool inEgo_Lane = false;
        size_t egoLane_idx = 0;
        for (egoLane_idx = 0; egoLane_idx < laneIds_egoVehicle.size(); egoLane_idx++) {
            if (laneIds_egoVehicle[egoLane_idx] == reachableLanes[i]->getId()) {
                inEgo_Lane = true;
                break;
            }
        }

        // M3: if current lane contains lanelets the egoVehicle can drive in (e.g. for road merges at intersections)
        bool inEgo_Lanelet = false;
        std::vector<vehicularLanelet *> egoVehicle_currentLanelets;
        std::vector<size_t> egoVehicle_lanelets_ids;
        if (!inEgo_Lane) {
            // get current lanelets of ego vehicle
            egoVehicle_currentLanelets = egoVehicle->getInLanelets();
#if DEBUG == 1
            std::cout << "egoVehicle_currentLanelets contains " << egoVehicle_currentLanelets.size()
                      << " lanelets from obstacle::getInLanelets()." << std::endl;
#endif

            // find all lanelets reachable from ego's current lanelets (via successors, not lateral)
            // ToDo: place this paragraph in separate function
            for (j = 0; j < egoVehicle_currentLanelets.size(); j++) {
                egoVehicle_lanelets_ids.emplace_back(egoVehicle_currentLanelets[j]->getId());
                // find successors based on occupancyCalculation::findAllReachableLaneletsAndLanes
                std::vector<vehicularLanelet *> stack;
                stack.emplace_back(egoVehicle_currentLanelets[j]);
                vehicularLanelet *laneletPointer;
                while (!stack.empty()) {
                    laneletPointer = stack.back();
                    stack.pop_back();
                    if (!laneletPointer->getSuccessors().empty()) {
                        for (k = 0; k < laneletPointer->getSuccessors().size(); k++) {
                            egoVehicle_lanelets_ids.emplace_back(laneletPointer->getSuccessors()[k]->getId());
                            stack.emplace_back(laneletPointer->getSuccessors()[k]);
#if DEBUG == 1
                            std::cout << "lanelet " << laneletPointer->getSuccessors()[k]->getId()
                                      << " is added to egoVehicle_lanelets_ids which has now size of "
                                      << egoVehicle_lanelets_ids.size() << std::endl;
#endif
                        }
                    }
                }
            }

            // check whether egoVehicle_lanelets_ids is contained in reachableLanes[i] (of current loop)
            for (j = 0; j < egoVehicle_lanelets_ids.size(); j++) {
                if (inEgo_Lanelet) {
                    break;
                }
                for (k = 0; k < reachableLanes[i]->getAssLanelets().size(); k++) {
                    if (egoVehicle_lanelets_ids[j] == reachableLanes[i]->getAssLanelets()[k]->getId()) {
#if DEBUG == 1
                        std::cout << "lanelet " << egoVehicle_lanelets_ids[j] << " is reachable by ego and vehicle."
                                  << std::endl;
#endif

                        // set egoLane_idx (for M3 computation)
                        std::vector<lane *> lanes_temp = findLaneByLanelet(lanes, egoVehicle_lanelets_ids[j]);
                        for (size_t l = 0; l < laneIds_egoVehicle.size(); l++) {
                            for (m = 0; m < lanes_temp.size(); m++) {
                                if (laneIds_egoVehicle[l] == lanes_temp[m]->getId()) {
#if DEBUG == 1
                                    std::cout << "egoLane_idx is set to " << l << std::endl;
#endif
                                    egoLane_idx = l;
                                    inEgo_Lanelet = true;
                                    break;
                                }
                            }
                        }
                        if (!inEgo_Lanelet) {
                            std::cout << "lanelet " << egoVehicle_lanelets_ids[j]
                                      << " is reachable by ego vehicle and vehicle " << this->getId()
                                      << ", but not contained in laneIds_egoVehicle for M3" << std::endl;
                        }
                        break;
                    }
                }
            }

            // old implementations which did not work:
            /*			// find all current lanelets of ego vehicle (via its InLane) // did not work with
               pybind, since pointer of pointer? for (j = 0; j < egoVehicle->getInLane().size(); j++) { std::vector
               <vehicularLanelet*> temp = findLaneletByPosition(egoVehicle->getInLane()[j]->getAssLanelets()[k],
                                                                    egoVehicle->getXpos(), egoVehicle->getYpos());
                                    }
                                    std::vector <vehicularLanelet*> egoVehicle_currentLanelets =
               findLaneletByPosition(&temp, egoVehicle->getXpos(), egoVehicle->getYpos()); */

            /*			// find all reachable ego lanelets (via its InLane) // does not work, since predecessors
               are also included std::vector <size_t> laneletIds_egoVehicle; int count = 0; for (j = 0; j <
               egoVehicle->getInLane().size(); j++) { for (k = 0; k <
               egoVehicle->getInLane()[j]->getAssLanelets().size(); k++) {
                                                    laneletIds_egoVehicle.emplace_back(egoVehicle->getInLane()[j]->getAssLanelets()[k]->getId());

                                                    for (m = 0; m < reachableLanes[i]->getAssLanelets().size(); m++) {
                                                            if(laneletIds_egoVehicle[count] ==
               reachableLanes[i]->getAssLanelets()[m]->getId())
                                                            {
                                                                    inEgo_Lanelet = true;
                                                                    egoLane_idx = j;
                                                                    std::cout << "lanelet " <<
               laneletIds_egoVehicle[count] << " is reachable." << std::endl; break;
                                                            }
                                                    }
                                                    count++;
                                            }
                                    }
                                    laneletIds_egoVehicle.shrink_to_fit();*/
        }

#if DEBUG == 1
        std::cout << "inEgo_Lane is " << inEgo_Lane << " and the laneIds_egoVehicle are ";
        for (j = 0; j < laneIds_egoVehicle.size(); j++) {
            std::cout << laneIds_egoVehicle[j] << ", ";
        }
        std::cout << "(and egoLane_idx is " << egoLane_idx << ")" << std::endl;
        std::cout << "inEgo_Lanelet is " << inEgo_Lanelet << " and the reachableLanelets_ids are ";
        for (j = 0; j < reachableLanelets_ids.size(); j++) {
            std::cout << reachableLanelets_ids[j] << ", ";
        }
        std::cout << std::endl;
#endif

        // compute the parts of the current reachableLanes[i] that are not blocked due to static obstacles
        mpolygon_t reachableAreaDespiteInteraction;
        if (this->getCompute_Occ_Static_Interaction() && !v_adjacentLanelets) { // overtaking is not possible
            for (const auto obstacle : obstacles) {
                if (const auto blockingObstacle = dynamic_cast<staticObstacle *>(obstacle)) {
#if DEBUG == 1
                    std::cout << "trying interaction with static obst " << std::to_string(blockingObstacle->getId())
                              << " with InLane[0] id " << blockingObstacle->getInLane()[0]->getId()
                              << ", while reachableLanes[i] id " << reachableLanes[i]->getId() << '\n';
#endif
                    const std::vector<lane *> inLaneBlockingObstacle =
                        blockingObstacle->getInLane(); // require tmp assignment since pybind causes segfault otherwise
                    auto sharedLane = std::find_if(inLaneBlockingObstacle.begin(), inLaneBlockingObstacle.end(),
                                                   [reachableLanes, i](const auto &inLane) {
                                                       return inLane->getId() == reachableLanes[i]->getId();
                                                   });
                    if (sharedLane != inLaneBlockingObstacle.end()) {
                        auto pos = vertice{blockingObstacle->getXpos(), blockingObstacle->getYpos()};
                        size_t iPath = findVerticeOfPosition(pos, (*sharedLane)->getCenterVertices());
                        double projectedDist = calcProjectedDistance(iPath, (*sharedLane)->getCenterVertices(),
                                                                     (*sharedLane)->getCenterDistances(), pos);
                        const auto shape = dynamic_cast<rectangle *>(blockingObstacle->getShape());
                        // the vehicle is not allowed to penetrate nor to be anywhere in front of the static obstacle
                        double lowerBound = projectedDist - shape->getLength() / 2;
                        double upperBound = 9999999;
#if DEBUG == 1
                        std::cout << "calling followCenterLine with iPath: " << iPath << ", at ["
                                  << (*sharedLane)->getCenterVertices()[iPath].x << ", "
                                  << (*sharedLane)->getCenterVertices()[iPath].y << "], while obstacle center is ["
                                  << blockingObstacle->getXpos() << ", " << blockingObstacle->getYpos()
                                  << "], lowerBound = " << lowerBound << '\n';
#endif
                        reachableAreaDespiteInteraction = followCenterLine(reachableLanes[i], iPath, lowerBound,
                                                                           upperBound, false, -1, vertice{0, 0}, true);
                    }
                }
            }
        }

        bool skip = false;              // skip subsequent time steps
        ssize_t time_inFrontOfEgo = -1; // for M3: time when the vehicle can be legally in front of the ego vehicle
        double vehicleBrakeDistance =
            0; // for M3: distance the other vehicle has traveled after it was allowed to brake

        // intersect the occupancy M1 and M2 for each time interval
        for (k = 0; k < timeLength; k++) {
            std::vector<vertice> verticesOcc;

            if (skip) {
                occMatrix[k][i].vertices.emplace_back(polygon_type{});
            } else if (this->getCompute_Occ_M1() && this->getCompute_Occ_M2() && k < verticesM1.size() &&
                       k < verticesM2.size() && verticesM1[k].outer().size() != 0 &&
                       verticesM2[k].outer().size() != 0) {

                boost::geometry::correct(verticesM1[k]);
                boost::geometry::correct(verticesM2[k]);

                std::deque<polygon_type> output;

                boost::geometry::validity_failure_type failure;

#if DEBUG == 1
                // check polygons
                if (!boost::geometry::is_valid(verticesM2[k], failure)) {
                    std::cout << "failure: " << failure << std::endl;
                    std::cout << "Not valid M2" << std::endl;

                    if (!boost::geometry::is_valid(reachableLanes[i]->getOuterPolygon(), failure)) {
                        std::cout << "lane not ok" << std::endl;
                    }

                    for (size_t f = 0; f < verticesM2[k].outer().size(); f++) {
                        std::cout << verticesM2[k].outer()[f].x() << " " << verticesM2[k].outer()[f].y() << std::endl;
                    }
                }

                if (!boost::geometry::is_valid(verticesM1[k], failure)) {
                    std::cout << "failure: " << failure << std::endl;
                    std::cout << "Not valid M1" << std::endl;

                    for (size_t f = 0; f < verticesM1[k].outer().size(); f++) {
                        std::cout << verticesM1[k].outer()[f].x() << " " << verticesM1[k].outer()[f].y() << std::endl;
                    }
                }
#endif

                // intersect the occupancy M_1 and M_2
                boost::geometry::intersection(verticesM2[k], verticesM1[k], output);

                if ((inEgo_Lane || inEgo_Lanelet) && !output.empty() && boost::geometry::is_valid(output[0], failure) &&
                    this->getCompute_Occ_M3()) {
                    mpolygon_t verticesM3;
                    this->M3_safeDistanceOccupancy(egoVehicle->getInLane()[egoLane_idx], obstacle_timeInterval, k,
                                                   egoVehicle, egoLane_idx, &verticesM3,
                                                   (v_adjacentLanelets || inEgo_Lanelet), &time_inFrontOfEgo,
                                                   &vehicleBrakeDistance, output[0], shape_area, reachableLanes[i]);
                    this->setOccType(3);

                    // intersect with M3. Currently done by intersection with the complement of M3 due to buggy
                    // difference function (boost)
                    for (m = 0; m < verticesM3.size(); m++) {

                        std::deque<polygon_type> output1;

                        boost::geometry::intersection(output[0], verticesM3[m], output1);
#if DEBUG == 1
                        std::cout << "After intersecting M1, M2, and M3: Is output1 empty? " << output1.empty()
                                  << " (at m = " << m << ")" << std::endl;
#endif

                        if (!output1.empty()) {
                            bool illegal = false;
                            if (boost::geometry::area(output1[0]) < minimalSize) {
                                illegal = illegalOccupancy(reachableLanes[i]->getAssLanelets(), &reachableLanelets_ids,
                                                           output1[0], polygonShape[0]);
                            }
                            if (!illegal) {
                                occMatrix[k][i].vertices.emplace_back(output1[0]);
#if DEBUG == 1
                                std::cout << "output1 is saved as occupancy with area of "
                                          << boost::geometry::area(output1[0]) << std::endl;
#endif
                            } else {
                                occMatrix[k][i].vertices.emplace_back(polygon_type{});
                            }
                        } else {
                            occMatrix[k][i].vertices.emplace_back(polygon_type{});
                        }
                    }
                } else {
                    if (output.size() != 0) {

                        bool illegal = false;
                        if (boost::geometry::area(output[0]) < minimalSize) {
                            illegal = illegalOccupancy(reachableLanes[i]->getAssLanelets(), &reachableLanelets_ids,
                                                       output[0], polygonShape[0]);
                        }
                        if (!illegal) {
                            occMatrix[k][i].vertices.emplace_back(output[0]);
                        } else {
                            skip = true;
#if DEBUG == 1
                            std::cout << "skip is set to True" << std::endl;
#endif
                            occMatrix[k][i].vertices.emplace_back(polygon_type{});
                        }
                    } else if (output.size() == 0) {
                        occMatrix[k][i].vertices.emplace_back(polygon_type{});
#if DEBUG == 1
                        std::cout << "output empty for lane: " << reachableLanes[i]->getId() << std::endl;
#endif
                    }
                }
            } else if (this->getCompute_Occ_M1() && k < verticesM1.size() && verticesM1[k].outer().size() != 0 &&
                       !(this->getCompute_Occ_M2())) {
                // intersect the occupancy M_1 with the lane border
                // intersect with M3. Currently done by intersection with the complement of M3 due to buggy difference
                // function (boost)
                std::deque<polygon_type> output;
                boost::geometry::intersection(reachableLanes[i]->getOuterPolygon(), verticesM1[k], output);

                // intersect with M3. Currently done by intersection with the complement of M3 due to buggy difference
                // function (boost)
                if ((inEgo_Lane || inEgo_Lanelet) && !output.empty() && this->getCompute_Occ_M3()) {
                    mpolygon_t verticesM3;
                    this->M3_safeDistanceOccupancy(egoVehicle->getInLane()[egoLane_idx], obstacle_timeInterval, k,
                                                   egoVehicle, egoLane_idx, &verticesM3,
                                                   (v_adjacentLanelets || inEgo_Lanelet), &time_inFrontOfEgo,
                                                   &vehicleBrakeDistance, output[0], shape_area, reachableLanes[i]);

                    for (m = 0; m < verticesM3.size(); m++) {
                        std::deque<polygon_type> output1;

                        // boost::geometry::difference(output[0], verticesM3[k][m], output1);
                        boost::geometry::intersection(output[0], verticesM3[m], output1);

                        if (!output1.empty()) {
                            occMatrix[k][i].vertices.emplace_back(output1[0]);
                        } else {
                            occMatrix[k][i].vertices.emplace_back(polygon_type{});
                        }
                    }
                } else {
                    if (output.size() != 0) {
                        occMatrix[k][i].vertices.emplace_back(output[0]);
                    } else if (output.size() == 0) {
                        occMatrix[k][i].vertices.emplace_back(polygon_type{});
#if DEBUG == 1
                        std::cout << "!M2 -> output empty for lane: " << reachableLanes[i]->getId() << std::endl;
#endif
                    }
                }
            } else if (this->getCompute_Occ_M2() && k < verticesM2.size() && verticesM2[k].outer().size() > 0 &&
                       !(this->getCompute_Occ_M1())) {
                // occupancy M_2 is the complete occupancy
#if DEBUG == 1
                std::cout << "M2 is complete occupancy." << std::endl;
#endif

                if ((inEgo_Lane || inEgo_Lanelet) && this->getCompute_Occ_M3()) {
                    mpolygon_t verticesM3;
                    this->M3_safeDistanceOccupancy(egoVehicle->getInLane()[egoLane_idx], obstacle_timeInterval, k,
                                                   egoVehicle, egoLane_idx, &verticesM3,
                                                   (v_adjacentLanelets || inEgo_Lanelet), &time_inFrontOfEgo,
                                                   &vehicleBrakeDistance, verticesM2[k], shape_area, reachableLanes[i]);

                    for (m = 0; m < verticesM3.size(); m++) {
                        std::deque<polygon_type> output1;

                        // boost::geometry::difference(output[0], verticesM3[k][m], output1);
                        boost::geometry::intersection(verticesM2[k], verticesM3[m], output1);

                        if (!output1.empty()) {
                            occMatrix[k][i].vertices.emplace_back(output1[0]);
                        } else {
                            occMatrix[k][i].vertices.emplace_back(polygon_type{});
                        }
                    }
                } else {
                    occMatrix[k][i].vertices.emplace_back(verticesM2[k]);
                }
            } else if (this->getCompute_Occ_M3() && (inEgo_Lane || inEgo_Lanelet) && !this->getCompute_Occ_M2() &&
                       !(this->getCompute_Occ_M1())) {

                // Markus begin (copied from other parts above to obtain output[0] for M3)
                this->M1_accelerationBasedOccupancy(obstacle_timeInterval, &verticesM1);
                this->setOccType(1);
                this->M2_laneFollowingOccupancy(reachableLanes[i], obstacle_timeInterval, &reachableLanelets_ids,
                                                &verticesM2);
                this->setOccType(2);
                std::deque<polygon_type> output_temp;
                boost::geometry::validity_failure_type failure;
                if (k < verticesM1.size() && k < verticesM2.size() && verticesM1[k].outer().size() != 0 &&
                    verticesM2[k].outer().size() != 0) {
                    boost::geometry::correct(verticesM1[k]);
                    boost::geometry::correct(verticesM2[k]);
                    boost::geometry::intersection(verticesM2[k], verticesM1[k], output_temp);
                } else {
                    std::cout << "For complement of M3, occM1M2 could not be computed" << std::endl;
                }
                polygon_type output;
                if (output_temp.empty() || !boost::geometry::is_valid(output_temp[0], failure)) {
                    std::cout << "For complement of M3, occM1M2 is not valid" << std::endl;
                    std::cout << "Is output_temp empty? " << output_temp.empty() << std::endl;
                } else {
                    output = output_temp[0];
                } // Markus end

                // displaying complement of M3
                mpolygon_t verticesM3;
                this->M3_safeDistanceOccupancy(egoVehicle->getInLane()[egoLane_idx], obstacle_timeInterval, k,
                                               egoVehicle, egoLane_idx, &verticesM3,
                                               (v_adjacentLanelets || inEgo_Lanelet), &time_inFrontOfEgo,
                                               &vehicleBrakeDistance, output, shape_area, reachableLanes[i]);
                occMatrix[k][i].vertices = verticesM3;
                this->setOccType(3); // ToDo: question by Markus: required?
#if DEBUG == 1
                std::cout << "Complement of M3" << std::endl << std::endl;
#endif
            } else {
                // the occupancy is empty
                occMatrix[k][i].vertices.emplace_back(polygon_type{});
#if DEBUG == 1
                std::cout << "Complement of M3 is empty for obstacle " << this->getId() << " at lane "
                          << reachableLanes[i]->getId() << std::endl;
#endif
            }

            if (!std::empty(reachableAreaDespiteInteraction)) {
                std::vector<polygon_type> output;
                assert(occMatrix[k][i].vertices.size() == 1 && reachableAreaDespiteInteraction.size() == 1 &&
                       "occMatrix.vertices contains more elements than expected");
                boost::geometry::intersection(occMatrix[k][i].vertices[0], reachableAreaDespiteInteraction[0], output);
                occMatrix[k][i].vertices = output;
            }

            occMatrix[k][i].forLane.emplace_back(reachableLanes[i]);
            timeStruct tInterval;
            tInterval.startingTime = timeInterval.startingTime + timeInterval.timeStep * k;
            tInterval.timeStep = timeInterval.timeStep;
            tInterval.ending = timeInterval.startingTime + (k + 1) * timeInterval.timeStep;
            occMatrix[k][i].timeInterval = tInterval;
            double v_max_comb =
                min(this->getVmax(), reachableLanes[i]->getMaxSpeedLimit() * (1 + this->getSpeedingFactor()));
            occMatrix[k][i].minVelo = minimalVelocity(k * timeInterval.timeStep,
                                                      this->getVelocity() - this->getVelocityError(), this->getAmax());
            occMatrix[k][i].maxVelo =
                min(maximalVelocity((k + 1) * timeInterval.timeStep, this->getAmax(),
                                    this->getVelocity() + this->getVelocityError(), this->getVs(), this->getVmax()),
                    v_max_comb);
        }
    }
    this->setOccupancyMatrix(std::move(occMatrix));

    //  delete allocated memory for flipped lanes
    while (!(flippedLanes.empty())) {
        lane *lanePt = flippedLanes.back();
        flippedLanes.pop_back();
        if (lanePt != 0) {
            delete lanePt;
            lanePt = 0;
        }
    }
}

void vehicle::manageConstraints() {

    // Todo check if this can be done differently (e.g. rename parent)
    dynamicObstacle::manageConstraints();

    /*
     * manage constr_no_backward (not allowing backward driving):
     * if speed of obstacle is negative, backward driving must be considered
     */
    if (this->getConstrNoBackward() && (this->getVelocity() - this->getVelocityError()) < -1.0) {
        std::cout << "The speed of obstacle " << this->getId()
                  << " (v = " << (this->getVelocity() - this->getVelocityError())
                  << ") is less than -1.0; thus, constr_no_backward is set to false" << std::endl;
        this->setConstrNoBackward(false);

        this->setViolatedCback(true); // set flag for violation of constraint
    }

    // check longitudinal acceleration
    if (this->getAccelerationLongitudinal() + this->getAccelerationLongitudinalError() > this->getAmaxLong()) {
#if DEBUG == 1
        std::cout << "The longitudinal acceleration of obstacle " << this->getId()
                  << " (a_lon = " << this->getAccelerationLongitudinal() + this->getAccelerationLongitudinalError()
                  << ") is higher that its modelled maximum longitudinal acceleration (a_max,lon = "
                  << this->getAmaxLong() << ")." << std::endl;
#endif
        this->setAmaxLong(this->getAccelerationLongitudinal() + this->getAccelerationLongitudinalError());
        this->setViolatedCamaxLon(true);
    }

    if (this->getAccelerationLongitudinal() - this->getAccelerationLongitudinalError() < this->getAminLong()) {
#if DEBUG == 1
        std::cout << "The longitudinal acceleration of obstacle " << this->getId()
                  << " (a_lon = " << this->getAccelerationLongitudinal() - this->getAccelerationLongitudinalError()
                  << ") is lower that its modelled maximum longitudinal acceleration (a_min,lon = "
                  << this->getAminLong() << ")." << std::endl;
#endif
        this->setAminLong(this->getAccelerationLongitudinal() - this->getAccelerationLongitudinalError());
        this->setViolatedCamaxLon(true);
    }

    /*
     * manage constr_max_engine (modeling maximum engine power),
     * which is only applicable for vehicles
     */

    /*
     * if acceleration is higher than by formula (a = a_max * v_s/v)
     * for speeds above v_s, set v_s to infinity
     */
    if (this->getVelocity() + this->getVelocityError() < this->getVmax() &&
        this->getVelocity() + this->getVelocityError() > this->getVs() &&
        this->getAcceleration() >
            (this->getAmaxLong() * (this->getVs() / (this->getVelocity() + this->getVelocityError())))) {
#if DEBUG == 1
        // warning
        std::cout << "The acceleration of obstacle " << this->getId() << "(a= " << this->getAcceleration()
                  << " is higher than its modelled maximum acceleration (a = a_max * v_s/v "
                  << (this->getAmax() * (this->getVs() / (this->getVelocity() + this->getVelocityError())))

                  << " for the switching velocity (v_s = " << this->getVs() << ")." << std::endl;
#endif
        this->setVs(9999);

        this->setViolatedCengine(true); // set flag for violation of assumption
    }
}

void vehicle::M1_accelerationBasedOccupancy(timeStruct &timeInterval, mpolygon_t *occM1) {
    std::vector<vertice> p;
    std::vector<vertice> q;
    occM1->clear();

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        if (typeid(this->getShape()) == typeid(rectangle)) {

            rectangle *rect = dynamic_cast<rectangle *>(this->getShape());
            vertice q1;
            q1.x = 0;
            q1.y = 0;
            q.push_back(q1);
            // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
            p = addObjectDimensions(q, rect->getLength(), rect->getWidth());
            /*
             * rotate and translate the vertices of the occupancy set in local
             * coordinates to the object's reference position and rotation
             */
            vertice position;
            position.x = this->getXpos();
            position.y = this->getYpos();
            polygon_type polygon;

            std::vector<vertice> temp = rotateAndTranslateVertices(p, position, this->getOrientation());
            for (size_t i = 0; i < temp.size(); i++) {
                boost::geometry::append(polygon, point_type{temp[i].x, temp[i].y});
            }
            if (temp.size() > 0) {
                boost::geometry::append(polygon, point_type{temp[0].x, temp[0].y});
            }
            occM1->push_back(polygon);
        }
    } else {

        size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
        occM1->resize(timeLength);

        rectangle *rect = dynamic_cast<rectangle *>(this->getShape());
        double diagonal = std::sqrt(rect->getLength() * rect->getLength() + rect->getWidth() * rect->getWidth());
        double width, length;

        //#pragma omp parallel for schedule(guided) num_threads(NESTED_THREADS)
        for (size_t t = 0; t < timeLength; t++) {
            /*
             * calculate the polygon vertices q which represent the convex occupancy
             * in local coordinates without vehicle dimensions:
             * (special position and orientation) (Lemma 1)
             */
            q.clear();

            accelerationOccupancyLocal(this->getVelocity(), this->getVelocityError(), this->getAmax(),
                                       timeInterval.startingTime + t * timeInterval.timeStep,
                                       timeInterval.startingTime + (t + 1) * timeInterval.timeStep,
                                       this->getOrientationError(), &q, this->getConstrNoBackward());

            // maximum change in direction of the velocity
            double directionChange;
            if (this->getVelocity() > this->getVelocityError()) {
                double inp = (this->getAmax() *
                              (timeInterval.startingTime + timeInterval.timeStep + t * timeInterval.timeStep)) /
                             (this->getVelocity() - this->getVelocityError());
                if (inp > 1) {
                    directionChange = M_PI / 2;
                } else {
                    directionChange = std::asin(inp);
                }
            } else {
                double inp = ((this->getAmax() *
                               (timeInterval.startingTime + timeInterval.timeStep + t * timeInterval.timeStep)) /
                              0.0000001);
                if (inp > 1) {
                    directionChange = M_PI / 2;
                } else {
                    directionChange = std::asin(inp);
                }
            }

            // calculate bounding box

            directionChange += this->getOrientationError();

            if (directionChange < 0.785399) // the box is a square if change is greater than 45 degrees
            {
                width = std::sin(directionChange) * rect->getLength() + std::cos(directionChange) * rect->getWidth();

                if (directionChange < 0.3926991) // length is maximal for 22,5 degrees
                {
                    length =
                        std::cos(directionChange) * rect->getLength() + std::sin(directionChange) * rect->getWidth();
                } else {
                    length = diagonal;
                }
            } else {
                width = diagonal;
                length = diagonal;
            }

            // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
            p = addObjectDimensions(q, length, width);

            /*
             * rotate and translate the vertices of the occupancy set in local
             * coordinates to the object's reference position and rotatio
             */
            std::vector<vertice> temp;
            temp = rotateAndTranslateVertices(p, vertice{this->getXpos(), this->getYpos()}, this->getOrientation());

            if (temp.size() > 0) {
                (*occM1)[t].clear();
                (*occM1)[t].outer().resize(temp.size() + 1);
                for (size_t i = 0; i < temp.size(); i++) {
                    (*occM1)[t].outer()[i] = point_type{temp[i].x, temp[i].y};
                }
                (*occM1)[t].outer().back() = point_type{temp[0].x, temp[0].y};
            } else {
                (*occM1)[t].clear();
            }
        }
    }
}

void vehicle::M1_accelerationBasedOccupancy_tRadius(timeStruct timeInterval, mpolygon_t *occM1) {
    std::vector<vertice> p;
    std::vector<vertice> q;
    occM1->clear();

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        if (typeid(this->getShape()) == typeid(rectangle)) {

            rectangle *rect = dynamic_cast<rectangle *>(this->getShape());
            vertice q1;
            q1.x = 0;
            q1.y = 0;
            q.push_back(q1);
            // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
            p = addObjectDimensions(q, rect->getLength(), rect->getWidth());
            /*
             * rotate and translate the vertices of the occupancy set in local
             * coordinates to the object's reference position and rotation
             */
            vertice position;
            position.x = this->getXpos();
            position.y = this->getYpos();
            polygon_type polygon;

            std::vector<vertice> temp = rotateAndTranslateVertices(p, position, this->getOrientation());
            for (size_t i = 0; i < temp.size(); i++) {
                boost::geometry::append(polygon, point_type{temp[i].x, temp[i].y});
            }
            if (temp.size() > 0) {
                boost::geometry::append(polygon, point_type{temp[0].x, temp[0].y});
            }
            occM1->push_back(polygon);
        }
    } else {
        mpolygon_t circles =
            minimalTurningRadius(this->getWheelbase(), this->getMaxSteeringAngle(), this->getOrientationError());

        size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
        occM1->resize(timeLength);

        rectangle *rect = dynamic_cast<rectangle *>(this->getShape());

        // calculate bounding box
        double diagonal = std::sqrt(rect->getLength() * rect->getLength() + rect->getWidth() * rect->getWidth());

        for (size_t t = 0; t < timeLength; t++) {
            /*
             * calculate the polygon vertices q which represent the convex occupancy
             * in local coordinates without vehicle dimensions:
             * (special position and orientation) (Lemma 1)
             */
            q.clear();
            q.shrink_to_fit();

            accelerationOccupancyLocal(this->getVelocity(), this->getVelocityError(), this->getAmax(),
                                       timeInterval.startingTime + t * timeInterval.timeStep,
                                       timeInterval.startingTime + (t + 1) * timeInterval.timeStep,
                                       this->getOrientationError(), &q, this->getConstrNoBackward());

            polygon_type polygon;
            if (q.size() > 0) {
                polygon.outer().resize(q.size() + 1);
                for (size_t i = 0; i < q.size(); i++) {
                    polygon.outer()[i] = point_type{q[i].x, q[i].y};
                }
                polygon.outer().back() = point_type{q[0].x, q[0].y};
            }

            polygon = subtractMinimalTurningRadius(circles, polygon);

            q.clear();
            q.resize(polygon.outer().size());
            for (size_t i = 0; i < polygon.outer().size(); i++) {
                q[i] = vertice{polygon.outer()[i].x(), polygon.outer()[i].y()};
            }

            /*
             * rotate and translate the vertices of the occupancy set in local
             * coordinates to the object's reference position and rotatio
             */

            std::vector<vertice> temp;
            temp = rotateAndTranslateVertices(q, vertice{this->getXpos(), this->getYpos()}, this->getOrientation());

            // construct boost polygon
            polygon.clear();
            if (temp.size() > 0) {
                polygon.outer().resize(temp.size() + 1);
                for (size_t i = 0; i < temp.size(); i++) {
                    polygon.outer()[i] = point_type{temp[i].x, temp[i].y};
                }
                polygon.outer().back() = point_type{temp[0].x, temp[0].y};
            }

            // Declare strategies
            const int points_per_circle = 12;
            boost::geometry::strategy::buffer::join_round join_strategy(points_per_circle);
            boost::geometry::strategy::buffer::end_round end_strategy(points_per_circle);
            boost::geometry::strategy::buffer::point_circle point_strategy(points_per_circle);
            boost::geometry::strategy::buffer::side_straight side_strategy;
            boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(diagonal / 2.0);

            // Declare output
            std::deque<polygon_type> result;

            boost::geometry::buffer(polygon, result, distance_strategy, side_strategy, join_strategy, end_strategy,
                                    point_strategy);

            if (!result.empty()) {
                (*occM1)[t] = result[0];
            } else {
                (*occM1)[t] = polygon_type({});
            }
        }
    }
}

void vehicle::M1_fast(timeStruct timeInterval, mpolygon_t *occM1) {
    std::vector<vertice> p;
    std::vector<vertice> q;

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        occM1->resize(1);
        rectangle *rect = dynamic_cast<rectangle *>(this->getShape());

        vertice q1;
        q1.x = 0;
        q1.y = 0;
        q.push_back(q1);
        // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
        p = addObjectDimensions(q, rect->getLength(), rect->getWidth());
        /*
         * rotate and translate the vertices of the occupancy set in local
         * coordinates to the object's reference position and rotation
         */
        vertice position;
        position.x = this->getXpos();
        position.y = this->getYpos();

        std::vector<vertice> temp = rotateAndTranslateVertices(p, position, this->getOrientation());

        if (temp.size() > 0) {
            (*occM1)[0].outer().resize(temp.size() + 1);
            for (size_t i = 0; i < temp.size(); i++) {
                (*occM1)[0].outer()[i] = point_type{temp[i].x, temp[i].y};
            }
            (*occM1)[0].outer().back() = point_type{temp[0].x, temp[0].y};
        }
    } else {
        size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
        occM1->resize(timeLength);

        for (size_t t = 0; t < timeLength; t++) {
            /*
             * calculate the polygon vertices q which represent the convex occupancy
             * in local coordinates without vehicle dimensions:
             * (special position and orientation) (Lemma 1)
             */
            q = accelerationOccupancyLocal_fast(this->getVelocity(), this->getVelocityError(), this->getAmax(),
                                                timeInterval.startingTime + t * timeInterval.timeStep,
                                                timeInterval.startingTime + (t + 1) * timeInterval.timeStep,
                                                this->getOrientationError());

            rectangle *rect = dynamic_cast<rectangle *>(this->getShape());

            double diagonal = std::sqrt(rect->getLength() * rect->getLength() + rect->getWidth() * rect->getWidth());

            // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
            p = addObjectDimensions(q, diagonal, diagonal);
            /*
             * rotate and translate the vertices of the occupancy set in local
             * coordinates to the object's reference position and rotation
             */

            vertice position;
            position.x = this->getXpos();
            position.y = this->getYpos();

            std::vector<vertice> temp;
            temp = rotateAndTranslateVertices(p, position, this->getOrientation());

            if (temp.size() > 0) {
                (*occM1)[t].outer().resize(temp.size() + 1);
                for (size_t i = 0; i < temp.size(); i++) {
                    (*occM1)[t].outer()[i] = point_type{temp[i].x, temp[i].y};
                }
                (*occM1)[t].outer().back() = point_type{temp[0].x, temp[0].y};
            } else {
                (*occM1)[t] = polygon_type({});
            }
        }
    }
}

void vehicle::M2_laneFollowingOccupancy(lane *curLane, timeStruct timeInterval,
                                        std::vector<size_t> *reachableLanelets_ids, mpolygon_t *occM2) {

    double v_max_M2 = min(this->getVmax(), curLane->getMaxSpeedLimit() * (1 + this->getSpeedingFactor()));

    /*
     * find the index of the lane vertice of the inner bound which has the minimal
     * distance to the obstacle's postion, which must not be in the current lane
     * starting coordinates of the inflection point segmentation
     */
    size_t iPath, iBorder;
    vertice temp;
    temp.x = this->getXpos();
    temp.y = this->getYpos();
    std::vector<size_t> ids = findInnerVerticeOfPosition(
        temp, curLane->getShortestPath(), curLane->getLeftBorderVertices(), curLane->getRightBorderVertices());
    iPath = ids[0];
    iBorder = ids[1];

    // assign the inner bound at this vertice
    border innerBound;
    if (curLane->getShortestPath().side[iPath]) // i.e. left
    {
        innerBound = curLane->getLeftBorder();
    } else // i.e. right
    {
        innerBound = curLane->getRightBorder();
    }

    /*
     * calculate the distance between the vertice iBorder and the perpendicular
     * projection of the obstacle's coordinates onto the inner bound, i.e. the
     * path variable xi at the vertice iBorder (xi = 0 at objPosition)
     * (instead of constructing the initial inner lane bound which is
     * perdendicular to hStart)
     * xiObstacle is positive, if projection is behind in driving direction
     * xiObstacle is negative, if projection is in front in driving direction
     */
    double xiObstacle = calcProjectedDistance(iBorder, innerBound, temp);

    double xiClosest_t, xiClosest_tdt, xiFurthest, xiClosest;
    rectangle *rect = dynamic_cast<rectangle *>(this->getShape());

    double diagonal = sqrt(rect->getLength() * rect->getLength() + rect->getWidth() * rect->getWidth());

    // compute the occupancy M2 for each time interval
    size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
    occM2->resize(timeLength);
    for (size_t i = 0; i < timeLength; i++) {
        // xi is the path variable (equation (7))
        // compute the closest longitudinal reach, i.e. xi of hStart (Definition 7)
        // (xi might be negative if backward driving is allowed)
        xiClosest_t = closestLongitudinalReach(timeInterval.startingTime + i * timeInterval.timeStep,
                                               this->getVelocity() - this->getVelocityError(), this->getAminLong(),
                                               this->getAmaxLong(), this->getConstrNoBackward());
        xiClosest_tdt = closestLongitudinalReach(timeInterval.startingTime + (i + 1) * timeInterval.timeStep,
                                                 this->getVelocity() - this->getVelocityError(), this->getAminLong(),
                                                 this->getAmaxLong(), this->getConstrNoBackward());
        if (xiClosest_t < xiClosest_tdt) {
            xiClosest = xiClosest_t;
        } else {
            xiClosest = xiClosest_tdt;
        }

        // compute the furthest longitudinal reach, i.e. xi of hfinal (Definition 7)
        // xiFurthest = furthestLongitudinalReach(t+timeInterval.timeStep, this->getVelocity(), this->getVs(), v_max_M2,
        // this->getAmax(), iPath, curLane);
        xiFurthest = furthestLongitudinalReach_old(timeInterval.startingTime + (i + 1) * timeInterval.timeStep,
                                                   this->getVelocity(), this->getVelocityError(), this->getVs(),
                                                   v_max_M2, this->getAmaxLong());

        // compute the polygon vertices of the occupancy when following the
        // shortest path through the current lane starting at xiClosest and
        // ending at xiFurthest with subtracted and added half of the obstacle's
        // length, respectively
        (*occM2)[i] = inflectionPointSegmentation(iPath, xiObstacle, (xiClosest - (0.5 * diagonal)),
                                                  (xiFurthest + (0.5 * diagonal)), curLane->getShortestPath(),
                                                  curLane->getLeftBorder(), curLane->getRightBorder(),
                                                  reachableLanelets_ids, curLane->getAssLanelets());
    }
}

void vehicle::M3_safeDistanceOccupancy(lane *egoLane, timeStruct timeInterval, size_t k, obstacle *egoVehicle,
                                       size_t egoLane_idx, mpolygon_t *occM3_complement, bool overtakingPossible,
                                       ssize_t *time_inFrontOfEgo, double *vehicleBrakeDistance, polygon_type occM1M2,
                                       double vehicleShape_area, lane *reachableLanes_i) {
#if DEBUG == 1
    std::cout << "invoked M3_safeDistanceOccupancy_Markus for lane with id " << egoLane->getId()
              << " and *time_inFrontOfEgo = " << *time_inFrontOfEgo
              << " and overtakingPossible = " << overtakingPossible << std::endl;
#endif

    auto ego = dynamic_cast<class egoVehicle *>(egoVehicle); // ToDo: change input type of egoVehicle (currently obstacle *)
    double DelayEgo = ego->getReactionDelay();

    //assert(fmod(DelayEgo, timeInterval.timeStep) == 0 &&
    //       "Reaction delay of ego vehicle is not expressible with time step size"); // ToDo: assert really necessary?

    // get time step (depending on whether vehicle can already be in front of the ego vehicle)
    size_t t;
    size_t TimeEgo;
    size_t TimeThis;
    if (*time_inFrontOfEgo < 0) {
        t = k;
        TimeEgo = k + size_t(floor(DelayEgo / timeInterval.timeStep));
    } else {
        t = *time_inFrontOfEgo; // = t_cut-in
        TimeEgo = *time_inFrontOfEgo + size_t(floor(DelayEgo / timeInterval.timeStep));
    }

    // get relevant velocities
    double VelocityEgo = egoVehicle->getTrajectory()[egoLane_idx].trajectory[t].velocities[1]; // replacing t with
    // TimeEgo will cause a seg fault only in cmake --build . --target spot_coverage


    // safe distance is empty for negative velocities
    if (this->getVelocity() + this->getVelocityError() < 0 || ego->getVelocity() + ego->getVelocityError() < 0) {
        occM3_complement = nullptr; // ToDo: make sure that prediction treats this as occM3 = empty
        return;
    }

    // calculate maximal velocity of vehicle (based on M2)
    double v_max_comb = min(this->getVmax(), egoLane->getMaxSpeedLimit() * (1 + this->getSpeedingFactor()));
    double vehicleVelocity_max =
        min(maximalVelocity((t + 1) * timeInterval.timeStep + timeInterval.startingTime, this->getAmaxLong(),
                            this->getVelocity() + this->getVelocityError(), this->getVs(), this->getVmax()),
            v_max_comb);

    // calculate safe distance
    trajLane egoVehicleTrajectory = egoVehicle->getTrajectory()[egoLane_idx];
    double xiSafe_front =
        max((1.0 / (2.0 * this->getAmax()))
                    // ToDo: question by Markus: use min(this->getAminLong(), egoVehicle->getAMinLong())?
                    * (std::pow(egoVehicleTrajectory.trajectory[t].velocities[1], 2.0) -
                       std::pow(vehicleVelocity_max, 2.0)) +
                egoVehicleTrajectory.trajectory[t].velocities[1] * DelayEgo,
            0.0);
#if DEBUG == 1 // ToDo: question by Markus: instead of a_max use min(this->getAminLong(), egoVehicle->getAMinLong())?
    std::cout << "xiSafe_front = " << xiSafe_front << " with a_max = " << this->getAmax()
              << ", egoVehicle v_max(t) = " << egoVehicleTrajectory.trajectory[t].velocities[1]
              << ", vehicleVelocity_max(t) = " << vehicleVelocity_max << std::endl;
#endif

    // check whether the vehicle can legally be in front of the ego vehicle
    if (overtakingPossible && *time_inFrontOfEgo < 0) {
        if (this->isInFrontOfEgo_Markus(egoVehicle, egoLane_idx, egoLane, occM1M2, vehicleShape_area, xiSafe_front,
                                        k)) // based on performedLaneChange()
        {
            // the vehicle can be in front of the vehicle since the last time step
            if (k < 1) {
                *time_inFrontOfEgo = 0;
            } else {
                *time_inFrontOfEgo = k - 1;
            }
#if DEBUG == 1
            std::cout << "time_inFrontOfEgo is updated to " << *time_inFrontOfEgo << std::endl;
#endif

            // update t, max. vehicle velocity, and safe distance to the first time the vehicle was in front
            t = *time_inFrontOfEgo;
            vehicleVelocity_max =
                min(maximalVelocity((t + 1) * timeInterval.timeStep + timeInterval.startingTime, this->getAmaxLong(),
                                    this->getVelocity() + this->getVelocityError(), this->getVs(), this->getVmax()),
                    v_max_comb);
            xiSafe_front =
                max((1.0 / (2.0 * this->getAmax()))
                            // ToDo: question by Markus: use min(this->getAminLong(), egoVehicle->getAMinLong())?
                            * (std::pow(egoVehicleTrajectory.trajectory[t].velocities[1], 2.0) -
                               std::pow(vehicleVelocity_max, 2.0)) +
                        egoVehicleTrajectory.trajectory[t].velocities[1] * DelayEgo,
                    0.0);
        }
    }

    // update the minimal distance the other vehicle has traveled (without driving backwards) after it was allowed to
    // brake
    if (*time_inFrontOfEgo >= 0) {
        double vehicleVelocity_min = minimalVelocity(t * timeInterval.timeStep + timeInterval.startingTime,
                                                     this->getVelocity() - this->getVelocityError(),
                                                     -this->getAminLong()); // ToDo: use vehicleVelocity_max at t?
        double k_stoppped =
            min(k, ((-vehicleVelocity_min / this->getAminLong()) - timeInterval.startingTime) / timeInterval.timeStep);
        *vehicleBrakeDistance = // ToDo: use of vehicleVelocity_min is incorrect;
            vehicleVelocity_min * ((k_stoppped - t) * timeInterval.timeStep + timeInterval.startingTime) +
            this->getAminLong() / 2.0 *
                std::pow(((k_stoppped - t) * timeInterval.timeStep + timeInterval.startingTime), 2.0);
#if DEBUG == 1
        std::cout << "vehicleBrakeDistance = " << *vehicleBrakeDistance
                  << " with vehicleVelocity_min = " << vehicleVelocity_min << " while v(k) = "
                  << vehicleVelocity_min +
                         this->getAminLong() * ((k - t) * timeInterval.timeStep + timeInterval.startingTime)
                  << ", k_stoppped = " << k_stoppped << ", v(k_stoppped) = "
                  << vehicleVelocity_min +
                         this->getAminLong() * ((k_stoppped - t) * timeInterval.timeStep + timeInterval.startingTime)
                  << std::endl;
#endif
    }

    // get access to shape values of ego vehicle
    rectangle *rect = dynamic_cast<rectangle *>(egoVehicle->getShape());
    double diagonal = sqrt(rect->getLength() * rect->getLength() + rect->getWidth() * rect->getWidth());

    // compute the bounds of M3
    double closest = egoVehicleTrajectory.projectedDist -
                     diagonal / 2.0; // egoVehicleTrajectory.trajectory[0].distances[0] is always 0
    double furthest = egoVehicleTrajectory.trajectory[t].distances[1] + xiSafe_front +
                      egoVehicleTrajectory.projectedDist + diagonal / 2.0 + *vehicleBrakeDistance;
#if DEBUG == 1
    std::cout << "followCenterLine at k = " << k << " with t = " << t
              << ", vehicleVelocity_max = " << vehicleVelocity_max << ", xiSafe_front = " << xiSafe_front
              << ", closest = " << closest - egoVehicleTrajectory.projectedDist
              << ", and furthest = " << furthest - egoVehicleTrajectory.projectedDist << std::endl;
#endif

    // construct M3 for the current time interval along the lane
    // (note that the other followCenterLine function does not compute the complement)
    vertice temp = vertice{egoVehicle->getXpos(), egoVehicle->getYpos()}; // dummy to call followCenterLine
    bool frontInfinity = false;
    if (*time_inFrontOfEgo < 0) {
        frontInfinity = true;
    } // the vehicle can be nowhere in front of the ego vehicle
    *occM3_complement =
        followCenterLine(egoLane, egoVehicleTrajectory.iPath, closest, furthest, false, -1, temp, frontInfinity);
    // ToDo: remove parts in occM3_complement that overlap with egoLane

    // fix to add parts of the reachableLanes_i to occM3_complement which is constructed along egoLane
    // (fix is only required since we have to use the complement of M3 due to buggy difference function)
    polygon_type occM3 = followCenterLine(egoLane, egoVehicleTrajectory.iPath, closest, furthest);
    mpolygon_t output;
    for (size_t j = 0; j < reachableLanes_i->getAssLanelets().size(); j++) {
        vehicularLanelet *lanelet_temp = reachableLanes_i->getAssLanelets()[j];
        polygon_type polygon_temp; // fix to avoid pointer of pointer (does not work with pybind)
        if (!lanelet_temp->getLeftBorder().empty()) {
            polygon_temp.outer().resize(lanelet_temp->getLeftBorder().size() * 2 + 1);
            int v_iter;
            int idx_poly = 0;
            for (v_iter = 0; v_iter < lanelet_temp->getLeftBorder().size(); v_iter++) {
                polygon_temp.outer()[idx_poly] =
                    point_type{lanelet_temp->getLeftBorder()[v_iter].x, lanelet_temp->getLeftBorder()[v_iter].y};
                idx_poly++;
            }
            for (v_iter = lanelet_temp->getRightBorder().size() - 1; v_iter >= 0; v_iter--) {
                polygon_temp.outer()[idx_poly] =
                    point_type{lanelet_temp->getRightBorder()[v_iter].x, lanelet_temp->getRightBorder()[v_iter].y};
                idx_poly++;
            }
            polygon_temp.outer()[idx_poly] =
                point_type{lanelet_temp->getLeftBorder()[0].x, lanelet_temp->getLeftBorder()[0].y};
        }
        boost::geometry::intersection(polygon_temp, occM3, output);
        if (output.empty()) {
#if DEBUG == 1
            std::cout << "added lanelet " << lanelet_temp->getId() << " with size of "
                      << boost::geometry::area(polygon_temp) << " to occM3_complement" << std::endl;
#endif
            (*occM3_complement).emplace_back(polygon_temp);
        }
    }

#if DEBUG == 1
    std::cout << "finished M3_safeDistanceOccupancy_Markus with occM3_complement->size() " << occM3_complement->size()
              << std::endl;
    for (int m = 0; m < occM3_complement->size(); m++) {
        std::cout << "with occM3_complement[" << m << "] which has an area of "
                  << boost::geometry::area((*occM3_complement)[m]) << std::endl;
    }
#endif
}

bool vehicle::possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) {
    // adjust time horizon if obstacle data is from a previous time stamp
    timeStruct obstacle_timeInterval = timeInterval;
    double offset = this->getOffset();
    if (offset > 0.0) {
        obstacle_timeInterval.startingTime += offset;
        obstacle_timeInterval.ending += offset;
    }

    mpolygon_t polygonM1;
    // calculate big M1 for the whole time horizon
    this->M1_fast(timeStruct{0.0, obstacle_timeInterval.ending, obstacle_timeInterval.ending}, &polygonM1);

    // omit obstacle if there is no possible interection
    if (boost::geometry::intersects(polygonM1[0], *egoM1Polygon)) {
        return true;
    }
    return false;
}

// folowing vehicles can not overtake ego vehicle
bool vehicle::overtakingPossible(bool multiLanes, obstacle *egoVehicle, size_t egoLane_idx, lane *curLane) {
    trajLane egoVehicleTrajectory = egoVehicle->getTrajectory()[egoLane_idx];

    if (!multiLanes) {
        size_t closestVert_id =
            findVerticeOfPosition(vertice{this->getXpos(), this->getYpos()}, curLane->getCenterVertices());

        if (closestVert_id < egoVehicleTrajectory.iPath) {
            return true;
        } else if (closestVert_id == egoVehicleTrajectory.iPath) {
            if (!egoVehicleTrajectory.bounded) {
                return false;
            } else {
                double projectedDist =
                    calcProjectedDistance(closestVert_id, curLane->getCenterVertices(), curLane->getCenterDistances(),
                                          vertice{this->getXpos(), this->getYpos()});
                if (projectedDist > egoVehicleTrajectory.projectedDist) {
                    return false;
                }
            }
        }
    }

    return true;
}

bool vehicle::performedLaneChange(obstacle *egoVehicle, size_t egoLane_idx, lane *curLane, polygon_type poly,
                                  double shape_area, size_t k) {

    trajLane egoVehicleTrajectory = egoVehicle->getTrajectory()[egoLane_idx];

    if (shape_area < boost::geometry::area(poly)) {

        // get access to shape values of ego vehicle
        rectangle *rect = dynamic_cast<rectangle *>(egoVehicle->getShape());
        double diagonal = sqrt(rect->getLength() * rect->getLength() + rect->getWidth() * rect->getWidth());

        double front = 9999999; // infinity

        double back =
            egoVehicleTrajectory.trajectory[k].distances[1] + egoVehicleTrajectory.projectedDist + diagonal / 2.0;

        polygon_type poly_temp = followCenterLine(curLane, egoVehicleTrajectory.iPath, back, front);

        mpolygon_t output;
        boost::geometry::intersection(poly, poly_temp, output);

        if (!output.empty()) {
            if (shape_area < boost::geometry::area(output[0])) {
                return true;
            }
        }
    }

    return false;
}

// determines whether the vehicle can already be legally in front of the ego vehicle
// (based on performedLaneChange)
bool vehicle::isInFrontOfEgo_Markus(obstacle *egoVehicle, size_t egoLane_idx, lane *egoLane, polygon_type occM1M2,
                                    double vehicleShape_area, double xiSafe_front, size_t k) {

    if (vehicleShape_area < boost::geometry::area(occM1M2)) {
        // get access to shape values of ego vehicle
        rectangle *rect = dynamic_cast<rectangle *>(egoVehicle->getShape());
        double diagonal = sqrt(rect->getLength() * rect->getLength() +
                               rect->getWidth() * rect->getWidth()); // ToDo: use only length as under-approximation?

        // create polygon of the lane area in front of the ego vehicle
        double front = 9999999; // infinity
        trajLane egoVehicleTrajectory = egoVehicle->getTrajectory()[egoLane_idx];
        double back = egoVehicleTrajectory.trajectory[k].distances[1] + xiSafe_front +
                      egoVehicleTrajectory.projectedDist + diagonal / 2.0;
        polygon_type laneInFrontOfEgo = followCenterLine(egoLane, egoVehicleTrajectory.iPath, back, front);

        // determine whether vehicle completely fits in the area in front of the ego vehicle
        mpolygon_t output;
        boost::geometry::intersection(occM1M2, laneInFrontOfEgo, output);
#if DEBUG == 1
        std::cout << "back = " << back << ", vehicleShape_area = " << vehicleShape_area
                  << ", area(laneInFrontOfEgo) = " << boost::geometry::area(laneInFrontOfEgo)
                  << ", area(output) = " << boost::geometry::area(output) << ", is output empty? " << output.empty()
                  << std::endl;
#endif
        if ((!output.empty()) && (vehicleShape_area < boost::geometry::area(output[0]))) {
#if DEBUG == 1
            std::cout << "isInFrontOfEgo_Markus returns TRUE with area(output[0]) = "
                      << boost::geometry::area(output[0]) << std::endl;
#endif
            return true;
        }
    }

#if DEBUG == 1
    std::cout << "isInFrontOfEgo_Markus returns false with vehicleShape_area = " << vehicleShape_area
              << " and area(occM1M2) = " << boost::geometry::area(occM1M2) << std::endl;
#endif

    return false;
}
