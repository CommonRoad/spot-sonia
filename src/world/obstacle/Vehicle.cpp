#include "Vehicle.h"
#include "../../geometry/GeometricOperations.h"
#include "../../prediction/OccupancyCalculation.h"
#include "../EgoVehicle.h"
#include "../Journal.h"
#include "../lanelets/LaneletOperations.h"
#include <boost/math/tools/precision.hpp>
#include <chrono>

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
/// \brief Update a specific property of this Vehicle.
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
///        - speedingFactor
///        - onlyInLane
///        - wheelbase
///        - alphaMax
/// \param[in] value = variant<bool, float> of the value that the property should be set to. Should contain a value
///                    that matches the property.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t Vehicle::updateProperty(const std::string &name, const std::variant<bool, float> &value) {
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
    } else if (name == "speedingFactor") {
        speedingFactor = std::get<float>(value);
    } else if (name == "onlyInLane") {
        onlyInLane = std::get<bool>(value);
    } else if (name == "wheelbase") {
        wheelbase = std::get<float>(value);
    } else if (name == "maxSteeringAngle") {
        maxSteeringAngle = std::get<float>(value);
    } else {
        uint8_t result = Obstacle::updateProperty(name, value);
        if (result) {
            return result;
        }
    }
    return 0;
}

double Vehicle::getWheelbase() const { return wheelbase; }

double Vehicle::getMaxSteeringAngle() const { return maxSteeringAngle; }

double Vehicle::getVs() const { return v_s; }

bool Vehicle::getConstrNoBackward() const { return constr_no_backward; }

bool Vehicle::getConstrNoLaneChange() const { return constr_no_lane_change; }

bool Vehicle::getConstrMaxSpeed() const { return constr_max_speed; }

bool Vehicle::getConstrMaxEngine() const { return constr_max_engine; }

bool Vehicle::getConstrMaxAcc() const { return constr_max_acc; }

bool Vehicle::getOnlyInLane() const { return onlyInLane; }

double Vehicle::getAccelerationLongitudinal() const { return long_acceleration; }

double Vehicle::getAccelerationLongitudinalError() const { return long_acceleration_error; }

bool Vehicle::getViolatedCvmaxLane() const { return violated_cvmax_lane; }

bool Vehicle::getViolatedCengine() const { return violated_cengine; }

bool Vehicle::getViolatedCback() const { return violated_cback; }

bool Vehicle::getNoInitialLanelet() const { return no_initial_lanelet; }

void Vehicle::setViolatedCvmaxLane(const bool val) { violated_cvmax_lane = val; }

void Vehicle::setViolatedCengine(const bool val) { violated_cengine = val; }

void Vehicle::setViolatedCamaxLon(const bool val) { violated_camax_lon = val; }

void Vehicle::setViolatedCback(const bool val) { violated_cback = val; }

void Vehicle::setVs(const double velo) { v_s = velo; }

void Vehicle::setConstrNoBackward(const bool c) { constr_no_backward = c; }

void Vehicle::setConstrNoLaneChange(const bool c) { constr_no_lane_change = c; }

void Vehicle::setConstrMaxSpeed(const bool c) { constr_max_speed = c; }

void Vehicle::setConstrMaxEngine(const bool c) { constr_max_engine = c; }

void Vehicle::setConstrMaxAcc(const bool c) { constr_max_acc = c; }

void Vehicle::setInRoadNetwork(const bool val) { in_road_network = val; }

void Vehicle::setAccelerationLongitudinal(const double acc) { long_acceleration = acc; }

void Vehicle::setAccelerationLongitudinalError(const double acc_error) { long_acceleration_error = acc_error; }

bool Vehicle::getInRoadNetwork() const { return in_road_network; }

bool Vehicle::getViolatedCamaxLon() const { return violated_camax_lon; }

bool Vehicle::getCompute_Occ_M1() const { return compute_occ_m1; }

bool Vehicle::getCompute_Occ_M2() const { return compute_occ_m2; }

bool Vehicle::getCompute_Occ_M3() const { return compute_occ_m3; }

void Vehicle::setSpeedingFactor(const double factor) { speedingFactor = factor; }

double Vehicle::getSpeedingFactor() const { return speedingFactor; }

void Vehicle::setCompute_Occ_M1(const bool m1) { compute_occ_m1 = m1; }

void Vehicle::setCompute_Occ_M2(const bool m2) { compute_occ_m2 = m2; }

void Vehicle::setCompute_Occ_M3(const bool m3) { compute_occ_m3 = m3; }

void Vehicle::setOnlyInLane(const bool val) { onlyInLane = val; }

void Vehicle::setWheelbase(const double wBase) { wheelbase = wBase; }

void Vehicle::setMaxSteeringAngle(const double alpha) { maxSteeringAngle = alpha; }

void Vehicle::setNoInitialLanelet(const bool val) { no_initial_lanelet = val; }

Shape &Vehicle::getGeoShape() { return geoShape; }

void Vehicle::printParameters() {
    std::cout << "--- Obstacle parameters of " << this->getId() << " ---" << std::endl;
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
    geoShape.printParameters();
}

void Vehicle::updateParameters(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2,
                               bool &occM3) {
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

void Vehicle::computeOccupancyCore(const std::vector<VehicularLanelet *> &lanelets, std::vector<Lane *> &lanes,
                                   timeStruct &timeInterval, EgoVehicle *egoVehicle, mpolygon_t &unionLanelets) {
    if (getIsStatic()) {
        Obstacle::computeOccupancyCore(
            lanelets, lanes, timeInterval, egoVehicle,
            unionLanelets); // TODO: could be replaced by polymorphism and virtual staticVehicle class
    } else {
        Vehicle *egoVehicleObj = &(egoVehicle->getVehicleObj());

        /*
         * if the uncertainties of an Obstacle for the current Obstacle is too high we use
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
        this->M1_fast(timeStruct{0.0, 0.0, 0.0}, &polygonShape); // hack to get Shape of Obstacle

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
        std::vector<VehicularLanelet *> inLanelet;
        std::vector<Lane *> reachableLanes;
        std::vector<Lane *> flippedLanes;

        bool v_adjacentLanelets = false; // are there adjacent lanelets
        Journal::getJournal()->addLog("in Vehicle::computeOccupancyCore: getCompute_Occ_M3 is " +
                                      std::to_string(this->getCompute_Occ_M3()) + " of Obstacle " +
                                      std::to_string(this->getId()));

        /*
         * find all Lane objects of the map which can be reached by the
         * Obstacle according to the adjacency graph and contraint5
         * (only if ~constr_no_lane_change: the occupancy will be computed for all lanes)
         */
        if (this->getCompute_Occ_M1() || this->getCompute_Occ_M2() || this->getCompute_Occ_M3()) {

            // calculate big M1 for the whole time interval.
            mpolygon_t polygonM1;
            this->M1_fast(timeStruct{0.0, obstacle_timeInterval.ending, obstacle_timeInterval.ending}, &polygonM1);

            std::vector<VehicularLanelet *> intersectionLanelets;
            intersectionLanelets.reserve(lanelets.size());

            // get relevant lanelets by intersecting with M1 for the whole time horizon
            for (i = 0; i < lanelets.size(); i++) {
                if (lanelets[i]->checkIntersection(polygonM1[0], PARTIALLY_CONTAINED)) {
                    intersectionLanelets.emplace_back(lanelets[i]);
                }
            }

            intersectionLanelets.shrink_to_fit();
            reachableLanes.reserve(intersectionLanelets.size());

            // get lanelets of position. The boolean variable flip indicates if the Vehicle is performing an overtaking
            // maneuver
            polygon_type vehicleCenter;
            boost::geometry::append(vehicleCenter.outer(), point_type(this->getXpos(), this->getYpos()));

            std::vector<VehicularLanelet *> obstacleIntersectionLanelets =
                findInLaneletByShapeAndDelete(intersectionLanelets, polygonShape[0]);

            bool flip =
                findLaneletsCorrespondingToObstacle(obstacleIntersectionLanelets, inLanelet); // &vehicleCenter);

            if (!obstacleIntersectionLanelets.empty()) {
                this->setInRoadNetwork(true);
            }

            // only considering Lane flipping if constr_no_lane_change is disabled or Obstacle is solely in lanelets
            // with opposite driving direction
            reachableLanelets_ids = manageLaneChange(this, flip, reachableLanes, inLanelet, flippedLanes, lanes);

            // if constraint three is valid, then reserve memory for vector. Otherwise, the size can not be
            // estimated.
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

            // get Lane(s) of position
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
             * manage constr_max_speed (maximum speed of Obstacle):
             * if speed of Obstacle is higher than the speed limit * speeding
             * factor, increase speeding factor
             */
            manageSpeedingFactor();

            reachableLanes.shrink_to_fit();
            reachableLanelets_ids.shrink_to_fit();
        }

        // no M2 nor M3 calc if Obstacle is not in a Lanelet
        if (this->checkInLanelet(inLanelet, lanelets, timeInterval, verticesM1)) {
            return;
        }

        this->setReachableLanes(reachableLanes);

        // initialise the new occupancy matrix
        std::vector<std::vector<occTypes>> occMatrix;
        occMatrix.resize(timeLength);
        for (i = 0; i < timeLength; i++) {
            occMatrix[i].resize(reachableLanes.size());
        }

        // get Lane ids of ego vehicles for M3 calc
        std::vector<size_t> laneIds_egoVehicle(egoVehicleObj->getInLane().size());
        for (i = 0; i < egoVehicleObj->getInLane().size(); i++) {
            laneIds_egoVehicle[i] = egoVehicleObj->getInLane()[i]->getId();
        }

        double minimalSize = geoShape.getLength() * geoShape.getWidth();
        Journal::getJournal()->addLog("Vehicle " + std::to_string(this->getId()) + " has shape_area = " +
                                      std::to_string(shape_area) + " and minimalSize = " + std::to_string(minimalSize) +
                                      " with length = " + std::to_string(geoShape.getLength()) +
                                      " and width = " + std::to_string(geoShape.getWidth()));

        // compute occupancy for all reachable lanes
        for (i = 0; i < reachableLanes.size(); i++) {
            Journal::getJournal()->addLog("starting for loop for reachableLanes " +
                                          std::to_string(reachableLanes[i]->getId()) + " containing the lanelets ");

            for (j = 0; j < reachableLanes[i]->getAssLanelets().size(); j++) {
                Journal::getJournal()->addLog(std::to_string(reachableLanes[i]->getAssLanelets()[j]->getId()) + ", ");
            }

            /*
             * M_2: compute the Lane-following occupancy in the current Lane
             * for each time interval (already cut with Lane borders)
             * (maximum possible occupancy with maximum longitudinally
             * acceleration and deceleration along the shortest path through the Lane)
             */
            mpolygon_t verticesM2;
            if (this->getCompute_Occ_M2()) {
                this->M2_laneFollowingOccupancy(reachableLanes[i], obstacle_timeInterval, &reachableLanelets_ids,
                                                &verticesM2);
                this->setOccType(2);
            }

            // M3 calc if current Lane is in ego Vehicle Lane
            bool inEgo_Lane = false;
            size_t egoLane_idx = 0;
            for (egoLane_idx = 0; egoLane_idx < laneIds_egoVehicle.size(); egoLane_idx++) {
                if (laneIds_egoVehicle[egoLane_idx] == reachableLanes[i]->getId()) {
                    inEgo_Lane = true;
                    break;
                }
            }

            // M3: if current Lane contains lanelets the EgoVehicle can drive in (e.g. for road merges at intersections)
            bool inEgo_Lanelet = false;
            std::vector<VehicularLanelet *> egoVehicle_currentLanelets;
            std::vector<size_t> egoVehicle_lanelets_ids;
            if (!inEgo_Lane) {
                // get current lanelets of ego Vehicle
                egoVehicle_currentLanelets = egoVehicleObj->getInLanelets();
                Journal::getJournal()->addLog("egoVehicle_currentLanelets contains " +
                                              std::to_string(egoVehicle_currentLanelets.size()) +
                                              " lanelets from Obstacle::getInLanelets().");

                // find all lanelets reachable from ego's current lanelets (via successors, not lateral)
                egoVehicle_lanelets_ids = findLaneletsFromCurrent(egoVehicle_currentLanelets);

                // check whether egoVehicle_lanelets_ids is contained in reachableLanes[i] (of current loop)
                for (j = 0; j < egoVehicle_lanelets_ids.size(); j++) {
                    if (inEgo_Lanelet) {
                        break;
                    }
                    for (k = 0; k < reachableLanes[i]->getAssLanelets().size(); k++) {
                        if (egoVehicle_lanelets_ids[j] == reachableLanes[i]->getAssLanelets()[k]->getId()) {
                            Journal::getJournal()->addLog("Lanelet " + std::to_string(egoVehicle_lanelets_ids[j]) +
                                                          " is reachable by ego and Vehicle.");

                            // set egoLane_idx (for M3 computation)
                            std::vector<Lane *> lanes_temp = findLaneByLanelet(lanes, egoVehicle_lanelets_ids[j]);
                            for (size_t l = 0; l < laneIds_egoVehicle.size(); l++) {
                                for (m = 0; m < lanes_temp.size(); m++) {
                                    if (laneIds_egoVehicle[l] == lanes_temp[m]->getId()) {
                                        Journal::getJournal()->addLog("egoLane_idx is set to " + std::to_string(l));

                                        egoLane_idx = l;
                                        inEgo_Lanelet = true;
                                        break;
                                    }
                                }
                            }
                            if (!inEgo_Lanelet) {
                                std::cout << "Lanelet " << egoVehicle_lanelets_ids[j]
                                          << " is reachable by ego Vehicle and Vehicle " << this->getId()
                                          << ", but not contained in laneIds_egoVehicle for M3" << std::endl;
                            }
                            break;
                        }
                    }
                }
            }
            Journal::getJournal()->addLog("inEgo_Lane is " + std::to_string(inEgo_Lane) +
                                          " and the laneIds_egoVehicle are ");

            for (j = 0; j < laneIds_egoVehicle.size(); j++) {
                Journal::getJournal()->addLog(std::to_string(laneIds_egoVehicle[j]) + ", ");
            }
            Journal::getJournal()->addLog("(and egoLane_idx is " + std::to_string(egoLane_idx) + ")");
            Journal::getJournal()->addLog("inEgo_Lanelet is " + std::to_string(inEgo_Lanelet) +
                                          " and the reachableLanelets_ids are ");
            for (j = 0; j < reachableLanelets_ids.size(); j++) {
                Journal::getJournal()->addLog(std::to_string(reachableLanelets_ids[j]) + ", ");
            }

            bool skip = false;              // skip subsequent time steps
            ssize_t time_inFrontOfEgo = -1; // for M3: time when the Vehicle can be legally in front of the ego Vehicle
            double vehicleBrakeDistance =
                0; // for M3: distance the other Vehicle has traveled after it was allowed to brake

            // intersect the occupancy M1 and M2 for each time interval
            for (k = 0; k < timeLength; k++) {
                std::vector<vertice> verticesOcc;

                if (skip) {
                    occMatrix[k][i].vertices.emplace_back(polygon_type{});
                } else if (this->getCompute_Occ_M1() && this->getCompute_Occ_M2() && k < verticesM1.size() &&
                           k < verticesM2.size() && verticesM1[k].outer().size() != 0 &&
                           verticesM2[k].outer().size() != 0) {

                    std::deque<polygon_type> output;
                    boost::geometry::validity_failure_type failure;

                    checkPolygons(reachableLanes[i], verticesM1[k], verticesM2[k]);

                    // intersect the occupancy M_1 and M_2
                    boost::geometry::intersection(verticesM2[k], verticesM1[k], output);

                    if ((inEgo_Lane || inEgo_Lanelet) && !output.empty() &&
                        boost::geometry::is_valid(output[0], failure) && this->getCompute_Occ_M3()) {

                        mpolygon_t verticesM3;
                        this->M3_safeDistanceOccupancy(egoVehicleObj->getInLane()[egoLane_idx], obstacle_timeInterval,
                                                       k, egoVehicle, egoLane_idx, &verticesM3,
                                                       (v_adjacentLanelets || inEgo_Lanelet), &time_inFrontOfEgo,
                                                       &vehicleBrakeDistance, output[0], shape_area, reachableLanes[i]);
                        manageIntersectionEgo(this, output, k, i, occMatrix, verticesM3, reachableLanes[i],
                                              polygonShape);
                    } else {
                        if (output.size() != 0) {

                            bool illegal = false;
                            if (boost::geometry::area(output[0]) < minimalSize) {
                                illegal = illegalOccupancy(reachableLanes[i]->getAssLanelets(), reachableLanelets_ids,
                                                           output[0], polygonShape[0]);
                            }
                            if (!illegal) {
                                occMatrix[k][i].vertices.emplace_back(output[0]);
                            } else {
                                skip = true;
                                Journal::getJournal()->addLog("skip is set to True");

                                occMatrix[k][i].vertices.emplace_back(polygon_type{});
                            }
                        } else if (output.size() == 0) {
                            occMatrix[k][i].vertices.emplace_back(polygon_type{});
                            Journal::getJournal()->addLog("output empty for Lane: " +
                                                          std::to_string(reachableLanes[i]->getId()));
                        }
                    }
                } else if (this->getCompute_Occ_M1() && k < verticesM1.size() && verticesM1[k].outer().size() != 0 &&
                           !(this->getCompute_Occ_M2())) {
                    // intersect the occupancy M_1 with the Lane border
                    // intersect with M3. Currently done by intersection with the complement of M3 due to buggy
                    // difference function (boost)
                    std::deque<polygon_type> output;
                    boost::geometry::intersection(reachableLanes[i]->getOuterPolygon(), verticesM1[k], output);

                    // intersect with M3. Currently done by intersection with the complement of M3 due to buggy
                    // difference function (boost)
                    if ((inEgo_Lane || inEgo_Lanelet) && !output.empty() && this->getCompute_Occ_M3()) {
                        mpolygon_t verticesM3;
                        this->M3_safeDistanceOccupancy(egoVehicleObj->getInLane()[egoLane_idx], obstacle_timeInterval,
                                                       k, egoVehicle, egoLane_idx, &verticesM3,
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
                            Journal::getJournal()->addLog("!M2 -> output empty for Lane: " +
                                                          std::to_string(reachableLanes[i]->getId()));
                        }
                    }
                } else if (this->getCompute_Occ_M2() && k < verticesM2.size() && verticesM2[k].outer().size() > 0 &&
                           !(this->getCompute_Occ_M1())) {
                    // occupancy M_2 is the complete occupancy
                    Journal::getJournal()->addLog("M2 is complete occupancy.");

                    if ((inEgo_Lane || inEgo_Lanelet) && this->getCompute_Occ_M3()) {
                        mpolygon_t verticesM3;
                        this->M3_safeDistanceOccupancy(
                            egoVehicleObj->getInLane()[egoLane_idx], obstacle_timeInterval, k, egoVehicle, egoLane_idx,
                            &verticesM3, (v_adjacentLanelets || inEgo_Lanelet), &time_inFrontOfEgo,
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
                    this->M3_safeDistanceOccupancy(egoVehicleObj->getInLane()[egoLane_idx], obstacle_timeInterval, k,
                                                   egoVehicle, egoLane_idx, &verticesM3,
                                                   (v_adjacentLanelets || inEgo_Lanelet), &time_inFrontOfEgo,
                                                   &vehicleBrakeDistance, output, shape_area, reachableLanes[i]);
                    occMatrix[k][i].vertices = verticesM3;
                    this->setOccType(3); // ToDo: question by Markus: required?
                    Journal::getJournal()->addLog("Complement of M3");

                } else {
                    // the occupancy is empty
                    occMatrix[k][i].vertices.emplace_back(polygon_type{});
                    Journal::getJournal()->addLog("Complement of M3 is empty for Obstacle " +
                                                  std::to_string(this->getId()) + " at Lane " +
                                                  std::to_string(reachableLanes[i]->getId()));
                }

                occMatrix[k][i].forLane.emplace_back(reachableLanes[i]);
                timeStruct tInterval;
                tInterval.startingTime = timeInterval.startingTime + timeInterval.timeStep * k;
                tInterval.timeStep = timeInterval.timeStep;
                tInterval.ending = timeInterval.startingTime + (k + 1) * timeInterval.timeStep;
                occMatrix[k][i].timeInterval = tInterval;
                double v_max_comb =
                    min(this->getVmax(), reachableLanes[i]->getMaxSpeedLimit() * (1 + this->getSpeedingFactor()));
                occMatrix[k][i].minVelo = minimalVelocity(
                    k * timeInterval.timeStep, this->getVelocity() - this->getVelocityError(), this->getAmax());
                occMatrix[k][i].maxVelo =
                    min(maximalVelocity((k + 1) * timeInterval.timeStep, this->getAmax(),
                                        this->getVelocity() + this->getVelocityError(), this->getVs(), this->getVmax()),
                        v_max_comb);
            }
        }
        this->setOccupancyMatrix(std::move(occMatrix));

        //  delete allocated memory for flipped lanes
        while (!(flippedLanes.empty())) {
            Lane *lanePt = flippedLanes.back();
            flippedLanes.pop_back();
            if (lanePt != 0) {
                delete lanePt;
                lanePt = 0;
            }
        }
    }
}

void Vehicle::manageSpeedingFactor() {
    /*
     * Manage constr_max_speed (maximum speed of Obstacle):
     * if speed of Obstacle is higher than the speed limit * speeding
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
                ((this->getVelocity() + this->getVelocityError()) / this->getInLane().front()->getMaxSpeedLimit()) - 1;

            this->setSpeedingFactor(speedingFactor_currently);
            this->setViolatedCvmaxLane(true); // set flag for violation of speedlimit constraint
        }
    }
}

void Vehicle::manageConstraints() {

    // Todo check if this can be done differently (e.g. rename parent)
    Obstacle::manageConstraints();

    /*
     * manage constr_no_backward (not allowing backward driving):
     * if speed of Obstacle is negative, backward driving must be considered
     */
    if (this->getConstrNoBackward() && (this->getVelocity() - this->getVelocityError()) < -1.0) {
        std::cout << "The speed of Obstacle " << this->getId()
                  << " (v = " << (this->getVelocity() - this->getVelocityError())
                  << ") is less than -1.0; thus, constr_no_backward is set to false" << std::endl;
        this->setConstrNoBackward(false);

        this->setViolatedCback(true); // set flag for violation of constraint
    }

    // check longitudinal acceleration
    if (this->getAccelerationLongitudinal() + this->getAccelerationLongitudinalError() > this->getAmaxLong()) {
        Journal::getJournal()->addLog(
            "The longitudinal acceleration of Obstacle " + std::to_string(this->getId()) + " (a_lon = " +
            std::to_string(this->getAccelerationLongitudinal() + this->getAccelerationLongitudinalError()) +
            ") is higher that its modelled maximum longitudinal acceleration (a_max,lon = " +
            std::to_string(this->getAmaxLong()) + ").");

        this->setAmaxLong(this->getAccelerationLongitudinal() + this->getAccelerationLongitudinalError());
        this->setViolatedCamaxLon(true);
    }

    if (this->getAccelerationLongitudinal() - this->getAccelerationLongitudinalError() < this->getAminLong()) {
        Journal::getJournal()->addLog(
            "The longitudinal acceleration of Obstacle " + std::to_string(this->getId()) + " (a_lon = " +
            std::to_string(this->getAccelerationLongitudinal() - this->getAccelerationLongitudinalError()) +
            ") is lower that its modelled maximum longitudinal acceleration (a_min,lon = " +
            std::to_string(this->getAminLong()) + ").");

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
        Journal::getJournal()->addLog(
            "The acceleration of Obstacle " + std::to_string(this->getId()) +
            "(a= " + std::to_string(this->getAcceleration()) +
            " is higher than its modelled maximum acceleration (a = a_max * v_s/v " +
            std::to_string((this->getAmax() * (this->getVs() / (this->getVelocity() + this->getVelocityError())))) +
            " for the switching velocity (v_s = " + std::to_string(this->getVs()) + ").");

        this->setVs(9999);

        this->setViolatedCengine(true); // set flag for violation of assumption
    }
}

void Vehicle::M1_accelerationBasedOccupancy(const timeStruct &timeInterval, mpolygon_t *occM1) {
    std::vector<vertice> p;
    std::vector<vertice> q;
    occM1->clear();

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        vertice q1;
        q1.x = 0;
        q1.y = 0;
        q.push_back(q1);
        // vertices p represent the occupancy with Vehicle dimensions (Theorem 1)
        p = addObjectDimensions(q, geoShape.getLength(), geoShape.getWidth());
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
    } else {

        size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
        occM1->resize(timeLength);

        double diagonal =
            std::sqrt(geoShape.getLength() * geoShape.getLength() + geoShape.getWidth() * geoShape.getWidth());
        double width, length;

        //#pragma omp parallel for schedule(guided) num_threads(NESTED_THREADS)
        for (size_t t = 0; t < timeLength; t++) {
            /*
             * calculate the polygon vertices q which represent the convex occupancy
             * in local coordinates without Vehicle dimensions:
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
                width =
                    std::sin(directionChange) * geoShape.getLength() + std::cos(directionChange) * geoShape.getWidth();

                if (directionChange < 0.3926991) // length is maximal for 22,5 degrees
                {
                    length = std::cos(directionChange) * geoShape.getLength() +
                             std::sin(directionChange) * geoShape.getWidth();
                } else {
                    length = diagonal;
                }
            } else {
                width = diagonal;
                length = diagonal;
            }

            // vertices p represent the occupancy with Vehicle dimensions (Theorem 1)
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

void Vehicle::M1_accelerationBasedOccupancy_tRadius(const timeStruct timeInterval, mpolygon_t *occM1) {
    std::vector<vertice> p;
    std::vector<vertice> q;
    occM1->clear();

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        vertice q1;
        q1.x = 0;
        q1.y = 0;
        q.push_back(q1);
        // vertices p represent the occupancy with Vehicle dimensions (Theorem 1)
        p = addObjectDimensions(q, geoShape.getLength(), geoShape.getWidth());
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
    } else {
        mpolygon_t circles =
            minimalTurningRadius(this->getWheelbase(), this->getMaxSteeringAngle(), this->getOrientationError());

        size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
        occM1->resize(timeLength);

        // calculate bounding box
        double diagonal =
            std::sqrt(geoShape.getLength() * geoShape.getLength() + geoShape.getWidth() * geoShape.getWidth());

        for (size_t t = 0; t < timeLength; t++) {
            /*
             * calculate the polygon vertices q which represent the convex occupancy
             * in local coordinates without Vehicle dimensions:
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

void Vehicle::M1_fast(const timeStruct &timeInterval, mpolygon_t *occM1) {
    std::vector<vertice> p;
    std::vector<vertice> q;

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        occM1->resize(1);

        vertice q1;
        q1.x = 0;
        q1.y = 0;
        q.push_back(q1);
        // vertices p represent the occupancy with Vehicle dimensions (Theorem 1)
        p = addObjectDimensions(q, geoShape.getLength(), geoShape.getWidth());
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
             * in local coordinates without Vehicle dimensions:
             * (special position and orientation) (Lemma 1)
             */
            q = accelerationOccupancyLocal_fast(this->getVelocity(), this->getVelocityError(), this->getAmax(),
                                                timeInterval.startingTime + t * timeInterval.timeStep,
                                                timeInterval.startingTime + (t + 1) * timeInterval.timeStep,
                                                this->getOrientationError());

            double diagonal =
                std::sqrt(geoShape.getLength() * geoShape.getLength() + geoShape.getWidth() * geoShape.getWidth());

            // vertices p represent the occupancy with Vehicle dimensions (Theorem 1)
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

void Vehicle::M2_laneFollowingOccupancy(Lane *curLane, timeStruct timeInterval,
                                        std::vector<size_t> *reachableLanelets_ids, mpolygon_t *occM2) {

    double v_max_M2 = min(this->getVmax(), curLane->getMaxSpeedLimit() * (1 + this->getSpeedingFactor()));

    /*
     * find the index of the Lane vertice of the inner bound which has the minimal
     * distance to the Obstacle's postion, which must not be in the current Lane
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
     * projection of the Obstacle's coordinates onto the inner bound, i.e. the
     * path variable xi at the vertice iBorder (xi = 0 at objPosition)
     * (instead of constructing the initial inner Lane bound which is
     * perdendicular to hStart)
     * xiObstacle is positive, if projection is behind in driving direction
     * xiObstacle is negative, if projection is in front in driving direction
     */
    double xiObstacle = calcProjectedDistance(iBorder, innerBound, temp);

    double xiClosest_t, xiClosest_tdt, xiFurthest, xiClosest;

    double diagonal = sqrt(geoShape.getLength() * geoShape.getLength() + geoShape.getWidth() * geoShape.getWidth());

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
        // shortest path through the current Lane starting at xiClosest and
        // ending at xiFurthest with subtracted and added half of the Obstacle's
        // length, respectively
        (*occM2)[i] = inflectionPointSegmentation(iPath, xiObstacle, (xiClosest - (0.5 * diagonal)),
                                                  (xiFurthest + (0.5 * diagonal)), curLane->getShortestPath(),
                                                  curLane->getLeftBorder(), curLane->getRightBorder(),
                                                  reachableLanelets_ids, curLane->getAssLanelets());
    }
}

void Vehicle::M3_safeDistanceOccupancy(Lane *egoLane, timeStruct timeInterval, size_t k, EgoVehicle *egoVehicle,
                                       size_t egoLane_idx, mpolygon_t *occM3_complement, bool overtakingPossible,
                                       ssize_t *time_inFrontOfEgo, double *vehicleBrakeDistance, polygon_type occM1M2,
                                       double vehicleShape_area, Lane *reachableLanes_i) {
    Journal::getJournal()->addLog("==================================================================================");
    Journal::getJournal()->addLog("invoked M3_safeDistanceOccupancy_Markus for Lane with id " +
                                  std::to_string(egoLane->getId()) +
                                  " and *time_inFrontOfEgo = " + std::to_string(*time_inFrontOfEgo) +
                                  " and overtakingPossible = " + std::to_string(overtakingPossible));

    // get time (depending on whether Vehicle can already be in front of the ego Vehicle)
    size_t t;
    if (*time_inFrontOfEgo < 0) {
        t = k;
    } else {
        t = *time_inFrontOfEgo;
    }

    // calculate maximal velocity of Vehicle
    double v_max_comb = min(this->getVmax(), egoLane->getMaxSpeedLimit() * (1 + this->getSpeedingFactor()));
    double vehicleVelocity_max =
        min(maximalVelocity((t + 1) * timeInterval.timeStep + timeInterval.startingTime, this->getAmaxLong(),
                            this->getVelocity() + this->getVelocityError(), this->getVs(), this->getVmax()),
            v_max_comb);

    // calculate safe distance
    double delta = 0.3; // reaction delay of ego Vehicle
    trajLane egoVehicleTrajectory = egoVehicle->getTrajectory()[egoLane_idx];
    double xiSafe_front = max(
        (1.0 /
         (2.0 * this->getAmax())) // ToDo: question by Markus: use min(this->getAminLong(), EgoVehicle->getAMinLong())?
                *
                (std::pow(egoVehicleTrajectory.trajectory[t].velocities[1], 2.0) - std::pow(vehicleVelocity_max, 2.0)) +
            egoVehicleTrajectory.trajectory[t].velocities[1] * delta,
        0.0);
    // ToDo: question by Markus: instead of a_max use min(this->getAminLong(), EgoVehicle->getAMinLong())?
    Journal::getJournal()->addLog(
        "xiSafe_front = " + std::to_string(xiSafe_front) + " with a_max = " + std::to_string(this->getAmax()) +
        ", EgoVehicle v_max(t) = " + std::to_string(egoVehicleTrajectory.trajectory[t].velocities[1]) +
        ", vehicleVelocity_max(t) = " + std::to_string(vehicleVelocity_max));

    // check whether the Vehicle can legally be in front of the ego Vehicle
    if (overtakingPossible && *time_inFrontOfEgo < 0) {
        if (this->isInFrontOfEgo_Markus(egoVehicle, egoLane_idx, egoLane, occM1M2, vehicleShape_area, xiSafe_front,
                                        k)) // based on performedLaneChange()
        {
            // the Vehicle can be in front of the Vehicle since the last time step
            if (k < 1) {
                *time_inFrontOfEgo = 0;
            } else {
                *time_inFrontOfEgo = k - 1;
            }
            Journal::getJournal()->addLog("time_inFrontOfEgo is updated to " + std::to_string(*time_inFrontOfEgo));

            // update t, max. Vehicle velocity, and safe distance to the first time the Vehicle was in front
            t = *time_inFrontOfEgo;
            vehicleVelocity_max =
                min(maximalVelocity((t + 1) * timeInterval.timeStep + timeInterval.startingTime, this->getAmaxLong(),
                                    this->getVelocity() + this->getVelocityError(), this->getVs(), this->getVmax()),
                    v_max_comb);
            xiSafe_front = max((1.0 / (2.0 * this->getAmax())) // ToDo: question by Markus: use min(this->getAminLong(),
                                                               // EgoVehicle->getAMinLong())?
                                       * (std::pow(egoVehicleTrajectory.trajectory[t].velocities[1], 2.0) -
                                          std::pow(vehicleVelocity_max, 2.0)) +
                                   egoVehicleTrajectory.trajectory[t].velocities[1] * delta,
                               0.0);
        }
    }

    // update the minimal distance the other Vehicle has traveled after it was allowed to brake
    //(but only if it has not reached zero velocity yet, so that driving backwards is not considered)
    double vehicleVelocity_min = minimalVelocity(t * timeInterval.timeStep + timeInterval.startingTime,
                                                 this->getVelocity() - this->getVelocityError(), -this->getAminLong());
    if (*time_inFrontOfEgo >= 0 &&
        (vehicleVelocity_min + this->getAminLong() * ((k - t) * timeInterval.timeStep + timeInterval.startingTime) >
         0)) {
        *vehicleBrakeDistance =
            vehicleVelocity_min * ((k - t) * timeInterval.timeStep + timeInterval.startingTime) +
            this->getAminLong() / 2.0 * std::pow(((k - t) * timeInterval.timeStep + timeInterval.startingTime), 2.0);
    }
    Journal::getJournal()->addLog(
        "vehicleBrakeDistance = " + std::to_string(*vehicleBrakeDistance) + " with vehicleVelocity_min = " +
        std::to_string(vehicleVelocity_min) + " while v(k) = " + std::to_string(vehicleVelocity_min) +
        std::to_string(this->getAminLong() * ((k - t) * timeInterval.timeStep) + timeInterval.startingTime));

    // get access to Shape values of ego Vehicle
    double diagonal = sqrt(geoShape.getLength() * geoShape.getLength() + geoShape.getWidth() * geoShape.getWidth());

    // compute the bounds of M3
    double closest = egoVehicleTrajectory.projectedDist -
                     diagonal / 2.0; // egoVehicleTrajectory.trajectory[0].distances[0] is always 0
    double furthest = egoVehicleTrajectory.trajectory[t].distances[1] + xiSafe_front +
                      egoVehicleTrajectory.projectedDist + diagonal / 2.0 + *vehicleBrakeDistance;
    Journal::getJournal()->addLog("followCenterLine at k = " + std::to_string(k) + " with t = " + std::to_string(t) +
                                  ", vehicleVelocity_max = " + std::to_string(vehicleVelocity_max) +
                                  ", xiSafe_front = " + std::to_string(xiSafe_front) +
                                  ", closest = " + std::to_string(closest - egoVehicleTrajectory.projectedDist) +
                                  ", and furthest = " + std::to_string(furthest - egoVehicleTrajectory.projectedDist));

    // construct M3 for the current time interval along the Lane
    // (note that other followCenterLine function does not compute the complement)
    Vehicle *vehicleObj = &(egoVehicle->getVehicleObj());
    vertice temp = vertice{vehicleObj->getXpos(), vehicleObj->getYpos()}; // dummy to call followCenterLine
    bool frontInfinity = false;
    if (*time_inFrontOfEgo < 0) {
        frontInfinity = true;
    } // the Vehicle can be nowhere in front of the ego Vehicle
    *occM3_complement =
        followCenterLine(egoLane, egoVehicleTrajectory.iPath, closest, furthest, false, -1, temp, frontInfinity);

    // fix to add parts of the reachableLanes_i to occM3_complement which is constructed along egoLane
    // (fix is only required since we have to use the complement of M3 due to buggy difference function)
    polygon_type occM3 = followCenterLine(egoLane, egoVehicleTrajectory.iPath, closest, furthest);


    mpolygon_t output;
    for (size_t j = 0; j < reachableLanes_i->getAssLanelets().size(); j++) {
        VehicularLanelet *lanelet_temp = reachableLanes_i->getAssLanelets()[j];
        polygon_type polygon; // fix to avoid pointer of pointer (does not work with pybind)
        if (!lanelet_temp->getLeftBorderVertices().empty()) {
            polygon.outer().resize(lanelet_temp->getLeftBorderVertices().size() * 2 + 1);
            std::size_t idx_poly = 0;

            for (auto &it : lanelet_temp->getLeftBorderVertices()) {
                polygon.outer()[idx_poly] = point_type{it.x, it.y};
                idx_poly++;
            }

            // tried to use boost::adaptors::reversed but the last element of the reverse cycle was wrong
            idx_poly = polygon.outer().size() - 2;
            for (auto &it : lanelet_temp->getRightBorderVertices()) {
                polygon.outer()[idx_poly] = point_type{it.x, it.y};
                idx_poly--;
            }

            idx_poly = polygon.outer().size() - 1;
            polygon.outer()[idx_poly] =
                point_type{lanelet_temp->getLeftBorderVertices()[0].x, lanelet_temp->getLeftBorderVertices()[0].y};
        }
        boost::geometry::intersection(polygon, occM3, output);
        if (output.empty()) {
            Journal::getJournal()->addLog("added Lanelet " + std::to_string(lanelet_temp->getId()) + " with size of " +
                                          std::to_string(boost::geometry::area(polygon)) + " to occM3_complement");

            (*occM3_complement).emplace_back(polygon);
        }
    }
    Journal::getJournal()->addLog("finished M3_safeDistanceOccupancy_Markus with occM3_complement->size() " +
                                  std::to_string(occM3_complement->size()));

    for (size_t m = 0; m < occM3_complement->size(); m++) {
        Journal::getJournal()->addLog("with occM3_complement[" + std::to_string(m) + "] which has an area of " +
                                      std::to_string(boost::geometry::area((*occM3_complement)[m])));
//        // get vertice
//        for(auto it = boost::begin(boost::geometry::exterior_ring((*occM3_complement)[m])); it != boost::end(boost::geometry::exterior_ring((*occM3_complement)[m])); ++it)
//        {
//            double x = boost::geometry::get<0>(*it);
//            double y = boost::geometry::get<1>(*it);
//            Journal::getJournal()->addLog("and vertice of x=" + std::to_string(x) + ", y=" + std::to_string(y));
//        }
    }
}

// TODO: write test for this method (and overtakingPossible as well)
bool Vehicle::possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) {
    bool interaction;

    if (getIsStatic()) {
        interaction = Obstacle::possibleIntersection(egoM1Polygon, timeInterval);
    } else {
        // adjust time horizon if Obstacle data is from a previous time stamp
        timeStruct obstacle_timeInterval = timeInterval;
        double offset = this->getOffset();
        if (offset > 0.0) {
            obstacle_timeInterval.startingTime += offset;
            obstacle_timeInterval.ending += offset;
        }

        mpolygon_t polygonM1;
        // calculate big M1 for the whole time horizon
        this->M1_fast(timeStruct{0.0, obstacle_timeInterval.ending, obstacle_timeInterval.ending}, &polygonM1);

        // omit Obstacle if there is no possible interaction
        if (boost::geometry::intersects(polygonM1[0], *egoM1Polygon)) {
            interaction = true;
        } else {
            interaction = false;
        }
    }

    return interaction;
}

// folowing vehicles can not overtake ego Vehicle
bool Vehicle::overtakingPossible(bool multiLanes, EgoVehicle *egoVehicle, size_t egoLane_idx, Lane *curLane) {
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

// determines whether the Vehicle can already be legally in front of the ego Vehicle
// (based on performedLaneChange)
bool Vehicle::isInFrontOfEgo_Markus(EgoVehicle *egoVehicle, size_t egoLane_idx, Lane *egoLane, polygon_type occM1M2,
                                    double vehicleShape_area, double xiSafe_front, size_t k) {

    if (vehicleShape_area < boost::geometry::area(occM1M2)) {
        // get access to Shape values of ego Vehicle
        double diagonal = sqrt(geoShape.getLength() * geoShape.getLength() + geoShape.getWidth() * geoShape.getWidth());

        // create polygon of the Lane area in front of the ego Vehicle
        double front = 9999999; // infinity
        trajLane egoVehicleTrajectory = egoVehicle->getTrajectory()[egoLane_idx];
        double back = egoVehicleTrajectory.trajectory[k].distances[1] + xiSafe_front +
                      egoVehicleTrajectory.projectedDist + diagonal / 2.0;
        polygon_type laneInFrontOfEgo = followCenterLine(egoLane, egoVehicleTrajectory.iPath, back, front);

        // determine whether Vehicle completely fits in the area in front of the ego Vehicle
        mpolygon_t output;
        boost::geometry::intersection(occM1M2, laneInFrontOfEgo, output);
        Journal::getJournal()->addLog(
            "back = " + std::to_string(back) + ", vehicleShape_area = " + std::to_string(vehicleShape_area) +
            ", area(laneInFrontOfEgo) = " + std::to_string(boost::geometry::area(laneInFrontOfEgo)) +
            ", area(output) = " + std::to_string(boost::geometry::area(output)) + ", is output empty? " +
            std::to_string(output.empty()));

        if ((!output.empty()) && (vehicleShape_area < boost::geometry::area(output[0]))) {
            Journal::getJournal()->addLog("isInFrontOfEgo_Markus returns TRUE with area(output[0]) = " +
                                          std::to_string(boost::geometry::area(output[0])));
            return true;
        }
    }
    Journal::getJournal()->addLog(
        "isInFrontOfEgo_Markus returns false with vehicleShape_area = " + std::to_string(vehicleShape_area) +
        " and area(occM1M2) = " + std::to_string(boost::geometry::area(occM1M2)));

    return false;
}

bool Vehicle::checkInLanelet(const std::vector<VehicularLanelet *> &inLanelet,
                             const std::vector<VehicularLanelet *> &lanelets, timeStruct &timeInterval,
                             mpolygon_t &verticesM1) {
    // no M2 nor M3 calc if Obstacle is not in a Lanelet
    if (!inLanelet.empty()) {
        return false;
    }
    // return M1 occupancies if Obstacle is in road network (but not in a Lanelet with approx. same orientation)
    if (lanelets.empty() || this->getInRoadNetwork()) {
        if (this->getInRoadNetwork()) {
            this->setNoInitialLanelet(true);
        }
        size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);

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
        Journal::getJournal()->addLog("Obstacle " + std::to_string(this->getId()) +
                                      " is not in Lane. Only considering M1.");

    } else {
        Journal::getJournal()->addLog("Obstacle " + std::to_string(this->getId()) +
                                      " is not in a Lane. This object is not considered.");
    }
    return true;
}
