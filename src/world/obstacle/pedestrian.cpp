#include "pedestrian.h"
#include "../../geometry/geometricOperations.h"
#include "../../prediction/occupancyCalculation.h"
#include "../Journal.h"
#include "../lanelets/lanelet_operations.h"
#include <chrono>

// Declare strategies for buffer operation (enlarge polygon)
boost::geometry::strategy::buffer::join_round join_strategy;
boost::geometry::strategy::buffer::end_round end_strategy;
boost::geometry::strategy::buffer::point_circle point_strategy;
boost::geometry::strategy::buffer::side_straight side_strategy;

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update a specific property of this pedestrian.
///
///     See Scenario::updateProperties() for more information.
///
/// \param[in] name = Name of the property to be updated. The supported properties are:///
///        - num_vert
///        - computeOccDynamicBased
///        - computeOccRuleBased
///        - bstop
///        - bperp
///        - bslack
///        - bprio
///        - a_stop
///        - dperp
///        - dslack
///        - compute_bSlack
///        - compute_bStop
///        - compute_bPerp
///        - notOnRoad
///        - alpha_perp
///        - prev_maxVelo
///        - firstOccurence
/// \param[in] value = variant<bool, float> of the value that the property should be set to. Should contain a value
///                    that matches the field type.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t pedestrian::updateProperty(const std::string &name, const std::variant<bool, float> &value) {
    /*
     * As far as my limited knowledge goes, these have to be hardcoded since there is no reflection in C++.
     * These definitions can possibly also be done using a recursion loop in preprocessor statements or the boost
     * preprocessor library as well,
     * have a look at https://stackoverflow.com/questions/319328/how-to-write-a-while-loop-with-the-c-preprocessor
     */
    if (name == "num_vert") {
        num_vert = std::get<float>(value);
    } else if (name == "computeOccDynamicBased") {
        computeOccDynamicBased = std::get<bool>(value);
    } else if (name == "computeOccRuleBased") {
        computeOccRuleBased = std::get<bool>(value);
    } else if (name == "bstop") {
        bstop = std::get<bool>(value);
    } else if (name == "bperp") {
        bperp = std::get<bool>(value);
    } else if (name == "bslack") {
        bslack = std::get<bool>(value);
    } else if (name == "bprio") {
        bprio = std::get<bool>(value);
    } else if (name == "a_stop") {
        a_stop = std::get<float>(value);
    } else if (name == "dperp") {
        dperp = std::get<float>(value);
    } else if (name == "dslack") {
        dslack = std::get<float>(value);
    } else if (name == "compute_bSlack") {
        compute_bSlack = std::get<bool>(value);
    } else if (name == "compute_bStop") {
        compute_bStop = std::get<bool>(value);
    } else if (name == "compute_bPerp") {
        compute_bPerp = std::get<bool>(value);
    } else if (name == "notOnRoad") {
        notOnRoad = std::get<bool>(value);
    } else if (name == "alpha_perp") {
        alpha_perp = std::get<float>(value);
    } else if (name == "prev_maxVelo") {
        prev_maxVelo = std::get<float>(value);
    } else if (name == "firstOccurence") {
        firstOccurence = std::get<bool>(value);
    } else {
        uint8_t result = obstacle::updateProperty(name, value);
        if (result) {
            return result;
        }
    }
    return 0;
}

/*
 * getter functions
 */
size_t pedestrian::getNumVert() const { return num_vert; }

bool pedestrian::getComputeOccDynamicBased() const { return computeOccDynamicBased; }

bool pedestrian::getComputeOccRuleBased() const { return computeOccRuleBased; }

vertice pedestrian::getPRoadBoundary() const { return pRoadBoundary; }

bool pedestrian::getbStop() const { return bstop; }

bool pedestrian::getbPerp() const { return bperp; }

double pedestrian::getdSlack() const { return dslack; }

bool pedestrian::getbSlack() const { return bslack; }

bool pedestrian::getbPrio() const { return bprio; }

double pedestrian::getdPerp() const { return dperp; }

double pedestrian::getAstop() const { return a_stop; }

bool pedestrian::getCompute_bSlack() const { return compute_bSlack; }

bool pedestrian::getCompute_bStop() const { return compute_bStop; }

bool pedestrian::getCompute_bPerp() const { return compute_bPerp; }

bool pedestrian::getNotOnRoad() const { return notOnRoad; }

double pedestrian::getAlpha_perp() const { return alpha_perp; }

double pedestrian::getPrevVelo() const { return prev_maxVelo; }

polygon_type pedestrian::getOperp() const { return O_perp; }

shape &pedestrian::getGeoShape() { return geoShape; }

/*
 * setter functions
 */
void pedestrian::setPrevVelo(const double velo) { prev_maxVelo = velo; }

void pedestrian::setNumVert(const size_t num) { num_vert = num; }

void pedestrian::setComputeOccDynamicBased(const bool val) { computeOccDynamicBased = val; }

void pedestrian::setComputeOccRuleBased(const bool val) { computeOccRuleBased = val; }

void pedestrian::setPRoadBoundary(const vertice vert) { pRoadBoundary = vert; }

void pedestrian::setbStop(const bool val) { bstop = val; }

void pedestrian::setbPerp(const bool val) { bperp = val; }

void pedestrian::setbPrio(const bool val) { bprio = val; }

void pedestrian::setbSlack(const bool val) { bslack = val; }

void pedestrian::setdSlack(const double val) { dslack = val; }

void pedestrian::setdPerp(const double perp) { dperp = perp; }

void pedestrian::setAstop(const double val) { a_stop = val; }

void pedestrian::setCompute_bSlack(const double val) { compute_bSlack = val; }

void pedestrian::setCompute_bStop(const double val) { compute_bStop = val; }

void pedestrian::setCompute_bPerp(const double val) { compute_bPerp = val; }

void pedestrian::setNotOnRoad(const bool val) { notOnRoad = val; }

void pedestrian::setAlpha_perp(const double val) { alpha_perp = val; }

void pedestrian::setOperp(const polygon_type poly) { O_perp = poly; }

// functions
polygon_type pedestrian::accOccPedestrian(double t, double dt) {
    std::vector<vertice> M1_vertices;

    circle circle_t1, circle_t2;

    std::vector<vertice> vertices_t1, vertices_t2;

    double t1 = 0;
    double t2 = 0;

    t2 = t + dt;

    // set t_start and t_end of prediction time interval
    if (this->getVelocity() - this->getVelocityError() < 0 && this->getVelocity() + this->getVelocityError() > 0) {
        // if velocities are both positive and negative, the homogeneous
        // solution for min(velocity) must be propagated until t + dt
        t1 = t + dt;
    } else {
        t1 = t;
    }

    // input solutions plus dimensions
    double radius_input = 0.5 * this->getAmax() * std::pow((t2), 2.0) + geoShape.getRadius();

    // homogeneous solution is annulus sector
    double uncertain_orientation = this->getOrientationError();

    /*
     * input solution plus dimensions and position uncertainty (over-approximated as circle)
     * (time is t_2; if splitting input solution for t_1 and t_2, we would need
     * to check for change of sign in velocity)
     */

    polygon_type polygon_result;

    if (uncertain_orientation > std::pow(10.0, -9.0)) {
        circle_t1.setRadius((this->getVelocity() - this->getVelocityError()) * t1);
        circle_t1.setCenter(0, 0);
        vertices_t1 =
            encloseSectionByPolygon(circle_t1, this->getNumVert(), -uncertain_orientation, uncertain_orientation);
        circle_t2.setRadius((this->getVelocity() + this->getVelocityError()) * t2);
        circle_t2.setCenter(0, 0);
        vertices_t2 =
            encloseSectionByPolygon(circle_t2, this->getNumVert(), -uncertain_orientation, uncertain_orientation);

        // Declare strategies
        boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(radius_input);

        // Construct polygon
        polygon_type occ_t1t2;
        if (!vertices_t1.empty()) {
            int m;
            size_t idx = 0;
            occ_t1t2.outer().resize(vertices_t1.size() + vertices_t2.size() + 1);
            for (m = 0; m < (int)vertices_t1.size(); m++) {
                occ_t1t2.outer()[idx] = point_type{vertices_t1[m].x, vertices_t1[m].y};
                idx++;
            }
            for (m = vertices_t2.size() - 1; m >= 0; m--) {
                occ_t1t2.outer()[idx] = point_type{vertices_t2[m].x, vertices_t2[m].y};
                idx++;
            }

            occ_t1t2.outer().back() = point_type{vertices_t1[0].x, vertices_t1[0].y};
        }

        polygon_type hull;

        boost::geometry::correct(occ_t1t2);

        boost::geometry::convex_hull(occ_t1t2, hull);

        // Declare output
        std::deque<polygon_type> result;

        boost::geometry::buffer(hull, result, distance_strategy, side_strategy, join_strategy, end_strategy,
                                point_strategy);
        polygon_result = result[0];
    } else // homogeneous solution is only a line (thus, we directly add radius_input)
    {
        circle_t1.setRadius(radius_input);
        circle_t1.setCenter((this->getVelocity() - this->getVelocityError()) * t1, 0);
        vertices_t1 = encloseByPolygon(circle_t1, this->getNumVert());
        circle_t2.setRadius(radius_input);
        circle_t2.setCenter((this->getVelocity() + this->getVelocityError()) * t2, 0);
        vertices_t2 = encloseByPolygon(circle_t2, this->getNumVert());

        // Construct polygon
        polygon_type occ;
        int m;
        for (m = 0; m < (int)vertices_t1.size(); m++) {
            boost::geometry::append(occ, point_type{vertices_t1[m].x, vertices_t1[m].y});
        }
        for (m = vertices_t2.size() - 1; m >= 0; m--) {
            boost::geometry::append(occ, point_type{vertices_t2[m].x, vertices_t2[m].y});
        }
        boost::geometry::append(occ, point_type{vertices_t1[0].x, vertices_t1[0].y});
        boost::geometry::convex_hull(occ, polygon_result);
    }

    return polygon_result;
}

// predicts the occupancy of the obstacle on the given map for the given time interval
void pedestrian::computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                                      timeStruct &timeInterval, EgoVehicle *egoVehicle, mpolygon_t &unionLanelets) {
    if (getIsStatic()) {
        obstacle::computeOccupancyCore(lanelets, lanes, timeInterval, egoVehicle, unionLanelets);
    } else {
        // get time interval properties
        float ts = timeInterval.startingTime;
        float dt = timeInterval.timeStep;
        float tf = timeInterval.ending;
        size_t numTimeIntervals = round((tf - ts) / dt);

        polygon_type accOcc_tvmax;
        mpolygon_t accOcc, velOcc;
        mpolygon_t dynamicOcc;
        std::vector<std::vector<vertice>> dynOcc;

        mpolygon_t ruleOcc;

        size_t i; // iterator

        if (this->getComputeOccDynamicBased()) {
            // --- dynamic-based occupancy prediction for consecutive time intervals ---

            double t_vmax =
                std::max(0.0, ((this->getVmax() - std::abs((this->getVelocity() + this->getVelocityError()))) /
                               this->getAmax()));
            accOcc_tvmax = this->accOccPedestrian(t_vmax, 0);

            // Declare output
            std::deque<polygon_type> result;
            velOcc.resize(numTimeIntervals);
            accOcc.resize(numTimeIntervals);

            for (i = 0; i < numTimeIntervals; i++) {

                accOcc[i] = this->accOccPedestrian(ts + i * dt, dt);
                if (ts + i * dt <= t_vmax) {
                    velOcc[i] = polygon_type();
                } else {
                    boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(
                        this->getVmax() * ((ts + (i + 1) * dt) - t_vmax));
                    boost::geometry::buffer(accOcc_tvmax, result, distance_strategy, side_strategy, join_strategy,
                                            end_strategy, point_strategy);
                    velOcc[i] = result[0];
                }
            }

            // intersect occupancy of the two models for each time interval
            dynOcc.resize(numTimeIntervals);
            for (i = 0; i < numTimeIntervals; i++) {
                std::vector<vertice> dynOcc_i;
                if ((ts + i * dt <= t_vmax) && accOcc[i].outer().size() != 0) {

                    std::vector<point_type> const &points = accOcc[i].outer();
                    dynOcc_i.resize(points.size());
                    size_t idx = 0;
                    for (std::vector<point_type>::size_type it = 0; it < points.size(); ++it) {
                        vertice temp;
                        temp.x = double(get<0>(points[it]));
                        temp.y = double(get<1>(points[it]));
                        dynOcc_i[idx] = temp;
                        idx++;
                    }
                } else if (accOcc[i].outer().size() != 0 && velOcc[i].outer().size() != 0) {
                    std::deque<polygon_type> output;
                    boost::geometry::intersection(accOcc[i], velOcc[i], output);

                    if (output.size() != 0) {
                        std::vector<point_type> const &points = output[0].outer();
                        dynOcc_i.resize(points.size());
                        size_t idx = 0;
                        for (std::vector<point_type>::size_type it = 0; it < points.size(); ++it) {
                            vertice temp;
                            temp.x = double(get<0>(points[it]));
                            temp.y = double(get<1>(points[it]));
                            dynOcc_i[idx] = temp;
                            idx++;
                        }
                    } else {
                        std::cout << "something went wrong" << std::endl;
                    }
                } else {
                    std::runtime_error("Error");
                }
                // translate and rotate vertices according to the pedestrian's position and orientation
                dynOcc[i] = rotateAndTranslateVertices(dynOcc_i, vertice{this->getXpos(), this->getYpos()},
                                                       this->getOrientation());
            }

            dynamicOcc.clear();
            dynamicOcc.shrink_to_fit();
            dynamicOcc.resize(numTimeIntervals);
            for (i = 0; i < numTimeIntervals; i++) {
                polygon_type dynBased_Occ;
                size_t m;

                dynBased_Occ.outer().resize(dynOcc[i].size() + 1);
                for (m = 0; m < dynOcc[i].size(); m++) {
                    dynBased_Occ.outer()[m] = point_type{dynOcc[i][m].x, dynOcc[i][m].y};
                }
                dynBased_Occ.outer().back() = point_type{dynOcc[i][0].x, dynOcc[i][0].y};
                dynamicOcc[i] = dynBased_Occ;
            }
        }

        // Compute rule-based occupancy for consecutive time intervals
        if (this->getComputeOccRuleBased() && !lanelets.empty()) {

            vertice closest_vert;
            vertice point1, point2;
            vertice pLambda;
            double shortest_dist = 99999;
            double cur_dist;
            vehicularLanelet *closestLanelet = 0;
            vertice pos = vertice{this->getXpos(), this->getYpos()};

            // get lanelets of pedestrian pos (x,y)
            std::vector<vehicularLanelet *> inLaneletOfCenterPos = findTracksByPosition(lanelets, pos.x, pos.y);
            Journal::getJournal()->addLog("inLaneletOfCenterPos contains the lanelets with id ");

            std::cout << "inLaneletOfCenterPos contains the lanelets with id ";
            for (i = 0; i < inLaneletOfCenterPos.size(); i++) {
                Journal::getJournal()->addLog(std::to_string(inLaneletOfCenterPos[i]->getId()) + ", ");
            }

            // get lanelets of pedestrian initial occupancy
            std::vector<vertice> vertices_circ = encloseByPolygon(geoShape, this->getNumVert());
            vertices_circ = rotateAndTranslateVertices(vertices_circ, pos, 0);
            polygon_type polygonShape;
            polygonShape.outer().resize(vertices_circ.size() + 1);
            for (i = 0; i < vertices_circ.size(); i++) {
                polygonShape.outer()[i] = point_type{vertices_circ[i].x, vertices_circ[i].y};
            }
            if (vertices_circ.size() > 0) {
                polygonShape.outer().back() = point_type{vertices_circ[0].x, vertices_circ[0].y};
            }
            std::vector<vehicularLanelet *> inLanelet = findTracksByShape(lanelets, &polygonShape);
            Journal::getJournal()->addLog("inLanelet contains the lanelets with id ");
            for (i = 0; i < inLanelet.size(); i++) {
                Journal::getJournal()->addLog(std::to_string(inLanelet[i]->getId()) + ", ");
            }

            // find closest point on lanelet boundary
            if (inLanelet.empty()) {
                for (size_t j = 0; j < lanelets.size(); j++) {
                    for (size_t idx = 0; idx < lanelets[j]->getLeftBorder().size() - 1; idx++) {
                        pLambda = closestPointOnLine(lanelets[j]->getLeftBorder()[idx],
                                                     lanelets[j]->getLeftBorder()[idx + 1], pos);
                        cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                        if (cur_dist < shortest_dist) {
                            shortest_dist = cur_dist;
                            closestLanelet = lanelets[j];
                            point1 = lanelets[j]->getLeftBorder()[idx];
                            point2 = lanelets[j]->getLeftBorder()[idx + 1];
                            closest_vert = pLambda;
                        }
                        pLambda = closestPointOnLine(lanelets[j]->getRightBorder()[idx],
                                                     lanelets[j]->getRightBorder()[idx + 1], pos);
                        cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                        if (cur_dist < shortest_dist) {
                            shortest_dist = cur_dist;
                            closestLanelet = lanelets[j];
                            point1 = lanelets[j]->getRightBorder()[idx];
                            point2 = lanelets[j]->getRightBorder()[idx + 1];
                            closest_vert = pLambda;
                        }
                    }
                }
            } else {
                // use lanelet with minimal curvature
                if (inLanelet.size() > 1) {
                    double min_curvature = 0;
                    bool init = true;

                    for (size_t lanelet_iter = 0; lanelet_iter < inLanelet.size(); lanelet_iter++) {
                        if (inLanelet[lanelet_iter]->getRightBorder().size() > 2) {
                            double curvature = curvatureOfPoints(
                                inLanelet[lanelet_iter]->getRightBorder().front(),
                                inLanelet[lanelet_iter]
                                    ->getRightBorder()[inLanelet[lanelet_iter]->getRightBorder().size() / 2.0],
                                inLanelet[lanelet_iter]->getRightBorder().back());
                            if (curvature < min_curvature || init) {
                                min_curvature = curvature;
                                init = false;
                                closestLanelet = inLanelet[lanelet_iter];
                            }
                        } else {
                            init = false;
                            closestLanelet = inLanelet[lanelet_iter];
                            break;
                        }
                    }
                } else {
                    closestLanelet = inLanelet.front();

                    for (size_t idx = 0; idx < closestLanelet->getLeftBorder().size() - 1; idx++) {
                        pLambda = closestPointOnLine(closestLanelet->getLeftBorder()[idx],
                                                     closestLanelet->getLeftBorder()[idx + 1], pos);
                        cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                        if (cur_dist < shortest_dist) {
                            shortest_dist = cur_dist;
                            point1 = closestLanelet->getLeftBorder()[idx];
                            point2 = closestLanelet->getLeftBorder()[idx + 1];
                            closest_vert = pLambda;
                        }
                        pLambda = closestPointOnLine(closestLanelet->getRightBorder()[idx],
                                                     closestLanelet->getRightBorder()[idx + 1], pos);
                        cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                        if (cur_dist < shortest_dist) {
                            shortest_dist = cur_dist;
                            point1 = closestLanelet->getRightBorder()[idx];
                            point2 = closestLanelet->getRightBorder()[idx + 1];
                            closest_vert = pLambda;
                        }
                    }
                }
            }

            size_t adjLeft = 0;
            size_t adjRight = 0;

            std::vector<vehicularLanelet *> adjPointer = closestLanelet->getAdjacentLeft();
            int right = 0;
            vehicularLanelet *adjLeftPointer = closestLanelet;

            std::string dir = closestLanelet->getAdjacentLeftDir();
            while (adjPointer.size() > 0) {
                if (dir != "same") {
                    right = 1;
                }
                adjLeft++;
                if (right == 1) {
                    dir = adjPointer[0]->getAdjacentRightDir();
                    adjLeftPointer = adjPointer[0];
                    adjPointer = adjPointer[0]->getAdjacentRight();
                } else {
                    dir = adjPointer[0]->getAdjacentLeftDir();
                    adjLeftPointer = adjPointer[0];
                    adjPointer = adjPointer[0]->getAdjacentLeft();
                }
            }
            right = 1;

            adjPointer = closestLanelet->getAdjacentRight();
            dir = closestLanelet->getAdjacentRightDir();
            vehicularLanelet *adjRightPointer = closestLanelet;
            while (adjPointer.size() > 0) {
                if (dir != "same") {
                    right = 0;
                }
                adjRight++;

                if (right == 1) {
                    dir = adjPointer[0]->getAdjacentRightDir();
                    adjRightPointer = adjPointer[0];
                    adjPointer = adjPointer[0]->getAdjacentRight();
                } else {
                    dir = adjPointer[0]->getAdjacentLeftDir();
                    adjRightPointer = adjPointer[0];
                    adjPointer = adjPointer[0]->getAdjacentLeft();
                }
            }

            vertice closest_vert_left = vertice{0, 0};
            vertice closest_vert_right = vertice{0, 0};

            if (adjLeftPointer->getAdjacentLeft().size() == 0) {
                shortest_dist = 99999;
                // compute closest point on lanelet boundary
                for (size_t idx = 0; idx < adjLeftPointer->getLeftBorder().size() - 1; idx++) {
                    pLambda = closestPointOnLine(adjLeftPointer->getLeftBorder()[idx],
                                                 adjLeftPointer->getLeftBorder()[idx + 1], pos);
                    cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                    if (cur_dist < shortest_dist) {
                        shortest_dist = cur_dist;
                        closest_vert_left = pLambda;
                    }
                }
            } else {
                shortest_dist = 99999;
                // compute closest point on lanelet boundary
                for (size_t idx = 0; idx < adjLeftPointer->getRightBorder().size() - 1; idx++) {
                    pLambda = closestPointOnLine(adjLeftPointer->getRightBorder()[idx],
                                                 adjLeftPointer->getRightBorder()[idx + 1], pos);
                    cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                    if (cur_dist < shortest_dist) {
                        shortest_dist = cur_dist;
                        closest_vert_left = pLambda;
                    }
                }
            }
            if (adjRightPointer->getAdjacentRight().size() == 0) {
                shortest_dist = 99999;
                for (size_t idx = 0; idx < adjRightPointer->getRightBorder().size() - 1; idx++) {
                    pLambda = closestPointOnLine(adjRightPointer->getRightBorder()[idx],
                                                 adjRightPointer->getRightBorder()[idx + 1], pos);
                    cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                    if (cur_dist < shortest_dist) {
                        shortest_dist = cur_dist;
                        closest_vert_right = pLambda;
                    }
                }
            } else {
                shortest_dist = 99999;
                for (size_t idx = 0; idx < adjRightPointer->getLeftBorder().size() - 1; idx++) {
                    pLambda = closestPointOnLine(adjRightPointer->getLeftBorder()[idx],
                                                 adjRightPointer->getLeftBorder()[idx + 1], pos);
                    cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
                    if (cur_dist < shortest_dist) {
                        shortest_dist = cur_dist;
                        closest_vert_right = pLambda;
                    }
                }
            }

            // closest vertex on road boundary
            vertice closer_vert = closest_vert_left;
            vertice outer_vert = closest_vert_right;
            if (std::sqrt(std::pow(this->getXpos() - closest_vert_left.x, 2.0) +
                          std::pow(this->getYpos() - closest_vert_left.y, 2.0)) >
                std::sqrt(std::pow(this->getXpos() - closest_vert_right.x, 2.0) +
                          std::pow(this->getYpos() - closest_vert_right.y, 2.0))) {
                closer_vert = closest_vert_right;
                outer_vert = closest_vert_left;
            }
            this->setPRoadBoundary(closer_vert);
            Journal::getJournal()->addLog("adjLeftPointer is " + std::to_string(adjLeftPointer->getId()) +
                                          " and adjRightPointer is " + std::to_string(adjRightPointer->getId()));
            Journal::getJournal()->addLog("closest_vert_left = [" + std::to_string(closest_vert_left.x) + ", " +
                                          std::to_string(closest_vert_left.y) + "] " + "closest_vert_right = [" +
                                          std::to_string(closest_vert_right.x) + ", " +
                                          std::to_string(closest_vert_right.y) + "] ");
            Journal::getJournal()->addLog("closer_vert (pRoadBoundary) = [" + std::to_string(closer_vert.x) + ", " +
                                          std::to_string(closer_vert.y) + "] " + "outer_vert = [" +
                                          std::to_string(outer_vert.x) + ", " + std::to_string(outer_vert.y) + "] ");

            // b_slack multipolygon of the whole road network
            mpolygon_t bSlack_polygon_temp = bSlack_of_union(unionLanelets, this->getdSlack());

            // O_perp crossing orientation
            double theta_perp = std::atan2(outer_vert.y - closer_vert.y, outer_vert.x - closer_vert.x);

            // absolute orientation differenece of obstacle to perpendicular crossing
            double alphaMin = std::min(
                M_PI - std::abs(std::abs(this->getOrientation() - this->getOrientationError() - theta_perp) - M_PI),
                M_PI - std::abs(std::abs(this->getOrientation() + this->getOrientationError() - theta_perp) - M_PI));
            double alphaMax = std::max(
                M_PI - std::abs(std::abs(this->getOrientation() - this->getOrientationError() - theta_perp) - M_PI),
                M_PI - std::abs(std::abs(this->getOrientation() + this->getOrientationError() - theta_perp) - M_PI));

            // if pedestrian is leaving the road, we do not want to consider Operp; otherwise we correct alphaMin
            if (!inLanelet.empty() && alphaMin > M_PI / 2.0) {
                theta_perp = std::atan2(closer_vert.y - outer_vert.y, closer_vert.x - outer_vert.x);
                alphaMin = std::min(
                    M_PI - std::abs(std::abs(this->getOrientation() - this->getOrientationError() - theta_perp) - M_PI),
                    M_PI -
                        std::abs(std::abs(this->getOrientation() + this->getOrientationError() - theta_perp) - M_PI));
                alphaMax = std::max(
                    M_PI - std::abs(std::abs(this->getOrientation() - this->getOrientationError() - theta_perp) - M_PI),
                    M_PI -
                        std::abs(std::abs(this->getOrientation() + this->getOrientationError() - theta_perp) - M_PI));
                Journal::getJournal()->addLog(
                    std::string("updated angles, since !inLanelet.empty() && alphaMin > M_PI/2.0; thus ") +
                    "theta_perp = " + std::to_string(theta_perp) + ", alphaMin = " + std::to_string(alphaMin));
            }

            double d_stop = (std::pow(this->getVelocity() + this->getVelocityError(), 2.0)) / (this->getAstop() * 2.0);

            // constraint management for rules
            if (alphaMin >= this->getAlpha_perp()) {
                // b_slack
                if (!this->getNotOnRoad() ||
                    (!inLanelet.empty() &&
                     std::sqrt(std::pow(this->getPRoadBoundary().x - this->getXpos(), 2.0) +
                               std::pow(this->getPRoadBoundary().y - this->getYpos(), 2.0)) < this->getdSlack())) {
                    this->setbSlack(false);
                } else if (std::sqrt(std::pow(this->getPRoadBoundary().x - this->getXpos(), 2.0) +
                                     std::pow(this->getPRoadBoundary().y - this->getYpos(), 2.0)) <
                           geoShape.getRadius()) {
                    // shape is in road network
                    this->setbSlack(false);
                }
            }

            if (this->getbStop() && alphaMin < this->getAlpha_perp()) {
                // b_perp
                if (!this->getNotOnRoad() || !inLanelet.empty()) {
                    this->setbPerp(false);
                } else if (std::sqrt(std::pow(this->getPRoadBoundary().x - this->getXpos(), 2.0) +
                                     std::pow(this->getPRoadBoundary().y - this->getYpos(), 2.0)) <
                           geoShape.getRadius()) {
                    // shape is in road network
                    this->setbPerp(false);
                }
            }

            std::cout << "pedestrian " << this->getId() << ": this->getbSlack() = " << this->getbSlack()
                      << ", this->getbPerp() = " << this->getbPerp() << ", this->getbStop() = " << this->getbStop()
                      << std::endl;

            // bSlack
            mpolygon_t bSlack_polygon;

            if (this->getCompute_bSlack()) {
                if (!this->getbSlack()) {

                    // b_slack polygon (multi_polygon)
                    bSlack_polygon = std::move(bSlack_polygon_temp);
                }
            }

            // Ostop
            // if onRoad, use closest point on lanelet boundary; else, use position
            polygon_type vertices_stop;
            if (this->getCompute_bStop()) {
                if (!this->getbStop()) {
                    double d_stop =
                        (std::pow(this->getVelocity() + this->getVelocityError(), 2.0)) / (this->getAstop() * 2.0);

                    vertice facing_vert = outer_vert;
                    vertice other_vert = closer_vert;
                    double angle = std::atan2(facing_vert.y - this->getYpos(), facing_vert.x - this->getXpos());

                    if (!inLaneletOfCenterPos.empty()) {

                        double angleOuter = std::atan2(other_vert.y - this->getYpos(), other_vert.x - this->getXpos());

                        if (std::abs(M_PI - std::abs(std::abs(this->getOrientation() - angle) - M_PI)) >
                            std::abs(M_PI - std::abs(std::abs(this->getOrientation() - angleOuter) - M_PI))) {
                            facing_vert = closer_vert;
                            other_vert = outer_vert;
                            angle = angleOuter;
                        }
                    }

                    double lengthCrossing = std::sqrt(std::pow((facing_vert.x - other_vert.x), 2.0) +
                                                      std::pow((facing_vert.y - other_vert.y), 2.0));

                    if (d_stop > lengthCrossing) {
                        d_stop = lengthCrossing;
                    }

                    double alphaBound = alphaMax + 0.1; // ToDo: replace 0.1 by parameter

                    double alphaWidth = std::tan(alphaBound) * lengthCrossing;

                    bool right = true;
                    if (compareAngles(angle, this->getOrientation()) < 0) {
                        right = false;
                    }

                    vertices_stop.outer().resize(5);
                    vertice lengthVector;
                    lengthVector = vertice{facing_vert.x - other_vert.x, facing_vert.y - other_vert.y};

                    double norm = std::sqrt(lengthVector.x * lengthVector.x + lengthVector.y * lengthVector.y);

                    lengthVector.x *= 1.0 / norm;
                    lengthVector.y *= 1.0 / norm;
                    vertice widthVector{-lengthVector.y, lengthVector.x};

                    vertices_stop.outer()[0] = point_type{widthVector.x * this->getdPerp() / 2.0 + other_vert.x,
                                                          widthVector.y * this->getdPerp() / 2.0 + other_vert.y};

                    if (right) {
                        vertices_stop.outer()[1] = point_type{widthVector.x * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  other_vert.x + lengthVector.x * d_stop,
                                                              widthVector.y * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  other_vert.y + lengthVector.y * d_stop};

                        vertices_stop.outer()[2] = point_type{
                            -widthVector.x * this->getdPerp() / 2.0 + lengthVector.x * d_stop + other_vert.x,
                            -widthVector.y * this->getdPerp() / 2.0 + lengthVector.y * d_stop + other_vert.y};
                    } else {
                        vertices_stop.outer()[1] = point_type{vertices_stop.outer()[0].x() + lengthVector.x * d_stop,
                                                              vertices_stop.outer()[0].y() + lengthVector.y * d_stop};

                        vertices_stop.outer()[2] = point_type{-widthVector.x * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  lengthVector.x * d_stop + other_vert.x,
                                                              -widthVector.y * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  lengthVector.y * d_stop + other_vert.y};
                    }

                    vertices_stop.outer()[3] = point_type{-widthVector.x * this->getdPerp() / 2.0 + other_vert.x,
                                                          -widthVector.y * this->getdPerp() / 2.0 + other_vert.y};

                    vertices_stop.outer()[4] = vertices_stop.outer()[0]; // close polygon
                }
            }

            // Operp
            polygon_type vertices_perp;
            if (this->getCompute_bPerp() && !this->getbPerp()) {
                vertices_perp = this->getOperp();
                if (!boost::geometry::intersects(vertices_perp, point_type(this->getXpos(), this->getYpos()))) {
                    Journal::getJournal()->addLog("computing new Operp");

                    vertice facing_vert = outer_vert;
                    vertice other_vert = closer_vert;
                    double angle = std::atan2(facing_vert.y - this->getYpos(), facing_vert.x - this->getXpos());

                    if (!inLaneletOfCenterPos.empty()) {

                        double angleOuter = std::atan2(other_vert.y - this->getYpos(), other_vert.x - this->getXpos());

                        if (std::abs(M_PI - std::abs(std::abs(this->getOrientation() - angle) - M_PI)) >
                            std::abs(M_PI - std::abs(std::abs(this->getOrientation() - angleOuter) - M_PI))) {
                            facing_vert = closer_vert;
                            other_vert = outer_vert;
                            angle = angleOuter;
                            Journal::getJournal()->addLog("swopped facing_vert and other_vert");
                        }
                    }

                    double lengthCrossing = std::sqrt(std::pow((facing_vert.x - other_vert.x), 2.0) +
                                                      std::pow((facing_vert.y - other_vert.y), 2.0));

                    double alphaBound;
                    if (alphaMin < this->getAlpha_perp())
                        alphaBound =
                            alphaMax + 0.1; // ToDo: replace 0.1 by parameter (a limit does not work for curves)
                    else
                        alphaBound = M_PI / 4.0; // to limit Operp to 45°

                    double alphaWidth = std::tan(alphaBound) * lengthCrossing; // alphaWidth = 0 is perpendicular Operp

                    bool right = true;
                    if (compareAngles(angle, this->getOrientation()) < 0) {
                        right = false;
                    }

                    vertices_perp.outer().resize(5);
                    vertice lengthVector;
                    lengthVector = vertice{facing_vert.x - other_vert.x, facing_vert.y - other_vert.y};

                    double norm = std::sqrt(lengthVector.x * lengthVector.x + lengthVector.y * lengthVector.y);

                    lengthVector.x *= 1.0 / norm;
                    lengthVector.y *= 1.0 / norm;
                    vertice widthVector{-lengthVector.y, lengthVector.x};
                    Journal::getJournal()->addLog("facing_vert = [" + std::to_string(facing_vert.x) + ", " +
                                                  std::to_string(facing_vert.y) + "] " + "other_vert = [" +
                                                  std::to_string(other_vert.x) + ", " + std::to_string(other_vert.y) +
                                                  "] " + "right = " + std::to_string(right));
                    Journal::getJournal()->addLog("lengthVector = [" + std::to_string(lengthVector.x) + ", " +
                                                  std::to_string(lengthVector.y) + "]" + "; widthVector = [" +
                                                  std::to_string(widthVector.x) + ", " + std::to_string(widthVector.y) +
                                                  "]");

                    vertices_perp.outer()[0] = point_type{widthVector.x * this->getdPerp() / 2.0 + other_vert.x,
                                                          widthVector.y * this->getdPerp() / 2.0 + other_vert.y};
                    // std::cout << "vertices_perp[0] = [" << vertices_perp.outer()[0].x() << ", " <<
                    // vertices_perp.outer()[0].y() << "]" << std::endl;

                    if (right) {
                        vertices_perp.outer()[1] = point_type{widthVector.x * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  other_vert.x + lengthVector.x * lengthCrossing,
                                                              widthVector.y * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  other_vert.y + lengthVector.y * lengthCrossing};
                        // std::cout << "vertices_perp[1]_right = [" << vertices_perp.outer()[1].x() << ", " <<
                        // vertices_perp.outer()[1].y() << "]" << std::endl;

                        vertices_perp.outer()[2] = point_type{
                            -widthVector.x * this->getdPerp() / 2.0 + lengthVector.x * lengthCrossing + other_vert.x,
                            -widthVector.y * this->getdPerp() / 2.0 + lengthVector.y * lengthCrossing + other_vert.y};
                        // std::cout << "vertices_perp[2]_right = [" << vertices_perp.outer()[2].x() << ", " <<
                        // vertices_perp.outer()[2].y() << "]" << std::endl;
                    } else {
                        vertices_perp.outer()[1] =
                            point_type{vertices_perp.outer()[0].x() + lengthVector.x * lengthCrossing,
                                       vertices_perp.outer()[0].y() + lengthVector.y * lengthCrossing};
                        // std::cout << "vertices_perp[1]_left = [" << vertices_perp.outer()[1].x() << ", " <<
                        // vertices_perp.outer()[1].y() << "]" << std::endl;

                        vertices_perp.outer()[2] = point_type{-widthVector.x * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  lengthVector.x * lengthCrossing + other_vert.x,
                                                              -widthVector.y * ((this->getdPerp() / 2.0) + alphaWidth) +
                                                                  lengthVector.y * lengthCrossing + other_vert.y};
                        // std::cout << "vertices_perp[2]_left = [" << vertices_perp.outer()[2].x() << ", " <<
                        // vertices_perp.outer()[2].y() << "]" << std::endl;
                    }

                    vertices_perp.outer()[3] = point_type{-widthVector.x * this->getdPerp() / 2.0 + other_vert.x,
                                                          -widthVector.y * this->getdPerp() / 2.0 + other_vert.y};
                    // std::cout << "vertices_perp[3] = [" << vertices_perp.outer()[3].x() << ", " <<
                    // vertices_perp.outer()[3].y() << "]" << std::endl;

                    vertices_perp.outer()[4] = vertices_perp.outer()[0]; // close polygon
                }
            }
            this->setOperp(vertices_perp);

            // final Orule (union of partial polygons)
            mpolygon_t output; // intermediate result
            boost::geometry::union_(vertices_perp, bSlack_polygon,
                                    output); // the order seems to make a difference (bug?)
            boost::geometry::union_(output, vertices_stop, ruleOcc);

            // disable rule-based occupancy if pedestrian is already on the road but past the constraints (e.g. dSlack <
            // d_actual) ToDo: do not allow that ruleBase_Occ does not fully contain polygonShape?
            if (!inLanelet.empty() && !boost::geometry::intersects(ruleOcc, polygonShape) &&
                this->getComputeOccDynamicBased()) {
                this->setComputeOccRuleBased(false);
                std::cout << "disabled rule-based occ (because initial occupancy is on road but not in rule-based occ)"
                          << std::endl;
            }
        }

        std::vector<std::vector<occTypes>> occMatrix(1);
        occMatrix.resize(numTimeIntervals);
        for (i = 0; i < numTimeIntervals; i++) {
            occMatrix[i].resize(1);
        }

        if (this->getComputeOccRuleBased() && this->getComputeOccDynamicBased() && !ruleOcc.empty()) {
            bool intersection_was_nonempty = false; // to detect whether pedestrian has ever been on the road

            for (i = 0; i < numTimeIntervals; i++) {
                mpolygon_t dynamicRuleOccMpolygon;
                boost::geometry::intersection(dynamicOcc[i], ruleOcc, dynamicRuleOccMpolygon);

                if (!dynamicRuleOccMpolygon.empty()) {
                    size_t index;
                    if (dynamicRuleOccMpolygon.size() == 1) {
                        index = 0;
                    } else {
                        // note that the separation results from Oslack
                        Journal::getJournal()->addLog(
                            "occupancy (after intersection of rule-based with dyn-based) contains " +
                            std::to_string(dynamicRuleOccMpolygon.size()) + " disjoint polygons at time step " +
                            std::to_string(i) + "; thus, we select only the one closest to the initial position.");

                        double shortest_dist = 99999;
                        double cur_dist;
                        for (size_t j = 0; j < dynamicRuleOccMpolygon.size(); j++) {
                            cur_dist = boost::geometry::distance(point_type(this->getXpos(), this->getYpos()),
                                                                 dynamicRuleOccMpolygon[j]);
                            if (cur_dist < shortest_dist) {
                                shortest_dist = cur_dist;
                                index = j;
                            }
                            Journal::getJournal()->addLog("for j = " + std::to_string(j) +
                                                          ", cur_dist = " + std::to_string(cur_dist) +
                                                          ", shortest_dist = " + std::to_string(shortest_dist) +
                                                          ", index = " + std::to_string(index));
                        }
                    }
                    mpolygon_t dynamicRuleOcc;
                    dynamicRuleOcc.emplace_back(dynamicRuleOccMpolygon[index]);

                    intersection_was_nonempty = true;

                    occMatrix[i][0].vertices = std::move(dynamicRuleOcc);
                    occMatrix[i][0].timeInterval = {ts + dt * i, dt, ts + dt * (i + 1)};
                    occMatrix[i][0].minVelo = minimalVelocity(
                        i * timeInterval.timeStep, this->getVelocity() - this->getVelocityError(), this->getAstop());
                    occMatrix[i][0].maxVelo = (this->getVelocity() + this->getVelocityError()) +
                                              (i + 1) * timeInterval.timeStep * this->getAmax();
                } else {
                    mpolygon_t dynamicOccLanelets;
                    boost::geometry::intersection(dynamicOcc[i], unionLanelets, dynamicOccLanelets);

                    if (intersection_was_nonempty && !dynamicOccLanelets.empty() &&
                        boost::geometry::area(dynamicOccLanelets[0]) >
                            0.01) { // check area due to numerical imprecision
                        this->setComputeOccRuleBased(false);
                        std::cout << "disabled rule-based occ at t = " << (ts + dt * i)
                                  << " (because intersection with dyn-based occ became empty during prediction "
                                  << "while the pedestrian is still on the road)" << std::endl;
                        // ToDo: clear previously written vertices?
                        break;
                    } else {
                        Journal::getJournal()->addLog("at t = " + std::to_string((ts + dt * i)) +
                                                      ", computed only dyn-based occ " +
                                                      "(since rule-based occ is enabled, but intersection is empty)");

                        occMatrix[i][0].vertices.push_back(dynamicOcc[i]);
                        occMatrix[i][0].timeInterval = {ts + dt * i, dt, ts + dt * (i + 1)};
                        occMatrix[i][0].minVelo =
                            minimalVelocity(i * timeInterval.timeStep, this->getVelocity() - this->getVelocityError(),
                                            this->getAstop());
                        occMatrix[i][0].maxVelo = (this->getVelocity() + this->getVelocityError()) +
                                                  (i + 1) * timeInterval.timeStep * this->getAmax();
                    }
                }
            }
        }

        if (!this->getComputeOccRuleBased() || !this->getComputeOccDynamicBased()) {
            Journal::getJournal()->addLog(
                std::string("no intersection of dyn-based occ with rule-based occ, since one is disabled: ") +
                "getComputeOccDynamicBased = " + std::to_string(this->getComputeOccDynamicBased()) +
                ", getComputeOccRuleBased = " + std::to_string(this->getComputeOccRuleBased()));

            for (i = 0; i < numTimeIntervals; i++) {
                if (this->getComputeOccDynamicBased()) {
                    occMatrix[i][0].vertices.push_back(dynamicOcc[i]);
                    occMatrix[i][0].timeInterval = {ts + dt * i, dt, ts + dt * (i + 1)};
                    occMatrix[i][0].minVelo = minimalVelocity(
                        i * timeInterval.timeStep, this->getVelocity() - this->getVelocityError(), this->getAstop());
                    occMatrix[i][0].maxVelo = (this->getVelocity() + this->getVelocityError()) +
                                              (i + 1) * timeInterval.timeStep * this->getAmax();
                } else {
                    occMatrix[i][0].vertices = ruleOcc; // ToDo: check this assignment
                    occMatrix[i][0].timeInterval = {ts + dt * i, dt, ts + dt * (i + 1)};
                    occMatrix[i][0].minVelo = minimalVelocity(
                        i * timeInterval.timeStep, this->getVelocity() - this->getVelocityError(), this->getAstop());
                    occMatrix[i][0].maxVelo = (this->getVelocity() + this->getVelocityError()) +
                                              (i + 1) * timeInterval.timeStep * this->getAmax();
                }
            }
        }

        this->setOccupancyMatrix(occMatrix);
        this->setPrevVelo(this->getVelocity() + this->getVelocityError());
    }
}

bool pedestrian::possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) {
    bool intersection;

    if (getIsStatic()) {
        obstacle::possibleIntersection(egoM1Polygon, timeInterval);
    } else {
        // adjust time horizon if obstacle data is from a previous time stamp
        timeStruct obstacle_timeInterval = timeInterval;
        double offset = this->getOffset();
        if (offset > 0.0) {
            obstacle_timeInterval.startingTime += offset;
            obstacle_timeInterval.ending += offset;
        }

        polygon_type polygonM1;

        // calculate big M1 for the whole time horizon
        polygonM1 = this->accOccPedestrian(0.0, obstacle_timeInterval.ending);

        std::vector<point_type> const &points = polygonM1.outer();
        std::vector<vertice> tempVertices(points.size());
        for (std::vector<point_type>::size_type it = 0; it < points.size(); ++it) {
            vertice temp;
            temp.x = double(get<0>(points[it]));
            temp.y = double(get<1>(points[it]));
            tempVertices.emplace_back(temp);
        }

        // translate and rotate vertices according to the pedestrian's position and orientation
        std::vector<vertice> posePoints =
            rotateAndTranslateVertices(tempVertices, vertice{this->getXpos(), this->getYpos()}, this->getOrientation());

        polygonM1.clear();
        polygonM1.outer().shrink_to_fit();
        polygonM1.outer().resize(posePoints.size());
        for (size_t i = 0; i < posePoints.size(); i++) {
            polygonM1.outer()[i] = point_type{posePoints[i].x, posePoints[i].y};
        }

        // omit obstacle if there is no possible interection
        if (boost::geometry::intersects(polygonM1, *egoM1Polygon)) {
            intersection = true;
        } else {
            intersection = false;
        }
    }

    return intersection;
}

void pedestrian::manageConstraints() {}