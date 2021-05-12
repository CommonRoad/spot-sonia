#include "Pedestrian.h"
#include "../../geometry/GeometricOperations.h"
#include "../../prediction/OccupancyCalculation.h"
#include "../Journal.h"
#include "../lanelets/LaneletOperations.h"
#include <chrono>

// Declare strategies for buffer operation (enlarge polygon)
boost::geometry::strategy::buffer::join_round join_strategy;
boost::geometry::strategy::buffer::end_round end_strategy;
boost::geometry::strategy::buffer::point_circle point_strategy;
boost::geometry::strategy::buffer::side_straight side_strategy;

using boost::geometry::get;

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update a specific property of this Pedestrian.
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
uint8_t Pedestrian::updateProperty(const std::string &name, const std::variant<bool, float> &value) {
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
        uint8_t result = Obstacle::updateProperty(name, value);
        if (result) {
            return result;
        }
    }
    return 0;
}

/*
 * getter functions
 */
size_t Pedestrian::getNumVert() const { return num_vert; }

bool Pedestrian::getComputeOccDynamicBased() const { return computeOccDynamicBased; }

bool Pedestrian::getComputeOccRuleBased() const { return computeOccRuleBased; }

vertice Pedestrian::getPRoadBoundary() const { return pRoadBoundary; }

bool Pedestrian::getbStop() const { return bstop; }

bool Pedestrian::getbPerp() const { return bperp; }

double Pedestrian::getdSlack() const { return dslack; }

bool Pedestrian::getbSlack() const { return bslack; }

bool Pedestrian::getbPrio() const { return bprio; }

double Pedestrian::getdPerp() const { return dperp; }

double Pedestrian::getAstop() const { return a_stop; }

bool Pedestrian::getCompute_bSlack() const { return compute_bSlack; }

bool Pedestrian::getCompute_bStop() const { return compute_bStop; }

bool Pedestrian::getCompute_bPerp() const { return compute_bPerp; }

bool Pedestrian::getNotOnRoad() const { return notOnRoad; }

double Pedestrian::getAlpha_perp() const { return alpha_perp; }

double Pedestrian::getPrevVelo() const { return prev_maxVelo; }

polygon_type Pedestrian::getOperp() const { return O_perp; }

Shape &Pedestrian::getGeoShape() { return geoShape; }

/*
 * setter functions
 */
void Pedestrian::setPrevVelo(const double velo) { prev_maxVelo = velo; }

void Pedestrian::setNumVert(const size_t num) { num_vert = num; }

void Pedestrian::setComputeOccDynamicBased(const bool val) { computeOccDynamicBased = val; }

void Pedestrian::setComputeOccRuleBased(const bool val) { computeOccRuleBased = val; }

void Pedestrian::setPRoadBoundary(const vertice vert) { pRoadBoundary = vert; }

void Pedestrian::setbStop(const bool val) { bstop = val; }

void Pedestrian::setbPerp(const bool val) { bperp = val; }

void Pedestrian::setbPrio(const bool val) { bprio = val; }

void Pedestrian::setbSlack(const bool val) { bslack = val; }

void Pedestrian::setdSlack(const double val) { dslack = val; }

void Pedestrian::setdPerp(const double perp) { dperp = perp; }

void Pedestrian::setAstop(const double val) { a_stop = val; }

void Pedestrian::setCompute_bSlack(const double val) { compute_bSlack = val; }

void Pedestrian::setCompute_bStop(const double val) { compute_bStop = val; }

void Pedestrian::setCompute_bPerp(const double val) { compute_bPerp = val; }

void Pedestrian::setNotOnRoad(const bool val) { notOnRoad = val; }

void Pedestrian::setAlpha_perp(const double val) { alpha_perp = val; }

void Pedestrian::setOperp(const polygon_type poly) { O_perp = poly; }

// functions
polygon_type Pedestrian::accOccPedestrian(double t, double dt) {
    std::vector<vertice> M1_vertices;

    Circle circle_t1, circle_t2;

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
     * input solution plus dimensions and position uncertainty (over-approximated as Circle)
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

// predicts the occupancy of the Obstacle on the given map for the given time interval
void Pedestrian::computeOccupancyCore(const std::vector<VehicularLanelet *> &lanelets, std::vector<Lane *> &lanes,
                                      timeStruct &timeInterval, EgoVehicle *egoVehicle, mpolygon_t &unionLanelets) {
    if (getIsStatic()) {
        Obstacle::computeOccupancyCore(lanelets, lanes, timeInterval, egoVehicle, unionLanelets);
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
            dynOcc = getIntersectedOccupancyPedestrian(this, timeInterval, t_vmax, accOcc, velOcc);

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

            VehicularLanelet *closestLanelet = 0;
            vertice pos = vertice{this->getXpos(), this->getYpos()};

            // get lanelets of Pedestrian pos (x,y)
            std::vector<VehicularLanelet *> inLaneletOfCenterPos = findTracksByPosition(lanelets, pos.x, pos.y);
            Journal::getJournal()->addLog("inLaneletOfCenterPos contains the lanelets with id ");

            std::cout << "inLaneletOfCenterPos contains the lanelets with id ";
            for (i = 0; i < inLaneletOfCenterPos.size(); i++) {
                Journal::getJournal()->addLog(std::to_string(inLaneletOfCenterPos[i]->getId()) + ", ");
            }

            // get lanelets of Pedestrian initial occupancy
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
            std::vector<VehicularLanelet *> inLanelet = findTracksByShape(lanelets, polygonShape);
            Journal::getJournal()->addLog("inLanelet contains the lanelets with id ");
            for (i = 0; i < inLanelet.size(); i++) {
                Journal::getJournal()->addLog(std::to_string(inLanelet[i]->getId()) + ", ");
            }

            // find the closest point on Lanelet boundary
            closestLanelet = getClosestLaneletPedestrian(lanelets, inLanelet, pos);

            // get left and right adjacent pointers
            VehicularLanelet *adjLeftPointer = closestLanelet->getAdjacentPointer("left");
            VehicularLanelet *adjRightPointer = closestLanelet->getAdjacentPointer("right");

            // closest vertex on road boundary
            vertice closer_vert = adjLeftPointer->getClosestVertice("left", pos);
            vertice outer_vert = adjLeftPointer->getClosestVertice("right", pos);

            if (std::sqrt(std::pow(this->getXpos() - closer_vert.x, 2.0) +
                          std::pow(this->getYpos() - closer_vert.y, 2.0)) >
                std::sqrt(std::pow(this->getXpos() - outer_vert.x, 2.0) +
                          std::pow(this->getYpos() - outer_vert.y, 2.0))) {
                closer_vert = outer_vert;
                outer_vert = closer_vert;
            }
            this->setPRoadBoundary(closer_vert);
            Journal::getJournal()->addLog("adjLeftPointer is " + std::to_string(adjLeftPointer->getId()) +
                                          " and adjRightPointer is " + std::to_string(adjRightPointer->getId()));
            Journal::getJournal()->addLog("closest_vert_left = [" + std::to_string(closer_vert.x) + ", " +
                                          std::to_string(closer_vert.y) + "] " + "closest_vert_right = [" +
                                          std::to_string(outer_vert.x) + ", " + std::to_string(outer_vert.y) + "] ");
            Journal::getJournal()->addLog("closer_vert (pRoadBoundary) = [" + std::to_string(closer_vert.x) + ", " +
                                          std::to_string(closer_vert.y) + "] " + "outer_vert = [" +
                                          std::to_string(outer_vert.x) + ", " + std::to_string(outer_vert.y) + "] ");

            // b_slack multipolygon of the whole road network
            mpolygon_t bSlack_polygon_temp = bSlack_of_union(unionLanelets, this->getdSlack());

            // O_perp crossing orientation
            double theta_perp = std::atan2(outer_vert.y - closer_vert.y, outer_vert.x - closer_vert.x);

            // absolute orientation differenece of Obstacle to perpendicular crossing
            double alphaMin = std::min(
                M_PI - std::abs(std::abs(this->getOrientation() - this->getOrientationError() - theta_perp) - M_PI),
                M_PI - std::abs(std::abs(this->getOrientation() + this->getOrientationError() - theta_perp) - M_PI));
            double alphaMax = std::max(
                M_PI - std::abs(std::abs(this->getOrientation() - this->getOrientationError() - theta_perp) - M_PI),
                M_PI - std::abs(std::abs(this->getOrientation() + this->getOrientationError() - theta_perp) - M_PI));

            // if Pedestrian is leaving the road, we do not want to consider Operp; otherwise we correct alphaMin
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
                    // Shape is in road network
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
                    // Shape is in road network
                    this->setbPerp(false);
                }
            }

            std::cout << "Pedestrian " << this->getId() << ": this->getbSlack() = " << this->getbSlack()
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
            // if onRoad, use closest point on Lanelet boundary; else, use position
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

            // disable rule-based occupancy if Pedestrian is already on the road but past the constraints (e.g. dSlack <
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
            bool intersection_was_nonempty = false; // to detect whether Pedestrian has ever been on the road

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
                                  << "while the Pedestrian is still on the road)" << std::endl;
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

bool Pedestrian::possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) {
    bool intersection;

    if (getIsStatic()) {
<<<<<<< HEAD:src/world/obstacle/Pedestrian.cpp
        intersection = Obstacle::possibleIntersection(egoM1Polygon, timeInterval);
=======
        return obstacle::possibleIntersection(egoM1Polygon, timeInterval);
>>>>>>> 59948ec9e509942fd4798392cbc226bef81bc908:src/world/obstacle/pedestrian.cpp
    } else {
        // adjust time horizon if Obstacle data is from a previous time stamp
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

        // translate and rotate vertices according to the Pedestrian's position and orientation
        std::vector<vertice> posePoints =
            rotateAndTranslateVertices(tempVertices, vertice{this->getXpos(), this->getYpos()}, this->getOrientation());

        polygonM1.clear();
        polygonM1.outer().shrink_to_fit();
        polygonM1.outer().resize(posePoints.size());
        for (size_t i = 0; i < posePoints.size(); i++) {
            polygonM1.outer()[i] = point_type{posePoints[i].x, posePoints[i].y};
        }

        // omit Obstacle if there is no possible interection
        if (boost::geometry::intersects(polygonM1, *egoM1Polygon)) {
            intersection = true;
        } else {
            intersection = false;
        }
    }

    return intersection;
}

void Pedestrian::manageConstraints() {}
