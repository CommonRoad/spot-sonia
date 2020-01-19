#include "egoVehicle.h"
#include "../../geometry/geometricOperations.h"
#include "../../prediction/occupancyCalculation.h"
#include "../lanelets/lanelet_operations.h"

double egoVehicle::getAcomfortMax() const { return a_comfort_max; }

double egoVehicle::getAcomfortMin() const { return a_comfort_min; }

vehicularLanelet *egoVehicle::getInLanelet() { return inLanelet; }

std::vector<trajLane> egoVehicle::getTrajectory() const { return trajectory; }

double egoVehicle::getDistRearAxisRear() const { return dist_rearAxis_rear; }

size_t egoVehicle::getFollowLaneId() const { return followed_laneId; }

void egoVehicle::addTrajectory(const trajLane calculatedTraj) { trajectory.push_back(calculatedTraj); }

void egoVehicle::setAccComfortMin(const double val) { a_comfort_min = val; }

void egoVehicle::setAccComfortMax(const double val) { a_comfort_max = val; }

void egoVehicle::setAllTrajectories(std::vector<trajLane> &&trajectoryObj) { trajectory = trajectoryObj; }

void egoVehicle::setInLanelet(vehicularLanelet *l) { inLanelet = l; }

void egoVehicle::setCurvatureVehicleMove(const double val) { curvature_vehicle_move = val; }

double egoVehicle::getCurvatureVehicleMove() const { return curvature_vehicle_move; }

void egoVehicle::setDistRearAxisRear(const double dist) { dist_rearAxis_rear = dist; }

void egoVehicle::setFollowLaneId(const size_t lane_id) { followed_laneId = lane_id; }

void egoVehicle::setVehicleObj(vehicle vehicleObj) { this->vehicleObj = vehicleObj; }

vehicle &egoVehicle::getVehicleObj() { return vehicleObj; }

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update a specific property of ego vehicle.
///
///     See Scenario::updateProperties() for more information.
///
/// \param[in] name = Name of the property to be updated. The supported properties are:
///        - length
///        - width
///        - a_comfort_max
///        - a_comfort_min
///        - useShape
/// \param[in] value = variant<bool, float> of the value that the property should be set to. Should contain a value
///                    that matches the property.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t egoVehicle::updateProperty(const std::string &name, const std::variant<bool, float> &value) {

    if (name == "length") {
        auto lengthNew = std::get<float>(value);
        auto widthOld = vehicleObj.getGeoShape().getLength();

        vehicleObj.getGeoShape().setLength(lengthNew);
        vehicleObj.getGeoShape().setWidth(widthOld);

        //        auto *rectNew = dynamic_cast<rectangle *>(this->getShape());
        //        std::cout << "egoVehicle shape now has length = " << rectNew->getLength()
        //                  << " and width = " << rectNew->getWidth() << std::endl; // only for debugging
    } else if (name == "width") {
        auto widthNew = std::get<float>(value);
        auto lengthOld = vehicleObj.getGeoShape().getLength();

        vehicleObj.getGeoShape().setLength(lengthOld);
        vehicleObj.getGeoShape().setWidth(widthNew);

    } else if (name == "a_comfort_max") {
        setAccComfortMax(std::get<float>(value));
    } else if (name == "a_comfort_min") {
        setAccComfortMin(std::get<float>(value));
    } else {
        uint8_t result = vehicleObj.updateProperty(name, value);
        if (result) {
            return result;
        }
    }
    return 0;
}

void egoVehicle::lanes_of_position(std::vector<lane *> &lanes, std::vector<vehicularLanelet *> &lanelets) {
    vehicleObj.getInLane().clear();
    std::vector<vehicularLanelet *> laneletsAtObjPosition;
    laneletsAtObjPosition = findTracksByPosition(lanelets, vehicleObj.getXpos(), vehicleObj.getYpos());
    vertice temp;
    temp.x = vehicleObj.getXpos();
    temp.y = vehicleObj.getYpos();

    size_t i, j;

    /*
     * assume that a traffic participant is only in a lane, if its
     * orientation differs less than +- pi/5 from the lane orientation
     */
    vehicularLanelet *lanelet_of_position = NULL;
    double min_diff = 99999;

    for (i = 0; i < laneletsAtObjPosition.size(); i++) {
        double lanelet_orientation = calcAngleOfVerticesAtPosition(laneletsAtObjPosition[i]->getCenterVertices(), temp);
        double diff = M_PI - std::abs(std::abs(vehicleObj.getOrientation() - lanelet_orientation) - M_PI);

        if (diff < M_PI / 10) {
            std::vector<lane *> lanes_of_pos = findLaneByLanelet(lanes, laneletsAtObjPosition[i]->getId());
            for (j = 0; j < lanes_of_pos.size(); j++) {
                vehicleObj.addInLane(lanes_of_pos[j]);
            }
            if (diff < min_diff) {
                lanelet_of_position = laneletsAtObjPosition[i];
                min_diff = diff;
            }
        }
    }

    if (lanelet_of_position != NULL) {
        this->setInLanelet(lanelet_of_position);
    } else {
        this->setInLanelet(NULL);
    }
}

void egoVehicle::calcTrajectory(timeStruct timeInterval) {

    size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);

    trajectory.clear();
    trajectory.resize(vehicleObj.getInLane().size());

    //#pragma omp parallel for schedule(guided)
    for (size_t j = 0; j < vehicleObj.getInLane().size(); j++) {
        trajLane calculatedTraj;
        calculatedTraj.trajectory.resize(timeLength);
        lane *lanePtr = vehicleObj.getInLane()[j];

        double laneSpeedLimit = -1;
        for (size_t i = 0; i < lanePtr->getSpeedLimit().size(); i++) {
            if (lanePtr->getSpeedLimit()[i] > laneSpeedLimit) {
                laneSpeedLimit = lanePtr->getSpeedLimit()[i];
            }
        }

        calculatedTraj.iPath =
            findVerticeOfPosition(vertice{vehicleObj.getXpos(), vehicleObj.getYpos()}, lanePtr->getCenterVertices());

        calculatedTraj.projectedDist =
            calcProjectedDistance(calculatedTraj.iPath, lanePtr->getCenterVertices(), lanePtr->getCenterDistances(),
                                  vertice{vehicleObj.getXpos(), vehicleObj.getYpos()});
        double v_max = std::min(vehicleObj.getVmax(), laneSpeedLimit * (1 + vehicleObj.getSpeedingFactor()));

        for (size_t i = 0; i < timeLength; i++) {
            double newVelocity_max, newVelocity_min, newVelocity_min1, newVelocity_min2;
            double travelledDistance_max =
                constantAccelerationMotion(timeInterval.startingTime + timeInterval.timeStep * (i + 1),
                                           this->getAcomfortMax(), vehicleObj.getVelocity(), v_max, &newVelocity_max);
            double travelledDistance_min1 =
                constantAccelerationMotion(timeInterval.startingTime + timeInterval.timeStep * i,
                                           this->getAcomfortMin(), vehicleObj.getVelocity(), v_max, &newVelocity_min1);
            double travelledDistance_min2 =
                constantAccelerationMotion(timeInterval.startingTime + timeInterval.timeStep * (i + 1),
                                           this->getAcomfortMin(), vehicleObj.getVelocity(), v_max, &newVelocity_min2);

            double travelledDistance_min;
            if (travelledDistance_min1 < travelledDistance_min2) {
                travelledDistance_min = travelledDistance_min1;
                newVelocity_min = newVelocity_min1;
            } else {
                travelledDistance_min = travelledDistance_min2;
                newVelocity_min = newVelocity_min2;
            }

            traj trajectoryPoint;
            trajectoryPoint.distances = {travelledDistance_min, travelledDistance_max};
            trajectoryPoint.velocities = {newVelocity_min, newVelocity_max};
            trajectoryPoint.timeStamp = i * timeInterval.timeStep;
            calculatedTraj.trajectory[i] = trajectoryPoint;
        }

        trajectory[j] = calculatedTraj;
    }
}

void egoVehicle::M1_accelerationBasedOccupancy(timeStruct &timeInterval, mpolygon_t *occM1) {
    std::vector<vertice> p;
    std::vector<vertice> q;

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        vertice q1;
        q1.x = 0;
        q1.y = 0;
        q.push_back(q1);
        // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
        p = addObjectDimensions(q, vehicleObj.getGeoShape().getLength(), vehicleObj.getGeoShape().getWidth());
        /*
         * rotate and translate the vertices of the occupancy set in local
         * coordinates to the object's reference position and rotation
         */
        vertice position;
        position.x = vehicleObj.getXpos();
        position.y = vehicleObj.getYpos();
        polygon_type polygon;

        std::vector<vertice> temp = rotateAndTranslateVertices(p, position, vehicleObj.getOrientation());
        for (size_t i = 0; i < temp.size(); i++) {
            boost::geometry::append(polygon, point_type{temp[i].x, temp[i].y});
        }
        if (temp.size() > 0) {
            boost::geometry::append(polygon, point_type{temp[0].x, temp[0].y});
        }
        occM1->push_back(polygon);
    } else {
        for (double t = timeInterval.startingTime; t <= 1.000001 * (timeInterval.ending - timeInterval.timeStep);
             t = t + timeInterval.timeStep) {
            /*
             * calculate the polygon vertices q which represent the convex occupancy
             * in local coordinates without vehicle dimensions:
             * (special position and orientation) (Lemma 1)
             */
            q.clear();

            accelerationOccupancyLocal(vehicleObj.getVelocity(), vehicleObj.getVelocityError(), vehicleObj.getAmax(), t,
                                       t + timeInterval.timeStep, vehicleObj.getOrientationError(), &q);

            // calculate bounding box
            double diagonal = std::sqrt(vehicleObj.getGeoShape().getLength() * vehicleObj.getGeoShape().getLength() +
                                        vehicleObj.getGeoShape().getWidth() * vehicleObj.getGeoShape().getWidth());
            double width, length;
            width = diagonal;
            length = diagonal;

            // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
            p = addObjectDimensions(q, length, width);

            /*
             * rotate and translate the vertices of the occupancy set in local
             * coordinates to the object's reference position and rotatio
             */
            vertice position;
            position.x = vehicleObj.getXpos();
            position.y = vehicleObj.getYpos();

            std::vector<vertice> temp;
            temp = rotateAndTranslateVertices(p, position, vehicleObj.getOrientation());
            polygon_type polygon;
            for (size_t i = 0; i < temp.size(); i++) {
                boost::geometry::append(polygon, point_type{temp[i].x, temp[i].y});
            }
            if (temp.size() > 0) {
                boost::geometry::append(polygon, point_type{temp[0].x, temp[0].y});
            }

            double vehicleVelocity_max = maximalVelocity(t + timeInterval.timeStep, vehicleObj.getAmax(),
                                                         vehicleObj.getVelocity() + vehicleObj.getVelocityError(),
                                                         vehicleObj.getVs(), vehicleObj.getVmax());

            // add safety distance for braking
            double delta = 0.3; // reaction delay; under-approximation of human reaction time (1.0s)
            double brakingDistance =
                (vehicleVelocity_max * vehicleVelocity_max) / (2 * vehicleObj.getAmax()) + delta * vehicleVelocity_max;

            boost::geometry::strategy::buffer::join_round join_strategy;
            boost::geometry::strategy::buffer::end_round end_strategy;
            boost::geometry::strategy::buffer::point_circle point_strategy;
            boost::geometry::strategy::buffer::side_straight side_strategy;
            boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(brakingDistance);

            // Declare output
            std::deque<polygon_type> result;

            // construct circle
            boost::geometry::buffer(polygon, result, distance_strategy, side_strategy, join_strategy, end_strategy,
                                    point_strategy);

            occM1->push_back(result[0]);
        }
    }
}

void egoVehicle::constantVelocityPrediction(timeStruct &timeInterval) {

    size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
    size_t i, j;

    std::vector<lane *> lanes_of_pos;

    lane *lanePtr;
    if (!vehicleObj.getInLane().empty()) {
        lanePtr = vehicleObj.getInLane()[0];
        if (this->getFollowLaneId()) {
            for (i = 0; i < vehicleObj.getInLane().size(); i++) {
                lanePtr = vehicleObj.getInLane()[i];
                if (lanePtr->getId() == this->getFollowLaneId()) {
                    break;
                }
            }
        }
        lanes_of_pos = {lanePtr};
        this->setFollowLaneId(lanePtr->getId());
    } else {
        this->setFollowLaneId(0);
    }

    // initialize the new occupancy matrix
    std::vector<std::vector<occTypes>> occMatrix;
    occMatrix.resize(timeLength);
    for (i = 0; i < timeLength; i++) {
        occMatrix[i].resize(lanes_of_pos.size());
    }

    double diagonal = sqrt(vehicleObj.getGeoShape().getLength() * vehicleObj.getGeoShape().getLength() +
                           vehicleObj.getGeoShape().getWidth() * vehicleObj.getGeoShape().getWidth());

    polygon_type poly;

    std::vector<vertice> p;

    // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
    p = addObjectDimensions(std::vector<vertice>{vertice{0.0, 0.0}}, vehicleObj.getGeoShape().getLength(),
                            vehicleObj.getGeoShape().getWidth());
    /*
     * rotate and translate the vertices of the occupancy set in local
     * coordinates to the object's reference position and rotation
     */
    polygon_type polygonShape;

    std::vector<vertice> temp =
        rotateAndTranslateVertices(p, vertice{vehicleObj.getXpos(), vehicleObj.getYpos()}, vehicleObj.getOrientation());
    polygonShape.outer().resize(temp.size() + 1);

    for (i = 0; i < temp.size(); i++) {
        polygonShape.outer()[i] = point_type{temp[i].x, temp[i].y};
    }
    if (temp.size() > 0) {
        polygonShape.outer().back() = point_type{temp[0].x, temp[0].y};
    }

    for (i = 0; i < timeLength; i++) {
        double newVelocity_max, newVelocity_min1, newVelocity_min2;
        double travelledDistance_max =
            constantAccelerationMotion(timeInterval.startingTime + timeInterval.timeStep * (i + 1), 0,
                                       vehicleObj.getVelocity(), vehicleObj.getVmax(), &newVelocity_max);
        double travelledDistance_min1 =
            constantAccelerationMotion(timeInterval.startingTime + timeInterval.timeStep * i, 0,
                                       vehicleObj.getVelocity(), vehicleObj.getVmax(), &newVelocity_min1);
        double travelledDistance_min2 =
            constantAccelerationMotion(timeInterval.startingTime + timeInterval.timeStep * (i + 1), 0,
                                       vehicleObj.getVelocity(), vehicleObj.getVmax(), &newVelocity_min2);

        mpolygon_t buffered_shape;
        boost::geometry::strategy::buffer::join_miter join_strategy;
        boost::geometry::strategy::buffer::end_flat end_strategy;
        boost::geometry::strategy::buffer::point_square point_strategy;
        boost::geometry::strategy::buffer::side_straight side_strategy;
        boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(travelledDistance_max);
        boost::geometry::buffer(polygonShape, buffered_shape, distance_strategy, side_strategy, join_strategy,
                                end_strategy, point_strategy);

        double travelledDistance_min;
        if (travelledDistance_min1 < travelledDistance_min2) {
            travelledDistance_min = travelledDistance_min1;
        } else {
            travelledDistance_min = travelledDistance_min2;
        }

        // for (j = 0; j < lanes_of_pos.size(); j++) {
        for (j = 0; j < lanes_of_pos.size(); j++) {
            size_t iPath = findVerticeOfPosition(vertice{vehicleObj.getXpos(), vehicleObj.getYpos()},
                                                 lanes_of_pos[j]->getCenterVertices());
            double projectedDist = calcProjectedDistance(iPath, lanes_of_pos[j]->getCenterVertices(),
                                                         lanes_of_pos[j]->getCenterDistances(),
                                                         vertice{vehicleObj.getXpos(), vehicleObj.getYpos()});

            double front = diagonal / 2.0 + projectedDist + travelledDistance_max;
            double back = -diagonal / 2.0 + projectedDist + travelledDistance_min;

            poly = followCenterLine(lanes_of_pos[j], iPath, back, front);
            // Declare output
            mpolygon_t result, final;

            // Declare strategies
            boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(-0.03);
            boost::geometry::strategy::buffer::join_round join_strategy;
            boost::geometry::strategy::buffer::end_round end_strategy;
            boost::geometry::strategy::buffer::point_circle circle_strategy;
            boost::geometry::strategy::buffer::side_straight side_strategy;

            // Create the buffer of a linestring
            boost::geometry::buffer(poly, result, distance_strategy, side_strategy, join_strategy, end_strategy,
                                    circle_strategy);

            if (!result.empty()) {
                boost::geometry::intersection(result[0], buffered_shape[0], final);
                if (!final.empty()) {
                    occMatrix[i][j].vertices.emplace_back(final[0]);
                } else {
                    occMatrix[i][j].vertices.emplace_back(polygon_type{});
                }
            } else {
                occMatrix[i][j].vertices.emplace_back(polygon_type{});
            }

            occMatrix[i][j].forLane.emplace_back(lanes_of_pos[j]);
            timeStruct tInterval;
            tInterval.startingTime = timeInterval.startingTime + timeInterval.timeStep * i;
            tInterval.timeStep = timeInterval.timeStep;
            tInterval.ending = timeInterval.startingTime + (i + 1) * timeInterval.timeStep;
            occMatrix[i][j].timeInterval = tInterval;
        }
    }

    vehicleObj.setOccupancyMatrix(std::move(occMatrix));
}
void egoVehicle::constantAccelerationPrediction(timeStruct &timeInterval) {

    size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
    size_t i, j;

    std::vector<lane *> lanes_of_pos;

    lane *lanePtr;
    if (!vehicleObj.getInLane().empty()) {
        lanePtr = vehicleObj.getInLane()[0];
        if (this->getFollowLaneId()) {
            for (i = 0; i < vehicleObj.getInLane().size(); i++) {
                lanePtr = vehicleObj.getInLane()[i];
                if (lanePtr->getId() == this->getFollowLaneId()) {
                    break;
                }
            }
        }
        lanes_of_pos = {lanePtr};
        this->setFollowLaneId(lanePtr->getId());
    } else {
        this->setFollowLaneId(0);
    }

    // initialize the new occupancy matrix
    std::vector<std::vector<occTypes>> occMatrix;
    occMatrix.resize(timeLength);
    for (i = 0; i < timeLength; i++) {
        occMatrix[i].resize(lanes_of_pos.size());
    }

    double diagonal = sqrt(vehicleObj.getGeoShape().getLength() * vehicleObj.getGeoShape().getLength() +
                           vehicleObj.getGeoShape().getWidth() * vehicleObj.getGeoShape().getWidth());

    polygon_type poly;

    std::vector<vertice> p;

    // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
    p = addObjectDimensions(std::vector<vertice>{vertice{0.0, 0.0}}, vehicleObj.getGeoShape().getLength(),
                            vehicleObj.getGeoShape().getWidth());
    /*
     * rotate and translate the vertices of the occupancy set in local
     * coordinates to the object's reference position and rotation
     */

    polygon_type polygonShape;

    std::vector<vertice> temp =
        rotateAndTranslateVertices(p, vertice{vehicleObj.getXpos(), vehicleObj.getYpos()}, vehicleObj.getOrientation());

    polygonShape.outer().resize(temp.size() + 1);

    for (i = 0; i < temp.size(); i++) {
        polygonShape.outer()[i] = point_type{temp[i].x, temp[i].y};
    }
    if (temp.size() > 0) {
        polygonShape.outer().back() = point_type{temp[0].x, temp[0].y};
    }

    for (i = 0; i < timeLength; i++) {
        double newVelocity_max, newVelocity_min1, newVelocity_min2;
        double travelledDistance_max = constantAccelerationMotion(
            timeInterval.startingTime + timeInterval.timeStep * (i + 1), vehicleObj.getAcceleration(),
            vehicleObj.getVelocity(), vehicleObj.getVmax(), &newVelocity_max);
        double travelledDistance_min1 = constantAccelerationMotion(
            timeInterval.startingTime + timeInterval.timeStep * i, vehicleObj.getAcceleration(),
            vehicleObj.getVelocity(), vehicleObj.getVmax(), &newVelocity_min1);
        double travelledDistance_min2 = constantAccelerationMotion(
            timeInterval.startingTime + timeInterval.timeStep * (i + 1), vehicleObj.getAcceleration(),
            vehicleObj.getVelocity(), vehicleObj.getVmax(), &newVelocity_min2);

        double travelledDistance_min;
        if (travelledDistance_min1 < travelledDistance_min2) {
            travelledDistance_min = travelledDistance_min1;
        } else {
            travelledDistance_min = travelledDistance_min2;
        }

        mpolygon_t buffered_shape;
        boost::geometry::strategy::buffer::join_miter join_strategy;
        boost::geometry::strategy::buffer::end_flat end_strategy;
        boost::geometry::strategy::buffer::point_square point_strategy;
        boost::geometry::strategy::buffer::side_straight side_strategy;
        boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(travelledDistance_max);
        boost::geometry::buffer(polygonShape, buffered_shape, distance_strategy, side_strategy, join_strategy,
                                end_strategy, point_strategy);

        for (j = 0; j < lanes_of_pos.size(); j++) {
            size_t iPath = findVerticeOfPosition(vertice{vehicleObj.getXpos(), vehicleObj.getYpos()},
                                                 lanes_of_pos[j]->getCenterVertices());
            double projectedDist = calcProjectedDistance(iPath, lanes_of_pos[j]->getCenterVertices(),
                                                         lanes_of_pos[j]->getCenterDistances(),
                                                         vertice{vehicleObj.getXpos(), vehicleObj.getYpos()});

            double front = diagonal / 2.0 + projectedDist + travelledDistance_max;
            double back = -diagonal / 2.0 + projectedDist + travelledDistance_min;

            poly = followCenterLine(lanes_of_pos[j], iPath, back, front);
            // Declare output
            mpolygon_t result, final;

            // Declare strategies
            boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(-0.03);
            boost::geometry::strategy::buffer::join_round join_strategy;
            boost::geometry::strategy::buffer::end_round end_strategy;
            boost::geometry::strategy::buffer::point_circle circle_strategy;
            boost::geometry::strategy::buffer::side_straight side_strategy;

            // Create the buffer of a linestring
            boost::geometry::buffer(poly, result, distance_strategy, side_strategy, join_strategy, end_strategy,
                                    circle_strategy);

            if (!result.empty()) {
                boost::geometry::intersection(result[0], buffered_shape[0], final);
                if (!final.empty()) {
                    occMatrix[i][j].vertices.emplace_back(final[0]);
                } else {
                    occMatrix[i][j].vertices.emplace_back(polygon_type{});
                }
            } else {
                occMatrix[i][j].vertices.emplace_back(polygon_type{});
            }

            occMatrix[i][j].forLane.emplace_back(lanes_of_pos[j]);
            timeStruct tInterval;
            tInterval.startingTime = timeInterval.startingTime + timeInterval.timeStep * i;
            tInterval.timeStep = timeInterval.timeStep;
            tInterval.ending = timeInterval.startingTime + (i + 1) * timeInterval.timeStep;
            occMatrix[i][j].timeInterval = tInterval;
        }
    }

    vehicleObj.setOccupancyMatrix(std::move(occMatrix));
    setVehicleObj(vehicleObj);
}

void egoVehicle::M1_fast(timeStruct timeInterval, mpolygon_t *occM1) {
    // ToDo: remove/revise in accordance to vehicle::M1_fast
    std::vector<vertice> p;
    std::vector<vertice> q;

    // compute the occupancy for static and dynamic objects
    if (timeInterval.startingTime == timeInterval.ending) {
        vertice q1;
        q1.x = 0;
        q1.y = 0;
        q.push_back(q1);
        // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
        p = addObjectDimensions(q, vehicleObj.getGeoShape().getLength(), vehicleObj.getGeoShape().getWidth());
        /*
         * rotate and translate the vertices of the occupancy set in local
         * coordinates to the object's reference position and rotation
         */
        vertice position;
        position.x = vehicleObj.getXpos();
        position.y = vehicleObj.getYpos();
        polygon_type polygon;

        std::vector<vertice> temp = rotateAndTranslateVertices(p, position, vehicleObj.getOrientation());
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

        for (size_t t = 0; t < timeLength; t++) {
            /*
             * calculate the polygon vertices q which represent the convex occupancy
             * in local coordinates without vehicle dimensions:
             * (special position and orientation) (Lemma 1)
             */
            q = accelerationOccupancyLocal_fast(
                vehicleObj.getVelocity(), vehicleObj.getVelocityError(), vehicleObj.getAmax(),
                timeInterval.startingTime + t * timeInterval.timeStep,
                timeInterval.startingTime + (t + 1) * timeInterval.timeStep, vehicleObj.getOrientationError());

            double diagonal = std::sqrt(vehicleObj.getGeoShape().getLength() * vehicleObj.getGeoShape().getLength() +
                                        vehicleObj.getGeoShape().getWidth() * vehicleObj.getGeoShape().getWidth());

            // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
            p = addObjectDimensions(q, diagonal, diagonal);
            /*
             * rotate and translate the vertices of the occupancy set in local
             * coordinates to the object's reference position and rotation
             */

            vertice position;
            position.x = vehicleObj.getXpos();
            position.y = vehicleObj.getYpos();

            std::vector<vertice> temp;
            temp = rotateAndTranslateVertices(p, position, vehicleObj.getOrientation());
            polygon_type polygon;
            polygon.outer().resize(temp.size() + 1);
            for (size_t i = 0; i < temp.size(); i++) {
                polygon.outer()[i] = point_type{temp[i].x, temp[i].y};
            }
            if (temp.size() > 0) {
                polygon.outer().back() = point_type{temp[0].x, temp[0].y};
            }

            double vehicleVelocity_max = maximalVelocity(t + timeInterval.timeStep, vehicleObj.getAmax(),
                                                         vehicleObj.getVelocity() + vehicleObj.getVelocityError(),
                                                         vehicleObj.getVs(), vehicleObj.getVmax());

            // add safety distance for braking
            double delta = 0.3; // reaction delay; under-approximation of human reaction time (1.0s)
            double brakingDistance =
                (vehicleVelocity_max * vehicleVelocity_max) / (2 * vehicleObj.getAmax()) + delta * vehicleVelocity_max;

            boost::geometry::strategy::buffer::join_miter join_strategy;
            boost::geometry::strategy::buffer::end_flat end_strategy;
            boost::geometry::strategy::buffer::point_circle point_strategy;
            boost::geometry::strategy::buffer::side_straight side_strategy;
            boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(brakingDistance);

            // Declare output
            std::deque<polygon_type> result;

            // construct circle
            boost::geometry::buffer(polygon, result, distance_strategy, side_strategy, join_strategy, end_strategy,
                                    point_strategy);

            if (!result.empty()) {
                boost::geometry::convex_hull(result[0], (*occM1)[t]);
            } else {
                std::runtime_error("error in M1_fast egoVehicle");
            }
        }
    }
}

void egoVehicle::calcM3Bound(std::vector<obstacle *> &obstacles, timeStruct timeInterval) {
    size_t i, j;
    std::vector<trajLane> egoCar_traj = vehicleObj.getTrajectory();

    if (!vehicleObj.getInLane().empty()) {

        for (i = 0; i < vehicleObj.getInLane().size(); i++) {
            obstacle *closestObstacle = NULL;
            size_t closestObstacle_id = 0;
            bool initialized = false;

            for (j = 0; j < obstacles.size(); j++) {
                if (!dynamic_cast<vehicle *>(obstacles[j])) {
                    continue;
                }
                vehicle *tempCar = dynamic_cast<vehicle *>(obstacles[j]);
                mpolygon_t polygonM1;
                tempCar->M1_fast(timeStruct{0.0, 0.0, 0.0}, &polygonM1);
                if (boost::geometry::intersects(polygonM1[0], vehicleObj.getInLane()[i]->getOuterPolygon())) {
                    size_t closestVert_id = findVerticeOfPosition(vertice{tempCar->getXpos(), tempCar->getYpos()},
                                                                  vehicleObj.getInLane()[i]->getCenterVertices());

                    if (closestVert_id >= egoCar_traj[i].iPath) {

                        if (closestVert_id == egoCar_traj[i].iPath) {
                            double projectedDist =
                                calcProjectedDistance(closestVert_id, vehicleObj.getInLane()[i]->getCenterVertices(),
                                                      vehicleObj.getInLane()[i]->getCenterDistances(),
                                                      vertice{tempCar->getXpos(), tempCar->getYpos()});
                            if (projectedDist < egoCar_traj[i].projectedDist) {
                                continue;
                            }
                        }

                        tempCar->setCompute_Occ_M3(false);
                        std::cout << "in egoVehicle.calcM3Bound: setCompute_Occ_M3 is set to false for vehicle "
                                  << tempCar->getId() << ", since it is in front of the ego vehicle." << std::endl;

                        if (closestVert_id < closestObstacle_id || !initialized) {
                            initialized = true;
                            closestObstacle_id = closestVert_id;
                            closestObstacle = obstacles[j];
                            egoCar_traj[i].bounded = true;
                        }
                    }
                }
            }
            if (initialized) {
                size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
                vehicle *precedingVehicle = dynamic_cast<vehicle *>(closestObstacle);

                for (j = 0; j < timeLength; j++) {
                    double xiClosest, xiClosest_t, xiClosest_tdt;

                    // xi is the path variable (equation (7)
                    // compute the closest longitudinal reach, i.e. xi of hStart (Definition 7)
                    // (xi might be negative if backward driving is allowed)
                    xiClosest_t =
                        closestLongitudinalReach(timeInterval.startingTime + j * timeInterval.timeStep,
                                                 precedingVehicle->getVelocity() - precedingVehicle->getVelocityError(),
                                                 precedingVehicle->getAminLong(), precedingVehicle->getAmaxLong(),
                                                 precedingVehicle->getConstrNoBackward());
                    xiClosest_tdt =
                        closestLongitudinalReach(timeInterval.startingTime + (j + 1) * timeInterval.timeStep,
                                                 precedingVehicle->getVelocity() - precedingVehicle->getVelocityError(),
                                                 precedingVehicle->getAminLong(), precedingVehicle->getAmaxLong(),
                                                 precedingVehicle->getConstrNoBackward());

                    if (xiClosest_t < xiClosest_tdt) {
                        xiClosest = xiClosest_t;
                    } else {
                        xiClosest = xiClosest_tdt;
                    }

                    std::vector<size_t> ids =
                        findInnerVerticeOfPosition(vertice{precedingVehicle->getXpos(), precedingVehicle->getYpos()},
                                                   vehicleObj.getInLane()[i]->getShortestPath(),
                                                   vehicleObj.getInLane()[i]->getLeftBorderVertices(),
                                                   vehicleObj.getInLane()[i]->getRightBorderVertices());

                    border innerBound;
                    if (vehicleObj.getInLane()[i]->getShortestPath().side[ids[0]]) // i.e. left
                    {
                        innerBound = vehicleObj.getInLane()[i]->getLeftBorder();
                    } else // i.e. right
                    {
                        innerBound = vehicleObj.getInLane()[i]->getRightBorder();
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
                    double xiObstacle = calcProjectedDistance(
                        ids[1], innerBound, vertice{precedingVehicle->getXpos(), precedingVehicle->getYpos()});

                    double diagonal = sqrt(vehicleObj.getGeoShape().getLength() * vehicleObj.getGeoShape().getLength() +
                                           vehicleObj.getGeoShape().getWidth() * vehicleObj.getGeoShape().getWidth());

                    vertice temp;

                    size_t index = inflectionPointSegmentation(ids[0], xiObstacle, (xiClosest - (0.5 * diagonal)),
                                                               vehicleObj.getInLane()[i]->getShortestPath(),
                                                               vehicleObj.getInLane()[i]->getLeftBorder(),
                                                               vehicleObj.getInLane()[i]->getRightBorder(), &temp);

                    egoCar_traj[i].trajectory[j].final = temp;
                    egoCar_traj[i].trajectory[j].finalBound = index;
                }
            }
        }
    }

    this->setAllTrajectories(std::move(egoCar_traj));
}
