#include "Lane.h"
#include "../../geometry/GeometricOperations.h"
#include "../lanelets/LaneletOperations.h"
#include "LaneOperations.h"
#include <math.h>

#define min(a, b)                                                                                                      \
    ({                                                                                                                 \
        __typeof__(a) _a = (a);                                                                                        \
        __typeof__(b) _b = (b);                                                                                        \
        _a < _b ? _a : _b;                                                                                             \
    })

bool Lane::initialized;
size_t Lane::laneIdCount;

void Lane::setLeftBorder(const std::vector<vertice> &vertices, const std::vector<double> &distances,
                         const std::vector<double> &curvature) {
    border newBorder;
    newBorder.vertices = vertices;
    newBorder.distances = distances;
    newBorder.curvature = curvature;
    leftBorder = newBorder;
}

void Lane::setRightBorder(const std::vector<vertice> &vertices, const std::vector<double> &distances,
                          const std::vector<double> &curvature) {
    border newBorder;
    newBorder.vertices = vertices;
    newBorder.distances = distances;
    newBorder.curvature = curvature;
    rightBorder = newBorder;
}

void Lane::setBorders(const border lBorder, const border rBorder) {
    leftBorder = lBorder;
    rightBorder = rBorder;
}

void Lane::setLeftBorderVertices(const std::vector<vertice> &vertices) { leftBorder.vertices = vertices; }

void Lane::setRightBorderVertices(const std::vector<vertice> &vertices) { rightBorder.vertices = vertices; }

void Lane::setSpeedLimit(const std::vector<double> lim) { speedLimit = lim; }

void Lane::addAssemblingLanelet(VehicularLanelet *ass) { assemblingLanelets.push_back(ass); }

void Lane::setAssemblingLanelets(std::vector<VehicularLanelet *> ass) { assemblingLanelets = ass; }

void Lane::setAdjacentLeft(Lane *adjLane, const std::string drv) {
    adjacentLeft.push_back(adjLane);
    adjacentLeftDir = drv;
}

void Lane::setAdjacentRight(Lane *adjLane, const std::string drv) {
    adjacentRight.push_back(adjLane);
    adjacentRightDir = drv;
}

void Lane::setShortestPath(ShortestPath shortest) {
    shortestPath.curvature = shortest.curvature;
    shortestPath.indexBorder = shortest.indexBorder;
    shortestPath.side = shortest.side;
    shortestPath.xi = shortest.xi;
}

void Lane::setCenterVertices(const std::vector<vertice> &centerVer) { centerVertices = centerVer; }

void Lane::addCenterVertice(const vertice &centerVer) { centerVertices.push_back(centerVer); }
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function adds the given vertices to the class variable "leftBorder"
/// The first instance of the given vertices  is ignored, as assembling lanelets share this value
/// \param[in] Vertices, which want to be added (moved to variable
/// \note The information from the given reference is moved.
/// This means, that the parameter loses all information and shouldn't be used afte calling this function
void Lane::addLeftBorderVertices(std::vector<vertice> &&vertices) {
    leftBorder.vertices.reserve(leftBorder.vertices.size() + vertices.size() - 1);
    std::move(vertices.begin() + 1, vertices.end(), std::back_inserter(leftBorder.vertices));

    // Old implementation
    // leftBorder.vertices.insert( leftBorder.vertices.end(), vertices.begin() + 1, vertices.end());
    // leftBorder.vertices.shrink_to_fit();
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function adds the given vertices to the class variable "rightBorder"
/// The first instance of the given vertices is ignored, as assembling lanelets share this value
/// \param[in] Vertices, which want to be added (moved to variable)
/// \note The information from the given reference is moved.
/// This means, that the parameter loses all information and shouldn't be used afte calling this function
void Lane::addRightBorderVertices(std::vector<vertice> &&vertices) {
    rightBorder.vertices.reserve(rightBorder.vertices.size() + vertices.size() - 1);
    std::move(vertices.begin() + 1, vertices.end(), std::back_inserter(rightBorder.vertices));

    // Old implementation
    // rightBorder.vertices.reserve(vertices.size());
    // rightBorder.vertices.insert( rightBorder.vertices.end(), vertices.begin() + 1, vertices.end());
    // rightBorder.vertices.shrink_to_fit();
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function adds the given vertices to the class variable "centerVertices"
///
/// The first instance of the given vertices is ignored, as assembling lanelets share this value
///
/// \param[in] Vertices, which should be added (moved to)
/// \note The information from the given reference is moved.
/// This means, that the parameter loses all information and shouldn't be used afte calling this function
void Lane::addCenterVertices(std::vector<vertice> &&centerVer) {
    centerVertices.reserve(centerVertices.size() + centerVer.size() - 1);
    std::move(centerVer.begin() + 1, centerVer.end(), std::back_inserter(centerVertices));

    // centerVertices.reserve(centerVer.size());
    // centerVertices.insert(centerVertices.end(), centerVer.begin() + 1, centerVer.end());
    // centerVertices.shrink_to_fit();
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function adds the given speed limits to the class variable "speedLimit"
///
/// The first element given value  gets compared with the last of the member (Lanelet vertices overlap)
/// The higher value is then used
///
/// \param[in] Vertices, which should be added (moved to)
/// \note The information from the given reference is moved.
/// This means, that the parameter loses all information and shouldn't be used afte calling this function
void Lane::addSpeedLimit(std::vector<double> &&lim) {
    speedLimit.reserve(speedLimit.size() + lim.size() - 1);
    if (speedLimit.back() > lim.at(0)) {
        // Take existing limit and ignore the first index of argument
        std::move(lim.begin() + 1, lim.end(), std::back_inserter(speedLimit));
    } else {
        speedLimit.pop_back(); // Overwite last speedLimit
        std::move(lim.begin(), lim.end(), std::back_inserter(speedLimit));
    }
}

void Lane::setLeftBorderDistances(const std::vector<double> &distances) { leftBorder.distances = distances; }

void Lane::setRightBorderDistances(const std::vector<double> &distances) { rightBorder.distances = distances; }

void Lane::setLeftBorderCurvature(const std::vector<double> &curvature) { leftBorder.curvature = curvature; }

void Lane::setRightBorderCurvature(const std::vector<double> &curvature) { rightBorder.curvature = curvature; }

void Lane::copyLane(Lane &copiedLane) {
    leftBorder = copiedLane.getLeftBorder();
    rightBorder = copiedLane.getRightBorder();
    assemblingLanelets = copiedLane.getAssLanelets();
    speedLimit = copiedLane.getSpeedLimit();
    centerVertices = copiedLane.getCenterVertices();
    adjacentLeft = copiedLane.getAdjacentLeft();
    adjacentLeftDir = copiedLane.getAdjacentLeftDir();
    adjacentRight = copiedLane.getAdjacentRight();
    adjacentRightDir = copiedLane.getAdjacentRightDir();
}

std::vector<double> Lane::getOptVelProfile() const { return optVelocityProfile; }

const border &Lane::getLeftBorder() const { return leftBorder; }

const border &Lane::getRightBorder() const { return rightBorder; }

const std::vector<vertice> &Lane::getLeftBorderVertices() const { return leftBorder.vertices; }

const std::vector<vertice> &Lane::getRightBorderVertices() const { return rightBorder.vertices; }

std::vector<VehicularLanelet *> Lane::getAssLanelets() const { return assemblingLanelets; }

std::vector<double> Lane::getSpeedLimit() const { return speedLimit; }

double Lane::getMaxSpeedLimit() const { return maxSpeedLimit; }

std::vector<Lane *> Lane::getAdjacentLeft() { return adjacentLeft; }

std::vector<Lane *> Lane::getAdjacentRight() { return adjacentRight; }

std::string Lane::getAdjacentLeftDir() const { return adjacentLeftDir; }

std::string Lane::getAdjacentRightDir() const { return adjacentRightDir; }

const std::vector<vertice> &Lane::getCenterVertices() const { return centerVertices; }

const std::vector<double> &Lane::getLeftBorderDistances() const { return leftBorder.distances; }

const std::vector<double> &Lane::getLeftBorderCurvature() const { return leftBorder.curvature; }

const std::vector<double> &Lane::getRightBorderDistances() const { return rightBorder.distances; }

const std::vector<double> &Lane::getRightBorderCurvature() const { return rightBorder.curvature; }

const ShortestPath &Lane::getShortestPath() const { return shortestPath; }

const std::vector<double> &Lane::getCenterDistances() const { return centerDistances; }

void Lane::calcMaxSpeedLimit() {
    double max = 0;
    for (size_t i = 0; i < speedLimit.size(); i++) {
        if (speedLimit[i] > max) {
            max = speedLimit[i];
        }
    }
    maxSpeedLimit = max;
}

void Lane::calculateShortestPath() {
    // calcuate the point-wise distance of the points of the borders
    // (not the path length distance xi)
    this->setLeftBorderDistances(calcPathDistances(this->getLeftBorderVertices()));
    this->setRightBorderDistances(calcPathDistances(this->getRightBorderVertices()));

    // calculate the signed curvature for each border
    this->setLeftBorderCurvature(calcCurvature(this->getLeftBorderVertices()));
    this->setRightBorderCurvature(calcCurvature(this->getRightBorderVertices()));

    // find the shortest path through the Lane network (Definition 8)
    this->setShortestPath(findShortestPath(this->getLeftBorder(), this->getRightBorder()));
}

void Lane::calcCenterVerticesDistances() {
    std::vector<double> distances(centerVertices.size());
    if (centerVertices.size() > 0) {
        distances[0] = 0;
    }
    for (int i = 0; i < (int)centerVertices.size() - 1; i++) {
        distances[i + 1] = sqrt(std::pow(centerVertices[i].x - centerVertices[i + 1].x, 2.0) +
                                std::pow(centerVertices[i].y - centerVertices[i + 1].y, 2.0));
    }
    centerDistances = distances;
}

void Lane::calculateOptimalVelocityProfile() {

    // iterators
    size_t i;
    size_t k;

    double a_x_max = 8; // maximal feasible acceleration in tangential direction
    double a_y_max = 3; // maximal feasible acceleration in normal direction

    ShortestPath path = shortestPath;
    size_t path_length = path.curvature.size();
    std::vector<double> v;

    std::vector<double> radius;
    std::cout << "size: " << path.curvature.size() << std::endl;
    for (i = 0; i < path.curvature.size(); i++) {
        path.curvature[i] += std::pow(10, -12); // add small value to avoid zero-divison
        radius.push_back(1.0 / std::abs(path.curvature[i]));
        v.push_back(10000.0);
    }

    std::vector<double> v_opt = v;

    std::vector<size_t> minima;
    std::vector<region> regions;

    // find minima and regions
    getLocalConstantRegions(&radius, &minima, &regions);

    size_t idx;
    std::vector<double> v_temp;
    double a_x;
    double s_diff;
    double t;
    double v_c;

    // calculate velocity for minima first
    for (i = 0; i < minima.size(); i++) {
        idx = minima[i];
        v_temp = v;

        // determine v_crit and accelerations at minimum
        v_temp[idx] = sqrt(a_y_max * radius[idx]);

        // decelaration to the left of the minimum
        for (k = 1; k < idx; k++) {
            v_c = v_temp[idx - k + 1]; // critical velocity of last vertex
            if (radius[idx - k] < radius[idx - k + 1]) {
                break; // break deceleration if radius gets smaller again
            }
            a_x = a_x_max * sqrt(1 - std::pow(std::pow(v_c, 2) / (radius[idx - k] * a_y_max), 2));
            s_diff = std::abs(shortestPath.xi[idx - k + 1] -
                              shortestPath.xi[idx - k]); // distance between current and last vertex
            t = v_c / a_x + sqrt(std::pow((v_c / a_x), 2) + 2 * s_diff / a_x); // determine time to reconstruct velocity
            v_temp[idx - k] = v_c + a_x * t;
            // set acceleration in x direction
            // a_x_opt[idx-k] = min(a_x_opt[idx-k], a_x);
        }
        // deceleration to the right of the minimum
        for (k = 1; k < path_length - idx; k++) {
            v_c = v_temp[idx + k - 1]; // critical velocity of last vertex
            if (radius[idx + k] < radius[idx + k - 1]) {
                break; // break deceleration if radius gets smaller again
            }
            a_x = a_x_max * sqrt(1 - std::pow(v_c, 2) / std::pow((radius[idx + k] * a_y_max), 2));
            s_diff = std::abs(shortestPath.xi[idx + k - 1] -
                              shortestPath.xi[idx + k]); // distance between current and last vertex
            t = v_c / a_x + sqrt(std::pow((v_c / a_x), 2) + 2 * s_diff / a_x); // calculate time for reconstructing v
            v_temp[idx + k] = v_c + a_x * t;
            // set acceleration in x_direction
            // a_x_opt[idx+k] = min(a_x_opt[idx+k], a_x);
        }

        // minimum velocity of optimal velocity curve
        for (k = 0; k < path_length; k++) {
            v_opt[k] = min(v_opt[k], v_temp[k]);
        }
    }

    region r;
    // calculate velocity of optimal velocity curve
    for (i = 0; i < regions.size(); i++) {
        r = regions[i];
        v_c = sqrt(a_y_max * radius[r.begin]);
        for (k = r.begin; k < r.end; k++) {
            v_opt[k] = min(v_opt[k], v_c);
            // a_x_opt[k] = min(a_x_opt[k], 0.0);
        }
    }

    optVelocityProfile = v_opt;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Overloading of the <<-opeator for debugging purposes
///
/// Allows to directly print the elements of a Lane-Class instance
/// with std::cout << class_instance
///
/// \param os
/// \param LaneToPrint
/// \return
/// Note: This function is not a member of the class VehicularLanelet, but only a friend
std::ostream &operator<<(std::ostream &os, const Lane &LaneToPrint) {
    os << "Print elements of Lane with ID: " << LaneToPrint.id << std::endl;

    os << "Assembling lanelets (" << LaneToPrint.assemblingLanelets.size() << "): ";
    for (auto it = LaneToPrint.assemblingLanelets.begin(); it != LaneToPrint.assemblingLanelets.end(); ++it) {
        os << (*it)->getId() << ", ";
    }
    os << std::endl;

    os << "Left border vertices (" << LaneToPrint.leftBorder.vertices.size() << "): " << std::endl;
    os << "x-values: ";
    for (auto it = LaneToPrint.leftBorder.vertices.begin(); it != LaneToPrint.leftBorder.vertices.end(); ++it) {
        os << (*it).x << ", ";
    }
    os << std::endl;
    os << "y-values: ";
    for (auto it = LaneToPrint.leftBorder.vertices.begin(); it != LaneToPrint.leftBorder.vertices.end(); ++it) {
        os << (*it).y << ", ";
    }
    os << std::endl;

    return os;
}
