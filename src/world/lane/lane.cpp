#include "lane.h"
#include "../../geometry/geometricOperations.h"
#include "../lanelets/lanelet_operations.h"
#include "lane_operations.h"
#include <math.h>

#define min(a, b)                                                                                                      \
    ({                                                                                                                 \
        __typeof__(a) _a = (a);                                                                                        \
        __typeof__(b) _b = (b);                                                                                        \
        _a < _b ? _a : _b;                                                                                             \
    })

bool lane::initialized;
size_t lane::laneIdCount;

lane::lane()
{
    // if static variable is not initialized yet
    if (!lane::initialized)
    {
        lane::laneIdCount = 0;
        lane::initialized = true;
    }
    lane::laneIdCount++;
    id = laneIdCount;
    adjacentLeftDir = "";
    adjacentRightDir = "";
    maxSpeedLimit = 9999;
}

lane::~lane() {}

void lane::setId(const size_t num) { id = num; }

void lane::setLeftBorder(const std::vector<vertice> &vertices, const std::vector<double> &distances,
                         const std::vector<double> &curvature)
{
    border newBorder;
    newBorder.vertices = vertices;
    newBorder.distances = distances;
    newBorder.curvature = curvature;
    leftBorder = newBorder;
}

void lane::setRightBorder(const std::vector<vertice> &vertices, const std::vector<double> &distances,
                          const std::vector<double> &curvature)
{
    border newBorder;
    newBorder.vertices = vertices;
    newBorder.distances = distances;
    newBorder.curvature = curvature;
    rightBorder = newBorder;
}

void lane::setBorders(const border lBorder, const border rBorder)
{
    leftBorder = lBorder;
    rightBorder = rBorder;
}

void lane::setLeftBorderVertices(const std::vector<vertice> &vertices) { leftBorder.vertices = vertices; }

void lane::setRightBorderVertices(const std::vector<vertice> &vertices) { rightBorder.vertices = vertices; }

void lane::setSpeedLimit(const std::vector<double> lim) { speedLimit = lim; }

void lane::addAssemblingLanelet(vehicularLanelet *ass) { assemblingLanelets.push_back(ass); }

void lane::setAssemblingLanelets(std::vector<vehicularLanelet *> ass) { assemblingLanelets = ass; }

void lane::setAdjacentLeft(lane *adjLane, const std::string drv)
{
    adjacentLeft.push_back(adjLane);
    adjacentLeftDir = drv;
}

void lane::setAdjacentRight(lane *adjLane, const std::string drv)
{
    adjacentRight.push_back(adjLane);
    adjacentRightDir = drv;
}

void lane::setShortestPath(shortestPath shortest)
{
    shPath.curvature = shortest.curvature;
    shPath.indexBorder = shortest.indexBorder;
    shPath.side = shortest.side;
    shPath.xi = shortest.xi;
}

void lane::setCenterVertices(const std::vector<vertice> &centerVer) { centerVertices = centerVer; }

void lane::addCenterVertice(const vertice &centerVer) { centerVertices.push_back(centerVer); }
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function adds the given vertices to the class variable "leftBorder"
/// The first instance of the given vertices  is ignored, as assembling lanelets share this value
/// \param[in] Vertices, which want to be added (moved to variable
/// \note The information from the given reference is moved.
/// This means, that the parameter loses all information and shouldn't be used afte calling this function
void lane::addLeftBorderVertices(std::vector<vertice> &&vertices)
{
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
void lane::addRightBorderVertices(std::vector<vertice> &&vertices)
{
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
void lane::addCenterVertices(std::vector<vertice> &&centerVer)
{
    centerVertices.reserve(centerVertices.size() + centerVer.size() - 1);
    std::move(centerVer.begin() + 1, centerVer.end(), std::back_inserter(centerVertices));

    // centerVertices.reserve(centerVer.size());
    // centerVertices.insert(centerVertices.end(), centerVer.begin() + 1, centerVer.end());
    // centerVertices.shrink_to_fit();
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief This function adds the given speed limits to the class variable "speedLimit"
///
/// The first element given value  gets compared with the last of the member (lanelet vertices overlap)
/// The higher value is then used
///
/// \param[in] Vertices, which should be added (moved to)
/// \note The information from the given reference is moved.
/// This means, that the parameter loses all information and shouldn't be used afte calling this function
void lane::addSpeedLimit(std::vector<double> &&lim)
{
    speedLimit.reserve(speedLimit.size() + lim.size() - 1);
    if (speedLimit.back() > lim.at(0))
    {
        // Take existing limit and ignore the first index of argument
        std::move(lim.begin() + 1, lim.end(), std::back_inserter(speedLimit));
    }
    else
    {
        speedLimit.pop_back(); // Overwite last speedLimit
        std::move(lim.begin(), lim.end(), std::back_inserter(speedLimit));
    }
}

void lane::setLeftBorderDistances(const std::vector<double> &distances) { leftBorder.distances = distances; }

void lane::setRightBorderDistances(const std::vector<double> &distances) { rightBorder.distances = distances; }

void lane::setLeftBorderCurvature(const std::vector<double> &curvature) { leftBorder.curvature = curvature; }

void lane::setRightBorderCurvature(const std::vector<double> &curvature) { rightBorder.curvature = curvature; }

void lane::copyLane(lane &copiedLane)
{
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

size_t lane::getId() const { return id; }

std::vector<double> lane::getOptVelProfile() const { return optVelocityProfile; }

const border &lane::getLeftBorder() const { return leftBorder; }

const border &lane::getRightBorder() const { return rightBorder; }

const std::vector<vertice> &lane::getLeftBorderVertices() const { return leftBorder.vertices; }

const std::vector<vertice> &lane::getRightBorderVertices() const { return rightBorder.vertices; }

std::vector<vehicularLanelet *> lane::getAssLanelets() const { return assemblingLanelets; }

std::vector<double> lane::getSpeedLimit() const { return speedLimit; }

double lane::getMaxSpeedLimit() const { return maxSpeedLimit; }

std::vector<lane *> lane::getAdjacentLeft() { return adjacentLeft; }

std::vector<lane *> lane::getAdjacentRight() { return adjacentRight; }

std::string lane::getAdjacentLeftDir() const { return adjacentLeftDir; }

std::string lane::getAdjacentRightDir() const { return adjacentRightDir; }

const std::vector<vertice> &lane::getCenterVertices() const { return centerVertices; }

const std::vector<double> &lane::getLeftBorderDistances() const { return leftBorder.distances; }

const std::vector<double> &lane::getLeftBorderCurvature() const { return leftBorder.curvature; }

const std::vector<double> &lane::getRightBorderDistances() const { return rightBorder.distances; }

const std::vector<double> &lane::getRightBorderCurvature() const { return rightBorder.curvature; }

const shortestPath &lane::getShortestPath() const { return shPath; }

const polygon_type &lane::getOuterPolygon() const { return outerPolygon; }

const std::vector<double> &lane::getCenterDistances() const { return centerDistances; }

void lane::calcMaxSpeedLimit()
{
    double max = 0;
    for (size_t i = 0; i < speedLimit.size(); i++)
    {
        if (speedLimit[i] > max)
        {
            max = speedLimit[i];
        }
    }
    maxSpeedLimit = max;
}

void lane::calculateShortestPath()
{
    // calcuate the point-wise distance of the points of the borders
    // (not the path length distance xi)
    this->setLeftBorderDistances(calcPathDistances(this->getLeftBorderVertices()));
    this->setRightBorderDistances(calcPathDistances(this->getRightBorderVertices()));

    // calculate the signed curvature for each border
    this->setLeftBorderCurvature(calcCurvature(this->getLeftBorderVertices()));
    this->setRightBorderCurvature(calcCurvature(this->getRightBorderVertices()));

    // find the shortest path through the lane network (Definition 8)
    this->setShortestPath(findShortestPath(this->getLeftBorder(), this->getRightBorder()));
}

void lane::constructOuterPolygon()
{
    int i;
    polygon_type poly;
    const std::vector<vertice> &leftBorderTemp = this->getLeftBorderVertices();
    const std::vector<vertice> &rightBorderTemp = this->getRightBorderVertices();

    if (leftBorderTemp.size() > 0)
    {
        poly.outer().resize(leftBorderTemp.size() + rightBorderTemp.size() + 1);
        int idx = 0;
        for (i = 0; i < (int)leftBorderTemp.size(); i++)
        {
            poly.outer()[idx] = point_type{leftBorderTemp[i].x, leftBorderTemp[i].y};
            idx++;
        }
        for (i = this->getLeftBorderVertices().size() - 1; i >= 0; i--)
        {
            poly.outer()[idx] = point_type{rightBorderTemp[i].x, rightBorderTemp[i].y};
            idx++;
        }
        poly.outer()[idx] = point_type{leftBorderTemp[0].x, leftBorderTemp[0].y};

        boost::geometry::correct(poly);
        outerPolygon = poly;
    }
}

void lane::calcCenterVerticesDistances()
{
    std::vector<double> distances(centerVertices.size());
    if (centerVertices.size() > 0)
    {
        distances[0] = 0;
    }
    for (int i = 0; i < (int)centerVertices.size() - 1; i++)
    {
        distances[i + 1] = sqrt(std::pow(centerVertices[i].x - centerVertices[i + 1].x, 2.0) +
                                std::pow(centerVertices[i].y - centerVertices[i + 1].y, 2.0));
    }
    centerDistances = distances;
}

void lane::calculateOptimalVelocityProfile()
{

    // iterators
    size_t i;
    size_t k;

    double a_x_max = 8; // maximal feasible acceleration in tangential direction
    double a_y_max = 3; // maximal feasible acceleration in normal direction

    shortestPath path = shPath;
    size_t path_length = path.curvature.size();
    std::vector<double> v;

    std::vector<double> radius;
    std::cout << "size: " << path.curvature.size() << std::endl;
    for (i = 0; i < path.curvature.size(); i++)
    {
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
    for (i = 0; i < minima.size(); i++)
    {
        idx = minima[i];
        v_temp = v;

        // determine v_crit and accelerations at minimum
        v_temp[idx] = sqrt(a_y_max * radius[idx]);

        // decelaration to the left of the minimum
        for (k = 1; k < idx; k++)
        {
            v_c = v_temp[idx - k + 1]; // critical velocity of last vertex
            if (radius[idx - k] < radius[idx - k + 1])
            {
                break; // break deceleration if radius gets smaller again
            }
            a_x = a_x_max * sqrt(1 - std::pow(std::pow(v_c, 2) / (radius[idx - k] * a_y_max), 2));
            s_diff = std::abs(shPath.xi[idx - k + 1] - shPath.xi[idx - k]); // distance between current and last vertex
            t = v_c / a_x + sqrt(std::pow((v_c / a_x), 2) + 2 * s_diff / a_x); // determine time to reconstruct velocity
            v_temp[idx - k] = v_c + a_x * t;
            // set acceleration in x direction
            // a_x_opt[idx-k] = min(a_x_opt[idx-k], a_x);
        }
        // deceleration to the right of the minimum
        for (k = 1; k < path_length - idx; k++)
        {
            v_c = v_temp[idx + k - 1]; // critical velocity of last vertex
            if (radius[idx + k] < radius[idx + k - 1])
            {
                break; // break deceleration if radius gets smaller again
            }
            a_x = a_x_max * sqrt(1 - std::pow(v_c, 2) / std::pow((radius[idx + k] * a_y_max), 2));
            s_diff = std::abs(shPath.xi[idx + k - 1] - shPath.xi[idx + k]); // distance between current and last vertex
            t = v_c / a_x + sqrt(std::pow((v_c / a_x), 2) + 2 * s_diff / a_x); // calculate time for reconstructing v
            v_temp[idx + k] = v_c + a_x * t;
            // set acceleration in x_direction
            // a_x_opt[idx+k] = min(a_x_opt[idx+k], a_x);
        }

        // minimum velocity of optimal velocity curve
        for (k = 0; k < path_length; k++)
        {
            v_opt[k] = min(v_opt[k], v_temp[k]);
        }
    }

    region r;
    // calculate velocity of optimal velocity curve
    for (i = 0; i < regions.size(); i++)
    {
        r = regions[i];
        v_c = sqrt(a_y_max * radius[r.begin]);
        for (k = r.begin; k < r.end; k++)
        {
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
/// Note: This function is not a member of the class vehicularLanlet, but only a friend
std::ostream &operator<<(std::ostream &os, const lane &LaneToPrint)
{
    os << "Print elements of Lane with ID: " << LaneToPrint.id << std::endl;

    os << "Assembling lanelets (" << LaneToPrint.assemblingLanelets.size() << "): ";
    for (auto it = LaneToPrint.assemblingLanelets.begin(); it != LaneToPrint.assemblingLanelets.end(); ++it)
    {
        os << (*it)->getId() << ", ";
    }
    os << std::endl;

    os << "Left border vertices (" << LaneToPrint.leftBorder.vertices.size() << "): " << std::endl;
    os << "x-values: ";
    for (auto it = LaneToPrint.leftBorder.vertices.begin(); it != LaneToPrint.leftBorder.vertices.end(); ++it)
    {
        os << (*it).x << ", ";
    }
    os << std::endl;
    os << "y-values: ";
    for (auto it = LaneToPrint.leftBorder.vertices.begin(); it != LaneToPrint.leftBorder.vertices.end(); ++it)
    {
        os << (*it).y << ", ";
    }
    os << std::endl;

    return os;
}