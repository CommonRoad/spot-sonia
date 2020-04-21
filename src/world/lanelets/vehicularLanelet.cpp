/*
 * vehicularLanelet.cpp
 *
 *  Created on: Jun 25, 2018
 *      Author: sebastian
 */

#include "vehicularLanelet.h"
#include "../../geometry/geometricOperations.h"
#include "../lane/lane.h"

// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Copy-Constructor
/*
vehicularLanelet::vehicularLanelet(vehicularLanelet const& VehLanelet)
: lanelet(VehLanelet)
{
    speedLimit = VehLanelet.speedLimit;
    predecessorLanelets = VehLanelet.predecessorLanelets;
    successorLanelets = VehLanelet.successorLanelets;
    adjacentLeft = VehLanelet.adjacentLeft;
    adjacentRight = VehLanelet.adjacentRight;
} */

/* Redefinition of struct in vehicularLanelet.h --> Obsolete?
struct adjacent {
                lanelet* adj;
                std::string dir;
        }; */

void vehicularLanelet::setSpeedLimit(const double &lim) { speedLimit = lim; }

void vehicularLanelet::addPredecessor(vehicularLanelet *pre) { predecessorLanelets.push_back(pre); }

void vehicularLanelet::addSuccessor(vehicularLanelet *suc) { successorLanelets.push_back(suc); }

void vehicularLanelet::setLeftAdjacent(vehicularLanelet *left, std::string dir) {
    adjacentLeft.adj.push_back(left);
    adjacentLeft.dir = dir;
}

void vehicularLanelet::setRightAdjacent(vehicularLanelet *right, std::string dir) {
    adjacentRight.adj.push_back(right);
    adjacentRight.dir = dir;
}

double vehicularLanelet::getSpeedLimit() const { return speedLimit; }

std::vector<vehicularLanelet *> vehicularLanelet::getPredecessors() const { return predecessorLanelets; }

std::vector<vehicularLanelet *> vehicularLanelet::getSuccessors() const { return successorLanelets; }

std::vector<vehicularLanelet *> vehicularLanelet::getAdjacentLeft() const { return adjacentLeft.adj; }

std::vector<vehicularLanelet *> vehicularLanelet::getAdjacentRight() const { return adjacentRight.adj; }

std::string vehicularLanelet::getAdjacentLeftDir() const { return adjacentLeft.dir; }

std::string vehicularLanelet::getAdjacentRightDir() const { return adjacentRight.dir; }

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Overloading of the <<-opeator for debugging purposes
///
/// Allows to directly print the elements of a vehicularLanelet-Class instance
/// with std::cout << class_instance
///
/// \param os
/// \param vehicle
/// \return
/// Note: This function is not a member of the class vehicularLanelet, but only a friend
std::ostream &operator<<(std::ostream &os, const vehicularLanelet &vehicle) {
    os << "Print elements of VehicularLanelet with ID: " << vehicle.getId() << std::endl;
    os << "Speed limit: " << vehicle.speedLimit << std::endl;

    //-----------------------------------------------------------
    // Remove these pointer outputs later on
    os << "Print predecessors: ";
    for (auto it = vehicle.predecessorLanelets.begin(); it != vehicle.predecessorLanelets.end(); ++it) {
        os << (*it)->getId() << ", ";
    }
    os << std::endl;

    os << "Print successors: ";
    for (auto it = vehicle.successorLanelets.begin(); it != vehicle.successorLanelets.end(); ++it) {
        os << (*it)->getId() << ", ";
    }
    os << std::endl;

    os << "Adjacent Left: ";
    for (auto it = vehicle.adjacentLeft.adj.begin(); it != vehicle.adjacentLeft.adj.end(); ++it) {
        os << (*it)->getId() << ", ";
    }
    os << " (Direction = " << vehicle.adjacentLeft.dir << ")";
    os << std::endl;

    os << "Adjacent Right: ";
    for (auto it = vehicle.adjacentRight.adj.begin(); it != vehicle.adjacentRight.adj.end(); ++it) {
        os << (*it)->getId() << ", ";
    }
    os << " (Direction = " << vehicle.adjacentRight.dir << ")";
    os << std::endl;

    //-----------------------------------------------------------
    os << std::endl;
    os << "Left Border vertices [x  -  y]:" << std::endl;
    const std::vector<vertice> &tempLeftBorder = vehicle.getLeftBorderVertices();
    for (std::size_t i = 0; i < tempLeftBorder.size(); ++i) {
        os << i + 1 << "-th vertice: " << tempLeftBorder.at(i).x << "  -  " << tempLeftBorder.at(i).y << std::endl;
    }
    os << std::endl;

    os << "Right Border vertices [x  -  y]:" << std::endl;
    const std::vector<vertice> &tempRightBorder = vehicle.getRightBorderVertices();
    for (std::size_t i = 0; i < tempRightBorder.size(); ++i) {
        os << i + 1 << "-th vertice: " << tempRightBorder.at(i).x << "  -  " << tempRightBorder.at(i).y << std::endl;
    }
    os << std::endl;

    os << "Center vertices [x  -  y]:" << std::endl;
    const std::vector<vertice> &tempCenter = vehicle.getCenterVertices();
    for (std::size_t i = 0; i < tempCenter.size(); ++i) {
        os << i + 1 << "-th vertice: " << tempCenter.at(i).x << "  -  " << tempCenter.at(i).y << std::endl;
    }
    os << std::endl << std::endl;

    return os;
}

vehicularLanelet *vehicularLanelet::getAdjacentPointer(std::string direction) {
    std::vector<vehicularLanelet *> adjPointer;
    std::string dir;
    int right;

    if (direction == "right") {
        adjPointer = getAdjacentRight();
        dir = getAdjacentRightDir();
        right = 1;
    } else {
        adjPointer = getAdjacentLeft();
        dir = getAdjacentLeftDir();
        right = 0;
    }

    if (dir != "same") {
        right = (direction == "right") ? 0 : 1;
    }

    vehicularLanelet *adjacentPointer = this;

    while (adjPointer.size() > 0) {

        if (right == 1) {
            dir = adjPointer[0]->getAdjacentRightDir();
            adjacentPointer = adjPointer[0];
            adjPointer = adjPointer[0]->getAdjacentRight();
        } else {
            dir = adjPointer[0]->getAdjacentLeftDir();
            adjacentPointer = adjPointer[0];
            adjPointer = adjPointer[0]->getAdjacentLeft();
        }
    }

    return adjacentPointer;
}

vertice vehicularLanelet::getClosestVertice(std::string direction, vertice pos) {
    std::vector<vehicularLanelet *> adj1;
    std::vector<vertice> adj1_border;
    std::vector<vertice> adj2_border;
    double shortest_dist = 99999;
    double cur_dist;
    vertice pLambda;
    vertice closest_vert = vertice{0, 0};

    if (direction == "right") {
        adj1 = getAdjacentRight();
        adj1_border = getRightBorderVertices();
        adj2_border = getLeftBorderVertices();
    } else {
        adj1 = getAdjacentLeft();
        adj1_border = getLeftBorderVertices();
        adj2_border = getRightBorderVertices();
    }

    if (adj1.size() == 0) {
        // compute closest point on lanelet boundary
        for (size_t idx = 0; idx < adj1_border.size() - 1; idx++) {
            pLambda = closestPointOnLine(adj1_border[idx], adj1_border[idx + 1], pos);
            cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
            if (cur_dist < shortest_dist) {
                shortest_dist = cur_dist;
                closest_vert = pLambda;
            }
        }
    } else {
        // compute closest point on lanelet boundary
        for (size_t idx = 0; idx < adj2_border.size() - 1; idx++) {
            pLambda = closestPointOnLine(adj2_border[idx], adj2_border[idx + 1], pos);
            cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
            if (cur_dist < shortest_dist) {
                shortest_dist = cur_dist;
                closest_vert = pLambda;
            }
        }
    }

    return closest_vert;
}
