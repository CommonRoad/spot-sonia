/*
 * VehicularLanelet.cpp
 *
 *  Created on: Jun 25, 2018
 *      Author: sebastian
 */

#include "VehicularLanelet.h"
#include "../../geometry/GeometricOperations.h"
#include "../lane/Lane.h"

// ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Copy-Constructor
/*
VehicularLanelet::VehicularLanelet(VehicularLanelet const& VehLanelet)
: Lanelet(VehLanelet)
{
    speedLimit = VehLanelet.speedLimit;
    predecessorLanelets = VehLanelet.predecessorLanelets;
    successorLanelets = VehLanelet.successorLanelets;
    adjacentLeft = VehLanelet.adjacentLeft;
    adjacentRight = VehLanelet.adjacentRight;
} */

/* Redefinition of struct in VehicularLanelet.h --> Obsolete?
struct adjacent {
                Lanelet* adj;
                std::string dir;
        }; */

void VehicularLanelet::setSpeedLimit(const double &lim) { speedLimit = lim; }

void VehicularLanelet::addPredecessor(VehicularLanelet *pre) { predecessorLanelets.push_back(pre); }

void VehicularLanelet::addSuccessor(VehicularLanelet *suc) { successorLanelets.push_back(suc); }

void VehicularLanelet::setLeftAdjacent(VehicularLanelet *left, std::string dir) {
    adjacentLeft.adj.push_back(left);
    adjacentLeft.dir = dir;
}

void VehicularLanelet::setRightAdjacent(VehicularLanelet *right, std::string dir) {
    adjacentRight.adj.push_back(right);
    adjacentRight.dir = dir;
}

double VehicularLanelet::getSpeedLimit() const { return speedLimit; }

std::vector<VehicularLanelet *> VehicularLanelet::getPredecessors() const { return predecessorLanelets; }

std::vector<VehicularLanelet *> VehicularLanelet::getSuccessors() const { return successorLanelets; }

std::vector<VehicularLanelet *> VehicularLanelet::getAdjacentLeft() const { return adjacentLeft.adj; }

std::vector<VehicularLanelet *> VehicularLanelet::getAdjacentRight() const { return adjacentRight.adj; }

std::string VehicularLanelet::getAdjacentLeftDir() const { return adjacentLeft.dir; }

std::string VehicularLanelet::getAdjacentRightDir() const { return adjacentRight.dir; }

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Overloading of the <<-opeator for debugging purposes
///
/// Allows to directly print the elements of a VehicularLanelet-Class instance
/// with std::cout << class_instance
///
/// \param os
/// \param vehicle
/// \return
/// Note: This function is not a member of the class VehicularLanelet, but only a friend
std::ostream &operator<<(std::ostream &os, const VehicularLanelet &vehicle) {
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

VehicularLanelet *VehicularLanelet::getAdjacentPointer(std::string direction) {
    std::vector<VehicularLanelet *> adjPointer;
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

    VehicularLanelet *adjacentPointer = this;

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

vertice VehicularLanelet::getClosestVertice(std::string direction, vertice pos) {
    std::vector<VehicularLanelet *> adj1;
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
        // compute closest point on Lanelet boundary
        for (size_t idx = 0; idx < adj1_border.size() - 1; idx++) {
            pLambda = closestPointOnLine(adj1_border[idx], adj1_border[idx + 1], pos);
            cur_dist = std::sqrt(std::pow((pLambda.x - pos.x), 2.0) + std::pow((pLambda.y - pos.y), 2.0));
            if (cur_dist < shortest_dist) {
                shortest_dist = cur_dist;
                closest_vert = pLambda;
            }
        }
    } else {
        // compute closest point on Lanelet boundary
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
