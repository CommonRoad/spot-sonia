/*
 * vehicularLanelet.cpp
 *
 *  Created on: Jun 25, 2018
 *      Author: sebastian
 */

#include "vehicularLanelet.h"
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

void vehicularLanelet::setLeftAdjacent(vehicularLanelet *left, std::string dir)
{
    adjacentLeft.adj.push_back(left);
    adjacentLeft.dir = dir;
}

void vehicularLanelet::setRightAdjacent(vehicularLanelet *right, std::string dir)
{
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
/// Note: This function is not a member of the class vehicularLanlet, but only a friend
std::ostream &operator<<(std::ostream &os, const vehicularLanelet &vehicle)
{
    os << "Print elements of VehicularLanelet with ID: " << vehicle.getId() << std::endl;
    os << "Speed limit: " << vehicle.speedLimit << std::endl;

    //-----------------------------------------------------------
    // Remove these pointer outputs later on
    os << "Print predecessors: ";
    for (auto it = vehicle.predecessorLanelets.begin(); it != vehicle.predecessorLanelets.end(); ++it)
    {
        os << (*it)->getId() << ", ";
    }
    os << std::endl;

    os << "Print successors: ";
    for (auto it = vehicle.successorLanelets.begin(); it != vehicle.successorLanelets.end(); ++it)
    {
        os << (*it)->getId() << ", ";
    }
    os << std::endl;

    os << "Adjacent Left: ";
    for (auto it = vehicle.adjacentLeft.adj.begin(); it != vehicle.adjacentLeft.adj.end(); ++it)
    {
        os << (*it)->getId() << ", ";
    }
    os << " (Direction = " << vehicle.adjacentLeft.dir << ")";
    os << std::endl;

    os << "Adjacent Right: ";
    for (auto it = vehicle.adjacentRight.adj.begin(); it != vehicle.adjacentRight.adj.end(); ++it)
    {
        os << (*it)->getId() << ", ";
    }
    os << " (Direction = " << vehicle.adjacentRight.dir << ")";
    os << std::endl;

    //-----------------------------------------------------------
    os << std::endl;
    os << "Left Border vertices [x  -  y]:" << std::endl;
    std::vector<vertice> tempLeftBorder = vehicle.getLeftBorder();
    for (std::size_t i = 0; i < tempLeftBorder.size(); ++i)
    {
        os << i + 1 << "-th vertice: " << tempLeftBorder.at(i).x << "  -  " << tempLeftBorder.at(i).y << std::endl;
    }
    os << std::endl;

    os << "Right Border vertices [x  -  y]:" << std::endl;
    std::vector<vertice> tempRightBorder = vehicle.getRightBorder();
    for (std::size_t i = 0; i < tempRightBorder.size(); ++i)
    {
        os << i + 1 << "-th vertice: " << tempRightBorder.at(i).x << "  -  " << tempRightBorder.at(i).y << std::endl;
    }
    os << std::endl;

    os << "Center vertices [x  -  y]:" << std::endl;
    std::vector<vertice> tempCenter = vehicle.getCenter();
    for (std::size_t i = 0; i < tempCenter.size(); ++i)
    {
        os << i + 1 << "-th vertice: " << tempCenter.at(i).x << "  -  " << tempCenter.at(i).y << std::endl;
    }
    os << std::endl << std::endl;

    return os;
}