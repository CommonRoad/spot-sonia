/*
 * pedestrianLanelet.cpp
 *
 *  Created on: Jun 25, 2018
 *      Author: sebastian
 */

#include "pedestrianLanelet.h"

/*
 * setter functions
 */
void pedestrianLanelet::setPriority(const size_t priority)
{
	prio = priority;
}

void pedestrianLanelet::setType(const pedestrianLanelet_type laneletType)
{
	type = laneletType;
}

void pedestrianLanelet::setSide(const std::string sideOfSideWalk)
{
	side = sideOfSideWalk;
}

void pedestrianLanelet::addConnectedLanelet(pedestrianLanelet* connectedLanelet)
{
	connectedLanelets.push_back(connectedLanelet);
}

void pedestrianLanelet::addPredecessor(pedestrianLanelet* pre)
{
	predecessorLanelets.push_back(pre);
}

void pedestrianLanelet::addSuccessor(pedestrianLanelet* suc)
{
	successorLanelets.push_back(suc);
}

/*
 * getter functions
 */
std::vector <pedestrianLanelet*> pedestrianLanelet::getPredecessors() const
{
	return predecessorLanelets;
}

std::vector <pedestrianLanelet*> pedestrianLanelet::getSuccessors() const
{
	return successorLanelets;
}

size_t pedestrianLanelet::getPriority() const
{
	return prio;
}

pedestrianLanelet_type pedestrianLanelet::getType() const
{
	return type;
}

std::string pedestrianLanelet::getSide() const
{
	return side;
}

std::vector<pedestrianLanelet*> pedestrianLanelet::getConnectedLanelets() const
{
	return connectedLanelets;
}


std::vector <pedestrianLanelet*> pedestrianLanelet::findReachableLanelets(bool bPrio, std::vector <pedestrianLanelet*> reachablelanelets)
{
	return std::vector <pedestrianLanelet*>{};
}
