/*
 * PedestrianLanelet.cpp
 *
 *  Created on: Jun 25, 2018
 *      Author: sebastian
 */

#include "PedestrianLanelet.h"

/*
 * setter functions
 */
void PedestrianLanelet::setPriority(const size_t priority) { prio = priority; }

void PedestrianLanelet::setType(const pedestrianLanelet_type laneletType) { type = laneletType; }

void PedestrianLanelet::setSide(const std::string sideOfSideWalk) { side = sideOfSideWalk; }

void PedestrianLanelet::addConnectedLanelet(PedestrianLanelet *connectedLanelet) {
    connectedLanelets.push_back(connectedLanelet);
}

void PedestrianLanelet::addPredecessor(PedestrianLanelet *pre) { predecessorLanelets.push_back(pre); }

void PedestrianLanelet::addSuccessor(PedestrianLanelet *suc) { successorLanelets.push_back(suc); }

/*
 * getter functions
 */
std::vector<PedestrianLanelet *> PedestrianLanelet::getPredecessors() const { return predecessorLanelets; }

std::vector<PedestrianLanelet *> PedestrianLanelet::getSuccessors() const { return successorLanelets; }

size_t PedestrianLanelet::getPriority() const { return prio; }

pedestrianLanelet_type PedestrianLanelet::getType() const { return type; }

std::string PedestrianLanelet::getSide() const { return side; }

std::vector<PedestrianLanelet *> PedestrianLanelet::getConnectedLanelets() const { return connectedLanelets; }

std::vector<PedestrianLanelet *>
PedestrianLanelet::findReachableLanelets(bool bPrio, std::vector<PedestrianLanelet *> reachablelanelets) {
    return std::vector<PedestrianLanelet *>{};
}
