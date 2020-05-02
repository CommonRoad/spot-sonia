#include "lane_operations.h"
#include "../../geometry/geometricOperations.h"

#include "../lanelets/lanelet_operations.h"
#include "../lanelets/vehicularLanelet.h"

#include <stdexcept>

// #pragma omp declare reduction(merge_lanes : std::vector <lane> : omp_out.insert(omp_out.end(), omp_in.begin(),
// omp_in.end()))

// void combineLaneletAndSuccessors(std::vector<lane> *laneList, vehicularLanelet *curLanelet, const size_t k) {

//     if (curLanelet == 0) {
//         return;
//     }
//     // check for cyclic adjacencies
//     lane *specificLane = &(*laneList)[k - 1];
//     for (size_t i = 0; i < specificLane->getAssLanelets().size(); i++) {

//         if (specificLane->getAssLanelets()[i]->getId() == curLanelet->getId()) {
//             std::cout << "The cyclic adjacency of vehicularLanelet has been cut after one cycle!" << std::endl;
//             return;
//         }
//     }

//     std::vector<vertice> temp = specificLane->getLeftBorderVertices();
//     for (size_t i = 1; i < curLanelet->getLeftBorderVertices().size(); i++) {
//         temp.push_back(curLanelet->getLeftBorderVertices()[i]);
//     }
//     specificLane->setLeftBorderVertices(temp);

//     temp = specificLane->getRightBorderVertices();
//     for (size_t i = 1; i < curLanelet->getRightBorderVertices().size(); i++) {
//         temp.push_back(curLanelet->getRightBorderVertices()[i]);
//     }
//     // temp.insert(temp.end(), curvehicularLanelet->getRightBorder().begin(),
//     // curvehicularLanelet->getRightBorder().end());
//     specificLane->setRightBorderVertices(temp);
//     specificLane->addAssemblingLanelet(curLanelet);

//     std::vector<double> tempSpeed = specificLane->getSpeedLimit();
//     double compSpeed = tempSpeed.back();
//     tempSpeed.pop_back();

//     if (compSpeed > curLanelet->getSpeedLimit()) {
//         tempSpeed.push_back(compSpeed);
//     } else {
//         tempSpeed.push_back(curLanelet->getSpeedLimit());
//     }

//     std::vector<double> curVector(curLanelet->getLeftBorderVertices().size() - 1, curLanelet->getSpeedLimit());
//     tempSpeed.insert(tempSpeed.end(), curVector.begin(), curVector.end());
//     specificLane->setSpeedLimit(tempSpeed);
//     for (size_t m = 1; m < curLanelet->getCenterVertices().size(); m++) {
//         specificLane->addCenterVertice(curLanelet->getCenterVertices()[m]);
//     }

//     // for all successor vehicularLanelets, copy this lane in the next rows of the struct
//     for (int e = k + 1; e <= (int)curLanelet->getSuccessors().size() - 1 + (int)k; e++) {
//         if ((int)(*laneList).size() < e) {
//             lane aNewLane;
//             aNewLane.copyLane((*laneList)[k - 1]);
//             (*laneList).push_back(aNewLane);
//         } else {
//             (*laneList)[e - 1].copyLane((*laneList)[k - 1]);
//         }
//     }

//     for (int n = 1; n <= (int)curLanelet->getSuccessors().size(); n++) {
//         lane *specLane1 = &(*laneList)[k - 1];
//         lane *specLane2 = &(*laneList)[n + k - 2];

//         if ((specLane2->getAssLanelets().size() > specLane1->getAssLanelets().size()) ||
//             (specLane2->getAssLanelets().back()->getId() !=
//              specLane1->getAssLanelets()[specLane2->getAssLanelets().size() - 1]->getId()))

//         {

//             lane aLane;
//             lane *specificLane = &(*laneList)[k - 1];

//             std::vector<vehicularLanelet *> tempAssLanelets = aLane.getAssLanelets();
//             tempAssLanelets.emplace_back(specificLane->getAssLanelets().front());
//             aLane.setAssemblingLanelets(tempAssLanelets);

//             aLane.setLeftBorderVertices(specificLane->getAssLanelets().front()->getLeftBorderVertices());
//             aLane.setRightBorderVertices(specificLane->getAssLanelets().front()->getRightBorderVertices());
//             std::vector<double> lim(specificLane->getAssLanelets().front()->getLeftBorderVertices().size(),
//                                     specificLane->getAssLanelets().front()->getSpeedLimit());
//             aLane.setSpeedLimit(lim);
//             aLane.setCenterVertices(specificLane->getAssLanelets().front()->getCenterVertices());
//             (*laneList).push_back(aLane);
//             size_t p = 1;

//             while ((*laneList).back().getAssLanelets().back()->getId() != curLanelet->getId()) {
//                 (*laneList).back().addAssemblingLanelet((*laneList)[k - 1].getAssLanelets()[p]);
//                 std::vector<vertice> temp = (*laneList).back().getLeftBorderVertices();
//                 for (size_t i = 1; i < (*laneList)[k - 1].getAssLanelets()[p]->getLeftBorderVertices().size(); i++) {
//                     temp.push_back((*laneList)[k - 1].getAssLanelets()[p]->getLeftBorderVertices()[i]);
//                 }
//                 (*laneList).back().setLeftBorderVertices(temp);
//                 temp = (*laneList).back().getRightBorderVertices();
//                 for (size_t i = 1; i < (*laneList)[k - 1].getAssLanelets()[p]->getRightBorderVertices().size(); i++)
//                 {
//                     temp.push_back((*laneList)[k - 1].getAssLanelets()[p]->getRightBorderVertices()[i]);
//                 }
//                 (*laneList).back().setRightBorderVertices(temp);
//                 std::vector<double> tempSp = (*laneList).back().getSpeedLimit();
//                 double speed = tempSp.back();
//                 tempSp.pop_back();
//                 if (speed > (*laneList)[k - 1].getAssLanelets()[p]->getSpeedLimit()) {
//                     tempSp.push_back(speed);
//                 } else {
//                     tempSp.push_back((*laneList)[k - 1].getAssLanelets()[p]->getSpeedLimit());
//                 }
//                 std::vector<double> currVector((*laneList)[k - 1].getAssLanelets()[p]->getLeftBorderVertices().size()
//                 -
//                                                    1,
//                                                (*laneList)[k - 1].getAssLanelets()[p]->getSpeedLimit());
//                 tempSp.insert(tempSp.end(), currVector.begin(), currVector.end());
//                 (*laneList).back().setSpeedLimit(tempSp);
//                 for (size_t m = 1; m < (*laneList)[k - 1].getAssLanelets()[p]->getCenterVertices().size(); m++) {
//                     (*laneList).back().addCenterVertice((*laneList)[k -
//                     1].getAssLanelets()[p]->getCenterVertices()[m]);
//                 }
//                 p++;
//             }
//             combineLaneletAndSuccessors(laneList, curLanelet->getSuccessors()[n - 1], (*laneList).size());
//         } else {
//             combineLaneletAndSuccessors(laneList, curLanelet->getSuccessors()[n - 1], k + n - 1);
//         }
//     }
// }

std::vector<lane *> findLaneByLanelet(std::vector<lane *> &laneList, size_t vehicularLaneletId) {
    std::vector<lane *> newLanes;
    for (size_t i = 0; i < laneList.size(); i++) {
        for (size_t j = 0; j < laneList[i]->getAssLanelets().size(); j++) {
            if (laneList[i]->getAssLanelets()[j]->getId() == vehicularLaneletId) {
                newLanes.emplace_back(laneList[i]);
            }
        }
    }
    return newLanes;
}

void insertLaneFromLanelet(vehicularLanelet *laneletPtr, std::vector<lane *> &laneList,
                           std::vector<lane *> &reachableLanes) {

    size_t vehicularLaneletId = laneletPtr->getId();

    // find all lanes which are constructed based on the current lanelet
    std::vector<lane *> newLanes;
    for (size_t i = 0; i < laneList.size(); i++) {
        for (size_t j = 0; j < laneList[i]->getAssLanelets().size(); j++) {
            if (laneList[i]->getAssLanelets()[j]->getId() == vehicularLaneletId) {
                newLanes.emplace_back(laneList[i]);
            }
        }
    }

    // determine if any lane of newLanes is already in the set of reachable lanes
    for (size_t i = 0; i < newLanes.size(); i++) {
        for (size_t j = 0; j < reachableLanes.size(); j++) {
            if (newLanes[i] == reachableLanes[j]) {
                return;
            }
        }
    }

    // add lane if no lane of the lanelet is already in the set of reachable lanelets
    if (newLanes.size() > 0) {
        reachableLanes.emplace_back(newLanes[0]);
    }
}

lane *flipLane(lane *tempPointer) {
    lane *temp = new lane;
    std::vector<vehicularLanelet *> assLanelets = tempPointer->getAssLanelets();
    std::reverse(assLanelets.begin(), assLanelets.end());
    temp->setAssemblingLanelets(assLanelets);
    std::vector<vertice> rightBorderVertices = tempPointer->getLeftBorderVertices();
    std::vector<vertice> leftBorderVertices = tempPointer->getRightBorderVertices();
    std::reverse(rightBorderVertices.begin(), rightBorderVertices.end());
    std::reverse(leftBorderVertices.begin(), leftBorderVertices.end());
    temp->setLeftBorderVertices(leftBorderVertices);
    temp->setRightBorderVertices(rightBorderVertices);
    temp->calculateShortestPath();
    std::vector<double> speedLimit = tempPointer->getSpeedLimit();
    std::reverse(speedLimit.begin(), speedLimit.end());
    temp->setSpeedLimit(speedLimit);

    return temp;
}

std::vector<lane *> findReachableLanes(std::vector<lane *> &lanes, bool &constr_no_lane_change,
                                       const std::vector<vehicularLanelet *> &vehicularLanelets, size_t inLaneSize,
                                       std::string side) {
    std::vector<lane *> reachableByLanelets;
    std::vector<lane *> leftLane, rightLane;

    // find all vehicularLanelets which are left or right adjacent to the vehicularLanelet(s)
    for (size_t i = 0; i < vehicularLanelets.size(); i++) {
        // search left
        if (((inLaneSize == 1 && side == "") || side == "left") &&
            vehicularLanelets[i]->getAdjacentLeft().size() != 0 &&
            (vehicularLanelets[i]->getAdjacentLeftDir() == "same" ||
             (vehicularLanelets[i]->getAdjacentLeftDir() == "opposite" && !constr_no_lane_change))) {
            if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentLeft()[0]->getId()) {
                std::cout << "left adjacent vehicularLanelet is also searchLanelet" << std::endl;
                // warning
            }
            std::vector<lane *> adjacentLeftLane =
                findLaneByLanelet(lanes, vehicularLanelets[i]->getAdjacentLeft()[0]->getId());
            if (adjacentLeftLane.size() >= 2 && i == vehicularLanelets.size() - 1) {
                // try to detect and remove merged lanes
                lane *temp = adjacentLeftLane[0];
                adjacentLeftLane.clear();
                adjacentLeftLane.push_back(temp);
            }
            // recursively continue the search
            std::vector<lane *> furtherAdjacentLeftLanes;
            if (vehicularLanelets[i]->getAdjacentLeft().size() != 0 &&
                vehicularLanelets[i]->getAdjacentLeftDir() == "same") {
                furtherAdjacentLeftLanes =
                    findReachableLanes(lanes, constr_no_lane_change, adjacentLeftLane[0]->getAssLanelets(), 1, "left");
            }
            // add only new adjacent lanes
            for (size_t x = 0; x < adjacentLeftLane.size(); x++) {

                bool inserted = false;
                if (leftLane.empty()) {
                    leftLane.push_back(adjacentLeftLane[x]);
                } else {
                    for (size_t y = 0; y < leftLane.size(); y++) {
                        if (leftLane[y]->getId() == adjacentLeftLane[x]->getId()) {
                            inserted = true;
                        }
                    }
                    if (!inserted) {
                        leftLane.push_back(adjacentLeftLane[x]);
                    }
                }
            }
            for (size_t x = 0; x < furtherAdjacentLeftLanes.size(); x++) {
                bool inserted = false;
                for (size_t y = 0; y < leftLane.size(); y++) {
                    if (leftLane[y]->getId() == furtherAdjacentLeftLanes[x]->getId()) {
                        inserted = true;
                    }
                }
                if (!inserted) {
                    leftLane.push_back(furtherAdjacentLeftLanes[x]);
                }
            }
        }
        // search right
        if (((inLaneSize == 1 && side == "") || side == "right") &&
            vehicularLanelets[i]->getAdjacentRight().size() != 0 &&
            (vehicularLanelets[i]->getAdjacentRightDir() == "same" ||
             (vehicularLanelets[i]->getAdjacentRightDir() == "opposite" && !constr_no_lane_change))) {
            if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentRight()[0]->getId()) {
                std::cout << "right adjacent vehicularLanelet is also searchLanet" << std::endl;
            }
            std::vector<lane *> adjacentRightLane =
                findLaneByLanelet(lanes, vehicularLanelets[i]->getAdjacentRight()[0]->getId());
            if (adjacentRightLane.size() >= 2 && i == vehicularLanelets.size() - 1) {
                // try to detect and remove merged lanes
                lane *temp = adjacentRightLane[0];
                adjacentRightLane.clear();
                adjacentRightLane.push_back(temp);
            }
            // recursively continue the search
            std::vector<lane *> furtherAdjacentRightLanes;
            if (vehicularLanelets[i]->getAdjacentRight().size() != 0 &&
                vehicularLanelets[i]->getAdjacentRightDir() == "same") {
                furtherAdjacentRightLanes = findReachableLanes(lanes, constr_no_lane_change,
                                                               adjacentRightLane[0]->getAssLanelets(), 1, "right");
            }
            // add only new adjacent lanes
            for (size_t x = 0; x < adjacentRightLane.size(); x++) {
                bool inserted = false;
                if (rightLane.empty()) {
                    rightLane.push_back(adjacentRightLane[x]);
                } else {
                    for (size_t y = 0; y < rightLane.size(); y++) {
                        if (rightLane[y]->getId() == adjacentRightLane[x]->getId()) {
                            inserted = true;
                        }
                    }
                    if (!inserted) {
                        rightLane.push_back(adjacentRightLane[x]);
                    }
                }
            }
            for (size_t x = 0; x < furtherAdjacentRightLanes.size(); x++) {
                bool inserted = false;
                for (size_t y = 0; y < rightLane.size(); y++) {
                    if (rightLane[y]->getId() == furtherAdjacentRightLanes[x]->getId()) {
                        inserted = true;
                    }
                }
                if (!inserted) {
                    rightLane.push_back(furtherAdjacentRightLanes[x]);
                }
            }
        }
    }
    reachableByLanelets = leftLane;
    for (size_t x = 0; x < rightLane.size(); x++) {
        bool inserted = false;
        for (size_t y = 0; y < reachableByLanelets.size(); y++) {
            if (reachableByLanelets[y]->getId() == rightLane[x]->getId()) {
                inserted = true;
            }
        }
        if (!inserted) {
            reachableByLanelets.push_back(rightLane[x]);
        }
    }
    return reachableByLanelets;
}

std::vector<lane *> findReachableLanes_new(std::vector<lane *> &lanes, bool &constr_no_lane_change,
                                           std::vector<vehicularLanelet *> &vehicularLanelets,
                                           std::vector<size_t> *reachableLanelets_ids, int flag, std::string side) {

    std::vector<lane *> reachableByLanelets;
    std::vector<lane *> leftLane, rightLane;
    // find all vehicularLanelets which are left or right adjacent to the vehicularLanelet(s)
    for (size_t i = 0; i < vehicularLanelets.size(); i++) {
        (*reachableLanelets_ids).push_back(vehicularLanelets[i]->getId());
        // search left
        if ((side == "" || side == "left") && vehicularLanelets[i]->getAdjacentLeft().size() != 0 &&
            (vehicularLanelets[i]->getAdjacentLeftDir() == "same" ||
             (vehicularLanelets[i]->getAdjacentLeftDir() == "opposite" && !constr_no_lane_change))) {
            if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentLeft()[0]->getId()) {
                std::cout << "left adjacent vehicularLanelet is also searchLanelet" << std::endl;
                // warning
            }
            if (!constr_no_lane_change && vehicularLanelets[i]->getAdjacentLeftDir() == "opposite") {
                flag *= -1;
            }
            vehicularLanelet *laneletPointer = vehicularLanelets[i]->getAdjacentLeft()[0];

            std::vector<lane *> adjacentLeftLane = findLaneByLanelet(lanes, laneletPointer->getId());
            if (adjacentLeftLane.size() >= 2 && i == vehicularLanelets.size() - 1) {
                // try to detect and remove merged lanes
                lane *temp = adjacentLeftLane[0];
                adjacentLeftLane.clear();
                adjacentLeftLane.push_back(temp);
            } else if (adjacentLeftLane.size() >= 2 && laneletPointer->getSuccessors().size() == 1) {
                vehicularLanelet *temp = laneletPointer->getSuccessors()[0];
                while (temp->getSuccessors().size() == 1) {
                    temp = temp->getSuccessors()[0];
                }
                if (temp->getSuccessors().size() < 2) {
                    // try to detect and remove merged lanes
                    lane *tempLane = adjacentLeftLane[0];
                    adjacentLeftLane.clear();
                    adjacentLeftLane.push_back(tempLane);
                }
            }
            // recursively continue the search
            std::vector<lane *> furtherAdjacentLeftLanes;
            if (vehicularLanelets[i]->getAdjacentLeftDir() == "same") {
                size_t r;
                std::vector<vehicularLanelet *> newSearchLanelets;
                for (r = 0; r < adjacentLeftLane[0]->getAssLanelets().size(); r++) {
                    if (adjacentLeftLane[0]->getAssLanelets()[r]->getId() == laneletPointer->getId()) {
                        for (size_t t = r; t < adjacentLeftLane[0]->getAssLanelets().size(); t++) {
                            if (std::find((*reachableLanelets_ids).begin(), (*reachableLanelets_ids).end(),
                                          adjacentLeftLane[0]->getAssLanelets()[t]->getId()) ==
                                (*reachableLanelets_ids).end()) {
                                newSearchLanelets.push_back(adjacentLeftLane[0]->getAssLanelets()[t]);
                            }
                        }
                        break;
                    }
                }
                if (newSearchLanelets.size() > 0) {
                    furtherAdjacentLeftLanes = findReachableLanes_new(lanes, constr_no_lane_change, newSearchLanelets,
                                                                      reachableLanelets_ids, flag, "left");
                }
            }
            for (size_t x = 0; x < adjacentLeftLane.size(); x++) {
                leftLane.push_back(adjacentLeftLane[x]);
            }
            for (size_t x = 0; x < furtherAdjacentLeftLanes.size(); x++) {
                leftLane.push_back(furtherAdjacentLeftLanes[x]);
            }
        }
        // search right
        if ((side == "" || side == "right") && vehicularLanelets[i]->getAdjacentRight().size() != 0 &&
            (vehicularLanelets[i]->getAdjacentRightDir() == "same" ||
             (vehicularLanelets[i]->getAdjacentRightDir() == "opposite" && !constr_no_lane_change))) {
            if (vehicularLanelets[i]->getId() == vehicularLanelets[i]->getAdjacentRight()[0]->getId()) {
                std::cout << "right adjacent vehicularLanelet is also searchLanet" << std::endl;
            }
            if (!constr_no_lane_change && vehicularLanelets[i]->getAdjacentRightDir() == "opposite") {
                flag *= -1;
            }
            vehicularLanelet *laneletPointer = vehicularLanelets[i]->getAdjacentRight()[0];
            std::vector<lane *> adjacentRightLane = findLaneByLanelet(lanes, laneletPointer->getId());
            if (adjacentRightLane.size() >= 2 && i == vehicularLanelets.size() - 1) {
                // try to detect and remove merged lanes
                lane *temp = adjacentRightLane[0];
                adjacentRightLane.clear();
                adjacentRightLane.push_back(temp);
            } else if (adjacentRightLane.size() >= 2 && laneletPointer->getSuccessors().size() == 1) {
                vehicularLanelet *temp = laneletPointer->getSuccessors()[0];
                while (temp->getSuccessors().size() == 1) {
                    temp = temp->getSuccessors()[0];
                }
                if (temp->getSuccessors().size() < 2) {
                    // try to detect and remove merged lanes
                    lane *tempLane = adjacentRightLane[0];
                    adjacentRightLane.clear();
                    adjacentRightLane.push_back(tempLane);
                }
            }
            // recursively continue the search
            std::vector<lane *> furtherAdjacentRightLanes;
            if (vehicularLanelets[i]->getAdjacentRightDir() == "same") {
                size_t r;
                std::vector<vehicularLanelet *> newSearchLanelets;
                for (r = 0; r < adjacentRightLane[0]->getAssLanelets().size(); r++) {
                    if (adjacentRightLane[0]->getAssLanelets()[r]->getId() == laneletPointer->getId()) {
                        for (size_t t = r; t < adjacentRightLane[0]->getAssLanelets().size(); t++) {
                            if (std::find((*reachableLanelets_ids).begin(), (*reachableLanelets_ids).end(),
                                          adjacentRightLane[0]->getAssLanelets()[t]->getId()) ==
                                (*reachableLanelets_ids).end()) {
                                newSearchLanelets.push_back(adjacentRightLane[0]->getAssLanelets()[t]);
                            }
                        }
                        break;
                    }
                }
                if (newSearchLanelets.size() > 0) {
                    furtherAdjacentRightLanes = findReachableLanes_new(lanes, constr_no_lane_change, newSearchLanelets,
                                                                       reachableLanelets_ids, flag, "right");
                }
            }
            for (size_t x = 0; x < adjacentRightLane.size(); x++) {
                rightLane.push_back(adjacentRightLane[x]);
            }
            for (size_t x = 0; x < furtherAdjacentRightLanes.size(); x++) {
                rightLane.push_back(furtherAdjacentRightLanes[x]);
            }
        }
    }
    reachableByLanelets = leftLane;
    for (size_t x = 0; x < rightLane.size(); x++) {
        reachableByLanelets.push_back(rightLane[x]);
    }
    return reachableByLanelets;
}

// TODO: write test for this method
void determineRelevantLanes(std::vector<lane> *lanes, polygon_type *egoM1, std::vector<lane> *relevantLanes) {
    std::vector<lane> temp;

    //#pragma omp parallel for schedule(guided) reduction(merge_lanes : temp)
    for (size_t i = 0; i < lanes->size(); i++) {
        if ((*lanes)[i].checkIntersection(*egoM1, PARTIALLY_CONTAINED)) {
            temp.emplace_back((*lanes)[i]);
        }
    }

    *relevantLanes = std::move(temp);
}

bool mergingLanes(const lane *firstLane, const lane *secondLane) {
    if (firstLane->getAssLanelets()[0]->getId() != secondLane->getAssLanelets()[0]->getId() &&
        firstLane->getAssLanelets().back()->getId() == secondLane->getAssLanelets().back()->getId()) {
        return true;
    }
    return false;
}

bool roadFork(const lane *firstLane, const lane *secondLane) {
    if (firstLane->getAssLanelets()[0]->getId() == secondLane->getAssLanelets()[0]->getId() &&
        firstLane->getAssLanelets().back()->getId() != secondLane->getAssLanelets().back()->getId()) {
        return true;
    }
    return false;
}
