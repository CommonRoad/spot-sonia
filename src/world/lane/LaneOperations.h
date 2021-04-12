/*
 * functions on lanes
 */

#ifndef HEADER_LANE_OPERATIONS
#define HEADER_LANE_OPERATIONS

#include "../obstacle/Obstacle.h"
#include "Lane.h"

// get specific Lane from list
// Lane* getSpecificLane(std::vector <Lane*> lanes, size_t id);

// builds a struct with Lane properties of the current Lanelet and all longitudinally adjacent lanelets
void combineLaneletAndSuccessors(std::vector<Lane> *laneList, VehicularLanelet *curLanelet, size_t k);
void combineLaneletAndSuccessors_old(std::vector<Lane> *laneList, VehicularLanelet *curLanelet, const size_t k);

/*
 * search through all obj to find the Lane(s) which
 * contain(s) the Lanelet
 */
std::vector<Lane *> findLaneByLanelet(std::vector<Lane *> &laneList, size_t laneletId);

// insert a Lane which is constructed based on the specific Lanelet
void insertLaneFromLanelet(VehicularLanelet *laneletPtr, std::vector<Lane *> &laneList,
                           std::vector<Lane *> &reachableLanes);

/*
 * search all Lane objects to return the lanes which
 * can be reached by the Obstacle according to the adjacency graph and contraint5
 */
std::vector<Lane *> findReachableLanes(std::vector<Lane *> &lanes, bool &constr_no_lane_change,
                                       const std::vector<VehicularLanelet *> &lanelets, std::string side = "");
std::vector<Lane *> findReachableLanes_new(std::vector<Lane *> &lanes, bool &constr_no_lane_change,
                                           const std::vector<VehicularLanelet *> &lanelets,
                                           std::vector<size_t> *reachableLanelets_ids, std::string side = "");

/*
 * flip a Lane including all its properties. Currently not in use.
 */
Lane *flipLane(Lane *aLane);

// interscect acc-based occupancy of the go Vehicle by the road network
void determineRelevantLanes(std::vector<Lane> *lanes, polygon_type *egoM1, std::vector<Lane> *relevantLanes);

/*
 * Two lanes are merging into one Lane, if they are constructed from distinct lanelets
 * which eventually have a common successor Lanelet (in developement)
 */
bool mergingLanes(const Lane *firstLane, const Lane *secondLane);

// detect road forks (in developement)
bool roadFork(const Lane *firstLane, const Lane *secondLane);

#endif
