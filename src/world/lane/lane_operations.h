/*
 * functions on lanes
 */

#ifndef HEADER_LANE_OPERATIONS
#define HEADER_LANE_OPERATIONS

#include "../obstacle/obstacle.h"
#include "lane.h"

//creates lane objects from lanelet input.
void createLanesFromLanelets(std::vector <lane>* lanes, std::vector <vehicularLanelet>* lanelets);

//creates lane objects from lanelet input. Old version. Sequential and determines adjent lanes for lanes
void createLanesFromLanelets_old(std::vector <lane>* lanes, std::vector <vehicularLanelet>* vehicularLanelets);

// get specific lane from list
//lane* getSpecificLane(std::vector <lane*> lanes, size_t id);

// builds a struct with lane properties of the current lanelet and all longitudinally adjacent lanelets
void combineLaneletAndSuccessors(std::vector <lane>* laneList, vehicularLanelet* curLanelet, size_t k);
void combineLaneletAndSuccessors_old(std::vector <lane>* laneList, vehicularLanelet* curLanelet, const size_t k);

/*
 * search through all obj to find the lane(s) which
 * contain(s) the lanelet
 */
std::vector <lane*> findLaneByLanelet(std::vector <lane*>& laneList, size_t laneletId);

// insert a lane which is constructed based on the specific lanelet
void insertLaneFromLanelet(vehicularLanelet* laneletPtr, std::vector <lane*>& laneList, std::vector <lane*>& reachableLanes);

/*
 * find lane by xy-position. needed for inLane of dynamic obstacles
 */
std::vector <lane*> findLaneByPosition(std::vector<lane*>&  lanes, double xPos, double yPos);

/*
 * find lane by shape. needed for inLane of dynamic obstacles
 */
std::vector <lane*> findLaneByShape(std::vector<lane*>&  lanes, polygon_type* shape_poly);

/*
 * search all Lane objects to return the lanes which
 * can be reached by the obstacle according to the adjacency graph and contraint5
 */
std::vector <lane*> findReachableLanes(std::vector <lane*>& lanes, bool& constraint5, const std::vector <vehicularLanelet*>& lanelets, size_t inLaneSize, std::string side = "");
std::vector <lane*> findReachableLanes_new(std::vector <lane*>& lanes, bool& constraint5, const std::vector <vehicularLanelet*>& lanelets, std::vector<size_t>* reachableLanelets_ids, int flag, std::string side = "");

/*
 * flip a lane including all its properties. Currently not in use.
 */
lane* flipLane(lane* aLane);

/*
 * find the shortest possible path through the lane (network)
 * by always following the inner bound (i.e. corresponding path, Definition 8)
 */
shortestPath findShortestPath(border leftBorder, border rightBorder);

/*
 * keep following the inner bound of the lane until the next
 * inflection point and compute the path variable xi of the shortest path
 */
shortestPath followBound(size_t iStart, shortestPath shortestPath, border innerBound, border outerBound);


// interscect acc-based occupancy of the go vehicle by the road network
void determineRelevantLanes(std::vector <lane>* lanes, polygon_type* egoM1, std::vector<lane>* relevantLanes);

/*
 * Two lanes are merging into one lane, if they are constructed from distinct lanelets
 * which eventually have a common successor lanelet (in developement)
 */
bool mergingLanes(const lane* firstLane, const lane* secondLane);

// detect road forks (in developement)
bool roadFork(const lane* firstLane, const lane* secondLane);

#endif
