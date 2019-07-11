/*
 * functions on obstacles
 */

#ifndef HEADER_OBSTACLE_OPERATIONS
#define HEADER_OBSTACLE_OPERATIONS

#include "obstacle.h"

struct p_segment {
	segment_t segment;
	vehicularLanelet* laneletPtr;
};

//Moved function to inputs/XMLRReader
#if 0
//creates all obstacle objects from the XML input
std::vector<obstacle*> createObstacleFromXML(std::string xmlFile,
		std::vector<obstacle*>* previousObstacles, parameters* param,
		int timeStamp, bool noInit, std::vector<lane*>& lanes);
#endif

// find obstacle by id
obstacle* getObstacleById(std::vector<obstacle*>* obstacleList, size_t id);

// find obstacle by id and set pointer to zero
obstacle* getObstacleByIdAndRemove(std::vector<obstacle*>* obstacleList,
		size_t id);

// returns true if obstacle id is already present in previous obstacles
bool obstacleInPreviousObstacles(std::vector<obstacle*>* obstacleList,
		size_t id);

// create phantom obstacles at border of sensing range
std::vector<obstacle*> addPhantomObstacles(
		std::vector<vehicularLanelet>* lanelets, vertice pos, double orientation,
		parameters* param, polygon_type* egoM1);

// not implemented yet
void obstacleInteraction(std::vector<obstacle*> obstacles);

#endif
