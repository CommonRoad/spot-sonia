/*
 * representation for static obstacles.
 */

#ifndef HEADER_STATICOBSTACLE
#define HEADER_STATICOBSTACLE

#include "obstacle.h"

class staticObstacle: public obstacle {
public:

	/*
	 * constructor
	 */
	staticObstacle() :
			obstacle() {

	}
	/*
	 * destructor
	 */
	virtual ~staticObstacle() {

	}

	/*
	 * setter functions
	 */

	/*
	 * getter functions
	 */


	// determines if there is a possible intersection with the ego vehicle for the time horizon
	virtual bool possibleIntersection(polygon_type* egoM1Polygon,
			timeStruct& timeInterval);

	// virtual methods: Why is this virtual?
	virtual void computeOccupancyCore(
            std::vector<vehicularLanelet*>& lanelets, std::vector<lane*>& lanes,
            timeStruct& timeInterval, obstacle* egoVehicle, mpolygon_t& unionLanelets);

private:

};

#endif
