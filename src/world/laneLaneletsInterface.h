/*
 * Interface class for methods shared by lane and lanelets.
 * Here track refers to an object which can either be a lane or a lanelet.
 */

#ifndef HEADER_LANE_LANELETS_INTERFACE
#define HEADER_LANE_LANELETS_INTERFACE

#include "../auxiliaryDefs/structs.h"

namespace bg = boost::geometry;

/* typedef bg::model::d2::point_xy<double> point_type; */
/* typedef bg::model::box<point_type> box; */

class laneLaneletsInterface {

  public:
	virtual ~laneLaneletsInterface() {}
	// virtual box getBoundingBox() = 0;
	virtual const polygon_type &getOuterPolygon() const = 0;
	virtual const std::vector<vertice> &getCenterVertices() const = 0;
};

/* std::vector<laneLaneletsInterface *> updateInTrack TODO put that into obstacle*/

std::vector<laneLaneletsInterface *> findInTrackByShape(std::vector<laneLaneletsInterface *> &tracks,
														polygon_type *polygonShape);

std::vector<laneLaneletsInterface *> findTrackByPosition(std::vector<laneLaneletsInterface *> &tracks, double xPos,
														 double yPos);
#endif
