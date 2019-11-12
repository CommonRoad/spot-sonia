/*
 * Interface class for methods shared by lane and lanelets.
 * Here track refers to an object which can either be a lane or a lanelet.
 */
#pragma once

#include "../auxiliaryDefs/structs.h"

namespace bg = boost::geometry;

class laneLaneletsInterface {

  public:
	virtual ~laneLaneletsInterface() {}
	// virtual box getBoundingBox() = 0;
	virtual const polygon_type &getOuterPolygon() const = 0;
	virtual const std::vector<vertice> &getCenterVertices() const = 0;
};

// TODO: consider using getBoundingBox for lanelets (lane does not have that yet)

template <typename _T_ptr>
std::vector<_T_ptr> findTracksByShape(std::vector<_T_ptr> &tracks, polygon_type *polygonShape);

template <typename _T_ptr>
std::vector<_T_ptr> findTracksByPosition(std::vector<_T_ptr> &tracks, double xPos, double yPos);

#include "laneLaneletsInterface.ipp"
