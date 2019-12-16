/*
 * Interface class for methods shared by lane and lanelets.
 * Here track refers to an object which can either be a lane or a lanelet.
 * This class ensures that the mehtods needed for the template functions exist in lane and lanelet.
 * This class can further model the similarities between lanes and lanelets, maybe using the composite pattern.
 */
#pragma once

#include "../../auxiliaryDefs/structs.h"
#include <algorithm>

#ifndef LANELET_ORIENTATIONS
#define NOT_IN_TRACK 0
#define OPPOSITE_IN_TRACK 1
#define SAME_IN_TRACK 2
#endif

namespace bg = boost::geometry;

class track {

  public:
	virtual ~track() {}

	/*
	 * setter functions
	 */
	void setId(const size_t num);

	virtual void setCenterVertices(const std::vector<vertice> &vertices) = 0;
	virtual void setLeftBorderVertices(const std::vector<vertice> &vertices) = 0;
	virtual void setRightBorderVertices(const std::vector<vertice> &vertices) = 0;

	/*
	 * getter functions
	 */
	size_t getId() const;
	box getBoundingBox() const;
	virtual const polygon_type &getOuterPolygon() const;
	virtual const std::vector<vertice> &getCenterVertices() const = 0;
	virtual const std::vector<vertice> &getLeftBorderVertices() const = 0;
	virtual const std::vector<vertice> &getRightBorderVertices() const = 0;

	void constructOuterPolygon(); // construct outer shape from borders

  protected:
	size_t id;
	polygon_type outerPolygon; // outer shape of the lanelets as Boost polyon
	box boundingBox;           // Boost bounding box of the lanelet
	std::vector<vertice> centerVertices;
};
/**
 * @brief      Determine whether an obstacle is in a lanelet using its orientation.
 *
 * @param      TODO
 *
 * @return     Either not in lanelet, in lanelet but opposite direction or in lanelet with same direction.
 */
uint8_t validOrientationToTrack(double obstacleOrientation, double laneletOrientation, double orientationError,
								std::pair<double, double> &validTrackOrientations);

/**
 * @brief      Find all tracks that intersect with a polygon.
 *
 * @details    For each tracks, check if it in someway intersects with polygonShape. If yes, add its pointer to the
 * vector of tracks which is returned.
 *
 * @param[in] tracks The tracks to check for intersection.
 *
 * @param[in] polygonShape The polygon to check for intersection with the tracks.
 *
 * @return     The tracks which intersect with the polygon.
 */
template <typename _T_ptr>
std::vector<_T_ptr> findTracksByShape(std::vector<_T_ptr> &tracks, polygon_type *polygonShape);

/**
 * @brief      Find all tracks that are at a certain position.
 *
 * @details    For each tracks, check if it in someway intersects with a polygon only containing the position.
 If yes, add its pointer to the vector of tracks which is returned.
 *
 * @param[in] tracks The tracks to check for intersection.
 *
 * @param[in] xPos x-coordinate of the position.
 * @param[in] yPos y-coordinate of the position.
 * @return     The tracks that are at the position.
 */
template <typename _T_ptr>
std::vector<_T_ptr> findTracksByPosition(std::vector<_T_ptr> &tracks, double xPos, double yPos);

/**
 * @brief      Find a track by its id and return it.
 *
 * @details    Search through all tracks and return the first track which matches the id.
 *
 * @param      id Id to be matched.
 *
 * @return     Pointer to track found.
 */
template <typename _T_ptr> _T_ptr findTrackById(std::vector<_T_ptr> tracks, size_t id);

#include "track.ipp"
