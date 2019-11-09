/*
 * predictions for occupancy
 */

#ifndef HEADER_OCCUPANCYCALCULATIONS
#define HEADER_OCCUPANCYCALCULATIONS

#include "../geometry/geometricOperations.h"
#include "../geometry/rectangle.h"
#include "../world/lane/lane_operations.h"
#include "../world/obstacle/obstacle.h"
#include "../world/obstacle/staticObstacle.h"
#include "../world/obstacle/vehicle.h"

// finds all reachable lanelets based on the initial lanelets, adjacencies and if it is in the set of lanelts which
// intersects with the big M1
void findAllReachableLaneletsAndLanes(vehicularLanelet *laneletPointer, std::vector<size_t> *reachableLanelets_ids,
                                      std::vector<vehicularLanelet *> &intersectionLanelets,
                                      std::vector<lane *> &reachableLanes, std::vector<lane *> &lanes,
                                      bool *v_adjacentLanelets);

/*
 * compute the shortest possible travelled
 * distance in time t
 */
double closestLongitudinalReach(double t, double v0, double a_break, double a_max, bool constr_no_backward);

/*
 * calculates a circle based on the minimal turning radius
 */
mpolygon_t minimalTurningRadius(double wheelbase, double alphaMax, double orientation_error);

// subtract the minimal turning radius
polygon_type subtractMinimalTurningRadius(const mpolygon_t &circles, polygon_type &q);

/*
 * compute the occupancy ploygon for one time step in
 * local coordinates (acceleration-based occupancy; abstraction M_1)
 */
void accelerationOccupancyLocal(double vx, double v_error, double a_max, double tk, double tkplus1,
                                double orientation_error, std::vector<vertice> *vertices, bool b_back = true);

// faster, but more inaccurate (bigger)
std::vector<vertice> accelerationOccupancyLocal_fast(double vx, double v_error, double a_max, double tk, double tkplus1,
                                                     double orientation_error);

/*
 * compute the furthest possible travelled
 * along the path in time t
 */
double furthestLongitudinalReach_old(double t, double v0, double v_error, double v_s, double v_max, double a_max);

/*
 * compute furthest reach with respect to curvature of the path
 */
double furthestLongitudinalReach(double t, double v0, double v_s, double v_max, double a_max, size_t index,
                                 lane *curLane);

// compute the segmentation through the lane along the shortest path for one time step
polygon_type inflectionPointSegmentation(size_t iPath_Obstacle, double xiObstacle, double xiClosest, double xiFurthest,
                                         const shortestPath &shPath, const border &leftBorder,
                                         const border &rightBorder, std::vector<size_t> *reachableLanelets_ids,
                                         std::vector<vehicularLanelet *> &&assLanelets);
size_t inflectionPointSegmentation(size_t iPath_Obstacle, double xiObstacle, double xiClosest,
                                   const shortestPath &shPath, const border &leftBorder, const border &rightBorder,
                                   vertice *vert);

// calculate minimal/maximal velocity for given time horizon
double maximalVelocity(double t, double a_max, double v_0, double v_s, double v_max);
double minimalVelocity(double t, double v0, double a_max, bool constr_no_backward = true);

// calculate travelled distance with constant acceleration
double constantAccelerationMotion(double t, double a, double v0, double v_max, double *newVelocity);

/*
 * construct the bound of the inflection point segmentation
 * along the shortest path, such that the reachable xiBound is enclosed
 */
std::vector<vertice> constructBound(size_t iPath_Obstacle, double xiBound, std::string typeOfBound,
                                    const std::vector<double> &xi, const shortestPath &shPath, const border &leftBorder,
                                    const border &rightBorder, size_t *iLeftBorder_Bound, size_t *iRightBorder_Bound);

// returns true if the intended trajectory of the ego vehicle does not intersect with any reachable set of an obstacle
bool verifyTrajectory(std::vector<obstacle *> *obstacles, obstacle *egoCar);

/*
 * construct the complement of the safe-distance M3
 */
mpolygon_t followCenterLine(lane *lanePtr, size_t &idx, double &minDist, double &maxDist, bool bounded, int finalId,
                            vertice boundVertice, bool frontInfinity);

// construct polygon by travelling along the center line
polygon_type followCenterLine(lane *lanePtr, size_t &idx, double &minDist, double &maxDist);

// margin of the road network that may be entered by a pedestrian
polygon_type calculateBslack(vehicularLanelet *lanelet, bool left, double dSlack);
mpolygon_t bSlack_of_union(mpolygon_t &unionLanelets, double d_slack);

// remove illegal small occupancies
bool illegalOccupancy(std::vector<vehicularLanelet *> assLanelets, std::vector<size_t> *reachableLanelets_ids,
                      polygon_type occ, polygon_type obstShape);

#endif
