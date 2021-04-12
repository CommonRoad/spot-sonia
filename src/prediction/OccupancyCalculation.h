/*
 * predictions for occupancy
 */

#ifndef HEADER_OCCUPANCYCALCULATIONS
#define HEADER_OCCUPANCYCALCULATIONS

#include "../geometry/GeometricOperations.h"
#include "../geometry/Rectangle.h"
#include "../world/lane/LaneOperations.h"
#include "../world/obstacle/Obstacle.h"
#include "../world/obstacle/Pedestrian.h"
#include "../world/obstacle/Vehicle.h"

// finds all reachable lanelets based on the initial lanelets, adjacencies and if it is in the set of lanelts which
// intersects with the big M1
void findAllReachableLaneletsAndLanes(VehicularLanelet *laneletPointer, std::vector<size_t> *reachableLanelets_ids,
                                      std::vector<VehicularLanelet *> &intersectionLanelets,
                                      std::vector<Lane *> &reachableLanes, std::vector<Lane *> &lanes,
                                      bool *v_adjacentLanelets);

/*
 * compute the shortest possible travelled
 * distance in time t
 */
double closestLongitudinalReach(double t, double v0, double a_break, double a_max, bool constr_no_backward);

/*
 * calculates a Circle based on the minimal turning radius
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
                                 Lane *curLane);

// compute the segmentation through the Lane along the shortest path for one time step
polygon_type inflectionPointSegmentation(size_t iPath_Obstacle, double xiObstacle, double xiClosest, double xiFurthest,
                                         const ShortestPath &shPath, const border &leftBorder,
                                         const border &rightBorder, std::vector<size_t> *reachableLanelets_ids,
                                         std::vector<VehicularLanelet *> &&assLanelets);
size_t inflectionPointSegmentation(size_t iPath_Obstacle, double xiObstacle, double xiClosest,
                                   const ShortestPath &shPath, const border &leftBorder, const border &rightBorder,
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
                                    const std::vector<double> &xi, const ShortestPath &shPath, const border &leftBorder,
                                    const border &rightBorder, size_t *iLeftBorder_Bound, size_t *iRightBorder_Bound);

// returns true if the intended trajectory of the ego Vehicle does not intersect with any reachable set of an Obstacle
bool verifyTrajectory(std::vector<Obstacle *> *obstacles, EgoVehicle *egoCar);

/*
 * construct the complement of the safe-distance M3
 */
mpolygon_t followCenterLine(Lane *lanePtr, size_t &idx, double &minDist, double &maxDist, bool bounded, int finalId,
                            vertice boundVertice, bool frontInfinity);

// construct polygon by travelling along the center line
polygon_type followCenterLine(Lane *lanePtr, size_t &idx, double &minDist, double &maxDist);

// margin of the road network that may be entered by a Pedestrian
polygon_type calculateBslack(VehicularLanelet *lanelet, bool left, double dSlack);
mpolygon_t bSlack_of_union(mpolygon_t &unionLanelets, double d_slack);

// remove illegal small occupancies
bool illegalOccupancy(const std::vector<VehicularLanelet *> &assLanelets,
                      const std::vector<size_t> &reachableLanelets_ids, const polygon_type &occ,
                      const polygon_type &obstShape);

// Manages Lane flipping if constr_no_lane_change is disabled or Obstacle is solely in lanelets with opposite driving
// direction
std::vector<size_t> manageLaneChange(Vehicle *vehicleObj, bool flip, std::vector<Lane *> &reachableLanes,
                                     std::vector<VehicularLanelet *> &inLanelet, std::vector<Lane *> &flippedLanes,
                                     std::vector<Lane *> &lanes);

// Find all lanelets reachable from ego's current lanelets (via successors, not lateral)
std::vector<size_t> findLaneletsFromCurrent(std::vector<VehicularLanelet *> &currentLanelets);

// Checks if the Obstacle intersects with ego Vehicle
void manageIntersectionEgo(Vehicle *vehicleObj, const std::deque<polygon_type> &intersection, size_t col, size_t row,
                           std::vector<std::vector<occTypes>> &occMatrix, const mpolygon_t &verticesM3,
                           Lane *reachableLane, const mpolygon_t &polygonShape);

// Check polygons of m1 and m2 whether they are valid
void checkPolygons(Lane *reachableLane, polygon_type &verticeM1, polygon_type &verticeM2);

// Get intersected occupancy of the two models for each time interval
std::vector<std::vector<vertice>> getIntersectedOccupancyPedestrian(Pedestrian *pedestrianObj, timeStruct &timeInterval,
                                                                    double t_vmax, mpolygon_t &accOcc,
                                                                    mpolygon_t &velOcc);

// Find the closest point on Lanelet boundary
VehicularLanelet *getClosestLaneletPedestrian(const std::vector<VehicularLanelet *> &lanelets,
                                              const std::vector<VehicularLanelet *> &inLanelet, vertice pos);
#endif
