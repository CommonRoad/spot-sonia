/*
 * functions on lanelets
 */

#ifndef HEADER_LANELET_OPERATIONS
#define HEADER_LANELET_OPERATIONS

#include "VehicularLanelet.h"
#include "pedestrianLanelet.h"
#include <map>

class Obstacle;

// find the lanelets which have no predecessor
std::vector<VehicularLanelet *> noPredecessorLanelets(const std::vector<std::shared_ptr<VehicularLanelet>> &lanelets);

// returns all successor lanelets of a Lanelet
std::vector<VehicularLanelet *> findAllSuccessorLanelets(VehicularLanelet *lanelets);

std::vector<VehicularLanelet *> findInLaneletByShapeAndDelete(std::vector<VehicularLanelet *> &lanelets,
                                                              const polygon_type &polygonShape);

// algorithms for Lanelet smoothing
std::vector<vertice> resample_polyline(const std::vector<vertice> &polyline, size_t step = 2);
std::vector<vertice> chaikins_corner_cutting(const std::vector<vertice> &polyline);

// union of all lanelets
mpolygon_t unify_lanelets(const std::vector<VehicularLanelet *> &lanelets);

#endif
