/*
 * functions on lanelets
 */

#ifndef HEADER_LANELET_OPERATIONS
#define HEADER_LANELET_OPERATIONS

#include "pedestrianLanelet.h"
#include "vehicularLanelet.h"
#include <map>

class obstacle;

// find the lanelets which have no predecessor
std::vector<vehicularLanelet *> noPredecessorLanelets(const std::vector<std::shared_ptr<vehicularLanelet>> &lanelets);

// returns all successor lanelets of a lanelet
std::vector<vehicularLanelet *> findAllSuccessorLanelets(vehicularLanelet *lanelets);

std::vector<vehicularLanelet *> findInLaneletByShapeAndDelete(std::vector<vehicularLanelet *> &lanelets,
                                                              const polygon_type &polygonShape);

// algorithms for lanelet smoothing
std::vector<vertice> resample_polyline(const std::vector<vertice> &polyline, size_t step = 2);
std::vector<vertice> chaikins_corner_cutting(const std::vector<vertice> &polyline);

// union of all lanelets
mpolygon_t unify_lanelets(const std::vector<vehicularLanelet *> &lanelets);

#endif
