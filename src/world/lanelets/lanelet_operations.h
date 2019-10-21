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

// algorithms for finding lanelets by center position s = [x,y]
std::vector<vehicularLanelet *> findLaneletByPosition(std::vector<vehicularLanelet *> &lanelets, double xPos,
                                                      double yPos);
std::vector<pedestrianLanelet *> findLaneletByPosition(std::vector<pedestrianLanelet> *lanelets, double xPos,
                                                       double yPos);
std::vector<vehicularLanelet *> findLaneletByPosition(std::vector<vehicularLanelet *> *lanelets, double xPos,
                                                      double yPos);

// algorithms for finding lanelets by shape

std::vector<vehicularLanelet *> findIntersectionLanelets(std::vector<vehicularLanelet *> *lanelets, obstacle *obj,
                                                         polygon_type *polygonShape);

// finds if an obstacle intersects with lanelets
bool findInLaneletByShape(std::vector<vehicularLanelet *> *lanelets, std::vector<vehicularLanelet *> *inLanelet,
                          obstacle *obj, bool *inRoadNetwork, polygon_type *polygonShape);
std::vector<vehicularLanelet *> findInLaneletByShape(std::vector<vehicularLanelet *> &lanelets,
                                                     polygon_type *polygonShape);

// algorithm for dinding lanelet by id of the lanelet
vehicularLanelet *findLaneletById(std::vector<vehicularLanelet> *lanelets, size_t id);

// algorithms for lanelet smoothing
std::vector<vertice> resample_polyline(std::vector<vertice> polyline, size_t step = 2);
std::vector<vertice> chaikins_corner_cutting(std::vector<vertice> polyline);

// union of all lanelets
mpolygon_t unify_lanelets(std::vector<vehicularLanelet *> &lanelets);

#endif
