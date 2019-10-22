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
/**
 * @brief      Find lanelets
 *
 * @details    detailed description
 *
 * @param      param
 *
 * @return     return type
 */
std::vector<vehicularLanelet *> findInLaneletByShapeAndDelete(std::vector<vehicularLanelet *> *lanelets,
                                                              polygon_type *polygonShape);

/**
 * @brief      Find lanelets where the obstacle has approximately the same or 180 degrees moved orientation as the
 lanelet.
 *
 * @details    This function assumes the obstacle intersects the lanelets in the lanelets vector.
                   The orientation of the obstacle is calculated, as is the orientation of the lanelets in the lanelets
 vector. Comparing these orientation with some margin it is determined if the obstacle is in some lanelets with the same
 orientation or is in some lanelets where the orientation differs by around 180°, i.e. the obstacle moving in the wrong
 direction (might happen e.g. at overtaking). The
 *
 * @param      lanelets The lanelets where the obstacle might be in.
 *
 * @param      inLanelet The vector which contains the lanelets where the obstacle is in.
 *
 * @param      obj The obstacle for which to determine corresponding lanelets it is in.
 *
 * @return     return type
 */
bool findLaneletsCorrespondingToObstacle(std::vector<vehicularLanelet *> *lanelets,
                                         std::vector<vehicularLanelet *> *inLanelet, obstacle *obj);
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
