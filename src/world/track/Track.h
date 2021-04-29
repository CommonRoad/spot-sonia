/*
 * Interface class for methods shared by Lane and lanelets.
 * Here Track refers to an object which can either be a Lane or a Lanelet.
 * This class ensures that the mehtods needed for the template functions exist in Lane and Lanelet.
 * This class can further model the similarities between lanes and lanelets, maybe using the composite pattern.
 */
#pragma once

#include "../../auxiliaryDefs/Structs.h"
#include <algorithm>

const size_t PARTIALLY_CONTAINED = 1;
const size_t COMPLETELY_CONTAINED = 2;

class Track {

  public:
    virtual ~Track() {}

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
    const box &getBoundingBox() const;
    virtual const polygon_type &getOuterPolygon() const;
    virtual const std::vector<vertice> &getCenterVertices() const = 0;
    virtual const std::vector<vertice> &getLeftBorderVertices() const = 0;
    virtual const std::vector<vertice> &getRightBorderVertices() const = 0;

    void constructOuterPolygon(); // construct outer Shape from borders

    bool checkIntersection(const polygon_type &intersecting, size_t intersection_flag) const;
    bool checkIntersection(const point_type &point) const;

  protected:
    size_t id;
    polygon_type outerPolygon; // outer Shape of the lanelets as Boost polyon
    box boundingBox;           // Boost bounding box of the Lanelet
    std::vector<vertice> centerVertices;

    template <typename T> inline bool applyIntersectionTesting(const T &intersecting) const;
};
/**
 * @brief      Determine whether an Obstacle is in a Lanelet using its orientation.
 *
 * @param[in]  obstacleOrientation Orientation in rad of Obstacle.
 *
 * @param[in]  trackOrientation Orientation in rad of Track.
 *
 * @param[in]  orientationError Orientation error that is added on possible orientation difference.
 *
 * @param[in]  validTrackOrientations A pair of (sameTrackOrientation, oppositeTrackOrientation), that defines the
 * intervals [0, sameTrackOrientation] and [oppositeTrackOrientation, M_PI] that define which orientation difference is
 * valid.
 *
 * @return     Either not in Lanelet (nothing), in Lanelet but opposite direction (negative orientation difference
 * value) or in Lanelet with same direction (positive orientation difference value).
 */
std::optional<double> orientationToTrack(double obstacleOrientation, double trackOrientation, double orientationError,
                                         const std::pair<double, double> &validTrackOrientations);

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
std::vector<_T_ptr> findTracksByShape(const std::vector<_T_ptr> &tracks, const polygon_type &polygonShape){

    std::vector<_T_ptr> inTrack;

#pragma omp parallel for schedule(guided)
    for (size_t i = 0; i < tracks.size(); i++) {

        if (tracks[i]->checkIntersection(polygonShape, PARTIALLY_CONTAINED)) {
#pragma omp critical
            inTrack.push_back(tracks[i]);
        }
    }

    return inTrack;
}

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
std::vector<_T_ptr> findTracksByPosition(const std::vector<_T_ptr> &tracks, double xPos, double yPos){

    std::vector<_T_ptr> cuttedTracks;
    polygon_type polygonPos;
    boost::geometry::append(polygonPos, point_type{xPos, yPos});

    return findTracksByShape(tracks, polygonPos);
}

/**
 * @brief      Find a Track by its id and return it.
 *
 * @details    Search through all tracks and return the first Track which matches the id.
 *
 * @param      id Id to be matched.
 *
 * @return     Pointer to Track found.
 */
template <typename _T_ptr> _T_ptr findTrackById(std::vector<_T_ptr> tracks, size_t id){
    auto it = std::find_if(std::begin(tracks), std::end(tracks), [id](auto val) { return val->getId() == id; });
    if (it == std::end(tracks)) {
        return nullptr;
    }
    return *it;
}

#include "track.ipp"
