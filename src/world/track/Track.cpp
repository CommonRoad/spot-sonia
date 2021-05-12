#include "Track.h"
#include "../../auxiliaryDefs/Config.h"
#include <boost/geometry/algorithms/intersects.hpp>
#include <boost/range/adaptor/reversed.hpp>
#include <iterator>
#include <optional>

namespace bg = boost::geometry;

void Track::setId(const size_t num) { id = num; }

size_t Track::getId() const { return id; }

const polygon_type &Track::getOuterPolygon() const { return outerPolygon; }

const box &Track::getBoundingBox() const { return boundingBox; }

void Track::constructOuterPolygon() {
    const std::vector<vertice> &leftBorderTemp = this->getLeftBorderVertices();
    const std::vector<vertice> &rightBorderTemp = this->getRightBorderVertices();

    if (!leftBorderTemp.empty()) {

        size_t idx = 0;
        polygon_type polygon;
        polygon.outer().resize(leftBorderTemp.size() + rightBorderTemp.size() + 1);

        for (auto &it : leftBorderTemp) {
            polygon.outer()[idx] = point_type{it.x, it.y};
            idx++;
        }
        for (auto &it : boost::adaptors::reverse(rightBorderTemp)) {
            polygon.outer()[idx] = point_type{it.x, it.y};
            idx++;
        }
        polygon.outer().back() = point_type{leftBorderTemp[0].x, leftBorderTemp[0].y};

        bg::simplify(polygon, outerPolygon, 0.01);
        bg::unique(outerPolygon);
        bg::correct(outerPolygon);

        bg::envelope(outerPolygon, boundingBox); // set bounding box
    }
}

template <typename T> inline bool Track::applyIntersectionTesting(const T &intersecting) const {
    return bg::intersects(intersecting, this->getBoundingBox()) &&
           bg::intersects(intersecting, this->getOuterPolygon());
}

bool Track::checkIntersection(const polygon_type &intersecting, size_t intersection_flag) const {
    switch (intersection_flag) {
    case PARTIALLY_CONTAINED: {
        return this->applyIntersectionTesting(intersecting);
    }
    case COMPLETELY_CONTAINED: {
        return bg::within(intersecting, this->getOuterPolygon());
    }
    default:
        return false;
    }
}

bool Track::checkIntersection(const point_type &point) const { return this->applyIntersectionTesting(point); }
std::optional<double> orientationToTrack(double obstacleOrientation, double trackOrientation, double orientationError,
                                         const std::pair<double, double> &validTrackOrientations) {
    double sameTrackOrientation = validTrackOrientations.first;
    double oppositeTrackOrientation = validTrackOrientations.second;
    double orientationDiff = M_PI - std::abs(std::abs(obstacleOrientation - trackOrientation) - M_PI);
    if (orientationDiff < sameTrackOrientation + orientationError) {
        return orientationDiff;
    } else if (orientationDiff > oppositeTrackOrientation + orientationError) {
        // TODO: create test for this else branch
        return orientationDiff * (-1);
    }
    return {};
}
