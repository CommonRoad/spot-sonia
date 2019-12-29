#include "track.h"
#include "../../auxiliaryDefs/config.h"
#include <optional>

namespace bg = boost::geometry;

void track::setId(const size_t num) { id = num; }

size_t track::getId() const { return id; }

const polygon_type &track::getOuterPolygon() const { return outerPolygon; }

box track::getBoundingBox() const { return boundingBox; }

void track::constructOuterPolygon() {

    const std::vector<vertice> &leftBorderTemp = this->getLeftBorderVertices();
    const std::vector<vertice> &rightBorderTemp = this->getRightBorderVertices();

    if (!leftBorderTemp.empty()) {

        ssize_t i, idx = 0;
        // int idx = 0;
        polygon_type polygon;
        polygon.outer().resize(leftBorderTemp.size() + rightBorderTemp.size() + 1);

        for (i = 0; i < leftBorderTemp.size(); i++) {
            polygon.outer()[idx] = point_type{leftBorderTemp[i].x, leftBorderTemp[i].y};
            idx++;
        }
        for (i = rightBorderTemp.size() - 1; i >= 0; i--) {
            polygon.outer()[idx] = point_type{rightBorderTemp[i].x, rightBorderTemp[i].y};
            idx++;
        }
        polygon.outer().back() = point_type{leftBorderTemp[0].x, leftBorderTemp[0].y};

        bg::simplify(polygon, outerPolygon, 0.01);
        bg::unique(outerPolygon);
        bg::correct(outerPolygon);

        bg::envelope(outerPolygon, boundingBox); // set bounding box
    }
}
std::optional<double> orientationToTrack(double obstacleOrientation, double laneletOrientation, double orientationError,
                                         std::pair<double, double> &validTrackOrientations) {
    double sameTrackOrientation = validTrackOrientations.first;
    double oppositeTrackOrientation = validTrackOrientations.second;
    double orientationDiff = M_PI - std::abs(std::abs(obstacleOrientation - laneletOrientation) - M_PI);
    // if (M_PI - std::abs(std::abs(obstacleOrientation - laneletOrientation) - M_PI) <
    if (orientationDiff < sameTrackOrientation + orientationError) {
        // return SAME_IN_TRACK;
        return orientationDiff;
    } else if (orientationDiff > oppositeTrackOrientation + orientationError) {
        // TODO: create test for this else branch
        return orientationDiff * (-1);
        // return OPPOSITE_IN_TRACK;
    }
    return {};
}
