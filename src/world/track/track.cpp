#include "track.h"
#include "../../auxiliaryDefs/config.h"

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
uint8_t validOrientationToTrack(double obstacleOrientation, double laneletOrientation, double orientationError,
								std::pair<double, double> validTrackOrientations) {
	double sameTrackOrientation = validTrackOrientations.first;
	double oppositeTrackOrientation = validTrackOrientations.second;
	if (M_PI - std::abs(std::abs(obstacleOrientation - laneletOrientation) - M_PI) <
		sameTrackOrientation + orientationError) {
		return SAME_IN_LANELET;
	} else if ((M_PI - std::abs(std::abs(obstacleOrientation - laneletOrientation) - M_PI) >
				oppositeTrackOrientation + orientationError)) {
		// TODO: create test for this else branch
		return OPPOSITE_IN_LANELET;
	}
	return NOT_IN_LANELET;
}
