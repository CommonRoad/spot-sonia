#include "track.h"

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

bool track::checkIntersection(std::variant<polygon_type, point_type> &intersectingObject,
									size_t intersection_flag) const {
	switch (intersection_flag) {
	case POINT_CONTAINED: {
		polygon_type polygonPos;
		bg::append(polygonPos, std::get<point_type>(intersectingObject));
		return bg::intersects(polygonPos, this->getOuterPolygon());
		break;
	}
	case PARTIALLY_CONTAINED: {

		return bg::intersects(std::get<polygon_type>(intersectingObject), this->getOuterPolygon());
		break;
	}
	case COMPLETELY_CONTAINED: {
		return bg::within(this->getOuterPolygon(), std::get<polygon_type>(intersectingObject));
		break;
	}
	default:
		return false;
	}
}
