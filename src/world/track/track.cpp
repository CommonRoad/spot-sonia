#include "track.h"
#include <iterator>

namespace bg = boost::geometry;

void track::setId(const size_t num) { id = num; }

size_t track::getId() const { return id; }

const polygon_type &track::getOuterPolygon() const { return outerPolygon; }

box track::getBoundingBox() const { return boundingBox; }

void track::constructOuterPolygon() {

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
		for (auto it = rightBorderTemp.rbegin(); it != rightBorderTemp.rend(); ++it) {
			polygon.outer()[idx] = point_type{(*it).x, (*it).y};
			idx++;
		}
		polygon.outer().back() = point_type{leftBorderTemp[0].x, leftBorderTemp[0].y};

		bg::simplify(polygon, outerPolygon, 0.01);
		bg::unique(outerPolygon);
		bg::correct(outerPolygon);

		bg::envelope(outerPolygon, boundingBox); // set bounding box
	}
}
