#include "laneLaneletsInterface.h"

namespace bg = boost::geometry;

void laneLaneletsInterface::setId(const size_t num) { id = num; }

size_t laneLaneletsInterface::getId() const { return id; }

const polygon_type &laneLaneletsInterface::getOuterPolygon() const { return outerPolygon; }

box laneLaneletsInterface::getBoundingBox() const { return boundingBox; }

void laneLaneletsInterface::constructOuterPolygon() {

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
		// outerPolygon = polygon;

		bg::envelope(outerPolygon, boundingBox); // set bounding box
	}
}
