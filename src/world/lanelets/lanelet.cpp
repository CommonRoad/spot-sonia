#include "lanelet.h"
//#include <limits>
#include <boost/math/tools/precision.hpp>

/*struct adjacent {
                lanelet* adj;
                std::string dir;
        }; */

lanelet::lanelet() { id = 0; }

lanelet::~lanelet() {}

void lanelet::setId(const size_t num) { id = num; }

void lanelet::setLeftBorder(const std::vector<vertice> &leftBorderVertices) { leftBorder = leftBorderVertices; }

void lanelet::setRightBorder(const std::vector<vertice> &rightBorderVertices) { rightBorder = rightBorderVertices; }

void lanelet::setCenterVertices(const std::vector<vertice> &center) { centerVertices = center; }

// Newly added functions which potentiall make setLeftBorder,... obsolete
// Move the information instead of a copy
void lanelet::moveLeftBorder(std::vector<vertice> &&leftBorderVertices) { leftBorder = std::move(leftBorderVertices); }

void lanelet::moveRightBorder(std::vector<vertice> &&rightBorderVertices) {
    rightBorder = std::move(rightBorderVertices);
}

void lanelet::moveCenterVertices(std::vector<vertice> &&center) { centerVertices = std::move(center); }

void lanelet::addLeftVertice(const vertice left) { leftBorder.push_back(left); }

void lanelet::addRightVertice(const vertice right) { rightBorder.push_back(right); }

void lanelet::addCenterVertice(const vertice center) { centerVertices.push_back(center); }

void lanelet::createCenterVertices() {
    // initialise
    size_t numVertices = leftBorder.size();

    for (size_t i = 0; i < numVertices; i++) {
        /*
         * calculate a center vertex as the arithmetic mean between the opposite
         * vertex on the left and right border
         * (calculate x and y values seperately in order to minimize error)
         */
        vertice newVertice;
        newVertice.x = 0.5 * (leftBorder[i].x + rightBorder[i].x);
        newVertice.y = 0.5 * (leftBorder[i].y + rightBorder[i].y);
        addCenterVertice(newVertice);
    }
}

size_t lanelet::getId() const { return id; }

std::vector<vertice> lanelet::getLeftBorder() const { return leftBorder; }

std::vector<vertice> lanelet::getRightBorder() const { return rightBorder; }

std::vector<vertice> lanelet::getCenter() const { return centerVertices; }

const std::vector<vertice> &lanelet::getCenterVertices() const { return centerVertices; }

box lanelet::getBoundingBox() const { return boundingBox; }

const polygon_type &lanelet::getOuterPolygon() const { return outerPolygon; }

void lanelet::constructOuterPolygon() {
    if (!leftBorder.empty()) {
        int i;
        int idx = 0;
        polygon_type poly;
        poly.outer().resize(leftBorder.size() + rightBorder.size() + 1);
        for (i = 0; i < (int)leftBorder.size(); i++) {
            poly.outer()[idx] = point_type{leftBorder[i].x, leftBorder[i].y};
            idx++;
        }
        for (i = rightBorder.size() - 1; i >= 0; i--) {
            poly.outer()[idx] = point_type{rightBorder[i].x, rightBorder[i].y};
            idx++;
        }

        poly.outer().back() = point_type{leftBorder[0].x, leftBorder[0].y};
        polygon_type polyTemp;                           // to hold new geometry
        boost::geometry::simplify(poly, polyTemp, 0.01); // very small epsilon value(vertices);
        boost::geometry::unique(polyTemp);
        boost::geometry::correct(polyTemp);
        outerPolygon = polyTemp; // Assign polyTemp to class member
        // todo why not directly use outerPolygon?

        boost::geometry::envelope(polyTemp, boundingBox); // set bounding box
    }
}
