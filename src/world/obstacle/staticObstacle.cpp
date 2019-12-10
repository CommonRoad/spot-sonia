#include "staticObstacle.h"
#include "../../geometry/geometricOperations.h"
#include "../../geometry/rectangle.h"
#include "../../prediction/occupancyCalculation.h"
#include <math.h>

void staticObstacle::computeOccupancyCore(std::vector<vehicularLanelet *> &lanelets, std::vector<lane *> &lanes,
                                          timeStruct &timeInterval, obstacle *egoVehicle, mpolygon_t &unionLanelets,
                                          const std::vector<obstacle *> &obstacles) {
    // ToDo: decide if required and then revise
    if (0) { // temporarily removed for increased runtime
        size_t timeLength = round((timeInterval.ending - timeInterval.startingTime) / timeInterval.timeStep);
        std::vector<std::vector<vertice>> verticesM1;

        std::vector<vertice> p;
        std::vector<vertice> q;
        std::vector<std::vector<vertice>> occM1;
        // compute the occupancy for static and dynamic objects
        // std::cout << this->getShape() << std::endl;
        polygon_type polygon;
        if (dynamic_cast<rectangle *>(this->getShape())) {
            rectangle *rect = dynamic_cast<rectangle *>(this->getShape());
            vertice q1;

            q1.x = 0;
            q1.y = 0;
            q.push_back(q1);
            // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
            p = addObjectDimensions(std::vector<vertice>{q}, rect->getLength(), rect->getWidth());
            /*
         * rotate and translate the vertices of the occupancy set in local
         * coordinates to the object's reference position and rotation
             */
            vertice position;
            position.x = this->getXpos();
            position.y = this->getYpos();
            verticesM1.push_back(rotateAndTranslateVertices(p, position, this->getOrientation()));
            for (size_t i = 0; i < verticesM1.front().size(); i++) {
                boost::geometry::append(polygon, point_type{verticesM1.front()[i].x, verticesM1.front()[i].y});
            }
            if (verticesM1.front().size() > 0) {
                boost::geometry::append(polygon, point_type{verticesM1.front()[0].x, verticesM1.front()[0].y});
            }
        }

        // initialize occupancy matrix
        std::vector<std::vector<occTypes>> occMatrix(timeLength);

        for (size_t k = 0; k < timeLength; k++) {
            occMatrix[k].resize(1);
            for (size_t j = 0; j < this->getInLane().size(); j++) {
                occMatrix[k][0].forLane.push_back(this->getInLane()[j]);
            }
            occMatrix[k][0].timeInterval.startingTime = timeInterval.startingTime + k * timeInterval.timeStep;
            occMatrix[k][0].timeInterval.timeStep = timeInterval.timeStep;
            occMatrix[k][0].timeInterval.ending = timeInterval.startingTime + (k + 1) * timeInterval.timeStep;
            occMatrix[k][0].vertices.push_back(polygon);
            occMatrix[k][0].minVelo = 0.0;
            occMatrix[k][0].maxVelo = 0.0;
        }

        this->setOccupancyMatrix(occMatrix);
    }
}

bool staticObstacle::possibleIntersection(polygon_type *egoM1Polygon, timeStruct &timeInterval) {
    std::vector<vertice> p;
    std::vector<vertice> q;

    polygon_type polygon;
    if (dynamic_cast<rectangle *>(this->getShape())) {
        rectangle *rect = dynamic_cast<rectangle *>(this->getShape());
        vertice q1;

        vertice position;
        position.x = this->getXpos();
        position.y = this->getYpos();

        q1.x = 0;
        q1.y = 0;
        q.push_back(q1);
        // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
        p = addObjectDimensions(std::vector<vertice>{q}, rect->getLength(), rect->getWidth());

        q = rotateAndTranslateVertices(p, position, this->getOrientation());

        for (size_t i = 0; i < q.size(); i++) {
            boost::geometry::append(polygon, point_type{q[i].x, q[i].y});
        }
        if (!q.empty()) {
            boost::geometry::append(polygon, point_type{q[0].x, q[0].y});
        }
    }

    boost::geometry::correct(polygon);

    // omit obstacle if there is no possible interection
    if (boost::geometry::intersects(polygon, *egoM1Polygon)) {
        return true;
    }
    return false;
}

// Todo check how to implement this function for staticObstacles --> Just empty function?
void staticObstacle::manageConstraints() { std::cout << "Empty object has no constraints" << std::endl; }