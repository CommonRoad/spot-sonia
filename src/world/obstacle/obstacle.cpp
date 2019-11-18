#include "obstacle.h"
#include "../../geometry/geometricOperations.h"
#include "../../geometry/rectangle.h"
#include "../lane/lane_operations.h"
#include "../lanelets/lanelet_operations.h"
#include <cmath>

#include <chrono>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

obstacle::obstacle() {
    orientation_error = 0.0;
    occType = 0;
    timeStamp = 0;
    occupancyMatrix = std::vector<std::vector<occTypes>>{};
    inLane = std::vector<lane *>{};
    geoShape = nullptr;
    xPosition = 0.0;
    yPosition = 0.0;
    newObst = false;
}

obstacle::~obstacle() {
    // Changed to unique_pointer
    /*if (geoShape != 0) {
                delete geoShape;
                geoShape = 0;
        }*/
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update this obstacle's properties according to an update map.
///
///     This will go through the keys in the given update map and update the corresponding obstacle property
///     with the corresponding update map value by calling updateProperty().
///
///     Each Obstacle subclass supports different properties:
///         - vehicle::updateProperty()
///         - pedestrian::updateProperty()
///         - obstacle::updateProperty()
///
///     This function should probably not be overridden.
///
///     See Scenario::updateProperties() for more information.
///
/// \param[in] UpdateMap Map where keys denote a property to be updated and value the according values to set.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t obstacle::updateProperties(const std::map<std::string, std::variant<bool, float>> &UpdateMap) {
    for (auto const &[key, val] : UpdateMap) {
        uint8_t res = updateProperty(key, val);
        if (res) {
            return res;
        }
    }
    return 0; // Everything bueno
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update a specific property of this obstacle.
///
///     Classes inheriting from obstacle can implement their own version of `updateProperty` and add their custom
///     supported update operations. **Always call <parent>::updateProperty last if no corresponding update property
///     was found in the child classes function.**
///
///     See Scenario::updateProperties() for more information.
///
/// \param[in] name = Name of the property to be updated. The supported properties are:
///        - NULL
/// \param[in] value = variant<bool, float> of the value that the property should be set to. Should contain a value
///                    that matches the field type.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t obstacle::updateProperty(const std::string &name, const std::variant<bool, float> &value) {
    std::cout << "Obstacle " << std::to_string(obstacle::id) << " does not support updating property \"" << name << "\""
              << std::endl;
    return 2; // Obstacle property not found
}

void obstacle::setNewObst(const bool val) { newObst = val; }

bool obstacle::getNewObst() const { return newObst; }

void obstacle::setId(const size_t &num) { id = num; }

void obstacle::setPosition(const double &x, const double &y) {
    xPosition = x;
    yPosition = y;
}

void obstacle::setOrientation(const double &value) { orientation = wrapToPi(value); }

void obstacle::setOrientationError(const double &value) { orientation_error = value; }

void obstacle::addInLane(lane *l) { inLane.emplace_back(l); }

void obstacle::addInLanelet(vehicularLanelet *l) { inLanelets.emplace_back(l); }

void obstacle::updateInLane(std::vector<lane *> &lanes) {
    // std::vector<lane *> tracksAtObjPosition = this->tracksAtObjPosition(lanes);
    inLane = this->getInTracks(lanes);
}

void obstacle::updateInLanelets(std::vector<vehicularLanelet *> &lanelets) {
    // std::vector<vehicularLanelet *> laneletsAtObjPosition = this->tracksAtObjPosition(lanelets);
    // inLanelets = this->getInTracksFromTracksAtObjPosition(laneletsAtObjPosition);
    inLanelets = this->getInTracks(lanelets);
}

void obstacle::setOccType(const size_t type) { occType = type; }

void obstacle::setShape(std::unique_ptr<shape> gShape) { geoShape = std::move(gShape); }

void obstacle::setTimeStamp(const double stamp) { timeStamp = stamp; }

void obstacle::setClassProb(const double prob) { classProb = prob; }

void obstacle::setClassType(const classType t) { type = t; }

void obstacle::useShapeAsRef(const bool val) { useShape = val; }

size_t obstacle::getOccType() const { return occType; }

size_t obstacle::getId() const { return id; }

double obstacle::getXpos() const { return xPosition; }

double obstacle::getYpos() const { return yPosition; }

double obstacle::getOrientation() const { return orientation; }

double obstacle::getOrientationError() const { return orientation_error; }

double obstacle::getTimeStamp() const { return timeStamp; }

std::vector<lane *> obstacle::getInLane() const { return inLane; }

std::vector<vehicularLanelet *> obstacle::getInLanelets() const { return inLanelets; }

shape *obstacle::getShape() const { return geoShape.get(); }

std::vector<trajLane> obstacle::getTrajectory() const { return std::vector<trajLane>{}; }

double obstacle::getClassProb() const { return classProb; }

classType obstacle::getClassType() const { return type; }

const bool obstacle::getUseShape() const { return useShape; }

const std::vector<std::vector<occTypes>> &obstacle::getOccupancyMatrix() const { return occupancyMatrix; }

const std::vector<std::vector<occTypes>> *obstacle::getOccupancyMatrixPtr() { return &occupancyMatrix; }

void obstacle::setOccupancyMatrix(const std::vector<std::vector<occTypes>> &occMatrix) { occupancyMatrix = occMatrix; }

void obstacle::setOccupancyMatrix(const std::vector<std::vector<occTypes>> &&occMatrix) { occupancyMatrix = occMatrix; }
polygon_type obstacle::getOccupancyPolygonShape() {

    std::vector<vertice> boundingRectangleVertices;
    polygon_type polygonShape;
    // size_t i;
    rectangle *rect = dynamic_cast<rectangle *>(this->getShape());

    // p are vertices of the bounding rectangle
    // vertices p represent the occupancy with vehicle dimensions (Theorem 1)
    boundingRectangleVertices =
        addObjectDimensions(std::vector<vertice>{vertice{0.0, 0.0}}, rect->getLength(), rect->getWidth());

    /*
     * rotate and translate the vertices of the occupancy set in local
     * coordinates to the object's reference position and rotation
     */
    std::vector<vertice> adjustedBoundingRectangleVertices = rotateAndTranslateVertices(
        boundingRectangleVertices, vertice{this->getXpos(), this->getYpos()}, this->getOrientation());

    polygonShape.outer().resize(adjustedBoundingRectangleVertices.size() + 1);

    // make polygonshape from previously created vertices
    for (size_t i = 0; i < adjustedBoundingRectangleVertices.size(); i++) {
        polygonShape.outer()[i] =
            point_type{adjustedBoundingRectangleVertices[i].x, adjustedBoundingRectangleVertices[i].y};
    }

    // add first point once again at the end
    if (adjustedBoundingRectangleVertices.size() > 0) {
        polygonShape.outer().back() =
            point_type{adjustedBoundingRectangleVertices[0].x, adjustedBoundingRectangleVertices[0].y};
    }

    return polygonShape;
}
>>>>>>> 1819e75... Restore state from before merge request
