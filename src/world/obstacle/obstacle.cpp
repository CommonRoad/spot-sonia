#include "obstacle.h"
#include "../lane/lane_operations.h"
#include "../lanelets/lanelet_operations.h"
#include "../../geometry/geometricOperations.h"
#include <cmath>

#include <chrono>

#ifndef M_PI
#define M_PI    3.14159265358979323846f
#endif

obstacle::obstacle() {
	orientation_error = 0.0;
	occType = 0;
	timeStamp = 0;
	occupancyMatrix = std::vector<std::vector<occTypes> > { };
	inLane = std::vector<lane*>{};
	geoShape = 0;
	xPosition = 0.0;
	yPosition = 0.0;
	newObst = false;
}

obstacle::~obstacle() {
	//Changed to unique_pointer
    /*if (geoShape != 0) {
		delete geoShape;
		geoShape = 0;
	}*/
}


// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Update this obstacle's properties according to an update map.
///
///     This will go through the keys in the given update map and update the corresponding obstacle property
///     with the corresponding update map value. If the obstacle does not support an update for a given update map key,
///     this function returns the error code 2.
///
///     This function should probably not be overridden.
///
///     List of updatable properties by type:
///
///     **vehicle**:
///
///        - v_s
///        - v_max
///        - a_max
///        - a_max_long
///        - a_min_long
///        - constraint3
///        - constraint5
///        - compute_occ_m1
///        - compute_occ_m2
///        - compute_occ_m3
///        - speedingFactor
///        - onlyInLane
///        - wheelbase
///        - alphaMax
///
///    **pedestrian**:
///
///        - num_vert
///        - computeOccDynamicBased
///        - computeOccRuleBased
///        - bstop
///        - bcross
///        - bslack
///        - bprio
///        - a_max
///        - a_stop
///        - v_max
///        - dperp
///        - compute_bSlack
///        - compute_bStop
///        - compute_bPerp
///        - notOnRoad
///        - alpha_perp
///        - prev_maxVelo
///        - firstOccurence
///
/// \param[in] UpdateMap = Map where keys denote a property to be updated and value the according values to set.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t obstacle::updateProperties(const std::map<std::string, std::variant<bool, float>> &UpdateMap)
{
    for (auto const &[key, val] : UpdateMap)
    {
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
/// \param[in] name = Name of the property to be updated.
/// \param[in] value = variant<bool, float> of the value that the property should be set to. Should contain a value
///                    that matches the field type.
/// \returns Number that indicates if run was successful
///          0 = success
///          2 = property not found
uint8_t obstacle::updateProperty(const std::string &name, const std::variant<bool, float> &value)
{
    std::cout << "Obstacle " << std::to_string(obstacle::id) << " does not support updating property \"" << name
              << "\"" << std::endl;
    return 2; // Obstacle property not found
}

void obstacle::setNewObst(const bool val)
{
	newObst = val;
}

bool obstacle::getNewObst() const
{
	return newObst;
}

void obstacle::setId(const size_t& num) {
	id = num;
}

void obstacle::setPosition(const double& x, const double& y) {
	xPosition = x;
	yPosition = y;
}

void obstacle::setOrientation(const double& value) {
	orientation = wrapToPi(value);
}

void obstacle::setOrientationError(const double& value) {
	orientation_error = value;
}

void obstacle::addInLane(lane* l) {
	inLane.emplace_back(l);
}

void obstacle::addInLanelet(vehicularLanelet* l) {
	inLanelets.emplace_back(l);
}

void obstacle::updateInLane(std::vector<lane*>& lanes) {
	inLane.clear();
	std::vector<lane*> lanesAtObjPosition;
	lanesAtObjPosition = findLaneByPosition(lanes, this->getXpos(),
			this->getYpos());
	vertice temp;
	temp.x = this->getXpos();
	temp.y = this->getYpos();
	std::vector<double> laneOrientation(lanesAtObjPosition.size());
	size_t i;

	/*
	 * assume that a traffic participant is only in a lane, if its
	 * orientation differs less than +- pi/5 from the lane orientation
	 */
	for (i = 0; i < lanesAtObjPosition.size(); i++) {
		laneOrientation[i] = calcAngleOfVerticesAtPosition(
				lanesAtObjPosition[i]->getCenterVertices(), temp);

		if (M_PI
				- std::abs(
						std::abs(
								this->getOrientation()
										- laneOrientation[i]) - M_PI)
				< M_PI / 5) {
			this->addInLane(lanesAtObjPosition[i]);
		}
	}

	// consider lanes with opposite direction, if there is no lane with appropriate orientation
	if (this->getInLane().size() == 0) {
		for (i = 0; i < lanesAtObjPosition.size(); i++) {
			if (M_PI
					- std::abs(
							std::abs(
									this->getOrientation()
											- laneOrientation[i]) - M_PI)
					> 4 * M_PI / 5) {
				this->addInLane(lanesAtObjPosition[i]);
			}
		}
	}
}

void obstacle::updateInLanelets(std::vector<vehicularLanelet*>& lanelets) {
	inLanelets.clear();
	std::vector<vehicularLanelet*> laneletsAtObjPosition;
	laneletsAtObjPosition = findLaneletByPosition(lanelets, this->getXpos(),
			this->getYpos());
	vertice temp;
	temp.x = this->getXpos();
	temp.y = this->getYpos();
	std::vector<double> laneletsOrientation(laneletsAtObjPosition.size());
	size_t i;

	/*
	 * assume that a traffic participant is only in a lanelet, if its
	 * orientation differs less than +- pi/5 from the lanelet orientation
	 */
	for (i = 0; i < laneletsAtObjPosition.size(); i++) {
		laneletsOrientation[i] = calcAngleOfVerticesAtPosition(
				laneletsAtObjPosition[i]->getCenter(), temp);

		if (M_PI
				- std::abs(
						std::abs(
								this->getOrientation()
										- laneletsOrientation[i]) - M_PI)
				< M_PI / 5) {
			this->addInLanelet(laneletsAtObjPosition[i]);
		}
	}

	// consider lanelets with opposite direction, if there is no lane with appropriate orientation
	if (this->getInLanelets().size() == 0) {
		for (i = 0; i < laneletsAtObjPosition.size(); i++) {
			if (M_PI
					- std::abs(
							std::abs(
									this->getOrientation()
											- laneletsOrientation[i]) - M_PI)
					> 4 * M_PI / 5) {
				this->addInLanelet(laneletsAtObjPosition[i]);
			}
		}
	}
}

void obstacle::setOccType(const size_t type) {
	occType = type;
}

void obstacle::setShape(std::unique_ptr<shape> gShape) {
	geoShape = std::move(gShape);
}

void obstacle::setTimeStamp(const double stamp) {
	timeStamp = stamp;
}

void obstacle::setClassProb(const double prob) {
	classProb = prob;
}

void obstacle::setClassType(const classType t) {
	type = t;
}

size_t obstacle::getOccType() const {
	return occType;
}

size_t obstacle::getId() const {
	return id;
}

double obstacle::getXpos() const {
	return xPosition;
}

double obstacle::getYpos() const {
	return yPosition;
}

double obstacle::getOrientation() const {
	return orientation;
}

double obstacle::getOrientationError() const {
	return orientation_error;
}

double obstacle::getTimeStamp() const {
	return timeStamp;
}

std::vector<lane*> obstacle::getInLane() const {
	return inLane;
}

std::vector<vehicularLanelet*> obstacle::getInLanelets() const {
	return inLanelets;
}

shape* obstacle::getShape() const {
	return geoShape.get();
}

std::vector<trajLane> obstacle::getTrajectory() const {
	return std::vector<trajLane> { };
}

double obstacle::getClassProb() const {
	return classProb;
}

classType obstacle::getClassType() const {
	return type;
}

const std::vector<std::vector<occTypes> >& obstacle::getOccupancyMatrix() const {
	return occupancyMatrix;
}

const std::vector<std::vector<occTypes> >* obstacle::getOccupancyMatrixPtr() {
	return &occupancyMatrix;
}

void obstacle::setOccupancyMatrix(
		const std::vector<std::vector<occTypes> >& occMatrix) {
	occupancyMatrix = occMatrix;
}

void obstacle::setOccupancyMatrix(
		const std::vector<std::vector<occTypes> >&& occMatrix) {
	occupancyMatrix = occMatrix;
}

// virtual methods
void obstacle::computeOccupancyCore(std::vector<vehicularLanelet*>& lanelets,
		std::vector<lane*>& lanes, timeStruct& timeInterval,
		obstacle* egoVehicle, mpolygon_t& unionLanelets){

}

bool obstacle::possibleIntersection(polygon_type* egoM1Polygon,
		timeStruct& timeInterval) {
	return true;
}

void obstacle::manageConstraints() {

}

