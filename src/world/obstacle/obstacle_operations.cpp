#include "obstacle_operations.h"

#include "../../inputs/pugi_xml/pugixml.hpp"
#include "../../geometry/rectangle.h"
#include "../../geometry/geometricOperations.h"
#include "passengerCar.h"
#include "staticObstacle.h"

#ifndef M_PI
#define M_PI    3.14159265358979323846f
#endif

#pragma omp declare reduction(merge_segments: std::vector<p_segment> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))
#pragma omp declare reduction(merge_obstacles : std::vector<obstacle*> : omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))


//Moved function to inputs/XMLRReader
#if 0
std::vector<obstacle*> createObstacleFromXML(std::string xmlFile,
		std::vector<obstacle*>* previousObstacles, parameters* param,
		int timeStamp, bool noInit, std::vector<lane*>& lanes) {

	std::vector<obstacle*> obstacleList;
	pugi::xml_document doc;
	if (!doc.load_file(xmlFile.c_str()))
		throw std::runtime_error("Couldn't load XML-File");
	;

	pugi::xml_node commonRoad = doc.child("commonRoad");
		size_t n = 0;
		for (pugi::xml_node roadElements = commonRoad.first_child();
				roadElements; roadElements = roadElements.next_sibling()) {
			if (!(strcmp(roadElements.name(), "obstacle"))) {
				if (!(strcmp(roadElements.first_child().text().as_string(),
						"dynamic"))
						&& !(strcmp(
								roadElements.first_child().next_sibling().text().as_string(),
								"car"))) {
					vehicle* obst;
					bool timeStampAvailable = false;
					bool inPrevious = false;
					if (noInit) {
						/*
						 for(size_t i = 0; i < previousObstacles->size(); i++)
						 {
						 if((*previousObstacles)[i]->getId() == roadElements.first_attribute().as_int())
						 {
						 obst = dynamic_cast<vehicle*>((*previousObstacles)[i]);
						 previousObstacles->erase(previousObstacles->begin()+i);
						 inPrevious = true;
						 break;
						 }
						 }
						 */
						if (!inPrevious) {
							obst = new vehicle(param->a_max_vehicles,
									param->v_max_vehicles, param->v_s_vehicles,
									param->speedingFactor,
									param->occM1_vehicles,
									param->occM2_vehicles,
									param->occM3_vehicles);
						}
					} else {
						obst = new vehicle(param->a_max_vehicles,
								param->v_max_vehicles, param->v_s_vehicles,
								param->speedingFactor, param->occM1_vehicles,
								param->occM2_vehicles, param->occM3_vehicles);
					}

					obst->setId(roadElements.first_attribute().as_int());
					for (pugi::xml_node child = roadElements.first_child();
							child; child = child.next_sibling()) {
						if (!(strcmp(child.name(), "shape"))) {
							if (!(strcmp(child.first_child().name(),
									"rectangle"))) {
                                std::unique_ptr<shape> rect = std::make_unique<rectangle>(
												child.first_child().child(
														"length").text().as_double(),
												child.first_child().child(
														"width").text().as_double());
								obst->setShape(std::move(rect));
							}
							continue;
						}
						if(timeStamp == 0 && !(strcmp(child.name(), "initialState")))
						{
							pugi::xml_node states = child;
							obst->setTimeStamp(timeStamp / 10.0);
							obst->setOffset(0.0);
							obst->setPosition(states.child("position").child("point").child("x").text().as_double(),states.child("position").child("point").child("y").text().as_double());
							obst->setOrientation(states.child("orientation").child("exact").text().as_double());
							obst->setVelocity(states.child("velocity").child("exact").text().as_double());
							obst->setAcceleration(states.child("acceleration").child("exact").text().as_double());
							timeStampAvailable = true;

						}
						else if (!(strcmp(child.name(), "trajectory"))) {
							for (pugi::xml_node states = child.first_child();
									states; states = states.next_sibling()) {
								if ((int)states.child("time").child("exact").text().as_double()
										== timeStamp) {
									obst->setTimeStamp(timeStamp / 10.0);
									obst->setOffset(0.0);
									obst->setPosition(
											states.child("position").child(
													"point").child("x").text().as_double(),
											states.child("position").child(
													"point").child("y").text().as_double());
									obst->setOrientation(
											states.child("orientation").child(
													"exact").text().as_double());
									obst->setVelocity(
											states.child("velocity").child(
													"exact").text().as_double());
									obst->setAcceleration(
											states.child("acceleration").child(
													"exact").text().as_double());
									timeStampAvailable = true;
									break;
								}
							}

							continue;
						}
					}
					if (timeStampAvailable) {
						obst->updateInLane(lanes);
						obstacleList.push_back(obst);
					} else {
						delete obst;
					}
				} else if (!(strcmp(
						roadElements.first_child().text().as_string(), "static"))) {
					staticObstacle* obst = new staticObstacle;
					obst->setId(roadElements.first_attribute().as_int());
					for (pugi::xml_node child = roadElements.first_child();
							child; child = child.next_sibling()) {
						if (!(strcmp(child.name(), "shape"))) {
							pugi::xml_node var = child.first_child();
							obst->setOrientation(
									var.child("orientation").text().as_double());
							obst->setPosition(
									var.child("center").child("x").text().as_double(),
									var.child("center").child("y").text().as_double());
                            std::unique_ptr<shape> rect = std::make_unique<rectangle>(
									var.child("length").text().as_double(),
									var.child("width").text().as_double());
							obst->setShape(std::move(rect));
						}
					}
					obst->updateInLane(lanes);
					obstacleList.push_back(obst);
				}
				n++; // counter for previous obstacles
			}
		}
		if (noInit) {
			while (!(previousObstacles->empty())) {
				obstacle* temp = previousObstacles->back();
				previousObstacles->pop_back();
				if (temp != 0) {
					delete temp;
					temp = 0;
				}
			}
			previousObstacles->clear();
		}

	return obstacleList;
}
#endif

obstacle* getObstacleByIdAndRemove(std::vector<obstacle*>* obstacleList,
		size_t id) {
	obstacle* temp = 0;
	for (size_t i = 0; i < (*obstacleList).size(); i++) {
		if ((*obstacleList)[i]->getId() == id) {
			temp = (*obstacleList)[i];
			(*obstacleList)[i] = 0;
			break;
		}
	}
	return temp;
}

obstacle* getObstacleById(std::vector<obstacle*>* obstacleList, size_t id) {
	obstacle* temp = 0;
	for (size_t i = 0; i < (*obstacleList).size(); i++) {
		if ((*obstacleList)[i]->getId() == id) {
			temp = (*obstacleList)[i];
			break;
		}
	}
	return temp;
}

bool obstacleInPreviousObstacles(std::vector<obstacle*>* obstacleList,
		size_t id) {
	bool temp = false;
	for (size_t i = 0; i < (*obstacleList).size(); i++) {
		if ((*obstacleList)[i]->getId() == id) {
			temp = true;
			break;
		}
	}
	return temp;
}

std::vector<obstacle*> addPhantomObstacles(
		std::vector<vehicularLanelet>* lanelets, vertice pos, double orientation,
		parameters* param, polygon_type* egoM1) {

	std::vector<obstacle*> phantomObstacles;
	std::vector<p_segment> phantomSegments;


	std::vector<vertice> sensor_rectangle = {vertice{(double)-param->sensorRange_longitudinal, (double)param->sensorRange_lateral},
			vertice{(double)param->sensorRange_longitudinal, (double)param->sensorRange_lateral},
			vertice{(double)param->sensorRange_longitudinal, (double)-param->sensorRange_lateral},
			vertice{(double)-param->sensorRange_longitudinal, (double)-param->sensorRange_lateral}};


	/*
	 * rotate and translate the vertices of the occupancy set in local
	 * coordinates to the object's reference position and rotatio
	 */
	sensor_rectangle = rotateAndTranslateVertices(sensor_rectangle, pos, orientation);


	size_t i;


	linestring_t sensorLine;
	if(!sensor_rectangle.empty())
	{
		sensorLine.resize(sensor_rectangle.size()+1);
		for(i = 0; i < sensor_rectangle.size(); i++)
		{
			sensorLine[i] = point_type(sensor_rectangle[i].x, sensor_rectangle[i].y);
		}
		sensorLine.back() = point_type(sensor_rectangle[0].x, sensor_rectangle[0].y);
	}

	// intersect sensor range with lanelet network
	#pragma omp parallel for schedule(guided) private(i) reduction(merge_segments : phantomSegments)
	for (i = 0; i < lanelets->size(); i++) {

		boost::geometry::validity_failure_type failure;
		if (boost::geometry::is_valid((*lanelets)[i].getOuterPolygon(), failure))
		{
			multi_linestring_type intersection;
			boost::geometry::intersection((*lanelets)[i].getOuterPolygon(), sensorLine,
					intersection);

			for (size_t j = 0; j < intersection.size(); j++) {
				for (size_t k = 0; k < intersection[j].size() - 1; k++) {
					p_segment temp;
					temp.segment = segment_t { point_type(intersection[j][k]),
							point_type(intersection[j][k + 1]) };
					temp.laneletPtr = &(*lanelets)[i];

					phantomSegments.emplace_back(temp);
				}
			}
		}
	}

	phantomObstacles.reserve(phantomSegments.size());

	#pragma omp parallel for schedule(guided) private(i) reduction(merge_obstacles : phantomObstacles)
	for (i = 0; i < phantomSegments.size(); i++) {

		// calculate direction perpendicular to the line segment
		double orientation = std::atan2(
				phantomSegments[i].segment.second.y()
						- phantomSegments[i].segment.first.y(),
				phantomSegments[i].segment.second.x()
						- phantomSegments[i].segment.first.x());

		double laneletOrientation =
				calcAngleOfVerticesAtPosition(
						phantomSegments[i].laneletPtr->getCenter(),
						vertice { (phantomSegments[i].segment.second.x()
								+ phantomSegments[i].segment.first.x()) / 2.0,
								(phantomSegments[i].segment.second.y()
										+ phantomSegments[i].segment.first.y())
										/ 2.0 });

		if (M_PI
				- std::abs(
						std::abs(
								(orientation - M_PI / 2.0)
										- laneletOrientation) - M_PI)
				< M_PI / 4.0) {
			passengerCar* car = new passengerCar(param->a_max_vehicles,
					param->a_long_max_vehicles, param->a_long_min_vehicles,
					param->v_max_vehicles, param->v_s_vehicles,
					param->speedingFactor, param->occM1_vehicles,
					param->occM2_vehicles, param->occM3_vehicles);

			vertice areaSegment;
			areaSegment.x = phantomSegments[i].segment.first.x()
					- phantomSegments[i].segment.second.x();
			areaSegment.y = phantomSegments[i].segment.first.y()
					- phantomSegments[i].segment.second.y();

			double length = std::cos(laneletOrientation) * areaSegment.x
					- std::sin(laneletOrientation) * areaSegment.y;
			double width = std::sin(laneletOrientation) * areaSegment.x
					+ std::cos(laneletOrientation) * areaSegment.y;

			if(length < 3)
			{
				length = 3;
			}
			if(width < 1)
			{
				width = 1;
			}
            std::unique_ptr<shape> rect = std::make_unique<rectangle>(length, width);

			car->setPosition(
					(phantomSegments[i].segment.first.x()
							+ phantomSegments[i].segment.second.x()) / 2.0,
					(phantomSegments[i].segment.first.y()
							+ phantomSegments[i].segment.second.y()) / 2.0);
			car->setShape(std::move(rect));
			double laneletSpeedLimit =
					phantomSegments[i].laneletPtr->getSpeedLimit();
			double speedLimit = std::min(
					laneletSpeedLimit * (1 + car->getSpeedingFactor()),
					car->getVmax());
			car->setVelocity(speedLimit / 2.0);
			car->setVelocityError(speedLimit / 2.0);
			car->setOrientation(laneletOrientation);
			car->setOrientationError(0.10473); // 6 degrees
			car->setId(i + 1);
			if(car->possibleIntersection(egoM1, param->timeHorizon))
			{
				phantomObstacles.emplace_back(car);
			}
		} else {
			staticObstacle* staticObj = new staticObstacle();

			double length = 0.01;
			double width =
					sqrt(
							std::pow(
									phantomSegments[i].segment.first.x()
											- phantomSegments[i].segment.second.x(),
									2.0)
									+ std::pow(
											phantomSegments[i].segment.first.y()
													- phantomSegments[i].segment.second.y(),
											2.0));

			if(length < 0.5)
			{
				length = 0.5;
			}
			if(width < 0.5)
			{
				width = 0.5;
			}
            std::unique_ptr<shape> rect = std::make_unique<rectangle>(length, width);

			staticObj->setPosition(
					(phantomSegments[i].segment.first.x()
							+ phantomSegments[i].segment.second.x()) / 2.0,
					(phantomSegments[i].segment.first.y()
							+ phantomSegments[i].segment.second.y()) / 2.0);

			staticObj->setShape(std::move(rect));
			staticObj->setOrientation(orientation + M_PI / 2.0);
			staticObj->setId(i + 1);

			if(staticObj->possibleIntersection(egoM1, param->timeHorizon))
			{
				phantomObstacles.emplace_back(staticObj);
			}
		}

	}

	phantomObstacles.shrink_to_fit();

	return phantomObstacles;
}

// in developement
void obstacleInteraction(std::vector<obstacle*>* obstacles) {
	size_t i, j, k, l;
	for (i = 0; i < obstacles->size(); i++) {
		if (!dynamic_cast<vehicle*>((*obstacles)[i])) {
			continue;
		}
		for (j = i + 1; j < obstacles->size(); j++) {
			if (!dynamic_cast<vehicle*>((*obstacles)[j])) {
				continue;
			}
			for (k = 0; k < (*obstacles)[i]->getInLane().size(); k++) {
				for (l = 0; l < (*obstacles)[j]->getInLane().size(); l++) {
					if ((*obstacles)[i]->getInLane()[k]->getId()
							== (*obstacles)[i]->getInLane()[l]->getId()) {

					} else if (mergingLanes((*obstacles)[i]->getInLane()[k],
							(*obstacles)[i]->getInLane()[l])) {

					} else if (roadFork((*obstacles)[i]->getInLane()[k],
							(*obstacles)[i]->getInLane()[l])) {

					}
				}
			}
		}
	}
}

