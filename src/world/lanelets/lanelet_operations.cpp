#include "lanelet_operations.h"

#include "../../inputs/pugi_xml/pugixml.hpp"
#include "../../geometry/geometricOperations.h"
#include "../../geometry/rectangle.h"
#include "../obstacle/vehicle.h"
#include <string.h>
#include <stdexcept>

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/foreach.hpp>

//Moved function to XMLReader.cpp
//std::string not a reference due to current implementation of unittests
#if 0
std::vector <vehicularLanelet> createLaneletFromXML(std::string xmlFile)
{
	std::vector <vehicularLanelet> lanelets;

	pugi::xml_document doc;
	if (!doc.load_file(xmlFile.c_str())) throw std::runtime_error("Couldn't load XML-File");

	pugi::xml_node commonRoad = doc.child("commonRoad");
	if ((strcmp(commonRoad.attribute("commonRoad").value(), "2017a")))
	{

	// get the number of lanelets
	size_t n = std::distance(commonRoad.children("lanelet").begin(), commonRoad.children("lanelet").end());


	/*
	 * all lanelets must be initilized first because they are referencing
	 * each other
	 */

	for (size_t i = 0; i < n; i++)
	{
		vehicularLanelet newLanelet;
		lanelets.push_back(newLanelet);
	}
	size_t arrayIndex = 0;
	// set id of the lanelets
	for (pugi::xml_node roadElements = commonRoad.first_child(); roadElements; roadElements = roadElements.next_sibling())
	{
	    if(!(strcmp(roadElements.name(), "lanelet")))
	    {
	    	lanelets[arrayIndex].setId(roadElements.first_attribute().as_int());
	    	arrayIndex++;
	    }
	}

	// get the other values of the lanelets
	arrayIndex = 0;
	for (pugi::xml_node roadElements = commonRoad.first_child(); roadElements; roadElements = roadElements.next_sibling())
	{
	    if(!(strcmp(roadElements.name(), "lanelet")))
	    {
	    	for (pugi::xml_node child = roadElements.first_child(); child; child = child.next_sibling())
	    		{
	    		// set left bound
	    		if(!(strcmp(child.name(), "leftBound")))
	    		{
	    		    for (pugi::xml_node points = child.first_child(); points; points = points.next_sibling())
	    		    {
	    		    	if(!(strcmp(points.name(), "point")))
	    		    	{
	    		    		vertice newVertice;
	    		    		newVertice.x = points.child("x").text().as_double();
	    		    		newVertice.y = points.child("y").text().as_double();
	    		    		lanelets[arrayIndex].addLeftVertice(newVertice);
	    		    	}
	    		    }
	    		    continue;
	    		}
	    		// set right bound
	    		if(!(strcmp(child.name(), "rightBound")))
	    		{
	    			for (pugi::xml_node points = child.first_child(); points; points = points.next_sibling())
	    			{
	    		    	if(!(strcmp(points.name(), "point")))
	    		    	{
	    		    		vertice newVertice;
	    		    		newVertice.x = points.child("x").text().as_double();
	    		    		newVertice.y = points.child("y").text().as_double();
	    		    		lanelets[arrayIndex].addRightVertice(newVertice);
	    		    	}
	    		    }
	    			continue;
	    		}
	    		// set successor lanelets
	    		if(!(strcmp(child.name(), "successor")))
	    		{
	    			size_t successorId = child.first_attribute().as_int();
	    			for (size_t i = 0; i < n; i++)
	    			{
	    				if(lanelets[i].getId() == successorId)
	    				{
	    					lanelets[arrayIndex].addSuccessor(&lanelets[i]);
	    					break;
	    				}
	    			}
	    			continue;
	    		}
	    		// set predecessor lanelets
	    		if(!(strcmp(child.name(), "predecessor")))
	    		{
	    			size_t predecessorId = child.first_attribute().as_int();
	    			for (size_t i = 0; i < n; i++)
	    			{
	    				if(lanelets[i].getId() == predecessorId)
	    				{
	    					lanelets[arrayIndex].addPredecessor(&lanelets[i]);
	    					break;
	    				}
	    			}
	    			continue;
	    		}
	    		// set left adjacent lanelets
	    		if(!(strcmp(child.name(), "adjacentLeft")))
	    		{
	    			size_t adjacentId = child.attribute("ref").as_int();
	    			std::string dir = child.attribute("drivingDir").as_string();
	    			// std::cout << "string_dir: " << dir << std::endl;
	    			for (size_t i = 0; i < n; i++)
	    			{
	    			    if(lanelets[i].getId() == adjacentId)
	    			    {
	    			    	lanelets[arrayIndex].setLeftAdjacent(&lanelets[i], dir);
	    			    	break;
	    			    }
	    			}
	    			continue;
	    		}
	    		// set right adjacent lanelets
	    		if(!(strcmp(child.name(), "adjacentRight")))
	    		{
	    			size_t adjacentId = child.attribute("ref").as_int();
	    			std::string dir = child.attribute("drivingDir").as_string();
	    			for (size_t i = 0; i < n; i++)
	    			{
	    			    if(lanelets[i].getId() == adjacentId)
	    			    {
	    			    	lanelets[arrayIndex].setRightAdjacent(&lanelets[i], dir);
	    			    	break;
	    			    }
	    			}
	    			continue;
	    		}
	    		// set speed limit
	    		if(!(strcmp(child.name(), "speedLimit")))
	    		{
	    			for (size_t i = 0; i < n; i++)
	    			{
	    			    lanelets[arrayIndex].setSpeedLimit(child.text().as_double());
	    			}
	    			continue;
	    		}
	    	}
	    	lanelets[arrayIndex].createCenterVertices();
	    	lanelets[arrayIndex].constructOuterPolygon();
	    	arrayIndex++;
	    }
	}
	}
	else
	{
		throw std::runtime_error("Wrong CommonRoad Version!");
	}
	return lanelets;
}
#endif

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Search lanelets from a vector that don't have any predecessors
///
///  This function mirrors the functionality from the private function
///  "Scenario::findLaneStarts" and is only used for the test cases to test if the lanelets were
///  read in correctly
///
/// \param lanelets
/// \return lanelets which have no predecssor as raw pointers (indicates no responsibility for memory)
/// \note This function may become obsolete with some restructuring of the unit tests
std::vector <vehicularLanelet*> noPredecessorLanelets(const std::vector< std::shared_ptr<vehicularLanelet> >& lanelets)
{
    //Potentially also use: const std::vector< std::shared_ptr<const vehicularLanelet> >
    //But then have to use const vehicularLanelet* as return
	std::vector <vehicularLanelet*> noPredLanelets;
	for (size_t i = 0; i < lanelets.size(); i++) {
		if(lanelets[i]->getPredecessors().empty()) // lanelet has no predecessor
		{
			noPredLanelets.emplace_back(lanelets[i].get());
		}
	}
	return noPredLanelets;
}

std::vector <vehicularLanelet*> findAllSuccessorLanelets(vehicularLanelet* lanelets)
{
	std::vector <vehicularLanelet*> allSuccessorLanelets;
	for (size_t i = 0; i < lanelets->getSuccessors().size(); i++)
	{
		allSuccessorLanelets.push_back(lanelets->getSuccessors()[i]);
	}
	return allSuccessorLanelets;
}


std::vector <vehicularLanelet*> findInLaneletByShape(std::vector <vehicularLanelet*>& lanelets, polygon_type* polygonShape)
{

	std::vector<vehicularLanelet*> inLanelet;

	size_t i;

	for (i = 0; i < lanelets.size(); i++)
	{
		if(boost::geometry::intersects(*polygonShape, lanelets[i]->getOuterPolygon()))
		{
			inLanelet.emplace_back(lanelets[i]);
		}
	}

	return inLanelet;
}

bool findInLaneletByShape(std::vector <vehicularLanelet*>* lanelets, std::vector<vehicularLanelet*>* inLanelet,
		obstacle* obj, bool* inRoadNetwork, polygon_type* polygonShape)
{
	 // Construct
	vertice pos = vertice{obj->getXpos(), obj->getYpos()};

	double obstacleOrientation = obj->getOrientation();
	double orientation; // orientation of lanelet at obstacle position


	// copy intersection lanelets in order to delete lanelets which are already investigated
	std::vector<vehicularLanelet*> laneletsCopy = *lanelets;

	// only consider lanelets with opposite orientation if obstacle is in no lanelet with approx. same orientation
	std::vector<vehicularLanelet*> oppositeLanelets;
	size_t i, j;

	std::vector <vehicularLanelet*> intersectionLanelets;

	intersectionLanelets.reserve(laneletsCopy.size());


	for (i = 0; i < laneletsCopy.size(); i++)
	{
		if(boost::geometry::intersects(*polygonShape, laneletsCopy[i]->getBoundingBox()))
		{
			if(boost::geometry::intersects(*polygonShape, laneletsCopy[i]->getOuterPolygon()))
			{

				intersectionLanelets.emplace_back(laneletsCopy[i]);
			}
		}
	}

	// if obstacle intersects with any lanelet --> osbtacle is in road network
	if(!intersectionLanelets.empty())
	{
		*inRoadNetwork = true;
	}


	for(i = 0; i < intersectionLanelets.size(); i++)
	{
		// calculate orientation of lanelet at obstacle position
		orientation = calcAngleOfVerticesAtPosition(intersectionLanelets[i]->getCenter(), pos);

		// obstacle is only in a lanelet if it has approx. the same orientation
		if(M_PI - std::abs(std::abs(obstacleOrientation - orientation) - M_PI) <  M_PI/5 + obj->getOrientationError())
		{
			inLanelet->emplace_back(intersectionLanelets[i]);
		}
		else if(inLanelet->empty() && (M_PI - std::abs(std::abs(obstacleOrientation - orientation) - M_PI) > 4*M_PI/5 + obj->getOrientationError()))
		{
			oppositeLanelets.emplace_back((*lanelets)[i]);
		}

		// delete lanelet. It is not considered anymore
		for(j = 0; j < lanelets->size(); j++)
		{
			if(intersectionLanelets[i] == (*lanelets)[j])
			{
				lanelets->erase(lanelets->begin()+j);
				break;
			}
		}
	}


	if(inLanelet->empty())
	{
		*inLanelet =  std::move(oppositeLanelets);
		return true; // lanelets with opposite direction
	}
	return false;
}

std::vector <vehicularLanelet*> findLaneletByPosition(std::vector <vehicularLanelet*>& lanelets, double xPos, double yPos)
{

	 // Construct
	point_type pos =  point_type {xPos, yPos};

	std::vector <vehicularLanelet*> cutedLanes;
	for (size_t i = 0; i < lanelets.size(); i++)
	{
		if(boost::geometry::intersects(pos, lanelets[i]->getBoundingBox()))
		{
			if(boost::geometry::intersects(pos, lanelets[i]->getOuterPolygon()))
			{

				cutedLanes.emplace_back(lanelets[i]);
			}
		}
	}
	return cutedLanes;
}

std::vector <pedestrianLanelet*> findLaneletByPosition(std::vector <pedestrianLanelet>* lanelets, double xPos, double yPos)
{
	std::vector <pedestrianLanelet*> cutedLanes;
	for (size_t i = 0; i < (*lanelets).size(); i++)
	{
		 // Construct
		polygon_type polygonPos;

		boost::geometry::append(polygonPos, point_type {xPos, yPos});

		if(boost::geometry::intersects(polygonPos, (*lanelets)[i].getOuterPolygon()))
		{
			cutedLanes.push_back(&((*lanelets)[i]));
		}
	}
	return cutedLanes;
}

vehicularLanelet* findLaneletById(std::vector <vehicularLanelet>* lanelets, size_t id)
{
	size_t i;
	for(i = 0; i < lanelets->size(); i++)
	{
		if((*lanelets)[i].getId() == id)
		{
			break;
		}
	}
	return &(*lanelets)[i];
}

std::vector<vertice> resample_polyline(std::vector <vertice> polyline, size_t step)
{
	std::vector <vertice> newPolyline{polyline[0]};
	double current_position = 0 + step;
	double current_length = sqrt(std::pow(polyline[0].x - polyline[1].x, 2.0) + std::pow(polyline[0].y - polyline[1].y, 2.0));
	size_t current_idx = 0;


	while(current_idx  < polyline.size()-1)
	{
		if(current_position >= current_length)
		{
			current_position = current_position - current_length;

			if(current_idx > polyline.size() -2)
			{
				break;
			}
			current_idx++;
			current_length = sqrt(std::pow(polyline[current_idx].x - polyline[current_idx+1].x, 2.0) + std::pow(polyline[current_idx].y - polyline[current_idx+1].y, 2.0));
		}
		else
		{
			double rel = current_position/current_length;
			vertice temp;
			temp.x = (1-rel) * polyline[current_idx].x + rel * polyline[current_idx + 1].x;
			temp.y = (1-rel) * polyline[current_idx].y + rel * polyline[current_idx + 1].y;
			newPolyline.emplace_back(temp);

			current_position += step;
		}

	}

	return newPolyline;
}

std::vector<vertice> chaikins_corner_cutting(std::vector <vertice> polyline)
{
	std::vector<vertice> newPolyline;
	if(!polyline.empty())
	{
		newPolyline.emplace_back(polyline[0]);
	}

	for(int i = 0; i < (int)polyline.size()-1; i++)
	{
		newPolyline.emplace_back(vertice{0.75*polyline[i].x + 0.25*polyline[i+1].x,
							0.75*polyline[i].y + 0.25*polyline[i+1].y});
		newPolyline.emplace_back(vertice{0.25*polyline[i].x + 0.75*polyline[i+1].x,
							0.25*polyline[i].y + 0.75*polyline[i+1].y});

	}
	if(!polyline.empty())
	{
		newPolyline.emplace_back(polyline.back());
	}
	return newPolyline;
}

mpolygon_t unify_lanelets(std::vector <vehicularLanelet*>& lanelets)
{
    // Declare strategies
    boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy(0.01);
    boost::geometry::strategy::buffer::join_round join_strategy;
    boost::geometry::strategy::buffer::end_round end_strategy;
    boost::geometry::strategy::buffer::point_circle circle_strategy;
    boost::geometry::strategy::buffer::side_straight side_strategy;

    mpolygon_t unionLanelets;

    size_t i;

	for(i = 0; i < lanelets.size(); i++)
	{
	    // Declare output
	    mpolygon_t result;

	    // Create the buffer of a linestring
	    boost::geometry::buffer(lanelets[i]->getOuterPolygon(), result,
	                distance_strategy, side_strategy,
	                join_strategy, end_strategy, circle_strategy);

	    mpolygon_t temp;

	    boost::geometry::union_(unionLanelets, result[0], temp);

	    unionLanelets = temp;
	}

	return unionLanelets;


}
