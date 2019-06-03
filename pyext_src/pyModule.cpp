#include "../src/main.h"
#include "../src/world/obstacle/obstacle.h"
#include "../src/world/obstacle/dynamicObstacle.h"
#include "../src/world/obstacle/staticObstacle.h"
#include "../src/world/obstacle/vehicle.h"
#include "../src/world/obstacle/egoVehicle.h"
#include "../src/world/obstacle/cyclist.h"
#include "../src/world/obstacle/pedestrian.h"
#include "../src/world/lanelets/lanelet.h"
#include "../src/world/lanelets/vehicularLanelet.h"
#include "../src/geometry/rectangle.h"
#include "../src/world/lane/lane.h"
#include "../src/geometry/circle.h"

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;

struct roadNetwork {
	std::vector <vehicularLanelet> lanelets;
	std::vector <lane> lanes;
};

/*
 * Doesn't work anymore with change of testing
void run_unittests()
{
	run_unitTests();
} */

std::tuple<std::vector<obstacle*>, double> pass_to_spot(py::list py_obstacles, py::object py_myCar, py::object py_roadNetwork, py::list py_timeInterval, int num_threads)
{
	std::vector <obstacle*> obstacles;
	for (auto obst : py_obstacles)
	{
		if(py::isinstance<dynamicObstacle>(obst))
		{
			if(py::isinstance<vehicle>(obst))
			{
				vehicle* car = obst.cast<vehicle*>();
          			obstacles.push_back(car);
				continue;
			}
			
			else if(py::isinstance<pedestrian>(obst))
			{
				pedestrian* ped = obst.cast<pedestrian*>();
          			obstacles.push_back(ped);
				continue;
			}
		}
	}

	egoVehicle* myCar = NULL;
	if(py::isinstance<egoVehicle>(py_myCar))
	{
		myCar = py_myCar.cast<egoVehicle*>();
	}
	else
	{
		std::runtime_error("No ego vehicle");
	}


	roadNetwork* net = NULL;
	
	if(py::isinstance<roadNetwork>(py_roadNetwork))
	{
		net = py_roadNetwork.cast<roadNetwork*>();
	}

	timeStruct timeInterval;
	timeInterval.startingTime = py_timeInterval[0].cast<double>();
	timeInterval.timeStep = py_timeInterval[1].cast<double>();
	timeInterval.ending = py_timeInterval[2].cast<double>();
		
	double elapsed = run_spot(&net->lanelets, &net->lanes, &obstacles, myCar, timeInterval, num_threads);
	return std::make_tuple(obstacles, elapsed);
}

void createRoadNetwork(roadNetwork* net, py::list py_lanelets)
{
	for (auto laneletObj : py_lanelets)
	{			
		if(py::isinstance<lanelet>(laneletObj))
		{
			vehicularLanelet newLanelet  = laneletObj.cast<vehicularLanelet>();
			newLanelet.constructOuterPolygon();
           		(*net).lanelets.push_back(newLanelet);
			continue;
		}
	}
	
	createLanesFromLanelets(&net->lanes, &net->lanelets);
	
	// compute the shortest path for every lane
	#pragma omp parallel for schedule(guided)
	for (size_t i = 0; i < (*net).lanes.size(); i++)
	{
		(*net).lanes[i].calculateShortestPath();
		(*net).lanes[i].constructOuterPolygon();
		(*net).lanes[i].calcCenterVerticesDistances();
		(*net).lanes[i].calcMaxSpeedLimit();
	}
}


class PyShape : public shape {
public:
    /* Inherit the constructors */
    using shape::shape;
};

class PyObstacle : public obstacle {
public:
    /* Inherit the constructors */
    using obstacle::obstacle;

    /* Trampoline (need one for each virtual function) */
	void computeOccupancyCore(std::vector <vehicularLanelet>* lanelets, std::vector <lane>* lanes, timeStruct timeInterval, obstacle* ownCar, mpolygon_t* unionLanelets) override {
		PYBIND11_OVERLOAD_PURE(
            void, /* Return type */
            obstacle,      /* Parent class */
            computeOccupancyCore,          /* Name of function in C++ (must match Python name) */
            lanelets, lanes, timeInterval, ownCar, unionLanelets /* Argument(s) */
        );
	}
};

class PyDynamicObstacle : public dynamicObstacle {
public:
    using dynamicObstacle::dynamicObstacle; // Inherit constructors
	
	/* Trampoline (need one for each virtual function) */
	void computeOccupancyCore(std::vector <vehicularLanelet>* lanelets, std::vector <lane>* lanes, timeStruct timeInterval, obstacle* ownCar, mpolygon_t* unionLanelets) override {
		PYBIND11_OVERLOAD_PURE(
            void, /* Return type */
            obstacle,      /* Parent class */
            computeOccupancyCore,          /* Name of function in C++ (must match Python name) */
            lanelets, lanes, timeInterval, ownCar, unionLanelets /* Argument(s) */
        );
	}
};


class PyVehicle : public vehicle {
public:
    using vehicle::vehicle; // Inherit constructors

    /* Trampoline (need one for each virtual function) */
    void M1_accelerationBasedOccupancy(timeStruct& timeInterval, mpolygon_t* occM1) override {
        PYBIND11_OVERLOAD_PURE(
            void, /* Return type */
            dynamicObstacle,      /* Parent class */
            M1_accelerationBasedOccupancy,          /* Name of function in C++ (must match Python name) */
            timeInterval, occM1     /* Argument(s) */
        );
    }
};


class PyCyclist : public cyclist {
public:
    using cyclist::cyclist; // Inherit constructors

    /* Trampoline (need one for each virtual function) */
    void M1_accelerationBasedOccupancy(timeStruct& timeInterval, mpolygon_t* occM1) override {
        PYBIND11_OVERLOAD_PURE(
            void, /* Return type */
            vehicle,      /* Parent class */
            M1_accelerationBasedOccupancy,          /* Name of function in C++ (must match Python name) */
            timeInterval, occM1     /* Argument(s) */
        );
    }
};

/*
class PyLanelet : public lanelet {
public:
    using lanelet::lanelet; // Inherit constructors
};
*/

PYBIND11_MODULE(spot, m) {
	py::class_<timeStruct>(m, "cpp_timeStruct")
		.def(py::init<>())
	    	.def_readwrite("startingTime", &timeStruct::startingTime)
    		.def_readwrite("timeStep", &timeStruct::timeStep)
		.def_readwrite("ending", &timeStruct::ending);
	
	py::class_<vertice>(m, "cpp_vertice")
		.def(py::init<>())
	    	.def_readwrite("x", &vertice::x)
		.def_readwrite("y", &vertice::y);
	
	py::class_<roadNetwork>(m, "cpp_roadNetwork")
		.def(py::init<>())
	    	.def_readwrite("lanelets", &roadNetwork::lanelets)
		.def_readwrite("lanes", &roadNetwork::lanes);
	
	py::class_<occTypes>(m, "cpp_occTypes")
		.def(py::init<>())
	    	.def_readwrite("forLane", &occTypes::forLane)
		.def_readwrite("timeInterval", &occTypes::timeInterval)
    		.def_readwrite("vertices", &occTypes::vertices)
		.def_readwrite("minVelo", &occTypes::minVelo)
		.def_readwrite("maxVelo", &occTypes::maxVelo);
	
	py::class_<shape, PyShape, std::unique_ptr<shape, py::nodelete>> shape(m, "cpp_shape");
	shape
		.def(py::init<>());
	
	py::class_<rectangle, std::unique_ptr<rectangle, py::nodelete>>(m, "cpp_rectangle", shape)
		.def(py::init<>())
		.def("setLength", &rectangle::setLength)
		.def("setWidth", &rectangle::setWidth)
		.def("getLength", &rectangle::getLength)
		.def("getWidth", &rectangle::getWidth);
	
	py::class_<circle, std::unique_ptr<circle, py::nodelete>>(m, "cpp_circle", shape)
		.def(py::init<>())
		.def("setRadius", &circle::setRadius)
		.def("setCenter", &circle::setCenter)
		.def("getRadius", &circle::getRadius)
		.def("getCenter", &circle::getCenter);
	
	py::class_<obstacle, PyObstacle, std::unique_ptr<obstacle, py::nodelete>> obstacle(m, "cpp_obstacle");
    obstacle
        	.def(py::init<>())
        	.def("setId", &obstacle::setId)
		.def("setPosition", &obstacle::setPosition)
		.def("setOrientation", &obstacle::setOrientation)
		.def("addInLane", &obstacle::addInLane)
		.def("setShape", &obstacle::setShape)
		.def("getId", &obstacle::getId)
		.def("getXpos", &obstacle::getXpos)
		.def("getYpos", &obstacle::getYpos)
		.def("getOrientation", &obstacle::getOrientation)
		.def("setOrientationError", &obstacle::setOrientationError)
		.def("getOrientationError", &obstacle::getOrientationError)
		.def("getInLane", &obstacle::getInLane)
		.def("getShape", &obstacle::getShape)
		.def("getOccupancyMatrix", &obstacle::getOccupancyMatrix)
		.def("updateInLane", &obstacle::updateInLane);

	py::class_<staticObstacle, std::unique_ptr<staticObstacle, py::nodelete>>(m, "cpp_staticObstacle", obstacle)
		.def(py::init<>())
		.def("computeOccupancyCore", &staticObstacle::computeOccupancyCore);
	
	py::class_<dynamicObstacle, PyDynamicObstacle, std::unique_ptr<dynamicObstacle, py::nodelete>> dynamicObstacle(m, "cpp_dynamicObstacle", obstacle);
    dynamicObstacle
		.def(py::init<>())
		.def("setVelocity", &dynamicObstacle::setVelocity)
		.def("setAcceleration", &dynamicObstacle::setAcceleration)
		.def("setVmax", &dynamicObstacle::setVmax)
		.def("setAmax", &dynamicObstacle::setAmax)
		.def("setAminLong", &dynamicObstacle::setAminLong)
		.def("setAmaxLong", &dynamicObstacle::setAmaxLong)
		.def("setAccelerationError", &dynamicObstacle::setAccelerationError)
		.def("getAccelerationError", &dynamicObstacle::getAccelerationError)
		.def("setVelocityError", &dynamicObstacle::setVelocityError)
		.def("getVelocityError", &dynamicObstacle::getVelocityError)
		.def("getVelocity", &dynamicObstacle::getVelocity)
		.def("getAcceleration", &dynamicObstacle::getAcceleration)
		.def("getOffset", &dynamicObstacle::getOffset)
		.def("setOffset", &dynamicObstacle::setOffset)
		.def("getReachableLanes", &dynamicObstacle::getReachableLanes)
		.def("getVmax", &dynamicObstacle::getVmax)
		.def("getAmax", &dynamicObstacle::getAmax);
	
	py::class_<vehicle, PyVehicle, std::unique_ptr<vehicle, py::nodelete>> vehicle(m, "cpp_vehicle", dynamicObstacle);
	vehicle
		.def(py::init<>())
		.def("setVs", &vehicle::setVs)
		.def("getVs", &vehicle::getVs)
		.def("manageConstraints", &vehicle::manageConstraints)
		.def("computeOccupancyCore", &vehicle::computeOccupancyCore)
		.def("M2_laneFollowingOccupancy", &vehicle::M2_laneFollowingOccupancy)
		.def("setCompute_Occ_M1", &vehicle::setCompute_Occ_M1)
		.def("setCompute_Occ_M2", &vehicle::setCompute_Occ_M2)
		.def("setCompute_Occ_M3", &vehicle::setCompute_Occ_M3)
		.def("setConstraint3", &vehicle::setConstraint3)
		.def("setConstraint5", &vehicle::setConstraint5)
		.def("getConstraint3", &vehicle::getConstraint3)
		.def("getConstraint5", &vehicle::getConstraint5)
		.def("setSpeedingFactor", &vehicle::setSpeedingFactor)
		.def("getOnlyInLane", &vehicle::getOnlyInLane)
		.def("setOnlyInLane", &vehicle::setOnlyInLane)
		.def("M1_accelerationBasedOccupancy", &vehicle::M1_accelerationBasedOccupancy);

	py::class_<cyclist, PyCyclist, std::unique_ptr<cyclist, py::nodelete>> cyclist(m, "cpp_cyclist", vehicle);
	cyclist
		.def(py::init<>())
		.def("setVs", &cyclist::setVs)
		.def("getVs", &cyclist::getVs)
		.def("manageConstraints", &cyclist::manageConstraints)
		.def("computeOccupancyCore", &cyclist::computeOccupancyCore)
		.def("M2_laneFollowingOccupancy", &cyclist::M2_laneFollowingOccupancy)
		.def("setCompute_Occ_M1", &cyclist::setCompute_Occ_M1)
		.def("setCompute_Occ_M2", &cyclist::setCompute_Occ_M2)
		.def("setCompute_Occ_M3", &cyclist::setCompute_Occ_M3)
		.def("setConstraint3", &cyclist::setConstraint3)
		.def("setConstraint5", &cyclist::setConstraint5)
		.def("getConstraint3", &cyclist::getConstraint3)
		.def("getConstraint5", &cyclist::getConstraint5)
		.def("setSpeedingFactor", &cyclist::setSpeedingFactor)
		.def("getOnlyInLane", &cyclist::getOnlyInLane)
		.def("setOnlyInLane", &cyclist::setOnlyInLane)
		.def("M1_accelerationBasedOccupancy", &cyclist::M1_accelerationBasedOccupancy);

	py::class_<egoVehicle, std::unique_ptr<egoVehicle, py::nodelete>>(m, "cpp_egoVehicle", vehicle)
		.def(py::init<>())
		.def("setAccComfortMin", &egoVehicle::setAccComfortMin)
		.def("setAccComfortMax", &egoVehicle::setAccComfortMax)
		.def("useShapeAsRef", &egoVehicle::useShapeAsRef);
	
	py::class_<pedestrian, std::unique_ptr<pedestrian, py::nodelete>>(m, "cpp_pedestrian", dynamicObstacle)
		.def(py::init<>())
		.def("setNumVert", &pedestrian::setNumVert)
		.def("setComputeOccDynamicBased", &pedestrian::setComputeOccDynamicBased)
		.def("setComputeOccRuleBased", &pedestrian::setComputeOccRuleBased)
		.def("setbCross", &pedestrian::setbCross)
		.def("setbStop", &pedestrian::setbStop)
		.def("setComputeOccDynamicBased", &pedestrian::setComputeOccDynamicBased)
		.def("setComputeOccRuleBased", &pedestrian::setComputeOccRuleBased)
		.def("getComputeOccDynamicBased", &pedestrian::getComputeOccDynamicBased)
		.def("getComputeOccRuleBased", &pedestrian::getComputeOccRuleBased)
		.def("getdPerp", &pedestrian::getdPerp)
		.def("setdPerp", &pedestrian::setdPerp)
		.def("getNumVert", &pedestrian::getNumVert)
		.def("getAstop", &pedestrian::getAstop)
		.def("setAstop", &pedestrian::setAstop)
		.def("getbStop", &pedestrian::getbStop)
		.def("setbSlack", &pedestrian::setbSlack)
		.def("setdSlack", &pedestrian::setdSlack)
		.def("getbSlack", &pedestrian::getbSlack)
		.def("getdSlack", &pedestrian::getdSlack)
		.def("getbCross", &pedestrian::getbCross)
		.def("setCompute_bSlack", &pedestrian::setCompute_bSlack)
		.def("setCompute_bStop", &pedestrian::setCompute_bStop)
		.def("setCompute_bPerp", &pedestrian::setCompute_bPerp)
		.def("setNotOnRoad", &pedestrian::setNotOnRoad)
		.def("setAlpha_perp", &pedestrian::setAlpha_perp)
		.def("getCompute_bPerp", &pedestrian::getCompute_bPerp)
		.def("getCompute_bStop", &pedestrian::getCompute_bStop)
		.def("getCompute_bSlack", &pedestrian::getCompute_bSlack)
		.def("getNotOnRoad", &pedestrian::getNotOnRoad)
		.def("getAlpha_perp", &pedestrian::getAlpha_perp)
		.def("getComputeOccDynamicBased", &pedestrian::getComputeOccDynamicBased)
		.def("getComputeOccRuleBased", &pedestrian::getComputeOccRuleBased)
		.def("accOccPedestrian", &pedestrian::accOccPedestrian);
		
	py::class_<lanelet, std::unique_ptr<lanelet, py::nodelete>> lanelet(m, "cpp_lanelet");
	lanelet
		.def(py::init<>())
		.def("setId", &lanelet::setId)
		.def("addLeftVertice", &lanelet::addLeftVertice)
		.def("addRightVertice", &lanelet::addRightVertice)
		.def("addCenterVertice", &lanelet::addCenterVertice)
		.def("createCenterVertices", &lanelet::createCenterVertices)
		.def("getId", &lanelet::getId)
		.def("getLeftBorder", &lanelet::getLeftBorder)
		.def("getRightBorder", &lanelet::getRightBorder)
		.def("getCenter", &lanelet::getCenter);
	
	py::class_<vehicularLanelet, std::unique_ptr<vehicularLanelet, py::nodelete>>(m, "cpp_vehicularLanelet", lanelet)
		.def(py::init<>())
		.def("setSpeedLimit", &vehicularLanelet::setSpeedLimit)
		.def("addPredecessor", &vehicularLanelet::addPredecessor)
		.def("addSuccessor", &vehicularLanelet::addSuccessor)
		.def("setLeftAdjacent", &vehicularLanelet::setLeftAdjacent)
		.def("setRightAdjacent", &vehicularLanelet::setRightAdjacent)
		.def("getSpeedLimit", &vehicularLanelet::getSpeedLimit)
		.def("getPredecessors", &vehicularLanelet::getPredecessors)
		.def("getSuccessors", &vehicularLanelet::getSuccessors)
		.def("getAdjacentRight", &vehicularLanelet::getAdjacentRight)
		.def("getAdjacentLeft", &vehicularLanelet::getAdjacentLeft);
	
	py::class_<lane, std::shared_ptr<lane> /* <- holder type */>(m, "cpp_lane")
		.def(py::init<>())
		.def("setId", &lane::setId)
		.def("setLeftBorder", &lane::setLeftBorder)
		.def("setRightBorder", &lane::setRightBorder)
		.def("setLeftBorderVertices", &lane::setLeftBorderVertices)
		.def("setRightBorderVertices", &lane::setLeftBorderVertices)
		.def("addAssemblingLanelet", &lane::addAssemblingLanelet)
		.def("setAssemblingLanelets", &lane::setAssemblingLanelets)
		.def("setSpeedLimit", &lane::setSpeedLimit)
		.def("setAdjacentLeft", &lane::setAdjacentLeft)
		.def("setAdjacentRight", &lane::setAdjacentRight)
		.def("addCenterVertice", &lane::addCenterVertice)
		.def("setLeftBorderDistances", &lane::setLeftBorderDistances)
		.def("setRightBorderDistances", &lane::setRightBorderDistances)
		.def("setLeftBorderCurvature", &lane::setLeftBorderCurvature)
		.def("setRightBorderCurvature", &lane::setRightBorderCurvature)
		.def("setShortestPath", &lane::setShortestPath)
		.def("getId", &lane::getId)
		.def("getLeftBorder", &lane::getLeftBorder)
		.def("getLeftBorderVertices", &lane::getLeftBorderVertices)
		.def("getLeftBorderDistances", &lane::getLeftBorderDistances)
		.def("getLeftBorderCurvature", &lane::getLeftBorderCurvature)
		.def("getRightBorderDistances", &lane::getRightBorderDistances)
		.def("getRightBorderCurvature", &lane::getRightBorderCurvature)
		.def("getRightBorder", &lane::getRightBorder)
		.def("getRightBorderVertices", &lane::getRightBorderVertices)
		.def("getAssLanelets", &lane::getAssLanelets)
		.def("getSpeedLimit", &lane::getSpeedLimit)
		.def("getMaxSpeedLimit", &lane::getMaxSpeedLimit)
		.def("getAdjacentLeft", &lane::getAdjacentLeft)
		.def("getAdjacentLeftDir", &lane::getAdjacentLeftDir)
		.def("getAdjacentRight", &lane::getAdjacentRight)
		.def("getAdjacentRightDir", &lane::getAdjacentRightDir)
		.def("getCenterVertices", &lane::getCenterVertices)
		.def("getShortestPath", &lane::getShortestPath)
		.def("getOptVelProfile", &lane::getOptVelProfile)
		.def("calculateShortestPath", &lane::calculateShortestPath)
		.def("calculateOptimalVelocityProfile", &lane::calculateOptimalVelocityProfile);

	//m.def("run_unittests", &run_unittests); //For now excluded --> will be included in new interface
	
	m.def("getRoadNetwork", [](py::list py_lanelets)
	{
		roadNetwork* net = new roadNetwork;
		createRoadNetwork(net, py_lanelets);
		return net;
	}, py::return_value_policy::take_ownership);

	m.def("convertPolygon", [](py::object py_boostPolygon)
	{
		vertice vert_temp;
		std::vector<std::vector <vertice> > converted_vertices;
		if(py::isinstance<occTypes>(py_boostPolygon))
		{
			occTypes temp = py_boostPolygon.cast<occTypes>();
			for(size_t i = 0; i < temp.vertices.size(); i++)
			{
				polygon_type poly = temp.vertices[i];
				converted_vertices.push_back(std::vector<vertice>{});

				for (size_t m = 0; m < poly.outer().size(); m++)
				{
					vert_temp.x = poly.outer()[m].x();
					vert_temp.y = poly.outer()[m].y();
					converted_vertices[i].push_back(vert_temp);
				}
			}
		}
		else
		{
			std::runtime_error("No boost polygon");
		}
		return converted_vertices;
	}, py::return_value_policy::take_ownership);

	m.def("call_spot", [](py::list py_obstacles, py::object py_myCar, py::object py_roadNetwork, py::list py_timeInterval, int num_threads)
	{
		return pass_to_spot(py_obstacles, py_myCar, py_roadNetwork, py_timeInterval, num_threads);
	}, py::return_value_policy::copy);

#ifdef VERSION_INFO
    m.attr("__version__") = VERSION_INFO;
#else
    m.attr("__version__") = "dev";
#endif
}
