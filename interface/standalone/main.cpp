/*
 * main.cpp
 *
 *  Created on: 02.01.2018>
 *      Author: Sebastian
 */

#include "main.h"
#include "../../src/world/Spot.h"
#include "../../src/auxiliaryDefs/structs.h"
#include "../../src/world/lanelets/lanelet_operations.h"
#include "../../src/world/obstacle/obstacle_operations.h"
#include "../../src/output/commonroad/writeToXML.h"

#include "../../src/inputs/XMLReader.h"



// --------------------------- PYTHON - INTERFACE  ----------------------------------- //
//This function becomes obsolete with the new interface
#if 0
double run_spot(std::vector <vehicularLanelet>* lanelets1, std::vector <lane>* lanes1, std::vector <obstacle*>* obstacles, egoVehicle* myCar, timeStruct timeInterval, int num_threads)
{
    std::cout << "Using Boost "
              << BOOST_VERSION / 100000     << "."  // major version
              << BOOST_VERSION / 100 % 1000 << "."  // minor version
              << BOOST_VERSION % 100                // patch level
              << std::endl;

	// Record start time
	auto start = std::chrono::high_resolution_clock::now();

	std::cout << "Number of obstacles: " << obstacles->size() << std::endl;
	std::cout << "Number of lanelets: " << lanelets1->size() << std::endl;
	std::cout << "Number of lanes: " << lanes1->size() << std::endl;

	omp_set_num_threads(num_threads); // set number of threads for all regions which are parallized with OpenMP

	// ego vehicle properties
	myCar->manageConstraints();
	myCar->updateInLane(lanes1);
	myCar->updateInLanelets(lanelets1);
	myCar->calcTrajectory(timeInterval);
	myCar->calcM3Bound(obstacles, timeInterval);

	mpolygon_t unionLanelets = unify_lanelets(lanelets1);

	/*
	 * compute the occupancy for all obstacles in the map for the time interval
	 * parallelize the prediction of each obstacle
	 */
	#pragma omp parallel for schedule(guided)
	for(size_t i = 0; i < (*obstacles).size(); i++)
	{
		(*obstacles)[i]->manageConstraints();
		(*obstacles)[i]->computeOccupancyCore(lanelets1, lanes1, timeInterval, myCar, &unionLanelets);
	}

	auto finish = std::chrono::high_resolution_clock::now();
	std::chrono::duration<double> elapsed = finish - start;
	std::cout << "Elapsed time: " << elapsed.count() <<  " s\n\n";
	return elapsed.count();
}
#endif



int main()
{
    timeStruct timeHorizon{0.0, 0.1, 1.0};

    std::string xmlInput = "DEU_Muc-3_1_T-1.xml";
    std::string xmlFile = "unittest_data/";
    xmlFile += xmlInput;

    //Todo Change createLaneletFromXML so that it correpsonds to Scenario definition
    std::vector <std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFile);
    /*
    std::vector <std::shared_ptr<vehicularLanelet> > tempLaneletContainer{};
    for (auto &lanelet : lanelets)
    {
        std::shared_ptr<vehicularLanelet> tempLanelet = std::make_shared<vehicularLanelet>(lanelet); //no copy constructor, but shallow copy here sufficient (desired)
        tempLaneletContainer.emplace_back(tempLanelet);
    } */

    //Todo Change createObstacleFromXML so that it correpsonds to Scenario definition
    //std::vector <lane*> EmptyLanes{}; //New interface creates lanes internally in Scenario
    std::vector<std::shared_ptr<dynamicObstacle>> obstacleVector{};
    parameters param;
    int timeStamp = 0;
    obstacleVector = XMLReader::createDynObstacleFromXML(xmlFile, &param, timeStamp);


    /*std::vector <std::shared_ptr<dynamicObstacle>> tempDynObstacleContainer{};
    for (auto& SingleObstacle : obstacleVector)
    {
        dynamicObstacle* CastedObstacle = dynamic_cast<dynamicObstacle*>(SingleObstacle);

        if (CastedObstacle != nullptr) //Obstacle FormXML contains also static Obstacles (then here nullptr)
        {
            std::shared_ptr<dynamicObstacle> tempObstacle(CastedObstacle);
            tempDynObstacleContainer.emplace_back(tempObstacle);
        }

    }*/

    std::shared_ptr<egoVehicle> tempEgo =  std::make_shared<egoVehicle>(); // empty ego vehicle with default values from constructor
    Spot* SpotInterface = Spot::getInstance();
    int ScenarioID = 1;

    uint8_t returnValue = SpotInterface->registerScenario(ScenarioID, std::move(lanelets), std::move(obstacleVector),
                                           std::move(tempEgo));
    if (returnValue)
    {
        std::cout << "Creation of Scenario terminated with error: " << returnValue << std::endl;
        return 1;
    }

    returnValue = SpotInterface->triggerOccupancyPrediction(ScenarioID,timeHorizon.startingTime, timeHorizon.timeStep, timeHorizon.ending, 2);
    if (returnValue)
    {
        std::cout << "Prediction of Scenario terminated with error: " << returnValue << std::endl;
        return 2;
    }

    SpotInterface->writeScenarioToXML(ScenarioID, xmlInput);

    returnValue = SpotInterface->removeScenario(ScenarioID);
    if (returnValue)
    {
        std::cout << "Removal of Scenario terminated with error: " << returnValue << std::endl;
        return 3;
    }


    return 0;
}


