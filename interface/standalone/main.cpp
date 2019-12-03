/*
 * main.cpp
 *
 *  Created on: 02.01.2018>
 *      Author: Sebastian
 */

#include "main.h"
#include "../../src/auxiliaryDefs/structs.h"
#include "../../src/inputs/XMLReader.h"
#include "../../src/world/Journal.h"
#include "../../src/world/Spot.h"
#include "../../src/world/lanelets/lanelet_operations.h"
#include "../../src/world/obstacle/obstacle_operations.h"

int main() {
    // Debug mode can be turned OFF/ON by using Journal class as depicted below.
    // By default debug mode is OFF and all the logs are omitted.
    // If compile configuration is DEBUG, then default value for debug mode is also ON(true).
    /*
    Journal::getJournal()->setDebugMode(true);
     */

    timeStruct timeHorizon{0.0, 0.1, 1.0};

    std::string xmlInput = "DEU_Muc-3_1_T-1.xml";
    std::string xmlFile = "unittest_data/";
    xmlFile += xmlInput;

    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFile);

    std::vector<std::shared_ptr<obstacle>> obstacleVector{};
    parameters param;
    int timeStamp = 0;
    obstacleVector = XMLReader::createObstacleFromXML(xmlFile, &param, timeStamp);

    std::shared_ptr<egoVehicle> tempEgo =
        std::make_shared<egoVehicle>(); // empty ego vehicle with default values from constructor
    std::unique_ptr<shape> tempShape = std::make_unique<rectangle>();
    tempEgo->setShape(std::move(tempShape)); // set shape, since default shape of obstacle is nullptr

    Spot *SpotInterface = Spot::getInstance();
    int ScenarioID = 1;

    uint8_t returnValue =
        SpotInterface->registerScenario(ScenarioID, std::move(lanelets), std::move(obstacleVector), std::move(tempEgo));
    if (returnValue) {
        std::cout << "Creation of Scenario terminated with error: " << returnValue << std::endl;
        return 1;
    }

    returnValue = SpotInterface->triggerOccupancyPrediction(ScenarioID, timeHorizon.startingTime, timeHorizon.timeStep,
                                                            timeHorizon.ending, 2);
    if (returnValue) {
        std::cout << "Prediction of Scenario terminated with error: " << returnValue << std::endl;
        return 2;
    }

    SpotInterface->writeScenarioToXML(ScenarioID, xmlInput);

    returnValue = SpotInterface->removeScenario(ScenarioID);
    if (returnValue) {
        std::cout << "Removal of Scenario terminated with error: " << returnValue << std::endl;
        return 3;
    }

    return 0;
}
