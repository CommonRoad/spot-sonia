/*
 * main.cpp
 *
 *  Created on: 02.01.2018>
 *      Author: Sebastian
 */
#include <boost/filesystem.hpp>

#include "../../src/auxiliaryDefs/structs.h"
#include "../../src/inputs/XMLReader.h"
#include "../../src/world/Journal.h"
#include "../../src/world/Spot.h"
#include "../../src/world/lanelets/lanelet_operations.h"
#include "../../src/world/obstacle/obstacle_operations.h"
#include "main.h"

namespace fs = boost::filesystem;

int main(int argc, char **argv) {
    // By default, logging is OFF. Use Journal class as depicted below to print the logs.
    // If compile configuration is DEBUG, then default value for logging mode is also ON(true).
    /*
    Journal::getJournal()->setLoggingMode(true);
     */

    std::string xmlFileName, xmlFilePath;
    if (argc == 2) {
        xmlFilePath = argv[1];
        xmlFileName = fs::path(xmlFilePath).stem().string();
    } else if (argc == 1) {
        xmlFileName = "DEU_Muc-3_1_T-1";
        xmlFilePath = "unittest_data/";
        xmlFilePath += xmlFileName;
        xmlFilePath += ".xml";
    } else {
        std::cout << "Usage: " << argv[0] << " [file]" << std::endl;
        exit(1);
    }

    std::cout << "Using file " << xmlFilePath << std::endl;

    timeStruct timeHorizon{0.0, 0.1, 1.0};

    std::vector<std::shared_ptr<vehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFilePath);

    std::vector<std::shared_ptr<obstacle>> obstacleVector{};
    parameters param;
    int timeStamp = 0;
    obstacleVector = XMLReader::createObstacleFromXML(xmlFilePath, &param, timeStamp);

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

    SpotInterface->writeScenarioToXML(ScenarioID, xmlFileName);

    returnValue = SpotInterface->removeScenario(ScenarioID);
    if (returnValue) {
        std::cout << "Removal of Scenario terminated with error: " << returnValue << std::endl;
        return 3;
    }

    return 0;
}
