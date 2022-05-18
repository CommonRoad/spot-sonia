/*
 * main.cpp
 *
 *  Created on: 02.01.2018>
 *      Author: Sebastian
 */
#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>

#include "../../src/auxiliaryDefs/Structs.h"
#include "../../src/inputs/XMLReader.h"
#include "../../src/world/Journal.h"
#include "../../src/world/Spot.h"
#include "../../src/world/lanelets/LaneletOperations.h"
#include "../../src/world/obstacle/ObstacleOperations.h"

int main(int argc, char **argv) {
    // By default, logging is OFF. Use Journal class as depicted below to print the logs.
    // If compile configuration is DEBUG, then default value for logging mode is also ON(true).
    /*
    Journal::getJournal()->setLoggingMode(true);
     */
    float timeStep;
    int num_threads;

    std::string xmlFileName, xmlFilePath;
    try {

        boost::program_options::options_description desc("Allowed options");
        desc.add_options()("help", "produce help message")(
            "timestep,s", boost::program_options::value<float>(&timeStep)->default_value(0.1), "set time step for prediction")(
            "input-file",
//            boost::program_options::value<std::string>(&xmlFilePath)->default_value("unitTests/unittest_data/DEU_Muc-3_1_T-1.xml")->required(),
//            boost::program_options::value<std::string>(&xmlFilePath)->default_value("unitTests/unittest_data/USA_US101-3_5_T-1.xml")->required(),
            boost::program_options::value<std::string>(&xmlFilePath)->default_value("unitTests/unittest_data/DEU_LocationALower-48_26_T-1.xml")->required(),
            "Input file to run SPOT on")("threads,t", boost::program_options::value<int>(&num_threads)->default_value(4),
                                         "set number of threads to run with");
        boost::program_options::positional_options_description p;
        p.add("input-file", -1);

        boost::program_options::variables_map vm;
        boost::program_options::store(boost::program_options::command_line_parser(argc, argv).options(desc).positional(p).run(), vm);
        boost::program_options::notify(vm);

        if (vm.count("help")) {
            std::cout << desc << "\n";
            return 0;
        }

        xmlFileName = boost::filesystem::path(xmlFilePath).stem().string();

    } catch (std::exception &e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    } catch (...) {
        std::cerr << "Exception of unknown type!\n";
        return 1;
    }

    std::cout << "[*] Using file " << xmlFilePath << std::endl;
    std::cout << "[*] Using timestep: " << timeStep << std::endl;
    std::cout << "[*] Using that many threads: " << num_threads << std::endl;

    timeStruct timeHorizon{0.0, timeStep, 1.0};

    std::vector<std::shared_ptr<VehicularLanelet>> lanelets = XMLReader::createLaneletFromXML(xmlFilePath);

    std::vector<std::shared_ptr<Obstacle>> obstacleVector{};
    int timeStamp = 0;
    obstacleVector = XMLReader::createObstacleFromXML(xmlFilePath, timeStamp);

    std::shared_ptr<EgoVehicle> tempEgo =
        std::make_shared<EgoVehicle>(); // empty ego Vehicle with default values from constructor

    Spot *SpotInterface = Spot::getInstance();
    int ScenarioID = 1;

    uint8_t returnValue =
        SpotInterface->registerScenario(ScenarioID, std::move(lanelets), std::move(obstacleVector), std::move(tempEgo));
    if (returnValue) {
        std::cout << "Creation of Scenario terminated with error: " << returnValue << std::endl;
        return 1;
    }

    returnValue = SpotInterface->triggerOccupancyPrediction(ScenarioID, timeHorizon.startingTime, timeHorizon.timeStep,
                                                            timeHorizon.ending, num_threads);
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
