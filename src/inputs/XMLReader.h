//
// Created by florian on 07.07.19.
//

#pragma once

#include "../auxiliaryDefs/Structs.h"
#include "../world/obstacle/Obstacle.h"
#include <cstddef>
#include <memory>
#include <vector>

namespace XMLReader {

// creates all obstacles objects (currently only vehicles) from the XML input
// std::vector<std::shared_ptr<Obstacle>> createObstacleFromXML(const std::string &xmlFile,
//                                                              const obstacleParameters *param, const double
//                                                              &timeStamp);

std::vector<std::shared_ptr<Obstacle>> createObstacleFromXML(const std::string &xmlFile, double timeStamp,
                                                             const obstacleParameters *param = NULL);

// std::vector<std::shared_ptr<Obstacle>> createObstacleFromXML(const std::string &xmlFile, const double &timeStamp);

// creates all vehicular Lanelet objects from the XML input
std::vector<std::shared_ptr<VehicularLanelet>> createLaneletFromXML(const std::string &xmlFile);

}; // namespace XMLReader
