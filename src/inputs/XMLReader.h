//
// Created by florian on 07.07.19.
//

#ifndef SPOT_XMLREADER_H
#define SPOT_XMLREADER_H

#include "../auxiliaryDefs/structs.h"
#include "../world/obstacle/obstacle.h"
#include <memory>
#include <vector>

namespace XMLReader {

// creates all static and dynamic obstacles(currently only cars here) objects from the XML input
std::vector<std::shared_ptr<obstacle>> createObstacleFromXML(const std::string &xmlFile, const parameters *param,
                                                             const double &timeStamp);

std::vector<std::shared_ptr<obstacle>> createObstacleFromXML(const std::string &xmlFile, const double &timeStamp);

// creates all vehicular lanelet objects from the XML input
std::vector<std::shared_ptr<vehicularLanelet>> createLaneletFromXML(const std::string &xmlFile);

}; // namespace XMLReader

#endif // SPOT_XMLREADER_H
