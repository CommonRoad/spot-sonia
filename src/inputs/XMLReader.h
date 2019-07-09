//
// Created by florian on 07.07.19.
//

#ifndef SPOT_XMLREADER_H
#define SPOT_XMLREADER_H

#include "../auxiliaryDefs/structs.h"
#include "../world/obstacle/dynamicObstacle.h"
#include "../world/obstacle/staticObstacle.h"
#include <memory>
#include <vector>

namespace XMLReader {

// creates all dynamic obstacles objects from the XML input
std::vector<std::shared_ptr<dynamicObstacle>>
createDynObstacleFromXML(const std::string &xmlFile, const parameters *param,
                         const double &timeStamp);

// creates all dynamic obstacles objects from the XML input
std::vector<std::shared_ptr<staticObstacle>> createStatObstacleFromXML(const std::string &xmlFile,
                                                                       const parameters *param, const double &timeStamp);

// creates all vehicular lanelet objects from the XML input
std::vector <std::shared_ptr<vehicularLanelet>> createLaneletFromXML(const std::string& xmlFile);

} // namespace XMLReader

#endif // SPOT_XMLREADER_H

