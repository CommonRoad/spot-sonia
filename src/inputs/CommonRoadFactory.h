#pragma once

#include "../inputs/pugi_xml/pugixml.hpp"
#include "../world/obstacle/Obstacle.h"
#include <stdexcept>

#include <vector>

using std::vector;

class CommonRoadFactory {

  public:
	CommonRoadFactory(std::unique_ptr<pugi::xml_document> xmlDocument) { doc = std::move(xmlDocument); }

<<<<<<< HEAD
	virtual vector<std::shared_ptr<Obstacle>> createObstacles(double timeStamp, const obstacleParameters *param) = 0;
=======
	virtual ~CommonRoadFactory() {}

	virtual vector<std::shared_ptr<obstacle>> createObstacles(double timeStamp, const obstacleParameters *param) = 0;
>>>>>>> 59948ec9e509942fd4798392cbc226bef81bc908

	virtual vector<std::shared_ptr<VehicularLanelet>> createLanelets() = 0;

        virtual ~CommonRoadFactory() = default;

  protected:
	std::unique_ptr<pugi::xml_document> doc;
	// pugi::xml_document doc;
};
