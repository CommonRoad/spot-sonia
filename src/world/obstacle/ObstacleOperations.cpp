#include "ObstacleOperations.h"

#include "../../inputs/pugi_xml/pugixml.hpp"
#include "../Journal.h"
#include "Bicycle.h"
#include "Bus.h"
#include "Motorcycle.h"
#include "PassengerCar.h"
#include "Pedestrian.h"
#include "PriorityVehicle.h"
#include "Train.h"
#include "Truck.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

//TODO Code duplication and possible memory leak
Obstacle *getObstacleByIdAndRemove(std::vector<Obstacle *> *obstacleList, size_t id) {
    Obstacle *temp = nullptr;
    for (auto & i : *obstacleList) {
        if (i->getId() == id) {
            temp = i;
            i = nullptr;
            break;
        }
    }
    return temp;
}
// TODO use find and obstacleInPreviousObstacles()
Obstacle *getObstacleById(std::vector<Obstacle *> *obstacleList, size_t id) {
    Obstacle *temp = nullptr;
    for (auto & i : *obstacleList) {
        if (i->getId() == id) {
            temp = i;
            break;
        }
    }
    return temp;
}

// TODO use find
bool obstacleInPreviousObstacles(std::vector<Obstacle *> *obstacleList, size_t id) {
    bool temp = false;
    for (auto & i : *obstacleList) {
        if (i->getId() == id) {
            temp = true;
            break;
        }
    }
    return temp;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Determines whether the type of the obstacle is in the class hierarchy
///
///  Returns true if the obstacle can be dynamically casted to the ClassName (provided as string) and false otherwise
///
bool isObstacleTypeOfClass(const std::shared_ptr<Obstacle> &obstacle, const std::string &ClassName) {
    if (ClassName == "obstacle" && dynamic_cast<Obstacle *>(obstacle.get())){
        return true;
    } else if (ClassName == "Vehicle" && dynamic_cast<Vehicle *>(obstacle.get())) {
        return true;
    } else if (ClassName == "Bicycle" && dynamic_cast<Bicycle *>(obstacle.get())) {
        return true;
    } else if (ClassName == "Bus" && dynamic_cast<Bus *>(obstacle.get())) {
        return true;
    } else if (ClassName == "Motorcycle" && dynamic_cast<Motorcycle *>(obstacle.get())) {
        return true;
    } else if (ClassName == "PassengerCar" && dynamic_cast<PassengerCar *>(obstacle.get())) {
        return true;
    } else if (ClassName == "Pedestrian" && dynamic_cast<Pedestrian *>(obstacle.get())) {
        return true;
    } else if (ClassName == "PriorityVehicle" && dynamic_cast<PriorityVehicle *>(obstacle.get())) {
        return true;
    } else if (ClassName == "Train" && dynamic_cast<Train *>(obstacle.get())) {
        return true;
    } else if (ClassName == "Truck" && dynamic_cast<Truck *>(obstacle.get())) {
        return true;
    } else {
        Journal::getJournal()->addLog("obstacle " + std::to_string(obstacle->getId()) + " of type " +
                                      typeid(*obstacle).name() + " is not part of Class " + ClassName + '\n');
        return false;
    }
}

// in developement
void obstacleInteraction(std::vector<Obstacle *> *obstacles) {
    size_t i, j, k, l;
    for (i = 0; i < obstacles->size(); i++) {
        if (!dynamic_cast<Vehicle *>((*obstacles)[i])) {
            continue;
        }
        for (j = i + 1; j < obstacles->size(); j++) {
            if (!dynamic_cast<Vehicle *>((*obstacles)[j])) {
                continue;
            }
            for (k = 0; k < (*obstacles)[i]->getInLane().size(); k++) {
                for (l = 0; l < (*obstacles)[j]->getInLane().size(); l++) {
                    if ((*obstacles)[i]->getInLane()[k]->getId() == (*obstacles)[i]->getInLane()[l]->getId()) {
                    } else if (mergingLanes((*obstacles)[i]->getInLane()[k], (*obstacles)[i]->getInLane()[l])) {
                    } else if (roadFork((*obstacles)[i]->getInLane()[k], (*obstacles)[i]->getInLane()[l])) {
                    }
                }
            }
        }
    }
}
