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
//#include "Obstacle.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

Obstacle *getObstacleByIdAndRemove(std::vector<Obstacle *> *obstacleList, size_t id) {
    Obstacle *temp = 0;
    for (size_t i = 0; i < (*obstacleList).size(); i++) {
        if ((*obstacleList)[i]->getId() == id) {
            temp = (*obstacleList)[i];
            (*obstacleList)[i] = 0;
            break;
        }
    }
    return temp;
}

Obstacle *getObstacleById(std::vector<Obstacle *> *obstacleList, size_t id) {
    Obstacle *temp = 0;
    for (size_t i = 0; i < (*obstacleList).size(); i++) {
        if ((*obstacleList)[i]->getId() == id) {
            temp = (*obstacleList)[i];
            break;
        }
    }
    return temp;
}

bool obstacleInPreviousObstacles(std::vector<Obstacle *> *obstacleList, size_t id) {
    bool temp = false;
    for (size_t i = 0; i < (*obstacleList).size(); i++) {
        if ((*obstacleList)[i]->getId() == id) {
            temp = true;
            break;
        }
    }
    return temp;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/// \brief Determines whether the type of the Obstacle is in the class hierarchy
///
///  Returns true if the Obstacle can be dynamically casted to the ClassName (provided as string) and false otherwise
///
bool isObstacleTypeOfClass(const std::shared_ptr<Obstacle> &Obstacle, const std::string &ClassName) {
//    if (ClassName == "Obstacle" && dynamic_cast<Obstacle *>(Obstacle.get())) {
//        return true;
//    } else
    if (ClassName == "Vehicle" && dynamic_cast<Vehicle *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "Bicycle" && dynamic_cast<Bicycle *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "Bus" && dynamic_cast<Bus *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "Motorcycle" && dynamic_cast<Motorcycle *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "PassengerCar" && dynamic_cast<PassengerCar *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "Pedestrian" && dynamic_cast<Pedestrian *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "PriorityVehicle" && dynamic_cast<PriorityVehicle *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "Train" && dynamic_cast<Train *>(Obstacle.get())) {
        return true;
    } else if (ClassName == "Truck" && dynamic_cast<Truck *>(Obstacle.get())) {
        return true;
    } else {
        Journal::getJournal()->addLog("Obstacle " + std::to_string(Obstacle->getId()) + " of type " +
                                      typeid(*Obstacle).name() + " is not part of Class " + ClassName + '\n');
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
