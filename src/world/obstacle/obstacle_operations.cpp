#include "obstacle_operations.h"

#include "../../inputs/pugi_xml/pugixml.hpp"
#include "passengerCar.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

obstacle *getObstacleByIdAndRemove(std::vector<obstacle *> *obstacleList, size_t id) {
    obstacle *temp = 0;
    for (size_t i = 0; i < (*obstacleList).size(); i++) {
        if ((*obstacleList)[i]->getId() == id) {
            temp = (*obstacleList)[i];
            (*obstacleList)[i] = 0;
            break;
        }
    }
    return temp;
}

obstacle *getObstacleById(std::vector<obstacle *> *obstacleList, size_t id) {
    obstacle *temp = 0;
    for (size_t i = 0; i < (*obstacleList).size(); i++) {
        if ((*obstacleList)[i]->getId() == id) {
            temp = (*obstacleList)[i];
            break;
        }
    }
    return temp;
}

bool obstacleInPreviousObstacles(std::vector<obstacle *> *obstacleList, size_t id) {
    bool temp = false;
    for (size_t i = 0; i < (*obstacleList).size(); i++) {
        if ((*obstacleList)[i]->getId() == id) {
            temp = true;
            break;
        }
    }
    return temp;
}

// in developement
void obstacleInteraction(std::vector<obstacle *> *obstacles) {
    size_t i, j, k, l;
    for (i = 0; i < obstacles->size(); i++) {
        if (!dynamic_cast<vehicle *>((*obstacles)[i])) {
            continue;
        }
        for (j = i + 1; j < obstacles->size(); j++) {
            if (!dynamic_cast<vehicle *>((*obstacles)[j])) {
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
