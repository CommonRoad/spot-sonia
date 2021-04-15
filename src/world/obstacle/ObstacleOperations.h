/*
 * functions on obstacles
 */

#pragma once
#include "Obstacle.h"

// TODO Makes more sense as namespace
// find Obstacle by id
Obstacle *getObstacleById(std::vector<Obstacle *> *obstacleList, size_t id);

// find Obstacle by id and set pointer to zero
// TODO Find out why setting pointer to nullptr would be important
Obstacle *getObstacleByIdAndRemove(std::vector<Obstacle *> *obstacleList, size_t id);

// returns true if Obstacle id is already present in previous obstacles
bool obstacleInPreviousObstacles(std::vector<Obstacle *> *obstacleList, size_t id);

bool isObstacleTypeOfClass(const std::shared_ptr<Obstacle> &obstacle, const std::string &ClassName);

// TODO
void obstacleInteraction(std::vector<Obstacle *> obstacles);
