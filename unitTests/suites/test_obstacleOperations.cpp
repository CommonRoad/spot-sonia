#include <catch2/catch.hpp>
#include "../../src/world/obstacle/Bicycle.h"
#include "../../src/world/obstacle/Bus.h"
#include "../../src/world/obstacle/Motorcycle.h"
#include "../../src/world/obstacle/Obstacle.h"
#include "../../src/world/obstacle/ObstacleOperations.h"
#include "../../src/world/obstacle/PassengerCar.h"
#include "../../src/world/obstacle/Pedestrian.h"
#include "../../src/world/obstacle/PriorityVehicle.h"
#include "../../src/world/obstacle/Train.h"
#include "../../src/world/obstacle/Truck.h"

TEST_CASE("obstacleInPreviousObstacles", "[obstacleInPreviousObstacles]") {
    Bicycle bicycle;
    Bus bus;
    Motorcycle motorcycle;
    Train train;

    bicycle.setId(0);
    bus.setId(1);
    motorcycle.setId(2);
    train.setId(3);
    std::vector<Obstacle *> obstacles = {&bicycle, &bus, &motorcycle, &train};
    std::vector<Obstacle *> *obstaclePointers = &obstacles;

    REQUIRE(true == obstacleInPreviousObstacles(obstaclePointers, 2));
    REQUIRE(true == obstacleInPreviousObstacles(obstaclePointers, 3));
    REQUIRE(false == obstacleInPreviousObstacles(obstaclePointers, 4));
    REQUIRE(false == obstacleInPreviousObstacles(obstaclePointers, -1));
}
TEST_CASE("getObstacleById", "[getObstacleById]") {
    Bicycle bicycle;
    Bus bus;
    Motorcycle motorcycle;
    Train train;

    bicycle.setId(0);
    bus.setId(1);
    motorcycle.setId(2);
    train.setId(3);
    std::vector<Obstacle *> obstacles = {&bicycle, &bus, &motorcycle, &train};
    std::vector<Obstacle *> *obstaclePointers = &obstacles;

    REQUIRE(&bicycle == getObstacleById(obstaclePointers, 0));
    REQUIRE(&motorcycle == getObstacleById(obstaclePointers, 2));
    REQUIRE(&bicycle != getObstacleById(obstaclePointers, 2));
    REQUIRE(&train != getObstacleById(obstaclePointers, 5));
}

TEST_CASE("getObstacleByIdAndRemove", "[getObstacleByIdAndRemove]") {
    Bicycle bicycle;
    Bus bus;
    Motorcycle motorcycle;
    Train train;

    bicycle.setId(0);
    bus.setId(1);
    motorcycle.setId(2);
    train.setId(3);
    std::vector<Obstacle *> obstacles = {&bicycle, &bus, &motorcycle, &train};
    std::vector<Obstacle *> *obstaclePointers = &obstacles;

    REQUIRE(&bicycle == getObstacleByIdAndRemove(obstaclePointers, 0));
    REQUIRE(nullptr == getObstacleById(obstaclePointers, 0));
    REQUIRE(3 == obstaclePointers->size());
    REQUIRE(&motorcycle == getObstacleByIdAndRemove(obstaclePointers, 2));
    REQUIRE(nullptr == getObstacleById(obstaclePointers, 2));
    REQUIRE(2 == obstaclePointers->size());
    REQUIRE(&bicycle != getObstacleByIdAndRemove(obstaclePointers, 0));
    REQUIRE(&train == getObstacleByIdAndRemove(obstaclePointers, 3));
    REQUIRE(nullptr == getObstacleById(obstaclePointers, 3));
    REQUIRE(1 == obstaclePointers->size());
    REQUIRE(&bus == getObstacleByIdAndRemove(obstaclePointers, 1));
    REQUIRE(nullptr == getObstacleById(obstaclePointers, 1));
    REQUIRE(obstaclePointers->empty());
    REQUIRE(nullptr == getObstacleByIdAndRemove(obstaclePointers, 0));
    REQUIRE(obstaclePointers->empty());
}

