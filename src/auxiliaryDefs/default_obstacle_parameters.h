//
// Class for the default obstacle parameters
//

#ifndef SPOT_DEFAULT_OBSTACLE_PARAMETERS_H
#define SPOT_DEFAULT_OBSTACLE_PARAMETERS_H

class default_obstacle_parameters {
  public:
    // WheelBase values for vehicle subtypes
    constexpr static double const wheelbase_truck = 6.10;
    constexpr static double const wheelbase_passengerCar = 1.8;
    constexpr static double const wheelbase_bicycle = 0.8;
    constexpr static double const wheelbase_train = 0;
    constexpr static double const wheelbase_bus = 1.8;
    constexpr static double const wheelbase_priorityVehicle = 1.8;
    constexpr static double const wheelbase_motorcycle = 1.5;

    // Max Steering Angle values for vehicle subtypes
    constexpr static double const maxSteeringAngle_truck = 29.0;
    constexpr static double const maxSteeringAngle_passengerCar = 32.0;
    constexpr static double const maxSteeringAngle_bicycle = 75.0;
    constexpr static double const maxSteeringAngle_train = 20.0;
    constexpr static double const maxSteeringAngle_bus = 30.0;
    constexpr static double const maxSteeringAngle_priorityVehicle = 32.0;
    constexpr static double const maxSteeringAngle_motorcycle = 45.0;

    // Default values for Bicycle
    constexpr static double const bicycle_v_s = 5;
    constexpr static double const bicycle_v_max = 12;
    constexpr static double const bicycle_a_max = 0.8;

    // Default values for Vehicle
    constexpr static double const vehicle_a_max_long = 8;
    constexpr static double const vehicle_a_min_long = -8;
    constexpr static double const vehicle_a_max = 8;
    constexpr static double const vehicle_v_max = 83.3333;

    // Default values for Pedestrian
    constexpr static double const pedestrian_a_max = 0.6;
    constexpr static double const pedestrian_v_max = 2;


};

#endif // SPOT_DEFAULT_OBSTACLE_PARAMETERS_H
