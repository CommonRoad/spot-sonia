//
// Class for the constants
//

#ifndef SPOT_CONSTANTS_H
#define SPOT_CONSTANTS_H

class Constants {
  public:

    constexpr static double const wheelbase_vehicle                 = 1.27 ;
    constexpr static double const wheelbase_truck                   = 6.10;
    constexpr static double const wheelbase_passengerCar            = 1.8;
    constexpr static double const wheelbase_bicycle                 = 0.8;
    constexpr static double const wheelbase_train                   = 0;
    constexpr static double const wheelbase_bus                     = 0;
    constexpr static double const wheelbase_priorityVehicle         = 0;

    constexpr static double const maxSteeringAngle_vehicle          = 32.0;
    constexpr static double const maxSteeringAngle_truck            = 29.0;
    constexpr static double const maxSteeringAngle_passengerCar     = 32.0;
    constexpr static double const maxSteeringAngle_bicycle          = 75.0;
    constexpr static double const maxSteeringAngle_train            = 0;
    constexpr static double const maxSteeringAngle_bus              = 0;
    constexpr static double const maxSteeringAngle_priorityVehicle  = 0;

    constexpr static double const vehicle_v_s                       = 5;
    constexpr static double const vehicle_v_max                     = 83.3333;
    constexpr static double const vehicle_a_max                     = 8;
    constexpr static double const vehicle_a_max_long                = 8;
    constexpr static double const vehicle_a_min_long                = -8;
    constexpr static double const vehicle_long_acceleration         = 0;
    constexpr static double const vehicle_long_acceleration_error   = 0;
    constexpr static double const vehicle_speedingFactor            = 0.2;


};

#endif // SPOT_CONSTANTS_H
