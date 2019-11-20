//
// Class for the constants
//

#ifndef SPOT_CONSTANTS_H
#define SPOT_CONSTANTS_H

class constants {
  public:

    //WheelBase values for Vehicles
    constexpr static double const wheelbase_vehicle                 = 1.27 ;
    constexpr static double const wheelbase_truck                   = 6.10;
    constexpr static double const wheelbase_passengerCar            = 1.8;
    constexpr static double const wheelbase_bicycle                 = 0.8;
    constexpr static double const wheelbase_train                   = 0;
    constexpr static double const wheelbase_bus                     = 1.8;
    constexpr static double const wheelbase_priorityVehicle         = 1.8;
    constexpr static double const wheelbase_motorcycle              = 1.5;


    //Max Steering Angle values for Vehicles
    constexpr static double const maxSteeringAngle_vehicle          = 32.0;
    constexpr static double const maxSteeringAngle_truck            = 29.0;
    constexpr static double const maxSteeringAngle_passengerCar     = 32.0;
    constexpr static double const maxSteeringAngle_bicycle          = 75.0;
    constexpr static double const maxSteeringAngle_train            = 20.0;
    constexpr static double const maxSteeringAngle_bus              = 30.0;
    constexpr static double const maxSteeringAngle_priorityVehicle  = 32.0;
    constexpr static double const maxSteeringAngle_motorcycle       = 45.0;


    //Default values for Vehicle creation
    constexpr static double const vehicle_v_s                       = 5;
    constexpr static double const vehicle_v_max                     = 83.3333;
    constexpr static double const vehicle_a_max                     = 8;
    constexpr static double const vehicle_a_max_long                = 8;
    constexpr static double const vehicle_a_min_long                = -8;
    constexpr static double const vehicle_long_acceleration         = 0;
    constexpr static double const vehicle_long_acceleration_error   = 0;
    constexpr static double const vehicle_speedingFactor            = 0.2;
    constexpr static bool const   vehicle_onlyInLane                = false;
    constexpr static bool const   vehicle_violated_cback            = false;
    constexpr static bool const   vehicle_violated_cengine          = false;
    constexpr static bool const   vehicle_violated_cvmax_lane       = false;
    constexpr static bool const   vehicle_violated_camax_lon        = false;
    constexpr static bool const   vehicle_no_initial_lanelet        = false;
    constexpr static bool const   vehicle_in_road_network           = false;
    constexpr static bool const   vehicle_constr_no_backward        = true;
    constexpr static bool const   vehicle_constr_no_lane_change     = true;
    constexpr static bool const   vehicle_compute_occ_m1            = true;
    constexpr static bool const   vehicle_compute_occ_m2            = true;
    constexpr static bool const   vehicle_compute_occ_m3            = true;

};

#endif // SPOT_CONSTANTS_H
