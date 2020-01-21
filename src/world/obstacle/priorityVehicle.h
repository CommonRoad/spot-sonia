/*
 * class of priorityVehicle
 */

#ifndef HEADER_PRIORITY_VEHICLE
#define HEADER_PRIORITY_VEHICLE

#include "vehicle.h"
#include <limits>

class priorityVehicle : public vehicle {
  public:
    /*
     * constructor
     */
    priorityVehicle() : vehicle() {
        wheelbase = default_obstacle_parameters::wheelbase_priorityVehicle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_priorityVehicle;
    }

    priorityVehicle(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3)
        : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = default_obstacle_parameters::wheelbase_priorityVehicle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_priorityVehicle;
    }

    priorityVehicle(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor,
                    bool &occM1, bool &occM2, bool &occM3)
        : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax_long;
        a_min_long = amin_long;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = default_obstacle_parameters::wheelbase_priorityVehicle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_priorityVehicle;
    }
    priorityVehicle(const priorityVehicle &) = default;            // copy constructor
    priorityVehicle &operator=(const priorityVehicle &) = default; // copy assignment
    priorityVehicle(priorityVehicle &&) = default;                 // move constructor
    priorityVehicle &operator=(priorityVehicle &&) = default;      // move assignment
    ~priorityVehicle() override = default;                         // virtual destructor
};

#endif
