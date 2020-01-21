/*
 * class of bus
 */

#ifndef HEADER_BUS
#define HEADER_BUS

#include "vehicle.h"
#include <limits>

class bus : public vehicle {
  public:
    /*
     * constructor
     */
    bus() : vehicle() {
        wheelbase = default_obstacle_parameters::wheelbase_bus;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_bus;
    }

    bus(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = default_obstacle_parameters::wheelbase_bus;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_bus;
    }

    bus(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
        bool &occM2, bool &occM3)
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
        wheelbase = default_obstacle_parameters::wheelbase_bus;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_bus;
    }

    bus(const bus &) = default;            // copy constructor
    bus &operator=(const bus &) = default; // copy assignment
    bus(bus &&) = default;                 // move constructor
    bus &operator=(bus &&) = default;      // move assignment
    ~bus() override = default;             // virtual destructor
};

#endif
