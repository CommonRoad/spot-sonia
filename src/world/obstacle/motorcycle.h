/*
 * class of motorcyclists
 */

#ifndef HEADER_MOTORCYCLE
#define HEADER_MOTORCYCLE

#include "vehicle.h"

#include <limits>

class motorcycle : public vehicle {
  public:
    /*
     * constructor
     */
    motorcycle() : vehicle() {
        wheelbase = default_obstacle_parameters::wheelbase_motorcycle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_motorcycle;
    }

    motorcycle(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3)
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
        wheelbase = default_obstacle_parameters::wheelbase_motorcycle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_motorcycle;
    }

    motorcycle(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor,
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
        wheelbase = default_obstacle_parameters::wheelbase_motorcycle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_motorcycle;
    }
    motorcycle(const motorcycle &) = default;            // copy constructor
    motorcycle &operator=(const motorcycle &) = default; // copy assignment
    motorcycle(motorcycle &&) = default;                 // move constructor
    motorcycle &operator=(motorcycle &&) = default;      // move assignment
    ~motorcycle() override = default;                    // virtual destructor
};

#endif
