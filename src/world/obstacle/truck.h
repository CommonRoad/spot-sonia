/*
 * class of truck
 */

#ifndef HEADER_TRUCK
#define HEADER_TRUCK

#include "vehicle.h"
#include <limits>

class truck : public vehicle {
  public:
    /*
     * constructor
     */
    truck() : vehicle() {
        wheelbase = default_obstacle_parameters::wheelbase_truck;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_truck;
    }

    truck(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = default_obstacle_parameters::wheelbase_truck;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_truck;
    }

    truck(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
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
        wheelbase = default_obstacle_parameters::wheelbase_truck;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_truck;
    }
    truck(const truck &) = default;            // copy constructor
    truck &operator=(const truck &) = default; // copy assignment
    truck(truck &&) = default;                 // move constructor
    truck &operator=(truck &&) = default;      // move assignment
    ~truck() override = default;               // virtual destructor
};

#endif
