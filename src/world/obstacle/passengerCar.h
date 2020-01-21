/*
 * class of the ego vehicle
 */

#ifndef HEADER_PASSENGERCAR
#define HEADER_PASSENGERCAR

#include "vehicle.h"
#include <limits>

class passengerCar : public vehicle {
  public:
    /*
     * constructor
     */
    passengerCar() : vehicle() {
        wheelbase = default_obstacle_parameters::wheelbase_passengerCar;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_passengerCar;
    }

    passengerCar(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3)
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
        wheelbase = default_obstacle_parameters::wheelbase_passengerCar;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_passengerCar;
    }

    passengerCar(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor,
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
        wheelbase = default_obstacle_parameters::wheelbase_passengerCar;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_passengerCar;
    }
    passengerCar(const passengerCar &) = default;            // copy constructor
    passengerCar &operator=(const passengerCar &) = default; // copy assignment
    passengerCar(passengerCar &&) = default;                 // move constructor
    passengerCar &operator=(passengerCar &&) = default;      // move assignment
    ~passengerCar() override = default;                      // virtual destructor
};

#endif
