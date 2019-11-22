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
    passengerCar() : vehicle(){};

    passengerCar(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3)
        : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;  // maximal longitudinal acceleration
        a_min_long = -amax; // minimal longitudinal acceleration
        constr_no_backward = true;
        constr_no_lane_change = true;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        onlyInLane = false;
        wheelbase = default_obstacle_parameters::wheelbase_passengerCar;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_passengerCar;
    }

    passengerCar(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor,
                 bool &occM1, bool &occM2, bool &occM3)
        : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax_long; // maximal longitudinal acceleration
        a_min_long = amin_long; // minimal longitudinal acceleration
        constr_no_backward = true;
        constr_no_lane_change = true;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        onlyInLane = false;
        wheelbase = default_obstacle_parameters::wheelbase_passengerCar;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_passengerCar;
    }

    /*
     * setter functions
     */

    /*
     * getter functions
     */

  private:
};

#endif
