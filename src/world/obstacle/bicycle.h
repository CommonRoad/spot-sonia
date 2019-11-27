/*
 * class of bicycle
 */

#ifndef HEADER_BICYCLE
#define HEADER_BICYCLE

#include "vehicle.h"
#include <limits>

class bicycle : public vehicle {
  public:
    /*
     * constructor
     */
    bicycle() : vehicle(){};

    bicycle(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : vehicle() {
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
        wheelbase = default_obstacle_parameters::wheelbase_bicycle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_bicycle;
    }

    bicycle(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
            bool &occM2, bool &occM3)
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
        wheelbase = default_obstacle_parameters::wheelbase_bicycle;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_bicycle;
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
