/*
 * class of cyclists
 */

#ifndef HEADER_CYCLIST
#define HEADER_CYCLIST

#include "vehicle.h"

#include <limits>

class cyclist : public vehicle {
  public:
    /*
     * constructor
     */
    cyclist() : vehicle(){};

    cyclist(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;  // maximal longitudinal acceleration
        a_min_long = -amax; // minimal longitudinal acceleration
        constraint3 = true;
        constraint5 = true;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        onlyInLane = false;
        wheelbase = 0.8;
        alphaMax = 75.0;
    }

    cyclist(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
            bool &occM2, bool &occM3)
        : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax_long; // maximal longitudinal acceleration
        a_min_long = amin_long; // minimal longitudinal acceleration
        constraint3 = true;
        constraint5 = true;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        onlyInLane = false;
        wheelbase = 0.8;
        alphaMax = 45.0;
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
