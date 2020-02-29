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
    bicycle() : vehicle() {
        wheelbase = wheelbase_bicycle;
        maxSteeringAngle = maxSteeringAngle_bicycle;
        v_max = v_max_bicycle;
        a_max = a_max_bicycle;
    }

    bicycle(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = wheelbase_bicycle;
        maxSteeringAngle = maxSteeringAngle_bicycle;
    }

    bicycle(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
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
        wheelbase = wheelbase_bicycle;
        maxSteeringAngle = maxSteeringAngle_bicycle;
    }

    bicycle(const bicycle &) = default;            // copy constructor
    bicycle &operator=(const bicycle &) = default; // copy assignment
    bicycle(bicycle &&) = default;                 // move constructor
    bicycle &operator=(bicycle &&) = default;      // move assignment
    ~bicycle() override = default;                 // virtual destructor

  private:
    double wheelbase_bicycle{0.8};
    double maxSteeringAngle_bicycle{75};
    double v_max_bicycle{12};
    double a_max_bicycle{0.8};
};

#endif
