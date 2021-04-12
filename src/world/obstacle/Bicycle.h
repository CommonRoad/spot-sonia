/*
 * class of Bicycle
 */

#ifndef HEADER_BICYCLE
#define HEADER_BICYCLE

#include "Vehicle.h"
#include <limits>

class Bicycle : public Vehicle {
  public:
    /*
     * constructor
     */
    Bicycle() : Vehicle() {
        wheelbase = wheelbase_bicycle;
        maxSteeringAngle = maxSteeringAngle_bicycle;
        v_max = v_max_bicycle;
        a_max = a_max_bicycle;
    }

    Bicycle(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : Vehicle() {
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

    Bicycle(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
            bool &occM2, bool &occM3)
        : Vehicle() {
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

    Bicycle(const Bicycle &) = default;            // copy constructor
    Bicycle &operator=(const Bicycle &) = default; // copy assignment
    Bicycle(Bicycle &&) = default;                 // move constructor
    Bicycle &operator=(Bicycle &&) = default;      // move assignment
    ~Bicycle() override = default;                 // virtual destructor

  private:
    double wheelbase_bicycle{0.8};
    double maxSteeringAngle_bicycle{75};
    double v_max_bicycle{12};
    double a_max_bicycle{0.8};
};

#endif
