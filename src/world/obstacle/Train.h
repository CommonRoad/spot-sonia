/*
 * class of Train
 */

#ifndef HEADER_TRAIN
#define HEADER_TRAIN

#include "Vehicle.h"
#include <limits>

class Train : public Vehicle {
  public:
    /*
     * constructor
     */
    Train() : Vehicle() {
        wheelbase = wheelbase_train;
        maxSteeringAngle = maxSteeringAngle_train;
    }

    Train(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : Vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = wheelbase_train;
        maxSteeringAngle = maxSteeringAngle_train;
    }

    Train(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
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
        wheelbase = wheelbase_train;
        maxSteeringAngle = maxSteeringAngle_train;
    }
    Train(const Train &) = default;            // copy constructor
    Train &operator=(const Train &) = default; // copy assignment
    Train(Train &&) = default;                 // move constructor
    Train &operator=(Train &&) = default;      // move assignment
    ~Train() override = default;               // virtual destructor

  private:
    double wheelbase_train{0};
    double maxSteeringAngle_train{20.0};
};

#endif
