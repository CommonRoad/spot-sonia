/*
 * class of train
 */

#ifndef HEADER_TRAIN
#define HEADER_TRAIN

#include "vehicle.h"
#include <limits>

class train : public vehicle {
  public:
    /*
     * constructor
     */
    train() : vehicle() {
        wheelbase = default_obstacle_parameters::wheelbase_train;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_train;
    }

    train(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = default_obstacle_parameters::wheelbase_train;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_train;
    }

    train(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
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
        wheelbase = default_obstacle_parameters::wheelbase_train;
        maxSteeringAngle = default_obstacle_parameters::maxSteeringAngle_train;
    }
    train(const train &) = default;            // copy constructor
    train &operator=(const train &) = default; // copy assignment
    train(train &&) = default;                 // move constructor
    train &operator=(train &&) = default;      // move assignment
    ~train() override = default;               // virtual destructor
};

#endif
