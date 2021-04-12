/*
 * class of motorcyclists
 */

#ifndef HEADER_MOTORCYCLE
#define HEADER_MOTORCYCLE

#include "Vehicle.h"

#include <limits>

class Motorcycle : public Vehicle {
  public:
    /*
     * constructor
     */
    Motorcycle() : Vehicle() {
        wheelbase = wheelbase_motorcycle;
        maxSteeringAngle = maxSteeringAngle_motorcycle;
    }

    Motorcycle(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3)
        : Vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = wheelbase_motorcycle;
        maxSteeringAngle = maxSteeringAngle_motorcycle;
    }

    Motorcycle(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor,
               bool &occM1, bool &occM2, bool &occM3)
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
        wheelbase = wheelbase_motorcycle;
        maxSteeringAngle = maxSteeringAngle_motorcycle;
    }
    Motorcycle(const Motorcycle &) = default;            // copy constructor
    Motorcycle &operator=(const Motorcycle &) = default; // copy assignment
    Motorcycle(Motorcycle &&) = default;                 // move constructor
    Motorcycle &operator=(Motorcycle &&) = default;      // move assignment
    ~Motorcycle() override = default;                    // virtual destructor

  private:
    double wheelbase_motorcycle{1.5};
    double maxSteeringAngle_motorcycle{45.0};
};

#endif
