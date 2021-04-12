/*
 * class of Bus
 */

#ifndef HEADER_BUS
#define HEADER_BUS

#include "Vehicle.h"
#include <limits>

class Bus : public Vehicle {
  public:
    /*
     * constructor
     */
    Bus() : Vehicle() {
        wheelbase = wheelbase_bus;
        maxSteeringAngle = maxSteeringAngle_bus;
    }

    Bus(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : Vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = wheelbase_bus;
        maxSteeringAngle = maxSteeringAngle_bus;
    }

    Bus(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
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
        wheelbase = wheelbase_bus;
        maxSteeringAngle = maxSteeringAngle_bus;
    }

    Bus(const Bus &) = default;            // copy constructor
    Bus &operator=(const Bus &) = default; // copy assignment
    Bus(Bus &&) = default;                 // move constructor
    Bus &operator=(Bus &&) = default;      // move assignment
    ~Bus() override = default;             // virtual destructor

  private:
    double wheelbase_bus{1.8};
    double maxSteeringAngle_bus{30.0};
};

#endif
