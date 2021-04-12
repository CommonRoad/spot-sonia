/*
 * class of Truck
 */

#ifndef HEADER_TRUCK
#define HEADER_TRUCK

#include "Vehicle.h"
#include <limits>

class Truck : public Vehicle {
  public:
    /*
     * constructor
     */
    Truck() : Vehicle() {
        wheelbase = wheelbase_truck;
        maxSteeringAngle = maxSteeringAngle_truck;
    }

    Truck(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3) : Vehicle() {
        v_s = vs;
        v_max = vmax;
        a_max = amax;
        a_max_long = amax;
        a_min_long = -amax;
        compute_occ_m1 = occM1;
        compute_occ_m2 = occM2;
        compute_occ_m3 = occM3;
        speedingFactor = factor;
        wheelbase = wheelbase_truck;
        maxSteeringAngle = maxSteeringAngle_truck;
    }

    Truck(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor, bool &occM1,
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
        wheelbase = wheelbase_truck;
        maxSteeringAngle = maxSteeringAngle_truck;
    }
    Truck(const Truck &) = default;            // copy constructor
    Truck &operator=(const Truck &) = default; // copy assignment
    Truck(Truck &&) = default;                 // move constructor
    Truck &operator=(Truck &&) = default;      // move assignment
    ~Truck() override = default;               // virtual destructor

  private:
    double wheelbase_truck{6.10};
    double maxSteeringAngle_truck{29.0};
};

#endif
