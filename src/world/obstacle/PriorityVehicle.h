/*
 * class of PriorityVehicle
 */

#ifndef HEADER_PRIORITY_VEHICLE
#define HEADER_PRIORITY_VEHICLE

#include "Vehicle.h"
#include <limits>

class PriorityVehicle : public Vehicle {
  public:
    /*
     * constructor
     */
    PriorityVehicle() : Vehicle() {
        wheelbase = wheelbase_priorityVehicle;
        maxSteeringAngle = maxSteeringAngle_priorityVehicle;
    }

    PriorityVehicle(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3)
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
        wheelbase = wheelbase_priorityVehicle;
        maxSteeringAngle = maxSteeringAngle_priorityVehicle;
    }

    PriorityVehicle(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor,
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
        wheelbase = wheelbase_priorityVehicle;
        maxSteeringAngle = maxSteeringAngle_priorityVehicle;
    }

    PriorityVehicle(const PriorityVehicle &) = default;            // copy constructor
    PriorityVehicle &operator=(const PriorityVehicle &) = default; // copy assignment
    PriorityVehicle(PriorityVehicle &&) = default;                 // move constructor
    PriorityVehicle &operator=(PriorityVehicle &&) = default;      // move assignment
    ~PriorityVehicle() override = default;                         // virtual destructor

  private:
    double wheelbase_priorityVehicle{1.8};
    double maxSteeringAngle_priorityVehicle{32.0};
};

#endif
