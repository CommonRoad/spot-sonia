/*
 * class of the ego Vehicle
 */

#ifndef HEADER_PASSENGERCAR
#define HEADER_PASSENGERCAR

#include "Vehicle.h"
#include <limits>

class PassengerCar : public Vehicle {
  public:
    /*
     * constructor
     */
    PassengerCar() : Vehicle() {
        wheelbase = wheelbase_passengerCar;
        maxSteeringAngle = maxSteeringAngle_passengerCar;
    }

    PassengerCar(double &amax, double &vmax, double &vs, double &factor, bool &occM1, bool &occM2, bool &occM3)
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
        wheelbase = wheelbase_passengerCar;
        maxSteeringAngle = maxSteeringAngle_passengerCar;
    }

    PassengerCar(double &amax, double &amax_long, double &amin_long, double &vmax, double &vs, double &factor,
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
        wheelbase = wheelbase_passengerCar;
        maxSteeringAngle = maxSteeringAngle_passengerCar;
    }

    PassengerCar(const PassengerCar &) = default;            // copy constructor
    PassengerCar &operator=(const PassengerCar &) = default; // copy assignment
    PassengerCar(PassengerCar &&) = default;                 // move constructor
    PassengerCar &operator=(PassengerCar &&) = default;      // move assignment
    ~PassengerCar() override = default;                      // virtual destructor

  private:
    double wheelbase_passengerCar{1.8};
    double maxSteeringAngle_passengerCar{32.0};
};

#endif
