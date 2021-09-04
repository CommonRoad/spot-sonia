/*
 * class of the ego Vehicle
 */

#pragma once


#include "obstacle/Vehicle.h"
#include <limits>

class EgoVehicle {
  public:
    /*
     * setter functions
     */
    void setAccComfortMin(const double val);
    void setAccComfortMax(const double val);
    void setAllTrajectories(std::vector<trajLane> &&trajectory);
    void setInLanelet(VehicularLanelet *l);
    void setDistRearAxisRear(const double dist);
    void setFollowLaneId(const size_t lane_id);
    void setVehicleObj(Vehicle vehicleObj);

    /*
     * getter functions
     */
    double getAcomfortMax() const;
    double getAcomfortMin() const;
    // VehicularLanelet *getInLanelet();
    double getDistRearAxisRear() const;
    size_t getFollowLaneId() const;
    void calcTrajectory(timeStruct timeInterval);
    const std::vector<trajLane> &getTrajectory() const;
    Vehicle &getVehicleObj();

    // motion of the ego Vehicle with constant acceleration/velocity: Lane from member is used (previously also unused
    // Lane* parameter given
    void constantVelocityPrediction(timeStruct &timeInterval);
    void constantAccelerationPrediction(timeStruct &timeInterval);

    // the front bound of the safe-distance occ is the clostest travelled distance at time t
    void calcM3Bound(std::vector<Obstacle *> &obstacles,
                     timeStruct timeInterval); // Todo: Finalize handling of parameters: const obstacles possible?

    /*
     *
     */
    uint8_t updateProperty(const std::string &name, const std::variant<bool, float> &value);
    uint8_t updateProperties(const std::map<std::string, std::variant<bool, float>> &UpdateMap);

    void M1_accelerationBasedOccupancy(timeStruct &timeInterval, mpolygon_t *occM1);
    void M1_fast(timeStruct timeInterval, mpolygon_t *occM1);

  private:
    double a_comfort_max{4}; // used for trajectory prediction
    double a_comfort_min{-1};
    double dist_rearAxis_rear{0};         // needed for BMW ROS
    std::vector<trajLane> trajectory;     // predicted trajectory of the ego Vehicle
    VehicularLanelet *inLanelet{nullptr}; // current Lanelet
    size_t followed_laneId{0};     // id of the Lane chosen for the constant velocity/acceleration motion in the last
                                   // measurement
    Vehicle vehicleObj{Vehicle()}; // Vehicle object
};

